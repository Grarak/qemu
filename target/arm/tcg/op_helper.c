/*
 *  ARM helper routines
 *
 *  Copyright (c) 2005-2007 CodeSourcery, LLC
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, see <http://www.gnu.org/licenses/>.
 */
#include "qemu/osdep.h"
#include "qemu/main-loop.h"
#include "qemu/timer.h"
#include "cpu.h"
#include "exec/target_page.h"
#include "helper.h"
#include "internals.h"
#include "cpu-features.h"
#include "accel/tcg/cpu-loop.h"
#include "accel/tcg/probe.h"
#include "accel/tcg/cpu-ldst-common.h"
#include "system/tcg.h"
#include "cpregs.h"
#include "trace.h"
#ifndef CONFIG_USER_ONLY
#include "hw/core/boards.h"
#include "qemu/futex.h"
#endif

#define SIGNBIT (uint32_t)0x80000000
#define SIGNBIT64 ((uint64_t)1 << 63)
/*
 * Under the psp2 rules the -smp CPUs keep executing a WFE instead of halting in
 * it (psp2_wfe_spin()).  CPUs added beside them, such as the DevKit CP board's
 * ARM1176, still halt.
 */
static bool psp2_wfe_spins(CPUState *cs)
{
#ifdef CONFIG_USER_ONLY
    return false;
#else
    return psp2_tcg_rules_enabled() && qemu_tcg_mttcg_enabled() &&
           cs->cpu_index < current_machine->smp.cpus;
#endif
}

#ifndef CONFIG_USER_ONLY
/* The -smp CPUs the per-core state below covers. */
#define PSP2_SEV_CPUS 8

/* Whether each core has entered the non-secure world since the boot began. */
static bool psp2_entered_ns[PSP2_SEV_CPUS];
/*
 * Whether each core entered it in the scratchpad (the SKBL's resume trampoline,
 * entered at the low alias 0), and whether it has since come to turn its MMU on
 * (HELPER(psp2_ns_mmu_enable)).
 */
static bool psp2_entered_ns_spad[PSP2_SEV_CPUS];
static bool psp2_ns_mmu_arrived[PSP2_SEV_CPUS];

void psp2_mttcg_prefix_started(void)
{
    for (unsigned i = 0; i < PSP2_SEV_CPUS; i++) {
        qatomic_set(&psp2_entered_ns[i], false);
        qatomic_set(&psp2_entered_ns_spad[i], false);
        qatomic_set(&psp2_ns_mmu_arrived[i], false);
    }
}

bool psp2_mttcg_all_entered_ns(void)
{
    for (unsigned i = 0; i < current_machine->smp.cpus && i < PSP2_SEV_CPUS; i++) {
        if (!qatomic_read(&psp2_entered_ns[i])) {
            return false;
        }
    }
    return true;
}

static int64_t psp2_clock_ns(clockid_t clock)
{
    struct timespec ts;

    return clock_gettime(clock, &ts) ? INT64_MAX : ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

/*
 * The SKBL's non-secure resume trampoline (DevKit 3.65, copied to the
 * scratchpad and entered at its low alias 0 by every core) runs with the MMU
 * off: it cleans the core's data cache, issues a TLBIALLIS, clears the one
 * temporary translation table all cores share (0x1f004000, 16 KiB, a byte at a
 * time), writes its three sections (0x1f000000 and 0x80000000 to the
 * scratchpad, 0xe2000000) and turns the MMU on at 0x156.  It then runs at
 * 0x80000200 and reads the resume context at 0x1f001010.  On hardware the
 * cores run it side by side, and each section is written back long before
 * any core walks the table.  A vCPU whose host thread is preempted in the
 * clear falls milliseconds behind instead: a core that is through walks the
 * table while the late one has those sections cleared, takes a translation
 * fault (a data abort on 0x1f001010, a prefetch abort on 0x80000200) whose
 * vector, at VBAR 0, is not mapped either, and loops on prefetch aborts at 0xc.
 *
 * So a core that entered the non-secure world in the scratchpad and turns its
 * MMU on waits there until every core has come as far, and with it through
 * the clear.  It leaves the TB and comes back when an exclusive section, a VM
 * stop or serialized turns need it out of cpu_exec(), and goes on after a
 * second in case a core never comes.
 */
#define PSP2_NS_MMU_WAIT_GIVE_UP_NS 1000000000LL

void HELPER(psp2_ns_mmu_enable)(CPUARMState *env, uint32_t value)
{
    CPUState *self = env_cpu(env), *cs;
    unsigned me = self->cpu_index, spins = 0;
    static int64_t began[PSP2_SEV_CPUS];

    if (me >= PSP2_SEV_CPUS || arm_is_secure(env) || !(value & SCTLR_M) ||
        (env->cp15.sctlr_ns & SCTLR_M) || !qatomic_read(&psp2_entered_ns_spad[me])) {
        return;
    }
    if (!qatomic_read(&psp2_ns_mmu_arrived[me])) {
        qatomic_set(&psp2_ns_mmu_arrived[me], true);
        began[me] = psp2_clock_ns(CLOCK_MONOTONIC);
    } else if (!began[me]) {
        return;                 /* through already: a later SCTLR write */
    }
    smp_mb();
    for (;;) {
        bool left = false;
        int64_t waited;

        CPU_FOREACH(cs) {
            unsigned i = cs->cpu_index;

            if (i < current_machine->smp.cpus && i < PSP2_SEV_CPUS &&
                (!qatomic_read(&psp2_entered_ns[i]) ||
                 (qatomic_read(&psp2_entered_ns_spad[i]) &&
                  !qatomic_read(&psp2_ns_mmu_arrived[i])))) {
                left = true;
            }
        }
        waited = psp2_clock_ns(CLOCK_MONOTONIC) - began[me];
        if (!left || waited > PSP2_NS_MMU_WAIT_GIVE_UP_NS) {
            if (left) {
                fprintf(stderr, "psp2.mmu: cpu%u turned its MMU on in the resume "
                        "trampoline after 1 s without the other cores\n", me);
            } else if (waited > 1000000) {
                fprintf(stderr, "psp2.mmu: cpu%u waited %" PRId64 " ms at its MMU enable "
                        "in the resume trampoline for the other cores\n",
                        me, waited / 1000000);
            }
            began[me] = 0;
            return;
        }
        if (qatomic_read(&self->has_waiter) || qatomic_read(&self->stop) ||
            psp2_mttcg_prefix_active()) {
            /* A serialized turn ends as a completed step would (see HELPER(wfe)). */
            if (cpu_single_stepping(self)) {
                self->exception_index = EXCP_DEBUG;
            }
            cpu_loop_exit_restore(self, GETPC());
        }
        if (++spins < 2000) {
            cpu_relax();
        } else {
            g_usleep(10);
        }
    }
}

/*
 * A spinning WFE still waits for its event.  The vCPU thread stays runnable, but
 * the instruction does not complete: the PC goes back to the WFE and the vCPU
 * executes it again, until an SEV sets the event register or an interrupt is
 * pending.  Returning at once instead is a spurious wakeup, which the
 * architecture allows and which a WFE inside a polling loop absorbs, but not a
 * lone WFE used as "wait for the SEV": the SKBL's reset entry (0x40020280 on
 * DevKit 3.65) parks cores 1-3 there while core 0 restores the SKBL's .data on
 * a resume, corelock words included.
 *
 * An interrupt taken while the PC sits on such a WFE ends the wait, as on
 * hardware: psp2_wfe_interrupted() moves the PC past it first, so the handler
 * returns behind the WFE.
 *
 * The wait gives up, as a spurious wakeup, after a second of guest time, in
 * case some firmware relies on an event source not modelled here (the
 * Cortex-A9's EVENTI input).  A wait counts as one while the same CPU keeps
 * retrying the same WFE.  Corelock barriers whose leader works alone in the
 * serialized prefix wait that long legitimately; their loops absorb it.
 */
#define PSP2_WFE_GIVE_UP_NS 1000000000LL
#define PSP2_WFE_RETRY_GAP_NS 50000000LL
static struct {
    uint32_t pc;
    uint32_t insn_len;
    int64_t began, last;
    uint64_t gave_up;
    bool rewound;               /* the PC was put back on the WFE at pc */
} psp2_wfe_wait[PSP2_SEV_CPUS];

/*
 * A wait longer than PSP2_WFE_SPIN_NS sleeps between retries until an SEV.  A WFE retried in a tight loop keeps a
 * host CPU busy, and on a host with fewer CPUs than vCPUs that is the CPU the
 * core it waits for needs: the SEV progress rule then waits a scheduler rotation
 * for it.  Short waits, a barrier's hand-offs, stay hot.  HELPER(sev) wakes the
 * sleeper; interrupts and kicks are seen at the next retry, at most
 * PSP2_WFE_SLEEP_NS later.  Not in serialized turns, which step one instruction
 * at a time.
 */
#define PSP2_WFE_SPIN_NS 20000
#define PSP2_WFE_SLEEP_NS 50000
static uint32_t psp2_wfe_seq[PSP2_SEV_CPUS];
static bool psp2_wfe_sleeping[PSP2_SEV_CPUS];

static bool psp2_wfe_sleep(CPUState *cs, CPUARMState *env)
{
#ifdef CONFIG_LINUX
    unsigned i = cs->cpu_index;
    struct timespec ts = { 0, PSP2_WFE_SLEEP_NS };
    uint32_t seq;

    if (cpu_single_stepping(cs) || psp2_mttcg_prefix_active()) {
        return false;
    }
    seq = qatomic_read(&psp2_wfe_seq[i]);
    qatomic_set(&psp2_wfe_sleeping[i], true);
    smp_mb();
    if (!qatomic_read(&env->event_register) && !qatomic_read(&cs->exit_request) &&
        !cpu_has_work(cs)) {
        qemu_futex(&psp2_wfe_seq[i], FUTEX_WAIT_PRIVATE, seq, &ts, NULL, 0);
    }
    qatomic_set(&psp2_wfe_sleeping[i], false);
    return qatomic_xchg(&env->event_register, false);
#else
    return false;
#endif
}

/* An SEV: wake the peers asleep in a WFE. */
static void psp2_wfe_wake(CPUState *self)
{
    CPUState *cs;

    CPU_FOREACH(cs) {
        unsigned i = cs->cpu_index;

        if (cs != self && i < PSP2_SEV_CPUS) {
            qatomic_inc(&psp2_wfe_seq[i]);
            smp_mb();
            if (qatomic_read(&psp2_wfe_sleeping[i])) {
#ifdef CONFIG_LINUX
                qemu_futex(&psp2_wfe_seq[i], FUTEX_WAKE_PRIVATE, 1, NULL, NULL, 0);
#endif
            }
        }
    }
}

void psp2_wfe_interrupted(CPUState *cs);
void psp2_wfe_interrupted(CPUState *cs)
{
    CPUARMState *env = cpu_env(cs);

    if (cs->cpu_index >= PSP2_SEV_CPUS || !psp2_wfe_wait[cs->cpu_index].rewound) {
        return;
    }
    psp2_wfe_wait[cs->cpu_index].rewound = false;
    if ((cs->exception_index == EXCP_IRQ || cs->exception_index == EXCP_FIQ) &&
        !env->aarch64 && env->regs[15] == psp2_wfe_wait[cs->cpu_index].pc) {
        env->regs[15] += psp2_wfe_wait[cs->cpu_index].insn_len;
    }
}

static void psp2_wfe_spin(CPUState *cs, CPUARMState *env, uint32_t insn_len)
{
    int64_t now;
    uint32_t pc;

    /* In an IT block the condexec bits have already moved on: no retry there. */
    if (env->aarch64 || env->condexec_bits || cs->cpu_index >= PSP2_SEV_CPUS ||
        env->exclusive_addr != -1 || cpu_has_work(cs)) {
        return;
    }
    pc = env->regs[15] - insn_len;
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (psp2_wfe_wait[cs->cpu_index].pc != pc ||
        now - psp2_wfe_wait[cs->cpu_index].last > PSP2_WFE_RETRY_GAP_NS) {
        psp2_wfe_wait[cs->cpu_index].pc = pc;
        psp2_wfe_wait[cs->cpu_index].began = now;
    } else if (now - psp2_wfe_wait[cs->cpu_index].began > PSP2_WFE_GIVE_UP_NS) {
        uint64_t n = ++psp2_wfe_wait[cs->cpu_index].gave_up;

        if (n <= 4 || !(n & (n - 1))) {
            fprintf(stderr, "psp2.wfe: cpu%d gave up a WFE at %08x after 1 s "
                    "without an event (%" PRIu64 " so far)\n", cs->cpu_index, pc, n);
        }
        psp2_wfe_wait[cs->cpu_index].last = 0;
        return;
    }
    psp2_wfe_wait[cs->cpu_index].last = now;
    if (now - psp2_wfe_wait[cs->cpu_index].began > PSP2_WFE_SPIN_NS &&
        psp2_wfe_sleep(cs, env)) {
        psp2_wfe_wait[cs->cpu_index].last = 0;
        return;
    }
    psp2_wfe_wait[cs->cpu_index].insn_len = insn_len;
    qatomic_set(&psp2_wfe_wait[cs->cpu_index].rewound, true);
    env->regs[15] = pc;
    /*
     * Serialized turns single-step: end the turn as a completed step would, so
     * the WFE comes round again on this core's next turn.
     */
    if (cpu_single_stepping(cs)) {
        cs->exception_index = EXCP_DEBUG;
    }
    cpu_loop_exit(cs);
}
#endif

int exception_target_el(CPUARMState *env)
{
    int target_el = MAX(1, arm_current_el(env));

    /*
     * No such thing as secure EL1 if EL3 is aarch32,
     * so update the target EL to EL3 in this case.
     */
    if (arm_is_secure(env) && !arm_el_is_aa64(env, 3) && target_el == 1) {
        target_el = 3;
    }

    return target_el;
}

void raise_exception(CPUARMState *env, uint32_t excp,
                     uint64_t syndrome, uint32_t target_el)
{
    CPUState *cs = env_cpu(env);

    if (target_el == 1 && (arm_hcr_el2_eff(env) & HCR_TGE)) {
        /*
         * Redirect NS EL1 exceptions to NS EL2. These are reported with
         * their original syndrome register value, with the exception of
         * SIMD/FP access traps, which are reported as uncategorized
         * (see DDI0478C.a D1.10.4)
         */
        target_el = 2;
        if (syn_get_ec(syndrome) == EC_ADVSIMDFPACCESSTRAP) {
            syndrome = syn_uncategorized();
        }
    }

    assert(!excp_is_internal(excp));
    cs->exception_index = excp;
    env->exception.syndrome = syndrome;
    env->exception.target_el = target_el;
    cpu_loop_exit(cs);
}

void raise_exception_ra(CPUARMState *env, uint32_t excp, uint64_t syndrome,
                        uint32_t target_el, uintptr_t ra)
{
    CPUState *cs = env_cpu(env);

    /*
     * restore_state_to_opc() will set env->exception.syndrome, so
     * we must restore CPU state here before setting the syndrome
     * the caller passed us, and cannot use cpu_loop_exit_restore().
     */
    cpu_restore_state(cs, ra);
    raise_exception(env, excp, syndrome, target_el);
}

uint64_t HELPER(neon_tbl)(CPUARMState *env, uint32_t desc,
                          uint64_t ireg, uint64_t def)
{
    uint64_t tmp, val = 0;
    uint32_t maxindex = ((desc & 3) + 1) * 8;
    uint32_t base_reg = desc >> 2;
    uint32_t shift, index, reg;

    for (shift = 0; shift < 64; shift += 8) {
        index = (ireg >> shift) & 0xff;
        if (index < maxindex) {
            reg = base_reg + (index >> 3);
            tmp = *aa32_vfp_dreg(env, reg);
            tmp = ((tmp >> ((index & 7) << 3)) & 0xff) << shift;
        } else {
            tmp = def & (0xffull << shift);
        }
        val |= tmp;
    }
    return val;
}

void HELPER(v8m_stackcheck)(CPUARMState *env, uint32_t newvalue)
{
    /*
     * Perform the v8M stack limit check for SP updates from translated code,
     * raising an exception if the limit is breached.
     */
    if (newvalue < v7m_sp_limit(env)) {
        /*
         * Stack limit exceptions are a rare case, so rather than syncing
         * PC/condbits before the call, we use raise_exception_ra() so
         * that cpu_restore_state() will sort them out.
         */
        raise_exception_ra(env, EXCP_STKOF, 0, 1, GETPC());
    }
}

/* Sign/zero extend */
uint32_t HELPER(sxtb16)(uint32_t x)
{
    uint32_t res;
    res = (uint16_t)(int8_t)x;
    res |= (uint32_t)(int8_t)(x >> 16) << 16;
    return res;
}

static void handle_possible_div0_trap(CPUARMState *env, uintptr_t ra)
{
    /*
     * Take a division-by-zero exception if necessary; otherwise return
     * to get the usual non-trapping division behaviour (result of 0)
     */
    if (arm_feature(env, ARM_FEATURE_M)
        && (env->v7m.ccr[env->v7m.secure] & R_V7M_CCR_DIV_0_TRP_MASK)) {
        raise_exception_ra(env, EXCP_DIVBYZERO, 0, 1, ra);
    }
}

uint32_t HELPER(uxtb16)(uint32_t x)
{
    uint32_t res;
    res = (uint16_t)(uint8_t)x;
    res |= (uint32_t)(uint8_t)(x >> 16) << 16;
    return res;
}

int32_t HELPER(sdiv)(CPUARMState *env, int32_t num, int32_t den)
{
    if (den == 0) {
        handle_possible_div0_trap(env, GETPC());
        return 0;
    }
    if (num == INT_MIN && den == -1) {
        return INT_MIN;
    }
    return num / den;
}

uint32_t HELPER(udiv)(CPUARMState *env, uint32_t num, uint32_t den)
{
    if (den == 0) {
        handle_possible_div0_trap(env, GETPC());
        return 0;
    }
    return num / den;
}

uint32_t HELPER(rbit)(uint32_t x)
{
    return revbit32(x);
}

uint32_t HELPER(add_setq)(CPUARMState *env, uint32_t a, uint32_t b)
{
    uint32_t res = a + b;
    if (((res ^ a) & SIGNBIT) && !((a ^ b) & SIGNBIT))
        env->QF = 1;
    return res;
}

uint32_t HELPER(add_saturate)(CPUARMState *env, uint32_t a, uint32_t b)
{
    uint32_t res = a + b;
    if (((res ^ a) & SIGNBIT) && !((a ^ b) & SIGNBIT)) {
        env->QF = 1;
        res = ~(((int32_t)a >> 31) ^ SIGNBIT);
    }
    return res;
}

uint32_t HELPER(sub_saturate)(CPUARMState *env, uint32_t a, uint32_t b)
{
    uint32_t res = a - b;
    if (((res ^ a) & SIGNBIT) && ((a ^ b) & SIGNBIT)) {
        env->QF = 1;
        res = ~(((int32_t)a >> 31) ^ SIGNBIT);
    }
    return res;
}

uint32_t HELPER(add_usaturate)(CPUARMState *env, uint32_t a, uint32_t b)
{
    uint32_t res = a + b;
    if (res < a) {
        env->QF = 1;
        res = ~0;
    }
    return res;
}

uint32_t HELPER(sub_usaturate)(CPUARMState *env, uint32_t a, uint32_t b)
{
    uint32_t res = a - b;
    if (res > a) {
        env->QF = 1;
        res = 0;
    }
    return res;
}

/* Signed saturation.  */
static inline uint32_t do_ssat(CPUARMState *env, int32_t val, int shift)
{
    int32_t top;
    uint32_t mask;

    top = val >> shift;
    mask = (1u << shift) - 1;
    if (top > 0) {
        env->QF = 1;
        return mask;
    } else if (top < -1) {
        env->QF = 1;
        return ~mask;
    }
    return val;
}

/* Unsigned saturation.  */
static inline uint32_t do_usat(CPUARMState *env, int32_t val, int shift)
{
    uint32_t max;

    max = (1u << shift) - 1;
    if (val < 0) {
        env->QF = 1;
        return 0;
    } else if (val > max) {
        env->QF = 1;
        return max;
    }
    return val;
}

/* Signed saturate.  */
uint32_t HELPER(ssat)(CPUARMState *env, uint32_t x, uint32_t shift)
{
    return do_ssat(env, x, shift);
}

/* Dual halfword signed saturate.  */
uint32_t HELPER(ssat16)(CPUARMState *env, uint32_t x, uint32_t shift)
{
    uint32_t res;

    res = (uint16_t)do_ssat(env, (int16_t)x, shift);
    res |= do_ssat(env, ((int32_t)x) >> 16, shift) << 16;
    return res;
}

/* Unsigned saturate.  */
uint32_t HELPER(usat)(CPUARMState *env, uint32_t x, uint32_t shift)
{
    return do_usat(env, x, shift);
}

/* Dual halfword unsigned saturate.  */
uint32_t HELPER(usat16)(CPUARMState *env, uint32_t x, uint32_t shift)
{
    uint32_t res;

    res = (uint16_t)do_usat(env, (int16_t)x, shift);
    res |= do_usat(env, ((int32_t)x) >> 16, shift) << 16;
    return res;
}

void HELPER(setend)(CPUARMState *env)
{
    env->uncached_cpsr ^= CPSR_E;
    arm_rebuild_hflags(env);
}

void HELPER(check_bxj_trap)(CPUARMState *env, uint32_t rm)
{
    /*
     * Only called if in NS EL0 or EL1 for a BXJ for a v7A CPU;
     * check if HSTR.TJDBX means we need to trap to EL2.
     */
    if (env->cp15.hstr_el2 & HSTR_TJDBX) {
        /*
         * We know the condition code check passed, so take the IMPDEF
         * choice to always report CV=1 COND 0xe
         */
        uint32_t syn = syn_bxjtrap(1, 0xe, rm);
        raise_exception_ra(env, EXCP_HYP_TRAP, syn, 2, GETPC());
    }
}

#ifndef CONFIG_USER_ONLY
/*
 * Function checks whether WFx (WFI/WFE) instructions are set up to be trapped.
 * The function returns the target EL (1-3) if the instruction is to be trapped;
 * otherwise it returns 0 indicating it is not trapped.
 * For a trap, *excp is updated with the EXCP_* trap type to use.
 */
static inline int check_wfx_trap(CPUARMState *env, bool is_wfe, uint32_t *excp)
{
    int cur_el = arm_current_el(env);
    uint64_t mask;

    *excp = EXCP_UDEF;

    if (arm_feature(env, ARM_FEATURE_M)) {
        /* M profile cores can never trap WFI/WFE. */
        return 0;
    }

    /* If we are currently in EL0 then we need to check if SCTLR is set up for
     * WFx instructions being trapped to EL1. These trap bits don't exist in v7.
     */
    if (cur_el < 1 && arm_feature(env, ARM_FEATURE_V8)) {
        mask = is_wfe ? SCTLR_nTWE : SCTLR_nTWI;
        if (!(arm_sctlr(env, cur_el) & mask)) {
            return exception_target_el(env);
        }
    }

    /* We are not trapping to EL1; trap to EL2 if HCR_EL2 requires it
     * No need for ARM_FEATURE check as if HCR_EL2 doesn't exist the
     * bits will be zero indicating no trap.
     */
    if (cur_el < 2) {
        mask = is_wfe ? HCR_TWE : HCR_TWI;
        if (arm_hcr_el2_eff(env) & mask) {
            return 2;
        }
    }

    /* We are not trapping to EL1 or EL2; trap to EL3 if SCR_EL3 requires it */
    if (arm_feature(env, ARM_FEATURE_V8) && !arm_is_el3_or_mon(env)) {
        mask = (is_wfe) ? SCR_TWE : SCR_TWI;
        if (env->cp15.scr_el3 & mask) {
            if (!arm_el_is_aa64(env, 3)) {
                *excp = EXCP_MON_TRAP;
            }
            return 3;
        }
    }

    return 0;
}
#endif

void HELPER(wfi)(CPUARMState *env, uint32_t insn_len)
{
#ifdef CONFIG_USER_ONLY
    /*
     * WFI in the user-mode emulator is technically permitted but not
     * something any real-world code would do. AArch64 Linux kernels
     * trap it via SCTRL_EL1.nTWI and make it an (expensive) NOP;
     * AArch32 kernels don't trap it so it will delay a bit.
     * For QEMU, make it NOP here, because trying to raise EXCP_HLT
     * would trigger an abort.
     */
    return;
#else
    CPUState *cs = env_cpu(env);
    uint32_t excp;
    int target_el = check_wfx_trap(env, false, &excp);

    /* A debugger single-step must return control after the WFI instruction;
     * otherwise the halt path waits for an interrupt before the step can be
     * reported.  The delayed PSP2 MTTCG prefix uses this same architectural
     * single-step exit to hand turns between the four cores. */
    if (cpu_single_stepping(cs)) {
        return;
    }

    if (cpu_has_work(cs)) {
        /* Don't bother to go into our "low power state" if
         * we would just wake up immediately.
         */
        return;
    }

    if (target_el) {
        if (env->aarch64) {
            env->pc -= insn_len;
        } else {
            env->regs[15] -= insn_len;
        }

        raise_exception(env, excp, syn_wfx(1, 0xe, 0, false, WFI, insn_len == 2),
                        target_el);
    }

    env->halt_reason = HALT_WFI;
    cs->exception_index = EXCP_HLT;
    cs->halted = 1;
    cpu_loop_exit(cs);
#endif
}

void HELPER(wfit)(CPUARMState *env, uint32_t rd)
{
#ifdef CONFIG_USER_ONLY
    /*
     * WFI in the user-mode emulator is technically permitted but not
     * something any real-world code would do. AArch64 Linux kernels
     * trap it via SCTRL_EL1.nTWI and make it an (expensive) NOP;
     * AArch32 kernels don't trap it so it will delay a bit.
     * For QEMU, make it NOP here, because trying to raise EXCP_HLT
     * would trigger an abort.
     */
    return;
#else
    ARMCPU *cpu = env_archcpu(env);
    CPUState *cs = env_cpu(env);
    uint32_t excp;
    int target_el = check_wfx_trap(env, false, &excp);
    /* The WFIT should time out when CNTVCT_EL0 >= the specified value. */
    uint64_t cntval = gt_get_countervalue(env);
    uint64_t timeout = env->xregs[rd];
    /*
     * We want the value that we would get if we read CNTVCT_EL0 from
     * the current exception level, so the direct_access offset, not
     * the indirect_access one. Compare the pseudocode LocalTimeoutEvent(),
     * which calls VirtualCounterTimer().
     */
    uint64_t offset = gt_direct_access_timer_offset(env, GTIMER_VIRT);
    uint64_t cntvct = cntval - offset;
    uint64_t nexttick;

    if (cpu_has_work(cs) || cntvct >= timeout) {
        /*
         * Don't bother to go into our "low power state" if
         * we would just wake up immediately.
         */
        return;
    }

    if (target_el) {
        env->pc -= 4;
        raise_exception(env, excp, syn_wfx(1, 0xe, rd, true, WFIT, false), target_el);
    }

    if (uadd64_overflow(timeout, offset, &nexttick)) {
        nexttick = UINT64_MAX;
    }
    if (nexttick > INT64_MAX / gt_cntfrq_period_ns(cpu)) {
        /*
         * If the timeout is too long for the signed 64-bit range
         * of a QEMUTimer, let it expire early.
         */
        timer_mod_ns(cpu->wfxt_timer, INT64_MAX);
    } else {
        timer_mod(cpu->wfxt_timer, nexttick);
    }
    env->halt_reason = HALT_WFI;
    cs->exception_index = EXCP_HLT;
    cs->halted = 1;
    cpu_loop_exit(cs);
#endif
}

#ifndef CONFIG_USER_ONLY
/*
 * The SEV progress rule (translator.c counts the blocks).  On hardware every core runs all the time, so a core waiting in WFE
 * reads what an SEV's sender published within a few cycles, long before the
 * sender can take it back.  Under MTTCG a waiter's host thread can be off the CPU
 * for milliseconds, and the corelock barrier's leader resets the count, SEVs, and
 * decrements it again at the next barrier a dozen instructions later: a follower
 * that has not seen the reset by then waits for good.
 *
 * What takes a published value back is the sender's next atomic update, the
 * barrier's decrement or the relock of a spinlock just released, and every one of
 * those starts with an exclusive load.  So an SEV records each peer's block
 * count, and the sender's next LDREX waits until every other running core has
 * entered PSP2_SEV_PROGRESS_TBS more blocks: enough for a spinning WFE to see its
 * event and reload what it waits on (the in-flight block, then the WFE's own).
 * The SEV itself goes on at once, since its sender often has a value of its own
 * to read next (the barrier's followers read the count straight after theirs).
 * The rule is about progress, not time: with the peers' threads on the CPU it
 * costs microseconds; with one off, the sender waits for it, as the hardware's
 * lockstep would.
 *
 * A peer does not count while it is stopping or stopped, halted other than in a
 * WFE the SEV woke (an SEV sets every event register but wakes only WFE
 * sleepers), or itself waiting here (two cores would wait on each other, and a
 * core at an LDREX has already made the reads before it).  A peer between two
 * cpu_exec() calls does count: that is where a preempted vCPU thread often is.
 * When an exclusive section (has_waiter; broadcast TLB maintenance is one) or a
 * VM stop waits for the sender to leave cpu_exec(), or serialized turns begin,
 * the sender leaves the block with its PC on the LDREX and waits on from the same
 * SEV when it runs the LDREX again.  The serialized prefix takes turns, so the
 * rule stays off while it runs.  After PSP2_SEV_PROGRESS_GIVE_UP_NS the sender
 * goes on and says so.
 */
#define PSP2_SEV_PROGRESS_TBS 8
#define PSP2_SEV_PROGRESS_GIVE_UP_NS 100000000LL
static uint32_t psp2_sev_start[PSP2_SEV_CPUS][PSP2_SEV_CPUS];
static bool psp2_sev_waiting[PSP2_SEV_CPUS];
static uint64_t psp2_sev_progress_gave_up;

static bool psp2_sev_progress(CPUState *self)
{
    return psp2_tb_progress_enabled() && qemu_tcg_mttcg_enabled() &&
           self->cpu_index < current_machine->smp.cpus && self->cpu_index < PSP2_SEV_CPUS &&
           !psp2_mttcg_prefix_active();
}

/* The SEV: record where each peer is. */
static void psp2_sev_progress_mark(CPUState *self)
{
    unsigned me = self->cpu_index;
    CPUState *cs;

    CPU_FOREACH(cs) {
        if (cs->cpu_index < PSP2_SEV_CPUS) {
            psp2_sev_start[me][cs->cpu_index] = qatomic_read(&cs->neg.tb_progress);
        }
    }
    self->neg.sev_pending = 1;
}

/* The sender's next LDREX: wait for the peers to get past the event. */
void HELPER(psp2_sev_settle)(CPUARMState *env)
{
    CPUState *self = env_cpu(env), *cs;
    unsigned me = self->cpu_index, cpus = current_machine->smp.cpus, spins = 0;
    bool pending[PSP2_SEV_CPUS] = { false };
    bool retry = false;
    int64_t began = 0;

    self->neg.sev_pending = 0;
    if (!psp2_sev_progress(self)) {
        return;
    }
    qatomic_set(&psp2_sev_waiting[me], true);
    smp_mb();
    CPU_FOREACH(cs) {
        pending[cs->cpu_index % PSP2_SEV_CPUS] = cs != self && cs->cpu_index < cpus &&
                                                 cs->cpu_index < PSP2_SEV_CPUS;
    }
    for (;;) {
        bool left = false;

        CPU_FOREACH(cs) {
            unsigned i = cs->cpu_index;

            if (i >= PSP2_SEV_CPUS || !pending[i]) {
                continue;
            }
            if ((qatomic_read(&cs->halted) &&
                 (cpu_env(cs)->halt_reason != HALT_WFE ||
                  !qatomic_read(&cpu_env(cs)->event_register))) ||
                qatomic_read(&cs->stop) || qatomic_read(&cs->stopped) ||
                qatomic_read(&psp2_sev_waiting[i]) ||
                qatomic_read(&cs->neg.tb_progress) - psp2_sev_start[me][i] >=
                PSP2_SEV_PROGRESS_TBS) {
                pending[i] = false;
            } else {
                left = true;
            }
        }
        if (!left) {
            break;
        }
        /*
         * An exclusive section or a VM stop waits for this core to leave
         * cpu_exec(), or serialized turns begin: leave the block, and come back
         * to this LDREX.
         */
        if (qatomic_read(&self->has_waiter) || qatomic_read(&self->stop) ||
            psp2_mttcg_prefix_active() || !psp2_tb_progress_enabled()) {
            retry = true;
            break;
        }
        if (++spins < 2000) {
            cpu_relax();
            continue;
        }
        /*
         * A peer's thread is off the CPU: let it have this one.  A sleep, not
         * sched_yield(), which on a busy host gives up a whole timeslice.
         */
        if (!began) {
            began = psp2_clock_ns(CLOCK_MONOTONIC);
        } else if (psp2_clock_ns(CLOCK_MONOTONIC) - began > PSP2_SEV_PROGRESS_GIVE_UP_NS) {
            uint64_t n = qatomic_fetch_inc(&psp2_sev_progress_gave_up) + 1;

            if (n <= 4 || !(n & (n - 1))) {
                fprintf(stderr, "psp2.sev: cpu%u went on after 100 ms without its peers' "
                        "progress (%" PRIu64 " so far)\n", me, n);
            }
            break;
        }
        g_usleep(10);
    }
    qatomic_set(&psp2_sev_waiting[me], false);
    if (retry) {
        /* The wait goes on from the same SEV when the LDREX runs again. */
        self->neg.sev_pending = 1;
        cpu_loop_exit_restore(self, GETPC());
    }
}
#endif

/* Single-thread TCG uses instruction-counted round-robin scheduling. */
void HELPER(sev)(CPUARMState *env)
{
    CPUState *self = env_cpu(env);
    CPUState *cs;

    CPU_FOREACH(cs) {
        qatomic_set(&ARM_CPU(cs)->env.event_register, true);
        if (cs == self || qemu_cpu_is_self(cs)) {
            /* RR peers run on this host thread when their instruction turn starts. */
            continue;
        }
        /* Publish before testing halted. A sleeping peer's condition-variable
         * notification must be serialized with its work check under the BQL.
         * A running peer reads the event register at its next WFE, and a WFE
         * that halts publishes halted before that work check, so it needs no
         * kick. Kicking it would only force it out of its TB chain and through
         * the BQL, which the kernel's SEV-heavy spinlocks turn into most of
         * the vCPU exits. A core halted in WFI waits for an interrupt, which
         * an event does not deliver, so it needs no kick either.
         */
        smp_mb();
        if (!qatomic_read(&cs->halted) ||
            ARM_CPU(cs)->env.halt_reason != HALT_WFE) {
            continue;
        }
        if (!bql_locked()) {
            bql_lock();
            qemu_cpu_kick(cs);
            bql_unlock();
        } else {
            qemu_cpu_kick(cs);
        }
    }
#ifndef CONFIG_USER_ONLY
    psp2_wfe_wake(self);
    if (psp2_sev_progress(self)) {
        psp2_sev_progress_mark(self);
    }
#endif
}

#ifndef CONFIG_USER_ONLY
/*
 * Event Stream events don't do anything apart from wake up sleeping
 * cores. These helpers calculate the next event stream event time so
 * the WFE helper can decide when its next wake up tick will be.
 */
static int64_t gt_recalc_one_evt(CPUARMState *env, uint32_t control, uint64_t offset)
{
    ARMCPU *cpu = env_archcpu(env);
    bool evnten = FIELD_EX32(control, CNTxCTL, EVNTEN);

    if (evnten) {
        int evnti = FIELD_EX32(control, CNTxCTL, EVNTI);
        bool evntis = FIELD_EX32(control, CNTxCTL, EVNTIS);
        bool evntdir = FIELD_EX32(control, CNTxCTL, EVNTDIR);
        /*
         * To figure out when the next event timer should fire we need
         * to calculate which bit of the counter we want to flip and
         * which transition counts.
         *
         * So we calculate 1 << bit - current lower bits and then add
         * 1 << bit if the bit needs to flip twice to meet evntdir
         */
        int bit = evntis ? evnti + 8 : evnti;
        uint64_t count = gt_get_countervalue(env) - offset;
        uint64_t target_bit = BIT_ULL(bit);
        uint64_t lower_bits = MAKE_64BIT_MASK(0, bit - 1);
        uint64_t next_tick = target_bit - (count & lower_bits);
        uint64_t abstick;

        /* do we need to bit flip twice? */
        if (((count & target_bit) != 0) ^ evntdir) {
            next_tick += target_bit;
        }

        /*
         * Note that the desired next expiry time might be beyond the
         * signed-64-bit range of a QEMUTimer -- in this case we just
         * set the timer for as far in the future as possible. When the
         * timer expires we will reset the timer for any remaining period.
         */
        if (uadd64_overflow(next_tick, offset, &abstick)) {
            abstick = UINT64_MAX;
        }
        if (abstick > INT64_MAX / gt_cntfrq_period_ns(cpu)) {
            return INT64_MAX;
        } else {
            return abstick;
        }
    }

    return -1;
}

/*
 * Calculate the next event stream time and return it. Returns -1 if
 * no event streams are enabled. It is up to the WFE helpers to decide
 * on the next time.
 */
static int64_t gt_calc_next_event_stream(CPUARMState *env)
{
    ARMCPU *cpu = env_archcpu(env);
    uint64_t hcr = arm_hcr_el2_eff(env);
    int64_t next_time = -1;
    uint64_t offset;

    /* Unless we are missing EL2 this can generate events */
    if (arm_feature(env, ARM_FEATURE_EL2)) {
        offset = gt_direct_access_timer_offset(env, GTIMER_PHYS);
        next_time = gt_recalc_one_evt(env, env->cp15.cnthctl_el2, offset);
    }

    /* Event stream events from virtual counter enabled? */
    if (!cpu_isar_feature(aa64_vh, cpu) ||
        !((hcr & (HCR_E2H | HCR_TGE)) == (HCR_E2H | HCR_TGE))) {
        int64_t next_virt_time;
        offset = gt_direct_access_timer_offset(env, GTIMER_VIRT);
        next_virt_time = gt_recalc_one_evt(env, env->cp15.c14_cntkctl, offset);

        /* is this earlier than the next physical event? */
        if (next_virt_time > 0) {
            if (next_time < 0 || next_virt_time < next_time) {
                next_time = next_virt_time;
            }
        }
    }

    return next_time;
}
#endif

void HELPER(wfe)(CPUARMState *env, uint32_t insn_len)
{
#ifdef CONFIG_USER_ONLY
    /*
     * WFE in the user-mode emulator is a NOP. Real-world user-mode code
     * shouldn't execute WFE, but if it does, we make it a NOP rather than
     * aborting when we try to raise EXCP_HLT.
     */
    return;
#else
    /*
     * WFE (Wait For Event) is a hint instruction.
     *
     * 1. Check the Event Register (set by SEV or SEVONPEND).
     * 2. If set, clear it and continue (consume the event).
     */
    CPUState *cs = env_cpu(env);
    ARMCPU *cpu = env_archcpu(env);
    uint32_t excp;
    int target_el;

    if (cs->cpu_index < PSP2_SEV_CPUS) {
        qatomic_set(&psp2_wfe_wait[cs->cpu_index].rewound, false);
    }
    if (qatomic_xchg(&env->event_register, false)) {
        /* The event ends the wait: the next WFE here starts a new one. */
        if (cs->cpu_index < PSP2_SEV_CPUS) {
            psp2_wfe_wait[cs->cpu_index].last = 0;
        }
        return;
    }

    if (psp2_wfe_spins(cs)) {
        psp2_wfe_spin(cs, env, insn_len);
        return;
    }

    /* We might sleep, so now we check to see if we should trap */
    target_el = check_wfx_trap(env, true, &excp);
    if (target_el) {
        if (env->aarch64) {
            env->pc -= insn_len;
        } else {
            env->regs[15] -= insn_len;
        }
        raise_exception(env, excp, syn_wfx(1, 0xe, 0, false, WFE, insn_len == 2),
                        target_el);
    }

    /*
     * If the CPU has entered the exclusive region we could sleep
     * until the global monitor moves from Exclusive to Open Access.
     * However it would be expensive for QEMU to fully model the
     * global monitor and not doing so would potentially trigger
     * deadlocks in WFE enabled locking code. However as WFE is a hint
     * instruction the architecture allows for the PE to leave
     * low-power state for any reason. QEMU chooses to treat being in
     * an exclusive region as such and return directly.
     */
    if (env->exclusive_addr != -1) {
        return;
    }

    /* For A-profile we also can be woken by the event stream */
    if (cpu->wfxt_timer) {
        int64_t next_event = gt_calc_next_event_stream(env);
        if (next_event > 0) {
            timer_mod(cpu->wfxt_timer, next_event);
        }
    }

    env->halt_reason = HALT_WFE;
    cs->exception_index = EXCP_HLT;
    cs->halted = 1;
    cpu_loop_exit(cs);
#endif
}

void HELPER(wfet)(CPUARMState *env, uint32_t rd)
{
#ifdef CONFIG_USER_ONLY
    /*
     * As for WFIT make it NOP here, because trying to raise EXCP_HLT
     * would trigger an abort.
     */
    return;
#else
    CPUState *cs = env_cpu(env);
    uint32_t excp;
    int target_el;
    ARMCPU *cpu;
    uint64_t cntval, timeout, offset, cntvct, nexttick;
    int64_t next_event;

    /*
     * As for WFE if the event register is already set we can consume
     * the event and return immediately.
     */
    if (qatomic_xchg(&env->event_register, false)) {
        return;
    }

    /*
     * Don't bother to go into our "low power state" if
     * we would just wake up immediately.
     *
     * We want the value that we would get if we read CNTVCT_EL0 from
     * the current exception level, so the direct_access offset, not
     * the indirect_access one. Compare the pseudocode LocalTimeoutEvent(),
     * which calls VirtualCounterTimer().
     */
    cntval = gt_get_countervalue(env);
    offset = gt_direct_access_timer_offset(env, GTIMER_VIRT);
    cntvct = cntval - offset;
    timeout = env->xregs[rd];
    if (cpu_has_work(cs) || cntvct >= timeout) {
        return;
    }

    /* We might sleep, so now we check to see if we should trap */
    target_el = check_wfx_trap(env, true, &excp);
    if (target_el) {
        env->pc -= 4;
        raise_exception(env, excp, syn_wfx(1, 0xe, rd, true, WFET, false), target_el);
    }

    /*
     * If the CPU has entered the exclusive region we could sleep
     * until the global monitor moves from Exclusive to Open Access.
     * However it would be expensive for QEMU to fully model the
     * global monitor and not doing so would potentially trigger
     * deadlocks in WFE enabled locking code. However as WFE is a hint
     * instruction the architecture allows for the PE to leave
     * low-power state for any reason. QEMU chooses to treat being in
     * an exclusive region as such and return directly.
     */
    if (env->exclusive_addr != -1) {
        return;
    }

    /*
     * Finally work out if the timeout or event stream will kick in
     * earlier.
     *
     * The WFET should time out when CNTVCT_EL0 >= the specified value.
     */
    cpu = env_archcpu(env);
    if (uadd64_overflow(timeout, offset, &nexttick)) {
        nexttick = UINT64_MAX;
    }
    if (nexttick > INT64_MAX / gt_cntfrq_period_ns(cpu)) {
        nexttick = INT64_MAX;
    }

    next_event = gt_calc_next_event_stream(env);
    if (next_event > 0 && next_event < nexttick) {
        timer_mod(cpu->wfxt_timer, next_event);
    } else {
        if (nexttick == INT64_MAX) {
            timer_mod_ns(cpu->wfxt_timer, INT64_MAX);
        } else {
            timer_mod(cpu->wfxt_timer, nexttick);
        }
    }

    env->halt_reason = HALT_WFE;
    cs->exception_index = EXCP_HLT;
    cs->halted = 1;
    cpu_loop_exit(cs);
#endif
}

void HELPER(yield)(CPUARMState *env)
{
    CPUState *cs = env_cpu(env);

    /* This is a non-trappable hint instruction that generally indicates
     * that the guest is currently busy-looping. Yield control back to the
     * top level loop so that a more deserving VCPU has a chance to run.
     */
    cs->exception_index = EXCP_YIELD;
    cpu_loop_exit(cs);
}

/* Raise an internal-to-QEMU exception. This is limited to only
 * those EXCP values which are special cases for QEMU to interrupt
 * execution and not to be used for exceptions which are passed to
 * the guest (those must all have syndrome information and thus should
 * use exception_with_syndrome*).
 */
void HELPER(exception_internal)(CPUARMState *env, uint32_t excp)
{
    CPUState *cs = env_cpu(env);

    assert(excp_is_internal(excp));
    cs->exception_index = excp;
    cpu_loop_exit(cs);
}

/* Raise an exception with the specified syndrome register value */
void HELPER(exception_with_syndrome_el)(CPUARMState *env, uint32_t excp,
                                        uint32_t syndrome, uint32_t target_el)
{
    raise_exception(env, excp, syndrome, target_el);
}

/*
 * Raise an exception with the specified syndrome register value
 * to the default target el.
 */
void HELPER(exception_with_syndrome)(CPUARMState *env, uint32_t excp,
                                     uint32_t syndrome)
{
    raise_exception(env, excp, syndrome, exception_target_el(env));
}

uint32_t HELPER(cpsr_read)(CPUARMState *env)
{
    return cpsr_read(env) & ~CPSR_EXEC;
}

void HELPER(cpsr_write)(CPUARMState *env, uint32_t val, uint32_t mask)
{
    cpsr_write(env, val, mask, CPSRWriteByInstr);
    /* TODO: Not all cpsr bits are relevant to hflags.  */
    arm_rebuild_hflags(env);
}

/* Write the CPSR for a 32-bit exception return */
void HELPER(cpsr_write_eret)(CPUARMState *env, uint32_t val)
{
    uint32_t mask;
    bool hooks = !arm_el_change_hooks_idle(env_archcpu(env));

    if (hooks) {
        bql_lock();
        arm_call_pre_el_change_hook(env_archcpu(env));
        bql_unlock();
    }

    mask = aarch32_cpsr_valid_mask(env->features, &env_archcpu(env)->isar);
    cpsr_write(env, val, mask, CPSRWriteExceptionReturn);
#ifndef CONFIG_USER_ONLY
    /* A core's first entry to the non-secure world: see psp2_mttcg_hold_until_ns(). */
    if (psp2_tcg_rules_enabled()) {
        CPUState *cs = env_cpu(env);

        if (cs->cpu_index < PSP2_SEV_CPUS && !arm_is_secure(env) &&
            !qatomic_read(&psp2_entered_ns[cs->cpu_index])) {
            uint32_t pc = env->regs[15];

            qatomic_set(&psp2_entered_ns_spad[cs->cpu_index],
                        pc < 0x8000 || (pc >= 0x1f000000 && pc < 0x1f008000));
            qatomic_set(&psp2_entered_ns[cs->cpu_index], true);
            if (!psp2_mttcg_all_entered_ns()) {
                psp2_mttcg_hold_until_ns();
            }
        }
    }
#endif

    /* Generated code has already stored the new PC value, but
     * without masking out its low bits, because which bits need
     * masking depends on whether we're returning to Thumb or ARM
     * state. Do the masking now.
     */
    env->regs[15] &= (env->thumb ? ~1 : ~3);
    arm_rebuild_hflags(env);

    if (hooks) {
        bql_lock();
        arm_call_el_change_hook(env_archcpu(env));
        bql_unlock();
    }
}

/* Access to user mode registers from privileged modes.  */
uint32_t HELPER(get_user_reg)(CPUARMState *env, uint32_t regno)
{
    uint32_t val;

    if (regno == 13) {
        val = env->banked_r13[BANK_USRSYS];
    } else if (regno == 14) {
        val = env->banked_r14[BANK_USRSYS];
    } else if (regno >= 8
               && (env->uncached_cpsr & 0x1f) == ARM_CPU_MODE_FIQ) {
        val = env->usr_regs[regno - 8];
    } else {
        val = env->regs[regno];
    }
    return val;
}

void HELPER(set_user_reg)(CPUARMState *env, uint32_t regno, uint32_t val)
{
    if (regno == 13) {
        env->banked_r13[BANK_USRSYS] = val;
    } else if (regno == 14) {
        env->banked_r14[BANK_USRSYS] = val;
    } else if (regno >= 8
               && (env->uncached_cpsr & 0x1f) == ARM_CPU_MODE_FIQ) {
        env->usr_regs[regno - 8] = val;
    } else {
        env->regs[regno] = val;
    }
}

void HELPER(set_r13_banked)(CPUARMState *env, uint32_t mode, uint32_t val)
{
    if ((env->uncached_cpsr & CPSR_M) == mode) {
        env->regs[13] = val;
    } else {
        env->banked_r13[bank_number(mode)] = val;
    }
}

uint32_t HELPER(get_r13_banked)(CPUARMState *env, uint32_t mode)
{
    if ((env->uncached_cpsr & CPSR_M) == ARM_CPU_MODE_SYS) {
        /* SRS instruction is UNPREDICTABLE from System mode; we UNDEF.
         * Other UNPREDICTABLE and UNDEF cases were caught at translate time.
         */
        raise_exception(env, EXCP_UDEF, syn_uncategorized(),
                        exception_target_el(env));
    }

    if ((env->uncached_cpsr & CPSR_M) == mode) {
        return env->regs[13];
    } else {
        return env->banked_r13[bank_number(mode)];
    }
}

static void msr_mrs_banked_exc_checks(CPUARMState *env, uint32_t tgtmode,
                                      uint32_t regno)
{
    /* Raise an exception if the requested access is one of the UNPREDICTABLE
     * cases; otherwise return. This broadly corresponds to the pseudocode
     * BankedRegisterAccessValid() and SPSRAccessValid(),
     * except that we have already handled some cases at translate time.
     */
    int curmode = env->uncached_cpsr & CPSR_M;

    if (tgtmode == ARM_CPU_MODE_HYP) {
        /*
         * Handle Hyp target regs first because some are special cases
         * which don't want the usual "not accessible from tgtmode" check.
         */
        switch (regno) {
        case 16 ... 17: /* ELR_Hyp, SPSR_Hyp */
            if (curmode != ARM_CPU_MODE_HYP && curmode != ARM_CPU_MODE_MON) {
                goto undef;
            }
            break;
        case 13:
            if (curmode != ARM_CPU_MODE_MON) {
                goto undef;
            }
            break;
        default:
            g_assert_not_reached();
        }
        return;
    }

    if (curmode == tgtmode) {
        goto undef;
    }

    if (tgtmode == ARM_CPU_MODE_USR) {
        switch (regno) {
        case 8 ... 12:
            if (curmode != ARM_CPU_MODE_FIQ) {
                goto undef;
            }
            break;
        case 13:
            if (curmode == ARM_CPU_MODE_SYS) {
                goto undef;
            }
            break;
        case 14:
            if (curmode == ARM_CPU_MODE_HYP || curmode == ARM_CPU_MODE_SYS) {
                goto undef;
            }
            break;
        default:
            break;
        }
    }

    return;

undef:
    raise_exception(env, EXCP_UDEF, syn_uncategorized(),
                    exception_target_el(env));
}

void HELPER(msr_banked)(CPUARMState *env, uint32_t value, uint32_t tgtmode,
                        uint32_t regno)
{
    msr_mrs_banked_exc_checks(env, tgtmode, regno);

    switch (regno) {
    case 16: /* SPSRs */
        if (tgtmode == (env->uncached_cpsr & CPSR_M)) {
            /* Only happens for SPSR_Hyp access in Hyp mode */
            env->spsr = value;
        } else {
            env->banked_spsr[bank_number(tgtmode)] = value;
        }
        break;
    case 17: /* ELR_Hyp */
        env->elr_el[2] = value;
        break;
    case 13:
        env->banked_r13[bank_number(tgtmode)] = value;
        break;
    case 14:
        env->banked_r14[r14_bank_number(tgtmode)] = value;
        break;
    case 8 ... 12:
        switch (tgtmode) {
        case ARM_CPU_MODE_USR:
            env->usr_regs[regno - 8] = value;
            break;
        case ARM_CPU_MODE_FIQ:
            env->fiq_regs[regno - 8] = value;
            break;
        default:
            g_assert_not_reached();
        }
        break;
    default:
        g_assert_not_reached();
    }
}

uint32_t HELPER(mrs_banked)(CPUARMState *env, uint32_t tgtmode, uint32_t regno)
{
    msr_mrs_banked_exc_checks(env, tgtmode, regno);

    switch (regno) {
    case 16: /* SPSRs */
        if (tgtmode == (env->uncached_cpsr & CPSR_M)) {
            /* Only happens for SPSR_Hyp access in Hyp mode */
            return env->spsr;
        } else {
            return env->banked_spsr[bank_number(tgtmode)];
        }
    case 17: /* ELR_Hyp */
        return env->elr_el[2];
    case 13:
        return env->banked_r13[bank_number(tgtmode)];
    case 14:
        return env->banked_r14[r14_bank_number(tgtmode)];
    case 8 ... 12:
        switch (tgtmode) {
        case ARM_CPU_MODE_USR:
            return env->usr_regs[regno - 8];
        case ARM_CPU_MODE_FIQ:
            return env->fiq_regs[regno - 8];
        default:
            g_assert_not_reached();
        }
    default:
        g_assert_not_reached();
    }
}

const void *HELPER(access_check_cp_reg)(CPUARMState *env, uint32_t key,
                                        uint32_t syndrome, uint32_t isread)
{
    ARMCPU *cpu = env_archcpu(env);
    const ARMCPRegInfo *ri = get_arm_cp_reginfo(cpu->cp_regs, key);
    CPAccessResult res = CP_ACCESS_OK;
    int target_el;
    uint32_t excp;

    assert(ri != NULL);

    if (ri->accessfn) {
        res = ri->accessfn(env, ri, isread);
    }

    /*
     * If the access function indicates a trap from EL0 to EL1 then
     * that always takes priority over the HSTR_EL2 trap. (If it indicates
     * a trap to EL3, then the HSTR_EL2 trap takes priority; if it indicates
     * a trap to EL2, then the syndrome is the same either way so we don't
     * care whether technically the architecture says that HSTR_EL2 trap or
     * the other trap takes priority. So we take the "check HSTR_EL2" path
     * for all of those cases.)
     */
    if (res != CP_ACCESS_OK && ((res & CP_ACCESS_EL_MASK) < 2) &&
        arm_current_el(env) == 0) {
        goto fail;
    }

    /*
     * HSTR_EL2 traps from EL1 are checked earlier, in generated code;
     * we only need to check here for traps from EL0.
     */
    if (!is_a64(env) && arm_current_el(env) == 0 && ri->cp == 15 &&
        arm_is_el2_enabled(env) &&
        (arm_hcr_el2_eff(env) & (HCR_E2H | HCR_TGE)) != (HCR_E2H | HCR_TGE)) {
        uint32_t mask = 1 << ri->crn;

        if (ri->type & ARM_CP_64BIT) {
            mask = 1 << ri->crm;
        }

        /* T4 and T14 are RES0 */
        mask &= ~((1 << 4) | (1 << 14));

        if (env->cp15.hstr_el2 & mask) {
            res = CP_ACCESS_TRAP_EL2;
            goto fail;
        }
    }

    /*
     * Fine-grained traps also are lower priority than undef-to-EL1,
     * higher priority than trap-to-EL3, and we don't care about priority
     * order with other EL2 traps because the syndrome value is the same.
     */
    if (arm_fgt_active(env, arm_current_el(env))) {
        uint64_t trapword = 0;
        unsigned int idx = FIELD_EX32(ri->fgt, FGT, IDX);
        unsigned int bitpos = FIELD_EX32(ri->fgt, FGT, BITPOS);
        bool rev = FIELD_EX32(ri->fgt, FGT, REV);
        bool nxs = FIELD_EX32(ri->fgt, FGT, NXS);
        bool trapbit;

        if (ri->fgt & FGT_EXEC) {
            assert(idx < ARRAY_SIZE(env->cp15.fgt_exec));
            trapword = env->cp15.fgt_exec[idx];
        } else if (isread && (ri->fgt & FGT_R)) {
            assert(idx < ARRAY_SIZE(env->cp15.fgt_read));
            trapword = env->cp15.fgt_read[idx];
        } else if (!isread && (ri->fgt & FGT_W)) {
            assert(idx < ARRAY_SIZE(env->cp15.fgt_write));
            trapword = env->cp15.fgt_write[idx];
        }

        if (nxs && (arm_hcrx_el2_eff(env) & HCRX_FGTNXS)) {
            /*
             * If HCRX_EL2.FGTnXS is 1 then the fine-grained trap for
             * TLBI maintenance insns does *not* apply to the nXS variant.
             */
            trapbit = 0;
        } else {
            trapbit = extract64(trapword, bitpos, 1);
        }
        if (trapbit != rev) {
            res = CP_ACCESS_TRAP_EL2;
            goto fail;
        }
    }

    if (likely(res == CP_ACCESS_OK)) {
        return ri;
    }

 fail:
    excp = EXCP_UDEF;
    switch (res) {
        /* CP_ACCESS_TRAP* traps are always direct to a specified EL */
    case CP_ACCESS_TRAP_EL3:
        /*
         * If EL3 is AArch32 then there's no syndrome register; the cases
         * where we would raise a SystemAccessTrap to AArch64 EL3 all become
         * raising a Monitor trap exception. (Because there's no visible
         * syndrome it doesn't matter what we pass to raise_exception().)
         */
        if (!arm_el_is_aa64(env, 3)) {
            excp = EXCP_MON_TRAP;
        }
        break;
    case CP_ACCESS_TRAP_EL2:
    case CP_ACCESS_TRAP_EL1:
        break;
    case CP_ACCESS_UNDEFINED:
        /* CP_ACCESS_UNDEFINED is never direct to a specified EL */
        if (cpu_isar_feature(aa64_ids, cpu) && isread &&
            arm_cpreg_in_idspace(ri)) {
            /*
             * FEAT_IDST says this should be reported as EC_SYSTEMREGISTERTRAP,
             * not EC_UNCATEGORIZED
             */
            break;
        }
        syndrome = syn_uncategorized();
        break;
    case CP_ACCESS_EXLOCK:
        /*
         * CP_ACCESS_EXLOCK is always directed to the current EL,
         * which is going to be the same as the usual target EL.
         */
        syndrome = syn_gcs_exlock();
        break;
    default:
        g_assert_not_reached();
    }

    target_el = res & CP_ACCESS_EL_MASK;
    switch (target_el) {
    case 0:
        target_el = exception_target_el(env);
        break;
    case 1:
        assert(arm_current_el(env) < 2);
        break;
    case 2:
        assert(arm_current_el(env) != 3);
        assert(arm_is_el2_enabled(env));
        break;
    case 3:
        assert(arm_feature(env, ARM_FEATURE_EL3));
        break;
    default:
        g_assert_not_reached();
    }

    raise_exception(env, excp, syndrome, target_el);
}

const void *HELPER(lookup_cp_reg)(CPUARMState *env, uint32_t key)
{
    ARMCPU *cpu = env_archcpu(env);
    const ARMCPRegInfo *ri = get_arm_cp_reginfo(cpu->cp_regs, key);

    assert(ri != NULL);
    return ri;
}

/*
 * Test for HCR_EL2.TIDCP at EL1.
 * Since implementation defined registers are rare, and within QEMU
 * most of them are no-op, do not waste HFLAGS space for this and
 * always use a helper.
 */
void HELPER(tidcp_el1)(CPUARMState *env, uint32_t syndrome)
{
    if (arm_hcr_el2_eff(env) & HCR_TIDCP) {
        raise_exception_ra(env, EXCP_UDEF, syndrome, 2, GETPC());
    }
}

/*
 * Similarly, for FEAT_TIDCP1 at EL0.
 * We have already checked for the presence of the feature.
 */
void HELPER(tidcp_el0)(CPUARMState *env, uint32_t syndrome)
{
    /* See arm_sctlr(), but we also need the sctlr el. */
    ARMMMUIdx mmu_idx = arm_mmu_idx_el(env, 0);
    int target_el;

    switch (mmu_idx) {
    case ARMMMUIdx_E20_0:
        target_el = 2;
        break;
    case ARMMMUIdx_E30_0:
        target_el = 3;
        break;
    default:
        target_el = 1;
        break;
    }

    /*
     * The bit is not valid unless the target el is aa64, but since the
     * bit test is simpler perform that first and check validity after.
     */
    if ((env->cp15.sctlr_el[target_el] & SCTLR_TIDCP)
        && arm_el_is_aa64(env, target_el)) {
        raise_exception_ra(env, EXCP_UDEF, syndrome, target_el, GETPC());
    }
}

/* An I/O coprocessor register; reads marked lockless run without the BQL. */
static uint64_t cp_reg_io(CPUARMState *env, const ARMCPRegInfo *ri,
                          bool write, uint64_t value)
{
    bool lock = write || !(ri->type & ARM_CP_IO_READ_LOCKLESS);

    if (lock) {
        bql_lock();
    }
    if (write) {
        ri->writefn(env, ri, value);
    } else {
        value = ri->readfn(env, ri);
    }
    if (lock) {
        bql_unlock();
    }
    return value;
}

void HELPER(set_cp_reg)(CPUARMState *env, const void *rip, uint32_t value)
{
    const ARMCPRegInfo *ri = rip;

    if (ri->type & ARM_CP_IO) {
        cp_reg_io(env, ri, true, value);
    } else {
        ri->writefn(env, ri, value);
    }
}

uint32_t HELPER(get_cp_reg)(CPUARMState *env, const void *rip)
{
    const ARMCPRegInfo *ri = rip;
    uint32_t res;

    if (ri->type & ARM_CP_IO) {
        res = cp_reg_io(env, ri, false, 0);
    } else {
        res = ri->readfn(env, ri);
    }

    return res;
}

void HELPER(set_cp_reg64)(CPUARMState *env, const void *rip, uint64_t value)
{
    const ARMCPRegInfo *ri = rip;

    if (ri->type & ARM_CP_IO) {
        cp_reg_io(env, ri, true, value);
    } else {
        ri->writefn(env, ri, value);
    }
}

uint64_t HELPER(get_cp_reg64)(CPUARMState *env, const void *rip)
{
    const ARMCPRegInfo *ri = rip;
    uint64_t res;

    if (ri->type & ARM_CP_IO) {
        res = cp_reg_io(env, ri, false, 0);
    } else {
        res = ri->readfn(env, ri);
    }

    return res;
}

void HELPER(pre_hvc)(CPUARMState *env)
{
    ARMCPU *cpu = env_archcpu(env);
    int cur_el = arm_current_el(env);
    /* FIXME: Use actual secure state.  */
    bool secure = false;
    bool undef;

    if (arm_is_psci_call(cpu, EXCP_HVC)) {
        /* If PSCI is enabled and this looks like a valid PSCI call then
         * that overrides the architecturally mandated HVC behaviour.
         */
        return;
    }

    if (!arm_feature(env, ARM_FEATURE_EL2)) {
        /* If EL2 doesn't exist, HVC always UNDEFs */
        undef = true;
    } else if (arm_feature(env, ARM_FEATURE_EL3)) {
        /* EL3.HCE has priority over EL2.HCD. */
        undef = !(env->cp15.scr_el3 & SCR_HCE);
    } else {
        undef = env->cp15.hcr_el2 & HCR_HCD;
    }

    /* In ARMv7 and ARMv8/AArch32, HVC is undef in secure state.
     * For ARMv8/AArch64, HVC is allowed in EL3.
     * Note that we've already trapped HVC from EL0 at translation
     * time.
     */
    if (secure && (!is_a64(env) || cur_el == 1)) {
        undef = true;
    }

    if (undef) {
        raise_exception(env, EXCP_UDEF, syn_uncategorized(),
                        exception_target_el(env));
    }
}

void HELPER(pre_smc)(CPUARMState *env, uint32_t syndrome)
{
    ARMCPU *cpu = env_archcpu(env);
    int cur_el = arm_current_el(env);
    bool secure = arm_is_secure(env);
    bool smd_flag = env->cp15.scr_el3 & SCR_SMD;

    /*
     * SMC behaviour is summarized in the following table.
     * This helper handles the "Trap to EL2" and "Undef insn" cases.
     * The "Trap to EL3" and "PSCI call" cases are handled in the exception
     * helper.
     *
     *  -> ARM_FEATURE_EL3 and !SMD
     *                           HCR_TSC && NS EL1   !HCR_TSC || !NS EL1
     *
     *  Conduit SMC, valid call  Trap to EL2         PSCI Call
     *  Conduit SMC, inval call  Trap to EL2         Trap to EL3
     *  Conduit not SMC          Trap to EL2         Trap to EL3
     *
     *
     *  -> ARM_FEATURE_EL3 and SMD
     *                           HCR_TSC && NS EL1   !HCR_TSC || !NS EL1
     *
     *  Conduit SMC, valid call  Trap to EL2         PSCI Call
     *  Conduit SMC, inval call  Trap to EL2         Undef insn
     *  Conduit not SMC          Trap to EL2         Undef insn
     *
     *
     *  -> !ARM_FEATURE_EL3
     *                           HCR_TSC && NS EL1   !HCR_TSC || !NS EL1
     *
     *  Conduit SMC, valid call  Trap to EL2         PSCI Call
     *  Conduit SMC, inval call  Trap to EL2         Undef insn
     *  Conduit not SMC          Undef or trap[1]    Undef insn
     *
     * [1] In this case:
     *  - if HCR_EL2.NV == 1 we must trap to EL2
     *  - if HCR_EL2.NV == 0 then newer architecture revisions permit
     *    AArch64 (but not AArch32) to trap to EL2 as an IMPDEF choice
     *  - otherwise we must UNDEF
     * We take the IMPDEF choice to always UNDEF if HCR_EL2.NV == 0.
     */

    /* On ARMv8 with EL3 AArch64, SMD applies to both S and NS state.
     * On ARMv8 with EL3 AArch32, or ARMv7 with the Virtualization
     *  extensions, SMD only applies to NS state.
     * On ARMv7 without the Virtualization extensions, the SMD bit
     * doesn't exist, but we forbid the guest to set it to 1 in scr_write(),
     * so we need not special case this here.
     */
    bool smd = arm_feature(env, ARM_FEATURE_AARCH64) ? smd_flag
                                                     : smd_flag && !secure;

    if (!arm_feature(env, ARM_FEATURE_EL3) &&
        !(arm_hcr_el2_eff(env) & HCR_NV) &&
        cpu->psci_conduit != QEMU_PSCI_CONDUIT_SMC) {
        /*
         * If we have no EL3 then traditionally SMC always UNDEFs and can't be
         * trapped to EL2. For nested virtualization, SMC can be trapped to
         * the outer hypervisor. PSCI-via-SMC is a sort of ersatz EL3
         * firmware within QEMU, and we want an EL2 guest to be able
         * to forbid its EL1 from making PSCI calls into QEMU's
         * "firmware" via HCR.TSC, so for these purposes treat
         * PSCI-via-SMC as implying an EL3.
         * This handles the very last line of the previous table.
         */
        raise_exception(env, EXCP_UDEF, syn_uncategorized(),
                        exception_target_el(env));
    }

    if (cur_el == 1 && (arm_hcr_el2_eff(env) & HCR_TSC)) {
        /* In NS EL1, HCR controlled routing to EL2 has priority over SMD.
         * We also want an EL2 guest to be able to forbid its EL1 from
         * making PSCI calls into QEMU's "firmware" via HCR.TSC.
         * This handles all the "Trap to EL2" cases of the previous table.
         */
        raise_exception(env, EXCP_HYP_TRAP, syndrome, 2);
    }

    /* Catch the two remaining "Undef insn" cases of the previous table:
     *    - PSCI conduit is SMC but we don't have a valid PCSI call,
     *    - We don't have EL3 or SMD is set.
     */
    if (!arm_is_psci_call(cpu, EXCP_SMC) &&
        (smd || !arm_feature(env, ARM_FEATURE_EL3))) {
        raise_exception(env, EXCP_UDEF, syn_uncategorized(),
                        exception_target_el(env));
    }
}

/* ??? Flag setting arithmetic is awkward because we need to do comparisons.
   The only way to do that in TCG is a conditional branch, which clobbers
   all our temporaries.  For now implement these as helper functions.  */

/* Similarly for variable shift instructions.  */

uint32_t HELPER(shl_cc)(CPUARMState *env, uint32_t x, uint32_t i)
{
    int shift = i & 0xff;
    if (shift >= 32) {
        if (shift == 32)
            env->CF = x & 1;
        else
            env->CF = 0;
        return 0;
    } else if (shift != 0) {
        env->CF = (x >> (32 - shift)) & 1;
        return x << shift;
    }
    return x;
}

uint32_t HELPER(shr_cc)(CPUARMState *env, uint32_t x, uint32_t i)
{
    int shift = i & 0xff;
    if (shift >= 32) {
        if (shift == 32)
            env->CF = (x >> 31) & 1;
        else
            env->CF = 0;
        return 0;
    } else if (shift != 0) {
        env->CF = (x >> (shift - 1)) & 1;
        return x >> shift;
    }
    return x;
}

uint32_t HELPER(sar_cc)(CPUARMState *env, uint32_t x, uint32_t i)
{
    int shift = i & 0xff;
    if (shift >= 32) {
        env->CF = (x >> 31) & 1;
        return (int32_t)x >> 31;
    } else if (shift != 0) {
        env->CF = (x >> (shift - 1)) & 1;
        return (int32_t)x >> shift;
    }
    return x;
}

uint32_t HELPER(ror_cc)(CPUARMState *env, uint32_t x, uint32_t i)
{
    int shift1, shift;
    shift1 = i & 0xff;
    shift = shift1 & 0x1f;
    if (shift == 0) {
        if (shift1 != 0)
            env->CF = (x >> 31) & 1;
        return x;
    } else {
        env->CF = (x >> (shift - 1)) & 1;
        return ((uint32_t)x >> shift) | (x << (32 - shift));
    }
}

void HELPER(probe_access)(CPUARMState *env, vaddr ptr,
                          uint32_t access_type, uint32_t mmu_idx,
                          uint32_t size)
{
    uint32_t in_page = -((uint32_t)ptr | TARGET_PAGE_SIZE);
    uintptr_t ra = GETPC();

    if (likely(size <= in_page)) {
        probe_access(env, ptr, size, access_type, mmu_idx, ra);
    } else {
        probe_access(env, ptr, in_page, access_type, mmu_idx, ra);
        probe_access(env, ptr + in_page, size - in_page,
                     access_type, mmu_idx, ra);
    }
}

/*
 * This function corresponds to AArch64.vESBOperation().
 * Note that the AArch32 version is not functionally different.
 */
void HELPER(vesb)(CPUARMState *env)
{
    /*
     * The EL2Enabled() check is done inside arm_hcr_el2_eff,
     * and will return HCR_EL2.VSE == 0, so nothing happens.
     */
    uint64_t hcr = arm_hcr_el2_eff(env);
    bool enabled = !(hcr & HCR_TGE) && (hcr & HCR_AMO);
    bool pending = enabled && (hcr & HCR_VSE);
    bool masked  = (env->daif & PSTATE_A);

    /* If VSE pending and masked, defer the exception.  */
    if (pending && masked) {
        uint32_t syndrome;

        if (arm_el_is_aa64(env, 1)) {
            /* Copy across IDS and ISS from VSESR. */
            syndrome = env->cp15.vsesr_el2 & 0x1ffffff;
        } else {
            ARMMMUFaultInfo fi = { .type = ARMFault_AsyncExternal };

            if (extended_addresses_enabled(env)) {
                syndrome = arm_fi_to_lfsc(&fi);
            } else {
                syndrome = arm_fi_to_sfsc(&fi);
            }
            /* Copy across AET and ExT from VSESR. */
            syndrome |= env->cp15.vsesr_el2 & 0xd000;
        }

        /* Set VDISR_EL2.A along with the syndrome. */
        env->cp15.vdisr_el2 = syndrome | (1u << 31);

        /* Clear pending virtual SError */
        env->cp15.hcr_el2 &= ~HCR_VSE;
        cpu_reset_interrupt(env_cpu(env), CPU_INTERRUPT_VSERR);
    }
}

/*
 * LDREX/STREX as an exclusive monitor.  QEMU's STREX is a compare-and-swap on
 * the value LDREX saw, which misses a location that changed and changed back
 * between the two (A -> B -> A).  Lock-free lists written for real LL/SC rely
 * on that store failing: SceUlt's semaphores keep {count, waiter} in a pair
 * updated with LDREXD/STREXD, and the waiter records are reused at the same
 * addresses, so a stale STREXD there loses a wakeup and the waiting thread
 * sleeps forever (a game's job workers do).
 *
 * Each 8-byte granule hashes to a version that every successful STREX bumps
 * under the granule's lock; LDREX records the version and STREX fails when it
 * has moved on.  Plain stores still only count by value, and granules sharing
 * a version only cost a spurious failure, which the architecture allows.
 * Only the psp2 machine uses the monitor (psp2_tcg_rules_enable()).
 */
#define PSP2_LLSC_VERSIONS (1 << 16)
#define PSP2_LLSC_LOCKS (1 << 10)
#define PSP2_LLSC_CPUS 64

static uint32_t psp2_llsc_version[PSP2_LLSC_VERSIONS];
static QemuSpin psp2_llsc_lock[PSP2_LLSC_LOCKS];
static uint32_t psp2_llsc_seen[PSP2_LLSC_CPUS];
static gsize psp2_llsc_initialized;

bool psp2_llsc_enabled(void)
{
    if (!psp2_tcg_rules_enabled()) {
        return false;
    }
    if (g_once_init_enter(&psp2_llsc_initialized)) {
        for (int i = 0; i < PSP2_LLSC_LOCKS; i++) {
            qemu_spin_init(&psp2_llsc_lock[i]);
        }
        g_once_init_leave(&psp2_llsc_initialized, 1);
    }
    return true;
}

static unsigned psp2_llsc_granule(uint32_t addr)
{
    return (addr >> 3) & (PSP2_LLSC_VERSIONS - 1);
}

void HELPER(psp2_ldrex_mark)(CPUARMState *env, uint32_t addr)
{
    unsigned cpu = env_cpu(env)->cpu_index;

    if (cpu < PSP2_LLSC_CPUS) {
        psp2_llsc_seen[cpu] = qatomic_load_acquire(&psp2_llsc_version[psp2_llsc_granule(addr)]);
    }
}

uint32_t HELPER(psp2_strex)(CPUARMState *env, uint32_t addr, uint64_t newv,
                            uint32_t oi)
{
    unsigned cpu = env_cpu(env)->cpu_index, g = psp2_llsc_granule(addr);
    MemOp mop = get_memop(oi);
    unsigned size = memop_size(mop);
    uint64_t cmpv = env->exclusive_val, old;
    uintptr_t ra = GETPC();
    QemuSpin *lock = &psp2_llsc_lock[g & (PSP2_LLSC_LOCKS - 1)];
    bool be = (mop & MO_BSWAP) != MO_LE;

    /* Any fault is taken now, not with the lock held. */
    if (addr & (size - 1)) {
        arm_cpu_do_unaligned_access(env_cpu(env), addr, MMU_DATA_STORE,
                                    get_mmuidx(oi), ra);
    }
    if (!probe_access(env, addr, size, MMU_DATA_STORE, get_mmuidx(oi), ra)) {
        lock = NULL;    /* not RAM: the cmpxchg may leave through the atomic slow path */
    }

    if (lock) {
        qemu_spin_lock(lock);
    }
    if (lock && cpu < PSP2_LLSC_CPUS &&
        qatomic_read(&psp2_llsc_version[g]) != psp2_llsc_seen[cpu]) {
        qemu_spin_unlock(lock);
        return 1;
    }
    switch (size) {
    case 1:
        cmpv = (uint8_t)cmpv;
        old = cpu_atomic_cmpxchgb_mmu(env, addr, cmpv, (uint8_t)newv, oi, ra);
        break;
    case 2:
        cmpv = (uint16_t)cmpv;
        old = be ? cpu_atomic_cmpxchgw_be_mmu(env, addr, cmpv, (uint16_t)newv, oi, ra)
                 : cpu_atomic_cmpxchgw_le_mmu(env, addr, cmpv, (uint16_t)newv, oi, ra);
        break;
    case 4:
        cmpv = (uint32_t)cmpv;
        old = be ? cpu_atomic_cmpxchgl_be_mmu(env, addr, cmpv, (uint32_t)newv, oi, ra)
                 : cpu_atomic_cmpxchgl_le_mmu(env, addr, cmpv, (uint32_t)newv, oi, ra);
        break;
    default:
        old = be ? cpu_atomic_cmpxchgq_be_mmu(env, addr, cmpv, newv, oi, ra)
                 : cpu_atomic_cmpxchgq_le_mmu(env, addr, cmpv, newv, oi, ra);
        break;
    }
    if (lock) {
        if (old == cmpv) {
            qatomic_store_release(&psp2_llsc_version[g], psp2_llsc_version[g] + 1);
        }
        qemu_spin_unlock(lock);
    }
    return old != cmpv;
}
