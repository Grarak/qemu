/*
 * Toshiba MeP-c5 interpreter - see mep-core.h.
 *
 * SPDX-License-Identifier: MIT
 */

#include <stdio.h>
#include <string.h>

#include "mep-core.h"

#define GRN(regname)    (cpu->gpr.regname)
#define GR(num)         (cpu->gpr.r[(num)])
#define CRN(regname)    (cpu->control.regname)
#define CR(num)         (cpu->control.r[(num) & 31])
#define CP(num)         (cpu->cp[(num) & 31])

#define SignExt(value, from, to) \
    ((uint32_t)((value) | (((value) & (1u << ((from) - 1))) \
                           ? ((((1u << ((to) - (from))) - 1)) << (from)) : 0u)))

#define GetBits(x, off, len)    (((x) >> (off)) & ((1u << (len)) - 1))
#define GetBit(x, off)          GetBits(x, off, 1)
#define SetBit(x, off, value) \
    (((x) & ~(1u << (off))) | ((uint32_t)(value) << (off)))

#define Load1(addr)     ((uint32_t)mep_load(cpu, (addr), 1))
#define Load2(addr)     ((uint32_t)mep_load(cpu, (addr), 2))
#define Load4(addr)     ((uint32_t)mep_load(cpu, (addr), 4))
#define Load8(addr)     (mep_load(cpu, (addr), 8))

#define Store1(value, addr) mep_store(cpu, (addr), 1, (value))
#define Store2(value, addr) mep_store(cpu, (addr), 2, (value))
#define Store4(value, addr) mep_store(cpu, (addr), 4, (value))
#define Store8(value, addr) mep_store(cpu, (addr), 8, (value))

#define LOG(...)        fprintf(stderr, __VA_ARGS__)

/* The RAM window's host pointer for [addr, addr + size), or NULL outside it. */
static inline uint8_t *mep_ram(MepCpu *cpu, uint32_t addr, unsigned size)
{
    return cpu->ram_host && cpu->ram_size >= size &&
           addr - cpu->ram_base <= cpu->ram_size - size ?
           cpu->ram_host + (addr - cpu->ram_base) : NULL;
}

static inline uint64_t mep_load(MepCpu *cpu, uint32_t addr, unsigned size)
{
    const uint8_t *p = mep_ram(cpu, addr, size);
    uint64_t v = 0;

    if (!p) {
        return cpu->ops->read(cpu->opaque, addr, size);
    }
    for (unsigned i = 0; i < size; i++) {
        v |= (uint64_t)p[i] << (8 * i);
    }
    return v;
}

static inline void mep_store(MepCpu *cpu, uint32_t addr, unsigned size, uint64_t value)
{
    uint8_t *p = mep_ram(cpu, addr, size);

    if (!p) {
        cpu->ops->write(cpu->opaque, addr, size, value);
        return;
    }
    for (unsigned i = 0; i < size; i++) {
        p[i] = value >> (8 * i);
    }
}

/*
 * Instructions still to be traced, and on which core. A host device arms these
 * when it wants the path out of some point - see PSP2_VNZ_PCWATCH. Tracing
 * every core at once is useless: the budget is eaten by whichever happens to
 * be busiest, which is rarely the one being chased.
 */
int mep_trace_budget;
int mep_trace_core = -1;

#define BRA(value)      mep_branch(cpu, (value))

typedef void MepInsnFn(MepCpu *cpu, uint32_t insn);

typedef struct MepInsn {
    uint8_t sz;
    uint32_t mask;
    uint32_t match;
    MepInsnFn *execute;
    const char *name;
} MepInsn;

#define MEP_INSN(name) static void i_##name(MepCpu *cpu, uint32_t insn)

static void mep_exception(MepCpu *cpu, unsigned cause);
static void mep_debug_exception(MepCpu *cpu);
static uint32_t mep_ldz(uint32_t v);
static void mep_branch(MepCpu *cpu, uint32_t newpc);
static uint32_t mep_cbus_read(MepCpu *cpu, uint16_t line);
static void mep_cbus_write(MepCpu *cpu, uint16_t line, uint32_t value);
static int32_t mep_cdisp10(uint32_t raw);
static uint32_t mep_mod(MepCpu *cpu, uint32_t addr, int32_t disp, int which);

/* Silence "unused parameter insn" for the operand-less instructions. */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wunused-variable"
#include "mep-insn.h"
#pragma GCC diagnostic pop

/* ------------------------------------------------------------------ */

/*
 * A branch taken by the instruction at RPE or the one after it leaves the loop,
 * wherever it lands: the reload to RPB only follows sequential flow. GCC's MeP port
 * depends on that - it turns a loop's closing conditional branch into an inverted
 * exit and places it last - and so does this firmware: Venezia's first-fit walk
 * at 0x00806010 ends in 0x0080603c beqz r10 -> 0x00806026, an exit whose target
 * lies inside the block. Overriding that branch walked one node past the end of
 * the free list, through address 0.
 */
/* The bundles leading up to a halt, oldest first; a trailing v marks VLIW mode. */
static void mep_log_history(MepCpu *cpu)
{
    for (unsigned n = 0; n < 64; n++) {
        uint32_t h = cpu->history[(cpu->history_pos + n) & 63];

        if (h) {
            LOG("mep%u: history %08x%s\n", cpu->id, h & ~1u, (h & 1) ? " v" : "");
        }
    }
}

static void mep_branch(MepCpu *cpu, uint32_t newpc)
{
    if (cpu->rpb_in != -1) {
        cpu->rpb_in = -1;   /* left the repeat block */
    }
    CRN(pc) = newpc;
}

/*
 * 3.6 of the MeP manual: an exception saves PC into EPC, records the cause in
 * EXC, banks the interrupt-enable and user-mode bits, and vectors.
 */
static void mep_take(MepCpu *cpu, uint32_t vector, uint32_t pc)
{
    /*
     * EPC bit 0 is ETOM, the operating mode the exception interrupted, and the
     * handler always starts in core mode (SID's hw_int_exception; its reti
     * returns to VLIW mode when ETOM is set).
     */
    CRN(epc) = (pc & ~1u) | ((CRN(psw) & MEP_PSW_OM) ? 1 : 0);
    CRN(psw) &= ~MEP_PSW_OM;
    CRN(psw) = SetBit(CRN(psw), 1, GetBit(CRN(psw), 0));    /* IEP <- IEC */
    CRN(psw) = SetBit(CRN(psw), 0, 0);
    CRN(psw) = SetBit(CRN(psw), 3, GetBit(CRN(psw), 2));    /* UMP <- UMC */
    CRN(psw) = SetBit(CRN(psw), 2, 0);
    CRN(pc) = (vector >= MEP_VEC_IRQ && cpu->irq_vector_ram && (CRN(cfg) & 0x10)
               ? cpu->irq_vector_ram : cpu->vector_base) + vector;
    cpu->rpb_in = -1;
    if (cpu->state == MEP_SLEEPING) {
        CRN(psw) &= ~MEP_PSW_HALT;      /* leaving the low-power state */
        cpu->state = MEP_RUNNING;
    }
}

static void mep_exception(MepCpu *cpu, unsigned cause)
{
    static const uint32_t vec[] = {
        [MEP_EXC_RESERVED_INSN]  = MEP_VEC_RI,
        [MEP_EXC_DIVIDE_BY_ZERO] = MEP_VEC_ZDIV,
        [MEP_EXC_BREAK]          = MEP_VEC_BRK,
    };
    uint32_t v = cause >= MEP_EXC_SWI ? MEP_VEC_SWI : vec[cause];

    CRN(exc) |= 1u << cause;
    mep_take(cpu, v, CRN(pc));
}

/* dbreak takes the debug vector and reports through DBG, not EXC. */
static void mep_debug_exception(MepCpu *cpu)
{
    CRN(dbg) |= 1;
    mep_take(cpu, MEP_VEC_DBG, CRN(pc));
}

/* MeP's do_ldz: the number of leading zeros, 32 for a zero operand. */
static uint32_t mep_ldz(uint32_t v)
{
    uint32_t n = 0;

    while (n < 32 && !(v & (1u << (31 - n)))) {
        n++;
    }
    return n;
}

/*
 * The control bus carries the interrupt controller.  IVR reads back the highest
 * pending enabled source in bits 3..7, which is how the firmware's IRQ handlers
 * pick a vector (secure_kernel 0x8003a0, bob: `(cbus_read(0) & 0xf8) >> 3`), and
 * end of interrupt is a write of 15 to IVR (secure_kernel 0x8003ae) rather than
 * anything written to ISR.  Acceptance clears the source here, which is what
 * makes the bare `reti` the firmware ships in most vectors terminate.  The
 * priority levels are acted on: see mep_irq_accepts().
 */
static uint32_t mep_cbus_read(MepCpu *cpu, uint16_t line)
{
    if (line >= MEP_CBUS_NREG) {
        return cpu->ops->cbus_read ? cpu->ops->cbus_read(cpu->opaque, line) : 0;
    }
    if (line == MEP_CBUS_IVR) {
        uint32_t pending = cpu->cbus[MEP_CBUS_ISR] & cpu->cbus[MEP_CBUS_IER];
        uint32_t ivr = cpu->cbus[MEP_CBUS_IVR] & ~0xf8u;
        for (unsigned i = 0; i < 32; i++) {
            if (pending & (1u << i)) {
                return ivr | (i << 3);
            }
        }
        /*
         * Nothing pending, so this is a handler asking which interrupt it is
         * in - the Venezia firmware's shared vector does exactly that, at
         * 0x008008be: `ldcb 0; and3 0xf8; srl 3` and then dispatches on the
         * result.  Return the vector recorded when the interrupt was taken;
         * masking it off here made every such dispatch pick vector 0.
         */
        return cpu->cbus[MEP_CBUS_IVR];
    }
    return cpu->cbus[line];
}

static void mep_cbus_write(MepCpu *cpu, uint16_t line, uint32_t value)
{
    if (line >= MEP_CBUS_NREG) {
        if (cpu->ops->cbus_write) {
            cpu->ops->cbus_write(cpu->opaque, line, value);
        }
        return;
    }
    if (line == MEP_CBUS_ISR) {
        /*
         * A 0 clears a pending source and a 1 leaves it alone. Venezia's ISR
         * writes are all the "drop one source" idiom ISR = ~(1 << source): the
         * dispatcher for a source with no handler at 0x0080072a, and the helper
         * at 0x00802042. Storing that value verbatim instead marked every other
         * source pending, which left mpe7 at isr=0xfffd7fff after enabling
         * channel 15 - a spurious interrupt waiting for each source it enables.
         */
        cpu->cbus[MEP_CBUS_ISR] &= value;
        return;
    }
    cpu->cbus[line] = value;
}

/*
 * ILR0..3 hold a 4-bit level per source, eight to a register (secure_kernel
 * 0x8002c8 writes 0x07777777 and 0x777f, Venezia's helper at 0x210e picks the
 * register by source >> 3 and the nibble by source & 7).  IVR bits 12..15 are the
 * level of the interrupt last taken and bits 8..11 the mask: a source is taken
 * only above the mask.  secure_kernel starts with a mask of 6, and its shared IRQ
 * dispatcher (0x80030a) copies the taken level into the mask before `ei` and
 * writes 0x600 back after the handler.  So another interrupt of the same level
 * cannot nest, and it must not: the dispatcher saves every interrupted context
 * in one fixed frame below 0x807f80, and a nested one overwrites it and returns
 * to 0x80034a for ever.
 */
static unsigned mep_irq_level(MepCpu *cpu, unsigned num)
{
    return (cpu->cbus[MEP_CBUS_ILR0 + num / 8] >> (num % 8 * 4)) & 0xf;
}

static uint32_t mep_irq_accepts(MepCpu *cpu)
{
    unsigned mask = (cpu->cbus[MEP_CBUS_IVR] >> 8) & 0xf;
    uint32_t accepts = 0;

    for (unsigned num = 0; num < 32; num++) {
        if (mep_irq_level(cpu, num) > mask) {
            accepts |= 1u << num;
        }
    }
    return accepts;
}

/* The 10-bit coprocessor displacement: bits 8 and 9 are inverted when bit 7 is
 * set, for compatibility with older cores (f_cdisp10 in SID's core decoder). */
static int32_t mep_cdisp10(uint32_t raw)
{
    uint32_t v = (raw & 0x80) ? (raw ^ 0x300) : raw;

    v &= 0x3ff;
    return (v & 0x200) ? (int32_t)v - 0x400 : (int32_t)v;
}

/* Modulo addressing against the MB0/ME0 or MB1/ME1 pair. */
static uint32_t mep_mod(MepCpu *cpu, uint32_t addr, int32_t disp, int which)
{
    uint32_t mb = which ? CRN(mb1) : CRN(mb0);
    uint32_t me = which ? CRN(me1) : CRN(me0);
    uint32_t both = mb | me;
    uint32_t mask;
    int lz = 0;

    while (lz < 32 && !(both & (1u << (31 - lz)))) {
        lz++;
    }
    mask = lz >= 32 ? 0 : (uint32_t)-1 >> lz;

    if ((addr & mask) == me) {
        return (addr & ~mask) | mb;
    }
    return addr + (uint32_t)disp;
}

/* ------------------------------------------------------------------ */

static const MepInsn *mep_decode_slow(uint32_t insn)
{
    unsigned major = (insn >> 12) & 0xf;
    unsigned lo = mep_insn_major[major][0], hi = mep_insn_major[major][1];

    for (unsigned i = lo; i < hi; i++) {
        if ((mep_insn_table[i].mask & insn) == mep_insn_table[i].match) {
            return &mep_insn_table[i];
        }
    }
    return NULL;
}

/*
 * Decoded words, direct-mapped: the word in the high half, its table index plus
 * one in the low half. Decoding depends on the word alone, so code that changes
 * needs no invalidation. The Cmep and Venezia threads share the cache, and one
 * 64-bit atomic per entry keeps a word and its index together.
 */
#define MEP_DECODE_CACHE_BITS 12
static uint64_t mep_decode_cache[1u << MEP_DECODE_CACHE_BITS];

static const MepInsn *mep_decode(uint32_t insn)
{
    const unsigned idx = (insn * 0x9e3779b1u) >> (32 - MEP_DECODE_CACHE_BITS);
    const uint64_t e = __atomic_load_n(&mep_decode_cache[idx], __ATOMIC_RELAXED);
    const MepInsn *found;

    if ((uint32_t)e && (uint32_t)(e >> 32) == insn) {
        return &mep_insn_table[(uint32_t)e - 1];
    }
    found = mep_decode_slow(insn);
    if (found) {
        __atomic_store_n(&mep_decode_cache[idx],
                         (uint64_t)insn << 32 | (uint32_t)(found - mep_insn_table + 1),
                         __ATOMIC_RELAXED);
    }
    return found;
}

/* One instruction halfword, from the RAM window when it covers the bundle. */
static inline uint32_t mep_fetch16(MepCpu *cpu, const uint8_t *bundle, uint32_t addr,
                                   uint32_t pc)
{
    if (bundle) {
        return bundle[addr - pc] | (uint32_t)bundle[addr - pc + 1] << 8;
    }
    return (uint32_t)cpu->ops->read(cpu->opaque, addr, 2);
}

void mep_reset(MepCpu *cpu, uint32_t vector_base)
{
    memset(&cpu->gpr, 0, sizeof(cpu->gpr));
    memset(&cpu->control, 0, sizeof(cpu->control));
    memset(cpu->cp, 0, sizeof(cpu->cp));
    memset(cpu->cbus, 0, sizeof(cpu->cbus));
    cpu->cp_flag = 0;
    cpu->rpb_in = -1;
    __atomic_store_n(&cpu->irq_raise, 0, __ATOMIC_RELEASE);
    cpu->vector_base = vector_base;
    cpu->reset_pc = vector_base + MEP_VEC_RESET;
    CRN(pc) = cpu->reset_pc;
    /* As dumped from a running Cmep. */
    CRN(cfg) = 0xF00004AA;
    CRN(ccfg) = 0x5B105B08;
    CRN(rcfg) = 0x01000100;
    CRN(opt) = 0x03FD0201;
    cpu->state = MEP_RUNNING;
    cpu->icount = 0;
}

void mep_raise_irq(MepCpu *cpu, uint32_t num)
{
    __atomic_fetch_or(&cpu->irq_raise, 1u << (num & 31), __ATOMIC_RELEASE);
}

void mep_clear_irq(MepCpu *cpu, uint32_t num)
{
    uint32_t mask = ~(1u << (num & 31));

    __atomic_fetch_and(&cpu->irq_raise, mask, __ATOMIC_RELEASE);
    __atomic_fetch_and(&cpu->cbus[MEP_CBUS_ISR], mask, __ATOMIC_RELEASE);
}

void mep_set_irq_level(MepCpu *cpu, uint32_t num, bool asserted)
{
    if (asserted) {
        __atomic_fetch_or(&cpu->irq_level, 1u << (num & 31), __ATOMIC_RELEASE);
    } else {
        __atomic_fetch_and(&cpu->irq_level, ~(1u << (num & 31)), __ATOMIC_RELEASE);
    }
}

/*
 * Split the word at pc, exactly as SID's decode_bundling() does
 * (sid/component/cgen-cpu/mep/mep.h): PSW.OM selects VLIW mode and OPT says
 * which width the core has, then the top bits of the first halfword pick the
 * layout.
 */
static MepBundle mep_bundle(MepCpu *cpu, uint32_t hw0)
{
    bool om = (CRN(psw) & MEP_PSW_OM) != 0;
    bool vliw64 = om && (CRN(opt) & MEP_OPT_VLIW64);
    bool vliw32 = om && (CRN(opt) & MEP_OPT_VLIW32);

    if (vliw64) {
        if ((hw0 & 0xf00f) == 0xf007) {
            return MEP_BUNDLE_IVC2_V3;
        }
        return (hw0 & 0xc000) == 0xc000 ? MEP_BUNDLE_IVC2_V2 : MEP_BUNDLE_IVC2_V1;
    }
    if (vliw32) {
        /* Not used by anything we run; treat as core so it fails loudly. */
        return (hw0 & 0xc000) == 0xc000 ? MEP_BUNDLE_CORE32 : MEP_BUNDLE_CORE16;
    }
    if ((CRN(opt) & MEP_OPT_COP) &&
        (hw0 & 0xf000) == 0xf000 && (hw0 & 0x000f) == 0x0007) {
        return MEP_BUNDLE_COP32;
    }
    return (hw0 & 0xc000) == 0xc000 ? MEP_BUNDLE_CORE32 : MEP_BUNDLE_CORE16;
}

static inline __attribute__((always_inline)) void mep_step_one(MepCpu *cpu)
{
    uint32_t insn_word, pc, hw0, hw1, hw2, hw3;
    uint32_t core_word = 0, p0 = 0, p1 = 0;
    unsigned size, slots = 0;
    MepSlot p0_slot = MEP_SLOT_P0S;
    MepBundle bundle;
    const MepInsn *insn;

    if (cpu->state == MEP_RESET || cpu->state == MEP_HALTED) {
        return;
    }

    if (__atomic_load_n(&cpu->irq_raise, __ATOMIC_ACQUIRE)) {
        __atomic_fetch_or(&cpu->cbus[MEP_CBUS_ISR],
                          __atomic_exchange_n(&cpu->irq_raise, 0,
                                              __ATOMIC_ACQUIRE),
                          __ATOMIC_ACQ_REL);
    }
    {
        uint32_t level = __atomic_load_n(&cpu->irq_level, __ATOMIC_ACQUIRE);

        if (level) {
            __atomic_fetch_or(&cpu->cbus[MEP_CBUS_ISR], level, __ATOMIC_ACQ_REL);
        }
    }

    /* SWI requests remain pending while masked, just like the MeP SID model.
     * PSW bits 4..7 enable EXC's corresponding software interrupt sources;
     * PSW.NMI (bit 9) suppresses their delivery. */
    /* SID defers interrupts through the final instruction of a repeat
     * block. Taking one while the delayed loop-back is pending loses that
     * state on exception entry and lets the resumed loop fall through. */
    if (cpu->rpb_in <= 0 &&
        (CRN(psw) & MEP_PSW_IEC) && !(CRN(psw) & 0x200) &&
        (CRN(psw) & CRN(exc) & 0xf0)) {
        CRN(exc) = (CRN(exc) & ~0xfu) | 5;
        mep_take(cpu, MEP_VEC_SWI, CRN(pc));
    }

    if (cpu->rpb_in <= 0 && (CRN(psw) & MEP_PSW_IEC)) {
        uint32_t pending =
            __atomic_load_n(&cpu->cbus[MEP_CBUS_ISR], __ATOMIC_ACQUIRE) &
            cpu->cbus[MEP_CBUS_IER];

        if (pending) {
            pending &= mep_irq_accepts(cpu);
        }
        if (pending) {
            unsigned num = 0;
            while (!(pending & (1u << num))) {
                num++;
            }
            /* IVR reports the interrupt being serviced; see mep_cbus_read(). */
            cpu->cbus[MEP_CBUS_IVR] =
                (cpu->cbus[MEP_CBUS_IVR] & ~0xf0f8u) | (num << 3) |
                (mep_irq_level(cpu, num) << 12);
            __atomic_fetch_and(&cpu->cbus[MEP_CBUS_ISR], ~(1u << num),
                               __ATOMIC_ACQ_REL);
            mep_take(cpu, MEP_VEC_IRQ + 4 * num, CRN(pc));
        }
    }

    if (cpu->state == MEP_SLEEPING) {
        return;
    }

    pc = CRN(pc);
    cpu->insn_pc = pc;
    cpu->history[cpu->history_pos++ & 63] = pc | ((CRN(psw) & MEP_PSW_OM) ? 1 : 0);
    /* Eight bytes, the longest bundle, inside the window. */
    const uint8_t *direct = mep_ram(cpu, pc, 8);

    hw0 = mep_fetch16(cpu, direct, pc, pc);
    bundle = mep_bundle(cpu, hw0);

    /*
     * Slot words are assembled the way SID does it; the layouts are
     *   V1  [core16][p0s 16][----p1 32----]
     *   V2  [--- core32 ---][----p1 32----]
     *   V3  1111[p0]0111 [--p0--][--p1 32--]
     */
    switch (bundle) {
    case MEP_BUNDLE_CORE16:
        size = 2;
        core_word = hw0;
        break;
    case MEP_BUNDLE_CORE32:
    case MEP_BUNDLE_COP32:
        size = 4;
        hw1 = mep_fetch16(cpu, direct, pc + 2, pc);
        core_word = hw0 | (hw1 << 16);
        break;
    default:
        size = 8;
        hw1 = mep_fetch16(cpu, direct, pc + 2, pc);
        hw2 = mep_fetch16(cpu, direct, pc + 4, pc);
        hw3 = mep_fetch16(cpu, direct, pc + 6, pc);
        p1 = (hw2 << 20) | (hw3 << 4);
        slots = 1;
        if (bundle == MEP_BUNDLE_IVC2_V1) {
            core_word = hw0;
            p0 = (hw1 << 8) | ((hw2 >> 8) & 0xf0);
            p0_slot = MEP_SLOT_P0S;
            slots = 2;
        } else if (bundle == MEP_BUNDLE_IVC2_V2) {
            core_word = hw0 | (hw1 << 16);
        } else {    /* V3: two coprocessor slots, no core instruction */
            p0 = ((hw0 << 20) & 0xff000000) | (hw1 << 8) | ((hw2 >> 8) & 0xf0);
            p0_slot = MEP_SLOT_P0;
            slots = 2;
        }
        break;
    }
    insn_word = core_word;

    /*
     * "When the PC at the decode stage equals RPE, the instruction there and
     * the one after it are executed, then RPB is placed into PC."
     */
    if (pc == (CRN(rpe) & ~1u)) {
        cpu->rpb_in = 2;
    }

    if (bundle == MEP_BUNDLE_COP32) {
        /* a standalone 32-bit coprocessor instruction in core mode */
        CRN(pc) = pc + size;
        if (!mep_ivc2_slot(cpu, MEP_SLOT_C3, core_word)) {
            LOG("mep: undecodable C3 slot 0x%08x at 0x%08x\n", core_word, pc);
            mep_log_history(cpu);
            if (cpu->ops->stopped) {
                cpu->ops->stopped(cpu->opaque, "undecodable coprocessor slot");
            }
            cpu->state = MEP_HALTED;
            return;
        }
        if (cpu->cp_queue | cpu->ccr_queue) {
            mep_ivc2_commit(cpu);
        }
        cpu->icount++;
        goto repeat_check;
    }

    insn = bundle == MEP_BUNDLE_IVC2_V3 ? NULL : mep_decode(insn_word);
    if (!insn && bundle != MEP_BUNDLE_IVC2_V3) {
        LOG("mep: undecodable 0x%08x at 0x%08x\n", insn_word, pc);
        mep_log_history(cpu);
        if (cpu->ops->stopped) {
            cpu->ops->stopped(cpu->opaque, "undecodable instruction");
        }
        cpu->state = MEP_HALTED;
        return;
    }

    if (cpu->trace
        || ((int)cpu->id == __atomic_load_n(&mep_trace_core, __ATOMIC_ACQUIRE)
            && __atomic_load_n(&mep_trace_budget, __ATOMIC_ACQUIRE) > 0
            && __atomic_fetch_sub(&mep_trace_budget, 1, __ATOMIC_ACQ_REL) > 0)) {
        LOG("mep%u: %08x  %-10s %08x%s\n", cpu->id, pc,
            insn ? insn->name : "(ivc2)", insn_word, slots ? "  +slots" : "");
    }

    /*
     * The whole bundle advances PC by its own size; a branch in the core half
     * overrides that, so set PC before executing.
     */
    CRN(pc) = pc + (insn && !slots ? insn->sz : size);
    if (insn) {
        insn->execute(cpu, insn_word);
    }
    for (unsigned i = 0; i < slots; i++) {
        MepSlot sl = i == 0 && slots == 2 ? p0_slot : MEP_SLOT_P1;
        uint32_t w = i == 0 && slots == 2 ? p0 : p1;
        if (!mep_ivc2_slot(cpu, sl, w)) {
            LOG("mep: undecodable slot %d word 0x%08x at 0x%08x\n", sl, w, pc);
            mep_log_history(cpu);
            if (cpu->ops->stopped) {
                cpu->ops->stopped(cpu->opaque, "undecodable coprocessor slot");
            }
            cpu->state = MEP_HALTED;
            return;
        }
    }
    /* mep-ivc2.c is a separate (GPL) unit, so skip the call with nothing queued. */
    if (cpu->cp_queue | cpu->ccr_queue) {
        mep_ivc2_commit(cpu);
    }
    cpu->icount++;

repeat_check:

    if (cpu->rpb_in > 0) {
        cpu->rpb_in--;
    }
    if (cpu->rpb_in == 0) {
        cpu->rpb_in = -1;
        if (CRN(rpe) & 1) {
            CRN(pc) = CRN(rpb);             /* erepeat: unbounded */
        } else if (CRN(rpc) != 0) {
            CRN(pc) = CRN(rpb);
            CRN(rpc)--;
        }
    }
}

void mep_step(MepCpu *cpu)
{
    mep_step_one(cpu);
}

unsigned mep_run(MepCpu *cpu, unsigned max)
{
    unsigned ran = 0;

    while (ran < max) {
        mep_step_one(cpu);
        if (cpu->state != MEP_RUNNING) {
            break;
        }
        ran++;
    }
    return ran;
}

static const char *const creg_names[32] = {
    "pc", "lp", "sar", "$3", "rpb", "rpe", "rpc", "hi",
    "lo", "$9", "$10", "$11", "mb0", "me0", "mb1", "me1",
    "psw", "id", "tmp", "epc", "exc", "cfg", "$22", "npc",
    "dbg", "depc", "opt", "rcfg", "ccfg", "$29", "$30", "$31",
};

const char *mep_creg_name(unsigned n)
{
    return creg_names[n & 31];
}

void mep_dump_regs(MepCpu *cpu, void (*out)(void *, const char *), void *arg)
{
    char line[224];

    for (int i = 0; i < 16; i += 4) {
        snprintf(line, sizeof(line),
                 "$%-2d 0x%08x  $%-2d 0x%08x  $%-2d 0x%08x  $%-2d 0x%08x\n",
                 i, GR(i), i + 1, GR(i + 1), i + 2, GR(i + 2), i + 3, GR(i + 3));
        out(arg, line);
    }
    snprintf(line, sizeof(line),
             "pc  0x%08x  lp  0x%08x  sar 0x%08x  psw 0x%08x\n"
             "hi  0x%08x  lo  0x%08x  epc 0x%08x  exc 0x%08x\n"
             "rpb 0x%08x  rpe 0x%08x  rpc 0x%08x  cfg 0x%08x\n",
             CRN(pc), CRN(lp), CRN(sar), CRN(psw),
             CRN(hi), CRN(lo), CRN(epc), CRN(exc),
             CRN(rpb), CRN(rpe), CRN(rpc), CRN(cfg));
    out(arg, line);
}
