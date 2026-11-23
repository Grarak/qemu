/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") machine: the secure world reached through SMC
 */


#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "chardev/char-fe.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/arm/machines-qom.h"
#include "hw/cpu/a9mpcore.h"
#include "hw/misc/unimp.h"
#include "hw/sd/sd.h"
#include "hw/sd/sdhci.h"
#include "system/blockdev.h"
#include "system/reset.h"
#include "system/system.h"
#include "qemu/timer.h"
#include "qemu/guest-random.h"
#include "system/memory.h"
#include "exec/tb-flush.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "target/arm/cpu-qom.h"
#include "psp2.h"

/* --------------------------------------------------------------------------------------
 * Legacy direct-NSKBL fallback. Its monitor trampoline stores r0..r3/r12 in
 * the psp2.secmon device and dispatches the call in C. A full SKBL boot does
 * not use this vector: SKBL installs its own ARM secure-monitor table and
 * dispatches SMCs through its relocated secure code.
 */
#define PSP2_SECMON_BASE    0xE0FF0000
#define PSP2_SECURE_DRAM_BASE  0x40000000
#define PSP2_SECURE_DRAM_SIZE  0x00200000

static const uint32_t psp2_monitor_stub[] = {
    0xeafffffe,     /* +0x00 reset:  b . */
    0xeafffffe,     /* +0x04 undef:  b . */
    0xea000004,     /* +0x08 smc:    b +0x20 */
    0xeafffffe,     /* +0x0c svc:    b . */
    0xeafffffe,     /* +0x10 pabt:   b . */
    0xeafffffe,     /* +0x14 dabt:   b . */
    0xeafffffe,     /* +0x18 irq:    b . */
    0xeafffffe,     /* +0x1c fiq:    b . */
    0xe59fd01c,     /* +0x20 ldr sp, [pc, #0x1c]   ; sp_mon = PSP2_SECMON_BASE (literal at +0x44) */
    0xe58d0000,     /* +0x24 str r0, [sp] */
    0xe58d1004,     /* +0x28 str r1, [sp, #4] */
    0xe58d2008,     /* +0x2c str r2, [sp, #8] */
    0xe58d300c,     /* +0x30 str r3, [sp, #0xc] */
    0xe58dc010,     /* +0x34 str r12, [sp, #0x10]  ; call id: triggers the dispatch */
    0xe59d0018,     /* +0x38 ldr r0, [sp, #0x18]   ; result */
    0xe1b0f00e,     /* +0x3c movs pc, lr */
    0xe320f000,     /* +0x40 nop */
    PSP2_SECMON_BASE, /* +0x44 literal */
};

/*
 * The secure kernel as its two clients use it. NSKBL links a copy of SceSblSmschedProxy and SceSblSsSmComm, and the kernel loads
 * them as modules, so both speak the same protocol; the calls that matter are the ones that start
 * a secure module and drive the kprx_auth service of the SELF loader.
 *
 *   SMC 0x101(pa, size, va, size2)   register the shared mailbox. Layout, 0x80-byte slots:
 *                                    +0x000 8 request slots, +0x400 8 response slots, +0x800 a
 *                                    header whose first word is the index of the response just
 *                                    written. NSKBL passes the mailbox on to the kernel in the
 *                                    sysroot object, where SceSblSmschedProxy picks it up with
 *                                    ksceKernelSysrootGetSharedMemory().
 *   SMC 0x12d(sm, pa, n, slot)       Invoke: start secure module `sm` over the `n` physical
 *                                    ranges at `pa`. The 0x48-byte request in slot `slot` holds
 *                                    the caller's request id at +0x10; the session handle used by
 *                                    every later call goes back at +0x14.
 *   SMC 0x12e/0x12f(handle, slot)    Wait / GetStatus: two result words into the given slot.
 *   SMC 0x133(handle, cmd, pa|1)     CallFunc: a kprx_auth request (0x190-byte context at
 *                                    physical address pa: +0 size, +4 type << 16 | 1, +8 result,
 *                                    -1 while pending) is ready.
 *   SMC 0x136/0x137(handle, i, ...)  write / read Cry2Arm register i (the F00D mailbox word);
 *                                    the read lands in the slot given as the third argument.
 *   SMC 0x138/0x139(handle, i)       enable / disable the Cry2Arm interrupt of index i.
 *   SMC 0x13a(handle, i, token)      acknowledge the completion record just consumed.
 *   SMC 0x117, 0x103, 0x122, 0x13c   CDRAM init, reset notify, MMU context notify, scheduler
 *                                    flush: answered with 0.
 *
 * A result is delivered asynchronously like the real F00D would: shortly after the call a record
 * is written to the response slot at the head index, the head word is published and SGI 4
 * ("SceSblSmSchedProxySGI") is raised on the CPU that made the call. The handler matches the
 * record's request id against its table, runs the Cry2Arm callback of the record's index and
 * acknowledges with SMC 0x13a - so exactly one record can be outstanding at a time, and the rest
 * queue up here. A record carrying 2 as the callback's fourth argument means "the secure module
 * is running", which is what SceSblSsSmComm waits for after Invoke.
 *
 * kprx_auth itself: with no F00D and only decrypted modules on the eMMC (wrapped as compressed
 * fake SELFs), the header check "succeeds" with self-type 0x40 (plain) at ctx+0xe8, the segment
 * setup answers 2 (compressed plaintext) at ctx+0x44 and the block "decrypt" leaves the data
 * untouched; the loader then inflates the segment itself.
 */
#define SECMON_COMPLETION_DELAY_NS   (1 * SCALE_MS)
#define PSP2_GICD_CTLR               (PSP2_MPCORE_BASE + 0x1000 + 0x000)
#define PSP2_GICD_IGROUPR            (PSP2_MPCORE_BASE + 0x1000 + 0x080)
#define PSP2_GICD_ISENABLER          (PSP2_MPCORE_BASE + 0x1000 + 0x100)
#define PSP2_GICC_CTLR               (PSP2_MPCORE_BASE + 0x100 + 0x00)
#define PSP2_GICC_PMR                (PSP2_MPCORE_BASE + 0x100 + 0x04)
#define PSP2_SGI_SMSCHED             4
/*
 * Every interrupt is group 1 (non-secure). The boot chain marks a handful secure on real
 * hardware, but nothing here runs in the secure world to service them, and a group 0 interrupt
 * reads back as INTID 1022 to the non-secure kernel, which treats that as a fatal surprise.
 */
#define PSP2_GIC_IGROUP0             0xffffffff
#define PSP2_GICD_SGIR               (PSP2_MPCORE_BASE + 0x1000 + 0xf00)
#define PSP2_GIC_NIRQ                256

/*
 * A completion record, as SceSblSmschedProxy's SGI handler reads it out of the response ring
 * (the same code runs inside NSKBL, so both sides of the boot use this layout).
 */
typedef struct Psp2SecmonRec {
    int cpu;
    uint32_t chan;      /* +0x00 Cry2Arm interrupt index (0..3) */
    uint32_t id;        /* +0x04 the request id the caller got back from Invoke */
    uint32_t flags;     /* +0x08 1 = set the request event flag, 2/4 = run the callback */
    uint32_t evf;       /* +0x0c event flag bits, for flags & 1 */
    uint32_t res0;      /* +0x14 fifth callback argument */
    uint32_t res1;      /* +0x18 fourth callback argument; 2 = "the module is running" */
    hwaddr result;      /* request word to clear (-1 pending -> 0 ok), or 0 */
} Psp2SecmonRec;

typedef struct Psp2SecmonState {
    uint32_t args[PSP2_NCPUS][5];   /* r0..r3, r12 of the pending call, per CPU */
    uint32_t result[PSP2_NCPUS];

    bool handed_over;               /* NSKBL has finished; later calls come from the kernel */
    hwaddr mbox_pa;                 /* shared mailbox (SMC 0x101) */
    uint32_t mbox_va;               /* its address as the caller sees it (slot pointers in args) */
    uint32_t head;                  /* next response slot to use for a completion record */
    uint32_t next_ep;
    uint32_t ep_id[16];             /* session handle - 0x100 -> the request id that opened it */

    /*
     * Completions waiting to be delivered. The mailbox header holds a single response index,
     * so only one record can be outstanding: the next one goes out when the caller
     * acknowledges with SMC 0x13a.
     */
    QEMUTimer *timer;
    Psp2SecmonRec queue[8];
    unsigned qhead, qtail;
    bool outstanding;

    /*
     * Work handed to a vCPU with async_run_on_cpu() that has not run yet. It sits
     * in the CPU's work list rather than in any device state, so loading a
     * snapshot queues it again; work_epoch (process-local, not migrated) makes a
     * copy queued before the load ignore itself when it runs.
     */
    bool deliver_queued;
    bool gic_setup_queued[PSP2_NCPUS];
    uint64_t work_epoch;

    /* HLE for the unavailable ARM TrustZone scheduler.  Sony's MeP secure
     * kernel remains LLE and reaches this scheduler through the LLE MAIKA
     * mailbox device. */
    Psp2Maika *maika;
    hwaddr scheduler_pa;
    hwaddr secure_alloc_next;
    bool cmep_ready;
} Psp2SecmonState;

/* There is exactly one secure world; queued work finds it here. */
static Psp2SecmonState *psp2_secmon;

static int psp2_secmon_cpu(void)
{
    return current_cpu ? current_cpu->cpu_index & (PSP2_NCPUS - 1) : 0;
}

static uint32_t secmon_ld32(hwaddr pa)
{
    return ldl_le_phys(&address_space_memory, pa);
}

static uint64_t secmon_ld64(hwaddr pa)
{
    return ldq_le_phys(&address_space_memory, pa);
}

static void secmon_st32(hwaddr pa, uint32_t v)
{
    stl_le_phys(&address_space_memory, pa, v);
}

static void secmon_st64(hwaddr pa, uint64_t v)
{
    stq_le_phys(&address_space_memory, pa, v);
}

static void psp2_secmon_maika_notify(void *opaque, unsigned channel,
                                    uint32_t value)
{
    Psp2SecmonState *s = opaque;

    if (channel != 0) {
        return;
    }
    switch (value & 0xffff) {
    case 0x101:
        /* Acknowledge Sony's LLE secure-kernel bootstrap and submit the
         * scheduler command-buffer pointer with MAIKA's valid bit set. */
        psp2_maika_arm_write(s->maika, 0x00, 0);
        psp2_maika_arm_write(s->maika, 0x10,
                             (uint32_t)s->scheduler_pa | 1);
        break;
    case 0x102:
        psp2_maika_arm_write(s->maika, 0x00, 0);
        s->cmep_ready = true;
        qemu_log_mask(LOG_UNIMP,
                      "psp2.secmon: MeP secure kernel ready, scheduler buffer 0x%08x\n",
                      (uint32_t)s->scheduler_pa);
        break;
    default:
        break;
    }
}

static hwaddr psp2_secmon_secure_alloc(Psp2SecmonState *s, hwaddr size,
                                      hwaddr align)
{
    hwaddr pa = (s->secure_alloc_next - size) & ~(align - 1);

    g_assert(pa >= PSP2_SECURE_DRAM_BASE);
    s->secure_alloc_next = pa;
    return pa;
}

void psp2_secmon_connect_maika(Psp2Maika *maika)
{
    uint8_t zero[0x100] = { 0 };
    Psp2SecmonState *s = psp2_secmon;

    g_assert(s && maika);
    s->maika = maika;
    s->secure_alloc_next = PSP2_SECURE_DRAM_BASE + PSP2_SECURE_DRAM_SIZE;
    s->scheduler_pa = psp2_secmon_secure_alloc(s, sizeof(zero), 0x40);
    address_space_write(&address_space_memory, s->scheduler_pa,
                        MEMTXATTRS_UNSPECIFIED, zero, sizeof(zero));
    psp2_maika_set_arm_notify(maika, psp2_secmon_maika_notify, s);
}

/* Runs on the requesting vCPU (so the GIC sees it as the SGI source). */
static void psp2_secmon_deliver(CPUState *cs, run_on_cpu_data data)
{
    Psp2SecmonState *s = psp2_secmon;
    const Psp2SecmonRec *r = &s->queue[s->qhead & 7];
    hwaddr rec = s->mbox_pa + 0x400 + s->head * 0x80;
    MemTxAttrs attrs = { .secure = 0 };
    uint32_t sgir;
    CPUState *saved_cpu = current_cpu;

    if (data.host_ulong != s->work_epoch) {
        return;         /* queued before a snapshot was loaded over it */
    }
    s->deliver_queued = false;

    /* RR TCG shares a host thread: queued work's cs need not be current_cpu.
     * The GIC selects its SGI source and banked registers through current_cpu.
     */
    current_cpu = cs;
    secmon_st32(rec + 0x00, r->chan);
    secmon_st32(rec + 0x04, r->id);
    secmon_st32(rec + 0x08, r->flags);
    secmon_st32(rec + 0x0c, r->evf);
    secmon_st32(rec + 0x10, 0);         /* token echoed back by the acknowledge (SMC 0x13a) */
    secmon_st32(rec + 0x14, r->res0);
    secmon_st32(rec + 0x18, r->res1);
    secmon_st32(s->mbox_pa + 0x800, s->head);
    s->head = (s->head + 1) & 7;
    if (r->result) {
        secmon_st32(r->result, 0);      /* request result: success */
    }
    s->qhead++;

    sgir = (1u << (16 + cs->cpu_index)) | PSP2_SGI_SMSCHED;     /* target list, SGI 4 */
    address_space_stl_le(&address_space_memory, PSP2_GICD_SGIR, sgir, attrs, NULL);
    current_cpu = saved_cpu;
}

static void psp2_secmon_timer(void *opaque)
{
    Psp2SecmonState *s = opaque;
    CPUState *cs = qemu_get_cpu(s->queue[s->qhead & 7].cpu);

    if (cs) {
        s->deliver_queued = true;
        async_run_on_cpu(cs, psp2_secmon_deliver, RUN_ON_CPU_HOST_ULONG(s->work_epoch));
    }
}

/* Send the next queued completion, once the previous one has been acknowledged. */
static void psp2_secmon_kick(Psp2SecmonState *s)
{
    if (s->outstanding || s->qhead == s->qtail || !s->mbox_pa) {
        return;
    }
    s->outstanding = true;
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SECMON_COMPLETION_DELAY_NS);
}

static void psp2_secmon_complete(Psp2SecmonState *s, int cpu, uint32_t chan, uint32_t id,
                                 uint32_t flags, uint32_t evf, uint32_t res0, uint32_t res1,
                                 hwaddr result)
{
    Psp2SecmonRec *r;

    if (s->qtail - s->qhead >= ARRAY_SIZE(s->queue)) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.secmon: completion queue full\n");
        return;
    }
    r = &s->queue[s->qtail++ & 7];
    *r = (Psp2SecmonRec) {
        .cpu = cpu, .chan = chan, .id = id, .flags = flags,
        .evf = evf, .res0 = res0, .res1 = res1, .result = result,
    };
    psp2_secmon_kick(s);
}

/*
 * GIC state as the secure boot chain leaves it: NSKBL only installs handlers in its own table
 * and expects interrupts to arrive. Every interrupt is non-secure (group 1), the distributor is
 * on, SGI 4 (the secure scheduler's completion proxy) is enabled, and each CPU interface is
 * enabled with the priority mask open. Group 0 stays FIQ for the secure world (SCR.FIQ).
 */
static void psp2_secmon_gic_cpu_setup(CPUState *cs, run_on_cpu_data data)
{
    MemTxAttrs sec = { .secure = 1 };
    CPUState *saved_cpu = current_cpu;

    if (data.host_ulong != psp2_secmon->work_epoch) {
        return;         /* queued before a snapshot was loaded over it */
    }
    psp2_secmon->gic_setup_queued[cs->cpu_index & (PSP2_NCPUS - 1)] = false;

    /* async_run_on_cpu supplies cs, but RR's work-list drain does not switch
     * current_cpu. Select the intended GIC bank even on a shared host thread.
     */
    current_cpu = cs;

    /*
     * The first IGROUPR and ISENABLER words cover the software-generated and private
     * interrupts and are banked per CPU, so each core has to write its own: with only CPU 0
     * set up, every other core takes the scheduler's IPI as a group 0 interrupt, which this
     * machine routes to FIQ and the kernel never handles, and the thread the scheduler just
     * made runnable there never runs.
     *
     * Only CPU 0's interface is enabled here, as the boot chain leaves it: the kernel enables
     * the others as it brings each core up. Enabling them from here delivers interrupts to a
     * core whose handler table SceKernelIntrMgr has not filled in yet.
     */
    address_space_stl_le(&address_space_memory, PSP2_GICD_IGROUPR, PSP2_GIC_IGROUP0, sec, NULL);
    address_space_stl_le(&address_space_memory, PSP2_GICD_ISENABLER, 1u << PSP2_SGI_SMSCHED,
                         sec, NULL);
    /*
     * The priority mask is banked too, and the non-secure view of it is writable only while the
     * secure mask is at least 0x80: leaving it at its reset value of zero on the other cores
     * silently discards the kernel's own priority mask writes there, and every interrupt -
     * including the scheduler's IPI - stays blocked. Open it on every core; the interface
     * enable stays with CPU 0, since the kernel enables the others as it brings them up.
     */
    address_space_stl_le(&address_space_memory, PSP2_GICC_PMR, 0xff, sec, NULL);
    if (cs->cpu_index == 0) {
        address_space_stl_le(&address_space_memory, PSP2_GICC_CTLR, 0x0b, sec, NULL);
    }
    current_cpu = saved_cpu;
}

static void psp2_secmon_gic_setup(void)
{
    /*
     * Everything is non-secure except the lines SKBL keeps for the secure world: 11
     * (pervasive), 33 and 34 (secure bus error, EMC), 96..111, 135 (the usleep timer) and
     * 200..203 (the F00D mailbox). Word 0 is banked and is written per CPU above.
     */
    static const uint32_t igroup[PSP2_GIC_NIRQ / 32] = {
        PSP2_GIC_IGROUP0, 0xffffffff, 0xffffffff, 0xffffffff,
        0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
    };
    MemTxAttrs sec = { .secure = 1 };
    CPUState *cs;
    int i;

    for (i = 1; i < PSP2_GIC_NIRQ / 32; i++) {
        address_space_stl_le(&address_space_memory, PSP2_GICD_IGROUPR + i * 4, igroup[i], sec, NULL);
    }
    address_space_stl_le(&address_space_memory, PSP2_GICD_CTLR, 0x3, sec, NULL);
    CPU_FOREACH(cs) {
        /* The DevKit CP board's CPU follows the Vita's and has no GIC. */
        if (cs->cpu_index >= PSP2_NCPUS) {
            continue;
        }
        psp2_secmon->gic_setup_queued[cs->cpu_index] = true;
        async_run_on_cpu(cs, psp2_secmon_gic_cpu_setup,
                         RUN_ON_CPU_HOST_ULONG(psp2_secmon->work_epoch));
    }
}

static hwaddr psp2_secmon_slot(Psp2SecmonState *s, uint32_t ref)
{
    if (!s->mbox_pa) {
        return 0;
    }
    if (ref < 8) {
        return s->mbox_pa + ref * 0x80;
    }
    if (ref >= s->mbox_va && ref < s->mbox_va + 0x800) {
        return s->mbox_pa + (ref - s->mbox_va);
    }
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.secmon: bad slot reference 0x%x\n", ref);
    return 0;
}

/* kprx_auth request in the 0x190-byte context at physical address ctx */
static void psp2_kprx_auth(hwaddr ctx)
{
    uint32_t type = secmon_ld32(ctx + 4) >> 16;   /* +0 size, +4 (type << 16) | 1, +8 pending */

    qemu_log_mask(LOG_UNIMP, "psp2.secmon: kprx_auth type %u ctx 0x%" HWADDR_PRIx "\n", type, ctx);

    switch (type) {
    case 1: {   /* self_auth_header: accept, retain its claimed identity, and mark it plain */
        uint32_t range_count = secmon_ld32(ctx + 0x170);
        hwaddr ranges = secmon_ld32(ctx + 0x174);

        /*
         * Real kprx_auth returns SceSelfAuthInfo at ctx+0xd8.  The fake-SELF path used to leave
         * it zero, so user processes lost their program authority ID and PfsMgr refused vs0
         * access.  Fake SELFs are already trusted by this stand-in; carry the authority ID from
         * their application-info record into the authenticated result as well.  AuthMgr passes
         * the header as a physical-range vector; its first range starts at the SELF header.
         */
        if (range_count && ranges) {
            hwaddr self = secmon_ld32(ranges);
            uint32_t range_size = secmon_ld32(ranges + 4);

            if (range_size >= 0x58 && secmon_ld32(self) == 0x00454353) {
                uint64_t header_size = secmon_ld64(self + 0x10);
                uint64_t appinfo = secmon_ld64(self + 0x38);

                if (appinfo <= header_size && 0x20 <= header_size - appinfo &&
                    appinfo <= range_size && 0x20 <= range_size - appinfo) {
                    secmon_st64(ctx + 0xd8, secmon_ld64(self + appinfo));
                }
            }
        }
        secmon_st32(ctx + 0xe8, 0x40);
        break;
    }
    case 2:     /* self_setup_authseg: segment descriptor 2 = compressed plaintext */
        secmon_st32(ctx + 0x44, 2);
        break;
    case 3:     /* self_load_block: nothing to decrypt */
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "psp2.secmon: kprx_auth request type %u\n", type);
        break;
    }
}

/*
 * update_service_sm command 0xb0002 authenticates and decrypts one 32-byte
 * Syscon secure-NVS record in place.  Its XTS keys are provisioned per console
 * and are unavailable to an emulator assembled from public firmware.  Expose
 * the device-independent result needed by this firmware instead of inventing
 * ciphertext or weakening the ARM-side consumer: decoded record 3 contains
 * the installed system-package version at byte offset 8. Record 1, which
 * UpdateMgr reads when an application is launched, carries the versions of
 * system packages 1/0x15 and 9 for both slots (its table at 0x8100cd98). It is
 * returned as never written: UpdateMgr's 0x8100820c reads 0xdeadbeef as
 * unset and supplies 0x03650000 for those packages itself. With the record
 * failing instead, the launch ended in the dialog C1-6509-0.
 *
 * sm_comm places the service payload at ctx+0x40.  The MeP service's handler
 * dispatches on +0x00 (operation) and takes the record number from +0x04;
 * operation 1 returns the decoded 32-byte record at +0x08.  The outer request
 * therefore has the command at ctx+4, operation at ctx+0x40, record at
 * ctx+0x44, and the response at ctx+0x48.
 */
bool psp2_hle_update_service(hwaddr ctx)
{
    uint32_t size = secmon_ld32(ctx);
    uint32_t command = secmon_ld32(ctx + 4);
    uint32_t operation = secmon_ld32(ctx + 0x40);
    uint32_t record = secmon_ld32(ctx + 0x44);
    uint8_t decoded[0x20] = { 0 };


    if (command != 0xb0002 || size < 0x68 || (record != 1 && record != 3) ||
        (operation != 0 && operation != 1)) {
        return false;
    }

    if (operation == 1 && record == 1) {
        for (unsigned i = 0; i < sizeof(decoded); i += 4) {
            stl_le_p(decoded + i, 0xdeadbeef);
        }
        secmon_st32(ctx + 8, 0);
        address_space_write(&address_space_memory, ctx + 0x48,
                            MEMTXATTRS_UNSPECIFIED, decoded, sizeof(decoded));
        qemu_log_mask(LOG_UNIMP, "psp2.secmon: update_service record 1 decode -> unset\n");
    } else if (operation == 1) {
        stl_le_p(decoded + 8, 0x01000010);
        secmon_st32(ctx + 8, 0);
        address_space_write(&address_space_memory, ctx + 0x48,
                            MEMTXATTRS_UNSPECIFIED, decoded, sizeof(decoded));
        qemu_log_mask(LOG_UNIMP,
                      "psp2.secmon: update_service record 3 decode -> "
                      "SPKG version 0x01000010\n");
    }
    return true;
}

/*
 * authmgr_sm command 0x70001 (ksceSblAuthMgrDecBindData) derives the PFS klicensee
 * from rif+0xa0 using a per-console NPDRM key that is not part of a firmware dump
 * Full-secure CMEP overwrites
 * the crafted request before this reply hook runs, so a plaintext npdrm-klicensee is
 * preferred. The older npdrm-root path remains for flows where rif+0xa0 survives.
 *
 * Wire format:
 * the request buffer has size at +0x00, command at +0x04 (service nr << 16 | 1),
 * status at +0x08, and the payload at +0x40: the output-buffer PA pair produced by
 * ksceKernelVARangeToPARange (buffer, length), then the aux pair.  The genuine
 * MeP service DMAs the derived key into that output buffer; by the time its reply
 * COPY reaches psp2_maika_bm the buffer holds a wrong-key result, so rewrite it
 * and report success.
 */
bool psp2_hle_npdrm(hwaddr ctx)
{
    uint32_t size = secmon_ld32(ctx);
    uint32_t command = secmon_ld32(ctx + 4);
    uint32_t data_pa, data_len;
    uint8_t in[16], out[16];
    AES_KEY aes;

    if (command != 0x70001) {
        return false;
    }
    if (!psp2_npdrm_klicensee_set && !psp2_npdrm_root_set) {
        qemu_log_mask(LOG_UNIMP,
                      "psp2.secmon: DecBindData reply without npdrm-klicensee or npdrm-root; "
                      "genuine (wrong-key) result stands\n");
        return true;
    }

    data_pa = secmon_ld32(ctx + 0x40);
    data_len = secmon_ld32(ctx + 0x44);
    if (data_len < sizeof(in) || !data_pa) {
        qemu_log_mask(LOG_UNIMP,
                      "psp2.secmon: DecBindData reply size=%08x out=%08x+%08x; not patched\n",
                      size, data_pa, data_len);
        return true;
    }

    address_space_read(&address_space_memory, data_pa,
                       MEMTXATTRS_UNSPECIFIED, in, sizeof(in));
    if (psp2_npdrm_klicensee_set) {
        memcpy(out, psp2_npdrm_klicensee, sizeof(out));
    } else {
        AES_set_decrypt_key(psp2_npdrm_root, 128, &aes);
        AES_decrypt(in, out, &aes);
    }
    address_space_write(&address_space_memory, data_pa,
                        MEMTXATTRS_UNSPECIFIED, out, sizeof(out));
    secmon_st32(ctx + 8, 0);

    if (getenv("PSP2_NPDRM_TRACE")) {
        fprintf(stderr, "psp2.secmon: DecBindData out=%08x in=%02x%02x%02x%02x"
                "%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x ->"
                " %02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x\n",
                data_pa,
                in[0], in[1], in[2], in[3], in[4], in[5], in[6], in[7],
                in[8], in[9], in[10], in[11], in[12], in[13], in[14], in[15],
                out[0], out[1], out[2], out[3], out[4], out[5], out[6], out[7],
                out[8], out[9], out[10], out[11], out[12], out[13], out[14], out[15]);
    }
    qemu_log_mask(LOG_UNIMP, "psp2.secmon: DecBindData -> emulator klicensee\n");
    return true;
}

/*
 * Appmgr launch probes for PSP2_APP_TRACE=1, mirroring the npdrm banner trick:
 * "[SceAppMgr ... ]:text=0x........" means the module text is resident.  Offsets
 * are firmware addresses minus 0x81000000; probe id 1 is the
 * deci4p launch entry and arms the deep set on its first hit.
 */
void psp2_appmgr_probe_install(uint32_t text_va)
{
    static const struct {
        uint32_t off;
        uint8_t id;
        uint8_t deep;
    } probes[] = {
        { 0xda80, 1, 0 },   /* SceAppMgrForDriver_1B6C2FED: deci4p launch entry */
        { 0xc4f0, 22, 0 },  /* ksceAppMgrLaunchAppByPath: deci4p path launch entry */
        { 0xce5c, 4, 1 },   /* 0x8100ce5c: shell launch-by-name */
        { 0xd070, 5, 1 },   /* 0x8100d070: shell launch-by-name (2) */
        { 0xb734, 2, 1 },   /* 0x8100b734: app slot alloc */
        { 0x140d8, 3, 1 },  /* 0x810140d8: launch request enqueue (cmd 6) */
        { 0xbf38, 6, 1 },   /* 0x8100bf38: launch core */
        { 0x2504, 7, 1 },   /* 0x81002504: process launcher */
        { 0x20e4, 8, 1 },   /* 0x810020e4: process launch helper */
        { 0x224f4, 9, 1 },  /* 0x810224f4: path resolve + mount */
        { 0x15028, 10, 1 }, /* 0x81015028: param.sfo reader */
        { 0x19a14, 11, 1 }, /* 0x81019a14: rif resolver */
        { 0x19e60, 12, 1 }, /* 0x81019e60: app mount worker */
        { 0x17c40, 13, 1 }, /* 0x81017c40 */
        { 0x16314, 14, 1 }, /* 0x81016314 */
        { 0x1642c, 23, 1 }, /* 0x8101642c: read and verify one rif */
        { 0x15890, 15, 1 }, /* 0x81015890 */
        { 0x14fbc, 16, 1 }, /* 0x81014fbc */
        { 0x1be1c, 17, 1 }, /* 0x8101be1c */
        { 0x32b8, 18, 1 },  /* SceAppMgrForDriver_1574E1A4: kscePfsMount API */
        { 0x3344, 19, 1 },  /* 0x81003344: slot mode getter */
        { 0x33d0, 20, 1 },  /* 0x810033d0: free-slot getter */
        { 0x14f4, 21, 1 },  /* 0x810014f4: slot state request */
        { 0x22844, 24, 1 }, /* after 0x81015a10: normalized path result */
        { 0x228ba, 25, 1 }, /* after 0x81019d5c: PFS/clearsign test result */
        { 0x228e4, 26, 1 }, /* after 0x81019a14: rif resolver result */
        { 0xdb4e, 27, 1 },  /* after 0x8100b734: title slot allocation result */
        { 0xdb52, 28, 1 },  /* title callback completed: r6 is launch result */
        { 0xdaba, 29, 1 },  /* SceAppMgrForDriver_1B6C2FED return value */
        { 0xce9a, 30, 1 },  /* 0x8100ce5c shell launch return value */
        { 0xd0ae, 31, 1 },  /* 0x8100d070 shell launch return value */
        { 0x19818, 32, 1 }, /* 0x81019818: resolve one license directory */
        { 0x1984e, 33, 1 }, /* license directory stat result */
        { 0x1988a, 34, 1 }, /* fixed RIF-name result */
        { 0x19900, 35, 1 }, /* account RIF-name result */
        { 0x199c0, 36, 1 }, /* 0x81019818 return value */
        { 0x164fa, 37, 1 }, /* after ksceNpDrmGetRifInfo */
        { 0x165a6, 38, 1 }, /* after ksceNpDrmGetRifVitaKey */
        { 0x1662e, 39, 1 }, /* 0x8101642c return value */
        { 0x1ab6e, 40, 1 }, /* after kscePfsMount in 0x81019e60 */
    };
    static bool done;
    CPUState *cpu = current_cpu;

    if (done || !PSP2_ENV_SET("PSP2_APP_TRACE")) {
        return;
    }
    if (!cpu) {
        qemu_log_mask(LOG_UNIMP, "psp2.secmon: appmgr probe install: no CPU\n");
        return;
    }
    done = true;

    for (unsigned i = 0; i < ARRAY_SIZE(probes); i++) {
        uint32_t va = text_va + probes[i].off;
        uint16_t orig;

        if (cpu_memory_rw_debug(cpu, va, &orig, sizeof(orig), false) != 0) {
            qemu_log_mask(LOG_UNIMP,
                          "psp2.secmon: appmgr probe %u: read @%08x failed\n",
                          probes[i].id, va);
            continue;
        }
        if (!psp2_probe_add(va, probes[i].id, orig)) {
            continue;
        }
        if (!probes[i].deep) {
            psp2_probe_arm_va(cpu, va);
        }
    }
    queue_tb_flush(cpu);
    qemu_log_mask(LOG_UNIMP,
                  "psp2.secmon: appmgr probes installed (text=%08" PRIx32 ")\n",
                  text_va);
}

/*
 * Replace SceNpDrm's four rif RSA moduli with our own root's.  Called from the
 * UART banner watch (psp2-io.c) once the kernel has loaded the module: the text
 * is resident and no rif has been verified yet, so the genuine signature check
 * from here on accepts licences signed by tools/mkrif.py's private key.  Writes
 * go through cpu_memory_rw_debug on the printing CPU, whose kernel translation
 * covers the module text VA regardless of which CPU happens to print.
 */
void psp2_pfsmgr_probe_install(uint32_t text_va)
{
    static const struct {
        uint32_t off;
        uint8_t id;
    } probes[] = {
        { 0xd0, 53 }, /* kscePfsMount2 entry: r2 points to the key */
        { 0x164, 41 }, /* after 0x81000b84 mount-state setup */
        { 0x21a, 42 }, /* after vfsMountForPFS */
        { 0x542, 43 }, /* after kscePfsMount2 */
        { 0x55c, 44 }, /* after kscePfsApprove */
        { 0x1102, 45 }, /* GDSD VFS callback 0 return */
        { 0x1116, 46 }, /* GDSD VFS callback 1 return */
        { 0x115a, 47 }, /* GDSD VFS callback 2 return */
        { 0x3912, 48 }, /* after files.db initialization */
        { 0xff2c, 49 }, /* files.db vnode open result */
        { 0xff60, 50 }, /* files.db header read result */
        { 0xff94, 51 }, /* files.db authenticated parse result */
        { 0x10032, 52 }, /* files.db type-specific integrity result */
        { 0x12850, 54 }, /* files.db parser entry: r2 points to HMAC key */
        { 0x12998, 55 }, /* result of files.db header HMAC comparison */
        { 0x129f8, 56 }, /* result of files.db root digest comparison */
    };
    static bool done;
    CPUState *cpu = current_cpu;

    if (done || !PSP2_ENV_SET("PSP2_APP_TRACE") || !cpu) {
        return;
    }
    done = true;
    for (unsigned i = 0; i < ARRAY_SIZE(probes); i++) {
        uint32_t va = text_va + probes[i].off;
        uint16_t orig;

        if (cpu_memory_rw_debug(cpu, va, &orig, sizeof(orig), false) != 0 ||
            !psp2_probe_add(va, probes[i].id, orig)) {
            continue;
        }
    }
    qemu_log_mask(LOG_UNIMP,
                  "psp2.secmon: pfsmgr probes installed (text=%08" PRIx32 "\n",
                  text_va);
}

void psp2_npdrm_patch_moduli(uint32_t text_va)
{
    static const unsigned offsets[4] = { 0xfd64, 0xfe64, 0xff64, 0x10064 };
    static bool done;
    CPUState *cpu = current_cpu;

    if (done || !psp2_npdrm_rsa_root_set) {
        return;
    }
    if (!cpu) {
        qemu_log_mask(LOG_UNIMP, "psp2.secmon: npdrm patch: no current CPU\n");
        return;
    }
    done = true;

    for (unsigned i = 0; i < 4; i++) {
        uint32_t addr = text_va + offsets[i];
        if (cpu_memory_rw_debug(cpu, addr, psp2_npdrm_rsa_root, 0x100, true) != 0) {
            qemu_log_mask(LOG_UNIMP,
                          "psp2.secmon: npdrm modulus patch failed @%08x\n", addr);
            continue;
        }
    }
    qemu_log_mask(LOG_UNIMP,
                  "psp2.secmon: SceNpDrm rif moduli replaced with own root "
                  "(text=%08" PRIx32 ")\n", text_va);
}

static void psp2_secure_module_call(hwaddr ctx)
{
    if (!psp2_hle_update_service(ctx) && !psp2_hle_npdrm(ctx)) {
        psp2_kprx_auth(ctx);
    }
}

/* Secure kernel services. Unknown ids are logged (-d unimp) and answered with 0. */
/*
 * Secure kernel services. NSKBL and the kernel (SceSblSmschedProxy plus SceSblSsSmComm) speak
 * the same protocol over the mailbox registered with SMC 0x101: a request ring of eight
 * 0x80-byte slots at +0x000, a response ring of eight at +0x400 and a header at +0x800 whose
 * first word is the index of the response just written. A call names its slot by index, the
 * answer lands in the same slot, and asynchronous results ("Cry2Arm interrupts") come back as
 * a completion record plus SGI 4.
 *
 * Unknown ids are logged (-d unimp) and answered with 0.
 */
static uint32_t psp2_secmon_call(Psp2SecmonState *s, int cpu, uint32_t id, uint32_t *a)
{
    hwaddr slot;
    uint32_t ep;

    qemu_log_mask(LOG_UNIMP, "psp2.secmon: cpu%d SMC 0x%x(0x%08x, 0x%08x, 0x%08x, 0x%08x)\n",
                  cpu, id, a[0], a[1], a[2], a[3]);

    switch (id) {
    case 0x103:     /* reset notify: first call from NSKBL, the point where SBL's GIC state must
                     * be in place (NSKBL never programs the GIC itself). */
        psp2_secmon_gic_setup();
        return 0;
    case 0x101:     /* shared mailbox memory: a[0] physical, a[2] as the caller maps it */
        s->mbox_pa = a[0];
        s->mbox_va = a[2];
        return 0;
    case 0x117:     /* SceCdramInit: only the kernel makes this call */
        s->handed_over = true;
        return 0;

    case 0x12d:     /* Invoke: start secure module a[0], request record in slot a[3] */
        slot = psp2_secmon_slot(s, a[3]);
        if (!slot) {
            return 0x800f0416;
        }
        ep = s->next_ep++ & 15;
        s->ep_id[ep] = secmon_ld32(slot + 0x10);    /* word 4: the caller's request id */
        secmon_st32(slot + 0x14, 0x100 + ep);       /* word 5: the session handle */
        /* Cry2Arm interrupt 0 carrying 2: the secure module is running */
        psp2_secmon_complete(s, cpu, 0, s->ep_id[ep], 2, 0, 0, 2, 0);
        return 0;

    case 0x133:     /* CallFunc(handle, command, argument): the kprx_auth doorbell */
        ep = a[0] - 0x100;
        if (!s->mbox_pa || ep >= 16) {
            return 0x800f0416;
        }
        if ((secmon_ld32((a[2] & ~3u) + 4) >> 16) == 0xffff) {
            /* session close: the completion is a wake event on the request, not a callback */
            psp2_secmon_complete(s, cpu, a[1], s->ep_id[ep], 1, 1, 0, 0, (a[2] & ~3u) + 8);
        } else {
            psp2_secure_module_call(a[2] & ~3u);
            psp2_secmon_complete(s, cpu, a[1], s->ep_id[ep], 2, 0, 0, 0, (a[2] & ~3u) + 8);
        }
        return 0;

    case 0x12e:     /* Wait: two result words into slot a[1]; answer "session closed" */
        slot = psp2_secmon_slot(s, a[1]);
        if (slot) {
            secmon_st32(slot + 0x0, 0);
            secmon_st32(slot + 0x4, 10);
        }
        return 0;
    case 0x12f:     /* GetStatus: two status words into slot a[1] */
        slot = psp2_secmon_slot(s, a[1]);
        if (slot) {
            secmon_st32(slot + 0x0, 0);
            secmon_st32(slot + 0x4, 0);
        }
        return 0;
    case 0x134:     /* GetCommandF00DRegister: one word into slot a[2] */
        slot = psp2_secmon_slot(s, a[2]);
        if (slot) {
            secmon_st32(slot, 0);
        }
        return 0;
    case 0x137:     /* ReadCry2Arm(handle, index): the response word into slot a[2] */
        slot = psp2_secmon_slot(s, a[2]);
        if (slot) {
            secmon_st32(slot, 1);
        }
        return 0;

    case 0x13a:     /* acknowledge the outstanding completion record */
        s->outstanding = false;
        psp2_secmon_kick(s);
        return 0;

    case 0x130:     /* ChangeF00DStatus */
    case 0x135:
    case 0x136:     /* WriteCry2Arm(handle, index, value) */
    case 0x138:     /* EnableCry2ArmInterrupt(handle, index) */
    case 0x139:     /* DisableCry2ArmInterrupt(handle, index) */
    case 0x13b:     /* the proxy is shutting down */
        return 0;

    default:
        /*
         * Everything not listed above is answered "ok" without doing anything:
         * over a boot the firmware asks for 0x110(1,1) - Venezia power, start -
         * three 0x114, two 0x11b and two 0x13c (sm_comm flush, benign).
         */
        return 0;
    }
}

static uint64_t psp2_secmon_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2SecmonState *s = opaque;
    int cpu = psp2_secmon_cpu();

    switch (addr) {
    case 0x00: case 0x04: case 0x08: case 0x0c: case 0x10:
        return s->args[cpu][addr / 4];
    case 0x18:
        return s->result[cpu];
    default:
        return 0;
    }
}

static void psp2_secmon_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2SecmonState *s = opaque;
    int cpu = psp2_secmon_cpu();

    switch (addr) {
    case 0x00: case 0x04: case 0x08: case 0x0c:
        s->args[cpu][addr / 4] = value;
        break;
    case 0x10:
        s->args[cpu][4] = value;
        s->result[cpu] = psp2_secmon_call(s, cpu, value, s->args[cpu]);
        break;
    default:
        break;
    }
}

static const MemoryRegionOps psp2_secmon_ops = {
    .read = psp2_secmon_read,
    .write = psp2_secmon_write,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};


static int psp2_secmon_post_load(void *opaque, int version_id)
{
    Psp2SecmonState *s = opaque;
    CPUState *cs;

    if (s->head > 7 || s->qtail - s->qhead > ARRAY_SIZE(s->queue)) {
        return -EINVAL;
    }
    /*
     * Queue again whatever was queued but had not run when the state was saved,
     * in a new epoch so that anything still queued from before the load does
     * nothing.
     */
    s->work_epoch++;
    if (s->deliver_queued) {
        cs = qemu_get_cpu(s->queue[s->qhead & 7].cpu);
        if (cs) {
            async_run_on_cpu(cs, psp2_secmon_deliver, RUN_ON_CPU_HOST_ULONG(s->work_epoch));
        }
    }
    CPU_FOREACH(cs) {
        if (cs->cpu_index < PSP2_NCPUS && s->gic_setup_queued[cs->cpu_index]) {
            async_run_on_cpu(cs, psp2_secmon_gic_cpu_setup,
                             RUN_ON_CPU_HOST_ULONG(s->work_epoch));
        }
    }
    return 0;
}

static const VMStateDescription vmstate_psp2_secmon_rec = {
    .name = "psp2.secmon-record",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT32(cpu, Psp2SecmonRec),
        VMSTATE_UINT32(chan, Psp2SecmonRec),
        VMSTATE_UINT32(id, Psp2SecmonRec),
        VMSTATE_UINT32(flags, Psp2SecmonRec),
        VMSTATE_UINT32(evf, Psp2SecmonRec),
        VMSTATE_UINT32(res0, Psp2SecmonRec),
        VMSTATE_UINT32(res1, Psp2SecmonRec),
        VMSTATE_UINT64(result, Psp2SecmonRec),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_psp2_secmon = {
    .name = "psp2.secmon",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = psp2_secmon_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_2DARRAY(args, Psp2SecmonState, PSP2_NCPUS, 5),
        VMSTATE_UINT32_ARRAY(result, Psp2SecmonState, PSP2_NCPUS),
        VMSTATE_BOOL(handed_over, Psp2SecmonState),
        VMSTATE_UINT64(mbox_pa, Psp2SecmonState),
        VMSTATE_UINT32(mbox_va, Psp2SecmonState),
        VMSTATE_UINT32(head, Psp2SecmonState),
        VMSTATE_UINT32(next_ep, Psp2SecmonState),
        VMSTATE_UINT32_ARRAY(ep_id, Psp2SecmonState, 16),
        VMSTATE_TIMER_PTR(timer, Psp2SecmonState),
        VMSTATE_STRUCT_ARRAY(queue, Psp2SecmonState, 8, 1,
                             vmstate_psp2_secmon_rec, Psp2SecmonRec),
        VMSTATE_UINT32(qhead, Psp2SecmonState),
        VMSTATE_UINT32(qtail, Psp2SecmonState),
        VMSTATE_BOOL(outstanding, Psp2SecmonState),
        VMSTATE_BOOL(deliver_queued, Psp2SecmonState),
        VMSTATE_BOOL_ARRAY(gic_setup_queued, Psp2SecmonState, PSP2_NCPUS),
        VMSTATE_END_OF_LIST()
    }
};

void psp2_add_secmon(MemoryRegion *sysmem)
{
    Psp2SecmonState *s = g_new0(Psp2SecmonState, 1);
    MemoryRegion *mr = g_new(MemoryRegion, 1);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_secmon_timer, s);
    psp2_secmon = s;
    vmstate_register(NULL, 0, &vmstate_psp2_secmon, s);
    memory_region_init_io(mr, NULL, &psp2_secmon_ops, s, "psp2.secmon", 0x1000);
    memory_region_add_subregion_overlap(sysmem, PSP2_SECMON_BASE, mr, 1);
    rom_add_blob_fixed("psp2.monitor", psp2_monitor_stub, sizeof(psp2_monitor_stub),
                       PSP2_MONITOR_STUB);
}
