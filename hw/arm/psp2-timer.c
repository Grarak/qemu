/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") machine: the long-range and word timers
 */


#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/seqlock.h"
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
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "target/arm/cpu-qom.h"
#include "psp2.h"

/* --------------------------------------------------------------------------------------
 * Timers. Two flavours share one device:
 *   long-range (64-bit) units at 0xE20B1000 + n*0x1000, IRQ 0x88 + n, n = 0..5:
 *     +0x00/+0x04 counter, +0x08/+0x0c compare, +0x10/+0x14 capture, +0x18 status (W1C),
 *     +0x1c control
 *   word (32-bit) units at 0xE20B7000 + n*0x1000, IRQ 0x80 + n, n = 0..7:
 *     +0x00 compare, +0x04 counter, +0x08 control, +0x0c capture, +0x14 status (W1C)
 * Control: bit0 enable, bit1 overflow interrupt, bits 2..4 compare-match mode
 * (bit4 reloads word counters on match), [23:20] clock
 * source (3 = 48 MHz), [31:24] prescaler (rate = source / (prescaler + 1)). Status bit1 =
 * compare match, bit0 = overflow. Unit 5 of the long-range block (0xE20B6000) is the system
 * time: NSKBL's get_time reads it, SceKernelThreadMgr treats it as microseconds and programs
 * absolute deadlines into its compare register without ever touching control, so every unit
 * resets to enabled, 48 MHz / 48 = 1 MHz, compare-match mode.
 */
#define PSP2_LRT_BASE       0xE20B1000
#define PSP2_LRT_UNITS      6
#define PSP2_LRT_IRQ        0x88
#define PSP2_WT_BASE        0xE20B7000
#define PSP2_WT_UNITS       8
#define PSP2_WT_IRQ         0x80
#define PSP2_TIMER_CTRL_RESET 0x2F30001D

typedef struct Psp2Timer {
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *qtimer;
    /*
     * Register reads run without the BQL: the kernel reads the system time tens of
     * thousands of times a second. Everything else holds the BQL and changes the
     * fields below inside this sequence lock, so a concurrent read retries.
     */
    QemuSeqLock seq;
    bool wide;
    int unit;
    uint32_t ctrl;
    uint64_t compare, capture, status;
    uint64_t base_ticks;    /* counter value at base_ns */
    int64_t base_ns;
    bool compare_fired;     /* a match is reported once, until the compare is written again */
} Psp2Timer;

static uint64_t psp2_timer_hz(Psp2Timer *t)
{
    uint32_t src = (t->ctrl >> 20) & 0xf;
    uint64_t f = (src == 0) ? 222000000 : 48000000;

    return f / ((t->ctrl >> 24) + 1);
}

static uint64_t psp2_timer_counter(Psp2Timer *t)
{
    uint64_t v = t->base_ticks;

    if (t->ctrl & 1) {
        int64_t dt = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - t->base_ns;
        v += muldiv64(dt, psp2_timer_hz(t), NANOSECONDS_PER_SECOND);
    }
    return t->wide ? v : (uint32_t)v;
}

static void psp2_timer_latch(Psp2Timer *t)
{
    t->base_ticks = psp2_timer_counter(t);
    t->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static void psp2_timer_update_irq(Psp2Timer *t)
{
    bool level = ((t->status & 2) && (t->ctrl & 0x1c)) || ((t->status & 1) && (t->ctrl & 2));

    qemu_set_irq(t->irq, level);
}

static bool psp2_timer_compare_armed(Psp2Timer *t)
{
    return t->compare != 0 && !(t->wide && t->compare == ~0ull);
}

/* Schedule the next future event: compare match or (word timers) counter wrap. */
static void psp2_timer_rearm(Psp2Timer *t)
{
    uint64_t cur, dt = 0;
    bool have = false;

    timer_del(t->qtimer);
    if (!(t->ctrl & 1)) {
        return;
    }
    cur = psp2_timer_counter(t);
    if (psp2_timer_compare_armed(t) && !t->compare_fired) {
        dt = t->compare > cur ? t->compare - cur : 0;
        have = true;
    }
    if (!t->wide) {
        uint64_t wrap = 0x100000000ull - cur;
        if (!have || wrap < dt) {
            dt = wrap;
            have = true;
        }
    }
    if (have) {
        int64_t ns = muldiv64(dt, NANOSECONDS_PER_SECOND, psp2_timer_hz(t));
        timer_mod(t->qtimer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + MAX(ns, 1000));
    }
}

/* Raise whatever the counter has reached; a match is reported once until re-armed. */
static void psp2_timer_fire(void *opaque)
{
    Psp2Timer *t = opaque;
    uint64_t cur = psp2_timer_counter(t);

    seqlock_write_begin(&t->seq);
    if (psp2_timer_compare_armed(t) && !t->compare_fired && cur >= t->compare) {
        t->status |= 2;
        t->compare_fired = true;
        if (!t->wide && (t->ctrl & 0x10)) {
            /*
             * Reload is separate from compare IRQ generation. Sony's secure
             * timer uses 0xdd00000d and reads the elapsed counter in its IRQ
             * handler to expire absolute deadlines; resetting in that mode
             * leaves every deadline in the future. 0x1d requests reload.
             */
            t->base_ticks = 0;
            t->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            t->compare_fired = false;
        }
    }
    if (!t->wide) {
        if (cur < t->base_ticks) {
            t->status |= 1;     /* 32-bit wrap */
        }
        psp2_timer_latch(t);
    }
    seqlock_write_end(&t->seq);
    psp2_timer_update_irq(t);
    psp2_timer_rearm(t);
}

static bool psp2_timer_read_reg(Psp2Timer *t, hwaddr addr, uint64_t *val)
{
    uint64_t cnt = psp2_timer_counter(t);

    if (t->wide) {
        switch (addr) {
        case 0x00: *val = (uint32_t)cnt; return true;
        case 0x04: *val = (uint32_t)(cnt >> 32); return true;
        case 0x08: *val = (uint32_t)t->compare; return true;
        case 0x0c: *val = (uint32_t)(t->compare >> 32); return true;
        case 0x10: *val = (uint32_t)t->capture; return true;
        case 0x14: *val = (uint32_t)(t->capture >> 32); return true;
        case 0x18: *val = t->status; return true;
        case 0x1c: *val = t->ctrl; return true;
        }
    } else {
        switch (addr) {
        case 0x00: *val = (uint32_t)t->compare; return true;
        case 0x04: *val = (uint32_t)cnt; return true;
        case 0x08: *val = t->ctrl; return true;
        case 0x0c: *val = (uint32_t)t->capture; return true;
        case 0x14: *val = t->status; return true;
        }
    }
    return false;
}

static uint64_t psp2_timer_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2Timer *t = opaque;
    uint64_t val = 0;
    unsigned start;
    bool known;

    do {
        start = seqlock_read_begin(&t->seq);
        known = psp2_timer_read_reg(t, addr, &val);
    } while (seqlock_read_retry(&t->seq, start));
    if (!known) {
        qemu_log_mask(LOG_UNIMP, "psp2.timer%c%d: read offset 0x%" HWADDR_PRIx "\n",
                      t->wide ? 'L' : 'W', t->unit, addr);
        return 0;
    }
    return val;
}

/* What a register write leaves to do once its state change is published. */
typedef enum Psp2TimerWrite {
    PSP2_TIMER_WRITE_UNIMP,
    PSP2_TIMER_WRITE_DONE,
    PSP2_TIMER_WRITE_IRQ,
    PSP2_TIMER_WRITE_REARM,
} Psp2TimerWrite;

static Psp2TimerWrite psp2_timer_write_reg(Psp2Timer *t, hwaddr addr, uint32_t v)
{
    if (t->wide) {
        switch (addr) {
        case 0x00: psp2_timer_latch(t); t->base_ticks = (t->base_ticks & ~0xffffffffull) | v; break;
        case 0x04: psp2_timer_latch(t); t->base_ticks = (t->base_ticks & 0xffffffffull) | ((uint64_t)v << 32); break;
        case 0x08:
            t->compare = (t->compare & ~0xffffffffull) | v;
            t->compare_fired = false;
            t->status &= ~2u;           /* a new deadline cancels a match not yet consumed */
            break;
        case 0x0c:
            t->compare = (t->compare & 0xffffffffull) | ((uint64_t)v << 32);
            t->compare_fired = false;
            t->status &= ~2u;
            break;
        case 0x10: t->capture = (t->capture & ~0xffffffffull) | v; return PSP2_TIMER_WRITE_DONE;
        case 0x14: t->capture = (t->capture & 0xffffffffull) | ((uint64_t)v << 32); return PSP2_TIMER_WRITE_DONE;
        case 0x18: t->status &= ~v; return PSP2_TIMER_WRITE_IRQ;
        case 0x1c: psp2_timer_latch(t); t->ctrl = v; break;
        default: return PSP2_TIMER_WRITE_UNIMP;
        }
    } else {
        switch (addr) {
        case 0x00: t->compare = v; t->compare_fired = false; t->status &= ~2u; break;
        case 0x04: psp2_timer_latch(t); t->base_ticks = v; break;
        case 0x08: psp2_timer_latch(t); t->ctrl = v; break;
        case 0x0c: t->capture = v; return PSP2_TIMER_WRITE_DONE;
        case 0x14: t->status &= ~v; return PSP2_TIMER_WRITE_IRQ;
        default: return PSP2_TIMER_WRITE_UNIMP;
        }
    }
    return PSP2_TIMER_WRITE_REARM;
}

static void psp2_timer_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2Timer *t = opaque;
    uint32_t v = value;
    BQL_LOCK_GUARD();
    Psp2TimerWrite next;

    seqlock_write_begin(&t->seq);
    next = psp2_timer_write_reg(t, addr, v);
    seqlock_write_end(&t->seq);

    switch (next) {
    case PSP2_TIMER_WRITE_UNIMP:
        qemu_log_mask(LOG_UNIMP, "psp2.timer%c%d: write offset 0x%" HWADDR_PRIx " value 0x%x\n",
                      t->wide ? 'L' : 'W', t->unit, addr, v);
        break;
    case PSP2_TIMER_WRITE_DONE:
        break;
    case PSP2_TIMER_WRITE_IRQ:
        psp2_timer_update_irq(t);
        break;
    case PSP2_TIMER_WRITE_REARM:
        /*
         * Never decide a compare match inside a register write: the guest programs the
         * 64-bit compare as two stores, and the intermediate value can look long overdue.
         * Re-arm instead, so a match that is already due is reported from the timer
         * callback a moment later, by which time both halves have been written.
         */
        psp2_timer_update_irq(t);
        psp2_timer_rearm(t);
        break;
    }
}

static const MemoryRegionOps psp2_timer_ops = {
    .read = psp2_timer_read,
    .write = psp2_timer_write,
    /* An ldrd of the 64-bit counter is split into two words. */
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static void psp2_timer_reset(void *opaque)
{
    Psp2Timer *t = opaque;

    timer_del(t->qtimer);
    seqlock_write_begin(&t->seq);
    t->ctrl = PSP2_TIMER_CTRL_RESET;
    t->compare = 0;
    t->capture = 0;
    t->status = 0;
    t->base_ticks = 0;
    t->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    t->compare_fired = false;
    seqlock_write_end(&t->seq);
    psp2_timer_update_irq(t);
}

static const VMStateDescription vmstate_psp2_timer = {
    .name = "psp2.timer",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctrl, Psp2Timer),
        VMSTATE_UINT64(compare, Psp2Timer),
        VMSTATE_UINT64(capture, Psp2Timer),
        VMSTATE_UINT64(status, Psp2Timer),
        VMSTATE_UINT64(base_ticks, Psp2Timer),
        VMSTATE_INT64(base_ns, Psp2Timer),
        VMSTATE_BOOL(compare_fired, Psp2Timer),
        VMSTATE_TIMER_PTR(qtimer, Psp2Timer),
        VMSTATE_END_OF_LIST()
    }
};

static void psp2_add_timer(MemoryRegion *sysmem, hwaddr base, qemu_irq irq, bool wide, int unit)
{
    Psp2Timer *t = g_new0(Psp2Timer, 1);
    char name[16];

    t->irq = irq;
    t->wide = wide;
    t->unit = unit;
    seqlock_init(&t->seq);
    t->qtimer = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_timer_fire, t);
    snprintf(name, sizeof(name), "psp2.timer%c%d", wide ? 'L' : 'W', unit);
    memory_region_init_io(&t->iomem, NULL, &psp2_timer_ops, t, name, 0x1000);
    memory_region_enable_lockless_io(&t->iomem);
    /* Reads only sample the state; writes can change the interrupt line. */
    memory_region_set_cpu_neutral_io(&t->iomem, true, false);
    memory_region_add_subregion_overlap(sysmem, base, &t->iomem, 1);
    qemu_register_reset(psp2_timer_reset, t);
    /* Long-range units are instances 0..5, word units follow them. */
    vmstate_register(NULL, wide ? unit : PSP2_LRT_UNITS + unit, &vmstate_psp2_timer, t);
}


void psp2_add_timers(MemoryRegion *sysmem, qemu_irq *pic)
{
    int n;

    for (n = 0; n < PSP2_LRT_UNITS; n++) {
        psp2_add_timer(sysmem, PSP2_LRT_BASE + n * 0x1000, PSP2_IRQ(pic, PSP2_LRT_IRQ + n),
                       true, n);
    }
    for (n = 0; n < PSP2_WT_UNITS; n++) {
        psp2_add_timer(sysmem, PSP2_WT_BASE + n * 0x1000, PSP2_IRQ(pic, PSP2_WT_IRQ + n),
                       false, n);
    }
}
