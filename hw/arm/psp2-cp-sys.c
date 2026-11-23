/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * DevKit CP board (GROVER): EMMA Mobile1-S system blocks and UARTs.
 *
 * The interrupt controller, the timers and watchdog, the SMU clock and reset
 * controller, the GIO pins, the pin controller (CHG) and the DDR controller,
 * modelled from what the CP firmware does with them: miniboot, NBL stage 2 and
 * the "mp200" Linux 2.6.23 BSP.  Behaviour the firmware does not show is left out: registers nothing
 * reads back are plain storage, and unknown offsets are logged with -d unimp.
 *
 * The three UARTs are 8250s behind the register layout of the kernel's NEC
 * serial access method.
 */
#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/char/serial.h"
#include "hw/core/irq.h"
#include "hw/core/ptimer.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "psp2-cp.h"

OBJECT_DECLARE_SIMPLE_TYPE(Psp2CpSysState, PSP2_CP_SYS)
OBJECT_DECLARE_SIMPLE_TYPE(Psp2CpUartState, PSP2_CP_UART)

enum {
    CP_TI0,
    CP_TI2,
    CP_TI3,
    CP_TW0,
    CP_TG0,
    CP_NTIMERS = CP_TG0 + 6,
};

/* 0xE7FF + 1 ticks at this rate are the kernel's 10 ms tick. */
#define CP_TIMER_FAST_HZ    5939200
#define CP_TIMER_SLOW_HZ    32000

#define CP_SMU_SIZE         0x1000
#define CP_CHG_SIZE         0x1000
#define CP_MEMC_SIZE        0x3000
#define CP_GIO_NBLOCKS      4

typedef struct CpTimer {
    Psp2CpSysState *sys;
    ptimer_state *pt;
    unsigned index;
    int line;                   /* interrupt controller line, or -1 */
    uint32_t ctrl;
    uint32_t reload;
    uint32_t reg14;
} CpTimer;

typedef struct CpGio {
    uint32_t dir;               /* 1: the pin is an output */
    uint32_t latch;
    uint32_t input;             /* levels the board drives onto input pins */
    uint32_t level;             /* pin levels the edge detector last saw */
    uint32_t driven;            /* output levels last passed to the board (gio-out) */
    uint32_t iia;
    uint32_t ien;
    uint32_t pending;
    uint32_t idt[4];
} CpGio;

struct Psp2CpSysState {
    SysBusDevice parent_obj;

    MemoryRegion timer_mmio;
    MemoryRegion intc_mmio;
    MemoryRegion gio_mmio;
    MemoryRegion memc_mmio;
    MemoryRegion smu_mmio;
    MemoryRegion chg_mmio;
    qemu_irq cpu_irq;
    qemu_irq wdt_reset;
    qemu_irq gio_out[PSP2_CP_NGIO];     /* each pin's level while it is an output */

    uint32_t intc_enable[3];
    uint32_t intc_level[3];
    uint32_t intc_latch[3];
    uint32_t intc_84;

    CpTimer timer[CP_NTIMERS];
    uint32_t smu[CP_SMU_SIZE / 4];
    uint32_t chg[CP_CHG_SIZE / 4];
    uint32_t memc[CP_MEMC_SIZE / 4];
    CpGio gio[CP_GIO_NBLOCKS];
};

static void cp_unimp(const char *block, const char *access, hwaddr addr,
                     uint64_t value)
{
    qemu_log_mask(LOG_UNIMP, "psp2-cp.%s: unimplemented %s 0x%" HWADDR_PRIx
                  " = 0x%" PRIx64 "\n", block, access, addr, value);
}

/* Registers are 32 bits wide; narrower accesses read or replace one lane. */
static uint32_t cp_merge(uint32_t current, hwaddr addr, uint64_t value,
                         unsigned size)
{
    return size == 4 ? value : deposit32(current, (addr & 3) * 8, size * 8, value);
}

static uint64_t cp_lane(uint32_t value, hwaddr addr, unsigned size)
{
    return extract32(value, (addr & 3) * 8, size * 8);
}

/*
 * Interrupt controller, 96 lines in three banks.  IRQ entry scans the masked
 * pending registers for the lowest line, so there is no priority logic to
 * model.
 */

/* The lines the kernel gives its "INTC-edge" chip: 33-36, 39, 43-46, 54-61. */
static const uint32_t cp_intc_edge[3] = { 0, 0x3FC0789E, 0 };

static uint32_t cp_intc_raw(Psp2CpSysState *s, unsigned bank)
{
    return (s->intc_level[bank] & ~cp_intc_edge[bank]) | s->intc_latch[bank];
}

static void cp_intc_update(Psp2CpSysState *s)
{
    bool pending = false;
    unsigned bank;

    for (bank = 0; bank < 3; bank++) {
        pending |= (cp_intc_raw(s, bank) & s->intc_enable[bank]) != 0;
    }
    qemu_set_irq(s->cpu_irq, pending);
}

static void cp_intc_set_irq(void *opaque, int line, int level)
{
    Psp2CpSysState *s = opaque;
    unsigned bank = line / 32;
    uint32_t bit = BIT(line % 32);

    if (level) {
        if (!(s->intc_level[bank] & bit)) {
            s->intc_latch[bank] |= bit & cp_intc_edge[bank];
        }
        s->intc_level[bank] |= bit;
    } else {
        s->intc_level[bank] &= ~bit;
    }
    cp_intc_update(s);
}

static uint64_t cp_intc_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2CpSysState *s = opaque;
    uint32_t value;

    switch (addr & ~3) {
    case 0x000:     /* enable set */
        value = s->intc_enable[0];
        break;
    case 0x004:
        value = s->intc_enable[1];
        break;
    case 0x100:
        value = s->intc_enable[2];
        break;
    case 0x010:     /* raw status: +0x14 is read by mp200_gettimeoffset */
        value = cp_intc_raw(s, 0);
        break;
    case 0x014:
        value = cp_intc_raw(s, 1);
        break;
    case 0x108:
        value = cp_intc_raw(s, 2);
        break;
    case 0x018:     /* masked pending: the IRQ entry demux */
        value = cp_intc_raw(s, 0) & s->intc_enable[0];
        break;
    case 0x01C:
        value = cp_intc_raw(s, 1) & s->intc_enable[1];
        break;
    case 0x10C:
        value = cp_intc_raw(s, 2) & s->intc_enable[2];
        break;
    case 0x084:
        value = s->intc_84;
        break;
    case 0x008:     /* enable clear, edge acknowledge: write-only */
    case 0x00C:
    case 0x104:
    case 0x024:
        value = 0;
        break;
    default:
        cp_unimp("intc", "read", addr, 0);
        return 0;
    }
    return cp_lane(value, addr, size);
}

static void cp_intc_write(void *opaque, hwaddr addr, uint64_t data,
                          unsigned size)
{
    Psp2CpSysState *s = opaque;
    uint32_t value = cp_merge(addr == 0x084 ? s->intc_84 : 0, addr, data, size);

    switch (addr & ~3) {
    case 0x000:
        s->intc_enable[0] |= value;
        break;
    case 0x004:
        s->intc_enable[1] |= value;
        break;
    case 0x100:
        s->intc_enable[2] |= value;
        break;
    case 0x008:
        s->intc_enable[0] &= ~value;
        break;
    case 0x00C:
        s->intc_enable[1] &= ~value;
        break;
    case 0x104:
        s->intc_enable[2] &= ~value;
        break;
    case 0x024:     /* mp200_ack_irq; every edge line is in bank 1 */
        s->intc_latch[1] &= ~value;
        break;
    case 0x084:     /* written 1 by mp200_init_irq; meaning unknown */
        s->intc_84 = value;
        break;
    default:
        cp_unimp("intc", "write", addr, data);
        return;
    }
    cp_intc_update(s);
}

static const MemoryRegionOps cp_intc_ops = {
    .read = cp_intc_read,
    .write = cp_intc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/*
 * Timers.  Each channel counts up from 0 and wraps after its reload value,
 * which is the period minus one, raising its interrupt; the watchdog TW0
 * resets the CP instead.  Register use is from mp200_init_timer,
 * timer_set_clock, mp200_timer_start/_stop/_set_period, mp200_gettimeoffset and
 * mp200_wdt_*.
 */

static const int cp_timer_line[CP_NTIMERS] = {
    [CP_TI0] = 54,
    [CP_TI2] = -1,
    [CP_TI3] = -1,
    [CP_TW0] = -1,
    [CP_TG0] = 34, 35, 36, 44, 45, 46,
};

static uint32_t cp_timer_hz(Psp2CpSysState *s, unsigned index)
{
    if (index == CP_TW0) {
        /* SMU +0x138 bits 17:16 = 2 select 32 kHz (mp200_wdt_setup). */
        return (s->smu[0x138 / 4] & 0x30000) == 0x20000 ? CP_TIMER_SLOW_HZ
                                                        : CP_TIMER_FAST_HZ;
    }
    if (index >= CP_TG0) {
        /* SMU +0x148 has two bits per TG channel (mp200_timer_set_period). */
        return s->smu[0x148 / 4] & (3u << (4 * (index - CP_TG0)))
               ? CP_TIMER_SLOW_HZ : CP_TIMER_FAST_HZ;
    }
    return CP_TIMER_FAST_HZ;
}

static bool cp_timer_running(CpTimer *t)
{
    return (t->ctrl & 3) == 3 && t->reload;
}

static void cp_timer_expired(void *opaque)
{
    CpTimer *t = opaque;
    Psp2CpSysState *s = t->sys;

    if (!(t->ctrl & 4)) {
        return;
    }
    if (t->index == CP_TW0) {
        warn_report("psp2-cp: the watchdog expired and resets the CP");
        qemu_irq_pulse(s->wdt_reset);
    } else if (t->line >= 0) {
        cp_intc_set_irq(s, t->line, 1);
        cp_intc_set_irq(s, t->line, 0);
    }
}

static CpTimer *cp_timer_at(Psp2CpSysState *s, hwaddr addr)
{
    switch (addr & ~0xff) {
    case 0x0000:
        return &s->timer[CP_TI0];
    case 0x0200:
        return &s->timer[CP_TI2];
    case 0x0300:
        return &s->timer[CP_TI3];
    case 0x1000:
        return &s->timer[CP_TW0];
    case 0x2000 ... 0x2500:
        return &s->timer[CP_TG0 + ((addr - 0x2000) >> 8)];
    }
    return NULL;
}

/* The count up from 0; the ptimer holds the ticks left to the reload value. */
static uint32_t cp_timer_count(CpTimer *t)
{
    return t->reload - ptimer_get_count(t->pt);
}

static bool cp_timer_reg(CpTimer *t, hwaddr reg, uint32_t *value)
{
    switch (reg) {
    case 0x00:
        *value = t->ctrl;
        return true;
    case 0x04:
        *value = 0;
        return true;
    case 0x08:
        *value = t->reload;
        return true;
    case 0x0C:
        *value = cp_timer_count(t);
        return true;
    case 0x14:
        *value = t->reg14;
        return true;
    }
    return false;
}

static uint64_t cp_timer_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2CpSysState *s = opaque;
    CpTimer *t = cp_timer_at(s, addr);
    uint32_t value;

    if (!t || !cp_timer_reg(t, addr & 0xfc, &value)) {
        cp_unimp("timer", "read", addr, 0);
        return 0;
    }
    return cp_lane(value, addr, size);
}

static void cp_timer_write(void *opaque, hwaddr addr, uint64_t data,
                           unsigned size)
{
    Psp2CpSysState *s = opaque;
    CpTimer *t = cp_timer_at(s, addr);
    uint32_t value;

    if (!t || !cp_timer_reg(t, addr & 0xfc, &value)) {
        cp_unimp("timer", "write", addr, data);
        return;
    }
    value = cp_merge((addr & 0xfc) == 0x04 ? 0 : value, addr, data, size);

    ptimer_transaction_begin(t->pt);
    switch (addr & 0xfc) {
    case 0x00:
        /*
         * 7 starts a channel and 0 stops it.  Bit 1 reads back as running:
         * mp200_timer_set_period refuses to change the period then.  Bit 2
         * gates the expiry output, the interrupt or the watchdog's reset.
         */
        t->ctrl = value;
        if (cp_timer_running(t)) {
            ptimer_set_freq(t->pt, cp_timer_hz(s, t->index));
            ptimer_run(t->pt, 0);
        } else {
            ptimer_stop(t->pt);
        }
        break;
    case 0x04:
        /* 2 restarts the count: timer_set_clock, mp200_wdt_ping. */
        if (value & 2) {
            ptimer_set_count(t->pt, t->reload);
        }
        break;
    case 0x08:
        /*
         * The count carries over: timer_set_clock restarts it through +0x04
         * while NBL's reload value 0xFFFFFFFF is still set, then writes the
         * tick period, which the first period has to use.
         */
        ptimer_set_count(t->pt, value - cp_timer_count(t));
        t->reload = value;
        ptimer_set_limit(t->pt, value, 0);
        if (cp_timer_running(t)) {
            ptimer_run(t->pt, 0);
        }
        break;
    case 0x0C:
        cp_unimp("timer", "write to the count", addr, data);
        break;
    case 0x14:
        t->reg14 = value;
        break;
    }
    ptimer_transaction_commit(t->pt);
}

static const MemoryRegionOps cp_timer_ops = {
    .read = cp_timer_read,
    .write = cp_timer_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void cp_timer_update_rates(Psp2CpSysState *s)
{
    unsigned i;

    for (i = 0; i < CP_NTIMERS; i++) {
        ptimer_transaction_begin(s->timer[i].pt);
        ptimer_set_freq(s->timer[i].pt, cp_timer_hz(s, i));
        ptimer_transaction_commit(s->timer[i].pt);
    }
}

/*
 * SMU: clock gates, resets and clock control.  The gate and reset registers
 * change only the bits enabled in the write-enable register after them
 * (mp200_pmu_open_clockgate and friends).
 */

static bool cp_smu_has_write_enable(hwaddr reg)
{
    switch (reg) {
    case 0x004:     /* reset groups 5, 6, 7 */
    case 0x00C:
    case 0x018:
    case 0x1B4:     /* clock gate groups 0-3 */
    case 0x1BC:
    case 0x1C4:
    case 0x1CC:
    case 0x83C:     /* reset group 8 */
    case 0x84C:     /* clock gate group 4 */
        return true;
    }
    return false;
}

static uint64_t cp_smu_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2CpSysState *s = opaque;

    return cp_lane(s->smu[addr / 4], addr, size);
}

static void cp_smu_write(void *opaque, hwaddr addr, uint64_t data,
                         unsigned size)
{
    Psp2CpSysState *s = opaque;
    hwaddr reg = addr & ~3;
    uint32_t *r = &s->smu[reg / 4];
    uint32_t value = cp_merge(*r, addr, data, size);

    if (reg == 0x080) {
        /*
         * Power mode: the mode written to bits 3:0 shows in bits 11:8 once
         * the change is done, which cpu_v6_do_idle, mp200_change_normalx and
         * miniboot wait for.  The change takes no time here.
         */
        *r = (value & 0xf) | (value & 0xf) << 8;
    } else if (cp_smu_has_write_enable(reg)) {
        *r = (*r & ~r[1]) | (value & r[1]);
    } else {
        *r = value;
        if (reg == 0x138 || reg == 0x148) {
            cp_timer_update_rates(s);
        }
    }
}

static const MemoryRegionOps cp_smu_ops = {
    .read = cp_smu_read,
    .write = cp_smu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* CHG, the pin controller: pad settings and the boot mode straps. */

static uint64_t cp_chg_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2CpSysState *s = opaque;

    return cp_lane(s->chg[addr / 4], addr, size);
}

static void cp_chg_write(void *opaque, hwaddr addr, uint64_t data,
                         unsigned size)
{
    Psp2CpSysState *s = opaque;

    s->chg[addr / 4] = cp_merge(s->chg[addr / 4], addr, data, size);
}

static const MemoryRegionOps cp_chg_ops = {
    .read = cp_chg_read,
    .write = cp_chg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/*
 * The DDR controller at 0xC00A0000.  Miniboot's DDR init waits for MEMC2
 * +0x20 bit 1 and for +0x10 bits 9:8 to read 3; the controller is ready at
 * once here.
 */

static uint64_t cp_memc_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2CpSysState *s = opaque;
    uint32_t value = s->memc[addr / 4];

    switch (addr & ~3) {
    case 0x2010:
        value |= 0x300;
        break;
    case 0x2020:
        value |= 2;
        break;
    }
    return cp_lane(value, addr, size);
}

static void cp_memc_write(void *opaque, hwaddr addr, uint64_t data,
                          unsigned size)
{
    Psp2CpSysState *s = opaque;

    s->memc[addr / 4] = cp_merge(s->memc[addr / 4], addr, data, size);
}

static const MemoryRegionOps cp_memc_ops = {
    .read = cp_memc_read,
    .write = cp_memc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/*
 * GIO: 128 pins in four blocks of 32.  Each block raises two interrupt
 * controller lines, one per half (mp200_gio_init), and every pin has a 4-bit
 * trigger type in the IDT registers: 0 rising, 1 falling, 2 high, 3 low,
 * 4 both edges (mp200_gio_set_irq_type).
 */

static const hwaddr cp_gio_base[CP_GIO_NBLOCKS] = { 0x000, 0x040, 0x080, 0x200 };
static const uint8_t cp_gio_line[CP_GIO_NBLOCKS][2] = {
    { 50, 51 }, { 52, 53 }, { 79, 80 }, { 26, 27 },
};

static uint32_t cp_gio_levels(CpGio *g)
{
    return (g->input & ~g->dir) | (g->latch & g->dir);
}

static void cp_gio_update(Psp2CpSysState *s, unsigned block)
{
    CpGio *g = &s->gio[block];
    uint32_t level = cp_gio_levels(g);
    uint32_t rise = level & ~g->level;
    uint32_t fall = ~level & g->level;
    unsigned pin;

    for (pin = 0; pin < 32; pin++) {
        uint32_t bit = BIT(pin);

        if (!(g->iia & bit)) {
            continue;
        }
        switch ((g->idt[pin / 8] >> (pin % 8 * 4)) & 0xf) {
        case 0:
            g->pending |= rise & bit;
            break;
        case 1:
            g->pending |= fall & bit;
            break;
        case 2:
            g->pending = (g->pending & ~bit) | (level & bit);
            break;
        case 3:
            g->pending = (g->pending & ~bit) | (~level & bit);
            break;
        case 4:
            g->pending |= (rise | fall) & bit;
            break;
        }
    }
    g->level = level;
    /* The board sees an output pin's level; an input pin reads as low. */
    for (pin = 0; pin < 32; pin++) {
        uint32_t bit = BIT(pin);

        if (((g->latch & g->dir) ^ g->driven) & bit) {
            g->driven ^= bit;
            qemu_set_irq(s->gio_out[block * 32 + pin], (g->driven & bit) != 0);
        }
    }
    cp_intc_set_irq(s, cp_gio_line[block][0], (g->pending & g->ien & 0xffff) != 0);
    cp_intc_set_irq(s, cp_gio_line[block][1], (g->pending & g->ien & 0xffff0000) != 0);
}

static void cp_gio_set_input(void *opaque, int pin, int level)
{
    Psp2CpSysState *s = opaque;
    CpGio *g = &s->gio[pin / 32];

    g->input = deposit32(g->input, pin % 32, 1, level != 0);
    cp_gio_update(s, pin / 32);
}

static CpGio *cp_gio_at(Psp2CpSysState *s, hwaddr addr, hwaddr *reg,
                        unsigned *block)
{
    unsigned b;

    for (b = 0; b < CP_GIO_NBLOCKS; b++) {
        hwaddr off = addr - cp_gio_base[b];

        if (addr >= cp_gio_base[b] &&
            (off < 0x2C || (off >= 0x100 && off < 0x110))) {
            *reg = off & ~3;
            *block = b;
            return &s->gio[b];
        }
    }
    return NULL;
}

static bool cp_gio_reg(CpGio *g, hwaddr reg, uint32_t *value)
{
    switch (reg) {
    case 0x04:      /* 1: the pin is an output (grover is_ulpi_active) */
        *value = g->dir;
        return true;
    case 0x08:      /* output latch, pins 0-15 */
        *value = g->latch & 0xffff;
        return true;
    case 0x0C:      /* output latch, pins 16-31 */
        *value = g->latch >> 16;
        return true;
    case 0x10:
        *value = cp_gio_levels(g);
        return true;
    case 0x14:
        *value = g->iia;
        return true;
    case 0x24:      /* masked pending, read by mp200_gio_irq_handler */
        *value = g->pending & g->ien;
        return true;
    case 0x00:      /* set output, enable, disable, clear: write-only */
    case 0x18:
    case 0x1C:
    case 0x28:
        *value = 0;
        return true;
    case 0x100 ... 0x10C:
        *value = g->idt[(reg - 0x100) / 4];
        return true;
    }
    return false;
}

static uint64_t cp_gio_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2CpSysState *s = opaque;
    hwaddr reg;
    unsigned block;
    CpGio *g = cp_gio_at(s, addr, &reg, &block);
    uint32_t value;

    if (!g || !cp_gio_reg(g, reg, &value) || reg == 0x00 || reg == 0x18 ||
        reg == 0x1C || reg == 0x28) {
        cp_unimp("gio", "read", addr, 0);
        return 0;
    }
    return cp_lane(value, addr, size);
}

static void cp_gio_write(void *opaque, hwaddr addr, uint64_t data,
                         unsigned size)
{
    Psp2CpSysState *s = opaque;
    hwaddr reg;
    unsigned block;
    CpGio *g = cp_gio_at(s, addr, &reg, &block);
    uint32_t value, mask;

    if (!g || !cp_gio_reg(g, reg, &value) || reg == 0x10 || reg == 0x24) {
        cp_unimp("gio", "write", addr, data);
        return;
    }
    value = cp_merge(reg == 0x14 || reg >= 0x100 ? value : 0, addr, data, size);

    switch (reg) {
    case 0x00:
        g->dir |= value;
        break;
    case 0x04:
        g->dir &= ~value;
        break;
    case 0x08:      /* (mask << 16) | value */
        mask = value >> 16;
        g->latch = (g->latch & ~mask) | (value & mask);
        break;
    case 0x0C:
        mask = value >> 16;
        g->latch = (g->latch & ~(mask << 16)) | ((value & mask) << 16);
        break;
    case 0x14:
        g->iia = value;
        break;
    case 0x18:
        g->ien |= value;
        break;
    case 0x1C:
        g->ien &= ~value;
        break;
    case 0x28:
        g->pending &= ~value;
        break;
    default:
        g->idt[(reg - 0x100) / 4] = value;
        break;
    }
    cp_gio_update(s, block);
}

static const MemoryRegionOps cp_gio_ops = {
    .read = cp_gio_read,
    .write = cp_gio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void cp_sys_reset_hold(Object *obj, ResetType type)
{
    Psp2CpSysState *s = PSP2_CP_SYS(obj);
    unsigned i;

    memset(s->intc_enable, 0, sizeof(s->intc_enable));
    memset(s->intc_level, 0, sizeof(s->intc_level));
    memset(s->intc_latch, 0, sizeof(s->intc_latch));
    s->intc_84 = 0;
    memset(s->smu, 0, sizeof(s->smu));
    memset(s->chg, 0, sizeof(s->chg));
    memset(s->memc, 0, sizeof(s->memc));
    memset(s->gio, 0, sizeof(s->gio));

    for (i = 0; i < CP_NTIMERS; i++) {
        CpTimer *t = &s->timer[i];

        t->ctrl = 0;
        t->reload = 0;
        t->reg14 = 0;
        ptimer_transaction_begin(t->pt);
        ptimer_stop(t->pt);
        ptimer_set_freq(t->pt, cp_timer_hz(s, i));
        ptimer_set_limit(t->pt, 0, 1);
        ptimer_transaction_commit(t->pt);
    }

    /* Boot mode 1, the eMMC boot, in CHG +0x00 bits 3:1 (miniboot main). */
    s->chg[0] = 1 << 1;

    /*
     * Board straps on the GIO inputs: board id 4 on GPIO52, 53, 55 and 56
     * (bits 0-3), the miniboot key seed 0x5A on GPIO63, 64, 65, 67, 68, 59,
     * 61 and 62 (bits 0-7), GPIO74 low for the normal NBL copy, and GPIO0
     * (SPI0 slave ready) and GPIO2 (the NBL shell switch) low.
     */
    s->gio[1].input = BIT(55 - 32) | BIT(61 - 32);
    s->gio[2].input = BIT(64 - 64) | BIT(67 - 64) | BIT(68 - 64);
    for (i = 0; i < CP_GIO_NBLOCKS; i++) {
        s->gio[i].level = cp_gio_levels(&s->gio[i]);
    }
    cp_intc_update(s);
}

static void cp_sys_init(Object *obj)
{
    Psp2CpSysState *s = PSP2_CP_SYS(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->timer_mmio, obj, &cp_timer_ops, s, "psp2-cp.timer", 0x10000);
    memory_region_init_io(&s->intc_mmio, obj, &cp_intc_ops, s, "psp2-cp.intc", 0x10000);
    memory_region_init_io(&s->gio_mmio, obj, &cp_gio_ops, s, "psp2-cp.gio", 0x10000);
    memory_region_init_io(&s->memc_mmio, obj, &cp_memc_ops, s, "psp2-cp.memc", CP_MEMC_SIZE);
    memory_region_init_io(&s->smu_mmio, obj, &cp_smu_ops, s, "psp2-cp.smu", CP_SMU_SIZE);
    memory_region_init_io(&s->chg_mmio, obj, &cp_chg_ops, s, "psp2-cp.chg", CP_CHG_SIZE);
    sysbus_init_mmio(sbd, &s->timer_mmio);
    sysbus_init_mmio(sbd, &s->intc_mmio);
    sysbus_init_mmio(sbd, &s->gio_mmio);
    sysbus_init_mmio(sbd, &s->memc_mmio);
    sysbus_init_mmio(sbd, &s->smu_mmio);
    sysbus_init_mmio(sbd, &s->chg_mmio);

    qdev_init_gpio_in_named(DEVICE(obj), cp_intc_set_irq, "irq", PSP2_CP_NIRQ);
    qdev_init_gpio_in_named(DEVICE(obj), cp_gio_set_input, "gio", PSP2_CP_NGIO);
    qdev_init_gpio_out_named(DEVICE(obj), &s->cpu_irq, "cpu-irq", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->wdt_reset, "wdt-reset", 1);
    qdev_init_gpio_out_named(DEVICE(obj), s->gio_out, "gio-out", PSP2_CP_NGIO);
}

static void cp_sys_realize(DeviceState *dev, Error **errp)
{
    Psp2CpSysState *s = PSP2_CP_SYS(dev);
    unsigned i;

    for (i = 0; i < CP_NTIMERS; i++) {
        CpTimer *t = &s->timer[i];

        t->sys = s;
        t->index = i;
        t->line = cp_timer_line[i];
        t->pt = ptimer_init(cp_timer_expired, t,
                            PTIMER_POLICY_WRAP_AFTER_ONE_PERIOD |
                            PTIMER_POLICY_NO_IMMEDIATE_TRIGGER |
                            PTIMER_POLICY_NO_IMMEDIATE_RELOAD |
                            PTIMER_POLICY_NO_COUNTER_ROUND_DOWN);
    }
}

static void cp_sys_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = cp_sys_realize;
    dc->user_creatable = false;
    rc->phases.hold = cp_sys_reset_hold;
}

/*
 * UARTs.  The kernel's serial_in and serial_out (iotype 9) move the 8250
 * registers to 4-byte slots through mp200_io_in_map and mp200_io_out_map: IIR
 * and FCR get slots of their own, and serial_dl_read/_write reach the divisor
 * latch after SCR without setting LCR.DLAB.
 */

struct Psp2CpUartState {
    SysBusDevice parent_obj;

    SerialState serial;
    MemoryRegion mmio;
};

#define CP_UART_LCR_DLAB    0x80

static uint8_t cp_uart_divisor(SerialState *ser, unsigned reg, int value)
{
    uint8_t lcr = ser->lcr;
    uint8_t result = 0;

    serial_io_ops.write(ser, 3, lcr | CP_UART_LCR_DLAB, 1);
    if (value < 0) {
        result = serial_io_ops.read(ser, reg, 1);
    } else {
        serial_io_ops.write(ser, reg, value, 1);
    }
    serial_io_ops.write(ser, 3, lcr, 1);
    return result;
}

static uint64_t cp_uart_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2CpUartState *s = opaque;

    switch (addr) {
    case 0x00:      /* RBR, IER, IIR */
    case 0x04:
    case 0x08:
        return serial_io_ops.read(&s->serial, addr >> 2, 1);
    case 0x10:      /* LCR, MCR, LSR, MSR, SCR */
    case 0x14:
    case 0x18:
    case 0x1C:
    case 0x20:
        return serial_io_ops.read(&s->serial, (addr >> 2) - 1, 1);
    case 0x24:      /* DLL, DLM */
    case 0x28:
        return cp_uart_divisor(&s->serial, (addr - 0x24) >> 2, -1);
    }
    cp_unimp("uart", "read", addr, 0);
    return 0;
}

static void cp_uart_write(void *opaque, hwaddr addr, uint64_t value,
                          unsigned size)
{
    Psp2CpUartState *s = opaque;

    value &= 0xff;
    switch (addr) {
    case 0x00:      /* THR, IER */
    case 0x04:
        serial_io_ops.write(&s->serial, addr >> 2, value, 1);
        break;
    case 0x0C:      /* FCR */
        serial_io_ops.write(&s->serial, 2, value, 1);
        break;
    case 0x10:      /* LCR, MCR, LSR, MSR, SCR */
    case 0x14:
    case 0x18:
    case 0x1C:
    case 0x20:
        serial_io_ops.write(&s->serial, (addr >> 2) - 1, value, 1);
        break;
    case 0x24:      /* DLL, DLM */
    case 0x28:
        cp_uart_divisor(&s->serial, (addr - 0x24) >> 2, value);
        break;
    default:
        cp_unimp("uart", "write", addr, value);
        break;
    }
}

static const MemoryRegionOps cp_uart_ops = {
    .read = cp_uart_read,
    .write = cp_uart_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .valid.max_access_size = 8,
};

static void cp_uart_init(Object *obj)
{
    Psp2CpUartState *s = PSP2_CP_UART(obj);

    object_initialize_child(obj, "serial", &s->serial, TYPE_SERIAL);
    qdev_alias_all_properties(DEVICE(&s->serial), obj);
}

static void cp_uart_realize(DeviceState *dev, Error **errp)
{
    Psp2CpUartState *s = PSP2_CP_UART(dev);

    if (!qdev_realize(DEVICE(&s->serial), NULL, errp)) {
        return;
    }
    memory_region_init_io(&s->mmio, OBJECT(dev), &cp_uart_ops, s,
                          "psp2-cp.uart", 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->serial.irq);
}

static void cp_uart_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = cp_uart_realize;
    dc->user_creatable = false;
}

static const TypeInfo cp_sys_types[] = {
    {
        .name = TYPE_PSP2_CP_SYS,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Psp2CpSysState),
        .instance_init = cp_sys_init,
        .class_init = cp_sys_class_init,
    },
    {
        .name = TYPE_PSP2_CP_UART,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Psp2CpUartState),
        .instance_init = cp_uart_init,
        .class_init = cp_uart_class_init,
    },
};

DEFINE_TYPES(cp_sys_types)
