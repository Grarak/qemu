/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * DevKit CP board (GROVER): EMMA Mobile1-S DMA controller.
 *
 * The controller has groups of channels, each with a control block, an
 * interrupt status block, a mode register and per-channel registers.
 * Group 0 copies between memory areas, group 2
 * moves memory to a peripheral's data port and group 3 a peripheral's data
 * port to memory.  A channel is programmed with a source, a destination and a
 * size and started through its group's control register.
 *
 * Peripheral channels move data while the peripheral requests it: Linux's SD
 * driver starts its channel before it sends the command, NBL after.  Requests
 * come in on the "m2p-request" and "p2m-request" inputs, one per channel.
 *
 * What a finished transfer reports is inferred from the two users.  Linux's SD
 * driver enables status bits 0 and 2 of its channel and its interrupt handler
 * ignores bit 0; NBL polls bit 4 of the unmasked status and acknowledges bits
 * 2 to 7 (0xc1f360bc).  A finished transfer sets bits 2 and 4.  Linux clears
 * and sets enable bits of one channel without disturbing the others in its
 * window, so the enable and disable registers are taken as set and clear.
 */
#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "system/memory.h"
#include "psp2-cp.h"

OBJECT_DECLARE_SIMPLE_TYPE(Psp2CpDmacState, PSP2_CP_DMAC)

#define DMAC_GROUP_SIZE     0x2000
#define DMAC_NGROUPS        4
#define DMAC_NCHANNELS      16
#define DMAC_GROUP_M2M      0
#define DMAC_GROUP_M2P      2
#define DMAC_GROUP_P2M      3

/* Offsets in a group */
#define DMAC_START          0x000       /* write 1 << n to start channel n */
#define DMAC_STATUS         0x004       /* bit n: channel n is busy */
#define DMAC_STOP           0x008       /* write 1 << n to stop channel n */
#define DMAC_IRQ            0x100       /* a window of four channels per 0x20 */
#define DMAC_IRQ_WINDOW     0x20
#define DMAC_IRQ_END        (DMAC_IRQ + DMAC_NCHANNELS / 4 * DMAC_IRQ_WINDOW)
#define DMAC_MODE           0x800
#define DMAC_CHANNEL        0x1000      /* 0x100 of registers per channel */

/* Offsets in an interrupt window, where channel n has byte lane n & 3 */
#define DMAC_IRQ_MASKED     0x00
#define DMAC_IRQ_RAW        0x04
#define DMAC_IRQ_ENABLE     0x08
#define DMAC_IRQ_DISABLE    0x0C
#define DMAC_IRQ_ACK        0x10

/* Offsets in a channel's registers */
#define DMAC_CH_SRC         0x00
#define DMAC_CH_DST         0x20
#define DMAC_CH_SIZE        0x40

#define DMAC_IRQ_DONE       0x14

typedef struct CpDmacGroup {
    uint32_t busy;
    uint32_t mode;
    uint8_t irq_raw[DMAC_NCHANNELS];
    uint8_t irq_enable[DMAC_NCHANNELS];
    bool request[DMAC_NCHANNELS];
    uint32_t moved[DMAC_NCHANNELS];
    uint32_t reg[DMAC_NCHANNELS][0x100 / 4];
} CpDmacGroup;

struct Psp2CpDmacState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    MemoryRegion *memory;
    AddressSpace as;
    qemu_irq irq;

    bool running;
    bool rerun;
    CpDmacGroup group[DMAC_NGROUPS];
};

static void cp_dmac_update_irq(Psp2CpDmacState *s)
{
    bool level = false;
    unsigned g, n;

    for (g = 0; g < DMAC_NGROUPS; g++) {
        for (n = 0; n < DMAC_NCHANNELS; n++) {
            level |= s->group[g].irq_raw[n] & s->group[g].irq_enable[n];
        }
    }
    qemu_set_irq(s->irq, level);
}

/*
 * Moves what channel @n of group @g can move now: all of it between memory
 * areas, and between memory and a peripheral what the peripheral requests.
 */
static void cp_dmac_run_channel(Psp2CpDmacState *s, unsigned g, unsigned n)
{
    CpDmacGroup *grp = &s->group[g];
    uint32_t size = grp->reg[n][DMAC_CH_SIZE / 4];
    uint8_t buf[256];

    while (grp->busy & BIT(n)) {
        uint32_t src = grp->reg[n][DMAC_CH_SRC / 4];
        uint32_t dst = grp->reg[n][DMAC_CH_DST / 4];
        uint32_t len;

        if (grp->moved[n] == size) {
            grp->busy &= ~BIT(n);
            grp->irq_raw[n] |= DMAC_IRQ_DONE;
            cp_dmac_update_irq(s);
            return;
        }
        if (g == DMAC_GROUP_M2M) {
            len = MIN(size - grp->moved[n], sizeof(buf));
            src += grp->moved[n];
            dst += grp->moved[n];
        } else if (!grp->request[n]) {
            return;
        } else {
            /* A data port gives what its peripheral has, a word at a time. */
            len = MIN(size - grp->moved[n], 4);
            if (g == DMAC_GROUP_M2P) {
                src += grp->moved[n];
            } else {
                dst += grp->moved[n];
            }
        }
        address_space_read(&s->as, src, MEMTXATTRS_UNSPECIFIED, buf, len);
        address_space_write(&s->as, dst, MEMTXATTRS_UNSPECIFIED, buf, len);
        grp->moved[n] += len;
    }
}

static void cp_dmac_run(Psp2CpDmacState *s)
{
    unsigned g, n;

    if (s->running) {
        /* A peripheral changed its request from inside a transfer. */
        s->rerun = true;
        return;
    }
    s->running = true;
    do {
        s->rerun = false;
        for (g = 0; g < DMAC_NGROUPS; g++) {
            for (n = 0; n < DMAC_NCHANNELS; n++) {
                cp_dmac_run_channel(s, g, n);
            }
        }
    } while (s->rerun);
    s->running = false;
}

static void cp_dmac_start(Psp2CpDmacState *s, unsigned g, unsigned n)
{
    CpDmacGroup *grp = &s->group[g];

    if (g != DMAC_GROUP_M2M && g != DMAC_GROUP_M2P && g != DMAC_GROUP_P2M) {
        qemu_log_mask(LOG_UNIMP, "psp2-cp.dmac: start in group %u\n", g);
        return;
    }
    if (!grp->reg[n][DMAC_CH_SIZE / 4]) {
        qemu_log_mask(LOG_UNIMP,
                      "psp2-cp.dmac: group %u channel %u started without a size\n",
                      g, n);
        return;
    }
    grp->busy |= BIT(n);
    grp->moved[n] = 0;
}

static void cp_dmac_request(Psp2CpDmacState *s, unsigned g, int n, int level)
{
    s->group[g].request[n] = level;
    if (level) {
        cp_dmac_run(s);
    }
}

static void cp_dmac_m2p_request(void *opaque, int n, int level)
{
    cp_dmac_request(opaque, DMAC_GROUP_M2P, n, level);
}

static void cp_dmac_p2m_request(void *opaque, int n, int level)
{
    cp_dmac_request(opaque, DMAC_GROUP_P2M, n, level);
}

static uint64_t cp_dmac_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2CpDmacState *s = opaque;
    unsigned g = addr / DMAC_GROUP_SIZE;
    CpDmacGroup *grp = &s->group[g];
    hwaddr off = addr % DMAC_GROUP_SIZE;
    uint32_t value = 0;
    unsigned i, n;

    if (off == DMAC_STATUS) {
        return grp->busy;
    }
    if (off == DMAC_MODE) {
        return grp->mode;
    }
    if (off >= DMAC_CHANNEL) {
        off -= DMAC_CHANNEL;
        return grp->reg[off >> 8][(off & 0xff) >> 2];
    }
    if (off >= DMAC_IRQ && off < DMAC_IRQ_END) {
        for (i = 0; i < 4; i++) {
            n = (off - DMAC_IRQ) / DMAC_IRQ_WINDOW * 4 + i;
            switch ((off - DMAC_IRQ) % DMAC_IRQ_WINDOW) {
            case DMAC_IRQ_MASKED:
                value |= (grp->irq_raw[n] & grp->irq_enable[n]) << (8 * i);
                break;
            case DMAC_IRQ_RAW:
                value |= grp->irq_raw[n] << (8 * i);
                break;
            case DMAC_IRQ_ENABLE:
                value |= grp->irq_enable[n] << (8 * i);
                break;
            }
        }
        return value;
    }
    qemu_log_mask(LOG_UNIMP, "psp2-cp.dmac: unimplemented read 0x%" HWADDR_PRIx "\n",
                  addr);
    return 0;
}

static void cp_dmac_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2CpDmacState *s = opaque;
    unsigned g = addr / DMAC_GROUP_SIZE;
    CpDmacGroup *grp = &s->group[g];
    hwaddr off = addr % DMAC_GROUP_SIZE;
    unsigned i, n;

    switch (off) {
    case DMAC_START:
        for (n = 0; n < DMAC_NCHANNELS; n++) {
            if (value & BIT(n)) {
                cp_dmac_start(s, g, n);
            }
        }
        cp_dmac_run(s);
        return;
    case DMAC_STOP:
        grp->busy &= ~value;
        return;
    case DMAC_MODE:
        grp->mode = value;
        return;
    }
    if (off >= DMAC_CHANNEL) {
        off -= DMAC_CHANNEL;
        grp->reg[off >> 8][(off & 0xff) >> 2] = value;
        return;
    }
    if (off >= DMAC_IRQ && off < DMAC_IRQ_END &&
        (off - DMAC_IRQ) % DMAC_IRQ_WINDOW >= DMAC_IRQ_ENABLE &&
        (off - DMAC_IRQ) % DMAC_IRQ_WINDOW <= DMAC_IRQ_ACK) {
        for (i = 0; i < 4; i++) {
            uint8_t bits = value >> (8 * i);

            n = (off - DMAC_IRQ) / DMAC_IRQ_WINDOW * 4 + i;
            switch ((off - DMAC_IRQ) % DMAC_IRQ_WINDOW) {
            case DMAC_IRQ_ENABLE:
                grp->irq_enable[n] |= bits;
                break;
            case DMAC_IRQ_DISABLE:
                grp->irq_enable[n] &= ~bits;
                break;
            case DMAC_IRQ_ACK:
                grp->irq_raw[n] &= ~bits;
                break;
            }
        }
        cp_dmac_update_irq(s);
        return;
    }
    qemu_log_mask(LOG_UNIMP, "psp2-cp.dmac: unimplemented write 0x%" HWADDR_PRIx
                  " = 0x%" PRIx64 "\n", addr, value);
}

static const MemoryRegionOps cp_dmac_ops = {
    .read = cp_dmac_read,
    .write = cp_dmac_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void cp_dmac_reset(DeviceState *dev)
{
    Psp2CpDmacState *s = PSP2_CP_DMAC(dev);

    memset(s->group, 0, sizeof(s->group));
    s->running = false;
    s->rerun = false;
    cp_dmac_update_irq(s);
}

static void cp_dmac_init(Object *obj)
{
    Psp2CpDmacState *s = PSP2_CP_DMAC(obj);

    memory_region_init_io(&s->mmio, obj, &cp_dmac_ops, s, "psp2-cp.dmac",
                          DMAC_NGROUPS * DMAC_GROUP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), cp_dmac_m2p_request, "m2p-request",
                            DMAC_NCHANNELS);
    qdev_init_gpio_in_named(DEVICE(obj), cp_dmac_p2m_request, "p2m-request",
                            DMAC_NCHANNELS);
}

static void cp_dmac_realize(DeviceState *dev, Error **errp)
{
    Psp2CpDmacState *s = PSP2_CP_DMAC(dev);

    if (!s->memory) {
        error_setg(errp, "psp2-cp.dmac: the memory link is not set");
        return;
    }
    address_space_init(&s->as, s->memory, "psp2-cp.dmac");
}

static const Property cp_dmac_properties[] = {
    DEFINE_PROP_LINK("memory", Psp2CpDmacState, memory, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void cp_dmac_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = cp_dmac_realize;
    device_class_set_legacy_reset(dc, cp_dmac_reset);
    device_class_set_props(dc, cp_dmac_properties);
    dc->user_creatable = false;
}

static const TypeInfo cp_dmac_types[] = {
    {
        .name = TYPE_PSP2_CP_DMAC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Psp2CpDmacState),
        .instance_init = cp_dmac_init,
        .class_init = cp_dmac_class_init,
    },
};

DEFINE_TYPES(cp_dmac_types)
