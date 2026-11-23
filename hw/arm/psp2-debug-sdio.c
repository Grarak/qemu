/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PSP2 debug SDIO controllers: SceSDbgSdio's at 0xE5800000, with a channel per
 * core, and SceDbgSdio's at 0xE5810000, with two.
 *
 * Each controller is the device end of an SDIO card whose host is the DevKit
 * CP board.  The Vita
 * reaches the controller's 64 KiB window at its address; the CP's sce_sdio.ko
 * reaches the same window as SDIO function 1 through the card in hw/sd/sd.c,
 * at the same offsets:
 *
 * - +0x040: the Vita writes 0, then 1, after writing the CIS.  Bit 0 is taken
 *   as the card being up: it drives the CP host's card detect pin, and the
 *   card answers CMD5 only while it is set.
 * - +0x400 and +0x480: the common and function 1 CIS tuples the Vita writes.
 * - +0x100 + n * 0x10, channel n's doorbell to the CP: the Vita sets bits
 *   (commands 2 and 4, acknowledgements 0x20000 and 0x40000) and the CP clears
 *   them by writing them back.  Any bit set raises the card's interrupt.
 * - +0x108 + n * 0x10, the doorbell to the Vita: the CP sets bits and the Vita
 *   clears them.  Any bit set raises channel n's interrupt and bit n of +0x140
 *   (SceDbgSdio's handler checks it).
 * - Everything else, the descriptor and data windows at +0x800 and +0xC00
 *   included, is memory that both sides read and write.
 *
 * Without the CP board nothing hosts the card: a capture sink consumes what
 * the Vita transmits and completes each transfer, raising no interrupt.  With
 * -d unimp it logs the bytes as "psp2.debug-sdio: TX unit=... port=...".
 */
#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "system/memory.h"
#include "psp2.h"

#define TYPE_PSP2_DEBUG_SDIO "psp2-debug-sdio"
OBJECT_DECLARE_SIMPLE_TYPE(Psp2DebugSdioState, PSP2_DEBUG_SDIO)

#define DSDIO_SIZE          0x10000
#define DSDIO_READY         0x040
#define DSDIO_CHANNEL       0x100       /* 0x10 of registers per channel */
#define DSDIO_CHANNELS_MAX  4
#define DSDIO_TO_CP         0x0
#define DSDIO_TO_VITA       0x8
#define DSDIO_PENDING       0x140

struct Psp2DebugSdioState {
    SysBusDevice parent_obj;

    MemoryRegion vita_mmio;
    MemoryRegion cp_mmio;
    qemu_irq irq[DSDIO_CHANNELS_MAX];
    qemu_irq card_irq;
    qemu_irq card_detect;

    uint32_t unit;
    uint32_t channels;
    bool cp_link;

    uint8_t mem[DSDIO_SIZE];
    uint32_t to_cp[DSDIO_CHANNELS_MAX];
    uint32_t to_vita[DSDIO_CHANNELS_MAX];

    /* The capture sink's streams */
    uint32_t remaining[DSDIO_CHANNELS_MAX];
    uint32_t offset[DSDIO_CHANNELS_MAX];
    uint32_t block[DSDIO_CHANNELS_MAX];
};

static uint64_t dsdio_mem_read(Psp2DebugSdioState *s, hwaddr addr, unsigned size)
{
    uint64_t value = 0;
    unsigned i;

    for (i = 0; i < size; i++) {
        value |= (uint64_t)s->mem[addr + i] << (i * 8);
    }
    return value;
}

static void dsdio_mem_write(Psp2DebugSdioState *s, hwaddr addr, uint64_t value,
                            unsigned size)
{
    unsigned i;

    for (i = 0; i < size; i++) {
        s->mem[addr + i] = value >> (i * 8);
    }
}

/*
 * The doorbell an access falls in, or NULL.  *@shift is the access's bit
 * offset in it and *@to_vita tells the two doorbells apart.
 */
static uint32_t *dsdio_doorbell(Psp2DebugSdioState *s, hwaddr addr, unsigned size,
                                unsigned *shift, bool *to_vita)
{
    hwaddr off = addr - DSDIO_CHANNEL;
    unsigned n = off / 0x10;
    unsigned reg = off % 0x10;

    if (addr < DSDIO_CHANNEL || n >= s->channels || (reg & 3) + size > 4) {
        return NULL;
    }
    *shift = (reg & 3) * 8;
    switch (reg & ~3) {
    case DSDIO_TO_CP:
        *to_vita = false;
        return &s->to_cp[n];
    case DSDIO_TO_VITA:
        *to_vita = true;
        return &s->to_vita[n];
    }
    return NULL;
}

static uint32_t dsdio_pending(Psp2DebugSdioState *s)
{
    uint32_t pending = 0;
    unsigned n;

    for (n = 0; n < s->channels; n++) {
        if (s->to_vita[n]) {
            pending |= BIT(n);
        }
    }
    return pending;
}

static void dsdio_update(Psp2DebugSdioState *s)
{
    bool card = false;
    unsigned n;

    for (n = 0; n < s->channels; n++) {
        qemu_set_irq(s->irq[n], s->to_vita[n] != 0);
        card |= s->to_cp[n] != 0;
    }
    qemu_set_irq(s->card_irq, card);
}

static void dsdio_sink_capture(Psp2DebugSdioState *s, unsigned port,
                               uint32_t off, uint32_t len)
{
    g_autoptr(GString) line = g_string_new(NULL);
    unsigned i;

    g_string_append_printf(line, "psp2.debug-sdio: TX unit=%u port=%u bytes=%u data=",
                           s->unit, port, len);
    for (i = 0; i < len; i++) {
        g_string_append_printf(line, "%02x", s->mem[off + i]);
    }
    qemu_log_mask(LOG_UNIMP, "%s\n", line->str);
}

static void dsdio_sink_tx(Psp2DebugSdioState *s, unsigned port, uint32_t cmd)
{
    uint32_t status = 0x108 + port * 16;
    uint32_t hdr = 0xc00 + port * 0x100;
    uint32_t off, len, flags, block, done;

    if (cmd == 2) {
        off = ldl_le_p(s->mem + hdr);
        len = ldl_le_p(s->mem + hdr + 4);
        flags = ldl_le_p(s->mem + hdr + 8);
        block = ldl_le_p(s->mem + hdr + 12);
        if (s->remaining[port] || !block || block > 0x100 ||
            off > sizeof(s->mem) - block || (flags != 0 && flags != 2) ||
            (flags == 2 && len > block)) {
            goto unsupported;
        }
        if (flags == 2) {
            dsdio_sink_capture(s, port, off, len);
            done = 0x40000;
        } else {
            s->remaining[port] = len;
            s->offset[port] = off;
            s->block[port] = block;
            done = 0x20000; /* header accepted; data follows through command 4 */
        }
    } else if (cmd == 4 && s->remaining[port]) {
        len = MIN(s->remaining[port], s->block[port]);
        dsdio_sink_capture(s, port, s->offset[port], len);
        s->remaining[port] -= len;
        done = 0x40000;
    } else {
        goto unsupported;
    }
    stl_le_p(s->mem + status, ldl_le_p(s->mem + status) | done);
    return;
unsupported:
    qemu_log_mask(LOG_UNIMP, "psp2.debug-sdio: unsupported TX unit=%u port=%u cmd=%x\n",
                  s->unit, port, cmd);
}

static void dsdio_sink_write(Psp2DebugSdioState *s, hwaddr addr, uint64_t value,
                             unsigned size)
{
    if (addr >= 0x100 && addr < 0x140) {
        unsigned port = (addr - 0x100) / 16;
        unsigned reg = addr & 15;

        if (reg >= 8 && reg + size <= 12) {
            unsigned status = 0x108 + port * 16;
            uint32_t ack = value << ((reg - 8) * 8);

            stl_le_p(s->mem + status, ldl_le_p(s->mem + status) & ~ack);
            return;
        }
        if (reg == 0 && size == 4) {
            dsdio_sink_tx(s, port, value);
            return;
        }
    }
    dsdio_mem_write(s, addr, value, size);
}

static uint64_t dsdio_vita_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2DebugSdioState *s = opaque;
    unsigned shift;
    bool to_vita;
    uint32_t *reg;

    if (s->cp_link) {
        reg = dsdio_doorbell(s, addr, size, &shift, &to_vita);
        if (reg) {
            return extract32(*reg, shift, size * 8);
        }
        if (addr >= DSDIO_PENDING && addr + size <= DSDIO_PENDING + 4) {
            return extract32(dsdio_pending(s), (addr - DSDIO_PENDING) * 8, size * 8);
        }
    }
    return dsdio_mem_read(s, addr, size);
}

static void dsdio_vita_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned size)
{
    Psp2DebugSdioState *s = opaque;
    unsigned shift;
    bool to_vita;
    uint32_t *reg;

    if (!s->cp_link) {
        dsdio_sink_write(s, addr, value, size);
        return;
    }
    reg = dsdio_doorbell(s, addr, size, &shift, &to_vita);
    if (reg) {
        if (to_vita) {
            *reg &= ~((uint32_t)value << shift);
        } else {
            *reg |= (uint32_t)value << shift;
        }
        dsdio_update(s);
        return;
    }
    if (addr >= DSDIO_PENDING && addr + size <= DSDIO_PENDING + 4) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.debug-sdio: write to the read-only "
                      "pending register (0x%" HWADDR_PRIx ")\n", addr);
        return;
    }
    dsdio_mem_write(s, addr, value, size);
    if (addr <= DSDIO_READY && addr + size > DSDIO_READY) {
        qemu_set_irq(s->card_detect, s->mem[DSDIO_READY] & 1);
    }
}

static uint64_t dsdio_cp_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2DebugSdioState *s = opaque;
    unsigned shift;
    bool to_vita;
    uint32_t *reg = dsdio_doorbell(s, addr, size, &shift, &to_vita);

    if (reg) {
        return extract32(*reg, shift, size * 8);
    }
    return dsdio_mem_read(s, addr, size);
}

static void dsdio_cp_write(void *opaque, hwaddr addr, uint64_t value,
                           unsigned size)
{
    Psp2DebugSdioState *s = opaque;
    unsigned shift;
    bool to_vita;
    uint32_t *reg = dsdio_doorbell(s, addr, size, &shift, &to_vita);

    if (reg) {
        if (to_vita) {
            *reg |= (uint32_t)value << shift;
        } else {
            *reg &= ~((uint32_t)value << shift);
        }
        dsdio_update(s);
        return;
    }
    dsdio_mem_write(s, addr, value, size);
}

static const MemoryRegionOps dsdio_vita_ops = {
    .read = dsdio_vita_read,
    .write = dsdio_vita_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static const MemoryRegionOps dsdio_cp_ops = {
    .read = dsdio_cp_read,
    .write = dsdio_cp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void dsdio_reset(DeviceState *dev)
{
    Psp2DebugSdioState *s = PSP2_DEBUG_SDIO(dev);

    memset(s->mem, 0, sizeof(s->mem));
    memset(s->to_cp, 0, sizeof(s->to_cp));
    memset(s->to_vita, 0, sizeof(s->to_vita));
    memset(s->remaining, 0, sizeof(s->remaining));
    memset(s->offset, 0, sizeof(s->offset));
    memset(s->block, 0, sizeof(s->block));
    dsdio_update(s);
    qemu_set_irq(s->card_detect, 0);
}

static void dsdio_realize(DeviceState *dev, Error **errp)
{
    Psp2DebugSdioState *s = PSP2_DEBUG_SDIO(dev);

    if (s->channels < 1 || s->channels > DSDIO_CHANNELS_MAX) {
        error_setg(errp, "psp2-debug-sdio: channels must be 1 to %d",
                   DSDIO_CHANNELS_MAX);
    }
}

static void dsdio_init(Object *obj)
{
    Psp2DebugSdioState *s = PSP2_DEBUG_SDIO(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->vita_mmio, obj, &dsdio_vita_ops, s,
                          "psp2.debug-sdio", DSDIO_SIZE);
    memory_region_init_io(&s->cp_mmio, obj, &dsdio_cp_ops, s,
                          "psp2.debug-sdio.function", DSDIO_SIZE);
    sysbus_init_mmio(sbd, &s->vita_mmio);
    sysbus_init_mmio(sbd, &s->cp_mmio);
    qdev_init_gpio_out_named(DEVICE(obj), s->irq, "irq", DSDIO_CHANNELS_MAX);
    qdev_init_gpio_out_named(DEVICE(obj), &s->card_irq, "card-irq", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->card_detect, "card-detect", 1);
}

static const VMStateDescription vmstate_dsdio = {
    .name = "psp2.debug-sdio",
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(mem, Psp2DebugSdioState, DSDIO_SIZE),
        VMSTATE_UINT32_ARRAY(to_cp, Psp2DebugSdioState, DSDIO_CHANNELS_MAX),
        VMSTATE_UINT32_ARRAY(to_vita, Psp2DebugSdioState, DSDIO_CHANNELS_MAX),
        VMSTATE_UINT32_ARRAY(remaining, Psp2DebugSdioState, DSDIO_CHANNELS_MAX),
        VMSTATE_UINT32_ARRAY(offset, Psp2DebugSdioState, DSDIO_CHANNELS_MAX),
        VMSTATE_UINT32_ARRAY(block, Psp2DebugSdioState, DSDIO_CHANNELS_MAX),
        VMSTATE_END_OF_LIST()
    },
};

static const Property dsdio_properties[] = {
    DEFINE_PROP_UINT32("unit", Psp2DebugSdioState, unit, 0),
    DEFINE_PROP_UINT32("channels", Psp2DebugSdioState, channels, DSDIO_CHANNELS_MAX),
    DEFINE_PROP_BOOL("cp-link", Psp2DebugSdioState, cp_link, false),
};

static void dsdio_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = dsdio_realize;
    dc->vmsd = &vmstate_dsdio;
    dc->user_creatable = false;
    device_class_set_props(dc, dsdio_properties);
    device_class_set_legacy_reset(dc, dsdio_reset);
}

static const TypeInfo dsdio_types[] = {
    {
        .name = TYPE_PSP2_DEBUG_SDIO,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Psp2DebugSdioState),
        .instance_init = dsdio_init,
        .class_init = dsdio_class_init,
    },
};

DEFINE_TYPES(dsdio_types)

void psp2_add_debug_sdio(MemoryRegion *sysmem, qemu_irq *pic, bool cp_link,
                         DeviceState **units)
{
    static const struct {
        hwaddr base;
        unsigned channels;
        int intid;
    } unit_info[] = {
        { 0xE5800000, 4, 176 },     /* SceSDbgSdio */
        { 0xE5810000, 2, 184 },     /* SceDbgSdio: 0x81025200 = 2 */
    };
    unsigned unit, n;

    for (unit = 0; unit < ARRAY_SIZE(unit_info); unit++) {
        DeviceState *dev = qdev_new(TYPE_PSP2_DEBUG_SDIO);

        qdev_prop_set_uint32(dev, "unit", unit);
        qdev_prop_set_uint32(dev, "channels", unit_info[unit].channels);
        qdev_prop_set_bit(dev, "cp-link", cp_link);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        memory_region_add_subregion_overlap(sysmem, unit_info[unit].base,
                                            sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0),
                                            1);
        for (n = 0; n < unit_info[unit].channels; n++) {
            qdev_connect_gpio_out_named(dev, "irq", n,
                                        PSP2_IRQ(pic, unit_info[unit].intid + n));
        }
        units[unit] = dev;
    }
}
