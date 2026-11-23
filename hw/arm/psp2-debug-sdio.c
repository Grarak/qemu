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
 *   them by writing them back.  A low command bit raises the card's interrupt;
 *   acknowledgement bits 17 and 18 are polled and do not interrupt.
 * - +0x108 + n * 0x10, the doorbell to the Vita: the CP sets bits and the Vita
 *   clears them.  Low command bits raise channel n's interrupt and bit n of
 *   +0x140 (SceDbgSdio's handler checks it); acknowledgement bits do not.
 * - The descriptor and short-packet windows at +0x800 and +0xC00 are memory
 *   that both sides read and write.  Long packets use the FIFO at offset zero:
 *   SceDbgSdio moves them through the Vita-side MMIO window with DMAC modulo
 *   accesses while sce_sdio.ko uses fixed-address CMD53 transfers.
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
#define DSDIO_PACKET_MAX    0x11000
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
    MemoryRegion fifo_mmio;
    qemu_irq irq[DSDIO_CHANNELS_MAX];
    qemu_irq card_irq;
    qemu_irq card_detect;

    uint32_t unit;
    uint32_t channels;
    bool cp_link;

    uint8_t mem[DSDIO_SIZE];
    uint32_t to_cp[DSDIO_CHANNELS_MAX];
    uint32_t to_vita[DSDIO_CHANNELS_MAX];

    uint8_t vita_fifo[DSDIO_CHANNELS_MAX][DSDIO_PACKET_MAX];
    uint8_t vita_fifo_drain[DSDIO_CHANNELS_MAX][DSDIO_PACKET_MAX];
    uint8_t cp_fifo[DSDIO_CHANNELS_MAX][DSDIO_PACKET_MAX];
    uint8_t cp_fifo_drain[DSDIO_CHANNELS_MAX][DSDIO_PACKET_MAX];
    uint32_t vita_fifo_addr[DSDIO_CHANNELS_MAX];
    uint32_t vita_fifo_length[DSDIO_CHANNELS_MAX];
    uint32_t vita_fifo_padded[DSDIO_CHANNELS_MAX];
    uint32_t vita_fifo_drain_padded[DSDIO_CHANNELS_MAX];
    uint32_t vita_fifo_write[DSDIO_CHANNELS_MAX];
    uint32_t vita_fifo_read[DSDIO_CHANNELS_MAX];
    uint32_t cp_fifo_addr[DSDIO_CHANNELS_MAX];
    uint32_t cp_fifo_length[DSDIO_CHANNELS_MAX];
    uint32_t cp_fifo_padded[DSDIO_CHANNELS_MAX];
    uint32_t cp_fifo_drain_padded[DSDIO_CHANNELS_MAX];
    uint32_t cp_fifo_write[DSDIO_CHANNELS_MAX];
    uint32_t cp_fifo_read[DSDIO_CHANNELS_MAX];
    bool vita_fifo_capture[DSDIO_CHANNELS_MAX];
    bool vita_fifo_command4[DSDIO_CHANNELS_MAX];
    bool cp_fifo_stream[DSDIO_CHANNELS_MAX];
    bool cp_fifo_ready[DSDIO_CHANNELS_MAX];
    int32_t fifo_read_port;
    int32_t fifo_write_port;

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
        if (s->to_vita[n] & 0xffff) {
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
        qemu_set_irq(s->irq[n], (s->to_vita[n] & 0xffff) != 0);
        card |= (s->to_cp[n] & 0xffff) != 0;
    }
    qemu_set_irq(s->card_irq, card);
}

static bool dsdio_fifo_setup(Psp2DebugSdioState *s, unsigned port,
                             bool from_vita)
{
    uint32_t desc = (from_vita ? 0xc00 : 0x800) + port * 0x100;
    uint32_t flags = ldl_le_p(s->mem + desc + 8);
    uint32_t length = ldl_le_p(s->mem + desc + 4);
    uint32_t padded;

    if (!(flags & 1) || !length || length > DSDIO_PACKET_MAX) {
        if (from_vita) {
            s->vita_fifo_length[port] = 0;
            s->vita_fifo_padded[port] = 0;
            s->vita_fifo_write[port] = 0;
            s->vita_fifo_capture[port] = false;
            s->vita_fifo_command4[port] = false;
        } else {
            s->cp_fifo_length[port] = 0;
            s->cp_fifo_padded[port] = 0;
            s->cp_fifo_write[port] = 0;
            s->cp_fifo_stream[port] = false;
            s->cp_fifo_ready[port] = false;
        }
        return false;
    }
    padded = ROUND_UP(length, 64);
    if (from_vita) {
        s->vita_fifo_addr[port] = ldl_le_p(s->mem + desc);
        s->vita_fifo_length[port] = length;
        s->vita_fifo_padded[port] = padded;
        s->vita_fifo_write[port] = 0;
        s->vita_fifo_capture[port] = true;
        s->vita_fifo_command4[port] = false;
        memset(s->vita_fifo[port], 0, padded);
    } else {
        s->cp_fifo_addr[port] = ldl_le_p(s->mem + desc);
        s->cp_fifo_length[port] = length;
        s->cp_fifo_padded[port] = padded;
        s->cp_fifo_write[port] = 0;
        s->cp_fifo_stream[port] = true;
        s->cp_fifo_ready[port] = false;
        memset(s->cp_fifo[port], 0, padded);
    }
    qemu_log_mask(LOG_UNIMP, "psp2.debug-sdio: %s FIFO unit=%u port=%u "
                  "address=%05x bytes=%u padded=%u\n",
                  from_vita ? "Vita-to-CP" : "CP-to-Vita", s->unit, port,
                  from_vita ? s->vita_fifo_addr[port] : s->cp_fifo_addr[port],
                  length, padded);
    return true;
}

static bool dsdio_fifo_vita_write(Psp2DebugSdioState *s, hwaddr addr,
                                  uint64_t value, unsigned size)
{
    unsigned port;

    for (port = 0; port < s->channels; port++) {
        uint32_t pos = s->vita_fifo_write[port];

        if (!s->vita_fifo_capture[port] ||
            addr < s->vita_fifo_addr[port] ||
            addr + size > s->vita_fifo_addr[port] + 64 ||
            size > s->vita_fifo_padded[port] - pos) {
            continue;
        }
        for (unsigned i = 0; i < size; i++) {
            s->vita_fifo[port][pos + i] = value >> (i * 8);
        }
        s->vita_fifo_write[port] += size;
        if (s->vita_fifo_write[port] == s->vita_fifo_padded[port]) {
            s->vita_fifo_capture[port] = false;
            qemu_log_mask(LOG_UNIMP, "psp2.debug-sdio: Vita-to-CP FIFO "
                          "unit=%u port=%u DMA complete\n", s->unit, port);
            if (s->vita_fifo_command4[port]) {
                s->to_cp[port] |= 4;
                dsdio_update(s);
            }
        }
        return true;
    }
    return false;
}

static bool dsdio_fifo_vita_read(Psp2DebugSdioState *s, hwaddr addr,
                                 unsigned size, uint64_t *value)
{
    unsigned port;

    for (port = 0; port < s->channels; port++) {
        uint32_t pos = s->cp_fifo_read[port];

        if (!s->cp_fifo_ready[port] ||
            addr < s->cp_fifo_addr[port] ||
            addr + size > s->cp_fifo_addr[port] + 64 ||
            size > s->cp_fifo_drain_padded[port] - pos) {
            continue;
        }
        *value = 0;
        for (unsigned i = 0; i < size; i++) {
            *value |= (uint64_t)s->cp_fifo_drain[port][pos + i] << (i * 8);
        }
        s->cp_fifo_read[port] += size;
        if (s->cp_fifo_read[port] == s->cp_fifo_drain_padded[port]) {
            qemu_log_mask(LOG_UNIMP, "psp2.debug-sdio: CP-to-Vita FIFO "
                          "unit=%u port=%u DMA complete\n", s->unit, port);
            s->cp_fifo_drain_padded[port] = 0;
        }
        return true;
    }
    return false;
}

static uint64_t dsdio_fifo_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2DebugSdioState *s = opaque;
    uint64_t value = 0;
    int port = s->fifo_read_port;

    if (port < 0 || s->vita_fifo_read[port] + size >
                    s->vita_fifo_drain_padded[port]) {
        return MAKE_64BIT_MASK(0, size * 8);
    }
    for (unsigned i = 0; i < size; i++) {
        value |= (uint64_t)s->vita_fifo_drain[port]
                                      [s->vita_fifo_read[port] + i]
                 << (i * 8);
    }
    s->vita_fifo_read[port] += size;
    if (s->vita_fifo_read[port] == s->vita_fifo_drain_padded[port]) {
        qemu_log_mask(LOG_UNIMP, "psp2.debug-sdio: Vita-to-CP FIFO unit=%u "
                      "port=%u complete\n", s->unit, port);
        s->fifo_read_port = -1;
        s->vita_fifo_drain_padded[port] = 0;
    }
    return value;
}

static void dsdio_fifo_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned size)
{
    Psp2DebugSdioState *s = opaque;
    int port = s->fifo_write_port;

    if (port < 0 || s->cp_fifo_write[port] + size > s->cp_fifo_padded[port]) {
        return;
    }
    for (unsigned i = 0; i < size; i++) {
        s->cp_fifo[port][s->cp_fifo_write[port] + i] = value >> (i * 8);
    }
    s->cp_fifo_write[port] += size;
    if (s->cp_fifo_write[port] == s->cp_fifo_padded[port]) {
        s->cp_fifo_ready[port] = true;
        s->to_vita[port] |= 4;
        s->fifo_write_port = -1;
        dsdio_update(s);
    }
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
    uint64_t value;
    unsigned shift;
    bool to_vita;
    uint32_t *reg;

    if (s->cp_link) {
        if (dsdio_fifo_vita_read(s, addr, size, &value)) {
            return value;
        }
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
        unsigned port = (addr - DSDIO_CHANNEL) / 0x10;
        uint32_t bits = (uint32_t)value << shift;

        if (to_vita) {
            if ((bits & 4) && s->cp_fifo_ready[port]) {
                memcpy(s->cp_fifo_drain[port], s->cp_fifo[port],
                       s->cp_fifo_padded[port]);
                s->cp_fifo_drain_padded[port] = s->cp_fifo_padded[port];
                s->cp_fifo_read[port] = 0;
                s->cp_fifo_ready[port] = false;
                s->cp_fifo_stream[port] = false;
                s->cp_fifo_padded[port] = 0;
            }
            *reg &= ~bits;
        } else {
            if (bits & 2) {
                dsdio_fifo_setup(s, port, true);
            }
            if ((bits & 4) && s->vita_fifo_padded[port]) {
                s->vita_fifo_command4[port] = true;
                if (!s->vita_fifo_capture[port]) {
                    *reg |= 4;
                }
                bits &= ~4;
            }
            *reg |= bits;
        }
        dsdio_update(s);
        return;
    }
    if (addr >= DSDIO_PENDING && addr + size <= DSDIO_PENDING + 4) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.debug-sdio: write to the read-only "
                      "pending register (0x%" HWADDR_PRIx ")\n", addr);
        return;
    }
    if (!dsdio_fifo_vita_write(s, addr, value, size)) {
        dsdio_mem_write(s, addr, value, size);
    }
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
        unsigned port = (addr - DSDIO_CHANNEL) / 0x10;
        uint32_t bits = (uint32_t)value << shift;

        if (to_vita) {
            if ((bits & 2) && dsdio_fifo_setup(s, port, false)) {
                *reg |= bits;
            } else if ((bits & 4) && s->cp_fifo_stream[port]) {
                s->fifo_write_port = port;
            } else {
                *reg |= bits;
            }
        } else {
            *reg &= ~bits;
            if ((bits & 4) && s->vita_fifo_padded[port] &&
                !s->vita_fifo_capture[port]) {
                memcpy(s->vita_fifo_drain[port], s->vita_fifo[port],
                       s->vita_fifo_padded[port]);
                s->vita_fifo_drain_padded[port] =
                    s->vita_fifo_padded[port];
                s->vita_fifo_read[port] = 0;
                s->fifo_read_port = port;
                s->vita_fifo_padded[port] = 0;
                s->vita_fifo_command4[port] = false;
            }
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

static const MemoryRegionOps dsdio_fifo_ops = {
    .read = dsdio_fifo_read,
    .write = dsdio_fifo_write,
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
    memset(s->vita_fifo_length, 0, sizeof(s->vita_fifo_length));
    memset(s->vita_fifo_padded, 0, sizeof(s->vita_fifo_padded));
    memset(s->vita_fifo_drain_padded, 0,
           sizeof(s->vita_fifo_drain_padded));
    memset(s->vita_fifo_write, 0, sizeof(s->vita_fifo_write));
    memset(s->vita_fifo_read, 0, sizeof(s->vita_fifo_read));
    memset(s->cp_fifo_length, 0, sizeof(s->cp_fifo_length));
    memset(s->cp_fifo_padded, 0, sizeof(s->cp_fifo_padded));
    memset(s->cp_fifo_drain_padded, 0, sizeof(s->cp_fifo_drain_padded));
    memset(s->cp_fifo_write, 0, sizeof(s->cp_fifo_write));
    memset(s->cp_fifo_read, 0, sizeof(s->cp_fifo_read));
    memset(s->vita_fifo_capture, 0, sizeof(s->vita_fifo_capture));
    memset(s->vita_fifo_command4, 0, sizeof(s->vita_fifo_command4));
    memset(s->cp_fifo_stream, 0, sizeof(s->cp_fifo_stream));
    memset(s->cp_fifo_ready, 0, sizeof(s->cp_fifo_ready));
    s->fifo_read_port = -1;
    s->fifo_write_port = -1;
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
    memory_region_init_io(&s->fifo_mmio, obj, &dsdio_fifo_ops, s,
                          "psp2.debug-sdio.fifo", DSDIO_SIZE);
    sysbus_init_mmio(sbd, &s->vita_mmio);
    sysbus_init_mmio(sbd, &s->cp_mmio);
    sysbus_init_mmio(sbd, &s->fifo_mmio);
    qdev_init_gpio_out_named(DEVICE(obj), s->irq, "irq", DSDIO_CHANNELS_MAX);
    qdev_init_gpio_out_named(DEVICE(obj), &s->card_irq, "card-irq", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->card_detect, "card-detect", 1);
}

static const VMStateDescription vmstate_dsdio = {
    .name = "psp2.debug-sdio",
    .version_id = 5,
    .minimum_version_id = 5,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(mem, Psp2DebugSdioState, DSDIO_SIZE),
        VMSTATE_UINT32_ARRAY(to_cp, Psp2DebugSdioState, DSDIO_CHANNELS_MAX),
        VMSTATE_UINT32_ARRAY(to_vita, Psp2DebugSdioState, DSDIO_CHANNELS_MAX),
        VMSTATE_UINT8_2DARRAY_V(vita_fifo, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, DSDIO_PACKET_MAX, 5),
        VMSTATE_UINT8_2DARRAY_V(vita_fifo_drain, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, DSDIO_PACKET_MAX, 5),
        VMSTATE_UINT8_2DARRAY_V(cp_fifo, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, DSDIO_PACKET_MAX, 5),
        VMSTATE_UINT8_2DARRAY_V(cp_fifo_drain, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, DSDIO_PACKET_MAX, 5),
        VMSTATE_UINT32_ARRAY_V(vita_fifo_addr, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, 3),
        VMSTATE_UINT32_ARRAY_V(vita_fifo_length, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, 3),
        VMSTATE_UINT32_ARRAY_V(vita_fifo_padded, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, 3),
        VMSTATE_UINT32_ARRAY_V(vita_fifo_drain_padded, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, 5),
        VMSTATE_UINT32_ARRAY_V(vita_fifo_write, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, 3),
        VMSTATE_UINT32_ARRAY_V(vita_fifo_read, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, 3),
        VMSTATE_UINT32_ARRAY_V(cp_fifo_addr, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, 3),
        VMSTATE_UINT32_ARRAY_V(cp_fifo_length, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, 3),
        VMSTATE_UINT32_ARRAY_V(cp_fifo_padded, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, 3),
        VMSTATE_UINT32_ARRAY_V(cp_fifo_drain_padded, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, 5),
        VMSTATE_UINT32_ARRAY_V(cp_fifo_write, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, 3),
        VMSTATE_UINT32_ARRAY_V(cp_fifo_read, Psp2DebugSdioState,
                               DSDIO_CHANNELS_MAX, 3),
        VMSTATE_BOOL_ARRAY_V(vita_fifo_capture, Psp2DebugSdioState,
                             DSDIO_CHANNELS_MAX, 3),
        VMSTATE_BOOL_ARRAY_V(vita_fifo_command4, Psp2DebugSdioState,
                             DSDIO_CHANNELS_MAX, 3),
        VMSTATE_BOOL_ARRAY_V(cp_fifo_stream, Psp2DebugSdioState,
                             DSDIO_CHANNELS_MAX, 3),
        VMSTATE_BOOL_ARRAY_V(cp_fifo_ready, Psp2DebugSdioState,
                             DSDIO_CHANNELS_MAX, 3),
        VMSTATE_INT32_V(fifo_read_port, Psp2DebugSdioState, 3),
        VMSTATE_INT32_V(fifo_write_port, Psp2DebugSdioState, 3),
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
