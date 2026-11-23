/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") machine: the display path: IFTU compositors and the DSI link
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
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "target/arm/cpu-qom.h"
#include "psp2.h"
#include "ui/console.h"
#include "ui/pixel_ops.h"
#include "psp2-frame-dump.h"

/* --------------------------------------------------------------------------------------
 * DSI0 (0xE5050000): SceDsi programs the video timing
 * (+0x004..+0x070), a command sequencer (+0x500..+0x51c) and the D-PHY (+0x800..), then
 * enables the head with +0x000. +0x050 is the interrupt status (cleared by writing the read
 * value back), +0x054 the enable mask; bit 1 is the frame (vsync) interrupt that SceDisplay's
 * vblank event waits for, delivered on GIC IRQ 213 while the head is enabled. Nothing waits
 * on the sequencer except +0x410 bit 20 (LP transmitter ready) and +0x414 bit 24 (HS packets
 * sent, set by the +0x508 commit that SendBlankingPacket waits for).
 *
 * As on hardware: +0x000 reads 0 whatever was written, +0x048 reads
 * 1 while the head streams and 0 once +0x000 = 0 stopped it, and a head streams only with
 * its Pervasive clocks up (psp2_pervasive_dsi_clocked), its lanes enabled (+0x940 = 0x200)
 * and its sequencer running (+0x51C = 1). The frame period stays fixed at 59.94 Hz.
 */
static void psp2_iftu_vsync(int unit);
static bool psp2_dsi_enabled;

#define PSP2_DSI0_BASE      0xE5050000
#define PSP2_DSI0_IRQ       213
#define PSP2_DSI_FRAME_NS   16683333          /* 59.94 Hz */

typedef struct Psp2Dsi {
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *frame;
    uint32_t regs[0x1000 / 4];              /* regs[0]: the last +0x000 write */
    uint32_t status, mask;
} Psp2Dsi;

/* Started with +0x000 and set up to stream (see above). */
static bool psp2_dsi_streaming(Psp2Dsi *d)
{
    return d->regs[0] && d->regs[0x51c / 4] == 1 && d->regs[0x940 / 4] == 0x200 &&
           psp2_pervasive_dsi_clocked(d->unit);
}

static void psp2_dsi_update_irq(Psp2Dsi *d)
{
    qemu_set_irq(d->irq, (d->status & d->mask) != 0);
}

static void psp2_dsi_frame(void *opaque)
{
    Psp2Dsi *d = opaque;

    if (!d->regs[0]) {
        return;
    }
    psp2_iftu_vsync();
    timer_mod(d->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PSP2_DSI_FRAME_NS);
}

static uint64_t psp2_dsi_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2Dsi *d = opaque;

    switch (addr) {
    case 0x000: return 0;                   /* hardware reads 0 in every state */
    case 0x048: return d->regs[0] ? 1 : 0;  /* streaming; 0 once stopped */
    case 0x04c: return 0;                   /* scanline */
    case 0x050: return d->status;
    case 0x054: return d->mask;
    case 0x410: return 1u << 20;            /* LP transmitter ready */
    case 0x414: return 0;                   /* HS sequence done, no errors */
    default:    return d->regs[addr / 4];
    }
}

static void psp2_dsi_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2Dsi *d = opaque;

    switch (addr) {
    case 0x000:
        d->regs[0] = value;
        psp2_dsi_enabled = value != 0;
        if (value) {
            timer_mod(d->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PSP2_DSI_FRAME_NS);
        } else {
            timer_del(d->frame);
        }
        return;
    case 0x050:
        d->status &= ~(uint32_t)value;
        psp2_dsi_update_irq(d);
        return;
    case 0x054:
        d->mask = value;
        psp2_dsi_update_irq(d);
        return;
    case 0x500: case 0x508: case 0x50c: case 0x510: case 0x514: case 0x518: case 0x51c:
        return;                             /* sequencer FIFOs and kicks */
    default:
        d->regs[addr / 4] = value;
        return;
    }
}

static const MemoryRegionOps psp2_dsi_ops = {
    .read = psp2_dsi_read,
    .write = psp2_dsi_write,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static int psp2_dsi_post_load(void *opaque, int version_id);

static const VMStateDescription vmstate_psp2_dsi = {
    .name = "psp2.dsi",
    .post_load = psp2_dsi_post_load,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2Dsi, 0x1000 / 4),
        VMSTATE_UINT32(status, Psp2Dsi),
        VMSTATE_UINT32(mask, Psp2Dsi),
        VMSTATE_TIMER_PTR(frame, Psp2Dsi),
        VMSTATE_END_OF_LIST()
    }
};

static int psp2_dsi_post_load(void *opaque, int version_id)
{
    Psp2Dsi *d = opaque;
    psp2_dsi_enabled = d->regs[0] != 0;
    psp2_dsi_update_irq(d);
    return 0;
}

static void psp2_dsi_reset(void *opaque)
{
    Psp2Dsi *d = opaque;
    memset(d->regs, 0, sizeof(d->regs));
    d->status = d->mask = 0;
    psp2_dsi_enabled = false;
    timer_del(d->frame);
    psp2_dsi_update_irq(d);
}

static void psp2_add_dsi(MemoryRegion *sysmem, qemu_irq irq)
{
    Psp2Dsi *d = g_new0(Psp2Dsi, 1);

    d->irq = irq;
    qemu_register_reset(psp2_dsi_reset, d);
    d->frame = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_dsi_frame, d);
    vmstate_register(NULL, 0, &vmstate_psp2_dsi, d);
    memory_region_init_io(&d->iomem, NULL, &psp2_dsi_ops, d, "psp2.dsi0", 0x1000);
    memory_region_add_subregion_overlap(sysmem, PSP2_DSI0_BASE, &d->iomem, 1);
}

/* --------------------------------------------------------------------------------------
 * IFTU (image transfer unit). Display 0 is IFTU0: plane blocks
 * a/b at 0xE5020000/0xE5021000 (IRQ 204/205) and the control block at 0xE5022000; display 1
 * is IFTU1 at 0xE5030000.. (IRQ 206/207); IFTU2 at 0xE5040000 (IRQ 255) is the standalone
 * colour-space-conversion/blit engine that ksceIftuCsc waits for. Plane block: +0x04 reads
 * (live bank << 1) | 1, +0x40 interrupt status (write clears), +0x50 kick, +0x58 interrupt
 * enable, +0x200/+0x300 two shadow banks with the SceIftuPlaneState (paddr at +0, pixel
 * format/width/height at +0x40/+0x44/+0x48, blank flag +0x4c, output at +0xa0.., scale and
 * destination rectangle at +0xc0..+0xd4); everything else is plain storage. Planes complete
 * a frame on the matching DSI head's vsync once the control block's start register is set.
 */
typedef struct Psp2IftuPlane {
    MemoryRegion iomem;
    qemu_irq irq;
    int index;
    uint32_t regs[0x1000 / 4];
    uint32_t status, live_bank;
    struct Psp2IftuCtl *ctl;
} Psp2IftuPlane;

typedef struct Psp2IftuCtl {
    MemoryRegion iomem;
    uint32_t regs[0x40];
    Psp2IftuPlane *plane[2];
    QemuConsole *con;
    int64_t capture_next_ns; /* diagnostic only; deliberately not migrated */
    char *capture_hash;
} Psp2IftuCtl;

static Psp2IftuCtl *psp2_iftu_ctl[2];

/* Initial scanout subset: plane A, packed RGBA bytes, unscaled and uncropped.
 * Unsupported modes remain black rather than reading them with a guessed layout.
 * Source: xerpi/vita-libbaremetal iftu.c/iftu.h and Sony lowio register writes.
 * Presentation never advances guest time or generates completion interrupts.
 */
static bool psp2_iftu_gfx_update(void *opaque)
{
    Psp2IftuCtl *c = opaque;
    DisplaySurface *surface = qemu_console_surface(c->con);
    Psp2IftuPlane *p = c->plane[0];
    uint32_t *b = &p->regs[(0x200 + 0x100 * p->live_bank) / 4];
    unsigned width = b[0x44 / 4], height = b[0x48 / 4];
    uint64_t stride = (uint64_t)width * 4 + b[0x54 / 4];
    unsigned x, y;
    bool supported = false;

    memset(surface_data(surface), 0, surface_stride(surface) * 544);
    if (!psp2_dsi_enabled || !(c->regs[0] & 1) ||
        !psp2_oled_visible() || b[0x4c / 4] || b[0x40 / 4] != 0x10 ||
        b[0x24 / 4] || b[0x28 / 4] ||
        b[0xc0 / 4] != 0x10000 || b[0xc4 / 4] != 0x10000 ||
        b[0xc8 / 4] || b[0xcc / 4] || !width || !height ||
        width > 4096 || height > 4096) {
        goto update;
    }
    supported = true;
    width = MIN(width, 960);
    height = MIN(height, 544);
    for (y = 0; y < height; y++) {
        hwaddr addr = (uint64_t)b[0] + y * stride;
        MemoryRegionSection sec = memory_region_find(get_system_memory(),
                                                     addr, width * 4);
        if (sec.mr && memory_region_is_ram(sec.mr) &&
            int128_get64(sec.size) >= width * 4) {
            const uint8_t *src = memory_region_get_ram_ptr(sec.mr) +
                                 sec.offset_within_region;
            uint32_t *dst = (uint32_t *)(surface_data(surface) +
                                        y * surface_stride(surface));
            for (x = 0; x < width; x++) {
                dst[x] = rgb_to_pixel32(src[x * 4], src[x * 4 + 1],
                                       src[x * 4 + 2]);
            }
        }
        if (!sec.mr || !memory_region_is_ram(sec.mr) ||
            int128_get64(sec.size) < width * 4) {
            supported = false;
        }
        if (sec.mr) {
            memory_region_unref(sec.mr);
        }
    }
update:
    if (getenv("PSP2_IFTU_FRAME_DIR")) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        if (now >= c->capture_next_ns) {
            c->capture_next_ns = now + 100000000;
            g_autofree uint8_t *rgba = g_malloc(960 * 544 * 4);
            for (y = 0; y < 544; y++) {
                const uint32_t *row = (const uint32_t *)(surface_data(surface) +
                                                       y * surface_stride(surface));
                for (x = 0; x < 960; x++) {
                    uint8_t *pixel = rgba + (y * 960 + x) * 4;
                    pixel[0] = row[x] >> 16;
                    pixel[1] = row[x] >> 8;
                    pixel[2] = row[x];
                    pixel[3] = 255;
                }
            }
            break;
        case 4:
            if (!blank_b) {
                memset(rgba, 0, PSP2_IFTU_BYTES);
                return false;
            }
            if (alpha != 256) {
                for (size_t n = 0; n < PSP2_IFTU_BYTES; n += 4) {
                    for (unsigned i = 0; i < 3; i++) {
                        rgba[n + i] = rgba[n + i] * alpha / 255;
                    }
                }
            }
            break;
        default:
            memset(rgba, 0, PSP2_IFTU_BYTES);
            return false;
            g_autofree char *hash = g_compute_checksum_for_data(G_CHECKSUM_SHA256,
                                                                rgba, 960 * 544 * 4);
            if (g_strcmp0(hash, c->capture_hash)) {
                g_free(c->capture_hash);
                c->capture_hash = g_strdup(hash);
                psp2_dump_frame(getenv("PSP2_IFTU_FRAME_DIR"), "IFTU", rgba,
                                960, 544, b[0], supported);
            }
        }
    }
    qemu_console_update_full(c->con);
    return true;
}

static const GraphicHwOps psp2_iftu_gfx_ops = {
    .gfx_update = psp2_iftu_gfx_update,
};

static void psp2_iftu_plane_update_irq(Psp2IftuPlane *p)
{
    qemu_set_irq(p->irq, (p->status & p->regs[0x58 / 4]) != 0);
}

/* Each DSI head latches only its own IFTU banks and signals their frame end. */
static void psp2_iftu_vsync(int unit)
{
    Psp2IftuCtl *ctl = psp2_iftu_ctl[unit];

    for (c = 0; c < 2; c++) {
        Psp2IftuCtl *ctl = psp2_iftu_ctl[c];
        if (!ctl || !ctl->regs[0]) {
            continue;
        }
        for (i = 0; i < 2; i++) {
            Psp2IftuPlane *p = ctl->plane[i];
            p->live_bank = ctl->regs[(i ? 0x18 : 0x10) / 4] & 1;
            p->status |= 0x108;
            psp2_iftu_plane_update_irq(p);
        }
        if (c == 0 && getenv("PSP2_IFTU_FRAME_DIR") &&
            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) >= ctl->capture_next_ns) {
            psp2_iftu_gfx_update(ctl);
        }
    }
}

static uint64_t psp2_iftu_plane_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2IftuPlane *p = opaque;

    switch (addr) {
    case 0x04: return (p->live_bank << 1) | 1;
    case 0x40: return p->status;
    default:   return p->regs[addr / 4];
    }
}

static void psp2_iftu_plane_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2IftuPlane *p = opaque;

    if (addr == 0x40) {
        p->status = 0;
        psp2_iftu_plane_update_irq(p);
        return;
    }
    p->regs[addr / 4] = value;
    if (addr == 0x58) {
        psp2_iftu_plane_update_irq(p);
    }
}

static const MemoryRegionOps psp2_iftu_plane_ops = {
    .read = psp2_iftu_plane_read,
    .write = psp2_iftu_plane_write,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static uint64_t psp2_iftu_ctl_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2IftuCtl *c = opaque;

    return addr < 0x100 ? c->regs[addr / 4] : 0;
}

static void psp2_iftu_ctl_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2IftuCtl *c = opaque;

    if (addr < 0x100) {
        c->regs[addr / 4] = value;
    }
}

static const MemoryRegionOps psp2_iftu_ctl_ops = {
    .read = psp2_iftu_ctl_read,
    .write = psp2_iftu_ctl_write,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static const VMStateDescription vmstate_psp2_iftu_plane = {
    .name = "psp2.iftu-plane",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2IftuPlane, 0x1000 / 4),
        VMSTATE_UINT32(status, Psp2IftuPlane),
        VMSTATE_UINT32(live_bank, Psp2IftuPlane),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_psp2_iftu_ctl = {
    .name = "psp2.iftu-control",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2IftuCtl, 0x40),
        VMSTATE_END_OF_LIST()
    }
};

static void psp2_iftu_reset(void *opaque)
{
    Psp2IftuCtl *c = opaque;
    c->capture_next_ns = 0;
    g_clear_pointer(&c->capture_hash, g_free);
    memset(c->regs, 0, sizeof(c->regs));
    for (unsigned i = 0; i < 2; i++) {
        Psp2IftuPlane *p = c->plane[i];
        memset(p->regs, 0, sizeof(p->regs));
        p->status = p->live_bank = 0;
        psp2_iftu_plane_update_irq(p);
    }
}

static void psp2_add_iftu(MemoryRegion *sysmem, int unit, hwaddr base, qemu_irq irq_a, qemu_irq irq_b)
{
    Psp2IftuCtl *c = g_new0(Psp2IftuCtl, 1);
    char name[24];
    int i;

    for (i = 0; i < 2; i++) {
        Psp2IftuPlane *p = g_new0(Psp2IftuPlane, 1);
        p->irq = i ? irq_b : irq_a;
        p->index = unit * 2 + i;
        p->ctl = c;
        c->plane[i] = p;
        vmstate_register(NULL, p->index, &vmstate_psp2_iftu_plane, p);
        snprintf(name, sizeof(name), "psp2.iftu%d%c", unit, 'a' + i);
        memory_region_init_io(&p->iomem, NULL, &psp2_iftu_plane_ops, p, name, 0x1000);
        memory_region_add_subregion_overlap(sysmem, base + i * 0x1000, &p->iomem, 1);
    }
    snprintf(name, sizeof(name), "psp2.iftuc%d", unit);
    memory_region_init_io(&c->iomem, NULL, &psp2_iftu_ctl_ops, c, name, 0x1000);
    memory_region_add_subregion_overlap(sysmem, base + 0x2000, &c->iomem, 1);
    psp2_iftu_ctl[unit] = c;
    qemu_register_reset(psp2_iftu_reset, c);
    if (unit == 0) {
        c->con = qemu_graphic_console_create(NULL, 0, &psp2_iftu_gfx_ops, c);
        qemu_console_resize(c->con, 960, 544);
    }
    vmstate_register(NULL, unit, &vmstate_psp2_iftu_ctl, c);
}

/* IFTU2: a job started with +0x00 = 1 completes shortly after; +0x40 status, write clears. */
typedef struct Psp2Iftu2 {
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *done;
    uint32_t regs[0x1000 / 4];
    uint32_t status;
} Psp2Iftu2;

static void psp2_iftu2_update_irq(Psp2Iftu2 *s)
{
    qemu_set_irq(s->irq, (s->status & s->regs[0x58 / 4]) != 0);
}

static void psp2_iftu2_done(void *opaque)
{
    Psp2Iftu2 *s = opaque;

    s->status |= 0x108;
    psp2_iftu2_update_irq(s);
}

static uint64_t psp2_iftu2_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2Iftu2 *s = opaque;

    return addr == 0x40 ? s->status : s->regs[addr / 4];
}

static void psp2_iftu2_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2Iftu2 *s = opaque;

    switch (addr) {
    case 0x00:
        s->regs[0] = value;
        if (value & 1) {
            timer_mod(s->done, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50 * SCALE_US);
        }
        return;
    case 0x40:
        s->status = 0;
        psp2_iftu2_update_irq(s);
        return;
    default:
        s->regs[addr / 4] = value;
        if (addr == 0x58) {
            psp2_iftu2_update_irq(s);
        }
        return;
    }
}

static const MemoryRegionOps psp2_iftu2_ops = {
    .read = psp2_iftu2_read,
    .write = psp2_iftu2_write,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static const VMStateDescription vmstate_psp2_iftu2 = {
    .name = "psp2.iftu2",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2Iftu2, 0x1000 / 4),
        VMSTATE_UINT32(status, Psp2Iftu2),
        VMSTATE_TIMER_PTR(done, Psp2Iftu2),
        VMSTATE_END_OF_LIST()
    }
};

static void psp2_add_iftu2(MemoryRegion *sysmem, qemu_irq irq)
{
    Psp2Iftu2 *s = g_new0(Psp2Iftu2, 1);

    s->irq = irq;
    s->done = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_iftu2_done, s);
    vmstate_register(NULL, 0, &vmstate_psp2_iftu2, s);
    memory_region_init_io(&s->iomem, NULL, &psp2_iftu2_ops, s, "psp2.iftu2", 0x1000);
    memory_region_add_subregion_overlap(sysmem, 0xE5040000, &s->iomem, 1);
}

void psp2_add_display(MemoryRegion *sysmem, qemu_irq *pic)
{
    psp2_add_iftu(sysmem, 0, 0xE5020000, PSP2_IRQ(pic, 204), PSP2_IRQ(pic, 205));
    psp2_add_iftu(sysmem, 1, 0xE5030000, PSP2_IRQ(pic, 206), PSP2_IRQ(pic, 207));
    psp2_add_iftu2(sysmem, PSP2_IRQ(pic, 255));
    psp2_add_dsi(sysmem, PSP2_IRQ(pic, PSP2_DSI0_IRQ));
}
