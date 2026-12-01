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
#include "qemu/rcu.h"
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
#include "system/address-spaces.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "target/arm/cpu-qom.h"
#include "psp2.h"
#include "ui/console.h"
#include "ui/pixel_ops.h"
#include "psp2-frame-stream.h"
#include "psp2-iftu2.h"
#include "trace.h"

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

/* The head QEMU shows: display 0, the panel's DSI0 and IFTU0, or a PS TV's HDMI (DSI1, IFTU1). */
static int psp2_display_unit(void)
{
    return psp2_is_dolce() ? 1 : 0;
}
static void psp2_iftu_display_off(void);
static bool psp2_dsi_enabled;

#define PSP2_DSI0_BASE      0xE5050000
#define PSP2_DSI0_IRQ       213
#define PSP2_DSI_FRAME_NS   16683333          /* 59.94 Hz */

typedef struct Psp2Dsi {
    MemoryRegion iomem;
    int unit;                               /* 0: OLED head, 1: HDMI head (no scanout) */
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
    if (d->unit == psp2_display_unit()) {
        psp2_dsi_enabled = psp2_dsi_streaming(d);
    }
    if (psp2_dsi_streaming(d)) {
        d->status |= 2;
        psp2_dsi_update_irq(d);
        psp2_iftu_vsync(d->unit);
    }
    timer_mod(d->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PSP2_DSI_FRAME_NS);
}

static uint64_t psp2_dsi_read_reg(Psp2Dsi *d, hwaddr addr)
{
    switch (addr) {
    case 0x000: return 0;                   /* hardware reads 0 in every state */
    case 0x048: return d->regs[0] ? 1 : 0;  /* streaming; 0 once stopped */
    case 0x04c: return 0;                   /* scanline */
    case 0x050: return d->status;
    case 0x054: return d->mask;
    case 0x410: return 1u << 20;            /* LP transmitter ready */
    case 0x414: return d->regs[addr / 4];   /* sequencer completion/error status */
    default:    return d->regs[addr / 4];
    }
}

static uint64_t psp2_dsi_read(void *opaque, hwaddr addr, unsigned size)
{
    return psp2_dsi_read_reg(opaque, addr);
}

static void psp2_dsi_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2Dsi *d = opaque;

    trace_psp2_dsi_write(d->unit, addr, value, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    switch (addr) {
    case 0x000:
        d->regs[0] = value;
        if (d->unit == psp2_display_unit()) {
            psp2_dsi_enabled = value != 0 && psp2_dsi_streaming(d);
        }
        trace_psp2_dsi_control(d->unit, value, psp2_dsi_streaming(d),
                                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        if (value) {
            timer_mod(d->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PSP2_DSI_FRAME_NS);
        } else {
            timer_del(d->frame);
            if (d->unit == psp2_display_unit()) {
                psp2_iftu_display_off();
            }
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
    case 0x500:
        d->regs[addr / 4] = value;
        return;
    case 0x508:
        d->regs[addr / 4] = value;
        d->regs[0x414 / 4] |= 1u << 24;     /* HS packet sequence sent */
        return;
    case 0x510:
        d->regs[addr / 4] = value;
        d->regs[0x414 / 4] |= 1;            /* LP command completed */
        return;
    case 0x50c:
        d->regs[0x414 / 4] &= ~(uint32_t)value;
        return;
    case 0x514: case 0x518: case 0x51c:
        d->regs[addr / 4] = value;
        return;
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
    if (d->unit == psp2_display_unit()) {
        psp2_dsi_enabled = psp2_dsi_streaming(d);
    }
    psp2_dsi_update_irq(d);
    return 0;
}

static void psp2_dsi_reset(void *opaque)
{
    Psp2Dsi *d = opaque;
    memset(d->regs, 0, sizeof(d->regs));
    d->status = d->mask = 0;
    if (d->unit == psp2_display_unit()) {
        psp2_dsi_enabled = false;
    }
    timer_del(d->frame);
    psp2_dsi_update_irq(d);
}

/*
 * DSI1 (0xE5060000, GIC IRQ 210) is the HDMI head: the same block, enabled by SceDisplay's
 * display 1 once SceHdmi has a sink; its frames raise the interrupt but scan nothing out.
 */
#define PSP2_DSI1_BASE      0xE5060000

static void psp2_add_dsi(MemoryRegion *sysmem, int unit, qemu_irq irq)
{
    Psp2Dsi *d = g_new0(Psp2Dsi, 1);

    d->unit = unit;
    d->irq = irq;
    qemu_register_reset(psp2_dsi_reset, d);
    d->frame = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_dsi_frame, d);
    vmstate_register(NULL, unit, &vmstate_psp2_dsi, d);
    memory_region_init_io(&d->iomem, NULL, &psp2_dsi_ops, d, unit ? "psp2.dsi1" : "psp2.dsi0",
                          0x1000);
    memory_region_add_subregion_overlap(sysmem, unit ? PSP2_DSI1_BASE : PSP2_DSI0_BASE,
                                        &d->iomem, 1);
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
#define PSP2_IFTU_WIDTH     960
#define PSP2_IFTU_HEIGHT    544
/* The largest output a head drives: the HDMI head's 1080 lines. */
#define PSP2_IFTU_MAX_WIDTH  1920
#define PSP2_IFTU_MAX_HEIGHT 1080
#define PSP2_IFTU_BYTES     (PSP2_IFTU_MAX_WIDTH * PSP2_IFTU_MAX_HEIGHT * 4)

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
    int unit;
    /* Diagnostic recording only; deliberately not migrated. */
    int64_t sample_next_ns;
    uint8_t *frame, *layer;             /* the console's composition */
    struct Psp2IftuRecorder *recorder;
} Psp2IftuCtl;

/* What composing display 0 reads, latched from the registers. */
typedef struct Psp2IftuState {
    bool dsi, oled;
    uint32_t ctl[0x40];
    struct {
        uint32_t bank;
        uint32_t live[0x100 / 4];       /* the live shadow bank */
        uint32_t alpha, opaque, period; /* plane +0x8c, +0xa0, +0x180 */
    } plane[2];
} Psp2IftuState;

/*
 * Recording composes on its own thread from a state latched at the vsync, so the
 * vsync holds the BQL only for that copy and not for two plane scans, a compare
 * and the stream conversion. A latch the thread has not taken yet is replaced by
 * the next one.
 */
typedef struct Psp2IftuRecorder {
    QemuThread thread;
    QemuMutex lock;
    QemuCond cond;
    bool pending;
    int64_t pending_ns;
    Psp2IftuState state;
    uint8_t *frame, *layer, *recorded;
    unsigned recorded_width, recorded_height;
    bool have_recorded;
    char *scanout;
} Psp2IftuRecorder;

static Psp2IftuCtl *psp2_iftu_ctl[2];
static int64_t psp2_iftu_sample_ns = NANOSECONDS_PER_SECOND / 30;

static uint32_t *psp2_iftu_live(Psp2IftuPlane *p)
{
    return &p->regs[(0x200 + 0x100 * p->live_bank) / 4];
}

static void psp2_iftu_latch(Psp2IftuCtl *c, Psp2IftuState *s)
{
    s->dsi = psp2_dsi_enabled;
    s->oled = psp2_is_dolce() ? psp2_hdmi_visible() : psp2_oled_visible();
    memcpy(s->ctl, c->regs, sizeof(s->ctl));
    for (unsigned i = 0; i < 2; i++) {
        Psp2IftuPlane *p = c->plane[i];

        s->plane[i].bank = p->live_bank;
        memcpy(s->plane[i].live, psp2_iftu_live(p), sizeof(s->plane[i].live));
        s->plane[i].alpha = p->regs[0x8c / 4];
        s->plane[i].opaque = p->regs[0xa0 / 4];
        s->plane[i].period = p->regs[0x180 / 4];
    }
}

/*
 * One plane's live bank into the head's WxH RGBA output (plane +0xa4/+0xa8: 960x544 on the
 * handheld, 720x480 on the PS TV's HDMI head at 480p). A blank plane paints black. Supported
 * subset: format 0x10 (RGBA bytes, named A8B8G8R8 in xerpi's header) and 0x20 (BGRA bytes:
 * the wiki calls 0x10 BGRX8888 and 0x20 RGBX8888, so 0x20 is taken to be 0x10 with red and
 * blue swapped; not traced), no source offset (+0x24/+0x28) or padding (+0x60..+0x6c), and
 * +0xd0/+0xd4 zero. +0xc0/+0xc4 are 16.16 source steps per output pixel (sampled nearest)
 * and +0xc8/+0xcc the output position: the PS TV letterboxes SceShell's 960x544 into
 * 684x456 at (18, 12) of 720x480 with steps 0x1674d/0x13168. Other layouts stay black and
 * report false rather than being read with a guessed layout. Invalid or non-RAM addresses
 * are never read as MMIO.
 */
static bool psp2_iftu_plane_scanout(const uint32_t *b, uint8_t *rgba, unsigned ow,
                                    unsigned oh)
{
    unsigned width = b[0x44 / 4], height = b[0x48 / 4];
    uint32_t step_x = b[0xc0 / 4], step_y = b[0xc4 / 4];
    unsigned ox = b[0xc8 / 4], oy = b[0xcc / 4], dw, dh;
    uint64_t stride = (uint64_t)width * 4 + b[0x54 / 4];
    bool supported = true, bgra = b[0x40 / 4] == 0x20;

    memset(rgba, 0, (size_t)ow * oh * 4);
    if (b[0x4c / 4]) {
        return true;
    }
    if ((b[0x40 / 4] != 0x10 && !bgra) || b[0x24 / 4] || b[0x28 / 4] ||
        !step_x || !step_y || b[0xd0 / 4] || b[0xd4 / 4] || b[0x60 / 4] || b[0x64 / 4] ||
        b[0x68 / 4] || b[0x6c / 4] || !width || !height ||
        width > 4096 || height > 4096 || ox >= ow || oy >= oh) {
        return false;
    }
    dw = MIN((((uint64_t)width << 16) + step_x - 1) / step_x, ow - ox);
    dh = MIN((((uint64_t)height << 16) + step_y - 1) / step_y, oh - oy);
    for (unsigned y = 0; y < dh; y++) {
        uint64_t row = MIN((uint64_t)y * step_y >> 16, height - 1);
        hwaddr addr = (uint64_t)b[0] + row * stride;
        MemoryRegionSection sec = memory_region_find(get_system_memory(),
                                                     addr, width * 4);

        if (sec.mr && memory_region_is_ram(sec.mr) &&
            int128_get64(sec.size) >= width * 4) {
            const uint8_t *src = memory_region_get_ram_ptr(sec.mr) +
                                 sec.offset_within_region;
            uint8_t *dst = rgba + ((size_t)(oy + y) * ow + ox) * 4;

            for (unsigned x = 0; x < dw; x++) {
                const uint8_t *t = src + MIN((uint64_t)x * step_x >> 16, width - 1) * 4;

                dst[x * 4] = t[bgra ? 2 : 0];
                dst[x * 4 + 1] = t[1];
                dst[x * 4 + 2] = t[bgra ? 0 : 2];
                dst[x * 4 + 3] = 255;
            }
        } else {
            supported = false;
        }
        if (sec.mr) {
            memory_region_unref(sec.mr);
        }
    }
    return supported;
}

/*
 * Display-0 output: plane a is the background and plane b is merged into it.
 * ksceIftuSetMergeSetting sets control +0x04 bit 0 for any mode but 0x80 and writes
 * the mode to the blending control +0x20; ksceIftuSetAlpha writes +0xa0 = 1 for alpha
 * 0x100 (opaque), otherwise +0x8c = alpha.
 *
 * Mode 4 weights plane a by plane b's alpha: SceDisplay (0x81006f9c) gunzips its
 * logo onto plane a and raises the alpha from 0 to 0xff, a step of 3 per vblank, with
 * plane b blank, and the logo stays up after the ramp. Mode 2 is additive (psdevwiki
 * IFTU Registers: blending control bit 1): SceAppMgr pairs it with an opaque plane b
 * and keeps one plane blank, which adds black. SceShell's SGX surfaces are scanned out
 * on plane b over a blank plane a, and SceInitialSetup's on plane a under SceShell's
 * blanked plane b. What a live plane b adds in mode 4, how a sum of two framebuffers
 * saturates, and the other modes are unknown, so those stay black and report false.
 * Presentation never advances guest time or generates completion interrupts.
 */
static bool psp2_iftu_compose(const Psp2IftuState *s, uint8_t *rgba, uint8_t *layer,
                              unsigned *width, unsigned *height)
{
    unsigned ow = s->plane[0].live[0xa4 / 4], oh = s->plane[0].live[0xa8 / 4];
    bool sized = ow && oh && ow <= PSP2_IFTU_MAX_WIDTH && oh <= PSP2_IFTU_MAX_HEIGHT;
    size_t bytes;
    bool supported;

    if (!sized) {
        ow = PSP2_IFTU_WIDTH;
        oh = PSP2_IFTU_HEIGHT;
    }
    *width = ow;
    *height = oh;
    bytes = (size_t)ow * oh * 4;
    if (!sized || !s->dsi || !(s->ctl[0x00 / 4] & 1) || !s->oled) {
        memset(rgba, 0, bytes);
        return false;
    }
    supported = psp2_iftu_plane_scanout(s->plane[0].live, rgba, ow, oh);
    if (s->ctl[0x04 / 4] & 1) {
        unsigned alpha = s->plane[1].opaque ? 256 : MIN(s->plane[1].alpha, 255);
        bool blank_b = s->plane[1].live[0x4c / 4];

        if (!blank_b && (s->plane[1].live[0xa4 / 4] != ow ||
                         s->plane[1].live[0xa8 / 4] != oh)) {
            memset(rgba, 0, bytes);
            return false;
        }
        supported &= psp2_iftu_plane_scanout(s->plane[1].live, layer, ow, oh);
        switch (s->ctl[0x20 / 4]) {
        case 0:
            if (!blank_b) {
                memset(rgba, 0, bytes);
                return false;
            }
            break;
        case 2:
            if (alpha != 256) {
                memset(rgba, 0, bytes);
                return false;
            }
            /*
             * With one plane blank the sum cannot overflow. With both live - a first boot
             * leaves SceDisplay's logo buffer on plane a under SceInitialSetup's plane b -
             * the sum is clamped; that the hardware saturates rather than wraps is assumed.
             */
            for (size_t n = 0; n < bytes; n += 4) {
                for (unsigned i = 0; i < 3; i++) {
                    rgba[n + i] = MIN(rgba[n + i] + layer[n + i], 255);
                }
            }
            break;
        case 4:
            if (!blank_b) {
                memset(rgba, 0, bytes);
                return false;
            }
            if (alpha != 256) {
                for (size_t n = 0; n < bytes; n += 4) {
                    for (unsigned i = 0; i < 3; i++) {
                        rgba[n + i] = rgba[n + i] * alpha / 255;
                    }
                }
            }
            break;
        default:
            memset(rgba, 0, bytes);
            return false;
        }
    }
    return supported;
}

static bool psp2_iftu_gfx_update(void *opaque)
{
    Psp2IftuCtl *c = opaque;
    DisplaySurface *surface = qemu_console_surface(c->con);
    Psp2IftuState state;

    unsigned width, height;

    psp2_iftu_latch(c, &state);
    psp2_iftu_compose(&state, c->frame, c->layer, &width, &height);
    if (surface_width(surface) != width || surface_height(surface) != height) {
        qemu_console_resize(c->con, width, height);
        surface = qemu_console_surface(c->con);
    }
    for (unsigned y = 0; y < height; y++) {
        const uint8_t *src = c->frame + y * width * 4;
        uint32_t *dst = (uint32_t *)(surface_data(surface) +
                                    y * surface_stride(surface));

        for (unsigned x = 0; x < width; x++) {
            dst[x] = rgb_to_pixel32(src[x * 4], src[x * 4 + 1], src[x * 4 + 2]);
        }
    }
    qemu_console_update_full(c->con);
    return true;
}

static const GraphicHwOps psp2_iftu_gfx_ops = {
    .gfx_update = psp2_iftu_gfx_update,
};

/* Both planes' live banks as JSON; the addresses are left out of the change summary. */
static char *psp2_iftu_describe(const Psp2IftuState *st, bool supported, bool addresses)
{
    GString *s = g_string_new(NULL);

    g_string_append_printf(s, "{\"supported\":%s,\"dsi\":%d,\"oled\":%d,"
                           "\"control\":{\"start\":%u,\"ctrl\":%u,\"select\":[%u,%u],"
                           "\"merge\":%u},\"planes\":[",
                           supported ? "true" : "false", st->dsi,
                           st->oled, st->ctl[0x00 / 4], st->ctl[0x04 / 4],
                           st->ctl[0x10 / 4], st->ctl[0x18 / 4], st->ctl[0x20 / 4]);
    for (unsigned i = 0; i < 2; i++) {
        const uint32_t *b = st->plane[i].live;

        g_string_append_printf(s, "%s{\"bank\":%u,", i ? "," : "", st->plane[i].bank);
        if (addresses) {
            g_string_append_printf(s, "\"paddr\":[%u,%u,%u],", b[0x00 / 4],
                                   b[0x04 / 4], b[0x08 / 4]);
        }
        g_string_append_printf(s, "\"format\":%u,\"size\":[%u,%u],\"blank\":%u,"
                               "\"leftover\":[%u,%u],\"unk20\":%u,\"src\":[%u,%u,%u,%u],"
                               "\"dst\":[%u,%u,%u,%u],\"padding\":[%u,%u,%u,%u],"
                               "\"output\":[%u,%u,%u],\"alpha\":%u,\"opaque\":%u,"
                               "\"period\":%u}",
                               b[0x40 / 4], b[0x44 / 4], b[0x48 / 4], b[0x4c / 4],
                               b[0x54 / 4], b[0x58 / 4], b[0x20 / 4],
                               b[0x24 / 4], b[0x28 / 4], b[0xc0 / 4], b[0xc4 / 4],
                               b[0xc8 / 4], b[0xcc / 4], b[0xd0 / 4], b[0xd4 / 4],
                               b[0x60 / 4], b[0x64 / 4], b[0x68 / 4], b[0x6c / 4],
                               b[0xa0 / 4], b[0xa4 / 4], b[0xa8 / 4],
                               st->plane[i].alpha, st->plane[i].opaque,
                               st->plane[i].period);
    }
    g_string_append(s, "]}");
    return g_string_free(s, false);
}

/*
 * Record the composed display-0 output on the guest clock: at most once per sampling
 * period, and only when the pixels changed. The capture tool repeats the last frame.
 */
static void *psp2_iftu_record_thread(void *opaque)
{
    Psp2IftuRecorder *r = opaque;
    Psp2IftuState state;

    /* The plane scans look guest RAM up in memory maps that RCU frees. */
    rcu_register_thread();
    for (;;) {
        g_autofree char *summary = NULL;
        g_autofree char *meta = NULL;
        int64_t now;
        unsigned width, height;
        bool supported;

        qemu_mutex_lock(&r->lock);
        while (!r->pending) {
            qemu_cond_wait(&r->cond, &r->lock);
        }
        state = r->state;
        now = r->pending_ns;
        r->pending = false;
        qemu_mutex_unlock(&r->lock);

        supported = psp2_iftu_compose(&state, r->frame, r->layer, &width, &height);
        summary = psp2_iftu_describe(&state, supported, false);
        meta = psp2_iftu_describe(&state, supported, true);
        if (g_strcmp0(summary, r->scanout)) {
            g_free(r->scanout);
            r->scanout = g_steal_pointer(&summary);
        }
        if (r->have_recorded && width == r->recorded_width &&
            height == r->recorded_height &&
            !memcmp(r->frame, r->recorded, (size_t)width * height * 4)) {
            continue;
        }
        memcpy(r->recorded, r->frame, (size_t)width * height * 4);
        r->recorded_width = width;
        r->recorded_height = height;
        r->have_recorded = true;
        psp2_frame_stream_write(PSP2_FRAME_DISPLAY, now, r->frame, width, height,
                                state.plane[0].live[0], supported, meta);
    }
    return NULL;
}

static void psp2_iftu_record(Psp2IftuCtl *c, bool force)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    Psp2IftuRecorder *r = c->recorder;

    if ((!force && now < c->sample_next_ns) || !psp2_frame_stream_enabled()) {
        return;
    }
    c->sample_next_ns = now + psp2_iftu_sample_ns;
    if (!r) {
        r = c->recorder = g_new0(Psp2IftuRecorder, 1);
        r->frame = g_malloc0(PSP2_IFTU_BYTES);
        r->layer = g_malloc0(PSP2_IFTU_BYTES);
        r->recorded = g_malloc0(PSP2_IFTU_BYTES);
        qemu_mutex_init(&r->lock);
        qemu_cond_init(&r->cond);
        qemu_thread_create(&r->thread, "psp2.display", psp2_iftu_record_thread, r,
                           QEMU_THREAD_DETACHED);
    }
    qemu_mutex_lock(&r->lock);
    psp2_iftu_latch(c, &r->state);
    r->pending_ns = now;
    r->pending = true;
    qemu_cond_signal(&r->cond);
    qemu_mutex_unlock(&r->lock);
}

static void psp2_iftu_plane_update_irq(Psp2IftuPlane *p)
{
    qemu_set_irq(p->irq, (p->status & p->regs[0x58 / 4]) != 0);
}

/* Each DSI head latches only its own IFTU banks and signals their frame end. */
static void psp2_iftu_vsync(int unit)
{
    Psp2IftuCtl *ctl = psp2_iftu_ctl[unit];

    if (!ctl || !ctl->regs[0]) {
        return;
    }
    for (int plane = 0; plane < 2; plane++) {
        Psp2IftuPlane *p = ctl->plane[plane];

        p->live_bank = ctl->regs[(plane ? 0x18 : 0x10) / 4] & 1;
        p->status |= 0x108;
        psp2_iftu_plane_update_irq(p);
    }
    if (unit == psp2_display_unit()) {
        psp2_iftu_record(ctl, false);
    }
}

/* The panel link stopped: no further vsyncs will sample the now-black output. */
static void psp2_iftu_display_off(void)
{
    if (psp2_iftu_ctl[psp2_display_unit()]) {
        psp2_iftu_record(psp2_iftu_ctl[psp2_display_unit()], true);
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

    trace_psp2_iftu_write(p->index, addr, value, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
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

    trace_psp2_iftuc_write(c->unit, addr, value, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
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
    c->sample_next_ns = 0;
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

    c->unit = unit;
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
    if (unit == psp2_display_unit()) {
        c->frame = g_malloc0(PSP2_IFTU_BYTES);
        c->layer = g_malloc0(PSP2_IFTU_BYTES);
        c->con = qemu_graphic_console_create(NULL, 0, &psp2_iftu_gfx_ops, c);
        qemu_console_resize(c->con, PSP2_IFTU_WIDTH, PSP2_IFTU_HEIGHT);
    }
    vmstate_register(NULL, unit, &vmstate_psp2_iftu_ctl, c);
}

typedef struct Psp2Iftu2 {
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *done;
    uint32_t regs[0x1000 / 4];
    uint32_t job_regs[0x1000 / 4];
    uint32_t status;
    bool pending;
} Psp2Iftu2;

static bool psp2_iftu2_memory_valid(void *opaque, uint64_t address,
                                  size_t size, bool write)
{
    MemoryRegionSection section = memory_region_find(get_system_memory(),
                                                     address, size);
    bool valid = section.mr && int128_get64(section.size) == size &&
                 memory_region_is_ram(section.mr) &&
                 (!write || !memory_region_is_rom(section.mr));

    if (section.mr) {
        memory_region_unref(section.mr);
    }
    return valid;
}

static bool psp2_iftu2_memory_read(void *opaque, uint64_t address,
                                 void *data, size_t size)
{
    return address_space_read(&address_space_memory, address,
                              MEMTXATTRS_UNSPECIFIED, data, size) == MEMTX_OK;
}

static bool psp2_iftu2_memory_write(void *opaque, uint64_t address,
                                  const void *data, size_t size)
{
    return address_space_write(&address_space_memory, address,
                               MEMTXATTRS_UNSPECIFIED, data, size) == MEMTX_OK;
}

static void psp2_iftu2_update_irq(Psp2Iftu2 *s)
{
    qemu_set_irq(s->irq, (s->status & s->regs[0x58 / 4]) != 0);
}

static void psp2_iftu2_done(void *opaque)
{
    Psp2Iftu2 *s = opaque;
    const Psp2IftuMemory memory = {
        .valid = psp2_iftu2_memory_valid,
        .read = psp2_iftu2_memory_read,
        .write = psp2_iftu2_memory_write,
    };

    s->pending = false;
    if (!psp2_iftu2_convert(s->job_regs, &memory)) {
        qemu_log_mask(LOG_UNIMP, "psp2.iftu2: unsupported or invalid conversion "
                      "src=%08x %ux%u dst=%08x %ux%u; no fake completion\n",
                      s->job_regs[0x240 / 4], s->job_regs[0x244 / 4],
                      s->job_regs[0x248 / 4], s->job_regs[0x2a0 / 4],
                      s->job_regs[0x2a4 / 4], s->job_regs[0x2a8 / 4]);
        return;
    }
    s->status |= 0x108;
    psp2_iftu2_update_irq(s);
}

static uint64_t psp2_iftu2_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2Iftu2 *s = opaque;

    return addr == 0x40 ? s->status : s->regs[addr / 4];
}

/* PSP2_IFTU2_TRACE prints the first jobs' non-zero registers, to read a driver's job off the firmware */
static void psp2_iftu2_trace_job(Psp2Iftu2 *s)
{
    static int jobs = -1;
    GString *line;
    unsigned i;

    if (jobs < 0) {
        jobs = getenv("PSP2_IFTU2_TRACE") ? 4 : 0;
    }
    if (!jobs) {
        return;
    }
    jobs--;
    line = g_string_new(NULL);
    g_string_printf(line, "iftu2 job %.6f:", qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9);
    for (i = 0; i < ARRAY_SIZE(s->job_regs); i++) {
        if (s->job_regs[i]) {
            g_string_append_printf(line, " %03x=%08x", i * 4, s->job_regs[i]);
        }
    }
    fprintf(stderr, "%s\n", line->str);
    g_string_free(line, true);
}

static void psp2_iftu2_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2Iftu2 *s = opaque;

    switch (addr) {
    case 0x00:
        s->regs[0] = value;
        if (value & 1) {
            if (s->pending) {
                qemu_log_mask(LOG_GUEST_ERROR, "psp2.iftu2: start while busy\n");
                return;
            }
            memcpy(s->job_regs, s->regs, sizeof(s->job_regs));
            psp2_iftu2_trace_job(s);
            s->pending = true;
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
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2Iftu2, 0x1000 / 4),
        VMSTATE_UINT32_ARRAY_V(job_regs, Psp2Iftu2, 0x1000 / 4, 2),
        VMSTATE_BOOL_V(pending, Psp2Iftu2, 2),
        VMSTATE_UINT32(status, Psp2Iftu2),
        VMSTATE_TIMER_PTR(done, Psp2Iftu2),
        VMSTATE_END_OF_LIST()
    }
};

static void psp2_iftu2_reset(void *opaque)
{
    Psp2Iftu2 *state = opaque;

    timer_del(state->done);
    memset(state->regs, 0, sizeof(state->regs));
    memset(state->job_regs, 0, sizeof(state->job_regs));
    state->status = 0;
    state->pending = false;
    psp2_iftu2_update_irq(state);
}

static void psp2_add_iftu2(MemoryRegion *sysmem, qemu_irq irq)
{
    Psp2Iftu2 *s = g_new0(Psp2Iftu2, 1);

    s->irq = irq;
    s->done = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_iftu2_done, s);
    qemu_register_reset(psp2_iftu2_reset, s);
    vmstate_register(NULL, 0, &vmstate_psp2_iftu2, s);
    memory_region_init_io(&s->iomem, NULL, &psp2_iftu2_ops, s, "psp2.iftu2", 0x1000);
    memory_region_add_subregion_overlap(sysmem, 0xE5040000, &s->iomem, 1);
}

void psp2_add_display(MemoryRegion *sysmem, qemu_irq *pic)
{
    psp2_iftu_sample_ns = NANOSECONDS_PER_SECOND / psp2_frame_stream_fps;
    psp2_add_iftu(sysmem, 0, 0xE5020000, PSP2_IRQ(pic, 204), PSP2_IRQ(pic, 205));
    psp2_add_iftu(sysmem, 1, 0xE5030000, PSP2_IRQ(pic, 206), PSP2_IRQ(pic, 207));
    psp2_add_iftu2(sysmem, PSP2_IRQ(pic, 255));
    psp2_add_dsi(sysmem, 0, PSP2_IRQ(pic, PSP2_DSI0_IRQ));
    psp2_add_dsi(sysmem, 1, PSP2_IRQ(pic, 210));
}
