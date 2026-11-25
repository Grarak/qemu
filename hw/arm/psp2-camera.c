/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") cameras: the two OmniVision VGA sensors on I2C,
 * the two serial-camera receivers and the two CIF capture engines that write
 * frames to memory.
 *
 * Everything here is read out of SceLowio's SceCsiForDriver and camera.skprx:
 *
 * - Port p has its CSI receiver at 0xE3050000 + p * 0x10000 (INTID 160 + 2p)
 *   and its CIF at
 *   0xE3020000 + p * 0x10000 (INTID 166 + 2p), from lowio's table at
 *   0x81009114.
 * - The sensors answer at 7-bit address 0x3A, camera 0 (front) on I2C bus 1
 *   and camera 1 (back) on bus 0, with 16-bit big-endian register addresses
 *   that auto-increment over bursts of up to 60 registers.  The chip ID at
 *   0x300A/0x300B must read 0x77 0x35 (0x8100988C); the wiki's Components
 *   page names OV7738-based "OV2B1AG" modules.  Software reset is 0x0103 bit 0,
 *   stream on 0x0100 bit 0.
 * - On this board (hardware info 0x416000, (hw & 0xfe0000) == 0x400000)
 *   camera n uses port 1 - n, so port p receives the sensor on
 *   I2C bus p.
 * - CIF registers (as SceLowio drives them): +0x04 = 1 starts, +0x00 = 1 stops,
 *   +0x08 bit 0 reads running; +0x0C = 0x301100 | (mode >> 4), +0x24 =
 *   0xFF0000 | (mode & 0xF) with mode 0x10 planar YUV 4:2:2, 0x11 packed and
 *   0x30 8-bit raw; +0x34 width, +0x3C height; three buffers {Y, U, V} at
 *   +0x4C/+0x54/+0x58, +0x78/+0x7C/+0x80 and +0x84/+0x88/+0x8C, Y pitch at
 *   +0x50 and chroma pitch at +0x5C.  Each finished frame sets +0xBC bit 24
 *   (write one to clear) and +0xB4 = the buffer just written, 1..3; SceLowio's
 *   handler 0x81006C58 reads +0xBC, writes it back, and on bit 24 passes
 *   +0xB4 to camera.skprx's sub-interrupt handler.
 *
 * Not established, and chosen here: the buffers are filled in the order 1, 2,
 * 3; packed 4:2:2 is written Y0 U Y1 V; the sensor's input clock (the frame
 * period follows its timing registers through a relation fitted to the
 * firmware's own frame-rate scripts, psp2_cam_frame_ns); what the sensor sees
 * is a moving colour-bar test card rather than a scene.  Sensor power and
 * clock gating (GPIO 10/11, CameraClk) are not modelled.
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "system/reset.h"
#include "psp2.h"

#define PSP2_CAM_PORTS          2
#define PSP2_CAM_I2C_ADDR       0x3a
#define PSP2_CSI_BASE           0xE3050000
#define PSP2_CIF_BASE           0xE3020000
#define PSP2_CIF_IRQ            166

/* Sensor registers the model gives a meaning to. */
#define OV_STREAM               0x0100      /* bit 0: streaming */
#define OV_SOFT_RESET           0x0103      /* bit 0: reset the register file */
#define OV_CHIP_ID_HIGH         0x300a
#define OV_CHIP_ID_LOW          0x300b
#define OV_REVISION             0x302a

/* CIF */
#define CIF_STOP                0x00
#define CIF_START               0x04
#define CIF_RUNNING             0x08
#define CIF_MODE                0x0c
#define CIF_FORMAT              0x24
#define CIF_WIDTH               0x34
#define CIF_HEIGHT              0x3c
#define CIF_Y_PITCH             0x50
#define CIF_C_PITCH             0x5c
#define CIF_DONE_BUFFER         0xb4
#define CIF_STATUS              0xbc
#define CIF_STATUS_FRAME        (1u << 24)

typedef struct Psp2CamSensor {
    uint8_t regs[0x10000];
    uint16_t index;
} Psp2CamSensor;

typedef struct Psp2CamPort {
    MemoryRegion csi_mr, cif_mr;
    int port;
    qemu_irq irq;
    QEMUTimer *frame;
    uint32_t csi[0x1000 / 4];
    uint32_t cif[0x1000 / 4];
    uint32_t next_buffer;
    uint32_t frames;
    Psp2CamSensor sensor;           /* the sensor wired to this port's CSI lanes */
    uint8_t *input_frame;
    unsigned input_width;
    unsigned input_height;
    int input_stream_fd;
    bool input_stream;
    uint8_t input_header[16];
    size_t input_header_used;
    uint8_t *input_pending;
    size_t input_pending_used;
    size_t input_pending_size;
    unsigned input_pending_width;
    unsigned input_pending_height;
} Psp2CamPort;

static Psp2CamPort *psp2_cam_ports[PSP2_CAM_PORTS];

static bool psp2_cam_input_header(const uint8_t *header, unsigned *width,
                                 unsigned *height, size_t *size)
{
    if (memcmp(header, "P2CF", 4)) {
        return false;
    }
    *width = ldl_le_p(header + 4);
    *height = ldl_le_p(header + 8);
    *size = ldl_le_p(header + 12);
    return *width && !(*width & 1) && *height && *width <= 4096 &&
           *height <= 4096 && *size == (size_t)*width * *height * 2;
}

static void psp2_cam_input_update(Psp2CamPort *port)
{
    unsigned completed = 0;

    if (port->input_stream_fd < 0) {
        return;
    }
    for (unsigned attempt = 0; attempt < 128 && completed < 2; attempt++) {
        bool header = port->input_header_used < sizeof(port->input_header);
        uint8_t *target = header ? port->input_header + port->input_header_used :
                         port->input_pending + port->input_pending_used;
        size_t needed = header ? sizeof(port->input_header) - port->input_header_used :
                        port->input_pending_size - port->input_pending_used;
        ssize_t received = read(port->input_stream_fd, target, needed);

        if (received < 0 && (errno == EAGAIN || errno == EINTR)) {
            return;
        }
        if (received < 0) {
            error_report("psp2.camera: port %u stream read failed: %s",
                         port->port, strerror(errno));
            close(port->input_stream_fd);
            port->input_stream_fd = -1;
        }
        if (received <= 0) {
            port->input_header_used = 0;
            port->input_pending_used = 0;
            g_clear_pointer(&port->input_pending, g_free);
            return;
        }
        if (header) {
            port->input_header_used += received;
            if (port->input_header_used == sizeof(port->input_header)) {
                if (!psp2_cam_input_header(port->input_header,
                                           &port->input_pending_width,
                                           &port->input_pending_height,
                                           &port->input_pending_size)) {
                    error_report("psp2.camera: invalid P2CF stream header on port %u; "
                                 "disconnecting the input", port->port);
                    close(port->input_stream_fd);
                    port->input_stream_fd = -1;
                    return;
                }
                port->input_pending = g_malloc(port->input_pending_size);
                port->input_pending_used = 0;
            }
        } else {
            port->input_pending_used += received;
            if (port->input_pending_used == port->input_pending_size) {
                g_free(port->input_frame);
                port->input_frame = port->input_pending;
                port->input_pending = NULL;
                port->input_width = port->input_pending_width;
                port->input_height = port->input_pending_height;
                port->input_pending_used = 0;
                port->input_header_used = 0;
                completed++;
            }
        }
    }
}

/* ------------------------------------------------------------------ *
 * Sensor
 * ------------------------------------------------------------------ */

/*
 * The revision register.  camera.skprx sets a variant flag when
 * (rev & 0xEF) != 0xE0; the value on a real unit is not
 * established.  The flag changes only the 50/60 Hz banding setup and turns
 * on the driver's flicker polling of 0x3C0C; no timing or geometry.  0xE0
 * keeps it clear.
 */
#define PSP2_CAM_REVISION       0xe0

static void psp2_cam_sensor_reset(Psp2CamSensor *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[OV_CHIP_ID_HIGH] = 0x77;
    s->regs[OV_CHIP_ID_LOW] = 0x35;
    s->regs[OV_REVISION] = PSP2_CAM_REVISION;
    s->index = 0;
}

static void psp2_cam_sensor_write(Psp2CamSensor *s, uint16_t reg, uint8_t value)
{
    switch (reg) {
    case OV_CHIP_ID_HIGH:
    case OV_CHIP_ID_LOW:
    case OV_REVISION:
        return;
    case OV_SOFT_RESET:
        if (value & 1) {
            psp2_cam_sensor_reset(s);
            return;
        }
        break;
    }
    s->regs[reg] = value;
}

/*
 * PSP2_CAMERA_TRACE prints the sensors' I2C transfers and the CSI and CIF register writes with
 * the guest time, to read a driver's start sequence off the firmware.
 */
static bool psp2_cam_trace(void)
{
    static int on = -1;

    if (on < 0) {
        on = getenv("PSP2_CAMERA_TRACE") != NULL;
    }
    return on;
}

static void psp2_cam_trace_bytes(const char *what, int bus, uint16_t reg, const uint8_t *data,
                                 unsigned n)
{
    GString *line = g_string_new(NULL);
    unsigned i;

    g_string_printf(line, "camera %.6f bus %d %s %04x:",
                    qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9, bus, what, reg);
    for (i = 0; i < n; i++) {
        g_string_append_printf(line, " %02x", data[i]);
    }
    fprintf(stderr, "%s\n", line->str);
    g_string_free(line, true);
}

static Psp2CamSensor *psp2_cam_sensor(int bus, uint8_t addr)
{
    if (addr != PSP2_CAM_I2C_ADDR || bus < 0 || bus >= PSP2_CAM_PORTS ||
        !psp2_cam_ports[bus]) {
        return NULL;
    }
    return &psp2_cam_ports[bus]->sensor;
}

bool psp2_camera_i2c_present(int bus, uint8_t addr)
{
    return psp2_cam_sensor(bus, addr) != NULL;
}

/* A write phase: two register address bytes, then data that auto-increments. */
void psp2_camera_i2c_write(int bus, uint8_t addr, const uint8_t *data, unsigned n)
{
    Psp2CamSensor *s = psp2_cam_sensor(bus, addr);
    unsigned i;

    if (!s || n < 2) {
        return;
    }
    s->index = data[0] << 8 | data[1];
    if (psp2_cam_trace()) {
        psp2_cam_trace_bytes("write", bus, s->index, data + 2, n - 2);
    }
    for (i = 2; i < n; i++) {
        psp2_cam_sensor_write(s, s->index++, data[i]);
    }
}

void psp2_camera_i2c_read(int bus, uint8_t addr, uint8_t *data, unsigned n)
{
    Psp2CamSensor *s = psp2_cam_sensor(bus, addr);
    uint16_t reg = s ? s->index : 0;
    unsigned i;

    for (i = 0; i < n; i++) {
        data[i] = s ? s->regs[s->index++] : 0xff;
    }
    if (s && psp2_cam_trace()) {
        psp2_cam_trace_bytes("read", bus, reg, data, n);
    }
}

/* ------------------------------------------------------------------ *
 * Frames
 * ------------------------------------------------------------------ */

/*
 * The frame period, from the sensor's timing registers: HTS (0x380C/D) by VTS
 * (0x380E/F) pixel clocks, with the clock set by the PLL multiplier 0x3036,
 * the pre-divider 0x3037[3:0], the root divider 0x3037 bit 4 (/2) and the
 * system divider 0x3035[7:4].
 *
 * The input clock is not established.  camera.skprx's frame-rate scripts
 * (at 0x8100A5A4) all satisfy
 *     fps = 48036480 * (M / (P * R)) / 17 / (S * HTS * VTS)
 * with M / (P * R) = 17 in every format script, to within 0.2 % of the frame
 * rate each script is named after (and of its per-rate read
 * timeouts), so the model uses that: 2.8256753 MHz per unit of M/(P*R).
 * Until the scripts have run, 1/30 s.
 */
#define PSP2_CAM_DEFAULT_NS     (NANOSECONDS_PER_SECOND / 30)
#define PSP2_CAM_CLOCK_X17      48036480ULL     /* Hz times 17, see above */

static int64_t psp2_cam_frame_ns(Psp2CamPort *p)
{
    const uint8_t *r = p->sensor.regs;
    uint64_t hts = (r[0x380c] << 8) | r[0x380d];
    uint64_t vts = (r[0x380e] << 8) | r[0x380f];
    uint64_t m = r[0x3036], pre = r[0x3037] & 0xf, root = (r[0x3037] & 0x10) ? 2 : 1;
    uint64_t sys = r[0x3035] >> 4;

    if (!hts || !vts || !m || !pre || !sys) {
        return PSP2_CAM_DEFAULT_NS;
    }
    /* period = S * HTS * VTS * P * R * 17 / (48036480 * M) seconds */
    return muldiv64(sys * hts * vts * pre * root * 17, NANOSECONDS_PER_SECOND,
                    PSP2_CAM_CLOCK_X17) / m;
}

static bool psp2_cam_streaming(Psp2CamPort *p)
{
    return psp2_pervasive_csi_clocked(p->port) &&
           (p->sensor.regs[OV_STREAM] & 1) && (p->csi[0] & 1);
}

/* The test card: eight colour bars, a band that moves one step per frame. */
static void psp2_cam_pixel(Psp2CamPort *p, unsigned x, unsigned y,
                           unsigned w, unsigned h, uint8_t *yuv)
{
    static const uint8_t bars[8][3] = {
        { 235, 128, 128 }, { 210, 16, 146 }, { 170, 166, 16 }, { 145, 54, 34 },
        { 106, 202, 222 }, { 81, 90, 240 }, { 41, 240, 110 }, { 16, 128, 128 },
    };
    unsigned bar = w ? x * 8 / w : 0;
    unsigned band = h ? (p->frames * 4) % h : 0;

    if (p->input_frame) {
        size_t luma_size = (size_t)w * h;
        size_t chroma_offset = (size_t)y * (w / 2) + x / 2;

        yuv[0] = p->input_frame[(size_t)y * w + x];
        yuv[1] = p->input_frame[luma_size + chroma_offset];
        yuv[2] = p->input_frame[luma_size + luma_size / 2 + chroma_offset];
        return;
    }
    if (p->port) {
        bar = 7 - bar;                  /* tell the two cameras apart */
    }
    if (y >= band && y < band + 16) {
        yuv[0] = 128;
        yuv[1] = yuv[2] = 128;
        return;
    }
    memcpy(yuv, bars[bar], 3);
}

static bool psp2_cam_buffer_valid(hwaddr address, size_t row_bytes,
                                   unsigned rows, uint32_t pitch)
{
    if (!address || pitch < row_bytes) {
        return false;
    }
    for (unsigned row = 0; row < rows; row++) {
        hwaddr start = address + (hwaddr)row * pitch;
        MemoryRegionSection section = memory_region_find(get_system_memory(),
                                                         start, row_bytes);
        bool valid = start + row_bytes <= UINT64_C(0x100000000) &&
                     section.mr && int128_get64(section.size) == row_bytes &&
                     memory_region_is_ram(section.mr) &&
                     !memory_region_is_rom(section.mr);

        if (section.mr) {
            memory_region_unref(section.mr);
        }
        if (!valid) {
            return false;
        }
    }
    return true;
}

static bool psp2_cam_write_frame(Psp2CamPort *p, unsigned buffer)
{
    static const unsigned yreg[3] = { 0x4c, 0x78, 0x84 };
    uint32_t w = p->cif[CIF_WIDTH / 4] & 0xffff;
    uint32_t h = p->cif[CIF_HEIGHT / 4] & 0xffff;
    uint32_t ypitch = p->cif[CIF_Y_PITCH / 4];
    uint32_t cpitch = p->cif[CIF_C_PITCH / 4];
    hwaddr ya = p->cif[yreg[buffer] / 4];
    hwaddr ua = p->cif[yreg[buffer] / 4 + 1 + (buffer == 0)];
    hwaddr va = p->cif[yreg[buffer] / 4 + 2 + (buffer == 0)];
    bool packed = (p->cif[CIF_FORMAT / 4] & 0xf) == 1;
    bool raw = (p->cif[CIF_MODE / 4] & 0xf) == 3;
    g_autofree uint8_t *yrow = NULL, *urow = NULL, *vrow = NULL;
    uint8_t yuv[3];
    unsigned x, y;

    psp2_cam_input_update(p);
    if (p->input_stream && !p->input_frame) {
        return false;
    }
    if (!w || !h || w > 4096 || h > 4096 || (!raw && (w & 1)) ||
        !psp2_cam_buffer_valid(ya, packed ? w * 2 : w, h, ypitch) ||
        (!packed && !raw &&
         (!psp2_cam_buffer_valid(ua, w / 2, h, cpitch) ||
          !psp2_cam_buffer_valid(va, w / 2, h, cpitch)))) {
        return false;
    }
    if (p->input_frame && (w != p->input_width || h != p->input_height)) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.camera: CIF%u %ux%u does not match "
                      "the explicit %ux%u sensor input frame\n", p->port, w, h,
                      p->input_width, p->input_height);
        return false;
    }
    yrow = g_malloc(packed ? w * 2 : w);
    urow = g_malloc(w / 2 + 1);
    vrow = g_malloc(w / 2 + 1);
    for (y = 0; y < h; y++) {
        for (x = 0; x < w; x++) {
            psp2_cam_pixel(p, x, y, w, h, yuv);
            if (packed) {
                yrow[x * 2] = yuv[0];
                yrow[x * 2 + 1] = x & 1 ? yuv[2] : yuv[1];
            } else {
                yrow[x] = yuv[0];
                if (!(x & 1)) {
                    urow[x / 2] = yuv[1];
                    vrow[x / 2] = yuv[2];
                }
            }
        }
        if (address_space_write(&address_space_memory, ya + (hwaddr)y * ypitch,
                                 MEMTXATTRS_UNSPECIFIED, yrow,
                                 packed ? w * 2 : w) != MEMTX_OK) {
            return false;
        }
        if (!packed && !raw) {
            if (address_space_write(&address_space_memory, ua + (hwaddr)y * cpitch,
                                     MEMTXATTRS_UNSPECIFIED, urow, w / 2) != MEMTX_OK ||
                address_space_write(&address_space_memory, va + (hwaddr)y * cpitch,
                                     MEMTXATTRS_UNSPECIFIED, vrow, w / 2) != MEMTX_OK) {
                return false;
            }
        }
    }
    return true;
}

static void psp2_cam_update_irq(Psp2CamPort *p)
{
    qemu_set_irq(p->irq, (p->cif[CIF_STATUS / 4] & CIF_STATUS_FRAME) != 0);
}

static void psp2_cam_frame(void *opaque)
{
    Psp2CamPort *p = opaque;

    if (!(p->cif[CIF_RUNNING / 4] & 1)) {
        return;
    }
    if (psp2_cam_streaming(p) && psp2_cam_write_frame(p, p->next_buffer)) {
        p->cif[CIF_DONE_BUFFER / 4] = p->next_buffer + 1;
        p->cif[CIF_STATUS / 4] |= CIF_STATUS_FRAME;
        p->next_buffer = (p->next_buffer + 1) % 3;
        p->frames++;
        psp2_cam_update_irq(p);
    }
    timer_mod(p->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + psp2_cam_frame_ns(p));
}

/* ------------------------------------------------------------------ *
 * Registers
 * ------------------------------------------------------------------ */

static uint64_t psp2_cif_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2CamPort *p = opaque;

    return p->cif[addr / 4];
}

static void psp2_cif_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2CamPort *p = opaque;

    if (psp2_pervasive_csi_in_reset(p->port)) {
        return;
    }
    if (psp2_cam_trace()) {
        fprintf(stderr, "camera %.6f cif%u +0x%02x = 0x%08x\n",
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9, p->port, (unsigned)addr,
                (uint32_t)value);
    }
    switch (addr) {
    case CIF_START:
        p->cif[addr / 4] = value;
        if ((value & 1) && !(p->cif[CIF_RUNNING / 4] & 1)) {
            p->cif[CIF_RUNNING / 4] |= 1;
            p->next_buffer = 0;
            timer_mod(p->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      psp2_cam_frame_ns(p));
        }
        return;
    case CIF_STOP:
        p->cif[addr / 4] = value;
        if (value & 1) {
            p->cif[CIF_RUNNING / 4] &= ~1u;
            timer_del(p->frame);
        }
        return;
    case CIF_RUNNING:
    case CIF_DONE_BUFFER:
        return;                         /* read-only */
    case CIF_STATUS:
        p->cif[addr / 4] &= ~(uint32_t)value;
        psp2_cam_update_irq(p);
        return;
    default:
        p->cif[addr / 4] = value;
        return;
    }
}

static const MemoryRegionOps psp2_cif_ops = {
    .read = psp2_cif_read,
    .write = psp2_cif_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

/* The CSI receiver: its settings are stored; +0x00 bit 0 turns it on. */
static uint64_t psp2_csi_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2CamPort *p = opaque;

    return p->csi[addr / 4];
}

static void psp2_csi_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2CamPort *p = opaque;

    if (!psp2_pervasive_csi_in_reset(p->port)) {
        if (psp2_cam_trace()) {
            fprintf(stderr, "camera %.6f csi%u +0x%02x = 0x%08x\n",
                    qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9, p->port, (unsigned)addr,
                    (uint32_t)value);
        }
        p->csi[addr / 4] = value;
    }
}

static const MemoryRegionOps psp2_csi_ops = {
    .read = psp2_csi_read,
    .write = psp2_csi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void psp2_cam_capture_reset(Psp2CamPort *port)
{
    timer_del(port->frame);
    memset(port->csi, 0, sizeof(port->csi));
    memset(port->cif, 0, sizeof(port->cif));
    port->next_buffer = 0;
    qemu_set_irq(port->irq, 0);
}

void psp2_camera_domain_reset(unsigned port)
{
    if (port < PSP2_CAM_PORTS && psp2_cam_ports[port]) {
        psp2_cam_capture_reset(psp2_cam_ports[port]);
    }
}

static int psp2_cam_post_load(void *opaque, int version_id)
{
    Psp2CamPort *port = opaque;

    if (psp2_pervasive_csi_in_reset(port->port)) {
        psp2_cam_capture_reset(port);
    } else {
        psp2_cam_update_irq(port);
    }
    return 0;
}

static void psp2_cam_reset(void *opaque)
{
    Psp2CamPort *p = opaque;

    psp2_cam_capture_reset(p);
    p->frames = 0;
    psp2_cam_sensor_reset(&p->sensor);
}

static const VMStateDescription vmstate_psp2_cam = {
    .name = "psp2.camera",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = psp2_cam_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(csi, Psp2CamPort, 0x1000 / 4),
        VMSTATE_UINT32_ARRAY(cif, Psp2CamPort, 0x1000 / 4),
        VMSTATE_UINT32(next_buffer, Psp2CamPort),
        VMSTATE_UINT32(frames, Psp2CamPort),
        VMSTATE_UINT8_ARRAY(sensor.regs, Psp2CamPort, 0x10000),
        VMSTATE_UINT16(sensor.index, Psp2CamPort),
        VMSTATE_TIMER_PTR(frame, Psp2CamPort),
        VMSTATE_END_OF_LIST()
    }
};

char *psp2_camera_input[2];

void psp2_add_camera(MemoryRegion *sysmem, qemu_irq *pic)
{
    int n;

    for (n = 0; n < PSP2_CAM_PORTS; n++) {
        Psp2CamPort *p = g_new0(Psp2CamPort, 1);
        char name[24];

        p->port = n;
        p->input_stream_fd = -1;
        const char *input_path = psp2_camera_input[n];

        if (input_path && *input_path) {
            g_autofree char *input = NULL;
            gsize input_size = 0;
            g_autoptr(GError) input_error = NULL;
            struct stat input_stat;

            if (stat(input_path, &input_stat) < 0) {
                error_report("psp2.camera: cannot stat %s: %s",
                             input_path, strerror(errno));
                exit(1);
            }
            if (S_ISFIFO(input_stat.st_mode)) {
                p->input_stream_fd = open(input_path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
                if (p->input_stream_fd < 0) {
                    error_report("psp2.camera: cannot open %s: %s",
                                 input_path, strerror(errno));
                    exit(1);
                }
                p->input_stream = true;
            } else {
                size_t frame_size;

                if (!S_ISREG(input_stat.st_mode) || input_stat.st_size > 4096 * 4096 * 2 + 16 ||
                    !g_file_get_contents(input_path, &input, &input_size, &input_error)) {
                    error_report("psp2.camera: cannot load %s: %s",
                                 input_path, input_error ? input_error->message :
                                 "expected a regular file or FIFO");
                    exit(1);
                }
                if (input_size < 16 ||
                    !psp2_cam_input_header((uint8_t *)input, &p->input_width,
                                           &p->input_height, &frame_size) ||
                    input_size != 16 + frame_size) {
                    error_report("psp2.camera: %s must contain a P2CF header and "
                                 "one matching YUV422 planar frame", input_path);
                    exit(1);
                }
                p->input_frame = g_memdup2(input + 16, input_size - 16);
            }
        }
        p->irq = PSP2_IRQ(pic, PSP2_CIF_IRQ + 2 * n);
        p->frame = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_cam_frame, p);
        psp2_cam_sensor_reset(&p->sensor);
        snprintf(name, sizeof(name), "psp2.csi%d", n);
        memory_region_init_io(&p->csi_mr, NULL, &psp2_csi_ops, p, name, 0x1000);
        memory_region_add_subregion_overlap(sysmem, PSP2_CSI_BASE + n * 0x10000,
                                            &p->csi_mr, 1);
        snprintf(name, sizeof(name), "psp2.cif%d", n);
        memory_region_init_io(&p->cif_mr, NULL, &psp2_cif_ops, p, name, 0x1000);
        memory_region_add_subregion_overlap(sysmem, PSP2_CIF_BASE + n * 0x10000,
                                            &p->cif_mr, 1);
        qemu_register_reset(psp2_cam_reset, p);
        vmstate_register(NULL, n, &vmstate_psp2_cam, p);
        psp2_cam_ports[n] = p;
    }
}
