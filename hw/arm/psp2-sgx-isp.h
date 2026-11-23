/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * Vita SGX software 3D back end: the ISP's per-sample rules and the PBE's pixel packing,
 * kept apart from the render so the unit tests can check them.
 */
#ifndef HW_ARM_PSP2_SGX_ISP_H
#define HW_ARM_PSP2_SGX_ISP_H

#include <fenv.h>
#include <math.h>

static inline bool sgx_pbe_clip_row(uint32_t minimum, uint32_t maximum,
                                   unsigned start, unsigned row, unsigned width,
                                   unsigned *first, unsigned *count)
{
    const unsigned left = MAX(start, minimum & 0xfff);
    const uint64_t end = MIN((uint64_t)start + width,
                             (uint64_t)(maximum & 0xfff) + 1);

    *first = 0;
    *count = 0;
    if (row < ((minimum >> 12) & 0xfff) ||
        row > ((maximum >> 12) & 0xfff) || left >= end) {
        return false;
    }
    *first = left;
    *count = end - left;
    return true;
}

static inline bool sgx_pbe_row_matches(const uint8_t *expected,
                                      const uint8_t *actual,
                                      uint32_t minimum, uint32_t maximum,
                                      unsigned start, unsigned row,
                                      unsigned width, unsigned bpp)
{
    unsigned first, count;

    if (!sgx_pbe_clip_row(minimum, maximum, start, row, width,
                          &first, &count)) {
        return true;
    }
    return memcmp(expected + (size_t)first * bpp,
                  actual + (size_t)first * bpp, (size_t)count * bpp) == 0;
}

typedef struct SgxIspPlane {
    double tx, ty, dx, dy, corner;
} SgxIspPlane;

static inline double sgx_isp_significand_reference(double value, int bits,
                                                 bool nearest)
{
    int exponent;
    double unit;

    if (!isfinite(value) || !value) {
        return value;
    }
    frexp(value, &exponent);
    unit = ldexp(1.0, exponent - bits);
    return (nearest ? nearbyint(value / unit) : trunc(value / unit)) * unit;
}

static inline double sgx_isp_significand(double value, int bits, bool nearest)
{
    const uint64_t exponent_mask = UINT64_C(0x7ff0000000000000);
    uint64_t encoding, exponent, step, mask, remainder, rounded;

    memcpy(&encoding, &value, sizeof(encoding));
    exponent = encoding & exponent_mask;
    if (!exponent || exponent == exponent_mask || bits < 1 || bits > 53) {
        return sgx_isp_significand_reference(value, bits, nearest);
    }
    if (bits == 53) {
        return value;
    }
    if (nearest && fegetround() != FE_TONEAREST) {
        return sgx_isp_significand_reference(value, bits, nearest);
    }
    step = UINT64_C(1) << (53 - bits);
    mask = step - 1;
    remainder = encoding & mask;
    rounded = encoding & ~mask;
    if (nearest &&
        (remainder > (step >> 1) ||
         (remainder == (step >> 1) && (bits == 1 || (rounded & step))))) {
        rounded += step;
        if ((rounded & exponent_mask) == exponent_mask) {
            return sgx_isp_significand_reference(value, bits, nearest);
        }
    }
    memcpy(&value, &rounded, sizeof(value));
    return value;
}

static inline void sgx_isp_plane_setup(SgxIspPlane *plane, const int64_t xy[3][2],
                                       const double attribute[3], double tx, double ty)
{
    double xpos[3], ypos[3], determinant, reciprocal;

    plane->tx = tx;
    plane->ty = ty;
    for (unsigned vertex = 0; vertex < 3; vertex++) {
        xpos[vertex] = xy[vertex][0] / 16.0 - tx;
        ypos[vertex] = xy[vertex][1] / 16.0 - ty;
    }
    determinant = (xpos[1] - xpos[0]) * (ypos[2] - ypos[0]) -
                  (xpos[2] - xpos[0]) * (ypos[1] - ypos[0]);
    if (!determinant) {
        plane->dx = plane->dy = plane->corner = NAN;
        return;
    }
    reciprocal = sgx_isp_significand(1.0 / determinant, 24, false);
    plane->dx = sgx_isp_significand(((attribute[1] - attribute[0]) * (ypos[2] - ypos[0]) -
                                   (attribute[2] - attribute[0]) * (ypos[1] - ypos[0])) *
                                  reciprocal, 16, true);
    plane->dy = sgx_isp_significand(((xpos[1] - xpos[0]) * (attribute[2] - attribute[0]) -
                                   (xpos[2] - xpos[0]) * (attribute[1] - attribute[0])) *
                                  reciprocal, 16, true);
    plane->corner = sgx_isp_significand((attribute[0] * (xpos[1] * ypos[2] - xpos[2] * ypos[1]) +
                                       attribute[1] * (xpos[2] * ypos[0] - xpos[0] * ypos[2]) +
                                       attribute[2] * (xpos[0] * ypos[1] - xpos[1] * ypos[0])) *
                                      reciprocal, 25, true);
}

static inline void sgx_isp_plane_quad(const SgxIspPlane *plane, const double xpos[4],
                                      const double ypos[4], double value[4])
{
    typedef double Double2 __attribute__((vector_size(16)));
    const Double2 origin_x = { plane->tx, plane->tx };
    const Double2 origin_y = { plane->ty, plane->ty };
    const Double2 slope_x = { plane->dx, plane->dx };
    const Double2 slope_y = { plane->dy, plane->dy };
    const Double2 corner = { plane->corner, plane->corner };

    for (unsigned pair = 0; pair < 4; pair += 2) {
        Double2 pixels_x, pixels_y, result;

        memcpy(&pixels_x, xpos + pair, sizeof(pixels_x));
        memcpy(&pixels_y, ypos + pair, sizeof(pixels_y));
        result = corner + slope_x * (pixels_x - origin_x) + slope_y * (pixels_y - origin_y);
        memcpy(value + pair, &result, sizeof(result));
    }
    for (unsigned pixel = 0; pixel < 4; pixel++) {
        value[pixel] = sgx_isp_significand(value[pixel], 16, false);
    }
}

/*
 * Sony's GXM colour formats are the PBE source 0 format bits. A packed pixel
 * lists its components high to low in swizzle order (gxm/constants.h:
 * U5U5U5U1_RGBA is U1U5U5U5 with the RGBA swizzle), so an RGBA F16F16F16F16
 * pixel stores half-float words A, B, G, R.
 */
#define SGX_PBE_U8U8U8U8_ABGR     0x00000000
#define SGX_PBE_F16F16F16F16_ABGR 0x01000000
#define SGX_PBE_F16F16F16F16_RGBA 0x01200000
/* Base F32F32 with swizzle GR: the low float is red, as VK_FORMAT_R32G32_SFLOAT stores it. */
#define SGX_PBE_F32F32_GR         0x11000000
/*
 * Pack mode 4 of PMODEEXT mode 2, EXTMODE2_A2F10F10F10 (gxm U2F10F10F10 ABGR,
 * 0x41000000), with SRCFORM_F16 (bit 25): the shader hands over half floats and
 * the PBE packs red, green and blue into 10-bit unsigned floats (five exponent
 * bits biased by 15, five mantissa bits) from bit 0 up, under a 2-bit alpha.
 */
#define SGX_PBE_U2F10F10F10_ABGR_F16 0x43000000
/*
 * Pack mode 1 of PMODEEXT mode 1, EXTMODE1_F32 (gxm F32 R, 0x10000000 under the
 * extension bit): one float a pixel, the shader's o0. A game renders a 32x32
 * luminance-sized target this way.
 */
#define SGX_PBE_F32_R             0x10800000
/*
 * U8U8U8U8 ABGR with SRCFORM_F16 (bit 25): the shader hands over half floats and the
 * PBE rounds them to bytes. Under the sideband's GAMMACORRECT (bits 13..12, value 1)
 * it encodes red, green and blue as sRGB on the way,
 * as a game's final 768x384 pass stores its image.
 */
#define SGX_PBE_U8U8U8U8_ABGR_F16 0x02000000
/*
 * gxm U8 (SCE_GXM_COLOR_BASE_FORMAT_U8, swizzle R): one byte a pixel, the low byte of
 * the shader's packed output (DevKit, EXTMODE1 U8). A game renders a 384x192 target
 * this way.
 */
#define SGX_PBE_U8_R              0x80800000
#define SGX_PBE_U5U6U5_BGR        0x30000000
/* The sideband's DITHER and GAMMACORRECT (bits 3 and 12-13). */
#define SGX_PBESB_DITHER          0x8
#define SGX_PBESB_GAMMA           0x1000

/*
 * An edge of a primitive in 1/16-pixel device coordinates, y down, directed so the inside
 * lies to its right on the screen (f > 0 below).
 */
typedef struct SgxIspEdge {
    int64_t ax, ay, dx, dy;
    bool top_left;
} SgxIspEdge;

static inline void sgx_isp_edge(SgxIspEdge *e, int64_t ax, int64_t ay, int64_t bx, int64_t by)
{
    e->ax = ax;
    e->ay = ay;
    e->dx = bx - ax;
    e->dy = by - ay;
    /*
     * The top-left rule: a sample exactly on an edge is inside when the edge is a top edge
     * (horizontal, the inside below it) or a left edge (the inside to its right on the
     * screen). With the winding used here, a top edge runs towards +x and a left edge
     * towards -y. The ISP's own rule for samples on an edge is not documented.
     */
    e->top_left = e->dy < 0 || (e->dy == 0 && e->dx > 0);
}

static inline bool sgx_isp_inside(const SgxIspEdge *e, int64_t x, int64_t y)
{
    const int64_t f = e->dx * (y - e->ay) - e->dy * (x - e->ax);

    return f > 0 || (f == 0 && e->top_left);
}

static inline void sgx_isp_edge_values(const SgxIspEdge *edge, unsigned count,
                                       int64_t x, int64_t y, int64_t value[4])
{
    for (unsigned index = 0; index < count; index++) {
        value[index] = edge[index].dx * (y - edge[index].ay) -
                       edge[index].dy * (x - edge[index].ax);
    }
}

static inline void sgx_isp_edge_steps(const SgxIspEdge *edge, unsigned count,
                                      const int64_t dx[2], const int64_t dy[2],
                                      int64_t step[2][4])
{
    for (unsigned phase = 0; phase < 2; phase++) {
        for (unsigned index = 0; index < count; index++) {
            step[phase][index] = edge[index].dx * dy[phase] -
                                 edge[index].dy * dx[phase];
        }
    }
}

static inline void sgx_isp_edge_advance(int64_t value[4],
                                        const int64_t step[4], unsigned count)
{
    for (unsigned index = 0; index < count; index++) {
        value[index] += step[index];
    }
}

static inline bool sgx_isp_edges_inside(const SgxIspEdge *edge, unsigned count,
                                        const int64_t value[4])
{
    for (unsigned index = 0; index < count; index++) {
        if (value[index] < 0 || (!value[index] && !edge[index].top_left)) {
            return false;
        }
    }
    return true;
}

typedef enum SgxIspCoverage {
    SGX_ISP_OUTSIDE,
    SGX_ISP_PARTIAL,
    SGX_ISP_INSIDE,
} SgxIspCoverage;

static inline SgxIspCoverage sgx_isp_box_coverage(
    const SgxIspEdge *edges, unsigned count, int64_t x0, int64_t y0,
    int64_t x1, int64_t y1)
{
    bool inside = true;

    for (unsigned index = 0; index < count; index++) {
        const SgxIspEdge *edge = &edges[index];
        const int64_t minimum =
            edge->dx * ((edge->dx < 0 ? y1 : y0) - edge->ay) -
            edge->dy * ((edge->dy > 0 ? x1 : x0) - edge->ax);
        const int64_t maximum =
            edge->dx * ((edge->dx < 0 ? y0 : y1) - edge->ay) -
            edge->dy * ((edge->dy > 0 ? x0 : x1) - edge->ax);

        if (maximum < 0 || (!maximum && !edge->top_left)) {
            return SGX_ISP_OUTSIDE;
        }
        inside &= minimum > 0 || (!minimum && edge->top_left);
    }
    return inside ? SGX_ISP_INSIDE : SGX_ISP_PARTIAL;
}

static inline double sgx_isp_depth_x(double corner, double slope, int64_t x)
{
    return corner + slope * x;
}

static inline float sgx_isp_depth_finish(double partial, double slope,
                                        int64_t y)
{
    return partial + slope * y;
}

/*
 * The TE's tile test: a primitive whose bounding box
 * includes the tile goes there unless one edge has all four closed tile corners strictly
 * outside. The tile's origin (x, y) and size (w, h) are in 1/16 pixel.
 */
static inline bool sgx_isp_tile_touched(const SgxIspEdge *edge, unsigned edges, int64_t x,
                                        int64_t y, int64_t w, int64_t h)
{
    for (unsigned e = 0; e < edges; e++) {
        const SgxIspEdge *d = &edge[e];
        bool outside = true;

        for (unsigned c = 0; c < 4 && outside; c++) {
            outside = d->dx * (y + (c >> 1) * h - d->ay) - d->dy * (x + (c & 1) * w - d->ax) < 0;
        }
        if (outside) {
            return false;
        }
    }
    return true;
}

/* ISPA DCMPMODE and ISPC SCMP: NEVER, LT, EQ, LE, GT, NE, GE, ALWAYS of a to b. */
static inline bool sgx_isp_compare(unsigned mode, double a, double b)
{
    switch (mode & 7) {
    case 0: return false;
    case 1: return a < b;
    case 2: return a == b;
    case 3: return a <= b;
    case 4: return a > b;
    case 5: return a != b;
    case 6: return a >= b;
    default: return true;
    }
}

/* The ISPC stencil operations: KEEP, ZERO, REPLACE, INCSAT, DECSAT, INVERT, INC, DEC. */
static inline uint8_t sgx_isp_stencil_op(unsigned op, uint8_t value, uint8_t ref)
{
    switch (op & 7) {
    case 0: return value;
    case 1: return 0;
    case 2: return ref;
    case 3: return value == 255 ? 255 : value + 1;
    case 4: return value ? value - 1 : 0;
    case 5: return ~value;
    case 6: return value + 1;
    default: return value - 1;
    }
}

/* ISPC with no ISPA CPRES: stencil ALWAYS, every operation KEEP, no masks. */
#define SGX_ISPC_DEFAULT 0x0e000000

/*
 * One sample's stencil and depth tests under an object's ISPA and ISPC words: the stencil
 * compares ISPA SREF and the stored value, both under SCMPMASK, with SCMP; the depth z
 * compares with the stored depth under DCMPMODE when the stencil test passed. The stencil
 * takes SOP1 (stencil fail) or SOP2 (depth fail), or SOP3 (pass) when apply_pass; the
 * result writes only the SWMASK bits. Returns whether both tests passed.
 */
static inline bool sgx_isp_test(uint32_t ispa, uint32_t ispc, float z, float depth,
                                uint8_t *stencil, bool apply_pass)
{
    const uint8_t ref = ispa & 0xff, cmp_mask = ispc >> 8, write_mask = ispc;
    const uint8_t stored = *stencil;
    const bool stencil_pass = sgx_isp_compare(ispc >> 25, ref & cmp_mask, stored & cmp_mask);
    const bool pass = stencil_pass && sgx_isp_compare(ispa >> 22, z, depth);
    const unsigned op = !stencil_pass ? ispc >> 22 : !pass ? ispc >> 19 : ispc >> 16;

    if (!pass || apply_pass) {
        *stencil = (stored & ~write_mask) | (sgx_isp_stencil_op(op, stored, ref) & write_mask);
    }
    return pass;
}

/* A passing sample's stencil after SOP3, for an object whose pass waited on its shader. */
static inline uint8_t sgx_isp_stencil_pass(uint32_t ispa, uint32_t ispc, uint8_t stored)
{
    const uint8_t write_mask = ispc;

    return (stored & ~write_mask) |
           (sgx_isp_stencil_op(ispc >> 16, stored, ispa & 0xff) & write_mask);
}

/*
 * One stored pixel of PBE format (SGX_PBE_* or a gxm integer colour format) from count
 * samples' output words (four words a sample, samples[] indexing o): the downscale
 * box-filters them, and the sideband's GAMMACORRECT encodes the average and its DITHER
 * narrows it by the pixel's surface position (x, y). Returns the bytes written to out, 0
 * for a format not modelled.
 */
unsigned sgx_pbe_pack(uint32_t format, uint32_t sideband, unsigned x, unsigned y,
                      const uint32_t (*o)[4], const unsigned *samples, unsigned count,
                      uint8_t *out);

/* Bytes a pixel of PBE format takes in memory. */
unsigned sgx_pbe_bytes(uint32_t format);

/*
 * The tile sample (row-major, 32 a row) that word n of output partition p holds for a
 * one-word format (psp2-sgx-isp.c, "Output partitions"): n's bits 0, 2, 3, 5 are x and
 * 1, 4, 6 are y within the partition's 16x8 block, as the DevKit's end-of-tile writes
 * land; partitions 2q and 2q + 1 are the upper and lower halves of quarter q = (q & 1,
 * q >> 1), which is the modelled order.
 */
static inline unsigned sgx_partition_sample(unsigned p, unsigned n)
{
    const unsigned x = (n & 1) | ((n >> 1) & 6) | ((n >> 2) & 8);
    const unsigned y = ((n >> 1) & 1) | ((n >> 3) & 2) | ((n >> 4) & 4);
    const unsigned q = p / 2;

    return ((q >> 1) * 16 + (p & 1) * 8 + y) * 32 + (q & 1) * 16 + x;
}

/*
 * A pixel's index in a PBE surface of stride pixels a row: linear, or 32x32-pixel tiles
 * row by row across the stride, each row-major (MEMLAYOUT 1).
 */
static inline uint32_t sgx_pbe_offset(bool tiled, unsigned stride, unsigned x, unsigned y)
{
    return tiled ? ((y / 32) * (stride / 32) + x / 32) * 1024 + (y % 32) * 32 + x % 32 :
                   y * stride + x;
}

#endif
