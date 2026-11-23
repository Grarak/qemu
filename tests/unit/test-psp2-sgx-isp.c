/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * Vita SGX software 3D back end: the ISP's coverage and fill rule, its depth and stencil
 * tests, the PBE's packing and the texture unit's addressing and filtering.
 */
#include "qemu/osdep.h"
#include <float.h>
#include <math.h>
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "hw/arm/psp2-sgx-shader.h"
#include "hw/arm/psp2-sgx-isp.h"
#include "hw/arm/psp2-sgx-tex.h"

/* The texture cache's decoder lives in the device; these tests build textures directly. */
uint8_t *sgx_texture_load(Psp2Sgx *s, const uint32_t words[4], SgxTextureLayout *layout,
                          uint64_t *content, Error **errp);
uint8_t *sgx_texture_load(Psp2Sgx *s, const uint32_t words[4], SgxTextureLayout *layout,
                          uint64_t *content, Error **errp)
{
    error_setg(errp, "no device");
    return NULL;
}

typedef struct Triangle {
    SgxIspEdge edge[3];
} Triangle;

/* Edges as the ISP sets them up: wound so the positive side is inside (psp2-sgx-isp.c). */
static bool triangle(Triangle *t, const int64_t v[3][2])
{
    const int64_t area = (v[1][0] - v[0][0]) * (v[2][1] - v[0][1]) -
                         (v[2][0] - v[0][0]) * (v[1][1] - v[0][1]);
    const unsigned order[3] = { 0, area > 0 ? 1 : 2, area > 0 ? 2 : 1 };

    if (!area) {
        return false;
    }
    for (unsigned e = 0; e < 3; e++) {
        const int64_t *a = v[order[e]], *b = v[order[(e + 1) % 3]];

        sgx_isp_edge(&t->edge[e], a[0], a[1], b[0], b[1]);
    }
    return true;
}

static bool covers(const Triangle *t, int64_t x, int64_t y)
{
    for (unsigned e = 0; e < 3; e++) {
        if (!sgx_isp_inside(&t->edge[e], x, y)) {
            return false;
        }
    }
    return true;
}

static void test_edge_walk(void)
{
    GRand *random = g_rand_new_with_seed(0x365543);
    uint64_t checked = 0;

    for (unsigned test = 0; test < 10000; test++) {
        SgxIspEdge edges[4];
        uint8_t positions[4][2];
        const unsigned count = 3 + (test & 1);
        const int64_t origin_x = g_rand_int_range(random, -65536, 65536);
        const int64_t origin_y = g_rand_int_range(random, -65536, 65536);

        for (unsigned index = 0; index < count; index++) {
            sgx_isp_edge(&edges[index],
                         g_rand_int_range(random, -65536, 65536),
                         g_rand_int_range(random, -65536, 65536),
                         g_rand_int_range(random, -65536, 65536),
                         g_rand_int_range(random, -65536, 65536));
        }
        for (unsigned sample = 0; sample < 4; sample++) {
            positions[sample][0] = g_rand_int_range(random, 0, 16);
            positions[sample][1] = g_rand_int_range(random, 0, 16);
        }
        if (!(test % 7)) {
            memset(positions, 0, sizeof(positions));
            sgx_isp_edge(&edges[0], origin_x, origin_y,
                         origin_x + 64, origin_y);
            sgx_isp_edge(&edges[1], origin_x, origin_y + 64,
                         origin_x, origin_y);
            sgx_isp_edge(&edges[2], origin_x + 64, origin_y + 64,
                         origin_x, origin_y);
            if (count == 4) {
                sgx_isp_edge(&edges[3], origin_x, origin_y,
                             origin_x, origin_y);
            }
        }
        for (unsigned mode = 0; mode < 4; mode++) {
            const unsigned sx = 1 + (mode & 1), sy = 1 + (mode >> 1);
            const unsigned first = test % 16;

            for (unsigned row = 0; row < 8; row++) {
                int64_t dx[2], dy[2], step[2][4], value[4];
                const unsigned phase = (row & (sy - 1)) * sx;
                const unsigned initial = phase + (first & (sx - 1));

                for (unsigned column = 0; column < 2; column++) {
                    const unsigned current = phase + (column & (sx - 1));
                    const unsigned next = phase + ((column + 1) & (sx - 1));

                    dx[column] = positions[next][0] - positions[current][0] +
                                 (sx == 1 || column ? 16 : 0);
                    dy[column] = positions[next][1] - positions[current][1];
                }
                sgx_isp_edge_steps(edges, count, dx, dy, step);
                sgx_isp_edge_values(
                    edges, count, origin_x + (first / sx) * 16 +
                    positions[initial][0], origin_y + (row / sy) * 16 +
                    positions[initial][1], value);
                for (unsigned column = first; column < 32; column++) {
                    const unsigned sample = phase + (column & (sx - 1));
                    const int64_t xpos = origin_x + (column / sx) * 16 +
                                         positions[sample][0];
                    const int64_t ypos = origin_y + (row / sy) * 16 +
                                         positions[sample][1];
                    int64_t expected[4];
                    bool inside = true;

                    sgx_isp_edge_values(edges, count, xpos, ypos, expected);
                    for (unsigned index = 0; index < count; index++) {
                        g_assert_cmpint(value[index], ==, expected[index]);
                        inside &= sgx_isp_inside(&edges[index], xpos, ypos);
                        checked++;
                    }
                    g_assert_cmpint(sgx_isp_edges_inside(edges, count, value),
                                    ==, inside);
                    sgx_isp_edge_advance(value, step[column & (sx - 1)], count);
                }
            }
        }
    }
    g_test_message("%" PRIu64 " exact stepped-edge comparisons", checked);
    g_rand_free(random);
}

static double depth_random(GRand *random)
{
    const uint64_t encoding = ((uint64_t)g_rand_int(random) << 32) |
                              g_rand_int(random);
    double value;

    memcpy(&value, &encoding, sizeof(value));
    return value;
}

static void test_box_coverage(void)
{
    GRand *random = g_rand_new_with_seed(0x365543);
    uint64_t checked = 0;

    for (unsigned test = 0; test < 20000; test++) {
        SgxIspEdge edges[4];
        const unsigned count = 3 + (test & 1);
        const int64_t x0 = g_rand_int_range(random, -65536, 65536);
        const int64_t y0 = g_rand_int_range(random, -65536, 65536);
        const int64_t width = g_rand_int_range(random, 0, 64);
        const int64_t height = g_rand_int_range(random, 0, 64);
        bool all_inside = true, outside_edge = false;

        for (unsigned index = 0; index < count; index++) {
            bool edge_inside = true, edge_outside = true;

            sgx_isp_edge(&edges[index],
                         g_rand_int_range(random, -65536, 65536),
                         g_rand_int_range(random, -65536, 65536),
                         g_rand_int_range(random, -65536, 65536),
                         g_rand_int_range(random, -65536, 65536));
            if (!(test % 7)) {
                sgx_isp_edge(&edges[index], x0, y0,
                             x0 + ((index & 1) ? 0 : width),
                             y0 + ((index & 1) ? height : 0));
            }
            for (unsigned corner = 0; corner < 4; corner++) {
                const bool inside = sgx_isp_inside(
                    &edges[index], x0 + (corner & 1) * width,
                    y0 + (corner >> 1) * height);

                edge_inside &= inside;
                edge_outside &= !inside;
            }
            all_inside &= edge_inside;
            outside_edge |= edge_outside;
        }
        const SgxIspCoverage actual = sgx_isp_box_coverage(
            edges, count, x0, y0, x0 + width, y0 + height);
        const SgxIspCoverage expected = outside_edge ? SGX_ISP_OUTSIDE :
                                        all_inside ? SGX_ISP_INSIDE :
                                        SGX_ISP_PARTIAL;

        g_assert_cmpint(actual, ==, expected);
        for (int64_t row = 0; row <= height; row++) {
            for (int64_t column = 0; column <= width; column++) {
                bool inside = true;

                for (unsigned index = 0; index < count && inside; index++) {
                    inside = sgx_isp_inside(&edges[index], x0 + column,
                                            y0 + row);
                }
                if (actual != SGX_ISP_PARTIAL) {
                    g_assert_cmpint(inside, ==, actual == SGX_ISP_INSIDE);
                }
                checked++;
            }
        }
    }
    g_test_message("%" PRIu64 " conservative-box sample checks", checked);
    g_rand_free(random);
}

static G_GNUC_NO_INLINE float depth_reference(double corner, double dx,
                                              double dy, int64_t x, int64_t y)
{
    return corner + dx * x + dy * y;
}

static G_GNUC_NO_INLINE double depth_cached_x(double corner, double dx,
                                              int64_t x)
{
    return sgx_isp_depth_x(corner, dx, x);
}

static void depth_compare(double corner, double dx, double dy,
                           int64_t x, int64_t y)
{
    const float expected = depth_reference(corner, dx, dy, x, y);
    const double partial = depth_cached_x(corner, dx, x);
    const float actual = sgx_isp_depth_finish(partial, dy, y);
    uint32_t expected_bits, actual_bits;

    if (isnan(expected)) {
        g_assert_true(isnan(actual));
        return;
    }
    memcpy(&expected_bits, &expected, sizeof(expected_bits));
    memcpy(&actual_bits, &actual, sizeof(actual_bits));
    if (actual_bits != expected_bits) {
        g_error("depth %a + %a * %" PRId64 " + %a * %" PRId64
                ": %08x != %08x", corner, dx, x, dy, y,
                actual_bits, expected_bits);
    }
}

static void test_depth_partial(void)
{
    static const double special[] = {
        0, -0.0, 1, -1, DBL_MIN, DBL_TRUE_MIN, DBL_MAX,
        INFINITY, -INFINITY, NAN,
    };
    GRand *random = g_rand_new_with_seed(0x365534);

    for (unsigned test = 0; test < 500000; test++) {
        const int64_t xpos = g_rand_int_range(random, -65536, 65536);
        const int64_t ypos = g_rand_int_range(random, -65536, 65536);
        const double dx = depth_random(random), dy = depth_random(random);
        const double corner = depth_random(random);

        depth_compare(corner, dx, dy, xpos, ypos);
        depth_compare(-dx * xpos, dx, dy, xpos, ypos);
        depth_compare(-dy * ypos, dx, dy, xpos, ypos);
        depth_compare(corner, dx, -dx, xpos, xpos);
    }
    for (unsigned corner = 0; corner < G_N_ELEMENTS(special); corner++) {
        for (unsigned dx = 0; dx < G_N_ELEMENTS(special); dx++) {
            for (unsigned dy = 0; dy < G_N_ELEMENTS(special); dy++) {
                depth_compare(special[corner], special[dx], special[dy], 0, 0);
                depth_compare(special[corner], special[dx], special[dy],
                               -65536, 65536);
            }
        }
    }
    g_test_message("2002000 partial-depth reference comparisons");
    g_rand_free(random);
}

static void test_fill_rule_square(void)
{
    /*
     * A 4x4-pixel square from (0, 0), in 1/16 pixel, split along its diagonal both ways
     * and in both windings. Samples at whole pixels lie on its edges and diagonal: the
     * top-left rule gives the top and left edges' samples, not the right or bottom ones,
     * and each sample to exactly one of the two triangles.
     */
    static const int64_t square[4][2] = { { 0, 0 }, { 64, 0 }, { 64, 64 }, { 0, 64 } };
    static const unsigned splits[4][2][3] = {
        { { 0, 1, 2 }, { 0, 2, 3 } },
        { { 0, 2, 1 }, { 0, 3, 2 } },
        { { 0, 1, 3 }, { 1, 2, 3 } },
        { { 3, 1, 0 }, { 3, 2, 1 } },
    };

    for (unsigned split = 0; split < 4; split++) {
        Triangle t[2];
        unsigned count = 0;

        for (unsigned k = 0; k < 2; k++) {
            int64_t v[3][2];

            for (unsigned n = 0; n < 3; n++) {
                v[n][0] = square[splits[split][k][n]][0];
                v[n][1] = square[splits[split][k][n]][1];
            }
            g_assert_true(triangle(&t[k], v));
        }
        for (int64_t y = -16; y <= 80; y += 16) {
            for (int64_t x = -16; x <= 80; x += 16) {
                const unsigned hits = covers(&t[0], x, y) + covers(&t[1], x, y);
                const bool inside = x >= 0 && x < 64 && y >= 0 && y < 64;

                g_assert_cmpuint(hits, ==, inside ? 1 : 0);
                count += hits;
            }
        }
        g_assert_cmpuint(count, ==, 16);
    }
}

static void test_fill_rule_fan(void)
{
    /*
     * Eight triangles around a centre on a sample, the outer vertices on a 3x3-pixel ring:
     * every sample in the ring's interior, the centre and the spokes' samples included, is
     * covered exactly once.
     */
    static const int64_t ring[8][2] = {
        { 0, 0 }, { 24, 0 }, { 48, 0 }, { 48, 24 }, { 48, 48 }, { 24, 48 }, { 0, 48 }, { 0, 24 },
    };
    Triangle t[8];

    for (unsigned n = 0; n < 8; n++) {
        const int64_t v[3][2] = {
            { 24, 24 }, { ring[n][0], ring[n][1] }, { ring[(n + 1) % 8][0], ring[(n + 1) % 8][1] },
        };

        g_assert_true(triangle(&t[n], v));
    }
    for (int64_t y = 0; y <= 48; y += 4) {
        for (int64_t x = 0; x <= 48; x += 4) {
            unsigned hits = 0;

            for (unsigned n = 0; n < 8; n++) {
                hits += covers(&t[n], x, y);
            }
            g_assert_cmpuint(hits, ==, x < 48 && y < 48 ? 1 : 0);
        }
    }
}

static void test_coverage_thin(void)
{
    /*
     * A sliver one sixteenth of a pixel tall between two sample rows covers none; a
     * triangle whose top edge runs through a sample row takes that row.
     */
    static const int64_t sliver[3][2] = { { 0, 17 }, { 160, 17 }, { 0, 18 } };
    static const int64_t top[3][2] = { { 0, 8 }, { 160, 8 }, { 0, 40 } };
    Triangle t;
    unsigned count = 0;

    g_assert_true(triangle(&t, sliver));
    for (int64_t y = 8; y < 64; y += 16) {
        for (int64_t x = 8; x < 160; x += 16) {
            count += covers(&t, x, y);
        }
    }
    g_assert_cmpuint(count, ==, 0);
    g_assert_true(triangle(&t, top));
    g_assert_true(covers(&t, 8, 8));
    g_assert_true(covers(&t, 120, 8));
    g_assert_false(covers(&t, 8, 7));
    /* Degenerate: no area, no edges. */
    {
        static const int64_t line[3][2] = { { 0, 0 }, { 16, 16 }, { 32, 32 } };

        g_assert_false(triangle(&t, line));
    }
}

#define ISPA(dcmp, sref) ((uint32_t)(dcmp) << 22 | 1u << 8 | (sref))
#define ISPC(scmp, sfail, zfail, zpass, cmask, wmask) \
    ((uint32_t)(scmp) << 25 | (uint32_t)(sfail) << 22 | (uint32_t)(zfail) << 19 | \
     (uint32_t)(zpass) << 16 | (uint32_t)(cmask) << 8 | (wmask))

enum { NEVER, LT, EQ, LE, GT, NE, GE, ALWAYS };
enum { KEEP, ZERO, REPLACE, INCSAT, DECSAT, INVERT, INC, DEC };

/* The tiles (32 px) a triangle list touches as the TE bins them: a bit per tile, 16 x 16. */
static void binned(const int64_t (*v)[2], unsigned triangles, uint32_t rows[16])
{
    const int64_t tile = 32 * 16;

    memset(rows, 0, 16 * sizeof(rows[0]));
    for (unsigned n = 0; n < triangles; n++) {
        const int64_t (*p)[2] = v + 3 * n;
        const int64_t x0 = MIN(MIN(p[0][0], p[1][0]), p[2][0]) / tile;
        const int64_t y0 = MIN(MIN(p[0][1], p[1][1]), p[2][1]) / tile;
        const int64_t x1 = MAX(MAX(p[0][0], p[1][0]), p[2][0]) / tile;
        const int64_t y1 = MAX(MAX(p[0][1], p[1][1]), p[2][1]) / tile;
        Triangle t;

        g_assert_true(triangle(&t, p));
        for (int64_t ty = y0; ty <= MIN(y1, 15); ty++) {
            for (int64_t tx = x0; tx <= MIN(x1, 15); tx++) {
                if (sgx_isp_tile_touched(t.edge, 3, tx * tile, ty * tile, tile, tile)) {
                    rows[ty] |= 1u << tx;
                }
            }
        }
    }
}

/*
 * The TE's binning. The DevKit's rectangle over x 96..352
 * and y 96..256 touched tile columns 3..11 and rows 3..8, its right and bottom edges on tile
 * edges included. A tile in a triangle's bounding
 * box whose closed corners all lie outside one edge is not touched; one corner on the edge is.
 */
static void test_tile_binning(void)
{
    static const int64_t rect[6][2] = {
        { 96 * 16, 96 * 16 }, { 352 * 16, 96 * 16 }, { 96 * 16, 256 * 16 },
        { 96 * 16, 256 * 16 }, { 352 * 16, 96 * 16 }, { 352 * 16, 256 * 16 },
    };
    static const int64_t corner[3][2] = { { 0, 0 }, { 320 * 16, 0 }, { 0, 320 * 16 } };
    uint32_t rows[16];

    binned(rect, 2, rows);
    for (unsigned ty = 0; ty < 16; ty++) {
        g_assert_cmphex(rows[ty], ==, ty >= 3 && ty <= 8 ? 0xff8u : 0);
    }
    /* x + y <= 320 px: tile (tx, ty) has its nearest corner at 32 (tx + ty). */
    binned(corner, 1, rows);
    for (unsigned ty = 0; ty < 16; ty++) {
        for (unsigned tx = 0; tx < 16; tx++) {
            g_assert_cmpuint((rows[ty] >> tx) & 1, ==, tx <= 10 && ty <= 10 && tx + ty <= 10);
        }
    }
}

static void test_depth(void)
{
    uint8_t stencil = 0;

    g_assert_true(sgx_isp_test(ISPA(LT, 0), SGX_ISPC_DEFAULT, 0.25f, 0.5f, &stencil, true));
    g_assert_false(sgx_isp_test(ISPA(LT, 0), SGX_ISPC_DEFAULT, 0.5f, 0.5f, &stencil, true));
    g_assert_true(sgx_isp_test(ISPA(LE, 0), SGX_ISPC_DEFAULT, 0.5f, 0.5f, &stencil, true));
    g_assert_true(sgx_isp_test(ISPA(GE, 0), SGX_ISPC_DEFAULT, 0.5f, 0.5f, &stencil, true));
    g_assert_false(sgx_isp_test(ISPA(GT, 0), SGX_ISPC_DEFAULT, 0.5f, 0.5f, &stencil, true));
    g_assert_true(sgx_isp_test(ISPA(NE, 0), SGX_ISPC_DEFAULT, 0.5f, 0.75f, &stencil, true));
    g_assert_true(sgx_isp_test(ISPA(EQ, 0), SGX_ISPC_DEFAULT, 0.75f, 0.75f, &stencil, true));
    g_assert_false(sgx_isp_test(ISPA(NEVER, 0), SGX_ISPC_DEFAULT, 0, 1, &stencil, true));
    g_assert_true(sgx_isp_test(ISPA(ALWAYS, 0), SGX_ISPC_DEFAULT, 2, 1, &stencil, true));
    /* The default ISPC keeps the stencil whatever happens. */
    g_assert_cmpuint(stencil, ==, 0);
}

static void test_stencil(void)
{
    const uint32_t eq3 = ISPA(LT, 3);
    const uint32_t ops = ISPC(EQ, INCSAT, DECSAT, REPLACE, 0xff, 0xff);
    uint8_t stencil;

    /* Stencil fail: SOP1, and the depth test is not reached. */
    stencil = 4;
    g_assert_false(sgx_isp_test(eq3, ops, 0, 1, &stencil, true));
    g_assert_cmpuint(stencil, ==, 5);
    /* Depth fail: SOP2. */
    stencil = 3;
    g_assert_false(sgx_isp_test(eq3, ops, 1, 0, &stencil, true));
    g_assert_cmpuint(stencil, ==, 2);
    /* Pass: SOP3, or nothing yet when the pass waits on the shader. */
    stencil = 3;
    g_assert_true(sgx_isp_test(ISPA(LT, 3), ISPC(EQ, KEEP, KEEP, ZERO, 0xff, 0xff), 0, 1,
                               &stencil, false));
    g_assert_cmpuint(stencil, ==, 3);
    g_assert_cmpuint(sgx_isp_stencil_pass(ISPA(LT, 3), ISPC(EQ, KEEP, KEEP, ZERO, 0xff, 0xff),
                                          stencil), ==, 0);
    /* The compare mask applies to both sides, the write mask to the result. */
    stencil = 0x13;
    g_assert_true(sgx_isp_test(ISPA(ALWAYS, 0x03), ISPC(EQ, KEEP, KEEP, INVERT, 0x0f, 0xf0),
                               0, 0, &stencil, true));
    g_assert_cmpuint(stencil, ==, 0xe3);
    /* Saturating and wrapping operations. */
    g_assert_cmpuint(sgx_isp_stencil_op(INCSAT, 255, 0), ==, 255);
    g_assert_cmpuint(sgx_isp_stencil_op(INC, 255, 0), ==, 0);
    g_assert_cmpuint(sgx_isp_stencil_op(DECSAT, 0, 0), ==, 0);
    g_assert_cmpuint(sgx_isp_stencil_op(DEC, 0, 0), ==, 255);
    g_assert_cmpuint(sgx_isp_stencil_op(REPLACE, 9, 0x42), ==, 0x42);
    g_assert_cmpuint(sgx_isp_stencil_op(ZERO, 9, 0x42), ==, 0);
    g_assert_cmpuint(sgx_isp_stencil_op(INVERT, 0x0f, 0), ==, 0xf0);
    g_assert_cmpuint(sgx_isp_stencil_op(KEEP, 9, 0x42), ==, 9);
    /* SCMP compares SREF to the stored value: LT passes where SREF is the smaller. */
    stencil = 5;
    g_assert_true(sgx_isp_test(ISPA(ALWAYS, 4), ISPC(LT, KEEP, KEEP, KEEP, 0xff, 0xff), 0, 0,
                               &stencil, true));
    g_assert_false(sgx_isp_test(ISPA(ALWAYS, 6), ISPC(LT, KEEP, KEEP, KEEP, 0xff, 0xff), 0, 0,
                                &stencil, true));
}

static uint32_t halves(float a, float b)
{
    return sgx_float_to_half(a) | (uint32_t)sgx_float_to_half(b) << 16;
}

/* One grey level v in every byte of o0, packed as format at (x, y) under sideband. */
static uint32_t pbe_grey(uint32_t (*o)[4], uint8_t *out, uint32_t format, uint32_t sideband,
                         unsigned x, unsigned y, unsigned v)
{
    const unsigned one[1] = { 0 };
    unsigned bytes;
    uint32_t word = 0;

    o[0][0] = v * 0x01010101u;
    bytes = sgx_pbe_pack(format, sideband, x, y, o, one, 1, out);
    for (unsigned b = 0; b < bytes; b++) {
        word |= (uint32_t)out[b] << (8 * b);
    }
    return word;
}

/*
 * The integer pack modes against the DevKit: swizzles, truncation, and the dither table's
 * pixels (4x4 block n grey n, so v = (y / 4) * 16 + x / 4).
 */
static void test_pbe_pack_int(uint32_t (*o)[4], uint8_t *out)
{
    const unsigned one[1] = { 0 };

    /* U8888 SWIZ 1-3 of 0xAABBGGRR: ARGB, 0xRRGGBBAA, 0xBBGGRRAA. */
    o[0][0] = 0x80402010;
    g_assert_cmpuint(sgx_pbe_pack(0x00100000, 0, 0, 0, o, one, 1, out), ==, 4);
    g_assert_cmphex((uint32_t)ldl_le_p(out), ==, 0x80102040);
    sgx_pbe_pack(0x00200000, 0, 0, 0, o, one, 1, out);
    g_assert_cmphex((uint32_t)ldl_le_p(out), ==, 0x10204080);
    sgx_pbe_pack(0x00300000, 0, 0, 0, o, one, 1, out);
    g_assert_cmphex((uint32_t)ldl_le_p(out), ==, 0x40201080);
    /* U888 BGR: three bytes, R first. U8U8 GR: R, then G. */
    g_assert_cmpuint(sgx_pbe_pack(0x10000000, 0, 0, 0, o, one, 1, out), ==, 3);
    g_assert_cmpuint(out[0], ==, 0x10);
    g_assert_cmpuint(out[2], ==, 0x40);
    g_assert_cmpuint(sgx_pbe_pack(0xb0800000, 0, 0, 0, o, one, 1, out), ==, 2);
    g_assert_cmphex(lduw_le_p(out), ==, 0x2010);
    /* Red: 565 SWIZ 0 in the low bits, SWIZ 1 conventional; 1555, 4444 and 8332. */
    o[0][0] = 0xff0000ff;
    sgx_pbe_pack(SGX_PBE_U5U6U5_BGR, 0, 0, 0, o, one, 1, out);
    g_assert_cmphex(lduw_le_p(out), ==, 0x001f);
    sgx_pbe_pack(0x30100000, 0, 0, 0, o, one, 1, out);
    g_assert_cmphex(lduw_le_p(out), ==, 0xf800);
    sgx_pbe_pack(0x40000000, 0, 0, 0, o, one, 1, out);
    g_assert_cmphex(lduw_le_p(out), ==, 0x801f);
    sgx_pbe_pack(0x50000000, 0, 0, 0, o, one, 1, out);
    g_assert_cmphex(lduw_le_p(out), ==, 0xf00f);
    sgx_pbe_pack(0x60000000, 0, 0, 0, o, one, 1, out);
    g_assert_cmphex(lduw_le_p(out), ==, 0xffe0);
    g_assert_cmpuint(sgx_pbe_bytes(0x60100000), ==, 0);

    /* Truncation, and the DevKit's dithered pixels. */
    g_assert_cmphex(pbe_grey(o, out, SGX_PBE_U5U6U5_BGR, 0, 33, 20, 88), ==, 0x5acb);
    g_assert_cmphex(pbe_grey(o, out, SGX_PBE_U5U6U5_BGR, SGX_PBESB_DITHER, 10, 0, 2), ==,
                    0x0020);
    g_assert_cmphex(pbe_grey(o, out, SGX_PBE_U5U6U5_BGR, SGX_PBESB_DITHER, 33, 20, 88), ==,
                    0x52cb);
    g_assert_cmphex(pbe_grey(o, out, SGX_PBE_U5U6U5_BGR, SGX_PBESB_DITHER, 16, 43, 164), ==,
                    0xa514);
    g_assert_cmphex(pbe_grey(o, out, 0x50000000, SGX_PBESB_DITHER, 13, 0, 3), ==, 0x0001);
    g_assert_cmphex(pbe_grey(o, out, 0x50000000, SGX_PBESB_DITHER, 38, 20, 89), ==, 0x5565);
    g_assert_cmphex(pbe_grey(o, out, 0x50000000, SGX_PBESB_DITHER, 31, 42, 167), ==, 0xa9aa);
    g_assert_cmphex(pbe_grey(o, out, 0x50000000, SGX_PBESB_DITHER, 22, 31, 117), ==, 0x7767);
    g_assert_cmphex(pbe_grey(o, out, 0x40000000, SGX_PBESB_DITHER, 11, 0, 2), ==, 0x0001);
    g_assert_cmphex(pbe_grey(o, out, 0x40000000, SGX_PBESB_DITHER, 22, 20, 85), ==, 0x2d6a);
    g_assert_cmphex(pbe_grey(o, out, 0x40000000, SGX_PBESB_DITHER, 14, 43, 163), ==, 0xd274);
    g_assert_cmphex(pbe_grey(o, out, 0x40000000, SGX_PBESB_DITHER, 60, 61, 255), ==, 0xffff);

    /*
     * Gamma on U8_R and U8U8_GR reads halves: grey 17/255 from a half2 program stores 0x49,
     * and a uchar4 program's (17, 17, ...) read as the half 0x1111 stores 0x02.
     */
    o[0][0] = halves(17 / 255.0f, 17 / 255.0f);
    sgx_pbe_pack(SGX_PBE_U8_R, SGX_PBESB_GAMMA, 0, 0, o, one, 1, out);
    g_assert_cmpuint(out[0], ==, 0x49);
    sgx_pbe_pack(0xb0800000, 0x3000, 0, 0, o, one, 1, out);
    g_assert_cmphex(lduw_le_p(out), ==, 0x4949);
    o[0][0] = 0xff111111;
    sgx_pbe_pack(SGX_PBE_U8_R, SGX_PBESB_GAMMA, 0, 0, o, one, 1, out);
    g_assert_cmpuint(out[0], ==, 0x02);
}

static void test_pbe_pack(void)
{
    uint32_t o[4][4] = { { 0 } };
    const unsigned one[1] = { 0 }, four[4] = { 0, 1, 2, 3 };
    uint8_t out[8];

    /* U8888 ABGR stores o0's bytes; four samples average, truncating (DevKit resolve). */
    o[0][0] = 0x80402010;
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_U8U8U8U8_ABGR, 0, 0, 0, o, one, 1, out), ==, 4);
    g_assert_cmphex((uint32_t)ldl_le_p(out), ==, 0x80402010);
    o[0][0] = 0x00000000;
    o[1][0] = 0x01010101;
    o[2][0] = 0x01010101;
    o[3][0] = 0xff000001;
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_U8U8U8U8_ABGR, 0, 0, 0, o, four, 4, out), ==, 4);
    /* (0+1+1+1)/4 = 0.75 -> 0; (0+1+1+255)/4 = 64.25 -> 64; (0+1+1+0)/4 = 0.5 -> 0. */
    g_assert_cmphex((uint32_t)ldl_le_p(out), ==, 0x40000000);
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_U8_R, 0, 0, 0, o, one, 1, out), ==, 1);

    /* F16 ABGR keeps the halves in order; RGBA stores them alpha first. */
    o[0][0] = halves(0.25f, 0.5f);
    o[0][1] = halves(0.75f, 1.0f);
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_F16F16F16F16_ABGR, 0, 0, 0, o, one, 1, out), ==, 8);
    g_assert_cmphex(lduw_le_p(out), ==, sgx_float_to_half(0.25f));
    g_assert_cmphex(lduw_le_p(out + 6), ==, sgx_float_to_half(1.0f));
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_F16F16F16F16_RGBA, 0, 0, 0, o, one, 1, out), ==, 8);
    g_assert_cmphex(lduw_le_p(out), ==, sgx_float_to_half(1.0f));
    g_assert_cmphex(lduw_le_p(out + 6), ==, sgx_float_to_half(0.25f));

    /* U8888 from halves: rounded bytes, and sRGB under GAMMACORRECT (alpha stays linear). */
    o[0][0] = halves(0.5f, 0.0f);
    o[0][1] = halves(2.0f, 0.5f);
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_U8U8U8U8_ABGR_F16, 0, 0, 0, o, one, 1, out), ==, 4);
    g_assert_cmpuint(out[0], ==, 128);
    g_assert_cmpuint(out[1], ==, 0);
    g_assert_cmpuint(out[2], ==, 255);
    g_assert_cmpuint(out[3], ==, 128);
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_U8U8U8U8_ABGR_F16, SGX_PBESB_GAMMA, 0, 0, o, one, 1, out), ==, 4);
    g_assert_cmpuint(out[0], ==, 188);
    g_assert_cmpuint(out[3], ==, 128);

    /* U2F10F10F10: 1.0 is exponent 15, mantissa 0; alpha rounds to thirds. */
    o[0][0] = halves(1.0f, 0.5f);
    o[0][1] = halves(0.0f, 0.7f);
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_U2F10F10F10_ABGR_F16, 0, 0, 0, o, one, 1, out), ==, 4);
    g_assert_cmphex((uint32_t)ldl_le_p(out), ==, 2u << 30 | 0x1c0 << 10 | 0x1e0);

    /* F32 R averages its samples as floats. */
    for (unsigned n = 0; n < 4; n++) {
        const float f = n;

        memcpy(&o[n][0], &f, 4);
    }
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_F32_R, 0, 0, 0, o, four, 4, out), ==, 4);
    {
        float f;

        memcpy(&f, out, 4);
        g_assert_cmpfloat(f, ==, 1.5f);
    }
    g_assert_cmpuint(sgx_pbe_pack(0x12345678, 0, 0, 0, o, one, 1, out), ==, 0);
    test_pbe_pack_int(o, out);
    g_assert_cmpuint(sgx_pbe_bytes(SGX_PBE_F32F32_GR), ==, 8);
    g_assert_cmpuint(sgx_pbe_bytes(SGX_PBE_U8_R), ==, 1);

    /* Tiled surfaces: 32x32-pixel tiles across the stride, each row-major. */
    g_assert_cmpuint(sgx_pbe_offset(false, 960, 5, 2), ==, 1925);
    g_assert_cmpuint(sgx_pbe_offset(true, 64, 33, 1), ==, 1024 + 32 + 1);
    g_assert_cmpuint(sgx_pbe_offset(true, 64, 3, 33), ==, 2 * 1024 + 32 + 3);
}

/* A 4x1 U8 texture of four grey levels, or 4x4 with a second level, built directly. */
static void texture(SgxTexture *t, uint8_t *texels, unsigned width, unsigned height,
                    unsigned levels, unsigned addr, bool nearest)
{
    memset(t, 0, sizeof(*t));
    t->words[0] = 31u << 21;                /* DADJUST 31: no bias */
    t->layout.width = width;
    t->layout.height = height;
    t->layout.levels = levels;
    t->layout.addr_u = t->layout.addr_v = addr;
    t->layout.mag_nearest = t->layout.min_nearest = nearest;
    t->texels = texels;
    sgx_tex_setup(t);
}

/*
 * The output partitions: the DevKit's end-of-tile writes of o0..o127 land as a 16x8 block, x from bits 0, 2, 3, 5 of the register
 * number and y from bits 1, 4, 6; eight partitions cover the 32x32 tile once.
 */
static void test_partitions(void)
{
    uint8_t seen[1024] = { 0 };

    g_assert_cmpuint(sgx_partition_sample(0, 0), ==, 0);
    g_assert_cmpuint(sgx_partition_sample(0, 1), ==, 1);            /* x0 */
    g_assert_cmpuint(sgx_partition_sample(0, 2), ==, 32);           /* y0 */
    g_assert_cmpuint(sgx_partition_sample(0, 4), ==, 2);            /* x1 */
    g_assert_cmpuint(sgx_partition_sample(0, 8), ==, 4);            /* x2 */
    g_assert_cmpuint(sgx_partition_sample(0, 16), ==, 64);          /* y1 */
    g_assert_cmpuint(sgx_partition_sample(0, 32), ==, 8);           /* x3 */
    g_assert_cmpuint(sgx_partition_sample(0, 64), ==, 128);         /* y2 */
    g_assert_cmpuint(sgx_partition_sample(0, 127), ==, 7 * 32 + 15);
    for (unsigned p = 0; p < 8; p++) {
        for (unsigned n = 0; n < 128; n++) {
            seen[sgx_partition_sample(p, n)]++;
        }
    }
    for (unsigned n = 0; n < 1024; n++) {
        g_assert_cmpuint(seen[n], ==, 1);
    }
}

static void test_texture_addressing(void)
{
    uint8_t texels[4 * 4];
    SgxTexture t;
    float rgba[4];

    for (unsigned x = 0; x < 4; x++) {
        memset(texels + x * 4, x * 80, 4);
    }
    /* Nearest, repeat: u = 1.1 is texel 4.4, which wraps to 0; -0.1 to 3. */
    texture(&t, texels, 4, 1, 1, SGX_TEXTURE_ADDR_REPEAT, true);
    sgx_tex_sample(&t, (const float[3]){ 1.1f, 0.5f, 0 }, -INFINITY, 2, rgba);
    g_assert_cmpfloat(rgba[0], ==, 0);
    sgx_tex_sample(&t, (const float[3]){ -0.1f, 0.5f, 0 }, -INFINITY, 2, rgba);
    g_assert_cmpfloat(rgba[0], ==, 240 / 255.0f);
    /* Mirror: texel 4.4 reflects to 3; -0.1 (texel -0.4) to 0. */
    texture(&t, texels, 4, 1, 1, SGX_TEXTURE_ADDR_MIRROR, true);
    sgx_tex_sample(&t, (const float[3]){ 1.1f, 0.5f, 0 }, -INFINITY, 2, rgba);
    g_assert_cmpfloat(rgba[0], ==, 240 / 255.0f);
    sgx_tex_sample(&t, (const float[3]){ -0.1f, 0.5f, 0 }, -INFINITY, 2, rgba);
    g_assert_cmpfloat(rgba[0], ==, 0);
    /* Clamp: the edge texels. */
    texture(&t, texels, 4, 1, 1, SGX_TEXTURE_ADDR_CLAMP, true);
    sgx_tex_sample(&t, (const float[3]){ 7.0f, 0.5f, 0 }, -INFINITY, 2, rgba);
    g_assert_cmpfloat(rgba[0], ==, 240 / 255.0f);
    sgx_tex_sample(&t, (const float[3]){ -3.0f, 0.5f, 0 }, -INFINITY, 2, rgba);
    g_assert_cmpfloat(rgba[0], ==, 0);
}

/*
 * Textures through the state words libgxm writes, decoded and sampled as the ISP does,
 * against what the DevKit sampled.
 */
typedef struct ClaimTexture {
    SgxTexture t;
    uint8_t *texels;
} ClaimTexture;

static void claim_texture(ClaimTexture *c, const uint32_t words[4], const void *memory)
{
    Error *err = NULL;

    memset(c, 0, sizeof(*c));
    memcpy(c->t.words, words, sizeof(c->t.words));
    if (!sgx_texture_layout(words, &c->t.layout, &err)) {
        g_error("%08x/%08x/%08x/%08x: %s", words[0], words[1], words[2], words[3],
                error_get_pretty(err));
    }
    c->texels = g_malloc0(sgx_texture_decoded_bytes(&c->t.layout));
    sgx_texture_decode(&c->t.layout, memory, NULL, c->texels);
    c->t.texels = c->texels;
    sgx_tex_setup(&c->t);
}

static unsigned claim_code(unsigned index, unsigned count)
{
    return (2 * index + 1) * 128 / count;
}

/* The texel a sample names, as the test decodes red (x) or green (y); -1 for low alpha. */
static int claim_sample(const SgxTexture *t, float u, float v, bool v_axis, unsigned count)
{
    float rgba[4];

    sgx_tex_sample(t, (const float[3]){ u, v, 0 }, -INFINITY, 2, rgba);
    if (lrintf(rgba[3] * 255) < 0xf0) {
        return -1;
    }
    return lrintf(rgba[v_axis ? 1 : 0] * 255) * (int)count / 256;
}

/* An addressing survey's sequence, k from -count to 2 count - 1 on one axis. */
static void claim_survey(const SgxTexture *t, unsigned width, unsigned height, bool v_axis,
                         const char *expect)
{
    const int count = v_axis ? height : width;
    GString *seen = g_string_new(NULL);

    for (int k = -count; k < 2 * count; k++) {
        const float at = (k + 0.5f) / count;
        const int index = claim_sample(t, v_axis ? 0.5f / width : at,
                                       v_axis ? at : 0.5f / height, v_axis, count);

        g_string_append_printf(seen, index < 0 ? "%s?" : "%s%d",
                               k == 0 || k == count ? " | " : k > -count ? " " : "", index);
    }
    g_assert_cmpstr(seen->str, ==, expect);
    g_string_free(seen, true);
}

/* A width x height U8888 of self-naming texels at the offsets texel(x, y) gives. */
static uint32_t *claim_named(unsigned width, unsigned height, size_t words,
                             size_t (*texel)(unsigned x, unsigned y))
{
    uint32_t *data = g_new0(uint32_t, words);

    for (unsigned y = 0; y < height; y++) {
        for (unsigned x = 0; x < width; x++) {
            data[texel(x, y)] = 0xff000000u | claim_code(y, height) << 8 | claim_code(x, width);
        }
    }
    return data;
}

static size_t claim_twiddle_8x8(unsigned x, unsigned y)
{
    size_t at = 0;

    for (unsigned b = 0; b < 3; b++) {
        at |= ((y >> b) & 1) << (2 * b) | ((x >> b) & 1) << (2 * b + 1);
    }
    return at;
}

static size_t claim_stride_40(unsigned x, unsigned y)
{
    return y * 10 + x;
}

static void test_texture_devkit_samples(void)
{
    ClaimTexture c;

    /* SWIZZLED_ARBITRARY 6x5, MIRROR (arbitrary_mirror). */
    {
        uint32_t *data = claim_named(6, 5, 64, claim_twiddle_8x8);

        claim_texture(&c, (const uint32_t[4]){ 0x03fe0048, 0xac005004, 0, 0x80000000 }, data);
        claim_survey(&c.t, 6, 5, false, "5 4 3 2 1 0 | 0 1 2 3 4 5 | 5 4 3 2 1 0");
        claim_survey(&c.t, 6, 5, true, "4 3 2 1 0 | 0 1 2 3 4 | 4 3 2 1 0");
        g_assert_null(sgx_texture_needs_tag(&c.t.layout));
        g_free(c.texels);
        g_free(data);
    }
    /* LINEAR_STRIDED 6x5 at 40 bytes: REPEAT, MIRROR, MIRROR_CLAMP (strided_*). */
    {
        static const struct {
            uint32_t word0;
            const char *u, *v;
        } modes[] = {
            { 0x00020200, "2 3 4 5 5 5 | 0 1 2 3 4 5 | 5 5 0 1 2 3", "3 4 4 4 4 | 0 1 2 3 4 | 4 4 4 0 1" },
            { 0x00020248, "5 4 3 2 1 0 | 0 1 2 3 4 5 | 5 5 5 5 5 4", "4 3 2 1 0 | 0 1 2 3 4 | 4 4 4 4 4" },
            { 0x000202d8, "5 4 3 2 1 0 | 0 1 2 3 4 5 | 5 5 5 5 5 5", "4 3 2 1 0 | 0 1 2 3 4 | 4 4 4 4 4" },
        };
        uint32_t *data = claim_named(6, 5, 50, claim_stride_40);

        for (size_t n = 0; n < ARRAY_SIZE(modes); n++) {
            claim_texture(&c, (const uint32_t[4]){ modes[n].word0, 0xcc005004, 0, 0x80000000 },
                          data);
            g_assert_true(c.t.layout.strided);
            g_assert_cmpuint(c.t.layout.stride, ==, 10);
            claim_survey(&c.t, 6, 5, false, modes[n].u);
            claim_survey(&c.t, 6, 5, true, modes[n].v);
            g_assert_cmpint(!sgx_texture_needs_tag(&c.t.layout), ==, n == 2);
            g_free(c.texels);
        }
        g_free(data);
    }
    /* F16F16F16F16 4x4 LINEAR_STRIDED at 40 and 36 bytes (strided_64bit_odd_word_stride). */
    for (unsigned stride = 40; stride >= 36; stride -= 4) {
        static const char *const expect[2] = {
            " 00 10 20 30 01 11 21 31 02 12 22 32 03 13 23 33",
            " 00 10 20 30 ? ? ? ? ? 02 12 22 32 ? ? ?",
        };
        uint16_t data[80] = { 0 };
        GString *seen = g_string_new(NULL);
        const unsigned internal = stride / 4 - 1;

        for (unsigned y = 0; y < 4; y++) {
            for (unsigned x = 0; x < 4; x++) {
                uint16_t *texel = data + y * stride / 2 + 4 * x;

                texel[0] = sgx_float_to_half(claim_code(x, 4) / 255.0f);
                texel[1] = sgx_float_to_half(claim_code(y, 4) / 255.0f);
                texel[2] = texel[3] = 0x3c00;
            }
        }
        claim_texture(&c, (const uint32_t[4]){ (internal >> 3) << 17 | (internal & 7) << 9 | 0x90,
                                               0xdb003003, 0, 0x80000000 }, data);
        for (unsigned y = 0; y < 4; y++) {
            for (unsigned x = 0; x < 4; x++) {
                float rgba[4];

                sgx_tex_sample(&c.t, (const float[3]){ (x + 0.5f) / 4, (y + 0.5f) / 4, 0 },
                               -INFINITY, 2, rgba);
                if (lrintf(rgba[3] * 255) < 0xf0) {
                    g_string_append(seen, " ?");
                } else {
                    g_string_append_printf(seen, " %ld%ld", lrintf(rgba[0] * 255) * 4 / 256,
                                           lrintf(rgba[1] * 255) * 4 / 256);
                }
            }
        }
        g_assert_cmpstr(seen->str, ==, expect[stride == 36]);
        g_string_free(seen, true);
        g_free(c.texels);
    }
    /* SWIZZLED sides of 8192 to 32768 (swizzled_beyond_4096): texel wanted mod 4096. */
    for (unsigned log2 = 12; log2 <= 15; log2++) {
        const unsigned count = 1u << log2;
        uint32_t *data = g_new0(uint32_t, count);

        for (unsigned i = 0; i < count; i++) {
            data[i] = 0xff000000u | ((i >> 10) & 31) * 8 << 16 | ((i >> 5) & 31) * 8 << 8 |
                      (i & 31) * 8 | 0x040404u;
        }
        for (int v_axis = 0; v_axis < 2; v_axis++) {
            const uint32_t word1 = 0x0c000000 | (v_axis ? log2 : log2 << 16);

            claim_texture(&c, (const uint32_t[4]){ 0x03fe0090, word1, 0, 0x80000000 }, data);
            g_assert_cmpint(!sgx_texture_needs_tag(&c.t.layout), ==, log2 == 12);
            for (unsigned p = 8; p < 256; p += 32) {
                const float at = (p + 0.5f) / 256;
                const unsigned want = (2 * p + 1) * count / 512;
                float rgba[4];
                unsigned index;

                sgx_tex_sample(&c.t, (const float[3]){ v_axis ? 0.5f : at, v_axis ? at : 0.5f, 0 },
                               -INFINITY, 2, rgba);
                index = lrintf(rgba[0] * 255) / 8 | lrintf(rgba[1] * 255) / 8 << 5 |
                        lrintf(rgba[2] * 255) / 8 << 10;
                g_assert_cmpuint(index, ==, want % 4096);
            }
            g_free(c.texels);
        }
        g_free(data);
    }
    /* A 16x8 UBC1 under TEXTYPE LINEAR (bc1_linear): blocks 1 1 1 1 5 5 5 5. */
    {
        uint16_t data[32] = { 0 };
        static const int expect[8] = { 1, 1, 1, 1, 5, 5, 5, 5 };

        for (unsigned b = 0; b < 8; b++) {
            data[4 * b] = (4 * b + 2) << 11 | 63 << 5;
        }
        claim_texture(&c, (const uint32_t[4]){ 0x83fe0090, 0x6500f007, 0, 0x80000000 }, data);
        for (unsigned b = 0; b < 8; b++) {
            float rgba[4];

            sgx_tex_sample(&c.t, (const float[3]){ ((b % 4) * 4 + 1.5f) / 16,
                                                   ((b / 4) * 4 + 1.5f) / 8, 0 },
                           -INFINITY, 2, rgba);
            g_assert_cmpint(lrintf(rgba[0] * 255) / 32, ==, expect[b]);
        }
        g_free(c.texels);
    }
    /* ETC1 (etc1_without_vsh_initialize): ff 00 88 00, 0 0 0 0 decodes to 2f bb 2f. */
    {
        static const uint8_t block[8] = { 0xff, 0x00, 0x88, 0x00 };
        uint8_t data[32];
        float rgba[4];

        for (unsigned b = 0; b < 4; b++) {
            memcpy(data + 8 * b, block, 8);
        }
        claim_texture(&c, (const uint32_t[4]){ 0x83fe0090, 0x04030003, 0, 0x80000000 }, data);
        sgx_tex_sample(&c.t, (const float[3]){ 0.5f, 0.5f, 0 }, -INFINITY, 2, rgba);
        g_assert_cmpint(lrintf(rgba[0] * 255), ==, 0x2f);
        g_assert_cmpint(lrintf(rgba[1] * 255), ==, 0xbb);
        g_assert_cmpint(lrintf(rgba[2] * 255), ==, 0x2f);
        g_assert_cmpint(lrintf(rgba[3] * 255), ==, 0xff);
        g_free(c.texels);
    }
    /*
     * A 2x1 of 0 and 1 magnified under MAGFILTER LINEAR (f32_linear_filter): F16 RRRR
     * filters, 16 48 80 ... 239 in red; F32 does not, 0 0 0 0 255 255 255 255.
     */
    {
        static const int f16[8] = { 16, 48, 80, 112, 143, 175, 207, 239 };
        const uint16_t halves[2] = { 0, 0x3c00 };
        const float floats[2] = { 0, 1 };
        ClaimTexture f;
        uint32_t result[4];

        claim_texture(&c, (const uint32_t[4]){ 0x03fe1490, 0x6b001000, 0, 0xb0000000 }, halves);
        claim_texture(&f, (const uint32_t[4]){ 0x03fe1490, 0x72001000, 0, 0x80000000 }, floats);
        for (unsigned n = 0; n < 8; n++) {
            const float u = (72 + 16 * n + 0.5f) / 256;
            float rgba[4];

            sgx_tex_sample(&c.t, (const float[3]){ u, 0.5f, 0 }, -INFINITY, 2, rgba);
            g_assert_cmpint(abs((int)lrintf(rgba[0] * 255) - f16[n]), <=, 1);
            g_assert_cmpfloat(rgba[0], ==, rgba[3]);    /* RRRR */
            sgx_tex_sample(&f.t, (const float[3]){ u, 0.5f, 0 }, -INFINITY, 2, rgba);
            g_assert_cmpfloat(rgba[0], ==, n < 4 ? 0 : 1);
            /* FCONV NONE of F32 is the F32 word. */
            g_assert_cmpuint(sgx_tex_result(&f.t, rgba, 0, result), ==, 1);
            g_assert_cmphex(result[0], ==, n < 4 ? 0 : 0x3f800000);
        }
        g_free(c.texels);
        g_free(f.texels);
    }
}

static void test_texture_filtering(void)
{
    uint8_t texels[4 * 4 * 4 + 2 * 2 * 4];
    SgxTexture t;
    float rgba[4];

    for (unsigned x = 0; x < 4; x++) {
        memset(texels + x * 4, x * 80, 4);
    }
    /* Bilinear halfway between texel centres 0 and 1 (u = 1/4) averages them. */
    texture(&t, texels, 4, 1, 1, SGX_TEXTURE_ADDR_CLAMP, false);
    sgx_tex_sample(&t, (const float[3]){ 0.25f, 0.5f, 0 }, -INFINITY, 2, rgba);
    g_assert_cmpfloat(fabsf(rgba[0] - 40 / 255.0f), <, 1e-6);
    /* At a texel centre it is that texel. */
    sgx_tex_sample(&t, (const float[3]){ 0.375f, 0.5f, 0 }, -INFINITY, 2, rgba);
    g_assert_cmpfloat(fabsf(rgba[0] - 80 / 255.0f), <, 1e-6);
    /* Repeat blends the last texel with the first across the edge. */
    texture(&t, texels, 4, 1, 1, SGX_TEXTURE_ADDR_REPEAT, false);
    sgx_tex_sample(&t, (const float[3]){ 1.0f, 0.5f, 0 }, -INFINITY, 2, rgba);
    g_assert_cmpfloat(fabsf(rgba[0] - 120 / 255.0f), <, 1e-6);

    /*
     * Two levels, 4x4 of 0 and 2x2 of 200: a derivative of half the texture a pixel is a
     * level of detail of 1 and reads the second level; linear mip filtering blends.
     */
    memset(texels, 0, 4 * 4 * 4);
    memset(texels + 4 * 4 * 4, 200, 2 * 2 * 4);
    texture(&t, texels, 4, 4, 2, SGX_TEXTURE_ADDR_CLAMP, true);
    g_assert_cmpfloat(sgx_tex_lod(&t, 0.5f, 0, 0, 0.5f), ==, 1.0f);
    g_assert_cmpfloat(sgx_tex_lod(&t, 0.25f, 0, 0, 0.25f), ==, 0.0f);
    sgx_tex_sample(&t, (const float[3]){ 0.5f, 0.5f, 0 }, 1.0f, 2, rgba);
    g_assert_cmpfloat(rgba[0], ==, 200 / 255.0f);
    sgx_tex_sample(&t, (const float[3]){ 0.5f, 0.5f, 0 }, 0.0f, 2, rgba);
    g_assert_cmpfloat(rgba[0], ==, 0);
    t.layout.mip_linear = true;
    sgx_tex_sample(&t, (const float[3]){ 0.5f, 0.5f, 0 }, 0.5f, 2, rgba);
    g_assert_cmpfloat(fabsf(rgba[0] - 100 / 255.0f), <, 1e-6);
    /* DADJUST biases the level: 23 is one level down. */
    t.words[0] = 23u << 21;
    sgx_tex_setup(&t);
    g_assert_cmpfloat(sgx_tex_lod(&t, 0.5f, 0, 0, 0.5f), ==, 0.0f);

    /* Result conversion: F16 packs two lanes a word, F32 one. */
    {
        uint32_t words[4];
        const float colour[4] = { 1.0f, 0.5f, 0.25f, 0 };

        g_assert_cmpuint(sgx_tex_result(NULL, colour, 2, words), ==, 2);
        g_assert_cmphex(words[0], ==, halves(1.0f, 0.5f));
        g_assert_cmpuint(sgx_tex_result(NULL, colour, 3, words), ==, 4);
        g_assert_cmphex(words[2], ==, 0x3e800000);
        /* FCONV NONE of a byte texture: one word, red in the low byte. */
        g_assert_cmpuint(sgx_tex_result(&t, colour, 0, words), ==, 1);
        g_assert_cmphex(words[0], ==, 0x004080ff);
    }
    /* Cube faces: the major axis picks the face. */
    {
        float s, tt;

        g_assert_cmpuint(sgx_tex_cube_face((const float[3]){ 1, 0, 0 }, &s, &tt), ==, 0);
        g_assert_cmpfloat(s, ==, 0.5f);
        g_assert_cmpuint(sgx_tex_cube_face((const float[3]){ 0, -2, 0.5f }, &s, &tt), ==, 3);
        g_assert_cmpuint(sgx_tex_cube_face((const float[3]){ 0.1f, 0, -1 }, &s, &tt), ==, 5);
    }
}

/*
 * The raw formats (sgx_texture_layout_sampled) against DevKit samples: 8x8 SWIZZLED textures of
 * index bytes (byte i of memory is i), point-sampled at texel (1, 0), memory index 2.
 */
static void raw_sample(const uint32_t words[4], unsigned fconv, uint32_t result[4])
{
    SgxTexture t = { 0 };
    uint8_t memory[512], *texels;
    Error *err = NULL;
    float rgba[4];

    for (unsigned n = 0; n < sizeof(memory); n++) {
        memory[n] = n;
    }
    memcpy(t.words, words, sizeof(t.words));
    if (!sgx_texture_layout_sampled(words, &t.layout, &err)) {
        g_error("%08x/%08x/%08x/%08x: %s", words[0], words[1], words[2], words[3],
                error_get_pretty(err));
    }
    g_assert_cmpuint(t.layout.format, ==, SGX_TEXTURE_RAW);
    texels = g_malloc0(sgx_texture_decoded_bytes(&t.layout));
    sgx_texture_decode(&t.layout, memory, NULL, texels);
    t.texels = texels;
    sgx_tex_setup(&t);
    memset(result, 0, 4 * sizeof(result[0]));
    sgx_tex_sample(&t, (const float[3]){ 1.5f / 8, 0.5f / 8, 0 }, -INFINITY, fconv, rgba);
    sgx_tex_result(&t, rgba, fconv, result);
    g_free(texels);
}

static void test_texture_raw_formats(void)
{
    uint32_t r[4];

    /* U8: raw 00000002, half4 2/255 (0x2004) and green 0, float4 2/255. */
    raw_sample((const uint32_t[4]){ 0x03fe0090, 0x00030003, 0, 0x81c04e00 }, 0, r);
    g_assert_cmphex(r[0], ==, 0x00000002);
    raw_sample((const uint32_t[4]){ 0x03fe0090, 0x00030003, 0, 0x81c04e00 }, 2, r);
    g_assert_cmphex(r[0], ==, 0x00002004);
    raw_sample((const uint32_t[4]){ 0x03fe0090, 0x00030003, 0, 0x81c04e00 }, 3, r);
    g_assert_cmpfloat(*(float *)&r[0], ==, 2 / 255.0f);
    /* U4U4U4U4, texel 0x0504: raw bytes widened, 0x00550044. */
    raw_sample((const uint32_t[4]){ 0x03fe0090, 0x02030003, 0, 0x81c04e00 }, 0, r);
    g_assert_cmphex(r[0], ==, 0x00550044);
}

/*
 * The byte formats' table lanes (tex_raw_fast) against the generic conversion, for every
 * byte format, swizzle, NORM and gamma mode, the F16 and F32 queries, and 64 texels of
 * varied bits each, point and bilinear.
 */
static void test_texture_raw_fast(void)
{
    static const unsigned codes[] = {
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x0c, 0x0d, 0x14, 0x98, 0x99,
    };
    uint8_t memory[512];
    unsigned checked = 0;

    for (unsigned n = 0; n < sizeof(memory); n++) {
        memory[n] = (n * 0x9d + (n >> 3) * 0x3b) ^ (n >> 1);
    }
    for (unsigned c = 0; c < ARRAY_SIZE(codes); c++) {
        for (unsigned variant = 0; variant < 8 * 2 * 4; variant++) {
            const unsigned swizzle = variant & 7, norm = variant >> 3 & 1, gamma = variant >> 4;
            const uint32_t words[4] = {
                (codes[c] >= 0x98 ? 0x80000000u : 0) | gamma << 27 | 0x03fe0090,
                (codes[c] & 0x1f) << 24 | 0x00030003, 0,
                norm << 31 | swizzle << 28 | 0x01c04e00,
            };
            SgxTexture t = { 0 };
            Error *err = NULL;

            memcpy(t.words, words, sizeof(t.words));
            if (!sgx_texture_layout_sampled(words, &t.layout, &err)) {
                error_free(err);
                continue;
            }
            t.texels = g_malloc0(sgx_texture_decoded_bytes(&t.layout));
            sgx_texture_decode(&t.layout, memory, NULL, t.texels);
            sgx_tex_setup(&t);
            g_assert_true(t.raw_fast);
            for (unsigned fconv = 2; fconv <= 3; fconv++) {
                for (unsigned i = 0; i < 64 * 2; i++) {
                    const float coord[3] = {
                        ((i & 7) + (i >= 64 ? 0.3f : 0.5f)) / 8,
                        ((i >> 3 & 7) + (i >= 64 ? 0.7f : 0.5f)) / 8, 0,
                    };
                    float fast[4], slow[4];

                    t.raw_fast = true;
                    sgx_tex_sample(&t, coord, i >= 64 ? -INFINITY : 0, fconv, fast);
                    t.raw_fast = false;
                    sgx_tex_sample(&t, coord, i >= 64 ? -INFINITY : 0, fconv, slow);
                    if (memcmp(fast, slow, sizeof(fast))) {
                        g_error("code %02x swizzle %u norm %u gamma %u fconv %u texel %u: "
                                "%g %g %g %g against %g %g %g %g", codes[c], swizzle, norm,
                                gamma, fconv, i, fast[0], fast[1], fast[2], fast[3],
                                slow[0], slow[1], slow[2], slow[3]);
                    }
                    checked++;
                }
            }
            g_free(t.texels);
        }
    }
    g_assert_cmpuint(checked, >, 0);
}

static double iterator_reference_round(double value, int bits, bool nearest)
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

static void significand_compare(uint64_t encoding, int bits, bool nearest)
{
    double value, expected, actual;
    uint64_t expected_bits, actual_bits;

    memcpy(&value, &encoding, sizeof(value));
    expected = iterator_reference_round(value, bits, nearest);
    actual = sgx_isp_significand(value, bits, nearest);
    if (isnan(expected) && isfinite(value)) {
        g_assert_true(isnan(actual));
        return;
    }
    memcpy(&expected_bits, &expected, sizeof(expected_bits));
    memcpy(&actual_bits, &actual, sizeof(actual_bits));
    if (actual_bits != expected_bits) {
        g_error("significand %016" PRIx64 " bits %d nearest %d mode %d: "
                "%016" PRIx64 " != %016" PRIx64,
                encoding, bits, nearest, fegetround(), actual_bits,
                expected_bits);
    }
}

static void test_significand_random(void)
{
    static const int precisions[] = { 0, 1, 2, 16, 24, 25, 52, 53, 54 };
    GRand *random = g_rand_new_with_seed(0x365516);
    unsigned checked = 0;

    for (unsigned test = 0; test < 200000; test++) {
        const uint64_t encoding = ((uint64_t)g_rand_int(random) << 32) |
                                  g_rand_int(random);

        for (unsigned precision = 0;
             precision < G_N_ELEMENTS(precisions); precision++) {
            for (unsigned nearest = 0; nearest < 2; nearest++) {
                significand_compare(encoding, precisions[precision], nearest);
                checked++;
            }
        }
    }
    g_test_message("%u significand reference comparisons", checked);
    g_rand_free(random);
}

static void test_significand_boundaries(void)
{
    static const int precisions[] = { 1, 2, 16, 24, 25, 52, 53 };
    static const uint64_t special[] = {
        0, UINT64_C(0x8000000000000000), 1, UINT64_C(0x000fffffffffffff),
        UINT64_C(0x7fefffffffffffff), UINT64_C(0x7ff0000000000000),
        UINT64_C(0x7ff8000000000123), UINT64_C(0x7ff0000000000123),
    };
    unsigned checked = 0;

    for (unsigned precision = 0;
         precision < G_N_ELEMENTS(precisions); precision++) {
        const int bits = precisions[precision];
        const uint64_t step = UINT64_C(1) << (53 - bits);
        const uint64_t half = step >> 1;
        const uint64_t mantissas[] = {
            0, step - 1, step, step + half - 1, step + half, step + half + 1,
            UINT64_C(0x000fffffffffffff), UINT64_C(0x000fffffffffffff) - half,
        };

        for (unsigned exponent = 1; exponent < 2047; exponent++) {
            for (unsigned mantissa = 0;
                 mantissa < G_N_ELEMENTS(mantissas); mantissa++) {
                for (unsigned sign = 0; sign < 2; sign++) {
                    const uint64_t encoding = ((uint64_t)sign << 63) |
                                              ((uint64_t)exponent << 52) |
                                              (mantissas[mantissa] &
                                               UINT64_C(0x000fffffffffffff));

                    for (unsigned nearest = 0; nearest < 2; nearest++) {
                        significand_compare(encoding, bits, nearest);
                        checked++;
                    }
                }
            }
        }
        for (unsigned value = 0; value < G_N_ELEMENTS(special); value++) {
            for (unsigned sign = 0; sign < 2; sign++) {
                for (unsigned nearest = 0; nearest < 2; nearest++) {
                    significand_compare(special[value] | ((uint64_t)sign << 63),
                                         bits, nearest);
                    checked++;
                }
            }
        }
    }
    g_test_message("%u significand boundary comparisons", checked);
}

static void test_significand_rounding_modes(void)
{
    static const int modes[] = {
        FE_TONEAREST, FE_DOWNWARD, FE_UPWARD, FE_TOWARDZERO,
    };
    static const int precisions[] = { 1, 16, 24, 25, 52, 53 };
    const int original_mode = fegetround();
    GRand *random = g_rand_new_with_seed(0x365525);
    unsigned checked = 0;

    for (unsigned mode = 0; mode < G_N_ELEMENTS(modes); mode++) {
        g_assert_cmpint(fesetround(modes[mode]), ==, 0);
        for (unsigned test = 0; test < 20000; test++) {
            const uint64_t encoding = ((uint64_t)g_rand_int(random) << 32) |
                                      g_rand_int(random);

            for (unsigned precision = 0;
                 precision < G_N_ELEMENTS(precisions); precision++) {
                for (unsigned nearest = 0; nearest < 2; nearest++) {
                    significand_compare(encoding, precisions[precision],
                                         nearest);
                    checked++;
                }
            }
        }
    }
    g_assert_cmpint(fesetround(original_mode), ==, 0);
    g_test_message("%u significand rounding-mode comparisons", checked);
    g_rand_free(random);
}

static double iterator_reference(const int64_t xy[3][2], const double attribute[3],
                                  double tx, double ty, double pixel_x, double pixel_y)
{
    double xpos[3], ypos[3], determinant, reciprocal, dx, dy, corner;

    for (unsigned vertex = 0; vertex < 3; vertex++) {
        xpos[vertex] = xy[vertex][0] / 16.0 - tx;
        ypos[vertex] = xy[vertex][1] / 16.0 - ty;
    }
    determinant = (xpos[1] - xpos[0]) * (ypos[2] - ypos[0]) -
                  (xpos[2] - xpos[0]) * (ypos[1] - ypos[0]);
    if (!determinant) {
        return NAN;
    }
    reciprocal = iterator_reference_round(1.0 / determinant, 24, false);
    dx = iterator_reference_round(((attribute[1] - attribute[0]) * (ypos[2] - ypos[0]) -
                                   (attribute[2] - attribute[0]) * (ypos[1] - ypos[0])) *
                                  reciprocal, 16, true);
    dy = iterator_reference_round(((xpos[1] - xpos[0]) * (attribute[2] - attribute[0]) -
                                   (xpos[2] - xpos[0]) * (attribute[1] - attribute[0])) *
                                  reciprocal, 16, true);
    corner = iterator_reference_round((attribute[0] * (xpos[1] * ypos[2] - xpos[2] * ypos[1]) +
                                       attribute[1] * (xpos[2] * ypos[0] - xpos[0] * ypos[2]) +
                                       attribute[2] * (xpos[0] * ypos[1] - xpos[1] * ypos[0])) *
                                      reciprocal, 25, true);
    return iterator_reference_round(corner + dx * (pixel_x - tx) + dy * (pixel_y - ty), 16, false);
}

static void iterator_quad_compare(const int64_t xy[3][2], const double attribute[3],
                                   double tx, double ty, const double xpos[4],
                                   const double ypos[4])
{
    SgxIspPlane plane;
    double quad[4];

    sgx_isp_plane_setup(&plane, xy, attribute, tx, ty);
    sgx_isp_plane_quad(&plane, xpos, ypos, quad);
    for (unsigned pixel = 0; pixel < 4; pixel++) {
        const double reference = iterator_reference(xy, attribute, tx, ty, xpos[pixel],
                                                    ypos[pixel]);
        uint64_t expected, actual;

        if (isnan(reference)) {
            g_assert_true(isnan(quad[pixel]));
            continue;
        }
        memcpy(&expected, &reference, sizeof(expected));
        memcpy(&actual, &quad[pixel], sizeof(actual));
        if (expected != actual) {
            g_error("iterator pixel %u at %a,%a tile %a,%a: %a != %a (%016" PRIx64
                    " != %016" PRIx64 ")", pixel, xpos[pixel], ypos[pixel], tx, ty,
                    quad[pixel], reference, actual, expected);
        }
    }
}

static void test_iterator_quad(void)
{
    GRand *random = g_rand_new_with_seed(0x365543);

    for (unsigned test = 0; test < 50000; test++) {
        int64_t xy[3][2];
        double attribute[3], xpos[4], ypos[4];
        const unsigned samples = 1 + (test & 1);
        const double tx = g_rand_int_range(random, 0, 64) * (32 / samples);
        const double ty = g_rand_int_range(random, 0, 64) * (32 / samples);

        for (unsigned vertex = 0; vertex < 3; vertex++) {
            xy[vertex][0] = g_rand_int_range(random, -16384, 32768);
            xy[vertex][1] = g_rand_int_range(random, -16384, 32768);
            attribute[vertex] = (float)ldexp(g_rand_double_range(random, -1, 1),
                                             g_rand_int_range(random, -140, 120));
        }
        if (!(test % 7)) {
            attribute[0] = 0;
            attribute[1] = attribute[2] = 1;
        }
        for (unsigned pixel = 0; pixel < 4; pixel++) {
            xpos[pixel] = tx + (test % 16) + (pixel & 1) + (test % 16) / 16.0;
            ypos[pixel] = ty + ((test / 16) % 16) + (pixel >> 1) + (test % 16) / 16.0;
        }
        iterator_quad_compare(xy, attribute, tx, ty, xpos, ypos);
    }
    g_rand_free(random);
}

static void test_iterator_special(void)
{
    static const double special[] = { 0, -0.0, 1, -1, INFINITY, -INFINITY, NAN,
                                      0x1p-149, -0x1p-149, 0x1.fffffep127 };
    static const int64_t triangles[][3][2] = {
        { { 0, 0 }, { 15360, 0 }, { 0, 8704 } },
        { { 0, 0 }, { 0, 8704 }, { 15360, 0 } },
        { { 0, 0 }, { 16, 0 }, { 16, 0 } },
        { { -1, -1 }, { 1, 0 }, { 0, 1 } },
    };
    const double xpos[4] = { 0, 1, 0, 1 }, ypos[4] = { 0, 0, 1, 1 };

    for (unsigned triangle = 0; triangle < G_N_ELEMENTS(triangles); triangle++) {
        for (unsigned first = 0; first < G_N_ELEMENTS(special); first++) {
            for (unsigned second = 0; second < G_N_ELEMENTS(special); second++) {
                const double attribute[3] = { special[first], special[second], -special[first] };

                iterator_quad_compare(triangles[triangle], attribute, 0, 0, xpos, ypos);
                iterator_quad_compare(triangles[triangle], attribute, 480, 256, xpos, ypos);
            }
        }
    }
}

static void test_pbe_clip_row(void)
{
    static const uint32_t rectangles[][2] = {
        { 0, 0x0003f03f },
        { 0x5502b06e, 0x001bf351 },
        { 0x00008010, 0x0001701f },
        { 0x0001701f, 0x00008010 },
        { 0x00ffffff, 0x00ffffff },
    };

    for (unsigned rectangle = 0; rectangle < ARRAY_SIZE(rectangles);
         rectangle++) {
        uint32_t minimum = rectangles[rectangle][0];
        uint32_t maximum = rectangles[rectangle][1];
        unsigned left = minimum & 0xfff, top = (minimum >> 12) & 0xfff;
        unsigned right = maximum & 0xfff, bottom = (maximum >> 12) & 0xfff;
        const unsigned rows[] = { 0, top ? top - 1 : 0, top, top + 1,
                                  bottom, bottom + 1 };

        for (unsigned row_index = 0; row_index < ARRAY_SIZE(rows);
             row_index++) {
            unsigned row = rows[row_index];

            for (unsigned start = 0; start <= 4096; start += 8) {
                for (unsigned width = 0; width <= 32; width++) {
                    unsigned expected_first = 0, expected_count = 0;
                    unsigned first, count;

                    for (unsigned column = start; column < start + width;
                         column++) {
                        if (column >= left && column <= right &&
                            row >= top && row <= bottom) {
                            if (!expected_count) {
                                expected_first = column;
                            }
                            expected_count++;
                        }
                    }
                    bool emitted = sgx_pbe_clip_row(minimum, maximum, start,
                                                    row, width, &first, &count);

                    g_assert_cmpint(emitted, ==, expected_count != 0);
                    g_assert_cmpuint(first, ==, expected_first);
                    g_assert_cmpuint(count, ==, expected_count);
                }
            }
        }
    }
}

static void test_pbe_readback(void)
{
    uint8_t expected[64 * 8], actual[64 * 8];
    const unsigned rows[] = { 0, 7, 8, 15, 23, 24 };

    memset(expected, 0x5a, sizeof(expected));
    for (unsigned bpp = 1; bpp <= 8; bpp *= 2) {
        for (unsigned row_index = 0; row_index < ARRAY_SIZE(rows);
             row_index++) {
            unsigned row = rows[row_index];

            for (unsigned start = 0; start <= 32; start += 8) {
                for (unsigned width = 0; width <= 32; width += 8) {
                    for (unsigned byte = 0; byte < 64 * bpp; byte++) {
                        unsigned column = byte / bpp;
                        bool written = row >= 8 && row <= 23 &&
                                       column >= 16 && column <= 47 &&
                                       column >= start &&
                                       column < start + width;

                        memcpy(actual, expected, sizeof(actual));
                        actual[byte] ^= 0xff;
                        g_assert_cmpint(sgx_pbe_row_matches(expected, actual,
                                         0x55008010, 0x0001702f, start, row,
                                         width, bpp), ==, !written);
                    }
                }
            }
        }
    }
    g_assert_true(sgx_pbe_row_matches(expected, expected, 0, 0x0000003f,
                                      0, 0, 64, 8));
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/psp2-sgx-isp/raster/box-coverage", test_box_coverage);
    g_test_add_func("/psp2-sgx-isp/raster/edge-walk", test_edge_walk);
    g_test_add_func("/psp2-sgx-isp/depth-partial", test_depth_partial);
    g_test_add_func("/psp2-sgx-isp/iterator/significand-random",
                    test_significand_random);
    g_test_add_func("/psp2-sgx-isp/iterator/significand-boundaries",
                    test_significand_boundaries);
    g_test_add_func("/psp2-sgx-isp/iterator/significand-rounding-modes",
                    test_significand_rounding_modes);
    g_test_add_func("/psp2-sgx-isp/iterator/quad", test_iterator_quad);
    g_test_add_func("/psp2-sgx-isp/iterator/special", test_iterator_special);
    g_test_add_func("/psp2-sgx-isp/raster/fill-rule-square", test_fill_rule_square);
    g_test_add_func("/psp2-sgx-isp/raster/fill-rule-fan", test_fill_rule_fan);
    g_test_add_func("/psp2-sgx-isp/raster/coverage-thin", test_coverage_thin);
    g_test_add_func("/psp2-sgx-isp/raster/tile-binning", test_tile_binning);
    g_test_add_func("/psp2-sgx-isp/depth", test_depth);
    g_test_add_func("/psp2-sgx-isp/stencil", test_stencil);
    g_test_add_func("/psp2-sgx-isp/pbe/pack", test_pbe_pack);
    g_test_add_func("/psp2-sgx-isp/pbe/partitions", test_partitions);
    g_test_add_func("/psp2-sgx-isp/pbe/clip-row", test_pbe_clip_row);
    g_test_add_func("/psp2-sgx-isp/pbe/readback", test_pbe_readback);
    g_test_add_func("/psp2-sgx-isp/texture/addressing", test_texture_addressing);
    g_test_add_func("/psp2-sgx-isp/texture/filtering", test_texture_filtering);
    g_test_add_func("/psp2-sgx-isp/texture/devkit-samples", test_texture_devkit_samples);
    g_test_add_func("/psp2-sgx-isp/texture/raw-formats", test_texture_raw_formats);
    g_test_add_func("/psp2-sgx-isp/texture/raw-fast", test_texture_raw_fast);
    return g_test_run();
}
