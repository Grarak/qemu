/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * Vita SGX software 3D back end: the ISP's coverage and fill rule, its depth and stencil
 * tests, the PBE's packing and the texture unit's addressing and filtering.
 */
#include "qemu/osdep.h"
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

static void test_pbe_pack(void)
{
    uint32_t o[4][4] = { { 0 } };
    const unsigned one[1] = { 0 }, four[4] = { 0, 1, 2, 3 };
    uint8_t out[8];

    /* U8888 ABGR stores o0's bytes; four samples average, rounding to nearest. */
    o[0][0] = 0x80402010;
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_U8U8U8U8_ABGR, false, o, one, 1, out), ==, 4);
    g_assert_cmphex((uint32_t)ldl_le_p(out), ==, 0x80402010);
    o[0][0] = 0x00000000;
    o[1][0] = 0x01010101;
    o[2][0] = 0x01010101;
    o[3][0] = 0xff000001;
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_U8U8U8U8_ABGR, false, o, four, 4, out), ==, 4);
    /* (0+1+1+1)/4 = 0.75 -> 1; (0+1+1+255)/4 = 64.25 -> 64; (0+1+1+0)/4 = 0.5 -> 1. */
    g_assert_cmphex((uint32_t)ldl_le_p(out), ==, 0x40010101);
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_U8_R, false, o, one, 1, out), ==, 1);

    /* F16 ABGR keeps the halves in order; RGBA stores them alpha first. */
    o[0][0] = halves(0.25f, 0.5f);
    o[0][1] = halves(0.75f, 1.0f);
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_F16F16F16F16_ABGR, false, o, one, 1, out), ==, 8);
    g_assert_cmphex(lduw_le_p(out), ==, sgx_float_to_half(0.25f));
    g_assert_cmphex(lduw_le_p(out + 6), ==, sgx_float_to_half(1.0f));
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_F16F16F16F16_RGBA, false, o, one, 1, out), ==, 8);
    g_assert_cmphex(lduw_le_p(out), ==, sgx_float_to_half(1.0f));
    g_assert_cmphex(lduw_le_p(out + 6), ==, sgx_float_to_half(0.25f));

    /* U8888 from halves: rounded bytes, and sRGB under GAMMACORRECT (alpha stays linear). */
    o[0][0] = halves(0.5f, 0.0f);
    o[0][1] = halves(2.0f, 0.5f);
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_U8U8U8U8_ABGR_F16, false, o, one, 1, out), ==, 4);
    g_assert_cmpuint(out[0], ==, 128);
    g_assert_cmpuint(out[1], ==, 0);
    g_assert_cmpuint(out[2], ==, 255);
    g_assert_cmpuint(out[3], ==, 128);
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_U8U8U8U8_ABGR_F16, true, o, one, 1, out), ==, 4);
    g_assert_cmpuint(out[0], ==, 188);
    g_assert_cmpuint(out[3], ==, 128);

    /* U2F10F10F10: 1.0 is exponent 15, mantissa 0; alpha rounds to thirds. */
    o[0][0] = halves(1.0f, 0.5f);
    o[0][1] = halves(0.0f, 0.7f);
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_U2F10F10F10_ABGR_F16, false, o, one, 1, out), ==, 4);
    g_assert_cmphex((uint32_t)ldl_le_p(out), ==, 2u << 30 | 0x1c0 << 10 | 0x1e0);

    /* F32 R averages its samples as floats. */
    for (unsigned n = 0; n < 4; n++) {
        const float f = n;

        memcpy(&o[n][0], &f, 4);
    }
    g_assert_cmpuint(sgx_pbe_pack(SGX_PBE_F32_R, false, o, four, 4, out), ==, 4);
    {
        float f;

        memcpy(&f, out, 4);
        g_assert_cmpfloat(f, ==, 1.5f);
    }
    g_assert_cmpuint(sgx_pbe_pack(0x12345678, false, o, one, 1, out), ==, 0);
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
    sgx_tex_sample(&t, (const float[3]){ 1.1f, 0.5f, 0 }, -INFINITY, rgba);
    g_assert_cmpfloat(rgba[0], ==, 0);
    sgx_tex_sample(&t, (const float[3]){ -0.1f, 0.5f, 0 }, -INFINITY, rgba);
    g_assert_cmpfloat(rgba[0], ==, 240 / 255.0f);
    /* Mirror: texel 4.4 reflects to 3; -0.1 (texel -0.4) to 0. */
    texture(&t, texels, 4, 1, 1, SGX_TEXTURE_ADDR_MIRROR, true);
    sgx_tex_sample(&t, (const float[3]){ 1.1f, 0.5f, 0 }, -INFINITY, rgba);
    g_assert_cmpfloat(rgba[0], ==, 240 / 255.0f);
    sgx_tex_sample(&t, (const float[3]){ -0.1f, 0.5f, 0 }, -INFINITY, rgba);
    g_assert_cmpfloat(rgba[0], ==, 0);
    /* Clamp: the edge texels. */
    texture(&t, texels, 4, 1, 1, SGX_TEXTURE_ADDR_CLAMP, true);
    sgx_tex_sample(&t, (const float[3]){ 7.0f, 0.5f, 0 }, -INFINITY, rgba);
    g_assert_cmpfloat(rgba[0], ==, 240 / 255.0f);
    sgx_tex_sample(&t, (const float[3]){ -3.0f, 0.5f, 0 }, -INFINITY, rgba);
    g_assert_cmpfloat(rgba[0], ==, 0);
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
    sgx_tex_sample(&t, (const float[3]){ 0.25f, 0.5f, 0 }, -INFINITY, rgba);
    g_assert_cmpfloat(fabsf(rgba[0] - 40 / 255.0f), <, 1e-6);
    /* At a texel centre it is that texel. */
    sgx_tex_sample(&t, (const float[3]){ 0.375f, 0.5f, 0 }, -INFINITY, rgba);
    g_assert_cmpfloat(fabsf(rgba[0] - 80 / 255.0f), <, 1e-6);
    /* Repeat blends the last texel with the first across the edge. */
    texture(&t, texels, 4, 1, 1, SGX_TEXTURE_ADDR_REPEAT, false);
    sgx_tex_sample(&t, (const float[3]){ 1.0f, 0.5f, 0 }, -INFINITY, rgba);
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
    sgx_tex_sample(&t, (const float[3]){ 0.5f, 0.5f, 0 }, 1.0f, rgba);
    g_assert_cmpfloat(rgba[0], ==, 200 / 255.0f);
    sgx_tex_sample(&t, (const float[3]){ 0.5f, 0.5f, 0 }, 0.0f, rgba);
    g_assert_cmpfloat(rgba[0], ==, 0);
    t.layout.mip_linear = true;
    sgx_tex_sample(&t, (const float[3]){ 0.5f, 0.5f, 0 }, 0.5f, rgba);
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

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/psp2-sgx-isp/raster/fill-rule-square", test_fill_rule_square);
    g_test_add_func("/psp2-sgx-isp/raster/fill-rule-fan", test_fill_rule_fan);
    g_test_add_func("/psp2-sgx-isp/raster/coverage-thin", test_coverage_thin);
    g_test_add_func("/psp2-sgx-isp/depth", test_depth);
    g_test_add_func("/psp2-sgx-isp/stencil", test_stencil);
    g_test_add_func("/psp2-sgx-isp/pbe/pack", test_pbe_pack);
    g_test_add_func("/psp2-sgx-isp/pbe/partitions", test_partitions);
    g_test_add_func("/psp2-sgx-isp/texture/addressing", test_texture_addressing);
    g_test_add_func("/psp2-sgx-isp/texture/filtering", test_texture_filtering);
    return g_test_run();
}
