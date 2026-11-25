/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/arm/psp2-sgx-raster.h"
#include "hw/arm/psp2-sgx-vulkan.h"

static const uint32_t red_fragment[] = {
    0x07230203, 0x00010000, 0, 12, 0,
    0x00020011, 1,
    0x0003000e, 0, 1,
    0x0006000f, 4, 10, 0x6e69616d, 0, 9,
    0x00030010, 10, 7,
    0x00040047, 9, 30, 0,
    0x00020013, 1,
    0x00030021, 2, 1,
    0x00030016, 3, 32,
    0x00040017, 4, 3, 4,
    0x00040020, 5, 3, 4,
    0x0004002b, 3, 6, 0x3f800000,
    0x0004002b, 3, 7, 0,
    0x0007002c, 4, 8, 6, 7, 7, 6,
    0x0004003b, 5, 9, 3,
    0x00050036, 1, 10, 0, 2,
    0x000200f8, 11,
    0x0003003e, 9, 8,
    0x000100fd,
    0x00010038,
};

static const uint32_t facing_fragment[] = {
    0x07230203, 0x00010000, 0, 18, 0,
    0x00020011, 1,
    0x0003000e, 0, 1,
    0x0007000f, 4, 10, 0x6e69616d, 0, 9, 15,
    0x00030010, 10, 7,
    0x00040047, 9, 30, 0,
    0x00040047, 15, 11, 17,
    0x00020013, 1,
    0x00030021, 2, 1,
    0x00030016, 3, 32,
    0x00040017, 4, 3, 4,
    0x00040020, 5, 3, 4,
    0x0004002b, 3, 6, 0x3f800000,
    0x0004002b, 3, 7, 0,
    0x0007002c, 4, 8, 6, 7, 7, 6,
    0x0004003b, 5, 9, 3,
    0x00020014, 12,
    0x0007002c, 4, 13, 7, 6, 7, 6,
    0x00040020, 14, 1, 12,
    0x0004003b, 14, 15, 1,
    0x00050036, 1, 10, 0, 2,
    0x000200f8, 11,
    0x0004003d, 12, 16, 15,
    0x000600a9, 4, 17, 16, 8, 13,
    0x0003003e, 9, 17,
    0x000100fd,
    0x00010038,
};

static void check_mask(unsigned samples, bool empty, bool load_depth,
                       bool spans)
{
    const unsigned width = 70, height = 65;
    uint8_t active[9] = { 0, 1, 0, 1, 0, 1, 0, 1, 0 };
    SgxRegionMask mask = { 3, 3, 32, active };
    uint8_t source[70 * 65 * 4], output[sizeof(source)];
    uint32_t depth[70 * 65], loaded[70 * 65];
    static const float positions[] = { -1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1 };
    static const uint32_t indices[] = { 0, 1, 2 };
    Psp2SgxDraw draw = {
        .fragment = red_fragment,
        .fragment_words = ARRAY_SIZE(red_fragment),
        .blend.write_mask = 15,
        .depth_compare = 7,
        .depth_write = true,
        .stencil = 0x0e000000,
        .viewport = { 0, 0, width, height, 0, 1 },
        .scissor = { 9, 7, 58, 54 },
        .vertices = 3,
        .positions = positions,
        .indices = 3,
        .index = indices,
    };
    Psp2SgxVulkan *renderer;
    uint32_t *fragment;
    Error *error = NULL;

    if (!g_getenv("PSP2_SGX_VULKAN_TEST")) {
        g_test_skip("Set PSP2_SGX_VULKAN_TEST=1 with a Vulkan ICD to run the backend");
        return;
    }
    if (empty) {
        memset(active, 0, sizeof(active));
    } else if (spans) {
        memcpy(active, ((uint8_t[]){ 1, 1, 0, 1, 1, 1, 0, 1, 1 }),
               sizeof(active));
    }
    if (samples == 4) {
        memcpy(draw.scissor, ((uint32_t[]){ 0, 0, width, height }), sizeof(draw.scissor));
    }
    for (unsigned pixel = 0; pixel < width * height; pixel++) {
        source[pixel * 4] = pixel % 251;
        source[pixel * 4 + 1] = (pixel / width) * 3;
        source[pixel * 4 + 2] = 83;
        source[pixel * 4 + 3] = 255;
        depth[pixel] = 0xee112233;
        loaded[pixel] = 0x77000000 | pixel * 31;
    }
    renderer = psp2_sgx_vulkan_new();
    g_assert_true(psp2_sgx_vulkan_begin(renderer, source, width, height,
                                        PSP2_SGX_TARGET_RGBA8, 1, samples, &mask, &error));
    g_assert_null(error);
    psp2_sgx_vulkan_depth_readback(renderer, depth);
    if (load_depth) {
        psp2_sgx_vulkan_depth_load(renderer, loaded);
    }
    fragment = g_memdup2(red_fragment, sizeof(red_fragment));
    draw.fragment = fragment;
    g_assert_true(psp2_sgx_vulkan_draw(renderer, &draw, &error));
    g_assert_null(error);
    memset(fragment, 0, sizeof(red_fragment));
    g_free(fragment);
    g_assert_true(psp2_sgx_vulkan_end(renderer, output, &error));
    g_assert_null(error);
    for (unsigned row = 0; row < height; row++) {
        for (unsigned column = 0; column < width; column++) {
            unsigned pixel = row * width + column;
            bool touched = active[row / 32 * mask.width + column / 32];
            bool drawn = touched && column >= draw.scissor[0] &&
                         column < draw.scissor[0] + draw.scissor[2] &&
                         row >= draw.scissor[1] && row < draw.scissor[1] + draw.scissor[3];

            if (drawn) {
                g_assert_cmpmem(output + pixel * 4, 4, ((uint8_t[]){ 255, 0, 0, 255 }), 4);
            } else {
                if (memcmp(output + pixel * 4, source + pixel * 4, 4)) {
                    g_error("preserved pixel %u,%u samples=%u touched=%u actual=%02x/%02x/%02x/%02x "
                            "expected=%02x/%02x/%02x/%02x", column, row, samples, touched,
                            output[pixel * 4], output[pixel * 4 + 1], output[pixel * 4 + 2],
                            output[pixel * 4 + 3], source[pixel * 4], source[pixel * 4 + 1],
                            source[pixel * 4 + 2], source[pixel * 4 + 3]);
                }
                g_assert_cmpmem(output + pixel * 4, 4, source + pixel * 4, 4);
            }
            if (samples == 4 || !touched) {
                g_assert_cmphex(depth[pixel], ==, 0xee112233);
            } else if (load_depth) {
                g_assert_cmphex(depth[pixel], ==, drawn ? 0x77000000 : loaded[pixel]);
            } else {
                g_assert_cmphex(depth[pixel], ==, drawn ? 0 : 0x00ffffff);
            }
        }
    }
    psp2_sgx_vulkan_free(renderer);
}

static void test_nonfinite_varying(void)
{
    static const uint32_t values[] = { 0x7fc01234, 0x7f800000, 0xff800000 };
    static const float positions[] = { -1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1 };
    static const uint32_t indices[] = { 0, 1, 2 };
    uint8_t source[4] = { 0 }, output[4];
    uint8_t active[] = { 1 };
    SgxRegionMask mask = { 1, 1, 32, active };
    float varyings[24] = { 0 };
    Psp2SgxDraw draw = {
        .fragment = red_fragment,
        .fragment_words = ARRAY_SIZE(red_fragment),
        .blend.write_mask = 15,
        .depth_compare = 7,
        .viewport = { 0, 0, 1, 1, 0, 1 },
        .scissor = { 0, 0, 1, 1 },
        .vertices = 3,
        .positions = positions,
        .indices = 3,
        .index = indices,
        .varyings = varyings,
        .varying_sets = 2,
    };
    Psp2SgxVulkan *renderer;
    Error *error = NULL;

    if (!g_getenv("PSP2_SGX_VULKAN_TEST")) {
        g_test_skip("Set PSP2_SGX_VULKAN_TEST=1 with a Vulkan ICD "
                    "to run the backend");
        return;
    }
    renderer = psp2_sgx_vulkan_new();
    g_assert_true(psp2_sgx_vulkan_begin(renderer, source, 1, 1,
                                      PSP2_SGX_TARGET_RGBA8, 1, 1,
                                      &mask, &error));
    g_assert_null(error);
    for (unsigned index = 0; index < ARRAY_SIZE(values); index++) {
        g_autofree char *expected = g_strdup_printf(
            "nonfinite texture coordinate at vertex 1 set 1 lane 2 (0x%08x)",
            values[index]);

        memcpy(&varyings[14], &values[index], sizeof(values[index]));
        g_assert_false(psp2_sgx_vulkan_draw(renderer, &draw, &error));
        g_assert_nonnull(error);
        g_assert_cmpstr(error_get_pretty(error), ==, expected);
        error_free(error);
        error = NULL;
    }
    g_assert_true(psp2_sgx_vulkan_end(renderer, output, &error));
    g_assert_null(error);
    g_assert_cmpmem(output, sizeof(output), source, sizeof(source));
    psp2_sgx_vulkan_free(renderer);
}

static void test_sparse(void)
{
    check_mask(1, false, false, false);
}

static void test_sparse_loaded(void)
{
    check_mask(1, false, true, false);
}

static void test_sparse_msaa(void)
{
    check_mask(4, false, false, false);
}

static void test_empty(void)
{
    check_mask(1, true, true, false);
}

static void test_empty_msaa(void)
{
    check_mask(4, true, false, false);
}

static void test_spans(void)
{
    check_mask(1, false, false, true);
}

static void test_spans_loaded(void)
{
    check_mask(1, false, true, true);
}

static void test_spans_msaa(void)
{
    check_mask(4, false, false, true);
}

static void check_decoded_fragment(gconstpointer fixture)
{
    const unsigned variant = GPOINTER_TO_UINT(fixture) & 3;
    const bool rectangular = GPOINTER_TO_UINT(fixture) & 16;
    const bool overlap = GPOINTER_TO_UINT(fixture) & 8;
    const bool spans = rectangular || overlap ||
                       (GPOINTER_TO_UINT(fixture) & 4);
    const unsigned width = spans ? 70 : 17, height = spans ? 65 : 13;
    const bool colour = variant == 0, packed = variant == 3;
    const Psp2SgxTargetFormat format = colour || packed ?
        PSP2_SGX_TARGET_RGBA16F : PSP2_SGX_TARGET_R32F;
    const size_t pixel_bytes = colour || packed ? 8 : 4;
    static const float positions[] = { -1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1 };
    static const uint32_t indices[] = { 0, 1, 2 };
    static const uint16_t half_colour[] = { 0x3800, 0x3400, 0x3a00, 0x3c00 };
    static const uint16_t half_texels[] = { 0x3c00, 0, 0x3c00, 0x3c00 };
    static const uint16_t half_overlap[] = { 0x3c00, 0x3800, 0x3e00, 0x4000 };
    static const float texels[] = { .25f, .5f, .75f, 1.0f };
    static const uint8_t rgba[] = { 255, 0, 255, 255 };
    uint8_t source[70 * 65 * 8] = { 0 }, output[sizeof(source)];
    uint8_t active[9] = { 1, 1, 0, 1, 1, 1, 0, 1, 1 };
    SgxRegionMask mask = { 3, 3, 32, active };
    float varyings[12];
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    SgxFragmentInterface interface = { .issues = 1 };
    SgxFragmentProgram program;
    Psp2SgxVulkan *renderer;
    Error *error = NULL;
    Psp2SgxDraw draw = {
        .depth_compare = 7,
        .stencil = 0x0e000000,
        .viewport = { 0, 0, width, height, 0, 1 },
        .scissor = { 0, 0, width, height },
        .vertices = 3,
        .positions = positions,
        .indices = 3,
        .index = indices,
        .varyings = varyings,
        .varying_sets = 1,
    };

    if (!g_getenv("PSP2_SGX_VULKAN_TEST")) {
        g_test_skip("Set PSP2_SGX_VULKAN_TEST=1 with a Vulkan ICD "
                    "to run the backend");
        return;
    }
    if (rectangular) {
        memcpy(active, ((uint8_t[]){ 1, 1, 0, 1, 1, 0, 0, 0, 0 }),
               sizeof(active));
    }
    if (colour) {
        code[0] = UINT64_C(0x40040d7da0198002);
        interface.output_f16 = true;
        interface.issue[0].use_lanes = 4;
    } else {
        interface.issue[0].texture_words = packed ? 2 : 4;
        interface.output_f32 = !packed;
        interface.output_one = !packed;
        interface.output_f16 = packed;
        code[0] = packed ? UINT64_C(0x3884054183000000) :
                          UINT64_C(0x50a50009a0000000);
        draw.textures = 1;
        draw.texture[0] = (Psp2SgxTexture){
            .width = packed ? 1 : 2, .height = packed ? 1 : 2,
            .levels = 1,
            .format = packed ? PSP2_SGX_TARGET_RGBA8 : PSP2_SGX_TARGET_R32F,
            .mag_nearest = variant != 2, .min_nearest = variant != 2,
            .addr_u = 2, .addr_v = 2, .dadjust = 31,
            .texels = packed ? rgba : (const uint8_t *)texels,
        };
    }
    g_assert_true(sgx_fragment_compile(code, 0, &interface, &program,
                                       &error_abort));
    g_assert_null(error);
    draw.fragment = (const uint32_t *)program.spirv->data;
    draw.fragment_words = program.spirv->len;
    draw.blend = program.blend;
    if (overlap) {
        draw.blend.enable = true;
        draw.blend.src_color = draw.blend.dst_color = 1;
        draw.blend.src_alpha = draw.blend.dst_alpha = 1;
    }
    renderer = psp2_sgx_vulkan_new();
    for (unsigned frame = 0; frame < 4; frame++) {
        const float coordinate = variant == 2 ? .5f : frame & 1 ? .75f : .25f;
        const float expected = variant == 2 ? .625f : frame & 1 ? 1.0f : .25f;

        for (unsigned vertex = 0; vertex < 3; vertex++) {
            memcpy(varyings + vertex * 4,
                   colour ? (float[]){ .5f, .25f, .75f, 1.0f } :
                            (float[]){ coordinate, coordinate, 0, 1 },
                   4 * sizeof(float));
            if (spans && !colour && !packed) {
                varyings[vertex * 4] = (vertex == 1 ? 2 : 0) +
                                       (frame & 1) * .25f;
                varyings[vertex * 4 + 1] = (vertex == 2 ? 2 : 0) +
                                           (frame & 1) * .25f;
            }
        }
        memset(output, 0xa5, sizeof(output));
        g_assert_true(psp2_sgx_vulkan_begin(renderer, source, width, height,
                                          format, 1, 1, spans ? &mask : NULL,
                                          &error));
        g_assert_null(error);
        g_assert_true(psp2_sgx_vulkan_draw(renderer, &draw, &error));
        g_assert_null(error);
        if (overlap) {
            g_assert_true(psp2_sgx_vulkan_draw(renderer, &draw, &error));
            g_assert_null(error);
        }
        g_assert_true(psp2_sgx_vulkan_end(renderer, output, &error));
        g_assert_null(error);
        for (unsigned pixel = 0; pixel < width * height; pixel++) {
            const unsigned column = pixel % width, row = pixel / width;
            const bool touched = !spans ||
                                  active[row / 32 * mask.width + column / 32];
            const void *wanted = overlap ? (const void *)half_overlap :
                                 colour ? (const void *)half_colour :
                                 packed ? (const void *)half_texels :
                                          (const void *)&expected;

            if (!touched) {
                wanted = source + pixel * pixel_bytes;
            } else if (spans && !colour && !packed) {
                const float xpos = (column + .5f) / width + (frame & 1) * .25f;
                const float ypos = (row + .5f) / height + (frame & 1) * .25f;
                const float sampled = variant == 2 ?
                    .25f + .25f * MIN(MAX(xpos * 2 - .5f, 0), 1) +
                    .5f * MIN(MAX(ypos * 2 - .5f, 0), 1) :
                    texels[MIN((unsigned)(ypos * 2), 1u) * 2 +
                           MIN((unsigned)(xpos * 2), 1u)];
                float actual;

                memcpy(&actual, output + pixel * pixel_bytes, sizeof(actual));
                g_assert_cmpfloat_with_epsilon(actual, sampled, .000001f);
                continue;
            }
            g_assert_cmpmem(output + pixel * pixel_bytes, pixel_bytes,
                            wanted, pixel_bytes);
        }
        for (size_t offset = width * height * pixel_bytes;
             offset < sizeof(output); offset++) {
            g_assert_cmphex(output[offset], ==, 0xa5);
        }
    }
    psp2_sgx_vulkan_free(renderer);
    g_array_unref(program.spirv);
}

static void check_viewport(gconstpointer fixture)
{
    const unsigned variant = GPOINTER_TO_UINT(fixture);
    const unsigned width = 80, height = 72;
    const bool negative = variant & 1, beyond = variant & 2;
    const bool facing = variant & 4, reverse = variant & 8;
    const float scale_x = beyond ? 8 : 32, scale_y = beyond ? 6 : 24;
    const float guest[] = { 40, scale_x, 36, negative ? -scale_y : scale_y, 0.5, 0.5 };
    const unsigned corners[4][2] = { { 12, 14 }, { 28, 14 }, { 12, 26 }, { 28, 26 } };
    const float clip_w[] = { 1, 2, 0.5, 1 };
    uint8_t active[9] = { 1 };
    SgxRegionMask mask = { 3, 3, 32, active };
    uint8_t source[80 * 72 * 4], output[sizeof(source)];
    float positions[4 * 4], viewport[4];
    uint32_t indices[] = { 0, 1, 2, 2, 1, 3 }, culled[ARRAY_SIZE(indices)];
    Psp2SgxDraw draw = {
        .fragment = red_fragment,
        .fragment_words = ARRAY_SIZE(red_fragment),
        .blend.write_mask = 15,
        .depth_compare = 7,
        .stencil = 0x0e000000,
        .scissor = { 0, 0, width, height },
        .vertices = 4,
        .positions = positions,
        .indices = ARRAY_SIZE(indices),
        .index = indices,
    };
    Psp2SgxVulkan *renderer;
    Error *error = NULL;

    if (facing) {
        draw.fragment = facing_fragment;
        draw.fragment_words = ARRAY_SIZE(facing_fragment);
    }
    if (reverse) {
        indices[1] = 2;
        indices[2] = 1;
        indices[4] = 3;
        indices[5] = 1;
    }
    for (unsigned vertex = 0; vertex < ARRAY_SIZE(corners); vertex++) {
        positions[vertex * 4] = (corners[vertex][0] - guest[0]) / guest[1] * clip_w[vertex];
        positions[vertex * 4 + 1] = (corners[vertex][1] - guest[2]) / guest[3] * clip_w[vertex];
        positions[vertex * 4 + 2] = 0.5 * clip_w[vertex];
        positions[vertex * 4 + 3] = clip_w[vertex];
    }
    memcpy(culled, indices, sizeof(culled));
    g_assert_cmpuint(sgx_raster_cull(positions, guest, culled, ARRAY_SIZE(culled),
                                   reverse ? 1 : 2), ==, ARRAY_SIZE(indices));
    g_assert_cmpmem(culled, sizeof(culled), indices, sizeof(indices));
    g_assert_cmpuint(sgx_raster_cull(positions, guest, culled, ARRAY_SIZE(culled),
                                   reverse ? 2 : 1), ==, 0);
    sgx_raster_viewport(guest, draw.scissor, beyond, positions, draw.vertices, viewport);
    memcpy(draw.viewport, viewport, sizeof(viewport));
    draw.viewport[4] = 0;
    draw.viewport[5] = 1;
    for (unsigned vertex = 0; vertex < ARRAY_SIZE(corners); vertex++) {
        const float *position = positions + vertex * 4;

        g_assert_cmpfloat_with_epsilon(viewport[0] + viewport[2] *
                                      (position[0] / position[3] + 1) / 2,
                                      corners[vertex][0], 0.00001);
        g_assert_cmpfloat_with_epsilon(viewport[1] + viewport[3] *
                                      (position[1] / position[3] + 1) / 2,
                                      corners[vertex][1], 0.00001);
    }
    if (!g_getenv("PSP2_SGX_VULKAN_TEST")) {
        g_test_skip("Set PSP2_SGX_VULKAN_TEST=1 with a Vulkan ICD to run the backend");
        return;
    }
    for (unsigned pixel = 0; pixel < width * height; pixel++) {
        memcpy(source + pixel * 4, ((uint8_t[]){ 17, 31, 53, 255 }), 4);
    }
    renderer = psp2_sgx_vulkan_new();
    g_assert_true(psp2_sgx_vulkan_begin(renderer, source, width, height,
                                      PSP2_SGX_TARGET_RGBA8, 1, 1, &mask, &error));
    g_assert_null(error);
    g_assert_true(psp2_sgx_vulkan_draw(renderer, &draw, &error));
    g_assert_null(error);
    g_assert_true(psp2_sgx_vulkan_end(renderer, output, &error));
    g_assert_null(error);
    for (unsigned row = 0; row < height; row++) {
        for (unsigned column = 0; column < width; column++) {
            const unsigned pixel = row * width + column;
            const bool drawn = column >= 12 && column < 28 && row >= 14 && row < 26;

            const uint8_t *colour = facing && !reverse ?
                                    ((uint8_t[]){ 0, 255, 0, 255 }) :
                                    ((uint8_t[]){ 255, 0, 0, 255 });

            g_assert_cmpmem(output + pixel * 4, 4, drawn ? colour : source + pixel * 4, 4);
        }
    }
    psp2_sgx_vulkan_free(renderer);
}

static void test_vertex_clip_output(void)
{
    static const uint64_t copies[] = {
        0x50c10009a0000000, 0x50c10009a0200080,
        0x50c10009a0400100, 0x50c10009a0600180, 0xfb275000a0200000,
    };
    static const float positions[][4] = {
        { -0.5, 0.75, 0.25, 1 }, { 0.125, -0.625, 0.5, 2 }, { 0, -0.0, 0, 1 },
    };
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    uint32_t primary[ARRAY_SIZE(positions) * SGX_USSE_REGISTERS] = { 0 };
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 };
    SgxVertexOutput host[ARRAY_SIZE(positions)], device[ARRAY_SIZE(positions)];
    SgxVertexTexture textures[SGX_VERTEX_TEXTURES] = { 0 };
    SgxVertexProgram program;
    SgxVertexCompute compute;
    Psp2SgxVulkan *renderer;
    Psp2SgxVertexJob job;
    Error *error = NULL;

    memcpy(code, copies, sizeof(copies));
    for (unsigned vertex = 0; vertex < ARRAY_SIZE(positions); vertex++) {
        memcpy(primary + vertex * SGX_USSE_REGISTERS, positions[vertex], sizeof(positions[vertex]));
    }
    g_assert_true(sgx_vertex_decode(code, 0, &program, &error));
    g_assert_null(error);
    g_assert_true(sgx_vertex_run(&program, secondary, primary, textures, NULL,
                               ARRAY_SIZE(positions), host, &error));
    g_assert_null(error);
    for (unsigned vertex = 0; vertex < ARRAY_SIZE(positions); vertex++) {
        g_assert_cmpmem(host[vertex].position, sizeof(host[vertex].position),
                        positions[vertex], sizeof(positions[vertex]));
    }
    if (!g_getenv("PSP2_SGX_VULKAN_TEST")) {
        sgx_vertex_free(&program);
        g_test_skip("Set PSP2_SGX_VULKAN_TEST=1 with a Vulkan ICD to run the backend");
        return;
    }
    g_assert_true(sgx_vertex_compile(&program, &compute, &error));
    g_assert_null(error);
    job = (Psp2SgxVertexJob){
        .spirv = &g_array_index(compute.spirv, uint32_t, 0),
        .words = compute.spirv->len,
        .parameters.vertices = ARRAY_SIZE(positions),
        .primary = primary,
        .secondary = secondary,
        .primary_words = SGX_USSE_REGISTERS,
        .textures = textures,
        .count = ARRAY_SIZE(positions),
        .out = device,
    };
    renderer = psp2_sgx_vulkan_new();
    g_assert_true(psp2_sgx_vulkan_vertex_batch(renderer, &job, 1, &error));
    g_assert_null(error);
    for (unsigned vertex = 0; vertex < ARRAY_SIZE(positions); vertex++) {
        g_assert_cmpmem(device[vertex].position, sizeof(device[vertex].position),
                        positions[vertex], sizeof(positions[vertex]));
    }
    psp2_sgx_vulkan_free(renderer);
    sgx_vertex_compute_free(&compute);
    sgx_vertex_free(&program);
}

/* Two triangles over the rectangle x0, y0, x1, y1, as Mesa's mask updates draw it. */
static void mask_rectangle(SgxIspMask *mask, double x0, double y0, double x1, double y1,
                           bool value)
{
    const unsigned clip[4] = { 0, 0, mask->width, mask->height };

    sgx_isp_mask_triangle(mask, (double[]){ x0, x1, x0 }, (double[]){ y0, y0, y1 }, clip, value);
    sgx_isp_mask_triangle(mask, (double[]){ x1, x1, x0 }, (double[]){ y0, y1, y1 }, clip, value);
}

static GArray *mask_rectangles(const SgxIspMask *mask, uint32_t x, uint32_t y, uint32_t w,
                               uint32_t h)
{
    GArray *out = g_array_new(false, false, sizeof(uint32_t));

    sgx_isp_mask_rectangles(mask, (const uint32_t[]){ x, y, w, h }, out);
    return out;
}

/*
 * Mesa's exact scissor: the margins of the edge tiles around 10, 5 to 50, 40 cleared leave one
 * rectangle in those tiles; setting the tiles again leaves none cleared.
 */
static void test_mask_scissor(void)
{
    g_auto(SgxIspMask) mask = { 0 };
    g_autoptr(GArray) inside = NULL, outside = NULL, after = NULL;

    sgx_isp_mask_init(&mask, 96, 64, 1, true);
    mask_rectangle(&mask, 0, 0, 64, 5, false);
    mask_rectangle(&mask, 0, 40, 64, 64, false);
    mask_rectangle(&mask, 0, 5, 10, 40, false);
    mask_rectangle(&mask, 50, 5, 64, 40, false);
    g_assert_nonnull(mask.bits);
    g_assert_cmpuint(mask.box[0], ==, 0);
    g_assert_cmpuint(mask.box[1], ==, 0);
    g_assert_cmpuint(mask.box[2], ==, 64);
    g_assert_cmpuint(mask.box[3], ==, 64);
    inside = mask_rectangles(&mask, 0, 0, 64, 64);
    g_assert_cmpuint(inside->len, ==, 4);
    g_assert_cmpuint(g_array_index(inside, uint32_t, 0), ==, 10);
    g_assert_cmpuint(g_array_index(inside, uint32_t, 1), ==, 5);
    g_assert_cmpuint(g_array_index(inside, uint32_t, 2), ==, 40);
    g_assert_cmpuint(g_array_index(inside, uint32_t, 3), ==, 35);
    /* Right of the box nothing is cleared: the rectangle comes back whole. */
    outside = mask_rectangles(&mask, 64, 0, 32, 64);
    g_assert_cmpuint(outside->len, ==, 4);
    g_assert_cmpuint(g_array_index(outside, uint32_t, 0), ==, 64);
    g_assert_cmpuint(g_array_index(outside, uint32_t, 2), ==, 32);
    g_assert_cmpuint(g_array_index(outside, uint32_t, 3), ==, 64);
    mask_rectangle(&mask, 0, 0, 64, 64, true);
    sgx_isp_mask_shrink(&mask);
    g_assert_null(mask.bits);
    after = mask_rectangles(&mask, 0, 0, 96, 64);
    g_assert_cmpuint(after->len, ==, 4);
    g_assert_cmpuint(g_array_index(after, uint32_t, 2), ==, 96);
}

/* A hole splits the rows around it; a set mask's only change is the rectangle's clip. */
static void test_mask_hole(void)
{
    g_auto(SgxIspMask) mask = { 0 };
    g_autoptr(GArray) out = NULL;
    static const uint32_t expected[][4] = {
        { 0, 0, 16, 4 }, { 0, 4, 4, 4 }, { 12, 4, 4, 4 }, { 0, 8, 16, 8 },
    };

    sgx_isp_mask_init(&mask, 16, 16, 1, true);
    mask_rectangle(&mask, 4, 4, 12, 8, false);
    out = mask_rectangles(&mask, 0, 0, 16, 16);
    g_assert_cmpuint(out->len, ==, 4 * ARRAY_SIZE(expected));
    for (unsigned n = 0; n < ARRAY_SIZE(expected); n++) {
        for (unsigned k = 0; k < 4; k++) {
            g_assert_cmpuint(g_array_index(out, uint32_t, n * 4 + k), ==, expected[n][k]);
        }
    }
    /* A mask cleared from the start keeps nothing; a set part comes back. */
    sgx_isp_mask_clear(&mask);
    sgx_isp_mask_init(&mask, 16, 16, 1, false);
    g_array_set_size(out, 0);
    sgx_isp_mask_rectangles(&mask, (const uint32_t[]){ 0, 0, 16, 16 }, out);
    g_assert_cmpuint(out->len, ==, 0);
    mask_rectangle(&mask, 2, 3, 7, 9, true);
    sgx_isp_mask_shrink(&mask);
    sgx_isp_mask_rectangles(&mask, (const uint32_t[]){ 0, 0, 16, 16 }, out);
    g_assert_cmpuint(out->len, ==, 4);
    g_assert_cmpuint(g_array_index(out, uint32_t, 0), ==, 2);
    g_assert_cmpuint(g_array_index(out, uint32_t, 1), ==, 3);
    g_assert_cmpuint(g_array_index(out, uint32_t, 2), ==, 5);
    g_assert_cmpuint(g_array_index(out, uint32_t, 3), ==, 6);
}

/*
 * A diagonal through pixel centres is the upper triangle's left edge: the lower triangle
 * covers the 6 centres below it, the two together all 16.
 */
static void test_mask_fill_rule(void)
{
    g_auto(SgxIspMask) mask = { 0 };
    const unsigned clip[4] = { 0, 0, 4, 4 };
    unsigned cleared = 0;

    sgx_isp_mask_init(&mask, 4, 4, 1, true);
    sgx_isp_mask_triangle(&mask, (double[]){ 0.5, 4.5, 0.5 }, (double[]){ 0.5, 4.5, 4.5 }, clip,
                          false);
    for (unsigned n = 0; n < 16; n++) {
        cleared += !mask.bits[n];
    }
    g_assert_cmpuint(cleared, ==, 6);
    sgx_isp_mask_triangle(&mask, (double[]){ 0.5, 4.5, 4.5 }, (double[]){ 0.5, 0.5, 4.5 }, clip,
                          false);
    for (unsigned n = 0; n < 16; n++) {
        g_assert_cmpuint(mask.bits[n], ==, 0);
    }
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/psp2-sgx/vulkan/mask-scissor", test_mask_scissor);
    g_test_add_func("/psp2-sgx/vulkan/mask-hole", test_mask_hole);
    g_test_add_func("/psp2-sgx/vulkan/mask-fill-rule", test_mask_fill_rule);
    g_test_add_func("/psp2-sgx/vulkan/sparse", test_sparse);
    g_test_add_func("/psp2-sgx/vulkan/sparse-loaded", test_sparse_loaded);
    g_test_add_func("/psp2-sgx/vulkan/sparse-msaa", test_sparse_msaa);
    g_test_add_func("/psp2-sgx/vulkan/spans", test_spans);
    g_test_add_func("/psp2-sgx/vulkan/spans-loaded", test_spans_loaded);
    g_test_add_func("/psp2-sgx/vulkan/spans-msaa", test_spans_msaa);
    g_test_add_func("/psp2-sgx/vulkan/empty", test_empty);
    g_test_add_func("/psp2-sgx/vulkan/empty-msaa", test_empty_msaa);
    g_test_add_func("/psp2-sgx/vulkan/nonfinite-varying",
                    test_nonfinite_varying);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-f16-colour",
                         GUINT_TO_POINTER(0), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-f32-nearest",
                         GUINT_TO_POINTER(1), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-f32-linear",
                         GUINT_TO_POINTER(2), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-f16-texture",
                         GUINT_TO_POINTER(3), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-spans-f16-colour",
                         GUINT_TO_POINTER(4), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-spans-f32-nearest",
                         GUINT_TO_POINTER(5), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-spans-f32-linear",
                         GUINT_TO_POINTER(6), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-spans-f16-texture",
                         GUINT_TO_POINTER(7), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-spans-overlap",
                         GUINT_TO_POINTER(8), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-rectangle-f16-colour",
                         GUINT_TO_POINTER(16), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-rectangle-f32-nearest",
                         GUINT_TO_POINTER(17), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-rectangle-f32-linear",
                         GUINT_TO_POINTER(18), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-rectangle-f16-texture",
                         GUINT_TO_POINTER(19), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/decoded-rectangle-overlap",
                         GUINT_TO_POINTER(24), check_decoded_fragment);
    g_test_add_data_func("/psp2-sgx/vulkan/viewport-positive", GUINT_TO_POINTER(0), check_viewport);
    g_test_add_data_func("/psp2-sgx/vulkan/viewport-negative", GUINT_TO_POINTER(1), check_viewport);
    g_test_add_data_func("/psp2-sgx/vulkan/guard-band-positive", GUINT_TO_POINTER(2), check_viewport);
    g_test_add_data_func("/psp2-sgx/vulkan/guard-band-negative", GUINT_TO_POINTER(3), check_viewport);
    g_test_add_func("/psp2-sgx/vulkan/vertex-clip-output", test_vertex_clip_output);
    g_test_add_data_func("/psp2-sgx/vulkan/back-positive", GUINT_TO_POINTER(4), check_viewport);
    g_test_add_data_func("/psp2-sgx/vulkan/back-negative", GUINT_TO_POINTER(5), check_viewport);
    g_test_add_data_func("/psp2-sgx/vulkan/front-positive", GUINT_TO_POINTER(12), check_viewport);
    g_test_add_data_func("/psp2-sgx/vulkan/front-negative", GUINT_TO_POINTER(13), check_viewport);
    return g_test_run();
}
