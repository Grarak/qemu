/*
 * PlayStation Vita SGX host shader decoding: vertex execution, fragment
 * compilation and indexed texture decoding.
 *
 * Most instruction sequences are authored to exercise the supported encoding
 * forms. The shell variant was captured from a live shell draw.
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "hw/arm/psp2-sgx-shader.h"

static const uint64_t vertex_prefix[] = {
    0xfa44000000000006, 0xf800094000000000, 0x48830282a00c0000,
    0xe9833084a0000000, 0xf920000000000000, 0xf804014000000000,
};
static const uint64_t vertex_body[] = {
    0xfa44070000000000, 0xf800094000000000, 0x40c00d9caf818002,
    0x40c00dbcffb9860e, 0x18b18f80cf491104, 0x18b18f80cf451102,
    0x18b18181c0011100, 0x18b18181c042d101, 0xfb275000a0200000,
};

static uint32_t float_bits(float value)
{
    uint32_t bits;

    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

/* Copies up to three instruction sequences into a zero-padded code window. */
static void window(uint64_t *code, const uint64_t *a, size_t na, const uint64_t *b,
                   size_t nb, const uint64_t *c, size_t nc)
{
    memset(code, 0, SGX_USSE_WINDOW * sizeof(*code));
    memcpy(code, a, na * sizeof(*code));
    memcpy(code + na, b, nb * sizeof(*code));
    memcpy(code + na + nb, c, nc * sizeof(*code));
}

static bool vertex(const uint64_t *code, uint32_t entry_pc, SgxVertexOutput *out,
                   const char *error)
{
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 };
    Error *err = NULL;
    bool ok;

    secondary[0] = float_bits(0.25f);
    primary[0] = float_bits(3.5f);
    ok = sgx_vertex_execute(code, entry_pc, secondary, primary, 1, out, &err);
    if (error) {
        g_assert_false(ok);
        g_assert_nonnull(strstr(error_get_pretty(err), error));
        error_free(err);
    } else {
        g_assert_true(ok);
    }
    return ok;
}

static void test_vertex_phase_and_emit(void)
{
    static const uint64_t trailing = 0xdeadbeef;
    uint64_t code[SGX_USSE_WINDOW], changed[ARRAY_SIZE(vertex_prefix)];
    SgxVertexOutput out;

    window(code, vertex_prefix, ARRAY_SIZE(vertex_prefix), vertex_body,
           ARRAY_SIZE(vertex_body), &trailing, 1);
    vertex(code, 0, &out, NULL);
    memcpy(changed, vertex_prefix, sizeof(changed));
    changed[2] ^= 1;
    window(code, changed, ARRAY_SIZE(changed), vertex_body, ARRAY_SIZE(vertex_body), NULL, 0);
    vertex(code, 0, &out, "prefix");
}

static void test_vertex_relocated_phase(void)
{
    uint64_t code[SGX_USSE_WINDOW], relocated[ARRAY_SIZE(vertex_prefix)];
    SgxVertexOutput out;

    memcpy(relocated, vertex_prefix, sizeof(relocated));
    relocated[0] += 32;
    window(code, relocated, ARRAY_SIZE(relocated), vertex_body, ARRAY_SIZE(vertex_body),
           NULL, 0);
    vertex(code, 32, &out, NULL);
    vertex(code, 0, &out, "prefix");
}

static void test_vertex_first_phase(void)
{
    /*
     * libgxm copies a GXP's first-phase instructions after the prologue's WDF;
     * a live shell program unpacks three F16 attributes there. VPCK.end
     * pa0.xy = F16 pa0.zw ends phase 0, then the shell body writes pa0.x to
     * position x.
     */
    static const uint64_t body[] = {
        0xfa44070000000000, 0x38801521c3080000, 0x08a5118590040001,
        0x0883118190568001, 0xfb275000a0200000,
    };
    const uint64_t unpack = 0x40a40b8ea0030002, end = UINT64_C(1) << 50;
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 };
    uint64_t code[SGX_USSE_WINDOW], prefix[7];
    SgxVertexOutput out;

    memcpy(prefix, vertex_prefix, 5 * sizeof(*prefix));
    prefix[0] = 0xfa44000000000006;
    prefix[5] = unpack;
    window(code, prefix, 6, body, ARRAY_SIZE(body), NULL, 0);
    primary[0] = float_bits(3.5f);
    primary[1] = 0x38004000;    /* F16 z = 2.0 in the low half, w = 0.5 */
    g_assert_true(sgx_vertex_execute(code, 0, secondary, primary, 1, &out, &error_abort));
    g_assert_cmpfloat(out.position[0], ==, 2.0f);

    /* The phase must end on its last instruction, right before the successor PHAS. */
    prefix[5] = unpack & ~end;
    window(code, prefix, 6, body, ARRAY_SIZE(body), NULL, 0);
    vertex(code, 0, &out, "prefix");
    prefix[0] = 0xfa44000000000007;
    prefix[5] = unpack;
    prefix[6] = unpack;
    window(code, prefix, 7, body, ARRAY_SIZE(body), NULL, 0);
    vertex(code, 0, &out, "prefix");
    prefix[5] = vertex_prefix[1];
    window(code, prefix, 7, body, ARRAY_SIZE(body), NULL, 0);
    vertex(code, 0, &out, "prefix");
    prefix[5] = unpack & ~end;
    window(code, prefix, 7, body, ARRAY_SIZE(body), NULL, 0);
    vertex(code, 0, &out, NULL);
    prefix[0] = 0xfa44000000000006;
    window(code, prefix, 7, body, ARRAY_SIZE(body), NULL, 0);
    vertex(code, 0, &out, "prefix");
}

static void test_vertex_uv_and_uninitialized_position(void)
{
    uint64_t code[SGX_USSE_WINDOW], textured[ARRAY_SIZE(vertex_body)];
    const uint64_t bounds[] = { vertex_body[0], vertex_body[ARRAY_SIZE(vertex_body) - 1] };
    SgxVertexOutput out;

    memcpy(textured, vertex_body, sizeof(textured));
    textured[1] = 0x00a09985f0802248;
    window(code, textured, ARRAY_SIZE(textured), NULL, 0, NULL, 0);
    vertex(code, 0, &out, NULL);
    window(code, bounds, ARRAY_SIZE(bounds), NULL, 0, NULL, 0);
    vertex(code, 0, &out, "initialized");
}

static void test_vertex_shell_variant(void)
{
    /*
     * VMOV writes the secondary pair to o2; V32NMAD writes position o0/o1,
     * with the immediate's constant-one swizzle supplying homogeneous z/w.
     */
    static const uint64_t body[] = {
        0xfa44070000000000, 0x38801521c3080000, 0x08a5118590040001,
        0x0883118190568001, 0xfb275000a0200000,
    };
    uint64_t code[SGX_USSE_WINDOW];
    SgxVertexOutput out;

    window(code, vertex_prefix, ARRAY_SIZE(vertex_prefix), body, ARRAY_SIZE(body), NULL, 0);
    vertex(code, 0, &out, NULL);
    g_assert_cmpfloat(out.position[0], ==, 3.5f);
    g_assert_cmpfloat(out.position[2], ==, 1.0f);
    g_assert_cmpfloat(out.varying[0], ==, 0.25f);
}

static void test_vertex_position_texcoord(void)
{
    /*
     * Captured from a live 2x2-tile draw. One PA vector carries position xy and
     * texcoord zw; psp2shaderperf reads the body as mov i0, pa0; mov i1, sa12;
     * mad i1, sa4, i0.yyyy, i1 with +mov o4.xy, i0.zw (one VDUAL); then
     * mad o0.xy, sa0.xy, i0.xx, i1.xy and mad o2.xy, sa2.xy, i0.xx, i1.zw.
     */
    static const uint64_t body[] = {
        0xfa44070000000000, 0xf800094000000000, 0x40c00dbcaf998002,
        0x40c00dbcffb9860e, 0x28c402c5d0544382, 0x18b18181c0011100,
        0x18b18181c042d101, 0xfb275000a0200000,
    };
    static const float input[4] = { 3.0f, 5.0f, 0.25f, 0.75f };
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 };
    uint64_t code[SGX_USSE_WINDOW];
    SgxVertexOutput out;

    for (unsigned n = 0; n < 4; n++) {
        primary[n] = float_bits(input[n]);
        secondary[n] = float_bits(n + 1);
        secondary[4 + n] = float_bits(10 * (n + 1));
        secondary[12 + n] = float_bits(100 * (n + 1));
    }
    window(code, vertex_prefix, ARRAY_SIZE(vertex_prefix), body, ARRAY_SIZE(body), NULL, 0);
    g_assert_true(sgx_vertex_execute(code, 0, secondary, primary, 1, &out,
                                     &error_abort));
    /* o = x * sa0..3 + y * sa4..7 + sa12..15, with y negated for the host. */
    g_assert_cmpfloat(out.position[0], ==, 153.0f);
    g_assert_cmpfloat(out.position[1], ==, 306.0f);
    g_assert_cmpfloat(out.position[2], ==, 459.0f);
    g_assert_cmpfloat(out.position[3], ==, 612.0f);
    g_assert_cmpfloat(out.varying[0], ==, 0.25f);
    g_assert_cmpfloat(out.varying[1], ==, 0.75f);
}

static void test_vertex_planned_batch(void)
{
    static const uint64_t body[] = {
        0xfa44070000000000, 0xf800094000000000, 0x40c00dbcaf998002,
        0x40c00dbcffb9860e, 0x28c402c5d0544382, 0x18b18181c0011100,
        0x18b18181c042d101, 0xfb275000a0200000,
    };
    uint64_t code[SGX_USSE_WINDOW];
    SgxVecInsn vectors[5][SGX_VEC_OPS];
    unsigned counts[5];
    SgxVertexProgram program;
    GRand *random = g_rand_new_with_seed(0x83b701);

    window(code, vertex_prefix, ARRAY_SIZE(vertex_prefix), body,
           ARRAY_SIZE(body), NULL, 0);
    g_assert_true(sgx_vertex_decode(code, 0, &program, &error_abort));
    for (unsigned index = 0; index < ARRAY_SIZE(vectors); index++) {
        counts[index] = sgx_vec_decode(body[index + 2], vectors[index],
                                       &error_abort);
        g_assert_cmpuint(counts[index], >, 0);
    }
    for (unsigned batch = 0; batch < 3; batch++) {
        uint32_t secondary[SGX_USSE_REGISTERS];
        uint32_t primary[64][SGX_USSE_REGISTERS];
        uint32_t temp[124] = { 0 }, output[SGX_USSE_REGISTERS];
        uint32_t attributes[SGX_USSE_REGISTERS], internal[16] = { 0 };
        SgxVecRegisters registers = {
            .bank = { temp, output, attributes, secondary },
            .words = { 124, SGX_USSE_REGISTERS,
                       SGX_USSE_REGISTERS, SGX_USSE_REGISTERS },
            .internal = internal,
        };
        SgxVertexOutput actual[64], expected[64];

        for (unsigned word = 0; word < SGX_USSE_REGISTERS; word++) {
            secondary[word] = float_bits(g_rand_double_range(random, -8, 8));
            for (unsigned vertex = 0; vertex < ARRAY_SIZE(primary); vertex++) {
                primary[vertex][word] = float_bits(
                    g_rand_double_range(random, -8, 8));
            }
        }
        g_assert_true(sgx_vertex_run(&program, secondary, primary[0], NULL,
                                     NULL, ARRAY_SIZE(actual), actual,
                                     &error_abort));
        for (unsigned vertex = 0; vertex < ARRAY_SIZE(expected); vertex++) {
            memcpy(attributes, primary[vertex], sizeof(attributes));
            memset(output, 0, sizeof(output));
            for (unsigned index = 0; index < ARRAY_SIZE(vectors); index++) {
                g_assert_true(sgx_vec_execute(vectors[index], counts[index],
                                               &registers, &error_abort));
            }
            memset(&expected[vertex], 0, sizeof(expected[vertex]));
            memcpy(expected[vertex].position, output,
                   sizeof(expected[vertex].position));
            memcpy(expected[vertex].varying, output + 4,
                   sizeof(expected[vertex].varying));
        }
        g_assert_cmpmem(actual, sizeof(actual), expected, sizeof(expected));
    }
    sgx_vertex_free(&program);
    g_rand_free(random);
}

static void test_vertex_paf_uv_transform(void)
{
    /*
     * libpaf's textured quad program, the GXP at libpaf.elf offset 0x2ef09c with
     * attribute data and uniforms MVP (SA0..15) and UVtransform (SA16..19). The
     * same body as position-texcoord transforms the texcoord with one MAD
     * instead of the VDUAL move. psp2shaderperf lists it as:
     *  1 mov.f32 i0.xyzw, pa0.xyzw
     *  2 mov.f32 i1.xyzw, sa12.xyzw
     *  3 mad.f32 i1.xyzw, sa4.xyzw, i0.yyyy, i1.xyzw
     *  4 mad.f32 o0.xy, sa0.xy, i0.xx, i1.xy
     *  5 mad.f32 o2.xy, sa2.xy, i0.xx, i1.zw
     *  6 mad.f32 o4.xy, i0.zw, sa18.xy, sa16.xy
     */
    static const uint64_t body[] = {
        0xfa44070000000000, 0xf800094000000000, 0x40c00dbcaf998002,
        0x40c00dbcffb9860e, 0x18b18f80cf451102, 0x18b18981c0011100,
        0x18b18181c042d101, 0x00a09181f08fc248, 0xfb275000a0200000,
    };
    static const uint64_t unread[] = {
        0xfa44070000000000, 0x00a09181f08fc248, 0xfb275000a0200000,
    };
    static const float input[4] = { 3.0f, 5.0f, 0.25f, 0.75f };
    static const float uv_transform[4] = { 0.5f, 0.25f, 2.0f, 4.0f };
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 };
    uint64_t code[SGX_USSE_WINDOW];
    SgxVertexOutput out;

    for (unsigned n = 0; n < 4; n++) {
        primary[n] = float_bits(input[n]);
        secondary[n] = float_bits(n + 1);
        secondary[4 + n] = float_bits(10 * (n + 1));
        secondary[12 + n] = float_bits(100 * (n + 1));
        secondary[16 + n] = float_bits(uv_transform[n]);
    }
    window(code, vertex_prefix, ARRAY_SIZE(vertex_prefix), body, ARRAY_SIZE(body), NULL, 0);
    g_assert_true(sgx_vertex_execute(code, 0, secondary, primary, 1, &out,
                                     &error_abort));
    g_assert_cmpfloat(out.position[0], ==, 153.0f);
    g_assert_cmpfloat(out.position[1], ==, 306.0f);
    g_assert_cmpfloat(out.position[2], ==, 459.0f);
    g_assert_cmpfloat(out.position[3], ==, 612.0f);
    /* uv = zw * sa18..19 + sa16..17 */
    g_assert_cmpfloat(out.varying[0], ==, 1.0f);
    g_assert_cmpfloat(out.varying[1], ==, 3.25f);

    window(code, unread, ARRAY_SIZE(unread), NULL, 0, NULL, 0);
    vertex(code, 0, &out,
           "+0x8: 00a09181f08fc248: vector reads uninitialized internal lane i0.z");
}

/*
 * SceShell's wave: the vertex program of the GXP at libpaf.elf offset 0x2e53c4 in
 * the live code window, behind the patcher's phase prefix and followed by its
 * data. psp2shaderperf lists it as:
 *  0 add.f32 pa0.-y, -pa0.-y, sa40.-x              8 mad.f32 i0.xyz, sa16.xyz, i1.xxx, i0.xyz
 *  1 add.f32 o4.xy, -sa32.xy, pa0.xy               9 mad.f32 i0.xyz, sa34.xxx, i0.xyz, {0, 0, 0}
 *  2 tex2DReplace.f32 r0, o4.xy, sa36, sa42       10 mov.f32 i1.xyzw, sa12.xyzw
 *  3 mad.f32 i0.xy, r2.xx, sa24.xy, sa28.xy       11 mad.f32 i1.xyzw, sa8.xyzw, i0.zzzz, i1.xyzw
 *  4 mad.f32 i0.--z, r2.--x, sa26.--x, sa30.--x   12 mad.f32 i1.xyzw, sa4.xyzw, i0.yyyy, i1.xyzw
 *  5 mov.f32 i1.x, r0.y                           13 mad.f32 o0.xy, sa0.xy, i0.xx, i1.xy
 *  6 mad.f32 i0.xyz, sa20.xyz, i1.xxx, i0.xyz     14 mad.f32 o2.xy, sa2.xy, i0.xx, i1.zw
 *  7 mov.f32 i1.x, r0.x
 * with a WDF after the sample.
 */
static const uint64_t wave_window[] = {
    0xfa44000000000080, 0xf800094000000000, 0x48830282a00c0000, 0xe9833084a0000000,
    0xf920000000000000, 0xf804014000000000, 0xfa44070000000000, 0x08c0012ab0049014,
    0x08a441a5e0841400, 0xe084c600f0008915, 0xf920080000000000, 0x00809980ff00130e,
    0x00800a00ff00134f, 0x38800d0801f40000, 0x18b18b80df01010a, 0x38800d0001f40000,
    0x18b18b80df010108, 0x18e18b80cf118011, 0x40c00dbcffb9860e, 0x18b18f80cf491104,
    0x18b18f80cf451102, 0x18b18181c0011100, 0x18b18181c042d101, 0xfb275000a0200000,
    0xe04ebae4deadc0de,
};

static void test_vertex_paf_wave(void)
{
    /*
     * The rows of SA16..30 map the texel to a model position, which SA0..15
     * transform. Both are identities here, so a vertex lands at the red, green
     * and blue lanes of the texel it reads. The 8x8 F16F16F16F16 texture holds
     * red x, green y, blue 0.5 and alpha 1 at texel (x, y).
     */
    static const uint16_t half[8] = {
        0x0000, 0x3c00, 0x4000, 0x4200, 0x4400, 0x4500, 0x4600, 0x4700,
    };
    static const struct {
        uint32_t sampling;
        float pa[2], lod, red, green;
    } cases[] = {
        /* LINEAR, CLAMP: a texel centre, between four texels and at both edges. */
        { 0x03e01490, { 0.3125f, 0.3125f }, 0.0f, 2.0f, 5.0f },
        { 0x03e01490, { 0.375f, 0.25f }, 0.0f, 2.5f, 5.5f },
        { 0x03e01490, { 0.0f, 1.0f }, 0.0f, 0.0f, 0.0f },
        { 0x03e01490, { 1.0f, 0.0f }, 0.0f, 7.0f, 7.0f },
        /* LINEAR, REPEAT: the edge blends with the opposite edge. */
        { 0x03e01400, { 0.0f, 1.0f }, 0.0f, 3.5f, 3.5f },
        /* POINT, CLAMP. */
        { 0x03e00090, { 0.375f, 0.25f }, 0.0f, 3.0f, 6.0f },
        /* A single level is read at any LOD. */
        { 0x03e01490, { 0.375f, 0.25f }, 2.0f, 2.5f, 5.5f },
        /*
         * Four levels with MIPFILTER (MIPMAPCLAMP 3): an LOD of 0 or less
         * magnifies the top level, whose texels differ from the lower levels'.
         */
        { 0x03e61690, { 0.375f, 0.25f }, 0.0f, 2.5f, 5.5f },
        { 0x03e61690, { 0.375f, 0.25f }, -1.5f, 2.5f, 5.5f },
    };
    /* The wave with the SA12 load moved before the sample, whose WDF discards it. */
    static const uint8_t early_load[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8, 18, 9, 10, 11, 12, 13, 14, 15, 16, 17, 19, 20, 21, 22, 23,
    };
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 }, primary[SGX_USSE_REGISTERS] = { 0 };
    /* The four-level chain's levels start at texels 0, 64, 96 and 112 (8-texel strides). */
    uint8_t memory[120 * 8], texels[85 * 8];
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    SgxVertexTexture texture;
    SgxVertexProgram program;
    SgxVertexOutput out;
    Error *err = NULL;

    for (unsigned n = 0; n < 4; n++) {
        secondary[n * 5] = float_bits(1.0f);
    }
    for (unsigned n = 0; n < 3; n++) {
        secondary[16 + n * 5] = float_bits(1.0f);
    }
    secondary[34] = float_bits(1.0f);
    secondary[37] = 0x7b007007;
    secondary[38] = 0x1000;
    secondary[39] = 0xa0000000;
    secondary[40] = float_bits(1.0f);
    for (unsigned n = 0; n < ARRAY_SIZE(memory) / 8; n++) {
        /* The PBE stores the words A, B, G and R; lower levels hold red and green 9. */
        stw_le_p(memory + n * 8, 0x3c00);
        stw_le_p(memory + n * 8 + 2, 0x3800);
        stw_le_p(memory + n * 8 + 4, n < 64 ? half[n / 8] : 0x4880);
        stw_le_p(memory + n * 8 + 6, n < 64 ? half[n % 8] : 0x4880);
    }
    memcpy(code, wave_window, sizeof(wave_window));
    g_assert_true(sgx_vertex_decode(code, 0x7a, &program, &error_abort));
    g_assert_cmpint(program.texture_state[0], ==, 36);
    g_assert_cmpint(program.texture_state[1], ==, -1);
    /* pa0.x and pa0.y are inputs; the program replaces pa0.y after reading it. */
    g_assert_cmphex(program.primary[0], ==, 3);
    for (size_t n = 0; n < ARRAY_SIZE(cases); n++) {
        secondary[36] = cases[n].sampling;
        g_assert_true(sgx_texture_layout(secondary + 36, &texture.layout, &error_abort));
        sgx_texture_decode(&texture.layout, memory, NULL, texels);
        texture.texels = texels;
        /* The sample replaces its LOD with SA42.x. */
        secondary[42] = float_bits(cases[n].lod);
        primary[0] = float_bits(cases[n].pa[0]);
        primary[1] = float_bits(cases[n].pa[1]);
        g_assert_true(sgx_vertex_run(&program, secondary, primary, &texture, NULL, 1, &out,
                                     &error_abort));
        g_assert_cmpfloat(out.position[0], ==, cases[n].red);
        g_assert_cmpfloat(out.position[1], ==, cases[n].green);
        g_assert_cmpfloat(out.position[2], ==, 0.5f);
        g_assert_cmpfloat(out.position[3], ==, 1.0f);
        g_assert_cmpfloat(out.varying[0], ==, cases[n].pa[0]);
        g_assert_cmpfloat(out.varying[1], ==, 1.0f - cases[n].pa[1]);
    }
    /* The last case left the four-level chain, whose minification is not modelled. */
    secondary[42] = float_bits(0.5f);
    g_assert_false(sgx_vertex_run(&program, secondary, primary, &texture, NULL, 1, &out, &err));
    g_assert_nonnull(strstr(error_get_pretty(err),
                            "vertex texture read at LOD 0.5 of 4 mip levels not modelled"));
    error_free(err);
    g_assert_false(sgx_vertex_run(&program, secondary, primary, NULL, NULL, 1, &out, NULL));
    sgx_vertex_free(&program);

    /* Without its WDF the sample's result is not defined yet. */
    memset(code, 0, sizeof(code));
    memcpy(code, wave_window, 10 * sizeof(uint64_t));
    memcpy(code + 10, wave_window + 11, (ARRAY_SIZE(wave_window) - 11) * sizeof(uint64_t));
    vertex(code, 0x7a, &out,
           "+0x50: 00809980ff00130e: dependent read result in temporary word 2 read before its WDF");

    memset(code, 0, sizeof(code));
    for (size_t n = 0; n < ARRAY_SIZE(early_load); n++) {
        code[n] = wave_window[early_load[n]];
    }
    /* The stale lane is carried through r61 and caught where it reaches o0. */
    vertex(code, 0x7a, &out,
           "+0xa8: 18b18181c0011100: vector reads uninitialized internal lane i1.y");
}

static void test_vertex_colour_program(void)
{
    /*
     * A colour vertex program as libgxm patched it at 0x200: two copied
     * first-phase instructions, the second with END, and a zero word before the
     * PHAS successor at 0x208.
     */
    static const uint64_t captured[] = {
        0xfa44000000000208, 0xf800094000000000, 0x48830282a00c0000, 0xe9833084a0000000,
        0xf920000000000000, 0x40a0018ea0c70202, 0x40a4018ea0850200, 0x0000000000000000,
        0xfa44070000000000, 0x38801d2183080080, 0x40c00d9caf818002, 0x40c00dbcffb9860e,
        0x18b18f80cf491104, 0x18b18f80cf451102, 0x18b18181c0011100, 0x18b18181c042d101,
        0xfb275000a0200000,
    };
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 }, primary[SGX_USSE_REGISTERS] = { 0 };
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    SgxVertexProgram program;
    SgxVertexOutput out;

    memcpy(code, captured, sizeof(captured));
    g_assert_true(sgx_vertex_decode(code, 0x200, &program, &error_abort));
    /* pack.f32.u8.scl o6.xy, pa4.zw and o4.xy, pa4.xy: the colour's bytes over 255. */
    g_assert_cmphex(program.primary[0] & 0x10, ==, 0x10);
    primary[4] = 0xff800033;
    secondary[0] = secondary[5] = secondary[10] = secondary[15] = float_bits(1.0f);
    g_assert_true(sgx_vertex_run(&program, secondary, primary, NULL, NULL, 1, &out,
                                 &error_abort));
    g_assert_cmpfloat(out.varying[0], ==, 0x33 / 255.0f);
    g_assert_cmpfloat(out.varying[1], ==, 0.0f);
    g_assert_cmpfloat(out.varying[2], ==, 0x80 / 255.0f);
    g_assert_cmpfloat(out.varying[3], ==, 1.0f);
    sgx_vertex_free(&program);
}

/*
 * A game's fragment programs pack F16 values into normalised signed and
 * offset bytes: pack.s8.f16.scl pa1.xy, pa2.xy (40810a4ea0250100) and the
 * same instruction with destination format O8.
 */
static void test_vec_pack_norm8(void)
{
    static const struct {
        uint64_t insn;
        uint32_t expect;
    } packs[] = {
        /* 0.5 -> round(63.5) = 64, -1 -> -127; bytes 2 and 3 kept. */
        { 0x40810a4ea0250100, 0xaabb8140 },
        /* O8: (0.5 + 1) * 127.5 = 191.25 -> 191, -1 -> 0. */
        { 0x40810a8ea0250100, 0xaabb00bf },
    };

    for (size_t n = 0; n < ARRAY_SIZE(packs); n++) {
        uint32_t temp[124] = { 0 }, output[SGX_USSE_REGISTERS] = { 0 };
        uint32_t primary[SGX_USSE_REGISTERS] = { 0 }, secondary[SGX_USSE_REGISTERS] = { 0 };
        uint32_t internal[16] = { 0 };
        SgxVecRegisters regs = {
            .bank = { temp, output, primary, secondary },
            .words = { ARRAY_SIZE(temp), SGX_USSE_REGISTERS, SGX_USSE_REGISTERS,
                       SGX_USSE_REGISTERS },
            .internal = internal,
        };
        SgxVecInsn vec[SGX_VEC_OPS];

        primary[1] = 0xaabbccdd;
        primary[2] = 0xbc003800;        /* F16 0.5, then -1.0 */
        g_assert_cmpuint(sgx_vec_decode(packs[n].insn, vec, &error_abort), ==, 1);
        g_assert_cmpuint(vec->dest.norm8, ==, n ? SGX_VEC_NORM8_O8 : SGX_VEC_NORM8_S8);
        g_assert_cmpuint(vec->mask, ==, 3);
        g_assert_true(sgx_vec_execute(vec, 1, &regs, &error_abort));
        g_assert_cmphex(primary[1], ==, packs[n].expect);
    }
}

static void test_vec_unpack_u8_unscaled(void)
{
    uint32_t temp[124] = { 0 }, output[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 }, secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t internal[16] = { 0 };
    SgxVecRegisters regs = {
        .bank = { temp, output, primary, secondary },
        .words = { ARRAY_SIZE(temp), SGX_USSE_REGISTERS, SGX_USSE_REGISTERS,
                   SGX_USSE_REGISTERS },
        .internal = internal,
    };
    SgxVecInsn vec[SGX_VEC_OPS];

    temp[6] = 0x80ff4000;
    temp[12] = 0x5a5a000c;
    temp[13] = 0x5a5a000d;
    g_assert_cmpuint(sgx_vec_decode(0x4000018c019a8301, vec, &error_abort), ==, 1);
    g_assert_cmpuint(vec->mask, ==, 1);
    g_assert_true(sgx_vec_execute(vec, 1, &regs, &error_abort));
    g_assert_cmphex(temp[12], ==, float_bits(64.0f));
    g_assert_cmphex(temp[13], ==, 0x5a5a000d);
}

/*
 * Unscaled U8, S8 and S16 to F32 under mask x: the DevKit's words on its registers
 * r4 = bytes ff 01 7f 80 and r6 r7 = halves 7fff 8000 0003 fffe, r2 and r3 preset to the
 * sentinel. r3 kept it in every case. A form with skip-invalid and attribute banks decodes too.
 */
static void test_vec_unpack_signed(void)
{
    static const struct {
        uint64_t insn;
        float expect;
    } cases[] = {
        { 0x4000018400598200, 255.0f }, { 0x4000018400598201, 1.0f },
        { 0x4000018400598202, 127.0f }, { 0x4000018400598203, 128.0f },
        { 0x4000038400598200, -1.0f }, { 0x4000038400598201, 1.0f },
        { 0x4000038400598202, 127.0f }, { 0x4000038400598203, -128.0f },
        { 0x4000098400598300, 32767.0f }, { 0x4000098400598301, -32768.0f },
        { 0x4000098400598380, 3.0f }, { 0x4000098400598381, -2.0f },
    };
    SgxVecInsn vec[SGX_VEC_OPS];

    for (size_t n = 0; n < ARRAY_SIZE(cases); n++) {
        uint32_t temp[124] = { 0 }, output[SGX_USSE_REGISTERS] = { 0 };
        uint32_t primary[SGX_USSE_REGISTERS] = { 0 }, secondary[SGX_USSE_REGISTERS] = { 0 };
        uint32_t internal[16] = { 0 };
        SgxVecRegisters regs = {
            .bank = { temp, output, primary, secondary },
            .words = { ARRAY_SIZE(temp), SGX_USSE_REGISTERS, SGX_USSE_REGISTERS,
                       SGX_USSE_REGISTERS },
            .internal = internal,
        };

        temp[2] = temp[3] = 0x5a5a5a5a;
        temp[4] = 0x807f01ff;
        temp[6] = 0x80007fff;
        temp[7] = 0xfffe0003;
        g_assert_cmpuint(sgx_vec_decode(cases[n].insn, vec, &error_abort), ==, 1);
        g_assert_cmpuint(vec->mask, ==, 1);
        g_assert_true(sgx_vec_execute(vec, 1, &regs, &error_abort));
        g_assert_cmphex(temp[2], ==, float_bits(cases[n].expect));
        g_assert_cmphex(temp[3], ==, 0x5a5a5a5a);
    }
    g_assert_cmpuint(sgx_vec_decode(0x4080038680998600, vec, &error_abort), ==, 1);
    g_assert_cmpuint(vec->src[0].integer, ==, SGX_VEC_INTEGER_S8);
    g_assert_cmpuint(sgx_vec_decode(0x4080018680998600, vec, &error_abort), ==, 1);
    g_assert_true(vec->src[0].u8_unscaled);
    /* Scaled S8 and an S8 mask xy are not measured and fail closed. */
    g_assert_cmpuint(sgx_vec_decode(0x40000384005d8200, vec, NULL), ==, 0);
    g_assert_cmpuint(sgx_vec_decode(0x4000038c00598200, vec, NULL), ==, 0);
}

/*
 * psp2cgc's float4 query program's VTSTMSK (7881caa29013800c, NUMMASK, pa0.x - sp12.x > 0)
 * with source 2 moved to sa24 (bank 3, no extension): 1.0 or 0.0 to pa0 alone.
 */
static void test_vec_testmask(void)
{
    uint32_t temp[124] = { 0 }, output[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 }, secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t internal[16] = { 0 };
    SgxVecRegisters regs = {
        .bank = { temp, output, primary, secondary },
        .words = { ARRAY_SIZE(temp), SGX_USSE_REGISTERS, SGX_USSE_REGISTERS,
                   SGX_USSE_REGISTERS },
        .internal = internal,
    };
    const uint64_t insn = 0x7880caa2b013800cull;

    primary[0] = float_bits(1.0f);
    primary[1] = 0x5a5a5a5a;
    secondary[24] = float_bits(0.5f);
    g_assert_true(sgx_vec_testmask(insn, &regs, &error_abort));
    g_assert_cmphex(primary[0], ==, float_bits(1.0f));
    g_assert_cmphex(primary[1], ==, 0x5a5a5a5a);
    secondary[24] = float_bits(1.0f);
    g_assert_true(sgx_vec_testmask(insn, &regs, &error_abort));
    g_assert_cmphex(primary[0], ==, float_bits(0.0f));
    g_assert_cmphex(primary[1], ==, 0x5a5a5a5a);
}

/*
 * The DevKit's raw VPCK, pack.s16 and F16 non-MAD words: each word run on the
 * test's registers, the destination preset to the sentinel 0x5a5a5a5a, against the
 * word the DevKit stored.
 */
static void test_vec_devkit_microtests(void)
{
    static const struct {
        uint64_t insn;
        unsigned dest;
        uint32_t expect[2];
        bool second;            /* dest + 1 is checked too */
    } cases[] = {
        /* vpck_u8 */
        { 0x40000c3c005d850c, 2, { 0xff40bf80 } },
        { 0x40200c3c005d850c, 2, { 0xff40bf80 } },
        { 0x40000c3c005d8710, 2, { 0x018000ff } },
        { 0x40000c3c005d8914, 2, { 0x0000ff00 } },
        { 0x40000c3c00598b18, 2, { 0xc803c803 } },
        { 0x40200c3c00598b18, 2, { 0xc803c803 } },
        { 0x40000c0c005d850c, 2, { 0x5a5abf80 } },
        { 0x40000c14005d850c, 2, { 0x5a405a80 } },
        { 0x40000d7c00598d1c, 2, { 0x7bff2e66, 0xc1000000 }, true },
        { 0x40010d0420400200, 2, { 0x5a5a0003 } },
        { 0x40010d0420400201, 2, { 0x5a5afffe } },
        { 0x40010d0420400300, 2, { 0x5a5a7fff } },
        { 0x40010d0420400301, 2, { 0x5a5a8000 } },
        { 0x40010d0420403c00, 2, { 0x5a5a0003 } },
        /* f16nmad: r4 r5 = 1 2 3 0.5, r6 r7 = 2 2 2 2 as F16 pairs */
        { 0x1024478401040083, 8, { 0x44004000, 0x3c004600 }, true },
        { 0x1024478401041083, 8, { 0x44004200, 0x41004500 }, true },
        { 0x1024478401045083, 8, { 0x40003c00, 0x38004000 }, true },
        { 0x1024478401046083, 8, { 0x40004000, 0x40004200 }, true },
        { 0x1024408401040083, 8, { 0x5a5a4000, 0x5a5a5a5a }, true },
        { 0x1024430401040083, 8, { 0x44005a5a, 0x5a5a4600 }, true },
        { 0x0824418401040083, 8, { 0x40807c1e, 0x38808221 }, true },
    };
    static const float sets[] = {
        0.5f, 0.75f, 0.25f, 1.0f,
        2.0f, -1.0f, 0x1.000002p-1f, 1.0f / 255,
        NAN, INFINITY, -INFINITY, -0.0f,
        3.0f, 200.0f, 7.0f, 300.0f,
        0.1f, 65504.0f * 4, 1e-8f, -2.5f,
    };
    Error *err = NULL;
    unsigned failed = 0;

    for (size_t n = 0; n < ARRAY_SIZE(cases); n++) {
        uint32_t temp[124] = { 0 }, output[SGX_USSE_REGISTERS] = { 0 };
        uint32_t primary[SGX_USSE_REGISTERS] = { 0 }, secondary[SGX_USSE_REGISTERS] = { 0 };
        uint32_t internal[16] = { 0 };
        SgxVecRegisters regs = {
            .bank = { temp, output, primary, secondary },
            .words = { ARRAY_SIZE(temp), SGX_USSE_REGISTERS, SGX_USSE_REGISTERS,
                       SGX_USSE_REGISTERS },
            .internal = internal,
        };
        SgxVecInsn vec[SGX_VEC_OPS];
        const bool nmad = (cases[n].insn >> 59) != 8;

        for (size_t k = 0; k < ARRAY_SIZE(sets); k++) {
            temp[10 + k] = float_bits(sets[k]);
        }
        if (nmad) {
            temp[4] = 0x40003c00;       /* 1, 2 */
            temp[5] = 0x38004200;       /* 3, 0.5 */
            temp[6] = temp[7] = 0x40004000;
        } else {
            temp[4] = float_bits(3.0f);
            temp[5] = float_bits(-2.0f);
            temp[6] = float_bits(40000.0f);
            temp[7] = float_bits(-40000.0f);
        }
        internal[0] = float_bits(3.0f);
        temp[cases[n].dest] = temp[cases[n].dest + 1] = 0x5a5a5a5a;
        if (sgx_vec_decode(cases[n].insn, vec, &err) != 1 ||
            !sgx_vec_execute(vec, 1, &regs, &err)) {
            printf("# %016" PRIx64 ": %s\n", cases[n].insn,
                   err ? error_get_pretty(err) : "not one operation");
            error_free(err);
            err = NULL;
            failed++;
            continue;
        }
        if (temp[cases[n].dest] != cases[n].expect[0] ||
            (cases[n].second && temp[cases[n].dest + 1] != cases[n].expect[1])) {
            printf("# %016" PRIx64 ": %08x %08x, the DevKit %08x %08x\n", cases[n].insn,
                   temp[cases[n].dest], temp[cases[n].dest + 1], cases[n].expect[0],
                   cases[n].expect[1]);
            failed++;
        }
        /* The planned forms, one instance and four, write the same words. */
        {
            uint32_t temp4[124 * 4], output4[SGX_USSE_REGISTERS * 4] = { 0 };
            uint32_t primary4[SGX_USSE_REGISTERS * 4] = { 0 }, internal4[16 * 4];
            uint32_t *const run4[5] = { temp4, output4, primary4, NULL, internal4 };
            SgxVecPlan plan;

            for (unsigned w = 0; w < 124; w++) {
                for (unsigned k = 0; k < 4; k++) {
                    temp4[w * 4 + k] = w == cases[n].dest || w == cases[n].dest + 1 ?
                                       0x5a5a5a5a : temp[w];
                }
            }
            for (unsigned w = 0; w < 16 * 4; w++) {
                internal4[w] = w < 4 ? float_bits(3.0f) : 0;
            }
            if (nmad) {
                for (unsigned k = 0; k < 4; k++) {
                    temp4[4 * 4 + k] = 0x40003c00;
                    temp4[5 * 4 + k] = 0x38004200;
                    temp4[6 * 4 + k] = temp4[7 * 4 + k] = 0x40004000;
                }
            }
            g_assert_true(sgx_vec_plan(vec, 1, regs.words, &plan));
            sgx_vec_run4(&plan, run4, secondary, 0xf);
            for (unsigned k = 0; k < 4; k++) {
                if (temp4[cases[n].dest * 4 + k] != cases[n].expect[0] ||
                    (cases[n].second &&
                     temp4[(cases[n].dest + 1) * 4 + k] != cases[n].expect[1])) {
                    printf("# %016" PRIx64 " run4 instance %u: %08x %08x\n", cases[n].insn, k,
                           temp4[cases[n].dest * 4 + k], temp4[(cases[n].dest + 1) * 4 + k]);
                    failed++;
                    break;
                }
            }
        }
    }
    g_assert_cmpuint(failed, ==, 0);
}

static void test_vertex_word_copy(void)
{
    /* or.u32 o0.x, pa0.x, 0x0; or.u32 o1.x, pa1.x, 0x0 */
    static const uint64_t copies[] = {
        0x50c10009a0000000, 0x50c10009a0200080, 0xfb275000a0200000,
    };
    /* or.u32 i2.x, sa113.x, 0x0; or.u32 o0.x, i2.x, 0x0; or.u32 o1.x, pa1.x, 0x0 */
    static const uint64_t internal[] = {
        0x50c10008efc03880, 0x50c1000920003f00, 0x50c10009a0200080, 0xfb275000a0200000,
    };
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 }, primary[SGX_USSE_REGISTERS] = { 0 };
    uint64_t code[SGX_USSE_WINDOW];
    SgxVertexProgram program;
    SgxVertexOutput out;

    window(code, copies, ARRAY_SIZE(copies), NULL, 0, NULL, 0);
    g_assert_true(sgx_vertex_decode(code, 0, &program, &error_abort));
    g_assert_cmphex(program.primary[0], ==, 3);
    primary[0] = float_bits(-2.5f);
    primary[1] = float_bits(0.75f);
    g_assert_true(sgx_vertex_run(&program, secondary, primary, NULL, NULL, 1, &out,
                                 &error_abort));
    g_assert_cmpfloat(out.position[0], ==, -2.5f);
    g_assert_cmpfloat(out.position[1], ==, 0.75f);
    g_assert_cmpfloat(out.position[2], ==, 0.0f);
    g_assert_cmpfloat(out.position[3], ==, 1.0f);
    sgx_vertex_free(&program);

    code[0] = 0x50c1000920000000;       /* or.u32 o0.x, r0.x, 0x0 */
    vertex(code, 0, &out,
           "+0x0: 50c1000920000000: vector reads uninitialized temporary word 0");

    /*
     * InitialSetup's or.u32 i2.x, sa113.x, 0x0 (50c10008efc03880): undoubled
     * temporary numbers from 124 name FPINTERNAL. or.u32 o0.x, i2.x, 0x0 moves
     * the copy on.
     */
    window(code, internal, ARRAY_SIZE(internal), NULL, 0, NULL, 0);
    g_assert_true(sgx_vertex_decode(code, 0, &program, &error_abort));
    g_assert_cmphex(program.primary[0], ==, 2);
    secondary[113] = float_bits(1.5f);
    g_assert_true(sgx_vertex_run(&program, secondary, primary, NULL, NULL, 1, &out,
                                 &error_abort));
    g_assert_cmpfloat(out.position[0], ==, 1.5f);
    g_assert_cmpfloat(out.position[1], ==, 0.75f);
    sgx_vertex_free(&program);

    code[0] = 0x50c1000920003f00;       /* or.u32 o0.x, i2.x, 0x0 */
    vertex(code, 0, &out,
           "+0x0: 50c1000920003f00: vector reads uninitialized internal lane i2.x");
}

/*
 * The vertex program of the GXP at libpaf.elf offset 0x2e4cb8 (Sony: 4 PAs,
 * 10 temps, one dependent texture read), live at entry 0xa2 with the SA words
 * it ran with. Sony lists the VBW word at +0x108 as "or.u32 o1.x, pa1.x, 0x0";
 * the next instruction, "add.f32 r6.xy, -o0.yx, sa106.xx", reads the copy as
 * the F32 o0.y.
 */
static const uint64_t ripple_window[] = {
    0xfa440000000000a8, 0xf800094000000000, 0x48830282a00c0000, 0xe9833084a0000000,
    0xf920000000000000, 0xf804014000000000, 0xfa44070000000000, 0x08c44189e0228c40,
    0xe0c4c600f0401597, 0x08841880ef248240, 0x08a408843f045f35, 0x08a508841f446f00,
    0x18e188801f01803d, 0x20c02800d00804e1, 0x008008a0cf000c7d, 0x18a18094cf1d0035,
    0x18a18094c11d0035, 0xf920080000000000, 0x08a418a4ff041599, 0x00800880bf03c016,
    0x00802880ff03cd34, 0x08a408840f042f3c, 0x00800880ff53ccf3, 0x18e188801f81803d,
    0x00800880ff13ecb2, 0x008028883f03cfb1, 0x008028803f03cfb4, 0x18e188801f41803c,
    0x00802880ff03ec2f, 0x008008883f03cfaf, 0x008008803f03cfb5, 0x38800d0003f80f40,
    0x18818881203dc03d, 0x50c10009a0200080, 0x088009a070c09035, 0x188188802f3dc03c,
    0x08800880bf40102e, 0x008028a03f43df6d, 0x30800a000fa03e81, 0x308008000fa03e81,
    0x08c008a8cf5086bd, 0x008008803f83d0d9, 0x08a408a4ff44166d, 0x18b188809f402040,
    0x00802880ff43dd34, 0x08a408840f442f7d, 0x00800880ff93dcf3, 0x18e188822001803e,
    0x00800884ff500cb2, 0x00802888bf43d031, 0x00802880bf43d034, 0x18e188802f81803d,
    0x00802884ff400c2f, 0x00800888bf43d02f, 0x00800880b003d035, 0x20c0240210142980,
    0x188188801f7dc03e, 0x18a18894cf5d1035, 0x008009002f400f80, 0x2081341110161081,
    0x08a40b84cf840401, 0x18b18b80df412112, 0x38800d0001f80080, 0x18b18b80ef411114,
    0x18e18b801f518003, 0x40c00d9cffc18e1e, 0x20800090e01497a9, 0x40c00d9cff818c1a,
    0x38800d2043f40000, 0x18b18bc01f01213c, 0x18b18b80df05010a, 0x00809181c004323c,
    0x00804881c044327c, 0x40c00d9cffa19b38, 0x08a449a57084101d, 0x08c008a970c4105e,
    0x08a418a4ff041a28, 0x2084c012501c1380, 0x00802880ef100a40, 0x18e188808f018000,
    0x008008a4cf000a3c, 0x08a408843f045f35, 0x08a5088410846f00, 0x0880088000c00082,
    0x40c00d9cff81a64e, 0x18a18b94cf9d011f, 0x18b18b80ef110060, 0x08a40b847f840018,
    0x0880088000400104, 0x088008c23000002a, 0x08a40886b0045035, 0x08a5088690046000,
    0x008008a0a0001000, 0x188188821011a23d, 0x30800a0280000001, 0x18e1898190118000,
    0x08800881204d0f40, 0x40c00d9c5fa18206, 0x188188801f51a23d, 0x30800a000fa03e81,
    0x18e18b805f418102, 0x188188805f51a200, 0x08a508841f446f40, 0x30800c000fa03e81,
    0x18e18880df418062, 0x30800e000fa03e81, 0x18e18880df418023, 0x18b18981d0010121,
    0x18b18881d0408022, 0x0880088200000083, 0x08840880cf648c03, 0x008008a4cf400c7d,
    0x18a18b94cf1d0124, 0x008099811083df00, 0x0080088110e3df01, 0x0080092100c04004,
    0x40c00dbcff99860e, 0x18b18f80ef090104, 0x18b18f80ef050102, 0x18b18181e0010100,
    0x18b18181e042c101, 0xfb275000a0200000, 0xe04eb3d8deadc0de,
};

static const uint32_t ripple_secondary[] = {
    0x4016c64a, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x40850950,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0xbf8295fb, 0xbf800000,
    0x00000000, 0x00000000, 0x446de88b, 0x448d59e4, 0x40ac0dd3, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x4105d1df, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x4105d1df, 0x00000000, 0x00000000, 0x00000000,
    0x4010be59, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x3f1d081c, 0xbf4a2e46, 0x00000000, 0x00000000, 0x3f4a2e46,
    0x3f1d081c, 0x00000000, 0x39c282c7, 0xbc1abf34, 0xc0233f85, 0x3f800000,
    0x43fa0000, 0x00000000, 0x3e490fb6, 0x3f55f267, 0x3e13825e, 0x3f060a85,
    0x00000000, 0x00000000, 0x4010be59, 0x00000000, 0xc1091d1e, 0xc1f5d057,
    0x41c3eca7, 0x00000000, 0x3f3b6da8, 0x3f49248d, 0x3f500000, 0x3cdb6c37,
    0x3d5b6912, 0x3d36d86f, 0x3f56db62, 0x41ac83c9, 0x3d1248d8, 0x00000000,
    0x3ef6db51, 0x3f449247, 0x3f66db62, 0x00000000, 0x3f39248d, 0x3f49248d,
    0x3f62491b, 0x00000000, 0x3ec90fd8, 0x3f7a9164, 0x3b357deb, 0x3d52c7b9,
    0x3cacaff7, 0x00000000, 0x03e01400, 0x6c03f03f, 0x6125f900, 0x80000000,
    0x3fc90fdb, 0x3e800000, 0xbf000000, 0x40490fdb, 0x3e000000, 0x3b2aaaab,
    0xb7b60b61, 0x40400000, 0x40000000, 0x3caaaaab, 0x39888889, 0xb5d00d01,
    0xc0490fdb, 0x40c90fdb, 0x3e22f983, 0x3f000000, 0x3f800000,
};

static void test_vertex_paf_ripple(void)
{
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 }, primary[SGX_USSE_REGISTERS] = { 0 };
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    g_autofree uint8_t *memory = NULL;
    g_autofree uint8_t *texels = NULL;
    SgxVertexTexture texture;
    SgxVertexProgram program;
    SgxVertexOutput out;

    memcpy(code, ripple_window, sizeof(ripple_window));
    memcpy(secondary, ripple_secondary, sizeof(ripple_secondary));
    g_assert_true(sgx_vertex_decode(code, 0xa2, &program, &error_abort));
    g_assert_cmpint(program.texture_state[0], ==, 86);
    g_assert_cmpint(program.texture_state[1], ==, -1);
    /* pa0.x and pa0.y (pa1.x) are inputs; the program reuses pa0.x as a temporary. */
    g_assert_cmphex(program.primary[0], ==, 3);
    g_assert_true(program.position_w);
    g_assert_true(sgx_texture_layout(secondary + 86, &texture.layout, &error_abort));
    memory = g_malloc0(texture.layout.index_bytes);
    texels = g_malloc0((size_t)texture.layout.width * texture.layout.height * 8);
    sgx_texture_decode(&texture.layout, memory, NULL, texels);
    texture.texels = texels;
    primary[0] = float_bits(0.25f);
    primary[1] = float_bits(0.5f);
    g_assert_true(sgx_vertex_run(&program, secondary, primary, &texture, NULL, 1, &out,
                                 &error_abort));
    for (unsigned k = 0; k < 4; k++) {
        g_assert_true(isfinite(out.position[k]));
    }
    sgx_vertex_free(&program);
}

/*
 * InitialSetup's iris vertex task (the GXP at initialsetup.elf offset 0x8e85c): the
 * patcher's prefix with a per-instance PHAS, the GXP's 130 instructions, and the
 * live SA image after its secondary program loaded sa31..33 through sa74.
 */
static const uint64_t initialsetup_primary[] = {
        0xfa44070000000000, 0x08c000a9b0909026, 0x08801101b080002f, 0x08a5018450040096,
        0x00a10181d0000bcc, 0x08a4498450042000, 0x00a229807f40062e, 0x18e189801051813d,
        0x00a02981f0001bad, 0x00a019817000102d, 0x00a119815000101d, 0x00a039817000102c,
        0x00a119805f00100c, 0x20803510d01610a6, 0x00a02981f0001aa9, 0x00a0198170001029,
        0x00a0398170001028, 0x00a019807f801028, 0x38800d2003f00000, 0x18b18e002f201201,
        0x08a48f840f440f00, 0x00a099810000003d, 0x08a519a45f841001, 0x18b18981006ed100,
        0x38800d0901000f80, 0x38800d0942000040, 0x08a00a805f088001, 0x20845000cfcd0908,
        0x18e18b80cf518018, 0x18b18b80cf85210a, 0x18b18b80cf09210c, 0x40c00d9cffc18e1e,
        0x18b18b80df89210c, 0x18b18b80df85210a, 0x18b18981d0c12108, 0x18b18881d100a009,
        0x40c00d9cffc2cf21, 0x18a18bc44f9d2103, 0x20842501d0150ba3, 0x30800a0140000001,
        0x2084c11051141383, 0x188189011011a23d, 0x30800a0940000002, 0x18e18b805f518040,
        0x38800d1001240f00, 0x188188c00f11a23d, 0x18e18880cf01806f, 0x18b189d000411108,
        0x18b188d000809009, 0x188188801f11a208, 0x18a18894cf1d0026, 0x30800c4100003e02,
        0x40c00d8c0f800184, 0x188188800f3e4081, 0x2080001140b86380, 0x3080080840600101,
        0x00800884ff54025b, 0x08a408843f445f66, 0x08a5088510446f40, 0x0880088151400041,
        0x08a4198570c400d8, 0x08c0188870040118, 0x48c9c91110038080, 0x2084210010b400fc,
        0x38800d1001180f00, 0x2080650040ae1b80, 0x188188800f11a208, 0x00800080ff03cb2c,
        0x18e188800101803c, 0x08801080df0005c0, 0x30800e0000603e02, 0x088008805f400045,
        0x08840080df2489c5, 0x18b180c0d1c0006f, 0x08a40185d1840003, 0x08c00189d1c40043,
        0x08a41185d1040083, 0x08c01989d14400c3, 0x08801080df000580, 0x3080060000003e02,
        0xf900004000000009, 0x08c008b900109043, 0x308008004fa00001, 0x088018c00f0010c1,
        0x18e188800f41803d, 0x18e18880df01802b, 0x008020803f03cf6a, 0x008020813043df26,
        0xf800004000000008, 0x08a418e5000410c1, 0x088018c00f0010c1, 0x308008000f803e01,
        0x18e188804f418000, 0x18e18880df01802b, 0x008020803f03cf6a, 0x008000813043df27,
        0x088118a150000041, 0x38c04d0051f03001, 0x38800d0004f40000, 0x40c00dbcffd9860e,
        0x18b18f80df492104, 0x08a44f844f44113d, 0x18a18985401d1106, 0x08804181104d1f47,
        0x0880018100c1007c, 0x08a41184504400c2, 0x3880050242000080, 0x40800d8da0830000,
        0x00a10981d0c01bcc, 0x08a40f84ff0407d2, 0x18e1818101118004, 0x08800981014d0f04,
        0x08a41b840f040142, 0x188188800f11a208, 0x08a508841f046f00, 0x30800c000f803e01,
        0x18e18880cf018013, 0x30800e000f803e01, 0x18e18880cf818052, 0x08840902f0248951,
        0x008008a0ff043514, 0x18a188840f5c0043, 0x008008a0ff040659, 0x18a188840f1c0040,
        0x18e18880cf01801a, 0x18e1888000018007, 0x40c00d8d01830000, 0x0880008131cc0f55,
        0x08c0010981c6003e, 0xfb275000a0200000,
};

static const uint32_t initialsetup_secondary[] = {
        0x4016c64a, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x40850950,
        0x00000000, 0x00000000, 0x00000000, 0x00000000, 0xbf8295fb, 0xbf800000,
        0x00000000, 0x00000000, 0x446de88b, 0x448d59e4, 0x3f800000, 0x00000000,
        0x00000000, 0x3fdb8a2c, 0x00000000, 0x3f800000, 0x00000000, 0x00000000,
        0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f1fffff, 0x3deeeeee,
        0xbe8ad063, 0x40d4df2f, 0x415072ea, 0x40305952, 0x4156db6b, 0x3f800000,
        0x3f800000, 0x3f005f4a, 0x4136db6b, 0x00000000, 0x00000000, 0x3cfdc9c5,
        0x3fd57c35, 0x00000000, 0x3f266ba4, 0x00000000, 0x3f9e9e1b, 0x00000000,
        0x3edd2f1a, 0x43fa0000, 0x00000000, 0x3c8522ea, 0x3f0b24c8, 0x3ed57c0b,
        0xbf371457, 0x3e4ccccd, 0x3e52491b, 0x3f800000, 0x00000000, 0x00000000,
        0x00000000, 0x00000000, 0x3e8db6c3, 0x3ea9248d, 0x3f1db6d4, 0x3f800000,
        0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000,
        0x448d59e4, 0x3f800000, 0x70233a0c, 0x3e000000, 0x3f800000, 0x4016cbe4,
        0x3f490fdb, 0x40400000, 0xbe000000, 0x3b2aaaab, 0xb7b60b61, 0x33d00d01,
        0xaf93f27e, 0xbf7b50b1, 0x3e4902de, 0x42200000, 0x3f000000, 0xbcaaaaab,
        0xb5d00d01, 0x31b8ef1d, 0xad57322b, 0xc0490fdb, 0x3e22f983, 0x40000000,
        0xb7b60b61, 0x40400000, 0x40000000, 0x3caaaaab, 0x39888889, 0xb5d00d01,
        0xc0490fdb, 0x40c90fdb, 0x3e22f983, 0x3f000000, 0x3f800000,
};

static void test_vertex_initialsetup_iris(void)
{
    static const uint64_t prefix[] = {
        0xfa44200000000172, 0xf800094000000000, 0x48830282a00c0000, 0xe9833084a0000000,
        0xf920000000000000, 0xf804014000000000,
    };
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 }, primary[SGX_USSE_REGISTERS] = { 0 };
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    SgxVertexProgram program;
    SgxVertexOutput out;

    g_assert_cmpuint(ARRAY_SIZE(prefix) + ARRAY_SIZE(initialsetup_primary), <=, SGX_USSE_WINDOW);
    memcpy(code, prefix, sizeof(prefix));
    memcpy(code + ARRAY_SIZE(prefix), initialsetup_primary, sizeof(initialsetup_primary));
    memcpy(secondary, initialsetup_secondary, sizeof(initialsetup_secondary));
    g_assert_true(sgx_vertex_decode(code, 0x16c, &program, &error_abort));
    /* vin.uv's x and y are the only inputs. */
    g_assert_cmphex(program.primary[0], ==, 3);
    primary[0] = float_bits(0.25f);
    primary[1] = float_bits(0.125f);
    g_assert_true(sgx_vertex_run(&program, secondary, primary, NULL, NULL, 1, &out, &error_abort));
    for (unsigned k = 0; k < 4; k++) {
        g_assert_true(isfinite(out.position[k]));
    }
    /*
     * GXP vertex outputs 0x10001000 with TEXSIZE 0x1ff: TEXCOORD0 in o4..o7 starts
     * with vin.uv, V flipped, and TEXCOORD1 and TEXCOORD2 follow in o8..o15.
     */
    g_assert_cmpfloat(out.varying[0], ==, 0.25f);
    g_assert_cmpfloat(out.varying[1], ==, 0.875f);
    for (unsigned k = 0; k < 12; k++) {
        g_assert_true(isfinite(out.varying[k]));
    }
    sgx_vertex_free(&program);
}

static void test_vertex_branches(void)
{
    /*
     * InitialSetup's test word in an authored per-instance program:
     *     mov.f32 r2.xy, pa0.xy
     *     cmp.ge.f32 p0, r2.y, {0}
     *     p0 br #3
     *     mov.f32 o0.xy, {1, 1}
     *     br #5
     * #3: mov.f32 o0.xy, {2, 4}
     * #5: emitvtx
     */
    static const uint64_t body[] = {
        0x3880052083040000, 0x48c9c91110038080, 0xf900004000000003, 0x38820521430000c0,
        0xf800004000000002, 0x3882052143000100, 0xfb275000a0200000,
    };
    static const float y[] = { -1.0f, 0.0f, -0.0f, 3.0f };
    uint64_t code[SGX_USSE_WINDOW], prefix[ARRAY_SIZE(vertex_prefix)], changed[ARRAY_SIZE(body)];
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[ARRAY_SIZE(y) * SGX_USSE_REGISTERS] = { 0 };
    SgxVertexOutput out[ARRAY_SIZE(y)];
    SgxVertexProgram program;

    memcpy(prefix, vertex_prefix, sizeof(prefix));
    prefix[0] |= UINT64_C(1) << 45;
    window(code, prefix, ARRAY_SIZE(prefix), body, ARRAY_SIZE(body), NULL, 0);
    g_assert_true(sgx_vertex_decode(code, 0, &program, &error_abort));
    g_assert_cmphex(program.primary[0], ==, 3);
    for (size_t n = 0; n < ARRAY_SIZE(y); n++) {
        primary[n * SGX_USSE_REGISTERS] = float_bits(0.5f);
        primary[n * SGX_USSE_REGISTERS + 1] = float_bits(y[n]);
    }
    g_assert_true(sgx_vertex_run(&program, secondary, primary, NULL, NULL, ARRAY_SIZE(y), out,
                                 &error_abort));
    sgx_vertex_free(&program);
    /* Each vertex branches on its own p0; the zero test passes -0. */
    g_assert_cmpfloat(out[0].position[0], ==, 1.0f);
    g_assert_cmpfloat(out[0].position[1], ==, 1.0f);
    for (size_t n = 1; n < ARRAY_SIZE(y); n++) {
        g_assert_cmpfloat(out[n].position[0], ==, 2.0f);
        g_assert_cmpfloat(out[n].position[1], ==, 4.0f);
    }

    window(code, vertex_prefix, ARRAY_SIZE(vertex_prefix), body, ARRAY_SIZE(body), NULL, 0);
    vertex(code, 0, &out[0], "branch in a parallel phase");
    /* o0.y written on only one path into the emission. */
    memcpy(changed, body, sizeof(changed));
    changed[5] = 0x3882052141000100;
    window(code, prefix, ARRAY_SIZE(prefix), changed, ARRAY_SIZE(changed), NULL, 0);
    vertex(code, 0, &out[0], "position is initialized");
    memcpy(changed, body, sizeof(changed));
    changed[1] = 0xf800094000000000;
    window(code, prefix, ARRAY_SIZE(prefix), changed, ARRAY_SIZE(changed), NULL, 0);
    vertex(code, 0, &out[0], "unwritten predicate p0");
    memcpy(changed, body, sizeof(changed));
    changed[2] = 0xf9000040000fffff;
    window(code, prefix, ARRAY_SIZE(prefix), changed, ARRAY_SIZE(changed), NULL, 0);
    vertex(code, 0, &out[0], "branch by -1 instructions");
    memcpy(changed, body, sizeof(changed));
    changed[2] = 0xf800004000000004;
    window(code, prefix, ARRAY_SIZE(prefix), changed, ARRAY_SIZE(changed), NULL, 0);
    vertex(code, 0, &out[0], "unreachable");
}

/*
 * A predicated move, as a game's culling vertex program writes its results
 * under !p0 after a VTST:
 *     mov.f32 o0.xy, {1, 1}
 *     mov.f32 r2.xy, pa0.xy
 *     cmp.ge.f32 p0, r2.y, {0}
 *     (!)p0 mov.f32 o0.xy, {2, 4}
 *     emitvtx
 */
static void test_vertex_predicated_move(void)
{
    static const float y[] = { -1.0f, 3.0f };
    uint64_t body[] = {
        0x38820521430000c0, 0x3880052083040000, 0x48c9c91110038080, 0x3982052143000100,
        0xfb275000a0200000,
    };
    uint64_t code[SGX_USSE_WINDOW], prefix[ARRAY_SIZE(vertex_prefix)];
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[ARRAY_SIZE(y) * SGX_USSE_REGISTERS] = { 0 };
    SgxVertexOutput out[ARRAY_SIZE(y)];
    SgxVertexProgram program;

    memcpy(prefix, vertex_prefix, sizeof(prefix));
    prefix[0] |= UINT64_C(1) << 45;
    for (size_t n = 0; n < ARRAY_SIZE(y); n++) {
        primary[n * SGX_USSE_REGISTERS] = float_bits(0.5f);
        primary[n * SGX_USSE_REGISTERS + 1] = float_bits(y[n]);
    }
    for (unsigned negate = 0; negate < 2; negate++) {
        /* EPRED p0 is 1, !p0 is 5. */
        body[3] = (body[3] & ~(UINT64_C(7) << 56)) | ((uint64_t)(negate ? 5 : 1) << 56);
        window(code, prefix, ARRAY_SIZE(prefix), body, ARRAY_SIZE(body), NULL, 0);
        g_assert_true(sgx_vertex_decode(code, 0, &program, &error_abort));
        g_assert_true(sgx_vertex_run(&program, secondary, primary, NULL, NULL, ARRAY_SIZE(y),
                                     out, &error_abort));
        sgx_vertex_free(&program);
        /* p0 holds for y >= 0: the second vertex moves unless negated. */
        g_assert_cmpfloat(out[0].position[0], ==, negate ? 2.0f : 1.0f);
        g_assert_cmpfloat(out[1].position[0], ==, negate ? 1.0f : 2.0f);
    }
    /* Written only under the predicate, o0 is not initialized on every path. */
    body[0] = 0xf800094000000000;
    window(code, prefix, ARRAY_SIZE(prefix), body, ARRAY_SIZE(body), NULL, 0);
    vertex(code, 0, &out[0], "position is initialized");
}

static bool vertex_memory_read(void *opaque, uint32_t address, uint32_t *word)
{
    const uint32_t *words = opaque;

    if (address < 0x81000000 || address >= 0x81000010 || (address & 3)) {
        return false;
    }
    *word = words[(address - 0x81000000) / 4];
    return true;
}

static void test_vertex_load(void)
{
    /*
     * SceShell's lda32.fetch2 pa0, [sa94, #4] (e8871084a0178200) with its base in
     * sa1 loads the two words from one word past sa1 + 16. The shell body then
     * writes pa0.x to position x.
     */
    static const uint64_t body[] = {
        0xfa44070000000000, 0xe8871084a0004200, 0xf920000000000000,
        0x38801521c3080000, 0x08a5118590040001, 0x0883118190568001,
        0xfb275000a0200000,
    };
    static const struct {
        unsigned index;
        uint64_t insn;
        const char *error;
    } rejects[] = {
        /* Its words are defined only after the WDF. */
        { 2, 0xf800094000000000, "dependent read result in PA word 0 read before its WDF" },
        /* A base in r1, which nothing wrote. */
        { 1, 0xe8831080a0004200, "uninitialized temporary word 1" },
        { 1, 0xe9871084a0004200, "vertex load modifiers" },         /* p0 */
        { 1, 0xe8871094a0004200, "vertex load modifiers" },         /* 16-bit data */
        { 1, 0xe8a71084a0004200, "vertex load modifiers" },         /* repeat, no fetch */
        { 1, 0xe8871184a0004200, "vertex load modifiers" },         /* pre-increment */
        { 1, 0xe887108420004200, "vertex load offset register" },
    };
    const uint32_t words[4] = { float_bits(4.0f), float_bits(5.0f), float_bits(6.0f), 0 };
    const SgxVertexMemory memory = { .read = vertex_memory_read, .opaque = (void *)words };
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 };
    uint64_t code[SGX_USSE_WINDOW], variant[ARRAY_SIZE(body)];
    SgxVertexProgram program;
    SgxVertexOutput out;

    window(code, vertex_prefix, ARRAY_SIZE(vertex_prefix), body, ARRAY_SIZE(body), NULL, 0);
    g_assert_true(sgx_vertex_decode(code, 0, &program, &error_abort));
    g_assert_true(program.loads);
    /* The load fills pa0 and pa1, so the PDS program need not. */
    g_assert_cmphex(program.primary[0] & 3, ==, 0);
    secondary[1] = 0x81000000 - 16;
    primary[0] = float_bits(3.5f);
    g_assert_true(sgx_vertex_run(&program, secondary, primary, NULL, &memory, 1, &out,
                                 &error_abort));
    g_assert_cmpfloat(out.position[0], ==, 5.0f);
    /* Without a reader, or from an unmapped word, the run fails. */
    g_assert_false(sgx_vertex_run(&program, secondary, primary, NULL, NULL, 1, &out, NULL));
    secondary[1] = 0x81000000;
    g_assert_false(sgx_vertex_run(&program, secondary, primary, NULL, &memory, 1, &out, NULL));
    sgx_vertex_free(&program);

    /*
     * Without fetch (MOEEXPAND, no repeat), as InitialSetup's lda32 r3, [sa96, 0x1]
     * (e8a70004a0780080), the load reads the one word at sa1 + 16.
     */
    memcpy(variant, body, sizeof(body));
    variant[1] = 0xe8a70084a0004200;
    window(code, vertex_prefix, ARRAY_SIZE(vertex_prefix), variant, ARRAY_SIZE(variant), NULL, 0);
    g_assert_true(sgx_vertex_decode(code, 0, &program, &error_abort));
    g_assert_cmphex(program.primary[0] & 1, ==, 0);
    secondary[1] = 0x81000000 - 16;
    g_assert_true(sgx_vertex_run(&program, secondary, primary, NULL, &memory, 1, &out,
                                 &error_abort));
    g_assert_cmpfloat(out.position[0], ==, 4.0f);
    sgx_vertex_free(&program);

    for (size_t n = 0; n < ARRAY_SIZE(rejects); n++) {
        memcpy(variant, body, sizeof(body));
        variant[rejects[n].index] = rejects[n].insn;
        window(code, vertex_prefix, ARRAY_SIZE(vertex_prefix), variant, ARRAY_SIZE(variant),
               NULL, 0);
        vertex(code, 0, &out, rejects[n].error);
    }
}

static void test_vertex_instanced_f16(void)
{
    /*
     * Entries 2 to 6 of InitialSetup's instanced vertex program (the GXP at
     * initialsetup.elf offset 0x8c024), after copies that put position in o0/o1
     * and F16 lanes into r0/r1. Sony lists the last word as
     * "mul.f16 o6.xyzw, r0.xyzw, i0.xxxx" "+rsq.f16 i0.x, i2.x": four half lanes
     * in o6 and o7, scaled by the i0.x that OP2 then replaces.
     */
    static const uint64_t body[] = {
        0xfa44070000000000,
        0x50c10009a0000000, 0x50c10009a0200080,     /* or.u32 o0.x, pa0.x; o1.x, pa1.x */
        0x50c10008a0000200, 0x50c10008a0200280,     /* or.u32 r0.x, pa4.x; r1.x, pa5.x */
        0x10a448840f047000,                         /* dot.f16 i0.x, r0.xyzw, r0.xyzw */
        0x20846000cfb50090,                         /* rsq.f32 i0.x, i0.x +mov.f32 i1.xyz, sa32.xyz */
        0x18a18bc48f5d1100,                         /* mad.f32 i1.xyz, -pa0.xyz, {1, 1, 1}, i1.xyz */
        0x188188801f91a23d,                         /* dot.f32 i2.x, i1.xyz, i1.xyz */
        0x28a4340100780880,
        0xfb275000a0200000,
    };
    static const struct {
        unsigned index;
        uint64_t insn;
        const char *error;
    } rejects[] = {
        /* Without r1, the F16 dot reads the z/w halves of an unwritten word. */
        { 4, 0xf800094000000000, "vector reads uninitialized temporary word 1" },
    };
    uint32_t secondary[SGX_USSE_REGISTERS] = { 0 }, primary[SGX_USSE_REGISTERS] = { 0 };
    uint64_t code[SGX_USSE_WINDOW], variant[ARRAY_SIZE(body)];
    SgxVertexProgram program;
    SgxVertexOutput out;
    uint32_t bits;

    window(code, vertex_prefix, ARRAY_SIZE(vertex_prefix), body, ARRAY_SIZE(body), NULL, 0);
    g_assert_true(sgx_vertex_decode(code, 0, &program, &error_abort));
    g_assert_cmphex(program.primary[0], ==, 0x37);
    primary[0] = float_bits(0.5f);
    primary[1] = float_bits(-0.25f);
    primary[4] = primary[5] = 0x3c003c00;                   /* F16 1.0 in every lane */
    secondary[32] = float_bits(1.0f);
    secondary[33] = secondary[34] = float_bits(2.0f);
    g_assert_true(sgx_vertex_run(&program, secondary, primary, NULL, NULL, 1, &out,
                                 &error_abort));
    g_assert_cmpfloat(out.position[0], ==, 0.5f);
    g_assert_cmpfloat(out.position[1], ==, -0.25f);
    /* r0.xyzw * rsq(4): F16 0.5 in each lane of o6 and o7. */
    memcpy(&bits, &out.varying[2], sizeof(bits));
    g_assert_cmphex(bits, ==, 0x38003800);
    memcpy(&bits, &out.varying[3], sizeof(bits));
    g_assert_cmphex(bits, ==, 0x38003800);
    sgx_vertex_free(&program);

    /*
     * The DVEC3 form writes all four F16 channels of o6 and o7 too
     * with lane w computed like the others.
     */
    memcpy(variant, body, sizeof(body));
    variant[9] = 0x20a4340100780880;
    window(code, vertex_prefix, ARRAY_SIZE(vertex_prefix), variant, ARRAY_SIZE(variant),
           NULL, 0);
    g_assert_true(sgx_vertex_decode(code, 0, &program, &error_abort));
    g_assert_true(sgx_vertex_run(&program, secondary, primary, NULL, NULL, 1, &out,
                                 &error_abort));
    memcpy(&bits, &out.varying[2], sizeof(bits));
    g_assert_cmphex(bits, ==, 0x38003800);
    memcpy(&bits, &out.varying[3], sizeof(bits));
    g_assert_cmphex(bits, ==, 0x38003800);
    sgx_vertex_free(&program);

    for (size_t n = 0; n < ARRAY_SIZE(rejects); n++) {
        memcpy(variant, body, sizeof(body));
        variant[rejects[n].index] = rejects[n].insn;
        window(code, vertex_prefix, ARRAY_SIZE(vertex_prefix), variant, ARRAY_SIZE(variant),
               NULL, 0);
        vertex(code, 0, &out, rejects[n].error);
    }
}

/* The compute translation of a branching program, as a module Vulkan can take. */
static void test_vertex_compile(void)
{
    static const uint64_t body[] = {
        0x3880052083040000, 0x48c9c91110038080, 0xf900004000000003, 0x38820521430000c0,
        0xf800004000000002, 0x3882052143000100, 0xfb275000a0200000,
    };
    uint64_t code[SGX_USSE_WINDOW], prefix[ARRAY_SIZE(vertex_prefix)];
    SgxVertexProgram program;
    SgxVertexCompute compute;

    memcpy(prefix, vertex_prefix, sizeof(prefix));
    prefix[0] |= UINT64_C(1) << 45;
    window(code, prefix, ARRAY_SIZE(prefix), body, ARRAY_SIZE(body), NULL, 0);
    g_assert_true(sgx_vertex_decode(code, 0, &program, &error_abort));
    g_assert_true(program.branches);
    g_assert_false(program.loads);
    g_assert_true(sgx_vertex_compile(&program, &compute, &error_abort));
    sgx_vertex_free(&program);
    /* A SPIR-V module: the magic word, a version, and a bound past the header. */
    g_assert_cmpuint(compute.spirv->len, >, 5);
    g_assert_cmphex(g_array_index(compute.spirv, uint32_t, 0), ==, 0x07230203);
    g_assert_cmpuint(g_array_index(compute.spirv, uint32_t, 3), >, 1);
    g_assert_cmpuint(compute.textures, ==, 0);
    sgx_vertex_compute_free(&compute);
    g_assert_null(compute.spirv);
}

static void test_vertex_layout(void)
{
    /*
     * The position, then the sets present in set order: psp2cgc's placements,
     * InitialSetup's iris draw (0x10001000 with TEXSIZE 0x1ff) and libpaf's
     * textured strips (0x06001000 with 0x1).
     */
    static const struct {
        uint32_t outselects, texsize;
        int8_t texcoord[3];
        uint8_t lanes[3];
    } accepted[] = {
        { 0x06001000, 0x1, { 4, -1, -1 }, { 2, 0, 0 } },
        { 0x10001000, 0x1ff, { 4, 8, 12 }, { 4, 4, 4 } },
        { 0x0e001000, 0x1cf, { 4, 8, 10 }, { 4, 2, 4 } },
        { 0x09001000, 0xc1, { 4, -1, 6 }, { 2, 0, 3 } },
    };
    static const struct {
        uint32_t outselects, texsize;
        const char *error;
    } rejected[] = {
        { 0x0a001000, 0x1ff, "VTXSIZE 10, but the selected outputs take 16 words" },
        { 0x06000000, 0x1, "output selects 06000000" },
        { 0x0a001400, 0x1, "output selects 0a001400" },
        { 0x07001000, 0x5, "set 0 dimensions 5" },
        { 0x06001000, 0x2, "set 0 dimensions 2" },
        { 0x04001000, 0x40000000, "TEXSIZE 40000000" },
        { 0x2c001000, 0x3fffffff, "40 texture coordinate words" },
    };
    SgxVertexLayout layout;

    for (size_t n = 0; n < ARRAY_SIZE(accepted); n++) {
        g_assert_true(sgx_vertex_layout(accepted[n].outselects, accepted[n].texsize, &layout,
                                        &error_abort));
        g_assert_cmpuint(layout.words, ==, accepted[n].outselects >> 24);
        for (unsigned set = 0; set < SGX_TEXCOORDS; set++) {
            g_assert_cmpint(layout.texcoord[set], ==, set < 3 ? accepted[n].texcoord[set] : -1);
            if (set < 3 && accepted[n].lanes[set]) {
                g_assert_cmpuint(layout.lanes[set], ==, accepted[n].lanes[set]);
            }
        }
    }
    for (size_t n = 0; n < ARRAY_SIZE(rejected); n++) {
        Error *err = NULL;

        g_assert_false(sgx_vertex_layout(rejected[n].outselects, rejected[n].texsize, &layout,
                                         &err));
        g_assert_nonnull(strstr(error_get_pretty(err), rejected[n].error));
        error_free(err);
    }
    /* Settings: a base colour in o4..o7 ahead of TEXCOORD0, carried as the free set 1. */
    g_assert_true(sgx_vertex_layout(0x0a001800, 0x1, &layout, &error_abort));
    g_assert_cmpint(layout.base, ==, 4);
    g_assert_cmpint(layout.base_set, ==, 1);
    g_assert_cmpint(layout.texcoord[0], ==, 8);
    g_assert_cmpint(layout.point_size, ==, -1);
    /* gl_PointSize follows the selected texture coordinates. */
    g_assert_true(sgx_vertex_layout(0x07001100, 0x1, &layout, &error_abort));
    g_assert_cmpint(layout.texcoord[0], ==, 4);
    g_assert_cmpint(layout.point_size, ==, 6);
    g_assert_true(sgx_vertex_layout(0x06001000, 0x1, &layout, &error_abort));
    g_assert_cmpint(layout.base, ==, -1);
    g_assert_cmpint(layout.base_set, ==, -1);
}

/* Instructions with the given opcode in a SPIR-V module, after its 5-word header. */
static unsigned spirv_count(GArray *spirv, uint16_t opcode)
{
    unsigned count = 0;

    for (guint n = 5; n < spirv->len; n += g_array_index(spirv, uint32_t, n) >> 16) {
        g_assert_cmpuint(g_array_index(spirv, uint32_t, n) >> 16, >, 0);
        count += (g_array_index(spirv, uint32_t, n) & 0xffff) == opcode;
    }
    return count;
}

/* PDS issues of observed pixel programs, on texture coordinate set 0. */
static const SgxFragmentInterface no_issues = { 0 };
static const SgxFragmentInterface f16_sample = { .issues = 1, .issue = { { .texture_words = 2 } } };
static const SgxFragmentInterface f32_iterator = { .issues = 1, .issue = { { .use_lanes = 2 } } };
static const SgxFragmentInterface f16_output = { .output_f16 = true };
static const SgxFragmentInterface f32_colour = { .issues = 1, .issue = { { .use_lanes = 4 } } };

static bool fragment(const SgxFragmentInterface *interface, SgxFragmentProgram *program,
                     const char *error, size_t count, ...)
{
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    Error *err = NULL;
    va_list ap;
    bool ok;

    va_start(ap, count);
    for (size_t n = 0; n < count; n++) {
        code[n] = va_arg(ap, uint64_t);
    }
    va_end(ap);
    ok = sgx_fragment_compile(code, 0, interface, program, &err);
    if (!ok) {
        g_assert_nonnull(error);
        g_assert_nonnull(strstr(error_get_pretty(err), error));
        error_free(err);
        return false;
    }
    g_assert_null(error);
    g_assert_cmpuint(program->spirv->len, >, 5);
    g_assert_cmphex(g_array_index(program->spirv, uint32_t, 0), ==, 0x07230203);
    return true;
}

#define FRAGMENT(interface, program, error, ...) \
    fragment((interface), (program), (error), \
             sizeof((uint64_t[]){ __VA_ARGS__ }) / sizeof(uint64_t), __VA_ARGS__)

/* Source and destination colour factors and operation, then alpha's. */
static void assert_blend(const SgxBlend *blend, const uint8_t expected[6])
{
    const uint8_t fields[6] = {
        blend->src_color, blend->dst_color, blend->color_op,
        blend->src_alpha, blend->dst_alpha, blend->alpha_op,
    };

    g_assert_true(blend->enable);
    g_assert_cmpmem(fields, 6, expected, 6);
}

static void test_fragment_end_and_blend(void)
{
    SgxFragmentProgram program;

    /* The end instruction stops decoding before an adjacent program. */
    FRAGMENT(&no_issues, &program, NULL, UINT64_C(0xfa44070000000000), UINT64_C(0x38800422c5000000),
             UINT64_C(0x40a40a3da01d8000), UINT64_C(0xdeadbeef));
    g_assert_cmpuint(program.instructions, ==, 3);
    g_assert_false(program.blend.enable);
    g_array_unref(program.spirv);

    /*
     * The runtime blend suffix is part of the program. SOP2 blends with
     * SRC_ALPHA and ONE_MINUS_SRC_ALPHA, and alpha with ONE and
     * ONE_MINUS_SRC_ALPHA (VkBlendFactor 6, 7, 1 and 7; VK_BLEND_OP_ADD is 0).
     */
    FRAGMENT(&no_issues, &program, NULL, UINT64_C(0xfa44070000000000), UINT64_C(0x38800422c5000000),
             UINT64_C(0x40a00a3ea01d8000), UINT64_C(0x80848add90000000));
    g_assert_cmpuint(program.instructions, ==, 4);
    assert_blend(&program.blend, (const uint8_t[]){ 6, 7, 0, 1, 7, 0 });
    g_assert_cmpuint(program.blend.write_mask, ==, 15);
    g_array_unref(program.spirv);

    /* Reverse subtract swaps o0 and PA0 around SGX's source-1-minus-source-2 operation. */
    FRAGMENT(&f32_colour, &program, NULL, UINT64_C(0xfa44070000000000),
             UINT64_C(0x40800d7ea0198002), UINT64_C(0x40a00a3ea01d8000),
             UINT64_C(0x8184800560040000));
    assert_blend(&program.blend, (const uint8_t[]){ 1, 1, 2, 1, 0, 0 });
    g_assert_cmpuint(program.blend.write_mask, ==, 15);
    g_array_unref(program.spirv);

    /* InitialSetup's halo ends with SOPWM, ONE and ONE on all four channels. */
    FRAGMENT(&no_issues, &program, NULL, UINT64_C(0xfa44070000000000), UINT64_C(0x38800422c5000000),
             UINT64_C(0x40a00a3ea01d8000), UINT64_C(0x9184f80190000000));
    g_assert_cmpuint(program.instructions, ==, 4);
    assert_blend(&program.blend, (const uint8_t[]){ 1, 1, 0, 1, 1, 0 });
    g_assert_cmpuint(program.blend.write_mask, ==, 15);
    g_array_unref(program.spirv);

    /* SOPWM carries its per-channel write mask into the host blend state. */
    FRAGMENT(&no_issues, &program, NULL, UINT64_C(0xfa44070000000000),
             UINT64_C(0x38800422c5000000), UINT64_C(0x40a00a3ea01d8000),
             UINT64_C(0x9184b80190000000));
    g_assert_cmpuint(program.blend.write_mask, ==, 7);
    g_array_unref(program.spirv);

    /*
     * A colour mask, SOPWM MAX(pa0, pa0) into o0 (a game's blur,
     * 90b41601a0000000): the packed colour unblended into the masked bytes.
     */
    FRAGMENT(&no_issues, &program, NULL, UINT64_C(0xfa44070000000000),
             UINT64_C(0x38800422c5000000), UINT64_C(0x40a00a3ea01d8000),
             UINT64_C(0x90b41601a0000000));
    g_assert_false(program.blend.enable);
    g_assert_cmpuint(program.blend.write_mask, ==, 2);
    g_array_unref(program.spirv);

    /* A move from SA2/SA3. */
    FRAGMENT(&no_issues, &program, NULL, UINT64_C(0x38800422c5000040), UINT64_C(0x40a40a3da01d8000));
    g_array_unref(program.spirv);

    /* A colour program: the four F32 lanes of V0 packed to F16, then to the U8 output. */
    FRAGMENT(&f32_colour, &program, NULL, UINT64_C(0xfa44070000000000),
             UINT64_C(0x40800d7ea0198002), UINT64_C(0x40a40a3da01d8000),
             UINT64_C(0x81078570deadc0de));
    g_assert_cmpuint(program.instructions, ==, 3);
    g_array_unref(program.spirv);
}

static void test_fragment_texture_interface(void)
{
    SgxFragmentProgram program;
    unsigned half_unpacks = 0;

    FRAGMENT(&no_issues, &program, "initialized", UINT64_C(0xfa44070000000000),
             UINT64_C(0x10a44786e0040000), UINT64_C(0x40a00a3ea01d8000),
             UINT64_C(0x80848add90000000));
    FRAGMENT(&f16_sample, &program, NULL, UINT64_C(0xfa44070000000000),
             UINT64_C(0x10a44786e0040000), UINT64_C(0x40a00a3ea01d8000),
             UINT64_C(0x80848add90000000));
    g_assert_true(program.blend.enable);
    {
        unsigned bound = g_array_index(program.spirv, uint32_t, 3);
        g_autofree uint8_t *seen = g_new0(uint8_t, bound);

        for (guint offset = 5; offset < program.spirv->len;
             offset += g_array_index(program.spirv, uint32_t, offset) >> 16) {
            uint32_t opcode = g_array_index(program.spirv, uint32_t, offset);

            if ((opcode & 0xffff) == 12 && opcode >> 16 == 6 &&
                g_array_index(program.spirv, uint32_t, offset + 4) == 62) {
                unsigned source = g_array_index(program.spirv, uint32_t,
                                               offset + 5);

                g_assert_cmpuint(source, <, bound);
                g_assert_false(seen[source]);
                seen[source] = 1;
                half_unpacks++;
            }
        }
    }
    g_assert_cmpuint(half_unpacks, >, 0);
    g_array_unref(program.spirv);
}

static void test_fragment_rejects(void)
{
    static const struct {
        uint64_t insn;
        const char *error;
    } blends[] = {
        /* The halo's SOPWM without END. */
        { 0x9180f80190000000, "SOPWM without END not modelled" },
        /* SOPWM with COP MIN and with MINSRC1A1MSRC2A for source 1. */
        { 0x91a4f80190000000, "SOPWM MIN or MAX not modelled" },
        { 0x9184f84190000000, "SOPWM factor selectors 9184f841 not modelled" },
        /* A non-final colour MIN and ZEROSRC2MINUSHALF target scaling. */
        { 0x80848add90080000, "fx8 SOP2 SUB, MIN or MAX not modelled" },
        { 0x80848af590000000, "fx8 SOP2 factor selectors 80848af5 not modelled" },
    };
    SgxFragmentProgram program;

    for (size_t n = 0; n < ARRAY_SIZE(blends); n++) {
        FRAGMENT(&no_issues, &program, blends[n].error, UINT64_C(0x38800422c5000000),
                 UINT64_C(0x40a00a3ea01d8000), blends[n].insn);
    }

    /* An overwritten packed value cannot feed SOP2. */
    FRAGMENT(&no_issues, &program, "not been packed", UINT64_C(0x38800422c5000000),
             UINT64_C(0x40a00a3ea01d8000), UINT64_C(0x38800422c5000000),
             UINT64_C(0x80848add90000000));
    FRAGMENT(&no_issues, &program, "unsupported USSE", UINT64_C(0));
    /* The rest of the code window is zero, which is no instruction. */
    FRAGMENT(&no_issues, &program, "unsupported USSE at +0x8", UINT64_C(0x38800422c5000000));
    FRAGMENT(&no_issues, &program, "not been packed", UINT64_C(0x80848add90000000));
    FRAGMENT(&no_issues, &program, "unsupported USSE", UINT64_C(0x39800422c5000000),
             UINT64_C(0x40a40a3da01d8000));
    /* pack.f16.f32 pa0.xyzw, r0.xyzw reads four temporaries nothing wrote. */
    FRAGMENT(&no_issues, &program, "undefined lanes into PA", UINT64_C(0x40800d7e00198002),
             UINT64_C(0x40a00a3ea01d8000), UINT64_C(0x80848add90000000));
    /* The output pack without END, then a blend of its undefined lanes. */
    FRAGMENT(&no_issues, &program, "SOP2 blends undefined lanes", UINT64_C(0x40800d7e00198002),
             UINT64_C(0x40a00a3da01d8000), UINT64_C(0x80848add90000000));
    /* tex2D.f16 r0, o0.xy, sa32: with S0BEXT the coordinate is in the output bank. */
    FRAGMENT(&f32_iterator, &program, "coordinate bank 1",
             UINT64_C(0xe0058400e0000800));
}

static void test_fragment_paf_primary(void)
{
    /*
     * The primary program of libpaf's offscreen draw: the GXP's phase and 42
     * words, with a WDF after the texture read that psp2shaderperf does not
     * list, then the output move the patcher appends for the F16 target and
     * the patcher's data. psp2shaderperf lists it as:
     *  0 mad.f32 r0.x, pa0.y, sa20.x, sa20.y       21 tex2D.f16 r0, r0.xy, sa32
     *  1 mad.f32 i0.x, r0.x, pa0.y, sa22.x         22 mad.f16 pa0.xy, r0.ww, sa38.zz, sa38.xx
     *  2 mad.f32 i0.x, i0.x, pa0.y, sa22.y         23 mul.f16 r0.x, sa16.x, pa0.x
     *  3 mov.f32 r0.xy, pa0.yx                     24 add.f32 i1.x, sa36.y, pa0.y
     *  4 mad.f32 r2.xy, r0.xy, sa52.yy, sa50.yy    25 mad.f32 i0.x, i1.x, sa20.x, sa20.y
     *  5 or.u32 r0.x, r2.x, 0x0                    26 mad.f32 i0.x, i0.x, i1.x, sa22.x
     *  6 mad.f32 r0.-y, sa52.-y, i0.-x, {0, 0}     27 mad.f32 i1.x, i0.x, i1.x, sa22.y
     *  7 mul.f32 r8.xy, sa24.yz, r0.xy             28 mad.f32 i0.x, pa0.y, sa52.y, sa36.x
     *  8 mul.f32 r6.x, r2.y, sa24.x                29 mad.f32 pa0.x, sa50.y, {1}, i0.x
     *  9 mad.f32 i0.x, r8.y, sa10.x, sa14.x        30 mad.f32 pa0.-y, sa52.-y, i1.-x, {0, 0}
     * 10 mad.f32 i0.x, r8.x, sa6.x, i0.x           31 mad.f32 pa0.xy, pa0.xy, sa0.xy, -r8.xy
     * 11 mad.f32 i0.x, r6.x, sa2.x, i0.x           32 mul.f32 i1.xy, pa0.yx, sa12.xy
     * 12 mad.f32 i0.x, i0.x, sa30.x, sa30.y        33 dot.f32 i0.x, i1.xy0, i1.xy1
     * 13 mad.f32 r4.x, i0.x, sa28.x, sa52.x        34 rsq.f32 i2.x, i0.x
     * 14 add.f32 i0.x, pa0.x, sa40.y               35 or.u32 pa0.x, sa8.x, 0x0
     * 15 mad.f32 pa0.x, r4.x, i0.x, sa54.x         36 mul.f16 pa0.-yz, i1.-xy, i2.-xx
     * 16 add.f32 r0.xy, pa0.xy, sa40.xx            37 mul.f32 i1.x, r6.x, r4.x
     * 17 mul.f32 r2.xy, sa4.xy, r0.xx              38 mov.f32 i1.-yz, r8.-xy
     * 18 mad.f32 r0.x, r0.y, -sa2.y, r2.y          39 mad.f16 pa0.xyzw, r0.xxxx, pa0.xyzw, i1.xyzw
     * 19 mad.f32 r0.-y, r0.-y, sa4.-y, r2.-x       40 mov.f16 pa0.---w, r0.---x
     * 20 mad.f32 r0.xy, r0.xy, sa18.xx, {0.5, 0.5}
     */
    static const uint64_t words[] = {
        0xfa44070000000000, 0x00002884f004028a, 0x00000880bf10000b, 0x00002880bf13c00b,
        0x40410d8ca0000001, 0x00202980f0500699, 0x5001000820000100, 0x18618100c001805a,
        0x08244184c1288300, 0x0804088030e4804c, 0x00000880ff044147, 0x00000880cf0040fc,
        0x00000880cf00307c, 0x00002080ff03c3cf, 0x00000880f083c39a, 0x08001080bf001014,
        0x0000008230002f1b, 0x08240184b0041014, 0x08240184c0440080, 0x000020a0c0140041,
        0x00000100c0140081, 0x00210180d000024c, 0xe0018400e0000800, 0xf920000000000000,
        0x04800082f02c04d3, 0x10800880e0000200, 0x08841880ef649480, 0x00802880ff03d28a,
        0x008008803f03cf4b, 0x008028803f43cf4b, 0x00800884ff140692, 0x18a18086c01c0059,
        0x18e18102d001805a, 0x00a0998ec0000004, 0x08804980bf408006, 0x188188801f3e423d,
        0x30800a000fc03e01, 0x5081000ae0000400, 0x10a00b0200200f7e, 0x088008800f4000c2,
        0x3880053806f40100, 0x048092828000003d, 0x40810b6220000000, 0x3884054183000000,
    };
    static const SgxFragmentInterface f32_iterator_f16_output = {
        .issues = 1, .issue = { { .use_lanes = 2 } }, .output_f16 = true,
    };
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    SgxFragmentProgram program;
    Error *err = NULL;

    memcpy(code, words, sizeof(words));
    code[ARRAY_SIZE(words)] = 0xe04ebe20deadc0de;
    g_assert_true(sgx_fragment_compile(code, 0, &f32_iterator_f16_output, &program, &error_abort));
    g_assert_cmpuint(program.instructions, ==, ARRAY_SIZE(words));
    g_assert_cmpint(program.texture_state[0], ==, 32);
    g_assert_cmpint(program.texture_state[1], ==, -1);
    g_assert_false(program.blend.enable);
    g_array_unref(program.spirv);

    /*
     * PA0/PA1 come from the F32 iterator, and the end move needs an F16 target: into a
     * U8 target only a byte pack of o0 ends a program.
     */
    g_assert_false(sgx_fragment_compile(code, 0, &f16_output, &program, &err));
    g_assert_nonnull(strstr(error_get_pretty(err), "+0x8: 00002884f004028a: read of unwritten"));
    error_free(err);
    err = NULL;
    g_assert_false(sgx_fragment_compile(code, 0, &f32_iterator, &program, &err));
    g_assert_nonnull(strstr(error_get_pretty(err), "is not a byte pack of output zero"));
    error_free(err);
}

static void test_fragment_paf_normal_map(void)
{
    /*
     * libpaf's normal-map pass over its F16 target: the GXP at libpaf.elf offset
     * 0x300270 (uniform SourceDuDv in SA0..3, dependent sampler Source with state
     * in SA4..7), then the patcher's U8 output pack and data. psp2shaderperf
     * lists it as:
     *  0 add.f32 r0.xy, sa0.xy, pa0.xy          10 mov.f32 i0.xyz, r4.xyz
     *  1 tex2D.f32 r4, r0.xy, sa4               11 mad.f32 i0.xyz, -r8.xyz, {1, 1, 1}, i0.xyz
     *  2 add.f32 r0.xy, -sa0.xy, pa0.xy         12 mad.f32 i1.xyz, r12.yzx, i0.zxy, {0, 0, 0}
     *  3 tex2D.f32 r8, r0.xy, sa4               13 mad.f32 i0.xyz, -r12.zxy, i0.yzx, i1.xyz
     *  4 add.f32 r12.xy, -r8.xy, r4.xy          14 dot.f32 i1.x, i0.xyz, i0.xyz
     *  5 add.f32 r14.x, -r10.x, r6.x            15 rsq.f32 i1.x, i1.x
     *  6 add.f32 r0.xy, sa2.xy, pa0.xy          16 mad.f32 i0.xyz, i0.xyz, i1.xxx, {0, 0, 0}
     *  7 tex2D.f32 r4, r0.xy, sa4               17 mad.f32 r0.xy, i0.xy, {0.5, 0.5}, {0.5, 0.5}
     *  8 add.f32 pa0.xy, -sa2.xy, pa0.xy        18 mad.f32 r2.x, i0.z, {0.5}, {0.5}
     *  9 tex2D.f32 r8, pa0.xy, sa4              19 pack.f16.f32 pa0.xyzw, r0.xyzw
     * with a WDF after the second and the fourth read. Nothing writes r3, so the
     * packed alpha is undefined: the unified store is not cleared.
     */
    static const uint64_t words[] = {
        0xfa44070000000000, 0x08244184e0041000, 0xe001c400e0800100, 0x082441a4e0041000,
        0xe001c400e1000100, 0xf920000000000000, 0x08a441a401841102, 0x08c000a801c41143,
        0x08044180e0041040, 0xe001c401e0800100, 0x084041aae0041040, 0xe001c405e1000100,
        0xf920080100000000, 0x40c00d9c0f818206, 0x18a18bc40f1d0104, 0x18e18b800f698306,
        0x18b18bc00f311286, 0x188188800f51a23c, 0x30800a000fa03e81, 0x18e18b801f01813c,
        0x00a301805003c30c, 0x00830080504bc30c, 0x40800d7e00198002, 0x40a40a3da01d8000,
    };
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    SgxFragmentProgram program;

    memcpy(code, words, sizeof(words));
    code[ARRAY_SIZE(words)] = 0xe0506990deadc0de;
    g_assert_true(sgx_fragment_compile(code, 0, &f32_iterator, &program, &error_abort));
    g_assert_cmpuint(program.instructions, ==, ARRAY_SIZE(words));
    g_assert_cmpint(program.texture_state[0], ==, 4);
    g_assert_cmpint(program.texture_state[1], ==, -1);
    g_assert_false(program.blend.enable);
    /* OpCompositeInsert of OpUndef, into the alpha lane only. */
    g_assert_cmpuint(spirv_count(program.spirv, 82), ==, 1);
    g_array_unref(program.spirv);
}

static void test_fragment_paf_lighting(void)
{
    /*
     * libpaf's lighting pass into its 64x64 U8888 target: the GXP at libpaf.elf
     * offset 0x2e5ce4 (phase and 90 words, nine of them dual-issue), then the
     * patcher's U8 output pack and data, as the live window holds them.
     * psp2shaderperf lists its texture reads and its end as
     *  2 tex2D.f32 r2, r0.xy, sa100               87 mul.f32 i0.xyzw, i0.xyz1, {1, 1, 1, 1}
     *  3 tex2D.f16 r0, r0.xy, sa96                88 pack.f16.f32 pa0.xyzw, i0.xyzw
     * with one WDF after both reads.
     */
    static const uint64_t words[] = {
        0xfa44070000000000, 0x0840112ab0049036, 0x082441a4e0041800, 0xe001c400e0401900,
        0xe0018400e0001800, 0xf920080000000000, 0x04a04b80ff000d74, 0x20842100efb50084,
        0x30a00a0000003f01, 0x10804b800f00003c, 0x18e18b80cf818100, 0x18b18b80cf852102,
        0x20840108cfd78786, 0x188188800011a23c, 0x30800a0000000001, 0x18e1898002518000,
        0x08800880028d0f00, 0x18b18b801f512002, 0x40c00d9cffc18206, 0x18b18b802f511041,
        0x40c00d9cffc18002, 0x18b18b802f511001, 0x18a18b94cf9d1121, 0x188188802f11a23e,
        0x24846410c0d113a3, 0x18e18b802f918003, 0x188188802f51a209, 0x08a418843f445f76,
        0x08a5088411846f40, 0x188188800f51a23c, 0x30800a000fa03e81, 0x18e189801101813c,
        0x08800880014d0f3d, 0x50c10008e0000180, 0x30800808c0000982, 0x00a2098670000134,
        0x08a449c680040000, 0x00a099a2e00003c0, 0x08a5198690045001, 0x08a5098690046000,
        0x08a44984a0440000, 0x08a4498480040001, 0x08804982c0000d81, 0x00a289a060800100,
        0x08a40986f004028e, 0x08c00888ff0402ce, 0x308008008fa00001, 0x308008088fa00002,
        0x308008000fa03e04, 0x308008000f800181, 0x18e18b800f01813d, 0x18b18bc0df11004e,
        0x08a5198410445f01, 0x08811080100d5f01, 0x188181002011a204, 0x08a441a4f1c4120c,
        0x08c008a8f204124d, 0x08a40b84ff840712, 0x40c00d9c0fa1840a, 0x188188801f11a209,
        0x00802880ff13cd75, 0x20c42000cfb60098, 0x2080090210174b8c, 0x08801880bf00002e,
        0x08a418a43f8411b6, 0x30800c400fc03f01, 0x20c04802e00a08d9, 0x30800e008f800001,
        0x18e18b80cf01812b, 0x18b18b80ef01012d, 0x18b18b80df110110, 0x08c018a83f5090b6,
        0x18b188c011801002, 0x008099a0f1006208, 0x008008a0f1406249, 0x08850f801f4d6000,
        0x20843d0c205514fd, 0x0880288000cd0f7d, 0x20c02412e0151bdf, 0x30800e008fa00001,
        0x00a0898030007f48, 0x0080088030408f49, 0x18a18bc40f1d0100, 0x18e18b802f918102,
        0x08a40b843f4400b6, 0x18b38bc06f511004, 0x18a18b840f9d0100, 0x248401100fb79384,
        0x18b18b800f111006, 0x08c517841f040f01, 0x40810d7e2019bc00, 0x40a40a3da01d8000,
    };
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    SgxFragmentProgram program;

    memcpy(code, words, sizeof(words));
    code[ARRAY_SIZE(words)] = 0xe04ec404deadc0de;
    g_assert_true(sgx_fragment_compile(code, 0, &f32_iterator, &program, &error_abort));
    g_assert_cmpuint(program.instructions, ==, ARRAY_SIZE(words));
    /* Textures number in the order of the first reads: the F16 target, then the normal map. */
    g_assert_cmpint(program.texture_state[0], ==, 100);
    g_assert_cmpint(program.texture_state[1], ==, 96);
    g_assert_false(program.blend.enable);
    g_array_unref(program.spirv);
}

static void test_fragment_paf_glow(void)
{
    /*
     * libpaf's glow program (the GXP at libpaf.elf offset 0x301660), which the
     * initial setup's date and time page draws, packs three F16 colours into U8
     * temporaries and composites them over the target with fx8 SOP2s.
     * psp2shaderperf lists it as:
     *    pa0 = tex2D<half4>(Texture0, TEXCOORD0.xy)
     *  0 mul.f16         r0.xyzw, pa0.111z, sa2.xyzw
     *  1 pack.u8.f16.scl r0.xyzw, r0.xyzw
     *  2 add.fx8         pa1.xyz, r0.www * r0.xyz, (1.0 - r0.www) * o0.xyz
     *  2 +add.fx8        pa1.---w, r0.---w, (1.0 - r0.---w) * o0.---w
     *  3 mul.f16         r0.xyzw, pa0.111y, sa4.xyzw
     *  4 pack.u8.f16.scl r1.xyzw, r0.xyzw
     *  5 add.fx8         o0.xyz, r1.www * r1.xyz, (1.0 - r1.www) * pa1.xyz
     *  5 +add.fx8        o0.---w, r1.---w, (1.0 - r1.---w) * pa1.---w
     *  6 mul.f16         pa0.x, pa0.x, sa6.z
     *  7 min.f16         pa0.x, pa0.x, sa6.x
     *  8 max.f16         pa0.x, pa0.x, {0}
     *  9 mul.f16         pa0.xyzw, pa0.111x, sa0.xyzw
     *  10 pack.u8.f16.scl r2.xyzw, pa0.xyzw
     *  11 add.fx8        o0.xyz, r2.www * r2.xyz, o0.xyz
     *  11 +add.fx8       o0.---w, 0, o0.---w
     * The alpha half of each blend is the same word, not another instruction.
     * The last word is the one the run logged: the shader patcher set the END
     * the copy in the ELF (808080c510000100) leaves clear. The three layers
     * together are a premultiplied source-over of the target, VkBlendFactor ONE
     * (1) and ONE_MINUS_SRC_ALPHA (7) on colour and alpha alike.
     */
    static const uint64_t words[] = {
        0xfa44070000000000, 0x10a04788b0368001, 0x40810a3c201d8000, 0x80808ade10200000,
        0x10844788b0368002, 0x40810a3c203d8000, 0x80808add20000081, 0x10802082b0000003,
        0x10a40086b0045003, 0x10a5008690046000, 0x1080478ab0368000, 0x40810a3ca05d8000,
        0x808480c510000100,
    };
    SgxFragmentProgram program;

    FRAGMENT(&f16_sample, &program, NULL, words[0], words[1], words[2], words[3], words[4],
             words[5], words[6], words[7], words[8], words[9], words[10], words[11],
             words[12]);
    g_assert_cmpuint(program.instructions, ==, ARRAY_SIZE(words));
    assert_blend(&program.blend, (const uint8_t[]){ 1, 7, 0, 1, 7, 0 });
    g_array_unref(program.spirv);
    /* The same pack into output zero ends the program, and blends nothing. */
    FRAGMENT(&f16_sample, &program, NULL, words[0], words[1], words[2],
             UINT64_C(0x40a40a3da01d8000));
    g_assert_cmpuint(program.instructions, ==, 4);
    g_assert_false(program.blend.enable);
    g_array_unref(program.spirv);
    /*
     * Without the flag the bytes are not normalised; the unscaled form is modelled from F32
     * alone, which the DevKit measured.
     */
    FRAGMENT(&f16_sample, &program, "unscaled pack to 8-bit integers", words[0], words[1],
             words[2] & ~(UINT64_C(1) << 18));
    /*
     * The first layer over o2, which holds no colour, and the same layer with its
     * source-1 alpha term kept: neither composites over the target.
     */
    FRAGMENT(&f16_sample, &program, "source 2 is not a colour over the target", words[0],
             words[1], words[2], words[3] | 2);
    FRAGMENT(&f16_sample, &program, "does not composite over the target", words[0], words[1],
             words[2], words[3] & ~(UINT64_C(1) << 43));
    /* An fx8 blend of a temporary the program never packed. */
    FRAGMENT(&f16_sample, &program, "source 1 is not a packed colour", words[0], words[1],
             words[3]);
}

/* Whether a module decorates an ID with a decoration that takes no operands. */
static bool spirv_decorates(GArray *spirv, uint32_t decoration)
{
    const uint32_t *words = &g_array_index(spirv, uint32_t, 0);

    for (guint n = 5; n < spirv->len && words[n] >> 16; n += words[n] >> 16) {
        if (words[n] == (3u << 16 | 71) && words[n + 2] == decoration) {
            return true;
        }
    }
    return false;
}

static void test_fragment_paf_blur(void)
{
    /*
     * libpaf's feedback blur into its 64x64 targets: the phase, the GXP's program
     * with a WDF after the texture reads, and the output pack the patcher appends
     * for the U8 target. psp2shaderperf lists it as:
     *    pa0 = tex2D<float4>(Rect2SphereMap, TEXCOORD0.xy)
     *  0 add.f16 pa2.xy, sa0.xy, pa4.xy
     *  1 tex2D.f16 pa2, pa2.xy, sa6
     *  2 tex2D.f16 pa0, pa0.xy, sa10
     *  3 mul.f16 pa0.xyzw, pa0.xyz0, {1, 1, 1, 1}
     *  4 add.f16 pa0.xyzw, -pa2.xyzw, pa0.xyzw
     *  5 mad.f16 pa0.xyzw, pa0.xyzw, sa2.xyzw, pa2.xyzw
     * The PDS issues the first line's F32 sample into PA0..PA3 and TC0 as an F16
     * iterator into PA4. Read 1 takes F16 coordinates (CTYPE F16), read 2 F32 ones.
     */
    static const uint64_t words[] = {
        0xfa44070000000000, 0x10244186e0441002, 0xe001848ce0404180, 0xe0018484e0000280,
        0xf920000000000000, 0x10c117869004000f, 0x10a447a6a0041040, 0x04a09286e0000041,
        0x40a40a3da01d8000,
    };
    /* DOUTI 0x0000f900 issues the F32 sample, then DOUTI 0x2e40000f TC0 as an F16 iterator. */
    static const SgxFragmentInterface blur = {
        .issues = 2, .issue = { { .texture_words = 4 }, { .use_lanes = 2, .use_f16 = true } },
    };
    static const SgxFragmentInterface blur_linear = {
        .issues = 2,
        .issue = { { .texture_words = 4 }, { .use_lanes = 2, .use_f16 = true, .use_linear = true } },
    };
    static const SgxFragmentInterface sample_only = {
        .issues = 1, .issue = { { .texture_words = 4 } },
    };
    static const SgxFragmentInterface iterator_only = {
        .issues = 1, .issue = { { .use_lanes = 2, .use_f16 = true } },
    };
    static const SgxFragmentInterface two_samples = {
        .issues = 2, .issue = { { .texture_words = 4 }, { .texture_words = 2 } },
    };
    static const SgxFragmentInterface five_lanes = {
        .issues = 1, .issue = { { .use_lanes = 5 } },
    };
    /* SceDbRecovery: DOUTI 0x0000f900, then 0x2e00100f, one F16 lane of set 1 in a word. */
    static const SgxFragmentInterface blur_one_lane = {
        .issues = 2,
        .issue = { { .texture_words = 4 },
                   { .use_set = 1, .use_lanes = 1, .use_f16 = true, .use_linear = true } },
    };
    /* The sample from a set the vertex program does not write, projected: taken at (0, 0). */
    static const SgxFragmentInterface blur_absent = {
        .issues = 2,
        .issue = { { .texture_words = 4, .texture_set = 2, .texture_project = true,
                     .texture_zero = true },
                   { .use_lanes = 2, .use_f16 = true } },
    };
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    SgxFragmentProgram program;
    Error *err = NULL;

    memcpy(code, words, sizeof(words));
    code[ARRAY_SIZE(words)] = 0xe04f6b8cdeadc0de;
    g_assert_true(sgx_fragment_compile(code, 0, &blur_absent, &program, &error_abort));
    g_assert_cmpint(program.texture_state[0], ==, 6);
    g_array_unref(program.spirv);
    g_assert_true(sgx_fragment_compile(code, 0, &blur, &program, &error_abort));
    g_assert_cmpuint(program.instructions, ==, ARRAY_SIZE(words));
    /* The issued texture is texture 0; the dependent reads follow in read order. */
    g_assert_cmpint(program.texture_state[0], ==, 6);
    g_assert_cmpint(program.texture_state[1], ==, 10);
    g_assert_cmpint(program.texture_state[2], ==, -1);
    g_assert_false(program.blend.enable);
    g_assert_false(spirv_decorates(program.spirv, 13));
    g_array_unref(program.spirv);

    /* DOUTI 0x2e40000f lacks USEPERSPECTIVE, so PA4 reads the screen-linear varying. */
    g_assert_true(sgx_fragment_compile(code, 0, &blur_linear, &program, &error_abort));
    g_assert_true(spirv_decorates(program.spirv, 13));
    g_array_unref(program.spirv);
    /* The vertex stage outputs each set at both locations. */
    GArray *passthrough = sgx_vertex_passthrough(1);
    g_assert_true(spirv_decorates(passthrough, 13));
    g_array_unref(passthrough);

    /* Without the iterator issue the first instruction reads an unwritten PA4. */
    g_assert_false(sgx_fragment_compile(code, 0, &sample_only, &program, &err));
    g_assert_nonnull(strstr(error_get_pretty(err), "+0x8: 10244186e0441002: read of unwritten"));
    error_free(err);
    err = NULL;
    /* Without the texture issue the iterator takes PA0, and PA4 stays unwritten. */
    g_assert_false(sgx_fragment_compile(code, 0, &iterator_only, &program, &err));
    g_assert_nonnull(strstr(error_get_pretty(err), "+0x8: 10244186e0441002: read of unwritten"));
    error_free(err);
    err = NULL;
    /* Two issued textures and this program's two dependent reads take four units. */
    g_assert_true(sgx_fragment_compile(code, 0, &two_samples, &program, &error_abort));
    g_assert_cmpint(program.texture_state[1], >=, 0);
    g_array_unref(program.spirv);
    /* A lone F16 lane still fills PA4, so the program's first read is of a written word. */
    g_assert_true(sgx_fragment_compile(code, 0, &blur_one_lane, &program, &error_abort));
    g_assert_cmpuint(program.instructions, ==, ARRAY_SIZE(words));
    g_array_unref(program.spirv);
    g_assert_false(sgx_fragment_compile(code, 0, &five_lanes, &program, &err));
    g_assert_nonnull(strstr(error_get_pretty(err), "PDS issue 0 not modelled"));
    error_free(err);
}

static void test_fragment_two_phases(void)
{
    /*
     * A PHAS may name a successor phase by absolute instruction index: the first phase's
     * END closes the phase rather than the program, and the successor writes the colour.
     * The home screen draws with fa44080000000aa8 at index 0xaa0,
     * RATE_SELECTIVE with its successor at 0xaa8.
     */
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    SgxFragmentProgram program;
    Error *err = NULL;

    code[0] = UINT64_C(0xfa44080000000003);     /* selective rate, successor at index 3 */
    code[1] = UINT64_C(0x38800422c5000000);
    code[2] = UINT64_C(0x40a40a3da01d8000);     /* its END closes the phase, not the program */
    code[3] = UINT64_C(0xfa44070000000000);     /* the successor's own PHAS is the final one */
    code[4] = UINT64_C(0x40a40a3da01d8000);
    g_assert_true(sgx_fragment_compile(code, 0, &no_issues, &program, &error_abort));
    g_assert_cmpuint(program.instructions, ==, 5);
    g_array_unref(program.spirv);

    /* The successor has to land in the window the entry opened. */
    code[0] = UINT64_C(0xfa44080000000000);
    g_assert_false(sgx_fragment_compile(code, 0, &no_issues, &program, &err));
    g_assert_nonnull(strstr(error_get_pretty(err), "phase successor"));
    error_free(err);
    err = NULL;
    /* RATE_SAMPLE runs a phase per sample, where the host raster runs one a pixel. */
    code[0] = UINT64_C(0xfa44100000000003);
    g_assert_false(sgx_fragment_compile(code, 0, &no_issues, &program, &err));
    g_assert_nonnull(strstr(error_get_pretty(err), "not modelled"));
    error_free(err);
    err = NULL;
    /* MODE_PERINSTANCE couples the phase to one instance. */
    code[0] = UINT64_C(0xfa44280000000003);
    g_assert_false(sgx_fragment_compile(code, 0, &no_issues, &program, &err));
    g_assert_nonnull(strstr(error_get_pretty(err), "not modelled"));
    error_free(err);
}

static void test_fragment_unpack_dest(void)
{
    /*
     * Mesa's program that reorders a U8 target's channels in place: VPCK unpacks o0's
     * bytes (the destination colour) into halves, VMOVs swap them and a VPCK packs them
     * back at the end. Without a destination read o0 is unwritten.
     */
    static const SgxFragmentInterface dest = { .dest_read = true };
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    SgxFragmentProgram program;
    Error *err = NULL;

    code[0] = UINT64_C(0xfa44070000000000);
    code[1] = UINT64_C(0xf800094000000000);
    code[2] = UINT64_C(0x4081018c601d8000);     /* VPCK r0, o0 bytes 0 and 1 */
    code[3] = UINT64_C(0x4081018c605f8002);     /* VPCK r2, o0 bytes 2 and 3 */
    code[4] = UINT64_C(0x3880052003080000);
    code[5] = UINT64_C(0x3880052003000040);
    code[6] = UINT64_C(0x40840c3d001d8200);     /* VPCK o0, r2, r0 into bytes, END */
    g_assert_true(sgx_fragment_compile(code, 0, &dest, &program, &error_abort));
    g_assert_true(program.reads_dest);
    g_array_unref(program.spirv);
    g_assert_false(sgx_fragment_compile(code, 0, &no_issues, &program, &err));
    g_assert_nonnull(strstr(error_get_pretty(err), "unwritten word 0 in bank"));
    error_free(err);
}

static void test_fragment_punch_through(void)
{
    /*
     * A game's punch-through pass (draw 73 of the first level): a first phase
     * that tests the F16 alpha against its reference and discards the pixel through
     * ATST8, then a successor phase the PHAS holds until that feedback (WAITCOND_PT)
     * and which writes the colour.
     */
    static const SgxFragmentInterface punch = {
        .issues = 1,
        .issue = { { .use_lanes = 4, .use_f16 = true, .texture_words = 2 } },
    };
    /* PA0..PA11: two F32 iterators and an F32 sample, so that pa8 is defined. */
    static const SgxFragmentInterface punch_wide = {
        .issues = 2,
        .issue = { { .use_lanes = 4, .texture_words = 4 }, { .use_set = 1, .use_lanes = 4 } },
    };
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    SgxFragmentProgram program;
    Error *err = NULL;
    bool kill = false;

    code[0] = UINT64_C(0xfa44010000000004);     /* wait for punch-through feedback */
    code[1] = UINT64_C(0x48880905b0038081);     /* VTST p1 = pa2.x - sa2.x >= 0 (F16) */
    code[2] = UINT64_C(0xf9300406f0000081);     /* p1 atst8: killed where p1 fails */
    code[3] = UINT64_C(0xf804014000000000);     /* nop.end closes the first phase */
    code[4] = UINT64_C(0xfa44070000000000);     /* the successor */
    code[5] = UINT64_C(0x38800422c5000000);
    code[6] = UINT64_C(0x40a40a3da01d8000);
    g_assert_true(sgx_fragment_compile(code, 0, &punch, &program, &error_abort));
    for (guint i = 5; i < program.spirv->len; i++) {
        kill |= g_array_index(program.spirv, uint32_t, i) == (1u << 16 | 252);
    }
    g_assert_true(kill);
    g_array_unref(program.spirv);

    /*
     * The successor's two-sided test: isubu16 p0 = g16 - sa3 == 0, BFCONTROL
     * against an SA word, from gl_FrontFacing (BuiltIn 17).
     */
    code[5] = UINT64_C(0x488a01817006a803);
    code[6] = UINT64_C(0x38800422c5000000);
    code[7] = UINT64_C(0x40a40a3da01d8000);
    g_assert_true(sgx_fragment_compile(code, 0, &punch, &program, &error_abort));
    kill = false;
    for (guint i = 5; i + 3 < program.spirv->len; i++) {
        kill |= g_array_index(program.spirv, uint32_t, i) == (4u << 16 | 71) &&
                g_array_index(program.spirv, uint32_t, i + 2) == 11 &&
                g_array_index(program.spirv, uint32_t, i + 3) == 17;
    }
    g_assert_true(kill);
    g_array_unref(program.spirv);

    /* p1 vtst p1 = pa8.x - sa2.x (draw 201): a second test ANDed under EPRED p1. */
    code[5] = UINT64_C(0x4a880905b0038201);
    g_assert_true(sgx_fragment_compile(code, 0, &punch_wide, &program, &error_abort));
    g_array_unref(program.spirv);
    code[5] = UINT64_C(0x488a01817006a803);

    /* !p0 vmov r0.x, sp15: a lane written only where the facing test fails. */
    code[6] = UINT64_C(0x3d820408410003c0);
    code[7] = UINT64_C(0x38800422c5000000);
    code[8] = UINT64_C(0x40a40a3da01d8000);
    g_assert_true(sgx_fragment_compile(code, 0, &punch, &program, &error_abort));
    g_array_unref(program.spirv);

    /* The discard needs the predicate the test writes. */
    code[1] = UINT64_C(0xf800094000000000);    /* NOP */
    g_assert_false(sgx_fragment_compile(code, 0, &punch, &program, &err));
    g_assert_nonnull(strstr(error_get_pretty(err), "p1 is unwritten"));
    error_free(err);
}

static void test_fragment_initialsetup_iris(void)
{
    /*
     * InitialSetup's iris pixel program: the GXP's phase and words, with a WDF
     * after the texture reads that psp2shaderperf does not list, then the U8
     * output pack. psp2shaderperf lists it as:
     *    pa2 = tex2D<half4>(SpecularMap, TEXCOORD0.xy)
     *  0 pack.f32.f16 pa0.xy, pa0.zw           9 min.f16 pa0.x, pa6.z, sa20.x
     *  1 tex2D.f16 r0, pa0.xy, sa10           10 max.f16 pa0.x, pa0.x, {0}
     *  2 mul.f16 pa0.xy, pa6.yh, {1, 1}       11 add.f16 pa0.x, -pa0.x, sa20.x
     *  3 tex2D.f16 pa0, pa0.xy, sa14          12 mad.f16 pa0.xyzw, pa0.xxxx, pa2.xyzw, r2.xyzw
     *  4 mul.f16 pa0.xyz, pa6.xxx, pa0.xyz    13 dot.f16 pa2.x, r2.xyz0, sa18.xyz1
     *  5 mad.f16 r2.xyzw, r0.xyzw, pa6.zzzz, pa0.xyzw
     *  6 mad.f16 r0.xyzw, pa2.wwww, sa22.xyzw, sa2.xyzw
     *  7 mad.f16 pa0.xy, r0.yy, pa6.ww, r0.ww 14 add.f16 pa2.x, r0.z, pa2.x
     *  8 mad.f16 pa2.xyzw, pa4.xyzw, r0.xxxx, pa0.xxxx
     * 15 mad.f16 pa2.xy, r0.yy, pa6.ww, pa2.xx
     * 16 mul.f16 pa0.---w, sa0.---x, pa2.---x
     * The GXP's DOUTI templates issue TEXCOORD0 as a 4D F16 iterator in PA0/PA1
     * with the sample in PA2/PA3 (0x2cc00900), then TEXCOORD1 in PA4/PA5
     * (0x2cc0100f) and TEXCOORD2 in PA6/PA7 (0x2ec0200f), none of them with
     * USEPERSPECTIVE.
     */
    static const uint64_t words[] = {
        0xfa44070000000000, 0x40010b8ea0030002, 0xe0018404e0000280, 0x10011182901c80cf,
        0xe001848ce0000380, 0xf920000000000000, 0x10804382a00000c0, 0x04a08280a06000c0,
        0x04809284f00c12c1, 0x04806082803400c0, 0x04a0028620402000, 0x10c0008ab01150ca,
        0x10a5008690046000, 0x10a400a2b000100a, 0x0480928680000041, 0x10c0f08630447049,
        0x10a0008620491001, 0x04800082a07400c1, 0x10800402e0000001, 0x40a40a3da01d8000,
    };
    static const SgxFragmentInterface iris = {
        .issues = 3,
        .issue = {
            { .use_set = 0, .use_lanes = 4, .use_f16 = true, .use_linear = true,
              .texture_set = 0, .texture_words = 2 },
            { .use_set = 1, .use_lanes = 4, .use_f16 = true, .use_linear = true },
            { .use_set = 2, .use_lanes = 4, .use_f16 = true, .use_linear = true },
        },
    };
    uint64_t code[SGX_USSE_WINDOW] = { 0 };
    SgxFragmentProgram program;

    memcpy(code, words, sizeof(words));
    g_assert_true(sgx_fragment_compile(code, 0, &iris, &program, &error_abort));
    g_assert_cmpuint(program.instructions, ==, ARRAY_SIZE(words));
    g_assert_cmpint(program.texture_state[0], ==, 10);
    g_assert_cmpint(program.texture_state[1], ==, 14);
    g_assert_cmpint(program.texture_state[2], ==, -1);
    g_assert_false(program.blend.enable);
    g_assert_true(spirv_decorates(program.spirv, 13));
    g_array_unref(program.spirv);
}

static void test_vector_paf_secondary(void)
{
    /*
     * The pixel secondary program of libpaf's offscreen draw. psp2shaderperf
     * lists it as:
     *  0 mad.f32 sa0.x, sa18.y, sa50.x, sa54.x     12 dot.f32 i1.x, i1.xx0, i2.xy1
     *  1 frc.f32 i0.x, sa0.x, sa0.x                13 dot.f32 sa2.-y, i0.xx0, i2.xy1
     *  2 mad.f32 i1.x, i0.x, sa48.y, sa48.x        14 or.u32 sa4.x, sa3.x, 0x0
     *  3 mad.f32 i2.x, i1.x, i1.x, {0}             15 mad.f32 sa4.-y, sa52.-x, {0, 1}, -i1.-x
     *  4 mad.f32 i0.x, i2.x, sa46.y, sa46.x        16 pack.f16.f32 sa16.x, sa16.x
     *  5 mad.f32 i0.x, i0.x, i2.x, -sa44.y         17 mov.f32 sa42.x, {1}
     *  6 mad.f32 i0.x, i0.x, i2.x, sa54.x          18 mov.f32 i0.x, {1}
     *  7 mad.f32 i1.x, i0.x, i1.x, {0}             19 mad.f32 sa12.x, -{1}, i0.x, {0}
     *  8 mad.f32 i0.x, i2.x, sa44.x, sa42.y        20 mov.f16 sa8.xy, {0, 0}
     *  9 mad.f32 i0.x, i0.x, i2.x, -sa42.x         21 mov.f32 sa0.xy, sa24.yz
     * 10 mad.f32 i0.x, i0.x, i2.x, sa52.x          22 or.u32 sa13.x, sa42.x, 0x0
     * 11 mov.f32 i2.xy, i1.xx
     * Its sa bank is the primary bank here. The two integer ORs belong to the
     * USSE interpreter, so the test copies those words itself. Inputs are
     * exact in binary, so the results do not depend on rounding.
     */
    static const uint64_t code[] = {
        0x00800886a004965b, 0x08a40884af042000, 0x00800880af53c618, 0x18e188801f81803d,
        0x00800880af13e5d7, 0x008028882f03cf96, 0x008008802f03cf9b, 0x18e188801f41803c,
        0x00802880af03e595, 0x008008882f03cf95, 0x008008802f03cf9a, 0x38800d0003f80f40,
        0x188188802f7dc03d, 0x18818902207dc03c, 0x5081000aa0800180, 0x18e18116809c901a,
        0x40810d46a2000800, 0x38820d0a41540040, 0x3882050841f00040, 0x18e380c241918041,
        0x3882040241100000, 0x40800d8ea0020c1b, 0x5085000aa1a01500,
    };
    static const struct {
        unsigned word;
        float value;
    } inputs[] = {
        { 16, 1.5f }, { 19, 0.5f }, { 25, 7.0f }, { 26, 9.0f }, { 42, 4.0f }, { 43, 1.0f },
        { 44, 0.5f }, { 45, 2.0f }, { 46, 1.0f }, { 47, 0.125f }, { 48, 0.5f }, { 49, 2.0f },
        { 50, 3.0f }, { 52, 0.25f }, { 54, 0.25f },
    };
    uint32_t temp[124] = { 0 }, output[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 }, secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t internal[16] = { 0 };
    SgxVecRegisters regs = {
        .bank = { temp, output, primary, secondary },
        .words = { ARRAY_SIZE(temp), SGX_USSE_REGISTERS, SGX_USSE_REGISTERS, SGX_USSE_REGISTERS },
        .internal = internal,
    };

    for (size_t n = 0; n < ARRAY_SIZE(inputs); n++) {
        primary[inputs[n].word] = float_bits(inputs[n].value);
    }
    primary[8] = 0x12345678;
    for (size_t n = 0; n < ARRAY_SIZE(code); n++) {
        SgxVecInsn vec[SGX_VEC_OPS];
        Error *err = NULL;

        if (n == 14 || n == 22) {
            g_assert_false(sgx_vec_decode(code[n], vec, &err));
            g_assert_nonnull(strstr(error_get_pretty(err), "not a vector"));
            error_free(err);
            primary[n == 14 ? 4 : 13] = primary[n == 14 ? 3 : 42];
            continue;
        }
        g_assert_cmpuint(sgx_vec_decode(code[n], vec, &error_abort), ==, 1);
        g_assert_cmpint(vec->predicate, ==, -1);
        g_assert_false(vec->end);
        g_assert_true(sgx_vec_execute(vec, 1, &regs, &error_abort));
    }
    /* sa0.x = 1.75, i0.x = 0.75, i1.x = 2, i2.x = 4, i0.x = 1.5, 4, 16.25, i1.x = 32.5. */
    g_assert_cmphex(internal[4], ==, float_bits(2112.5f));
    g_assert_cmphex(internal[8], ==, float_bits(32.5f));
    g_assert_cmphex(internal[9], ==, float_bits(32.5f));
    /* i0.x = 3, 8, 32.25; dot products into i1.x and sa2.y. */
    g_assert_cmphex(primary[2], ==, 0);
    g_assert_cmphex(primary[3], ==, float_bits(2096.25f));
    g_assert_cmphex(primary[4], ==, float_bits(2096.25f));
    g_assert_cmphex(primary[5], ==, float_bits(-2112.25f));
    /* The F16 pack replaces only the low half. */
    g_assert_cmphex(primary[16], ==, 0x3fc03e00);
    g_assert_cmphex(primary[42], ==, float_bits(1.0f));
    g_assert_cmphex(internal[0], ==, float_bits(1.0f));
    g_assert_cmphex(primary[12], ==, float_bits(-1.0f));
    g_assert_cmphex(primary[8], ==, 0);
    g_assert_cmphex(primary[0], ==, float_bits(7.0f));
    g_assert_cmphex(primary[1], ==, float_bits(9.0f));
    g_assert_cmphex(primary[13], ==, float_bits(1.0f));
}

static void test_vector_paf_reciprocal(void)
{
    /*
     * The end of the pixel secondary program of libpaf's lighting pass (the GXP
     * at libpaf.elf offset 0x2e5ce4), after its fetch into sa30. psp2shaderperf
     * lists it as:
     *  1 add.f32 sa38.xy, -sa30.xy, {1, 1}
     *  2 rcp.f32 sa2.-y, sa38.x
     * The rcp ends the program. Its sa bank is the primary bank here.
     */
    static const uint64_t code[] = { 0x08a511a694c413c1, 0x3084000280200982 };
    uint32_t temp[124] = { 0 }, output[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 }, secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t internal[16] = { 0 };
    SgxVecRegisters regs = {
        .bank = { temp, output, primary, secondary },
        .words = { ARRAY_SIZE(temp), SGX_USSE_REGISTERS, SGX_USSE_REGISTERS, SGX_USSE_REGISTERS },
        .internal = internal,
    };

    primary[30] = float_bits(0.75f);
    primary[31] = float_bits(0.5f);
    for (size_t n = 0; n < ARRAY_SIZE(code); n++) {
        SgxVecInsn vec[SGX_VEC_OPS];

        g_assert_cmpuint(sgx_vec_decode(code[n], vec, &error_abort), ==, 1);
        g_assert_cmpint(vec->predicate, ==, -1);
        g_assert_cmpint(vec->end, ==, n == 1);
        g_assert_true(sgx_vec_execute(vec, 1, &regs, &error_abort));
    }
    g_assert_cmphex(primary[38], ==, float_bits(0.25f));
    g_assert_cmphex(primary[39], ==, float_bits(0.5f));
    /* Only lane y is written: 1 / 0.25. */
    g_assert_cmphex(primary[2], ==, 0);
    g_assert_cmphex(primary[3], ==, float_bits(4.0f));
}

static void vector_run(SgxVecRegisters *regs, uint64_t insn, unsigned count)
{
    SgxVecInsn vec[SGX_VEC_OPS];

    g_assert_cmpuint(sgx_vec_decode(insn, vec, &error_abort), ==, count);
    g_assert_cmpint(vec->predicate, ==, -1);
    g_assert_false(vec->end);
    g_assert_true(sgx_vec_execute(vec, count, regs, &error_abort));
}

static void test_vector_paf_scalar_functions(void)
{
    /*
     * From the primary program of libpaf's lighting pass. psp2shaderperf lists
     * them as:
     * 25 min.f32 i1.x, i1.x, sa108.y       63 log.f32 i2.x, abs(i2.x)
     * 26 max.f32 r12.x, i1.x, {0}          65 exp.f32 i0.x, pa0.x
     * LOG and EXP are base 2.
     */
    static const uint64_t code[] = {
        0x08a418843f445f76, 0x08a5088411846f40, 0x30800c400fc03f01, 0x30800e008f800001,
    };
    uint32_t temp[124] = { 0 }, output[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 }, secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t internal[16] = { 0 };
    SgxVecRegisters regs = {
        .bank = { temp, output, primary, secondary },
        .words = { ARRAY_SIZE(temp), SGX_USSE_REGISTERS, SGX_USSE_REGISTERS, SGX_USSE_REGISTERS },
        .internal = internal,
    };

    internal[4] = float_bits(-3.0f);
    internal[8] = float_bits(-8.0f);
    secondary[109] = float_bits(2.0f);
    primary[0] = float_bits(-2.0f);
    temp[12] = float_bits(5.0f);
    for (size_t n = 0; n < ARRAY_SIZE(code); n++) {
        vector_run(&regs, code[n], 1);
    }
    /* min(-3, 2) keeps i1.x, max(-3, 0) is 0. */
    g_assert_cmphex(internal[4], ==, float_bits(-3.0f));
    g_assert_cmphex(temp[12], ==, 0);
    g_assert_cmphex(internal[8], ==, float_bits(3.0f));
    g_assert_cmphex(internal[0], ==, float_bits(0.25f));
}

static void test_vector_paf_dual(void)
{
    /*
     * Dual-issue instructions from the primary program of libpaf's lighting
     * pass, run in this order. psp2shaderperf lists each as two lines:
     *  5 dot.f32 i2.x, i0.xyz, i0.xyz             +mov.f32 i1.xyz, sa8.xyz
     * 22 rsq.f32 r6.x, i0.x                       +add.f32 i0.xyz, sa70.xyz, -i1.xyz
     * 64 exp.f32 i2.x, i0.x                       +mul.f32 pa0.x, i2.x, sa89.x
     * 60 mad.f32 i1.xyz, i2.xyz, i0.xxx, i1.xyz   +log.f32 pa0.x, r12.x
     * 74 mul.f32 r4.xy, i1.xy, i1.xy              +log.f32 i2.x, i1.---w
     * 85 mad.f32 i0.xyz, i0.xyz, -i1.xyz, i2.xyz  +mov.f32 i1.xyz, r8.xyz
     * The mul after the exp and the mad before the move read the registers the
     * other operation writes: both see the earlier values.
     */
    uint32_t temp[124] = { 0 }, output[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 }, secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t internal[16] = { 0 };
    SgxVecRegisters regs = {
        .bank = { temp, output, primary, secondary },
        .words = { ARRAY_SIZE(temp), SGX_USSE_REGISTERS, SGX_USSE_REGISTERS, SGX_USSE_REGISTERS },
        .internal = internal,
    };

    internal[0] = float_bits(0.25f);
    internal[1] = float_bits(2.0f);
    internal[2] = float_bits(2.0f);
    internal[7] = float_bits(32.0f);
    internal[9] = float_bits(0.5f);
    internal[10] = float_bits(0.25f);
    secondary[8] = float_bits(0.5f);
    secondary[9] = float_bits(0.25f);
    secondary[10] = float_bits(4.0f);
    secondary[70] = float_bits(4.5f);
    secondary[71] = float_bits(1.25f);
    secondary[72] = float_bits(8.0f);
    secondary[89] = float_bits(0.5f);
    temp[8] = float_bits(1.0f);
    temp[9] = float_bits(2.0f);
    temp[10] = float_bits(3.0f);
    temp[12] = float_bits(8.0f);

    vector_run(&regs, 0x20842100efb50084, 2);
    g_assert_cmphex(internal[8], ==, float_bits(8.0625f));
    g_assert_cmphex(internal[4], ==, float_bits(0.5f));
    g_assert_cmphex(internal[5], ==, float_bits(0.25f));
    g_assert_cmphex(internal[6], ==, float_bits(4.0f));

    vector_run(&regs, 0x24846410c0d113a3, 2);
    g_assert_cmphex(temp[6], ==, float_bits(2.0f));
    g_assert_cmphex(internal[0], ==, float_bits(4.0f));
    g_assert_cmphex(internal[1], ==, float_bits(1.0f));
    g_assert_cmphex(internal[2], ==, float_bits(4.0f));

    /* 2^4, and 8.0625 * 0.5 from the earlier i2.x. */
    vector_run(&regs, 0x20c04802e00a08d9, 2);
    g_assert_cmphex(internal[8], ==, float_bits(16.0f));
    g_assert_cmphex(primary[0], ==, float_bits(4.03125f));

    vector_run(&regs, 0x2080090210174b8c, 2);
    g_assert_cmphex(internal[4], ==, float_bits(64.5f));
    g_assert_cmphex(internal[5], ==, float_bits(2.25f));
    g_assert_cmphex(internal[6], ==, float_bits(5.0f));
    g_assert_cmphex(primary[0], ==, float_bits(3.0f));

    /* The unified-store source r250 is i1. */
    vector_run(&regs, 0x20843d0c205514fd, 2);
    g_assert_cmphex(temp[4], ==, float_bits(4160.25f));
    g_assert_cmphex(temp[5], ==, float_bits(5.0625f));
    g_assert_cmphex(internal[8], ==, float_bits(5.0f));

    /* The mad reads i1 before the move replaces it. */
    vector_run(&regs, 0x248401100fb79384, 2);
    g_assert_cmphex(internal[0], ==, float_bits(-253.0f));
    g_assert_cmphex(internal[1], ==, float_bits(-1.75f));
    g_assert_cmphex(internal[2], ==, float_bits(-19.75f));
    g_assert_cmphex(internal[4], ==, float_bits(1.0f));
    g_assert_cmphex(internal[5], ==, float_bits(2.0f));
    g_assert_cmphex(internal[6], ==, float_bits(3.0f));
}

static void test_vector_internal_pack(void)
{
    /*
     * The end of libpaf's lighting pass, pack.f16.f32 pa0.xyzw, i0.xyzw: its
     * source 2 is the unused-source immediate, and i0 supplies all four lanes.
     */
    uint32_t temp[124] = { 0 }, output[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 }, secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t internal[16] = { 0 };
    SgxVecRegisters regs = {
        .bank = { temp, output, primary, secondary },
        .words = { ARRAY_SIZE(temp), SGX_USSE_REGISTERS, SGX_USSE_REGISTERS, SGX_USSE_REGISTERS },
        .internal = internal,
    };

    internal[0] = float_bits(0.5f);
    internal[1] = float_bits(0.25f);
    internal[2] = float_bits(1.0f);
    internal[3] = float_bits(1.0f);
    vector_run(&regs, 0x40810d7e2019bc00, 1);
    g_assert_cmphex(primary[0], ==, 0x34003800);
    g_assert_cmphex(primary[1], ==, 0x3c003c00);
}

static void test_vector_masks(void)
{
    /*
     * libpaf's primary program: mul.f16 r0.x, sa16.x, pa0.x;
     * mul.f16 pa0.-yz, i1.-xy, i2.-xx; mad.f16 pa0.xyzw, r0.xxxx, pa0.xyzw, i1.xyzw;
     * mov.f16 pa0.---w, r0.---x; rsq.f32 i2.x, i0.x.
     */
    static const struct {
        uint64_t insn;
        uint8_t bank, number, mask;
    } cases[] = {
        { 0x10800880e0000200, SGX_VEC_TEMP, 0, 0x1 },
        { 0x10a00b0200200f7e, SGX_VEC_PRIMARY, 0, 0x6 },
        { 0x048092828000003d, SGX_VEC_PRIMARY, 0, 0xf },
        { 0x40810b6220000000, SGX_VEC_PRIMARY, 0, 0x8 },
        { 0x30800a000fc03e01, SGX_VEC_INTERNAL, 2, 0x1 },
    };

    for (size_t n = 0; n < ARRAY_SIZE(cases); n++) {
        SgxVecInsn vec[SGX_VEC_OPS];

        g_assert_cmpuint(sgx_vec_decode(cases[n].insn, vec, &error_abort), ==, 1);
        g_assert_cmpuint(vec->dest.bank, ==, cases[n].bank);
        g_assert_cmpuint(vec->dest.number, ==, cases[n].number);
        g_assert_cmphex(vec->mask, ==, cases[n].mask);
    }
}

static void test_vector_repeat_and_constant_lanes(void)
{
    /*
     * The shell's vertex program, the GXP at libpaf.elf offset 0x2e3270, which
     * psp2shaderperf lists as
     *  0 mov.f32 o4.xy, sa0.xy                 2 mul.f32 o0.xy, pa0.xy, {1, 1}
     *  1 mov.f32 o6.xy, sa2.xy                 3 mul.f32 o2.xy, {1, 1}, {1, 1}
     * Its first word repeats the move once. Source 1 of its last word is in the
     * extended immediate bank, but both written lanes select constants.
     */
    uint32_t temp[124] = { 0 }, output[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 }, secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t internal[16] = { 0 };
    SgxVecRegisters regs = {
        .bank = { temp, output, primary, secondary },
        .words = { ARRAY_SIZE(temp), SGX_USSE_REGISTERS, SGX_USSE_REGISTERS, SGX_USSE_REGISTERS },
        .internal = internal,
    };
    SgxVecInsn vec[SGX_VEC_OPS];
    Error *err = NULL;

    for (unsigned n = 0; n < 4; n++) {
        secondary[n] = float_bits(n + 1);
    }
    g_assert_cmpuint(sgx_vec_decode(0x38801521c3080000, vec, &error_abort), ==, 2);
    g_assert_cmpuint(vec[0].dest.number, ==, 4);
    g_assert_cmpuint(vec[1].dest.number, ==, 6);
    g_assert_cmpuint(vec[1].src[0].number, ==, 2);
    g_assert_true(sgx_vec_execute(vec, 2, &regs, &error_abort));
    for (unsigned n = 0; n < 4; n++) {
        g_assert_cmphex(output[4 + n], ==, float_bits(n + 1));
    }
    vector_run(&regs, 0x0883118190568001, 1);
    g_assert_cmphex(output[2], ==, float_bits(1.0f));
    g_assert_cmphex(output[3], ==, float_bits(1.0f));
    /* The same word with source 1 lanes xx reads the bank. */
    g_assert_false(sgx_vec_decode(0x0883118190400001, vec, &err));
    g_assert_nonnull(strstr(error_get_pretty(err), "bank not modelled"));
    error_free(err);
}

static void test_vector_move_swizzle(void)
{
    /*
     * The Settings application's vertex program brackets a move repeated three
     * times with SMLSI: source 1 steps by the swizzle 0x0e (2, 3, 0) instead of
     * by one register, then fa14000001010101 restores the increments.
     */
    SgxVecInsn vec[SGX_VEC_OPS];
    uint8_t offsets[SGX_VEC_OPS];
    bool swizzle = false;
    Error *err = NULL;

    g_assert_false(sgx_moe_decode(0x3880252183080080, offsets, &swizzle, &error_abort));
    g_assert_true(sgx_moe_decode(0xfa10000201010e01, offsets, &swizzle, &error_abort));
    g_assert_true(swizzle);
    g_assert_cmpuint(sgx_vec_decode_moe(0x3880252183080080, offsets, vec, &error_abort), ==, 3);
    for (unsigned n = 0; n < 3; n++) {
        static const unsigned source[3] = { 8, 10, 4 };

        g_assert_cmpuint(vec[n].dest.number, ==, 4 + n * 2);
        g_assert_cmpuint(vec[n].src[0].number, ==, source[n]);
    }
    g_assert_cmpuint(sgx_vec_decode(0x3880252183080080, vec, &error_abort), ==, 3);
    g_assert_cmpuint(vec[2].src[0].number, ==, 8);
    g_assert_true(sgx_moe_decode(0xfa14000001010101, offsets, &swizzle, &error_abort));
    g_assert_false(swizzle);
    /*
     * A game's vertex program swizzles by 0, 2, 3 (0x38) and keeps it for the VPCK
     * after its repeated move: run once, that reads source 1 unmoved. Under the
     * Settings swizzle, whose first offset is 2, the VPCK is rejected.
     */
    g_assert_true(sgx_moe_decode(0xfa10000201013801, offsets, &swizzle, &error_abort));
    g_assert_cmpuint(offsets[0], ==, 0);
    g_assert_cmpuint(offsets[1], ==, 2);
    g_assert_cmpuint(sgx_vec_decode_moe(0x40c00dbcaf998002, offsets, vec, &error_abort), ==, 1);
    g_assert_true(sgx_moe_decode(0xfa10000201010e01, offsets, &swizzle, &error_abort));
    g_assert_cmpuint(sgx_vec_decode_moe(0x40c00dbcaf998002, offsets, vec, &err), ==, 0);
    g_assert_nonnull(strstr(error_get_pretty(err), "SMLSI swizzle offset 2"));
    error_free(err);
    err = NULL;
    /* A destination swizzle is a MOE control word, and one not modelled. */
    g_assert_true(sgx_moe_decode(0xfa10000801010101, offsets, &swizzle, &err));
    g_assert_nonnull(err);
    error_free(err);
}

static void test_vector_conditional_move(void)
{
    /*
     * InitialSetup's vertex program, which psp2shaderperf lists as
     * cmov.ltzero.f32 i0.x, r6.x, o0.x, o2.x. LTZERO is non-zero AND
     * negative, so -0 selects source 2.
     */
    static const float cases[][2] = {
        { -1.0f, 10.0f }, { -0.0f, 20.0f }, { 0.0f, 20.0f }, { 2.0f, 20.0f },
    };
    uint32_t temp[124] = { 0 }, output[SGX_USSE_REGISTERS] = { 0 };
    uint32_t primary[SGX_USSE_REGISTERS] = { 0 }, secondary[SGX_USSE_REGISTERS] = { 0 };
    uint32_t internal[16] = { 0 };
    SgxVecRegisters regs = {
        .bank = { temp, output, primary, secondary },
        .words = { ARRAY_SIZE(temp), SGX_USSE_REGISTERS, SGX_USSE_REGISTERS, SGX_USSE_REGISTERS },
        .internal = internal,
    };
    SgxVecInsn vec[SGX_VEC_OPS];
    Error *err = NULL;

    output[0] = float_bits(10.0f);
    output[2] = float_bits(20.0f);
    for (size_t n = 0; n < ARRAY_SIZE(cases); n++) {
        temp[6] = float_bits(cases[n][0]);
        vector_run(&regs, 0x38c04d0051f03001, 1);
        g_assert_cmphex(internal[0], ==, float_bits(cases[n][1]));
    }
    /*
     * The swizzle selects sources 1 and 2 only. With yyyy the lane moves o0.y
     * or o2.y and still tests r6.x.
     */
    output[1] = float_bits(30.0f);
    output[3] = float_bits(40.0f);
    for (size_t n = 0; n < ARRAY_SIZE(cases); n++) {
        temp[6] = float_bits(cases[n][0]);
        temp[7] = float_bits(cases[n][1] == 10.0f ? 1.0f : -1.0f);
        vector_run(&regs, 0x38c04d0851f03001, 1);
        g_assert_cmphex(internal[0], ==, float_bits(cases[n][1] + 20.0f));
    }

    /*
     * SceShell's per-instance phase writes xyzw through xxxx, as 38c24d807ff7c035
     * does: every lane tests its own channel of r6 and moves o0.x or o2.x.
     */
    temp[6] = float_bits(-1.0f);
    temp[7] = float_bits(3.0f);
    temp[8] = float_bits(-2.0f);
    temp[9] = float_bits(0.0f);
    vector_run(&regs, 0x38c04d005ff03001, 1);
    g_assert_cmphex(internal[0], ==, float_bits(10.0f));
    g_assert_cmphex(internal[1], ==, float_bits(20.0f));
    g_assert_cmphex(internal[2], ==, float_bits(10.0f));
    g_assert_cmphex(internal[3], ==, float_bits(20.0f));

    /* S0ULSEL puts source 0's third channel on every lane. */
    g_assert_cmpuint(sgx_vec_decode(0x38e04d0051f03001, vec, &err), ==, 0);
    g_assert_nonnull(strstr(error_get_pretty(err), "conditional vector move modifiers"));
    error_free(err);
}

static void test_vector_rejects(void)
{
    static const struct {
        uint64_t insn;
        const char *error;
    } decode[] = {
        /* The first MAD with a per-channel predicate. */
        { 0x03800886a004965b, "predicate" },
        /* The lighting pass's min.f32 i1.x, i1.x, sa108.y as DSX. */
        { 0x08a418843f443f76, "operation 3" },
        /* A repeated move. */
        { 0x38801d0003f80f40, "repeated" },
        /*
         * The lighting pass's dot.f32 i2.x, i0.xyz, i0.xyz +mov.f32 i1.xyz, sa8.xyz
         * with the reserved standard OP2 0, with the dot into i2.xy and with the
         * move into i2; its mul.f32 r4.xy, i1.xy, i1.xy +log.f32 i2.x, i1.---w
         * with SRCCFG 3.
         */
        { 0x20842100efa10084, "reserved dual-issue" },
        { 0x20842100efb50184, "into lanes 0x3" },
        { 0x20842100efd50084, "overlapping" },
        { 0x20843d0c205714fd, "source configuration 3" },
    }, execute[] = {
        /* mov.f32 sa42.x from reserved constant 50 and from constant z. */
        { 0x38820d0a41540c80, "FPCONSTANT 50" },
        { 0x38820d1241540040, "channel 2" },
    };
    uint32_t words[SGX_USSE_REGISTERS] = { 0 }, internal[16] = { 0 };
    SgxVecRegisters regs = {
        .bank = { words, words, words, words },
        .words = { 124, SGX_USSE_REGISTERS, SGX_USSE_REGISTERS, SGX_USSE_REGISTERS },
        .internal = internal,
    };
    SgxVecInsn vec[SGX_VEC_OPS];
    Error *err = NULL;

    /* The move from Taylor-series constant 28 with swizzle yyyy: 1/(6! * 64). */
    vector_run(&regs, 0x38820d0a41540700, 1);
    g_assert_cmphex(words[42], ==, 0x37b60b61);

    /*
     * An F16 scalar result into the unified store fills its register's two halves:
     * rsq r6.xy +add i0.xyz from the lighting pass, and a game's mov i-register
     * +sum-of-squares into a unified-store register.
     */
    g_assert_true(sgx_vec_decode(0x24a46410c0d113a3, vec, &error_abort));
    g_assert_cmpuint(vec[0].op, ==, SGX_VEC_RSQ);
    g_assert_cmpuint(vec[0].mask, ==, 3);
    /* A dot product into FPINTERNAL lane y alone. */
    g_assert_true(sgx_vec_decode(0x20841812a0140502, vec, &error_abort));
    g_assert_cmpuint(vec[0].op, ==, SGX_VEC_DOT);
    g_assert_cmpuint(vec[0].dest.bank, ==, SGX_VEC_INTERNAL);
    g_assert_cmpuint(vec[0].mask, ==, 2);
    /*
     * A game's frontend skinning pass: a scalar result through the
     * unified-store slot into FPINTERNAL, which writes xyz like any result there.
     */
    g_assert_true(sgx_vec_decode(0x20807800df8900a2, vec, &error_abort));
    g_assert_cmpuint(vec[1].dest.bank, ==, SGX_VEC_INTERNAL);
    g_assert_cmpuint(vec[1].mask, ==, 7);
    g_assert_true(sgx_vec_decode(0x20a4510290080382, vec, &error_abort));
    g_assert_cmpuint(vec[1].op, ==, SGX_VEC_DOT);
    g_assert_cmpuint(vec[1].mask, ==, 3);
    g_assert_cmpuint(vec[0].op, ==, SGX_VEC_MOV);

    for (size_t n = 0; n < ARRAY_SIZE(decode); n++) {
        g_assert_false(sgx_vec_decode(decode[n].insn, vec, &err));
        g_assert_nonnull(strstr(error_get_pretty(err), decode[n].error));
        error_free(err);
        err = NULL;
    }
    for (size_t n = 0; n < ARRAY_SIZE(execute); n++) {
        g_assert_cmpuint(sgx_vec_decode(execute[n].insn, vec, &error_abort), ==, 1);
        g_assert_false(sgx_vec_execute(vec, 1, &regs, &err));
        g_assert_nonnull(strstr(error_get_pretty(err), execute[n].error));
        error_free(err);
        err = NULL;
    }
}

static void test_texture_f16(void)
{
    /* libpaf's dependent texture state at 8x2: R000 puts each texel in alpha. */
    const uint32_t words[4] = { 0x03e01490, 0x6b007001, 0x1000, 0xe0000000 };
    const uint32_t odd[4] = { 0x03e01490, 0x6b006001, 0x1000, 0xe0000000 };
    uint8_t texels[8 * 2 * 2], rgba[8 * 2 * 8], expected[8] = { 0 };
    SgxTextureLayout layout;

    for (unsigned n = 0; n < sizeof(texels); n++) {
        texels[n] = n + 1;
    }
    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_true(layout.f16);
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_F16_R000);
    g_assert_cmpuint(layout.width, ==, 8);
    g_assert_cmpuint(layout.height, ==, 2);
    g_assert_cmpuint(layout.levels, ==, 1);
    g_assert_cmpuint(layout.index_bytes, ==, sizeof(texels));
    g_assert_cmpuint(layout.palette_bytes, ==, 0);
    g_assert_cmpuint(sgx_texture_decoded_bytes(&layout), ==, sizeof(rgba));
    sgx_texture_decode(&layout, texels, NULL, rgba);
    for (unsigned n = 0; n < 16; n++) {
        memcpy(expected + 6, texels + n * 2, 2);
        g_assert_cmpmem(rgba + n * 8, 8, expected, 8);
    }

    /*
     * A LINEAR texture's implicit stride is its width rounded up to a multiple
     * of 8 texels (GPU User's Guide, "Linear Textures"): the 7x2 texture reads
     * whole padded rows and its second row starts at texel 8.
     */
    g_assert_true(sgx_texture_layout(odd, &layout, &error_abort));
    g_assert_cmpuint(layout.index_bytes, ==, sizeof(texels));
    g_assert_cmpuint(sgx_texture_decoded_bytes(&layout), ==, 7 * 2 * 8);
    sgx_texture_decode(&layout, texels, NULL, rgba);
    for (unsigned n = 0; n < 14; n++) {
        memcpy(expected + 6, texels + (n / 7 * 8 + n % 7) * 2, 2);
        g_assert_cmpmem(rgba + n * 8, 8, expected, 8);
    }
}

static void test_texture_p4(void)
{
    static const uint8_t indices[] = { 0x21, 0xf3, 0xff, 0xff, 0x54, 0xf6, 0xff, 0xff };
    const uint32_t words[4] = { 0x80001490, 0x74002001, 0x1000, 0x80000080 };
    uint8_t palette[64], rgba[3 * 2 * 4];
    SgxTextureLayout layout;

    for (unsigned n = 0; n < 16; n++) {
        palette[n * 4] = n;
        palette[n * 4 + 1] = 2 * n;
        palette[n * 4 + 2] = 3 * n;
        palette[n * 4 + 3] = 17 * n;
    }
    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.width, ==, 3);
    g_assert_cmpuint(layout.height, ==, 2);
    g_assert_cmpuint(layout.index_bytes, ==, sizeof(indices));
    g_assert_cmpuint(layout.palette_bytes, ==, sizeof(palette));
    /* The low nibble comes first and the next row skips the padding texels. */
    sgx_texture_decode(&layout, indices, palette, rgba);
    g_assert_cmpmem(rgba, sizeof(rgba), palette + 4, sizeof(rgba));
    g_assert_false((layout.addr_u == SGX_TEXTURE_ADDR_REPEAT) || (layout.addr_v == SGX_TEXTURE_ADDR_REPEAT));
    {
        /*
         * SceDbRecovery's P8 repeats in U and clamps in V; Settings' 960x544 P8 has POINT
         * filters. A mip-filtered palette texture stays unmodelled.
         */
        const uint32_t repeat[4] = { 0x80001410, 0x7503f00d, 0x1000, 0x80000080 };
        const uint32_t point[4] = { 0x83e00090, 0x753bf21f, 0x70a00200, 0x81c29fe9 };
        const uint32_t mip[4] = { 0x80001690, 0x7503f00d, 0x1000, 0x80000080 };
        Error *err = NULL;

        g_assert_true(sgx_texture_layout(repeat, &layout, &error_abort));
        g_assert_cmpuint(layout.width, ==, 64);
        g_assert_cmpuint(layout.height, ==, 14);
        g_assert_true((layout.addr_u == SGX_TEXTURE_ADDR_REPEAT));
        g_assert_false((layout.addr_v == SGX_TEXTURE_ADDR_REPEAT));
        g_assert_cmpuint(layout.index_bytes, ==, 64 * 14);
        g_assert_cmpuint(layout.palette_bytes, ==, 1024);
        g_assert_true(sgx_texture_layout(point, &layout, &error_abort));
        g_assert_true(layout.mag_nearest && layout.min_nearest);
        g_assert_cmpuint(layout.width, ==, 960);
        g_assert_cmpuint(layout.height, ==, 544);
        g_assert_cmpuint(layout.index_bytes, ==, 960 * 544);
        g_assert_false(sgx_texture_layout(mip, &layout, &err));
        error_free(err);
    }

    for (unsigned n = 0; n < 4; n++) {
        uint32_t changed[4];
        Error *err = NULL;

        memcpy(changed, words, sizeof(changed));
        changed[n] ^= n == 1 ? 1 << 29 : n == 3 ? 1 << 28 : 1;
        g_assert_false(sgx_texture_layout(changed, &layout, &err));
        error_free(err);
    }
}

static void test_texture_f16_rgba(void)
{
    /* 8x2 F16F16F16F16 with SWIZ_RGBA and POINT filters: words A, B, G, R per texel. */
    static const uint32_t words[4] = { 0x03e00090, 0x7b007001, 0x1000, 0xa0000000 };
    static const uint32_t narrow[4] = { 0x03e00090, 0x7b006001, 0x1000, 0xa0000000 };
    static const uint32_t unnormalized[4] = { 0x03e00090, 0x7b007001, 0x1000, 0x20000000 };
    uint8_t texels[16 * 8], rgba[16 * 8];
    SgxTextureLayout layout;
    Error *err = NULL;

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_true(layout.f16);
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_F16F16F16F16_RGBA);
    g_assert_true(layout.mag_nearest && layout.min_nearest);
    g_assert_cmpuint(layout.index_bytes, ==, sizeof(texels));
    for (unsigned n = 0; n < 16; n++) {
        for (unsigned k = 0; k < 4; k++) {
            stw_le_p(texels + n * 8 + k * 2, n << 4 | k);
        }
    }
    sgx_texture_decode(&layout, texels, NULL, rgba);
    for (unsigned n = 0; n < 16; n++) {
        for (unsigned k = 0; k < 4; k++) {
            g_assert_cmpuint(lduw_le_p(rgba + n * 8 + k * 2), ==, n << 4 | (3 - k));
        }
    }

    /* A 7x2 texture reads the same padded rows; RGBA without NORM is not modelled. */
    g_assert_true(sgx_texture_layout(narrow, &layout, &error_abort));
    g_assert_cmpuint(layout.index_bytes, ==, sizeof(texels));
    g_assert_false(sgx_texture_layout(unnormalized, &layout, &err));
    error_free(err);
}

static void test_texture_render_targets(void)
{
    /*
     * The lighting pass's two dependent reads at 8x2: the U8888 normal map with
     * LINEAR filters, REPEAT addressing and SWIZ_ABGR (live 03e01400 6c03f03f),
     * and the F16F16F16F16 target with LINEAR filters and CLAMP addressing
     * (live 03e01490 7b03f03f).
     */
    static const uint32_t normal_map[4] = { 0x03e01400, 0x6c007001, 0x1000, 0x80000000 };
    static const uint32_t narrow[4] = { 0x03e01400, 0x6c006001, 0x1000, 0x80000000 };
    static const uint32_t target[4] = { 0x03e01490, 0x7b007001, 0x1000, 0xa0000000 };
    uint8_t texels[16 * 4], rgba[16 * 4];
    SgxTextureLayout layout;
    Error *err = NULL;

    g_assert_true(sgx_texture_layout(normal_map, &layout, &error_abort));
    g_assert_false(layout.f16);
    g_assert_false(layout.mag_nearest || layout.min_nearest);
    g_assert_true((layout.addr_u == SGX_TEXTURE_ADDR_REPEAT));
    g_assert_true((layout.addr_v == SGX_TEXTURE_ADDR_REPEAT));
    g_assert_cmpuint(layout.index_bytes, ==, sizeof(texels));
    g_assert_cmpuint(layout.palette_bytes, ==, 0);
    for (unsigned n = 0; n < sizeof(texels); n++) {
        texels[n] = n;
    }
    sgx_texture_decode(&layout, texels, NULL, rgba);
    g_assert_cmpmem(rgba, sizeof(rgba), texels, sizeof(texels));
    g_assert_true(sgx_texture_layout(narrow, &layout, &error_abort));
    g_assert_cmpuint(layout.index_bytes, ==, sizeof(texels));

    g_assert_true(sgx_texture_layout(target, &layout, &error_abort));
    g_assert_true(layout.f16);
    g_assert_false(layout.mag_nearest || layout.min_nearest);
    g_assert_false((layout.addr_u == SGX_TEXTURE_ADDR_REPEAT));
    g_assert_false((layout.addr_v == SGX_TEXTURE_ADDR_REPEAT));

    /*
     * The blur pass's reads: the U8888 lighting target with LINEAR filters and
     * CLAMP addressing (live 03e01490 6c03f03f) and the 8x8 jitter texture with
     * POINT filters and REPEAT addressing (live 03e00000 6c007007).
     */
    static const uint32_t lit[4] = { 0x03e01490, 0x6c007001, 0x1000, 0x80000000 };
    static const uint32_t jitter[4] = { 0x03e00000, 0x6c007007, 0x1000, 0x80000000 };
    g_assert_true(sgx_texture_layout(lit, &layout, &error_abort));
    g_assert_false(layout.f16);
    g_assert_false(layout.mag_nearest || layout.min_nearest);
    g_assert_false((layout.addr_u == SGX_TEXTURE_ADDR_REPEAT));
    g_assert_false((layout.addr_v == SGX_TEXTURE_ADDR_REPEAT));
    g_assert_true(sgx_texture_layout(jitter, &layout, &error_abort));
    g_assert_cmpuint(layout.width, ==, 8);
    g_assert_cmpuint(layout.height, ==, 8);
    g_assert_true(layout.mag_nearest && layout.min_nearest);
    g_assert_true((layout.addr_u == SGX_TEXTURE_ADDR_REPEAT));
    g_assert_true((layout.addr_v == SGX_TEXTURE_ADDR_REPEAT));

    /*
     * The draw after the initial setup's iris material reads a 960x544
     * U8U8U8U8 ABGR texture with LINEAR filters, REPEAT u and CLAMP v
     * addressing (live 03e01410 6c3bf21f 61dfe000 80000000): each axis takes
     * its own address mode.
     */
    static const uint32_t screen[4] = { 0x03e01410, 0x6c3bf21f, 0x1000, 0x80000000 };
    g_assert_true(sgx_texture_layout(screen, &layout, &error_abort));
    g_assert_cmpuint(layout.width, ==, 960);
    g_assert_cmpuint(layout.height, ==, 544);
    g_assert_true((layout.addr_u == SGX_TEXTURE_ADDR_REPEAT));
    g_assert_false((layout.addr_v == SGX_TEXTURE_ADDR_REPEAT));
    g_assert_cmpuint(layout.index_bytes, ==, 960 * 544 * 4);

    /*
     * Unequal filters, CLAMP u with FLIP v and FLIP on both axes decode since
     * every texture takes its own filters and mirror modes; ANISOPOINT filters do
     * not. MIPMAPCLAMP 13 and 14, which the guide reserves, and five levels of an
     * 8x2 texture decode with the chain ending at its 1x1 level, fourth: the DevKit
     * sampled such textures.
     */
    static const uint32_t accepted[] = { 0x03e01000, 0x03e01488, 0x03e00048 };
    static const uint32_t rejected[] = { 0x03e03c00 };
    static const uint32_t past_chain[] = { 0x03fa1400, 0x03fc1400, 0x03e81400 };
    for (unsigned n = 0; n < ARRAY_SIZE(accepted); n++) {
        const uint32_t changed[4] = { accepted[n], 0x6c007001, 0x1000, 0x80000000 };

        g_assert_true(sgx_texture_layout(changed, &layout, &error_abort));
    }
    for (unsigned n = 0; n < ARRAY_SIZE(rejected); n++) {
        const uint32_t changed[4] = { rejected[n], 0x6c007001, 0x1000, 0x80000000 };

        g_assert_false(sgx_texture_layout(changed, &layout, &err));
        error_free(err);
        err = NULL;
    }
    for (unsigned n = 0; n < ARRAY_SIZE(past_chain); n++) {
        const uint32_t changed[4] = { past_chain[n], 0x6c007001, 0x1000, 0x80000000 };

        g_assert_true(sgx_texture_layout(changed, &layout, &error_abort));
        g_assert_cmpuint(layout.levels, ==, 4);
    }
    /*
     * DADJUST is zero at 31 and counts eighths from -3.875. The bias only
     * chooses between mip levels, so a texture supplying one level samples the same texels
     * whatever it asks for: the home screen's own textures carry DADJUST 0 with
     * MIPMAPCLAMP 0.
     */
    static const uint32_t biased[4] = { 0x03c01400, 0x6c007001, 0x1000, 0x80000000 };
    g_assert_true(sgx_texture_layout(biased, &layout, &error_abort));
    g_assert_cmpuint(layout.levels, ==, 1);
    g_assert_cmpuint(layout.dadjust, ==, 31);
    /* Over a mip chain the bias is kept for the sampler: DADJUST 30 is -1/8. */
    static const uint32_t chain[4] = { 0x03c21400, 0x6c007001, 0x1000, 0x80000000 };
    g_assert_true(sgx_texture_layout(chain, &layout, &error_abort));
    g_assert_cmpuint(layout.levels, ==, 2);
    g_assert_cmpuint(layout.dadjust, ==, 30);
}

/*
 * A game's first scene samples a 256x256 PVRT-II 4bpp texture: TEXFEXT,
 * TEXTYPE 2D, USIZE and VSIZE 8, nine levels under DADJUST 24.
 */
static void test_texture_pvrtc(void)
{
    static const uint32_t words[4] = { 0x83101600, 0x03080008, 0x632e4060, 0x80000000 };
    SgxTextureLayout layout;
    size_t bytes = 0;

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_PVRTII4BPP);
    g_assert_cmpuint(layout.width, ==, 256);
    g_assert_cmpuint(layout.height, ==, 256);
    g_assert_cmpuint(layout.levels, ==, 9);
    g_assert_cmpuint(layout.dadjust, ==, 24);
    g_assert_false(layout.f16);
    /* Half a byte a texel, each level at least one 4x4 word (GPU User's Guide). */
    for (unsigned level = 0; level < 9; level++) {
        bytes += MAX(256u >> level, 4u) * MAX(256u >> level, 4u) / 2;
    }
    g_assert_cmpuint(layout.index_bytes, ==, bytes);
    g_assert_cmpuint(sgx_texture_decoded_bytes(&layout), ==, (256 * 256 * 4 * 4 - 4) / 3);
}

static void test_texture_bc3(void)
{
    /* A game's second texture: 256x256 BC3 (TEXFORMAT 7 with TEXFEXT). */
    static const uint32_t words[4] = { 0x83101600, 0x07080008, 0x63314060, 0x80000000 };
    static const uint16_t colors[4] = { 0xf800, 0x07e0, 0x001f, 0xffff };
    static const uint8_t expect[4][4] = {
        { 255, 0, 0 }, { 0, 255, 0 }, { 0, 0, 255 }, { 255, 255, 255 },
    };
    SgxTextureLayout layout;
    uint8_t blocks[4][16] = {};
    uint8_t rgba[8 * 8 * 4];
    size_t bytes = 0;

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_BC3);
    g_assert_cmpuint(layout.width, ==, 256);
    g_assert_cmpuint(layout.height, ==, 256);
    g_assert_cmpuint(layout.levels, ==, 9);
    /* Sixteen bytes a 4x4 block, at least one block a level. */
    for (unsigned level = 0; level < 9; level++) {
        bytes += MAX(64u >> level, 1u) * MAX(64u >> level, 1u) * 16;
    }
    g_assert_cmpuint(layout.index_bytes, ==, bytes);

    /*
     * An 8x8 level: four blocks in Morton order, y in the low bit, so the
     * second block is the lower left one. Each block is one solid colour;
     * the first texel of the first block takes interpolated alpha code 2 of
     * 255 and 0, (6 * 255 + 0 + 3) / 7 rounded to nearest as on the DevKit,
     * and all others code 1, alpha 0.
     */
    for (unsigned i = 0; i < 4; i++) {
        blocks[i][0] = 255;
        blocks[i][1] = 0;
        for (unsigned texel = 0; texel < 16; texel++) {
            const unsigned bit = 16 + texel * 3;
            const unsigned code = i == 0 && texel == 0 ? 2 : 1;
            uint64_t alpha = ldq_le_p(blocks[i]);

            alpha |= (uint64_t)code << bit;
            stq_le_p(blocks[i], alpha);
        }
        stw_le_p(blocks[i] + 8, colors[i]);
        stw_le_p(blocks[i] + 10, 0);
    }
    layout.width = layout.height = 8;
    layout.levels = 1;
    sgx_texture_decode(&layout, &blocks[0][0], NULL, rgba);
    for (unsigned y = 0; y < 8; y++) {
        for (unsigned x = 0; x < 8; x++) {
            const unsigned block = (y >= 4) | (x >= 4) << 1;
            const uint8_t *texel = rgba + (y * 8 + x) * 4;

            g_assert_cmpmem(texel, 3, expect[block], 3);
            g_assert_cmpuint(texel[3], ==, x == 0 && y == 0 ? 219 : 0);
        }
    }
}

static void test_texture_x8u24(void)
{
    /*
     * A game's depth read-back: NP2_STRIDE_EXT X8U24, 768x384, POINT and CLAMP,
     * with a stride of 768 packed into DOUTT0. A 4x2 corner with a stride of 6 checks
     * the decode.
     */
    static const uint32_t words[4] = { 0x00be0e90, 0xd52ff17f, 0x62520000, 0x80000000 };
    static const uint32_t zs[2 * 6] = {
        0x00000000, 0x00ffffff, 0x01800000, 0xff400000, 0xdeadbeef, 0xdeadbeef,
        0x00000001, 0x02000000, 0x00c00000, 0x00ffffff, 0xdeadbeef, 0xdeadbeef,
    };
    SgxTextureLayout layout;
    float texels[4 * 2 * 2];

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_X8U24);
    g_assert_cmpuint(layout.width, ==, 768);
    g_assert_cmpuint(layout.height, ==, 384);
    g_assert_cmpuint(layout.stride, ==, 768);
    g_assert_cmpuint(layout.levels, ==, 1);
    g_assert_true(layout.mag_nearest && layout.min_nearest && !(layout.addr_u == SGX_TEXTURE_ADDR_REPEAT) && !(layout.addr_v == SGX_TEXTURE_ADDR_REPEAT));
    g_assert_true(layout.f32 && !layout.f16);
    g_assert_cmpuint(layout.index_bytes, ==, 768 * 384 * 4);
    g_assert_cmpuint(sgx_texture_decoded_bytes(&layout), ==, 768 * 384 * 8);

    layout.width = 4;
    layout.height = 2;
    layout.stride = 6;
    sgx_texture_decode(&layout, (const uint8_t *)zs, NULL, (uint8_t *)texels);
    g_assert_cmpfloat(texels[0], ==, 0.0f);
    g_assert_cmpfloat(texels[2], ==, 1.0f);
    g_assert_cmpfloat(texels[4], ==, 0x800000 / 16777215.0f);
    g_assert_cmpfloat(texels[5], ==, 1.0f);
    g_assert_cmpfloat(texels[7], ==, 255.0f);
    g_assert_cmpfloat(texels[8], ==, 1 / 16777215.0f);
    g_assert_cmpfloat(texels[11], ==, 2.0f);
    g_assert_cmpfloat(texels[14], ==, 1.0f);
}

static void test_texture_s8888(void)
{
    /* The second word of a game's 768-wide F32F32 G-buffer as a 1536-wide S8888. */
    static const uint32_t words[4] = { 0x00000090, 0x6d5ff17f, 0x628800c4, 0x80000000 };
    static const uint8_t texel[4] = { 0x7f, 0x81, 0x80, 0x00 };
    SgxTextureLayout layout;
    uint16_t half[4];

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_S8S8S8S8_ABGR);
    g_assert_cmpuint(layout.width, ==, 1536);
    g_assert_cmpuint(layout.height, ==, 384);
    g_assert_true(layout.f16);
    layout.width = layout.height = 1;
    sgx_texture_decode(&layout, texel, NULL, (uint8_t *)half);
    g_assert_cmphex(half[0], ==, 0x3c00);     /* 1.0 */
    g_assert_cmphex(half[1], ==, 0xbc00);     /* -1.0 */
    g_assert_cmphex(half[2], ==, 0xbc00);     /* -128 clamps to -1.0 */
    g_assert_cmphex(half[3], ==, 0x0000);
}

static void test_texture_gamma(void)
{
    /* The first word of a game's G-buffer as a 1536-wide U8888 with DOUTT0 GAMMA. */
    static const uint32_t words[4] = { 0x08000090, 0x6c5ff17f, 0x628800c0, 0x80000000 };
    static const uint8_t texel[4] = { 0xff, 0x80, 0x0a, 0x80 };
    SgxTextureLayout layout;
    uint16_t half[4];

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_U8U8U8U8_ABGR);
    g_assert_cmpuint(layout.width, ==, 1536);
    g_assert_true(layout.gamma);
    g_assert_true(layout.f16);
    layout.width = layout.height = 1;
    sgx_texture_decode(&layout, texel, NULL, (uint8_t *)half);
    g_assert_cmphex(half[0], ==, 0x3c00);     /* 1.0 */
    g_assert_cmphex(half[1], ==, 0x32e8);     /* sRGB 128: 0.2158 */
    g_assert_cmphex(half[2], ==, 0x1a37);     /* sRGB 10, the linear segment: 0.003035 */
    g_assert_cmphex(half[3], ==, 0x3804);     /* alpha as stored: 128/255 */
}

static void test_texture_gamma_bc3(void)
{
    /* A game's 32x32 BC3 cube map with DOUTT0 GAMMA. */
    static const uint32_t words[4] = { 0x8bea1690, 0x47050005, 0x62f3c060, 0x80000000 };
    uint8_t block[16] = { 255, 255 };
    SgxTextureLayout layout;
    uint16_t half[4 * 4 * 4];

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_BC3);
    g_assert_cmpuint(layout.width, ==, 32);
    g_assert_true(layout.cube);
    g_assert_true(layout.gamma);
    g_assert_true(layout.f16);

    /* One solid 4x4 block, colour 0 at red 16 of 31, sRGB 132: 0.2307 linear. */
    stw_le_p(block + 8, 0x8000);
    stw_le_p(block + 10, 0x8000);
    layout.width = layout.height = 4;
    layout.levels = 1;
    layout.cube = false;
    sgx_texture_decode(&layout, block, NULL, (uint8_t *)half);
    for (unsigned t = 0; t < 16; t++) {
        g_assert_cmphex(half[t * 4], ==, 0x3362);
        g_assert_cmphex(half[t * 4 + 1], ==, 0);
        g_assert_cmphex(half[t * 4 + 2], ==, 0);
        g_assert_cmphex(half[t * 4 + 3], ==, 0x3c00);   /* alpha as stored */
    }
}

static void test_texture_cube_twiddled(void)
{
    /* A game's 32x32 U8888 cube map with DOUTT0 GAMMA, mip-mapped. */
    static const uint32_t words[4] = { 0x0bea1690, 0x4c050005, 0x6326c060, 0x80000000 };
    SgxTextureLayout layout;
    /* Face alphas 0, 51, ... 255 of 255 as halves. */
    static const uint16_t alpha[6] = { 0x0000, 0x3266, 0x3666, 0x38cd, 0x3a66, 0x3c00 };
    uint8_t texels[6][4][4] = {};
    uint16_t half[6][4][4];

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_U8U8U8U8_ABGR);
    g_assert_cmpuint(layout.width, ==, 32);
    g_assert_true(layout.cube);
    g_assert_true(layout.twiddled);
    g_assert_true(layout.gamma);
    /* 32x32 down to 1x1 at four bytes, 5460 bytes, on 2 KiB. */
    g_assert_cmpuint(layout.face_bytes, ==, 6144);

    /* 2x2 faces, one level: the twiddled second texel is x 0, y 1. */
    layout.width = layout.height = 2;
    layout.levels = 1;
    layout.face_bytes = sizeof(texels[0]);
    for (unsigned face = 0; face < 6; face++) {
        texels[face][1][1] = 255;
        texels[face][1][3] = face * 51;
    }
    sgx_texture_decode(&layout, &texels[0][0][0], NULL, (uint8_t *)half);
    for (unsigned face = 0; face < 6; face++) {
        g_assert_cmphex(half[face][2][1], ==, 0x3c00);  /* (0, 1): green one */
        g_assert_cmphex(half[face][1][1], ==, 0);       /* (1, 0) */
        g_assert_cmphex(half[face][2][3], ==, alpha[face]);
    }
}

static void test_texture_tiled(void)
{
    /* A game's 768x384 F16x4 G-buffer, stored by a tiled PBE, read back as a texture. */
    static const uint32_t words[4] = { 0x00000090, 0x9b2ff17f, 0x62640000, 0x80000000 };
    SgxTextureLayout layout;
    g_autofree uint16_t *texels = g_new0(uint16_t, 2 * 1024 * 4);
    g_autofree uint16_t *half = g_new0(uint16_t, 40 * 2 * 4);

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_F16F16F16F16_ABGR);
    g_assert_true(layout.tiled);
    g_assert_true(layout.f16);
    g_assert_cmpuint(layout.width, ==, 768);
    g_assert_cmpuint(layout.height, ==, 384);
    g_assert_cmpuint(layout.index_bytes, ==, 768 * 384 * 8);
    /* 40x2 spans two tiles; texel (33, 1) is the second tile's 33rd. */
    layout.width = 40;
    layout.height = 2;
    for (unsigned k = 0; k < 4; k++) {
        texels[(1024 + 32 + 1) * 4 + k] = 0x3c00 + k;
        texels[(32 + 5) * 4 + k] = 0x4000 + k;
    }
    sgx_texture_decode(&layout, (uint8_t *)texels, NULL, (uint8_t *)half);
    for (unsigned k = 0; k < 4; k++) {
        g_assert_cmphex(half[(40 + 33) * 4 + k], ==, 0x3c00 + k);
        g_assert_cmphex(half[(40 + 5) * 4 + k], ==, 0x4000 + k);
    }
}

static void test_texture_f10(void)
{
    /* A game's 768x384 lighting result, U2F10F10F10, read back with TEXFEXT. */
    static const uint32_t words[4] = { 0x80001490, 0x7a2ff17f, 0x62400000, 0x80000000 };
    /* Red 1.0 (0x1e0), green 2.0 (0x200), blue 0.5 (0x1c0), alpha 2 of 3. */
    const uint32_t texel = 0x1e0 | 0x200 << 10 | 0x1c0 << 20 | 2u << 30;
    SgxTextureLayout layout;
    uint16_t half[4];

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_U2F10F10F10_ABGR);
    g_assert_true(layout.f16);
    g_assert_false(layout.mag_nearest || layout.min_nearest);
    g_assert_cmpuint(layout.width, ==, 768);
    layout.width = layout.height = 1;
    sgx_texture_decode(&layout, (const uint8_t *)&texel, NULL, (uint8_t *)half);
    g_assert_cmphex(half[0], ==, 0x3c00);
    g_assert_cmphex(half[1], ==, 0x4000);
    g_assert_cmphex(half[2], ==, 0x3800);
    g_assert_cmphex(half[3], ==, 0x3955);
}

static void test_texture_cube(void)
{
    /* A game's 64x64 BC1 cube map, mip-mapped to 1x1: faces of 2744 bytes on 2 KiB. */
    static const uint32_t words[4] = { 0x830c1690, 0x45060006, 0x62fea060, 0x80000000 };
    const size_t face = 4096, decoded_face = 5461 * 4;
    SgxTextureLayout layout;
    g_autofree uint8_t *data = NULL;
    g_autofree uint8_t *rgba = NULL;

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_BC1);
    g_assert_true(layout.cube);
    g_assert_cmpuint(layout.width, ==, 64);
    g_assert_cmpuint(layout.levels, ==, 7);
    g_assert_cmpuint(layout.face_bytes, ==, face);
    g_assert_cmpuint(layout.index_bytes, ==, 5 * face + 2744);
    g_assert_cmpuint(sgx_texture_decoded_bytes(&layout), ==, 6 * decoded_face);
    /* Each face's first block is one solid RGB565 colour: blue 1 to 6. */
    data = g_malloc0(layout.index_bytes);
    rgba = g_malloc0(sgx_texture_decoded_bytes(&layout));
    for (unsigned n = 0; n < 6; n++) {
        data[n * face] = data[n * face + 2] = n + 1;
    }
    sgx_texture_decode(&layout, data, NULL, rgba);
    for (unsigned n = 0; n < 6; n++) {
        g_assert_cmpuint(rgba[n * decoded_face + 2], ==, ((n + 1) << 3) | ((n + 1) >> 2));
    }
}

static void test_fragment_cube(void)
{
    /*
     * A game's lighting pass (fragment task 00030b84): a projected G-buffer read,
     * two issued textures, and two SMP UVS samples at F16 directions of the BC1 cube
     * map whose state words it holds in sa2 and again in sa6.
     */
    static const uint64_t code[] = {
        0xfa44070000000000, 0x1040f206a0847000, 0x3020029280400104, 0x102423a6a0c40002,
        0x1040f086a0047043, 0x10240082b0000005, 0x042082a6a0401003, 0xe001888ce0004080,
        0xf920000000000000, 0x10a41386b0c40000, 0xe001888de0004180, 0xf920000100000000,
        0x04a0828ee0200003, 0x04809286a0002003, 0x10a443a660041000, 0x04809286900c3000,
        0x10a4f78960368000, 0xf804014000000000,
    };
    SgxFragmentInterface interface = {
        .issues = 3, .output_f16 = true, .dest_read = true,
        .issue = {
            { .texture_set = 0, .texture_words = 2, .texture_project = true },
            { .texture_set = 0, .texture_words = 2 },
            { .texture_set = 0, .texture_words = 2 },
        },
    };
    SgxFragmentProgram program;

    g_assert_true(sgx_fragment_compile(code, 0, &interface, &program, &error_abort));
    g_assert_cmpint(program.texture_state[0], ==, 2);
    g_assert_cmpint(program.texture_state[1], ==, 6);
    g_assert_cmpuint(program.texture_cube, ==, 3u << 3);
    g_array_unref(program.spirv);
}

static void test_fragment_f32_copy_end(void)
{
    /*
     * A program for a one-float F32 target that ends by copying its result:
     * or.end o0, pa0, #0 (a game's 32x32 pass). PA0 is the issued texture's
     * first F32 word.
     */
    static const uint64_t code[] = { 0x50a50009a0000000 };
    SgxFragmentInterface interface = {
        .issues = 1, .output_f32 = true, .output_one = true,
        .issue = { { .texture_set = 0, .texture_words = 4 } },
    };
    SgxFragmentProgram program;
    Error *err = NULL;

    g_assert_true(sgx_fragment_compile(code, 0, &interface, &program, &error_abort));
    g_array_unref(program.spirv);
    /* An F32F32 target also needs o1. */
    interface.output_one = false;
    g_assert_false(sgx_fragment_compile(code, 0, &interface, &program, &err));
    g_assert_nonnull(strstr(error_get_pretty(err), "F32 output words are unwritten"));
    error_free(err);
}

static void test_fragment_f16_saturate(void)
{
    SgxFragmentInterface interface = f32_colour;
    SgxFragmentProgram program;
    uint32_t bool_type = 0;

    interface.output_f16 = true;
    FRAGMENT(&interface, &program, NULL, UINT64_C(0x40040d7da0198002));
    g_assert_cmpuint(spirv_count(program.spirv, 20), ==, 1);
    g_assert_cmpuint(spirv_count(program.spirv, 184), ==, 4);
    for (guint index = 5; index < program.spirv->len;
         index += g_array_index(program.spirv, uint32_t, index) >> 16) {
        uint32_t opcode = g_array_index(program.spirv, uint32_t, index) & 0xffff;

        if (opcode == 20) {
            bool_type = g_array_index(program.spirv, uint32_t, index + 1);
            g_assert_cmpuint(bool_type, >, 0);
        } else if (opcode == 184) {
            g_assert_cmpuint(g_array_index(program.spirv, uint32_t, index + 1), ==,
                             bool_type);
        }
    }
    g_array_unref(program.spirv);
}

static void test_fragment_reads_dest(void)
{
    /*
     * A game's light accumulation: three F16 samples, then VMAD2 o0, pa1, pa0, o0
     * adds the light into the pixel the F16 target already holds, and nop.end.
     */
    static const uint64_t code[] = {
        0xfa44070000000000, 0x10c0f086b084700f, 0x10c0f106b0847010, 0x10c0f206b084700b,
        0x04800086f00c2289, 0x10800406b084500e, 0x10a5078690846080, 0x04800086f00c2207,
        0x10a40786a0440040, 0x10c00786e00400c2, 0x04809286e0042040, 0x04809286e0082000,
        0x04a0928590001000, 0xf804014000000000,
    };
    SgxFragmentInterface interface = {
        .issues = 3, .output_f16 = true,
        .issue = {
            /* The G-buffer read projected: DOUTI 0x2e801202's TEXPROJ_T. */
            { .texture_set = 0, .texture_words = 2, .texture_project = true },
            { .texture_set = 0, .texture_words = 2 },
            { .texture_set = 0, .texture_words = 2 },
        },
    };
    SgxFragmentProgram program;
    Error *err = NULL;

    g_assert_false(sgx_fragment_compile(code, 0, &interface, &program, &err));
    g_assert_nonnull(strstr(error_get_pretty(err), "read of unwritten word 0 in bank"));
    error_free(err);
    interface.dest_read = true;
    g_assert_true(sgx_fragment_compile(code, 0, &interface, &program, &error_abort));
    g_assert_true(program.reads_dest);
    g_array_unref(program.spirv);
}

static void test_texture_mip_chain(void)
{
    /*
     * The initial setup's iris material samples a 256x8 U8U8U8U8 ARGB texture
     * of four levels with LINEAR filters, MIPFILTER and CLAMP addressing (live
     * 03e61690 6c0ff007 612ab1f0 90000000). Its levels start at texels 0,
     * 256 * 8, 128 * 4 further and 64 * 2 further.
     */
    static const uint32_t iris[4] = { 0x03e61690, 0x6c0ff007, 0x1000, 0x90000000 };
    static const unsigned iris_offsets[] = { 0, 2048, 2560, 2688 };
    /*
     * Table 5 of the GPU User's Guide: a 144x78 LINEAR texture with its full
     * chain of eight levels, here U8 R000 with POINT filters and CLAMP
     * addressing. The offsets between levels follow the enclosing 256x128
     * with widths clamped to 8, and each level's stride is its width rounded
     * up to a multiple of 8.
     */
    static const uint32_t table5[4] = { 0x03ee0090, 0x6008f04d, 0x1000, 0xe0000000 };
    static const unsigned table5_offsets[] = {
        0, 32768, 40960, 43008, 43520, 43648, 43680, 43696,
    };
    /* The iris material's issued texture: 512x256 U8 R000, LINEAR and CLAMP. */
    static const uint32_t issued[4] = { 0x03e01490, 0x601ff0ff, 0x1000, 0xe0000000 };
    /* NOTMIPMAP supplies the top level only, and MIPFILTER alone adds no level. */
    static const uint32_t notmipmap[4] = { 0x03fe1490, 0x601ff0ff, 0x1000, 0xe0000000 };
    static const uint32_t mipfilter[4] = { 0x03e01690, 0x601ff0ff, 0x1000, 0xe0000000 };
    SgxTextureLayout layout;
    uint8_t *texels, *rgba;
    size_t decoded = 0;

    g_assert_true(sgx_texture_layout(iris, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_U8U8U8U8_ARGB);
    g_assert_false(layout.f16);
    g_assert_cmpuint(layout.levels, ==, 4);
    g_assert_true(layout.mip_linear);
    g_assert_false(layout.mag_nearest || layout.min_nearest);
    g_assert_false((layout.addr_u == SGX_TEXTURE_ADDR_REPEAT));
    g_assert_false((layout.addr_v == SGX_TEXTURE_ADDR_REPEAT));
    g_assert_cmpuint(layout.index_bytes, ==, (2688 + 32) * 4);
    g_assert_cmpuint(sgx_texture_decoded_bytes(&layout), ==, (2048 + 512 + 128 + 32) * 4);
    texels = g_malloc(layout.index_bytes);
    rgba = g_malloc(sgx_texture_decoded_bytes(&layout));
    /* Texel n holds the ARGB word a0nnnnnn, so its bytes are blue, green, red and alpha. */
    for (unsigned n = 0; n < layout.index_bytes / 4; n++) {
        stl_le_p(texels + n * 4, 0xa0000000 | n);
    }
    sgx_texture_decode(&layout, texels, NULL, rgba);
    for (unsigned level = 0; level < 4; level++) {
        for (unsigned y = 0; y < 8 >> level; y++) {
            for (unsigned x = 0; x < 256 >> level; x++) {
                const unsigned n = iris_offsets[level] + y * (256 >> level) + x;
                const uint8_t expected[4] = { n >> 16, (uint8_t)(n >> 8), (uint8_t)n, 0xa0 };

                g_assert_cmpmem(rgba + decoded, 4, expected, 4);
                decoded += 4;
            }
        }
    }
    g_free(texels);
    g_free(rgba);

    g_assert_true(sgx_texture_layout(table5, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_U8_R000);
    g_assert_cmpuint(layout.width, ==, 144);
    g_assert_cmpuint(layout.height, ==, 78);
    g_assert_cmpuint(layout.levels, ==, 8);
    g_assert_false(layout.mip_linear);
    g_assert_true(layout.mag_nearest && layout.min_nearest);
    g_assert_cmpuint(layout.index_bytes, ==, 43696 + 8);
    texels = g_malloc(layout.index_bytes);
    rgba = g_malloc(sgx_texture_decoded_bytes(&layout));
    for (unsigned n = 0; n < layout.index_bytes; n++) {
        texels[n] = n ^ n >> 8;
    }
    sgx_texture_decode(&layout, texels, NULL, rgba);
    decoded = 0;
    for (unsigned level = 0; level < 8; level++) {
        const unsigned width = MAX(144 >> level, 1), height = MAX(78 >> level, 1);

        for (unsigned y = 0; y < height; y++) {
            for (unsigned x = 0; x < width; x++) {
                const uint8_t expected[4] = {
                    0, 0, 0, texels[table5_offsets[level] + y * ROUND_UP(width, 8) + x],
                };

                g_assert_cmpmem(rgba + decoded, 4, expected, 4);
                decoded += 4;
            }
        }
    }
    g_assert_cmpuint(decoded, ==, sgx_texture_decoded_bytes(&layout));
    g_free(texels);
    g_free(rgba);

    g_assert_true(sgx_texture_layout(issued, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_U8_R000);
    g_assert_cmpuint(layout.width, ==, 512);
    g_assert_cmpuint(layout.height, ==, 256);
    g_assert_cmpuint(layout.levels, ==, 1);
    g_assert_cmpuint(layout.index_bytes, ==, 512 * 256);
    g_assert_true(sgx_texture_layout(notmipmap, &layout, &error_abort));
    g_assert_cmpuint(layout.levels, ==, 1);
    g_assert_cmpuint(layout.index_bytes, ==, 512 * 256);
    g_assert_true(sgx_texture_layout(mipfilter, &layout, &error_abort));
    g_assert_cmpuint(layout.levels, ==, 1);
    g_assert_true(layout.mip_linear);
}

static void test_texture_u8_1rrr(void)
{
    /*
     * A 64x64 U8 texture with swizzle 5, drawn into the initial setup's target
     * (live 03e01490 6003f03f 612c3650 d0000000): 1RRR in the ABGR result puts
     * the texel in red, green and blue under an alpha of one.
     */
    static const uint32_t words[4] = { 0x03e01490, 0x6003f03f, 0x1000, 0xd0000000 };
    SgxTextureLayout layout;
    uint8_t texels[64 * 64], rgba[64 * 64 * 4];

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_U8_1RRR);
    g_assert_false(layout.f16);
    g_assert_cmpuint(layout.width, ==, 64);
    g_assert_cmpuint(layout.height, ==, 64);
    g_assert_cmpuint(layout.levels, ==, 1);
    g_assert_cmpuint(layout.index_bytes, ==, sizeof(texels));
    g_assert_cmpuint(sgx_texture_decoded_bytes(&layout), ==, sizeof(rgba));
    for (unsigned n = 0; n < sizeof(texels); n++) {
        texels[n] = n * 7;
    }
    sgx_texture_decode(&layout, texels, NULL, rgba);
    for (unsigned n = 0; n < sizeof(texels); n++) {
        const uint8_t expected[4] = { texels[n], texels[n], texels[n], 0xff };

        g_assert_cmpmem(rgba + n * 4, 4, expected, 4);
    }
}

static void test_vec_f16_mask(void)
{
    /*
     * A game's VMAD2 r0 = pa0 * o0 + o0 on F16 lanes with write mask 0xf: an
     * F16 unified-store destination reads bits 0 (x/y) and 2 (z/w) only, so all
     * four lanes are written.
     */
    SgxVecInsn vec[SGX_VEC_OPS];

    g_assert_cmpuint(sgx_vec_decode(0x048097a4500c0000ull, vec, &error_abort), ==, 1);
    g_assert_true(vec->dest.f16);
    g_assert_cmpuint(vec->mask, ==, 15);
}

static void test_texture_u8_000r(void)
{
    /*
     * A game's 384x192 U8 with swizzle 1 (03e01490/6017f0bf/62e280c0/90000000):
     * 000R in the ABGR result, the texel in red and nothing else.
     */
    static const uint32_t words[4] = { 0x03e01490, 0x6017f0bf, 0x1000, 0x90000000 };
    SgxTextureLayout layout;
    g_autofree uint8_t *texels = g_malloc(384 * 192);
    g_autofree uint8_t *rgba = g_malloc(384 * 192 * 4);

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_U8_000R);
    g_assert_false(layout.f16);
    g_assert_cmpuint(layout.width, ==, 384);
    g_assert_cmpuint(layout.height, ==, 192);
    g_assert_cmpuint(layout.index_bytes, ==, 384 * 192);
    for (unsigned n = 0; n < 384 * 192; n++) {
        texels[n] = n * 13;
    }
    sgx_texture_decode(&layout, texels, NULL, rgba);
    for (unsigned n = 0; n < 384 * 192; n++) {
        const uint8_t expected[4] = { texels[n], 0, 0, 0 };

        g_assert_cmpmem(rgba + n * 4, 4, expected, 4);
    }
}

static void test_texture_twiddled(void)
{
    /*
     * A game's 16x16 swizzled U8888 (00000000/0c040004/62f00060/80000000):
     * TEXTYPE 2D without TEXFEXT, log2 sizes, texels in Morton order with y in
     * the low bit. A 4x2 one checks the longer side's bits above the square's.
     */
    static const uint32_t words[4] = { 0, 0x0c040004, 0x1000, 0x80000000 };
    static const uint32_t wide[4] = { 0, 0x0c020001, 0x1000, 0x80000000 };
    SgxTextureLayout layout;
    uint32_t texels[16 * 16], rgba[16 * 16];

    g_assert_true(sgx_texture_layout(words, &layout, &error_abort));
    g_assert_cmpuint(layout.format, ==, SGX_TEXTURE_U8U8U8U8_ABGR);
    g_assert_true(layout.twiddled);
    g_assert_cmpuint(layout.width, ==, 16);
    g_assert_cmpuint(layout.height, ==, 16);
    g_assert_cmpuint(layout.index_bytes, ==, sizeof(texels));
    for (unsigned n = 0; n < 256; n++) {
        texels[n] = n;
    }
    sgx_texture_decode(&layout, (const uint8_t *)texels, NULL, (uint8_t *)rgba);
    /* Index 1 is (0, 1), index 2 (1, 0), index 7 (1, 3), index 8 (2, 0). */
    g_assert_cmpuint(rgba[0], ==, 0);
    g_assert_cmpuint(rgba[16], ==, 1);
    g_assert_cmpuint(rgba[1], ==, 2);
    g_assert_cmpuint(rgba[3 * 16 + 1], ==, 7);
    g_assert_cmpuint(rgba[2], ==, 8);
    g_assert_cmpuint(rgba[15 * 16 + 15], ==, 255);

    g_assert_true(sgx_texture_layout(wide, &layout, &error_abort));
    g_assert_cmpuint(layout.width, ==, 4);
    g_assert_cmpuint(layout.height, ==, 2);
    sgx_texture_decode(&layout, (const uint8_t *)texels, NULL, (uint8_t *)rgba);
    /* The 2x2 squares follow each other along x: index 4 is (2, 0). */
    g_assert_cmpuint(rgba[2], ==, 4);
    g_assert_cmpuint(rgba[4 + 3], ==, 7);
}

/*
 * A game's frontend culling vertex program (task 00021d60) writes pa4..pa6
 * under !p0 right before a !p0 br to where it reads them, and the path that
 * falls through writes them itself: they are written on every path, so the
 * PDS program need not load them.  The first 72 words of the task.
 */
static void test_vertex_predicated_paths(void)
{
    static const uint64_t code[] = {
        0xfa442000000021e4, 0xf800094000000000, 0x48830282a00c0000,
        0xe9833084a0000000, 0xf920000000000000, 0x40a00b8ea0430002,
        0x40a00b8ea0010000, 0x3882054242040040, 0x40a00b8ea0810200,
        0x40a00b86a1430402, 0x40a00b8ea1010400, 0x40a00186a1c70602,
        0x40a4018ea1850600, 0x0000000000000000, 0xfa44070000000000,
        0x38800d2183080080, 0x40800d9caf81860e, 0x1881810200d1a23c,
        0x4889ca9190038180, 0x3d82050243080000, 0x3d820502410c0000,
        0xfd0000400000001b, 0xf800094000000000, 0x30800a088f800181,
        0x20807800df8900a2, 0x18e18880df41811c, 0x40c00d9cafc18002,
        0x18b18b808f012106, 0x00800880ff83d600, 0x18b18b80ef010119,
        0x18e18b80cf11801b, 0x18e18882c0918057, 0x18818902c0923454,
        0x18818882c0d23452, 0x08a50b849f04108c, 0x08a44b840f042f3c,
        0x00a20b807f03c117, 0x18e18b800f91813c, 0x18e18ba02f11813c,
        0x18e18b80ef918056, 0x18b38bc04f112004, 0x18e189820095813c,
        0x0880288200cc0f3c, 0x18a18b848f1e8102, 0x18e18b80cf118001,
        0x18e18b801f01813c, 0x18e1818280918106, 0x0880008220cd0f07,
        0xf800094000000000, 0x40c00d9caf818002, 0x18a18b848f5d0102,
        0x40c00d9cafc1840a, 0x18e18b80ef01810a, 0x18b18b80ef05010c,
        0x18b18b80ef09010e, 0x18818880cf92344f, 0x38c04d00f1fbe594,
        0x28c1350190762001, 0x08800881010d0f3e, 0x08a40f84cf0400bd,
        0x18b18f80df050104, 0x18b18f80df090106, 0x18b18181d00d0108,
        0x18b18181d04ec109, 0xfb275000a0200000, 0x73da2348deadc0de,
        0xa50c000173da2348, 0x0000000000000000, 0xfa44070000000000,
        0xf800094000000000, 0x48830282a00c0000, 0xe9833084a0000000,
    };
    uint64_t window[SGX_USSE_WINDOW] = { 0 };
    SgxVertexProgram program;

    memcpy(window, code, sizeof(code));
    g_assert_true(sgx_vertex_decode(window, 0x21d6, &program, &error_abort));
    g_assert_cmphex(program.primary[0], ==, 1u << 0 | 1u << 1 | 1u << 4 | 1u << 8 | 1u << 9 |
                    1u << 12);
    g_assert_cmpuint(program.primary_reader[4], ==, 8);
    sgx_vertex_free(&program);
}

/*
 * Two words the same but for which NaN each holds, as F32 or in either F16 half: which of
 * two NaN operands an operation returns follows the compiler's operand order.
 */
static bool vec_same(uint32_t a, uint32_t b)
{
    const bool f32_nan = (a & 0x7fffffff) > 0x7f800000 && (b & 0x7fffffff) > 0x7f800000;

    if (a == b || f32_nan) {
        return true;
    }
    for (unsigned shift = 0; shift < 32; shift += 16) {
        const uint16_t ha = a >> shift, hb = b >> shift;

        if (ha != hb && !((ha & 0x7fff) > 0x7c00 && (hb & 0x7fff) > 0x7c00)) {
            return false;
        }
    }
    return true;
}

/*
 * sgx_vec_run() against sgx_vec_execute(): random vector instruction words and register
 * contents, with the same words written and the same instructions refused.
 */
static void test_vec_plan_offsets(const uint8_t *offsets)
{
    static const unsigned words[4] = { 124, 128, 128, 128 };
    GRand *rand = g_rand_new_with_seed(0x5a1ad);
    unsigned decoded = 0, ran = 0;

    for (unsigned tries = 0; decoded < 20000 && tries < 2000000; tries++) {
        const uint64_t insn = (uint64_t)g_rand_int_range(rand, 0, 9) << 59 |
                              ((uint64_t)g_rand_int(rand) << 32 | g_rand_int(rand)) >> 5;
        static uint32_t a[4][128], b[4][128], ia[16], ib[16];
        SgxVecRegisters regs = {
            .bank = { a[0], a[1], a[2], a[3] },
            .words = { words[0], words[1], words[2], words[3] },
            .internal = ia,
        };
        uint32_t *const run[5] = { b[0], b[1], b[2], b[3], ib };
        SgxVecInsn vec[SGX_VEC_OPS];
        SgxVecPlan plan;
        Error *err = NULL;
        unsigned count;
        bool executed, planned;

        count = sgx_vec_decode_moe(insn, offsets, vec, &err);
        error_free(err);
        err = NULL;
        if (!count) {
            continue;
        }
        decoded++;
        for (unsigned bank = 0; bank < 4; bank++) {
            for (unsigned n = 0; n < 128; n++) {
                /* Mostly ordinary floats and halves, sometimes any bits. */
                const float f = g_rand_double_range(rand, -4, 4);
                const uint32_t bits = g_rand_boolean(rand) ? float_bits(f) :
                                      g_rand_boolean(rand) ? g_rand_int(rand) :
                                      sgx_float_to_half(f) | sgx_float_to_half(-f / 3) << 16;

                a[bank][n] = b[bank][n] = bits;
            }
        }
        for (unsigned n = 0; n < 16; n++) {
            ia[n] = ib[n] = float_bits(g_rand_double_range(rand, -4, 4));
        }
        executed = sgx_vec_execute(vec, count, &regs, &err);
        error_free(err);
        err = NULL;
        planned = sgx_vec_plan(vec, count, words, &plan);
        if (executed != planned) {
            g_test_message("insn %016" PRIx64 ": executed %d planned %d", insn, executed,
                           planned);
        }
        g_assert_cmpint(executed, ==, planned);
        if (!planned) {
            continue;
        }
        sgx_vec_run(&plan, run);
        ran++;
        for (unsigned bank = 0; bank < 4; bank++) {
            for (unsigned n = 0; n < 128; n++) {
                if (!vec_same(a[bank][n], b[bank][n])) {
                    g_test_message("insn %016" PRIx64 ": bank %u word %u: %08x, planned %08x",
                                   insn, bank, n, a[bank][n], b[bank][n]);
                }
                g_assert_true(vec_same(a[bank][n], b[bank][n]));
            }
        }
        for (unsigned n = 0; n < 16; n++) {
            g_assert_true(vec_same(ia[n], ib[n]));
        }
    }
    g_assert_cmpuint(decoded, ==, 20000);
    g_test_message("%u of %u decoded instructions ran", ran, decoded);
    g_rand_free(rand);
}

static void test_vec_plan(void)
{
    test_vec_plan_offsets(NULL);
}

static void test_vec_plan_moe(void)
{
    static const uint8_t offsets[SGX_VEC_OPS] = { 0, 7, 3, 63 };

    test_vec_plan_offsets(offsets);
}

/*
 * sgx_vec_run4() against sgx_vec_run() of each instance its mask takes, for the planned
 * random instructions that leave the secondary words alone.
 */
static void test_vec_run4(void)
{
    static const unsigned words[4] = { 124, 128, 128, 128 };
    GRand *rand = g_rand_new_with_seed(0x4a11);
    unsigned ran = 0;

    for (unsigned tries = 0; ran < 10000 && tries < 4000000; tries++) {
        const uint64_t insn = (uint64_t)g_rand_int_range(rand, 0, 9) << 59 |
                              ((uint64_t)g_rand_int(rand) << 32 | g_rand_int(rand)) >> 5;
        static uint32_t single[4][5][128], quad[5][128 * 4], sa[128];
        uint32_t *const regs4[5] = { quad[0], quad[1], quad[2], NULL, quad[4] };
        const unsigned mask = g_rand_int_range(rand, 0, 16);
        SgxVecInsn vec[SGX_VEC_OPS];
        SgxVecPlan plan;
        Error *err = NULL;
        unsigned count;

        count = sgx_vec_decode(insn, vec, &err);
        error_free(err);
        if (!count || !sgx_vec_plan(vec, count, words, &plan) || sgx_vec_plan_writes_sa(&plan)) {
            continue;
        }
        ran++;
        for (unsigned n = 0; n < 128; n++) {
            sa[n] = float_bits(g_rand_double_range(rand, -4, 4));
        }
        for (unsigned k = 0; k < 4; k++) {
            for (unsigned b = 0; b < 5; b++) {
                if (b == 3) {
                    memcpy(single[k][3], sa, sizeof(sa));
                    continue;
                }
                for (unsigned n = 0; n < (b == 4 ? 16 : 128); n++) {
                    const float f = g_rand_double_range(rand, -4, 4);
                    const uint32_t bits = g_rand_boolean(rand) ? float_bits(f) :
                                          g_rand_boolean(rand) ? g_rand_int(rand) :
                                          sgx_float_to_half(f) |
                                          sgx_float_to_half(-f / 3) << 16;

                    single[k][b][n] = quad[b][n * 4 + k] = bits;
                }
            }
        }
        for (unsigned k = 0; k < 4; k++) {
            uint32_t *const regs[5] = { single[k][0], single[k][1], single[k][2],
                                        single[k][3], single[k][4] };

            if (mask & (1u << k)) {
                sgx_vec_run(&plan, regs);
            }
        }
        sgx_vec_run4(&plan, regs4, sa, mask);
        for (unsigned k = 0; k < 4; k++) {
            for (unsigned b = 0; b < 5; b++) {
                for (unsigned n = 0; b != 3 && n < (b == 4 ? 16 : 128); n++) {
                    if (!vec_same(single[k][b][n], quad[b][n * 4 + k])) {
                        g_test_message("insn %016" PRIx64 " instance %u bank %u word %u: "
                                       "%08x, four at once %08x", insn, k, b, n,
                                       single[k][b][n], quad[b][n * 4 + k]);
                    }
                    g_assert_true(vec_same(single[k][b][n], quad[b][n * 4 + k]));
                }
            }
        }
    }
    g_assert_cmpuint(ran, ==, 10000);
    g_rand_free(rand);
}

static void test_vec_minmax_special(void)
{
    static const uint32_t boundary[] = {
        0x00000000, 0x80000000, 0x3f800000, 0xbf800000,
        0x7f800000, 0xff800000, 0x7fc12345, 0xffc54321,
        0x7f800001, 0xff800001,
    };
    static const unsigned words[4] = { 128, 128, 128, 128 };
    static const unsigned operations[] = { SGX_VEC_MIN, SGX_VEC_MAX };

    for (unsigned format = 0; format < 2; format++) {
        for (unsigned operation = 0; operation < ARRAY_SIZE(operations); operation++) {
            for (unsigned first = 0; first < ARRAY_SIZE(boundary); first++) {
                for (unsigned second = 0; second < ARRAY_SIZE(boundary); second++) {
                    uint32_t decoded[4][5][128] = { 0 }, planned[4][5][128] = { 0 };
                    uint32_t quad[5][128 * 4] = { 0 }, secondary[128] = { 0 };
                    uint32_t *const quad_regs[5] = { quad[0], quad[1], quad[2], NULL, quad[4] };
                    SgxVecInsn instruction = {
                        .op = operations[operation], .mask = 15, .predicate = -1,
                        .dest = { .bank = SGX_VEC_OUTPUT, .f16 = format },
                        .src = {
                            { .bank = SGX_VEC_PRIMARY, .f16 = format, .lane = { 0, 1, 2, 3 } },
                            { .bank = SGX_VEC_SECONDARY, .f16 = format, .lane = { 0, 1, 2, 3 } },
                        },
                    };
                    SgxVecPlan plan;

                    for (unsigned instance = 0; instance < 4; instance++) {
                        for (unsigned channel = 0; channel < 4; channel++) {
                            const unsigned word = format ? channel / 2 : channel;
                            const unsigned shift = format ? (channel & 1) * 16 : 0;
                            uint32_t first_bits = boundary[(first + instance * 3 + channel) %
                                                           ARRAY_SIZE(boundary)];
                            uint32_t second_bits = boundary[(second + channel) % ARRAY_SIZE(boundary)];

                            if (format) {
                                float first_value, second_value;

                                memcpy(&first_value, &first_bits, sizeof(first_value));
                                memcpy(&second_value, &second_bits, sizeof(second_value));
                                first_bits = sgx_float_to_half(first_value);
                                second_bits = sgx_float_to_half(second_value);
                            }
                            decoded[instance][SGX_VEC_PRIMARY][word] |= first_bits << shift;
                            decoded[instance][SGX_VEC_SECONDARY][word] |= second_bits << shift;
                        }
                        memcpy(planned[instance], decoded[instance], sizeof(planned[instance]));
                        for (unsigned word = 0; word < 4; word++) {
                            quad[SGX_VEC_PRIMARY][word * 4 + instance] =
                                decoded[instance][SGX_VEC_PRIMARY][word];
                        }
                    }
                    memcpy(secondary, decoded[0][SGX_VEC_SECONDARY], sizeof(secondary));
                    g_assert_true(sgx_vec_plan(&instruction, 1, words, &plan));
                    for (unsigned instance = 0; instance < 4; instance++) {
                        SgxVecRegisters decoded_regs = {
                            .bank = { decoded[instance][0], decoded[instance][1],
                                      decoded[instance][2], decoded[instance][3] },
                            .words = { 128, 128, 128, 128 }, .internal = decoded[instance][4],
                        };
                        uint32_t *const planned_regs[5] = {
                            planned[instance][0], planned[instance][1], planned[instance][2],
                            planned[instance][3], planned[instance][4],
                        };

                        g_assert_true(sgx_vec_execute(&instruction, 1, &decoded_regs, NULL));
                        sgx_vec_run(&plan, planned_regs);
                    }
                    sgx_vec_run4(&plan, quad_regs, secondary, 15);
                    for (unsigned instance = 0; instance < 4; instance++) {
                        for (unsigned word = 0; word < (format ? 2 : 4); word++) {
                            const uint32_t expected = decoded[instance][SGX_VEC_OUTPUT][word];

                            g_assert_cmphex(planned[instance][SGX_VEC_OUTPUT][word], ==, expected);
                            g_assert_cmphex(quad[SGX_VEC_OUTPUT][word * 4 + instance], ==, expected);
                        }
                    }
                }
            }
        }
    }
}

static void test_half4_mixed(void)
{
    static const uint32_t boundary[] = {
        0x00000000, 0x80000000, 0x00000001, 0x80000001,
        0x33000000, 0x33000001, 0xb3000000, 0xb3000001,
        0x387fffff, 0x38800000, 0x38800001, 0xb8800000,
        0x477fe000, 0x477fefff, 0x477ff000, 0xc77ff000,
        0x7f800000, 0xff800000, 0x7f800001, 0xff800001,
        0x7fc00000, 0xffc00000, 0x7fffffff, 0xffffffff,
    };
    GRand *random = g_rand_new_with_seed(0x16f4);

    for (unsigned iteration = 0; iteration < 65536; iteration++) {
        uint16_t source[4], converted[4];
        float decoded[4], input[4];

        for (unsigned lane = 0; lane < 4; lane++) {
            const uint32_t bits = iteration & 1 ? g_rand_int(random) :
                                  boundary[(iteration / 2 + lane * 7) % ARRAY_SIZE(boundary)];

            source[lane] = g_rand_int(random);
            memcpy(&input[lane], &bits, sizeof(bits));
        }
        sgx_half_to_float4(source, decoded);
        sgx_float_to_half4(input, converted);
        for (unsigned lane = 0; lane < 4; lane++) {
            g_assert_cmphex(float_bits(decoded[lane]), ==,
                            float_bits(sgx_half_to_float(source[lane])));
            g_assert_cmphex(converted[lane], ==, sgx_float_to_half(input[lane]));
        }
    }
    g_rand_free(random);
}

/*
 * The four-at-once half conversions against the scalar ones: every half, and every float
 * whose low mantissa byte sits at a rounding boundary of the half it becomes.
 */
static void test_half4(void)
{
    static const uint8_t low[] = { 0x00, 0x01, 0x7f, 0x80, 0x81, 0xfe, 0xff };

    for (unsigned n = 0; n < 0x10000; n += 4) {
        const uint16_t half[4] = { n, n + 1, n + 2, n + 3 };
        float value[4];

        sgx_half_to_float4(half, value);
        for (unsigned k = 0; k < 4; k++) {
            g_assert_cmphex(float_bits(value[k]), ==, float_bits(sgx_half_to_float(half[k])));
        }
    }
    for (uint32_t high = 0; high < 0x1000000; high++) {
        for (unsigned i = 0; i < ARRAY_SIZE(low); i += 4) {
            float value[4];
            uint16_t half[4];

            for (unsigned k = 0; k < 4; k++) {
                const uint32_t bits = high << 8 | low[MIN(i + k, ARRAY_SIZE(low) - 1)];

                memcpy(&value[k], &bits, sizeof(value[k]));
            }
            sgx_float_to_half4(value, half);
            for (unsigned k = 0; k < 4; k++) {
                if (half[k] != sgx_float_to_half(value[k])) {
                    g_test_message("float %08x: %04x, four at once %04x", float_bits(value[k]),
                                   sgx_float_to_half(value[k]), half[k]);
                }
                g_assert_cmphex(half[k], ==, sgx_float_to_half(value[k]));
            }
        }
    }
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/psp2-sgx/vec/pack-norm8", test_vec_pack_norm8);
    g_test_add_func("/psp2-sgx/vec/unpack-u8-unscaled", test_vec_unpack_u8_unscaled);
    g_test_add_func("/psp2-sgx/vec/unpack-signed", test_vec_unpack_signed);
    g_test_add_func("/psp2-sgx/vec/devkit-microtests", test_vec_devkit_microtests);
    g_test_add_func("/psp2-sgx/vec/testmask", test_vec_testmask);
    g_test_add_func("/psp2-sgx/vertex/phase-and-emit", test_vertex_phase_and_emit);
    g_test_add_func("/psp2-sgx/vertex/relocated-phase", test_vertex_relocated_phase);
    g_test_add_func("/psp2-sgx/vertex/first-phase", test_vertex_first_phase);
    g_test_add_func("/psp2-sgx/vertex/uv-and-uninitialized-position",
                    test_vertex_uv_and_uninitialized_position);
    g_test_add_func("/psp2-sgx/vertex/shell-variant", test_vertex_shell_variant);
    g_test_add_func("/psp2-sgx/vertex/position-texcoord", test_vertex_position_texcoord);
    g_test_add_func("/psp2-sgx/vertex/planned-batch",
                    test_vertex_planned_batch);
    g_test_add_func("/psp2-sgx/vertex/paf-uv-transform", test_vertex_paf_uv_transform);
    g_test_add_func("/psp2-sgx/vertex/paf-wave", test_vertex_paf_wave);
    g_test_add_func("/psp2-sgx/vertex/colour-program", test_vertex_colour_program);
    g_test_add_func("/psp2-sgx/vertex/word-copy", test_vertex_word_copy);
    g_test_add_func("/psp2-sgx/vertex/paf-ripple", test_vertex_paf_ripple);
    g_test_add_func("/psp2-sgx/vertex/initialsetup-iris", test_vertex_initialsetup_iris);
    g_test_add_func("/psp2-sgx/vertex/branches", test_vertex_branches);
    g_test_add_func("/psp2-sgx/vertex/predicated-move", test_vertex_predicated_move);
    g_test_add_func("/psp2-sgx/vertex/compile", test_vertex_compile);
    g_test_add_func("/psp2-sgx/vertex/load", test_vertex_load);
    g_test_add_func("/psp2-sgx/vertex/predicated-paths", test_vertex_predicated_paths);
    g_test_add_func("/psp2-sgx/vertex/instanced-f16", test_vertex_instanced_f16);
    g_test_add_func("/psp2-sgx/vertex/layout", test_vertex_layout);
    g_test_add_func("/psp2-sgx/fragment/end-and-blend", test_fragment_end_and_blend);
    g_test_add_func("/psp2-sgx/fragment/texture-interface", test_fragment_texture_interface);
    g_test_add_func("/psp2-sgx/fragment/rejects", test_fragment_rejects);
    g_test_add_func("/psp2-sgx/fragment/paf-primary", test_fragment_paf_primary);
    g_test_add_func("/psp2-sgx/fragment/paf-normal-map", test_fragment_paf_normal_map);
    g_test_add_func("/psp2-sgx/fragment/paf-lighting", test_fragment_paf_lighting);
    g_test_add_func("/psp2-sgx/fragment/paf-blur", test_fragment_paf_blur);
    g_test_add_func("/psp2-sgx/fragment/two-phases", test_fragment_two_phases);
    g_test_add_func("/psp2-sgx/fragment/unpack-dest", test_fragment_unpack_dest);
    g_test_add_func("/psp2-sgx/fragment/punch-through", test_fragment_punch_through);
    g_test_add_func("/psp2-sgx/fragment/initialsetup-iris", test_fragment_initialsetup_iris);
    g_test_add_func("/psp2-sgx/fragment/paf-glow", test_fragment_paf_glow);
    g_test_add_func("/psp2-sgx/vector/paf-secondary", test_vector_paf_secondary);
    g_test_add_func("/psp2-sgx/vector/paf-reciprocal", test_vector_paf_reciprocal);
    g_test_add_func("/psp2-sgx/vector/paf-scalar-functions", test_vector_paf_scalar_functions);
    g_test_add_func("/psp2-sgx/vector/paf-dual", test_vector_paf_dual);
    g_test_add_func("/psp2-sgx/vector/internal-pack", test_vector_internal_pack);
    g_test_add_func("/psp2-sgx/vector/masks", test_vector_masks);
    g_test_add_func("/psp2-sgx/vector/repeat-and-constant-lanes",
                    test_vector_repeat_and_constant_lanes);
    g_test_add_func("/psp2-sgx/vector/move-swizzle", test_vector_move_swizzle);
    g_test_add_func("/psp2-sgx/vector/conditional-move", test_vector_conditional_move);
    g_test_add_func("/psp2-sgx/vector/rejects", test_vector_rejects);
    g_test_add_func("/psp2-sgx/texture/p4", test_texture_p4);
    g_test_add_func("/psp2-sgx/texture/f16", test_texture_f16);
    g_test_add_func("/psp2-sgx/texture/f16-rgba", test_texture_f16_rgba);
    g_test_add_func("/psp2-sgx/texture/render-targets", test_texture_render_targets);
    g_test_add_func("/psp2-sgx/texture/mip-chain", test_texture_mip_chain);
    g_test_add_func("/psp2-sgx/texture/pvrtc", test_texture_pvrtc);
    g_test_add_func("/psp2-sgx/texture/bc3", test_texture_bc3);
    g_test_add_func("/psp2-sgx/texture/x8u24", test_texture_x8u24);
    g_test_add_func("/psp2-sgx/fragment/reads-dest", test_fragment_reads_dest);
    g_test_add_func("/psp2-sgx/texture/s8888", test_texture_s8888);
    g_test_add_func("/psp2-sgx/texture/gamma", test_texture_gamma);
    g_test_add_func("/psp2-sgx/texture/gamma-bc3", test_texture_gamma_bc3);
    g_test_add_func("/psp2-sgx/texture/cube-twiddled", test_texture_cube_twiddled);
    g_test_add_func("/psp2-sgx/texture/tiled", test_texture_tiled);
    g_test_add_func("/psp2-sgx/texture/cube", test_texture_cube);
    g_test_add_func("/psp2-sgx/texture/f10", test_texture_f10);
    g_test_add_func("/psp2-sgx/fragment/cube", test_fragment_cube);
    g_test_add_func("/psp2-sgx/fragment/f32-copy-end", test_fragment_f32_copy_end);
    g_test_add_func("/psp2-sgx/fragment/f16-saturate", test_fragment_f16_saturate);
    g_test_add_func("/psp2-sgx/texture/u8-1rrr", test_texture_u8_1rrr);
    g_test_add_func("/psp2-sgx/texture/u8-000r", test_texture_u8_000r);
    g_test_add_func("/psp2-sgx/vec/f16-mask", test_vec_f16_mask);
    g_test_add_func("/psp2-sgx/vec/plan", test_vec_plan);
    g_test_add_func("/psp2-sgx/vec/plan-moe", test_vec_plan_moe);
    g_test_add_func("/psp2-sgx/vec/run4", test_vec_run4);
    g_test_add_func("/psp2-sgx/vec/half4", test_half4);
    g_test_add_func("/psp2-sgx/vec/half4-mixed", test_half4_mixed);
    g_test_add_func("/psp2-sgx/vec/minmax-special", test_vec_minmax_special);
    g_test_add_func("/psp2-sgx/texture/twiddled", test_texture_twiddled);
    return g_test_run();
}
