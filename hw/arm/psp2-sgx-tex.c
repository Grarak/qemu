/*
 * Vita SGX texture unit.
 *
 * The TAG block turns a texture request (coordinates, the four DOUTT state words and a
 * level of detail) into texel addresses and filter weights, and the TF block format-
 * expands the texels and filters them (GPU User's Guide, "TAG" and "TF"). Here a texture
 * is decoded once into RGBA bytes or half floats (sgx_texture_decode(), which also does
 * the sRGB expansion the TF applies) and a sample reads and filters those texels. The
 * decoded textures a render uses are kept by the device (sgx_tex_get, psp2-sgx.c).
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "psp2-sgx-tex.h"

static void tex_raw_plan(SgxTexture *t);

void sgx_tex_setup(SgxTexture *t)
{
    size_t offset = 0;

    t->bpp = t->layout.f16 || t->layout.f32 || t->layout.format == SGX_TEXTURE_RAW ? 8 : 4;
    for (unsigned level = 0; level < MIN(t->layout.levels, SGX_TEX_MAX_LEVELS); level++) {
        t->level_offset[level] = offset;
        offset += (size_t)MAX(t->layout.width >> level, 1u) *
                  MAX(t->layout.height >> level, 1u) * t->bpp;
    }
    t->face_bytes = offset;
    /*
     * DOUTT0 DADJUST (26..21): the level of detail bias in eighths from -3.875, zero at
     * 31. The TAG applies it to every texture, one level or many; the
     * decoded layout drops it for a single level, where it only chooses between the
     * magnification and minification filters. A LINEAR_STRIDED texture's stride takes
     * those bits; it has no bias.
     */
    t->bias = t->layout.strided ? 0 : ((int)((t->words[0] >> 21) & 63) - 31) / 8.0f;
    tex_raw_plan(t);
}

/* The size a level's coordinates scale by (SgxTextureLayout scale_width, scale_height). */
static unsigned tex_span(const SgxTextureLayout *l, unsigned level, bool v_axis)
{
    const unsigned size = v_axis ? (l->scale_height ? l->scale_height : l->height) :
                                   (l->scale_width ? l->scale_width : l->width);

    return MAX(size >> level, 1u);
}

/* n / 255.0f for each byte n, the same quotients as dividing. */
static float tex_unorm8[256];

static void __attribute__((constructor)) tex_unorm8_init(void)
{
    for (unsigned n = 0; n < 256; n++) {
        tex_unorm8[n] = n / 255.0f;
    }
}

/*
 * SGX_TEXTURE_RAW: the uncompressed formats as the DevKit's TF returns them. A format is its channels
 * under swizzle 0, each a field of the texel.
 */
enum {
    RAW_U,          /* unsigned, widened to 8 bits by repeating its bits: unorm8 */
    RAW_S,          /* signed, widened to 8 bits (v << 3 | (v & 15) >> 1 for 5 bits): snorm8 */
    RAW_ONE,        /* the constant one */
    RAW_ZERO,       /* reads 0: U32 and S32 in the F32 query */
    RAW_U16, RAW_S16, RAW_F16, RAW_F32,
    RAW_F32M,       /* F32 with the sign bit masked */
    RAW_U24,        /* X8U24's depth: v / 2^24 */
    RAW_U10, RAW_U2, RAW_UF11, RAW_UF10,
    RAW_E5,         /* an SE5M9M9M9 mantissa under the shared exponent in bits 31..27 */
};

typedef struct TexRawField {
    uint8_t kind, lo, width;
} TexRawField;

typedef struct TexRawFormat {
    uint8_t bits, count;
    TexRawField field[4];
} TexRawFormat;

#define RAW_1(k, l, w)  1, { { RAW_##k, l, w } }
#define RAW_ONE_FIELD   { RAW_ONE, 0, 0 }

/* Codes 0x00-0x1f, then 0x98-0x9a at 0x20-0x22. */
static const TexRawFormat tex_raw_formats[0x23] = {
    [0x00] = { 8, RAW_1(U, 0, 8) },
    [0x01] = { 8, RAW_1(S, 0, 8) },
    [0x02] = { 16, 4, { { RAW_U, 0, 4 }, { RAW_U, 4, 4 }, { RAW_U, 8, 4 }, { RAW_U, 12, 4 } } },
    [0x03] = { 16, 4, { { RAW_U, 5, 3 }, { RAW_U, 2, 3 }, { RAW_U, 0, 2 }, { RAW_U, 8, 8 } } },
    [0x04] = { 16, 4, { { RAW_U, 0, 5 }, { RAW_U, 5, 5 }, { RAW_U, 10, 5 }, { RAW_U, 15, 1 } } },
    [0x05] = { 16, 4, { { RAW_U, 0, 5 }, { RAW_U, 5, 6 }, { RAW_U, 11, 5 }, RAW_ONE_FIELD } },
    [0x06] = { 16, 4, { { RAW_S, 0, 5 }, { RAW_S, 5, 5 }, { RAW_U, 10, 6 }, RAW_ONE_FIELD } },
    [0x07] = { 16, 2, { { RAW_U, 0, 8 }, { RAW_U, 8, 8 } } },
    [0x08] = { 16, 2, { { RAW_S, 0, 8 }, { RAW_S, 8, 8 } } },
    [0x09] = { 16, RAW_1(U16, 0, 16) },
    [0x0a] = { 16, RAW_1(S16, 0, 16) },
    [0x0b] = { 16, RAW_1(F16, 0, 16) },
    [0x0c] = { 32, 4, { { RAW_U, 0, 8 }, { RAW_U, 8, 8 }, { RAW_U, 16, 8 }, { RAW_U, 24, 8 } } },
    [0x0d] = { 32, 4, { { RAW_S, 0, 8 }, { RAW_S, 8, 8 }, { RAW_S, 16, 8 }, { RAW_S, 24, 8 } } },
    [0x0e] = { 32, 4, { { RAW_U10, 0, 10 }, { RAW_U10, 10, 10 }, { RAW_U10, 20, 10 },
                        { RAW_U2, 30, 2 } } },
    [0x0f] = { 32, 2, { { RAW_U16, 0, 16 }, { RAW_U16, 16, 16 } } },
    [0x10] = { 32, 2, { { RAW_S16, 0, 16 }, { RAW_S16, 16, 16 } } },
    [0x11] = { 32, 2, { { RAW_F16, 0, 16 }, { RAW_F16, 16, 16 } } },
    [0x12] = { 32, RAW_1(F32, 0, 32) },
    [0x13] = { 32, RAW_1(F32M, 0, 32) },
    [0x14] = { 32, 4, { { RAW_U, 0, 8 }, { RAW_S, 8, 8 }, { RAW_S, 16, 8 }, RAW_ONE_FIELD } },
    [0x15] = { 32, 2, { { RAW_U24, 0, 24 }, { RAW_ZERO, 24, 8 } } },
    [0x16] = { 32, 2, { { RAW_U24, 0, 24 }, { RAW_ZERO, 24, 8 } } },
    [0x17] = { 32, RAW_1(ZERO, 0, 32) },
    [0x18] = { 32, RAW_1(ZERO, 0, 32) },
    [0x19] = { 32, 4, { { RAW_E5, 0, 9 }, { RAW_E5, 9, 9 }, { RAW_E5, 18, 9 }, RAW_ONE_FIELD } },
    [0x1a] = { 32, 4, { { RAW_UF11, 0, 11 }, { RAW_UF11, 11, 11 }, { RAW_UF10, 22, 10 },
                        RAW_ONE_FIELD } },
    [0x1b] = { 64, 4, { { RAW_F16, 0, 16 }, { RAW_F16, 16, 16 }, { RAW_F16, 32, 16 },
                        { RAW_F16, 48, 16 } } },
    [0x1c] = { 64, 4, { { RAW_U16, 0, 16 }, { RAW_U16, 16, 16 }, { RAW_U16, 32, 16 },
                        { RAW_U16, 48, 16 } } },
    [0x1d] = { 64, 4, { { RAW_S16, 0, 16 }, { RAW_S16, 16, 16 }, { RAW_S16, 32, 16 },
                        { RAW_S16, 48, 16 } } },
    [0x1e] = { 64, 2, { { RAW_F32, 0, 32 }, { RAW_F32, 32, 32 } } },
    [0x1f] = { 64, 2, { { RAW_ZERO, 0, 32 }, { RAW_ZERO, 32, 32 } } },
    [0x20] = { 24, 4, { { RAW_U, 0, 8 }, { RAW_U, 8, 8 }, { RAW_U, 16, 8 }, RAW_ONE_FIELD } },
    [0x21] = { 24, 4, { { RAW_S, 0, 8 }, { RAW_S, 8, 8 }, { RAW_S, 16, 8 }, RAW_ONE_FIELD } },
    [0x22] = { 32, 4, { { RAW_UF10, 0, 10 }, { RAW_UF10, 10, 10 }, { RAW_UF10, 20, 10 },
                        { RAW_U2, 30, 2 } } },
};

/* Lane sources: a channel 0-3, or one of these. */
enum { SRC_0 = 4, SRC_1, SRC_UNDEF };

/*
 * One- and two-channel formats: SWIZ R, 000R, 111R, RRRR, 0RRR, 1RRR, R000, R111 and
 * GR, 00GR, GRRR, RGGG, GRGR, RG (6 and 7 read as GR), red first.
 */
static const uint8_t tex_swizzle1[8][4] = {
    { 0, SRC_0, SRC_UNDEF, SRC_UNDEF }, { 0, SRC_0, SRC_0, SRC_0 }, { 0, SRC_1, SRC_1, SRC_1 },
    { 0, 0, 0, 0 }, { 0, 0, 0, SRC_0 }, { 0, 0, 0, SRC_1 }, { SRC_0, SRC_0, SRC_0, 0 },
    { SRC_1, SRC_1, SRC_1, 0 },
};
static const uint8_t tex_swizzle2[8][4] = {
    { 0, 1, SRC_UNDEF, SRC_UNDEF }, { 0, 1, SRC_0, SRC_0 }, { 0, 0, 0, 1 }, { 1, 1, 1, 0 },
    { 0, 1, 0, 1 }, { 1, 0, SRC_0, SRC_0 }, { 0, 1, SRC_UNDEF, SRC_UNDEF },
    { 0, 1, SRC_UNDEF, SRC_UNDEF },
};
/* Three and four channels, by SWIZ bits 2 and 0: ABGR, ARGB, 1BGR, 1RGB. */
static const uint8_t tex_swizzle4[4][4] = {
    { 0, 1, 2, 3 }, { 2, 1, 0, 3 }, { 0, 1, 2, SRC_1 }, { 2, 1, 0, SRC_1 },
};

static const TexRawFormat *tex_raw_format(unsigned code)
{
    return &tex_raw_formats[code < 0x20 ? code : code - 0x98 + 0x20];
}

static unsigned tex_raw_channels(unsigned code, const TexRawFormat *f)
{
    unsigned n = 0;

    for (unsigned k = 0; k < f->count; k++) {
        n += f->field[k].kind != RAW_ONE;
    }
    return code == 0x15 || code == 0x16 ? 2 : n;
}

/*
 * The fields and lane sources a swizzle gives. Three channels: SWIZ bit 0 mirrors the fields
 * over the bits they span, the other bits are ignored. Four: bit 1 mirrors the fields over
 * the texel, bit 0 swaps red and blue and bit 2 makes alpha one. U8U3U3U2 ignores SWIZ.
 * A mirrored field keeps its kind and width: S5S5U6's lane 0 is then S5 at bit 11.
 */
static void tex_raw_swizzle(unsigned code, unsigned swizzle, const TexRawFormat *f,
                            TexRawField field[4], uint8_t src[4])
{
    const unsigned n = tex_raw_channels(code, f);
    unsigned span = f->bits;
    bool mirror = false;

    memcpy(field, f->field, sizeof(f->field));
    if (n == 1) {
        memcpy(src, tex_swizzle1[swizzle], 4);
        return;
    }
    if (n == 2) {
        memcpy(src, tex_swizzle2[swizzle], 4);
        return;
    }
    if (code == 0x03) {
        memcpy(src, tex_swizzle4[0], 4);
        return;
    }
    if (n == 3) {
        span = 0;
        for (unsigned k = 0; k < f->count; k++) {
            if (f->field[k].kind != RAW_ONE) {
                span = MAX(span, f->field[k].lo + f->field[k].width);
            }
        }
        mirror = swizzle & 1;
        memcpy(src, tex_swizzle4[0], 4);
        if (f->field[3].kind == RAW_ONE) {
            src[3] = SRC_1;
        }
    } else {
        mirror = swizzle & 2;
        memcpy(src, tex_swizzle4[(swizzle >> 1 & 2) | (swizzle & 1)], 4);
    }
    for (unsigned k = 0; mirror && k < f->count; k++) {
        if (field[k].kind != RAW_ONE) {
            field[k].lo = span - field[k].lo - field[k].width;
        }
    }
}

static uint64_t tex_bits(uint64_t t, unsigned lo, unsigned width)
{
    return (t >> lo) & (width == 64 ? ~0ull : (1ull << width) - 1);
}

/* A w-bit field widened to 8 bits, its bits repeated from the top. */
static unsigned tex_widen(unsigned v, unsigned w)
{
    unsigned out = 0, filled = 0;

    while (filled < 8) {
        out = out << w | v;
        filled += w;
    }
    return (out >> (filled - 8)) & 0xff;
}

/* A w-bit signed field widened to a signed byte, the magnitude bits repeated below. */
static int tex_widen_signed(unsigned v, unsigned w)
{
    unsigned low = 0, filled = 0;

    if (w >= 8) {
        return (int8_t)v;
    }
    while (filled < 8 - w) {
        low = low << (w - 1) | (v & ((1u << (w - 1)) - 1));
        filled += w - 1;
    }
    return (int8_t)((v << (8 - w) | low >> (filled - (8 - w))) & 0xff);
}

/* An unsigned float with a five-bit exponent and m mantissa bits (F11, F10). */
static double tex_small_float(unsigned v, unsigned m)
{
    const unsigned e = v >> m, mant = v & ((1u << m) - 1);

    if (e == 31) {
        return mant ? NAN : INFINITY;
    }
    return e ? ldexp(1 + (double)mant / (1u << m), e - 15) : ldexp((double)mant / (1u << m), -14);
}

/* A double as the nearest half float, ties to even (the value an F16 query returns). */
static uint16_t tex_half(double v)
{
    const uint16_t sign = signbit(v) ? 0x8000 : 0;
    double m;
    int e;

    v = fabs(v);
    if (isnan(v)) {
        return sign | 0x7e00;
    }
    if (v >= 65520.0) {
        return sign | 0x7c00;
    }
    if (v < 0x1p-14) {
        return sign | (uint16_t)rint(v * 0x1p24);
    }
    frexp(v, &e);
    m = rint(ldexp(v, 11 - e) - 1024);
    if (m == 1024) {
        m = 0;
        e++;
    }
    return sign | (uint16_t)((e + 14) << 10) | (uint16_t)m;
}

/* sRGB bytes as linear (DOUTT0 GAMMA), through F32 as the ratio n / 255. */
static double tex_srgb[256];

/*
 * A byte field's lane for the F16 (_h) and F32 (_f) queries, exactly as tex_raw_lanes and
 * tex_raw_texel compute it: unorm8 n / 255, snorm8 max(n / 127, -1) indexed by the byte, and
 * sRGB. Fields narrower than 8 bits widen through tex_widen_u and tex_widen_s first.
 */
static float tex_u8_h[256], tex_u8_f[256], tex_s8_h[256], tex_s8_f[256];
static float tex_srgb_h[256], tex_srgb_f[256];
static uint8_t tex_widen_u[9][256];
static int8_t tex_widen_s[9][256];

static void __attribute__((constructor)) tex_srgb_init(void)
{
    for (unsigned n = 0; n < 256; n++) {
        const double c = (float)(n / 255.0);
        const double s = MAX((int8_t)n / 127.0, -1.0);

        tex_srgb[n] = c <= 0.04045 ? c / 12.92 : pow((c + 0.055) / 1.055, 2.4);
        tex_u8_h[n] = sgx_half_to_float(tex_half(n / 255.0));
        tex_u8_f[n] = n / 255.0;
        tex_s8_h[n] = sgx_half_to_float(tex_half(s));
        tex_s8_f[n] = s;
        tex_srgb_h[n] = sgx_half_to_float(tex_half(tex_srgb[n]));
        tex_srgb_f[n] = tex_srgb[n];
    }
    for (unsigned w = 1; w <= 8; w++) {
        for (unsigned v = 0; v < 1u << w; v++) {
            tex_widen_u[w][v] = w < 8 ? tex_widen(v, w) : v;
            /* A signed field has a sign and a magnitude bit at least. */
            tex_widen_s[w][v] = w >= 2 ? tex_widen_signed(v, w) : 0;
        }
    }
}

/* One field's value for the F16 and F32 queries; NORM off leaves byte fields integers. */
static double tex_raw_value(const TexRawField *f, uint64_t t, bool norm)
{
    const uint64_t v = tex_bits(t, f->lo, f->width);

    switch (f->kind) {
    case RAW_U: {
        const unsigned u = f->width < 8 ? tex_widen(v, f->width) : v;

        return norm ? u / 255.0 : u;
    }
    case RAW_S: {
        const int n = tex_widen_signed(v, f->width);

        return norm ? MAX(n / 127.0, -1.0) : n;
    }
    case RAW_U16:
        return v / 65535.0;
    case RAW_S16:
        return MAX((int16_t)v / 32767.0, -1.0);
    case RAW_F16:
        return sgx_half_to_float(v);
    case RAW_F32:
    case RAW_F32M: {
        const uint32_t w = f->kind == RAW_F32M ? v & 0x7fffffff : v;
        float x;

        memcpy(&x, &w, 4);
        return x;
    }
    case RAW_U24:
        return ldexp(v, -24);
    case RAW_U10:
        return v / 1023.0;
    case RAW_U2:
        return v / 3.0;
    case RAW_UF11:
        return tex_small_float(v, 6);
    case RAW_UF10:
        return tex_small_float(v, 5);
    case RAW_E5:
        return ldexp(v, (int)tex_bits(t, 27, 5) - 15 - 9);
    default:
        return 0;
    }
}

/* The formats whose every query passes through F16: the raw query returns the halves. */
static bool tex_raw_through_f16(unsigned code)
{
    return code == 0x0e || code == 0x19 || code == 0x1a || code == 0x9a;
}

/*
 * A raw format whose unconverted query is one word of unsigned bytes (every field unsigned,
 * eight bits or narrower, or the constant one): the TF filters those bytes (below,
 * tex_level). The signed and wider formats' unconverted words are returned unfiltered.
 */
static bool tex_raw_unsigned_bytes(const SgxTextureLayout *l)
{
    const TexRawFormat *f;

    if (l->format != SGX_TEXTURE_RAW || tex_raw_through_f16(l->code)) {
        return false;
    }
    f = tex_raw_format(l->code);
    if (f->bits > 32) {
        return false;
    }
    for (unsigned k = 0; k < f->count; k++) {
        if ((f->field[k].kind != RAW_U || f->field[k].width > 8) &&
            f->field[k].kind != RAW_ONE) {
            return false;
        }
    }
    return true;
}

/*
 * Such a texel's four lanes as halves. F11 and F10 widen to F16 exactly, NaN payloads
 * included; the rest round to nearest.
 */
static void tex_raw_halves(const SgxTextureLayout *l, uint64_t t, uint16_t h[4])
{
    const TexRawFormat *f = tex_raw_format(l->code);
    TexRawField field[4];
    uint8_t src[4];
    uint16_t chan[4];

    tex_raw_swizzle(l->code, l->swizzle1, f, field, src);
    for (unsigned k = 0; k < 4; k++) {
        const unsigned kind = field[k].kind;

        chan[k] = kind == RAW_ONE ? 0x3c00 :
                  kind == RAW_UF11 || kind == RAW_UF10 ?
                  tex_bits(t, field[k].lo, field[k].width) << (kind == RAW_UF11 ? 4 : 5) :
                  tex_half(tex_raw_value(&field[k], t, l->norm));
    }
    for (unsigned k = 0; k < 4; k++) {
        h[k] = src[k] < 4 ? chan[src[k]] : src[k] == SRC_1 ? 0x3c00 : 0;
    }
}

/*
 * The four lanes of a raw texel for the F16 (2) or F32 (3) query; lanes the DevKit leaves
 * undefined read 0. F16 lanes are exact halves.
 */
static void tex_raw_lanes(const SgxTextureLayout *l, uint64_t t, unsigned fconv,
                          unsigned code, bool gamma, double out[4])
{
    const TexRawFormat *f = tex_raw_format(code);
    const bool bytes = code <= 0x08 || code == 0x0c || code == 0x0d || code == 0x14 ||
                       code == 0x98 || code == 0x99;
    const double one = l->norm || !bytes ? 1 : code == 0x99 ? 127 : 255;
    TexRawField field[4];
    uint8_t src[4];
    double chan[4] = { 0 };

    /*
     * U16, S16, F32, U32 and the other formats wider than 8 bits a channel return one byte
     * to the F16 query, as a one-channel U8 or S8 under the one-channel swizzles, in one
     * word: the low byte, byte 4 of F32F32 and U32U32, and for U16x4 and S16x4 the low byte
     * of the channel the four-channel swizzle puts in blue. X8U24 returns 0.
     */
    if (fconv == 2 && (code == 0x09 || code == 0x0a || code == 0x0f || code == 0x10 ||
                       (code >= 0x12 && code <= 0x13) || (code >= 0x15 && code <= 0x18) ||
                       (code >= 0x1c && code <= 0x1f))) {
        const bool is_signed = code == 0x0a || code == 0x10 || code == 0x18 || code == 0x1d;
        TexRawField byte = { is_signed ? RAW_S : RAW_U, code >= 0x1c ? 32 : 0, 8 };
        double v;

        if (code == 0x1c || code == 0x1d) {
            tex_raw_swizzle(code, l->swizzle1, f, field, src);
            byte.lo = field[src[2]].lo;
        }
        v = code == 0x15 || code == 0x16 ? 0 : tex_raw_value(&byte, t, l->norm);
        for (unsigned k = 0; k < 2; k++) {
            const unsigned s = tex_swizzle1[l->swizzle1][k];

            out[k] = s == SRC_1 ? 1 : s == 0 ? v : 0;
        }
        out[2] = out[3] = 0;
        return;
    }
    if (tex_raw_through_f16(code)) {
        uint16_t h[4];

        tex_raw_halves(l, t, h);
        for (unsigned k = 0; k < 4; k++) {
            out[k] = sgx_half_to_float(h[k]);
        }
        return;
    }
    tex_raw_swizzle(code, l->swizzle1, f, field, src);
    for (unsigned k = 0; k < f->count; k++) {
        chan[k] = field[k].kind == RAW_ONE ? one : tex_raw_value(&field[k], t, l->norm);
    }
    /* SWIZZLE1_R's green reads 0 in the F16 query only. */
    if (tex_raw_channels(code, f) == 1 && l->swizzle1 == 0 && fconv != 2) {
        src[1] = SRC_UNDEF;
    }
    for (unsigned k = 0; k < 4; k++) {
        out[k] = src[k] < 4 ? chan[src[k]] : src[k] == SRC_1 ? one : 0;
        /*
         * Gamma 1 and 3: sRGB to linear on each converted channel of a normalised
         * unsigned byte format (see tex_raw_texel), alpha as stored.
         */
        if (gamma && src[k] < 4 && l->norm) {
            const unsigned channels = tex_raw_channels(code, f);
            const unsigned converted = channels == 1 ? 1 :
                                       channels == 2 ? (l->gamma_mode == 3 || code != l->code ? 2 : 1) :
                                       3;

            if (src[k] < converted) {
                out[k] = tex_srgb[(unsigned)lrint(out[k] * 255)];
            }
        }
    }
    /* X8U24 and U32U32 return red alone to the F32 query. */
    if (fconv == 3 && (code == 0x15 || code == 0x16 || code == 0x1f)) {
        out[1] = out[2] = out[3] = 0;
    }
}

/*
 * A raw texel for the F16 or F32 query, gamma included. Gamma 1 or 3 converts a normalised
 * unsigned byte format's red, green and blue (red alone for U8; U8U8 red, and green under
 * gamma 3). A format wider than 8 bits a channel reads its texel as U8U8 (16 bits) or
 * U8U8U8U8 (32), every colour byte converted, F32M's sign bit and X8U24's top byte as 0.
 * Signed formats change under gamma on the DevKit, but not by the sRGB curve, and S16, S16S16
 * and S32 in another way again: none of that is modelled, and they read as without gamma.
 */
static void tex_raw_texel(const SgxTextureLayout *l, uint64_t t, unsigned fconv, float rgba[4])
{
    const TexRawFormat *f = tex_raw_format(l->code);
    unsigned code = l->code;
    bool gamma = l->gamma_mode & 1, is_signed = code == 0x18;
    double out[4];

    for (unsigned k = 0; k < f->count; k++) {
        is_signed |= f->field[k].kind == RAW_S || f->field[k].kind == RAW_S16;
    }
    gamma &= !is_signed;
    if (gamma && f->bits != 8 && f->bits != 24) {
        bool wide = false;

        for (unsigned k = 0; k < f->count; k++) {
            wide |= f->field[k].kind != RAW_U && f->field[k].kind != RAW_ONE;
        }
        if (wide) {
            t &= code == 0x13 ? 0x7fffffff : code == 0x15 || code == 0x16 ? 0xffffff : ~0ull;
            code = f->bits == 16 ? 0x07 : 0x0c;
        }
    }
    tex_raw_lanes(l, t, fconv, code, gamma, out);
    for (unsigned k = 0; k < 4; k++) {
        rgba[k] = fconv == 2 ? sgx_half_to_float(tex_half(out[k])) : (float)out[k];
    }
}

/*
 * The DevKit drew the unconverted query under swizzle 0 and NORM on only; other swizzles
 * return the same words here.
 *
 * The words a raw texel returns to the unconverted query (FCONV NONE): its bits, a byte
 * format's bytes widened to eight bits each (a signed -128 reading -127, a constant one 0xff,
 * or 0x7f for S8S8S8), F32M's with the sign masked, X8U24's depth, or the F16 query's halves
 * for the formats that pass through F16. Returns the words.
 */
static unsigned tex_raw_words(const SgxTextureLayout *l, uint64_t t, uint32_t words[4])
{
    const unsigned code = l->code;
    const TexRawFormat *f = tex_raw_format(code);
    bool bytes = true;

    memset(words, 0, 4 * sizeof(words[0]));
    if (tex_raw_through_f16(code)) {
        uint16_t h[4];

        tex_raw_halves(l, t, h);
        words[0] = h[0] | (uint32_t)h[1] << 16;
        words[1] = h[2] | (uint32_t)h[3] << 16;
        return 2;
    }
    for (unsigned k = 0; k < f->count; k++) {
        bytes &= f->field[k].kind == RAW_U || f->field[k].kind == RAW_S ||
                 f->field[k].kind == RAW_ONE;
    }
    if (bytes) {
        for (unsigned k = 0; k < f->count; k++) {
            const TexRawField *field = &f->field[k];
            const uint64_t v = tex_bits(t, field->lo, field->width);
            unsigned b;

            if (field->kind == RAW_ONE) {
                b = code == 0x99 ? 0x7f : 0xff;
            } else if (field->kind == RAW_U) {
                b = field->width < 8 ? tex_widen(v, field->width) : v;
            } else {
                b = MAX(tex_widen_signed(v, field->width), -127) & 0xff;
            }
            words[0] |= b << (8 * k);
        }
        return 1;
    }
    words[0] = code == 0x13 ? t & 0x7fffffff : code == 0x15 ? t & 0xffffff : (uint32_t)t;
    if (f->bits == 64) {
        words[1] = t >> 32;
        return 2;
    }
    return 1;
}

/*
 * A raw texel for query fconv; FCONV NONE's words are carried as the floats' bits, which
 * sgx_tex_sample reads unfiltered, or bytewise for unsigned bytes (tex_level).
 */
static void tex_raw_bits(const SgxTextureLayout *l, uint64_t bits, unsigned fconv,
                         float rgba[4])
{
    if (fconv == 0) {
        uint32_t words[4];

        tex_raw_words(l, bits, words);
        memcpy(rgba, words, sizeof(words));
    } else {
        tex_raw_texel(l, bits, fconv == 3 ? 3 : 2, rgba);
    }
}

enum { TEX_LANE_CONST, TEX_LANE_U, TEX_LANE_S, TEX_LANE_SRGB };

/*
 * The lanes of a raw format whose fields are all bytes or narrower (unsigned, signed or the
 * constant one), fixed once per texture: tex_raw_lanes' swizzle, constant one, undefined
 * lanes and gamma. Such a format has no F16 or F32 query special case and no wide-format
 * gamma, so tex_raw_fast returns what tex_raw_texel does.
 */
static void tex_raw_plan(SgxTexture *t)
{
    const SgxTextureLayout *l = &t->layout;
    const TexRawFormat *f;
    TexRawField field[4];
    uint8_t src[4];
    unsigned channels, converted;
    bool gamma;
    float one;

    t->raw_fast = false;
    if (l->format != SGX_TEXTURE_RAW || (l->code >= 0x20 && (l->code < 0x98 || l->code > 0x9a)) ||
        tex_raw_through_f16(l->code) || l->swizzle1 > 7) {
        return;
    }
    f = tex_raw_format(l->code);
    gamma = (l->gamma_mode & 1) && l->norm;
    for (unsigned k = 0; k < f->count; k++) {
        const unsigned kind = f->field[k].kind;

        if ((kind != RAW_U && kind != RAW_S && kind != RAW_ONE) || f->field[k].width > 8 ||
            (kind == RAW_S && f->field[k].width < 2)) {
            return;
        }
        gamma &= kind != RAW_S;
    }
    channels = tex_raw_channels(l->code, f);
    converted = channels == 1 ? 1 : channels == 2 ? (l->gamma_mode == 3 ? 2 : 1) : 3;
    one = l->norm ? 1 : l->code == 0x99 ? 127 : 255;
    tex_raw_swizzle(l->code, l->swizzle1, f, field, src);
    for (unsigned k = 0; k < 4; k++) {
        const TexRawField *field_k = src[k] < 4 ? &field[src[k]] : NULL;

        t->raw_lo[k] = t->raw_width[k] = 0;
        t->raw_const[k] = src[k] == SRC_1 ? one : 0;
        t->raw_lane[k] = TEX_LANE_CONST;
        if (field_k && field_k->kind == RAW_ONE) {
            t->raw_const[k] = one;
        } else if (field_k) {
            t->raw_lo[k] = field_k->lo;
            t->raw_width[k] = field_k->width;
            t->raw_lane[k] = field_k->kind == RAW_S ? TEX_LANE_S :
                             gamma && src[k] < converted ? TEX_LANE_SRGB : TEX_LANE_U;
        }
    }
    t->raw_fast = true;
}

/* tex_raw_bits for a texture tex_raw_plan fixed, the F16 or F32 query (fconv not 0). */
static void tex_raw_fast(const SgxTexture *t, uint64_t bits, unsigned fconv, float rgba[4])
{
    const bool half = fconv != 3, norm = t->layout.norm;

    for (unsigned k = 0; k < 4; k++) {
        const unsigned w = t->raw_width[k];
        const unsigned v = (bits >> t->raw_lo[k]) & ((1u << w) - 1);

        switch (t->raw_lane[k]) {
        case TEX_LANE_U: {
            const unsigned b = tex_widen_u[w][v];

            rgba[k] = !norm ? b : half ? tex_u8_h[b] : tex_u8_f[b];
            break;
        }
        case TEX_LANE_S: {
            const int n = tex_widen_s[w][v];

            rgba[k] = !norm ? n : half ? tex_s8_h[n & 255] : tex_s8_f[n & 255];
            break;
        }
        case TEX_LANE_SRGB: {
            const unsigned b = tex_widen_u[w][v];

            rgba[k] = half ? tex_srgb_h[b] : tex_srgb_f[b];
            break;
        }
        default:
            rgba[k] = t->raw_const[k];
            break;
        }
    }
}

/* A raw texel of texture t for query fconv. */
static void tex_raw_sample(const SgxTexture *t, uint64_t bits, unsigned fconv, float rgba[4])
{
    if (t->raw_fast && fconv) {
        tex_raw_fast(t, bits, fconv, rgba);
    } else {
        tex_raw_bits(&t->layout, bits, fconv, rgba);
    }
}

static const uint8_t *tex_texel_at(const SgxTexture *t, unsigned face, unsigned level,
                                   unsigned x, unsigned y)
{
    const unsigned width = MAX(t->layout.width >> level, 1u);

    return t->texels + face * t->face_bytes + t->level_offset[level] +
           ((size_t)y * width + x) * t->bpp;
}

/*
 * A texel of a decoded level as floats for query fconv (0 unconverted, 2 F16, 3 F32); a
 * depth-stencil texture reads (depth, stencil, 0, 1).
 */
static void tex_texel(const SgxTexture *t, unsigned face, unsigned level, unsigned x,
                      unsigned y, unsigned fconv, float rgba[4])
{
    const uint8_t *p = tex_texel_at(t, face, level, x, y);

    if (t->layout.format == SGX_TEXTURE_RAW) {
        tex_raw_sample(t, ldq_le_p(p), fconv, rgba);
    } else if (t->layout.f32) {
        memcpy(&rgba[0], p, 4);
        memcpy(&rgba[1], p + 4, 4);
        rgba[2] = 0;
        rgba[3] = 1;
    } else if (t->layout.f16) {
        for (unsigned k = 0; k < 4; k++) {
            rgba[k] = sgx_half_to_float(lduw_le_p(p + k * 2));
        }
    } else {
        for (unsigned k = 0; k < 4; k++) {
            rgba[k] = tex_unorm8[p[k]];
        }
    }
}

/*
 * One axis of a texel address under an SgxTextureAddr mode, OpenGL's REPEAT,
 * MIRRORED_REPEAT, CLAMP_TO_EDGE and MIRROR_CLAMP_TO_EDGE. Linear textures repeat
 * and mirror too: gxm's restrictions are the library's.
 * REPEAT and MIRROR wrap over `period`, which is the size except for LINEAR_STRIDED,
 * whose period is the size rounded up to a power of two (DevKit, sgx_texture_layout);
 * the result then clamps to the size.
 */
static unsigned tex_address(int64_t position, unsigned size, unsigned period, unsigned mode)
{
    int64_t wrapped;

    if (mode == SGX_TEXTURE_ADDR_REPEAT) {
        if (!(period & (period - 1))) {
            wrapped = position & (period - 1);  /* the same as below, two's complement */
        } else {
            wrapped = position % (int64_t)period;
            wrapped = wrapped < 0 ? wrapped + period : wrapped;
        }
        return wrapped < size ? wrapped : size - 1;
    }
    if (mode == SGX_TEXTURE_ADDR_MIRROR) {
        wrapped = position % (2 * (int64_t)period);
        wrapped = wrapped < 0 ? wrapped + 2 * period : wrapped;
        wrapped = wrapped < period ? wrapped : 2 * period - 1 - wrapped;
        return wrapped < size ? wrapped : size - 1;
    }
    if (mode == SGX_TEXTURE_ADDR_MIRROR_CLAMP && position < 0) {
        position = -1 - position;
    }
    return position <= 0 ? 0 : position >= size - 1 ? size - 1 : (unsigned)position;
}

/*
 * Filter weights take SGX_TEX_WEIGHT_BITS fraction bits.
 * Open: the TF's weight precision is not documented; eight bits is the common
 * sub-texel precision (Vulkan's subTexelPrecisionBits on PowerVR Rogue). A gradient
 * texture sampled across a texel at 1/1024 steps would show the step size.
 * DevKit: a 2x1 texel
 * ramp (0, 1) over 256 pixels read (32k + 16)/256 where the exact fraction is
 * (32k + 17)/256, k = 0..7, so eight rounded bits (this model) read one U8 step high
 * there. The DevKit is consistent with 4 to 7 truncated bits, or with 8 truncated bits of a
 * coordinate a little under the exact one; this ramp does not tell them apart.
 */
#define SGX_TEX_WEIGHT_BITS 8

/*
 * A point or bilinear read of one level at texel coordinates (s, t), which span
 * tex_span(): a side wider than the decoded texels addresses them modulo their count.
 */
/*
 * One axis of a border-mode texture's texel (SgxTextureLayout border_side). The axis spans
 * pow2ceil(size) texels, the image's first size and its last column or row repeated over the
 * rest (DevKit: 6x5 LINEAR and SWIZZLED_ARBITRARY, and 12x10 with borders).
 * CLAMP_FULL_BORDER reads the near border below 0 and the far border from the span's end, so
 * a power-of-two axis has it right past the image and a 12-texel one from texel 16.
 * REPEAT_IGNORE_BORDER repeats over the span and CLAMP_IGNORE_BORDER clamps over the image.
 * CLAMP_HALF_BORDER addresses as CLAMP_FULL_BORDER; tex_level() keeps its coordinate on the
 * image, so a filter blends the edge with the border at most half and half.
 * An axis under modes 0-3 addresses as tex_address() does. Returns -1 for the near border
 * and size for the far one.
 */
static int64_t tex_border_axis(int64_t position, unsigned size, unsigned mode)
{
    switch (mode) {
    case SGX_TEXTURE_ADDR_CLAMP_FULL_BORDER:
    case SGX_TEXTURE_ADDR_CLAMP_HALF_BORDER:
        return position < 0 ? -1 : position >= pow2ceil(size) ? size :
               MIN(position, (int64_t)size - 1);
    case SGX_TEXTURE_ADDR_REPEAT_IGNORE_BORDER:
        return tex_address(position, size, pow2ceil(size), SGX_TEXTURE_ADDR_REPEAT);
    case SGX_TEXTURE_ADDR_CLAMP_IGNORE_BORDER:
        return tex_address(position, size, size, SGX_TEXTURE_ADDR_CLAMP);
    default:
        return tex_address(position, size, size, mode);
    }
}

/*
 * A border-mode texture's texel at (x, y), -1 to the size on each axis: the image inside,
 * otherwise the border block's corner table for the side, or its edges (bottom, left, right
 * and top, the side's texels each), the left and right edges border_step texels a row.
 */
static void tex_border_texel(const SgxTexture *t, int64_t x, int64_t y, unsigned fconv,
                             float rgba[4])
{
    const SgxTextureLayout *l = &t->layout;
    const unsigned w = l->width, h = l->height, side = l->border_side;
    const size_t edges = 52 + 4 * ((size_t)side - 1);
    size_t k;

    x = tex_border_axis(x, w, l->addr_u);
    y = tex_border_axis(y, h, l->addr_v);
    if (x >= 0 && x < w && y >= 0 && y < h) {
        tex_texel(t, 0, 0, x, y, fconv, rgba);
        return;
    }
    if ((x == -1 || x == w) && (y == -1 || y == h)) {
        k = 4 * ctz32(side) + (x == w) + 2 * (y == h);
    } else if (y == -1) {
        k = edges + 3 * side + x;
    } else if (y == h) {
        k = edges + x;
    } else if (x == -1) {
        k = edges + side + y * l->border_step;
    } else {
        k = edges + 2 * side + y * l->border_step;
    }
    tex_raw_sample(t, ldq_le_p(t->texels + t->face_bytes + k * 8), fconv, rgba);
}

/* The texel under a filter tap at integer texel coordinates of a level. */
static void tex_tap(const SgxTexture *t, unsigned face, unsigned level, int64_t x, int64_t y,
                    unsigned fconv, float rgba[4])
{
    const unsigned width = MAX(t->layout.width >> level, 1u);
    const unsigned height = MAX(t->layout.height >> level, 1u);
    const unsigned span_u = tex_span(&t->layout, level, false);
    const unsigned span_v = tex_span(&t->layout, level, true);
    const unsigned period_u = t->layout.strided ? pow2ceil(span_u) : span_u;
    const unsigned period_v = t->layout.strided ? pow2ceil(span_v) : span_v;
    /* A cube face clamps at its edges; other textures take their address modes. */
    const unsigned mode_u = t->layout.cube ? SGX_TEXTURE_ADDR_CLAMP : t->layout.addr_u;
    const unsigned mode_v = t->layout.cube ? SGX_TEXTURE_ADDR_CLAMP : t->layout.addr_v;

    if (t->layout.border_side) {
        tex_border_texel(t, x, y, fconv, rgba);
        return;
    }
    tex_texel(t, face, level,
              tex_address(x, span_u, period_u, mode_u) & (span_u == width ? ~0u : width - 1),
              tex_address(y, span_v, period_v, mode_v) & (span_v == height ? ~0u : height - 1),
              fconv, rgba);
}

static void tex_level(const SgxTexture *t, unsigned face, unsigned level, double s, double tt,
                      bool nearest, unsigned fconv, float rgba[4])
{
    float corner[4][4];

    if (!isfinite(s) || !isfinite(tt)) {
        s = isfinite(s) ? s : 0;
        tt = isfinite(tt) ? tt : 0;
    }
    s = MIN(MAX(s, -(double)(1 << 24)), (double)(1 << 24));
    tt = MIN(MAX(tt, -(double)(1 << 24)), (double)(1 << 24));
    /*
     * CLAMP_HALF_BORDER is OpenGL's CLAMP: the coordinate stays on the image, [0, size], and
     * a bilinear tap past the edge reads the border (DevKit, SWIZZLED
     * 8x8 LINEAR: half the edge texel and half the border outside). A point sample stays on
     * the image's texels.
     */
    if (t->layout.border_side) {
        const double w = t->layout.width, h = t->layout.height;

        if (t->layout.addr_u == SGX_TEXTURE_ADDR_CLAMP_HALF_BORDER) {
            s = MIN(MAX(s, 0), nearest ? w - 0.5 : w);
        }
        if (t->layout.addr_v == SGX_TEXTURE_ADDR_CLAMP_HALF_BORDER) {
            tt = MIN(MAX(tt, 0), nearest ? h - 0.5 : h);
        }
    }
    if (nearest) {
        tex_tap(t, face, level, floor(s), floor(tt), fconv, rgba);
        return;
    }
    const int64_t fs = llround((s - 0.5) * (1 << SGX_TEX_WEIGHT_BITS));
    const int64_t ft = llround((tt - 0.5) * (1 << SGX_TEX_WEIGHT_BITS));
    const int64_t x = fs >> SGX_TEX_WEIGHT_BITS, y = ft >> SGX_TEX_WEIGHT_BITS;
    const float a = (fs & ((1 << SGX_TEX_WEIGHT_BITS) - 1)) / (float)(1 << SGX_TEX_WEIGHT_BITS);
    const float b = (ft & ((1 << SGX_TEX_WEIGHT_BITS) - 1)) / (float)(1 << SGX_TEX_WEIGHT_BITS);

    for (unsigned k = 0; k < 4; k++) {
        tex_tap(t, face, level, x + (k & 1), y + (k >> 1), fconv, corner[k]);
    }
    /*
     * The unconverted query of unsigned bytes filters each byte of the words, rounding to
     * the nearest integer, halves up, after each pass (DevKit: a U8888 texture magnified 2x, every byte of
     * 65536 pixels; rounding once at the end missed 6%). Only quarter weights were measured,
     * so the pass order (horizontal first here, vertical first fits too) is open.
     */
    if (fconv == 0 && tex_raw_unsigned_bytes(&t->layout)) {
        uint32_t w[4], out = 0;

        for (unsigned k = 0; k < 4; k++) {
            memcpy(&w[k], corner[k], sizeof(w[k]));
        }
        for (unsigned c = 0; c < 32; c += 8) {
            const float row0 = floorf(((w[0] >> c) & 0xff) * (1 - a) +
                                      ((w[1] >> c) & 0xff) * a + 0.5f);
            const float row1 = floorf(((w[2] >> c) & 0xff) * (1 - a) +
                                      ((w[3] >> c) & 0xff) * a + 0.5f);

            out |= (uint32_t)floorf(row0 * (1 - b) + row1 * b + 0.5f) << c;
        }
        memset(rgba, 0, 4 * sizeof(rgba[0]));
        memcpy(&rgba[0], &out, sizeof(out));
        return;
    }
    for (unsigned c = 0; c < 4; c++) {
        rgba[c] = (corner[0][c] * (1 - a) + corner[1][c] * a) * (1 - b) +
                  (corner[2][c] * (1 - a) + corner[3][c] * a) * b;
    }
}

/*
 * OpenGL ES 2.0's cube map face selection (Table 3.21): the major axis names the face,
 * and the other two components, divided by it, the face coordinates.
 */
unsigned sgx_tex_cube_face(const float dir[3], float *s, float *t)
{
    const float ax = fabsf(dir[0]), ay = fabsf(dir[1]), az = fabsf(dir[2]);
    float sc, tc, ma;
    unsigned face;

    if (ax >= ay && ax >= az) {
        face = dir[0] >= 0 ? 0 : 1;
        sc = dir[0] >= 0 ? -dir[2] : dir[2];
        tc = -dir[1];
        ma = ax;
    } else if (ay >= az) {
        face = dir[1] >= 0 ? 2 : 3;
        sc = dir[0];
        tc = dir[1] >= 0 ? dir[2] : -dir[2];
        ma = ay;
    } else {
        face = dir[2] >= 0 ? 4 : 5;
        sc = dir[2] >= 0 ? dir[0] : -dir[0];
        tc = -dir[1];
        ma = az;
    }
    ma = ma > 0 ? ma : 1;
    *s = (sc / ma + 1) * 0.5f;
    *t = (tc / ma + 1) * 0.5f;
    return face;
}

float sgx_tex_lod(const SgxTexture *t, float dudx, float dvdx, float dudy, float dvdy)
{
    const double w = tex_span(&t->layout, 0, false), h = tex_span(&t->layout, 0, true);
    const double x = hypot(dudx * w, dvdx * h), y = hypot(dudy * w, dvdy * h);
    const double rho = MAX(x, y);

    /* No derivative (a vertex task, a single pixel): the top level's scale. */
    return (rho > 0 ? log2(rho) : -INFINITY) + t->bias;
}

void sgx_tex_sample(const SgxTexture *t, const float coord[3], float lod, unsigned fconv,
                    float rgba[4])
{
    const SgxTextureLayout *l = &t->layout;
    /*
     * A raw texture's unconverted words come from the nearest level. They are not filtered
     * either, the nearest texel, except a word of unsigned bytes, which tex_level filters
     * bytewise; blending two levels' bytes was not measured.
     */
    const bool words = l->format == SGX_TEXTURE_RAW && fconv == 0;
    const bool unfiltered = words && !tex_raw_unsigned_bytes(l);
    unsigned face = 0;
    float u = coord[0], v = coord[1];

    if (l->cube) {
        face = sgx_tex_cube_face(coord, &u, &v);
    }
    /* LODMIN: no level below it is sampled (DevKit, whole levels 0-15). */
    if (l->lod_min && !(lod >= l->lod_min)) {
        lod = l->lod_min;
    }
    /*
     * OpenGL's rule: a level of detail of 0 or less magnifies level 0 under MAGFILTER,
     * above it minifies under MINFILTER and, with more than one level, MIPFILTER picks
     * the nearest level or blends the two around it. A NaN magnifies.
     */
    if (!(lod > 0)) {
        tex_level(t, face, 0, (double)u * tex_span(l, 0, false),
                  (double)v * tex_span(l, 0, true), l->mag_nearest || unfiltered, fconv, rgba);
        return;
    }
    const float top = l->levels - 1;
    const float d = MIN(lod, top);

    if (l->levels == 1 || !l->mip_linear || words) {
        /* The nearest level: ceil(d + 0.5) - 1, OpenGL ES 2.0 3.7.7. */
        const unsigned level = l->levels == 1 ? 0 : (unsigned)MAX(ceilf(d + 0.5f) - 1, 0.0f);

        tex_level(t, face, level, (double)u * tex_span(l, level, false),
                  (double)v * tex_span(l, level, true), l->min_nearest || unfiltered, fconv,
                  rgba);
        return;
    }
    {
        const unsigned level0 = (unsigned)floorf(d), level1 = MIN(level0 + 1, l->levels - 1);
        const float blend = d - level0;
        float second[4];

        tex_level(t, face, level0, (double)u * tex_span(l, level0, false),
                  (double)v * tex_span(l, level0, true), l->min_nearest, fconv, rgba);
        tex_level(t, face, level1, (double)u * tex_span(l, level1, false),
                  (double)v * tex_span(l, level1, true), l->min_nearest, fconv, second);
        for (unsigned c = 0; c < 4; c++) {
            rgba[c] = rgba[c] * (1 - blend) + second[c] * blend;
        }
    }
}

unsigned sgx_tex_result(const SgxTexture *t, const float rgba[4], unsigned fconv,
                        uint32_t *words)
{
    /*
     * A raw texture's unconverted query returns sgx_tex_sample's words: two for the 64-bit
     * formats and those that pass through F16, one otherwise.
     */
    if (fconv == 0 && t && t->layout.format == SGX_TEXTURE_RAW) {
        const unsigned code = t->layout.code;

        memcpy(words, rgba, 2 * sizeof(words[0]));
        return tex_raw_through_f16(code) || tex_raw_format(code)->bits == 64 ? 2 : 1;
    }
    if (fconv == 3) {
        for (unsigned k = 0; k < 4; k++) {
            memcpy(&words[k], &rgba[k], sizeof(words[k]));
        }
        return 4;
    }
    /*
     * FCONV NONE returns the texel in its own format. A byte format's filtered texel is
     * one word, red in bits 7..0 up to alpha in 31..24 after the swizzle, which is the
     * U8888 ABGR texel as memory holds it: the shell's background object reads the other
     * framebuffer so, one word under TAGSIZE 1. Half-float and sRGB textures decode to
     * halves and return them as F16 does.
     * Open: FCONV NONE of a one-component or ARGB byte texture (which bytes, and
     * whether the swizzle applies) and of an sRGB texture. A raw U8888 texture's filtered
     * bytes are measured (tex_level).
     */
    /* An F32 one-component texture's own format is one F32 word (the "float" query). */
    if (fconv == 0 && t && t->layout.format == SGX_TEXTURE_F32_R) {
        memcpy(&words[0], &rgba[0], sizeof(words[0]));
        return 1;
    }
    if (fconv == 0 && t && !t->layout.f16 && !t->layout.f32) {
        words[0] = 0;
        for (unsigned k = 0; k < 4; k++) {
            const float c = MIN(MAX(rgba[k], 0.0f), 1.0f);

            words[0] |= (uint32_t)lrintf(c * 255.0f) << (k * 8);
        }
        return 1;
    }
    for (unsigned k = 0; k < 2; k++) {
        words[k] = sgx_float_to_half(rgba[k * 2]) |
                   (uint32_t)sgx_float_to_half(rgba[k * 2 + 1]) << 16;
    }
    return 2;
}
