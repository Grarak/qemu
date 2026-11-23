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

void sgx_tex_setup(SgxTexture *t)
{
    size_t offset = 0;

    t->bpp = t->layout.f16 || t->layout.f32 ? 8 : 4;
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

/* A texel of a decoded level as floats; a depth-stencil texture reads (depth, stencil, 0, 1). */
static void tex_texel(const SgxTexture *t, unsigned face, unsigned level, unsigned x,
                      unsigned y, float rgba[4])
{
    const unsigned width = MAX(t->layout.width >> level, 1u);
    const uint8_t *p = t->texels + face * t->face_bytes + t->level_offset[level] +
                       ((size_t)y * width + x) * t->bpp;

    if (t->layout.f32) {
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
static void tex_level(const SgxTexture *t, unsigned face, unsigned level, double s, double tt,
                      bool nearest, float rgba[4])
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
    float corner[4][4];

    if (!isfinite(s) || !isfinite(tt)) {
        s = isfinite(s) ? s : 0;
        tt = isfinite(tt) ? tt : 0;
    }
    s = MIN(MAX(s, -(double)(1 << 24)), (double)(1 << 24));
    tt = MIN(MAX(tt, -(double)(1 << 24)), (double)(1 << 24));
    if (nearest) {
        tex_texel(t, face, level,
                  tex_address(floor(s), span_u, period_u, mode_u) & (span_u == width ? ~0u : width - 1),
                  tex_address(floor(tt), span_v, period_v, mode_v) & (span_v == height ? ~0u : height - 1),
                  rgba);
        return;
    }
    const int64_t fs = llround((s - 0.5) * (1 << SGX_TEX_WEIGHT_BITS));
    const int64_t ft = llround((tt - 0.5) * (1 << SGX_TEX_WEIGHT_BITS));
    const int64_t x = fs >> SGX_TEX_WEIGHT_BITS, y = ft >> SGX_TEX_WEIGHT_BITS;
    const float a = (fs & ((1 << SGX_TEX_WEIGHT_BITS) - 1)) / (float)(1 << SGX_TEX_WEIGHT_BITS);
    const float b = (ft & ((1 << SGX_TEX_WEIGHT_BITS) - 1)) / (float)(1 << SGX_TEX_WEIGHT_BITS);

    for (unsigned k = 0; k < 4; k++) {
        tex_texel(t, face, level,
                  tex_address(x + (k & 1), span_u, period_u, mode_u) &
                  (span_u == width ? ~0u : width - 1),
                  tex_address(y + (k >> 1), span_v, period_v, mode_v) &
                  (span_v == height ? ~0u : height - 1), corner[k]);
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

void sgx_tex_sample(const SgxTexture *t, const float coord[3], float lod, float rgba[4])
{
    const SgxTextureLayout *l = &t->layout;
    unsigned face = 0;
    float u = coord[0], v = coord[1];

    if (l->cube) {
        face = sgx_tex_cube_face(coord, &u, &v);
    }
    /*
     * OpenGL's rule: a level of detail of 0 or less magnifies level 0 under MAGFILTER,
     * above it minifies under MINFILTER and, with more than one level, MIPFILTER picks
     * the nearest level or blends the two around it. A NaN magnifies.
     */
    if (!(lod > 0)) {
        tex_level(t, face, 0, (double)u * tex_span(l, 0, false),
                  (double)v * tex_span(l, 0, true), l->mag_nearest, rgba);
        return;
    }
    const float top = l->levels - 1;
    const float d = MIN(lod, top);

    if (l->levels == 1 || !l->mip_linear) {
        /* The nearest level: ceil(d + 0.5) - 1, OpenGL ES 2.0 3.7.7. */
        const unsigned level = l->levels == 1 ? 0 : (unsigned)MAX(ceilf(d + 0.5f) - 1, 0.0f);

        tex_level(t, face, level, (double)u * tex_span(l, level, false),
                  (double)v * tex_span(l, level, true), l->min_nearest, rgba);
        return;
    }
    {
        const unsigned level0 = (unsigned)floorf(d), level1 = MIN(level0 + 1, l->levels - 1);
        const float blend = d - level0;
        float second[4];

        tex_level(t, face, level0, (double)u * tex_span(l, level0, false),
                  (double)v * tex_span(l, level0, true), l->min_nearest, rgba);
        tex_level(t, face, level1, (double)u * tex_span(l, level1, false),
                  (double)v * tex_span(l, level1, true), l->min_nearest, second);
        for (unsigned c = 0; c < 4; c++) {
            rgba[c] = rgba[c] * (1 - blend) + second[c] * blend;
        }
    }
}

unsigned sgx_tex_result(const SgxTexture *t, const float rgba[4], unsigned fconv,
                        uint32_t *words)
{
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
     * whether the swizzle applies), of an sRGB texture, and the TF's rounding of a
     * filtered byte (round to nearest here).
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
