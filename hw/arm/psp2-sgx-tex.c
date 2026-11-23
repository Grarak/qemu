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
     * magnification and minification filters.
     */
    t->bias = ((int)((t->words[0] >> 21) & 63) - 31) / 8.0f;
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
 */
static unsigned tex_address(int64_t position, unsigned size, unsigned mode)
{
    if (mode == SGX_TEXTURE_ADDR_REPEAT && !(size & (size - 1))) {
        return position & (size - 1);           /* the same as below, two's complement */
    }
    if (mode == SGX_TEXTURE_ADDR_REPEAT) {
        int64_t wrapped = position % (int64_t)size;

        return wrapped < 0 ? wrapped + size : wrapped;
    }
    if (mode == SGX_TEXTURE_ADDR_MIRROR) {
        int64_t wrapped = position % (2 * (int64_t)size);

        wrapped = wrapped < 0 ? wrapped + 2 * size : wrapped;
        return wrapped < size ? wrapped : 2 * size - 1 - wrapped;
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
 */
#define SGX_TEX_WEIGHT_BITS 8

/* A point or bilinear read of one level at texel coordinates (s, t). */
static void tex_level(const SgxTexture *t, unsigned face, unsigned level, double s, double tt,
                      bool nearest, float rgba[4])
{
    const unsigned width = MAX(t->layout.width >> level, 1u);
    const unsigned height = MAX(t->layout.height >> level, 1u);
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
        tex_texel(t, face, level, tex_address(floor(s), width, mode_u),
                  tex_address(floor(tt), height, mode_v), rgba);
        return;
    }
    const int64_t fs = llround((s - 0.5) * (1 << SGX_TEX_WEIGHT_BITS));
    const int64_t ft = llround((tt - 0.5) * (1 << SGX_TEX_WEIGHT_BITS));
    const int64_t x = fs >> SGX_TEX_WEIGHT_BITS, y = ft >> SGX_TEX_WEIGHT_BITS;
    const float a = (fs & ((1 << SGX_TEX_WEIGHT_BITS) - 1)) / (float)(1 << SGX_TEX_WEIGHT_BITS);
    const float b = (ft & ((1 << SGX_TEX_WEIGHT_BITS) - 1)) / (float)(1 << SGX_TEX_WEIGHT_BITS);

    for (unsigned k = 0; k < 4; k++) {
        tex_texel(t, face, level, tex_address(x + (k & 1), width, mode_u),
                  tex_address(y + (k >> 1), height, mode_v), corner[k]);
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
    const double w = t->layout.width, h = t->layout.height;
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
        tex_level(t, face, 0, (double)u * l->width, (double)v * l->height,
                  l->mag_nearest, rgba);
        return;
    }
    const float top = l->levels - 1;
    const float d = MIN(lod, top);

    if (l->levels == 1 || !l->mip_linear) {
        /* The nearest level: ceil(d + 0.5) - 1, OpenGL ES 2.0 3.7.7. */
        const unsigned level = l->levels == 1 ? 0 : (unsigned)MAX(ceilf(d + 0.5f) - 1, 0.0f);

        tex_level(t, face, level, (double)u * MAX(l->width >> level, 1u),
                  (double)v * MAX(l->height >> level, 1u), l->min_nearest, rgba);
        return;
    }
    {
        const unsigned level0 = (unsigned)floorf(d), level1 = MIN(level0 + 1, l->levels - 1);
        const float blend = d - level0;
        float second[4];

        tex_level(t, face, level0, (double)u * MAX(l->width >> level0, 1u),
                  (double)v * MAX(l->height >> level0, 1u), l->min_nearest, rgba);
        tex_level(t, face, level1, (double)u * MAX(l->width >> level1, 1u),
                  (double)v * MAX(l->height >> level1, 1u), l->min_nearest, second);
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
