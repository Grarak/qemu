/*
 * SPDX-License-Identifier: GPL-2.0-or-later AND MIT
 *
 * PlayStation Vita ("psp2") machine: PVRTC and PVRTC-II texture decoding.
 *
 * Ported to C from Vita3K's vita3k/renderer/src/texture/pvrt-dec.cpp, which
 * is the PowerVR SDK's PVRCore/texture/PVRTDecompress.cpp (MIT, Copyright (c)
 * Imagination Technologies Ltd, notice below) with PVRTC-II decoding added
 * by the Vita3K team (Copyright (C) Vita3K team, GPL-2.0 or, at your option,
 * any later version). Only the PVRTC part is ported; the ETC decoder is not.
 * The PVRTC-I arithmetic is kept bit-exact with the source. The PVRTC-II
 * modes (hard-transition colours, palette order, punch-through) and the wrap
 * of textures below 2x2 words follow the DevKit instead (every 8x8
 * sample of all four formats, every combination of H and M bits per word,
 * one-word textures and every mode-3 palette entry), and Sony's GPU User's Guide, Appendix B.
 *
 * PowerVR SDK license:
 *
 * The MIT License (MIT)
 * Copyright (c) Imagination Technologies Ltd.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "hw/arm/psp2-sgx-pvrtc.h"

typedef struct PvrPixel32 {
    uint8_t red, green, blue, alpha;
} PvrPixel32;

typedef struct PvrPixel128S {
    int32_t red, green, blue, alpha;
} PvrPixel128S;

typedef struct PvrWord {
    uint32_t mod;       /* u32ModulationData */
    uint32_t color;     /* u32ColorData */
} PvrWord;

typedef struct PvrWordIndices {
    int P[2], Q[2], R[2], S[2];
} PvrWordIndices;

static PvrPixel32 pvr_color_a(uint32_t c, uint32_t ii)
{
    PvrPixel32 color;

    if (c & (ii ? 0x80000000u : 0x8000u)) {
        /* Opaque colour mode: RGB 554 */
        color.red = (c & 0x7c00) >> 10;
        color.green = (c & 0x3e0) >> 5;
        color.blue = (uint8_t)(c & 0x1e) | ((c & 0x1e) >> 4);
        color.alpha = 0xf;
    } else {
        /* Transparent colour mode: ARGB 3443 */
        color.red = (uint8_t)((c & 0xf00) >> 7) | ((c & 0xf00) >> 11);
        color.green = (uint8_t)((c & 0xf0) >> 3) | ((c & 0xf0) >> 7);
        color.blue = (uint8_t)((c & 0xe) << 1) | ((c & 0xe) >> 2);
        color.alpha = (c & 0x7000) >> 11;
    }
    return color;
}

static PvrPixel32 pvr_color_b(uint32_t c, uint32_t ii)
{
    PvrPixel32 color;

    if (c & 0x80000000u) {
        /* Opaque colour mode: RGB 555 */
        color.red = (c & 0x7c000000) >> 26;
        color.green = (c & 0x3e00000) >> 21;
        color.blue = (c & 0x1f0000) >> 16;
        color.alpha = 0xf;
    } else {
        /* Transparent colour mode: ARGB 3444 */
        color.red = ((c & 0xf000000) >> 23) | ((c & 0xf000000) >> 27);
        color.green = ((c & 0xf00000) >> 19) | ((c & 0xf00000) >> 23);
        color.blue = ((c & 0xf0000) >> 15) | ((c & 0xf0000) >> 19);
        color.alpha = (uint8_t)((c & 0x70000000) >> 27) | (ii & 1);
    }
    return color;
}

static PvrPixel128S pvr_widen(PvrPixel32 p)
{
    return (PvrPixel128S) { p.red, p.green, p.blue, p.alpha };
}

/* Expand a 5-bit colour / 4-bit alpha to 8 bits the way interpolation does. */
static PvrPixel128S pvr_expand(PvrPixel128S c, unsigned bpp)
{
    int32_t scale = (bpp == 2 ? 8 : 4) * 4;

    c.red *= scale;
    c.green *= scale;
    c.blue *= scale;
    c.alpha *= scale;
    if (bpp == 2) {
        c.red = (c.red >> 7) + (c.red >> 2);
        c.green = (c.green >> 7) + (c.green >> 2);
        c.blue = (c.blue >> 7) + (c.blue >> 2);
        c.alpha = (c.alpha >> 5) + (c.alpha >> 1);
    } else {
        c.red = (c.red >> 6) + (c.red >> 1);
        c.green = (c.green >> 6) + (c.green >> 1);
        c.blue = (c.blue >> 6) + (c.blue >> 1);
        c.alpha = (c.alpha >> 4) + c.alpha;
    }
    return c;
}

static void pvr_color_ab_expanded(uint32_t c, PvrPixel128S *a, PvrPixel128S *b,
                                  unsigned bpp)
{
    *a = pvr_expand(pvr_widen(pvr_color_a(c, 1)), bpp);
    *b = pvr_expand(pvr_widen(pvr_color_b(c, 1)), bpp);
}

/* Bilinearly upscale the four word colours to one word's worth of texels. */
static void pvr_interpolate(PvrPixel32 P, PvrPixel32 Q, PvrPixel32 R,
                            PvrPixel32 S, PvrPixel128S *out, unsigned bpp)
{
    int32_t ww = bpp == 2 ? 8 : 4;
    int32_t wh = 4;
    PvrPixel128S hP = pvr_widen(P), hQ = pvr_widen(Q);
    PvrPixel128S hR = pvr_widen(R), hS = pvr_widen(S);
    PvrPixel128S qp = { hQ.red - hP.red, hQ.green - hP.green,
                        hQ.blue - hP.blue, hQ.alpha - hP.alpha };
    PvrPixel128S sr = { hS.red - hR.red, hS.green - hR.green,
                        hS.blue - hR.blue, hS.alpha - hR.alpha };
    /* 2bpp walks x outside and y inside; 4bpp the other way round. */
    int32_t outer_n = bpp == 2 ? ww : wh;
    int32_t inner_n = bpp == 2 ? wh : ww;

    hP.red *= ww;
    hP.green *= ww;
    hP.blue *= ww;
    hP.alpha *= ww;
    hR.red *= ww;
    hR.green *= ww;
    hR.blue *= ww;
    hR.alpha *= ww;

    for (int32_t o = 0; o < outer_n; o++) {
        PvrPixel128S r = { 4 * hP.red, 4 * hP.green, 4 * hP.blue,
                           4 * hP.alpha };
        PvrPixel128S dy = { hR.red - hP.red, hR.green - hP.green,
                            hR.blue - hP.blue, hR.alpha - hP.alpha };

        for (int32_t i = 0; i < inner_n; i++) {
            PvrPixel128S *px;

            if (bpp == 2) {
                px = &out[i * ww + o];
                px->red = (r.red >> 7) + (r.red >> 2);
                px->green = (r.green >> 7) + (r.green >> 2);
                px->blue = (r.blue >> 7) + (r.blue >> 2);
                px->alpha = (r.alpha >> 5) + (r.alpha >> 1);
            } else {
                px = &out[o * ww + i];
                px->red = (r.red >> 6) + (r.red >> 1);
                px->green = (r.green >> 6) + (r.green >> 1);
                px->blue = (r.blue >> 6) + (r.blue >> 1);
                px->alpha = (r.alpha >> 4) + r.alpha;
            }
            r.red += dy.red;
            r.green += dy.green;
            r.blue += dy.blue;
            r.alpha += dy.alpha;
        }

        hP.red += qp.red;
        hP.green += qp.green;
        hP.blue += qp.blue;
        hP.alpha += qp.alpha;
        hR.red += sr.red;
        hR.green += sr.green;
        hR.blue += sr.blue;
        hR.alpha += sr.alpha;
    }
}

/*
 * PVRTC-II hard transition: the intrablock one decode writes, the word-sized
 * square between the P, Q, R and S centres (x 2-5 at 4bpp, 4-11 at 2bpp).
 */
static bool pvr_hard_centre(unsigned x, unsigned y, unsigned bpp)
{
    unsigned ww = bpp == 2 ? 8 : 4;

    return y >= 2 && y <= 5 && x >= ww / 2 && x < ww / 2 + ww;
}

static void pvr_unpack_modulations(PvrWord word, PvrWord nw_word,
                                   int ox, int oy, int32_t values[16][8],
                                   int32_t modes[16][8], unsigned bpp,
                                   uint32_t ii)
{
    uint32_t mode = word.color & 0x1;
    uint32_t bits = word.mod;
    bool hard = ii && (nw_word.color & (1u << 15));

    if (bpp == 2) {
        if (mode) {
            /* Which of the three interpolated modes is in use? */
            if (bits & 0x1) {
                /*
                 * The centre texel's (y == 2, x == 4) LSB, bit 20, selects
                 * V-only over H-only; bit 21 then stands for both its bits.
                 */
                mode = (bits & (1u << 20)) ? 3 : 2;
                if (bits & (1u << 21)) {
                    bits |= 1u << 20;
                } else {
                    bits &= ~(1u << 20);
                }
            }
            if (bits & 0x2) {
                bits |= 0x1;
            } else {
                bits &= ~0x1u;
            }

            for (int y = 0; y < 4; y++) {
                for (int x = 0; x < 8; x++) {
                    modes[x + ox][y + oy] = mode;
                    if (((x ^ y) & 1) == 0) {
                        values[x + ox][y + oy] = bits & 3;
                        bits >>= 2;
                    } else {
                        values[x + ox][y + oy] = 0;
                    }
                    if (hard && pvr_hard_centre(x + ox, y + oy, bpp)) {
                        /* Non-interpolated base colours */
                        modes[x + ox][y + oy] += 20;
                    }
                }
            }
        } else {
            /* Direct 1-bit modulation, doubled so 0 -> 00 and 1 -> 11 */
            for (int y = 0; y < 4; y++) {
                for (int x = 0; x < 8; x++) {
                    modes[x + ox][y + oy] = mode;
                    values[x + ox][y + oy] = (bits & 1) ? 0x3 : 0x0;
                    if (hard && pvr_hard_centre(x + ox, y + oy, bpp)) {
                        modes[x + ox][y + oy] += 20;
                    }
                    bits >>= 1;
                }
            }
        }
    } else if (mode) {
        /* 4bpp punch-through mode: n/8 values set directly */
        for (int y = 0; y < 4; y++) {
            for (int x = 0; x < 4; x++) {
                int32_t *v = &values[y + oy][x + ox];

                *v = bits & 3;
                if (hard && pvr_hard_centre(x + ox, y + oy, bpp)) {
                    /* Use the palette built up from the four words */
                    *v += 30;
                } else if (*v == 1) {
                    *v = 4;
                } else if (*v == 2) {
                    *v = 14;    /* +10: punch-through alpha */
                } else if (*v == 3) {
                    *v = 8;
                }
                bits >>= 2;
            }
        }
    } else {
        for (int y = 0; y < 4; y++) {
            for (int x = 0; x < 4; x++) {
                int32_t *v = &values[y + oy][x + ox];

                *v = (bits & 3) * 3;
                if (*v > 3) {
                    *v -= 1;
                }
                if (hard && pvr_hard_centre(x + ox, y + oy, bpp)) {
                    /* Use the north-west word's base colours */
                    *v += 20;
                }
                bits >>= 2;
            }
        }
    }
}

static int32_t pvr_modulation(int32_t values[16][8], int32_t modes[16][8],
                              unsigned x, unsigned y, unsigned bpp)
{
    static const int rep[4] = { 0, 3, 5, 8 };
    int real, flag;

    if (bpp == 4) {
        return values[x][y];
    }

    real = modes[x][y] % 10;
    flag = modes[x][y] - real;
    if (real == 0 || ((x ^ y) & 1) == 0) {
        return rep[values[x][y]] + flag;
    }
    if (real == 1) {
        /* H and V interpolation */
        return (rep[values[x][y - 1]] + rep[values[x][y + 1]] +
                rep[values[x - 1][y]] + rep[values[x + 1][y]] + 2) / 4 + flag;
    }
    if (real == 2) {
        /* H only */
        return (rep[values[x - 1][y]] + rep[values[x + 1][y]] + 1) / 2 + flag;
    }
    /* V only */
    return (rep[values[x][y - 1]] + rep[values[x][y + 1]] + 1) / 2 + flag;
}

/* (a * wa + b * wb) / 8 per channel, truncating like the SDK's operators. */
static PvrPixel128S pvr_mix(PvrPixel128S a, int32_t wa, PvrPixel128S b,
                            int32_t wb)
{
    return (PvrPixel128S) {
        (a.red * wa + b.red * wb) / 8,
        (a.green * wa + b.green * wb) / 8,
        (a.blue * wa + b.blue * wb) / 8,
        (a.alpha * wa + b.alpha * wb) / 8,
    };
}

static void pvr_build_palette(const PvrPixel128S *aP, const PvrPixel128S *bP,
                              const PvrPixel128S *aQ, const PvrPixel128S *bQ,
                              const PvrPixel128S *aR, const PvrPixel128S *bR,
                              const PvrPixel128S *aS, const PvrPixel128S *bS,
                              PvrPixel128S pal[4][16])
{
    /*
     * Per intrablock texel (row * 4 + column), the colours modulation values
     * 0..3 pick (GPU User's Guide, Figure 49). The DevKit reads every entry
     * this way.
     */
    const PvrPixel128S *const tab[16][4] = {
        { NULL, NULL, NULL, NULL },     /* texel 0: see below */
        { aP, bP, aQ, bQ },
        { aP, bP, aQ, bQ },
        { aP, bP, aQ, bQ },
        { aP, bP, aR, bR },
        { aP, bP, aQ, bR },
        { aP, bP, aQ, bQ },
        { aS, bP, aQ, bQ },
        { aP, bP, aR, bR },
        { aP, bP, aR, bR },
        { aP, bS, aR, bQ },
        { aS, bS, aQ, bQ },
        { aP, bP, aR, bR },
        { aP, bS, aR, bR },
        { aS, bS, aR, bR },
        { aS, bS, aR, bQ },
    };

    pal[0][0] = *aP;
    pal[1][0] = pvr_mix(*aP, 5, *bP, 3);
    pal[2][0] = pvr_mix(*aP, 3, *bP, 5);
    pal[3][0] = *bP;
    for (int t = 1; t < 16; t++) {
        for (int m = 0; m < 4; m++) {
            pal[m][t] = *tab[t][m];
        }
    }
}

static void pvr_decompress_word(PvrWord P, PvrWord Q, PvrWord R, PvrWord S,
                                PvrPixel32 *out, unsigned bpp, uint32_t ii)
{
    /* 4bpp needs 8x8 values, 2bpp 16x8; indexed [x][y] or [y][x] per mode. */
    int32_t values[16][8] = { { 0 } };
    int32_t modes[16][8] = { { 0 } };
    PvrPixel128S up_a[32], up_b[32];
    PvrPixel128S palette[4][16];
    PvrPixel128S pa = { 0 }, pb = { 0 }, qa = { 0 }, qb = { 0 };
    PvrPixel128S ra = { 0 }, rb = { 0 }, sa = { 0 }, sb = { 0 };
    bool palette_built = false;
    unsigned ww = bpp == 2 ? 8 : 4;
    unsigned wh = 4;

    if (ii) {
        pvr_color_ab_expanded(P.color, &pa, &pb, bpp);
        pvr_color_ab_expanded(Q.color, &qa, &qb, bpp);
        pvr_color_ab_expanded(R.color, &ra, &rb, bpp);
        pvr_color_ab_expanded(S.color, &sa, &sb, bpp);
    }

    pvr_unpack_modulations(P, P, 0, 0, values, modes, bpp, ii);
    pvr_unpack_modulations(Q, P, ww, 0, values, modes, bpp, ii);
    pvr_unpack_modulations(R, P, 0, wh, values, modes, bpp, ii);
    pvr_unpack_modulations(S, P, ww, wh, values, modes, bpp, ii);

    pvr_interpolate(pvr_color_a(P.color, ii), pvr_color_a(Q.color, ii),
                    pvr_color_a(R.color, ii), pvr_color_a(S.color, ii),
                    up_a, bpp);
    pvr_interpolate(pvr_color_b(P.color, ii), pvr_color_b(Q.color, ii),
                    pvr_color_b(R.color, ii), pvr_color_b(S.color, ii),
                    up_b, bpp);

    for (unsigned y = 0; y < wh; y++) {
        for (unsigned x = 0; x < ww; x++) {
            int32_t mod = pvr_modulation(values, modes, x + ww / 2,
                                         y + wh / 2, bpp);
            bool punch = false, use_palette = false;
            PvrPixel128S ca = up_a[y * ww + x];
            PvrPixel128S cb = up_b[y * ww + x];
            PvrPixel128S r;
            PvrPixel32 *px;

            if (mod >= 30) {
                use_palette = true;
                mod -= 30;
            } else if (mod >= 20) {
                /*
                 * Each quarter takes the base colours of the word it lies
                 * in, not interpolated, and not the NW word's as the GUG
                 * has it (DevKit). 4bpp walks
                 * rows in x, 2bpp columns.
                 */
                bool top = (bpp == 2 ? y : x) < wh / 2;
                bool left = (bpp == 2 ? x : y) < ww / 2;

                ca = top ? (left ? pa : qa) : (left ? ra : sa);
                cb = top ? (left ? pb : qb) : (left ? rb : sb);
                mod -= 20;
            } else if (mod > 10) {
                punch = true;
                mod -= 10;
            }

            if (use_palette) {
                if (!palette_built) {
                    pvr_build_palette(&pa, &pb, &qa, &qb, &ra, &rb, &sa, &sb,
                                      palette);
                    palette_built = true;
                }
                /* Only 4bpp has palettes; x is the row. */
                r = palette[mod][x * 4 + y];
            } else {
                r = pvr_mix(ca, 8 - mod, cb, mod);
                if (punch && ii) {
                    /* PVRTC-II punch-through is transparent black. */
                    r = (PvrPixel128S) { 0 };
                } else if (punch) {
                    r.alpha = 0;
                }
            }

            px = bpp == 2 ? &out[y * ww + x] : &out[y + x * wh];
            px->red = r.red;
            px->green = r.green;
            px->blue = r.blue;
            px->alpha = r.alpha;
        }
    }
}

static uint32_t pvr_wrap(uint32_t n, int word)
{
    return (word + n) % n;
}

/* Morton index of word (x, y) in an xs * ys grid of power-of-two sides. */
static uint32_t pvr_twiddle(uint32_t xs, uint32_t ys, uint32_t x, uint32_t y)
{
    uint32_t min_dim = xs;
    uint32_t max_val = y;
    uint32_t tw = 0;
    uint32_t src = 1, dst = 1;
    int shift = 0;

    assert(x < xs && y < ys);
    assert(is_power_of_2(xs) && is_power_of_2(ys));

    if (ys < xs) {
        min_dim = ys;
        max_val = x;
    }
    while (src < min_dim) {
        if (y & src) {
            tw |= dst;
        }
        if (x & src) {
            tw |= dst << 1;
        }
        src <<= 1;
        dst <<= 2;
        shift++;
    }
    max_val >>= shift;
    return tw | (max_val << (2 * shift));
}

static void pvr_map(PvrPixel32 *out, unsigned width, const PvrPixel32 *w,
                    const PvrWordIndices *ix, unsigned bpp)
{
    unsigned ww = bpp == 2 ? 8 : 4;
    unsigned wh = 4;

    for (unsigned y = 0; y < wh / 2; y++) {
        for (unsigned x = 0; x < ww / 2; x++) {
            out[(ix->P[1] * wh + y + wh / 2) * width + ix->P[0] * ww + x +
                ww / 2] = w[y * ww + x];
            out[(ix->Q[1] * wh + y + wh / 2) * width + ix->Q[0] * ww + x] =
                w[y * ww + x + ww / 2];
            out[(ix->R[1] * wh + y) * width + ix->R[0] * ww + x + ww / 2] =
                w[(y + wh / 2) * ww + x];
            out[(ix->S[1] * wh + y) * width + ix->S[0] * ww + x] =
                w[(y + wh / 2) * ww + x + ww / 2];
        }
    }
}

static PvrWord pvr_load(const uint8_t *data, uint32_t index)
{
    return (PvrWord) {
        .mod = ldl_le_p(data + index * 8),
        .color = ldl_le_p(data + index * 8 + 4),
    };
}

static void pvr_decompress(const uint8_t *data, PvrPixel32 *out,
                           unsigned width, unsigned height, unsigned bpp,
                           uint32_t ii)
{
    unsigned ww = bpp == 2 ? 8 : 4;
    unsigned wh = 4;
    int nx = width / ww;
    int ny = height / wh;
    PvrPixel32 pixels[32];

    for (int wy = -1; wy < ny - 1; wy++) {
        for (int wx = -1; wx < nx - 1; wx++) {
            PvrWordIndices ix;
            PvrWord P, Q, R, S;

            ix.P[0] = pvr_wrap(nx, wx);
            ix.P[1] = pvr_wrap(ny, wy);
            ix.Q[0] = pvr_wrap(nx, wx + 1);
            ix.Q[1] = pvr_wrap(ny, wy);
            ix.R[0] = pvr_wrap(nx, wx);
            ix.R[1] = pvr_wrap(ny, wy + 1);
            ix.S[0] = pvr_wrap(nx, wx + 1);
            ix.S[1] = pvr_wrap(ny, wy + 1);

            P = pvr_load(data, pvr_twiddle(nx, ny, ix.P[0], ix.P[1]));
            Q = pvr_load(data, pvr_twiddle(nx, ny, ix.Q[0], ix.Q[1]));
            R = pvr_load(data, pvr_twiddle(nx, ny, ix.R[0], ix.R[1]));
            S = pvr_load(data, pvr_twiddle(nx, ny, ix.S[0], ix.S[1]));

            pvr_decompress_word(P, Q, R, S, pixels, bpp, ii);
            pvr_map(out, width, pixels, &ix, bpp);
        }
    }
}

void sgx_pvrtc_decode(const uint8_t *data, unsigned width, unsigned height,
                      bool two_bpp, bool pvrtc2, uint8_t *rgba)
{
    /*
     * The words wrap at the texture's own size: an 8x8 2bpp texture is one
     * word wide, not padded to the SDK's 2x2 words.
     */
    unsigned tw = MAX(width, two_bpp ? 8u : 4u);
    unsigned th = MAX(height, 4u);
    PvrPixel32 *tmp;

    QEMU_BUILD_BUG_ON(sizeof(PvrPixel32) != 4);
    if (tw == width && th == height) {
        pvr_decompress(data, (PvrPixel32 *)rgba, width, height,
                       two_bpp ? 2 : 4, pvrtc2);
        return;
    }

    /* Below one word: decode the word and crop. */
    tmp = g_new(PvrPixel32, tw * th);
    pvr_decompress(data, tmp, tw, th, two_bpp ? 2 : 4, pvrtc2);
    for (unsigned y = 0; y < height; y++) {
        memcpy(rgba + y * width * 4, &tmp[y * tw], width * 4);
    }
    g_free(tmp);
}

/*
 * LINEAR PVRTC decodes every texel as if it were a block (DevKit): texel (x, y)'s cell is
 * the words at (x, y), (x + 1, y), (x, y + 1) and (x + 1, y + 1) in rows of
 * width, each coordinate clamped to the texture, and its position in the cell
 * is its position in a twiddled texture's block. So its modulation comes from
 * word x + 1 in the first half of a block's width and from word x in the
 * second, and the colours interpolate over the four words.
 */
void sgx_pvrtc_decode_linear(const uint8_t *data, unsigned width,
                             unsigned height, bool two_bpp, bool pvrtc2,
                             uint8_t *rgba)
{
    const unsigned bpp = two_bpp ? 2 : 4;
    const unsigned ww = two_bpp ? 8 : 4, wh = 4;
    PvrPixel32 pixels[32];

    for (unsigned y = 0; y < height; y++) {
        const unsigned y1 = MIN(y + 1, height - 1);
        const unsigned cy = (y % wh + wh / 2) % wh;

        for (unsigned x = 0; x < width; x++) {
            const unsigned x1 = MIN(x + 1, width - 1);
            const unsigned cx = (x % ww + ww / 2) % ww;

            pvr_decompress_word(pvr_load(data, y * width + x),
                                pvr_load(data, y * width + x1),
                                pvr_load(data, y1 * width + x),
                                pvr_load(data, y1 * width + x1),
                                pixels, bpp, pvrtc2);
            memcpy(rgba + ((size_t)y * width + x) * 4, &pixels[cy * ww + cx], 4);
        }
    }
}
