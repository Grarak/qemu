/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * Vita SGX texture unit: texture state words resolved to decoded texels, and a
 * sample of them as the TAG and TF blocks take it.
 */
#ifndef HW_ARM_PSP2_SGX_TEX_H
#define HW_ARM_PSP2_SGX_TEX_H

#include "psp2-sgx-shader.h"

#define SGX_TEX_MAX_LEVELS 16

typedef struct SgxTexture {
    uint32_t words[4];
    SgxTextureLayout layout;
    uint8_t *texels;                        /* sgx_texture_decode()'s, owned */
    unsigned bpp;                           /* decoded bytes a texel: 4 or 8 */
    size_t level_offset[SGX_TEX_MAX_LEVELS];
    size_t face_bytes;                      /* decoded bytes of one face's chain */
    float bias;                             /* DOUTT0 DADJUST, in levels */
    /*
     * A raw byte format's lanes, fixed by its layout (sgx_tex_setup): what each reads and
     * from which bits, so a sample converts through tables (psp2-sgx-tex.c tex_raw_fast).
     */
    bool raw_fast;
    uint8_t raw_lane[4], raw_lo[4], raw_width[4];
    float raw_const[4];
} SgxTexture;

typedef struct Psp2Sgx Psp2Sgx;

/*
 * The texture a set of state words names, decoded once until sgx_tex_invalidate():
 * a render's pixel tasks and a TA's vertex tasks read the memory as it is when they
 * start. NULL, with errp set, for a texture the decoder does not know.
 */
SgxTexture *sgx_tex_get(Psp2Sgx *s, const uint32_t words[4], Error **errp);
void sgx_tex_invalidate(Psp2Sgx *s);

/* Fills a texture's bpp, level offsets, face size and bias from its words and layout. */
void sgx_tex_setup(SgxTexture *t);

/*
 * The level of detail at which a sample with these coordinate derivatives reads,
 * DADJUST included: coordinates are normalised, derivatives per pixel. For a cube
 * map they are the face coordinates' derivatives on the face the sample reads.
 */
float sgx_tex_lod(const SgxTexture *t, float dudx, float dvdx, float dudy, float dvdy);

/*
 * A filtered sample at normalised coordinates, or a cube map direction, at level of
 * detail lod, for result conversion fconv (sgx_tex_result): red, green, blue and alpha as
 * floats before the conversion. An SGX_TEXTURE_RAW texture converts its texels for the
 * query here, and for FCONV NONE returns its unconverted words as the floats' bits.
 */
void sgx_tex_sample(const SgxTexture *t, const float coord[3], float lod, unsigned fconv,
                    float rgba[4]);

/* A cube map direction's face (+X, -X, +Y, -Y, +Z, -Z) and its coordinates there. */
unsigned sgx_tex_cube_face(const float dir[3], float *s, float *t);

/*
 * A sample of texture t's result words as FCONV names them: 0 for the texel's own
 * format, 2 for F16, four half floats, or 3 for F32, four floats. Returns the words
 * written.
 */
unsigned sgx_tex_result(const SgxTexture *t, const float rgba[4], unsigned fconv,
                        uint32_t *words);

#endif
