/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") machine: Vulkan rasterization of decoded SGX draws.
 *
 * The SGX device decodes and validates guest work, then renders it here in the
 * QEMU process. Draws carry no guest pointers or SGX objects, and nothing here
 * writes guest memory or generates completions.
 */
#ifndef PSP2_SGX_VULKAN_H
#define PSP2_SGX_VULKAN_H

#include "psp2-sgx-shader.h"
#include "psp2-sgx-region.h"

typedef struct Psp2SgxVulkan Psp2SgxVulkan;

/*
 * Render target and texture pixels, red first: RGBA8 bytes, RGBA16F half-float words
 * or RG32F floats (a game's 768x384 F32F32 targets).
 */
typedef enum Psp2SgxTargetFormat {
    PSP2_SGX_TARGET_RGBA8,
    PSP2_SGX_TARGET_RGBA16F,
    PSP2_SGX_TARGET_RG32F,
    PSP2_SGX_TARGET_R32F,
    PSP2_SGX_TARGET_FORMATS,
} Psp2SgxTargetFormat;

#define PSP2_SGX_TEXTURE_LEVELS 13

typedef struct Psp2SgxTexture {
    unsigned width, height;         /* of the top mip level */
    unsigned levels;                /* level n is MAX(size >> n, 1) texels on a side */
    Psp2SgxTargetFormat format;
    bool mag_nearest, min_nearest;  /* point sampling instead of linear */
    uint8_t addr_u, addr_v;         /* SgxTextureAddr: repeat, mirror, clamp, mirror clamp */
    bool mip_linear;                /* blend the nearest two levels instead of taking one */
    uint8_t dadjust;                /* level of detail bias in eighths from -3.875, 0 at 31 */
    bool cube;                      /* six faces, +X to -Z, each with its levels */
    const uint8_t *texels;          /* each level's rows in turn, top level first;
                                     * NULL when psp2_sgx_vulkan_resident() */
    uint64_t hash;                  /* of the source; nonzero: taken instead of hashing texels */
} Psp2SgxTexture;

typedef struct Psp2SgxDraw {
    const uint32_t *fragment;       /* SPIR-V words, see sgx_fragment_compile() */
    size_t fragment_words;
    bool reads_dest;                /* the program reads the target (reads_dest) */
    SgxBlend blend;                 /* the fragment program's blend over the target */
    uint8_t depth_compare;          /* ISPA DCMPMODE: NEVER to ALWAYS, as VkCompareOp */
    bool depth_write;
    /*
     * ISPC: SCMP in bits 27..25 as VkCompareOp, SOP1 to SOP3 (stencil fail, depth
     * fail, pass) in bits 24..16 as VkStencilOp, SCMPMASK in 15..8, SWMASK in 7..0.
     * 0x0e000000 leaves the stencil alone. The reference is ISPA SREF.
     */
    uint32_t stencil;
    uint8_t stencil_ref;
    float viewport[6];              /* x, y, width, height, min and max depth */
    uint32_t scissor[4];            /* x, y, width, height */
    uint32_t secondary[128];        /* SA words of the fragment uniform block */
    unsigned vertices;
    const float *positions;         /* 4 clip-space lanes per vertex */
    /* Four lanes of each texture coordinate set per vertex, or NULL. */
    const float *varyings;
    unsigned varying_sets;          /* 1 to SGX_VERTEX_SETS with varyings */
    unsigned indices;
    const uint32_t *index;          /* triangle list */
    unsigned textures;              /* bound at set 0, bindings 0 to textures - 1 */
    Psp2SgxTexture texture[16];     /* SGX_FRAGMENT_TEXTURES */
} Psp2SgxDraw;

Psp2SgxVulkan *psp2_sgx_vulkan_new(void);
void psp2_sgx_vulkan_free(Psp2SgxVulkan *vk);

/*
 * A frame: begin with the current render target (top row first) and the depth
 * every pixel starts at, queue draws, then end to render them in order and read
 * the target back in the same format. Depth is not read back. Inputs are
 * copied. A frame abandoned after a failed draw is discarded by the next begin.
 * The Vulkan device is created by the first begin. With four samples, every
 * sample starts at its pixel's colour, draws are shaded once a pixel at the
 * standard sample positions, and each pixel reads back as its samples' average.
 */
/*
 * One draw's vertex stage: a program compiled by sgx_vertex_compile(), the
 * SGX_USSE_REGISTERS PA words of each of its vertices in turn, the SA bank, and
 * the program's decoded texels in first-read order, each read at its top level
 * only. The outputs are what sgx_vertex_run() would have produced.
 */
typedef struct Psp2SgxVertexJob {
    const uint32_t *spirv;
    size_t words;
    SgxVertexParameters parameters;
    const uint32_t *primary, *secondary;
    /*
     * primary holds words [primary_first, primary_first + primary_words) of each
     * vertex's SGX_USSE_REGISTERS, one vertex after another: the span the program
     * reads. The device buffer keeps the full stride; the words outside it are
     * never read.
     */
    unsigned primary_first, primary_words;
    const SgxVertexTexture *textures;   /* SGX_VERTEX_TEXTURES of them */
    unsigned count;
    SgxVertexOutput *out;
} Psp2SgxVertexJob;

/*
 * Run a scene's vertex jobs together: one command buffer of dispatches, one
 * queue submission and one wait, however many draws it holds. Each job keeps its
 * own program, uniforms and textures, so they need not share a pipeline. The
 * device is created on the first call, as a frame's first begin creates it.
 */
bool psp2_sgx_vulkan_vertex_batch(Psp2SgxVulkan *vk, const Psp2SgxVertexJob *jobs,
                                  unsigned count, Error **errp);
/*
 * The same in two halves: submit returns once the batch is queued, and finish
 * waits for it and writes each job's out. One batch is in flight at a time; the
 * jobs' out arrays must live until the finish.
 */
bool psp2_sgx_vulkan_vertex_submit(Psp2SgxVulkan *vk, const Psp2SgxVertexJob *jobs,
                                   unsigned count, Error **errp);
bool psp2_sgx_vulkan_vertex_finish(Psp2SgxVulkan *vk, Error **errp);
/* Whether a finish would return without waiting. */
bool psp2_sgx_vulkan_vertex_ready(Psp2SgxVulkan *vk);

bool psp2_sgx_vulkan_begin(Psp2SgxVulkan *vk, const uint8_t *pixels, unsigned width,
                           unsigned height, Psp2SgxTargetFormat format, float depth,
                           unsigned samples, const SgxRegionMask *mask, Error **errp);
bool psp2_sgx_vulkan_draw(Psp2SgxVulkan *vk, const Psp2SgxDraw *draw, Error **errp);
/*
 * Whether an image of the texture's hash and shape is resident, so a draw of the
 * open frame may pass it with no texels. Images are evicted only by a later
 * frame's begin.
 */
bool psp2_sgx_vulkan_resident(Psp2SgxVulkan *vk, const Psp2SgxTexture *texture);
/*
 * Ask the open frame's end to also store its depth and stencil, as I24ZI8S
 * words of the frame's size (a single-sampled frame only; a multisampled one
 * leaves zs untouched).
 */
void psp2_sgx_vulkan_depth_readback(Psp2SgxVulkan *vk, uint32_t *zs);
/*
 * Start the open frame's depth and stencil from I24ZI8S words of its size
 * instead of the clear values (single-sampled only). zs must stay valid until
 * the frame ends.
 */
void psp2_sgx_vulkan_depth_load(Psp2SgxVulkan *vk, const uint32_t *zs);
bool psp2_sgx_vulkan_end(Psp2SgxVulkan *vk, uint8_t *pixels, Error **errp);

#endif
