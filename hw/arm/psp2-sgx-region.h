/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") machine: SGX region-header array layout.
 *
 * The TE and the ISP each program a count x count grid of macrotiles, and each
 * core keeps one 12-byte region header per tile. A tile is 32 samples on a
 * side, so it covers 16 pixels along an axis with two samples per pixel.
 */
#ifndef PSP2_SGX_REGION_H
#define PSP2_SGX_REGION_H

typedef struct SgxRegionLayout {
    unsigned count;                 /* macrotiles along each axis: 2 or 4 */
    unsigned width, height;         /* tiles per macrotile */
    unsigned xmax, ymax;            /* the last tile on screen */
    unsigned samples_x, samples_y;  /* samples per pixel along each axis: 1 or 2 */
} SgxRegionLayout;

/*
 * MTILE1/2 (x, y), the MTILE stride and the screen bounds count tiles of 32
 * pixels. gpu_es4's render target setup rounds a macrotile to a multiple of
 * four such tiles along an axis with one sample per pixel and of two along an
 * axis with two, then allocates each core's array, advances its last-region
 * table and bounds the screen in tiles scaled by the sample counts. A 4x4 grid
 * also programs its inner split points at two and three widths.
 */
static inline bool sgx_region_decode(uint32_t x, uint32_t y, uint32_t stride,
                                     unsigned samples_x, unsigned samples_y,
                                     unsigned xmax, unsigned ymax,
                                     SgxRegionLayout *layout)
{
    unsigned count = x >> 31 ? 4 : 2;
    unsigned mx = count == 4 ? (x >> 22) & 255 : (x >> 12) & 255;
    unsigned my = count == 4 ? (y >> 22) & 255 : (y >> 12) & 255;
    unsigned width = mx * samples_x, height = my * samples_y;

    if ((samples_x != 1 && samples_x != 2) || (samples_y != 1 && samples_y != 2) ||
        !width || !height || width % 4 || height % 4 ||
        width * height > 1024 || count * width > 64 || count * height > 64 ||
        (xmax + 1) * samples_x > count * width || (ymax + 1) * samples_y > count * height ||
        (count == 4 && (((x >> 12) & 255) != mx * 2 || (x & 255) != mx * 3 ||
                        ((y >> 12) & 255) != my * 2 || (y & 255) != my * 3)) ||
        (stride & 0x3ffff) != mx * my) {
        return false;
    }
    *layout = (SgxRegionLayout){
        count, width, height, (xmax + 1) * samples_x - 1, (ymax + 1) * samples_y - 1,
        samples_x, samples_y,
    };
    return true;
}

/*
 * A core's region-header index for tile (tx, ty): macrotiles in mx * count + my
 * order, then bands of four tile rows, blocks of four tiles across a band and
 * row-major tiles within a block. gpu_es4 computes its last-region table this
 * way, and the shell's captured table matches (tile 29,16 of 4x4 macrotiles of
 * 8x8 is 0x2acc / 12).
 */
static inline unsigned sgx_region_index(const SgxRegionLayout *l, unsigned tx, unsigned ty)
{
    unsigned lx = tx % l->width, ly = ty % l->height;
    unsigned macro = tx / l->width * l->count + ty / l->height;

    return (macro * l->height + (ly & ~3u)) * l->width + (lx & ~3u) * 4 + (ly & 3) * 4 +
           (lx & 3);
}

#endif
