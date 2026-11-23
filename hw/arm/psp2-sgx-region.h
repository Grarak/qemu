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

#define SGX_REGION_INVALID 0x200
#define SGX_REGION_EMPTY   0x400
#define SGX_REGION_CORES   4

typedef struct SgxRegionMask {
    unsigned width, height, tile;
    const uint8_t *active;
} SgxRegionMask;

static inline unsigned sgx_region_reserve_start(const SgxRegionMask *mask,
                                                unsigned reserve)
{
    unsigned index = mask->width * mask->height;

    while (index && reserve) {
        index--;
        reserve -= mask->active[index] != 0;
    }
    return index;
}

static inline unsigned sgx_region_next_active(const SgxRegionMask *mask,
                                               unsigned index)
{
    unsigned total = mask->width * mask->height;

    while (index < total && !mask->active[index]) {
        index++;
    }
    return index;
}

static inline unsigned sgx_region_stream_core(const uint32_t headers[SGX_REGION_CORES],
                                               unsigned owner)
{
    if (!(headers[owner] & (SGX_REGION_INVALID | SGX_REGION_EMPTY))) {
        return owner;
    }
    for (unsigned core = 0; core < SGX_REGION_CORES; core++) {
        if (!(headers[core] & (SGX_REGION_INVALID | SGX_REGION_EMPTY))) {
            return core;
        }
    }
    return SGX_REGION_CORES;
}

static inline bool sgx_region_clip(const SgxRegionMask *mask, unsigned index,
                                   const uint32_t scissor[4], uint32_t clipped[4])
{
    unsigned xpos = index % mask->width * mask->tile;
    unsigned ypos = index / mask->width * mask->tile;
    unsigned left = MAX(xpos, scissor[0]);
    unsigned top = MAX(ypos, scissor[1]);
    unsigned right = MIN(xpos + mask->tile, scissor[0] + scissor[2]);
    unsigned bottom = MIN(ypos + mask->tile, scissor[1] + scissor[3]);

    if (!mask->active[index] || right <= left || bottom <= top) {
        return false;
    }
    clipped[0] = left;
    clipped[1] = top;
    clipped[2] = right - left;
    clipped[3] = bottom - top;
    return true;
}

static inline bool sgx_region_next_span(const SgxRegionMask *mask,
                                       unsigned *index,
                                       const uint32_t scissor[4],
                                       uint32_t clipped[4])
{
    const unsigned total = mask->width * mask->height;

    while (*index < total) {
        const unsigned first = (*index)++;
        const unsigned row_end = (first / mask->width + 1) * mask->width;

        if (!sgx_region_clip(mask, first, scissor, clipped)) {
            continue;
        }
        while (*index < row_end) {
            uint32_t next[4];

            if (!sgx_region_clip(mask, *index, scissor, next) ||
                next[0] != clipped[0] + clipped[2] || next[1] != clipped[1] ||
                next[3] != clipped[3]) {
                break;
            }
            clipped[2] += next[2];
            (*index)++;
        }
        return true;
    }
    return false;
}

static inline bool sgx_region_rectangle(const SgxRegionMask *mask,
                                        uint32_t rectangle[4])
{
    unsigned left = mask->width, top = mask->height;
    unsigned right = 0, bottom = 0, active = 0;

    for (unsigned row = 0; row < mask->height; row++) {
        for (unsigned column = 0; column < mask->width; column++) {
            if (mask->active[row * mask->width + column]) {
                left = MIN(left, column);
                top = MIN(top, row);
                right = MAX(right, column + 1);
                bottom = MAX(bottom, row + 1);
                active++;
            }
        }
    }
    if (!active || active != (right - left) * (bottom - top)) {
        return false;
    }
    rectangle[0] = left * mask->tile;
    rectangle[1] = top * mask->tile;
    rectangle[2] = (right - left) * mask->tile;
    rectangle[3] = (bottom - top) * mask->tile;
    return true;
}

static inline bool sgx_region_clip_rectangle(const uint32_t rectangle[4],
                                             const uint32_t scissor[4],
                                             uint32_t clipped[4])
{
    const unsigned left = MAX(rectangle[0], scissor[0]);
    const unsigned top = MAX(rectangle[1], scissor[1]);
    const unsigned right = MIN(rectangle[0] + rectangle[2],
                               scissor[0] + scissor[2]);
    const unsigned bottom = MIN(rectangle[1] + rectangle[3],
                                scissor[1] + scissor[3]);

    if (right <= left || bottom <= top) {
        return false;
    }
    clipped[0] = left;
    clipped[1] = top;
    clipped[2] = right - left;
    clipped[3] = bottom - top;
    return true;
}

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
