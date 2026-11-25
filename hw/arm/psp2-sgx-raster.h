/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
#ifndef HW_ARM_PSP2_SGX_RASTER_H
#define HW_ARM_PSP2_SGX_RASTER_H

#include <math.h>

static inline unsigned sgx_raster_cull(const float *positions, const float viewport[6],
                                     uint32_t *index, unsigned indices, unsigned mode)
{
    unsigned kept = 0;

    for (unsigned triangle = 0; triangle < indices; triangle += 3) {
        double screen_x[3], screen_y[3], area = 0;

        for (unsigned vertex = 0; vertex < 3; vertex++) {
            const float *position = positions + index[triangle + vertex] * 4;

            screen_x[vertex] = viewport[0] + viewport[1] * ((double)position[0] / position[3]);
            screen_y[vertex] = viewport[2] + viewport[3] * ((double)position[1] / position[3]);
        }
        for (unsigned vertex = 0; vertex < 3; vertex++) {
            const unsigned next = (vertex + 1) % 3;

            area += screen_x[vertex] * screen_y[next] - screen_x[next] * screen_y[vertex];
        }
        if ((mode == 1 && area > 0) || (mode == 2 && area < 0)) {
            continue;
        }
        memmove(index + kept, index + triangle, 3 * sizeof(*index));
        kept += 3;
    }
    return kept;
}

static inline void sgx_raster_viewport(const float guest[6], const uint32_t scissor[4],
                                     bool beyond, float *positions, unsigned vertices,
                                     float host[4])
{
    double origin_x = (double)guest[0] - guest[1];
    double origin_y = (double)guest[2] - guest[3];
    double width = (double)guest[1] * 2;
    double height = (double)guest[3] * 2;

    if (beyond && scissor[2] && scissor[3]) {
        origin_x = scissor[0];
        width = scissor[2];
        origin_y = guest[3] > 0 ? scissor[1] : (double)scissor[1] + scissor[3];
        height = guest[3] > 0 ? (double)scissor[3] : -(double)scissor[3];
        for (unsigned vertex = 0; vertex < vertices; vertex++) {
            float *position = positions + vertex * 4;
            const double clip_w = position[3];

            position[0] = (2 * ((double)guest[0] - origin_x) / width - 1) * clip_w +
                          2 * (double)guest[1] / width * position[0];
            position[1] = (2 * ((double)guest[2] - origin_y) / height - 1) * clip_w +
                          2 * (double)guest[3] / height * position[1];
        }
    }
    host[0] = origin_x;
    host[1] = origin_y;
    host[2] = width;
    host[3] = height;
}

/*
 * The ISP's mask over a render's pixels (docs/sgx/isp.md, The mask): a pixel whose mask is 0
 * rejects every later object but the background, before its depth and stencil tests. bits is
 * NULL while every pixel's mask is set; box is x0, y0, x1, y1 around the cleared pixels, empty
 * when x0 >= x1.
 */
typedef struct SgxIspMask {
    unsigned width, height, samples;
    uint8_t *bits;
    unsigned box[4];
} SgxIspMask;

/* A render's mask as ISP_BGOBJ's MASK starts it: set, or clear everywhere. */
static inline void sgx_isp_mask_init(SgxIspMask *mask, unsigned width, unsigned height,
                                     unsigned samples, bool set)
{
    *mask = (SgxIspMask){ .width = width, .height = height, .samples = samples };
    if (!set) {
        mask->bits = g_malloc0((size_t)width * height);
        mask->box[2] = width;
        mask->box[3] = height;
    }
}

static inline void sgx_isp_mask_clear(SgxIspMask *mask)
{
    g_clear_pointer(&mask->bits, g_free);
}

G_DEFINE_AUTO_CLEANUP_CLEAR_FUNC(SgxIspMask, sgx_isp_mask_clear)

/* An edge from a to b covers a centre on it when it is a top or a left edge (y down). */
static inline bool sgx_isp_mask_top_left(double ax, double ay, double bx, double by)
{
    return (ay == by && bx > ax) || by < ay;
}

/*
 * Sets the mask of the pixels whose centres a screen-space triangle covers, within clip (x0,
 * y0, x1, y1), to value.
 */
static inline void sgx_isp_mask_triangle(SgxIspMask *mask, const double tx[3],
                                         const double ty[3], const unsigned clip[4],
                                         bool value)
{
    double x[3] = { tx[0], tx[1], tx[2] }, y[3] = { ty[0], ty[1], ty[2] };
    const double area = (x[1] - x[0]) * (y[2] - y[0]) - (x[2] - x[0]) * (y[1] - y[0]);
    bool top_left[3];
    int64_t x0, y0, x1, y1;

    if (!(area != 0)) {
        return;
    }
    if (area < 0) {
        double t = x[1];

        x[1] = x[2];
        x[2] = t;
        t = y[1];
        y[1] = y[2];
        y[2] = t;
    }
    for (unsigned e = 0; e < 3; e++) {
        top_left[e] = sgx_isp_mask_top_left(x[e], y[e], x[(e + 1) % 3], y[(e + 1) % 3]);
    }
    x0 = MAX((int64_t)clip[0], (int64_t)floor(MIN(MIN(x[0], x[1]), x[2])));
    y0 = MAX((int64_t)clip[1], (int64_t)floor(MIN(MIN(y[0], y[1]), y[2])));
    x1 = MIN((int64_t)clip[2], (int64_t)ceil(MAX(MAX(x[0], x[1]), x[2])));
    y1 = MIN((int64_t)clip[3], (int64_t)ceil(MAX(MAX(y[0], y[1]), y[2])));
    for (int64_t py = y0; py < y1; py++) {
        for (int64_t px = x0; px < x1; px++) {
            const double cx = px + 0.5, cy = py + 0.5;
            bool in = true;

            for (unsigned e = 0; e < 3 && in; e++) {
                const unsigned f = (e + 1) % 3;
                const double edge = (x[f] - x[e]) * (cy - y[e]) - (y[f] - y[e]) * (cx - x[e]);

                in = edge > 0 || (edge == 0 && top_left[e]);
            }
            if (!in) {
                continue;
            }
            if (!mask->bits) {
                if (value) {
                    continue;
                }
                mask->bits = g_malloc((size_t)mask->width * mask->height);
                memset(mask->bits, 1, (size_t)mask->width * mask->height);
            }
            mask->bits[py * mask->width + px] = value;
            if (!value) {
                if (mask->box[0] >= mask->box[2]) {
                    mask->box[0] = px;
                    mask->box[1] = py;
                    mask->box[2] = px + 1;
                    mask->box[3] = py + 1;
                } else {
                    mask->box[0] = MIN(mask->box[0], px);
                    mask->box[1] = MIN(mask->box[1], py);
                    mask->box[2] = MAX(mask->box[2], px + 1);
                    mask->box[3] = MAX(mask->box[3], py + 1);
                }
            }
        }
    }
}

/* Shrinks the box to the cleared pixels left, back to no bits when none are. */
static inline void sgx_isp_mask_shrink(SgxIspMask *mask)
{
    unsigned box[4] = { mask->box[2], mask->box[3], mask->box[0], mask->box[1] };

    for (unsigned y = mask->box[1]; y < mask->box[3]; y++) {
        for (unsigned x = mask->box[0]; x < mask->box[2]; x++) {
            if (!mask->bits[y * mask->width + x]) {
                box[0] = MIN(box[0], x);
                box[1] = MIN(box[1], y);
                box[2] = MAX(box[2], x + 1);
                box[3] = MAX(box[3], y + 1);
            }
        }
    }
    if (box[0] >= box[2]) {
        sgx_isp_mask_clear(mask);
        memset(mask->box, 0, sizeof(mask->box));
    } else {
        memcpy(mask->box, box, sizeof(box));
    }
}

/*
 * The rectangles (x, y, width, height) covering the pixels of rect (x, y, width, height) whose
 * mask is set, appended to out (four words each): rows with the same runs make one rectangle.
 */
static inline void sgx_isp_mask_rectangles(const SgxIspMask *mask, const uint32_t rect[4],
                                           GArray *out)
{
    const unsigned x0 = rect[0], y0 = rect[1], x1 = x0 + rect[2], y1 = y0 + rect[3];
    const unsigned *box = mask->box;
    g_autofree unsigned *previous = NULL, *current = NULL;
    unsigned previous_runs = 0, open = y0;

    if (x0 >= x1 || y0 >= y1) {
        return;
    }
    if (!mask->bits || box[0] >= box[2] || x1 <= box[0] || x0 >= box[2] ||
        y1 <= box[1] || y0 >= box[3]) {
        g_array_append_vals(out, rect, 4);
        return;
    }
    previous = g_new(unsigned, x1 - x0 + 1);
    current = g_new(unsigned, x1 - x0 + 1);
    for (unsigned y = y0; y <= y1; y++) {
        unsigned runs = 0;

        if (y < y1 && (y < box[1] || y >= box[3])) {
            current[0] = x0;
            current[1] = x1;
            runs = 1;
        } else if (y < y1) {
            const uint8_t *row = mask->bits + (size_t)y * mask->width;

            for (unsigned x = x0; x < x1;) {
                unsigned end;

                while (x < x1 && !row[x]) {
                    x++;
                }
                for (end = x; end < x1 && row[end]; end++) {
                }
                if (end > x) {
                    current[runs * 2] = x;
                    current[runs * 2 + 1] = end;
                    runs++;
                }
                x = end;
            }
        }
        if (y > y0 && runs == previous_runs &&
            !memcmp(current, previous, runs * 2 * sizeof(*current))) {
            continue;
        }
        for (unsigned run = 0; run < previous_runs; run++) {
            const uint32_t found[4] = {
                previous[run * 2], open, previous[run * 2 + 1] - previous[run * 2], y - open,
            };

            g_array_append_vals(out, found, 4);
        }
        open = y;
        previous_runs = runs;
        memcpy(previous, current, runs * 2 * sizeof(*current));
    }
}

#endif
