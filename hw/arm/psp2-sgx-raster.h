/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
#ifndef HW_ARM_PSP2_SGX_RASTER_H
#define HW_ARM_PSP2_SGX_RASTER_H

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

#endif
