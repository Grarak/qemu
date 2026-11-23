/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita SGX region-header array layout.
 *
 * The 8x8 last-region table was captured from the shell. The multisampled
 * layouts decode the TE registers a live shell render target programmed.
 */
#include "qemu/osdep.h"
#include "hw/arm/psp2-sgx-region.h"

/*
 * gpu_es4's last-region table: for each macrotile in mx * count + my order,
 * the byte offset of its last tile clamped to the screen, with bit 0 set when
 * the macrotile starts on screen.
 */
static void last_regions(const SgxRegionLayout *l, uint32_t *table)
{
    for (unsigned mx = 0; mx < l->count; mx++) {
        for (unsigned my = 0; my < l->count; my++) {
            unsigned x = MIN((mx + 1) * l->width - 1, l->xmax);
            unsigned y = MIN((my + 1) * l->height - 1, l->ymax);
            unsigned rx = x % l->width, ry = y % l->height;
            unsigned macro = x / l->width * l->count + y / l->height;

            table[mx * l->count + my] =
                ((l->width * (l->height * macro + (ry & ~3u)) + (rx & 3) + (rx & ~3u) * 4 +
                  (ry & 3) * 4) * 12) |
                (mx * l->width <= l->xmax && my * l->height <= l->ymax);
        }
    }
}

/* Every tile has its own header inside its macrotile's stride. */
static void assert_layout(const SgxRegionLayout *l)
{
    const unsigned stride = l->width * l->height;
    const unsigned entries = l->count * l->count * stride;
    g_autofree bool *seen = g_new0(bool, entries);

    for (unsigned tx = 0; tx < l->count * l->width; tx++) {
        for (unsigned ty = 0; ty < l->count * l->height; ty++) {
            unsigned index = sgx_region_index(l, tx, ty);

            g_assert_cmpuint(index, <, entries);
            g_assert_cmpuint(index / stride, ==,
                             tx / l->width * l->count + ty / l->height);
            g_assert_false(seen[index]);
            seen[index] = true;
        }
    }
}

static void test_region_captured(void)
{
    /* HWRTData's table for the shell's 30x17-tile target. */
    static const uint32_t captured[16] = {
        0x000002f5, 0x000005f5, 0x000006e5, 0x000006e4,
        0x00000ef5, 0x000011f5, 0x000012e5, 0x000012e4,
        0x00001af5, 0x00001df5, 0x00001ee5, 0x00001ee4,
        0x000026dd, 0x000029dd, 0x00002acd, 0x00002acc,
    };
    uint32_t table[16];
    SgxRegionLayout l;

    g_assert_true(sgx_region_decode(0x82010018, 0x02010018, 64, 1, 1, 29, 16, &l));
    g_assert_cmpuint(l.count, ==, 4);
    g_assert_cmpuint(l.width, ==, 8);
    g_assert_cmpuint(l.height, ==, 8);
    g_assert_cmpuint(l.xmax, ==, 29);
    g_assert_cmpuint(l.ymax, ==, 16);
    assert_layout(&l);
    last_regions(&l, table);
    for (unsigned n = 0; n < 16; n++) {
        unsigned x = MIN((n / 4 + 1) * 8 - 1, 29), y = MIN((n % 4 + 1) * 8 - 1, 16);

        g_assert_cmphex(table[n], ==, captured[n]);
        g_assert_cmphex(sgx_region_index(&l, x, y) * 12, ==, captured[n] & ~1u);
    }

    /* A 2x2 grid programs every split point with the macrotile size. */
    g_assert_true(sgx_region_decode(0x01004004, 0x01004004, 16, 1, 1, 7, 7, &l));
    g_assert_cmpuint(l.count, ==, 2);
    g_assert_cmpuint(l.width, ==, 4);
    assert_layout(&l);
    g_assert_cmpuint(sgx_region_index(&l, 7, 7), ==, 63);
    g_assert_cmpuint(sgx_region_index(&l, 5, 2), ==, 16 * 2 + 9);
}

static void test_region_multisampled(void)
{
    /* Macrotiles of 8x6 tiles of 32 pixels, 30x17 of them on screen. */
    const uint32_t x = 0x82010018, y = 0x0180c012, stride = 0x30;
    uint32_t table[16];
    SgxRegionLayout l;

    /* Six rows of tiles only make blocks of four at two samples in Y. */
    g_assert_false(sgx_region_decode(x, y, stride, 1, 1, 29, 16, &l));
    g_assert_false(sgx_region_decode(x, y, stride, 2, 1, 29, 16, &l));

    /* 2x: tiles of 32 samples are 16 pixels tall. */
    g_assert_true(sgx_region_decode(x, y, stride, 1, 2, 29, 16, &l));
    g_assert_cmpuint(l.width, ==, 8);
    g_assert_cmpuint(l.height, ==, 12);
    g_assert_cmpuint(l.xmax, ==, 29);
    g_assert_cmpuint(l.ymax, ==, 33);
    g_assert_cmpuint(l.samples_x, ==, 1);
    g_assert_cmpuint(l.samples_y, ==, 2);
    assert_layout(&l);
    last_regions(&l, table);
    g_assert_cmphex(table[0], ==, 95 * 12 | 1);
    g_assert_cmphex(table[2], ==, 279 * 12 | 1);
    g_assert_cmphex(table[14], ==, 1429 * 12 | 1);
    g_assert_cmphex(table[15], ==, 1429 * 12);
    for (unsigned n = 0; n < 16; n++) {
        unsigned tx = MIN((n / 4 + 1) * 8 - 1, 29), ty = MIN((n % 4 + 1) * 12 - 1, 33);

        g_assert_cmphex(sgx_region_index(&l, tx, ty) * 12, ==, table[n] & ~1u);
    }

    /* 4x: 16x16-pixel tiles. */
    g_assert_true(sgx_region_decode(x, y, stride, 2, 2, 29, 16, &l));
    g_assert_cmpuint(l.width, ==, 16);
    g_assert_cmpuint(l.height, ==, 12);
    g_assert_cmpuint(l.xmax, ==, 59);
    g_assert_cmpuint(l.ymax, ==, 33);
    assert_layout(&l);
    last_regions(&l, table);
    g_assert_cmphex(table[14], ==, 2855 * 12 | 1);
    g_assert_cmphex(sgx_region_index(&l, 59, 33) * 12, ==, table[14] & ~1u);
}

static void test_region_rejects(void)
{
    const uint32_t x = 0x82010018, y = 0x0180c012;
    SgxRegionLayout l;

    /* The stride counts tiles of 32 pixels, not samples. */
    g_assert_false(sgx_region_decode(x, y, 96, 1, 2, 29, 16, &l));
    g_assert_false(sgx_region_decode(x, y, 0x31, 1, 2, 29, 16, &l));
    /* Split points, sample counts and screens beyond the grid. */
    g_assert_false(sgx_region_decode(0x82010019, y, 0x30, 1, 2, 29, 16, &l));
    g_assert_false(sgx_region_decode(x, 0x0180c013, 0x30, 1, 2, 29, 16, &l));
    g_assert_false(sgx_region_decode(x, y, 0x30, 1, 3, 29, 16, &l));
    g_assert_false(sgx_region_decode(x, y, 0x30, 0, 2, 29, 16, &l));
    g_assert_false(sgx_region_decode(x, y, 0x30, 1, 2, 32, 16, &l));
    g_assert_false(sgx_region_decode(x, y, 0x30, 1, 2, 29, 24, &l));
    g_assert_true(sgx_region_decode(x, y, 0x30, 1, 2, 31, 23, &l));
}

static void test_region_stream_core(void)
{
    uint32_t headers[SGX_REGION_CORES] = { 0x400, 0x400, 0x400, 0x400 };

    for (unsigned owner = 0; owner < SGX_REGION_CORES; owner++) {
        g_assert_cmpuint(sgx_region_stream_core(headers, owner), ==, SGX_REGION_CORES);
    }
    headers[2] = 0x04000000;
    for (unsigned owner = 0; owner < SGX_REGION_CORES; owner++) {
        g_assert_cmpuint(sgx_region_stream_core(headers, owner), ==, 2);
    }
    headers[1] = 0;
    g_assert_cmpuint(sgx_region_stream_core(headers, 2), ==, 2);
    g_assert_cmpuint(sgx_region_stream_core(headers, 0), ==, 1);
    headers[1] = SGX_REGION_INVALID;
    g_assert_cmpuint(sgx_region_stream_core(headers, 1), ==, 2);
    headers[2] = SGX_REGION_INVALID;
    g_assert_cmpuint(sgx_region_stream_core(headers, 2), ==, SGX_REGION_CORES);
}

static void test_region_clip(void)
{
    uint8_t active[4] = { 1, 0, 0, 1 };
    const SgxRegionMask mask = { 2, 2, 32, active };
    const uint32_t scissor[4] = { 16, 8, 40, 48 };
    uint32_t clipped[4];

    g_assert_true(sgx_region_clip(&mask, 0, scissor, clipped));
    g_assert_cmpmem(clipped, sizeof(clipped), ((uint32_t[]){ 16, 8, 16, 24 }), sizeof(clipped));
    g_assert_false(sgx_region_clip(&mask, 1, scissor, clipped));
    g_assert_false(sgx_region_clip(&mask, 2, scissor, clipped));
    g_assert_true(sgx_region_clip(&mask, 3, scissor, clipped));
    g_assert_cmpmem(clipped, sizeof(clipped), ((uint32_t[]){ 32, 32, 24, 24 }), sizeof(clipped));
    g_assert_false(sgx_region_clip(&mask, 0, (uint32_t[]){ 32, 0, 32, 32 }, clipped));
    g_assert_false(sgx_region_clip(&mask, 0, (uint32_t[]){ 0, 32, 32, 32 }, clipped));
    active[0] = 0;
    active[3] = 0;
    g_assert_false(sgx_region_clip(&mask, 0, scissor, clipped));
    g_assert_false(sgx_region_clip(&mask, 3, scissor, clipped));
}

static void test_region_reserve_dense(void)
{
    uint8_t active[510];
    const SgxRegionMask mask = { 30, 17, 32, active };

    memset(active, 1, sizeof(active));
    g_assert_cmpuint(sgx_region_reserve_start(&mask, 0), ==, 510);
    g_assert_cmpuint(sgx_region_reserve_start(&mask, 1), ==, 509);
    g_assert_cmpuint(sgx_region_reserve_start(&mask, 256), ==, 254);
    g_assert_cmpuint(sgx_region_reserve_start(&mask, 510), ==, 0);
    g_assert_cmpuint(sgx_region_reserve_start(&mask, 511), ==, 0);
}

static void test_region_reserve_sparse(void)
{
    uint8_t active[2040] = { 0 };
    const SgxRegionMask mask = { 60, 34, 16, active };

    for (unsigned row = 1; row < 29; row++) {
        for (unsigned column = 6; column < 54; column++) {
            active[row * mask.width + column] = 1;
        }
    }
    unsigned start = sgx_region_reserve_start(&mask, 256);
    unsigned tasks = 0;

    g_assert_cmpuint(start, ==, 23 * 60 + 38);
    for (unsigned index = start; index < ARRAY_SIZE(active); index++) {
        tasks += active[index];
    }
    g_assert_cmpuint(tasks, ==, 256);
    g_assert_cmpuint(sgx_region_reserve_start(&mask, 1), ==, 28 * 60 + 53);
    g_assert_cmpuint(sgx_region_reserve_start(&mask, 1344), ==, 66);
    g_assert_cmpuint(sgx_region_reserve_start(&mask, 1345), ==, 0);
}

static void test_region_reserve_empty(void)
{
    uint8_t active[4] = { 0 };
    const SgxRegionMask mask = { 2, 2, 32, active };

    g_assert_cmpuint(sgx_region_reserve_start(&mask, 256), ==, 0);
    active[1] = 1;
    g_assert_cmpuint(sgx_region_reserve_start(&mask, 1), ==, 1);
    g_assert_cmpuint(sgx_region_reserve_start(&mask, 2), ==, 0);
}

static void test_region_next_active(void)
{
    uint8_t active[6] = { 0, 1, 0, 0, 1, 0 };
    const SgxRegionMask mask = { 3, 2, 32, active };

    g_assert_cmpuint(sgx_region_next_active(&mask, 0), ==, 1);
    g_assert_cmpuint(sgx_region_next_active(&mask, 1), ==, 1);
    g_assert_cmpuint(sgx_region_next_active(&mask, 2), ==, 4);
    g_assert_cmpuint(sgx_region_next_active(&mask, 4), ==, 4);
    g_assert_cmpuint(sgx_region_next_active(&mask, 5), ==, 6);
    g_assert_cmpuint(sgx_region_next_active(&mask, 6), ==, 6);
    memset(active, 0, sizeof(active));
    g_assert_cmpuint(sgx_region_next_active(&mask, 0), ==, 6);
}

static void test_region_span_coverage(void)
{
    uint8_t active[12];
    const SgxRegionMask mask = { 4, 3, 4, active };
    const uint32_t scissors[][4] = {
        { 0, 0, 16, 12 }, { 1, 3, 13, 7 }, { 4, 4, 8, 4 },
        { 0, 0, 0, 0 }, { 20, 30, 5, 6 }, { 0, 0, 40, 40 },
    };

    for (unsigned bits = 0; bits < 1u << ARRAY_SIZE(active); bits++) {
        for (unsigned tile = 0; tile < ARRAY_SIZE(active); tile++) {
            active[tile] = (bits >> tile) & 1;
        }
        for (unsigned variant = 0; variant < ARRAY_SIZE(scissors); variant++) {
            uint8_t expected[16 * 12] = { 0 }, actual[16 * 12] = { 0 };
            const uint32_t *scissor = scissors[variant];
            uint32_t clipped[4];
            uint32_t rectangle[4];
            unsigned tile = 0;

            for (unsigned first = 0; first < ARRAY_SIZE(active); first++) {
                if (sgx_region_clip(&mask, first, scissor, clipped)) {
                    for (unsigned row = clipped[1];
                         row < clipped[1] + clipped[3]; row++) {
                        for (unsigned column = clipped[0];
                             column < clipped[0] + clipped[2]; column++) {
                            expected[row * 16 + column]++;
                        }
                    }
                }
            }
            while (sgx_region_next_span(&mask, &tile, scissor, clipped)) {
                g_assert_cmpuint(tile, <=, ARRAY_SIZE(active));
                for (unsigned row = clipped[1];
                     row < clipped[1] + clipped[3]; row++) {
                    for (unsigned column = clipped[0];
                         column < clipped[0] + clipped[2]; column++) {
                        actual[row * 16 + column]++;
                    }
                }
            }
            g_assert_cmpmem(actual, sizeof(actual), expected, sizeof(expected));
            g_assert_cmpuint(tile, ==, ARRAY_SIZE(active));
            if (sgx_region_rectangle(&mask, rectangle)) {
                memset(actual, 0, sizeof(actual));
                if (sgx_region_clip_rectangle(rectangle, scissor, clipped)) {
                    for (unsigned row = clipped[1];
                         row < clipped[1] + clipped[3]; row++) {
                        for (unsigned column = clipped[0];
                             column < clipped[0] + clipped[2]; column++) {
                            actual[row * 16 + column]++;
                        }
                    }
                }
                g_assert_cmpmem(actual, sizeof(actual),
                                expected, sizeof(expected));
            }
        }
    }
}

static void test_region_span_dense(void)
{
    uint8_t active[510];
    const SgxRegionMask mask = { 30, 17, 32, active };
    const uint32_t scissor[4] = { 9, 7, 941, 531 };
    uint32_t clipped[4];
    unsigned tile = 0, spans = 0;

    memset(active, 1, sizeof(active));
    while (sgx_region_next_span(&mask, &tile, scissor, clipped)) {
        g_assert_cmpuint(clipped[0], ==, 9);
        g_assert_cmpuint(clipped[2], ==, 941);
        g_assert_cmpuint(clipped[1], ==, spans ? spans * 32 : 7);
        g_assert_cmpuint(clipped[3], ==, spans == 16 ? 26 : spans ? 32 : 25);
        spans++;
    }
    g_assert_cmpuint(spans, ==, 17);
}

static void test_region_rectangle(void)
{
    uint8_t active[2040] = { 0 };
    const SgxRegionMask mask = { 60, 34, 16, active };
    uint32_t rectangle[4];
    const uint32_t expected[4] = { 96, 16, 768, 448 };

    g_assert_false(sgx_region_rectangle(&mask, rectangle));
    for (unsigned row = 1; row < 29; row++) {
        for (unsigned column = 6; column < 54; column++) {
            active[row * mask.width + column] = 1;
        }
    }
    g_assert_true(sgx_region_rectangle(&mask, rectangle));
    g_assert_cmpmem(rectangle, sizeof(rectangle), expected, sizeof(expected));
    active[mask.width * 10 + 20] = 0;
    g_assert_false(sgx_region_rectangle(&mask, rectangle));
    active[mask.width * 10 + 20] = 1;
    active[0] = 1;
    g_assert_false(sgx_region_rectangle(&mask, rectangle));
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/psp2-sgx/region/captured", test_region_captured);
    g_test_add_func("/psp2-sgx/region/multisampled", test_region_multisampled);
    g_test_add_func("/psp2-sgx/region/rejects", test_region_rejects);
    g_test_add_func("/psp2-sgx/region/stream-core", test_region_stream_core);
    g_test_add_func("/psp2-sgx/region/clip", test_region_clip);
    g_test_add_func("/psp2-sgx/region/reserve-dense",
                    test_region_reserve_dense);
    g_test_add_func("/psp2-sgx/region/reserve-sparse",
                    test_region_reserve_sparse);
    g_test_add_func("/psp2-sgx/region/reserve-empty",
                    test_region_reserve_empty);
    g_test_add_func("/psp2-sgx/region/next-active", test_region_next_active);
    g_test_add_func("/psp2-sgx/region/span-coverage",
                    test_region_span_coverage);
    g_test_add_func("/psp2-sgx/region/span-dense", test_region_span_dense);
    g_test_add_func("/psp2-sgx/region/rectangle", test_region_rectangle);
    return g_test_run();
}
