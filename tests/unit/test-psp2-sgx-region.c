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

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/psp2-sgx/region/captured", test_region_captured);
    g_test_add_func("/psp2-sgx/region/multisampled", test_region_multisampled);
    g_test_add_func("/psp2-sgx/region/rejects", test_region_rejects);
    return g_test_run();
}
