/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
#include "qemu/osdep.h"
#include "hw/arm/psp2-sgx-slc.h"

static void assert_overlay(uint64_t dirty, unsigned offset, unsigned length)
{
    uint8_t source[64], actual[66], expected[66];

    for (unsigned index = 0; index < sizeof(source); index++) {
        source[index] = index ^ 0xa5;
    }
    memset(actual, 0x5a, sizeof(actual));
    memcpy(expected, actual, sizeof(actual));
    for (unsigned index = offset; index < offset + length; index++) {
        if (dirty & (UINT64_C(1) << index)) {
            expected[index - offset + 1] = source[index];
        }
    }
    sgx_slc_overlay(actual + 1, source, dirty, offset, length);
    g_assert_cmpmem(actual, sizeof(actual), expected, sizeof(expected));
}

static void test_dense(void)
{
    for (unsigned offset = 0; offset <= 64; offset++) {
        for (unsigned length = 0; length <= 64 - offset; length++) {
            assert_overlay(UINT64_MAX, offset, length);
            assert_overlay(0, offset, length);
        }
    }
}

static void test_sparse(void)
{
    static const uint64_t masks[] = {
        UINT64_C(0xaaaaaaaaaaaaaaaa), UINT64_C(0x5555555555555555),
        UINT64_C(0xff0000ffff0000ff), UINT64_C(0x00000000ffffffff),
        UINT64_C(0xffffffff00000000), UINT64_C(0x8000000000000001),
    };

    for (unsigned offset = 0; offset <= 64; offset++) {
        for (unsigned length = 0; length <= 64 - offset; length++) {
            for (unsigned index = 0; index < ARRAY_SIZE(masks); index++) {
                assert_overlay(masks[index], offset, length);
            }
        }
    }
}

static void test_single_byte(void)
{
    for (unsigned byte = 0; byte < 64; byte++) {
        for (unsigned offset = 0; offset <= 64; offset++) {
            for (unsigned length = 0; length <= 64 - offset; length++) {
                assert_overlay(UINT64_C(1) << byte, offset, length);
            }
        }
    }
}

static void test_random(void)
{
    uint64_t random = UINT64_C(0x935780e431af9d62);

    for (unsigned iteration = 0; iteration < 10000; iteration++) {
        random ^= random << 13;
        random ^= random >> 7;
        random ^= random << 17;
        unsigned offset = random % 65;
        unsigned length = (random >> 32) % (65 - offset);

        assert_overlay(random, offset, length);
    }
}

static void assert_store(uint64_t target_pa, unsigned length,
                          uint64_t source_pa, unsigned source_length)
{
    uint8_t source[64], actual[66], expected[66];

    for (unsigned index = 0; index < sizeof(source); index++) {
        source[index] = index ^ 0xa5;
    }
    memset(actual, 0x5a, sizeof(actual));
    memcpy(expected, actual, sizeof(actual));
    for (unsigned index = 0; index < source_length; index++) {
        if (source_pa + index >= target_pa &&
            source_pa + index < target_pa + length) {
            expected[source_pa + index - target_pa + 1] = source[index];
        }
    }
    sgx_slc_overlay_store(actual + 1, target_pa, length, source,
                          source_pa, source_length);
    g_assert_cmpmem(actual, sizeof(actual), expected, sizeof(expected));
}

static void test_store_overlap(void)
{
    for (unsigned displacement = 0; displacement <= 128; displacement++) {
        for (unsigned length = 0; length <= 64; length++) {
            for (unsigned source_length = 0; source_length <= 64;
                 source_length++) {
                assert_store(4096, length, 4032 + displacement, source_length);
            }
        }
    }
    for (unsigned displacement = 0; displacement <= 128; displacement++) {
        assert_store(UINT64_C(0x100000000), 64,
                     UINT64_C(0xffffffc0) + displacement, 64);
    }
}

static void test_store_order(void)
{
    uint8_t actual[18], expected[18], first[64], second[32], third[8];

    memset(actual, 0x5a, sizeof(actual));
    memcpy(expected, actual, sizeof(actual));
    memset(first, 0x11, sizeof(first));
    memset(second, 0x22, sizeof(second));
    memset(third, 0x33, sizeof(third));
    sgx_slc_overlay_store(actual + 1, 4096, 16, first, 4080, sizeof(first));
    sgx_slc_overlay_store(actual + 1, 4096, 16, second, 4100, sizeof(second));
    sgx_slc_overlay_store(actual + 1, 4096, 16, third, 4094, sizeof(third));
    memset(expected + 1, 0x11, 16);
    memset(expected + 5, 0x22, 12);
    memset(expected + 1, 0x33, 6);
    g_assert_cmpmem(actual, sizeof(actual), expected, sizeof(expected));
}

static void assert_pending(const SgxSlcStore *stores, unsigned count,
                           uint64_t pa, unsigned length)
{
    uint8_t actual[66], expected[66];
    SgxSlcStore original[64];
    uint64_t previous = 0;

    g_assert_cmpuint(count, <=, ARRAY_SIZE(original));
    memcpy(original, stores, count * sizeof(*stores));
    memset(actual, 0x5a, sizeof(actual));
    memcpy(expected, actual, sizeof(actual));
    for (;;) {
        const SgxSlcStore *next = NULL;

        for (unsigned index = 0; index < count; index++) {
            const SgxSlcStore *store = &stores[index];

            if (store->order > previous && store->pa < pa + length &&
                store->pa + store->size > pa &&
                (!next || store->order < next->order)) {
                next = store;
            }
        }
        if (!next) {
            break;
        }
        for (unsigned byte = 0; byte < next->size; byte++) {
            const uint64_t address = next->pa + byte;

            if (address >= pa && address < pa + length) {
                expected[1 + address - pa] = next->data[byte];
            }
        }
        previous = next->order;
    }
    sgx_slc_overlay_pending(actual + 1, pa, length, stores, count);
    g_assert_cmpmem(actual, sizeof(actual), expected, sizeof(expected));
    g_assert_cmpmem(stores, count * sizeof(*stores),
                    original, count * sizeof(*stores));
}

static void test_pending_ordered(void)
{
    SgxSlcStore stores[64] = { 0 };

    for (unsigned index = 0; index < ARRAY_SIZE(stores); index++) {
        stores[index].order = 3 * index + 1;
        stores[index].pa = UINT64_C(0xfffffff0) + index / 2;
        stores[index].size = 1u << (index % 3);
        memset(stores[index].data, index, sizeof(stores[index].data));
    }
    for (unsigned count = 0; count <= ARRAY_SIZE(stores); count++) {
        for (unsigned length = 0; length <= 64; length++) {
            assert_pending(stores, count, UINT64_C(0x100000000), length);
        }
    }
}

static void test_pending_unordered(void)
{
    SgxSlcStore stores[64] = { 0 };
    uint64_t random = UINT64_C(0x935780e431af9d62);

    for (unsigned iteration = 0; iteration < 10000; iteration++) {
        for (unsigned index = 0; index < ARRAY_SIZE(stores); index++) {
            random ^= random << 13;
            random ^= random >> 7;
            random ^= random << 17;
            stores[index].order = (random & 63) == 63 ?
                                  UINT64_MAX : random & 63;
            stores[index].pa = 4080 + ((random >> 8) & 63);
            stores[index].size = 1u << ((random >> 16) % 3);
            memset(stores[index].data, random >> 32,
                   sizeof(stores[index].data));
        }
        assert_pending(stores, random % 65, 4096, (random >> 24) % 65);
    }
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/psp2-sgx/slc/overlay-dense", test_dense);
    g_test_add_func("/psp2-sgx/slc/overlay-sparse", test_sparse);
    g_test_add_func("/psp2-sgx/slc/overlay-single-byte", test_single_byte);
    g_test_add_func("/psp2-sgx/slc/overlay-random", test_random);
    g_test_add_func("/psp2-sgx/slc/store-overlap", test_store_overlap);
    g_test_add_func("/psp2-sgx/slc/store-order", test_store_order);
    g_test_add_func("/psp2-sgx/slc/pending-ordered", test_pending_ordered);
    g_test_add_func("/psp2-sgx/slc/pending-unordered", test_pending_unordered);
    return g_test_run();
}
