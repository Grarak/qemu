/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
#include "qemu/osdep.h"
#include "hw/arm/psp2-iftu2.h"

typedef struct IftuTest {
    uint8_t ram[4096];
    uint32_t regs[0x1000 / 4];
    unsigned reads;
    unsigned writes;
} IftuTest;

static bool test_valid(void *opaque, uint64_t address, size_t size, bool write)
{
    IftuTest *test = opaque;

    return address <= sizeof(test->ram) && size <= sizeof(test->ram) - address;
}

static bool test_read(void *opaque, uint64_t address, void *data, size_t size)
{
    IftuTest *test = opaque;

    test->reads++;
    memcpy(data, test->ram + address, size);
    return true;
}

static bool test_write(void *opaque, uint64_t address,
                        const void *data, size_t size)
{
    IftuTest *test = opaque;

    test->writes++;
    memcpy(test->ram + address, data, size);
    return true;
}

static bool convert(IftuTest *test)
{
    const Psp2IftuMemory memory = {
        .opaque = test,
        .valid = test_valid,
        .read = test_read,
        .write = test_write,
    };

    return psp2_iftu2_convert(test->regs, &memory);
}

static void setup(IftuTest *test, uint32_t source, uint32_t destination)
{
    memset(test, 0, sizeof(*test));
    memset(test->ram, 0x5a, sizeof(test->ram));
    test->regs[0] = 1;
    test->regs[0x8c / 4] = 0xff;
    test->regs[0x200 / 4] = 0;
    test->regs[0x204 / 4] = 256;
    test->regs[0x208 / 4] = 512;
    test->regs[0x240 / 4] = source;
    test->regs[0x244 / 4] = 4;
    test->regs[0x248 / 4] = 4;
    test->regs[0x280 / 4] = 1024;
    test->regs[0x284 / 4] = 1280;
    test->regs[0x288 / 4] = 1536;
    test->regs[0x2a0 / 4] = destination;
    test->regs[0x2a4 / 4] = 4;
    test->regs[0x2a8 / 4] = 4;
    test->regs[0x2c0 / 4] = 0x10000;
    test->regs[0x2c4 / 4] = 0x10000;
}

static void test_copy_and_padding(void)
{
    IftuTest test;

    setup(&test, 0x200000, 0x200000);
    test.regs[0x254 / 4] = 2;
    test.regs[0x258 / 4] = 2;
    test.regs[0x2b4 / 4] = 4;
    test.regs[0x2b8 / 4] = 3;
    for (unsigned row = 0; row < 4; row++) {
        memset(test.ram + row * 6, 16 + row, 4);
        memset(test.ram + 256 + row * 4, 120 + row, 2);
        memset(test.ram + 512 + row * 4, 130 + row, 2);
    }
    g_assert_true(convert(&test));
    for (unsigned row = 0; row < 4; row++) {
        g_assert_cmpmem(test.ram + row * 6, 4, test.ram + 1024 + row * 8, 4);
        g_assert_cmpuint(test.ram[1024 + row * 8 + 4], ==, 0x5a);
        g_assert_cmpmem(test.ram + 256 + row * 4, 2,
                        test.ram + 1280 + row * 5, 2);
        g_assert_cmpuint(test.ram[1280 + row * 5 + 2], ==, 0x5a);
    }
}

static void test_subsampling_and_nv12(void)
{
    IftuTest test;

    setup(&test, 0x200000, 0x10000);
    for (unsigned row = 0; row < 4; row++) {
        memset(test.ram + row * 4, 40 + row, 4);
        memset(test.ram + 256 + row * 2, 100 + row, 2);
        memset(test.ram + 512 + row * 2, 150 + row, 2);
    }
    g_assert_true(convert(&test));
    g_assert_cmpmem(test.ram, 16, test.ram + 1024, 16);
    g_assert_cmpmem(test.ram + 1280, 8,
                    ((uint8_t[]){ 100, 150, 100, 150, 102, 152, 102, 152 }), 8);
    setup(&test, 0x10000, 0x20000);
    memcpy(test.ram + 256,
            (uint8_t[]){ 100, 150, 101, 151, 102, 152, 103, 153 }, 8);
    g_assert_true(convert(&test));
    g_assert_cmpmem(test.ram + 1280, 4, ((uint8_t[]){ 100, 101, 102, 103 }), 4);
    g_assert_cmpmem(test.ram + 1536, 4, ((uint8_t[]){ 150, 151, 152, 153 }), 4);
}

static void test_rgb_swizzle_and_overlap(void)
{
    IftuTest test;

    setup(&test, 0x10, 0x20);
    test.regs[0x258 / 4] = UINT32_MAX;
    test.regs[0x2b8 / 4] = UINT32_MAX;
    test.regs[0x280 / 4] = 4;
    for (unsigned pixel = 0; pixel < 16; pixel++) {
        memcpy(test.ram + pixel * 4, (uint8_t[]){ 10 + pixel, 20, 30, 0 }, 4);
    }
    g_assert_true(convert(&test));
    for (unsigned pixel = 0; pixel < 16; pixel++) {
        g_assert_cmpmem(test.ram + 4 + pixel * 4, 4,
                        ((uint8_t[]){ 30, 20, 10 + pixel, 255 }), 4);
    }
}

static void test_programmed_csc(void)
{
    static const uint32_t matrix[9] = {
        0x254, 0, 0x331, 0x254, 0xf38, 0xe60, 0x254, 0x408, 0,
    };
    IftuTest test;

    setup(&test, 0x200000, 0x10);
    test.regs[0x104 / 4] = 64;
    test.regs[0x108 / 4] = 0x202;
    memcpy(test.regs + 0x10c / 4, matrix, sizeof(matrix));
    memset(test.ram, 16, 16);
    memset(test.ram + 256, 128, 8);
    memset(test.ram + 512, 128, 8);
    g_assert_true(convert(&test));
    g_assert_cmpmem(test.ram + 1024, 4, ((uint8_t[]){ 0, 0, 0, 255 }), 4);
    memset(test.ram, 235, 16);
    g_assert_true(convert(&test));
    g_assert_cmpmem(test.ram + 1024, 4, ((uint8_t[]){ 254, 255, 253, 255 }), 4);
    memset(test.ram + 512, 240, 8);
    g_assert_true(convert(&test));
    g_assert_cmpuint(test.ram[1024], ==, 255);
    g_assert_cmpuint(test.ram[1025], <, 255);
}

static void test_csc_input_and_clamp(void)
{
    IftuTest test;

    setup(&test, 0x10, 0x200000);
    test.regs[0x100 / 4] = 1;
    test.regs[0x130 / 4] = 64;
    test.regs[0x134 / 4] = 514;
    test.regs[0x138 / 4] = 512;
    test.regs[0x148 / 4] = 0xe00;
    test.regs[0x158 / 4] = 512;
    test.regs[0x15c / 4] = 943;
    test.regs[0x160 / 4] = 64;
    test.regs[0x164 / 4] = 963;
    test.regs[0x168 / 4] = 64;
    memcpy(test.ram, (uint8_t[]){ 255, 255, 255, 0 }, 4);
    g_assert_true(convert(&test));
    g_assert_cmpuint(test.ram[1024], ==, 235);
    g_assert_cmpuint(test.ram[1280], ==, 16);
    g_assert_cmpuint(test.ram[1536], ==, 240);
}

static void test_reject_without_memory_access(void)
{
    IftuTest test;

    setup(&test, 0x200000, 0x20000);
    test.regs[0x288 / 4] = 4095;
    g_assert_false(convert(&test));
    g_assert_cmpuint(test.reads, ==, 0);
    g_assert_cmpuint(test.writes, ==, 0);
    test.regs[0x288 / 4] = 1536;
    test.regs[0x240 / 4] = 0x80020000;
    g_assert_false(convert(&test));
    test.regs[0x240 / 4] = 0x200000;
    test.regs[0x2c0 / 4] = 0x20000;
    g_assert_false(convert(&test));
    test.regs[0x2c0 / 4] = 0x10000;
    test.regs[0] = 5;
    g_assert_false(convert(&test));
    g_assert_cmpuint(test.reads, ==, 0);
    g_assert_cmpuint(test.writes, ==, 0);
}

static void test_crop_and_address_overflow(void)
{
    IftuTest test;

    setup(&test, 0x10, 0x20);
    test.regs[0x268 / 4] = 1;
    test.regs[0x26c / 4] = 1;
    test.regs[0x2a4 / 4] = 2;
    memcpy(test.ram + 4, (uint8_t[]){ 10, 20, 30, 0, 40, 50, 60, 0 }, 8);
    g_assert_true(convert(&test));
    g_assert_cmpmem(test.ram + 1024, 8,
                    ((uint8_t[]){ 30, 20, 10, 255, 60, 50, 40, 255 }), 8);
    test.reads = test.writes = 0;
    test.regs[0x280 / 4] = 0xfffffffc;
    g_assert_false(convert(&test));
    g_assert_cmpuint(test.reads, ==, 0);
    test.regs[0x268 / 4] = UINT32_MAX;
    g_assert_false(convert(&test));
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/psp2/iftu2/copy-padding", test_copy_and_padding);
    g_test_add_func("/psp2/iftu2/subsampling-nv12", test_subsampling_and_nv12);
    g_test_add_func("/psp2/iftu2/rgb-overlap", test_rgb_swizzle_and_overlap);
    g_test_add_func("/psp2/iftu2/csc-output", test_programmed_csc);
    g_test_add_func("/psp2/iftu2/csc-input", test_csc_input_and_clamp);
    g_test_add_func("/psp2/iftu2/reject", test_reject_without_memory_access);
    g_test_add_func("/psp2/iftu2/crop-overflow", test_crop_and_address_overflow);
    return g_test_run();
}
