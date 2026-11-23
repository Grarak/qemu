/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
#include "qemu/osdep.h"
#include "hw/arm/psp2-sgx-dpm.h"

static void test_ta_load(void)
{
    uint32_t regs[0x20000 / 4] = { 0 };

    regs[0x638 / 4] = 0x00070003;
    regs[0x724 / 4] = 0x00090012;
    regs[0x72c / 4] = 0x00080002;
    regs[0x728 / 4] = 5;
    sgx_dpm_load_counts(regs, 0, true);
    g_assert_cmphex(regs[0x724 / 4], ==, 0x00030012);
    g_assert_cmphex(regs[0x72c / 4], ==, 0x00070002);
    g_assert_cmpuint(regs[0x728 / 4], ==, 5);
}

static void test_3d_load(void)
{
    uint32_t regs[0x20000 / 4] = { 0 };

    regs[0x660 / 4] = 0x00050009;
    regs[0x724 / 4] = 0x00030012;
    regs[0x72c / 4] = 0x00070002;
    sgx_dpm_load_counts(regs, 0, false);
    g_assert_cmpuint(regs[0x728 / 4], ==, 9);
    g_assert_cmpuint(regs[0x730 / 4], ==, 5);
    g_assert_cmphex(regs[0x724 / 4], ==, 0x00030012);
    g_assert_cmphex(regs[0x72c / 4], ==, 0x00070002);
}

static void test_banked_load(void)
{
    uint32_t regs[0x20000 / 4] = { 0 };

    regs[0x8638 / 4] = 0x00070003;
    regs[0x8724 / 4] = 0x00090012;
    regs[0x872c / 4] = 0x00080002;
    sgx_dpm_load_counts(regs, 0x8000, true);
    g_assert_cmphex(regs[0x8724 / 4], ==, 0x00030012);
    g_assert_cmphex(regs[0x872c / 4], ==, 0x00070002);
    g_assert_cmphex(regs[0x724 / 4], ==, 0);
    regs[0x8660 / 4] = 0x00060004;
    sgx_dpm_load_counts(regs, 0x8000, false);
    g_assert_cmpuint(regs[0x8728 / 4], ==, 4);
    g_assert_cmpuint(regs[0x8730 / 4], ==, 6);
    g_assert_cmpuint(regs[0x728 / 4], ==, 0);
}

static void test_shared_counts(void)
{
    uint32_t regs[0x20000 / 4] = { 0 };

    regs[0x724 / 4] = 0x000a000a;
    sgx_dpm_count_local(regs, 2, false, true);
    g_assert_cmphex(regs[0x724 / 4], ==, 0x00080008);
    g_assert_cmphex(regs[0x728 / 4], ==, 0xfffe);
    sgx_dpm_count_local(regs, 2, true, true);
    g_assert_cmphex(regs[0x724 / 4], ==, 0x000a000a);
    g_assert_cmphex(regs[0x728 / 4], ==, 0);
}

static void test_separate_counts(void)
{
    uint32_t regs[0x20000 / 4] = { 0 };

    regs[0x724 / 4] = 0x00020003;
    regs[0x728 / 4] = 1;
    sgx_dpm_count_local(regs, 1, false, false);
    g_assert_cmphex(regs[0x724 / 4], ==, 0x00020002);
    g_assert_cmpuint(regs[0x728 / 4], ==, 0);
    sgx_dpm_count_local(regs, 1, true, false);
    g_assert_cmphex(regs[0x724 / 4], ==, 0x00030003);
    g_assert_cmpuint(regs[0x728 / 4], ==, 0);
}

static void test_limits(void)
{
    g_assert_true(sgx_dpm_can_allocate(0xfffefffe, 1));
    g_assert_false(sgx_dpm_can_allocate(0xffff0000, 1));
    g_assert_false(sgx_dpm_can_allocate(0x0000ffff, 1));
    g_assert_true(sgx_dpm_can_reclaim(0x00000001, 1, false));
    g_assert_false(sgx_dpm_can_reclaim(0x00000001, 1, true));
    g_assert_false(sgx_dpm_can_reclaim(0x00010000, 1, false));
    g_assert_true(sgx_dpm_can_reclaim(0x00010001, 1, true));
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/psp2-sgx/dpm/ta-load", test_ta_load);
    g_test_add_func("/psp2-sgx/dpm/3d-load", test_3d_load);
    g_test_add_func("/psp2-sgx/dpm/banked-load", test_banked_load);
    g_test_add_func("/psp2-sgx/dpm/shared-counts", test_shared_counts);
    g_test_add_func("/psp2-sgx/dpm/separate-counts", test_separate_counts);
    g_test_add_func("/psp2-sgx/dpm/limits", test_limits);
    return g_test_run();
}
