/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
#include "qemu/osdep.h"
#include "hw/arm/psp2-syscon-secure.h"

static void test_read(void)
{
    const uint8_t key[16] = {0};
    const uint8_t request[16] = {
        0xe0, 0x0b, 0xae, 0x1d, 0xe9, 0x07, 0x88, 0xfb,
        0x5f, 0x24, 0x2c, 0x8f, 0x3d, 0x08, 0xf1, 0xc7,
    };
    uint8_t nvs[1024], response[48], decoded[48], previous[16] = {0};
    AES_KEY aes;
    for (unsigned index = 0; index < sizeof(nvs); index++) {
        nvs[index] = index;
    }
    g_assert_cmpint(psp2_syscon_secure_read(key, nvs, sizeof(nvs), request,
                                           sizeof(request), response), ==, 48);
    AES_set_decrypt_key(key, 128, &aes);
    for (unsigned offset = 0; offset < sizeof(response); offset += 16) {
        AES_decrypt(response + offset, decoded + offset, &aes);
        for (unsigned byte = 0; byte < 16; byte++) {
            decoded[offset + byte] ^= previous[byte];
        }
        memcpy(previous, response + offset, 16);
    }
    g_assert_cmpuint(lduw_le_p(decoded), ==, 0x60);
    g_assert_cmpuint(ldl_le_p(decoded + 4), ==, 2);
    g_assert_cmpmem(decoded + 14, 32, nvs + 0x60, 32);
    g_assert_cmpuint(lduw_le_p(decoded + 46), ==,
                     psp2_syscon_secure_checksum(decoded, 46));
    g_assert_cmpint(psp2_syscon_secure_read(key, nvs, 0x60, request, 16, response), ==, -1);
    g_assert_cmpint(psp2_syscon_secure_read(key, nvs, sizeof(nvs), request, 15, response), ==, -1);
    uint8_t invalid[16] = {0};
    g_assert_cmpint(psp2_syscon_secure_read(key, nvs, sizeof(nvs), invalid, 16, response), ==, -1);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/psp2/syscon/secure-read", test_read);
    return g_test_run();
}
