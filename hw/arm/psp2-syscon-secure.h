/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
#ifndef PSP2_SYSCON_SECURE_H
#define PSP2_SYSCON_SECURE_H

#include "crypto/aes.h"
#include "qemu/bswap.h"

static inline uint16_t psp2_syscon_secure_checksum(const uint8_t *data,
                                                  size_t size)
{
    unsigned sum = 0;
    for (size_t index = 0; index < size; index++) {
        sum += data[index];
    }
    return ~sum;
}

static inline int psp2_syscon_secure_read(const uint8_t key[16],
                                         const uint8_t *nvs, size_t nvs_size,
                                         const uint8_t *request, size_t size,
                                         uint8_t response[48])
{
    uint8_t plain[48] = {0};
    uint8_t previous[16] = {0};
    AES_KEY aes;
    if (size != 16) {
        return -1;
    }
    AES_set_decrypt_key(key, 128, &aes);
    AES_decrypt(request, plain, &aes);
    unsigned offset = lduw_le_p(plain);
    unsigned length = plain[2];
    if (plain[3] != 0 || length != 32 || offset > nvs_size ||
        length > nvs_size - offset ||
        lduw_le_p(plain + 14) != psp2_syscon_secure_checksum(plain, 14)) {
        return -1;
    }
    memcpy(plain + 14, nvs + offset, length);
    stw_le_p(plain + 46, psp2_syscon_secure_checksum(plain, 46));
    AES_set_encrypt_key(key, 128, &aes);
    for (unsigned block = 0; block < sizeof(plain); block += 16) {
        for (unsigned byte = 0; byte < 16; byte++) {
            plain[block + byte] ^= previous[byte];
        }
        AES_encrypt(plain + block, response + block, &aes);
        memcpy(previous, response + block, sizeof(previous));
    }
    return sizeof(plain);
}

#endif
