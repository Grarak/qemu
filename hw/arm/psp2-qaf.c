/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * The QA flags, as Second Loader derives them from the Qaf token.
 *
 * Second Loader is not executed by this machine (First Loader's state, which it needs, is in
 * no dump), so the first-loader handoff stands in for it. This is its 0x00802112,
 * step for step:
 *
 *   - the token's first byte has bit 0 clear (an erased NVS reads 0xff: no token);
 *   - token = Syscon NVS 0x400..0x47f, signature = NVS 0x5a0..0x69f;
 *   - RSA-2048, e = 65537, PKCS#1 v1.5 with a SHA-256 DigestInfo over the 0x80 token bytes as
 *     stored;
 *   - the first 0x20 bytes are clear, the other 0x60 AES-256-CBC under the key at
 *     second_loader.bin +0xbed4 and the IV at +0xbef4;
 *   - AES-256-CMAC of the plaintext with +0x70..0x7f zeroed, same key, equals +0x70..0x7f;
 *   - plaintext +0x20..0x2f equals the console ID's first 0x10 bytes (keyring slot 0x509);
 *   - SNVS management data bit 1 of byte 4 is clear (keyring slot 0x50b; zero here);
 *   - SNVS sector 0x15 is 0x10 bytes and their CMAC, and its byte 4 equals token byte 5;
 *   - the flags are plaintext +0x30..0x3f. DIP switch 0xf0 skips all of this, and 0xf1 clears
 *     flag bits 13 and 14.
 *
 * One thing differs, and it is the point: the modulus is not Sony's, whose private half nobody
 * has, but the one in the machine's qaf-root file. psp2-lle's tools/mkqaf.py generates that key pair and
 * writes a token it signed into a Syscon NVS image. The AES key and IV are still read from the
 * user's own second_loader.bin, so no Sony key material is in this file. SNVS sectors are
 * XTS-encrypted with per-console keys on hardware; here sector 0x15 is read in the clear from
 * NVS +0x2a0.
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/bswap.h"
#include "crypto/aes.h"
#include "crypto/hash.h"
#include "psp2.h"

#define QAF_TOKEN_OFFSET    0x400
#define QAF_TOKEN_SIZE      0x80
#define QAF_SIG_OFFSET      0x5a0
#define QAF_SIG_SIZE        0x100
#define QAF_SNVS_VERSION    (0x15 * 0x20)
#define QAF_KEY_OFFSET      0xbed4
#define QAF_IV_OFFSET       0xbef4

static void qaf_cmac_shift(uint8_t *out, const uint8_t *in)
{
    const uint8_t carry = in[0] & 0x80 ? 0x87 : 0;

    for (unsigned i = 0; i < 16; i++) {
        out[i] = in[i] << 1 | (i < 15 ? in[i + 1] >> 7 : 0);
    }
    out[15] ^= carry;
}

/* AES-256-CMAC of a whole number of blocks, which is all Second Loader asks for. */
static void qaf_cmac(const uint8_t *key, const uint8_t *data, size_t len, uint8_t *mac)
{
    AES_KEY aes;
    uint8_t l[16] = { 0 }, k1[16], x[16] = { 0 };

    AES_set_encrypt_key(key, 256, &aes);
    AES_encrypt(l, l, &aes);
    qaf_cmac_shift(k1, l);
    for (size_t off = 0; off < len; off += 16) {
        for (unsigned i = 0; i < 16; i++) {
            x[i] ^= data[off + i] ^ (off + 16 == len ? k1[i] : 0);
        }
        AES_encrypt(x, x, &aes);
    }
    memcpy(mac, x, 16);
}

static bool qaf_signature_ok(const uint8_t *token, const uint8_t *sig, const uint8_t *modulus)
{
    static const uint8_t digest_info[] = {
        0x30, 0x31, 0x30, 0x0d, 0x06, 0x09, 0x60, 0x86, 0x48, 0x01, 0x65, 0x03, 0x04, 0x02,
        0x01, 0x05, 0x00, 0x04, 0x20,
    };
    uint32_t s[0x40], m[0x40], r[0x40];
    uint8_t em[QAF_SIG_SIZE], expect[QAF_SIG_SIZE];
    g_autofree uint8_t *digest = NULL;
    size_t digest_len = 0;

    /* Big-endian bytes to little-endian limbs, and back. */
    for (unsigned i = 0; i < 0x40; i++) {
        s[i] = ldl_be_p(sig + QAF_SIG_SIZE - 4 - 4 * i);
        m[i] = ldl_be_p(modulus + QAF_SIG_SIZE - 4 - 4 * i);
    }
    if (!psp2_modexp(r, s, 65537, m, 0x40) ||
        qcrypto_hash_bytes(QCRYPTO_HASH_ALGO_SHA256, (const char *)token, QAF_TOKEN_SIZE,
                           &digest, &digest_len, NULL) < 0 || digest_len != 32) {
        return false;
    }
    for (unsigned i = 0; i < 0x40; i++) {
        stl_be_p(em + QAF_SIG_SIZE - 4 - 4 * i, r[i]);
    }
    memset(expect, 0xff, sizeof(expect));
    expect[0] = 0;
    expect[1] = 1;
    expect[QAF_SIG_SIZE - 32 - sizeof(digest_info) - 1] = 0;
    memcpy(expect + QAF_SIG_SIZE - 32 - sizeof(digest_info), digest_info, sizeof(digest_info));
    memcpy(expect + QAF_SIG_SIZE - 32, digest, 32);
    return !memcmp(em, expect, sizeof(em));
}

static bool qaf_dipsw(const uint8_t *dipsw, unsigned bit)
{
    return dipsw[bit >> 3] & (1u << (bit & 7));
}

bool psp2_qaf_derive(const uint8_t *nvs, size_t nvs_len,
                     const uint8_t *second_loader, size_t second_loader_len,
                     const uint8_t *root_modulus, const uint8_t *console_id,
                     const uint8_t *dipsw, uint8_t *flags, const char **why)
{
    const uint8_t *token = nvs + QAF_TOKEN_OFFSET, *key, *iv;
    const uint8_t *version = nvs + QAF_SNVS_VERSION;
    uint8_t plain[QAF_TOKEN_SIZE], mac[16], chain[16];
    AES_KEY aes;

    memset(flags, 0, PSP2_QA_FLAGS_SIZE);
    if (qaf_dipsw(dipsw, 0xf0)) {
        *why = "DIP switch 0xf0 inhibits QA flags";
        return false;
    }
    if (nvs_len < QAF_SIG_OFFSET + QAF_SIG_SIZE || (token[0] & 1)) {
        *why = "no Qaf token in the Syscon NVS";
        return false;
    }
    if (second_loader_len < QAF_IV_OFFSET + 16) {
        *why = "second_loader.bin is too short to hold the token key";
        return false;
    }
    key = second_loader + QAF_KEY_OFFSET;
    iv = second_loader + QAF_IV_OFFSET;
    if (!qaf_signature_ok(token, nvs + QAF_SIG_OFFSET, root_modulus)) {
        *why = "the token's signature does not verify under the qaf-root key (0x800f0027)";
        return false;
    }
    memcpy(plain, token, 0x20);
    memcpy(chain, iv, 16);
    AES_set_decrypt_key(key, 256, &aes);
    for (unsigned off = 0x20; off < QAF_TOKEN_SIZE; off += 16) {
        AES_decrypt(token + off, plain + off, &aes);
        for (unsigned i = 0; i < 16; i++) {
            plain[off + i] ^= chain[i];
        }
        memcpy(chain, token + off, 16);
    }
    memcpy(mac, plain + 0x70, 16);
    memset(plain + 0x70, 0, 16);
    qaf_cmac(key, plain, QAF_TOKEN_SIZE, chain);
    if (memcmp(chain, mac, 16)) {
        *why = "the token's CMAC is wrong (0x800f0727)";
        return false;
    }
    if (memcmp(plain + 0x20, console_id, 0x10)) {
        *why = "the token is for another console ID (0x800f0739)";
        return false;
    }
    qaf_cmac(key, version, 16, chain);
    if (memcmp(chain, version + 16, 16)) {
        *why = "SNVS sector 0x15 has a wrong CMAC (0x800f0039)";
        return false;
    }
    if (plain[5] != version[4]) {
        *why = "SNVS sector 0x15 holds another Qaf version (0x800f0037)";
        return false;
    }
    memcpy(flags, plain + 0x30, PSP2_QA_FLAGS_SIZE);
    if (qaf_dipsw(dipsw, 0xf1)) {
        flags[13 >> 3] &= ~(1u << (13 & 7));
        flags[14 >> 3] &= ~(1u << (14 & 7));
    }
    *why = NULL;
    return true;
}
