/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * MAIKA, the Cmep-side register file at 0xE0000000.
 *
 * This is the block the ARM and the Cmep talk through, and the one Sony's
 * secure_kernel drives on its way up.  The layout is SKGleba's psp2ref
 * (hardware/maika.h) with the bit meanings recorded there from hardware, and
 * the behaviours are the ones the boot actually exercises, seen by running
 * secure_kernel.bin on the MeP core and watching what it touches.
 *
 *   0xE0000000  mailbox       cry2arm[4], arm2cry[4], sc2cry/cry2sc, inverses
 *   0xE0010000  reset         Cmep reset gate, crySboot straps, per-device gates
 *   0xE0020000  aio           Arm2Cry enables, "read as" window, kirk config
 *   0xE0030000  keyring ctrl  data[8], keyslot, set_prot, get_prot, resp
 *   0xE0040000  bignum        (not modelled)
 *   0xE0050000  bigmac        two crypto channels, external keys, RNG
 *   0xE0060000  keyring       0x800 slots of 0x20 bytes
 *   0xE0070000  emmc crypto   enable, status, keyslots
 *   0xE00C0000  sxbar         per-device bus access control
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/guest-random.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/main-loop.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "system/address-spaces.h"
#include "crypto/aes.h"
#include "crypto/hash.h"
#include "hw/intc/arm_gic.h"
#include "hw/intc/gic_internal.h"
#include "crypto/hmac.h"

#include "psp2.h"

#define MAIKA_BASE          0xE0000000
#define MAIKA_DEV_SIZE      0x10000
#define MAIKA_SIZE          0x100000

/* mailbox, 0xE0000000 */
#define MAIKA_CRY2ARM       0x00        /* .. 0x0c, Cmep to ARM */
#define MAIKA_ARM2CRY       0x10        /* .. 0x1c, ARM to Cmep */
#define MAIKA_CRY2SC        0x20        /* .. 0x24, via the Syscon overlord */
#define MAIKA_SC2CRY        0x28        /* .. 0x2c */
#define MAIKA_CRY2ARM_INV   0x40        /* the inverted copies */
#define MAIKA_ARM2CRY_INV   0x50

/* reset controller, 0xE0010000 */
#define MAIKA_RST_F00D      0x00        /* bit 0 holds the Cmep in reset */
#define MAIKA_RST_SBOOT     0x04        /* read-only straps, bit 31 = alive */
#define MAIKA_RST_CYCLE     0x08        /* write for a reset pulse */
#define MAIKA_RST_MATH      0x0c        /* bit 0 bigmac, bit 1 bignum */
#define MAIKA_RST_DEVICES   0x10        /* per-device gates */

/* aio, 0xE0020000 */
#define MAIKA_AIO_CTRL0     0x00        /* bits 0..3 enable Arm2Cry 0..3 */
#define MAIKA_AIO_CTRL4     0x04
#define MAIKA_AIO_CTRL8     0x08
#define MAIKA_AIO_MATH_ST   0x20
#define MAIKA_AIO_RAS_ADDR  0x40
#define MAIKA_AIO_RAS_DATA  0x44
#define MAIKA_AIO_RAS_MODE  0x48
#define MAIKA_AIO_KIRK      0x100       /* .. 0x140, mesh/fuse id */

/* keyring controller, 0xE0030000 */
#define MAIKA_KR_DATA       0x00        /* .. 0x1c, the 0x20 bytes to write */
#define MAIKA_KR_SLOT       0x20        /* slot; writing it commits data[]    */
#define MAIKA_KR_SET_PROT   0x24        /* (prot << 16) | slot, prot only     */
#define MAIKA_KR_GET_PROT   0x28        /* write a slot ...                   */
#define MAIKA_KR_RESP       0x2c        /* ... then read its protection word  */
#define MAIKA_KR_APERTURE_FIRST_SLOT 0x400

/*
 * bigmac, 0xE0050000 - two channels of 0x80.  A channel can deliver its result
 * straight into a key ring slot rather than to memory: second_loader at 0x6308
 * stages src/dst/len, a command in +0x0c and the destination *slot* in +0x10,
 * pulses +0x1c and spins on +0x24, and then reads the slot's protection word
 * back through the key ring's +0x28/+0x2c and requires bit 1 to be set.  So the
 * hardware, not software, marks a slot as programmed - which is where the
 * 0x10000007/0x18000003 protection words that secure_kernel verifies at
 * 0x801cba come from.  Modelling that needs the bigmac crypto, which is still
 * a stub.
 */
#define MAIKA_BM_CH_SIZE    0x80
#define MAIKA_BM_RNG        0x3c        /* per channel */
#define MAIKA_BM_TRIGGER    0x1c
#define MAIKA_BM_STATUS     0x24
#define MAIKA_BM_CMD        0x0c
#define MAIKA_BM_KEYSLOT    0x10
#define MAIKA_BM_FILL       0x34

#define MAIKA_BM_FUNC_COPY  0x00
#define MAIKA_BM_FUNC_AES_ECB_ENC 0x01
#define MAIKA_BM_FUNC_AES_ECB_DEC 0x02
#define MAIKA_BM_FUNC_AES_CBC_ENC 0x09
#define MAIKA_BM_FUNC_AES_CBC_DEC 0x0a
#define MAIKA_BM_FUNC_SET   0x0c
#define MAIKA_BM_FUNC_SHA256 0x13
#define MAIKA_BM_FUNC_AES_CTR 0x21
#define MAIKA_BM_FUNC_HMAC_SHA256 0x33
#define MAIKA_BM_HASH_MODE   0xc00
#define PSP2_KPRX_AUTH_POLICY_ERROR 0x800f0b35
#define PSP2_FAKE_KERNEL_SDK_TYPE   0x01c0
#define PSP2_SELF_TYPE_KERNEL       7
#define MAIKA_BM_HASH_INIT   0x400
#define MAIKA_BM_HASH_RESULT 0x800
#define MAIKA_BM_HASH_UPDATE 0xc00

/*
 * psp2ref's maika.h says MAIKA_KEYSLOT_COUNT is 0x400, but secure_kernel
 * programs slots up to 0x7ff and 0x800 * 0x20 is exactly the 64 KB window, so
 * the header is wrong for this SoC.
 */
#define MAIKA_KR_SLOTS      0x800
#define MAIKA_KR_SLOT_SIZE  0x20

/*
 * Arm2Cry 0..3 are Cmep interrupts 8..11 - the vector table at the top of
 * secure_kernel.bin sends interrupt 8 (vector 0x50) to its Arm2Cry handler, and
 * bob's ex.h agrees with IRQN_ARM2CRY0 = 8.
 */
#define MAIKA_IRQ_ARM2CRY0  8

/*
 * The same registers are visible to both processors, but a doorbell only means
 * something when it comes from the other side, so each gets its own view and
 * the handlers are told which one they are serving.
 */
typedef struct Psp2MaikaPort {
    Psp2Maika *s;
    bool from_cmep;
    MemoryRegion iomem;
    uint32_t last_mailbox[0x40 / 4];
} Psp2MaikaPort;

struct Psp2Maika {
    Psp2MaikaPort arm_port;
    Psp2MaikaPort cmep_port;
    DeviceState *cmep;
    qemu_irq cry2arm_irq[4];

    uint32_t mailbox[MAIKA_DEV_SIZE / 4];
    uint32_t reset[8];
    uint32_t aio[0x140 / 4];
    uint32_t kr_ctrl[0x30 / 4];
    uint32_t bignum[0x800 / 4];
    uint32_t bignum_status;
    uint32_t bignum_cmd;
    uint32_t bigmac[0x400 / 4];
    QCryptoHmac *bigmac_hmac[2];
    uint8_t keyring[MAIKA_KR_SLOTS][MAIKA_KR_SLOT_SIZE];
    /* Version 1 accidentally migrated a truncated 16-bit protection word. */
    uint16_t keyring_prot_legacy[MAIKA_KR_SLOTS];
    uint32_t keyring_prot[MAIKA_KR_SLOTS];
    uint32_t emmc[8];
    bool cmep_released;
    bool allow_fake_kernel_self;
    bool fake_kernel_self_session;
    uint32_t kr_resp;
    Psp2MaikaCry2ArmNotify arm_notify;
    void *arm_notify_opaque;
};

static void psp2_maika_arm2cry(Psp2Maika *s, unsigned n);

/* r = a * b mod m by double-and-add; a and b may be any n-limb values. */
static void psp2_maika_bignum_mulmod(uint32_t *r, const uint32_t *a,
                                     const uint32_t *b, const uint32_t *m,
                                     unsigned n)
{
    uint32_t acc[0x40] = { 0 }, x[0x40], y[0x40];

    memcpy(x, a, n * 4);
    memcpy(y, b, n * 4);
    for (int bit = n * 32 - 1; bit >= 0; bit--) {
        for (int step = 0; step < 2; step++) {
            /* step 0: acc = 2 * acc; step 1: acc += y if the bit is set */
            const uint32_t *add = step ? y : acc;
            uint64_t carry = 0;
            bool ge;

            if (step && !(x[bit / 32] & (1u << (bit % 32)))) {
                continue;
            }
            for (unsigned i = 0; i < n; i++) {
                carry += (uint64_t)acc[i] + add[i];
                acc[i] = carry;
                carry >>= 32;
            }
            /* acc < m before, and the addend is < 2^(32n), so the sum can
             * need more than one subtraction only when y >= m. */
            for (;;) {
                ge = carry != 0;
                if (!ge) {
                    ge = true;
                    for (int i = n - 1; i >= 0; i--) {
                        if (acc[i] != m[i]) {
                            ge = acc[i] > m[i];
                            break;
                        }
                    }
                }
                if (!ge) {
                    break;
                }
                int64_t borrow = 0;
                for (unsigned i = 0; i < n; i++) {
                    borrow += (int64_t)acc[i] - m[i];
                    acc[i] = borrow;
                    borrow >>= 32;
                }
                carry += borrow;
            }
        }
    }
    memcpy(r, acc, n * 4);
}

/*
 * result = base ^ exponent mod m over n little-endian 32-bit limbs, n <= 0x40. Self-contained
 * so that the result does not depend on which crypto library the host build found: without
 * one, every SELF signature check failed and secure_kernel answered 0x8016.
 */
bool psp2_modexp(uint32_t *result, const uint32_t *base_in, uint32_t exponent,
                 const uint32_t *mod, unsigned n)
{
    uint32_t base[0x40], r[0x40] = { 1 };
    bool mod_nonzero = false;

    if (!n || n > 0x40) {
        return false;
    }
    for (unsigned i = 0; i < n; i++) {
        base[i] = base_in[i];
        mod_nonzero |= mod[i] != 0;
    }
    if (!mod_nonzero) {
        return false;
    }
    /* Reduce 1 and the base below m, then left-to-right square and multiply. */
    psp2_maika_bignum_mulmod(base, base, r, mod, n);
    psp2_maika_bignum_mulmod(r, r, r, mod, n);
    for (int bit = 31; bit >= 0; bit--) {
        psp2_maika_bignum_mulmod(r, r, r, mod, n);
        if (exponent & (1u << bit)) {
            psp2_maika_bignum_mulmod(r, r, base, mod, n);
        }
    }
    memcpy(result, r, n * 4);
    return true;
}

static void psp2_maika_bignum_powmod(Psp2Maika *s, uint32_t exponent)
{
    unsigned mod_words = (s->bignum_cmd & 0x03fc0000) >> 18;
    unsigned exp_words = (s->bignum_cmd & 0x0003fe00) >> 9;
    size_t bytes = mod_words * 4;

    if ((s->bignum_cmd >> 27) != 0x12 || !mod_words ||
        mod_words > 0x40 || exp_words != 1) {
        s->bignum_status = 0x02000000;
        return;
    }

    uint32_t result[0x40];

    if (!psp2_modexp(result, &s->bignum[0x108 / 4], exponent, &s->bignum[0x400 / 4],
                     mod_words)) {
        s->bignum_status = 0x02000000;
        return;
    }
    memcpy((uint8_t *)s->bignum + 0x508, result, bytes);
    s->bignum_status = mod_words << 16;
}

static bool psp2_maika_bigmac_transfer(Psp2Maika *s, unsigned channel)
{
    const unsigned base = channel * MAIKA_BM_CH_SIZE / 4;
    uint32_t src = s->bigmac[base + 0x00 / 4];
    uint32_t dst = s->bigmac[base + 0x04 / 4];
    uint32_t left = s->bigmac[base + 0x08 / 4];
    uint32_t cmd = s->bigmac[base + MAIKA_BM_CMD / 4];
    uint32_t op = cmd & 0x7f;
    uint32_t output = dst;
    uint32_t total = left;
    uint8_t buf[4096];

    /* The secure scheduler uses one small shared context for both SELF
     * authentication and UpdateMgr's 0x60002/0x70002 calls.  Keep an opt-in
     * view of that wire command so a missing secure-service response can be
     * diagnosed without tracing every MeP instruction. */

    if (!s->cmep) {
        return false;
    }

    if (op == MAIKA_BM_FUNC_SHA256) {
        g_autofree uint8_t *data = NULL;
        g_autofree uint8_t *digest = NULL;
        size_t digest_len = 0;

        if (left > 16 * MiB) {
            return false;
        }
        data = g_malloc(left ? left : 1);
        if (!psp2_cmep_dma_read(s->cmep, src, data, left) ||
            qcrypto_hash_bytes(QCRYPTO_HASH_ALGO_SHA256, data, left,
                               &digest, &digest_len, NULL) < 0 ||
            digest_len != QCRYPTO_HASH_DIGEST_LEN_SHA256) {
            return false;
        }
        return psp2_cmep_dma_write(s->cmep, dst, digest, digest_len);
    }

    if (op == MAIKA_BM_FUNC_HMAC_SHA256) {
        unsigned key_base = (0x200 + channel * 0x80) / 4;
        const uint8_t *key = (const uint8_t *)&s->bigmac[key_base];
        g_autofree uint8_t *data = NULL;
        g_autofree uint8_t *digest = NULL;
        size_t digest_len = 0;
        uint32_t mode = cmd & MAIKA_BM_HASH_MODE;
        bool final = mode == 0 || mode == MAIKA_BM_HASH_RESULT;

        if (!(cmd & 0x80) || channel >= ARRAY_SIZE(s->bigmac_hmac) ||
            left > 16 * MiB) {
            return false;
        }
        data = g_malloc(left ? left : 1);
        if ((mode == 0 || mode == MAIKA_BM_HASH_INIT) &&
            s->bigmac_hmac[channel]) {
            qcrypto_hmac_free(s->bigmac_hmac[channel]);
            s->bigmac_hmac[channel] = NULL;
        }
        if (!s->bigmac_hmac[channel]) {
            s->bigmac_hmac[channel] =
                qcrypto_hmac_new(QCRYPTO_HASH_ALGO_SHA256, key, 32, NULL);
        }
        if (!s->bigmac_hmac[channel] ||
            !psp2_cmep_dma_read(s->cmep, src, data, left) ||
            qcrypto_hmac_bytes(s->bigmac_hmac[channel], data, left,
                               final ? &digest : NULL,
                               final ? &digest_len : NULL, NULL) < 0) {
            return false;
        }
        if (!final) {
            return mode == MAIKA_BM_HASH_INIT || mode == MAIKA_BM_HASH_UPDATE;
        }
        qcrypto_hmac_free(s->bigmac_hmac[channel]);
        s->bigmac_hmac[channel] = NULL;
        return digest_len == QCRYPTO_HASH_DIGEST_LEN_SHA256 &&
               psp2_cmep_dma_write(s->cmep, dst, digest, digest_len);
    }

    if (op == MAIKA_BM_FUNC_AES_CTR) {
        uint32_t iv_addr = s->bigmac[base + 0x14 / 4];
        unsigned key_base = (0x200 + channel * 0x80) / 4;
        const uint8_t *key = (const uint8_t *)&s->bigmac[key_base];
        g_autofree uint8_t *data = NULL;
        uint8_t iv[16], counter[16], stream[16];
        AES_KEY aes;

        if (!(cmd & 0x80) || (left & 15) || left > 16 * MiB || !iv_addr ||
            !psp2_cmep_dma_read(s->cmep, iv_addr, iv, sizeof(iv))) {
            return false;
        }
        data = g_malloc(left ? left : 1);
        if (!psp2_cmep_dma_read(s->cmep, src, data, left)) {
            return false;
        }
        for (unsigned i = 0; i < sizeof(counter); i++) {
            counter[i] = iv[sizeof(counter) - 1 - i];
        }
        AES_set_encrypt_key(key, 128, &aes);
        for (uint32_t off = 0; off < left; off += sizeof(stream)) {
            AES_encrypt(counter, stream, &aes);
            for (unsigned i = 0; i < sizeof(stream); i++) {
                data[off + i] ^= stream[i];
            }
            for (int i = sizeof(counter) - 1; i >= 0; i--) {
                if (++counter[i]) {
                    break;
                }
            }
        }
        for (unsigned i = 0; i < sizeof(iv); i++) {
            iv[i] = counter[sizeof(iv) - 1 - i];
        }
        return psp2_cmep_dma_write(s->cmep, dst, data, left) &&
               psp2_cmep_dma_write(s->cmep, iv_addr, iv, sizeof(iv));
    }

    if (op == MAIKA_BM_FUNC_AES_ECB_ENC || op == MAIKA_BM_FUNC_AES_ECB_DEC ||
        op == MAIKA_BM_FUNC_AES_CBC_ENC || op == MAIKA_BM_FUNC_AES_CBC_DEC) {
        bool decrypt = op == MAIKA_BM_FUNC_AES_ECB_DEC ||
                       op == MAIKA_BM_FUNC_AES_CBC_DEC;
        bool cbc = op == MAIKA_BM_FUNC_AES_CBC_ENC ||
                   op == MAIKA_BM_FUNC_AES_CBC_DEC;
        uint32_t iv_addr = s->bigmac[base + 0x14 / 4];
        size_t key_len = 8 + 8 * ((cmd & 0x300) >> 8);
        unsigned key_base = (0x200 + channel * 0x80) / 4;
        g_autofree uint8_t *crypt = NULL;
        uint8_t key[32], iv[16], initial_iv[16], previous[16], input[64];
        AES_KEY aes;

        if (!(cmd & 0x80) || key_len < 16 || key_len > sizeof(key) ||
            (left & 15) || left > 16 * MiB || (cbc && !iv_addr)) {
            return false;
        }
        memcpy(key, &s->bigmac[key_base], key_len);
        if (cbc && !psp2_cmep_dma_read(s->cmep, iv_addr, iv, sizeof(iv))) {
            return false;
        }
        if (cbc) {
            memcpy(initial_iv, iv, sizeof(initial_iv));
        }
        crypt = g_malloc(left ? left : 1);
        if (!psp2_cmep_dma_read(s->cmep, src, crypt, left)) {
            return false;
        }
        if (left <= sizeof(input)) {
            memcpy(input, crypt, left);
        }
        if (decrypt) {
            AES_set_decrypt_key(key, key_len * 8, &aes);
        } else {
            AES_set_encrypt_key(key, key_len * 8, &aes);
        }
        for (uint32_t off = 0; off < left; off += 16) {
            if (decrypt) {
                memcpy(previous, crypt + off, sizeof(previous));
                AES_decrypt(crypt + off, crypt + off, &aes);
                if (cbc) {
                    for (unsigned i = 0; i < sizeof(iv); i++) {
                        crypt[off + i] ^= iv[i];
                    }
                    memcpy(iv, previous, sizeof(iv));
                }
            } else {
                if (cbc) {
                    for (unsigned i = 0; i < sizeof(iv); i++) {
                        crypt[off + i] ^= iv[i];
                    }
                }
                AES_encrypt(crypt + off, crypt + off, &aes);
                if (cbc) {
                    memcpy(iv, crypt + off, sizeof(iv));
                }
            }
        }
        return psp2_cmep_dma_write(s->cmep, dst, crypt, left) &&
               (!cbc || psp2_cmep_dma_write(s->cmep, iv_addr, iv, sizeof(iv)));
    }

    if (op == MAIKA_BM_FUNC_SET) {
        uint32_t fill = cpu_to_le32(s->bigmac[base + MAIKA_BM_FILL / 4]);

        for (unsigned i = 0; i < sizeof(buf); i++) {
            buf[i] = ((uint8_t *)&fill)[i & 3];
        }
    } else if (op != MAIKA_BM_FUNC_COPY) {
        return false;
    }

    while (left) {
        size_t chunk = MIN((uint32_t)sizeof(buf), left);

        if (op == MAIKA_BM_FUNC_COPY &&
            !psp2_cmep_dma_read(s->cmep, src, buf, chunk)) {
            return false;
        }
        if (!psp2_cmep_dma_write(s->cmep, dst, buf, chunk)) {
            return false;
        }
        src += chunk;
        dst += chunk;
        left -= chunk;
    }

    /*
     * Full-secure boots preserve SKBL's monitor and run Sony's secure_kernel
     * on the Cmep.  A secure-module reply is copied from private Cmep SRAM
     * back to the ARM request buffer here.  update_service_sm needs
     * console-specific secure-NVS keys which are not part of a firmware dump,
     * so apply its narrow device-independent HLE after the LLE service has
     * produced the reply.  The helper validates the command, operation and
     * record; ordinary Bigmac copies remain untouched.
     */
    if (op == MAIKA_BM_FUNC_COPY) {
        uint32_t reply_command = address_space_ldl_le(
            &address_space_memory, output + 4, MEMTXATTRS_UNSPECIFIED, NULL);

        if (reply_command == 0x00010001) {
            s->fake_kernel_self_session = false;
        }
        if (s->allow_fake_kernel_self && total == 0x190 &&
            reply_command == 0x00010001 &&
            address_space_ldl_le(&address_space_memory, output + 8,
                                 MEMTXATTRS_UNSPECIFIED, NULL) ==
                PSP2_KPRX_AUTH_POLICY_ERROR) {
            uint32_t range_count = address_space_ldl_le(
                &address_space_memory, output + 0x170,
                MEMTXATTRS_UNSPECIFIED, NULL);
            hwaddr ranges = address_space_ldl_le(
                &address_space_memory, output + 0x174,
                MEMTXATTRS_UNSPECIFIED, NULL);

            if (range_count && ranges) {
                hwaddr self = address_space_ldl_le(
                    &address_space_memory, ranges,
                    MEMTXATTRS_UNSPECIFIED, NULL);
                uint32_t range_size = address_space_ldl_le(
                    &address_space_memory, ranges + 4,
                    MEMTXATTRS_UNSPECIFIED, NULL);
                uint64_t header_size = address_space_ldq_le(
                    &address_space_memory, self + 0x10,
                    MEMTXATTRS_UNSPECIFIED, NULL);
                uint64_t appinfo = address_space_ldq_le(
                    &address_space_memory, self + 0x38,
                    MEMTXATTRS_UNSPECIFIED, NULL);
                uint64_t authid = 0;
                bool valid_appinfo = false;
                uint32_t sdk_type = address_space_ldl_le(
                    &address_space_memory, self + 8,
                    MEMTXATTRS_UNSPECIFIED, NULL) & 0xffff;

                if (range_size >= 0x58 && header_size <= range_size &&
                    appinfo <= header_size && 0x20 <= header_size - appinfo) {
                    valid_appinfo = true;
                    authid = address_space_ldq_le(
                        &address_space_memory, self + appinfo,
                        MEMTXATTRS_UNSPECIFIED, NULL);
                }
                if (address_space_ldl_le(&address_space_memory, self,
                                         MEMTXATTRS_UNSPECIFIED, NULL) ==
                        0x00454353 &&
                    sdk_type == PSP2_FAKE_KERNEL_SDK_TYPE &&
                    valid_appinfo &&
                    address_space_ldl_le(&address_space_memory,
                                         self + appinfo + 0x0c,
                                         MEMTXATTRS_UNSPECIFIED, NULL) ==
                        PSP2_SELF_TYPE_KERNEL &&
                    (authid == 0x2f00000000000001ULL ||
                     authid == 0x2f00000000000002ULL)) {
                    address_space_stl_le(&address_space_memory, output + 8, 0,
                                         MEMTXATTRS_UNSPECIFIED, NULL);
                    address_space_stq_le(&address_space_memory, output + 0xd8,
                                         authid, MEMTXATTRS_UNSPECIFIED, NULL);
                    address_space_stl_le(&address_space_memory, output + 0xe8,
                                         0x40, MEMTXATTRS_UNSPECIFIED, NULL);
                    s->fake_kernel_self_session = true;
                    info_report("psp2.maika: QAF kernel-debug accepted fake "
                                "kernel SELF authid=%016" PRIx64, authid);
                }
            }
        }
        if (s->fake_kernel_self_session && total == 0x50 &&
            (reply_command == 0x00020001 || reply_command == 0x00030001)) {
            address_space_stl_le(&address_space_memory, output + 8, 0,
                                 MEMTXATTRS_UNSPECIFIED, NULL);
            if (reply_command == 0x00020001) {
                address_space_stl_le(&address_space_memory, output + 0x44, 2,
                                     MEMTXATTRS_UNSPECIFIED, NULL);
            }
        }
        /* Secure-module replies are copied without post-processing. */
    }
    return true;
}

/* ------------------------------------------------------------------ */

static void psp2_maika_arm2cry(Psp2Maika *s, unsigned n)
{
    /* aio control_0 bits 0..3 gate the four doorbells */
    if (!(s->aio[MAIKA_AIO_CTRL0 / 4] & (1u << n))) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.maika: arm2cry%u rung while masked (aio=%08x, "
                      "value %08x, cmep pc %08x)\n", n, s->aio[MAIKA_AIO_CTRL0 / 4],
                      s->mailbox[(MAIKA_ARM2CRY / 4) + n],
                      s->cmep ? psp2_cmep_pc(s->cmep) : 0);
        return;
    }
    if (s->cmep) {
        /* the region is lockless, so take the BQL just for the interrupt */
        bool taken = !bql_locked();

        if (taken) {
            bql_lock();
        }
        qemu_set_irq(qdev_get_gpio_in(s->cmep, MAIKA_IRQ_ARM2CRY0 + n), 1);
        if (taken) {
            bql_unlock();
        }
    }
}

static void psp2_maika_arm2cry_ack(Psp2Maika *s, unsigned n)
{
    if (s->cmep) {
        bool taken = !bql_locked();

        if (taken) {
            bql_lock();
        }
        qemu_set_irq(qdev_get_gpio_in(s->cmep, MAIKA_IRQ_ARM2CRY0 + n), 0);
        if (taken) {
            bql_unlock();
        }
    }
}

/* The Cmep writing cry2arm[n] is what tells the ARM a request finished. */

static void psp2_maika_cry2arm(Psp2Maika *s, unsigned n)
{
    if (s->cry2arm_irq[n]) {
        bool taken = !bql_locked();
        if (taken) {
            bql_lock();
        }
        qemu_set_irq(s->cry2arm_irq[n], 1);
        if (taken) {
            bql_unlock();
        }
    }
}

static void psp2_maika_cry2arm_ack(Psp2Maika *s, unsigned n)
{
    if (s->cry2arm_irq[n]) {
        bool taken = !bql_locked();

        if (taken) {
            bql_lock();
        }
        qemu_set_irq(s->cry2arm_irq[n], 0);
        if (taken) {
            bql_unlock();
        }
    }
}

static void psp2_maika_set_cmep_reset(Psp2Maika *s, bool assert_reset)
{
    if (!s->cmep || assert_reset == !s->cmep_released) {
        return;
    }
    s->cmep_released = !assert_reset;
    qemu_log_mask(LOG_UNIMP, "psp2.maika: Cmep %s\n",
                  assert_reset ? "held in reset" : "released");
    psp2_cmep_set_reset(s->cmep, assert_reset);
}

/* ------------------------------------------------------------------ */

static uint64_t psp2_maika_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2MaikaPort *port = opaque;
    Psp2Maika *s = port->s;
    unsigned dev = addr / MAIKA_DEV_SIZE;
    hwaddr off = addr % MAIKA_DEV_SIZE;
    uint32_t v = 0;

    switch (dev) {
    case 0:     /* mailbox */
        v = s->mailbox[off / 4];
        break;

    case 1:     /* reset controller */
        if (off == MAIKA_RST_SBOOT) {
            /*
             * crySboot: bit 31 says the Cmep is alive, the low bits are the
             * boot straps: 0x80000005 on the console.
             */
            v = (s->cmep && psp2_cmep_is_running(s->cmep)
                 ? 0x80000000u : 0) | 5;
        } else if (off / 4 < ARRAY_SIZE(s->reset)) {
            v = s->reset[off / 4];
        }
        break;

    case 2:     /* aio */
        if (off / 4 < ARRAY_SIZE(s->aio)) {
            v = s->aio[off / 4];
        }
        break;

    case 3:     /* keyring controller */
        if (off == MAIKA_KR_RESP) {
            /*
             * The response register: zero after a successful set_prot, and the
             * protection word after a get_prot request has been written to
             * +0x28.  secure_kernel asks for slots 0x500 and 0x501 this way.
             */
            v = s->kr_resp;
        } else if (off / 4 < ARRAY_SIZE(s->kr_ctrl)) {
            v = s->kr_ctrl[off / 4];
        }
        break;

    case 4:     /* bignum, mirrored every 0x1000 bytes */
        off &= 0xfff;
        if (off < 0x800) {
            v = s->bignum[off / 4];
        } else if (off == 0x804) {
            v = s->bignum_status;
        }
        break;

    case 5:     /* bigmac */
        if ((off % MAIKA_BM_CH_SIZE) == MAIKA_BM_RNG && off < 0x100) {
            /*
             * The RNG register.  secure_kernel reads channel 0's at boot to
             * seed its trace flag, so it has to return something.
             */
            qemu_guest_getrandom_nofail(&v, sizeof(v));
        } else if (off / 4 < ARRAY_SIZE(s->bigmac)) {
            v = s->bigmac[off / 4];
        }
        break;

    case 6: {   /* direct aperture for key slots 0x400 and above */
        unsigned slot = MAIKA_KR_APERTURE_FIRST_SLOT +
                        off / MAIKA_KR_SLOT_SIZE;
        unsigned byte = off % MAIKA_KR_SLOT_SIZE;

        /* SLSK slots are populated by First Loader, which is not available
         * with a dumped firmware set.  Trace their use, but never disclose
         * their contents: the selected slot establishes where the live
         * verifier expects its root, irrespective of the root's value. */
        if (slot < MAIKA_KR_SLOTS) {
            for (unsigned i = 0; i < size; i++) {
                v |= (uint32_t)s->keyring[slot][byte + i] << (8 * i);
            }
        }
        break;
    }

    case 7:     /* emmc crypto */
        if (off / 4 < ARRAY_SIZE(s->emmc)) {
            v = s->emmc[off / 4];
        }
        break;

    case 0xc:   /* sxbar: everything is permitted */
        v = 0x02000200;
        break;

    default:
        qemu_log_mask(LOG_UNIMP, "psp2.maika: read from unmodelled 0x%08x\n",
                      (uint32_t)(MAIKA_BASE + addr));
        break;
    }

    /*
     * The mailbox is polled millions of times a second while a request is
     * outstanding, so only log it when the value moves.
     */
    if (dev != 0 || v != port->last_mailbox[off / 4]) {
        qemu_log_mask(LOG_UNIMP, "psp2.maika: %sread  e%03x+0x%03" HWADDR_PRIx
                      " = 0x%08x\n", port->from_cmep ? "cmep " : "arm  ", dev, off, v);
        if (dev == 0) {
            port->last_mailbox[off / 4] = v;
        }
    }
    return v;
}

/* A mailbox write; see psp2_maika_write() for the locking. */
static void psp2_maika_mailbox_write(Psp2Maika *s, Psp2MaikaPort *port, hwaddr off,
                                     uint32_t v)
{
    /* Cry2Arm is acknowledged by the ARM writing the value it consumed
     * back to the same status register.  The hardware then presents zero
     * until Cmep posts another message. */
    if (!port->from_cmep && off < MAIKA_ARM2CRY &&
        v == s->mailbox[off / 4]) {
        v = 0;
        psp2_maika_cry2arm_ack(s, off / 4);
    }
    /* secure_kernel clears Arm2Cry with all ones; kprx_auth_sm echoes
     * the consumed request. Both clear the receiving mailbox. */
    if (port->from_cmep && off >= MAIKA_ARM2CRY &&
        off < MAIKA_ARM2CRY + 0x10 &&
        (v == UINT32_MAX || v == s->mailbox[off / 4])) {
        v = 0;
        psp2_maika_arm2cry_ack(s, (off - MAIKA_ARM2CRY) / 4);
    }
    /* The ARM may stage an aligned buffer address and then write 1 to
     * atomically set the valid bit.  This is the exact sequence used by
     * SceSblSmsched during command-buffer setup. */
    if (!port->from_cmep && off >= MAIKA_ARM2CRY &&
        off < MAIKA_ARM2CRY + 0x10 && v == 1 &&
        (s->mailbox[off / 4] & ~3u)) {
        v |= s->mailbox[off / 4] & ~3u;
    }
    s->mailbox[off / 4] = v;
    /* keep the inverted copies the hardware maintains */
    if (off < 0x30) {
        s->mailbox[(0x40 + off) / 4] = ~v;
    }
    /* the Cmep writing arm2cry, or the ARM writing cry2arm, rings nothing */
    if (off >= MAIKA_ARM2CRY && off < MAIKA_ARM2CRY + 0x10 &&
        !port->from_cmep && (v & 1)) {
        psp2_maika_arm2cry(s, (off - MAIKA_ARM2CRY) / 4);
    } else if (off < MAIKA_ARM2CRY && port->from_cmep) {
        psp2_maika_cry2arm(s, off / 4);
        if (s->arm_notify) {
            s->arm_notify(s->arm_notify_opaque, off / 4, v);
        }
    }
}

static void psp2_maika_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2MaikaPort *port = opaque;
    Psp2Maika *s = port->s;
    unsigned dev = addr / MAIKA_DEV_SIZE;
    hwaddr off = addr % MAIKA_DEV_SIZE;
    uint32_t v = value;

    /* Secure-module calls pass a physical request buffer through Arm2Cry1.
     * This opt-in dump makes the service command visible while leaving the
     * normal mailbox path untouched. */

    if (port->from_cmep && s->cmep) {
        qemu_log_mask(LOG_UNIMP, "psp2.maika: cmep write e%03x+0x%03"
                      HWADDR_PRIx " = 0x%08x pc=%08x\n",
                      dev, off, v, psp2_cmep_pc(s->cmep));
    } else {
        qemu_log_mask(LOG_UNIMP, "psp2.maika: arm  write e%03x+0x%03"
                      HWADDR_PRIx " = 0x%08x\n", dev, off, v);
    }

    if (dev == 2 && off == MAIKA_AIO_CTRL0) {
    }
    switch (dev) {
    case 0: {   /* mailbox */
        /*
         * A doorbell's value and its interrupt change together, as on the
         * hardware, where the line follows the register.  The region is lockless,
         * so without this the Cmep, polling Arm2Cry0 for its first request, could
         * consume and clear a request between the ARM's store and its raise; the
         * raise then landed on an empty mailbox as a stale interrupt, which
         * secure_kernel takes at its `ei` (0x800492), rejects with 0x802a, and
         * then waits with interrupts off for an ack nobody sends.
         */
        bool doorbell = off < MAIKA_ARM2CRY + 0x10;
        bool taken = doorbell && !bql_locked();

        if (taken) {
            bql_lock();
        }
        psp2_maika_mailbox_write(s, port, off, v);
        if (taken) {
            bql_unlock();
        }
        return;
    }

    case 1:     /* reset controller */
        if (off / 4 < ARRAY_SIZE(s->reset)) {
            s->reset[off / 4] = v;
        }
        if (off == MAIKA_RST_F00D) {
            psp2_maika_set_cmep_reset(s, (v & 1) != 0);
        } else if (off == MAIKA_RST_CYCLE) {
            psp2_maika_set_cmep_reset(s, true);
            psp2_maika_set_cmep_reset(s, false);
        }
        return;

    case 2:     /* aio */
        if (off / 4 < ARRAY_SIZE(s->aio)) {
            s->aio[off / 4] = v;
        }
        return;

    case 3:     /* keyring controller */
        if (off / 4 < ARRAY_SIZE(s->kr_ctrl)) {
            s->kr_ctrl[off / 4] = v;
        }
        if (off == MAIKA_KR_GET_PROT) {
            s->kr_resp = (v & 0xffff) < MAIKA_KR_SLOTS
                         ? s->keyring_prot[v & 0xffff] : 0;
            return;
        }
        if (off == MAIKA_KR_SLOT) {
            /*
             * Writing the slot number commits the 0x20 bytes staged in data[].
             * secure_kernel's set_key at 0x801a96 is
             *
             *     extuh $1                       ; slot &= 0xffff
             *     [0xE0030000 .. 0x1c] = buf[]
             *     [0xE0030020] = $1              ; <- this, and then it returns
             *
             * with no store to +0x24 anywhere in it, so +0x20 is the commit and
             * set_prot is an independent operation.  Callers that only want the
             * key - slots 0x516/0x517/0x519 at 0x801ca2..0x801cb8, and slot
             * 0x516 again at 0x800c6e - never touch +0x24 at all.
             */
            unsigned slot = v & 0xffff;
            if (slot < MAIKA_KR_SLOTS) {
                for (unsigned i = 0; i < MAIKA_KR_SLOT_SIZE / 4; i++) {
                    uint32_t w = cpu_to_le32(s->kr_ctrl[i]);
                    memcpy(&s->keyring[slot][i * 4], &w, 4);
                }
            }
            return;
        }
        if (off == MAIKA_KR_SET_PROT) {
            /*
             * (prot << 16) | slot, from set_prot at 0x801b0a:
             *
             *     movh $3,0xffff ; and $2,$3 ; extuh $1 ; or $2,$1
             *     [0xE0030024] = $2
             *
             * Protection only - the key ring contents are not touched.
             *
             * psp2ref calls this register clear_flags.  The high half is the
             * mask of mutable protection bits to clear; the low half selects
             * the slot.  Fixed low protection bits are therefore preserved.
             */
            unsigned slot = v & 0xffff;
            s->kr_resp = 0;
            if (slot < MAIKA_KR_SLOTS) {
                s->keyring_prot[slot] &= ~(v & 0xffff0000u);
            }
        }
        return;

    case 4:     /* bignum, mirrored every 0x1000 bytes */
        off &= 0xfff;
        if (off < 0x800) {
            s->bignum[off / 4] = v;
        } else if (off == 0x800) {
            s->bignum_cmd = v;
            s->bignum_status = 0x04000000;
        } else if (off == 0x808) {
            psp2_maika_bignum_powmod(s, v);
        }
        return;

    case 5:     /* bigmac */
        if (off / 4 < ARRAY_SIZE(s->bigmac)) {
            s->bigmac[off / 4] = v;
        }
        if ((off % MAIKA_BM_CH_SIZE) == MAIKA_BM_TRIGGER && off < 0x100) {
            /*
             * A crypto job.  The command word is the same one psp2-dmac.c
             * already decodes (psp2ref hardware/crypto.h lists the same
             * function numbers and flags), so this is where the two should
             * meet; nothing in the boot triggers it yet.
             */
            qemu_log_mask(LOG_UNIMP, "psp2.maika: bigmac ch%u trigger, "
                          "src 0x%08x dst 0x%08x sz 0x%x func 0x%08x\n",
                          (unsigned)(off / MAIKA_BM_CH_SIZE),
                          s->bigmac[(off & ~0x7f) / 4], s->bigmac[((off & ~0x7f) + 4) / 4],
                          s->bigmac[((off & ~0x7f) + 8) / 4],
                          s->bigmac[((off & ~0x7f) + 0xc) / 4]);
            unsigned channel = off / MAIKA_BM_CH_SIZE;
            unsigned status = (off - MAIKA_BM_TRIGGER + MAIKA_BM_STATUS) / 4;

            /* COPY and SET complete synchronously in the model.  Hardware's
             * result bit is busy while set; Sony polls it until it clears. */
            if (!psp2_maika_bigmac_transfer(s, channel)) {
                qemu_log_mask(LOG_UNIMP,
                              "psp2.maika: unsupported/failed bigmac command "
                              "0x%08x\n",
                              s->bigmac[(off & ~0x7f) / 4 + MAIKA_BM_CMD / 4]);
            }
            s->bigmac[status] = 0;
        }
        return;

    case 6: {   /* direct aperture for key slots 0x400 and above */
        unsigned slot = MAIKA_KR_APERTURE_FIRST_SLOT +
                        off / MAIKA_KR_SLOT_SIZE;
        unsigned byte = off % MAIKA_KR_SLOT_SIZE;
        uint32_t w = cpu_to_le32(v);
        if (slot < MAIKA_KR_SLOTS) {
            memcpy(&s->keyring[slot][byte], &w, size);
        }
        return;
    }

    case 7:     /* emmc crypto */
        if (off / 4 < ARRAY_SIZE(s->emmc)) {
            s->emmc[off / 4] = v;
        }
        return;

    default:
        return;
    }
}

static bool psp2_maika_accepts(void *opaque, hwaddr addr, unsigned size,
                              bool is_write, MemTxAttrs attrs)
{
    /* The direct keyring aperture is byte-addressable; control registers are
     * word registers. Secure modules assemble keyring words with four LBs. */
    return size == 4 || (addr >> 16) == 6;
}

static const MemoryRegionOps psp2_maika_ops = {
    .read = psp2_maika_read,
    .write = psp2_maika_write,
    .valid = { .min_access_size = 1, .max_access_size = 8,
               .accepts = psp2_maika_accepts },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static void psp2_maika_add_port(Psp2MaikaPort *port, Psp2Maika *s, bool from_cmep,
                                MemoryRegion *into, const char *name)
{
    port->s = s;
    port->from_cmep = from_cmep;
    memory_region_init_io(&port->iomem, NULL, &psp2_maika_ops, port, name, MAIKA_SIZE);
    /*
     * The Cmep polls the mailbox for as long as a request is outstanding - tens
     * of millions of reads a second - so these registers must not take the big
     * lock on every access, or the MeP thread starves the ARM cores.  The
     * handlers take it themselves for the two operations that need it.
     */
    memory_region_enable_lockless_io(&port->iomem);
    memory_region_add_subregion_overlap(into, MAIKA_BASE, &port->iomem, 1);
}

/* The per-port last_mailbox copies only throttle logging and are not state. */
static int psp2_maika_post_load(void *opaque, int version_id)
{
    Psp2Maika *s = opaque;

    /* A Bigmac hash command completes in a few guest instructions.  Its host
     * crypto object is not migratable, so discard an interrupted sequence. */
    for (unsigned i = 0; i < ARRAY_SIZE(s->bigmac_hmac); i++) {
        qcrypto_hmac_free(s->bigmac_hmac[i]);
        s->bigmac_hmac[i] = NULL;
    }

    if (version_id < 2) {
        for (unsigned i = 0; i < MAIKA_KR_SLOTS; i++) {
            s->keyring_prot[i] = s->keyring_prot_legacy[i];
        }
    }
    return 0;
}

static const VMStateDescription vmstate_psp2_maika = {
    .name = "psp2.maika",
    .version_id = 4,
    .minimum_version_id = 1,
    .post_load = psp2_maika_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(mailbox, Psp2Maika, MAIKA_DEV_SIZE / 4),
        VMSTATE_UINT32_ARRAY(reset, Psp2Maika, 8),
        VMSTATE_UINT32_ARRAY(aio, Psp2Maika, 0x140 / 4),
        VMSTATE_UINT32_ARRAY(kr_ctrl, Psp2Maika, 0x30 / 4),
        VMSTATE_UINT32_ARRAY_V(bignum, Psp2Maika, 0x800 / 4, 3),
        VMSTATE_UINT32_V(bignum_status, Psp2Maika, 3),
        VMSTATE_UINT32_V(bignum_cmd, Psp2Maika, 3),
        VMSTATE_BOOL_V(allow_fake_kernel_self, Psp2Maika, 4),
        VMSTATE_BOOL_V(fake_kernel_self_session, Psp2Maika, 4),
        VMSTATE_UINT32_ARRAY(bigmac, Psp2Maika, 0x400 / 4),
        VMSTATE_UINT8_2DARRAY(keyring, Psp2Maika, MAIKA_KR_SLOTS, MAIKA_KR_SLOT_SIZE),
        VMSTATE_UINT16_ARRAY_V(keyring_prot_legacy, Psp2Maika,
                               MAIKA_KR_SLOTS, 1),
        VMSTATE_UINT32_ARRAY_V(keyring_prot, Psp2Maika,
                               MAIKA_KR_SLOTS, 2),
        VMSTATE_UINT32_ARRAY(emmc, Psp2Maika, 8),
        VMSTATE_BOOL(cmep_released, Psp2Maika),
        VMSTATE_UINT32(kr_resp, Psp2Maika),
        VMSTATE_END_OF_LIST()
    }
};

Psp2Maika *psp2_add_maika(MemoryRegion *sysmem, qemu_irq *pic,
                          DeviceState *cmep)
{
    Psp2Maika *s = g_new0(Psp2Maika, 1);
    MemoryRegion *cmep_mem = cmep ? psp2_cmep_container(cmep) : NULL;


    s->cmep = cmep;
    for (unsigned i = 0; i < ARRAY_SIZE(s->cry2arm_irq); i++) {
        s->cry2arm_irq[i] = PSP2_IRQ(pic, 200 + i);
    }
    vmstate_register(NULL, 0, &vmstate_psp2_maika, s);
    psp2_maika_add_port(&s->arm_port, s, false, sysmem, "psp2.maika");
    if (cmep_mem) {
        /*
         * The Cmep's own view, at higher priority than the alias of system
         * memory in its container, so writes from that side can be told apart
         * from the ARM's.
         */
        psp2_maika_add_port(&s->cmep_port, s, true, cmep_mem, "psp2.maika.cmep");
    }
    return s;
}

void psp2_maika_set_arm_notify(Psp2Maika *s,
                               Psp2MaikaCry2ArmNotify notify,
                               void *opaque)
{
    s->arm_notify = notify;
    s->arm_notify_opaque = opaque;
}

void psp2_maika_arm_write(Psp2Maika *s, hwaddr mailbox_offset,
                          uint32_t value)
{
    g_assert(mailbox_offset < MAIKA_DEV_SIZE && !(mailbox_offset & 3));
    psp2_maika_write(&s->arm_port, mailbox_offset, value, 4);
}

void psp2_maika_apply_first_loader_handoff(Psp2Maika *s,
                                            uint16_t device_type,
                                            const uint8_t *qa_flags,
                                            uint32_t ram_size,
                                            uint32_t system_version)
{
    const uint32_t high_security_slots = 0x1cffee;
    const uint32_t boot_configuration = cpu_to_le32(4);
    const uint32_t secure_system_version = cpu_to_le32(system_version);
    const uint32_t dram_size = cpu_to_le32(ram_size);

    /*
     * The injected secure_kernel.bin normally inherits these key slots from
     * First Loader in the on-chip boot ROM.  That ROM is unavailable.  Its
     * postcondition is observable: secure_kernel verifies slot 0x501 as
     * 0x10000007 and each selected slot through 0x515 as 0x18000003 before
     * accepting the scheduler mailbox. Preserve the hardware register
     * semantics and supply the missing earlier boot stage's state here.
     *
     * Slot 0x501 also contains a non-secret boot configuration word whose
     * observable masked value must be 4, while slot 0x50e identifies the
     * secure-system version (the booted firmware's: 3.60's secure_kernel
     * answers the scheduler 0x802f under 3.65's). Slot 0x509 carries the device type as a big-endian
     * halfword at byte 4; secure_kernel classifies it before accepting a secure
     * module. Byte 6 holds the product sub code, which the SKBL copies into the PS code
     * that ksceSblAimgrIsGenuineDolce reads. The remaining key material is deliberately not fabricated.
     */
    memcpy(&s->keyring[0x501][0], &boot_configuration,
           sizeof(boot_configuration));
    memcpy(&s->keyring[0x50e][0], &secure_system_version,
           sizeof(secure_system_version));
    s->keyring[0x509][4] = device_type >> 8;
    s->keyring[0x509][5] = device_type;
    stw_be_p(&s->keyring[0x509][6], psp2_product_sub_code());
    /* E0062260: ARM DRAM range limit, also recorded in the hardware keyring
     * dump. kprx_auth_sm validates mailbox buffers against this size. */
    memcpy(&s->keyring[0x513][0], &dram_size, sizeof(dram_size));
    /* Slot 0x50A: the QA flags Second Loader derives from the Qaf token (psp2-qaf.c). */
    memcpy(&s->keyring[0x50a][0], qa_flags, PSP2_QA_FLAGS_SIZE);
    s->allow_fake_kernel_self = (qa_flags[0xd] & 1) != 0;
    if (psp2_secure_nvs_keys_set) {
        memcpy(s->keyring[0x502], psp2_secure_nvs_keys[0], PSP2_SECURE_NVS_KEY_SIZE);
        memcpy(s->keyring[0x503], psp2_secure_nvs_keys[1], PSP2_SECURE_NVS_KEY_SIZE);
        memcpy(s->keyring[0x511], psp2_ernie_session_key, sizeof(psp2_ernie_session_key));
    }
    for (unsigned bit = 0; bit < 21; bit++) {
        s->keyring_prot[0x501 + bit] =
            high_security_slots & (1u << bit) ? 0x18000003 : 0x10000007;
    }
}
