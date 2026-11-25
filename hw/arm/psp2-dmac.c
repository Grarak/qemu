/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") machine: the DMA controllers
 */


#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "chardev/char-fe.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/arm/machines-qom.h"
#include "hw/cpu/a9mpcore.h"
#include "hw/misc/unimp.h"
#include "hw/sd/sd.h"
#include "hw/sd/sdhci.h"
#include "system/blockdev.h"
#include "system/reset.h"
#include "system/system.h"
#include "qemu/timer.h"
#include "qemu/guest-random.h"
#include "system/memory.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "target/arm/cpu-qom.h"
#include "crypto/aes.h"
#include "crypto/cipher.h"
#include "crypto/hash.h"
#include "crypto/hmac.h"
#include "psp2.h"
#include "trace.h"

/* --------------------------------------------------------------------------------------
 * DMA controllers (register, tag and command layout from the PS Vita developer wiki, "DMAC",
 * and SceDmacmgr and SceSblSsMgr, which drive them). One model covers all of them: they differ only in the number of
 * channels, the interrupt grouping and whether the crypto commands work.
 *
 *   DMAC0 0xE3000000 IRQ 0x70/0x71   DMAC1 0xE3010000 IRQ 0x72/0x73  (LPDDR2 copies)
 *   DMAC2 0xE5000000 IRQ 0x74/0x75   DMAC3 0xE5010000 IRQ 0x76/0x77  (CDRAM copies)
 *   DMAC4 0xE0400000 IRQ 0x78..0x7B  (16 channels, one interrupt per group of four)
 *   DMAC5 0xE0410000 IRQ 0x7C/0x7D   (crypto, hashing, RNG; key ring at 0xE04E0000)
 *   DMAC6 0xE50C0000 IRQ 0x7E/0x7F   (development units; debug SDIO DMA)
 *
 * Channel registers, 0x80 bytes each: +0x00 src, +0x04 dst (or key ring slot when the command
 * has KEYRING_DST), +0x08 len, +0x0c command, +0x10 source key ring slot, +0x14 IV or SHA
 * context, +0x18 block size, +0x1c control (write 1 to start a one-shot transfer, 0 to cancel),
 * +0x20 chain start (physical address of the first DMA tag), +0x24 status (bit 0 busy, bit 1
 * aborted, error bits above), +0x28 interrupt status (bit 0 complete, bit 1 error; write the
 * value back to clear), +0x2c/+0x30 coherency masks, +0x34 the fill value of the SET command,
 * +0x3c the current TRNG output, +0x40..+0x48 the parameters of a failed operation, +0x4c the
 * DMA tag being executed. DMAC5 also has the two external key registers, 0x40 bytes each at
 * +0x200 (channel 0) and +0x280 (channel 1).
 *
 * A DMA tag is {src, dst, len, cmd, src key ring slot, IV, block size, next tag}, the chain
 * ending with next tag 0xFFFFFFFF.
 *
 * SceKernelDmacMgr's interrupt handler walks its own list of tags comparing each tag's physical
 * address against +0x4c to find how far the chain got, so that register must name the last tag
 * executed or the handler runs off the end of the list.
 *
 * The commands are done for real: AES-ECB/CBC/CTR through QEMU's own AES,
 * DES/3DES-ECB/CBC through qcrypto, and SHA-1/224/256 plus their HMACs
 * through qcrypto. What cannot be real is the key
 * material: the key ring at 0xE04E0000 is loaded by the secure world from keys derived in
 * hardware, and neither the eFuses nor the F00D firmware are in the dump. Keys the guest puts
 * in a slot (or in the external key register) itself work exactly; a slot the secure boot chain
 * would have filled is zero here, so the result is a well-formed cipher under the wrong key.
 */
#define PSP2_DMAC_CH_SIZE       0x80
#define PSP2_DMAC_MAX_CHAN      16
#define PSP2_DMAC_TAG_END       0xffffffffu
#define PSP2_DMAC_CMD_OP        0x7fu
#define PSP2_DMAC_CMD_EXT_KEY   0x80u
#define PSP2_DMAC_CMD_KEYSIZE   0x300u
#define PSP2_DMAC_CMD_HASHMODE  0xc00u
#define PSP2_DMAC_CMD_INTR      0x1000u
#define PSP2_DMAC_CMD_KEYRING_DST 0x10000000u
#define PSP2_DMAC_OP_COPY       0x00
#define PSP2_DMAC_OP_RNG        0x04
#define PSP2_DMAC_OP_SET        0x0c
#define PSP2_DMAC_STAT_BUSY     1
#define PSP2_DMAC_STAT_COMPLETE 1
#define PSP2_DMAC_STAT_ERROR    2
#define PSP2_DMAC_STAT_ILLEGAL  0x00040000
#define PSP2_DMAC5_KR_BASE      0xE04E0000
#define PSP2_DMAC5_KR_SLOTS     32
#define PSP2_DMAC5_KR_SLOT_SIZE 0x20
#define PSP2_DMAC5_EXTKEY(ch)   (0x200 + (ch) * 0x80)
#define PSP2_DMAC_BUSY_NS       (10 * SCALE_US)
/* Guards a looping chain only: SceDisplay's frame capture (ksceDisplayCaptureFrameBufDMAC)
 * is one tag per scanline, 544 for a 960x544 frame, and the driver's ISR treats a chain that
 * stops before its end tag as still running. */
#define PSP2_DMAC_MAX_HOPS      0x10000

/* DMAC4/6 put the source and destination modulo selectors in the top byte of
 * len.  The low 24 bits are the transfer count; selector 1..6 means a
 * 1/2/4/8/16/64-byte address window. */
static uint32_t psp2_dmac_mod_size(uint32_t selector)
{
    static const uint32_t sizes[] = { 0, 1, 2, 4, 8, 16, 64 };

    return selector < ARRAY_SIZE(sizes) && selector ? sizes[selector] :
           (selector ? 64 : 0);
}

static hwaddr psp2_dmac_mod_addr(hwaddr base, uint32_t off, uint32_t size)
{
    return size ? ((base & ~(hwaddr)(size - 1)) | ((base + off) & (size - 1)))
                : base + off;
}

typedef struct Psp2Dmac Psp2Dmac;

typedef struct Psp2DmacChan {
    Psp2Dmac *dmac;
    int index;
    QEMUTimer *done;
    uint32_t regs[PSP2_DMAC_CH_SIZE / 4];
    uint32_t intr_status;
    bool busy;
    bool want_irq;
    bool audio_pending;
    bool audio_servicing;
    bool streamed;
    bool chaining;
    uint32_t chain_ref;
    uint32_t chain_hops;
    uint32_t audio_src;
    uint32_t audio_dst;
    uint32_t audio_length;
    uint32_t audio_offset;
    uint32_t audio_rate;
    uint64_t audio_phase;
    int64_t audio_last_ns;
    QCryptoHash *hash;          /* between a HASH_INIT and its HASH_RESULT */
} Psp2DmacChan;

struct Psp2Dmac {
    MemoryRegion iomem;
    const char *name;
    int nchan;
    int chan_per_irq;
    bool crypto;
    qemu_irq irq[4];
    Psp2DmacChan ch[PSP2_DMAC_MAX_CHAN];
    uint32_t misc[0x1000 / 4];      /* gates, bus error registers, external keys */
};

static Psp2Dmac *psp2_dmacs[7];
static void psp2_dmac_audio_tick(Psp2DmacChan *channel);
static void psp2_dmac_run_chain(Psp2DmacChan *channel, uint32_t ref);

/*
 * The key for this command: either the external key register of the channel or a key ring slot.
 * Bits 8..9 of the command give the length (64, 128, 192 or 256 bits).
 */
static size_t psp2_dmac_key(Psp2DmacChan *c, uint32_t cmd, uint32_t slot, uint8_t *key)
{
    size_t len = 8 + 8 * ((cmd & PSP2_DMAC_CMD_KEYSIZE) >> 8);

    memset(key, 0, 32);
    if (cmd & PSP2_DMAC_CMD_EXT_KEY) {
        memcpy(key, &c->dmac->misc[PSP2_DMAC5_EXTKEY(c->index) / 4], len);
    } else if (slot < PSP2_DMAC5_KR_SLOTS) {
        address_space_read(&address_space_memory,
                           PSP2_DMAC5_KR_BASE + slot * PSP2_DMAC5_KR_SLOT_SIZE,
                           MEMTXATTRS_UNSPECIFIED, key, len);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: ch%d key ring slot %u out of range\n",
                      c->dmac->name, c->index, slot);
    }
    return len;
}

static void psp2_dmac_store(Psp2DmacChan *c, uint32_t cmd, uint32_t dst,
                            const void *buf, size_t len)
{
    hwaddr pa = dst;

    if (cmd & PSP2_DMAC_CMD_KEYRING_DST) {
        if (dst >= PSP2_DMAC5_KR_SLOTS) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: ch%d key ring slot %u out of range\n",
                          c->dmac->name, c->index, dst);
            return;
        }
        pa = PSP2_DMAC5_KR_BASE + dst * PSP2_DMAC5_KR_SLOT_SIZE;
        len = MIN(len, PSP2_DMAC5_KR_SLOT_SIZE);
    }
    address_space_write(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, buf, len);
}

static void psp2_dmac_ctr_inc(uint8_t *ctr)
{
    int i;

    for (i = 15; i >= 0; i--) {
        if (++ctr[i]) {
            break;
        }
    }
}

/*
 * One DES block, in place. QEMU has no DES of its own any more (crypto/desrfb.c was removed and
 * only its header is left behind), so DES goes through qcrypto_cipher, which needs a crypto
 * backend in the build and returns false when there is none.
 */
static bool psp2_dmac_des_block(QCryptoCipher *des, bool decrypt, uint8_t *p)
{
    uint8_t out[8];

    if (decrypt ? qcrypto_cipher_decrypt(des, p, out, sizeof(out), NULL)
                : qcrypto_cipher_encrypt(des, p, out, sizeof(out), NULL)) {
        return false;
    }
    memcpy(p, out, sizeof(out));
    return true;
}

/* AES and DES, in the mode selected by bits 3..4 of the command. Returns false if unsupported. */
static bool psp2_dmac_cipher(Psp2DmacChan *c, uint32_t op, uint32_t cmd, uint32_t keyslot,
                             uint32_t ivpa, uint8_t *buf, uint32_t len)
{
    bool is_des = (op & 0x40) != 0, decrypt = (op & 2) != 0;
    int mode = (op >> 3) & 3;               /* 0 ECB, 1 CBC, 2 CTR */
    uint8_t key[32], iv[16] = { 0 }, prev[16];
    size_t klen = psp2_dmac_key(c, cmd, keyslot, key);
    size_t blk = is_des ? 8 : 16;
    g_autoptr(QCryptoCipher) des = NULL;
    AES_KEY aes;
    uint32_t off;

    if (mode > 2 || (mode == 2 && is_des) || (len % blk) != 0) {
        return false;
    }
    if (!is_des && klen < 16) {              /* AES takes 128, 192 or 256 bits */
        return false;
    }
    if (mode != 0 && ivpa) {
        address_space_read(&address_space_memory, ivpa, MEMTXATTRS_UNSPECIFIED, iv, blk);
    }
    if (is_des) {
        QCryptoCipherAlgo algorithm = QCRYPTO_CIPHER_ALGO_DES;
        size_t cipher_key_len = 8;

        if (klen == 16) {
            memcpy(key + 16, key, 8);
            algorithm = QCRYPTO_CIPHER_ALGO_3DES;
            cipher_key_len = 24;
        } else if (klen == 24) {
            algorithm = QCRYPTO_CIPHER_ALGO_3DES;
            cipher_key_len = 24;
        } else if (klen != 8) {
            return false;
        }
        des = qcrypto_cipher_new(algorithm, QCRYPTO_CIPHER_MODE_ECB,
                                 key, cipher_key_len, NULL);
        if (!des) {
            return false;
        }
    } else if (decrypt && mode != 2) {
        AES_set_decrypt_key(key, klen * 8, &aes);
    } else {
        AES_set_encrypt_key(key, klen * 8, &aes);
    }

    for (off = 0; off < len; off += blk) {
        uint8_t *p = buf + off;
        size_t i;

        switch (mode) {
        case 2:                                     /* CTR: encrypt the counter, XOR */
            {
                uint8_t pad[16];
                AES_encrypt(iv, pad, &aes);
                psp2_dmac_ctr_inc(iv);
                for (i = 0; i < blk; i++) {
                    p[i] ^= pad[i];
                }
            }
            break;
        case 1:                                     /* CBC */
            if (decrypt) {
                memcpy(prev, p, blk);
                if (is_des) {
                    if (!psp2_dmac_des_block(des, true, p)) {
                        return false;
                    }
                } else {
                    AES_decrypt(p, p, &aes);
                }
                for (i = 0; i < blk; i++) {
                    p[i] ^= iv[i];
                }
                memcpy(iv, prev, blk);
                break;
            }
            for (i = 0; i < blk; i++) {
                p[i] ^= iv[i];
            }
            /* fall through */
        default:                                    /* ECB */
            if (is_des) {
                if (!psp2_dmac_des_block(des, decrypt, p)) {
                    return false;
                }
            } else if (decrypt) {
                AES_decrypt(p, p, &aes);
            } else {
                AES_encrypt(p, p, &aes);
            }
            if (mode == 1) {
                memcpy(iv, p, blk);
            }
            break;
        }
    }
    if (mode != 0 && ivpa) {
        address_space_write(&address_space_memory, ivpa, MEMTXATTRS_UNSPECIFIED, iv, blk);
    }
    return true;
}

/*
 * SHA-1/224/256 and their HMACs. Bits 10..11 of the command pick digest (one shot), init,
 * update or result. One-shot digests go to dst; stateful operations use the context pointer.
 */
static bool psp2_dmac_hash(Psp2DmacChan *c, uint32_t op, uint32_t cmd, uint32_t keyslot,
                           uint32_t dst, uint32_t ctx, const uint8_t *buf, uint32_t len)
{
    static const QCryptoHashAlgo algs[4] = {
        QCRYPTO_HASH_ALGO_SHA1, QCRYPTO_HASH_ALGO_SHA224,
        QCRYPTO_HASH_ALGO_SHA256, QCRYPTO_HASH_ALGO_SHA1,
    };
    QCryptoHashAlgo alg = algs[(op >> 3) & 3];
    uint32_t mode = cmd & PSP2_DMAC_CMD_HASHMODE;
    uint8_t *digest = NULL;
    size_t dlen = 0;
    bool ok = false;

    if (op & 0x20) {                                /* HMAC: always one shot */
        uint8_t key[32];
        size_t klen = psp2_dmac_key(c, cmd, keyslot, key);
        QCryptoHmac *hmac;

        if (!qcrypto_hmac_supports(alg)) {
            return false;
        }
        hmac = qcrypto_hmac_new(alg, key, klen, NULL);
        if (!hmac) {
            return false;
        }
        ok = qcrypto_hmac_bytes(hmac, buf, len, &digest, &dlen, NULL) == 0;
        qcrypto_hmac_free(hmac);
    } else if (mode == 0x000) {                     /* digest */
        if (!qcrypto_hash_supports(alg)) {
            return false;
        }
        ok = qcrypto_hash_bytes(alg, buf, len, &digest, &dlen, NULL) == 0;
    } else {
        if (mode == 0x400 || !c->hash) {            /* init (or update without one) */
            qcrypto_hash_free(c->hash);
            c->hash = qcrypto_hash_new(alg, NULL);
            if (!c->hash) {
                return false;
            }
        }
        if (len && qcrypto_hash_update(c->hash, buf, len, NULL) < 0) {
            return false;
        }
        if (mode != 0x800) {                        /* not the final block yet */
            return true;
        }
        ok = qcrypto_hash_finalize_bytes(c->hash, &digest, &dlen, NULL) == 0;
        qcrypto_hash_free(c->hash);
        c->hash = NULL;
    }
    if (ok && (mode == 0 ? dst : ctx)) {
        address_space_write(&address_space_memory, mode == 0 ? dst : ctx,
                            MEMTXATTRS_UNSPECIFIED, digest, dlen);
    }
    g_free(digest);
    return ok;
}

/*
 * DMAC4's four gates.  Each gate g has a summary at +0x900 + g * 8 and a
 * mask at +0x904 + g * 8, both over all sixteen channels: SceKernelDmacMgr
 * sets the masks to 0xFFFF, 0, 0, 0 (again on resume) so that
 * every channel completes on gate 0, clears bit ch in all four masks before
 * stopping a channel (at 0x81000058), and its gate handler walks
 * all sixteen bits of the summary it reads.  A gate's line is its summary.
 */
static uint32_t psp2_dmac4_active(Psp2Dmac *d)
{
    uint32_t active = 0;

    for (int i = 0; i < d->nchan; i++) {
        if (d->ch[i].intr_status) {
            active |= 1u << i;
        }
    }
    return active;
}

static void psp2_dmac4_update_gates(Psp2Dmac *d)
{
    uint32_t active = psp2_dmac4_active(d);

    for (int g = 0; g < 4; g++) {
        uint32_t summary = active & d->misc[(0x904 + g * 8) / 4];

        d->misc[(0x900 + g * 8) / 4] = summary;
        qemu_set_irq(d->irq[g], summary != 0);
    }
}

static void psp2_dmac_update_irq(Psp2DmacChan *c)
{
    Psp2Dmac *d = c->dmac;
    int group = c->index / d->chan_per_irq;
    bool level = false;
    int i;

    if (d->nchan == 16) {
        psp2_dmac4_update_gates(d);
        return;
    }
    for (i = group * d->chan_per_irq; i < (group + 1) * d->chan_per_irq && i < d->nchan; i++) {
        level |= d->ch[i].intr_status != 0;
    }
    qemu_set_irq(d->irq[group], level);
}

static void psp2_dmac_done(void *opaque)
{
    Psp2DmacChan *c = opaque;

    if (c->audio_pending) {
        psp2_dmac_audio_tick(c);
        return;
    }
    c->busy = false;
    if (c->want_irq) {
        c->intr_status |= PSP2_DMAC_STAT_COMPLETE;
        psp2_dmac_update_irq(c);
    }
}

static void psp2_dmac_fail(Psp2DmacChan *c, uint32_t src, uint32_t dst, uint32_t len,
                           uint32_t cmd, const char *why)
{
    qemu_log_mask(LOG_GUEST_ERROR, "%s: ch%d %s (cmd 0x%x len 0x%x)\n",
                  c->dmac->name, c->index, why, cmd, len);
    c->regs[0x40 / 4] = src;
    c->regs[0x44 / 4] = dst;
    c->regs[0x48 / 4] = len;
    c->regs[0x24 / 4] |= PSP2_DMAC_STAT_ILLEGAL;
    c->intr_status |= PSP2_DMAC_STAT_ERROR;
    psp2_dmac_update_irq(c);
}

/*
 * Run one command; returns true if it asked for a completion interrupt. Commands are carried
 * out in full here and the channel then reports busy for a short while, so a driver that polls
 * the status register sees a transfer in flight and one that waits for the interrupt gets it.
 */
static bool psp2_dmac_exec(Psp2DmacChan *c, uint32_t src, uint32_t dst, uint32_t raw_len,
                           uint32_t cmd, uint32_t keyslot, uint32_t ctx)
{
    uint32_t op = cmd & PSP2_DMAC_CMD_OP;
    uint32_t len = raw_len & 0x00ffffff;
    uint32_t src_mod = psp2_dmac_mod_size((raw_len >> 24) & 0xf);
    uint32_t dst_mod = psp2_dmac_mod_size((raw_len >> 28) & 0xf);
    g_autofree uint8_t *buf = NULL;
    uint32_t off, i;

    if (len > 16 * MiB) {
        psp2_dmac_fail(c, src, dst, raw_len, cmd, "absurd length");
        return false;
    }

    if ((op & 3) == 3) {                            /* SHA or HMAC: result goes to the context */
        if (!c->dmac->crypto) {
            psp2_dmac_fail(c, src, dst, len, cmd, "hash command on a plain DMAC");
            return false;
        }
        buf = g_malloc(len ? len : 1);
        address_space_read(&address_space_memory, src, MEMTXATTRS_UNSPECIFIED, buf, len);
        if (!psp2_dmac_hash(c, op, cmd, keyslot, dst, ctx, buf, len)) {
            psp2_dmac_fail(c, src, dst, len, cmd, "unsupported hash command");
            return false;
        }
        return (cmd & PSP2_DMAC_CMD_INTR) != 0;
    }

    if (op != PSP2_DMAC_OP_COPY && op != PSP2_DMAC_OP_RNG && op != PSP2_DMAC_OP_SET) {
        /* a cipher: read, transform in place, write back (possibly into a key ring slot) */
        if (!c->dmac->crypto) {
            psp2_dmac_fail(c, src, dst, len, cmd, "cipher command on a plain DMAC");
            return false;
        }
        buf = g_malloc(len ? len : 1);
        address_space_read(&address_space_memory, src, MEMTXATTRS_UNSPECIFIED, buf, len);
        if (!psp2_dmac_cipher(c, op, cmd, keyslot, ctx, buf, len)) {
            psp2_dmac_fail(c, src, dst, len, cmd, "unsupported cipher command");
            return false;
        }
        psp2_dmac_store(c, cmd, dst, buf, len);
        return (cmd & PSP2_DMAC_CMD_INTR) != 0;
    }

    buf = g_malloc(MIN(len ? len : 1, 4096));
    if (src_mod || dst_mod) {
        /* Modulo transfers are used by DMAC4 for FIFO/ring-buffer windows.
         * Keep each access inside its selected window; this also handles an
         * MMIO source correctly instead of reading one large contiguous span. */
        for (off = 0; off < len; ) {
            uint32_t n = MIN(4, len - off);
            hwaddr spa = psp2_dmac_mod_addr(src, off, src_mod);
            hwaddr dpa = psp2_dmac_mod_addr(dst, off, dst_mod);
            if (src_mod && ((spa & (src_mod - 1)) + n > src_mod)) {
                n = 1;
            }
            if (dst_mod && ((dpa & (dst_mod - 1)) + n > dst_mod)) {
                n = 1;
            }
            if (op == PSP2_DMAC_OP_RNG) {
                qemu_guest_getrandom_nofail(buf, n);
            } else if (op == PSP2_DMAC_OP_SET) {
                uint32_t fill = c->regs[0x34 / 4];
                for (i = 0; i < n; i++) {
                    buf[i] = fill >> ((i & 3) * 8);
                }
            } else {
                address_space_read(&address_space_memory, spa,
                                   MEMTXATTRS_UNSPECIFIED, buf, n);
            }
            if (cmd & PSP2_DMAC_CMD_KEYRING_DST) {
                psp2_dmac_store(c, cmd, dst, buf, n);
            } else {
                address_space_write(&address_space_memory, dpa,
                                    MEMTXATTRS_UNSPECIFIED, buf, n);
            }
            off += n;
        }
        return (cmd & PSP2_DMAC_CMD_INTR) != 0;
    }
    for (off = 0; off < len; off += 4096) {
        uint32_t n = MIN(4096, len - off);

        switch (op) {
        case PSP2_DMAC_OP_RNG:
            qemu_guest_getrandom_nofail(buf, n);
            break;
        case PSP2_DMAC_OP_SET:
            for (i = 0; i < n; i += 4) {
                stl_le_p(buf + i, c->regs[0x34 / 4]);
            }
            break;
        default:
            address_space_read(&address_space_memory, src + off, MEMTXATTRS_UNSPECIFIED, buf, n);
            break;
        }
        if (cmd & PSP2_DMAC_CMD_KEYRING_DST) {
            psp2_dmac_store(c, cmd, dst, buf, n);
            break;
        }
        address_space_write(&address_space_memory, dst + off, MEMTXATTRS_UNSPECIFIED, buf, n);
    }
    return (cmd & PSP2_DMAC_CMD_INTR) != 0;
}

static void psp2_dmac_complete(Psp2DmacChan *c, bool want_irq)
{
    c->busy = true;
    c->want_irq = want_irq;
    if (c->streamed) {
        psp2_dmac_done(c);
        return;
    }
    timer_mod(c->done, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              PSP2_DMAC_BUSY_NS);
}

static int psp2_dmac_audio_rate(uint32_t source, uint32_t destination)
{
    int source_rate = psp2_audio_dma_rate(source);
    int destination_rate = psp2_audio_dma_rate(destination);

    if (source_rate < 0) {
        return destination_rate;
    }
    if (destination_rate < 0) {
        return source_rate;
    }
    return MIN(source_rate, destination_rate);
}

static void psp2_dmac_audio_schedule(Psp2DmacChan *channel)
{
    channel->audio_rate = psp2_dmac_audio_rate(channel->audio_src,
                                             channel->audio_dst);
    if (channel->audio_rate) {
        uint64_t delay = DIV_ROUND_UP(
            NANOSECONDS_PER_SECOND - channel->audio_phase, channel->audio_rate);

        timer_mod(channel->done, channel->audio_last_ns + delay);
    } else {
        timer_del(channel->done);
    }
}

static void psp2_dmac_audio_trace(Psp2DmacChan *channel, const char *event)
{
    trace_psp2_dmac_audio_transfer(channel->dmac->name, channel->index, event,
                                   channel->audio_src, channel->audio_dst,
                                   channel->audio_length & 0x00ffffff,
                                   channel->audio_offset, channel->audio_rate,
                                   qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static void psp2_dmac_audio_tick(Psp2DmacChan *channel)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t elapsed = MAX(now - channel->audio_last_ns, 0);
    uint64_t frames = muldiv64(elapsed, channel->audio_rate,
                               NANOSECONDS_PER_SECOND);
    uint64_t phase = channel->audio_phase +
        ((elapsed % NANOSECONDS_PER_SECOND) * channel->audio_rate) %
        NANOSECONDS_PER_SECOND;
    uint32_t length = channel->audio_length & 0x00ffffff;
    uint32_t source_mod = psp2_dmac_mod_size(
        (channel->audio_length >> 24) & 0xf);
    uint32_t destination_mod = psp2_dmac_mod_size(channel->audio_length >> 28);

    channel->audio_servicing = true;
    frames += phase / NANOSECONDS_PER_SECOND;
    channel->audio_phase = phase % NANOSECONDS_PER_SECOND;
    channel->audio_last_ns = now;
    while (frames && channel->audio_offset < length) {
        uint32_t end = MIN(channel->audio_offset + 4, length);

        frames--;
        while (channel->audio_offset < end) {
            uint8_t bytes[4];
            uint32_t count = end - channel->audio_offset;
            hwaddr source = psp2_dmac_mod_addr(
                channel->audio_src, channel->audio_offset, source_mod);
            hwaddr destination = psp2_dmac_mod_addr(channel->audio_dst,
                                                   channel->audio_offset,
                                                   destination_mod);

            if ((source_mod &&
                 (source & (source_mod - 1)) + count > source_mod) ||
                (destination_mod && (destination & (destination_mod - 1)) +
                 count > destination_mod)) {
                count = 1;
            }
            address_space_read(&address_space_memory, source,
                               MEMTXATTRS_UNSPECIFIED, bytes, count);
            address_space_write(&address_space_memory, destination,
                                MEMTXATTRS_UNSPECIFIED, bytes, count);
            channel->audio_offset += count;
        }
    }
    if (channel->audio_offset == length) {
        psp2_dmac_audio_trace(channel, "complete");
        timer_del(channel->done);
        channel->audio_pending = false;
        channel->audio_servicing = false;
        if (channel->chaining) {
            /*
             * A tag with the interrupt bit raises it as it ends and the chain runs on: Linux's
             * ring of tags, which never ends, gets one interrupt a period on the DevKit.
             */
            if (channel->want_irq) {
                channel->want_irq = false;
                channel->intr_status |= PSP2_DMAC_STAT_COMPLETE;
                psp2_dmac_update_irq(channel);
            }
            psp2_dmac_run_chain(channel, channel->chain_ref);
        } else {
            psp2_dmac_complete(channel, channel->want_irq);
        }
        return;
    }
    psp2_dmac_audio_schedule(channel);
    channel->audio_servicing = false;
}

void psp2_dmac_audio_clock_changed(void)
{
    for (unsigned unit = 0; unit < ARRAY_SIZE(psp2_dmacs); unit++) {
        Psp2Dmac *controller = psp2_dmacs[unit];

        if (!controller) {
            continue;
        }
        for (unsigned index = 0; index < controller->nchan; index++) {
            Psp2DmacChan *channel = &controller->ch[index];

            if (channel->audio_pending && !channel->audio_servicing) {
                psp2_dmac_audio_tick(channel);
            }
        }
    }
}

static bool psp2_dmac_dispatch(Psp2DmacChan *channel, uint32_t source,
                               uint32_t destination, uint32_t length,
                               uint32_t command, uint32_t keyslot,
                               uint32_t context)
{
    if ((command & (PSP2_DMAC_CMD_OP | PSP2_DMAC_CMD_KEYRING_DST)) ==
        PSP2_DMAC_OP_COPY && (length & 0x00ffffff) &&
        psp2_dmac_audio_rate(source, destination) >= 0) {
        channel->busy = true;
        channel->audio_pending = true;
        channel->streamed = true;
        channel->audio_src = source;
        channel->audio_dst = destination;
        channel->audio_length = length;
        channel->audio_offset = 0;
        channel->audio_phase = 0;
        channel->audio_last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        channel->want_irq |= (command & PSP2_DMAC_CMD_INTR) != 0;
        /* A paced tag takes its time: the hop limit only stops chains of instant ones */
        channel->chain_hops = 0;
        psp2_dmac_audio_schedule(channel);
        psp2_dmac_audio_trace(channel, "start");
        return true;
    }
    channel->want_irq |= psp2_dmac_exec(channel, source, destination, length,
                                       command, keyslot, context);
    return false;
}

static void psp2_dmac_cancel(Psp2DmacChan *channel)
{
    if (channel->audio_pending) {
        psp2_dmac_audio_trace(channel, "cancel");
    }
    timer_del(channel->done);
    channel->busy = false;
    channel->want_irq = false;
    channel->audio_pending = false;
    channel->audio_servicing = false;
    channel->streamed = false;
    channel->chaining = false;
    channel->chain_ref = 0;
    channel->chain_hops = 0;
    channel->audio_src = 0;
    channel->audio_dst = 0;
    channel->audio_length = 0;
    channel->audio_offset = 0;
    channel->audio_rate = 0;
    channel->audio_phase = 0;
    channel->audio_last_ns = 0;
}

/*
 * Walk a DMA tag chain. `ref` is the pointer as the driver wrote it: the low bits are flags,
 * and SceKernelDmacMgr's interrupt handler looks for that exact value (flags included) in
 * +0x4c to find how far the chain got, so it is stored verbatim.
 */
static void psp2_dmac_run_chain(Psp2DmacChan *c, uint32_t ref)
{

    while (ref && ref != PSP2_DMAC_TAG_END) {
        if (c->chain_hops++ >= PSP2_DMAC_MAX_HOPS) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: ch%d chain longer than %d tags at %08x\n",
                          c->dmac->name, c->index, PSP2_DMAC_MAX_HOPS, ref);
            break;
        }
        hwaddr tag = ref & ~3u;
        uint32_t src = ldl_le_phys(&address_space_memory, tag + 0x00);
        uint32_t dst = ldl_le_phys(&address_space_memory, tag + 0x04);
        uint32_t len = ldl_le_phys(&address_space_memory, tag + 0x08);
        uint32_t cmd = ldl_le_phys(&address_space_memory, tag + 0x0c);

        c->regs[0x4c / 4] = ref;        /* the tag being executed, read by the driver's ISR */
        c->chain_ref = ldl_le_phys(&address_space_memory, tag + 0x1c);
        if (psp2_dmac_dispatch(c, src, dst, len, cmd,
                              ldl_le_phys(&address_space_memory, tag + 0x10),
                              ldl_le_phys(&address_space_memory, tag + 0x14))) {
            return;
        }
        ref = c->chain_ref;
    }
    psp2_dmac_complete(c, c->want_irq);
}

static uint64_t psp2_dmac_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2Dmac *d = opaque;
    uint64_t value = 0;

    if (addr < (hwaddr)d->nchan * PSP2_DMAC_CH_SIZE) {
        Psp2DmacChan *c = &d->ch[addr / PSP2_DMAC_CH_SIZE];
        hwaddr off = addr % PSP2_DMAC_CH_SIZE;

        switch (off) {
        case 0x24:
            value = c->regs[0x24 / 4] | (c->busy ? PSP2_DMAC_STAT_BUSY : 0);
            break;
        case 0x28:
            value = c->intr_status;
            break;
        case 0x48:
            /* A paced transfer's bytes left, with its modulo fields (DevKit) */
            value = c->audio_pending ?
                (c->audio_length & 0xff000000u) |
                ((c->audio_length & 0x00ffffff) - c->audio_offset) :
                c->regs[off / 4];
            break;
        case 0x3c:
            if (d->crypto) {
                qemu_guest_getrandom_nofail(&value, sizeof(uint32_t));
            } else {
                value = 0;
            }
            break;
        default:
            value = c->regs[off / 4];
            break;
        }
        return value;
    }
    if (d->nchan == 16 && addr >= 0x900 && addr < 0x920 &&
        ((addr - 0x900) & 7) == 0) {
        return psp2_dmac4_active(d) & d->misc[(addr + 4) / 4];
    }
    return d->misc[addr / 4];
}

static void psp2_dmac_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2Dmac *d = opaque;


    if (addr < (hwaddr)d->nchan * PSP2_DMAC_CH_SIZE) {
        Psp2DmacChan *c = &d->ch[addr / PSP2_DMAC_CH_SIZE];
        hwaddr off = addr % PSP2_DMAC_CH_SIZE;

        switch (off) {
        case 0x1c:                      /* control: bit 0 starts a one-shot transfer */
            c->regs[off / 4] = value;
            if (!(value & 1) && c->busy) {
                /*
                 * Stop.  SceKernelDmacMgr writes 0 and spins on busy (+0x24
                 * bit 0) with interrupts off, then expects no completion in
                 * +0x28 (0x81000000, 0x81000058).  A transfer paced by an
                 * audio FIFO is still running at this point, so it ends here.
                 */
                psp2_dmac_cancel(c);
                return;
            }
            if (value & 1) {
                psp2_dmac_cancel(c);
                c->regs[0x4c / 4] = 0;
                if (!psp2_dmac_dispatch(c, c->regs[0x00 / 4], c->regs[0x04 / 4],
                                       c->regs[0x08 / 4], c->regs[0x0c / 4],
                                       c->regs[0x10 / 4], c->regs[0x14 / 4])) {
                    psp2_dmac_complete(c, c->want_irq);
                }
            }
            return;
        case 0x20:                      /* chain start: the physical address of the first tag */
            c->regs[off / 4] = value;
            psp2_dmac_cancel(c);
            c->chaining = true;
            psp2_dmac_run_chain(c, value);
            return;
        case 0x24:                      /* status: writing back clears the error bits */
            c->regs[off / 4] &= ~(uint32_t)value;
            return;
        case 0x28:                      /* interrupt status: write the value back to clear */
            c->intr_status &= ~(uint32_t)value;
            psp2_dmac_update_irq(c);
            return;
        default:
            c->regs[off / 4] = value;
            return;
        }
    }
    d->misc[addr / 4] = value;
    if (d->nchan == 16 && addr >= 0x904 && addr < 0x920 && ((addr - 0x904) & 7) == 0) {
        psp2_dmac4_update_gates(d);
    }
}

static const MemoryRegionOps psp2_dmac_ops = {
    .read = psp2_dmac_read,
    .write = psp2_dmac_write,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static int psp2_dmac_pre_save(void *opaque)
{
    Psp2Dmac *d = opaque;

    for (int i = 0; i < d->nchan; i++) {
        if (d->ch[i].hash) {
            /*
             * A multi-part SHA is open in the host crypto library, whose
             * context cannot be serialised. Refuse rather than save a channel
             * that would silently lose its running digest; the guest finishes a
             * hash within a few commands, so the caller retries.
             */
            error_report("%s: channel %d has a hash in progress, cannot save state now",
                         d->name, i);
            return -EBUSY;
        }
    }
    return 0;
}

static int psp2_dmac_post_load(void *opaque, int version_id)
{
    Psp2Dmac *d = opaque;

    /* A saved state never holds an open hash (see pre_save), so drop a live one. */
    for (int i = 0; i < d->nchan; i++) {
        if (d->ch[i].audio_pending &&
            (!d->ch[i].busy ||
             d->ch[i].audio_offset >= (d->ch[i].audio_length & 0x00ffffff) ||
             d->ch[i].audio_phase >= NANOSECONDS_PER_SECOND)) {
            return -EINVAL;
        }
        d->ch[i].audio_servicing = false;
        qcrypto_hash_free(d->ch[i].hash);
        d->ch[i].hash = NULL;
        psp2_dmac_update_irq(&d->ch[i]);
    }
    return 0;
}

static const VMStateDescription vmstate_psp2_dmac_chan = {
    .name = "psp2.dmac-channel",
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2DmacChan, PSP2_DMAC_CH_SIZE / 4),
        VMSTATE_UINT32(intr_status, Psp2DmacChan),
        VMSTATE_BOOL(busy, Psp2DmacChan),
        VMSTATE_BOOL(want_irq, Psp2DmacChan),
        VMSTATE_TIMER_PTR(done, Psp2DmacChan),
        VMSTATE_BOOL(audio_pending, Psp2DmacChan),
        VMSTATE_BOOL(streamed, Psp2DmacChan),
        VMSTATE_BOOL(chaining, Psp2DmacChan),
        VMSTATE_UINT32(chain_ref, Psp2DmacChan),
        VMSTATE_UINT32(chain_hops, Psp2DmacChan),
        VMSTATE_UINT32(audio_src, Psp2DmacChan),
        VMSTATE_UINT32(audio_dst, Psp2DmacChan),
        VMSTATE_UINT32(audio_length, Psp2DmacChan),
        VMSTATE_UINT32(audio_offset, Psp2DmacChan),
        VMSTATE_UINT32(audio_rate, Psp2DmacChan),
        VMSTATE_UINT64(audio_phase, Psp2DmacChan),
        VMSTATE_INT64(audio_last_ns, Psp2DmacChan),
        VMSTATE_END_OF_LIST()
    }
};

/* Only the channels a controller has carry a completion timer, so nchan of them. */
static const VMStateDescription vmstate_psp2_dmac = {
    .name = "psp2.dmac",
    .version_id = 2,
    .minimum_version_id = 2,
    .pre_save = psp2_dmac_pre_save,
    .post_load = psp2_dmac_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_VARRAY_INT32(ch, Psp2Dmac, nchan, 1,
                                    vmstate_psp2_dmac_chan, Psp2DmacChan),
        VMSTATE_UINT32_ARRAY(misc, Psp2Dmac, 0x1000 / 4),
        VMSTATE_END_OF_LIST()
    }
};

static void psp2_dmac_reset(void *opaque)
{
    Psp2Dmac *controller = opaque;

    memset(controller->misc, 0, sizeof(controller->misc));
    for (unsigned index = 0; index < controller->nchan; index++) {
        Psp2DmacChan *channel = &controller->ch[index];

        psp2_dmac_cancel(channel);
        memset(channel->regs, 0, sizeof(channel->regs));
        channel->intr_status = 0;
        qcrypto_hash_free(channel->hash);
        channel->hash = NULL;
        psp2_dmac_update_irq(channel);
    }
}

static void psp2_add_dmac(MemoryRegion *sysmem, const char *name, int unit, hwaddr base,
                          qemu_irq *pic, int first_irq, int nchan, int chan_per_irq,
                          bool crypto)
{
    Psp2Dmac *d = g_new0(Psp2Dmac, 1);
    int i;

    d->name = name;
    d->nchan = nchan;
    d->chan_per_irq = chan_per_irq;
    d->crypto = crypto;
    psp2_dmacs[unit] = d;
    for (i = 0; i < nchan / chan_per_irq; i++) {
        d->irq[i] = pic[first_irq + i - GIC_INTERNAL];
    }
    for (i = 0; i < nchan; i++) {
        d->ch[i].dmac = d;
        d->ch[i].index = i;
        d->ch[i].done = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_dmac_done, &d->ch[i]);
    }
    memory_region_init_io(&d->iomem, NULL, &psp2_dmac_ops, d, name, 0x1000);
    memory_region_add_subregion_overlap(sysmem, base, &d->iomem, 1);
    vmstate_register(NULL, unit, &vmstate_psp2_dmac, d);
    qemu_register_reset(psp2_dmac_reset, d);
}

/*
 * The DMAC5 key ring: 32 slots of 256 bits plus the access-control words the secure boot chain
 * leaves behind (slots 0-7 and 0x1d readable from the non-secure world, all slots usable).
 */
static void psp2_add_dmac5_keyring(MemoryRegion *sysmem)
{
    MemoryRegion *kr = g_new(MemoryRegion, 1);
    static const uint32_t cfg[2] = { 0x200000ff, 0xffffffff };

    memory_region_init_ram(kr, NULL, "psp2.dmac5-keyring", 0x1000, &error_fatal);
    memory_region_add_subregion_overlap(sysmem, PSP2_DMAC5_KR_BASE, kr, 1);
    rom_add_blob_fixed("psp2.dmac5-keyring-cfg", cfg, sizeof(cfg), PSP2_DMAC5_KR_BASE + 0x400);
}

void psp2_add_dmacs(MemoryRegion *sysmem, qemu_irq *pic)
{
    psp2_add_dmac(sysmem, "psp2.dmac0", 0, 0xE3000000, pic, 0x70, 2, 1, false);
    psp2_add_dmac(sysmem, "psp2.dmac1", 1, 0xE3010000, pic, 0x72, 2, 1, false);
    psp2_add_dmac(sysmem, "psp2.dmac2", 2, 0xE5000000, pic, 0x74, 2, 1, false);
    psp2_add_dmac(sysmem, "psp2.dmac3", 3, 0xE5010000, pic, 0x76, 2, 1, false);
    psp2_add_dmac(sysmem, "psp2.dmac4", 4, 0xE0400000, pic, 0x78, 16, 4, false);
    psp2_add_dmac(sysmem, "psp2.dmac5", 5, 0xE0410000, pic, 0x7c, 2, 1, true);
    psp2_add_dmac(sysmem, "psp2.dmac6", 6, 0xE50C0000, pic, 0x7e, 2, 1, false);
    psp2_add_dmac5_keyring(sysmem);
}
