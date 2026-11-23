/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita MSIF (Memory Stick Interface).
 *
 * The SceMsif driver maps this register page at 0xe0900000 and uses a Memory
 * Stick TPC FIFO, rather than an SDHCI host.  The register positions and the
 * two interrupts below come from SceMsif 3.65 and the PS Vita developer wiki
 * ("SceMsif", "MSIF Registers").
 *
 * This first device boundary deliberately models the controller protocol,
 * not a made-up eMMC ux0 partition.  It exposes a card only when the machine
 * receives a third legacy `if=sd` drive (index 2).  The backing store is kept
 * here for the Memory Stick block-command implementation that follows the
 * real command trace.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/lockable.h"
#include "qemu/main-loop.h"
#include "qapi/error.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "system/block-backend.h"
#include "system/block-backend-io.h"
#include "system/blockdev.h"
#include "system/address-spaces.h"
#include "migration/vmstate.h"
#include "crypto/cipher.h"
#include "psp2.h"

#define TYPE_PSP2_MSIF "psp2-msif"
OBJECT_DECLARE_SIMPLE_TYPE(Psp2MsifState, PSP2_MSIF)

#define PSP2_MSIF_SIZE          0x1000
#define PSP2_MSIF_COMMAND        0x00
#define PSP2_MSIF_RESULT         0x08
#define PSP2_MSIF_COMMAND_FIFO   0x24
#define PSP2_MSIF_TPC            0x30
#define PSP2_MSIF_DATA_FIFO      0x34
#define PSP2_MSIF_STATUS         0x38
#define PSP2_MSIF_SYSTEM         0x3c

/* Status bits documented by the Vita development wiki. */
#define PSP2_MSIF_STATUS_INT_MASK    0x00ff  /* the card's INT register, parallel mode */
#define PSP2_MSIF_STATUS_TIMEOUT     0x0100
#define PSP2_MSIF_STATUS_CRC_ERROR   0x0200
#define PSP2_MSIF_STATUS_READY       0x1000
#define PSP2_MSIF_STATUS_CARD_INT    0x2000
#define PSP2_MSIF_STATUS_FIFO_READY  0x4000

/* +0x00: the driver starts a microcode command with bit 0; the controller ends it with bit 2,
 * which the handler acknowledges with bit 3 (0x81003564). */
#define PSP2_MSIF_COMMAND_START      0x0001
#define PSP2_MSIF_COMMAND_DONE       0x0004
#define PSP2_MSIF_COMMAND_ACK        0x0008
/* +0x08: bit 6 is "ended" and the low nibble the microcode's exit code, zero for success
 * (0x810008cc returns its negation). */
#define PSP2_MSIF_RESULT_ENDED       0x0040

/* Memory Stick transfer protocol commands, the top nibble of +0x30. */
#define MS_TPC_READ_LONG_DATA   0x2
#define MS_TPC_READ_SHORT_DATA  0x3
#define MS_TPC_READ_REG         0x4
#define MS_TPC_GET_INT          0x7
#define MS_TPC_SET_RW_REG_ADRS  0x8
#define MS_TPC_EX_SET_CMD       0x9
#define MS_TPC_WRITE_REG        0xb
#define MS_TPC_WRITE_SHORT_DATA 0xc
#define MS_TPC_WRITE_LONG_DATA  0xd
#define MS_TPC_SET_CMD          0xe

/* The card's INT register. */
#define MS_INT_CED    0x80
#define MS_INT_ERR    0x40
#define MS_INT_BREQ   0x20
#define MS_INT_CMDNK  0x01

/* Memory Stick PRO commands. */
#define MSPRO_CMD_SLEEP       0x11
#define MSPRO_CMD_READ_DATA   0x20
#define MSPRO_CMD_WRITE_DATA  0x21
#define MSPRO_CMD_READ_ATRB   0x24
#define MSPRO_CMD_STOP        0x25

/* The card's register file: INT at 1, status at 2, then type, interface, category and class. */
#define MS_REG_INT       0x01
#define MS_REG_TYPE      0x04
#define MS_REG_CATEGORY  0x06
#define MS_REG_CLASS     0x07
#define MS_TYPE_PRO      0x01

#define MS_ATTRIBUTE_SIZE     0x400
#define MS_SYSINFO_OFFSET     0x1a0
#define MS_SYSINFO_SIZE       0x60

/*
 * SceMsif's zerofill path builds a DMA descriptor whose source is the
 * hardware /dev/null page at this physical address.  Hardware exposes one
 * 4 KiB zero page; the driver chains DMA descriptors back to its beginning
 * for larger zero-fill requests.  It is a memory aperture, not card media.
 */
#define PSP2_MSIF_DEVNULL_PA      0x1d000000
#define PSP2_MSIF_DEVNULL_SIZE    0x1000

struct Psp2MsifState {
    SysBusDevice parent_obj;
    /*
     * The register file and the TPC data path.  Status and FIFO reads
     * run without the BQL (the Linux driver moves data by PIO, 3 reads per
     * 8 bytes); everything else holds the BQL and then this.
     */
    QemuMutex lock;
    MemoryRegion iomem;
    MemoryRegion devnull;
    uint8_t regs[PSP2_MSIF_SIZE];
    uint8_t command_fifo[256];
    uint32_t command_fifo_len;
    uint16_t program[0x100];
    uint16_t program_write_pc;
    /* The card on the bus: its register file, the window SET_RW_REG_ADRS selected, and the
     * TPC in flight with its data. */
    uint8_t card_regs[256];
    uint8_t read_addr, read_len, write_addr, write_len;
    uint8_t tpc_data[0x208];
    uint32_t tpc_len, tpc_pos;
    uint8_t tpc_code;
    bool tpc_active;
    qemu_irq ins_irq;
    qemu_irq smshc_irq;
    BlockBackend *blk;
    bool enabled;
    bool devnull_enabled;
    uint8_t auth_command;
    uint8_t auth_stage;
    uint8_t auth_session[8];
    uint8_t auth_challenge[8];
    uint8_t auth_expected[8];
    uint8_t auth_response[64];
    uint32_t auth_response_len;
    /* A block command set by EX_SET_CMD for PIO: sectors move through the data FIFO. */
    uint8_t pio_command;
    uint32_t pio_sector, pio_count;
    bool pio_ok;
};

static Psp2MsifState *psp2_msif;

static uint64_t psp2_msif_devnull_read(void *opaque, hwaddr addr,
                                       unsigned size)
{
    return 0;
}

static void psp2_msif_devnull_write(void *opaque, hwaddr addr,
                                    uint64_t value, unsigned size)
{
    /* The hardware source is /dev/null: writes have no retained state. */
}

static const MemoryRegionOps psp2_msif_devnull_ops = {
    .read = psp2_msif_devnull_read,
    .write = psp2_msif_devnull_write,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static uint64_t psp2_msif_load(const uint8_t *p, unsigned size)
{
    uint64_t value = 0;

    for (unsigned i = 0; i < size; i++) {
        value |= (uint64_t)p[i] << (i * 8);
    }
    return value;
}

static void psp2_msif_store(uint8_t *p, uint64_t value, unsigned size)
{
    for (unsigned i = 0; i < size; i++) {
        p[i] = value >> (i * 8);
    }
}

static bool psp2_msif_auth_configured(void)
{
    return psp2_msif_media_key_set && psp2_msif_auth_key_set &&
           psp2_msif_card_cert_set;
}

static bool psp2_msif_3des_block(QCryptoCipher *cipher, uint8_t block[8])
{
    uint8_t output[8];

    if (qcrypto_cipher_encrypt(cipher, block, output, sizeof(output), NULL)) {
        return false;
    }
    memcpy(block, output, sizeof(output));
    return true;
}

static bool psp2_msif_cmac(const uint8_t *data, size_t len, uint8_t mac[8])
{
    uint8_t key[24], subkey[8] = { 0 }, state[8] = { 0 }, last[8] = { 0 };
    g_autoptr(QCryptoCipher) cipher = NULL;
    size_t blocks = len ? (len + 7) / 8 : 1;
    bool complete = len && !(len & 7);

    memcpy(key, psp2_msif_auth_key, sizeof(key));
    cipher = qcrypto_cipher_new(QCRYPTO_CIPHER_ALGO_3DES,
                                QCRYPTO_CIPHER_MODE_ECB,
                                key, sizeof(key), NULL);
    if (!cipher || !psp2_msif_3des_block(cipher, subkey)) {
        return false;
    }
    for (unsigned round = 0; round < (complete ? 1 : 2); round++) {
        uint8_t carry = subkey[0] >> 7;

        for (unsigned i = 0; i < sizeof(subkey) - 1; i++) {
            subkey[i] = (subkey[i] << 1) | (subkey[i + 1] >> 7);
        }
        subkey[sizeof(subkey) - 1] <<= 1;
        if (carry) {
            subkey[sizeof(subkey) - 1] ^= 0x1b;
        }
    }
    for (size_t block = 0; block + 1 < blocks; block++) {
        for (unsigned i = 0; i < sizeof(state); i++) {
            state[i] ^= data[block * 8 + i];
        }
        if (!psp2_msif_3des_block(cipher, state)) {
            return false;
        }
    }
    if (complete) {
        memcpy(last, data + (blocks - 1) * 8, sizeof(last));
    } else {
        size_t tail = len - (blocks - 1) * 8;

        if (tail) {
            memcpy(last, data + (blocks - 1) * 8, tail);
        }
        last[tail] = 0x80;
    }
    for (unsigned i = 0; i < sizeof(last); i++) {
        state[i] ^= last[i] ^ subkey[i];
    }
    if (!psp2_msif_3des_block(cipher, state)) {
        return false;
    }
    memcpy(mac, state, sizeof(state));
    return true;
}

/*
 * The attribute area is not part of the card's data space, so it is built from the backing
 * file's size. SceMsif (0x8100126c) wants the A5C3 signature, a device-information entry
 * of 0x60 bytes whose ID is 0x10 (a Memory Stick PRO, class 2) or 0x13/0x14 (class 3, the
 * PS Vita card: only then does it take the SCE partition table and the card's signature
 * check), sub-class bits 6-7 clear and device type 0 for a writable card. The system
 * information follows the Memory Stick PRO layout with the two 32-bit fields SceMsif reads for
 * a class-3 card: units at +6 and sectors per unit at +0x20, the unit size at +0x2c in bytes.
 * ID 0x13 rather than 0x14, and the unit of 0x400 sectors, are assumptions: no dump of a real
 * card's attribute area is at hand.
 */
static void psp2_msif_attribute(Psp2MsifState *s, uint8_t *a)
{
    uint64_t sectors = blk_getlength(s->blk) / 0x200;
    uint8_t *info = a + MS_SYSINFO_OFFSET;

    memset(a, 0, MS_ATTRIBUTE_SIZE);
    stw_be_p(a, 0xa5c3);
    a[4] = 1;                                   /* one device-information entry */
    stl_be_p(a + 0x10, MS_SYSINFO_OFFSET);
    stl_be_p(a + 0x14, MS_SYSINFO_SIZE);
    a[0x18] = 0x13;
    info[0] = 3;
    stw_be_p(info + 2, 0x400);
    stl_be_p(info + 6, sectors / 0x400);
    stl_be_p(info + 0x20, 0x400);
    stw_be_p(info + 0x2c, 0x200);
}

/*
 * A normal Memory Stick block command is command, sector count and sector
 * address in the command FIFO, all big-endian. SceMsif supplies the target
 * physical address in its port-1 request at +0x90. This moves data through
 * the controller DMA path, instead of confusing the TPC FIFO with storage.
 */
static bool psp2_msif_dma(Psp2MsifState *s, uint8_t *buffer, size_t bytes,
                         bool to_card)
{
    uint32_t address = ldl_le_p(s->regs + 0x90);
    uint32_t next = ldl_le_p(s->regs + 0x94);
    uint32_t flags = ldl_le_p(s->regs + 0x98);
    size_t transferred = 0;

    for (unsigned descriptor = 0; descriptor < 0x2000; descriptor++) {
        size_t length = (flags & 0xffff) * 4;
        MemTxResult result;

        if (!length) {
            length = 0x40000;
        }
        length = MIN(length, bytes - transferred);
        if (to_card) {
            result = address_space_read(&address_space_memory, address,
                                        MEMTXATTRS_UNSPECIFIED,
                                        buffer + transferred, length);
        } else {
            result = address_space_write(&address_space_memory, address,
                                         MEMTXATTRS_UNSPECIFIED,
                                         buffer + transferred, length);
        }
        if (result != MEMTX_OK) {
            return false;
        }
        transferred += length;
        if (transferred == bytes) {
            return true;
        }
        if (!(flags & 0x40000000) || !next) {
            return false;
        }
        uint8_t request[12];
        if (address_space_read(&address_space_memory, next,
                               MEMTXATTRS_UNSPECIFIED, request,
                               sizeof(request)) != MEMTX_OK) {
            return false;
        }
        address = ldl_le_p(request);
        next = ldl_le_p(request + 4);
        flags = ldl_le_p(request + 8);
    }
    return false;
}

static bool psp2_msif_memory_command(Psp2MsifState *s)
{
    uint8_t command;
    uint32_t sector, count, dma_pa;
    uint64_t offset, card_size;
    size_t bytes;
    g_autofree uint8_t *buffer = NULL;
    int ret;

    if (s->command_fifo_len < 7) {
        return true;
    }
    command = s->command_fifo[0];
    if (command != 0x20 && command != 0x21 && command != 0x24) {
        return true;
    }
    if (command != MSPRO_CMD_READ_ATRB && psp2_msif_auth_configured() &&
        s->auth_stage != 2) {
        return false;
    }
    count = ((uint32_t)s->command_fifo[1] << 8) | s->command_fifo[2];
    sector = ((uint32_t)s->command_fifo[3] << 24) |
             ((uint32_t)s->command_fifo[4] << 16) |
             ((uint32_t)s->command_fifo[5] << 8) |
             s->command_fifo[6];
    dma_pa = ldl_le_p(s->regs + 0x90);
    if (!count || !dma_pa) {
        return false;
    }
    bytes = (size_t)count * 0x200;
    offset = (uint64_t)sector * 0x200;
    if (command == MSPRO_CMD_READ_ATRB) {
        uint8_t attribute[MS_ATTRIBUTE_SIZE];

        if (offset > sizeof(attribute) || bytes > sizeof(attribute) - offset) {
            return false;
        }
        psp2_msif_attribute(s, attribute);
        return psp2_msif_dma(s, attribute + offset, bytes, false);
    }
    card_size = blk_getlength(s->blk);
    if (offset > card_size || bytes > card_size - offset) {
        return false;
    }
    buffer = g_malloc(bytes);
    if (command == 0x21) {
        if (!psp2_msif_dma(s, buffer, bytes, true)) {
            return false;
        }
        ret = blk_pwrite(s->blk, offset, bytes, buffer, 0);
    } else {
        ret = blk_pread(s->blk, offset, bytes, buffer, 0);
        if (ret >= 0 && !psp2_msif_dma(s, buffer, bytes, false)) {
            return false;
        }
    }
    if (ret < 0) {
        return false;
    }
    return true;
}

/*
 * SceMsif starts a microcode command by ORing bit 0 into +0x00 and waits for the event its
 * SMSHC handler (0x81003564) sets when it finds bit 2 there. 0x810008cc then wants bit 6
 * of +0x08 with a zero exit code; the driver's programs leave 1, 3, 4 or 0xb as the code of a
 * failure, 4 being the one for a transfer that did not complete.
 */
static void psp2_msif_complete(Psp2MsifState *s, uint8_t result)
{
    uint16_t command = lduw_le_p(s->regs + PSP2_MSIF_COMMAND);

    command = (command & ~PSP2_MSIF_COMMAND_START) | PSP2_MSIF_COMMAND_DONE;
    stw_le_p(s->regs + PSP2_MSIF_COMMAND, command);
    stw_le_p(s->regs + PSP2_MSIF_RESULT, PSP2_MSIF_RESULT_ENDED | (result & 0xf));
    qemu_irq_raise(s->smshc_irq);
}

/*
 * A TPC ends with READY in +0x38 and the SMSHC interrupt; the handler copies the status
 * into the driver's event flag and writes it back to clear it. With a command's INT the
 * same status carries CARD_INT and, as the parallel interface does, the INT register in
 * its low byte.
 */
static void psp2_msif_tpc_done(Psp2MsifState *s)
{
    uint16_t status = lduw_le_p(s->regs + PSP2_MSIF_STATUS);

    s->tpc_active = false;
    stw_le_p(s->regs + PSP2_MSIF_STATUS, status | PSP2_MSIF_STATUS_READY);
    qemu_irq_raise(s->smshc_irq);
}

static void psp2_msif_card_int(Psp2MsifState *s, uint8_t value)
{
    uint16_t status = lduw_le_p(s->regs + PSP2_MSIF_STATUS);

    s->card_regs[MS_REG_INT] = value;
    status = (status & ~PSP2_MSIF_STATUS_INT_MASK) | PSP2_MSIF_STATUS_CARD_INT | value;
    stw_le_p(s->regs + PSP2_MSIF_STATUS, status);
}

/*
 * Commands set directly over the bus. Authentication uses short-data TPCs
 * and gates normal data access until the console proves possession of the
 * media key.
 */
static bool psp2_msif_auth_response(Psp2MsifState *s)
{
    uint8_t input[40];

    memset(s->auth_response, 0, sizeof(s->auth_response));
    memcpy(s->auth_response, psp2_msif_media_key, PSP2_MSIF_MEDIA_KEY_SIZE);
    memcpy(s->auth_challenge, psp2_msif_card_cert + 4,
           sizeof(s->auth_challenge));
    memcpy(s->auth_response + 24, s->auth_challenge,
           sizeof(s->auth_challenge));
    memcpy(input, s->auth_response, 32);
    memcpy(input + 32, s->auth_session, sizeof(s->auth_session));
    if (!psp2_msif_cmac(input, sizeof(input), s->auth_response + 32)) {
        return false;
    }
    memcpy(input, s->auth_session, sizeof(s->auth_session));
    memcpy(input + 8, s->auth_challenge, sizeof(s->auth_challenge));
    return psp2_msif_cmac(input, 16, s->auth_expected);
}

static bool psp2_msif_auth_write(Psp2MsifState *s)
{
    if (s->auth_command == 0x48 && s->tpc_len == 32) {
        memcpy(s->auth_session, s->tpc_data, sizeof(s->auth_session));
        s->auth_stage = 1;
        return true;
    }
    if (s->auth_command == 0x4a && s->tpc_len == 32 &&
        s->auth_stage == 1 &&
        !memcmp(s->tpc_data, s->auth_expected, sizeof(s->auth_expected))) {
        s->auth_stage = 2;
        return true;
    }
    return false;
}

static void psp2_msif_card_command(Psp2MsifState *s, uint8_t command)
{
    if (command == MSPRO_CMD_STOP || command == MSPRO_CMD_SLEEP) {
        psp2_msif_card_int(s, MS_INT_CED);
        return;
    }
    if (command == MSPRO_CMD_READ_DATA || command == MSPRO_CMD_WRITE_DATA ||
        command == MSPRO_CMD_READ_ATRB) {
        psp2_msif_card_int(s, MS_INT_BREQ);
        return;
    }
    if (psp2_msif_auth_configured()) {
        s->auth_command = command;
        switch (command) {
        case 0x48:
            s->auth_stage = 0;
            psp2_msif_card_int(s, MS_INT_BREQ);
            return;
        case 0x49:
            if (s->auth_stage == 1 && psp2_msif_auth_response(s)) {
                s->auth_response_len = 64;
                psp2_msif_card_int(s, MS_INT_BREQ);
                return;
            }
            break;
        case 0x4a:
            if (s->auth_stage == 1) {
                psp2_msif_card_int(s, MS_INT_BREQ);
                return;
            }
            break;
        case 0x4b:
            if (s->auth_stage == 2) {
                memcpy(s->auth_response, psp2_msif_card_cert,
                       PSP2_MSIF_CARD_CERT_SIZE);
                s->auth_response_len = PSP2_MSIF_CARD_CERT_SIZE;
                psp2_msif_card_int(s, MS_INT_BREQ);
                return;
            }
            break;
        }
    }
    qemu_log_mask(LOG_UNIMP, "psp2.msif: card command %02x is not implemented\n", command);
    psp2_msif_card_int(s, MS_INT_CED | MS_INT_CMDNK);
}

/*
 * The PIO form of a block command, as vita-libbaremetal's msif_read_sector() (and Linux's
 * vita-msif) use it: EX_SET_CMD carries command, count and sector through the data FIFO, the
 * card raises BREQ, and each sector is one READ_LONG_DATA or WRITE_LONG_DATA TPC of 0x200
 * bytes. BREQ follows a sector while more remain, CED the last one.
 */
static void psp2_msif_pio_set(Psp2MsifState *s)
{
    const uint8_t *d = s->tpc_data;

    s->pio_command = 0;
    s->pio_count = 0;
    if (s->tpc_len < 7 || (d[0] != MSPRO_CMD_READ_DATA && d[0] != MSPRO_CMD_WRITE_DATA &&
                           d[0] != MSPRO_CMD_READ_ATRB)) {
        return;
    }
    if (d[0] != MSPRO_CMD_READ_ATRB && psp2_msif_auth_configured() && s->auth_stage != 2) {
        return;
    }
    s->pio_command = d[0];
    s->pio_count = lduw_be_p(d + 1);
    s->pio_sector = ldl_be_p(d + 3);
}

static bool psp2_msif_pio_sector(Psp2MsifState *s, bool write)
{
    uint64_t offset = (uint64_t)s->pio_sector * 0x200;

    if (s->tpc_len != 0x200 || !s->pio_count ||
        (write ? s->pio_command != MSPRO_CMD_WRITE_DATA :
                 s->pio_command == MSPRO_CMD_WRITE_DATA)) {
        return false;
    }
    if (s->pio_command == MSPRO_CMD_READ_ATRB) {
        uint8_t attribute[MS_ATTRIBUTE_SIZE];

        if (offset >= sizeof(attribute)) {
            return false;
        }
        psp2_msif_attribute(s, attribute);
        memcpy(s->tpc_data, attribute + offset, 0x200);
    } else if (offset + 0x200 > (uint64_t)blk_getlength(s->blk)) {
        return false;
    } else if (write ? blk_pwrite(s->blk, offset, 0x200, s->tpc_data, 0) < 0 :
                       blk_pread(s->blk, offset, 0x200, s->tpc_data, 0) < 0) {
        return false;
    }
    s->pio_sector++;
    s->pio_count--;
    return true;
}

static void psp2_msif_pio_next(Psp2MsifState *s, bool ok)
{
    if (!ok) {
        s->pio_count = 0;
        psp2_msif_card_int(s, MS_INT_CED | MS_INT_ERR);
    } else {
        psp2_msif_card_int(s, s->pio_count ? MS_INT_BREQ : MS_INT_CED);
    }
}

static void psp2_msif_tpc_start(Psp2MsifState *s, uint16_t value)
{
    uint16_t status = lduw_le_p(s->regs + PSP2_MSIF_STATUS);

    qemu_irq_lower(s->smshc_irq);
    s->tpc_code = value >> 12;
    s->tpc_len = MIN(value & 0x7ff, 0x200);
    s->tpc_pos = 0;
    s->tpc_active = s->enabled && s->tpc_len;
    memset(s->tpc_data, 0, sizeof(s->tpc_data));
    if (!s->tpc_active) {
        return;
    }
    switch (s->tpc_code) {
    case MS_TPC_READ_LONG_DATA:
    case MS_TPC_READ_SHORT_DATA:
        if (s->tpc_code == MS_TPC_READ_LONG_DATA && s->pio_command) {
            /* Filled here, the INT that follows it set once the FIFO is drained. */
            s->pio_ok = psp2_msif_pio_sector(s, false);
        } else if (s->auth_command == 0x49 || s->auth_command == 0x4b) {
            memcpy(s->tpc_data, s->auth_response,
                   MIN(s->tpc_len, s->auth_response_len));
        }
        break;
    case MS_TPC_READ_REG:
        for (unsigned i = 0; i < s->tpc_len && i < s->read_len; i++) {
            s->tpc_data[i] = s->card_regs[(uint8_t)(s->read_addr + i)];
        }
        break;
    case MS_TPC_GET_INT:
        s->tpc_data[0] = s->card_regs[MS_REG_INT];
        break;
    default:
        break;
    }
    stw_le_p(s->regs + PSP2_MSIF_STATUS, status | PSP2_MSIF_STATUS_FIFO_READY);
}

static bool psp2_msif_tpc_is_read(uint8_t code)
{
    return code == MS_TPC_READ_LONG_DATA || code == MS_TPC_READ_SHORT_DATA ||
           code == MS_TPC_READ_REG || code == MS_TPC_GET_INT;
}

static void psp2_msif_tpc_written(Psp2MsifState *s)
{
    const uint8_t *d = s->tpc_data;

    switch (s->tpc_code) {
    case MS_TPC_SET_RW_REG_ADRS:
        s->read_addr = d[0];
        s->read_len = d[1];
        s->write_addr = d[2];
        s->write_len = d[3];
        break;
    case MS_TPC_WRITE_REG:
        for (unsigned i = 0; i < s->tpc_len && i < s->write_len; i++) {
            s->card_regs[(uint8_t)(s->write_addr + i)] = d[i];
        }
        break;
    case MS_TPC_SET_CMD:
    case MS_TPC_EX_SET_CMD:
        if (s->tpc_code == MS_TPC_EX_SET_CMD) {
            psp2_msif_pio_set(s);
        }
        psp2_msif_card_command(s, d[0]);
        break;
    case MS_TPC_WRITE_LONG_DATA:
        if (s->pio_command) {
            psp2_msif_pio_next(s, psp2_msif_pio_sector(s, true));
            break;
        }
        /* fall through */
    case MS_TPC_WRITE_SHORT_DATA:
        psp2_msif_card_int(s, psp2_msif_auth_write(s) ?
                          MS_INT_CED : MS_INT_CED | MS_INT_ERR);
        break;
    default:
        break;
    }
    psp2_msif_tpc_done(s);
}

static uint16_t psp2_msif_seq_register(Psp2MsifState *s, uint8_t reg,
                                        uint16_t last_test)
{
    switch (reg) {
    case 0x00:
        return last_test;
    case 0xb4:
        return (uint16_t)s->card_regs[MS_REG_INT] << 8;
    case 0xb8:
        return lduw_le_p(s->regs + PSP2_MSIF_STATUS);
    default:
        return 0;
    }
}

static bool psp2_msif_seq_tpc(Psp2MsifState *s, uint16_t tpc,
                               const uint16_t *inline_data,
                               unsigned inline_words)
{
    uint8_t code = tpc >> 12;

    if (code == MS_TPC_EX_SET_CMD || code == MS_TPC_SET_CMD) {
        uint8_t command = inline_words ? inline_data[0] & 0xff :
                          s->command_fifo[0];
        psp2_msif_card_command(s, command);
        return true;
    }
    if (code == MS_TPC_GET_INT) {
        return true;
    }
    if (code == MS_TPC_READ_LONG_DATA || code == MS_TPC_WRITE_LONG_DATA) {
        bool ok = psp2_msif_memory_command(s);

        if (ok) {
            stw_le_p(s->regs + 0x10, 0);
        }
        psp2_msif_card_int(s, ok ? MS_INT_CED : MS_INT_CED | MS_INT_ERR);
        return ok;
    }
    return false;
}

static bool psp2_msif_run_program(Psp2MsifState *s, uint8_t *result)
{
    uint16_t reg[8] = { 0 };
    uint16_t last_test = 0;
    bool condition = false;
    unsigned pc = lduw_le_p(s->regs + 0x02) & 0xff;

    for (unsigned steps = 0; steps < 0x1000; steps++) {
        unsigned instruction_pc = pc;
        uint16_t instruction = s->program[pc++ & 0xff];
        uint8_t high = instruction >> 8;

        if (instruction == 0x0301 || instruction == 0x0005 ||
            instruction == 0xe000) {
            *result = reg[7] & 0xf;
            return true;
        }
        if ((instruction == 0x0308 || instruction == 0x030b) &&
            lduw_le_p(s->regs + 0x10) == 0 &&
            s->card_regs[MS_REG_INT] == MS_INT_CED) {
            *result = reg[7] & 0xf;
            return true;
        }
        if ((instruction & 0xf0ff) == 0x4000) {
            unsigned index = high & 7;
            reg[index] = s->program[pc++ & 0xff];
            continue;
        }
        if (high == 0x89 || high == 0x8a) {
            uint8_t index = instruction;
            uint16_t value = psp2_msif_seq_register(s, index, last_test);
            uint16_t expected = s->program[pc++ & 0xff];
            uint16_t mask = s->program[pc++ & 0xff];

            last_test = value;
            condition = ((value ^ expected) & ~mask) == 0;
            continue;
        }
        if ((high & 0xfc) == 0xa0) {
            bool take = high == 0xa2 || (high == 0xa0 && condition) ||
                        (high == 0xa1 && !condition);
            if (take) {
                int displacement = instruction & 0x7f;

                if (displacement & 0x40) {
                    displacement -= 0x80;
                }
                pc = (instruction_pc + displacement) & 0xff;
            }
            continue;
        }
        if ((high & 0xf0) == 0x20) {
            uint16_t tpc = s->program[pc++ & 0xff];
            if (!psp2_msif_seq_tpc(s, tpc, NULL, 0)) {
                return false;
            }
            continue;
        }
        if ((high & 0xf0) == 0x30) {
            uint16_t tpc = s->program[pc++ & 0xff];
            unsigned words = (tpc & 0x7ff) / 2;
            const uint16_t *data = &s->program[pc & 0xff];

            if (!psp2_msif_seq_tpc(s, tpc, data, words)) {
                return false;
            }
            pc = (pc + words) & 0xff;
            continue;
        }
        if (instruction == 0x62a9) {
            stw_le_p(s->regs + 0x28, bswap16(reg[6]));
            continue;
        }
        switch (instruction) {
        case 0x0000:
        case 0x0204:
        case 0x0308:
        case 0x030b:
        case 0x0803:
        case 0x0b03:
            continue;
        case 0x6084:
            pc = (pc + 1) & 0xff;
            continue;
        case 0x8460:
            condition = lduw_le_p(s->regs + 0x10) == 0;
            pc = (pc + 1) & 0xff;
            continue;
        default:
            return false;
        }
    }
    return false;
}

static void psp2_msif_reset_state(Psp2MsifState *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    s->command_fifo_len = 0;
    /* A Memory Stick PRO with the serial interface, category and class 0 (0x81000700). */
    memset(s->card_regs, 0, sizeof(s->card_regs));
    s->card_regs[MS_REG_TYPE] = MS_TYPE_PRO;
    s->card_regs[MS_REG_INT] = MS_INT_CED;
    s->read_addr = s->read_len = s->write_addr = s->write_len = 0;
    s->tpc_active = false;
    s->pio_command = 0;
    s->pio_count = 0;
    qemu_irq_lower(s->smshc_irq);
    if (s->enabled) {
        stw_le_p(s->regs + PSP2_MSIF_STATUS,
                 PSP2_MSIF_STATUS_READY | PSP2_MSIF_STATUS_FIFO_READY);
    }
}

void psp2_msif_set_enabled(bool enabled)
{
    if (!psp2_msif || psp2_msif->enabled == enabled) {
        return;
    }
    QEMU_LOCK_GUARD(&psp2_msif->lock);
    psp2_msif->enabled = enabled;
    /* Reset assertion clears the controller.  Ungating exposes its idle
     * READY/FIFO_READY state; no transaction is fabricated on transition. */
    psp2_msif_reset_state(psp2_msif);
}

void psp2_msif_set_devnull_enabled(bool enabled)
{
    if (!psp2_msif || psp2_msif->devnull_enabled == enabled) {
        return;
    }
    psp2_msif->devnull_enabled = enabled;
    memory_region_set_enabled(&psp2_msif->devnull, enabled);
}

static uint64_t psp2_msif_read_locked(Psp2MsifState *s, hwaddr addr,
                                      unsigned size)
{

    if (addr + size > PSP2_MSIF_SIZE) {
        return 0;
    }
    if (addr == PSP2_MSIF_DATA_FIFO && s->tpc_active && psp2_msif_tpc_is_read(s->tpc_code)) {
        uint64_t value = psp2_msif_load(s->tpc_data + MIN(s->tpc_pos, 0x200), size);

        s->tpc_pos += size;
        if (s->tpc_pos >= s->tpc_len) {
            if (s->tpc_code == MS_TPC_READ_LONG_DATA && s->pio_command) {
                psp2_msif_pio_next(s, s->pio_ok);
            } else if (s->auth_command == 0x49 || s->auth_command == 0x4b) {
                psp2_msif_card_int(s, MS_INT_CED);
            }
            psp2_msif_tpc_done(s);
        }
        return value;
    }
    return psp2_msif_load(s->regs + addr, size);
}

static uint64_t psp2_msif_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2MsifState *s = opaque;

    if (addr + size > PSP2_MSIF_SIZE) {
        return 0;
    }
    WITH_QEMU_LOCK_GUARD(&s->lock) {
        if (addr != PSP2_MSIF_DATA_FIFO) {
            return psp2_msif_load(s->regs + addr, size);
        }
        /* Mid-TPC FIFO data; the last read ends the TPC and raises an INT. */
        if (s->tpc_active && psp2_msif_tpc_is_read(s->tpc_code) &&
            s->tpc_pos + size < s->tpc_len) {
            uint64_t value = psp2_msif_load(s->tpc_data + s->tpc_pos, size);

            s->tpc_pos += size;
            return value;
        }
    }

    BQL_LOCK_GUARD();
    QEMU_LOCK_GUARD(&s->lock);
    return psp2_msif_read_locked(s, addr, size);
}

static void psp2_msif_write_locked(Psp2MsifState *s, hwaddr addr,
                                   uint64_t value, unsigned size);

static void psp2_msif_write(void *opaque, hwaddr addr, uint64_t value,
                            unsigned size)
{
    Psp2MsifState *s = opaque;

    BQL_LOCK_GUARD();
    QEMU_LOCK_GUARD(&s->lock);
    psp2_msif_write_locked(s, addr, value, size);
}

static void psp2_msif_write_locked(Psp2MsifState *s, hwaddr addr,
                                   uint64_t value, unsigned size)
{

    if (addr + size > PSP2_MSIF_SIZE) {
        return;
    }
    if (addr == PSP2_MSIF_STATUS) {
        /* The handler writes back what it read: that clears the events it took. */
        uint16_t status = lduw_le_p(s->regs + PSP2_MSIF_STATUS);
        uint16_t taken = value & (PSP2_MSIF_STATUS_CARD_INT | PSP2_MSIF_STATUS_INT_MASK |
                                  PSP2_MSIF_STATUS_TIMEOUT | PSP2_MSIF_STATUS_CRC_ERROR);

        if (taken & PSP2_MSIF_STATUS_CARD_INT) {
            taken |= PSP2_MSIF_STATUS_INT_MASK;
        }
        stw_le_p(s->regs + PSP2_MSIF_STATUS, status & ~taken);
        qemu_irq_lower(s->smshc_irq);
        return;
    }
    if (addr == PSP2_MSIF_DATA_FIFO) {
        if (s->tpc_active && !psp2_msif_tpc_is_read(s->tpc_code)) {
            psp2_msif_store(s->tpc_data + MIN(s->tpc_pos, 0x200), value, size);
            s->tpc_pos += size;
            if (s->tpc_pos >= s->tpc_len) {
                psp2_msif_tpc_written(s);
            }
        }
        return;
    }
    psp2_msif_store(s->regs + addr, value, size);

    if (addr == 0x02 && size >= 2) {
        s->program_write_pc = lduw_le_p(s->regs + 0x02) & 0xff;
    }
    if (addr == 0x20 && size >= 2) {
        for (unsigned byte = 0; byte + 1 < size; byte += 2) {
            s->program[s->program_write_pc++ & 0xff] = value >> (byte * 8);
        }
    }

    if (addr == 0x04 && (lduw_le_p(s->regs + 0x04) & 1)) {
        /* 0x81000a74 sets bit 0 and polls for it to clear before any card access, saving
         * +0xa0 across it: a controller reset that ends by itself. It is immediate here. */
        stw_le_p(s->regs + 0x04, lduw_le_p(s->regs + 0x04) & ~1);
    }
    if (addr == PSP2_MSIF_COMMAND_FIFO) {
        for (unsigned i = 0; i < size &&
             s->command_fifo_len < sizeof(s->command_fifo); i++) {
            s->command_fifo[s->command_fifo_len++] = value >> (i * 8);
        }
    }
    if (addr == PSP2_MSIF_TPC && size >= 2) {
        psp2_msif_tpc_start(s, lduw_le_p(s->regs + PSP2_MSIF_TPC));
    }

    if (addr == PSP2_MSIF_SYSTEM && size >= 2 &&
        (lduw_le_p(s->regs + PSP2_MSIF_SYSTEM) & 0x8000)) {
        psp2_msif_reset_state(s);
        return;
    }
    if (addr == PSP2_MSIF_COMMAND && size >= 2) {
        uint16_t command = lduw_le_p(s->regs + PSP2_MSIF_COMMAND);

        if (command & PSP2_MSIF_COMMAND_ACK) {
            command &= ~(PSP2_MSIF_COMMAND_ACK | PSP2_MSIF_COMMAND_DONE);
            stw_le_p(s->regs + PSP2_MSIF_COMMAND, command);
            qemu_irq_lower(s->smshc_irq);
        }
        if (command & PSP2_MSIF_COMMAND_START) {
            if (s->enabled) {
                uint8_t result;

                if (!psp2_msif_run_program(s, &result)) {
                    result = psp2_msif_memory_command(s) ? 0 : 4;
                }
                psp2_msif_complete(s, result);
            }
            /* +0x02 is where the microcode starts, which 0x810008cc writes after the
             * command bytes: the bytes belong to the command that consumed them. */
            s->command_fifo_len = 0;
        }
    }
}

static const MemoryRegionOps psp2_msif_ops = {
    .read = psp2_msif_read,
    .write = psp2_msif_write,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void psp2_msif_reset(DeviceState *dev)
{
    Psp2MsifState *s = PSP2_MSIF(dev);

    QEMU_LOCK_GUARD(&s->lock);
    s->enabled = false;
    s->devnull_enabled = false;
    s->auth_command = 0;
    s->auth_stage = 0;
    s->auth_response_len = 0;
    memset(s->program, 0, sizeof(s->program));
    s->program_write_pc = 0;
    memory_region_set_enabled(&s->devnull, false);
    psp2_msif_reset_state(s);
}

static void psp2_msif_realize(DeviceState *dev, Error **errp)
{
    Psp2MsifState *s = PSP2_MSIF(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    int ret;

    if (!s->blk) {
        error_setg(errp, "psp2-msif requires a card backing drive");
        return;
    }
    ret = blk_set_perm(s->blk, BLK_PERM_CONSISTENT_READ | BLK_PERM_WRITE,
                       BLK_PERM_ALL, errp);
    if (ret < 0) {
        return;
    }
    qemu_mutex_init(&s->lock);
    psp2_msif = s;
    memory_region_init_io(&s->iomem, OBJECT(s), &psp2_msif_ops, s,
                          TYPE_PSP2_MSIF, PSP2_MSIF_SIZE);
    memory_region_enable_lockless_io(&s->iomem);
    sysbus_init_mmio(sbd, &s->iomem);
    memory_region_init_io(&s->devnull, OBJECT(s), &psp2_msif_devnull_ops, s,
                          "psp2.msif-devnull", PSP2_MSIF_DEVNULL_SIZE);
    sysbus_init_mmio(sbd, &s->devnull);
    sysbus_init_irq(sbd, &s->ins_irq);
    sysbus_init_irq(sbd, &s->smshc_irq);
}

static const VMStateDescription vmstate_psp2_msif = {
    .name = TYPE_PSP2_MSIF,
    .version_id = 5,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(regs, Psp2MsifState, PSP2_MSIF_SIZE),
        VMSTATE_UINT8_ARRAY(command_fifo, Psp2MsifState, 256),
        VMSTATE_BOOL(enabled, Psp2MsifState),
        VMSTATE_BOOL(devnull_enabled, Psp2MsifState),
        VMSTATE_UINT32(command_fifo_len, Psp2MsifState),
        VMSTATE_UINT16_ARRAY_V(program, Psp2MsifState, 0x100, 4),
        VMSTATE_UINT16_V(program_write_pc, Psp2MsifState, 4),
        VMSTATE_UINT8_ARRAY(card_regs, Psp2MsifState, 256),
        VMSTATE_UINT8(read_addr, Psp2MsifState),
        VMSTATE_UINT8(read_len, Psp2MsifState),
        VMSTATE_UINT8(write_addr, Psp2MsifState),
        VMSTATE_UINT8(write_len, Psp2MsifState),
        VMSTATE_UINT8_ARRAY(tpc_data, Psp2MsifState, 0x208),
        VMSTATE_UINT32(tpc_len, Psp2MsifState),
        VMSTATE_UINT32(tpc_pos, Psp2MsifState),
        VMSTATE_UINT8(tpc_code, Psp2MsifState),
        VMSTATE_BOOL(tpc_active, Psp2MsifState),
        VMSTATE_UINT8_V(auth_command, Psp2MsifState, 3),
        VMSTATE_UINT8_V(auth_stage, Psp2MsifState, 3),
        VMSTATE_UINT8_ARRAY_V(auth_session, Psp2MsifState, 8, 3),
        VMSTATE_UINT8_ARRAY_V(auth_challenge, Psp2MsifState, 8, 3),
        VMSTATE_UINT8_ARRAY_V(auth_expected, Psp2MsifState, 8, 3),
        VMSTATE_UINT8_ARRAY_V(auth_response, Psp2MsifState, 64, 3),
        VMSTATE_UINT32_V(auth_response_len, Psp2MsifState, 3),
        VMSTATE_UINT8_V(pio_command, Psp2MsifState, 5),
        VMSTATE_UINT32_V(pio_sector, Psp2MsifState, 5),
        VMSTATE_UINT32_V(pio_count, Psp2MsifState, 5),
        VMSTATE_BOOL_V(pio_ok, Psp2MsifState, 5),
        VMSTATE_END_OF_LIST()
    },
};

static const Property psp2_msif_props[] = {
    DEFINE_PROP_DRIVE("drive", Psp2MsifState, blk),
};

static void psp2_msif_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = psp2_msif_realize;
    device_class_set_legacy_reset(dc, psp2_msif_reset);
    dc->vmsd = &vmstate_psp2_msif;
    device_class_set_props(dc, psp2_msif_props);
    dc->desc = "PlayStation Vita MSIF memory-card controller";
}

static const TypeInfo psp2_msif_info = {
    .name = TYPE_PSP2_MSIF,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Psp2MsifState),
    .class_init = psp2_msif_class_init,
};

static void psp2_msif_register_types(void)
{
    type_register_static(&psp2_msif_info);
}

type_init(psp2_msif_register_types)

void psp2_add_msif(MemoryRegion *sysmem, qemu_irq ins_irq, qemu_irq smshc_irq,
                   DriveInfo *dinfo)
{
    DeviceState *dev;

    if (!dinfo) {
        psp2_io_set_msif_present(false);
        return;
    }
    dev = qdev_new(TYPE_PSP2_MSIF);
    qdev_prop_set_drive_err(dev, "drive", blk_by_legacy_dinfo(dinfo),
                            &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0xE0900000);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, PSP2_MSIF_DEVNULL_PA);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, ins_irq);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 1, smshc_irq);
    psp2_io_set_msif_present(true);
}
