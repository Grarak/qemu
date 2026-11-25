/*
 * SD Memory Card emulation as defined in the "SD Memory Card Physical
 * layer specification, Version 2.00."
 *
 * eMMC emulation defined in "JEDEC Standard No. 84-A43"
 *
 * Copyright (c) 2006 Andrzej Zaborowski  <balrog@zabor.org>
 * Copyright (c) 2007 CodeSourcery
 * Copyright (c) 2018 Philippe Mathieu-Daudé
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
 * PARTICULAR PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/cutils.h"
#include "qemu/bswap.h"
#include "hw/core/irq.h"
#include "hw/core/registerfields.h"
#include "system/block-backend.h"
#include "hw/sd/sd.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "qemu/bitmap.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "net/net.h"
#include "qemu/guest-random.h"
#include "qemu/module.h"
#include "qemu/thread.h"
#include "system/memory.h"
#include "sdmmc-internal.h"
#include "trace.h"
#include "crypto/hmac.h"
#include "chardev/char-fe.h"

//#define DEBUG_SD 1

#define SDSC_MAX_CAPACITY   (2 * GiB)

#define INVALID_ADDRESS     UINT32_MAX

typedef enum {
    sd_r0 = 0,    /* no response */
    sd_r1,        /* normal response command */
    spi_r2,       /* STATUS */
    sd_r2_i,      /* CID register */
    sd_r2_s,      /* CSD register */
    sd_r3,        /* OCR register */
    sd_r6 = 6,    /* Published RCA response */
    sd_r7,        /* Operating voltage */
    sd_r1b = -1,
    sd_illegal = -2,
} sd_rsp_type_t;

typedef enum {
    sd_spi,
    sd_bc,     /* broadcast -- no response */
    sd_bcr,    /* broadcast with response */
    sd_ac,     /* addressed -- no data transfer */
    sd_adtc,   /* addressed with data transfer */
} sd_cmd_type_t;

enum SDCardModes {
    sd_inactive,
    sd_card_identification_mode,
    sd_data_transfer_mode,
};

enum SDCardStates {
    sd_waitirq_state        = -2, /* emmc */
    sd_inactive_state       = -1,

    sd_idle_state           = 0,
    sd_ready_state          = 1,
    sd_identification_state = 2,
    sd_standby_state        = 3,
    sd_transfer_state       = 4,
    sd_sendingdata_state    = 5,
    sd_receivingdata_state  = 6,
    sd_programming_state    = 7,
    sd_disconnect_state     = 8,
    sd_bus_test_state       = 9,  /* emmc */
    sd_sleep_state          = 10, /* emmc */
    sd_io_state             = 15  /* sd */
};

#define SDMMC_CMD_MAX 64

typedef sd_rsp_type_t (*sd_cmd_handler)(SDState *sd, SDRequest req);

typedef struct SDProto {
    const char *name;
    struct {
        const unsigned class;
        const sd_cmd_type_t type;
        const char *name;
        sd_cmd_handler handler;
    } cmd[SDMMC_CMD_MAX], acmd[SDMMC_CMD_MAX];
} SDProto;

#define RPMB_STUFF_LEN      196
#define RPMB_KEY_MAC_LEN    32
#define RPMB_DATA_LEN       256     /* one RPMB block is half a sector */
#define RPMB_NONCE_LEN      16
#define RPMB_HASH_LEN       284

typedef struct QEMU_PACKED {
    uint8_t stuff_bytes[RPMB_STUFF_LEN];
    uint8_t key_mac[RPMB_KEY_MAC_LEN];
    uint8_t data[RPMB_DATA_LEN];
    uint8_t nonce[RPMB_NONCE_LEN];
    uint32_t write_counter;
    uint16_t address;
    uint16_t block_count;
    uint16_t result;
    uint16_t req_resp;
} RPMBDataFrame;

QEMU_BUILD_BUG_MSG(sizeof(RPMBDataFrame) != 512,
                   "invalid RPMBDataFrame size");

struct SDState {
    DeviceState parent_obj;

    /* SD Memory Card Registers */
    uint32_t ocr;
    uint8_t scr[8];
    uint8_t cid[16];
    uint8_t csd[16];
    uint16_t rca;
    uint32_t card_status;
    uint8_t sd_status[64];
    union {
        uint8_t ext_csd[512];
        struct {
            uint8_t ext_csd_rw[192]; /* Modes segment */
            uint8_t ext_csd_ro[320]; /* Properties segment */
        };
    };

    /* Static properties */

    uint8_t spec_version;
    uint64_t boot_part_size;
    uint64_t rpmb_part_size;
    BlockBackend *blk;
    uint8_t boot_config;

    const SDProto *proto;

    /* Runtime changeables */

    int32_t state;    /* current card state, one of SDCardStates */
    uint32_t vhs;
    bool wp_switch;
    unsigned long *wp_group_bmap;
    int32_t wp_group_bits;
    uint64_t size;
    uint32_t blk_len;
    uint32_t multi_blk_cnt;
    uint32_t erase_start;
    uint32_t erase_end;
    uint8_t pwd[16];
    uint32_t pwd_len;
    uint8_t function_group[6];
    uint8_t current_cmd;
    const char *last_cmd_name;
    /* True if we will handle the next command as an ACMD. Note that this does
     * *not* track the APP_CMD status bit!
     */
    bool expecting_acmd;
    uint32_t blk_written;

    uint64_t data_start;
    uint32_t data_offset;
    size_t data_size;
    uint8_t data[512];
    /* Host-side read-ahead for READ_MULTIPLE_BLOCK, keyed by backend offset */
    uint8_t *read_ahead;
    uint64_t read_ahead_start;
    uint64_t read_ahead_len;
    struct {
        uint32_t write_counter;
        uint8_t key[RPMB_KEY_MAC_LEN];
        uint8_t key_set;
        RPMBDataFrame result;
    } rpmb;
    QEMUTimer *ocr_power_timer;
    uint8_t dat_lines;
    bool cmd_line;
    char *preset_auth_key;
};

static void sd_realize(DeviceState *dev, Error **errp);
static void sd_read_ahead_drop(SDState *sd);

static const SDProto sd_proto_spi;
static const SDProto sd_proto_emmc;

static bool sd_is_spi(SDState *sd)
{
    return sd->proto == &sd_proto_spi;
}

static bool sd_is_emmc(SDState *sd)
{
    return sd->proto == &sd_proto_emmc;
}

static const char *sd_version_str(enum SDPhySpecificationVersion version)
{
    static const char *sdphy_version[] = {
        [SD_PHY_SPECv2_00_VERS]     = "v2.00",
        [SD_PHY_SPECv3_01_VERS]     = "v3.01",
    };
    if (version >= ARRAY_SIZE(sdphy_version)) {
        return "unsupported version";
    }
    return sdphy_version[version];
}

static const char *sd_mode_name(enum SDCardModes mode)
{
    static const char *mode_name[] = {
        [sd_inactive]                   = "inactive",
        [sd_card_identification_mode]   = "identification",
        [sd_data_transfer_mode]         = "transfer",
    };
    assert(mode < ARRAY_SIZE(mode_name));
    return mode_name[mode];
}

static const char *sd_state_name(enum SDCardStates state)
{
    static const char *state_name[] = {
        [sd_idle_state]             = "idle",
        [sd_ready_state]            = "ready",
        [sd_identification_state]   = "identification",
        [sd_standby_state]          = "standby",
        [sd_transfer_state]         = "transfer",
        [sd_sendingdata_state]      = "sendingdata",
        [sd_bus_test_state]         = "bus-test",
        [sd_receivingdata_state]    = "receivingdata",
        [sd_programming_state]      = "programming",
        [sd_disconnect_state]       = "disconnect",
        [sd_sleep_state]            = "sleep",
        [sd_io_state]               = "i/o"
    };
    if (state == sd_inactive_state) {
        return "inactive";
    }
    if (state == sd_waitirq_state) {
        return "wait-irq";
    }
    assert(state < ARRAY_SIZE(state_name));
    return state_name[state];
}

static const char *sd_response_name(sd_rsp_type_t rsp)
{
    static const char *response_name[] = {
        [sd_r0]     = "RESP#0 (no response)",
        [sd_r1]     = "RESP#1 (normal cmd)",
        [spi_r2]    = "RESP#2 (STATUS reg)",
        [sd_r2_i]   = "RESP#2 (CID reg)",
        [sd_r2_s]   = "RESP#2 (CSD reg)",
        [sd_r3]     = "RESP#3 (OCR reg)",
        [sd_r6]     = "RESP#6 (RCA)",
        [sd_r7]     = "RESP#7 (operating voltage)",
    };
    if (rsp == sd_illegal) {
        return "ILLEGAL RESP";
    }
    if (rsp == sd_r1b) {
        rsp = sd_r1;
    }
    assert(rsp < ARRAY_SIZE(response_name));
    return response_name[rsp];
}

static const char *sd_cmd_name(SDState *sd, uint8_t cmd)
{
    static const char *cmd_abbrev[SDMMC_CMD_MAX] = {
        [18]    = "READ_MULTIPLE_BLOCK",
                                            [25]    = "WRITE_MULTIPLE_BLOCK",
    };
    const SDProto *sdp = sd->proto;

    if (sdp->cmd[cmd].handler) {
        assert(!cmd_abbrev[cmd]);
        return sdp->cmd[cmd].name;
    }
    return cmd_abbrev[cmd] ? cmd_abbrev[cmd] : "UNKNOWN_CMD";
}

static const char *sd_acmd_name(SDState *sd, uint8_t cmd)
{
    const SDProto *sdp = sd->proto;

    if (sdp->acmd[cmd].handler) {
        return sdp->acmd[cmd].name;
    }

    return "UNKNOWN_ACMD";
}

static uint8_t sd_get_dat_lines(SDState *sd)
{
    return sd->dat_lines;
}

static bool sd_get_cmd_line(SDState *sd)
{
    return sd->cmd_line;
}

static void sd_set_voltage(SDState *sd, uint16_t millivolts)
{
    trace_sdcard_set_voltage(millivolts);

    switch (millivolts) {
    case 3001 ... 3600: /* SD_VOLTAGE_3_3V */
    case 2001 ... 3000: /* SD_VOLTAGE_3_0V */
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "SD card voltage not supported: %.3fV",
                      millivolts / 1000.f);
    }
}

static enum SDCardModes sd_mode(SDState *sd)
{
    switch (sd->state) {
    case sd_inactive_state:
        return sd_inactive;
    case sd_idle_state:
    case sd_ready_state:
    case sd_identification_state:
        return sd_card_identification_mode;
    case sd_standby_state:
    case sd_transfer_state:
    case sd_sendingdata_state:
    case sd_receivingdata_state:
    case sd_programming_state:
    case sd_disconnect_state:
        return sd_data_transfer_mode;
    default:
        g_assert_not_reached();
    }
}

static uint8_t sd_crc7(const void *message, size_t width)
{
    int i, bit;
    uint8_t shift_reg = 0x00;
    const uint8_t *msg = (const uint8_t *)message;

    for (i = 0; i < width; i ++, msg ++)
        for (bit = 7; bit >= 0; bit --) {
            shift_reg <<= 1;
            if ((shift_reg >> 7) ^ ((*msg >> bit) & 1))
                shift_reg ^= 0x89;
        }

    return shift_reg;
}

/* Operation Conditions register */

#define OCR_POWER_DELAY_NS      500000 /* 0.5ms */

FIELD(OCR, VDD_VOLTAGE_WINDOW,          0, 24)
FIELD(OCR, VDD_VOLTAGE_WIN_LO,          0,  8)
FIELD(OCR, DUAL_VOLTAGE_CARD,           7,  1)
FIELD(OCR, VDD_VOLTAGE_WIN_HI,          8, 16)
FIELD(OCR, ACCEPT_SWITCH_1V8,          24,  1) /* Only UHS-I */
FIELD(OCR, UHS_II_CARD,                29,  1) /* Only UHS-II */
FIELD(OCR, CARD_CAPACITY,              30,  1) /* 0:SDSC, 1:SDHC/SDXC */
FIELD(OCR, CARD_POWER_UP,              31,  1)

#define ACMD41_ENQUIRY_MASK     0x00ffffff
#define ACMD41_R3_MASK          (R_OCR_VDD_VOLTAGE_WIN_HI_MASK \
                               | R_OCR_ACCEPT_SWITCH_1V8_MASK \
                               | R_OCR_UHS_II_CARD_MASK \
                               | R_OCR_CARD_CAPACITY_MASK \
                               | R_OCR_CARD_POWER_UP_MASK)

static void sd_ocr_powerup(void *opaque)
{
    SDState *sd = opaque;

    trace_sdcard_powerup();
    assert(!FIELD_EX32(sd->ocr, OCR, CARD_POWER_UP));

    /* card power-up OK */
    sd->ocr = FIELD_DP32(sd->ocr, OCR, CARD_POWER_UP, 1);

    if (sd->size > SDSC_MAX_CAPACITY) {
        sd->ocr = FIELD_DP32(sd->ocr, OCR, CARD_CAPACITY, 1);
    }
}

static void sd_set_ocr(SDState *sd)
{
    /* All voltages OK */
    sd->ocr = R_OCR_VDD_VOLTAGE_WIN_HI_MASK;
    if (sd_is_emmc(sd)) {
        sd->ocr |= R_OCR_DUAL_VOLTAGE_CARD_MASK; /* psp2: eMMC low voltage window */
    }

    if (sd_is_spi(sd)) {
        /*
         * We don't need to emulate power up sequence in SPI-mode.
         * Thus, the card's power up status bit should be set to 1 when reset.
         * The card's capacity status bit should also be set if SD card size
         * is larger than 2GB for SDHC support.
         */
        sd_ocr_powerup(sd);
    }
}

/* SD Configuration register */

static void sd_set_scr(SDState *sd)
{
    sd->scr[0] = 0 << 4;        /* SCR structure version 1.0 */
    sd->scr[0] |= 2;            /* Spec Version 2.00 or Version 3.0X */
    sd->scr[1] = (2 << 4)       /* SDSC Card (Security Version 1.01) */
                 | 0b0101;      /* 1-bit or 4-bit width bus modes */
    sd->scr[2] = 0x00;          /* Extended Security is not supported. */
    if (sd->spec_version >= SD_PHY_SPECv3_01_VERS) {
        sd->scr[2] |= 1 << 7;   /* Spec Version 3.0X */
    }
    sd->scr[3] = 0x00;
    /* reserved for manufacturer usage */
    sd->scr[4] = 0x00;
    sd->scr[5] = 0x00;
    sd->scr[6] = 0x00;
    sd->scr[7] = 0x00;
}

/* Card IDentification register */

#define MID     0xaa
#define OID     "XY"
#define PNM     "QEMU!"
#define PRV     0x01
#define MDT_YR  2006
#define MDT_MON 2

static void sd_set_cid(SDState *sd)
{
    sd->cid[0] = MID;       /* Fake card manufacturer ID (MID) */
    sd->cid[1] = OID[0];    /* OEM/Application ID (OID) */
    sd->cid[2] = OID[1];
    sd->cid[3] = PNM[0];    /* Fake product name (PNM) */
    sd->cid[4] = PNM[1];
    sd->cid[5] = PNM[2];
    sd->cid[6] = PNM[3];
    sd->cid[7] = PNM[4];
    sd->cid[8] = PRV;       /* Fake product revision (PRV) */
    stl_be_p(&sd->cid[9], 0xdeadbeef); /* Fake serial number (PSN) */
    sd->cid[13] = 0x00 |    /* Manufacture date (MDT) */
        ((MDT_YR - 2000) / 10);
    sd->cid[14] = ((MDT_YR % 10) << 4) | MDT_MON;
    sd->cid[15] = (sd_crc7(sd->cid, 15) << 1) | 1;
}

static void emmc_set_cid(SDState *sd)
{
    sd->cid[0] = MID;       /* Fake card manufacturer ID (MID) */
    sd->cid[1] = 0b01;      /* CBX: soldered BGA */
    sd->cid[2] = OID[0];    /* OEM/Application ID (OID) */
    sd->cid[3] = PNM[0];    /* Fake product name (PNM) */
    sd->cid[4] = PNM[1];
    sd->cid[5] = PNM[2];
    sd->cid[6] = PNM[3];
    sd->cid[7] = PNM[4];
    sd->cid[8] = PNM[4];
    sd->cid[9] = PRV;       /* Fake product revision (PRV) */
    stl_be_p(&sd->cid[10], 0xdeadbeef); /* Fake serial number (PSN) */
    sd->cid[14] = (MDT_MON << 4) | (MDT_YR - 1997); /* Manufacture date (MDT) */
    sd->cid[15] = (sd_crc7(sd->cid, 15) << 1) | 1;
}

/* Card-Specific Data register */

#define HWBLOCK_SHIFT   9        /* 512 bytes */
#define SECTOR_SHIFT    5        /* 16 kilobytes */
#define WPGROUP_SHIFT   7        /* 2 megs */
#define CMULT_SHIFT     9        /* 512 times HWBLOCK_SIZE */
#define WPGROUP_SIZE    (1 << (HWBLOCK_SHIFT + SECTOR_SHIFT + WPGROUP_SHIFT))

static const uint8_t sd_csd_rw_mask[16] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xfc, 0xfe,
};

static void emmc_set_ext_csd(SDState *sd, uint64_t size)
{
    uint32_t sectcount = size >> HWBLOCK_SHIFT;

    memset(sd->ext_csd, 0, sizeof(sd->ext_csd)); /* FIXME only RW at reset */

    /* Properties segment (RO) */
    sd->ext_csd[EXT_CSD_S_CMD_SET] = 0b1; /* supported command sets */
    sd->ext_csd[EXT_CSD_BOOT_INFO] = 0x0; /* Boot information */
                                     /* Boot partition size. 128KB unit */
    sd->ext_csd[EXT_CSD_BOOT_MULT] = sd->boot_part_size / (128 * KiB);
    sd->ext_csd[EXT_CSD_ACC_SIZE] = 0x1; /* Access size */
    sd->ext_csd[EXT_CSD_HC_ERASE_GRP_SIZE] = 0x01; /* HC Erase unit size */
    sd->ext_csd[EXT_CSD_ERASE_TIMEOUT_MULT] = 0x01; /* HC erase timeout */
    sd->ext_csd[EXT_CSD_REL_WR_SEC_C] = 0x1; /* Reliable write sector count */
    sd->ext_csd[EXT_CSD_HC_WP_GRP_SIZE] = 0x01; /* HC write protect group size */
    sd->ext_csd[EXT_CSD_S_C_VCC] = 0x01; /* Sleep current VCC  */
    sd->ext_csd[EXT_CSD_S_C_VCCQ] = 0x01; /* Sleep current VCCQ */
    sd->ext_csd[EXT_CSD_S_A_TIMEOUT] = 0x01; /* Sleep/Awake timeout */
    stl_le_p(&sd->ext_csd[EXT_CSD_SEC_CNT], sectcount); /* Sector count */
    sd->ext_csd[210] = 0x46; /* Min write perf for 8bit@52Mhz */
    sd->ext_csd[209] = 0x46; /* Min read perf for 8bit@52Mhz  */
    sd->ext_csd[208] = 0x46; /* Min write perf for 4bit@52Mhz */
    sd->ext_csd[207] = 0x46; /* Min read perf for 4bit@52Mhz */
    sd->ext_csd[206] = 0x46; /* Min write perf for 4bit@26Mhz */
    sd->ext_csd[205] = 0x46; /* Min read perf for 4bit@26Mhz */
    sd->ext_csd[EXT_CSD_CARD_TYPE] = 0b11;
    sd->ext_csd[EXT_CSD_STRUCTURE] = 2;
    sd->ext_csd[EXT_CSD_REV] = 5;
    sd->ext_csd[EXT_CSD_RPMB_MULT] = sd->rpmb_part_size / (128 * KiB);
    sd->ext_csd[EXT_CSD_PARTITION_SUPPORT] = 0b111;

    /* Mode segment (RW) */
    sd->ext_csd[EXT_CSD_PART_CONFIG] = sd->boot_config;
}

static void emmc_set_csd(SDState *sd, uint64_t size)
{
    int hwblock_shift = HWBLOCK_SHIFT;
    uint32_t sectsize = (1 << (SECTOR_SHIFT + 1)) - 1;
    uint32_t wpsize = (1 << (WPGROUP_SHIFT + 1)) - 1;

    sd->csd[0] = (3 << 6) | (4 << 2); /* Spec v4.3 with EXT_CSD */
    sd->csd[1] = (1 << 3) | 6; /* Asynchronous data access time: 1ms */
    sd->csd[2] = 0x00;
    sd->csd[3] = (1 << 3) | 3;; /* Maximum bus clock frequency: 100MHz */
    sd->csd[4] = 0x0f;
    if (size <= 2 * GiB) {
        /* use 1k blocks */
        uint32_t csize1k = (size >> (CMULT_SHIFT + 10)) - 1;
        sd->csd[5] = 0x5a;
        sd->csd[6] = 0x80 | ((csize1k >> 10) & 0xf);
        sd->csd[7] = (csize1k >> 2) & 0xff;
    } else { /* >= 2GB : size stored in ext CSD, block addressing */
        sd->csd[5] = 0x59;
        sd->csd[6] = 0x8f;
        sd->csd[7] = 0xff;
        sd->ocr = FIELD_DP32(sd->ocr, OCR, CARD_CAPACITY, 1);
    }
    sd->csd[8] = 0xff;
    sd->csd[9] = 0xfc |     /* Max. write current */
        ((CMULT_SHIFT - 2) >> 1);
    sd->csd[10] = 0x40 |    /* Erase sector size */
        (((CMULT_SHIFT - 2) << 7) & 0x80) | (sectsize >> 1);
    sd->csd[11] = 0x00 |    /* Write protect group size */
        ((sectsize << 7) & 0x80) | wpsize;
    sd->csd[12] = 0x90 |    /* Write speed factor */
        (hwblock_shift >> 2);
    sd->csd[13] = 0x20 |    /* Max. write data block length */
        ((hwblock_shift << 6) & 0xc0);
    sd->csd[14] = 0x00;
    sd->csd[15] = (sd_crc7(sd->csd, 15) << 1) | 1;
    emmc_set_ext_csd(sd, size);
}

static void sd_set_csd(SDState *sd, uint64_t size)
{
    int hwblock_shift = HWBLOCK_SHIFT;
    uint32_t csize;
    uint32_t sectsize = (1 << (SECTOR_SHIFT + 1)) - 1;
    uint32_t wpsize = (1 << (WPGROUP_SHIFT + 1)) - 1;

    /* To indicate 2 GiB card, BLOCK_LEN shall be 1024 bytes */
    if (size == SDSC_MAX_CAPACITY) {
        hwblock_shift += 1;
    }
    csize = (size >> (CMULT_SHIFT + hwblock_shift)) - 1;

    if (size <= SDSC_MAX_CAPACITY) { /* Standard Capacity SD */
        sd->csd[0] = 0x00;      /* CSD structure */
        sd->csd[1] = 0x26;      /* Data read access-time-1 */
        sd->csd[2] = 0x00;      /* Data read access-time-2 */
        sd->csd[3] = 0x32;      /* Max. data transfer rate: 25 MHz */
        sd->csd[4] = 0x5f;      /* Card Command Classes */
        sd->csd[5] = 0x50 |     /* Max. read data block length */
            hwblock_shift;
        sd->csd[6] = 0xe0 |     /* Partial block for read allowed */
            ((csize >> 10) & 0x03);
        sd->csd[7] = 0x00 |     /* Device size */
            ((csize >> 2) & 0xff);
        sd->csd[8] = 0x3f |     /* Max. read current */
            ((csize << 6) & 0xc0);
        sd->csd[9] = 0xfc |     /* Max. write current */
            ((CMULT_SHIFT - 2) >> 1);
        sd->csd[10] = 0x40 |    /* Erase sector size */
            (((CMULT_SHIFT - 2) << 7) & 0x80) | (sectsize >> 1);
        sd->csd[11] = 0x00 |    /* Write protect group size */
            ((sectsize << 7) & 0x80) | wpsize;
        sd->csd[12] = 0x90 |    /* Write speed factor */
            (hwblock_shift >> 2);
        sd->csd[13] = 0x20 |    /* Max. write data block length */
            ((hwblock_shift << 6) & 0xc0);
        sd->csd[14] = 0x00;     /* File format group */
    } else {                    /* SDHC */
        size /= 512 * KiB;
        size -= 1;
        sd->csd[0] = 0x40;
        sd->csd[1] = 0x0e;
        sd->csd[2] = 0x00;
        sd->csd[3] = 0x32;
        sd->csd[4] = 0x5b;
        sd->csd[5] = 0x59;
        sd->csd[6] = 0x00;
        st24_be_p(&sd->csd[7], size);
        sd->csd[10] = 0x7f;
        sd->csd[11] = 0x80;
        sd->csd[12] = 0x0a;
        sd->csd[13] = 0x40;
        sd->csd[14] = 0x00;
    }
    sd->csd[15] = (sd_crc7(sd->csd, 15) << 1) | 1;
}

/* Relative Card Address register */

static void sd_set_rca(SDState *sd, uint16_t value)
{
    trace_sdcard_set_rca(value);
    sd->rca = value;
}

static uint16_t sd_req_get_rca(SDState *s, SDRequest req)
{
    switch (s->proto->cmd[req.cmd].type) {
    case sd_ac:
    case sd_adtc:
        return req.arg >> 16;
    case sd_spi:
    default:
        g_assert_not_reached();
    }
}

static bool sd_req_rca_same(SDState *s, SDRequest req)
{
    return sd_req_get_rca(s, req) == s->rca;
}

/* Card Status register */

FIELD(CSR, AKE_SEQ_ERROR,               3,  1)
FIELD(CSR, APP_CMD,                     5,  1)
FIELD(CSR, FX_EVENT,                    6,  1)
FIELD(CSR, SWITCH_ERROR,                7,  1)
FIELD(CSR, READY_FOR_DATA,              8,  1)
FIELD(CSR, CURRENT_STATE,               9,  4)
FIELD(CSR, ERASE_RESET,                13,  1)
FIELD(CSR, CARD_ECC_DISABLED,          14,  1)
FIELD(CSR, WP_ERASE_SKIP,              15,  1)
FIELD(CSR, CSD_OVERWRITE,              16,  1)
FIELD(CSR, DEFERRED_RESPONSE,          17,  1)
FIELD(CSR, ERROR,                      19,  1)
FIELD(CSR, CC_ERROR,                   20,  1)
FIELD(CSR, CARD_ECC_FAILED,            21,  1)
FIELD(CSR, ILLEGAL_COMMAND,            22,  1)
FIELD(CSR, COM_CRC_ERROR,              23,  1)
FIELD(CSR, LOCK_UNLOCK_FAILED,         24,  1)
FIELD(CSR, CARD_IS_LOCKED,             25,  1)
FIELD(CSR, WP_VIOLATION,               26,  1)
FIELD(CSR, ERASE_PARAM,                27,  1)
FIELD(CSR, ERASE_SEQ_ERROR,            28,  1)
FIELD(CSR, BLOCK_LEN_ERROR,            29,  1)
FIELD(CSR, ADDRESS_ERROR,              30,  1)
FIELD(CSR, OUT_OF_RANGE,               31,  1)

/* Card status bits, split by clear condition:
 * A : According to the card current state
 * B : Always related to the previous command
 * C : Cleared by read
 */
#define CARD_STATUS_A           (R_CSR_READY_FOR_DATA_MASK \
                               | R_CSR_CARD_ECC_DISABLED_MASK \
                               | R_CSR_CARD_IS_LOCKED_MASK)
#define CARD_STATUS_B           (R_CSR_CURRENT_STATE_MASK \
                               | R_CSR_ILLEGAL_COMMAND_MASK \
                               | R_CSR_COM_CRC_ERROR_MASK)
#define CARD_STATUS_C           (R_CSR_AKE_SEQ_ERROR_MASK \
                               | R_CSR_APP_CMD_MASK \
                               | R_CSR_ERASE_RESET_MASK \
                               | R_CSR_WP_ERASE_SKIP_MASK \
                               | R_CSR_CSD_OVERWRITE_MASK \
                               | R_CSR_ERROR_MASK \
                               | R_CSR_CC_ERROR_MASK \
                               | R_CSR_CARD_ECC_FAILED_MASK \
                               | R_CSR_LOCK_UNLOCK_FAILED_MASK \
                               | R_CSR_WP_VIOLATION_MASK \
                               | R_CSR_ERASE_PARAM_MASK \
                               | R_CSR_ERASE_SEQ_ERROR_MASK \
                               | R_CSR_BLOCK_LEN_ERROR_MASK \
                               | R_CSR_ADDRESS_ERROR_MASK \
                               | R_CSR_OUT_OF_RANGE_MASK)

static void sd_set_cardstatus(SDState *sd)
{
    sd->card_status = READY_FOR_DATA;
}

static void sd_set_sdstatus(SDState *sd)
{
    memset(sd->sd_status, 0, 64);
}

static const uint8_t sd_tuning_block_pattern4[64] = {
    /*
     * See: Physical Layer Simplified Specification Version 3.01,
     * Table 4-2.
     */
    0xff, 0x0f, 0xff, 0x00,     0x0f, 0xfc, 0xc3, 0xcc,
    0xc3, 0x3c, 0xcc, 0xff,     0xfe, 0xff, 0xfe, 0xef,
    0xff, 0xdf, 0xff, 0xdd,     0xff, 0xfb, 0xff, 0xfb,
    0xbf, 0xff, 0x7f, 0xff,     0x77, 0xf7, 0xbd, 0xef,
    0xff, 0xf0, 0xff, 0xf0,     0x0f, 0xfc, 0xcc, 0x3c,
    0xcc, 0x33, 0xcc, 0xcf,     0xff, 0xef, 0xff, 0xee,
    0xff, 0xfd, 0xff, 0xfd,     0xdf, 0xff, 0xbf, 0xff,
    0xbb, 0xff, 0xf7, 0xff,     0xf7, 0x7f, 0x7b, 0xde
};

static int sd_req_crc_validate(SDRequest *req)
{
    uint8_t buffer[5];
    buffer[0] = 0x40 | req->cmd;
    stl_be_p(&buffer[1], req->arg);
    return 0;
    return sd_crc7(buffer, 5) != req->crc;  /* TODO */
}

static size_t sd_response_size(SDState *sd, sd_rsp_type_t rtype)
{
    switch (rtype) {
    case sd_r1:
    case sd_r1b:
        return sd_is_spi(sd) ? 1 : 4;

    case spi_r2:
        assert(sd_is_spi(sd));
        return 2;

    case sd_r2_i:
    case sd_r2_s:
        assert(!sd_is_spi(sd));
        return 16;

    case sd_r3:
    case sd_r7:
        return sd_is_spi(sd) ? 5 : 4;

    case sd_r6:
        assert(!sd_is_spi(sd));
        return 4;

    case sd_r0:
    case sd_illegal:
        return sd_is_spi(sd) ? 1 : 0;

    default:
        g_assert_not_reached();
    }
}

static void sd_response_r1_make(SDState *sd, uint8_t *response)
{
    if (sd_is_spi(sd)) {
        response[0] = sd->state == sd_idle_state;
        response[0] |= FIELD_EX32(sd->card_status, CSR, ERASE_RESET) << 1;
        response[0] |= FIELD_EX32(sd->card_status, CSR, ILLEGAL_COMMAND) << 2;
        response[0] |= FIELD_EX32(sd->card_status, CSR, COM_CRC_ERROR) << 3;
        response[0] |= FIELD_EX32(sd->card_status, CSR, ERASE_SEQ_ERROR) << 4;
        response[0] |= FIELD_EX32(sd->card_status, CSR, ADDRESS_ERROR) << 5;
        response[0] |= FIELD_EX32(sd->card_status, CSR, BLOCK_LEN_ERROR) << 6;
        response[0] |= 0 << 7;
    } else {
        stl_be_p(response, sd->card_status);
    }

    /* Clear the "clear on read" status bits */
    sd->card_status &= ~CARD_STATUS_C;
}

static void spi_response_r2_make(SDState *sd, uint8_t *resp)
{
    /* Prepend R1 */
    sd_response_r1_make(sd, resp);

    resp[1]  = FIELD_EX32(sd->card_status, CSR, CARD_IS_LOCKED) << 0;
    resp[1] |= (FIELD_EX32(sd->card_status, CSR, LOCK_UNLOCK_FAILED)
                || FIELD_EX32(sd->card_status, CSR, WP_ERASE_SKIP)) << 1;
    resp[1] |= FIELD_EX32(sd->card_status, CSR, ERROR) << 2;
    resp[1] |= FIELD_EX32(sd->card_status, CSR, CC_ERROR) << 3;
    resp[1] |= FIELD_EX32(sd->card_status, CSR, CARD_ECC_FAILED) << 4;
    resp[1] |= FIELD_EX32(sd->card_status, CSR, WP_VIOLATION) << 5;
    resp[1] |= FIELD_EX32(sd->card_status, CSR, ERASE_PARAM) << 6;
    resp[1] |= FIELD_EX32(sd->card_status, CSR, OUT_OF_RANGE) << 7;
}

static void sd_response_r3_make(SDState *sd, uint8_t *response)
{
    if (sd_is_spi(sd)) {
        /* Prepend R1 */
        sd_response_r1_make(sd, response);
        response++;
    }
    stl_be_p(response, sd->ocr & ACMD41_R3_MASK);
}

static void sd_response_r6_make(SDState *sd, uint8_t *response)
{
    uint16_t status;

    status = ((sd->card_status >> 8) & 0xc000) |
             ((sd->card_status >> 6) & 0x2000) |
              (sd->card_status & 0x1fff);
    sd->card_status &= ~(CARD_STATUS_C & 0xc81fff);
    stw_be_p(response + 0, sd->rca);
    stw_be_p(response + 2, status);
}

static void sd_response_r7_make(SDState *sd, uint8_t *response)
{
    if (sd_is_spi(sd)) {
        /* Prepend R1 */
        sd_response_r1_make(sd, response);
        response++;
    }
    stl_be_p(response, sd->vhs);
}

static uint32_t sd_blk_len(SDState *sd)
{
    if (FIELD_EX32(sd->ocr, OCR, CARD_CAPACITY)) {
        return 1 << HWBLOCK_SHIFT;
    }
    return sd->blk_len;
}

/*
 * This requires a disk image that has two boot partitions inserted at the
 * beginning of it, followed by an RPMB partition. The size of the boot
 * partitions is the "boot-partition-size" property, the one of the RPMB
 * partition is 'rpmb-partition-size'.
 */
static uint32_t sd_part_offset(SDState *sd)
{
    unsigned partition_access;

    if (!sd_is_emmc(sd)) {
        return 0;
    }

    partition_access = sd->ext_csd[EXT_CSD_PART_CONFIG]
                                 & EXT_CSD_PART_CONFIG_ACC_MASK;
    switch (partition_access) {
    case EXT_CSD_PART_CONFIG_ACC_DEFAULT:
        return sd->boot_part_size * 2 + sd->rpmb_part_size;
    case EXT_CSD_PART_CONFIG_ACC_BOOT1:
        return 0;
    case EXT_CSD_PART_CONFIG_ACC_BOOT2:
        return sd->boot_part_size * 1;
    case EXT_CSD_PART_CONFIG_ACC_RPMB:
        return sd->boot_part_size * 2;
    default:
         g_assert_not_reached();
    }
}

static uint64_t sd_req_get_address(SDState *sd, SDRequest req)
{
    uint64_t addr;

    if (FIELD_EX32(sd->ocr, OCR, CARD_CAPACITY)) {
        addr = (uint64_t) req.arg << HWBLOCK_SHIFT;
    } else {
        addr = req.arg;
    }
    trace_sdcard_req_addr(req.arg, addr);
    return addr;
}

static inline uint64_t sd_addr_to_wpnum(uint64_t addr)
{
    return addr >> (HWBLOCK_SHIFT + SECTOR_SHIFT + WPGROUP_SHIFT);
}

static void sd_reset(DeviceState *dev)
{
    SDState *sd = SDMMC_COMMON(dev);
    SDCardClass *sc = SDMMC_COMMON_GET_CLASS(sd);
    uint64_t size;
    uint64_t sect;

    trace_sdcard_reset();
    if (sd->blk) {
        blk_get_geometry(sd->blk, &sect);
    } else {
        sect = 0;
    }
    size = sect << HWBLOCK_SHIFT;
    if (sd_is_emmc(sd)) {
        size -= sd->boot_part_size * 2 + sd->rpmb_part_size;
    }

    sect = sd_addr_to_wpnum(size) + 1;

    sd->state = sd_idle_state;

    /* card registers */
    sd->rca = sd_is_emmc(sd) ? 0x0001 : 0x0000;
    sd->size = size;
    sd_set_ocr(sd);
    sd_set_scr(sd);
    sc->set_cid(sd);
    sc->set_csd(sd, size);
    sd_set_cardstatus(sd);
    sd_set_sdstatus(sd);

    g_free(sd->wp_group_bmap);
    sd->wp_switch = sd->blk ? !blk_is_writable(sd->blk) : false;
    sd->wp_group_bits = sect;
    sd->wp_group_bmap = bitmap_new(sd->wp_group_bits);
    memset(sd->function_group, 0, sizeof(sd->function_group));
    sd->erase_start = INVALID_ADDRESS;
    sd->erase_end = INVALID_ADDRESS;
    sd->blk_len = 0x200;
    sd->pwd_len = 0;
    sd->expecting_acmd = false;
    sd->dat_lines = 0xf;
    sd->cmd_line = true;
    sd->multi_blk_cnt = 0;
    sd_read_ahead_drop(sd);
}

static bool sd_get_inserted(SDState *sd)
{
    return sd->blk && blk_is_inserted(sd->blk);
}

static bool sd_get_readonly(SDState *sd)
{
    return sd->wp_switch;
}

static void sd_cardchange(void *opaque, bool load, Error **errp)
{
    SDState *sd = opaque;
    DeviceState *dev = DEVICE(sd);
    SDBus *sdbus;
    bool inserted = sd_get_inserted(sd);
    bool readonly = sd_get_readonly(sd);

    if (inserted) {
        trace_sdcard_inserted(readonly);
        sd_reset(dev);
    } else {
        trace_sdcard_ejected();
    }

    sdbus = SD_BUS(qdev_get_parent_bus(dev));
    sdbus_set_inserted(sdbus, inserted);
    if (inserted) {
        sdbus_set_readonly(sdbus, readonly);
    }
}

static const BlockDevOps sd_block_ops = {
    .change_media_cb = sd_cardchange,
};

static bool sd_ocr_vmstate_needed(void *opaque)
{
    SDState *sd = opaque;

    /* Include the OCR state (and timer) if it is not yet powered up */
    return !FIELD_EX32(sd->ocr, OCR, CARD_POWER_UP);
}

static const VMStateDescription sd_ocr_vmstate = {
    .name = "sd-card/ocr-state",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = sd_ocr_vmstate_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ocr, SDState),
        VMSTATE_TIMER_PTR(ocr_power_timer, SDState),
        VMSTATE_END_OF_LIST()
    },
};

static bool vmstate_needed_for_rpmb(void *opaque)
{
    SDState *sd = opaque;

    return sd->rpmb_part_size > 0;
}

static const VMStateDescription emmc_rpmb_vmstate = {
    .name = "sd-card/ext_csd_modes-state",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = vmstate_needed_for_rpmb,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(rpmb.result.key_mac, SDState, RPMB_KEY_MAC_LEN),
        VMSTATE_UINT8_ARRAY(rpmb.result.data, SDState, RPMB_DATA_LEN),
        VMSTATE_UINT8_ARRAY(rpmb.result.nonce, SDState, RPMB_NONCE_LEN),
        VMSTATE_UINT32(rpmb.result.write_counter, SDState),
        VMSTATE_UINT16(rpmb.result.address, SDState),
        VMSTATE_UINT16(rpmb.result.block_count, SDState),
        VMSTATE_UINT16(rpmb.result.result, SDState),
        VMSTATE_UINT16(rpmb.result.req_resp, SDState),
        VMSTATE_UINT32(rpmb.write_counter, SDState),
        VMSTATE_UINT8_ARRAY(rpmb.key, SDState, 32),
        VMSTATE_UINT8(rpmb.key_set, SDState),
        VMSTATE_END_OF_LIST()
    },
};

static bool vmstate_needed_for_emmc(void *opaque)
{
    SDState *sd = opaque;

    return sd_is_emmc(sd);
}

static const VMStateDescription emmc_extcsd_vmstate = {
    .name = "sd-card/ext_csd_modes-state",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = vmstate_needed_for_emmc,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(ext_csd_rw, SDState, 192),
        VMSTATE_END_OF_LIST()
    },
};

static int sd_vmstate_pre_load(void *opaque)
{
    SDState *sd = opaque;

    /* If the OCR state is not included (prior versions, or not
     * needed), then the OCR must be set as powered up. If the OCR state
     * is included, this will be replaced by the state restore.
     */
    sd_ocr_powerup(sd);
    sd_read_ahead_drop(sd);

    return 0;
}

static const VMStateDescription sd_vmstate = {
    .name = "sd-card",
    .version_id = 2,
    .minimum_version_id = 2,
    .pre_load = sd_vmstate_pre_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UNUSED(4),
        VMSTATE_INT32(state, SDState),
        VMSTATE_UINT8_ARRAY(cid, SDState, 16),
        VMSTATE_UINT8_ARRAY(csd, SDState, 16),
        VMSTATE_UINT16(rca, SDState),
        VMSTATE_UINT32(card_status, SDState),
        VMSTATE_PARTIAL_BUFFER(sd_status, SDState, 1),
        VMSTATE_UINT32(vhs, SDState),
        VMSTATE_BITMAP(wp_group_bmap, SDState, 0, wp_group_bits),
        VMSTATE_UINT32(blk_len, SDState),
        VMSTATE_UINT32(multi_blk_cnt, SDState),
        VMSTATE_UINT32(erase_start, SDState),
        VMSTATE_UINT32(erase_end, SDState),
        VMSTATE_UINT8_ARRAY(pwd, SDState, 16),
        VMSTATE_UINT32(pwd_len, SDState),
        VMSTATE_UINT8_ARRAY(function_group, SDState, 6),
        VMSTATE_UINT8(current_cmd, SDState),
        VMSTATE_BOOL(expecting_acmd, SDState),
        VMSTATE_UINT32(blk_written, SDState),
        VMSTATE_UINT64(data_start, SDState),
        VMSTATE_UINT32(data_offset, SDState),
        VMSTATE_UINT8_ARRAY(data, SDState, 512),
        VMSTATE_UNUSED_V(1, 512),
        VMSTATE_UNUSED(1),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &sd_ocr_vmstate,
        &emmc_extcsd_vmstate,
        &emmc_rpmb_vmstate,
        NULL
    },
};

static void sd_blk_read(SDState *sd, uint64_t addr, uint32_t len)
{
    trace_sdcard_read_block(addr, len);
    addr += sd_part_offset(sd);
    if (!sd->blk || blk_pread(sd->blk, addr, len, sd->data, 0) < 0) {
        fprintf(stderr, "sd_blk_read: read error on host side\n");
    }
}

/*
 * Each backend request costs far more than copying a block, so a multiple
 * block read fetches the blocks CMD23 announced, or SD_READ_AHEAD_BLOCKS for
 * an open-ended read, in one request. The window is keyed by backend offset,
 * so a partition switch needs no flush; every write drops it.
 */
#define SD_READ_AHEAD_BLOCKS 256

static void sd_read_ahead_drop(SDState *sd)
{
    sd->read_ahead_len = 0;
}

static void sd_blk_read_multiple(SDState *sd, uint64_t addr, uint32_t len)
{
    uint64_t offset = addr + sd_part_offset(sd);
    uint32_t blocks = sd->multi_blk_cnt ? sd->multi_blk_cnt
                                        : SD_READ_AHEAD_BLOCKS;
    uint64_t window = (uint64_t)len * MIN(blocks, SD_READ_AHEAD_BLOCKS);

    if (sd->read_ahead_len && offset >= sd->read_ahead_start &&
        offset - sd->read_ahead_start + len <= sd->read_ahead_len) {
        trace_sdcard_read_block(addr, len);
        memcpy(sd->data, sd->read_ahead + (offset - sd->read_ahead_start), len);
        return;
    }

    sd_read_ahead_drop(sd);
    if (sd->blk && window > len) {
        if (!sd->read_ahead) {
            sd->read_ahead = g_malloc(SD_READ_AHEAD_BLOCKS * sizeof(sd->data));
        }
        /* A window past the end of the image fails; read the block alone. */
        if (blk_pread(sd->blk, offset, window, sd->read_ahead, 0) >= 0) {
            trace_sdcard_read_block(addr, len);
            sd->read_ahead_start = offset;
            sd->read_ahead_len = window;
            memcpy(sd->data, sd->read_ahead, len);
            return;
        }
    }
    sd_blk_read(sd, addr, len);
}

static void sd_blk_write(SDState *sd, uint64_t addr, uint32_t len)
{
    trace_sdcard_write_block(addr, len);
    addr += sd_part_offset(sd);
    sd_read_ahead_drop(sd);
    if (!sd->blk || blk_pwrite(sd->blk, addr, len, sd->data, 0) < 0) {
        fprintf(stderr, "sd_blk_write: write error on host side\n");
    }
}

static bool rpmb_calc_hmac(SDState *sd, const RPMBDataFrame *frame,
                           unsigned int num_blocks, uint8_t *mac)
{
    g_autoptr(QCryptoHmac) hmac = NULL;
    size_t mac_len = RPMB_KEY_MAC_LEN;
    bool success = true;
    Error *err = NULL;
    uint64_t offset;

    hmac = qcrypto_hmac_new(QCRYPTO_HASH_ALGO_SHA256, sd->rpmb.key,
                            RPMB_KEY_MAC_LEN, &err);
    if (!hmac) {
        error_report_err(err);
        return false;
    }

    /*
     * This implies a read request because we only support single-block write
     * requests so far.
     */
    if (num_blocks > 1) {
        /*
         * Unfortunately, the underlying crypto libraries do not allow us to
         * migrate an active QCryptoHmac state. Therefore, we have to calculate
         * the HMAC in one run. To avoid buffering a complete read sequence in
         * SDState, reconstruct all frames except for the last one.
         */
        void *buf = sd->data;

        assert(RPMB_HASH_LEN <= sizeof(sd->data));

        /*
         * We will hash everything from data field to the end of RPMBDataFrame.
         */
        memcpy((uint8_t *)buf + RPMB_DATA_LEN,
               (uint8_t *)frame + offsetof(RPMBDataFrame, nonce),
               RPMB_HASH_LEN - RPMB_DATA_LEN);

        offset = lduw_be_p(&frame->address) * RPMB_DATA_LEN + sd_part_offset(sd);
        do {
            if (blk_pread(sd->blk, offset, RPMB_DATA_LEN, buf, 0) < 0) {
                error_report("sd_blk_read: read error on host side");
                success = false;
                break;
            }
            if (qcrypto_hmac_bytes(hmac, buf, RPMB_HASH_LEN, NULL, NULL,
                                   &err) < 0) {
                error_report_err(err);
                success = false;
                break;
            }
            offset += RPMB_DATA_LEN;
        } while (--num_blocks > 1);
    }

    if (success &&
        qcrypto_hmac_bytes(hmac, frame->data, RPMB_HASH_LEN, &mac,
                           &mac_len, &err) < 0) {
        error_report_err(err);
        success = false;
    }
    assert(!success || mac_len == RPMB_KEY_MAC_LEN);

    return success;
}

static void emmc_rpmb_blk_read(SDState *sd, uint64_t addr, uint32_t len)
{
    uint16_t resp = lduw_be_p(&sd->rpmb.result.req_resp);
    uint16_t result = lduw_be_p(&sd->rpmb.result.result);
    unsigned int curr_block = 0;

    if ((result & ~RPMB_RESULT_COUTER_EXPIRED) == RPMB_RESULT_OK &&
        resp == RPMB_RESP(RPMB_REQ_AUTH_DATA_READ)) {
        curr_block = lduw_be_p(&sd->rpmb.result.address);
        if (sd->rpmb.result.block_count == 0) {
            stw_be_p(&sd->rpmb.result.block_count, sd->multi_blk_cnt);
        } else {
            curr_block += lduw_be_p(&sd->rpmb.result.block_count);
            curr_block -= sd->multi_blk_cnt;
        }
        addr = curr_block * RPMB_DATA_LEN + sd_part_offset(sd);
        if (blk_pread(sd->blk, addr, RPMB_DATA_LEN,
                      sd->rpmb.result.data, 0) < 0) {
            error_report("sd_blk_read: read error on host side");
            memset(sd->rpmb.result.data, 0, sizeof(sd->rpmb.result.data));
            stw_be_p(&sd->rpmb.result.result,
                     RPMB_RESULT_READ_FAILURE
                     | (result & RPMB_RESULT_COUTER_EXPIRED));
        }
        if (sd->multi_blk_cnt == 1 &&
            !rpmb_calc_hmac(sd, &sd->rpmb.result,
                            lduw_be_p(&sd->rpmb.result.block_count),
                            sd->rpmb.result.key_mac)) {
            memset(sd->rpmb.result.data, 0, sizeof(sd->rpmb.result.data));
            stw_be_p(&sd->rpmb.result.result, RPMB_RESULT_AUTH_FAILURE);
        }
    } else if (!rpmb_calc_hmac(sd, &sd->rpmb.result, 1,
                               sd->rpmb.result.key_mac)) {
        memset(sd->rpmb.result.data, 0, sizeof(sd->rpmb.result.data));
        stw_be_p(&sd->rpmb.result.result, RPMB_RESULT_AUTH_FAILURE);
    }
    memcpy(sd->data, &sd->rpmb.result, sizeof(sd->rpmb.result));

    trace_sdcard_rpmb_read_block(resp, curr_block,
                                 lduw_be_p(&sd->rpmb.result.result));
}

static void emmc_rpmb_blk_write(SDState *sd, uint64_t addr, uint32_t len)
{
    RPMBDataFrame *frame = (RPMBDataFrame *)sd->data;
    uint16_t req = lduw_be_p(&frame->req_resp);
    uint8_t mac[RPMB_KEY_MAC_LEN];

    if (req == RPMB_REQ_READ_RESULT) {
        /* just return the current result register */
        goto exit;
    }
    memset(&sd->rpmb.result, 0, sizeof(sd->rpmb.result));
    memcpy(sd->rpmb.result.nonce, frame->nonce, sizeof(sd->rpmb.result.nonce));
    stw_be_p(&sd->rpmb.result.result, RPMB_RESULT_OK);
    stw_be_p(&sd->rpmb.result.req_resp, RPMB_RESP(req));

    if (!sd->rpmb.key_set && req != RPMB_REQ_PROGRAM_AUTH_KEY) {
        stw_be_p(&sd->rpmb.result.result, RPMB_RESULT_NO_AUTH_KEY);
        goto exit;
    }

    switch (req) {
    case RPMB_REQ_PROGRAM_AUTH_KEY:
        if (sd->rpmb.key_set) {
            stw_be_p(&sd->rpmb.result.result, RPMB_RESULT_WRITE_FAILURE);
            break;
        }
        memcpy(sd->rpmb.key, frame->key_mac, sizeof(sd->rpmb.key));
        sd->rpmb.key_set = 1;
        break;
    case RPMB_REQ_READ_WRITE_COUNTER:
        stl_be_p(&sd->rpmb.result.write_counter, sd->rpmb.write_counter);
        break;
    case RPMB_REQ_AUTH_DATA_WRITE:
        /* We only support single-block writes so far */
        if (sd->multi_blk_cnt != 1) {
            stw_be_p(&sd->rpmb.result.result, RPMB_RESULT_GENERAL_FAILURE);
            break;
        }
        if (sd->rpmb.write_counter == 0xffffffff) {
            stw_be_p(&sd->rpmb.result.result, RPMB_RESULT_WRITE_FAILURE);
            break;
        }
        if (!rpmb_calc_hmac(sd, frame, 1, mac) ||
            memcmp(frame->key_mac, mac, RPMB_KEY_MAC_LEN) != 0) {
            stw_be_p(&sd->rpmb.result.result, RPMB_RESULT_AUTH_FAILURE);
            break;
        }
        if (ldl_be_p(&frame->write_counter) != sd->rpmb.write_counter) {
            stw_be_p(&sd->rpmb.result.result, RPMB_RESULT_COUNTER_FAILURE);
            break;
        }
        sd->rpmb.result.address = frame->address;
        addr = lduw_be_p(&frame->address) * RPMB_DATA_LEN + sd_part_offset(sd);
        sd_read_ahead_drop(sd);
        if (blk_pwrite(sd->blk, addr, RPMB_DATA_LEN, frame->data, 0) < 0) {
            error_report("sd_blk_write: write error on host side");
            stw_be_p(&sd->rpmb.result.result, RPMB_RESULT_WRITE_FAILURE);
        } else {
            sd->rpmb.write_counter++;
        }
        stl_be_p(&sd->rpmb.result.write_counter, sd->rpmb.write_counter);
        break;
    case RPMB_REQ_AUTH_DATA_READ:
        sd->rpmb.result.address = frame->address;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "RPMB request %d not implemented\n", req);
        stw_be_p(&sd->rpmb.result.result, RPMB_RESULT_GENERAL_FAILURE);
        break;
    }
exit:
    if (sd->rpmb.write_counter == 0xffffffff) {
        stw_be_p(&sd->rpmb.result.result,
                 lduw_be_p(&sd->rpmb.result.result) | RPMB_RESULT_COUTER_EXPIRED);
    }
    trace_sdcard_rpmb_write_block(req, lduw_be_p(&sd->rpmb.result.result));
}

static void sd_erase(SDState *sd)
{
    uint64_t erase_start = sd->erase_start;
    uint64_t erase_end = sd->erase_end;
    bool sdsc = true;
    uint64_t wpnum;
    uint64_t erase_addr;
    int erase_len = 1 << HWBLOCK_SHIFT;

    trace_sdcard_erase(sd->erase_start, sd->erase_end);
    if (sd->erase_start == INVALID_ADDRESS
            || sd->erase_end == INVALID_ADDRESS) {
        sd->card_status |= ERASE_SEQ_ERROR;
        sd->erase_start = INVALID_ADDRESS;
        sd->erase_end = INVALID_ADDRESS;
        return;
    }

    if (FIELD_EX32(sd->ocr, OCR, CARD_CAPACITY)) {
        /* High capacity memory card: erase units are 512 byte blocks */
        erase_start <<= HWBLOCK_SHIFT;
        erase_end <<= HWBLOCK_SHIFT;
        sdsc = false;
    }

    if (erase_start > sd->size || erase_end > sd->size) {
        sd->card_status |= OUT_OF_RANGE;
        sd->erase_start = INVALID_ADDRESS;
        sd->erase_end = INVALID_ADDRESS;
        return;
    }

    sd->erase_start = INVALID_ADDRESS;
    sd->erase_end = INVALID_ADDRESS;
    sd->csd[14] |= 0x40;

    memset(sd->data, 0xff, erase_len);
    for (erase_addr = erase_start; erase_addr <= erase_end;
         erase_addr += erase_len) {
        if (sdsc) {
            /* Only SDSC cards support write protect groups */
            wpnum = sd_addr_to_wpnum(erase_addr);
            assert(wpnum < sd->wp_group_bits);
            if (test_bit(wpnum, sd->wp_group_bmap)) {
                sd->card_status |= WP_ERASE_SKIP;
                continue;
            }
        }
        sd_blk_write(sd, erase_addr, erase_len);
    }
}

static uint32_t sd_wpbits(SDState *sd, uint64_t addr)
{
    uint32_t i, wpnum;
    uint32_t ret = 0;

    wpnum = sd_addr_to_wpnum(addr);

    for (i = 0; i < 32; i++, wpnum++, addr += WPGROUP_SIZE) {
        if (addr >= sd->size) {
            /*
             * If the addresses of the last groups are outside the valid range,
             * then the corresponding write protection bits shall be set to 0.
             */
            continue;
        }
        assert(wpnum < sd->wp_group_bits);
        if (test_bit(wpnum, sd->wp_group_bmap)) {
            ret |= (1 << i);
        }
    }

    return ret;
}

enum ExtCsdAccessMode {
    EXT_CSD_ACCESS_MODE_COMMAND_SET = 0,
    EXT_CSD_ACCESS_MODE_SET_BITS    = 1,
    EXT_CSD_ACCESS_MODE_CLEAR_BITS  = 2,
    EXT_CSD_ACCESS_MODE_WRITE_BYTE  = 3
};

static void emmc_function_switch(SDState *sd, uint32_t arg)
{
    uint8_t access = extract32(arg, 24, 2);
    uint8_t index = extract32(arg, 16, 8);
    uint8_t value = extract32(arg, 8, 8);
    uint8_t b = sd->ext_csd[index];

    trace_sdcard_switch(access, index, value, extract32(arg, 0, 2));

    if (index >= 192) {
        qemu_log_mask(LOG_GUEST_ERROR, "MMC switching illegal offset\n");
        sd->card_status |= R_CSR_SWITCH_ERROR_MASK;
        return;
    }

    switch (access) {
    case EXT_CSD_ACCESS_MODE_COMMAND_SET:
        qemu_log_mask(LOG_UNIMP, "MMC Command set switching not supported\n");
        return;
    case EXT_CSD_ACCESS_MODE_SET_BITS:
        b |= value;
        break;
    case EXT_CSD_ACCESS_MODE_CLEAR_BITS:
        b &= ~value;
        break;
    case EXT_CSD_ACCESS_MODE_WRITE_BYTE:
        b = value;
        break;
    }

    if (index == EXT_CSD_PART_CONFIG) {
        uint8_t part = b & EXT_CSD_PART_CONFIG_ACC_MASK;

        if (((part == EXT_CSD_PART_CONFIG_ACC_BOOT1 ||
              part == EXT_CSD_PART_CONFIG_ACC_BOOT2) && !sd->boot_part_size) ||
            (part == EXT_CSD_PART_CONFIG_ACC_RPMB && !sd->rpmb_part_size)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "MMC switching to illegal partition\n");
            sd->card_status |= R_CSR_SWITCH_ERROR_MASK;
            return;
        }
    }

    trace_sdcard_ext_csd_update(index, sd->ext_csd[index], b);
    sd->ext_csd[index] = b;
}

static void sd_function_switch(SDState *sd, uint32_t arg)
{
    int i, mode, new_func;
    mode = !!(arg & 0x80000000);

    sd->data[0] = 0x00;     /* Maximum current consumption */
    sd->data[1] = 0x01;
    sd->data[2] = 0x80;     /* Supported group 6 functions */
    sd->data[3] = 0x01;
    sd->data[4] = 0x80;     /* Supported group 5 functions */
    sd->data[5] = 0x01;
    sd->data[6] = 0x80;     /* Supported group 4 functions */
    sd->data[7] = 0x01;
    sd->data[8] = 0x80;     /* Supported group 3 functions */
    sd->data[9] = 0x01;
    sd->data[10] = 0x80;    /* Supported group 2 functions */
    sd->data[11] = 0x43;
    sd->data[12] = 0x80;    /* Supported group 1 functions */
    sd->data[13] = 0x03;

    memset(&sd->data[14], 0, 3);
    for (i = 0; i < 6; i ++) {
        new_func = (arg >> (i * 4)) & 0x0f;
        if (mode && new_func != 0x0f)
            sd->function_group[i] = new_func;
        sd->data[16 - (i >> 1)] |= new_func << ((i % 2) * 4);
    }
    memset(&sd->data[17], 0, 47);
}

static inline bool sd_wp_addr(SDState *sd, uint64_t addr)
{
    return test_bit(sd_addr_to_wpnum(addr), sd->wp_group_bmap);
}

static void sd_lock_command(SDState *sd)
{
    int erase, lock, clr_pwd, set_pwd, pwd_len;
    erase = !!(sd->data[0] & 0x08);
    lock = sd->data[0] & 0x04;
    clr_pwd = sd->data[0] & 0x02;
    set_pwd = sd->data[0] & 0x01;

    if (sd->blk_len > 1)
        pwd_len = sd->data[1];
    else
        pwd_len = 0;

    if (lock) {
        trace_sdcard_lock();
    } else {
        trace_sdcard_unlock();
    }
    if (erase) {
        if (!(sd->card_status & CARD_IS_LOCKED) || sd->blk_len > 1 ||
                        set_pwd || clr_pwd || lock || sd->wp_switch ||
                        (sd->csd[14] & 0x20)) {
            sd->card_status |= LOCK_UNLOCK_FAILED;
            return;
        }
        bitmap_zero(sd->wp_group_bmap, sd->wp_group_bits);
        sd->csd[14] &= ~0x10;
        sd->card_status &= ~CARD_IS_LOCKED;
        sd->pwd_len = 0;
        /* Erasing the entire card here! */
        fprintf(stderr, "SD: Card force-erased by CMD42\n");
        return;
    }

    if (sd->blk_len < 2 + pwd_len ||
                    pwd_len <= sd->pwd_len ||
                    pwd_len > sd->pwd_len + 16) {
        sd->card_status |= LOCK_UNLOCK_FAILED;
        return;
    }

    if (sd->pwd_len && memcmp(sd->pwd, sd->data + 2, sd->pwd_len)) {
        sd->card_status |= LOCK_UNLOCK_FAILED;
        return;
    }

    pwd_len -= sd->pwd_len;
    if ((pwd_len && !set_pwd) ||
                    (clr_pwd && (set_pwd || lock)) ||
                    (lock && !sd->pwd_len && !set_pwd) ||
                    (!set_pwd && !clr_pwd &&
                     (((sd->card_status & CARD_IS_LOCKED) && lock) ||
                      (!(sd->card_status & CARD_IS_LOCKED) && !lock)))) {
        sd->card_status |= LOCK_UNLOCK_FAILED;
        return;
    }

    if (set_pwd) {
        memcpy(sd->pwd, sd->data + 2 + sd->pwd_len, pwd_len);
        sd->pwd_len = pwd_len;
    }

    if (clr_pwd) {
        sd->pwd_len = 0;
    }

    if (lock)
        sd->card_status |= CARD_IS_LOCKED;
    else
        sd->card_status &= ~CARD_IS_LOCKED;
}

static bool address_in_range(SDState *sd, const char *desc,
                             uint64_t addr, uint32_t length)
{
    if (addr + length > sd->size) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s offset %"PRIu64" > card %"PRIu64" [%%%u]\n",
                      desc, addr, sd->size, length);
        sd->card_status |= ADDRESS_ERROR;
        return false;
    }
    return true;
}

static sd_rsp_type_t sd_invalid_state_for_cmd(SDState *sd, SDRequest req)
{
    qemu_log_mask(LOG_GUEST_ERROR, "%s: CMD%i in a wrong state: %s (spec %s)\n",
                  sd->proto->name, req.cmd, sd_state_name(sd->state),
                  sd_version_str(sd->spec_version));

    return sd_illegal;
}

static sd_rsp_type_t sd_invalid_mode_for_cmd(SDState *sd, SDRequest req)
{
    qemu_log_mask(LOG_GUEST_ERROR, "%s: CMD%i in a wrong mode: %s (spec %s)\n",
                  sd->proto->name, req.cmd, sd_mode_name(sd_mode(sd)),
                  sd_version_str(sd->spec_version));

    return sd_illegal;
}

static sd_rsp_type_t sd_cmd_illegal(SDState *sd, SDRequest req)
{
    qemu_log_mask(LOG_GUEST_ERROR, "%s: Unknown CMD%i for spec %s\n",
                  sd->proto->name, req.cmd,
                  sd_version_str(sd->spec_version));

    return sd_illegal;
}

/* Commands that are recognised but not yet implemented. */
static sd_rsp_type_t sd_cmd_unimplemented(SDState *sd, SDRequest req)
{
    qemu_log_mask(LOG_UNIMP, "%s: CMD%i not implemented\n",
                  sd->proto->name, req.cmd);

    return sd_illegal;
}

static sd_rsp_type_t sd_cmd_optional(SDState *sd, SDRequest req)
{
    qemu_log_mask(LOG_UNIMP, "%s: Optional CMD%i not implemented\n",
                  sd->proto->name, req.cmd);

    return sd_illegal;
}

/* Configure fields for following sd_generic_write_data() calls */
static sd_rsp_type_t sd_cmd_to_receivingdata(SDState *sd, SDRequest req,
                                             uint64_t start, size_t size)
{
    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }
    sd->state = sd_receivingdata_state;
    sd->data_start = start;
    sd->data_offset = 0;
    /* sd->data[] used as receive buffer */
    sd->data_size = size ?: sizeof(sd->data);
    return sd_r1;
}

/* Configure fields for following sd_generic_read_data() calls */
static sd_rsp_type_t sd_cmd_to_sendingdata(SDState *sd, SDRequest req,
                                           uint64_t start,
                                           const void *data, size_t size)
{
    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }

    sd->state = sd_sendingdata_state;
    sd->data_start = start;
    sd->data_offset = 0;
    if (data) {
        assert(size > 0 && size <= sizeof(sd->data));
        memcpy(sd->data, data, size);
    }
    if (size) {
        sd->data_size = size;
    }
    return sd_r1;
}

/* CMD0 */
static sd_rsp_type_t sd_cmd_GO_IDLE_STATE(SDState *sd, SDRequest req)
{
    if (sd->state == sd_sleep_state) {
        switch (req.arg) {
        case 0x00000000:
        case 0xf0f0f0f0:
            break;
        default:
            return sd_r0;
        }
    }
    if (sd->state != sd_inactive_state) {
        sd->state = sd_idle_state;
        sd_reset(DEVICE(sd));
    }

    return sd_is_spi(sd) ? sd_r1 : sd_r0;
}

/* CMD2 */
static sd_rsp_type_t sd_cmd_ALL_SEND_CID(SDState *sd, SDRequest req)
{
    switch (sd->state) {
    case sd_ready_state:
        sd->state = sd_identification_state;
        return sd_r2_i;
    default:
        return sd_invalid_state_for_cmd(sd, req);
    }
}

/* CMD3 */
static sd_rsp_type_t sd_cmd_SEND_RELATIVE_ADDR(SDState *sd, SDRequest req)
{
    uint16_t random_rca;

    switch (sd->state) {
    case sd_identification_state:
    case sd_standby_state:
        sd->state = sd_standby_state;
        qemu_guest_getrandom_nofail(&random_rca, sizeof(random_rca));
        sd_set_rca(sd, random_rca);
        return sd_r6;

    default:
        return sd_invalid_state_for_cmd(sd, req);
    }
}

static sd_rsp_type_t emmc_cmd_SET_RELATIVE_ADDR(SDState *sd, SDRequest req)
{
    switch (sd->state) {
    case sd_identification_state:
    case sd_standby_state:
        sd->state = sd_standby_state;
        sd_set_rca(sd, req.arg >> 16);
        return sd_r1;

    default:
        return sd_invalid_state_for_cmd(sd, req);
    }
}

/* CMD5 */
static sd_rsp_type_t emmc_cmd_sleep_awake(SDState *sd, SDRequest req)
{
    bool do_sleep = extract32(req.arg, 15, 1);

    switch (sd->state) {
    case sd_sleep_state:
        if (!do_sleep) {
            /* Awake */
            sd->state = sd_standby_state;
        }
        return sd_r1b;

    case sd_standby_state:
        if (do_sleep) {
            sd->state = sd_sleep_state;
        }
        return sd_r1b;

    default:
        return sd_invalid_state_for_cmd(sd, req);
    }
}

/* CMD6 */
static sd_rsp_type_t sd_cmd_SWITCH_FUNCTION(SDState *sd, SDRequest req)
{
    if (sd_mode(sd) != sd_data_transfer_mode) {
        return sd_invalid_mode_for_cmd(sd, req);
    }
    if (sd_is_spi(sd)) {
        if (sd->state == sd_idle_state) {
            return sd_invalid_state_for_cmd(sd, req);
        }
    } else {
        if (sd->state != sd_transfer_state) {
            return sd_invalid_state_for_cmd(sd, req);
        }
    }

    sd_function_switch(sd, req.arg);
    return sd_cmd_to_sendingdata(sd, req, 0, NULL, 64);
}

static sd_rsp_type_t emmc_cmd_SWITCH(SDState *sd, SDRequest req)
{
    switch (sd->state) {
    case sd_transfer_state:
        sd->state = sd_programming_state;
        emmc_function_switch(sd, req.arg);
        sd->state = sd_transfer_state;
        return sd_r1b;
    default:
        return sd_invalid_state_for_cmd(sd, req);
    }
}

/* CMD7 */
static sd_rsp_type_t sd_cmd_DE_SELECT_CARD(SDState *sd, SDRequest req)
{
    bool same_rca = sd_req_rca_same(sd, req);

    switch (sd->state) {
    case sd_standby_state:
        if (!same_rca) {
            return sd_r0;
        }
        sd->state = sd_transfer_state;
        return sd_r1b;

    case sd_transfer_state:
    case sd_sendingdata_state:
        if (same_rca) {
            break;
        }
        sd->state = sd_standby_state;
        return sd_r1b;

    case sd_disconnect_state:
        if (!same_rca) {
            return sd_r0;
        }
        sd->state = sd_programming_state;
        return sd_r1b;

    case sd_programming_state:
        if (same_rca) {
            break;
        }
        sd->state = sd_disconnect_state;
        return sd_r1b;

    default:
        break;
    }
    return sd_invalid_state_for_cmd(sd, req);
}

/* CMD8 */
static sd_rsp_type_t sd_cmd_SEND_IF_COND(SDState *sd, SDRequest req)
{
    if (sd->state != sd_idle_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }
    sd->vhs = 0;

    /* No response if not exactly one VHS bit is set.  */
    if (!(req.arg >> 8) || (req.arg >> (ctz32(req.arg & ~0xff) + 1))) {
        return sd_is_spi(sd) ? sd_r7 : sd_r0;
    }

    /* Accept.  */
    sd->vhs = req.arg;
    return sd_r7;
}

/* CMD8 */
static sd_rsp_type_t emmc_cmd_SEND_EXT_CSD(SDState *sd, SDRequest req)
{
    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }

    return sd_cmd_to_sendingdata(sd, req, sd_req_get_address(sd, req),
                                 sd->ext_csd, sizeof(sd->ext_csd));
}

static sd_rsp_type_t spi_cmd_SEND_CxD(SDState *sd, SDRequest req,
                                      const void *data, size_t size)
{
    /*
     * XXX as of v10.1.0-rc1 command is reached in sd_idle_state,
     * so disable this check.
    if (sd->state != sd_standby_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }
    */

    /*
     * Since SPI returns CSD and CID on the DAT lines,
     * switch to sd_transfer_state.
     */
    sd->state = sd_transfer_state;

    return sd_cmd_to_sendingdata(sd, req, 0, data, size);
}

/* CMD9 */
static sd_rsp_type_t spi_cmd_SEND_CSD(SDState *sd, SDRequest req)
{
    return spi_cmd_SEND_CxD(sd, req, sd->csd, sizeof(sd->csd));
}

static sd_rsp_type_t sd_cmd_SEND_CSD(SDState *sd, SDRequest req)
{
    if (sd->state != sd_standby_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }

    return sd_req_rca_same(sd, req) ? sd_r2_s : sd_r0;
}

/* CMD10 */
static sd_rsp_type_t spi_cmd_SEND_CID(SDState *sd, SDRequest req)
{
    return spi_cmd_SEND_CxD(sd, req, sd->cid, sizeof(sd->cid));
}

static sd_rsp_type_t sd_cmd_SEND_CID(SDState *sd, SDRequest req)
{
    if (sd->state != sd_standby_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }

    return sd_req_rca_same(sd, req) ? sd_r2_i : sd_r0;
}

/* CMD12 */
static sd_rsp_type_t sd_cmd_STOP_TRANSMISSION(SDState *sd, SDRequest req)
{
    switch (sd->state) {
    case sd_sendingdata_state:
        sd->state = sd_transfer_state;
        return sd_r1b;
    case sd_receivingdata_state:
        sd->state = sd_programming_state;
        /* Bzzzzzzztt .... Operation complete.  */
        sd->state = sd_transfer_state;
        return sd_r1;
    default:
        return sd_invalid_state_for_cmd(sd, req);
    }
}

/* CMD13 */
static sd_rsp_type_t sd_cmd_SEND_STATUS(SDState *sd, SDRequest req)
{
    if (sd_mode(sd) != sd_data_transfer_mode) {
        return sd_invalid_mode_for_cmd(sd, req);
    }

    switch (sd->state) {
    case sd_standby_state:
    case sd_transfer_state:
    case sd_sendingdata_state:
    case sd_receivingdata_state:
    case sd_programming_state:
    case sd_disconnect_state:
        break;
    default:
        return sd_invalid_state_for_cmd(sd, req);
    }

    if (sd_is_spi(sd)) {
        return spi_r2;
    }

    return sd_req_rca_same(sd, req) ? sd_r1 : sd_r0;
}

/* CMD15 */
static sd_rsp_type_t sd_cmd_GO_INACTIVE_STATE(SDState *sd, SDRequest req)
{
    if (sd_mode(sd) != sd_data_transfer_mode) {
        return sd_invalid_mode_for_cmd(sd, req);
    }
    switch (sd->state) {
    case sd_standby_state:
    case sd_transfer_state:
    case sd_sendingdata_state:
    case sd_receivingdata_state:
    case sd_programming_state:
    case sd_disconnect_state:
        break;
    default:
        return sd_invalid_state_for_cmd(sd, req);
    }
    if (sd_req_rca_same(sd, req)) {
        sd->state = sd_inactive_state;
    }

    return sd_r0;
}

/* CMD16 */
static sd_rsp_type_t sd_cmd_SET_BLOCKLEN(SDState *sd, SDRequest req)
{
    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }
    if (req.arg > (1 << HWBLOCK_SHIFT)) {
        sd->card_status |= BLOCK_LEN_ERROR;
    } else {
        trace_sdcard_set_blocklen(req.arg);
        sd->blk_len = req.arg;
    }

    return sd_r1;
}

/* CMD17 */
static sd_rsp_type_t sd_cmd_READ_SINGLE_BLOCK(SDState *sd, SDRequest req)
{
    uint64_t addr;

    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }

    addr = sd_req_get_address(sd, req);
    if (!address_in_range(sd, "READ_SINGLE_BLOCK", addr, sd->blk_len)) {
        return sd_r1;
    }

    sd_blk_read(sd, addr, sd->blk_len);
    return sd_cmd_to_sendingdata(sd, req, addr, NULL, sd->blk_len);
}

/* CMD19 */
static sd_rsp_type_t sd_cmd_SEND_TUNING_BLOCK(SDState *sd, SDRequest req)
{
    if (sd->spec_version < SD_PHY_SPECv3_01_VERS) {
        return sd_cmd_illegal(sd, req);
    }

    return sd_cmd_to_sendingdata(sd, req, 0,
                                 sd_tuning_block_pattern4,
                                 sizeof(sd_tuning_block_pattern4));
}

/* CMD23 */
static sd_rsp_type_t sd_cmd_SET_BLOCK_COUNT(SDState *sd, SDRequest req)
{
    if (sd->spec_version < SD_PHY_SPECv3_01_VERS) {
        return sd_cmd_illegal(sd, req);
    }

    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }

    sd->multi_blk_cnt = req.arg;
    if (sd_is_emmc(sd)) {
        sd->multi_blk_cnt &= 0xffff;
    }
    trace_sdcard_set_block_count(sd->multi_blk_cnt);

    return sd_r1;
}

/* CMD24 */
static sd_rsp_type_t sd_cmd_WRITE_SINGLE_BLOCK(SDState *sd, SDRequest req)
{
    uint64_t addr;

    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }

    addr = sd_req_get_address(sd, req);
    if (!address_in_range(sd, "WRITE_SINGLE_BLOCK", addr, sd->blk_len)) {
        return sd_r1;
    }

    if (sd->size <= SDSC_MAX_CAPACITY) {
        if (sd_wp_addr(sd, addr)) {
            sd->card_status |= WP_VIOLATION;
        }
    }
    if (sd->csd[14] & 0x30) {
        sd->card_status |= WP_VIOLATION;
    }

    sd->blk_written = 0;
    return sd_cmd_to_receivingdata(sd, req, addr, sd->blk_len);
}

/* CMD26 */
static sd_rsp_type_t emmc_cmd_PROGRAM_CID(SDState *sd, SDRequest req)
{
    return sd_cmd_to_receivingdata(sd, req, 0, sizeof(sd->cid));
}

/* CMD27 */
static sd_rsp_type_t sd_cmd_PROGRAM_CSD(SDState *sd, SDRequest req)
{
    return sd_cmd_to_receivingdata(sd, req, 0, sizeof(sd->csd));
}

static sd_rsp_type_t sd_cmd_SET_CLR_WRITE_PROT(SDState *sd, SDRequest req,
                                               bool is_write)
{
    uint64_t addr;

    if (sd->size > SDSC_MAX_CAPACITY) {
        return sd_illegal;
    }

    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }

    addr = sd_req_get_address(sd, req);
    if (!address_in_range(sd, is_write ? "SET_WRITE_PROT" : "CLR_WRITE_PROT",
                          addr, 1)) {
        return sd_r1b;
    }

    sd->state = sd_programming_state;
    if (is_write) {
        set_bit(sd_addr_to_wpnum(addr), sd->wp_group_bmap);
    } else {
        clear_bit(sd_addr_to_wpnum(addr), sd->wp_group_bmap);
    }
    /* Bzzzzzzztt .... Operation complete.  */
    sd->state = sd_transfer_state;
    return sd_r1;
}

/* CMD28 */
static sd_rsp_type_t sd_cmd_SET_WRITE_PROT(SDState *sd, SDRequest req)
{
    return sd_cmd_SET_CLR_WRITE_PROT(sd, req, true);
}

/* CMD29 */
static sd_rsp_type_t sd_cmd_CLR_WRITE_PROT(SDState *sd, SDRequest req)
{
    return sd_cmd_SET_CLR_WRITE_PROT(sd, req, false);
}

/* CMD30 */
static sd_rsp_type_t sd_cmd_SEND_WRITE_PROT(SDState *sd, SDRequest req)
{
    uint64_t addr;
    uint32_t data;

    if (sd->size > SDSC_MAX_CAPACITY) {
        return sd_illegal;
    }

    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }

    addr = sd_req_get_address(sd, req);
    if (!address_in_range(sd, "SEND_WRITE_PROT", addr, sd->blk_len)) {
        return sd_r1;
    }

    data = sd_wpbits(sd, req.arg);
    return sd_cmd_to_sendingdata(sd, req, addr, &data, sizeof(data));
}

/* CMD32 */
static sd_rsp_type_t sd_cmd_ERASE_WR_BLK_START(SDState *sd, SDRequest req)
{
    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }
    sd->erase_start = req.arg;
    return sd_r1;
}

/* CMD33 */
static sd_rsp_type_t sd_cmd_ERASE_WR_BLK_END(SDState *sd, SDRequest req)
{
    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }
    sd->erase_end = req.arg;
    return sd_r1;
}

/* CMD38 */
static sd_rsp_type_t sd_cmd_ERASE(SDState *sd, SDRequest req)
{
    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }
    if (sd->csd[14] & 0x30) {
        sd->card_status |= WP_VIOLATION;
        return sd_r1b;
    }

    sd->state = sd_programming_state;
    sd_erase(sd);
    /* Bzzzzzzztt .... Operation complete.  */
    sd->state = sd_transfer_state;
    return sd_r1b;
}

/* CMD42 */
static sd_rsp_type_t sd_cmd_LOCK_UNLOCK(SDState *sd, SDRequest req)
{
    return sd_cmd_to_receivingdata(sd, req, 0, 0);
}

/* CMD55 */
static sd_rsp_type_t sd_cmd_APP_CMD(SDState *sd, SDRequest req)
{
    switch (sd->state) {
    case sd_ready_state:
    case sd_identification_state:
    case sd_inactive_state:
    case sd_sleep_state:
        return sd_invalid_state_for_cmd(sd, req);
    case sd_idle_state:
        if (!sd_is_spi(sd) && sd_req_get_rca(sd, req) != 0x0000) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "SD: illegal RCA 0x%04x for APP_CMD\n", req.cmd);
        }
        /* fall-through */
    default:
        break;
    }
    if (!sd_is_spi(sd) && !sd_req_rca_same(sd, req)) {
        return sd_r0;
    }
    sd->expecting_acmd = true;
    sd->card_status |= APP_CMD;

    return sd_r1;
}

/* CMD56 */
static sd_rsp_type_t sd_cmd_GEN_CMD(SDState *sd, SDRequest req)
{
    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }

    /* Vendor specific command: our model is RAZ/WI */
    if (req.arg & 1) {
        memset(sd->data, 0, sizeof(sd->data));
        return sd_cmd_to_sendingdata(sd, req, 0, NULL, 0);
    } else {
        return sd_cmd_to_receivingdata(sd, req, 0, 0);
    }
}

/* CMD58 */
static sd_rsp_type_t spi_cmd_READ_OCR(SDState *sd, SDRequest req)
{
    return sd_r3;
}

/* CMD59 */
static sd_rsp_type_t spi_cmd_CRC_ON_OFF(SDState *sd, SDRequest req)
{
    return sd_r1;
}

/* ACMD6 */
static sd_rsp_type_t sd_acmd_SET_BUS_WIDTH(SDState *sd, SDRequest req)
{
    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }

    sd->sd_status[0] &= 0x3f;
    sd->sd_status[0] |= (req.arg & 0x03) << 6;
    return sd_r1;
}

/* ACMD13 */
static sd_rsp_type_t sd_acmd_SD_STATUS(SDState *sd, SDRequest req)
{
    sd_rsp_type_t rsp;

    rsp = sd_cmd_to_sendingdata(sd, req, 0,
                                sd->sd_status, sizeof(sd->sd_status));
    if (sd_is_spi(sd) && rsp != sd_illegal) {
        return spi_r2;
    }
    return rsp;
}

/* ACMD22 */
static sd_rsp_type_t sd_acmd_SEND_NUM_WR_BLOCKS(SDState *sd, SDRequest req)
{
    return sd_cmd_to_sendingdata(sd, req, 0,
                                 &sd->blk_written, sizeof(sd->blk_written));
}

/* ACMD23 */
static sd_rsp_type_t sd_acmd_SET_WR_BLK_ERASE_COUNT(SDState *sd, SDRequest req)
{
    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }
    return sd_r1;
}

/* ACMD41 */
static sd_rsp_type_t sd_cmd_SEND_OP_COND(SDState *sd, SDRequest req)
{
    if (sd->state != sd_idle_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }

    /*
     * If it's the first ACMD41 since reset, we need to decide
     * whether to power up. If this is not an enquiry ACMD41,
     * we immediately report power on and proceed below to the
     * ready state, but if it is, we set a timer to model a
     * delay for power up. This works around a bug in EDK2
     * UEFI, which sends an initial enquiry ACMD41, but
     * assumes that the card is in ready state as soon as it
     * sees the power up bit set.
     */
    if (!FIELD_EX32(sd->ocr, OCR, CARD_POWER_UP)) {
        if ((req.arg & ACMD41_ENQUIRY_MASK) != 0) {
            timer_del(sd->ocr_power_timer);
            sd_ocr_powerup(sd);
        } else {
            trace_sdcard_inquiry_cmd41();
            if (!timer_pending(sd->ocr_power_timer)) {
                timer_mod_ns(sd->ocr_power_timer,
                             (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)
                              + OCR_POWER_DELAY_NS));
            }
        }
    }

    if (sd_is_spi(sd)) {
        sd->state = sd_ready_state;
        return sd_r1;
    } else {
        if (FIELD_EX32(sd->ocr & req.arg, OCR, VDD_VOLTAGE_WINDOW)) {
            /*
             * We accept any voltage.  10000 V is nothing.
             *
             * Once we're powered up, we advance straight to ready state
             * unless it's an enquiry ACMD41 (bits 23:0 == 0).
             */
            sd->state = sd_ready_state;
        }
        return sd_r3;
    }
}

/* ACMD42 */
static sd_rsp_type_t sd_acmd_SET_CLR_CARD_DETECT(SDState *sd, SDRequest req)
{
    if (sd->state != sd_transfer_state) {
        return sd_invalid_state_for_cmd(sd, req);
    }

    /* Bringing in the 50KOhm pull-up resistor... Done.  */
    return sd_r1;
}

/* ACMD51 */
static sd_rsp_type_t sd_acmd_SEND_SCR(SDState *sd, SDRequest req)
{
    return sd_cmd_to_sendingdata(sd, req, 0, sd->scr, sizeof(sd->scr));
}

static sd_rsp_type_t sd_normal_command(SDState *sd, SDRequest req)
{
    uint64_t addr;

    sd->last_cmd_name = sd_cmd_name(sd, req.cmd);
    /* CMD55 precedes an ACMD, so we are not interested in tracing it.
     * However there is no ACMD55, so we want to trace this particular case.
     */
    if (req.cmd != 55 || sd->expecting_acmd) {
        trace_sdcard_normal_command(sd->proto->name,
                                    sd->last_cmd_name, req.cmd,
                                    req.arg,
                                    sd_mode_name(sd_mode(sd)),
                                    sd_state_name(sd->state));
    }

    /* Not interpreting this as an app command */
    sd->card_status &= ~APP_CMD;

    /* CMD23 (set block count) must be immediately followed by CMD18 or CMD25
     * if not, its effects are cancelled */
    if (sd->multi_blk_cnt != 0 && !(req.cmd == 18 || req.cmd == 25)) {
        sd->multi_blk_cnt = 0;
    }

    if (sd->proto->cmd[req.cmd].class == 6 && FIELD_EX32(sd->ocr, OCR,
                                                         CARD_CAPACITY)) {
        /* Only Standard Capacity cards support class 6 commands */
        return sd_illegal;
    }

    if (sd->proto->cmd[req.cmd].handler) {
        return sd->proto->cmd[req.cmd].handler(sd, req);
    }

    switch (req.cmd) {
    /* Block read commands (Class 2) */
    case 18:  /* CMD18:  READ_MULTIPLE_BLOCK */
        addr = sd_req_get_address(sd, req);
        switch (sd->state) {
        case sd_transfer_state:

            if (!address_in_range(sd, "READ_BLOCK", addr, sd->blk_len)) {
                return sd_r1;
            }

            sd->state = sd_sendingdata_state;
            sd->data_start = addr;
            sd->data_offset = 0;
            return sd_r1;

        default:
            break;
        }
        break;

    /* Block write commands (Class 4) */
    case 25:  /* CMD25:  WRITE_MULTIPLE_BLOCK */
        addr = sd_req_get_address(sd, req);
        switch (sd->state) {
        case sd_transfer_state:

            if (!address_in_range(sd, "WRITE_BLOCK", addr, sd->blk_len)) {
                return sd_r1;
            }

            sd->state = sd_receivingdata_state;
            sd->data_start = addr;
            sd->data_offset = 0;
            sd->blk_written = 0;

            if (sd->size <= SDSC_MAX_CAPACITY) {
                if (sd_wp_addr(sd, sd->data_start)) {
                    sd->card_status |= WP_VIOLATION;
                }
            }
            if (sd->csd[14] & 0x30) {
                sd->card_status |= WP_VIOLATION;
            }
            return sd_r1;

        default:
            break;
        }
        break;

    default:
        qemu_log_mask(LOG_GUEST_ERROR, "SD: Unknown CMD%i\n", req.cmd);
        return sd_illegal;
    }

    return sd_invalid_state_for_cmd(sd, req);
}

static sd_rsp_type_t sd_app_command(SDState *sd,
                                    SDRequest req)
{
    sd->last_cmd_name = sd_acmd_name(sd, req.cmd);
    trace_sdcard_app_command(sd->proto->name, sd->last_cmd_name,
                             req.cmd, req.arg,
                             sd_mode_name(sd_mode(sd)),
                             sd_state_name(sd->state));
    sd->card_status |= APP_CMD;

    if (sd->proto->acmd[req.cmd].handler) {
        return sd->proto->acmd[req.cmd].handler(sd, req);
    }

    switch (req.cmd) {
    case 18:    /* Reserved for SD security applications */
    case 25:
    case 26:
    case 38:
    case 43 ... 49:
        /* Refer to the "SD Specifications Part3 Security Specification" for
         * information about the SD Security Features.
         */
        qemu_log_mask(LOG_UNIMP, "SD: CMD%i Security not implemented\n",
                      req.cmd);
        return sd_illegal;

    default:
        /* Fall back to standard commands.  */
        return sd_normal_command(sd, req);
    }

    qemu_log_mask(LOG_GUEST_ERROR, "SD: ACMD%i in a wrong state\n", req.cmd);
    return sd_illegal;
}

static bool cmd_valid_while_locked(SDState *sd, unsigned cmd)
{
    unsigned cmd_class;

    /* Valid commands in locked state:
     * basic class (0)
     * lock card class (7)
     * CMD16
     * implicitly, the ACMD prefix CMD55
     * ACMD41 and ACMD42
     * Anything else provokes an "illegal command" response.
     */
    if (sd->expecting_acmd) {
        return cmd == 41 || cmd == 42;
    }
    if (cmd == 16 || cmd == 55) {
        return true;
    }
    if (!sd->proto->cmd[cmd].handler) {
        return false;
    }
    cmd_class = sd->proto->cmd[cmd].class;

    return cmd_class == 0 || cmd_class == 7;
}

static size_t sd_do_command(SDState *sd, SDRequest *req,
                            uint8_t *response, size_t respsz)
{
    int last_state;
    sd_rsp_type_t rtype;
    int rsplen;

    if (!sd->blk || !blk_is_inserted(sd->blk)) {
        return 0;
    }

    if (sd->state == sd_inactive_state) {
        rtype = sd_illegal;
        goto send_response;
    }

    if (sd_req_crc_validate(req)) {
        sd->card_status |= COM_CRC_ERROR;
        rtype = sd_illegal;
        goto send_response;
    }

    if (req->cmd >= SDMMC_CMD_MAX) {
        qemu_log_mask(LOG_GUEST_ERROR, "SD: incorrect command 0x%02x\n",
                      req->cmd);
        req->cmd &= 0x3f;
    }

    if (sd->state == sd_sleep_state && req->cmd) {
        qemu_log_mask(LOG_GUEST_ERROR, "SD: Card is sleeping\n");
        rtype = sd_r0;
        goto send_response;
    }

    if (sd->card_status & CARD_IS_LOCKED) {
        if (!cmd_valid_while_locked(sd, req->cmd)) {
            sd->card_status |= ILLEGAL_COMMAND;
            sd->expecting_acmd = false;
            qemu_log_mask(LOG_GUEST_ERROR, "SD: Card is locked\n");
            rtype = sd_illegal;
            goto send_response;
        }
    }

    last_state = sd->state;

    if (sd->expecting_acmd) {
        sd->expecting_acmd = false;
        rtype = sd_app_command(sd, *req);
    } else {
        rtype = sd_normal_command(sd, *req);
    }

    if (rtype == sd_illegal) {
        sd->card_status |= ILLEGAL_COMMAND;
    } else {
        /* Valid command, we can update the 'state before command' bits.
         * (Do this now so they appear in r1 responses.)
         */
        sd->card_status = FIELD_DP32(sd->card_status, CSR,
                                     CURRENT_STATE, last_state);
    }

send_response:
    rsplen = sd_response_size(sd, rtype);
    assert(rsplen <= respsz);

    switch (rtype) {
    case sd_r1:
    case sd_r1b:
        sd_response_r1_make(sd, response);
        break;

    case spi_r2:
        spi_response_r2_make(sd, response);
        break;

    case sd_r2_i:
        memcpy(response, sd->cid, sizeof(sd->cid));
        break;

    case sd_r2_s:
        memcpy(response, sd->csd, sizeof(sd->csd));
        break;

    case sd_r3:
        sd_response_r3_make(sd, response);
        break;

    case sd_r6:
        sd_response_r6_make(sd, response);
        break;

    case sd_r7:
        sd_response_r7_make(sd, response);
        break;

    case sd_r0:
        /*
         * Invalid state transition, reset implementation
         * fields to avoid OOB abuse.
         */
        sd->data_start = 0;
        sd->data_offset = 0;
        /* fall-through */
    case sd_illegal:
        break;
    default:
        g_assert_not_reached();
    }
    trace_sdcard_response(sd_response_name(rtype), rsplen);

    if (rtype != sd_illegal) {
        /* Clear the "clear on valid command" status bits now we've
         * sent any response
         */
        sd->card_status &= ~CARD_STATUS_B;
    }

#ifdef DEBUG_SD
    qemu_hexdump(stderr, "Response", response, rsplen);
#endif

    sd->current_cmd = rtype == sd_illegal ? 0 : req->cmd;

    return rsplen;
}

/* Return true if buffer is consumed. Configured by sd_cmd_to_receivingdata() */
static bool sd_generic_write_data(SDState *sd, const void *buf, size_t *len)
{
    size_t to_write = MIN(sd->data_size - sd->data_offset, *len);

    memcpy(&sd->data[sd->data_offset], buf, to_write);
    sd->data_offset += to_write;
    *len = to_write;

    if (sd->data_offset >= sd->data_size) {
        sd->state = sd_transfer_state;
        return true;
    }
    return false;
}

/* Return true when buffer is consumed. Configured by sd_cmd_to_sendingdata() */
static bool sd_generic_read_data(SDState *sd, void *buf, size_t *len)
{
    size_t to_read = MIN(sd->data_size - sd->data_offset, *len);

    memcpy(buf, &sd->data[sd->data_offset], to_read);
    sd->data_offset += to_read;
    *len = to_read;

    if (sd->data_offset >= sd->data_size) {
        sd->state = sd_transfer_state;
        return true;
    }

    return false;
}

static void sdcard_write_data_dump(const char *proto, const char *cmd_desc,
                                   uint8_t cmd, uint32_t offset,
                                   const void *buf, size_t len)
{
    g_autoptr(GString) str = NULL;

    if (trace_event_get_state_backends(TRACE_SDCARD_WRITE_DATA)) {
        str = qemu_hexdump_line(NULL, buf, len, 8, 0);
        trace_sdcard_write_data(proto, cmd_desc, cmd, offset, str->str);
    }
}

static size_t sd_write_data(SDState *sd, const void *buf, size_t length)
{
    unsigned int partition_access;
    int i;
    const uint8_t *value = buf;

    if (!sd->blk || !blk_is_inserted(sd->blk)) {
        return length;
    }

    if (sd->state != sd_receivingdata_state) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: not in Receiving-Data state\n", __func__);
        return length;
    }

    if (sd->card_status & (ADDRESS_ERROR | WP_VIOLATION))
        return length;

    sdcard_write_data_dump(sd->proto->name,
                           sd->last_cmd_name,
                           sd->current_cmd, sd->data_offset, buf, length);
    switch (sd->current_cmd) {
    case 24:  /* CMD24:  WRITE_SINGLE_BLOCK */
        if (sd_generic_write_data(sd, buf, &length)) {
            /* TODO: Check CRC before committing */
            sd->state = sd_programming_state;
            sd_blk_write(sd, sd->data_start, sd->data_offset);
            sd->blk_written ++;
            sd->csd[14] |= 0x40;
            /* Bzzzzzzztt .... Operation complete.  */
            sd->state = sd_transfer_state;
        }
        break;

    case 25:  /* CMD25:  WRITE_MULTIPLE_BLOCK */
        /*
         * Only read one byte at a time. We will be called again with the
         * remaining.
         */
        length = 1;

        if (sd->data_offset == 0) {
            /* Start of the block - let's check the address is valid */
            if (!address_in_range(sd, "WRITE_MULTIPLE_BLOCK",
                                  sd->data_start, sd->blk_len)) {
                break;
            }
            if (sd->size <= SDSC_MAX_CAPACITY) {
                if (sd_wp_addr(sd, sd->data_start)) {
                    sd->card_status |= WP_VIOLATION;
                    break;
                }
            }
        }
        sd->data[sd->data_offset++] = value[0];
        if (sd->data_offset >= sd->blk_len) {
            /* TODO: Check CRC before committing */
            sd->state = sd_programming_state;
            partition_access = sd->ext_csd[EXT_CSD_PART_CONFIG]
                    & EXT_CSD_PART_CONFIG_ACC_MASK;
            if (partition_access == EXT_CSD_PART_CONFIG_ACC_RPMB) {
                emmc_rpmb_blk_write(sd, sd->data_start, sd->data_offset);
            } else {
                sd_blk_write(sd, sd->data_start, sd->data_offset);
            }
            sd->blk_written++;
            sd->data_start += sd->blk_len;
            sd->data_offset = 0;
            sd->csd[14] |= 0x40;

            /* Bzzzzzzztt .... Operation complete.  */
            if (sd->multi_blk_cnt != 0) {
                if (--sd->multi_blk_cnt == 0) {
                    /* Stop! */
                    sd->state = sd_transfer_state;
                    break;
                }
            }

            sd->state = sd_receivingdata_state;
        }
        break;

    case 26:  /* CMD26:  PROGRAM_CID */
        if (sd_generic_write_data(sd, buf, &length)) {
            /* TODO: Check CRC before committing */
            sd->state = sd_programming_state;
            for (i = 0; i < sizeof(sd->cid); i ++)
                if ((sd->cid[i] | 0x00) != sd->data[i])
                    sd->card_status |= CID_CSD_OVERWRITE;

            if (!(sd->card_status & CID_CSD_OVERWRITE))
                for (i = 0; i < sizeof(sd->cid); i ++) {
                    sd->cid[i] |= 0x00;
                    sd->cid[i] &= sd->data[i];
                }
            /* Bzzzzzzztt .... Operation complete.  */
            sd->state = sd_transfer_state;
        }
        break;

    case 27:  /* CMD27:  PROGRAM_CSD */
        if (sd_generic_write_data(sd, buf, &length)) {
            /* TODO: Check CRC before committing */
            sd->state = sd_programming_state;
            for (i = 0; i < sizeof(sd->csd); i ++)
                if ((sd->csd[i] | sd_csd_rw_mask[i]) !=
                    (sd->data[i] | sd_csd_rw_mask[i]))
                    sd->card_status |= CID_CSD_OVERWRITE;

            /* Copy flag (OTP) & Permanent write protect */
            if (sd->csd[14] & ~sd->data[14] & 0x60)
                sd->card_status |= CID_CSD_OVERWRITE;

            if (!(sd->card_status & CID_CSD_OVERWRITE))
                for (i = 0; i < sizeof(sd->csd); i ++) {
                    sd->csd[i] |= sd_csd_rw_mask[i];
                    sd->csd[i] &= sd->data[i];
                }
            /* Bzzzzzzztt .... Operation complete.  */
            sd->state = sd_transfer_state;
        }
        break;

    case 42:  /* CMD42:  LOCK_UNLOCK */
        if (sd_generic_write_data(sd, buf, &length)) {
            /* TODO: Check CRC before committing */
            sd->state = sd_programming_state;
            sd_lock_command(sd);
            /* Bzzzzzzztt .... Operation complete.  */
            sd->state = sd_transfer_state;
        }
        break;

    case 56:  /* CMD56:  GEN_CMD */
        sd_generic_write_data(sd, buf, &length);
        break;

    default:
        g_assert_not_reached();
    }

    return length;
}

static size_t sd_read_data(SDState *sd, void *buf, size_t length)
{
    /* TODO: Append CRCs */
    const uint8_t dummy_byte = 0x00;
    unsigned int partition_access;
    uint32_t io_len;
    uint8_t *value = buf;

    if (!sd->blk || !blk_is_inserted(sd->blk)) {
        memset(buf, dummy_byte, length);
        return length;
    }

    if (sd->state != sd_sendingdata_state) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: not in Sending-Data state\n", __func__);
        memset(buf, dummy_byte, length);
        return length;
    }

    if (sd->card_status & (ADDRESS_ERROR | WP_VIOLATION)) {
        memset(buf, dummy_byte, length);
        return length;
    }

    io_len = sd_blk_len(sd);

    trace_sdcard_read_data(sd->proto->name,
                           sd->last_cmd_name, sd->current_cmd,
                           sd->data_offset, sd->data_size, io_len);
    switch (sd->current_cmd) {
    case 6:  /* CMD6:   SWITCH_FUNCTION */
    case 8:  /* CMD8:   SEND_EXT_CSD */
    case 9:  /* CMD9:   SEND_CSD */
    case 10: /* CMD10:  SEND_CID */
    case 13: /* ACMD13: SD_STATUS */
    case 17: /* CMD17:  READ_SINGLE_BLOCK */
    case 19: /* CMD19:  SEND_TUNING_BLOCK (SD) */
    case 22: /* ACMD22: SEND_NUM_WR_BLOCKS */
    case 30: /* CMD30:  SEND_WRITE_PROT */
    case 51: /* ACMD51: SEND_SCR */
    case 56: /* CMD56:  GEN_CMD */
        sd_generic_read_data(sd, buf, &length);
        break;

    case 18:  /* CMD18:  READ_MULTIPLE_BLOCK */
        if (sd->data_offset == 0) {
            if (!address_in_range(sd, "READ_MULTIPLE_BLOCK",
                                  sd->data_start, io_len)) {
                *value = dummy_byte;
                return 1;
            }
            partition_access = sd->ext_csd[EXT_CSD_PART_CONFIG]
                    & EXT_CSD_PART_CONFIG_ACC_MASK;
            if (partition_access == EXT_CSD_PART_CONFIG_ACC_RPMB) {
                emmc_rpmb_blk_read(sd, sd->data_start, io_len);
            } else {
                sd_blk_read_multiple(sd, sd->data_start, io_len);
            }
        }
        /*
         * Hand out at most the rest of the current block. We will be called
         * again with the remaining buffer.
         */
        length = sd->data_offset < io_len ?
                 MIN(length, io_len - sd->data_offset) : 1;
        memcpy(value, sd->data + sd->data_offset, length);
        sd->data_offset += length;

        if (sd->data_offset >= io_len) {
            sd->data_start += io_len;
            sd->data_offset = 0;

            if (sd->multi_blk_cnt != 0) {
                if (--sd->multi_blk_cnt == 0) {
                    /* Stop! */
                    sd->state = sd_transfer_state;
                    break;
                }
            }
        }
        break;

    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: DAT read illegal for command %s\n",
                                       __func__, sd->last_cmd_name);
        memset(buf, dummy_byte, length);
    }

    return length;
}

static bool sd_receive_ready(SDState *sd)
{
    return sd->state == sd_receivingdata_state;
}

static bool sd_data_ready(SDState *sd)
{
    return sd->state == sd_sendingdata_state;
}

static const SDProto sd_proto_spi = {
    .name = "SPI",
    .cmd = {
        [0]  = {0,  sd_spi, "GO_IDLE_STATE", sd_cmd_GO_IDLE_STATE},
        [1]  = {0,  sd_spi, "SEND_OP_COND", sd_cmd_SEND_OP_COND},
        [5]  = {9,  sd_spi, "IO_SEND_OP_COND", sd_cmd_optional},
        [6]  = {10, sd_spi, "SWITCH_FUNCTION", sd_cmd_SWITCH_FUNCTION},
        [8]  = {0,  sd_spi, "SEND_IF_COND", sd_cmd_SEND_IF_COND},
        [9]  = {0,  sd_spi, "SEND_CSD", spi_cmd_SEND_CSD},
        [10] = {0,  sd_spi, "SEND_CID", spi_cmd_SEND_CID},
        [12] = {0,  sd_spi, "STOP_TRANSMISSION", sd_cmd_STOP_TRANSMISSION},
        [13] = {0,  sd_spi, "SEND_STATUS", sd_cmd_SEND_STATUS},
        [16] = {2,  sd_spi, "SET_BLOCKLEN", sd_cmd_SET_BLOCKLEN},
        [17] = {2,  sd_spi, "READ_SINGLE_BLOCK", sd_cmd_READ_SINGLE_BLOCK},
        [24] = {4,  sd_spi, "WRITE_SINGLE_BLOCK", sd_cmd_WRITE_SINGLE_BLOCK},
        [27] = {4,  sd_spi, "PROGRAM_CSD", sd_cmd_PROGRAM_CSD},
        [28] = {6,  sd_spi, "SET_WRITE_PROT", sd_cmd_SET_WRITE_PROT},
        [29] = {6,  sd_spi, "CLR_WRITE_PROT", sd_cmd_CLR_WRITE_PROT},
        [30] = {6,  sd_spi, "SEND_WRITE_PROT", sd_cmd_SEND_WRITE_PROT},
        [32] = {5,  sd_spi, "ERASE_WR_BLK_START", sd_cmd_ERASE_WR_BLK_START},
        [33] = {5,  sd_spi, "ERASE_WR_BLK_END", sd_cmd_ERASE_WR_BLK_END},
        [34] = {10, sd_spi, "READ_SEC_CMD", sd_cmd_optional},
        [35] = {10, sd_spi, "WRITE_SEC_CMD", sd_cmd_optional},
        [36] = {10, sd_spi, "SEND_PSI", sd_cmd_optional},
        [37] = {10, sd_spi, "CONTROL_ASSD_SYSTEM", sd_cmd_optional},
        [38] = {5,  sd_spi, "ERASE", sd_cmd_ERASE},
        [42] = {7,  sd_spi, "LOCK_UNLOCK", sd_cmd_LOCK_UNLOCK},
        [50] = {10, sd_spi, "DIRECT_SECURE_READ", sd_cmd_optional},
        [52] = {9,  sd_spi, "IO_RW_DIRECT", sd_cmd_optional},
        [53] = {9,  sd_spi, "IO_RW_EXTENDED", sd_cmd_optional},
        [55] = {8,  sd_spi, "APP_CMD", sd_cmd_APP_CMD},
        [56] = {8,  sd_spi, "GEN_CMD", sd_cmd_GEN_CMD},
        [57] = {10, sd_spi, "DIRECT_SECURE_WRITE", sd_cmd_optional},
        [58] = {0,  sd_spi, "READ_OCR", spi_cmd_READ_OCR},
        [59] = {0,  sd_spi, "CRC_ON_OFF", spi_cmd_CRC_ON_OFF},
    },
    .acmd = {
        [13] = {8,  sd_spi, "SD_STATUS", sd_acmd_SD_STATUS},
        [22] = {8,  sd_spi, "SEND_NUM_WR_BLOCKS", sd_acmd_SEND_NUM_WR_BLOCKS},
        [23] = {8,  sd_spi, "SET_WR_BLK_ERASE_COUNT", sd_acmd_SET_WR_BLK_ERASE_COUNT},
        [41] = {8,  sd_spi, "SEND_OP_COND", sd_cmd_SEND_OP_COND},
        [42] = {8,  sd_spi, "SET_CLR_CARD_DETECT", sd_acmd_SET_CLR_CARD_DETECT},
        [51] = {8,  sd_spi, "SEND_SCR", sd_acmd_SEND_SCR},
    },
};

static const SDProto sd_proto_sd = {
    .name = "SD",
    .cmd = {
        [0]  = {0,  sd_bc,   "GO_IDLE_STATE", sd_cmd_GO_IDLE_STATE},
        [2]  = {0,  sd_bcr,  "ALL_SEND_CID", sd_cmd_ALL_SEND_CID},
        [3]  = {0,  sd_bcr,  "SEND_RELATIVE_ADDR", sd_cmd_SEND_RELATIVE_ADDR},
        [4]  = {0,  sd_bc,   "SEND_DSR", sd_cmd_unimplemented},
        [5]  = {9,  sd_bc,   "IO_SEND_OP_COND", sd_cmd_optional},
        [6]  = {10, sd_adtc, "SWITCH_FUNCTION", sd_cmd_SWITCH_FUNCTION},
        [7]  = {0,  sd_ac,   "(DE)SELECT_CARD", sd_cmd_DE_SELECT_CARD},
        [8]  = {0,  sd_bcr,  "SEND_IF_COND", sd_cmd_SEND_IF_COND},
        [9]  = {0,  sd_ac,   "SEND_CSD", sd_cmd_SEND_CSD},
        [10] = {0,  sd_ac,   "SEND_CID", sd_cmd_SEND_CID},
        [11] = {0,  sd_ac,   "VOLTAGE_SWITCH", sd_cmd_optional},
        [12] = {0,  sd_ac,   "STOP_TRANSMISSION", sd_cmd_STOP_TRANSMISSION},
        [13] = {0,  sd_ac,   "SEND_STATUS", sd_cmd_SEND_STATUS},
        [15] = {0,  sd_ac,   "GO_INACTIVE_STATE", sd_cmd_GO_INACTIVE_STATE},
        [16] = {2,  sd_ac,   "SET_BLOCKLEN", sd_cmd_SET_BLOCKLEN},
        [17] = {2,  sd_adtc, "READ_SINGLE_BLOCK", sd_cmd_READ_SINGLE_BLOCK},
        [19] = {2,  sd_adtc, "SEND_TUNING_BLOCK", sd_cmd_SEND_TUNING_BLOCK},
        [20] = {2,  sd_ac,   "SPEED_CLASS_CONTROL", sd_cmd_optional},
        [23] = {2,  sd_ac,   "SET_BLOCK_COUNT", sd_cmd_SET_BLOCK_COUNT},
        [24] = {4,  sd_adtc, "WRITE_SINGLE_BLOCK", sd_cmd_WRITE_SINGLE_BLOCK},
        [27] = {4,  sd_adtc, "PROGRAM_CSD", sd_cmd_PROGRAM_CSD},
        [28] = {6,  sd_ac,   "SET_WRITE_PROT", sd_cmd_SET_WRITE_PROT},
        [29] = {6,  sd_ac,   "CLR_WRITE_PROT", sd_cmd_CLR_WRITE_PROT},
        [30] = {6,  sd_adtc, "SEND_WRITE_PROT", sd_cmd_SEND_WRITE_PROT},
        [32] = {5,  sd_ac,   "ERASE_WR_BLK_START", sd_cmd_ERASE_WR_BLK_START},
        [33] = {5,  sd_ac,   "ERASE_WR_BLK_END", sd_cmd_ERASE_WR_BLK_END},
        [34] = {10, sd_adtc, "READ_SEC_CMD", sd_cmd_optional},
        [35] = {10, sd_adtc, "WRITE_SEC_CMD", sd_cmd_optional},
        [36] = {10, sd_adtc, "SEND_PSI", sd_cmd_optional},
        [37] = {10, sd_ac,   "CONTROL_ASSD_SYSTEM", sd_cmd_optional},
        [38] = {5,  sd_ac,   "ERASE", sd_cmd_ERASE},
        [42] = {7,  sd_adtc, "LOCK_UNLOCK", sd_cmd_LOCK_UNLOCK},
        [43] = {1,  sd_ac,   "Q_MANAGEMENT", sd_cmd_optional},
        [44] = {1,  sd_ac,   "Q_TASK_INFO_A", sd_cmd_optional},
        [45] = {1,  sd_ac,   "Q_TASK_INFO_B", sd_cmd_optional},
        [46] = {1,  sd_adtc, "Q_RD_TASK", sd_cmd_optional},
        [47] = {1,  sd_adtc, "Q_WR_TASK", sd_cmd_optional},
        [48] = {1,  sd_adtc, "READ_EXTR_SINGLE", sd_cmd_optional},
        [49] = {1,  sd_adtc, "WRITE_EXTR_SINGLE", sd_cmd_optional},
        [50] = {10, sd_adtc, "DIRECT_SECURE_READ", sd_cmd_optional},
        [52] = {9,  sd_bc,   "IO_RW_DIRECT", sd_cmd_optional},
        [53] = {9,  sd_bc,   "IO_RW_EXTENDED", sd_cmd_optional},
        [55] = {8,  sd_ac,   "APP_CMD", sd_cmd_APP_CMD},
        [56] = {8,  sd_adtc, "GEN_CMD", sd_cmd_GEN_CMD},
        [57] = {10, sd_adtc, "DIRECT_SECURE_WRITE", sd_cmd_optional},
        [58] = {11, sd_adtc, "READ_EXTR_MULTI", sd_cmd_optional},
        [59] = {11, sd_adtc, "WRITE_EXTR_MULTI", sd_cmd_optional},
    },
    .acmd = {
        [6]  = {8,  sd_ac,   "SET_BUS_WIDTH", sd_acmd_SET_BUS_WIDTH},
        [13] = {8,  sd_adtc, "SD_STATUS", sd_acmd_SD_STATUS},
        [22] = {8,  sd_adtc, "SEND_NUM_WR_BLOCKS", sd_acmd_SEND_NUM_WR_BLOCKS},
        [23] = {8,  sd_ac,   "SET_WR_BLK_ERASE_COUNT", sd_acmd_SET_WR_BLK_ERASE_COUNT},
        [41] = {8,  sd_bcr,  "SEND_OP_COND", sd_cmd_SEND_OP_COND},
        [42] = {8,  sd_ac,   "SET_CLR_CARD_DETECT", sd_acmd_SET_CLR_CARD_DETECT},
        [51] = {8,  sd_adtc, "SEND_SCR", sd_acmd_SEND_SCR},
    },
};

static const SDProto sd_proto_emmc = {
    /* Only v4.3 is supported */
    .name = "eMMC",
    .cmd = {
        [0]  = {0,  sd_bc,   "GO_IDLE_STATE", sd_cmd_GO_IDLE_STATE},
        [1]  = {0,  sd_bcr,  "SEND_OP_COND", sd_cmd_SEND_OP_COND},
        [2]  = {0,  sd_bcr,  "ALL_SEND_CID", sd_cmd_ALL_SEND_CID},
        [3]  = {0,  sd_ac,   "SET_RELATIVE_ADDR", emmc_cmd_SET_RELATIVE_ADDR},
        [4]  = {0,  sd_bc,   "SEND_DSR", sd_cmd_unimplemented},
        [5]  = {0,  sd_ac,   "SLEEP/AWAKE", emmc_cmd_sleep_awake},
        [6]  = {10, sd_adtc, "SWITCH", emmc_cmd_SWITCH},
        [7]  = {0,  sd_ac,   "(DE)SELECT_CARD", sd_cmd_DE_SELECT_CARD},
        [8]  = {0,  sd_adtc, "SEND_EXT_CSD", emmc_cmd_SEND_EXT_CSD},
        [9]  = {0,  sd_ac,   "SEND_CSD", sd_cmd_SEND_CSD},
        [10] = {0,  sd_ac,   "SEND_CID", sd_cmd_SEND_CID},
        [11] = {1,  sd_adtc, "READ_DAT_UNTIL_STOP", sd_cmd_unimplemented},
        [12] = {0,  sd_ac,   "STOP_TRANSMISSION", sd_cmd_STOP_TRANSMISSION},
        [13] = {0,  sd_ac,   "SEND_STATUS", sd_cmd_SEND_STATUS},
        [14] = {0,  sd_adtc, "BUSTEST_R", sd_cmd_unimplemented},
        [15] = {0,  sd_ac,   "GO_INACTIVE_STATE", sd_cmd_GO_INACTIVE_STATE},
        [16] = {2,  sd_ac,   "SET_BLOCKLEN", sd_cmd_SET_BLOCKLEN},
        [17] = {2,  sd_adtc, "READ_SINGLE_BLOCK", sd_cmd_READ_SINGLE_BLOCK},
        [19] = {0,  sd_adtc, "BUSTEST_W", sd_cmd_unimplemented},
        [20] = {3,  sd_adtc, "WRITE_DAT_UNTIL_STOP", sd_cmd_unimplemented},
        [23] = {2,  sd_ac,   "SET_BLOCK_COUNT", sd_cmd_SET_BLOCK_COUNT},
        [24] = {4,  sd_adtc, "WRITE_SINGLE_BLOCK", sd_cmd_WRITE_SINGLE_BLOCK},
        [26] = {4,  sd_adtc, "PROGRAM_CID", emmc_cmd_PROGRAM_CID},
        [27] = {4,  sd_adtc, "PROGRAM_CSD", sd_cmd_PROGRAM_CSD},
        [28] = {6,  sd_ac,   "SET_WRITE_PROT", sd_cmd_SET_WRITE_PROT},
        [29] = {6,  sd_ac,   "CLR_WRITE_PROT", sd_cmd_CLR_WRITE_PROT},
        [30] = {6,  sd_adtc, "SEND_WRITE_PROT", sd_cmd_SEND_WRITE_PROT},
        [31] = {6,  sd_adtc, "SEND_WRITE_PROT_TYPE", sd_cmd_unimplemented},
        [35] = {5,  sd_ac,   "ERASE_WR_BLK_START", sd_cmd_ERASE_WR_BLK_START},
        [36] = {5,  sd_ac,   "ERASE_WR_BLK_END", sd_cmd_ERASE_WR_BLK_END},
        [38] = {5,  sd_ac,   "ERASE", sd_cmd_ERASE},
        [39] = {9,  sd_ac,   "FAST_IO", sd_cmd_unimplemented},
        [40] = {9,  sd_bcr,  "GO_IRQ_STATE", sd_cmd_unimplemented},
        [42] = {7,  sd_adtc, "LOCK_UNLOCK", sd_cmd_LOCK_UNLOCK},
        [49] = {0,  sd_adtc, "SET_TIME", sd_cmd_unimplemented},
        [55] = {8,  sd_ac,   "APP_CMD", sd_cmd_APP_CMD},
        [56] = {8,  sd_adtc, "GEN_CMD", sd_cmd_GEN_CMD},
    },
};

static void sd_instance_init(Object *obj)
{
    SDState *sd = SDMMC_COMMON(obj);
    SDCardClass *sc = SDMMC_COMMON_GET_CLASS(sd);

    sd->proto = sc->proto;
    sd->last_cmd_name = "UNSET";
    sd->ocr_power_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sd_ocr_powerup, sd);
}

static void sd_instance_finalize(Object *obj)
{
    SDState *sd = SDMMC_COMMON(obj);

    timer_free(sd->ocr_power_timer);
    g_free(sd->read_ahead);
}

static void sd_blk_size_error(SDState *sd, int64_t blk_size,
                              int64_t blk_size_aligned, const char *rule,
                              Error **errp)
{
    const char *dev_type = sd_is_emmc(sd) ? "eMMC" : "SD card";
    char *blk_size_str;

    blk_size_str = size_to_str(blk_size);
    error_setg(errp, "Invalid %s size: %s", dev_type, blk_size_str);
    g_free(blk_size_str);

    blk_size_str = size_to_str(blk_size_aligned);
    error_append_hint(errp,
                      "%s size has to be %s, e.g. %s.\n"
                      "You can resize disk images with"
                      " 'qemu-img resize <imagefile> <new-size>'\n"
                      "(note that this will lose data if you make the"
                      " image smaller than it currently is).\n",
                      dev_type, rule, blk_size_str);
    g_free(blk_size_str);
}

static void sd_realize(DeviceState *dev, Error **errp)
{
    SDState *sd = SDMMC_COMMON(dev);
    int64_t blk_size = -ENOMEDIUM;
    int ret;

    switch (sd->spec_version) {
    case SD_PHY_SPECv2_00_VERS
     ... SD_PHY_SPECv3_01_VERS:
        break;
    default:
        error_setg(errp, "Invalid SD card Spec version: %u", sd->spec_version);
        return;
    }

    if (sd->blk) {
        if (!blk_supports_write_perm(sd->blk)) {
            error_setg(errp, "Cannot use read-only drive as SD card");
            return;
        }

        blk_size = blk_getlength(sd->blk);
    }
    if (blk_size >= 0) {
        blk_size -= sd->boot_part_size * 2 + sd->rpmb_part_size;
        if (blk_size > SDSC_MAX_CAPACITY) {
            if (sd_is_emmc(sd) &&
                !QEMU_IS_ALIGNED(blk_size, 1 << HWBLOCK_SHIFT)) {
                int64_t blk_size_aligned =
                    ((blk_size >> HWBLOCK_SHIFT) + 1) << HWBLOCK_SHIFT;
                sd_blk_size_error(sd, blk_size, blk_size_aligned,
                                  "multiples of 512", errp);
                return;
            } else if (!sd_is_emmc(sd) &&
                !QEMU_IS_ALIGNED(blk_size, 512 * KiB)) {
                int64_t blk_size_aligned = ((blk_size >> 19) + 1) << 19;
                sd_blk_size_error(sd, blk_size, blk_size_aligned,
                                  "multiples of 512K", errp);
                return;
            }
        } else if (blk_size > 0 && !is_power_of_2(blk_size)) {
            sd_blk_size_error(sd, blk_size, pow2ceil(blk_size), "a power of 2",
                              errp);
            return;
        } else if (blk_size < 0) {
            error_setg(errp, "eMMC image smaller than boot partitions");
            return;
        }

        ret = blk_set_perm(sd->blk, BLK_PERM_CONSISTENT_READ | BLK_PERM_WRITE,
                           BLK_PERM_ALL, errp);
        if (ret < 0) {
            return;
        }
        blk_set_dev_ops(sd->blk, &sd_block_ops, sd);
    }
    if (!QEMU_IS_ALIGNED(sd->boot_part_size, 128 * KiB) ||
        sd->boot_part_size > 255 * 128 * KiB) {
        g_autofree char *size_str = size_to_str(sd->boot_part_size);

        error_setg(errp, "Invalid boot partition size: %s", size_str);
        error_append_hint(errp,
                          "The boot partition size must be multiples of 128K"
                          "and not larger than 32640K.\n");
    }
    if (!QEMU_IS_ALIGNED(sd->rpmb_part_size, 128 * KiB) ||
        sd->rpmb_part_size > 128 * 128 * KiB) {
        char *size_str = size_to_str(sd->boot_part_size);

        error_setg(errp, "Invalid RPMB partition size: %s", size_str);
        g_free(size_str);
        error_append_hint(errp,
                          "The RPMB partition size must be multiples of 128K"
                          "and not larger than 16384K.\n");
    }
    if (sd_is_emmc(sd) && sd->preset_auth_key) {
        if (strlen(sd->preset_auth_key) != 64) {
            error_setg(errp,
                       "Authentication key must be 32 bytes long, "
                       "encoded hexadecimally");
            return;
        }

        char *pos = sd->preset_auth_key;
        unsigned int n;
        for (n = 0; n < RPMB_KEY_MAC_LEN; n++, pos += 2) {
            int chrs;
            if (sscanf(pos, "%02hhx%n", &sd->rpmb.key[n], &chrs) != 1 ||
                chrs != 2) {
                error_setg(errp,
                           "Authentication key contains invalid characters");
                return;
            }
        }
        sd->rpmb.key_set = 1;
    }
}

static void emmc_realize(DeviceState *dev, Error **errp)
{
    SDState *sd = SDMMC_COMMON(dev);

    sd->spec_version = SD_PHY_SPECv3_01_VERS; /* Actually v4.5 */

    sd_realize(dev, errp);
}

static const Property sdmmc_common_properties[] = {
    DEFINE_PROP_DRIVE("drive", SDState, blk),
};

static const Property sd_properties[] = {
    DEFINE_PROP_UINT8("spec_version", SDState,
                      spec_version, SD_PHY_SPECv3_01_VERS),
};

static const Property emmc_properties[] = {
    DEFINE_PROP_UINT64("boot-partition-size", SDState, boot_part_size, 0),
    DEFINE_PROP_UINT8("boot-config", SDState, boot_config, 0x0),
    DEFINE_PROP_UINT64("rpmb-partition-size", SDState, rpmb_part_size, 0),
    DEFINE_PROP_STRING("auth-key", SDState, preset_auth_key),
};

static void sdmmc_common_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SDCardClass *sc = SDMMC_COMMON_CLASS(klass);

    device_class_set_props(dc, sdmmc_common_properties);
    dc->vmsd = &sd_vmstate;
    device_class_set_legacy_reset(dc, sd_reset);
    dc->bus_type = TYPE_SD_BUS;
    set_bit(DEVICE_CATEGORY_STORAGE, dc->categories);

    sc->set_voltage = sd_set_voltage;
    sc->get_dat_lines = sd_get_dat_lines;
    sc->get_cmd_line = sd_get_cmd_line;
    sc->do_command = sd_do_command;
    sc->write_data = sd_write_data;
    sc->read_data = sd_read_data;
    sc->receive_ready = sd_receive_ready;
    sc->data_ready = sd_data_ready;
    sc->get_inserted = sd_get_inserted;
    sc->get_readonly = sd_get_readonly;
}

static void sd_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SDCardClass *sc = SDMMC_COMMON_CLASS(klass);

    dc->realize = sd_realize;
    device_class_set_props(dc, sd_properties);

    sc->set_cid = sd_set_cid;
    sc->set_csd = sd_set_csd;
    sc->proto = &sd_proto_sd;
}

/*
 * We do not model the chip select pin, so allow the board to select
 * whether card should be in SSI or MMC/SD mode.  It is also up to the
 * board to ensure that ssi transfers only occur when the chip select
 * is asserted.
 */
static void sd_spi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SDCardClass *sc = SDMMC_COMMON_CLASS(klass);

    dc->desc = "SD SPI";
    sc->proto = &sd_proto_spi;
}

static void emmc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SDCardClass *sc = SDMMC_COMMON_CLASS(klass);

    assert(qcrypto_hmac_supports(QCRYPTO_HASH_ALGO_SHA256));

    dc->desc = "eMMC";
    dc->realize = emmc_realize;
    device_class_set_props(dc, emmc_properties);

    sc->proto = &sd_proto_emmc;

    sc->set_cid = emmc_set_cid;
    sc->set_csd = emmc_set_csd;
}

/*
 * Marvell 88W8787 ("Robin") SDIO function used by the PSP2.
 *
 * Robin exposes two functions on one card: WLAN (02df:9119) and Bluetooth
 * (02df:911a).  The SDIO transport and firmware-download boundary are
 * emulated here.  Download records are handed to a dedicated Robin worker;
 * instruction execution and command/event queues are layered on that
 * boundary as the internal protocol is recovered.  Register locations match
 * the public Linux mwifiex sd87xx table and the accesses in the 3.65 Sony
 * driver.
 */
#define ROBIN_NUM_FUNCS          2
#define ROBIN_WLAN_FUNC          1
#define ROBIN_BT_FUNC            2
#define ROBIN_CIS_SIZE           0x1300
#define ROBIN_FUNC_REGS          0x100
#define ROBIN_IO_PORT            0x10000
/* Sony's 3.65 image is 0x628f0 bytes, linux-firmware's sd8787_uapsta.bin 0x71ea0 */
#define ROBIN_FW_MAX             0x80000
#define ROBIN_FW_CHUNK           0x800
#define ROBIN_WORK_DEPTH         64
#define ROBIN_WORK_CHUNK         0x800

/* Function registers, as Linux's mwifiex and btmrvl name them for the SD8787. */
#define ROBIN_REG_INT_RSR        0x01    /* status bits that clear when read */
#define ROBIN_REG_INT_MASK       0x02
#define ROBIN_REG_INT_STATUS     0x03
#define ROBIN_INT_UPLOAD         0x01
#define ROBIN_INT_DOWNLOAD       0x02
#define ROBIN_REG_RD_BITMAP      0x04
#define ROBIN_REG_WR_BITMAP      0x06
#define ROBIN_REG_RD_LEN_P0      0x08
#define ROBIN_PKT_DATA           0
#define ROBIN_PKT_COMMAND        1
#define ROBIN_PKT_EVENT          3
#define ROBIN_BT_EVENT_DEPTH     8
#define ROBIN_TX_DEPTH           16
#define ROBIN_FRAME_MAX          1536
/* Card-to-host data: a four-byte header, the RxPD and then the frame. */
#define ROBIN_RXPD_SIZE          0x14
#define ROBIN_BT_EVENT_SIZE      0x1fe
/* Bluetooth SDIO packet types (Linux btmrvl): the four-byte header is a 24-bit
 * length including the header and the type; 1 = HCI command, 2 = ACL,
 * 3 = SCO, 4 = HCI event, 0xfe = Marvell vendor command or event. */
#define ROBIN_BT_PKT_COMMAND     1
#define ROBIN_BT_PKT_ACL         2
#define ROBIN_BT_PKT_SCO         3
#define ROBIN_BT_PKT_EVENT       4
#define ROBIN_BT_PKT_VENDOR      0xfe
#define ROBIN_BT_REG_CFG         0x00    /* bit 1: host power up (wake) */
#define ROBIN_BT_REG_RX_LEN      0x62    /* packet length >> rx unit (0x63) */

/* A host transfer is copied into one of these queues before it is serviced.
 * The queues are deliberately per SDIO function: WLAN and Bluetooth can be
 * active at the same time, while the shared chip lock still gives the two
 * workers a deterministic view of the Robin state. */
typedef struct RobinWorkItem {
    uint32_t address;
    uint16_t length;
    bool increment;
    bool start;                 /* the first chunk of a CMD53 */
    uint8_t data[ROBIN_WORK_CHUNK];
} RobinWorkItem;

typedef struct RobinFunctionWorker {
    QemuCond cond;
    QemuThread thread;
    bool started;
    unsigned head;
    unsigned tail;
    unsigned count;
    uint64_t submitted;
    uint64_t completed;
} RobinFunctionWorker;

typedef struct RobinWorkerArg {
    struct Psp2RobinState *state;
    unsigned func;
} RobinWorkerArg;

typedef struct Psp2RobinState {
    SDState parent_obj;

    uint16_t rca;
    uint8_t cccr_cis[ROBIN_CIS_SIZE];
    uint8_t regs[ROBIN_NUM_FUNCS + 1][ROBIN_FUNC_REGS];
    uint16_t block_size[ROBIN_NUM_FUNCS + 1];
    uint8_t io_enable;
    uint8_t int_enable;
    bool io_initialized;
    uint32_t fw_bytes;
    uint32_t fw_want;           /* stream offset the last request ends at */
    uint8_t fw_owner;           /* the function downloading, 0 before one asks */
    bool fw_ready;

    uint8_t xfer_func;
    uint32_t xfer_addr;
    uint32_t xfer_remaining;
    bool xfer_increment;
    bool xfer_write;
    bool xfer_fresh;

    /* The download protocol is serviced by the emulated Robin device
     * thread.  The SD controller thread only owns the transport boundary;
     * it never infers firmware readiness from host scheduling. */
    QemuMutex chip_lock;
    QemuCond chip_cond;
    QemuThread chip_thread;
    bool chip_thread_started;
    bool chip_thread_quit;
    bool firmware_pending;
    bool firmware_valid;
    uint8_t firmware_stream[ROBIN_FW_MAX];

    RobinFunctionWorker function_worker[ROBIN_NUM_FUNCS + 1];
    RobinWorkItem function_queue[ROBIN_NUM_FUNCS + 1][ROBIN_WORK_DEPTH];
    uint64_t mailbox_bytes[ROBIN_NUM_FUNCS + 1];


    /* Host-command service: what the chip's firmware would answer.  The
     * firmware cannot run without the chip's mask ROM. */
    qemu_irq sdio_irq;
    QEMUBH *irq_bh;
    /* The data path: frames between SceWlanBt and a QEMU netdev.  Frames
     * leave on the main loop (tx_bh), and a received frame waits in QEMU's
     * queue until the upload port is free (rx_bh flushes it then). */
    NICConf conf;
    NICState *nic;
    QEMUBH *tx_bh;
    QEMUTimer *bt_inquiry_timer;    /* Inquiry Complete when the inquiry's time is up */
    QEMUBH *rx_bh;
    uint8_t tx_frames[ROBIN_TX_DEPTH][ROBIN_FRAME_MAX];
    unsigned tx_len[ROBIN_TX_DEPTH];
    unsigned tx_head, tx_count;
    uint64_t tx_dropped;
    /* WLAN host packets are assembled from the port's blocks like BT's. */
    uint8_t wlan_host[ROBIN_WORK_CHUNK];
    unsigned wlan_host_len;
    /* A command reply that found the port holding a received frame. */
    uint8_t wlan_reply[ROBIN_WORK_CHUNK];
    unsigned wlan_reply_len;
    char *ssid;
    uint8_t channel;
    uint8_t upload[ROBIN_NUM_FUNCS + 1][ROBIN_WORK_CHUNK];
    /* Bluetooth function: card-to-host packets waiting behind the one on the port. */
    uint8_t bt_events[ROBIN_BT_EVENT_DEPTH][ROBIN_BT_EVENT_SIZE];
    unsigned bt_event_len[ROBIN_BT_EVENT_DEPTH];
    unsigned bt_event_head, bt_event_count;
    /* Bluetooth function: the host packet being assembled from 0x80-byte blocks. */
    uint8_t bt_host[ROBIN_WORK_CHUNK];
    unsigned bt_host_len;
    /*
     * With the bt-hci chardev, a radio: HCI commands other than Marvell's (OGF 0x3f), ACL and
     * SCO go out as H4, and what comes back is queued as card packets.
     */
    CharFrontend bt_chr;
    QEMUBH *bt_accept_bh;
    uint8_t bt_rx[ROBIN_BT_EVENT_SIZE];
    unsigned bt_rx_len;
    uint16_t upload_len[ROBIN_NUM_FUNCS + 1];
    bool wlan_hs_event_pending;
    bool wlan_scan_event_pending;   /* an extended scan's report is due */
    uint32_t xfer_offset;
} Psp2RobinState;

OBJECT_DECLARE_SIMPLE_TYPE(Psp2RobinState, PSP2_ROBIN)

static void robin_write_reg(Psp2RobinState *s, unsigned func,
                            uint32_t addr, uint8_t value);

static void robin_put_response(uint8_t *resp, size_t respsz, uint32_t value)
{
    if (respsz >= sizeof(value)) {
        stl_be_p(resp, value);
    }
}

static void robin_make_cis(Psp2RobinState *s, unsigned func,
                           uint32_t addr, uint16_t device)
{
    uint8_t *p = &s->cccr_cis[addr];

    /* CISTPL_MANFID: Marvell and the function-specific SD8787 ID. */
    *p++ = 0x20;
    *p++ = 4;
    *p++ = 0xdf;
    *p++ = 0x02;
    *p++ = device;
    *p++ = device >> 8;
    /* CISTPL_FUNCID: SDIO function. */
    *p++ = 0x21;
    *p++ = 2;
    *p++ = 0x0c;
    *p++ = 0;
    /* CISTPL_FUNCE, SDIO 1.1+ function extension. */
    *p++ = 0x22;
    *p++ = 42;
    memset(p, 0, 42);
    p[0] = 1;
    p[12] = 0x00;
    p[13] = 0x01; /* maximum block size: 256 bytes */
    p[28] = 100;  /* one second enable timeout, in 10 ms units */
    p += 42;
    *p = 0xff;

    s->cccr_cis[func * 0x100 + 0x09] = addr;
    s->cccr_cis[func * 0x100 + 0x0a] = addr >> 8;
    s->cccr_cis[func * 0x100 + 0x0b] = addr >> 16;
}

static void robin_set_fw_ready(Psp2RobinState *s)
{
    unsigned func;

    qatomic_set(&s->fw_ready, true);
    for (func = ROBIN_WLAN_FUNC; func <= ROBIN_BT_FUNC; func++) {
        s->regs[func][0x60] = 0xdc;
        s->regs[func][0x61] = 0xfe;
        s->regs[func][ROBIN_REG_WR_BITMAP] = 0xff;
        s->regs[func][ROBIN_REG_WR_BITMAP + 1] = 0xff;
    }
}

/*
 * The bytes the boot ROM asks for next, in the download registers 0x40/0x41:
 * a record's 16-byte header, then its data, and nothing once the command-4
 * start record is in (or the stream is malformed, which validation reports).
 * The host rounds each piece up to whole blocks; the padding is dropped.
 */
static unsigned robin_fw_request(Psp2RobinState *s)
{
    uint32_t pos = 0;

    while (pos + 16 <= s->fw_bytes) {
        uint32_t command = ldl_le_p(&s->firmware_stream[pos]);
        uint32_t length = ldl_le_p(&s->firmware_stream[pos + 8]);

        if (command == 4 || length > ROBIN_FW_CHUNK ||
            pos + 16 + length > ROBIN_FW_MAX) {
            return 0;
        }
        if (pos + 16 + length > s->fw_bytes) {
            return pos + 16 + length - s->fw_bytes;
        }
        pos += 16 + length;
    }
    return pos + 16 <= ROBIN_FW_MAX ? pos + 16 - s->fw_bytes : 0;
}

/* Robin's image is a sequence of Marvell download records.  The first three
 * words are command, destination and data length; the fourth is the record
 * checksum.  Every data record in the 3.65 image is followed by a command-4
 * start record.  Keep this parser independent of the worker so it can later
 * feed the ARM firmware memory map. */
static bool robin_validate_firmware(Psp2RobinState *s)
{
    uint32_t pos = 0;
    unsigned records = 0;

    while (pos + 16 <= s->fw_bytes) {
        uint32_t command = ldl_le_p(&s->firmware_stream[pos]);
        uint32_t address = ldl_le_p(&s->firmware_stream[pos + 4]);
        uint32_t length = ldl_le_p(&s->firmware_stream[pos + 8]);

        if (command == 4) {
            if (length != 0 || pos + 16 != s->fw_bytes) {
                return false;
            }
            return records != 0;
        }
        if (command != 1 || length < 4 || length > 0x400 ||
            pos + 16 + length > s->fw_bytes) {
            return false;
        }
        if (records == 0 && address != 0) {
            return false;
        }
        records++;
        pos += 16 + length;
    }
    return false;
}

static bool robin_irq_level(Psp2RobinState *s)
{
    unsigned func;

    if (!(s->int_enable & 1)) {
        return false;
    }
    for (func = ROBIN_WLAN_FUNC; func <= ROBIN_BT_FUNC; func++) {
        if ((s->int_enable & (1 << func)) &&
            (s->regs[func][ROBIN_REG_INT_STATUS] &
             s->regs[func][ROBIN_REG_INT_MASK])) {
            return true;
        }
    }
    return false;
}

/* The workers run without the BQL, so the line is always driven from here. */
static void robin_irq_bh(void *opaque)
{
    Psp2RobinState *s = opaque;
    bool level;

    qemu_mutex_lock(&s->chip_lock);
    level = robin_irq_level(s);
    qemu_mutex_unlock(&s->chip_lock);
    qemu_set_irq(s->sdio_irq, level);
}

static void robin_upload_locked(Psp2RobinState *s, unsigned func,
                                unsigned length)
{
    s->upload_len[func] = length;
    s->regs[func][ROBIN_REG_RD_BITMAP] |= 1;
    s->regs[func][ROBIN_REG_RD_LEN_P0] = length;
    s->regs[func][ROBIN_REG_RD_LEN_P0 + 1] = length >> 8;
    s->regs[func][ROBIN_REG_INT_STATUS] |= ROBIN_INT_UPLOAD;
}

static void robin_wlan_hs_event_locked(Psp2RobinState *s)
{
    uint8_t *event = s->upload[ROBIN_WLAN_FUNC];

    memset(event, 0, 8);
    stw_le_p(event, 8);
    stw_le_p(event + 2, ROBIN_PKT_EVENT);
    /* SceWlanBt treats power-save sleep as host-sleep completion. */
    stl_le_p(event + 4, 0x0b);
    robin_upload_locked(s, ROBIN_WLAN_FUNC, 8);
}

/*
 * mwifiex's extended scan (0x0107) is only acknowledged by its reply; the
 * results come in EVENT_EXT_SCAN_REPORT (0x58): more_event, buf_size and
 * num_of_set, then per BSS a BSS_SCAN_RSP TLV (0x0156: BSSID, the beacon's
 * fixed fields and elements) and a BSS_SCAN_INFO TLV (0x0157: RSSI, noise,
 * CCA, band, channel, TSF).  more_event 0 ends the scan.
 */
static void robin_bss_bssid(Psp2RobinState *s, uint8_t *p);
static uint64_t robin_bss_tsf(void);
static unsigned robin_bss_beacon(Psp2RobinState *s, uint8_t *out);

static void robin_wlan_ext_scan_event_locked(Psp2RobinState *s)
{
    uint8_t *event = s->upload[ROBIN_WLAN_FUNC];
    uint8_t *p = event + 15;
    unsigned len;

    memset(event, 0, 15);
    stw_le_p(event + 2, ROBIN_PKT_EVENT);
    stl_le_p(event + 4, 0x58);          /* cause, BSS number and type 0 */
    if (s->ssid && *s->ssid) {
        len = 6;
        robin_bss_bssid(s, p + 4);
        len += robin_bss_beacon(s, p + 4 + 6);
        stw_le_p(p, 0x0156);
        stw_le_p(p + 2, len);
        p += 4 + len;
        memset(p, 0, 20);
        stw_le_p(p, 0x0157);
        stw_le_p(p + 2, 16);
        stw_le_p(p + 4, (uint16_t)-45); /* RSSI, dBm */
        stw_le_p(p + 6, (uint16_t)-90); /* noise, dBm */
        p[10] = s->channel;             /* radio type 0: 2.4 GHz */
        stq_le_p(p + 12, robin_bss_tsf());
        p += 20;
        event[14] = 1;
    }
    stw_le_p(event + 12, p - (event + 15));
    stw_le_p(event, p - event);
    robin_upload_locked(s, ROBIN_WLAN_FUNC, p - event);
}

/*
 * The WLAN upload port holds one packet.  Once it is free, the next one in
 * order: a command reply, the host-sleep event that follows the host-sleep
 * configuration's reply, then received frames, which wait in the netdev's
 * queue until rx_bh flushes it.  The caller raises the interrupt.
 */
static void robin_wlan_next_upload_locked(Psp2RobinState *s)
{
    if (s->upload_len[ROBIN_WLAN_FUNC]) {
        return;
    }
    if (s->wlan_reply_len) {
        memcpy(s->upload[ROBIN_WLAN_FUNC], s->wlan_reply, s->wlan_reply_len);
        robin_upload_locked(s, ROBIN_WLAN_FUNC, s->wlan_reply_len);
        s->wlan_reply_len = 0;
    } else if (s->wlan_hs_event_pending) {
        s->wlan_hs_event_pending = false;
        robin_wlan_hs_event_locked(s);
    } else if (s->wlan_scan_event_pending) {
        s->wlan_scan_event_pending = false;
        robin_wlan_ext_scan_event_locked(s);
    } else if (s->nic) {
        qemu_bh_schedule(s->rx_bh);
    }
}


/*
 * A host data packet (type 0): the TxPD SceWlanBt writes at 0x81002354,
 * mwifiex's layout, with the frame length at +2 and the
 * frame's offset from the TxPD at +4.  The frame is Ethernet II.
 */
static void robin_wlan_data_locked(Psp2RobinState *s, const uint8_t *packet,
                                   unsigned length)
{
    const uint8_t *txpd = packet + 4;
    unsigned frame_len, offset, slot;

    if (length < 4 + 16) {
        return;
    }
    frame_len = lduw_le_p(txpd + 2);
    offset = lduw_le_p(txpd + 4);
    if (!frame_len || frame_len > ROBIN_FRAME_MAX ||
        4 + offset + frame_len > length) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.robin: data packet with frame %u at %u of %u\n",
                      frame_len, offset, length);
        return;
    }
    if (!s->nic || s->tx_count == ROBIN_TX_DEPTH) {
        s->tx_dropped++;
        return;
    }
    slot = (s->tx_head + s->tx_count) % ROBIN_TX_DEPTH;
    memcpy(s->tx_frames[slot], txpd + offset, frame_len);
    s->tx_len[slot] = frame_len;
    s->tx_count++;
    qemu_bh_schedule(s->tx_bh);
}

static void robin_tx_bh(void *opaque)
{
    Psp2RobinState *s = opaque;
    uint8_t frame[ROBIN_FRAME_MAX];
    unsigned len;

    for (;;) {
        qemu_mutex_lock(&s->chip_lock);
        if (!s->tx_count) {
            qemu_mutex_unlock(&s->chip_lock);
            return;
        }
        len = s->tx_len[s->tx_head];
        memcpy(frame, s->tx_frames[s->tx_head], len);
        s->tx_head = (s->tx_head + 1) % ROBIN_TX_DEPTH;
        s->tx_count--;
        qemu_mutex_unlock(&s->chip_lock);
        qemu_send_packet(qemu_get_queue(s->nic), frame, len);
    }
}

static bool robin_rx_ready_locked(Psp2RobinState *s)
{
    return qatomic_read(&s->fw_ready) && !s->upload_len[ROBIN_WLAN_FUNC] &&
           !s->wlan_reply_len && !s->wlan_hs_event_pending &&
           !s->wlan_scan_event_pending;
}

static bool robin_can_receive(NetClientState *nc)
{
    Psp2RobinState *s = qemu_get_nic_opaque(nc);
    bool ready;

    qemu_mutex_lock(&s->chip_lock);
    ready = robin_rx_ready_locked(s);
    qemu_mutex_unlock(&s->chip_lock);
    return ready;
}

/*
 * A received frame as the card uploads it: packet type 0 and the RxPD that
 * SceWlanBt's upload handler (0x81001cd4) reads, with the frame's length at
 * +2, its offset from the RxPD at +4 and packet type 2 (a plain frame, not an
 * A-MSDU) at +6.  SceWlanBt hands the frame to the network stack as it is.
 */
static ssize_t robin_receive(NetClientState *nc, const uint8_t *buf,
                             size_t size)
{
    Psp2RobinState *s = qemu_get_nic_opaque(nc);
    uint8_t *packet = s->upload[ROBIN_WLAN_FUNC];
    uint8_t *rxpd = packet + 4;

    if (size > ROBIN_FRAME_MAX) {
        return size;
    }
    qemu_mutex_lock(&s->chip_lock);
    if (!robin_rx_ready_locked(s)) {
        qemu_mutex_unlock(&s->chip_lock);
        return 0;
    }
    memset(packet, 0, 4 + ROBIN_RXPD_SIZE);
    stw_le_p(packet, 4 + ROBIN_RXPD_SIZE + size);
    stw_le_p(packet + 2, ROBIN_PKT_DATA);
    stw_le_p(rxpd + 2, size);
    stw_le_p(rxpd + 4, ROBIN_RXPD_SIZE);
    stw_le_p(rxpd + 6, 2);
    memcpy(rxpd + ROBIN_RXPD_SIZE, buf, size);
    robin_upload_locked(s, ROBIN_WLAN_FUNC, 4 + ROBIN_RXPD_SIZE + size);
    qemu_mutex_unlock(&s->chip_lock);
    robin_irq_bh(s);
    return size;
}

static void robin_rx_bh(void *opaque)
{
    Psp2RobinState *s = opaque;

    qemu_flush_queued_packets(qemu_get_queue(s->nic));
}

static NetClientInfo robin_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = robin_can_receive,
    .receive = robin_receive,
};

/*
 * The scan reply's payload after its three-byte head, which this fills in too:
 * one descriptor per access point (length, BSSID, signal strength as a positive
 * dBm figure, then the beacon's timestamp, interval, capabilities and elements),
 * followed by the TSF and channel TLVs with one entry per descriptor.  Without
 * an "ssid" property nothing transmits in the emulated radio environment.
 */
/* The access point's BSSID: our address, made a different station's. */
static void robin_bss_bssid(Psp2RobinState *s, uint8_t *p)
{
    memcpy(p, s->conf.macaddr.a, 6);
    p[0] |= 0x02;
    p[5] ^= 0x80;
}

/*
 * The access point's TSF: microseconds of its uptime, up an hour before
 * the machine.  Android drops scan results whose TSF is not later than the
 * scan's start in its own uptime ("Filtering out N scan results").
 */
static uint64_t robin_bss_tsf(void)
{
    return qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 3600 * 1000000ULL;
}

/* Its beacon's fixed fields and elements; returns their length. */
static unsigned robin_bss_beacon(Psp2RobinState *s, uint8_t *out)
{
    static const uint8_t rates[] = {
        0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24,
    };
    static const uint8_t more_rates[] = { 0x30, 0x48, 0x60, 0x6c };
    size_t ssid_len = MIN(strlen(s->ssid), (size_t)32);
    uint8_t *p = out;

    stq_le_p(p, robin_bss_tsf());       /* timestamp */
    p += 8;
    stw_le_p(p, 100);                   /* beacon interval, TU */
    stw_le_p(p + 2, 0x0421);            /* ESS, short preamble, short slot */
    p += 4;
    *p++ = 0;                           /* SSID */
    *p++ = ssid_len;
    memcpy(p, s->ssid, ssid_len);
    p += ssid_len;
    *p++ = 1;                           /* supported rates */
    *p++ = sizeof(rates);
    memcpy(p, rates, sizeof(rates));
    p += sizeof(rates);
    *p++ = 3;                           /* DS parameter set */
    *p++ = 1;
    *p++ = s->channel;
    *p++ = 50;                          /* extended supported rates */
    *p++ = sizeof(more_rates);
    memcpy(p, more_rates, sizeof(more_rates));
    p += sizeof(more_rates);
    return p - out;
}

static unsigned robin_scan_results(Psp2RobinState *s, uint8_t *out)
{
    uint8_t *head = out - 3;
    uint8_t *p = out;
    uint8_t *desc;

    stw_le_p(head, 0);
    head[2] = 0;
    if (!s->ssid || !*s->ssid) {
        return 0;
    }
    desc = p;
    p += 2;
    robin_bss_bssid(s, p);
    p += 6;
    *p++ = 45;                          /* -45 dBm */
    p += robin_bss_beacon(s, p);
    stw_le_p(desc, p - desc - 2);
    stw_le_p(head, p - out);
    head[2] = 1;

    stw_le_p(p, 0x0113);                /* TSF of each descriptor */
    stw_le_p(p + 2, 8);
    stq_le_p(p + 4, robin_bss_tsf());
    p += 12;
    stw_le_p(p, 0x012a);                /* band and channel of each */
    stw_le_p(p + 2, 2);
    p[4] = 0;
    p[5] = s->channel;
    p += 6;
    return p - out;
}

/*
 * One host command of the WLAN function: a four-byte SDIO header (length,
 * packet type), then command, size, sequence number and result, then the body.
 * The reply repeats the header with bit 15 set in the command.  Commands that
 * are not modelled get no reply and are reported, so that the next one the
 * driver depends on shows up by name.
 */
static void robin_wlan_command_locked(Psp2RobinState *s, const uint8_t *packet,
                                      unsigned length)
{
    uint8_t *reply = s->wlan_reply;
    unsigned command, size;

    if (length >= 4 && lduw_le_p(packet + 2) == ROBIN_PKT_DATA) {
        robin_wlan_data_locked(s, packet, length);
        return;
    }
    if (length < 12 || lduw_le_p(packet + 2) != ROBIN_PKT_COMMAND) {
        return;
    }
    command = lduw_le_p(packet + 4);
    size = lduw_le_p(packet + 6);
    if (size < 8 || size > length - 4 || size > ROBIN_WORK_CHUNK - 4) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.robin: host command %04x has bad size %u\n",
                      command, size);
        return;
    }
    memcpy(reply + 4, packet + 4, size);
    stw_le_p(reply + 2, ROBIN_PKT_COMMAND);
    stw_le_p(reply + 4, command | 0x8000);
    stw_le_p(reply + 10, 0);

    switch (command) {
    case 0x004d: /* MAC address: action, address */
        if (size < 16) {
            return;
        }
        if (lduw_le_p(packet + 12) == 0) {
            memcpy(reply + 14, s->conf.macaddr.a, 6);
        } else {
            memcpy(s->conf.macaddr.a, packet + 14, 6);
        }
        break;
    case 0x00a9: /* function init: no body, acknowledged */
    case 0x00aa: /* function shutdown: no body, acknowledged */
    case 0x0093: /* SDIO pull control: the setting is echoed */
    case 0x00e4: /* enhanced power save: the setting is echoed */
    case 0x0083: /* IBSS coalescing status: echoed */
    case 0x0010: /* multicast address list: echoed */
    case 0x00d6: /* transmit rate configuration: echoed */
    case 0x0024: /* deauthenticate: station and reason, echoed */
    case 0x00f7: /* BSS mode (infrastructure or ad hoc): echoed */
    case 0x00e0: /* unidentified: a set action with TLV 0x0160; echoed */
    case 0x0075: /* event subscription: echoed */
    case 0x008a: /* inactivity timeouts: echoed */
    case 0x0028: /* MAC control: the packet filter is echoed */
        break;
    case 0x00e5: /* host sleep configuration */
        if (size < 16) {
            return;
        }
        s->wlan_hs_event_pending = lduw_le_p(packet + 12) == 1;
        break;
    case 0x00d9: /* transmit buffer size: action, size, last data port */
        if (size < 16) {
            return;
        }
        stw_le_p(reply + 16, 16);
        break;
    case 0x00df: /* A-MSDU aggregation: action, enable, current buffer size */
        if (size < 14) {
            return;
        }
        stw_le_p(reply + 16, 0x800);
        break;
    case 0x0107: /* extended scan: acknowledged, the results follow as an event */
        s->wlan_scan_event_pending = true;
        break;
    case 0x0006: /* scan: descriptor bytes, number of sets, descriptors */
        size = 8 + 3 + robin_scan_results(s, reply + 15);
        stw_le_p(reply + 6, size);
        break;
    case 0x0012: { /* associate: the access point's association response */
        static const uint8_t rates[] = {
            1, 8, 0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24,
            50, 4, 0x30, 0x48, 0x60, 0x6c,
        };

        if (!s->ssid) {
            return;
        }
        stw_le_p(reply + 12, 0x0421);           /* capabilities */
        stw_le_p(reply + 14, 0);                /* status: success */
        stw_le_p(reply + 16, 0xc001);           /* association ID 1 */
        memcpy(reply + 18, rates, sizeof(rates));
        size = 8 + 6 + sizeof(rates);
        stw_le_p(reply + 6, size);
        break;
    }
    case 0x00a4: { /* signal: action, averaging factors, then RSSI and noise
                    * floor, last and average, for data and for beacons, and
                    * the last beacon's TSF.  The reply body is always those
                    * 30 bytes; SceWlanBt (0x81004838) rejects any other
                    * length and then deauthenticates. */
        unsigned i;

        if (size < 8 + 6) {
            return;
        }
        memset(reply + 18, 0, 24);
        for (i = 0; i < 4; i++) {
            stw_le_p(reply + 18 + i * 4, (uint16_t)-45);
            stw_le_p(reply + 20 + i * 4, (uint16_t)-90);
        }
        size = 8 + 30;
        stw_le_p(reply + 6, size);
        break;
    }
    case 0x0003: /* hardware specification */
        if (size < 8 + 47) {
            return;
        }
        memset(reply + 12, 0, size - 8);
        stw_le_p(reply + 12, 2);                /* interface version */
        stw_le_p(reply + 18, 32);               /* multicast addresses */
        memcpy(reply + 20, s->conf.macaddr.a, 6);        /* permanent address */
        stw_le_p(reply + 26, 0x10);             /* region code */
        stw_le_p(reply + 28, 1);                /* antennas */
        /* 14.65.9.p223, the downloaded image's own version string */
        stl_le_p(reply + 30, 0xdf0e4109);
        /* WPA and the 2.4 GHz b, g and n bands; one spatial stream with a
         * short guard interval at 20 MHz: the console's radio as sold. */
        stl_le_p(reply + 46, 0x00000b03);
        stl_le_p(reply + 50, 1u << 23);
        reply[54] = 0x11;
        stw_le_p(reply + 55, 16);               /* last data port */
        break;
    default:
        /*
         * Anything else is acknowledged as the firmware acknowledges a set:
         * the command echoed with result 0.  mwifiex's init sequence (region
         * code, TX power, SNMP MIB, 11n and antenna settings ...) waits for a
         * reply to each command and gives up on the card after a timeout.
         */
        qemu_log_mask(LOG_UNIMP,
                      "psp2.robin: host command %04x (%u bytes) is not "
                      "modelled; echoed\n", command, size);
        break;
    }
    stw_le_p(reply, size + 4);
    s->wlan_reply_len = size + 4;
    robin_wlan_next_upload_locked(s);
}

/*
 * Bluetooth function (SDIO 02df:911a).  DevKit 3.65 SceBt
 * drives it the way Linux btmrvl drives an SD8787: firmware status 0xfedc
 * at 0x60, I/O port at 0x78..0x7a, rx unit at 0x63, RSR and mask 3, block
 * size 0x80.  Host packets carry the four-byte header above; card packets
 * are announced with the length in 0x62 and the upload interrupt, read from
 * the port in 0x80-byte blocks (SceBt's receive worker at 0x8101b130).
 * SceBt's bring-up (0x81002c88 and the event dispatcher 0x8100c848) is
 * the standard HCI sequence: the Marvell module bring-up vendor command
 * 0xfc5b answered by vendor event 0x5b, then Read BD_ADDR, Read Local
 * Supported Features, Read Buffer Size and the controller configuration
 * commands, each completed with a Command Complete event.  The controller
 * here reports a Marvell BR/EDR 2.1 controller with no radio behind it: an
 * inquiry completes with no results and a page times out.
 */
static void robin_bt_upload_locked(Psp2RobinState *s)
{
    unsigned len;

    if (s->upload_len[ROBIN_BT_FUNC] || !s->bt_event_count) {
        return;
    }
    len = s->bt_event_len[s->bt_event_head];
    memcpy(s->upload[ROBIN_BT_FUNC], s->bt_events[s->bt_event_head], len);
    s->bt_event_head = (s->bt_event_head + 1) % ROBIN_BT_EVENT_DEPTH;
    s->bt_event_count--;
    if (s->bt_accept_bh) {
        qemu_bh_schedule(s->bt_accept_bh);
    }
    s->upload_len[ROBIN_BT_FUNC] = len;
    /* rx unit register 0x63 reads 1: the length is in two-byte units */
    s->regs[ROBIN_BT_FUNC][ROBIN_BT_REG_RX_LEN] = (len + 1) / 2;
    s->regs[ROBIN_BT_FUNC][ROBIN_REG_INT_STATUS] |= ROBIN_INT_UPLOAD;
    qemu_bh_schedule(s->irq_bh);
}

static void robin_bt_queue_locked(Psp2RobinState *s, uint8_t type,
                                  const uint8_t *hci, unsigned len)
{
    unsigned slot;
    uint8_t *frame;

    if (len + 4 > ROBIN_BT_EVENT_SIZE || s->bt_event_count >= ROBIN_BT_EVENT_DEPTH) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.robin: bt event dropped\n");
        return;
    }
    slot = (s->bt_event_head + s->bt_event_count) % ROBIN_BT_EVENT_DEPTH;
    frame = s->bt_events[slot];
    frame[0] = len + 4;
    frame[1] = (len + 4) >> 8;
    frame[2] = 0;
    frame[3] = type;
    memcpy(frame + 4, hci, len);
    s->bt_event_len[slot] = len + 4;
    s->bt_event_count++;
    robin_bt_upload_locked(s);
}

static void robin_bt_vendor_event_locked(Psp2RobinState *s, const uint8_t *data,
                                         unsigned len)
{
    uint8_t ev[0x40];

    len = MIN(len, sizeof(ev) - 2);
    ev[0] = 0xff;
    ev[1] = len;
    memcpy(ev + 2, data, len);
    robin_bt_queue_locked(s, ROBIN_BT_PKT_VENDOR, ev, len + 2);
}

static void robin_bt_inquiry_done(void *opaque)
{
    Psp2RobinState *s = opaque;
    static const uint8_t complete[] = { 0x01, 1, 0 };   /* Inquiry Complete: success */

    qemu_mutex_lock(&s->chip_lock);
    robin_bt_queue_locked(s, ROBIN_BT_PKT_EVENT, complete, sizeof(complete));
    qemu_mutex_unlock(&s->chip_lock);
}

static void robin_bt_command_locked(Psp2RobinState *s, const uint8_t *packet,
                                    unsigned length)
{
    uint8_t ev[0x110];
    unsigned hdr_len, opcode, plen, n;
    const uint8_t *params;

    if (length < 7) {
        return;
    }
    hdr_len = packet[0] | packet[1] << 8 | packet[2] << 16;
    if (s->bt_accept_bh && hdr_len > 4 && hdr_len <= length &&
        (packet[3] == ROBIN_BT_PKT_ACL || packet[3] == ROBIN_BT_PKT_SCO ||
         (packet[3] == ROBIN_BT_PKT_COMMAND && lduw_le_p(packet + 4) < 0xfc00))) {
        qemu_chr_fe_write_all(&s->bt_chr, packet + 3, 1);
        qemu_chr_fe_write_all(&s->bt_chr, packet + 4, hdr_len - 4);
        return;
    }
    if (packet[3] == ROBIN_BT_PKT_ACL) {
        return;                         /* no connection can exist: dropped */
    }
    if (hdr_len < 7 || hdr_len > length ||
        (packet[3] != ROBIN_BT_PKT_COMMAND && packet[3] != ROBIN_BT_PKT_VENDOR)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.robin: bt host packet type %u length %u ignored\n",
                      packet[3], hdr_len);
        return;
    }
    opcode = lduw_le_p(packet + 4);
    plen = MIN(packet[6], hdr_len - 7);
    params = packet + 7;

    /*
     * Commands that start a procedure get Command Status and, when the
     * procedure ends, its own event.  With no radio an inquiry finds nobody
     * and a page times out (status 0x04) at once.
     */
    switch (opcode) {
    case 0x0402:                        /* Inquiry Cancel: no Inquiry Complete */
        timer_del(s->bt_inquiry_timer);
        break;
    case 0x0401:                        /* Inquiry */
    case 0x0405:                        /* Create Connection */
    case 0x0419:                        /* Remote Name Request */
        memset(ev, 0, sizeof(ev));
        ev[0] = 0x0f;
        ev[1] = 4;
        ev[2] = 0;                      /* status: pending */
        ev[3] = 1;
        stw_le_p(ev + 4, opcode);
        robin_bt_queue_locked(s, ROBIN_BT_PKT_EVENT, ev, 6);
        memset(ev, 0, sizeof(ev));
        if (opcode == 0x0401) {
            /* Nobody answers; the inquiry ends after its length in units of
             * 1.28 s (SceBt asks for 0x30), as a radio's would.  Completing
             * at once makes SceBt restart it in a tight loop. */
            unsigned units = plen >= 4 && params[3] ? params[3] : 1;

            timer_mod(s->bt_inquiry_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      units * 1280 * SCALE_MS);
            return;
        } else if (opcode == 0x0405) {
            ev[0] = 0x03;               /* Connection Complete */
            ev[1] = 11;
            ev[2] = 0x04;
            if (plen >= 6) {
                memcpy(ev + 5, params, 6);
            }
            ev[11] = 1;                 /* ACL */
            n = 13;
        } else {
            ev[0] = 0x07;               /* Remote Name Request Complete */
            ev[1] = 255;
            ev[2] = 0x04;
            if (plen >= 6) {
                memcpy(ev + 3, params, 6);
            }
            n = 257;
        }
        robin_bt_queue_locked(s, ROBIN_BT_PKT_EVENT, ev, n);
        return;
    default:
        break;
    }

    /* Command Complete: number of HCI command packets, opcode, status */
    memset(ev, 0, sizeof(ev));
    ev[0] = 0x0e;
    ev[2] = 1;
    stw_le_p(ev + 3, opcode);
    ev[5] = 0;
    n = 6;
    switch (opcode) {
    case 0x1001:                        /* Read Local Version Information */
        ev[n] = 6;                      /* HCI 4.0 */
        ev[n + 3] = 6;
        stw_le_p(ev + n + 4, 0x0048);   /* Marvell */
        n += 8;
        break;
    case 0x1002:                        /* Read Local Supported Commands */
        memset(ev + n, 0xff, 64);
        n += 64;
        break;
    case 0x1003:                        /* Read Local Supported Features */
        memcpy(ev + n, "\xff\xff\x8f\xfe\xdb\xff\x5b\x87", 8);
        n += 8;
        break;
    case 0x1004:                        /* Read Local Extended Features */
        ev[n] = plen ? params[0] : 0;
        ev[n + 1] = 1;
        if (ev[n] == 0) {
            memcpy(ev + n + 2, "\xff\xff\x8f\xfe\xdb\xff\x5b\x87", 8);
        } else {
            ev[n + 2] = 0x03;           /* secure simple pairing, no LE */
        }
        n += 10;
        break;
    case 0x1005:                        /* Read Buffer Size */
        stw_le_p(ev + n, 1021);         /* ACL data packet length */
        ev[n + 2] = 64;                 /* SCO data packet length */
        stw_le_p(ev + n + 3, 8);        /* ACL packets */
        stw_le_p(ev + n + 5, 8);        /* SCO packets */
        n += 7;
        break;
    case 0x1009:                        /* Read BD_ADDR: the WLAN MAC plus one */
        memcpy(ev + n, s->conf.macaddr.a, 6);
        ev[n + 5] += 1;
        n += 6;
        break;
    case 0x0c14:                        /* Read Local Name */
        n += 248;
        break;
    case 0x0c23:                        /* Read Class of Device */
        n += 3;
        break;
    case 0x0c25:                        /* Read Voice Setting */
        stw_le_p(ev + n, 0x0060);
        n += 2;
        break;
    case 0x0c15:                        /* Read Connection Accept Timeout */
    case 0x0c17:                        /* Read Page Timeout */
    case 0x0c1b:                        /* Read Page Scan Activity */
    case 0x0c1d:                        /* Read Inquiry Scan Activity */
        n += 4;
        break;
    /*
     * LE reads, which the features above (LE supported) invite.  Values
     * of a plain LE 4.0 controller: nothing optional, a 27-byte ACL
     * buffer, eight white list entries.
     */
    case 0x2002:                        /* LE Read Buffer Size */
        stw_le_p(ev + n, 27);
        ev[n + 2] = 8;
        n += 3;
        break;
    case 0x2003:                        /* LE Read Local Supported Features */
        n += 8;
        break;
    case 0x201c:                        /* LE Read Supported States */
        memset(ev + n, 0xff, 3);        /* the 4.0 states, bits 0-28 */
        ev[n + 3] = 0x1f;
        n += 8;
        break;
    case 0x200f:                        /* LE Read White List Size */
        ev[n++] = 8;
        break;
    case 0x2007:                        /* LE Read Advertising Channel TX Power */
        ev[n++] = 0;
        break;
    case 0x0c38:                        /* Read Number of Supported IAC: one */
        ev[n++] = 1;
        break;
    case 0x0c39:                        /* Read Current IAC LAP: the GIAC */
        ev[n++] = 1;
        ev[n++] = 0x33;
        ev[n++] = 0x8b;
        ev[n++] = 0x9e;
        break;
    case 0x0c19:                        /* Read Scan Enable */
    case 0x0c55:                        /* Read Simple Pairing Mode */
    case 0x0c58:                        /* Read Inquiry Response TX Power */
    case 0x0c5a:                        /* Read Default Erroneous Data Reporting */
        n += 1;
        break;
    case 0x0c57:                        /* Read Local OOB Data */
        n += 32;
        break;
    case 0x0c0d:                        /* Read Stored Link Key: none of none */
        n += 4;
        break;
    default:
        /*
         * Read Local Supported Commands claims everything, so Linux asks
         * for optional values too and fails the controller's setup when a
         * reply is shorter than it expects.  Zeros after the status: a
         * longer reply is accepted, and nothing here has a value to give.
         */
        n += 16;
        break;
    }
    ev[1] = n - 2;
    robin_bt_queue_locked(s, ROBIN_BT_PKT_EVENT, ev, n);

    switch (opcode) {
    case 0xfc5b: {                      /* module config: bring-up or shutdown */
        uint8_t v[3] = { 0x5b, plen ? params[0] : 0xf1, 0x00 };

        robin_bt_vendor_event_locked(s, v, sizeof(v));
        break;
    }
    case 0xfc5a: {                      /* host sleep enable: activated */
        uint8_t v[2] = { 0x5a, 0x00 };

        robin_bt_vendor_event_locked(s, v, sizeof(v));
        break;
    }
    case 0xfc59: {                      /* host sleep config: gpio, gap */
        uint8_t v[4] = { 0x59, plen ? params[0] : 0, plen > 1 ? params[1] : 0, 0 };

        robin_bt_vendor_event_locked(s, v, sizeof(v));
        break;
    }
    case 0xfc23: {                      /* auto sleep mode */
        uint8_t v[3] = { 0x23, plen ? params[0] : 0, 0 };

        robin_bt_vendor_event_locked(s, v, sizeof(v));
        break;
    }
    default:
        break;
    }
}

static void robin_bt_accept_bh(void *opaque)
{
    Psp2RobinState *s = opaque;

    qemu_chr_fe_accept_input(&s->bt_chr);
}

static int robin_bt_can_read(void *opaque)
{
    Psp2RobinState *s = opaque;
    int room;

    qemu_mutex_lock(&s->chip_lock);
    room = s->bt_event_count < ROBIN_BT_EVENT_DEPTH;
    qemu_mutex_unlock(&s->chip_lock);
    return room;
}

/* The whole H4 packet's length once its header is in bt_rx, else 0 */
static unsigned robin_bt_h4_len(const uint8_t *p, unsigned n)
{
    switch (p[0]) {
    case ROBIN_BT_PKT_EVENT:
        return n >= 3 ? 3 + p[2] : 0;
    case ROBIN_BT_PKT_ACL:
        return n >= 5 ? 5 + lduw_le_p(p + 3) : 0;
    case ROBIN_BT_PKT_SCO:
        return n >= 4 ? 4 + p[3] : 0;
    }
    return 0;
}

static void robin_bt_read(void *opaque, const uint8_t *buf, int size)
{
    Psp2RobinState *s = opaque;
    int i;

    qemu_mutex_lock(&s->chip_lock);
    for (i = 0; i < size; i++) {
        unsigned want;

        if (!s->bt_rx_len && buf[i] != ROBIN_BT_PKT_EVENT && buf[i] != ROBIN_BT_PKT_ACL &&
            buf[i] != ROBIN_BT_PKT_SCO) {
            error_report("psp2.robin: bt-hci sent packet type %u", buf[i]);
            continue;
        }
        s->bt_rx[s->bt_rx_len++] = buf[i];
        want = robin_bt_h4_len(s->bt_rx, s->bt_rx_len);
        if (want && want + 3 > ROBIN_BT_EVENT_SIZE) {
            /* a card packet is the H4 one less its type byte plus a four-byte header */
            error_report("psp2.robin: bt-hci packet of %u bytes is longer than a card packet",
                         want);
            s->bt_rx_len = 0;
            continue;
        }
        if (want && s->bt_rx_len == want) {
            robin_bt_queue_locked(s, s->bt_rx[0], s->bt_rx + 1, want - 1);
            s->bt_rx_len = 0;
        }
    }
    qemu_mutex_unlock(&s->chip_lock);
}

static void robin_service_work_locked(Psp2RobinState *s, unsigned func,
                                      const RobinWorkItem *item)
{
    unsigned i;

    /* The port window: ports 0-15, and mwifiex's multi-port aggregation
     * addresses (0x1000 | port bitmap << 4 | first port) above them. */
    if (item->address >= ROBIN_IO_PORT && item->address < 2 * ROBIN_IO_PORT) {
        /* The firmware owns the mailbox framing.  Keep this operation on the
         * function worker and account for it without fabricating a response
         * or an interrupt before the mailbox protocol is recovered. */
        s->mailbox_bytes[func] += item->length;
        if (func == ROBIN_WLAN_FUNC) {
            /* Assembled the way the BT packets below are, to the length in
             * the packet's first two bytes.  A packet never spans two CMD53s:
             * one that ended short is dropped rather than left to swallow
             * the next packet. */
            unsigned take;
            unsigned hdr_len;

            if (item->start && s->wlan_host_len) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "psp2.robin: wlan host packet of %u bytes dropped "
                              "after %u\n", lduw_le_p(s->wlan_host), s->wlan_host_len);
                s->wlan_host_len = 0;
            }
            take = MIN(item->length,
                       (unsigned)sizeof(s->wlan_host) - s->wlan_host_len);

            memcpy(s->wlan_host + s->wlan_host_len, item->data, take);
            s->wlan_host_len += take;
            if (s->wlan_host_len >= 4) {
                hdr_len = lduw_le_p(s->wlan_host);
                if (hdr_len < 4 || hdr_len > sizeof(s->wlan_host)) {
                    qemu_log_mask(LOG_GUEST_ERROR,
                                  "psp2.robin: wlan host packet length %u\n", hdr_len);
                    s->wlan_host_len = 0;
                } else if (s->wlan_host_len >= hdr_len) {
                    robin_wlan_command_locked(s, s->wlan_host, hdr_len);
                    s->wlan_host_len = 0;
                }
            }
        } else if (func == ROBIN_BT_FUNC && qatomic_read(&s->fw_ready)) {
            /* SceBt writes a packet padded to 0x80-byte blocks and SDIF
             * hands the blocks over one at a time: assemble the packet up
             * to the length in its header, then drop the padding. */
            unsigned take = MIN(item->length,
                                (unsigned)sizeof(s->bt_host) - s->bt_host_len);
            unsigned hdr_len;

            memcpy(s->bt_host + s->bt_host_len, item->data, take);
            s->bt_host_len += take;
            if (s->bt_host_len >= 4) {
                hdr_len = s->bt_host[0] | s->bt_host[1] << 8 | s->bt_host[2] << 16;
                if (hdr_len < 4 || hdr_len > sizeof(s->bt_host)) {
                    qemu_log_mask(LOG_GUEST_ERROR,
                                  "psp2.robin: bt host packet length %u\n", hdr_len);
                    s->bt_host_len = 0;
                } else if (s->bt_host_len >= hdr_len) {
                    robin_bt_command_locked(s, s->bt_host, hdr_len);
                    s->bt_host_len = 0;
                }
            }
        }
        /* The packet is taken: the port is free for the next one. */
        s->regs[func][ROBIN_REG_INT_STATUS] |= ROBIN_INT_DOWNLOAD;
        qemu_bh_schedule(s->irq_bh);
        return;
    }

    for (i = 0; i < item->length; i++) {
        uint32_t address = item->address + (item->increment ? i : 0);

        if (address < ROBIN_FUNC_REGS) {
            robin_write_reg(s, func, address, item->data[i]);
        }
    }
}

static void *robin_function_thread(void *opaque)
{
    RobinWorkerArg *worker_arg = opaque;
    Psp2RobinState *s = worker_arg->state;
    RobinFunctionWorker *worker = &s->function_worker[worker_arg->func];
    unsigned func = worker_arg->func;

    g_free(worker_arg);
    qemu_mutex_lock(&s->chip_lock);
    for (;;) {
        RobinWorkItem item;

        while (!worker->count && !s->chip_thread_quit) {
            qemu_cond_wait(&worker->cond, &s->chip_lock);
        }
        if (s->chip_thread_quit) {
            qemu_mutex_unlock(&s->chip_lock);
            return NULL;
        }
        item = worker->count ? s->function_queue[func][worker->head] :
                               (RobinWorkItem) { 0 };
        if (worker->count) {
            worker->head = (worker->head + 1) % ROBIN_WORK_DEPTH;
            worker->count--;
        }
        robin_service_work_locked(s, func, &item);
        worker->completed++;
        qemu_mutex_unlock(&s->chip_lock);
        qemu_mutex_lock(&s->chip_lock);
    }
}

static bool robin_queue_work_locked(Psp2RobinState *s, unsigned func,
                                    const RobinWorkItem *item)
{
    RobinFunctionWorker *worker = &s->function_worker[func];

    if (!worker->started || worker->count >= ROBIN_WORK_DEPTH) {
        return false;
    }
    s->function_queue[func][worker->tail] = *item;
    worker->tail = (worker->tail + 1) % ROBIN_WORK_DEPTH;
    worker->count++;
    worker->submitted++;
    qemu_cond_signal(&worker->cond);
    return true;
}

static void *robin_chip_thread(void *opaque)
{
    Psp2RobinState *s = opaque;

    qemu_mutex_lock(&s->chip_lock);
    for (;;) {
        while (!s->firmware_pending && !s->chip_thread_quit) {
            qemu_cond_wait(&s->chip_cond, &s->chip_lock);
        }
        if (s->chip_thread_quit) {
            qemu_mutex_unlock(&s->chip_lock);
            return NULL;
        }
        s->firmware_pending = false;
        s->firmware_valid = robin_validate_firmware(s);
        if (s->firmware_valid) {
            robin_set_fw_ready(s);
        } else {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "psp2.robin: rejected malformed firmware stream (%u bytes)\n",
                          s->fw_bytes);
        }
    }
}

static uint8_t robin_read_reg(Psp2RobinState *s, unsigned func,
                              uint32_t addr)
{
    if (func == 0) {
        if (addr < ROBIN_CIS_SIZE) {
            switch (addr) {
            case 0x02: /* IOEx */
                return s->io_enable;
            case 0x03: /* IORx */
                return s->io_enable;
            case 0x04: /* IENx */
                return s->int_enable;
            case 0x05: { /* INTx: functions with an unmasked status bit */
                uint8_t pending = 0;
                unsigned f;

                for (f = ROBIN_WLAN_FUNC; f <= ROBIN_BT_FUNC; f++) {
                    if (s->regs[f][ROBIN_REG_INT_STATUS] &
                        s->regs[f][ROBIN_REG_INT_MASK]) {
                        pending |= 1 << f;
                    }
                }
                return pending;
            }
            default:
                return s->cccr_cis[addr];
            }
        }
        return 0xff;
    }
    if (func > ROBIN_NUM_FUNCS) {
        return 0xff;
    }
    if (addr < ROBIN_FUNC_REGS) {
        /*
         * Either function can download the combined image (SceWlanBt and
         * mwifiex use WLAN, btmrvl BT): the first to ask for data owns the
         * download, and the other one's status register 0x60 reads nonzero
         * meanwhile, which both Linux drivers take for "not the winner".
         */
        if ((addr == 0x40 || addr == 0x41) && !qatomic_read(&s->fw_ready)) {
            unsigned request;

            if (s->fw_owner && s->fw_owner != func) {
                return 0;
            }
            s->fw_owner = func;
            request = robin_fw_request(s);
            s->fw_want = s->fw_bytes + request;
            return addr == 0x40 ? request : request >> 8;
        }
        if (addr == 0x60 && !qatomic_read(&s->fw_ready) &&
            s->fw_owner && s->fw_owner != func) {
            return 0x01;
        }
        if (addr == ROBIN_REG_INT_STATUS) {
            uint8_t value = s->regs[func][addr];

            s->regs[func][addr] &= ~s->regs[func][ROBIN_REG_INT_RSR];
            qemu_bh_schedule(s->irq_bh);
            return value;
        }
        return s->regs[func][addr];
    }
    return 0;
}

static void robin_write_reg(Psp2RobinState *s, unsigned func,
                            uint32_t addr, uint8_t value)
{
    if (func == 0) {
        switch (addr) {
        case 0x02: /* IOEx */
            s->io_enable = value & 0x06;
            break;
        case 0x04: /* IENx */
            s->int_enable = value & 0x07;
            qemu_bh_schedule(s->irq_bh);
            break;
        case 0x06: /* abort/reset */
            if (value & 0x08) {
                s->fw_bytes = 0;
    s->fw_want = 0;
    s->fw_owner = 0;
                qatomic_set(&s->fw_ready, false);
                s->firmware_pending = false;
                s->firmware_valid = false;
            }
            break;
        case 0x10 ... 0x11: /* function zero block size */
            s->cccr_cis[addr] = value;
            s->block_size[0] = s->cccr_cis[0x10] |
                               s->cccr_cis[0x11] << 8;
            break;
        default:
            /* Bus width, speed, and power controls retain their value. */
            if (addr == 0x07 || addr == 0x12 || addr == 0x13) {
                s->cccr_cis[addr] = value;
            }
            break;
        }
        if (addr >= 0x100 && addr < 0x300) {
            unsigned f = addr >> 8;
            unsigned off = addr & 0xff;

            if (off == 0x10 || off == 0x11) {
                s->cccr_cis[addr] = value;
                s->block_size[f] = s->cccr_cis[f * 0x100 + 0x10] |
                                   s->cccr_cis[f * 0x100 + 0x11] << 8;
            }
        }
        return;
    }
    if (func == ROBIN_BT_FUNC && addr == ROBIN_BT_REG_CFG && (value & 2) &&
        qatomic_read(&s->fw_ready)) {
        /* Host power-up request (btmrvl HOST_POWER_UP): the firmware wakes
         * and reports its power state; SceBt takes any packet as the wake. */
        uint8_t v[2] = { 0x20, 0x00 };

        robin_bt_vendor_event_locked(s, v, sizeof(v));
    }
    if (func <= ROBIN_NUM_FUNCS && addr < ROBIN_FUNC_REGS) {
        if (addr == ROBIN_REG_INT_STATUS) {
            /* Written zeroes clear; the driver acknowledges this way when the
             * bits are not set to clear on read. */
            s->regs[func][addr] &= value;
        } else {
            s->regs[func][addr] = value;
        }
        if (addr == ROBIN_REG_INT_STATUS || addr == ROBIN_REG_INT_MASK) {
            qemu_bh_schedule(s->irq_bh);
        }
    }
}

static size_t robin_do_command(SDState *sd, SDRequest *req,
                               uint8_t *resp, size_t respsz)
{
    Psp2RobinState *s = PSP2_ROBIN(sd);
    uint32_t arg = req->arg;
    unsigned func;
    uint32_t addr;
    uint32_t count;
    uint32_t value = 0;

    switch (req->cmd) {
    case 0: /* GO_IDLE_STATE */
        s->io_initialized = false;
        s->xfer_remaining = 0;
        return 0;
    case 5: /* IO_SEND_OP_COND, R4: ready, two functions, 3.2-3.4V */
        s->io_initialized = true;
        robin_put_response(resp, respsz, 0xa0ff8000);
        return 4;
    case 3: /* SEND_RELATIVE_ADDR, R6 */
        if (!s->io_initialized) {
            return 0;
        }
        robin_put_response(resp, respsz, (uint32_t)s->rca << 16);
        return 4;
    case 7: /* SELECT_CARD */
        robin_put_response(resp, respsz, 0);
        return 4;
    case 52: /* IO_RW_DIRECT, R5 */
        func = (arg >> 28) & 7;
        addr = (arg >> 9) & 0x1ffff;
        if (func > ROBIN_NUM_FUNCS) {
            value = 1 << 9;
        } else if (arg >> 31) {
            robin_write_reg(s, func, addr, arg);
            value = (arg & (1 << 27)) ? robin_read_reg(s, func, addr) :
                                        (arg & 0xff);
        } else {
            value = robin_read_reg(s, func, addr);
        }
        robin_put_response(resp, respsz, value);
        return 4;
    case 53: /* IO_RW_EXTENDED, R5 */
        func = (arg >> 28) & 7;
        addr = (arg >> 9) & 0x1ffff;
        count = arg & 0x1ff;
        if (func > ROBIN_NUM_FUNCS) {
            robin_put_response(resp, respsz, 1 << 9);
            return 4;
        }
        if (arg & (1 << 27)) {
            count = (count ? count : 512) *
                    (s->block_size[func] ? s->block_size[func] : 512);
        } else {
            count = count ? count : 512;
        }
        if (s->xfer_write && s->xfer_remaining && s->xfer_func == ROBIN_WLAN_FUNC &&
            s->xfer_addr >= ROBIN_IO_PORT) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "psp2.robin: CMD53 while %u bytes of a write to %05x "
                          "were still to come\n", s->xfer_remaining, s->xfer_addr);
        }
        s->xfer_func = func;
        s->xfer_addr = addr;
        s->xfer_remaining = count;
        s->xfer_fresh = true;
        s->xfer_increment = arg & (1 << 26);
        s->xfer_write = arg >> 31;
        s->xfer_offset = 0;
        robin_put_response(resp, respsz, 0);
        return 4;
    default:
        return 0;
    }
}

static size_t robin_write_data(SDState *sd, const void *buf, size_t len)
{
    Psp2RobinState *s = PSP2_ROBIN(sd);
    const uint8_t *data = buf;
    size_t consume = MIN(len, s->xfer_remaining);
    size_t offset;

    if (!consume) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.robin: %zu bytes written past the CMD53's count\n", len);
        return len;
    }
    qemu_mutex_lock(&s->chip_lock);
    if (s->xfer_addr == ROBIN_IO_PORT && !qatomic_read(&s->fw_ready) &&
        (s->xfer_func == s->fw_owner ||
         (!s->fw_owner && s->xfer_func == ROBIN_WLAN_FUNC))) {
        /* What the last request asked for; the rest is block padding. */
        unsigned wanted = MIN((unsigned)consume,
                              s->fw_want > s->fw_bytes ? s->fw_want - s->fw_bytes : 0);

        memcpy(&s->firmware_stream[s->fw_bytes], data, wanted);
        s->fw_bytes += wanted;
        if (wanted && !robin_fw_request(s)) {
            s->firmware_pending = true;
            qemu_cond_signal(&s->chip_cond);
        }
    } else if (s->xfer_func >= ROBIN_WLAN_FUNC &&
               s->xfer_func <= ROBIN_BT_FUNC) {
        /* Queue post-download traffic for the logical WLAN/BT workers.  A
         * full queue falls back to the same operation synchronously, which
         * preserves correctness under a host-side burst. */
        for (offset = 0; offset < consume;) {
            size_t chunk = MIN(consume - offset, (size_t)ROBIN_WORK_CHUNK);
            uint32_t address = s->xfer_addr;
            RobinWorkItem item = {
                .address = address,
                .length = chunk,
                .increment = s->xfer_increment,
                .start = s->xfer_fresh,
            };

            s->xfer_fresh = false;

            memcpy(item.data, data + offset, chunk);
            /* The data ports are FIFOs: an incrementing CMD53 (SceWlanBt
             * sets the OP bit) stays on its port for every block. */
            if (s->xfer_increment && s->xfer_addr < ROBIN_IO_PORT) {
                s->xfer_addr += chunk;
            }
            if (!robin_queue_work_locked(s, s->xfer_func, &item)) {
                robin_service_work_locked(s, s->xfer_func, &item);
            }
            offset += chunk;
        }
    } else if (s->xfer_func == 0 && s->xfer_addr < ROBIN_FUNC_REGS) {
        for (offset = 0; offset < consume; offset++) {
            robin_write_reg(s, 0, s->xfer_addr, data[offset]);
            if (s->xfer_increment) {
                s->xfer_addr++;
            }
        }
    }
    s->xfer_remaining -= consume;
    qemu_mutex_unlock(&s->chip_lock);
    return consume;
}

static size_t robin_read_data(SDState *sd, void *buf, size_t len)
{
    Psp2RobinState *s = PSP2_ROBIN(sd);
    uint8_t *data = buf;
    size_t consume = MIN(len, s->xfer_remaining);
    size_t i;

    if (!consume) {
        memset(buf, 0xff, len);
        return len;
    }
    qemu_mutex_lock(&s->chip_lock);
    if (s->xfer_addr >= ROBIN_IO_PORT && s->xfer_func >= ROBIN_WLAN_FUNC &&
        s->xfer_func <= ROBIN_BT_FUNC) {
        /* The packet waiting on the port, padded to the blocks asked for. */
        unsigned func = s->xfer_func;

        for (i = 0; i < consume; i++, s->xfer_offset++) {
            data[i] = s->xfer_offset < s->upload_len[func] ?
                      s->upload[func][s->xfer_offset] : 0;
        }
        if (consume == s->xfer_remaining) {
            s->upload_len[func] = 0;
            s->regs[func][ROBIN_REG_RD_BITMAP] &= ~1;
            if (func == ROBIN_WLAN_FUNC) {
                robin_wlan_next_upload_locked(s);
                qemu_bh_schedule(s->irq_bh);
            }
            if (func == ROBIN_BT_FUNC) {
                s->regs[func][ROBIN_BT_REG_RX_LEN] = 0;
                robin_bt_upload_locked(s);
            }
        }
    } else {
        /*
         * SceWlanBt, like Linux's mwifiex, fetches a function's register file
         * with one fixed-address read at register 0 and expects the registers
         * in sequence, so a function's registers always advance.
         */
        bool advance = s->xfer_increment || s->xfer_func != 0;

        for (i = 0; i < consume; i++) {
            data[i] = robin_read_reg(s, s->xfer_func, s->xfer_addr);
            if (advance) {
                s->xfer_addr++;
            }
        }
    }
    s->xfer_remaining -= consume;
    qemu_mutex_unlock(&s->chip_lock);
    return consume;
}

static bool robin_receive_ready(SDState *sd)
{
    Psp2RobinState *s = PSP2_ROBIN(sd);

    return s->xfer_write && s->xfer_remaining;
}

static bool robin_data_ready(SDState *sd)
{
    Psp2RobinState *s = PSP2_ROBIN(sd);

    return !s->xfer_write && s->xfer_remaining;
}

static bool robin_inserted(SDState *sd)
{
    return true;
}

static bool robin_readonly(SDState *sd)
{
    return false;
}

static void robin_reset(DeviceState *dev)
{
    Psp2RobinState *s = PSP2_ROBIN(dev);
    unsigned func;

    qemu_mutex_lock(&s->chip_lock);
    memset(s->cccr_cis, 0, sizeof(s->cccr_cis));
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->block_size, 0, sizeof(s->block_size));
    s->rca = 1;
    s->io_enable = 0;
    s->int_enable = 0;
    s->io_initialized = false;
    s->fw_bytes = 0;
    s->fw_want = 0;
    s->fw_owner = 0;
    s->fw_ready = false;
    s->firmware_pending = false;
    s->firmware_valid = false;
    memset(s->firmware_stream, 0, sizeof(s->firmware_stream));
    memset(s->upload_len, 0, sizeof(s->upload_len));
    s->wlan_hs_event_pending = false;
    s->wlan_scan_event_pending = false;
    s->wlan_host_len = 0;
    s->wlan_reply_len = 0;
    s->tx_count = 0;
    s->bt_event_head = 0;
    s->bt_event_count = 0;
    s->bt_host_len = 0;
    s->bt_rx_len = 0;
    timer_del(s->bt_inquiry_timer);
    s->regs[ROBIN_BT_FUNC][0x63] = 1;   /* rx unit: two-byte lengths in 0x62 */
    s->xfer_remaining = 0;
    memset(s->mailbox_bytes, 0, sizeof(s->mailbox_bytes));
    for (func = ROBIN_WLAN_FUNC; func <= ROBIN_BT_FUNC; func++) {
        s->function_worker[func].head = 0;
        s->function_worker[func].tail = 0;
        s->function_worker[func].count = 0;
        s->function_worker[func].submitted = 0;
        s->function_worker[func].completed = 0;
    }

    s->cccr_cis[0x00] = 0x32; /* CCCR 1.20, SDIO 2.00 */
    s->cccr_cis[0x01] = 0x02; /* SD physical spec 2.00 */
    s->cccr_cis[0x08] = 0x02; /* multi-block transfers */
    s->cccr_cis[0x09] = 0x00;
    s->cccr_cis[0x0a] = 0x10;
    s->cccr_cis[0x13] = 0x01; /* high-speed capable */
    {
        uint8_t *p = &s->cccr_cis[0x1000];

        *p++ = 0x20; /* CISTPL_MANFID */
        *p++ = 4;
        *p++ = 0xdf;
        *p++ = 0x02;
        *p++ = 0x19;
        *p++ = 0x91;
        *p++ = 0x22; /* CISTPL_FUNCE common */
        *p++ = 4;
        *p++ = 0;
        *p++ = 0x00;
        *p++ = 0x02; /* function-zero block size: 512 */
        *p++ = 0x32; /* 25 Mbit/s */
        *p = 0xff;
    }
    for (func = ROBIN_WLAN_FUNC; func <= ROBIN_BT_FUNC; func++) {
        s->cccr_cis[func * 0x100] = 0x0f; /* vendor-specific interface */
        s->block_size[func] = 0x100;
        s->cccr_cis[func * 0x100 + 0x10] = 0x00;
        s->cccr_cis[func * 0x100 + 0x11] = 0x01;
        s->regs[func][0x5c] = 0x40; /* supported Robin A-series revision */
        s->regs[func][0x6a] = 1;
        s->regs[func][0x78] = ROBIN_IO_PORT & 0xff;
        s->regs[func][0x79] = (ROBIN_IO_PORT >> 8) & 0xff;
        s->regs[func][0x7a] = (ROBIN_IO_PORT >> 16) & 0xff;
    }
    s->regs[ROBIN_WLAN_FUNC][0x30] = 0x09; /* I/O and download ready */
    s->regs[ROBIN_BT_FUNC][0x30] = 0x09;   /* btmrvl can download too */
    robin_make_cis(s, ROBIN_WLAN_FUNC, 0x1100, 0x9119);
    robin_make_cis(s, ROBIN_BT_FUNC, 0x1200, 0x911a);
    qemu_mutex_unlock(&s->chip_lock);
}

static void robin_realize(DeviceState *dev, Error **errp)
{
    Psp2RobinState *s = PSP2_ROBIN(dev);
    unsigned func;

    qemu_mutex_init(&s->chip_lock);
    qemu_cond_init(&s->chip_cond);
    s->chip_thread_quit = false;
    s->irq_bh = qemu_bh_new(robin_irq_bh, s);
    s->tx_bh = qemu_bh_new(robin_tx_bh, s);
    s->rx_bh = qemu_bh_new(robin_rx_bh, s);
    s->bt_inquiry_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, robin_bt_inquiry_done, s);
    if (qemu_chr_fe_backend_connected(&s->bt_chr)) {
        s->bt_accept_bh = qemu_bh_new(robin_bt_accept_bh, s);
        qemu_chr_fe_set_handlers(&s->bt_chr, robin_bt_can_read, robin_bt_read, NULL, NULL,
                                 s, NULL, true);
    }
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    if (s->conf.peers.ncs[0]) {
        s->nic = qemu_new_nic(&robin_net_info, &s->conf,
                              object_get_typename(OBJECT(dev)), dev->id,
                              &dev->mem_reentrancy_guard, s);
    }

    for (func = ROBIN_WLAN_FUNC; func <= ROBIN_BT_FUNC; func++) {
        RobinWorkerArg *worker_arg = g_new0(RobinWorkerArg, 1);

        worker_arg->state = s;
        worker_arg->func = func;
        qemu_cond_init(&s->function_worker[func].cond);
        s->function_worker[func].started = true;
        qemu_thread_create(&s->function_worker[func].thread,
                           func == ROBIN_WLAN_FUNC ?
                           "psp2/robin-wlan" : "psp2/robin-bt",
                           robin_function_thread, worker_arg,
                           QEMU_THREAD_JOINABLE);
    }
    s->chip_thread_started = true;
    qemu_thread_create(&s->chip_thread, "psp2/robin", robin_chip_thread,
                       s, QEMU_THREAD_JOINABLE);
}

static void robin_unrealize(DeviceState *dev)
{
    Psp2RobinState *s = PSP2_ROBIN(dev);
    unsigned func;

    if (!s->chip_thread_started) {
        return;
    }
    qemu_mutex_lock(&s->chip_lock);
    s->chip_thread_quit = true;
    qemu_cond_signal(&s->chip_cond);
    for (func = ROBIN_WLAN_FUNC; func <= ROBIN_BT_FUNC; func++) {
        qemu_cond_signal(&s->function_worker[func].cond);
    }
    qemu_mutex_unlock(&s->chip_lock);
    for (func = ROBIN_WLAN_FUNC; func <= ROBIN_BT_FUNC; func++) {
        qemu_thread_join(&s->function_worker[func].thread);
        qemu_cond_destroy(&s->function_worker[func].cond);
        s->function_worker[func].started = false;
    }
    qemu_thread_join(&s->chip_thread);
    qemu_bh_delete(s->irq_bh);
    qemu_bh_delete(s->tx_bh);
    qemu_bh_delete(s->rx_bh);
    timer_free(s->bt_inquiry_timer);
    if (s->nic) {
        qemu_del_nic(s->nic);
        s->nic = NULL;
    }
    qemu_cond_destroy(&s->chip_cond);
    qemu_mutex_destroy(&s->chip_lock);
    s->chip_thread_started = false;
}

static int robin_post_load(void *opaque, int version_id)
{
    Psp2RobinState *s = opaque;

    (void)version_id;

    if (s->firmware_pending && s->chip_thread_started) {
        qemu_mutex_lock(&s->chip_lock);
        qemu_cond_signal(&s->chip_cond);
        qemu_mutex_unlock(&s->chip_lock);
    }
    return 0;
}

static const VMStateDescription vmstate_robin = {
    .name = "psp2-robin",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = robin_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(rca, Psp2RobinState),
        VMSTATE_UINT8_ARRAY(cccr_cis, Psp2RobinState, ROBIN_CIS_SIZE),
        VMSTATE_UINT8_2DARRAY(regs, Psp2RobinState,
                             ROBIN_NUM_FUNCS + 1, ROBIN_FUNC_REGS),
        VMSTATE_UINT16_ARRAY(block_size, Psp2RobinState,
                             ROBIN_NUM_FUNCS + 1),
        VMSTATE_UINT8(io_enable, Psp2RobinState),
        VMSTATE_UINT8(int_enable, Psp2RobinState),
        VMSTATE_BOOL(io_initialized, Psp2RobinState),
        VMSTATE_UINT32(fw_bytes, Psp2RobinState),
        VMSTATE_UINT32(fw_want, Psp2RobinState),
        VMSTATE_UINT8(fw_owner, Psp2RobinState),
        VMSTATE_BOOL(fw_ready, Psp2RobinState),
        VMSTATE_BOOL(firmware_pending, Psp2RobinState),
        VMSTATE_BOOL(firmware_valid, Psp2RobinState),
        VMSTATE_UINT8_ARRAY(firmware_stream, Psp2RobinState,
                            ROBIN_FW_MAX),
        VMSTATE_UINT8(xfer_func, Psp2RobinState),
        VMSTATE_UINT32(xfer_addr, Psp2RobinState),
        VMSTATE_UINT32(xfer_remaining, Psp2RobinState),
        VMSTATE_BOOL(xfer_increment, Psp2RobinState),
        VMSTATE_BOOL(xfer_write, Psp2RobinState),
        VMSTATE_TIMER_PTR(bt_inquiry_timer, Psp2RobinState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property robin_properties[] = {
    DEFINE_NIC_PROPERTIES(Psp2RobinState, conf),
    /* An open access point for scans to find; none when unset. */
    DEFINE_PROP_STRING("ssid", Psp2RobinState, ssid),
    DEFINE_PROP_UINT8("channel", Psp2RobinState, channel, 6),
    /* A radio for the Bluetooth function: H4 over a chardev */
    DEFINE_PROP_CHR("bt-hci", Psp2RobinState, bt_chr),
};

static void robin_instance_init(Object *obj)
{
    Psp2RobinState *s = PSP2_ROBIN(obj);

    qdev_init_gpio_out_named(DEVICE(obj), &s->sdio_irq, "sdio-irq", 1);
}

/* Idle lines are pulled high; low DAT0 is busy to Linux's sdhci_card_busy. */
static uint8_t robin_get_dat_lines(SDState *sd)
{
    return 0xf;
}

static bool robin_get_cmd_line(SDState *sd)
{
    return true;
}

static void robin_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SDCardClass *sc = SDMMC_COMMON_CLASS(klass);

    dc->desc = "PSP2 Marvell 88W8787 WLAN/Bluetooth SDIO card";
    dc->vmsd = &vmstate_robin;
    device_class_set_props(dc, robin_properties);
    dc->realize = robin_realize;
    dc->unrealize = robin_unrealize;
    device_class_set_legacy_reset(dc, robin_reset);
    sc->do_command = robin_do_command;
    sc->write_data = robin_write_data;
    sc->read_data = robin_read_data;
    sc->receive_ready = robin_receive_ready;
    sc->data_ready = robin_data_ready;
    sc->get_inserted = robin_inserted;
    sc->get_readonly = robin_readonly;
    sc->get_dat_lines = robin_get_dat_lines;
    sc->get_cmd_line = robin_get_cmd_line;
}

/*
 * The SDIO card of a PSP2 debug SDIO controller (hw/arm/psp2-debug-sdio.c),
 * which the DevKit CP board's SDIA or SDIB host enumerates.
 *
 * Function 1 is the controller's window, reached through the "function"
 * region.  The Vita writes the card's CIS into that window, the common tuples
 * at +0x400 and function 1's at +0x480, and sets bit 0 of +0x040 when it is
 * done.  The card's own CCCR and FBR are in no firmware: the values below are
 * what the CP's MMC core reads (mmc_attach_sdio, sdio_irq_thread), with no
 * high speed, block mode or low-speed flags, and CIS pointers into the Vita's
 * tuples.
 */
#define DSDIO_CARD_RCA          1
#define DSDIO_CARD_CIS          0x1000      /* the function window's +0x400 */
#define DSDIO_CARD_CIS_END      0x1100
#define DSDIO_CARD_FUNC_CIS     0x1080      /* +0x480 */
#define DSDIO_FN_READY          0x040
#define DSDIO_FN_CIS            0x400
#define DSDIO_FN_CIS_OCR        0x496       /* TPLFE_OCR of function 1 */
#define DSDIO_FN_SIZE           0x10000
#define DSDIO_R5_FUNCTION       (1 << 9)
typedef struct Psp2DebugSdioCardState {
    SDState parent_obj;

    MemoryRegion *function;
    MemoryRegion *fifo;
    AddressSpace as;
    AddressSpace fifo_as;
    qemu_irq sdio_irq;
    bool function_irq;

    bool initialized;
    uint8_t io_enable;
    uint8_t int_enable;
    uint8_t bus_interface;
    uint16_t block_size[2];

    uint8_t xfer_func;
    uint32_t xfer_addr;
    uint32_t xfer_remaining;
    bool xfer_increment;
    bool xfer_write;

} Psp2DebugSdioCardState;

OBJECT_DECLARE_SIMPLE_TYPE(Psp2DebugSdioCardState, PSP2_DEBUG_SDIO_CARD)

static uint8_t dsdio_card_fn_read(Psp2DebugSdioCardState *s, uint32_t addr)
{
    uint8_t value = 0;

    address_space_read(&s->as, addr, MEMTXATTRS_UNSPECIFIED, &value, 1);
    return value;
}

static void dsdio_card_fn_write(Psp2DebugSdioCardState *s, uint32_t addr,
                                uint8_t value)
{
    address_space_write(&s->as, addr, MEMTXATTRS_UNSPECIFIED, &value, 1);
}

static bool dsdio_card_ready(Psp2DebugSdioCardState *s)
{
    return dsdio_card_fn_read(s, DSDIO_FN_READY) & 1;
}

static void dsdio_card_update_irq(Psp2DebugSdioCardState *s)
{
    /* IENM and IEN1 */
    qemu_set_irq(s->sdio_irq, s->function_irq && (s->int_enable & 3) == 3);
}

static void dsdio_card_reset_io(Psp2DebugSdioCardState *s)
{
    s->initialized = false;
    s->io_enable = 0;
    s->int_enable = 0;
    s->bus_interface = 0;
    s->block_size[0] = 0;
    s->block_size[1] = 0;
    s->xfer_remaining = 0;
    dsdio_card_update_irq(s);
}

static uint8_t dsdio_card_read_reg(Psp2DebugSdioCardState *s, unsigned func,
                                   uint32_t addr)
{
    if (func == 1) {
        return addr < DSDIO_FN_SIZE ? dsdio_card_fn_read(s, addr) : 0;
    }
    switch (addr) {
    case 0x00:
        return 0x32;                            /* CCCR 1.20, SDIO 2.00 */
    case 0x02:
        return s->io_enable;
    case 0x03:
        return dsdio_card_ready(s) ? s->io_enable : 0;
    case 0x04:
        return s->int_enable;
    case 0x05:
        return s->function_irq ? 2 : 0;
    case 0x07:
        return s->bus_interface;
    case 0x09 ... 0x0b:
        return DSDIO_CARD_CIS >> ((addr - 0x09) * 8);
    case 0x10 ... 0x11:
        return s->block_size[0] >> ((addr - 0x10) * 8);
    case 0x109 ... 0x10b:
        return DSDIO_CARD_FUNC_CIS >> ((addr - 0x109) * 8);
    case 0x110 ... 0x111:
        return s->block_size[1] >> ((addr - 0x110) * 8);
    case DSDIO_CARD_CIS ... DSDIO_CARD_CIS_END - 1:
        return dsdio_card_fn_read(s, DSDIO_FN_CIS + addr - DSDIO_CARD_CIS);
    }
    return 0;
}

static void dsdio_card_write_reg(Psp2DebugSdioCardState *s, unsigned func,
                                 uint32_t addr, uint8_t value)
{
    if (func == 1) {
        if (addr < DSDIO_FN_SIZE) {
            dsdio_card_fn_write(s, addr, value);
        }
        return;
    }
    switch (addr) {
    case 0x02:
        s->io_enable = value & 2;
        break;
    case 0x04:
        s->int_enable = value & 3;
        dsdio_card_update_irq(s);
        break;
    case 0x06:
        if (value & 8) {
            dsdio_card_reset_io(s);             /* RES */
        } else if ((value & 7) && (value & 7) == s->xfer_func) {
            s->xfer_remaining = 0;              /* ASx */
        }
        break;
    case 0x07:
        s->bus_interface = value & 0x83;
        break;
    case 0x10 ... 0x11:
        s->block_size[0] = deposit32(s->block_size[0], (addr - 0x10) * 8, 8, value);
        break;
    case 0x110 ... 0x111:
        s->block_size[1] = deposit32(s->block_size[1], (addr - 0x110) * 8, 8, value);
        break;
    }
}

static size_t dsdio_card_do_command(SDState *sd, SDRequest *req,
                                    uint8_t *resp, size_t respsz)
{
    Psp2DebugSdioCardState *s = PSP2_DEBUG_SDIO_CARD(sd);
    uint32_t arg = req->arg;
    unsigned func = extract32(arg, 28, 3);
    uint32_t addr = extract32(arg, 9, 17);
    uint32_t value, count;
    uint8_t ocr[4];

    if (respsz < 4) {
        return 0;
    }
    if (req->cmd == 0) {
        dsdio_card_reset_io(s);
        return 0;
    }
    /*
     * The card answers once the Vita has written its CIS, and not at all
     * while the Vita is off (its controller resets with it).  Linux's presence
     * check is a CMD52, so the silence removes the card and closes dfcpm's
     * target connections, which a power-on waits for.
     */
    if (!dsdio_card_ready(s)) {
        s->initialized = false;
        return 0;
    }
    switch (req->cmd) {
    case 5:
        address_space_read(&s->as, DSDIO_FN_CIS_OCR, MEMTXATTRS_UNSPECIFIED,
                           ocr, sizeof(ocr));
        s->initialized = true;
        stl_be_p(resp, BIT(31) | 1 << 28 | (ldl_le_p(ocr) & 0xffffff));
        return 4;
    case 3:
        if (!s->initialized) {
            return 0;
        }
        stl_be_p(resp, DSDIO_CARD_RCA << 16);
        return 4;
    case 7:
        if (arg >> 16 != DSDIO_CARD_RCA) {
            return 0;
        }
        stl_be_p(resp, 0);
        return 4;
    case 52:
        if (func > 1) {
            stl_be_p(resp, DSDIO_R5_FUNCTION);
            return 4;
        }
        if (arg & BIT(31)) {
            dsdio_card_write_reg(s, func, addr, arg);
            value = arg & BIT(27) ? dsdio_card_read_reg(s, func, addr) : arg & 0xff;
        } else {
            value = dsdio_card_read_reg(s, func, addr);
        }
        stl_be_p(resp, value);
        return 4;
    case 53:
        if (func > 1) {
            stl_be_p(resp, DSDIO_R5_FUNCTION);
            return 4;
        }
        count = extract32(arg, 0, 9);
        if (arg & BIT(27)) {
            count = (count ?: 512) * (s->block_size[func] ?: 512);
        } else {
            count = count ?: 512;
        }
        s->xfer_func = func;
        s->xfer_addr = addr;
        s->xfer_remaining = count;
        s->xfer_increment = arg & BIT(26);
        s->xfer_write = arg & BIT(31);
        stl_be_p(resp, 0);
        return 4;
    }
    return 0;
}

static size_t dsdio_card_write_data(SDState *sd, const void *buf, size_t len)
{
    Psp2DebugSdioCardState *s = PSP2_DEBUG_SDIO_CARD(sd);
    const uint8_t *data = buf;
    size_t n = MIN(len, s->xfer_remaining);
    size_t i;

    if (!n || !s->xfer_write) {
        return len;
    }
    if (s->xfer_func == 1 && s->xfer_increment) {
        address_space_write(&s->as, s->xfer_addr, MEMTXATTRS_UNSPECIFIED, data, n);
        s->xfer_addr += n;
    } else if (s->xfer_func == 1) {
        address_space_write(&s->fifo_as, s->xfer_addr,
                            MEMTXATTRS_UNSPECIFIED, data, n);
    } else {
        for (i = 0; i < n; i++) {
            dsdio_card_write_reg(s, s->xfer_func, s->xfer_addr, data[i]);
            s->xfer_addr += s->xfer_increment;
        }
    }
    s->xfer_remaining -= n;
    return n;
}

static size_t dsdio_card_read_data(SDState *sd, void *buf, size_t len)
{
    Psp2DebugSdioCardState *s = PSP2_DEBUG_SDIO_CARD(sd);
    uint8_t *data = buf;
    size_t n = MIN(len, s->xfer_remaining);
    size_t i;

    if (!n || s->xfer_write) {
        memset(buf, 0xff, len);
        return len;
    }
    if (s->xfer_func == 1 && s->xfer_increment) {
        address_space_read(&s->as, s->xfer_addr, MEMTXATTRS_UNSPECIFIED, data, n);
        s->xfer_addr += n;
    } else if (s->xfer_func == 1) {
        address_space_read(&s->fifo_as, s->xfer_addr,
                           MEMTXATTRS_UNSPECIFIED, data, n);
    } else {
        for (i = 0; i < n; i++) {
            data[i] = dsdio_card_read_reg(s, s->xfer_func, s->xfer_addr);
            s->xfer_addr += s->xfer_increment;
        }
    }
    s->xfer_remaining -= n;
    return n;
}

static bool dsdio_card_receive_ready(SDState *sd)
{
    Psp2DebugSdioCardState *s = PSP2_DEBUG_SDIO_CARD(sd);

    return s->xfer_write && s->xfer_remaining;
}

static bool dsdio_card_data_ready(SDState *sd)
{
    Psp2DebugSdioCardState *s = PSP2_DEBUG_SDIO_CARD(sd);

    return !s->xfer_write && s->xfer_remaining;
}

static bool dsdio_card_inserted(SDState *sd)
{
    return true;
}

static bool dsdio_card_readonly(SDState *sd)
{
    return false;
}

static void dsdio_card_set_function_irq(void *opaque, int n, int level)
{
    Psp2DebugSdioCardState *s = opaque;

    s->function_irq = level;
    dsdio_card_update_irq(s);
}

static void dsdio_card_reset(DeviceState *dev)
{
    dsdio_card_reset_io(PSP2_DEBUG_SDIO_CARD(dev));
}

static void dsdio_card_realize(DeviceState *dev, Error **errp)
{
    Psp2DebugSdioCardState *s = PSP2_DEBUG_SDIO_CARD(dev);

    if (!s->function) {
        error_setg(errp, "psp2-debug-sdio-card: no function region linked");
        return;
    }
    if (!s->fifo) {
        error_setg(errp, "psp2-debug-sdio-card: no FIFO region linked");
        return;
    }
    address_space_init(&s->as, s->function, "psp2-debug-sdio-card");
    address_space_init(&s->fifo_as, s->fifo, "psp2-debug-sdio-card-fifo");
}

static void dsdio_card_instance_init(Object *obj)
{
    Psp2DebugSdioCardState *s = PSP2_DEBUG_SDIO_CARD(obj);

    qdev_init_gpio_in_named(DEVICE(obj), dsdio_card_set_function_irq,
                            "function-irq", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->sdio_irq, "sdio-irq", 1);
}

static const VMStateDescription vmstate_dsdio_card = {
    .name = "psp2-debug-sdio-card",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(function_irq, Psp2DebugSdioCardState),
        VMSTATE_BOOL(initialized, Psp2DebugSdioCardState),
        VMSTATE_UINT8(io_enable, Psp2DebugSdioCardState),
        VMSTATE_UINT8(int_enable, Psp2DebugSdioCardState),
        VMSTATE_UINT8(bus_interface, Psp2DebugSdioCardState),
        VMSTATE_UINT16_ARRAY(block_size, Psp2DebugSdioCardState, 2),
        VMSTATE_UINT8(xfer_func, Psp2DebugSdioCardState),
        VMSTATE_UINT32(xfer_addr, Psp2DebugSdioCardState),
        VMSTATE_UINT32(xfer_remaining, Psp2DebugSdioCardState),
        VMSTATE_BOOL(xfer_increment, Psp2DebugSdioCardState),
        VMSTATE_BOOL(xfer_write, Psp2DebugSdioCardState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property dsdio_card_properties[] = {
    DEFINE_PROP_LINK("function", Psp2DebugSdioCardState, function,
                     TYPE_MEMORY_REGION, MemoryRegion *),
    DEFINE_PROP_LINK("fifo", Psp2DebugSdioCardState, fifo,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static void dsdio_card_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SDCardClass *sc = SDMMC_COMMON_CLASS(klass);

    dc->desc = "PSP2 debug SDIO controller's SDIO card";
    dc->vmsd = &vmstate_dsdio_card;
    dc->realize = dsdio_card_realize;
    device_class_set_props(dc, dsdio_card_properties);
    device_class_set_legacy_reset(dc, dsdio_card_reset);
    sc->do_command = dsdio_card_do_command;
    sc->write_data = dsdio_card_write_data;
    sc->read_data = dsdio_card_read_data;
    sc->receive_ready = dsdio_card_receive_ready;
    sc->data_ready = dsdio_card_data_ready;
    sc->get_inserted = dsdio_card_inserted;
    sc->get_readonly = dsdio_card_readonly;
}

static const TypeInfo sd_types[] = {
    {
        .name           = TYPE_SDMMC_COMMON,
        .parent         = TYPE_DEVICE,
        .abstract       = true,
        .instance_size  = sizeof(SDState),
        .class_size     = sizeof(SDCardClass),
        .class_init     = sdmmc_common_class_init,
        .instance_init  = sd_instance_init,
        .instance_finalize = sd_instance_finalize,
    },
    {
        .name           = TYPE_SD_CARD,
        .parent         = TYPE_SDMMC_COMMON,
        .class_init     = sd_class_init,
    },
    {
        .name           = TYPE_SD_CARD_SPI,
        .parent         = TYPE_SD_CARD,
        .class_init     = sd_spi_class_init,
    },
    {
        .name           = TYPE_EMMC,
        .parent         = TYPE_SDMMC_COMMON,
        .class_init     = emmc_class_init,
    },
    {
        .name           = TYPE_PSP2_ROBIN,
        .parent         = TYPE_SDMMC_COMMON,
        .instance_size  = sizeof(Psp2RobinState),
        .instance_init  = robin_instance_init,
        .class_init     = robin_class_init,
    },
    {
        .name           = TYPE_PSP2_DEBUG_SDIO_CARD,
        .parent         = TYPE_SDMMC_COMMON,
        .instance_size  = sizeof(Psp2DebugSdioCardState),
        .instance_init  = dsdio_card_instance_init,
        .class_init     = dsdio_card_class_init,
    },
};

DEFINE_TYPES(sd_types)
