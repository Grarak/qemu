/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * DevKit CP board (GROVER): EMMA Mobile1-S SD/MMC host.
 *
 * The EM1-S has three of these: SDIA and SDIB, which carry SDIO, and SDIC,
 * which carries the board's eMMC.  The model follows what the CP firmware does
 * with them: miniboot polls SDIC and
 * reads blocks from its data port, and the mp200_mmc Linux driver takes
 * interrupts and moves data with the DMA controller.  The registers are 16 bits
 * wide at doubled offsets and behave like the Toshiba TMIO SD host's: status
 * bits clear when 0 is written to them, and the response words hold the
 * response without its start, index and CRC bits.
 *
 * With no response type in the command register (miniboot's CMD18 is 0x0012)
 * the host types the command from its index.  Only what the firmware relies on
 * is typed here: the data direction of CMD17, 18, 24 and 25, and the commands
 * that have no response.
 */
#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/sd/sd.h"
#include "psp2-cp.h"

OBJECT_DECLARE_SIMPLE_TYPE(Psp2CpSdState, PSP2_CP_SD)

#define SD_CMD              0x000
#define SD_ARG0             0x008
#define SD_ARG1             0x00C
#define SD_STOP             0x010
#define SD_SECCNT           0x014
#define SD_RSP0             0x018
#define SD_RSP7             0x034
#define SD_INFO1            0x038
#define SD_INFO2            0x03C
#define SD_INFO1_MASK       0x040
#define SD_INFO2_MASK       0x044
#define SD_CLK_CTRL         0x048
#define SD_SIZE             0x04C
#define SD_OPTION           0x050
#define SD_BUF0             0x060
#define SDIO_MODE           0x068
#define SDIO_INFO1          0x06C
#define SDIO_INFO1_MASK     0x070
#define SD_DMA_ENABLE       0x1B0
#define SD_DMA_ENABLE_ON    0x0002      /* the data port is served by DMA */
#define SD_SOFT_RESET       0x1C0
#define SD_UNKNOWN_200      0x200
#define SD_UNKNOWN_204      0x204
/* The data port the DMA controller moves blocks through */
#define SD_DMA_DATA         0x300

#define CMD_INDEX           0x003F
#define CMD_RESPONSE        0x0700
#define CMD_RESPONSE_NONE   0x0300      /* NBL's CMD0 is 0x4300 */
#define CMD_DATA            0x0800
#define CMD_READ            0x1000
#define CMD_MULTI           0x2000
#define CMD_SDIO            0x4000      /* CMD53 on SDIA and SDIB */

#define STOP_STP            0x0001
#define STOP_AUTO_CMD12     0x0100

#define INFO1_RSPEND        0x0001
#define INFO1_ACCESSEND     0x0004
#define INFO1_IRQS          (INFO1_RSPEND | INFO1_ACCESSEND)

#define INFO2_ERRORS        0x807F
#define INFO2_DTO           0x0008      /* data timeout */
#define INFO2_RSPTO         0x0040      /* response timeout */
#define INFO2_DAT0          0x0080      /* DAT0 is high: the card is not busy */
#define INFO2_BRE           0x0100      /* a block can be read from the data port */
#define INFO2_BWE           0x0200      /* a block can be written to the data port */
#define INFO2_IRQS          (INFO2_ERRORS | INFO2_BRE | INFO2_BWE)

#define SDIO_INFO1_IOIRQ    0x0001

#define CP_SD_BLOCK_MAX     0x800

struct Psp2CpSdState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    MemoryRegion dma_port;
    SDBus sdbus;
    qemu_irq irq;
    /* Requests to the DMA controller for the data port */
    qemu_irq dma_rx;
    qemu_irq dma_tx;

    uint16_t cmd;
    uint16_t arg[2];
    uint16_t stop;
    uint16_t seccnt;
    uint16_t rsp[8];
    uint16_t info1;
    uint16_t info2;
    uint16_t info1_mask;
    uint16_t info2_mask;
    uint16_t clk_ctrl;
    uint16_t size;
    uint16_t option;
    uint16_t sdio_mode;
    uint16_t sdio_info1;
    uint16_t sdio_info1_mask;
    uint16_t dma_enable;
    uint16_t soft_reset;
    uint32_t unknown_200;
    uint32_t unknown_204;
    /* The SDIO card holds its interrupt */
    bool card_irq;

    /* The data phase of the last command */
    bool reading;
    bool writing;
    bool multi;
    bool sdio;
    uint32_t blocks_left;
    uint32_t buf_pos;
    uint32_t buf_len;
    uint8_t buf[CP_SD_BLOCK_MAX];
};

static void cp_sd_update_irq(Psp2CpSdState *s)
{
    bool level;

    /*
     * In SDIO mode the card's interrupt is latched while the card holds it:
     * Linux clears bit 0 before its SDIO interrupt thread has serviced the
     * card, masks it, and takes the interrupt again only if it is still held.
     */
    if (s->card_irq && (s->sdio_mode & 1)) {
        s->sdio_info1 |= SDIO_INFO1_IOIRQ;
    }
    level = (s->info1 & ~s->info1_mask & INFO1_IRQS) ||
                 (s->info2 & ~s->info2_mask & INFO2_IRQS) ||
                 ((s->sdio_mode & 1) &&
                  (s->sdio_info1 & ~s->sdio_info1_mask & SDIO_INFO1_IOIRQ));

    qemu_set_irq(s->irq, level);
    qemu_set_irq(s->dma_rx, (s->dma_enable & SD_DMA_ENABLE_ON) && s->reading);
    qemu_set_irq(s->dma_tx, (s->dma_enable & SD_DMA_ENABLE_ON) && s->writing);
}

static void cp_sd_fill(Psp2CpSdState *s)
{
    if (!sdbus_data_ready(&s->sdbus)) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2-cp.sd: the card sends no data\n");
        s->reading = false;
        s->info2 |= INFO2_DTO;
        return;
    }
    sdbus_read_data(&s->sdbus, s->buf, s->buf_len);
    s->buf_pos = 0;
    s->info2 |= INFO2_BRE;
}

/* A whole block went through the data port: set up the next or end the transfer. */
static void cp_sd_block_done(Psp2CpSdState *s)
{
    if (s->writing) {
        sdbus_write_data(&s->sdbus, s->buf, s->buf_len);
    }
    s->buf_pos = 0;
    if (--s->blocks_left) {
        if (s->reading) {
            cp_sd_fill(s);
        } else {
            s->info2 |= INFO2_BWE;
        }
        return;
    }
    s->reading = false;
    s->writing = false;
    /* CMD53 ends without CMD12, which an SDIO card does not take. */
    if (s->multi && !s->sdio && (s->stop & STOP_AUTO_CMD12)) {
        SDRequest req = { .cmd = 12 };
        uint8_t resp[16];

        sdbus_do_command(&s->sdbus, &req, resp, sizeof(resp));
    }
    s->info1 |= INFO1_ACCESSEND;
}

static void cp_sd_command(Psp2CpSdState *s, uint16_t value)
{
    unsigned index = value & CMD_INDEX;
    bool typed = value & (CMD_RESPONSE | CMD_DATA);
    bool data = value & CMD_DATA;
    bool read = value & CMD_READ;
    bool multi = value & CMD_MULTI;
    SDRequest req = { .cmd = index, .arg = s->arg[0] | s->arg[1] << 16 };
    bool response = (value & CMD_RESPONSE) &&
                    (value & CMD_RESPONSE) != CMD_RESPONSE_NONE;
    uint8_t resp[16];
    size_t len;
    int i;

    s->cmd = value;
    s->reading = false;
    s->writing = false;
    if (!typed) {
        response = index != 0 && index != 4 && index != 15;
        switch (index) {
        case 17:
            data = read = true;
            break;
        case 18:
            data = read = multi = true;
            break;
        case 24:
            data = true;
            break;
        case 25:
            data = multi = true;
            break;
        }
    }

    len = sdbus_do_command(&s->sdbus, &req, resp, sizeof(resp));
    memset(s->rsp, 0, sizeof(s->rsp));
    if (len == 4) {
        s->rsp[0] = resp[2] << 8 | resp[3];
        s->rsp[1] = resp[0] << 8 | resp[1];
    } else if (len == 16) {
        /* A CID or CSD without its CRC byte, from bit 8 of the register up */
        for (i = 0; i < 7; i++) {
            s->rsp[i] = resp[13 - 2 * i] << 8 | resp[14 - 2 * i];
        }
        s->rsp[7] = resp[0];
    } else if (response) {
        s->info2 |= INFO2_RSPTO;
        cp_sd_update_irq(s);
        return;
    }
    s->info1 |= INFO1_RSPEND;

    if (data) {
        s->multi = multi;
        s->sdio = value & CMD_SDIO;
        s->blocks_left = multi ? MAX(s->seccnt, 1) : 1;
        s->buf_len = MIN(MAX(s->size, 1), CP_SD_BLOCK_MAX);
        s->buf_pos = 0;
        if (read) {
            s->reading = true;
            cp_sd_fill(s);
        } else {
            s->writing = true;
            s->info2 |= INFO2_BWE;
        }
    }
    cp_sd_update_irq(s);
}

/*
 * Moves @width bytes of the transfer through a data port.  A block that ends
 * inside the access ends the access.
 */
static uint64_t cp_sd_data_read(Psp2CpSdState *s, unsigned width)
{
    uint64_t value = 0;
    unsigned i;

    for (i = 0; i < width; i++) {
        if (!s->reading) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "psp2-cp.sd: data port read without data\n");
            break;
        }
        value |= (uint64_t)s->buf[s->buf_pos++] << (8 * i);
        if (s->buf_pos == s->buf_len) {
            cp_sd_block_done(s);
            break;
        }
    }
    cp_sd_update_irq(s);
    return value;
}

static void cp_sd_data_write(Psp2CpSdState *s, uint64_t value, unsigned width)
{
    unsigned i;

    for (i = 0; i < width; i++) {
        if (!s->writing) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "psp2-cp.sd: data port write outside a write\n");
            break;
        }
        s->buf[s->buf_pos++] = value >> (8 * i);
        if (s->buf_pos == s->buf_len) {
            cp_sd_block_done(s);
            break;
        }
    }
    cp_sd_update_irq(s);
}

/* Writing 0 to bit 0 of the soft reset register resets the host's state. */
static void cp_sd_soft_reset(Psp2CpSdState *s)
{
    s->reading = false;
    s->writing = false;
    s->info1 = 0;
    s->info2 = 0;
    s->sdio_info1 = 0;
}

static uint32_t cp_sd_reg_read(Psp2CpSdState *s, hwaddr reg)
{
    switch (reg) {
    case SD_CMD:
        return s->cmd;
    case SD_ARG0:
        return s->arg[0];
    case SD_ARG1:
        return s->arg[1];
    case SD_STOP:
        return s->stop;
    case SD_SECCNT:
        return s->seccnt;
    case SD_RSP0 ... SD_RSP7:
        return s->rsp[(reg - SD_RSP0) / 4];
    case SD_INFO1:
        return s->info1;
    case SD_INFO2:
        return s->info2 | INFO2_DAT0;
    case SD_INFO1_MASK:
        return s->info1_mask;
    case SD_INFO2_MASK:
        return s->info2_mask;
    case SD_CLK_CTRL:
        return s->clk_ctrl;
    case SD_SIZE:
        return s->size;
    case SD_OPTION:
        return s->option;
    case SDIO_MODE:
        return s->sdio_mode;
    case SDIO_INFO1:
        return s->sdio_info1;
    case SDIO_INFO1_MASK:
        return s->sdio_info1_mask;
    case SD_DMA_ENABLE:
        return s->dma_enable;
    case SD_SOFT_RESET:
        return s->soft_reset;
    case SD_UNKNOWN_200:
        return s->unknown_200;
    case SD_UNKNOWN_204:
        return s->unknown_204;
    }
    qemu_log_mask(LOG_UNIMP, "psp2-cp.sd: unimplemented read 0x%" HWADDR_PRIx "\n",
                  reg);
    return 0;
}

static void cp_sd_reg_write(Psp2CpSdState *s, hwaddr reg, uint32_t value)
{
    switch (reg) {
    case SD_CMD:
        cp_sd_command(s, value);
        return;
    case SD_ARG0:
        s->arg[0] = value;
        break;
    case SD_ARG1:
        s->arg[1] = value;
        break;
    case SD_STOP:
        s->stop = value;
        if (value & STOP_STP) {
            s->reading = false;
            s->writing = false;
        }
        break;
    case SD_SECCNT:
        s->seccnt = value;
        break;
    case SD_INFO1:
        s->info1 &= value;
        break;
    case SD_INFO2:
        s->info2 &= value;
        break;
    case SD_INFO1_MASK:
        s->info1_mask = value;
        break;
    case SD_INFO2_MASK:
        s->info2_mask = value;
        break;
    case SD_CLK_CTRL:
        s->clk_ctrl = value;
        break;
    case SD_SIZE:
        s->size = value;
        break;
    case SD_OPTION:
        s->option = value;
        break;
    case SDIO_MODE:
        s->sdio_mode = value;
        break;
    case SDIO_INFO1:
        s->sdio_info1 &= value;
        break;
    case SDIO_INFO1_MASK:
        s->sdio_info1_mask = value;
        break;
    case SD_DMA_ENABLE:
        s->dma_enable = value;
        break;
    case SD_SOFT_RESET:
        s->soft_reset = value;
        if (!(value & 1)) {
            cp_sd_soft_reset(s);
        }
        break;
    case SD_UNKNOWN_200:
        s->unknown_200 = value;
        break;
    case SD_UNKNOWN_204:
        s->unknown_204 = value;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "psp2-cp.sd: unimplemented write 0x%" HWADDR_PRIx
                      " = 0x%" PRIx32 "\n", reg, value);
        return;
    }
    cp_sd_update_irq(s);
}

static uint64_t cp_sd_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2CpSdState *s = opaque;
    hwaddr reg = addr & ~3;

    if (reg == SD_BUF0) {
        /*
         * A 16-bit register whatever the access size: miniboot reads it with
         * ldr and keeps 16 bits (@a00008d0).
         */
        return addr == SD_BUF0 ? cp_sd_data_read(s, 2) : 0;
    }
    return extract32(cp_sd_reg_read(s, reg), (addr & 3) * 8, size * 8);
}

static void cp_sd_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2CpSdState *s = opaque;
    hwaddr reg = addr & ~3;

    if (reg == SD_BUF0) {
        if (addr == SD_BUF0) {
            cp_sd_data_write(s, value, 2);
        }
        return;
    }
    if (size < 4) {
        value = deposit32(cp_sd_reg_read(s, reg), (addr & 3) * 8, size * 8, value);
    }
    cp_sd_reg_write(s, reg, value);
}

static const MemoryRegionOps cp_sd_ops = {
    .read = cp_sd_read,
    .write = cp_sd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static uint64_t cp_sd_dma_port_read(void *opaque, hwaddr addr, unsigned size)
{
    return cp_sd_data_read(opaque, size);
}

static void cp_sd_dma_port_write(void *opaque, hwaddr addr, uint64_t value,
                                 unsigned size)
{
    cp_sd_data_write(opaque, value, size);
}

static const MemoryRegionOps cp_sd_dma_port_ops = {
    .read = cp_sd_dma_port_read,
    .write = cp_sd_dma_port_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void cp_sd_set_card_irq(void *opaque, int n, int level)
{
    Psp2CpSdState *s = opaque;

    s->card_irq = level;
    cp_sd_update_irq(s);
}

static void cp_sd_reset(DeviceState *dev)
{
    Psp2CpSdState *s = PSP2_CP_SD(dev);

    s->cmd = 0;
    s->arg[0] = 0;
    s->arg[1] = 0;
    s->stop = 0;
    s->seccnt = 0;
    memset(s->rsp, 0, sizeof(s->rsp));
    s->info1_mask = 0xffff;
    s->info2_mask = 0xffff;
    s->clk_ctrl = 0;
    s->size = 0x200;
    s->option = 0;
    s->sdio_mode = 0;
    s->sdio_info1_mask = 0xffff;
    s->dma_enable = 0;
    s->soft_reset = 0;
    s->unknown_200 = 0;
    s->unknown_204 = 0;
    cp_sd_soft_reset(s);
    cp_sd_update_irq(s);
}

static void cp_sd_init(Object *obj)
{
    Psp2CpSdState *s = PSP2_CP_SD(obj);

    memory_region_init_io(&s->mmio, obj, &cp_sd_ops, s, "psp2-cp.sd", 0x400);
    /*
     * The DMA controller reads and writes the data port from inside the
     * host's own register access: the command that starts a Linux transfer
     * raises the DMA request, and the transfer runs at once.  QEMU's
     * re-entrancy guard would refuse those accesses, so the port goes without.
     */
    memory_region_init_io(&s->dma_port, obj, &cp_sd_dma_port_ops, s,
                          "psp2-cp.sd-dma", 4);
    s->dma_port.disable_reentrancy_guard = true;
    memory_region_add_subregion(&s->mmio, SD_DMA_DATA, &s->dma_port);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dma_rx, "dma-rx", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dma_tx, "dma-tx", 1);
    qdev_init_gpio_in_named(DEVICE(obj), cp_sd_set_card_irq, "card-irq", 1);
    qbus_init(&s->sdbus, sizeof(s->sdbus), TYPE_SD_BUS, DEVICE(obj), "sd-bus");
}

static void cp_sd_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, cp_sd_reset);
    dc->user_creatable = false;
}

static const TypeInfo cp_sd_types[] = {
    {
        .name = TYPE_PSP2_CP_SD,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Psp2CpSdState),
        .instance_init = cp_sd_init,
        .class_init = cp_sd_class_init,
    },
};

DEFINE_TYPES(cp_sd_types)
