/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") machine: UART, SPI, GPIO, the Syscon MCU and the pervasive registers
 */


#include "qemu/osdep.h"
#include "system/tcg.h"
#include "psp2-syscon-secure.h"
#include "qemu/cutils.h"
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
#include "system/runstate.h"
#include "system/address-spaces.h"
#include "system/system.h"
#include "qemu/timer.h"
#include "qemu/guest-random.h"
#include "system/memory.h"
#include "exec/cputlb.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "target/arm/cpu-qom.h"
#include "ui/console.h"
#include "ui/input.h"
#include "psp2.h"
#include "trace.h"

/* --------------------------------------------------------------------------------------
 * psp2-uart: the Vita UART block (register map from the PS Vita developer wiki, "UART
 * Registers"). Each of the seven ports owns a 0x10000 window in which the
 * 0x80-byte register file repeats.
 *
 *   +0x04 enable, +0x28 status (bit 8 write FIFO not full, bit 9 port ready),
 *   +0x68 number of words in the read FIFO (bits 0..5), +0x70 write FIFO, +0x78 read FIFO.
 *
 * The baud rate lives elsewhere, in the clock generator at 0xE3105000 inside the Pervasive
 * block, and is irrelevant to a chardev. Transmission has no latency here, so the write FIFO
 * never fills and the port is always ready; the read side is a real FIFO fed by the chardev.
 */
#define PSP2_UART_REGS      0x80
#define PSP2_UART_RX_DEPTH  64
#define PSP2_UART_STAT_TXOK (1 << 8)
#define PSP2_UART_STAT_RDY  (1 << 9)

OBJECT_DECLARE_SIMPLE_TYPE(Psp2UartState, PSP2_UART)

struct Psp2UartState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    CharFrontend chr;
    uint32_t regs[PSP2_UART_REGS / 4];
    uint8_t rx[PSP2_UART_RX_DEPTH];
    unsigned rx_head, rx_count;
    uint8_t line[128];
    unsigned line_len;
};

/*
 * The kernel's module loader prints each module's text address once it is
 * resident.  Use those deterministic banners to install opt-in own roots
 * before SceNpDrm or SceMsif can perform their genuine signature checks.
 */
static void psp2_uart_module_watch(Psp2UartState *s, uint8_t ch)
{
    if (ch == '\n' || ch == '\r' || s->line_len >= sizeof(s->line) - 1) {
        s->line[s->line_len] = 0;
        if (strstr((const char *)s->line, "[SceNpDrm")) {
            const char *text = strstr((const char *)s->line, "text=0x");
            if (text) {
                uint32_t base = (uint32_t)strtoul(text + 7, NULL, 16);
                if (base) {
                    psp2_npdrm_patch_moduli(base);
                }
            }
        }
        if (strstr((const char *)s->line, "[SceMsif")) {
            const char *text = strstr((const char *)s->line, "text=0x");
            if (text) {
                const char *end;
                unsigned long base;

                if (!qemu_strtoul(text + 7, &end, 16, &base) &&
                    *end == '(' && base && base <= UINT32_MAX) {
                    psp2_msif_patch_ecdsa_root((uint32_t)base);
                }
            }
        }
        /*
         * Linux has started: it has no SceKernelCorelock barrier, so the SEV
         * progress rule that barrier needs would only throttle its spinlocks.
         */
        if (strstr((const char *)s->line, "Booting Linux on physical CPU")) {
            psp2_tb_progress_set(false);
        }
        s->line_len = 0;
        return;
    }
    s->line[s->line_len++] = ch;
}

static int psp2_uart_can_receive(void *opaque)
{
    Psp2UartState *s = opaque;

    return PSP2_UART_RX_DEPTH - s->rx_count;
}

static void psp2_uart_receive(void *opaque, const uint8_t *buf, int size)
{
    Psp2UartState *s = opaque;
    int i;

    for (i = 0; i < size && s->rx_count < PSP2_UART_RX_DEPTH; i++) {
        s->rx[(s->rx_head + s->rx_count++) % PSP2_UART_RX_DEPTH] = buf[i];
    }
}

static uint64_t psp2_uart_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2UartState *s = opaque;
    uint32_t v;

    switch (addr % PSP2_UART_REGS) {
    case 0x28:
        return PSP2_UART_STAT_TXOK | PSP2_UART_STAT_RDY;
    case 0x68:
        /* A six-bit level: a full 64-byte FIFO must not read as empty, or
         * the driver never drains it and input stops for good. */
        return MIN(s->rx_count, 0x3f);
    case 0x78:
        if (!s->rx_count) {
            return 0;
        }
        v = s->rx[s->rx_head];
        s->rx_head = (s->rx_head + 1) % PSP2_UART_RX_DEPTH;
        s->rx_count--;
        qemu_chr_fe_accept_input(&s->chr);
        return v;
    default:
        return s->regs[(addr % PSP2_UART_REGS) / 4];
    }
}

static void psp2_uart_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2UartState *s = opaque;
    uint8_t ch;

    if (addr % PSP2_UART_REGS == 0x70) {
        ch = value & 0xff;
        qemu_chr_fe_write_all(&s->chr, &ch, 1);
        psp2_uart_module_watch(s, ch);
        return;
    }
    s->regs[(addr % PSP2_UART_REGS) / 4] = value;
}

static const MemoryRegionOps psp2_uart_ops = {
    .read = psp2_uart_read,
    .write = psp2_uart_write,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static void psp2_uart_init(Object *obj)
{
    Psp2UartState *s = PSP2_UART(obj);

    memory_region_init_io(&s->iomem, obj, &psp2_uart_ops, s, TYPE_PSP2_UART, 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static void psp2_uart_realize(DeviceState *dev, Error **errp)
{
    Psp2UartState *s = PSP2_UART(dev);

    qemu_chr_fe_set_handlers(&s->chr, psp2_uart_can_receive, psp2_uart_receive,
                             NULL, NULL, s, NULL, true);
}

static int psp2_uart_post_load(void *opaque, int version_id)
{
    Psp2UartState *s = opaque;

    if (s->rx_head >= PSP2_UART_RX_DEPTH || s->rx_count > PSP2_UART_RX_DEPTH) {
        return -EINVAL;
    }
    return 0;
}

static const VMStateDescription vmstate_psp2_uart = {
    .name = TYPE_PSP2_UART,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = psp2_uart_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2UartState, PSP2_UART_REGS / 4),
        VMSTATE_UINT8_ARRAY(rx, Psp2UartState, PSP2_UART_RX_DEPTH),
        VMSTATE_UINT32(rx_head, Psp2UartState),
        VMSTATE_UINT32(rx_count, Psp2UartState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property psp2_uart_properties[] = {
    DEFINE_PROP_CHR("chardev", Psp2UartState, chr),
};

static void psp2_uart_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, psp2_uart_properties);
    dc->realize = psp2_uart_realize;
    dc->vmsd = &vmstate_psp2_uart;
}

static const TypeInfo psp2_uart_info = {
    .name = TYPE_PSP2_UART,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Psp2UartState),
    .instance_init = psp2_uart_init,
    .class_init = psp2_uart_class_init,
};

/* --------------------------------------------------------------------------------------
 * SPI controllers at 0xE0A00000 + n*0x10000, as SceOled and SceSyscon drive them:
 *   +0x00 RX data (pop), +0x04 TX data (push), +0x08 mode/enable, +0x0c frame config,
 *   +0x10 start/stop (bit0 acknowledges the enabled transfer state), +0x14 clock divider, +0x20 IRQ mask,
 *   +0x24 interrupt status (bit 9 = RX FIFO not empty), +0x28 RX FIFO level,
 *   +0x2c TX FIFO level (0x7f = full).
 * Full duplex: every 16-bit word shifted out produces one received word taken from the
 * attached slave's response stream. SPI2 carries the OLED panel on a 9-bit MIPI-DCS link;
 * SceOled sends read_DDB_start (0xA1) plus dummies and expects the DDB bytes
 * {supplier 0, 0, id_lo, id_hi, 0xff} as 9-bit frames (bitrev8(byte) << 1, LSB first),
 * starting after the command and one dummy frame (18 bits).
 */
#define PSP2_SPI_BASE       0xE0A00000
#define PSP2_SPI_UNITS      3
#define PSP2_SPI_RX_DEPTH   64

typedef struct Psp2Spi {
    MemoryRegion iomem;
    int unit;
    uint32_t regs[0x40];
    uint16_t rx[PSP2_SPI_RX_DEPTH];
    int rx_head, rx_count;
    uint64_t bitpos;        /* position in the slave's response stream (bit-stream slaves) */
    /* message slaves (Syscon on SPI0): words shifted out are collected, replies come later */
    bool message_mode;
    uint16_t tx[64];
    int tx_count;
    uint16_t oled_frame;
    uint8_t oled_command;
    bool oled_sleep, oled_on;
    int64_t oled_ready_ns;
} Psp2Spi;

static Psp2Spi *psp2_oled_spi;
/* The PCH-2000's backlight registers; NULL on the OLED models. */
static const uint8_t *psp2_lcd_backlight;

static bool psp2_lcd_model(void)
{
    return psp2_hardware_info() == PSP2_PCH2000_HARDWARE_INFO;
}

/* The panel shows its picture: awake and on, and on the LCD with its backlight lit. */
bool psp2_oled_visible(void)
{
    return psp2_oled_spi && !psp2_oled_spi->oled_sleep &&
           psp2_oled_spi->oled_on &&
           qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) >= psp2_oled_spi->oled_ready_ns &&
           (!psp2_lcd_backlight ||
            ((psp2_lcd_backlight[0x0e] & 1) && psp2_lcd_backlight[0x05]));
}

static void psp2_oled_input(Psp2Spi *s, unsigned bit)
{
    unsigned n = s->bitpos % 9;
    if (!n) {
        s->oled_frame = 0;
    }
    s->oled_frame |= bit << n;
    if (n == 8) {
        trace_psp2_oled_frame(s->oled_frame & 1, revbit8(s->oled_frame >> 1),
                              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    }
    if (n == 8 && !(s->oled_frame & 1)) {
        uint8_t command = revbit8(s->oled_frame >> 1);
        /* DDB dummy command frames must not cancel an active read. */
        if (!command) {
            return;
        }
        s->oled_command = command;
        switch (command) {
        case 0x01: s->oled_sleep = true; s->oled_on = false; break;
        case 0x10: s->oled_sleep = true; break;
        case 0x11:
            if (s->oled_sleep) {
                s->oled_ready_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                   250 * SCALE_MS;
            }
            s->oled_sleep = false;
            break;
        case 0x28: s->oled_on = false; break;
        case 0x29: s->oled_on = true; break;
        default: return;
        }
        trace_psp2_oled_power(command, s->oled_sleep, s->oled_on,
                               s->oled_ready_ns, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    }
}

static void psp2_spi_push_rx(Psp2Spi *s, uint16_t word)
{
    if (s->rx_count < PSP2_SPI_RX_DEPTH) {
        s->rx[(s->rx_head + s->rx_count) % PSP2_SPI_RX_DEPTH] = word;
        s->rx_count++;
    }
}

static const uint8_t psp2_oled_ddb[5] = { 0x00, 0x00, 0x00, 0x00, 0xff };

static int psp2_spi_slave_bit(Psp2Spi *s, uint64_t pos)
{
    if (s->unit != 2 || s->oled_command != 0xa1) {
        return 0;
    }
    /*
     * The PCH-2000's LCD answers read_DDB_start with plain bytes, most significant bit
     * first, from the bit after the command's nine: SceLcd drops nine bits of the first
     * word it receives and bit-reverses each byte after them.
     */
    if (psp2_lcd_model()) {
        if (pos < 9 || (pos - 9) / 8 >= ARRAY_SIZE(psp2_oled_ddb)) {
            return 0;
        }
        return (psp2_oled_ddb[(pos - 9) / 8] >> (7 - (pos - 9) % 8)) & 1;
    }
    if (pos < 18) {
        return 0;
    }
    pos -= 18;
    if (pos / 9 >= ARRAY_SIZE(psp2_oled_ddb)) {
        return 0;
    }
    return (revbit8(psp2_oled_ddb[pos / 9]) << 1 >> (pos % 9)) & 1;
}

static void psp2_spi_shift(Psp2Spi *s, uint16_t out)
{
    uint16_t word = 0;
    int i;

    if (s->message_mode) {
        if (s->tx_count < ARRAY_SIZE(s->tx)) {
            s->tx[s->tx_count++] = out;
        }
        return;
    }
    for (i = 0; i < 16; i++) {
        if (s->unit == 2) {
            psp2_oled_input(s, (out >> i) & 1);
        }
        word |= psp2_spi_slave_bit(s, s->bitpos++) << i;
    }
    psp2_spi_push_rx(s, word);
}

static uint64_t psp2_spi_read_value(void *opaque, hwaddr addr, unsigned size)
{
    Psp2Spi *s = opaque;
    uint32_t v;

    switch (addr) {
    case 0x00:
        if (!s->rx_count) {
            return 0;
        }
        v = s->rx[s->rx_head];
        s->rx_head = (s->rx_head + 1) % PSP2_SPI_RX_DEPTH;
        s->rx_count--;
        return v;
    case 0x10:
        /* MotionDev writes 1 then waits for bit 0 set; Oled writes 0 and
         * waits for it clear. This is the acknowledged start/stop state,
         * not a busy flag that can be forced to zero after an instant shift.
         */
        return s->regs[4];
    case 0x24:                          /* bit 9: RX FIFO not empty */
        return s->regs[0x24 / 4] | (s->rx_count ? (1 << 9) : 0);
    case 0x28:
        return s->rx_count;
    case 0x2c:
        /* Message-mode words have already shifted into the slave request.
         * Other ports can have TX words preloaded before the start command.
         */
        return s->message_mode ? 0 : s->tx_count;
    default:
        return addr < sizeof(s->regs) ? s->regs[addr / 4] : 0;
    }
}

static uint64_t psp2_spi_read(void *opaque, hwaddr addr, unsigned size)
{
    return psp2_spi_read_value(opaque, addr, size);
}

static void psp2_spi_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2Spi *s = opaque;

    switch (addr) {
    case 0x04:
        if (!s->message_mode && !(s->regs[4] & 1)) {
            if (s->tx_count < ARRAY_SIZE(s->tx)) {
                s->tx[s->tx_count++] = value;
            }
        } else {
            psp2_spi_shift(s, value);
        }
        return;
    case 0x10:
        if ((value & 1) && !(s->regs[4] & 1)) {
            s->bitpos = 0;
            s->oled_frame = 0;
            s->oled_command = 0;
            /* MotionDev preloads the TX FIFO before enabling SPI1. Shift
             * those words now; starting must not discard received data.
             * OLED instead enables SPI2 before pushing its command frames.
             * Syscon's message buffer is consumed by its GPIO handshake.
             */
            if (!s->message_mode) {
                for (unsigned i = 0; i < s->tx_count; i++) {
                    psp2_spi_shift(s, s->tx[i]);
                }
                s->tx_count = 0;
            }
        }
        break;
    default:
        break;
    }
    if (addr < sizeof(s->regs)) {
        s->regs[addr / 4] = value;
    }
}

static const MemoryRegionOps psp2_spi_ops = {
    .read = psp2_spi_read,
    .write = psp2_spi_write,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static void psp2_spi_reset(void *opaque)
{
    Psp2Spi *s = opaque;

    memset(s->regs, 0, sizeof(s->regs));
    s->rx_head = s->rx_count = s->tx_count = 0;
    s->bitpos = 0;
    s->oled_frame = s->oled_command = 0;
    s->oled_sleep = true;
    s->oled_on = false;
    s->oled_ready_ns = 0;
}

static int psp2_spi_post_load(void *opaque, int version_id)
{
    Psp2Spi *s = opaque;

    if (version_id < 2) {
        /* Old snapshots contain no panel state. Keep it blank until reinit. */
        s->oled_sleep = true;
        s->oled_on = false;
        s->oled_command = s->oled_frame = 0;
        s->oled_ready_ns = 0;
    }
    if (s->rx_head < 0 || s->rx_head >= PSP2_SPI_RX_DEPTH ||
        s->rx_count < 0 || s->rx_count > PSP2_SPI_RX_DEPTH ||
        s->tx_count < 0 || s->tx_count > (int)ARRAY_SIZE(s->tx)) {
        return -EINVAL;
    }
    return 0;
}

static const VMStateDescription vmstate_psp2_spi = {
    .name = "psp2.spi",
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = psp2_spi_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2Spi, 0x40),
        VMSTATE_UINT16_ARRAY(rx, Psp2Spi, PSP2_SPI_RX_DEPTH),
        VMSTATE_INT32(rx_head, Psp2Spi),
        VMSTATE_INT32(rx_count, Psp2Spi),
        VMSTATE_UINT64(bitpos, Psp2Spi),
        VMSTATE_UINT16_ARRAY(tx, Psp2Spi, 64),
        VMSTATE_INT32(tx_count, Psp2Spi),
        VMSTATE_UINT16_V(oled_frame, Psp2Spi, 2),
        VMSTATE_UINT8_V(oled_command, Psp2Spi, 2),
        VMSTATE_BOOL_V(oled_sleep, Psp2Spi, 2),
        VMSTATE_BOOL_V(oled_on, Psp2Spi, 2),
        VMSTATE_INT64_V(oled_ready_ns, Psp2Spi, 2),
        VMSTATE_END_OF_LIST()
    }
};

static Psp2Spi *psp2_add_spi(MemoryRegion *sysmem, int unit)
{
    Psp2Spi *s = g_new0(Psp2Spi, 1);
    char name[16];

    s->unit = unit;
    if (unit == 2) {
        psp2_oled_spi = s;
        s->oled_sleep = true;
    }
    s->message_mode = (unit == 0);
    qemu_register_reset(psp2_spi_reset, s);
    vmstate_register(NULL, unit, &vmstate_psp2_spi, s);
    snprintf(name, sizeof(name), "psp2.spi%d", unit);
    memory_region_init_io(&s->iomem, NULL, &psp2_spi_ops, s, name, 0x1000);
    memory_region_add_subregion_overlap(sysmem, PSP2_SPI_BASE + unit * 0x10000, &s->iomem, 1);
    return s;
}

/* --------------------------------------------------------------------------------------
 * GPIO controllers (GPIO0 at 0xE20A0000, GPIO1 at 0xE0100000), register layout from
 * enso_ex core/misc_bm.c and SceLowio: +0x00 direction (1 = output), +0x04 input level,
 * +0x08 set output bits, +0x0c clear output bits, +0x1c..+0x2c interrupt masks for the five
 * gates, +0x34 read fence, +0x38..+0x48 interrupt status per gate (write 1 to clear).
 * Gate n of GPIO0 raises IRQ 248 + n (SceGpio0Gate0..4); GPIO1 gates use 253, 254, 49..51.
 *
 * The Syscon MCU ("Ernie") hangs off SPI0 with two handshake lines on GPIO0: port 3 is the
 * request strobe driven by the ARM, port 4 is the "reply ready" input; the reply raises
 * gate 0 (IRQ 248).
 */
#define PSP2_GPIO0_BASE         0xE20A0000
#define PSP2_GPIO1_BASE         0xE0100000
#define PSP2_GPIO_GATES         5
#define PSP2_GPIO_SYSCON_OUT    3
#define PSP2_GPIO_SYSCON_IN     4

typedef struct Psp2Gpio Psp2Gpio;
typedef struct Psp2Gpio {
    MemoryRegion iomem;
    int bus;
    qemu_irq gate_irq[PSP2_GPIO_GATES];
    uint32_t dir, out, in, cfg[3];
    uint32_t mask[PSP2_GPIO_GATES], status[PSP2_GPIO_GATES];
    void (*output_changed)(Psp2Gpio *g, uint32_t old, uint32_t new);
    void *slave;
} Psp2Gpio;

static void psp2_gpio_update_irq(Psp2Gpio *g)
{
    int n;

    for (n = 0; n < PSP2_GPIO_GATES; n++) {
        qemu_set_irq(g->gate_irq[n], (g->status[n] & ~g->mask[n]) != 0);
    }
}

/* A physical input edge is visible to every interrupt-routing gate. */
static void psp2_gpio_input_event_all_gates(Psp2Gpio *g, int port, bool level)
{
    if (level) {
        g->in |= 1u << port;
    } else {
        g->in &= ~(1u << port);
    }
    for (int gate = 0; gate < PSP2_GPIO_GATES; gate++) {
        g->status[gate] |= 1u << port;
    }
    psp2_gpio_update_irq(g);
}

static uint64_t psp2_gpio_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2Gpio *g = opaque;
    int idx = addr / 4;

    switch (idx) {
    case 0x00: return g->dir;
    case 0x01: return (g->in & ~g->dir) | (g->out & g->dir);
    case 0x02: return g->out;
    case 0x03: return g->out;
    case 0x07: case 0x08: case 0x09: case 0x0a: case 0x0b:
        return g->mask[idx - 0x07];
    case 0x04: case 0x05: case 0x06:    /* enable, interrupt mode for ports 0-15 and 16-31 */
        return g->cfg[idx - 0x04];
    case 0x0d:                          /* latched read, used while a port is an output */
        return (g->in & ~g->dir) | (g->out & g->dir);
    case 0x0e: case 0x0f: case 0x10: case 0x11: case 0x12:
        return g->status[idx - 0x0e];
    default:
        qemu_log_mask(LOG_UNIMP, "psp2.gpio%d: read offset 0x%" HWADDR_PRIx "\n", g->bus, addr);
        return 0;
    }
}

static void psp2_gpio_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2Gpio *g = opaque;
    int idx = addr / 4;
    uint32_t old = g->out;

    trace_psp2_gpio_write(g->bus, addr, value, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));

    switch (idx) {
    case 0x00: g->dir = value; break;
    case 0x02: g->out |= value; break;
    case 0x03: g->out &= ~value; break;
    case 0x04: case 0x05: case 0x06: g->cfg[idx - 0x04] = value; break;
    case 0x07: case 0x08: case 0x09: case 0x0a: case 0x0b:
        g->mask[idx - 0x07] = value;
        psp2_gpio_update_irq(g);
        break;
    case 0x0e: case 0x0f: case 0x10: case 0x11: case 0x12:
        g->status[idx - 0x0e] &= ~value;
        psp2_gpio_update_irq(g);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "psp2.gpio%d: write offset 0x%" HWADDR_PRIx " value 0x%" PRIx64 "\n",
                      g->bus, addr, value);
        break;
    }
    if (g->out != old) {
        trace_psp2_gpio_output(g->bus, old, g->out, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        if (g->bus == 0 && ((g->out ^ old) & 0x00ff0000)) {
            qemu_log_mask(LOG_UNIMP, "psp2.gpio0: boot checkpoint 0x%02x\n",
                          (g->out >> 16) & 0xff);
        }
        if (g->output_changed) {
            g->output_changed(g, old, g->out);
        }
    }
}

static const MemoryRegionOps psp2_gpio_ops = {
    .read = psp2_gpio_read,
    .write = psp2_gpio_write,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static const VMStateDescription vmstate_psp2_gpio = {
    .name = "psp2.gpio",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(dir, Psp2Gpio),
        VMSTATE_UINT32(out, Psp2Gpio),
        VMSTATE_UINT32(in, Psp2Gpio),
        VMSTATE_UINT32_ARRAY(cfg, Psp2Gpio, 3),
        VMSTATE_UINT32_ARRAY(mask, Psp2Gpio, PSP2_GPIO_GATES),
        VMSTATE_UINT32_ARRAY(status, Psp2Gpio, PSP2_GPIO_GATES),
        VMSTATE_END_OF_LIST()
    }
};

/*
 * UDC bus 2's cable sense on GPIO0 (SceUdcd sets its per-bus GPIO-VBUS flag for
 * bus 2): port 5 is active low and is the attach interrupt (GpioSetIntrMode(0,5),
 * EnableSubIntr(0xFA, 5), "SceUdcdAttachSubIntr" runs when it reads 0); port 12
 * is read only after port 5 reads 0, and udcd keeps the port powered only when
 * it reads 1 (udcd 0x8100598c, otherwise Pervasive powers port 2 down). Both
 * follow the bus-2 cable, as Pervasive's VBUS state does.
 */
#define PSP2_GPIO0_USB2_ATTACH_N    5
#define PSP2_GPIO0_USB2_PRESENT     12
static Psp2Gpio *psp2_gpio0;
static bool psp2_gpio0_usb2_cable;

static uint32_t psp2_gpio0_usb2_levels(bool cable)
{
    return cable ? 1u << PSP2_GPIO0_USB2_PRESENT : 1u << PSP2_GPIO0_USB2_ATTACH_N;
}

/* A SoC reset clears the GPIO block; the Syscon line is re-enabled by the boot chain. */
static void psp2_gpio_reset(void *opaque)
{
    Psp2Gpio *g = opaque;

    g->dir = 0;
    g->out = 0;
    g->in = g == psp2_gpio0 ? psp2_gpio0_usb2_levels(psp2_gpio0_usb2_cable) : 0;
    memset(g->cfg, 0, sizeof(g->cfg));
    memset(g->mask, 0, sizeof(g->mask));
    memset(g->status, 0, sizeof(g->status));
    psp2_gpio_update_irq(g);
}

static Psp2Gpio *psp2_add_gpio(MemoryRegion *sysmem, int bus, hwaddr base, qemu_irq *pic, const int *irqs)
{
    Psp2Gpio *g = g_new0(Psp2Gpio, 1);
    char name[16];
    int n;

    g->bus = bus;
    for (n = 0; n < PSP2_GPIO_GATES; n++) {
        g->gate_irq[n] = pic[irqs[n] - GIC_INTERNAL];
        g->mask[n] = 0xffffffff;
    }
    snprintf(name, sizeof(name), "psp2.gpio%d", bus);
    memory_region_init_io(&g->iomem, NULL, &psp2_gpio_ops, g, name, 0x1000);
    memory_region_add_subregion_overlap(sysmem, base, &g->iomem, 1);
    vmstate_register(NULL, bus, &vmstate_psp2_gpio, g);
    qemu_register_reset(psp2_gpio_reset, g);
    return g;
}

/* --------------------------------------------------------------------------------------
 * Syscon (Ernie MCU) behind SPI0. Request on the wire (16-bit words, little-endian bytes):
 * cmd_lo, cmd_hi, length, data[length - 1], ~sum(bytes[0 .. length + 1]). The ARM strobes
 * GPIO0 port 3 high after the words are out; the MCU answers with
 * status_lo, status_hi, length, result, data..., checksum and pulses GPIO0 port 4.
 * Only what the boot asks for is answered; unknown commands get
 * result 0 and no payload.
 */
typedef struct Psp2Syscon {
    Psp2Spi *spi;
    Psp2Gpio *gpio;
    uint8_t scratch[0x100];
    uint8_t nvs[0xb60];
    /*
     * Ernie's power-on counter in half seconds, read with command 0x11 and set with
     * 0x81. SceRtc works the current date out of it, so it has to keep counting from
     * whatever was last set rather than restart or stand still.
     */
    uint32_t clock_ticks;
    int64_t clock_ns;           /* virtual time clock_ticks was set at */
    /*
     * Alarm set with command 0x82 and read back with 0x12: a clock_ticks value
     * (0xffffffff when off) and a flag byte.  It only matters across a power-off,
     * which is not modelled, so nothing fires.
     */
    uint32_t alarm_ticks;
    uint8_t alarm_flag;
    /* HLE input: the SceCtrl button bits held, as the syscon-input schedule sets them. */
    uint32_t buttons;
    uint32_t input_next;
    QEMUTimer *input_timer;
    GArray *input;              /* Psp2SysconInput steps in time order; configuration */
    /* HLE input: one front panel contact, as the syscon-touch schedule sets it. */
    uint16_t touch_x;
    uint16_t touch_y;
    uint8_t touch_force;
    bool touch_present;
    uint32_t touch_next;
    QEMUTimer *touch_timer;
    GArray *touch;              /* Psp2SysconTouch steps in time order; configuration */
    /*
     * HLE input from the display window: the keys held now, and the pointer as the one
     * contact while its left button is down. Written under the BQL by the input handlers
     * and merged with the schedules in the replies.
     */
    uint32_t live_buttons;
    uint16_t live_x;
    uint16_t live_y;
    bool live_touch;
    /* The console's software cursor, in console pixels; shown while grabbed. */
    int cursor_x;
    int cursor_y;
    bool cursor_defined;
    uint32_t resume_context_pa;
    uint32_t resume_attempts;
    QEMUTimer *resume_timer;
    uint32_t wakeup_factor;     /* command 0x0010: 0xff14 cold boot, 0xff80 resume */
    QEMUTimer *reset_timer;     /* the Ernie reset edge after command 0x089e */
    int64_t reset_deadline_ns;
    uint32_t reset_context_pa;
    /*
     * SoC power is off: the SKBL power-off routine sent command 0x00c0 and the
     * ARM cores sit in their final spin.  Ernie restarts the SoC on the next
     * power button press, answering that boot's command 0x0010 with the
     * wakeup factor it recorded at power-off.
     */
    bool soc_off;
    bool power_held;
    /*
     * The DevKit's CP board (psp2_syscon_cp_link): the power sense it reads on
     * GIO50, which only follows the SoC once dfcpm has sent its first command
     * (psp2_syscon_cp_arm), and the reset line from its GIO49.
     */
    qemu_irq cp_sense;
    bool cp_sense_armed;
    bool cp_sense_level;
    QEMUTimer *cp_sense_timer;
    bool cp_reset_high;
    bool cp_reset_asserted;
} Psp2Syscon;

static void psp2_syscon_power_button(Psp2Syscon *sc, bool held);
static void psp2_syscon_cp_sense(Psp2Syscon *sc);


typedef struct Psp2SysconResumeContext {
    uint32_t resume_func;
    uint32_t sctlr;
    uint32_t cpacr;
    uint32_t ttbr0;
    uint32_t ttbr1;
    uint32_t ttbcr;
    uint32_t dacr;
    uint32_t vbar;
    uint32_t contextidr;
    uint32_t tpidrurw;
    uint32_t tpidruro;
    uint32_t tpidrprw;
} Psp2SysconResumeContext;

typedef struct Psp2SysconInput {
    int64_t ns;                 /* guest virtual time */
    uint32_t buttons;
} Psp2SysconInput;

typedef struct Psp2SysconTouch {
    int64_t ns;                 /* guest virtual time */
    uint16_t x;
    uint16_t y;
    uint8_t force;
    bool present;
} Psp2SysconTouch;

/*
 * The front panel's active area, the units TouchDecodeReport clamps a report to,
 * and which are exactly twice the 960x544 screen.
 */
#define PSP2_SYSCON_TOUCH_MAX_X 0x77f
#define PSP2_SYSCON_TOUCH_MAX_Y 0x43f
/* SceTouch clamps force to the panel's own 1..0x80, so a firm press is the maximum. */
#define PSP2_SYSCON_TOUCH_FORCE 0x80

/* The SceCtrl button bits a controls reply can carry. */
#define PSP2_SYSCON_BUTTONS 0x603ffcf9u
#define PSP2_SYSCON_BUTTON_POWER 0x40000000u    /* SceCtrl bit 30 */

/*
 * SceCtrl's CtrlSysconPollDone maps the four button bytes of a
 * 0x0100, 0x0101 or 0x0104 reply onto its button bits and XORs them with 0x4037fcf9, so
 * every button is active low except HEADPHONE (b3 0x08) and b3 0x02. This is the inverse
 * mapping. Bits SceCtrl does not read keep the values this model has always answered.
 */
static void psp2_syscon_encode_buttons(uint32_t buttons, uint8_t *out)
{
    uint32_t raw = buttons ^ 0x4037fcf9u;

    out[0] = (raw >> 4 & 0x0f) | (raw >> 8 & 0xf0);
    out[1] = (raw & 0x09) | (raw >> 9 & 0x06) | (raw >> 12 & 0x30) | (raw >> 24 & 0x40) | 0x80;
    out[2] = (raw >> 20 & 0x03) | 0xfc;
    out[3] = (raw >> 16 & 0x0c) | (raw >> 28 & 0x02) | 0x70;
}

static void psp2_syscon_input_step(void *opaque)
{
    Psp2Syscon *sc = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    while (sc->input_next < sc->input->len) {
        const Psp2SysconInput *step =
            &g_array_index(sc->input, Psp2SysconInput, sc->input_next);

        if (step->ns > now) {
            timer_mod(sc->input_timer, step->ns);
            return;
        }
        sc->buttons = step->buttons;
        sc->input_next++;
        psp2_syscon_power_button(sc, ((sc->buttons | sc->live_buttons) &
                                      PSP2_SYSCON_BUTTON_POWER) != 0);
    }
}

/* The syscon-input schedule: SECONDS:BUTTONS steps separated by ';', in time order. */
static void psp2_syscon_parse_input(Psp2Syscon *sc, const char *spec)
{
    g_auto(GStrv) steps = g_strsplit(spec, ";", -1);

    sc->input = g_array_new(false, false, sizeof(Psp2SysconInput));
    for (unsigned i = 0; steps[i]; i++) {
        g_auto(GStrv) fields = g_strsplit(steps[i], ":", 2);
        Psp2SysconInput step;
        double seconds;
        uint64_t buttons;

        if (g_strv_length(fields) != 2 || qemu_strtod(fields[0], NULL, &seconds) ||
            !(seconds >= 0 && seconds < INT64_MAX / (double)NANOSECONDS_PER_SECOND) ||
            qemu_strtou64(fields[1], NULL, 0, &buttons) ||
            (buttons & ~(uint64_t)PSP2_SYSCON_BUTTONS)) {
            error_report("psp2.syscon: invalid syscon-input step '%s'; expected "
                         "SECONDS:BUTTONS with button bits in 0x%08x",
                         steps[i], PSP2_SYSCON_BUTTONS);
            exit(EXIT_FAILURE);
        }
        step.ns = (int64_t)(seconds * NANOSECONDS_PER_SECOND + 0.5);
        step.buttons = buttons;
        if (sc->input->len &&
            step.ns < g_array_index(sc->input, Psp2SysconInput, sc->input->len - 1).ns) {
            error_report("psp2.syscon: syscon-input steps must be in time order");
            exit(EXIT_FAILURE);
        }
        g_array_append_val(sc->input, step);
    }
    sc->input_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_syscon_input_step, sc);
    psp2_syscon_input_step(sc);
}

/*
 * One front panel contact, laid out as SceTouch's report decoder reads it: six bytes a slot, an id whose bit 7 marks the slot empty, then 11-bit
 * x and y each split across two bytes, and a force byte SceTouch copies straight into
 * the report.  This is the finger; SceTouch polls for it with command 0x0301.
 */
static void psp2_syscon_encode_touch(const Psp2Syscon *sc, uint8_t *out)
{
    const uint16_t x = sc->live_touch ? sc->live_x : sc->touch_x;
    const uint16_t y = sc->live_touch ? sc->live_y : sc->touch_y;

    out[0] = 0;                             /* contact id 0, bit 7 clear: present */
    out[1] = x & 0xff;
    out[2] = x >> 8 & 0x07;
    out[3] = y & 0xff;
    out[4] = y >> 8 & 0x07;
    out[5] = sc->live_touch ? PSP2_SYSCON_TOUCH_FORCE : sc->touch_force;
}

/*
 * The display window's keyboard as the pad: arrows are the d-pad, X cross, Z circle (C too),
 * S square, A triangle (D too), Q and W the shoulders, Return start, Backspace select,
 * Home or P the PS button, = and - the volume.
 */
static Psp2Syscon *psp2_syscon_live;  /* the handlers below get no opaque pointer */

/* SceCtrl's HEADPHONE bit, held by the schedule or the window */
#define PSP2_SYSCON_BUTTON_HEADPHONE 0x80000u

static bool psp2_syscon_headphone_plugged(void)
{
    Psp2Syscon *sc = psp2_syscon_live;

    return sc && ((sc->buttons | sc->live_buttons) & PSP2_SYSCON_BUTTON_HEADPHONE);
}

void psp2_syscon_boot_state(uint32_t *context_pa, uint32_t *wakeup_factor)
{
    Psp2Syscon *sc = psp2_syscon_live;

    *context_pa = sc ? ldl_le_p(sc->scratch + 0x0c) : 0;
    *wakeup_factor = sc ? sc->wakeup_factor : 0xff14;
}

static const struct {
    QKeyCode key;
    uint32_t button;
} psp2_syscon_keys[] = {
    { Q_KEY_CODE_UP, 0x10 }, { Q_KEY_CODE_RIGHT, 0x20 }, { Q_KEY_CODE_DOWN, 0x40 },
    { Q_KEY_CODE_LEFT, 0x80 }, { Q_KEY_CODE_Q, 0x400 }, { Q_KEY_CODE_W, 0x800 },
    { Q_KEY_CODE_A, 0x1000 }, { Q_KEY_CODE_D, 0x1000 }, { Q_KEY_CODE_Z, 0x2000 },
    { Q_KEY_CODE_C, 0x2000 }, { Q_KEY_CODE_X, 0x4000 }, { Q_KEY_CODE_S, 0x8000 },
    { Q_KEY_CODE_RET, 0x8 }, { Q_KEY_CODE_BACKSPACE, 0x1 }, { Q_KEY_CODE_HOME, 0x10000 },
    { Q_KEY_CODE_P, 0x10000 }, { Q_KEY_CODE_EQUAL, 0x100000 }, { Q_KEY_CODE_MINUS, 0x200000 },
    { Q_KEY_CODE_END, PSP2_SYSCON_BUTTON_POWER },
};

static void psp2_syscon_key_event(DeviceState *dev, QemuConsole *src, QemuInputEvent *evt)
{
    Psp2Syscon *sc = psp2_syscon_live;
    const QemuInputKeyEvent *key = &evt->key;
    const QKeyCode code = qemu_input_linux_to_qcode(key->key);

    for (unsigned i = 0; i < ARRAY_SIZE(psp2_syscon_keys); i++) {
        if (psp2_syscon_keys[i].key == code) {
            if (key->down) {
                sc->live_buttons |= psp2_syscon_keys[i].button;
            } else {
                sc->live_buttons &= ~psp2_syscon_keys[i].button;
            }
        }
    }
    psp2_syscon_power_button(sc, ((sc->buttons | sc->live_buttons) &
                                  PSP2_SYSCON_BUTTON_POWER) != 0);
}

static void psp2_syscon_pointer_event(DeviceState *dev, QemuConsole *src, QemuInputEvent *evt)
{
    Psp2Syscon *sc = psp2_syscon_live;

    if (evt->type == INPUT_EVENT_KIND_BTN) {
        if (evt->btn.button == INPUT_BUTTON_LEFT) {
            sc->live_touch = evt->btn.down;
        }
    } else if (evt->type == INPUT_EVENT_KIND_ABS) {
        const InputMoveEvent *move = &evt->abs;
        const int value = MIN(MAX(move->value, INPUT_EVENT_ABS_MIN), INPUT_EVENT_ABS_MAX);

        if (move->axis == INPUT_AXIS_X) {
            sc->live_x = (int64_t)value * PSP2_SYSCON_TOUCH_MAX_X / INPUT_EVENT_ABS_MAX;
        } else if (move->axis == INPUT_AXIS_Y) {
            sc->live_y = (int64_t)value * PSP2_SYSCON_TOUCH_MAX_Y / INPUT_EVENT_ABS_MAX;
        }
    }

    /*
     * While the window holds the pointer the host cursor is hidden, and the UI
     * (SDL and GTK alike) draws the console's own cursor sprite instead. Define
     * one arrow and place it at the contact, so the mouse stays visible when
     * grabbed. It also marks the touch position between presses on the panel.
     */
    if (src) {
        DisplaySurface *surface = qemu_console_surface(src);

        if (surface) {
            if (!sc->cursor_defined) {
                QEMUCursor *arrow = cursor_builtin_left_ptr();

                qemu_console_set_cursor(src, arrow);
                cursor_unref(arrow);
                sc->cursor_defined = true;
            }
            if (evt->type == INPUT_EVENT_KIND_ABS) {
                const int value = MIN(MAX(evt->abs.value, INPUT_EVENT_ABS_MIN),
                                      INPUT_EVENT_ABS_MAX);
                int width = surface_width(surface) - 1;
                int height = surface_height(surface) - 1;

                if (evt->abs.axis == INPUT_AXIS_X) {
                    sc->cursor_x = qemu_input_scale_axis(value,
                                INPUT_EVENT_ABS_MIN, INPUT_EVENT_ABS_MAX, 0, width);
                } else if (evt->abs.axis == INPUT_AXIS_Y) {
                    sc->cursor_y = qemu_input_scale_axis(value,
                                INPUT_EVENT_ABS_MIN, INPUT_EVENT_ABS_MAX, 0, height);
                }
            }
            qemu_console_set_mouse(src, sc->cursor_x, sc->cursor_y, true);
        }
    }
}

static const QemuInputHandler psp2_syscon_key_handler = {
    .name = "psp2 pad",
    .mask = INPUT_EVENT_MASK_KEY,
    .event = psp2_syscon_key_event,
};

static const QemuInputHandler psp2_syscon_pointer_handler = {
    .name = "psp2 front touch panel",
    .mask = INPUT_EVENT_MASK_BTN | INPUT_EVENT_MASK_ABS,
    .event = psp2_syscon_pointer_event,
};

static void psp2_syscon_touch_step(void *opaque)
{
    Psp2Syscon *sc = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    while (sc->touch_next < sc->touch->len) {
        const Psp2SysconTouch *step =
            &g_array_index(sc->touch, Psp2SysconTouch, sc->touch_next);

        if (step->ns > now) {
            timer_mod(sc->touch_timer, step->ns);
            return;
        }
        sc->touch_x = step->x;
        sc->touch_y = step->y;
        sc->touch_force = step->force;
        sc->touch_present = step->present;
        sc->touch_next++;
    }
}

/*
 * The syscon-touch schedule: SECONDS:X/Y[/FORCE] puts a finger on the front panel from
 * that guest virtual second on, and SECONDS:none lifts it again.  The coordinates are
 * separated by '/' rather than a comma, which -M keeps for its own parameters.
 */
static void psp2_syscon_parse_touch(Psp2Syscon *sc, const char *spec)
{
    g_auto(GStrv) steps = g_strsplit(spec, ";", -1);

    sc->touch = g_array_new(false, false, sizeof(Psp2SysconTouch));
    for (unsigned i = 0; steps[i]; i++) {
        g_auto(GStrv) fields = g_strsplit(steps[i], ":", 2);
        g_auto(GStrv) point = NULL;
        Psp2SysconTouch step = { 0 };
        uint64_t x = 0, y = 0, force = PSP2_SYSCON_TOUCH_FORCE;
        double seconds = 0;
        bool ok;

        ok = g_strv_length(fields) == 2 && !qemu_strtod(fields[0], NULL, &seconds) &&
             seconds >= 0 && seconds < INT64_MAX / (double)NANOSECONDS_PER_SECOND;
        if (ok && strcmp(fields[1], "none")) {
            point = g_strsplit(fields[1], "/", 3);
            ok = g_strv_length(point) >= 2 && !qemu_strtou64(point[0], NULL, 0, &x) &&
                 !qemu_strtou64(point[1], NULL, 0, &y) &&
                 (!point[2] || !qemu_strtou64(point[2], NULL, 0, &force)) &&
                 x <= PSP2_SYSCON_TOUCH_MAX_X && y <= PSP2_SYSCON_TOUCH_MAX_Y &&
                 force > 0 && force <= 0xff;
            step.present = true;
        }
        if (!ok) {
            error_report("psp2.syscon: invalid syscon-touch step '%s'; expected "
                         "SECONDS:X/Y[/FORCE] with X in 0..0x%x and Y in 0..0x%x, "
                         "or SECONDS:none", steps[i],
                         PSP2_SYSCON_TOUCH_MAX_X, PSP2_SYSCON_TOUCH_MAX_Y);
            exit(EXIT_FAILURE);
        }
        step.ns = (int64_t)(seconds * NANOSECONDS_PER_SECOND + 0.5);
        step.x = x;
        step.y = y;
        step.force = force;
        if (sc->touch->len &&
            step.ns < g_array_index(sc->touch, Psp2SysconTouch, sc->touch->len - 1).ns) {
            error_report("psp2.syscon: syscon-touch steps must be in time order");
            exit(EXIT_FAILURE);
        }
        g_array_append_val(sc->touch, step);
    }
    sc->touch_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_syscon_touch_step, sc);
    psp2_syscon_touch_step(sc);
}

static int psp2_syscon_read_store(const uint8_t *store, size_t store_size,
                                 const uint8_t *req, int req_len, uint8_t *data)
{
    if (req_len < 3) {
        return -1;
    }
    unsigned offset = lduw_le_p(req), length = req[2];
    if (length > 64 || offset > store_size || length > store_size - offset) {
        return -1;
    }
    memcpy(data, store + offset, length);
    return length;
}

static int psp2_syscon_write_store(uint8_t *store, size_t store_size,
                                   const uint8_t *req, int req_len)
{
    if (req_len < 3) {
        return -1;
    }
    unsigned offset = lduw_le_p(req), length = req[2];
    if (length > 64 || offset > store_size || length > store_size - offset ||
        req_len < 3 + length) {
        return -1;
    }
    memcpy(store + offset, req + 3, length);
    return 0;
}

/*
 * Ernie counts half seconds since it was powered on ("each second the counter
 * automatically increases by 2"), and SceRtc turns that into the date: it reads the
 * counter, resets it, and folds what it read into its own base (around its
 * SceSysconForDriver_D7BEFF8B call). Answering 0x11 with no payload left that
 * addition reading an unset value, so the count has to be real.
 */
static uint32_t psp2_syscon_clock(const Psp2Syscon *sc)
{
    int64_t elapsed = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - sc->clock_ns;

    return sc->clock_ticks + (uint32_t)(elapsed / (NANOSECONDS_PER_SECOND / 2));
}

static void psp2_syscon_resume_cpu(CPUState *cs, run_on_cpu_data data)
{
    Psp2SysconResumeContext *ctx = data.host_ptr;
    CPUARMState *env = &ARM_CPU(cs)->env;


    arm_emulate_firmware_reset(cs, 1);
    cpsr_write(env, ARM_CPU_MODE_SVC | CPSR_AIF, 0xffffffff, CPSRWriteRaw);
    env->cp15.sctlr_ns = ctx->sctlr;
    env->cp15.cpacr_el1 = ctx->cpacr;
    env->cp15.ttbr0_ns = ctx->ttbr0;
    env->cp15.tcr_el[1] = ctx->ttbcr;
    env->cp15.dacr_ns = 0x55555555;
    env->cp15.vbar_ns = ctx->vbar;
    env->cp15.contextidr_ns = ctx->contextidr;
    env->cp15.tpidrurw_ns = ctx->tpidrurw;
    env->cp15.tpidruro_ns = ctx->tpidruro;
    env->cp15.tpidrprw_ns = ctx->tpidrprw;
    env->regs[0] = ctx->ttbr1;
    env->regs[1] = ctx->contextidr;
    env->regs[2] = ctx->dacr;
    tlb_flush(cs);
    arm_rebuild_hflags(env);
    cpu_set_pc(cs, ctx->resume_func);
    cs->halted = 0;
    g_free(ctx);
}

static void psp2_syscon_resume(void *opaque)
{
    Psp2Syscon *sc = opaque;
    Psp2SysconResumeContext *ctx;
    uint8_t raw[0x68];
    MemTxResult result;

    result = address_space_read(&address_space_memory, sc->resume_context_pa,
                                MEMTXATTRS_UNSPECIFIED, raw, sizeof(raw));
    if (result != MEMTX_OK || ldl_le_p(raw) != sizeof(raw)) {
        if (sc->resume_attempts++ < 500) {
            timer_mod(sc->resume_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_REALTIME) +
                      NANOSECONDS_PER_SECOND / 100);
            return;
        }
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.syscon: invalid resume context at %08x\n",
                      sc->resume_context_pa);
        sc->resume_context_pa = 0;
        sc->resume_attempts = 0;
        return;
    }
    ctx = g_new0(Psp2SysconResumeContext, 1);
    ctx->resume_func = ldl_le_p(raw + 0x0c);
    ctx->sctlr = ldl_le_p(raw + 0x10);
    ctx->cpacr = ldl_le_p(raw + 0x18);
    ctx->ttbr0 = ldl_le_p(raw + 0x1c);
    ctx->ttbr1 = ldl_le_p(raw + 0x20);
    ctx->ttbcr = ldl_le_p(raw + 0x24);
    ctx->dacr = ldl_le_p(raw + 0x28);
    ctx->vbar = ldl_le_p(raw + 0x34);
    ctx->contextidr = ldl_le_p(raw + 0x38);
    ctx->tpidrurw = ldl_le_p(raw + 0x3c);
    ctx->tpidruro = ldl_le_p(raw + 0x40);
    ctx->tpidrprw = ldl_le_p(raw + 0x44);
    qemu_log_mask(LOG_UNIMP,
                  "psp2.syscon: resume context %08x entry %08x\n",
                  sc->resume_context_pa, ctx->resume_func);
    sc->resume_context_pa = 0;
    sc->resume_attempts = 0;
    sc->spi->rx_head = 0;
    sc->spi->rx_count = 0;
    sc->spi->tx_count = 0;
    sc->spi->bitpos = 0;
    sc->gpio->dir = 0;
    sc->gpio->out = 0;
    sc->gpio->in = 0;
    memset(sc->gpio->cfg, 0, sizeof(sc->gpio->cfg));
    memset(sc->gpio->mask, 0, sizeof(sc->gpio->mask));
    memset(sc->gpio->status, 0, sizeof(sc->gpio->status));
    psp2_gpio_update_irq(sc->gpio);
    for (unsigned cpu = 0; cpu < PSP2_NCPUS; cpu++) {
        Psp2SysconResumeContext *cpu_ctx = g_memdup2(ctx, sizeof(*ctx));

        async_run_on_cpu(qemu_get_cpu(cpu), psp2_syscon_resume_cpu,
                         RUN_ON_CPU_HOST_PTR(cpu_ctx));
        cpu_resume(qemu_get_cpu(cpu));
    }
    g_free(ctx);
}

#define PSP2_BATTERY_FULL_MAH   2212

bool psp2_ac_power = true;
int psp2_battery_level = 100;

static int psp2_syscon_reply(Psp2Syscon *sc, uint16_t cmd,
                             const uint8_t *req, int req_len, uint8_t *data)
{
    qemu_log_mask(LOG_UNIMP, "psp2.syscon: cmd 0x%04x len %d\n", cmd, req_len);
    switch (cmd) {
    case 0x00d2:
        if (!psp2_secure_nvs_keys_set) {
            return -1;
        }
        return psp2_syscon_secure_read(psp2_ernie_session_key, sc->nvs, 0x400,
                                      req, req_len, data);
    case 0x0001:    /* Ernie firmware version */
        stl_le_p(data, 0x0100060d);
        return 4;
    case 0x0002:    /* Ernie firmware timestamp, 12 ASCII digits */
        memcpy(data, "201211081704", 12);
        return 12;
    case 0x0003:    /* sleep factor */
        stl_le_p(data, 0x00000010);
        return 4;
    case 0x0005:    /* hardware info: captured PDEL DevKit, see kbl_param above */
        stl_le_p(data, psp2_hardware_info());
        return 4;
    case 0x0006:    /* hardware info 2, firmware 2.10 on */
        stl_le_p(data, psp2_hardware_info2());
        return 4;
    case 0x0010:    /* wakeup factor: 0xff14 cold boot, 0xff80 resume */
        stw_le_p(data, sc->wakeup_factor);
        return 2;
    case 0x0011:    /* sceSysconGetClockForDriver: power-on time in half seconds */
        stl_le_p(data, psp2_syscon_clock(sc));
        return 4;
    case 0x0081:    /* sceSysconSetClockForDriver: sets that counter */
        if (req_len < 4) {
            return -1;
        }
        sc->clock_ticks = ldl_le_p(req);
        sc->clock_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        return 0;
    case 0x0012:    /* alarm: clock_ticks value, flag byte */
        stl_le_p(data, sc->alarm_ticks);
        data[4] = sc->alarm_flag;
        return 5;
    case 0x0082:    /* set the alarm: 4 bytes, plus the flag on Baryon >= 0x90907 */
        if (req_len < 4) {
            return -1;
        }
        sc->alarm_ticks = ldl_le_p(req);
        sc->alarm_flag = req_len > 4 ? req[4] : 0;
        return 0;
    case 0x0090:    /* read scratch pad: offset, length */
        return psp2_syscon_read_store(sc->scratch, sizeof(sc->scratch),
                                      req, req_len, data);
    case 0x0091:    /* write scratch pad: offset, length, data */
        return psp2_syscon_write_store(sc->scratch, sizeof(sc->scratch),
                                       req, req_len);
    case 0x089e:
        /*
         * The charge LED (wiki sceSysconSetChargeLedCtrlForDriver), which ScePower
         * sends at startup (0) and at a suspend (1) on the boards before the PCH-2000;
         * the PCH-2000 drives its LED with ksceSysconCtrlDolceLED instead.  Ernie
         * decides a resume at the power-off edge, command 0x00c0 below.
         */
        if (req_len != 1) {
            return -1;
        }
        sc->resume_context_pa = ldl_le_p(sc->scratch + 0x0c);
        if (psp2_genuine_boot_chain) {
            if (req[0] == 0 || req[0] == 1) {
                return 0;
            }
            sc->wakeup_factor = 0xff14;
            sc->reset_context_pa = sc->resume_context_pa;
            sc->resume_context_pa = 0;
            /*
             * Other values: the ARM side keeps running for a while.  Hold the
             * reset edge until every CPU has halted, with a bound in guest time in
             * case one never does.
             */
            sc->reset_deadline_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                    500 * (NANOSECONDS_PER_SECOND / 1000);
            timer_mod(sc->reset_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      NANOSECONDS_PER_SECOND / 1000);
            return 0;
        }
        if (req[0] == 1 && sc->resume_context_pa &&
            !(sc->resume_context_pa & 3)) {
            sc->resume_attempts = 0;
            timer_mod(sc->resume_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_REALTIME) +
                      NANOSECONDS_PER_SECOND / 100);
        }
        return 0;
    case 0x00c0:
        /*
         * SKBL power-off (the SMC routine copied to scratchpad 0x1f000000,
         * DevKit 3.65): `c0 00 05 <mode> <mask lo> <mask mid> <mask hi> <ck>`
         * sent raw over SPI0 after the EMC power-down ack and the LPDDR self
         * refresh entry, with interrupts off; the sender then spins forever.
         * Mode 1 is the suspend ScePower requested with ksceSysconSetPowerMode;
         * the three bytes after it are its wakeup-source mask.  Ernie cuts SoC
         * power and restarts it on the next power button press, when First and
         * Second Loader run again (psp2.c psp2_second_loader_reset) and SKBL
         * resumes from the context recorded at command 0x089e.
         */
        if (req_len < 1) {
            return -1;
        }
        trace_psp2_syscon_power_request(req[0],
            (req_len > 1 ? req[1] : 0) | ((req_len > 2 ? req[2] : 0) << 8) |
            ((req_len > 3 ? req[3] : 0) << 16),
            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        timer_del(sc->reset_timer);
        if (req[0] == 0) {
            /*
             * Power off (wiki sceSysconSetPowerModeForDriver type 0; ScePower's
             * shutdown).  The SoC stays off; the next power button press is a
             * cold boot, so no resume factor survives.
             */
            sc->wakeup_factor = 0xff14;
            sc->soc_off = true;
            sc->power_held = ((sc->buttons | sc->live_buttons) &
                              PSP2_SYSCON_BUTTON_POWER) != 0;
            psp2_syscon_cp_sense(sc);
            return 0;
        }
        /*
         * A suspend (mode 1) or a soft reset (0x11) wakes with the resume factor
         * when the kernel published its context at scratch word 0x0c (command
         * 0x0091) before the edge; First and Second Loader then run again (psp2.c
         * psp2_second_loader_reset) and SKBL resumes from that word.
         */
        if (req[0] == 1 || req[0] == 0x11) {
            sc->wakeup_factor = ldl_le_p(sc->scratch + 0x0c) ? 0xff80 : 0xff14;
        }
        if (req[0] != 1) {
            /*
             * Not a suspend.  Mode 0x11 is ksceSysconResetDevice type 17,
             * documented in the wiki (SceSyscon, sceSysconResetDeviceForDriver)
             * as "Resume (soft reset: suspend and immediately resume)"; the
             * firmware's scePowerRequestSuspendTouchAndGo and xerpi's
             * bare-metal loader use it.  Ernie restarts the SoC by itself, no
             * power button involved.  The wakeup factor it reports afterwards
             * is not documented; the model takes the suspend's, decided above,
             * so Second Loader takes the plain resume path.
             */
            if (req[0] != 0x11) {
                /*
                 * Mode 0x10 (ScePower's shutdown with a non-zero argument, wiki
                 * "?Resume?") publishes no context: restart it as a cold boot
                 * rather than with a resume factor left from an earlier suspend.
                 */
                sc->wakeup_factor = 0xff14;
            }
            sc->soc_off = false;
            psp2_vita_power(true);
            return 0;
        }
        sc->soc_off = true;
        sc->power_held = ((sc->buttons | sc->live_buttons) & PSP2_SYSCON_BUTTON_POWER) != 0;
        psp2_syscon_cp_sense(sc);
        return 0;
    case 0x0801:
        /*
         * Cold reset (wiki sceSysconSetPowerModeForDriver type 2, sent without
         * data; ScePower's cold reset ends in sceSysconErnieResetForDriver).
         * Ernie restarts the SoC as a cold boot: wakeup factor bit 7 clear, so Second Loader reloads
         * the KBL instead of resuming.
         *
         * Not modelled: the same packet sent raw by the secure kernel loader's
         * SMC 0x11A power routine has been seen to blank the display without
         * resetting a DevKit; what Ernie saw differently is unknown, so the
         * model resets for both.
         */
        timer_del(sc->reset_timer);
        sc->wakeup_factor = 0xff14;
        sc->soc_off = false;
        psp2_vita_power(true);
        return 0;
    case 0x1082:    /* read non-volatile storage: offset, length */
        return psp2_syscon_read_store(sc->nvs, sizeof(sc->nvs),
                                      req, req_len, data);
    case 0x1083:    /* write non-volatile storage: offset, length, data */
        return psp2_syscon_write_store(sc->nvs, sizeof(sc->nvs),
                                       req, req_len);
    case 0x0100:    /* controls, digital: the four button bytes */
    case 0x0101:    /* controls, analog: button bytes and four analog bytes */
    case 0x0104:    /* controls, analog: button bytes and eight analog bytes */
        psp2_syscon_encode_buttons(sc->buttons | sc->live_buttons, data);
        if (cmd == 0x0100) {
            return 4;
        }
        /* At rest, the value CtrlSysconPollDone gives analog bytes a reply does not carry. */
        memset(data + 4, 0x80, cmd == 0x0101 ? 4 : 8);
        return cmd == 0x0101 ? 8 : 12;
    case 0x0300:    /* both touch panels: front report, then back */
    case 0x0301:    /* front touch panel report */
    case 0x0302:    /* back touch panel report */
    {
        /*
         * SceTouch's TouchSysconReportDone polls 0x0301 for
         * the front panel, 0x0302 for the back and 0x0300 for both once an application
         * samples the back panel; TouchDecodeReport (0x81004510) then reads 0x3c bytes a
         * panel, front first: six six-byte contacts on the front, four on the back (id,
         * 11-bit x, 11-bit y, force) where id bit 7 marks an empty slot, and bytes
         * 0x30..0x35 in one mode only. Left unanswered, 0x0300 decoded as a stuck front
         * finger and four back ones. HLE: the back panel is never touched.
         */
        unsigned panels = cmd == 0x0300 ? 2 : 1;

        memset(data, 0, 0x3c * panels);
        for (unsigned p = 0; p < panels; p++) {
            for (unsigned i = 0; i < 0x24; i += 6) {
                data[p * 0x3c + i] = 0x80;
            }
        }
        if (cmd != 0x0302 && (sc->touch_present || sc->live_touch)) {
            psp2_syscon_encode_touch(sc, data);
        }
        return 0x3c * panels;
    }
    case 0x0103:    /* multi-connector state: nothing connected */
        stl_le_p(data, 0x00006000);
        return 4;
    case 0x0130:
        stl_le_p(data, 0);
        return 4;
    case 0x0800:    /* bit 6 a battery, bit 1 charging (ScePower); in the KBL parameters too */
        stw_le_p(data, 0x0040 | (psp2_ac_power && psp2_battery_level < 100 ? 0x0002 : 0));
        return 2;
    /*
     * The battery gauge as ScePower reads it from Syscon newer than 0x70503, at the DevKit's
     * readings when full: 2212 mAh, 4169 mV, 29.9 C, no current, and a design capacity of 0.
     * Below 100% the charge and the voltage scale with battery-level; the current stays 0.
     */
    case 0x0900:    /* remaining capacity, mAh */
        stl_le_p(data, PSP2_BATTERY_FULL_MAH * psp2_battery_level / 100);
        return 4;
    case 0x0901:    /* voltage, mV */
        stl_le_p(data, 3600 + (4169 - 3600) * psp2_battery_level / 100);
        return 4;
    case 0x0902:    /* charge, percent */
        stl_le_p(data, psp2_battery_level);
        return 4;
    case 0x0981:    /* temperature, 0.01 C */
        stl_le_p(data, 2990);
        return 4;
    case 0x0982:    /* design capacity, mAh */
        stl_le_p(data, 0);
        return 4;
    case 0x0983:    /* current, mA */
        stw_le_p(data, 0);
        return 2;
    case 0x098a:    /* full capacity, mAh */
        stl_le_p(data, PSP2_BATTERY_FULL_MAH);
        return 4;
    case 0x1100:    /* Ernie downloader version */
        stl_le_p(data, 0x00130101);
        return 4;
    /*
     * Power and reset setters: they take a value and answer with no payload,
     * which is what the default below already does.  They are named here
     * because the boot leans on them heavily and an unnamed 0x88x in a trace
     * is otherwise a puzzle - SceWlanBt drives both while it retries its reset.
     */
    case 0x0888:    /* ksceSysconCtrlSdPower */
    case 0x0889:    /* ksceSysconCtrlAccPower */
    case 0x088a:    /* sceSysconCtrlWirelessPower2ForDriver, NID 0xA2E85DB9 */
    case 0x088b:    /* SceSysconForDriver_5A614349 */
    case 0x088e:    /* sceSysconCtrlVoltageForDriver, NID 0x7F198FA2: [rail, value] */
    case 0x088f:    /* [level, line]: line 2 is the motion MCU's reset */
        return 0;
    default:        /* accepted, no payload */
        return 0;
    }
}

static void psp2_syscon_transact(Psp2Syscon *sc)
{
    Psp2Spi *spi = sc->spi;
    uint8_t req[128], rsp[0x78 + 8], data[0x78] = {};   /* 0x0300: both touch panels */
    int i, req_len, n, len, sum;
    bool failed;
    uint16_t cmd;

    for (i = 0; i < spi->tx_count; i++) {
        req[2 * i] = spi->tx[i] & 0xff;
        req[2 * i + 1] = spi->tx[i] >> 8;
    }
    spi->tx_count = 0;
    cmd = req[0] | (req[1] << 8);
    req_len = req[2];

    n = psp2_syscon_reply(sc, cmd, req + 3, req_len - 1, data);
    failed = n < 0;
    n = MIN(MAX(n, 0), (int)sizeof(data));
    len = n + 2;                        /* result + data + checksum */
    memset(rsp, 0, sizeof(rsp));
    rsp[0] = psp2_ac_power ? 0x08 : 0;  /* Ernie status: bit 3 power online */
    rsp[1] = 0;
    rsp[2] = len;
    rsp[3] = failed ? 0x20 : 0;         /* result: bit 5 marks command error */
    memcpy(rsp + 4, data, n);
    for (sum = 0, i = 0; i < 4 + n; i++) {
        sum += rsp[i];
    }
    rsp[4 + n] = ~sum;
    for (i = 0; i < (5 + n + 1) / 2; i++) {
        psp2_spi_push_rx(spi, rsp[2 * i] | (rsp[2 * i + 1] << 8));
    }
    psp2_gpio_input_event_all_gates(sc->gpio, PSP2_GPIO_SYSCON_IN, true);
}

static void psp2_syscon_gpio_changed(Psp2Gpio *g, uint32_t old, uint32_t new)
{
    Psp2Syscon *sc = g->slave;
    uint32_t bit = 1u << PSP2_GPIO_SYSCON_OUT;

    if (!(old & bit) && (new & bit)) {
        psp2_syscon_transact(sc);           /* request strobed: answer */
    } else if ((old & bit) && !(new & bit)) {
        g->in &= ~(1u << PSP2_GPIO_SYSCON_IN);  /* ARM done reading: drop "reply ready" */
    }
}

static bool psp2_syscon_input_needed(void *opaque)
{
    Psp2Syscon *sc = opaque;

    return sc->input_timer != NULL;
}

static const VMStateDescription vmstate_psp2_syscon_input = {
    .name = "psp2.syscon/input",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = psp2_syscon_input_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(buttons, Psp2Syscon),
        VMSTATE_UINT32(input_next, Psp2Syscon),
        VMSTATE_TIMER_PTR(input_timer, Psp2Syscon),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_psp2_syscon = {
    .name = "psp2.syscon",
    .version_id = 3,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(scratch, Psp2Syscon, 0x100),
        VMSTATE_UINT8_ARRAY(nvs, Psp2Syscon, 0xb60),
        VMSTATE_UINT32_V(clock_ticks, Psp2Syscon, 2),
        VMSTATE_INT64_V(clock_ns, Psp2Syscon, 2),
        VMSTATE_UINT32_V(resume_context_pa, Psp2Syscon, 3),
        VMSTATE_UINT32_V(resume_attempts, Psp2Syscon, 3),
        VMSTATE_TIMER_PTR_V(resume_timer, Psp2Syscon, 3),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_psp2_syscon_input,
        NULL
    }
};

/*
 * Cold-boot time of the battery-backed Syscon and CP clocks: 2017-03-17 06:22:36, the
 * 3.65 NSKBL build stamp (JST) taken as UTC, so cold boots are deterministic.
 */
#define PSP2_COLD_BOOT_UNIX_TIME 1489731756u

/*
 * HLE: the DevKit Communication Processor is not emulated, and its DIP switches are
 * settings kept on the CP rather than firmware.  Supply the area a PDEL-100x CP leaves
 * in the Syscon scratch pad (psdevwiki KBL Param and CP Update): CP version 1.3.0.1,
 * which PUP 3.100-3.680 installs, board ID 4 (GCP-002), and the documented
 * development-mode switch words.  SKBL still recomputes its debug switches.
 */
void psp2_cp_dipsw(uint8_t *out)
{
    /* syscon-rtc-lost: the CP's own clock is unset too, or the Vita takes its date from it. */
    const uint32_t clock = psp2_syscon_rtc_lost ? 0 : PSP2_COLD_BOOT_UNIX_TIME;

    memset(out, 0, PSP2_CP_DIPSW_SIZE);
    stl_le_p(out + 0x00, clock);                    /* CP clock */
    stw_le_p(out + 0x04, 0x1301);                   /* CP version */
    stw_le_p(out + 0x06, 4);                        /* CP board ID */
    stl_le_p(out + 0x08, clock);                    /* CP clock, duplicate */
    /* +0x0c ASLR seed: Second Loader randomises it; zero as documented on a DEM-300xH */
    stl_le_p(out + 0x10, 0x80000001); /* SDK: 0x80 memory_size_switch, 0x9f development_mode */
    stl_le_p(out + 0x18, 0x001453e7); /* debug control, development mode */
    stl_le_p(out + 0x1c, 0x20000010); /* system control, development mode */
}

/* ------------------------------------------------------------------ *
 * Ernie's UART to the DevKit's CP board
 *
 * dfcpm drives the Vita's power through Ernie over the CP's ttyS2 (38400 8N1):
 * commands in uppercase hex, {cmd lo, cmd hi, 0, data length in characters
 * (u16), data, checksum (u16)}, CR LF; the reply has the same shape with
 * cmd | 0x8000 and a status byte in place of the 0.  Ernie's firmware for this port is not dumped: the commands answer
 * as dfcpm needs them to, 0x205 and 0x206 after the public 0x105 and 0x106.
 * Besides the UART the board has three pins on the Vita side: the power sense
 * it reads (GIO50), Ernie's reset (GIO49) and a power key (GIO75).
 * ------------------------------------------------------------------ */

#define TYPE_CHARDEV_PSP2_ERNIE_CP "chardev-psp2-ernie-cp"
OBJECT_DECLARE_SIMPLE_TYPE(Psp2ErnieCp, CHARDEV_PSP2_ERNIE_CP)

struct Psp2ErnieCp {
    Chardev parent;
    Chardev *tap;               /* the serial port UART2 logged to before */
    char line[0x120];
    unsigned line_len;
    GString *reply;             /* hex text on its way to the CP, one character per tick */
    unsigned reply_pos;
    QEMUTimer *pace;
};

/* 38400 baud, 10 bits a character */
#define ERNIE_CP_CHAR_NS    (NANOSECONDS_PER_SECOND / 3840)

static void psp2_syscon_cp_sense(Psp2Syscon *sc)
{
    bool level = sc->cp_sense_armed && psp2_vita_powered() && !sc->soc_off;

    if (sc->cp_sense && level != sc->cp_sense_level) {
        sc->cp_sense_level = level;
        qemu_set_irq(sc->cp_sense, level);
    }
}

static void psp2_syscon_cp_sense_timer(void *opaque)
{
    psp2_syscon_cp_sense(opaque);
}

/*
 * dfcpm assumes the Vita is off when it starts and takes the first power-sense
 * edge as "on"; it never reads the level on board ID 4.
 * A DevKit's CP boots first and powers the Vita on.  Here the Vita runs from
 * the start, so the sense stays low until dfcpm, whose SIGIO handler is in
 * place before it sends anything, sends its first command, and rises 200 ms
 * later.
 */
static void psp2_syscon_cp_arm(Psp2Syscon *sc)
{
    if (!sc->cp_sense_armed) {
        sc->cp_sense_armed = true;
        timer_mod(sc->cp_sense_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 200 * SCALE_MS);
    }
}

static void psp2_syscon_cp_power_off(Psp2Syscon *sc, const char *why)
{
    if (!psp2_vita_powered()) {
        return;
    }
    timer_del(sc->reset_timer);
    sc->wakeup_factor = 0xff14;
    sc->soc_off = true;
    psp2_vita_power(false);
    psp2_syscon_cp_sense(sc);
}

/* Like the power button: a cold boot, or the resume of a suspended SoC. */
static void psp2_syscon_cp_power_on(Psp2Syscon *sc, const char *why)
{
    if (psp2_vita_powered() && !sc->soc_off) {
        return;
    }
    sc->soc_off = false;
    psp2_vita_power(true);
    psp2_syscon_cp_sense(sc);
}

/* 0x206 as the public 0x106: 0x04 off, 0x08 suspended, 0x20 on */
static uint16_t psp2_syscon_cp_state(Psp2Syscon *sc)
{
    if (!psp2_vita_powered() || (sc->soc_off && sc->wakeup_factor != 0xff80)) {
        return 0x04;
    }
    return sc->soc_off ? 0x08 : 0x20;
}

/* Runs one command; returns the reply's data length. */
static unsigned psp2_syscon_cp_command(Psp2Syscon *sc, uint16_t cmd, const uint8_t *data,
                                       unsigned len, uint8_t *out)
{
    switch (cmd) {
    case 0x201:     /* hardware info, and a word dfcpm does not use */
        stl_le_p(out, psp2_hardware_info());
        stl_le_p(out + 4, 0);
        return 8;
    case 0x203:     /* ahead of 0x210 and 0x211 */
        return 0;
    case 0x205:     /* power: 00 off, 02 on */
        if (len >= 1 && data[0] == 0) {
            psp2_syscon_cp_power_off(sc, "0x205 00");
        } else if (len >= 1 && data[0] == 2) {
            psp2_syscon_cp_power_on(sc, "0x205 02");
        }
        return 0;
    case 0x206:
        stw_le_p(out, psp2_syscon_cp_state(sc));
        return 2;
    case 0x210:     /* the DIP switch area, scratch pad +0xE0 */
        memcpy(out, sc->scratch + 0xe0, PSP2_CP_DIPSW_SIZE);
        return PSP2_CP_DIPSW_SIZE;
    case 0x211:
        /*
         * dfcpm's bootparam push.  Not applied: its CP clock comes from the RTC
         * behind the board microcontroller, which is not modelled, and the Vita
         * takes its date from that clock.
         */
        return 0;
    }
    qemu_log_mask(LOG_UNIMP, "psp2.syscon: CP command 0x%04x\n", cmd);
    return 0;
}

static void psp2_ernie_cp_pace(void *opaque)
{
    Psp2ErnieCp *link = opaque;
    Chardev *chr = CHARDEV(link);

    if (link->reply_pos >= link->reply->len) {
        g_string_truncate(link->reply, 0);
        link->reply_pos = 0;
        return;
    }
    if (qemu_chr_be_can_write(chr) > 0) {
        qemu_chr_be_write(chr, (const uint8_t *)link->reply->str + link->reply_pos, 1);
        link->reply_pos++;
    }
    timer_mod(link->pace, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ERNIE_CP_CHAR_NS);
}

static void psp2_ernie_cp_line(Psp2ErnieCp *link)
{
    Psp2Syscon *sc = psp2_syscon_live;
    uint8_t frame[0x90], out[0x60], reply[0x70];
    unsigned n = 0, i, len, out_len, sum, start;
    uint16_t cmd;

    if (link->line_len % 2 || link->line_len / 2 > sizeof(frame)) {
        return;
    }
    for (i = 0; i < link->line_len; i += 2) {
        int hi = g_ascii_xdigit_value(link->line[i]);
        int lo = g_ascii_xdigit_value(link->line[i + 1]);

        if (hi < 0 || lo < 0) {
            return;
        }
        frame[n++] = hi << 4 | lo;
    }
    if (n < 7 || !sc) {
        return;
    }
    cmd = lduw_le_p(frame);
    len = MIN(lduw_le_p(frame + 3) / 2, n - 7);
    psp2_syscon_cp_arm(sc);
    out_len = psp2_syscon_cp_command(sc, cmd, frame + 5, len, out);

    stw_le_p(reply, cmd | 0x8000);
    reply[2] = 0;
    stw_le_p(reply + 3, out_len * 2);
    memcpy(reply + 5, out, out_len);
    for (sum = 0, i = 0; i < 5 + out_len; i++) {
        sum += reply[i];
    }
    stw_le_p(reply + 5 + out_len, ~sum);
    start = link->reply->len;
    for (i = 0; i < 7 + out_len; i++) {
        g_string_append_printf(link->reply, "%02X", reply[i]);
    }
    g_string_append(link->reply, "\r\n");
    if (link->tap) {
        qemu_chr_write_all(link->tap, (const uint8_t *)link->reply->str + start,
                           link->reply->len - start);
    }
    if (!timer_pending(link->pace)) {
        timer_mod(link->pace, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ERNIE_CP_CHAR_NS);
    }
}

static int psp2_ernie_cp_write(Chardev *chr, const uint8_t *buf, int len)
{
    Psp2ErnieCp *link = CHARDEV_PSP2_ERNIE_CP(chr);
    int i;

    if (link->tap) {
        qemu_chr_write_all(link->tap, buf, len);
    }
    for (i = 0; i < len; i++) {
        if (buf[i] == '\r' || buf[i] == '\n') {
            if (link->line_len) {
                psp2_ernie_cp_line(link);
            }
            link->line_len = 0;
        } else if (link->line_len < sizeof(link->line)) {
            link->line[link->line_len++] = buf[i];
        }
    }
    return len;
}

static void psp2_ernie_cp_init(Object *obj)
{
    Psp2ErnieCp *link = CHARDEV_PSP2_ERNIE_CP(obj);

    link->reply = g_string_new(NULL);
    link->pace = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_ernie_cp_pace, link);
}

static void psp2_ernie_cp_class_init(ObjectClass *oc, const void *data)
{
    ChardevClass *cc = CHARDEV_CLASS(oc);

    cc->chr_write = psp2_ernie_cp_write;
}

static const TypeInfo psp2_ernie_cp_type = {
    .name = TYPE_CHARDEV_PSP2_ERNIE_CP,
    .parent = TYPE_CHARDEV,
    .instance_size = sizeof(Psp2ErnieCp),
    .instance_init = psp2_ernie_cp_init,
    .class_init = psp2_ernie_cp_class_init,
};

static void psp2_ernie_cp_register(void)
{
    type_register_static(&psp2_ernie_cp_type);
}

type_init(psp2_ernie_cp_register)

Chardev *psp2_syscon_cp_link(Chardev *tap)
{
    Chardev *chr = qemu_chardev_new("psp2-ernie-cp", TYPE_CHARDEV_PSP2_ERNIE_CP, NULL,
                                    NULL, &error_fatal);

    CHARDEV_PSP2_ERNIE_CP(chr)->tap = tap;
    return chr;
}

/*
 * GIO49 (F0021): dfcpm's reset holds it low for 700 ms (0x0000f838) and the
 * Vita is off afterwards.  **Inference:** it resets Ernie,
 * which cuts the SoC's power and waits for a power-on.  A pin that was never
 * driven high is the board coming up, not a reset.
 */
static void psp2_syscon_cp_reset_line(void *opaque, int n, int level)
{
    Psp2Syscon *sc = opaque;

    if (level) {
        sc->cp_reset_high = true;
        sc->cp_reset_asserted = false;
        return;
    }
    if (!sc->cp_reset_high || sc->cp_reset_asserted) {
        return;
    }
    sc->cp_reset_asserted = true;
    psp2_syscon_cp_power_off(sc, "reset");
}

/* GIO75 (F0023): a 100 ms high pulse, dfcpm's power-on by pin */
static void psp2_syscon_cp_power_key(void *opaque, int n, int level)
{
    if (level) {
        psp2_syscon_cp_power_on(opaque, "power key");
    }
}

/* The DevKit powering up: dfcpm starts again, so wait for its first command. */
static void psp2_syscon_cp_reset(void *opaque)
{
    Psp2Syscon *sc = opaque;

    if (!psp2_resetting_vita_only) {
        timer_del(sc->cp_sense_timer);
        sc->cp_sense_armed = false;
        sc->cp_sense_level = false;
        sc->cp_reset_high = false;
        sc->cp_reset_asserted = false;
    }
}

void psp2_syscon_cp_wire(DeviceState *cp)
{
    Psp2Syscon *sc = psp2_syscon_live;

    sc->cp_sense = psp2_cp_gio_input(cp, PSP2_CP_GIO_VITA_POWER_SENSE);
    sc->cp_sense_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_syscon_cp_sense_timer, sc);
    psp2_cp_gio_output(cp, PSP2_CP_GIO_VITA_RESET,
                       qemu_allocate_irq(psp2_syscon_cp_reset_line, sc, 0));
    psp2_cp_gio_output(cp, PSP2_CP_GIO_VITA_POWER_KEY,
                       qemu_allocate_irq(psp2_syscon_cp_power_key, sc, 0));
    qemu_register_reset(psp2_syscon_cp_reset, sc);
}

static void psp2_syscon_power_button(Psp2Syscon *sc, bool held)
{
    bool pressed = held && !sc->power_held;

    sc->power_held = held;
    if (!sc->soc_off || !pressed) {
        return;
    }
    sc->soc_off = false;
    psp2_vita_power(true);
    psp2_syscon_cp_sense(sc);
}

static void psp2_syscon_reset_edge(void *opaque)
{
    Psp2Syscon *sc = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    CPUState *cs;
    bool halted = true;

    CPU_FOREACH(cs) {
        if (cs->cpu_index < PSP2_NCPUS && !cs->halted) {
            halted = false;
            break;
        }
    }
    if (!halted && now < sc->reset_deadline_ns) {
        timer_mod(sc->reset_timer, now + NANOSECONDS_PER_SECOND / 1000);
        return;
    }
    psp2_vita_power(true);
}

static void psp2_add_syscon(Psp2Spi *spi, Psp2Gpio *gpio, const char *nvs_path,
                            const char *input, const char *touch, bool has_cp)
{
    Psp2Syscon *sc = g_new0(Psp2Syscon, 1);
    g_autofree char *contents = NULL;
    gsize length = 0;

    sc->spi = spi;
    sc->gpio = gpio;
    sc->wakeup_factor = 0xff14;
    sc->alarm_ticks = 0xffffffff;
    sc->reset_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, psp2_syscon_reset_edge, sc);
    sc->resume_timer = timer_new_ns(QEMU_CLOCK_REALTIME,
                                    psp2_syscon_resume, sc);
    gpio->mask[0] &= ~(1u << PSP2_GPIO_SYSCON_IN);

    /*
     * Battery-backed scratch pad state; Ernie's firmware is not dumped.  SceRtc reads
     * eight bytes at +0x10 and takes the low 40 bits as microseconds since 0001-01-01
     * divided by 2^19.  All zero leaves SceRtc uninitialised (0x80251002).  SceRtc
     * advances the stored time with system time.  syscon-rtc-lost leaves it zero, the
     * state of a console whose backup ran flat, and the shell then asks for the date.
     */
    if (!psp2_syscon_rtc_lost) {
        stq_le_p(sc->scratch + 0x10,
                 (PSP2_COLD_BOOT_UNIX_TIME + UINT64_C(62135596800)) * 1000000 >> 19);
    }
    if (has_cp) {
        psp2_cp_dipsw(sc->scratch + 0xe0);
    }

    memset(sc->nvs, 0xff, sizeof(sc->nvs));
    if (nvs_path) {
        g_autoptr(GError) error = NULL;

        if (!g_file_get_contents(nvs_path, &contents, &length, &error)) {
            error_report("psp2.syscon: cannot read NVS image '%s': %s",
                         nvs_path, error->message);
            exit(EXIT_FAILURE);
        }
        if (length != 0x400 && length != sizeof(sc->nvs)) {
            error_report("psp2.syscon: NVS image '%s' is %zu bytes; expected 0x400 or 0xb60",
                         nvs_path, length);
            exit(EXIT_FAILURE);
        }
        memcpy(sc->nvs, contents, length);
    }
    if (touch) {
        psp2_syscon_parse_touch(sc, touch);
    }
    if (input) {
        psp2_syscon_parse_input(sc, input);
    }
    psp2_syscon_live = sc;
    qemu_input_handler_activate(qemu_input_handler_register(NULL, &psp2_syscon_key_handler));
    qemu_input_handler_activate(qemu_input_handler_register(NULL,
                                                            &psp2_syscon_pointer_handler));
    gpio->slave = sc;
    gpio->output_changed = psp2_syscon_gpio_changed;
    vmstate_register(NULL, 0, &vmstate_psp2_syscon, sc);
}

/* --------------------------------------------------------------------------------------
 * Pervasive (0xE3100000..0xE310FFFF, from the wiki page of the same name): the SoC's clock,
 * reset and gate registers, in 4 KB blocks - Misc, Reset, Gate, BaseClk, Vid, UartClkgen,
 * Mailbox, Tas. Drivers program a clock or ungate a device and read the register back, and
 * SceLowio's idle loop lowers the ARM clock multiplier (BaseClk +0x00) and divisor (+0x04)
 * before every WFI and restores what it read afterwards, so the registers must remember what
 * was written. The only ones with fixed contents are the read-only revision at Misc +0x00,
 * the word at Misc +0x04, whose bit 1 would mean a defective L2 cache, and the chip's voltage
 * IDs in Vid (+0x4000), which start out as the wiki's example chip's (psp2_pervasive_vid).
 *
 * Names and extents are the wiki's Memory Mapping table: Misc +0x0000, ResetReg +0x1000,
 * Gate +0x2000, BaseClk +0x3000, Vid +0x4000, MailboxReg +0x6000, Tas0..Tas7 +0x8000..+0xF000.
 * The eight test-and-set blocks are never touched over a boot, so they stay plain storage.
 *
 * The Mailbox block, +0x6000, is the ARM side of the Venezia RPC: +0x110 + slot*4 is the doorbell the ARM writes 0x12345678 to,
 * +0x010 + slot*4 is the reply status it reads and writes back to clear, and slot n raises
 * INTID 0x50 + n. Storing the words is enough for the ARM half - SceCodecEngineWrapper rings
 * the doorbell exactly once per boot - but nothing wakes the MPEs to answer it yet, so no
 * media decode runs. SceAvcodec's module_start itself returns (uart.log: "Starting...  OK").
 * See the plan.
 */
#define PSP2_PERVASIVE_BASE     0xE3100000
#define PSP2_PERVASIVE_SIZE     0x10000
#define PSP2_PERVASIVE_VID      0x4000

/*
 * ScePervasiveVid: the voltage ID of each core rail at each clock level, which differs from
 * chip to chip; a rail is set to 1.38 V less the ID in 10 mV steps. These are the example
 * chip's on the wiki's Pervasive page. ScePower reads them once at start-up, and Linux's
 * CPU frequency driver takes the VDDA words (+0x04 to +0x14) for its operating points; a
 * zero would disable them.
 */
static const struct {
    uint16_t offset;
    uint8_t vid;
} psp2_pervasive_vid[] = {
    { 0x04, 0x1f }, { 0x08, 0x27 }, { 0x0c, 0x2f }, { 0x10, 0x31 }, { 0x14, 0x31 },  /* VDDA */
    { 0x40, 0x1d }, { 0x44, 0x22 }, { 0x48, 0x2e }, { 0x4c, 0x25 },                  /* VDDG */
    { 0x60, 0x1d }, { 0x64, 0x27 }, { 0x68, 0x2e }, { 0x6c, 0x30 },
    { 0xa4, 0x1e }, { 0xa8, 0x27 }, { 0xac, 0x2e },                                  /* bus */
};
#define PSP2_PERVASIVE2_BASE    0xE3110000
#define PSP2_PERVASIVE2_SIZE    0x1000
/*
 * ScePervasive2Reg +0x300..+0x400 sets up Venezia's memory windows. 0x81000980
 * writes +0x300..+0x310, +0x380, +0x390..+0x3BC and +0x400
 * before releasing the cluster - the words the wiki's restart snippet touches, and
 * readable per SKGleba's hardware notes. Two groups have a meaning the firmware pins
 * down and move a window (psp2-venezia.c, VNZ_PUBLIC_BASE); the rest are stored.
 * Reset values are not modelled: nothing reads these, and every one is written
 * before the MPEs run.
 */
#define PSP2_VNZWIN_BASE        0x300
#define PSP2_VNZWIN_WORDS       ((0x400 - PSP2_VNZWIN_BASE) / 4 + 1)
#define PSP2_VNZWIN_PHYS        0x390   /* 4 x 32 MB at Venezia 0xF0000000 */
#define PSP2_VNZWIN_PUBLIC      0x3A0   /* 4 x 128 MB at Venezia 0xC0000000 */
#define PSP2_USB_PORTS          3
#define PSP2_USB_MODE           0x0084
#define PSP2_USB_POWER          0x017c
#define PSP2_USB_RESET          0x1090
#define PSP2_USB_GATE           0x2090
#define PSP2_USB_PHY_READY      0x0f30
#define PSP2_USB_PHY_IRQ        0x0f34
#define PSP2_USB_VBUS_STATE     0x0f50
#define PSP2_USB_VBUS_IRQ       0x0f54
#define PSP2_MSIF_RESET          0x10b0
#define PSP2_MSIF_GATE           0x20b0
#define PSP2_MSIF_DEVNULL_GATE   0x2178
/* Kermit 1.0 ES4 development kit. Bit 31 denotes the non-devkit part;
 * SKBL clears the extra-DRAM DIP switch when that bit is set. */
#define PSP2_PERVASIVE_REVISION 0x00000042

/* Mailbox block: reply status at +0x6010 + slot*4, doorbell at +0x6110 + slot*4. */
#define PSP2_MAILBOX_STATUS             0x6010
#define PSP2_MAILBOX_DOORBELL           0x6110
#define PSP2_MAILBOX_SLOTS              16
/*
 * The VIP's words, just past Venezia's:
 * - +0x6050 + n*4 is PU-to-ARM status n, raising INTID 0x38 + n
 *   (SceVipMailbox0/1); the ARM handler reads it and writes it back to clear
 *   (vnz_wrapper 0x8100ac44). Both PUs post their bitmask to +0x6054.
 * - +0x6154 rings PU0 and +0x6150 PU1, as interrupt channel 1; the PU handler
 *   (0x8048fe / 0x8251b4) reads the word and writes it back to acknowledge.
 */
#define PSP2_VIP_MAILBOX_STATUS         0x6050
#define PSP2_VIP_MAILBOX_DOORBELL       0x6150
#define PSP2_IRQ_VIP_MAILBOX0           0x38

typedef struct Psp2Pervasive {
    MemoryRegion iomem;
    MemoryRegion iomem2;
    MemoryRegion baseclk;
    uint32_t revision;
    uint32_t regs[PSP2_PERVASIVE_SIZE / 4];
    uint32_t usb_ready;
    uint32_t usb_irq_status;
    qemu_irq usb_irq[PSP2_USB_PORTS];
    uint32_t usb_vbus;
    uint32_t usb_vbus_irq_status;
    qemu_irq usb_vbus_irq[PSP2_USB_PORTS];
    uint32_t usb_cable;         /* ports with a cable supplying VBUS; configuration */
    qemu_irq mailbox_irq[PSP2_MAILBOX_SLOTS];
    qemu_irq vip_mailbox_irq[2];    /* INTID 0x38 + n, from +0x6050 + n*4 */
    bool mailbox_level;     /* the mailbox interrupt into Venezia */
    uint32_t vnzwin[PSP2_VNZWIN_WORDS];     /* ScePervasive2Reg +0x300..+0x400 */
    uint8_t vnzwin_set;     /* bit n: +0x390 + n*4 written; bit 4 + n: +0x3A0 + n*4 */
    bool msif_present;
} Psp2Pervasive;

/* There is one pervasive block in a PSP2 machine.  MSIF is instantiated by
 * the board after this block, so retain its input state here rather than
 * inventing a second, unrelated register model in psp2-msif.c. */
static Psp2Pervasive *psp2_pervasive;

/*
 * Firmware contract: lowio selects host/device
 * through Misc+0x84+port*4, enables gate mask 9/10, then releases the same
 * reset mask. Both modes require bit 3. Misc+0x17c contains a two-bit power
 * field per port, cleared before initialization and set to 2 on shutdown.
 *
 * Model assumption: a powered PHY becomes ready synchronously once its
 * selected clocks/resets permit operation. No analog settling time is known.
 * A rising ready bit latches F34 and raises its dedicated interrupt until
 * firmware acknowledges it. This models PHY startup, not cable attachment
 * or USB controller transactions.
 */
static void psp2_usb_phy_update(Psp2Pervasive *p)
{
    uint32_t ready = 0;

    for (unsigned port = 0; port < PSP2_USB_PORTS; port++) {
        uint32_t mode = p->regs[(PSP2_USB_MODE + port * 4) / 4] & 1;
        uint32_t mask = 8 | (mode ? 2 : 1);
        uint32_t gate = p->regs[(PSP2_USB_GATE + port * 4) / 4];
        uint32_t reset = p->regs[(PSP2_USB_RESET + port * 4) / 4];
        uint32_t power = (p->regs[PSP2_USB_POWER / 4] >> (port * 2)) & 3;
        bool active = !power && mode && (gate & mask) == mask &&
                      !(reset & mask);

        if (!power && (gate & mask) == mask && !(reset & mask)) {
            ready |= 1u << port;
        }
        if (port != 0) {
            psp2_udc_set_reset(port, !active);
        }
    }
    p->usb_irq_status |= ready & ~p->usb_ready;
    p->usb_ready = ready;
    for (unsigned port = 0; port < PSP2_USB_PORTS; port++) {
        qemu_set_irq(p->usb_irq[port], (p->usb_irq_status >> port) & 1);
        qemu_set_irq(p->usb_vbus_irq[port],
                     ((p->usb_vbus_irq_status >> (port * 4)) & 3) != 0);
    }
}

static DeviceState *psp2_venezia_dev;
static DeviceState *psp2_vip_dev;

static bool psp2_vnzwin_reg(hwaddr addr)
{
    return (addr >= 0x300 && addr <= 0x310) || addr == 0x380 ||
           (addr >= 0x390 && addr <= 0x3bc) || addr == 0x400;
}

/* Point Venezia's programmable windows where the registers say. */
static void psp2_vnzwin_apply(Psp2Pervasive *p)
{
    if (!psp2_venezia_dev) {
        return;
    }
    for (unsigned n = 0; n < 4; n++) {
        psp2_venezia_set_window(psp2_venezia_dev, false, n,
                                p->vnzwin_set & (1u << n),
                                p->vnzwin[(PSP2_VNZWIN_PHYS - PSP2_VNZWIN_BASE) / 4 + n]);
        psp2_venezia_set_window(psp2_venezia_dev, true, n,
                                p->vnzwin_set & (0x10u << n),
                                p->vnzwin[(PSP2_VNZWIN_PUBLIC - PSP2_VNZWIN_BASE) / 4 + n]);
    }
}

static void psp2_vnzwin_reset(void *opaque)
{
    Psp2Pervasive *p = opaque;

    memset(p->vnzwin, 0, sizeof(p->vnzwin));
    p->vnzwin_set = 0;
    psp2_vnzwin_apply(p);
}

static uint64_t psp2_pervasive2_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2Pervasive *p = opaque;

    if (psp2_vnzwin_reg(addr)) {
        return p->vnzwin[(addr - PSP2_VNZWIN_BASE) / 4];
    }
    switch (addr) {
    case PSP2_USB_PHY_READY:
        return p->usb_ready;
    case PSP2_USB_PHY_IRQ:
        return p->usb_irq_status;
    case PSP2_USB_VBUS_STATE:
        return p->usb_vbus;
    case PSP2_USB_VBUS_IRQ:
        return p->usb_vbus_irq_status;
    case 0x0f40:
        /* ScePervasiveRemovableMemoryGetCardInsertState reads this GPIO-like
         * input.  It is high while a physical MSIF card is installed. */
        return p->msif_present;
    default:
        /* Preserve the previous unimplemented behavior for unrelated words,
         * including the disconnected VBUS and absent memory card inputs.
         */
        qemu_log_mask(LOG_UNIMP, "psp2.pervasive2: unimplemented read @0x%03"
                      HWADDR_PRIx "\n", addr);
        return 0;
    }
}

/*
 * Whether DSI head @head has its clocks: the gate (+0x2080 + 4 * head) on in all four bits,
 * the reset (+0x1080 + 4 * head) released in all three, and the BaseClk PLL (+0x3180 -
 * 0x80 * head) neither held in reset (+0x04) nor with its output held (+0x08), as SceDsi's
 * bring-up leaves them and its head teardown undoes.
 * The PLL's dividers are not checked.
 */
bool psp2_pervasive_dsi_clocked(int head)
{
    Psp2Pervasive *p = psp2_pervasive;
    uint32_t pll = 0x3180 - 0x80 * head;

    return p && (p->regs[(0x2080 + 4 * head) / 4] & 0xf) == 0xf &&
           !(p->regs[(0x1080 + 4 * head) / 4] & 7) &&
           !qatomic_read(&p->regs[(pll + 0x04) / 4]) &&
           !qatomic_read(&p->regs[(pll + 0x08) / 4]);
}

#define PSP2_PERVASIVE_CSI_RESET  0x1070
#define PSP2_PERVASIVE_CSI_GATE   0x2070


#define PSP2_PERVASIVE_SRCMIX_RESET 0x10e0
#define PSP2_PERVASIVE_SRCMIX_GATE  0x20e0

bool psp2_pervasive_srcmix_clocked(unsigned unit)
{
    Psp2Pervasive *pervasive = psp2_pervasive;

    return unit < 3 && pervasive &&
        (pervasive->regs[(PSP2_PERVASIVE_SRCMIX_GATE + 4 * unit) / 4] & 1) &&
        !(pervasive->regs[(PSP2_PERVASIVE_SRCMIX_RESET + 4 * unit) / 4] & 1);
}

static void psp2_pervasive_audio_reset(void *opaque)
{
    Psp2Pervasive *pervasive = opaque;

    for (unsigned unit = 0; unit < 3; unit++) {
        pervasive->regs[(PSP2_PERVASIVE_SRCMIX_RESET + 4 * unit) / 4] = 0;
        pervasive->regs[(PSP2_PERVASIVE_SRCMIX_GATE + 4 * unit) / 4] = 0;
    }
    psp2_dmac_audio_clock_changed();
}

bool psp2_pervasive_csi_in_reset(unsigned port)
{
    Psp2Pervasive *pervasive = psp2_pervasive;

    return port >= 2 || !pervasive ||
           (pervasive->regs[(PSP2_PERVASIVE_CSI_RESET + 4 * port) / 4] & 1);
}

bool psp2_pervasive_csi_clocked(unsigned port)
{
    return !psp2_pervasive_csi_in_reset(port) &&
           (psp2_pervasive->regs[(PSP2_PERVASIVE_CSI_GATE + 4 * port) / 4] & 1);
}

static void psp2_pervasive_camera_reset(void *opaque)
{
    Psp2Pervasive *pervasive = opaque;

    for (unsigned port = 0; port < 2; port++) {
        pervasive->regs[(PSP2_PERVASIVE_CSI_RESET + 4 * port) / 4] = 0;
        pervasive->regs[(PSP2_PERVASIVE_CSI_GATE + 4 * port) / 4] = 0;
    }
}

void psp2_io_set_msif_present(bool present)
{
    if (psp2_pervasive) {
        psp2_pervasive->msif_present = present;
    }
}

/*
 * A USB cable supplies VBUS: +0xf50 bit n follows it, and udcd's VBUS handler
 * (udcd.skprx 0x81006870) takes +0xf54 bit 4n as an insertion and bit 4n + 1
 * as a removal.  A cable present from power-on stays set through reset
 * without a latch; udcd's activation then finds VBUS and starts the port.
 */
void psp2_io_set_usb_cable(unsigned port, bool present)
{
    Psp2Pervasive *p = psp2_pervasive;

    if (!p || port >= PSP2_USB_PORTS || !!(p->usb_cable & (1u << port)) == present) {
        return;
    }
    p->usb_cable ^= 1u << port;
    p->usb_vbus = p->usb_cable;
    p->usb_vbus_irq_status |= 1u << (port * 4 + !present);
    psp2_usb_phy_update(p);
    if (port == 2 && psp2_gpio0) {
        psp2_gpio0_usb2_cable = present;
        psp2_gpio_input_event_all_gates(psp2_gpio0, PSP2_GPIO0_USB2_PRESENT, present);
        psp2_gpio_input_event_all_gates(psp2_gpio0, PSP2_GPIO0_USB2_ATTACH_N, !present);
    }
}

static void psp2_pervasive2_write(void *opaque, hwaddr addr,
                                  uint64_t value, unsigned size)
{
    Psp2Pervasive *p = opaque;

    if (psp2_vnzwin_reg(addr)) {
        p->vnzwin[(addr - PSP2_VNZWIN_BASE) / 4] = value;
        if (addr >= PSP2_VNZWIN_PHYS && addr < PSP2_VNZWIN_PHYS + 16) {
            p->vnzwin_set |= 1u << ((addr - PSP2_VNZWIN_PHYS) / 4);
        } else if (addr >= PSP2_VNZWIN_PUBLIC && addr < PSP2_VNZWIN_PUBLIC + 16) {
            p->vnzwin_set |= 0x10u << ((addr - PSP2_VNZWIN_PUBLIC) / 4);
        }
        psp2_vnzwin_apply(p);
        return;
    }
    if (addr == PSP2_USB_PHY_IRQ) {
        p->usb_irq_status &= ~(uint32_t)value;
        psp2_usb_phy_update(p);
    } else if (addr == PSP2_USB_VBUS_IRQ) {
        p->usb_vbus_irq_status &= ~(uint32_t)value;
        psp2_usb_phy_update(p);
    } else if (addr != PSP2_USB_PHY_READY) {
        qemu_log_mask(LOG_UNIMP, "psp2.pervasive2: unimplemented write @0x%03"
                      HWADDR_PRIx " = 0x%08" PRIx64 "\n", addr, value);
    }
}

static const MemoryRegionOps psp2_pervasive2_ops = {
    .read = psp2_pervasive2_read,
    .write = psp2_pervasive2_write,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static void psp2_usb_phy_reset(void *opaque)
{
    Psp2Pervasive *p = opaque;

    /* Restore the register backing's cold zero state; gates off => not ready. */
    for (unsigned port = 0; port < PSP2_USB_PORTS; port++) {
        p->regs[(PSP2_USB_MODE + port * 4) / 4] = 0;
        p->regs[(PSP2_USB_RESET + port * 4) / 4] = 0;
        p->regs[(PSP2_USB_GATE + port * 4) / 4] = 0;
    }
    p->regs[PSP2_USB_POWER / 4] = 0;
    p->usb_ready = 0;
    p->usb_irq_status = 0;
    p->usb_vbus = p->usb_cable;
    p->usb_vbus_irq_status = 0;
    psp2_usb_phy_update(p);
    psp2_msif_set_enabled(false);
    psp2_msif_set_devnull_enabled(false);
}

static void psp2_msif_pervasive_update(Psp2Pervasive *p)
{
    bool enabled = (p->regs[PSP2_MSIF_GATE / 4] & 1) &&
                   !(p->regs[PSP2_MSIF_RESET / 4] & 1);

    psp2_msif_set_enabled(enabled);
}

static void psp2_msif_devnull_pervasive_update(Psp2Pervasive *p)
{
    psp2_msif_set_devnull_enabled(
        (p->regs[PSP2_MSIF_DEVNULL_GATE / 4] & 0x10) != 0);
}

/*
 * ScePervasiveReset +0x10 bit 0 holds the GPU in reset (wiki Pervasive; the
 * kernel asserts it right before the standby power-off).  A register access
 * to a block held in reset hangs the bus on the hardware.
 */
/*
 * The GPU domain as the secure world leaves it.  SMC 0x110(0, 0) (SceGpuEs4's
 * suspend callback) asserts reset +0x1010, gates +0x2010 and sets misc +0x34 = 1;
 * 0x110(0, 1) clears +0x34 and releases the reset (traced with
 * PSP2_PERVASIVE_TRACE, writes marked S).  Either state hangs an SGX access.
 */
bool psp2_gpu_in_reset(void)
{
    return psp2_pervasive &&
           ((psp2_pervasive->regs[0x1010 / 4] & 1) || (psp2_pervasive->regs[0x34 / 4] & 1));
}

static uint64_t psp2_pervasive_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2Pervasive *p = opaque;


    switch (addr) {
    case 0x0000: return p->revision;
    case 0x0004: return 0;
    default:     return p->regs[addr / 4];
    }
}

/*
 * ScePervasiveReset + 0x30 gates Venezia: ScePervasiveForDriver_A7E64C6F
 * sets bit 0 of it to release the cluster, which is the
 * kick SceCodecEngineWrapper gives before waiting for the firmware's 8.
 */
#define PSP2_PERVASIVE_RESET_VENEZIA    0x1030
/* +0x34 is the VIP's: ScePervasiveForDriver_E2D8F6C3 clears bit 0 to release it. */
#define PSP2_PERVASIVE_RESET_VIP        0x1034


void psp2_io_set_venezia(DeviceState *dev)
{
    psp2_venezia_dev = dev;
}

void psp2_io_set_vip(DeviceState *dev)
{
    psp2_vip_dev = dev;
}

/*
 * The mailbox interrupt into Venezia is asserted while a doorbell word its MeP
 * driver serves is set: +0x110..+0x130, the eight slots it walks and the word it
 * checks first (see psp2_venezia_mailbox_irq()). A word the MeP side never reads
 * would hold the line asserted forever, so slots 9..15 are stored but do not
 * drive it.
 */
#define PSP2_MAILBOX_MEP_WORDS  9

static void psp2_mailbox_update(Psp2Pervasive *p)
{
    bool level = false;

    for (unsigned i = 0; i < PSP2_MAILBOX_MEP_WORDS; i++) {
        level |= p->regs[(PSP2_MAILBOX_DOORBELL + i * 4) / 4] != 0;
    }
    if (level != p->mailbox_level && psp2_venezia_dev) {
        p->mailbox_level = level;
        psp2_venezia_mailbox_irq(psp2_venezia_dev, level);
    }
}

static void psp2_pervasive_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2Pervasive *p = opaque;
    uint32_t previous = p->regs[addr / 4];

    trace_psp2_pervasive_write(addr, value, previous, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));

    /*
     * Sony's secure ARM firmware writes bit 0 to +0x54/+0x58/+0x5c/+0x60,
     * waits for it to clear, then acknowledges +0xc0 bits 1/2/3/4 respectively.
     * In particular, the +0x58 poll blocks CPU2 while Pamgr waits to migrate
     * its startup thread to CPU1.
     * Complete these observed commands synchronously; physical operation
     * details and latency are not known. They are not ARM core resets.
     */
    if (addr >= 0x0054 && addr <= 0x0060 && !(addr & 3)) {
        unsigned done_bit = (addr - 0x0050) / 4;

        p->regs[addr / 4] = 0;
        if (value & 1) {
            p->regs[0x00c0 / 4] |= 1u << done_bit;
        }
        return;
    }
    if (addr == 0x00c0) {
        /* Completion status is acknowledged by writing its asserted bit. */
        p->regs[addr / 4] &= ~(uint32_t)value;
        return;
    }

    if (addr == PSP2_VIP_MAILBOX_STATUS || addr == PSP2_VIP_MAILBOX_STATUS + 4) {
        unsigned n = (addr - PSP2_VIP_MAILBOX_STATUS) / 4;

        if (current_cpu) {
            p->regs[addr / 4] &= ~(uint32_t)value;
        } else {
            p->regs[addr / 4] |= (uint32_t)value;
        }
        if (psp2_vip_dev) {
            psp2_vip_trace(psp2_vip_dev, current_cpu ? "reply-ack" : "reply", n, value);
        }
        qemu_set_irq(p->vip_mailbox_irq[n], p->regs[addr / 4] != 0);
        return;
    }
    if (addr == PSP2_VIP_MAILBOX_DOORBELL || addr == PSP2_VIP_MAILBOX_DOORBELL + 4) {
        unsigned pu = addr == PSP2_VIP_MAILBOX_DOORBELL ? 1 : 0;

        if (current_cpu) {
            p->regs[addr / 4] |= (uint32_t)value;
        } else {
            p->regs[addr / 4] &= ~(uint32_t)value;
        }
        if (psp2_vip_dev) {
            psp2_vip_trace(psp2_vip_dev, current_cpu ? "doorbell" : "doorbell-ack", pu, value);
            psp2_vip_mailbox_irq(psp2_vip_dev, pu, p->regs[addr / 4] != 0);
        }
        return;
    }
    /* The mailbox words have their own write semantics; nothing plain-stores them. */
    if (addr >= PSP2_MAILBOX_STATUS
        && addr < PSP2_MAILBOX_STATUS + PSP2_MAILBOX_SLOTS * 4) {
        unsigned slot = (addr - PSP2_MAILBOX_STATUS) / 4;


        /*
         * The reply register is dual ported. Venezia posts a completion into
         * it, which raises INTID 0x50 + slot; the ARM handler reads it back and
         * writes the same value to clear.
         * Which side we are is decidable here: an MPE reaches this through the
         * Venezia address space from its own thread, with no current_cpu.
         */
        if (current_cpu) {
            p->regs[addr / 4] &= ~(uint32_t)value;
        } else {
            /*
             * The Venezia firmware posts its completion exactly here. Its
             * notify routine at 0x00811522 is
             *     sll3 r1,2; movh r12,0xe310; or3 r12,0x6010;
             *     add3 r0,r12,r1; sw [r0],r2
             * i.e. a store to 0xE3106010 + slot*4, which is the register the
             * ARM handler reads and writes back. A sibling of it stores to the
             * SPRAM mirror at 0xF1840000 instead; both hang off a jmp_rm
             * dispatch. Our boot only ever takes the SPRAM one, so this branch
             * does not fire yet - the firmware never gets that far.
             */
            p->regs[addr / 4] |= (uint32_t)value;
        }
        qemu_set_irq(p->mailbox_irq[slot], p->regs[addr / 4] != 0);
        return;
    }
    if (addr >= PSP2_MAILBOX_DOORBELL
        && addr < PSP2_MAILBOX_DOORBELL + PSP2_MAILBOX_SLOTS * 4) {
        if (current_cpu) {
            /* The ARM rings a slot by writing its magic word (0x81001e6c). */
            p->regs[addr / 4] = value;
        } else {
            /*
             * The MeP driver acknowledges a slot by writing back the word it read
             * and reading it again (0x0084bc3c): write-one-to-clear.
             */
            p->regs[addr / 4] &= ~(uint32_t)value;
        }
        psp2_mailbox_update(p);
        return;
    }
    if (addr >= 0x0008) {
        const bool gpu_was_in_reset = psp2_gpu_in_reset();

        p->regs[addr / 4] = value;
        if (!gpu_was_in_reset && psp2_gpu_in_reset()) {
            psp2_sgx_domain_reset();
        }
    }
    if (addr == PSP2_USB_POWER ||
        (addr >= PSP2_USB_MODE && addr < PSP2_USB_MODE + PSP2_USB_PORTS * 4) ||
        (addr >= PSP2_USB_RESET && addr < PSP2_USB_RESET + PSP2_USB_PORTS * 4) ||
        (addr >= PSP2_USB_GATE && addr < PSP2_USB_GATE + PSP2_USB_PORTS * 4)) {
        psp2_usb_phy_update(p);
    }
    if (addr == PSP2_MSIF_RESET || addr == PSP2_MSIF_GATE) {
        psp2_msif_pervasive_update(p);
    }
    if (((addr >= PSP2_PERVASIVE_SRCMIX_RESET &&
          addr < PSP2_PERVASIVE_SRCMIX_RESET + 12) ||
         (addr >= PSP2_PERVASIVE_SRCMIX_GATE &&
          addr < PSP2_PERVASIVE_SRCMIX_GATE + 12)) &&
        ((previous ^ value) & 1)) {
        unsigned unit = ((addr & 0xfff) - 0xe0) / 4;

        psp2_dmac_audio_clock_changed();
        trace_psp2_srcmix_domain(unit,
            p->regs[(PSP2_PERVASIVE_SRCMIX_GATE + 4 * unit) / 4] & 1,
            p->regs[(PSP2_PERVASIVE_SRCMIX_RESET + 4 * unit) / 4] & 1,
            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    }
    if (addr == PSP2_MSIF_DEVNULL_GATE) {
        psp2_msif_devnull_pervasive_update(p);
    }
    if ((addr == PSP2_PERVASIVE_CSI_RESET ||
         addr == PSP2_PERVASIVE_CSI_RESET + 4) && (value & 1)) {
        psp2_camera_domain_reset((addr - PSP2_PERVASIVE_CSI_RESET) / 4);
    }
    if (addr == PSP2_PERVASIVE_RESET_VENEZIA && psp2_venezia_dev) {
        /*
         * ScePervasiveForDriver_A7E64C6F clears bit 0 to release the cluster -
         * 0x81000464 is *reg &= ~bits.  Bit 0 set is
         * therefore reset asserted.  The base is confirmed at runtime:
         * 0x8100b094 reads 0x2802c000, and gva2gpa maps +0x30 to 0xE3101030.
         */
        psp2_venezia_set_reset(psp2_venezia_dev, (value & 1) != 0);
    }
    if (addr == PSP2_PERVASIVE_RESET_VIP && psp2_vip_dev) {
        psp2_vip_set_reset(psp2_vip_dev, (value & 1) != 0);
    }
}

static const MemoryRegionOps psp2_pervasive_ops = {
    .read = psp2_pervasive_read,
    .write = psp2_pervasive_write,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

/*
 * ScePervasiveBaseClk (+0x3000) holds clock multipliers and divisors that
 * nothing here acts on, so it is plain storage. The kernel rewrites the ARM
 * multiplier and divisor on every pass of its idle loop, tens of thousands of
 * times a second while a vCPU spins through WFI, so the page is served without
 * the BQL.
 */
#define PSP2_PERVASIVE_BASECLK  0x3000

static uint64_t psp2_pervasive_baseclk_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2Pervasive *p = opaque;

    return qatomic_read(&p->regs[(PSP2_PERVASIVE_BASECLK + addr) / 4]);
}

static void psp2_pervasive_baseclk_write(void *opaque, hwaddr addr, uint64_t value,
                                         unsigned size)
{
    Psp2Pervasive *p = opaque;

    trace_psp2_pervasive_write(PSP2_PERVASIVE_BASECLK + addr, value,
                               p->regs[(PSP2_PERVASIVE_BASECLK + addr) / 4],
                               qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    qatomic_set(&p->regs[(PSP2_PERVASIVE_BASECLK + addr) / 4], value);
}

/*
 * The SGX core clock, from BaseClk +0x10's core selector (bits 31:16). The wiki's 0: 42,
 * 1: 55, 2: 83, 3: 111, 5: 166 and 7: 222 MHz are 1332 MHz / 32, 24, 16, 12, 8 and 6;
 * the unmeasured 4 and 6 are taken as /10 and /7.
 */
uint32_t psp2_pervasive_gpu_hz(void)
{
    static const uint8_t divisor[8] = { 32, 24, 16, 12, 10, 8, 7, 6 };
    Psp2Pervasive *p = psp2_pervasive;
    uint32_t selector = p ? qatomic_read(&p->regs[(PSP2_PERVASIVE_BASECLK + 0x10) / 4]) >> 16 : 3;

    return 1332000000u / divisor[MIN(selector, 7)];
}

static const MemoryRegionOps psp2_pervasive_baseclk_ops = {
    .read = psp2_pervasive_baseclk_read,
    .write = psp2_pervasive_baseclk_write,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

/* SceVeneziaMailbox00..15, registered by vnz_wrapper on INTIDs 0x50..0x5F. */
#define PSP2_IRQ_VENEZIA_MAILBOX0   0x50

static bool psp2_vnzwin_needed(void *opaque)
{
    return true;
}

static int psp2_vnzwin_post_load(void *opaque, int version_id)
{
    psp2_vnzwin_apply(opaque);
    return 0;
}

/*
 * A subsection, so snapshots taken before the windows were modelled still load.
 * Restoring one leaves Venezia's windows unprogrammed, which only matters once the
 * ARM has released the cluster.
 */
static const VMStateDescription vmstate_psp2_pervasive_vnzwin = {
    .name = "psp2.pervasive/venezia-windows",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = psp2_vnzwin_needed,
    .post_load = psp2_vnzwin_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(vnzwin, Psp2Pervasive, PSP2_VNZWIN_WORDS),
        VMSTATE_UINT8(vnzwin_set, Psp2Pervasive),
        VMSTATE_END_OF_LIST()
    }
};

static bool psp2_usb_vbus_needed(void *opaque)
{
    return true;
}

static const VMStateDescription vmstate_psp2_pervasive_usb_vbus = {
    .name = "psp2.pervasive/usb-vbus",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = psp2_usb_vbus_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(usb_vbus, Psp2Pervasive),
        VMSTATE_UINT32(usb_vbus_irq_status, Psp2Pervasive),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_psp2_pervasive = {
    .name = "psp2.pervasive",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2Pervasive, PSP2_PERVASIVE_SIZE / 4),
        VMSTATE_UINT32(usb_ready, Psp2Pervasive),
        VMSTATE_UINT32(usb_irq_status, Psp2Pervasive),
        VMSTATE_BOOL(mailbox_level, Psp2Pervasive),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_psp2_pervasive_vnzwin,
        &vmstate_psp2_pervasive_usb_vbus,
        NULL
    }
};

static void psp2_add_pervasive(MemoryRegion *sysmem, qemu_irq *pic,
                              bool sub_memory)
{
    Psp2Pervasive *p = g_new0(Psp2Pervasive, 1);
    unsigned i;
    /* udcd!0x81005b0c acknowledges F34 on these exact interrupt IDs. */
    static const unsigned usb_intid[PSP2_USB_PORTS] = { 0xbe, 0xa4, 0xaa };
    /* udcd!0x81006870 handles VBUS insert/remove from F50/F54. */
    static const unsigned usb_vbus_intid[PSP2_USB_PORTS] = { 0xbf, 0xa5, 0xab };

    psp2_pervasive = p;
    p->revision = PSP2_PERVASIVE_REVISION | (sub_memory ? 0 : 0x80000000u);

    for (i = 0; i < ARRAY_SIZE(psp2_pervasive_vid); i++) {
        p->regs[(PSP2_PERVASIVE_VID + psp2_pervasive_vid[i].offset) / 4] =
            psp2_pervasive_vid[i].vid;
    }
    for (i = 0; i < PSP2_USB_PORTS; i++) {
        p->usb_irq[i] = PSP2_IRQ(pic, usb_intid[i]);
        p->usb_vbus_irq[i] = PSP2_IRQ(pic, usb_vbus_intid[i]);
    }
    qemu_register_reset(psp2_usb_phy_reset, p);
    qemu_register_reset(psp2_vnzwin_reset, p);
    qemu_register_reset(psp2_pervasive_camera_reset, p);
    qemu_register_reset(psp2_pervasive_audio_reset, p);
    vmstate_register(NULL, 0, &vmstate_psp2_pervasive, p);

    for (i = 0; i < PSP2_MAILBOX_SLOTS; i++) {
        p->mailbox_irq[i] = PSP2_IRQ(pic, PSP2_IRQ_VENEZIA_MAILBOX0 + i);
    }
    for (i = 0; i < 2; i++) {
        p->vip_mailbox_irq[i] = PSP2_IRQ(pic, PSP2_IRQ_VIP_MAILBOX0 + i);
    }

    memory_region_init_io(&p->iomem, NULL, &psp2_pervasive_ops, p, "psp2.pervasive",
                          PSP2_PERVASIVE_SIZE);
    memory_region_add_subregion_overlap(sysmem, PSP2_PERVASIVE_BASE, &p->iomem, 1);
    memory_region_init_io(&p->baseclk, NULL, &psp2_pervasive_baseclk_ops, p,
                          "psp2.pervasive-baseclk", 0x1000);
    memory_region_enable_lockless_io(&p->baseclk);
    memory_region_set_cpu_neutral_io(&p->baseclk, true, true);
    memory_region_add_subregion_overlap(sysmem, PSP2_PERVASIVE_BASE + PSP2_PERVASIVE_BASECLK,
                                        &p->baseclk, 2);
    memory_region_init_io(&p->iomem2, NULL, &psp2_pervasive2_ops, p,
                          "psp2.pervasive2", PSP2_PERVASIVE2_SIZE);
    memory_region_add_subregion_overlap(sysmem, PSP2_PERVASIVE2_BASE,
                                       &p->iomem2, 1);
}


/* --------------------------------------------------------------------------------------
 * I2C0 and I2C1 (register map and bus inventory from the PS Vita developer wiki, "I2C
 * Registers"). SceI2c0Reg 0xE0500000 and SceI2c1Reg 0xE0510000,
 * INTID 142 and 143.
 *
 *   +0x00 write FIFO, +0x04 read FIFO, +0x10 device address, +0x14 command,
 *   +0x18 speed, +0x28 interrupt status (write to clear).
 *
 * +0x14 is a 3-bit command in bits 0..2, the direction in bit 4 (1 = device to host) and the
 * byte count in bits 8..16, and each command raises its own completion interrupt whose status
 * the driver waits for. SceLowio's ksceI2cTransferWriteRead spells
 * the sequence out:
 *
 *   +0x14 = (wlen << 8) | 2      write data phase        status 1
 *   +0x14 = 5                    repeated start          status 8
 *   +0x14 = (rlen << 8) | 0x13   read data phase         status 1
 *   +0x14 = 4                    stop                    status 4
 *
 * ksceI2cTransferWrite is the same without the middle two. Command 7, written by ksceI2cInit
 * with a zero count, resets the port and completes silently. The status value appears verbatim
 * in +0x28, which the interrupt handler reads, turns into event flag bits and writes back.
 *
 * The device address at +0x10 is the 7-bit address (the driver writes `addr >> 1`): SceClockgen,
 * which the wiki lists at 0xD2, appears there as 0x69.
 *
 * The devices hanging off the bus are a different matter: they are separate chips, none of whose
 * firmware is in the dump, so what they answer is chosen here. Only the one the boot needs is
 * modelled - the clock generator at 0xD2 on bus 0, a P1P40167 derivative whose registers
 * SceClockgen probes at 0x80..0x82. Everything else reads as an idle bus (all ones), which is
 * what an unpopulated address does.
 */
#define PSP2_I2C_BASE       0xE0500000
#define PSP2_I2C_UNITS      2
#define PSP2_I2C_FIFO       64
#define PSP2_I2C_READ       0x10        /* +0x14 bit 4: device to host */
#define PSP2_I2C_CODEC      0x1a        /* 0x34 >> 1, WM1803E/WM8962-like */
#define PSP2_I2C_CLOCKGEN   0x69        /* 0xD2 >> 1 */
/*
 * The PCH-2000 LCD's backlight on bus 1 (0xC8 >> 1), as SceLcd drives it: register 0x0e
 * switches it on (1) and off (0), register 0x05 is the level, raised in steps of 0x40.
 */
#define PSP2_I2C_BACKLIGHT  0x64
#define PSP2_CODEC_REGS     0x10000
#define PSP2_CODEC_WSEQ_STATUS 0x005d
/*
 * R0x30's MICDET_STS: with the bias up (R0x19 bit 1) and detection on (R0x30 bit 9), set while the
 * jack's plug shorts the microphone contact (plain headphones) under the threshold SceCodec sets;
 * a headset's microphone draws less (SceHpremote reads 0 as a microphone)
 */
#define PSP2_CODEC_MICDET       0x0030
#define PSP2_CODEC_MICDET_STS   0x0080
#define PSP2_CODEC_MICDET_ENA   0x0200
#define PSP2_CODEC_PWR_MGMT_1   0x0019
#define PSP2_CODEC_MICBIAS      0x0002
/* R15 reads the device ID whatever was written; a write there resets the chip */
#define PSP2_CODEC_ID       0x000f
#define PSP2_CODEC_ID_VALUE 0x6243

/* +0x14 commands, and the +0x28 status each one completes with. */
#define PSP2_I2C_CMD_DATA   2
#define PSP2_I2C_CMD_DATA2  3           /* the read phase writes 0x13 */
#define PSP2_I2C_CMD_STOP   4
#define PSP2_I2C_CMD_RSTART 5
#define PSP2_I2C_CMD_RESET  7
#define PSP2_I2C_ST_DATA    1
#define PSP2_I2C_ST_STOP    4
#define PSP2_I2C_ST_RSTART  8

typedef struct Psp2I2c {
    MemoryRegion iomem;
    int bus;
    qemu_irq irq;
    uint32_t regs[0x100 / 4];
    uint8_t tx[PSP2_I2C_FIFO];
    int tx_count;
    uint8_t rx[PSP2_I2C_FIFO];
    int rx_head, rx_count;
    uint8_t reg_index[128];         /* register pointer latched per 7-bit address */
    uint8_t clockgen[256];
    uint8_t backlight[256];         /* bus 1 on the PCH-2000 */
    uint16_t codec_index;
    uint16_t codec[PSP2_CODEC_REGS];
} Psp2I2c;

/*
 * ADV7533 DSI-to-HDMI bridge on bus 1 (the DevKit's and the PS TV's HDMI port), only with
 * the machine's hdmi property on: without a TV the DevKit's SceHdmi finds nothing and gives
 * up. The chip has no firmware; this is its
 * register behaviour as the Linux adv7511/adv7533 driver and vita-libbaremetal's hdmi.c use
 * it, with a TV always connected:
 *   - main map at 0x7A (7-bit 0x3d); the CEC/DSI map at main[0xE1], the EDID map at
 *     main[0x43] and the packet map at main[0x45] (8-bit addresses);
 *   - main 0x42 reads hot plug (bit 6) and monitor sense (bit 5, while powered up);
 *     0x9E reads the input PLL locked (bit 4), 0x3E the detected VIC (4, 720p) and 0xC8
 *     the DDC controller idle with the EDID read (2; 0, in reset, while powered down)
 *     while the bridge is powered up (0x41 bit 6 clear); Linux's adv7511 reads the EDID
 *     at once when 0xC8 is 2 and otherwise waits for EDID ready;
 *   - 0x96/0x97 are write-one-to-clear interrupts: powering up raises hot plug, monitor
 *     sense and EDID ready (0x96 bits 7, 6, 2), enabling HDCP (0xAF bit 7) raises BKSV ready
 *     (0x97 bit 6) with a BKSV of twenty ones at 0xBF..0xC3;
 *   - the EDID map holds one EDID 1.3 block with a 1280x720p60 detailed timing.
 */
#define PSP2_ADV_MAIN       0x3d
/*
 * The IDs SceHdmi accepts (hdmi.skprx 0x8100586C): main 0x00 = 0x14, CEC
 * 0x00..0x02 = 75 33 01 or 75 33 03. The DevKit's bridge reads 0x14.
 */
#define PSP2_ADV_REVISION   0x14
#define PSP2_ADV_CEC_ID0    0x75
#define PSP2_ADV_CEC_ID1    0x33
#define PSP2_ADV_CEC_ID2    0x01

enum { PSP2_ADV_MAP_MAIN, PSP2_ADV_MAP_CEC, PSP2_ADV_MAP_EDID, PSP2_ADV_MAP_PACKET,
       PSP2_ADV_MAPS };

static const uint8_t psp2_adv_edid[128] = {
    0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x45, 0xb5, 0x33, 0x75,
    0x00, 0x00, 0x00, 0x00, 0x01, 0x24, 0x01, 0x03, 0x80, 0x10, 0x09, 0x78,
    0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x1d, 0x00, 0x72, 0x51, 0xd0,
    0x1e, 0x20, 0x6e, 0x28, 0x55, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1e,
    0x00, 0x00, 0x00, 0xfc, 0x00, 0x51, 0x45, 0x4d, 0x55, 0x20, 0x48, 0x44,
    0x4d, 0x49, 0x0a, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18,
};

typedef struct Psp2Adv7533 {
    bool present;
    bool int_pending;
    uint8_t map[PSP2_ADV_MAPS][256];
    Psp2Gpio *gpio;                     /* INT on GPIO0 port 13 (SceHdmiIntr) */
} Psp2Adv7533;

#define PSP2_ADV_INT_PORT   13

static Psp2Adv7533 psp2_adv;
bool psp2_hdmi_connected;
bool psp2_headset_mic;

/*
 * The INT pin: any interrupt in 0x96/0x97 that 0x94/0x95 enable. SceHdmi takes it on
 * GPIO0 port 13 and reads and clears 0x96/0x97 in its handler; an edge is sent when the
 * pin becomes active.
 */
static void psp2_adv_update_int(void)
{
    const uint8_t *m = psp2_adv.map[PSP2_ADV_MAP_MAIN];
    bool pending = (m[0x96] & m[0x94]) || (m[0x97] & m[0x95]);

    if (pending && !psp2_adv.int_pending && psp2_adv.gpio) {
        psp2_gpio_input_event_all_gates(psp2_adv.gpio, PSP2_ADV_INT_PORT, false);
    }
    psp2_adv.int_pending = pending;
}

bool psp2_hdmi_visible(void)
{
    return psp2_adv.present && !(psp2_adv.map[PSP2_ADV_MAP_MAIN][0x41] & 0x40);
}

static void psp2_adv_init(void)
{
    uint8_t *m = psp2_adv.map[PSP2_ADV_MAP_MAIN];

    psp2_adv.present = psp2_hdmi_connected;
    m[0x00] = PSP2_ADV_REVISION;
    m[0x41] = 0x50;                     /* powered down */
    m[0x43] = 0x7e;                     /* EDID map */
    m[0x45] = 0x70;                     /* packet map */
    m[0xe1] = 0x78;                     /* CEC map, reset value */
    m[0xf5] = 0x75;                     /* chip id: ADV7533 */
    m[0xf6] = 0x33;
    psp2_adv.map[PSP2_ADV_MAP_CEC][0x00] = PSP2_ADV_CEC_ID0;
    psp2_adv.map[PSP2_ADV_MAP_CEC][0x01] = PSP2_ADV_CEC_ID1;
    psp2_adv.map[PSP2_ADV_MAP_CEC][0x02] = PSP2_ADV_CEC_ID2;
    memcpy(psp2_adv.map[PSP2_ADV_MAP_EDID], psp2_adv_edid, sizeof(psp2_adv_edid));
}

/* Which map answers at the 7-bit address, or -1. */
static int psp2_adv_map(uint8_t addr)
{
    const uint8_t *m = psp2_adv.map[PSP2_ADV_MAP_MAIN];

    if (!psp2_adv.present) {
        return -1;
    }
    if (addr == PSP2_ADV_MAIN) {
        return PSP2_ADV_MAP_MAIN;
    }
    if (addr == m[0xe1] >> 1) {
        return PSP2_ADV_MAP_CEC;
    }
    if (addr == m[0x43] >> 1) {
        return PSP2_ADV_MAP_EDID;
    }
    if (addr == m[0x45] >> 1) {
        return PSP2_ADV_MAP_PACKET;
    }
    return -1;
}

static bool psp2_adv_powered(void)
{
    return !(psp2_adv.map[PSP2_ADV_MAP_MAIN][0x41] & 0x40);
}

static uint8_t psp2_adv_read(int map, uint8_t reg)
{
    uint8_t v = psp2_adv.map[map][reg];

    if (map == PSP2_ADV_MAP_MAIN) {
        switch (reg) {
        case 0x42:
            v = (v & ~0x60) | 0x40 | (psp2_adv_powered() ? 0x20 : 0);
            break;
        case 0x9e:
            v = (v & ~0x10) | (psp2_adv_powered() ? 0x10 : 0);
            break;
        case 0x3e:
            v = psp2_adv_powered() ? 4 << 2 : 0;
            break;
        case 0xc8:
            v = psp2_adv_powered() ? 2 : 0;
            break;
        }
    }
    return v;
}

static void psp2_adv_write(int map, uint8_t reg, uint8_t v)
{
    uint8_t *m = psp2_adv.map[PSP2_ADV_MAP_MAIN];

    if (map != PSP2_ADV_MAP_MAIN) {
        if (map != PSP2_ADV_MAP_EDID) {
            psp2_adv.map[map][reg] = v;
        }
        return;
    }
    switch (reg) {
    case 0x00: case 0xf5: case 0xf6:    /* read-only ids */
        return;
    case 0x96: case 0x97:               /* interrupts: write one to clear */
        m[reg] &= ~v;
        psp2_adv_update_int();
        return;
    case 0x94: case 0x95:               /* interrupt enables */
        m[reg] = v;
        psp2_adv_update_int();
        return;
    case 0x41:
        m[reg] = v;
        if (psp2_adv_powered()) {
            m[0x96] |= 0x80 | 0x40 | 0x04;
            psp2_adv_update_int();
        }
        return;
    case 0xc9:                          /* bit 4: read the EDID again */
        m[reg] = v;
        if ((v & 0x10) && psp2_adv_powered()) {
            m[0x96] |= 0x04;            /* EDID ready */
            psp2_adv_update_int();
        }
        return;
    case 0xaf:
        m[reg] = v;
        if (v & 0x80) {
            static const uint8_t bksv[5] = { 0xff, 0xff, 0x0f, 0x00, 0x00 };

            memcpy(&m[0xbf], bksv, sizeof(bksv));
            m[0x97] |= 0x40;
            psp2_adv_update_int();
        }
        return;
    default:
        m[reg] = v;
        return;
    }
}

/* The register file of the device at `addr`, or NULL if nothing is there. */
static uint8_t *psp2_i2c_device(Psp2I2c *b, uint8_t addr)
{
    if (b->bus == 0 && addr == PSP2_I2C_CLOCKGEN) {
        return b->clockgen;
    }
    if (b->bus == 1 && addr == PSP2_I2C_BACKLIGHT && psp2_lcd_model()) {
        return b->backlight;
    }
    qemu_log_mask(LOG_UNIMP, "psp2.i2c%d: no device at address 0x%02x\n", b->bus, addr);
    return NULL;
}

/*
 * The WM1803E uses the WM8962-style two-byte register address and two-byte,
 * big-endian value protocol.  Register 0x5d is the write-sequencer status;
 * bit 0 is hardware-owned and clears when a sequence finishes.  Audio only
 * polls for completion, so sequences complete immediately in this functional
 * model while the ordinary register file remains stateful.  PSP2_CODEC_TRACE
 * prints each register write with the guest time.
 */
static uint16_t psp2_codec_micdet(Psp2I2c *b)
{
    if ((b->codec[PSP2_CODEC_PWR_MGMT_1] & PSP2_CODEC_MICBIAS) &&
        (b->codec[PSP2_CODEC_MICDET] & PSP2_CODEC_MICDET_ENA) &&
        psp2_syscon_headphone_plugged() && !psp2_headset_mic) {
        return PSP2_CODEC_MICDET_STS;
    }
    return 0;
}

static void psp2_i2c_codec_data(Psp2I2c *b, uint32_t cmd, uint32_t n)
{
    uint32_t i;

    if (cmd & PSP2_I2C_READ) {
        b->rx_head = b->rx_count = 0;
        for (i = 0; i < n; i++) {
            uint16_t reg = b->codec_index + i / 2;
            uint16_t value = reg == PSP2_CODEC_ID ? PSP2_CODEC_ID_VALUE : b->codec[reg];

            if (reg == PSP2_CODEC_MICDET) {
                value = (value & ~PSP2_CODEC_MICDET_STS) | psp2_codec_micdet(b);
            }

            if (reg == PSP2_CODEC_WSEQ_STATUS) {
                value &= ~1;       /* WSEQ_BUSY */
            }
            b->rx[b->rx_count++] = i & 1 ? value & 0xff : value >> 8;
        }
        b->codec_index += (n + 1) / 2;
    } else if (n >= 2 && b->tx_count >= 2) {
        b->codec_index = b->tx[0] << 8 | b->tx[1];
        for (i = 2; i + 1 < n && i + 1 < (uint32_t)b->tx_count; i += 2) {
            uint16_t reg = b->codec_index++;

            if (reg != PSP2_CODEC_WSEQ_STATUS) {
                b->codec[reg] = b->tx[i] << 8 | b->tx[i + 1];
            }
        }
    }
    b->tx_count = 0;
}

/* One data phase: the byte count and direction come from the command word. */
static void psp2_i2c_data(Psp2I2c *b, uint32_t cmd)
{
    uint8_t addr = b->regs[0x10 / 4] & 0x7f;    /* the driver writes the 7-bit address */
    uint32_t n = MIN((cmd >> 8) & 0x1ff, PSP2_I2C_FIFO);
    uint8_t *dev;
    uint8_t *idx = &b->reg_index[addr];
    uint32_t i;

    if (b->bus == 0 && addr == PSP2_I2C_CODEC) {
        psp2_i2c_codec_data(b, cmd, n);
        qemu_log_mask(LOG_UNIMP,
                      "psp2.i2c%d: codec %s %u byte(s) at reg 0x%04x\n",
                      b->bus, (cmd & PSP2_I2C_READ) ? "read" : "write", n,
                      b->codec_index);
        return;
    }
    if (psp2_camera_i2c_present(b->bus, addr)) {
        if (cmd & PSP2_I2C_READ) {
            b->rx_head = 0;
            b->rx_count = n;
            psp2_camera_i2c_read(b->bus, addr, b->rx, n);
        } else {
            psp2_camera_i2c_write(b->bus, addr, b->tx, MIN(n, (uint32_t)b->tx_count));
        }
        b->tx_count = 0;
        return;
    }
    if (b->bus == 1 && psp2_adv_map(addr) >= 0) {
        int map = psp2_adv_map(addr);

        if (cmd & PSP2_I2C_READ) {
            b->rx_head = b->rx_count = 0;
            for (i = 0; i < n; i++) {
                b->rx[b->rx_count++] = psp2_adv_read(map, *idx + i);
            }
            *idx += n;
        } else {
            for (i = 0; i < n && i < (uint32_t)b->tx_count; i++) {
                if (i == 0) {
                    *idx = b->tx[0];
                } else {
                    psp2_adv_write(map, *idx + i - 1, b->tx[i]);
                }
            }
        }
        b->tx_count = 0;
        return;
    }
    dev = psp2_i2c_device(b, addr);

    if (cmd & PSP2_I2C_READ) {
        b->rx_head = b->rx_count = 0;
        for (i = 0; i < n; i++) {
            b->rx[b->rx_count++] = dev ? dev[(uint8_t)(*idx + i)] : 0xff;
        }
        *idx += n;
    } else {
        /* the first byte written is the register pointer, the rest is data */
        for (i = 0; i < n && i < (uint32_t)b->tx_count; i++) {
            if (i == 0) {
                *idx = b->tx[0];
            } else if (dev) {
                dev[(uint8_t)(*idx + i - 1)] = b->tx[i];
            }
        }
    }
    qemu_log_mask(LOG_UNIMP, "psp2.i2c%d: addr 0x%02x %s %u byte(s) at reg 0x%02x\n",
                  b->bus, addr, (cmd & PSP2_I2C_READ) ? "read" : "write", n, *idx);
    b->tx_count = 0;
}

/* Run one +0x14 command and raise its completion interrupt. */
static void psp2_i2c_command(Psp2I2c *b, uint32_t cmd)
{
    uint32_t status;

    switch (cmd & 7) {
    case PSP2_I2C_CMD_DATA:
    case PSP2_I2C_CMD_DATA2:
        psp2_i2c_data(b, cmd);
        status = PSP2_I2C_ST_DATA;
        break;
    case PSP2_I2C_CMD_RSTART:
        status = PSP2_I2C_ST_RSTART;
        break;
    case PSP2_I2C_CMD_STOP:
        status = PSP2_I2C_ST_STOP;
        break;
    case PSP2_I2C_CMD_RESET:
        b->tx_count = b->rx_head = b->rx_count = 0;
        return;                         /* completes without an interrupt */
    default:
        qemu_log_mask(LOG_UNIMP, "psp2.i2c%d: unknown command 0x%08x\n", b->bus, cmd);
        return;
    }
    b->regs[0x28 / 4] |= status;
    qemu_set_irq(b->irq, 1);
}

static uint64_t psp2_i2c_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2I2c *b = opaque;
    uint32_t v;

    switch (addr) {
    case 0x04:
        v = 0xff;
        if (b->rx_count) {
            v = b->rx[b->rx_head++];
            b->rx_count--;
        }
        break;
    default:
        v = addr < sizeof(b->regs) ? b->regs[addr / 4] : 0;
        break;
    }
    qemu_log_mask(LOG_UNIMP, "psp2.i2c%d: read  +0x%02" HWADDR_PRIx " = 0x%08x\n",
                  b->bus, addr, v);
    return v;
}

static void psp2_i2c_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2I2c *b = opaque;

    qemu_log_mask(LOG_UNIMP, "psp2.i2c%d: write +0x%02" HWADDR_PRIx " = 0x%08x\n",
                  b->bus, addr, (uint32_t)value);
    if (addr >= sizeof(b->regs)) {
        return;
    }
    switch (addr) {
    case 0x00:                          /* write FIFO */
        b->regs[addr / 4] = value;
        if (b->tx_count < PSP2_I2C_FIFO) {
            b->tx[b->tx_count++] = value;
        }
        return;
    case 0x14:
        b->regs[addr / 4] = value;
        psp2_i2c_command(b, value);
        return;
    case 0x28:                          /* interrupt status: write back to clear */
        b->regs[addr / 4] &= ~(uint32_t)value;
        if (!b->regs[addr / 4]) {
            qemu_set_irq(b->irq, 0);
        }
        return;
    default:
        b->regs[addr / 4] = value;
        return;
    }
}

static const MemoryRegionOps psp2_i2c_ops = {
    .read = psp2_i2c_read,
    .write = psp2_i2c_write,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static int psp2_i2c_post_load(void *opaque, int version_id)
{
    Psp2I2c *b = opaque;

    if (b->tx_count < 0 || b->tx_count > PSP2_I2C_FIFO ||
        b->rx_head < 0 || b->rx_count < 0 ||
        b->rx_head + b->rx_count > PSP2_I2C_FIFO) {
        return -EINVAL;
    }
    return 0;
}

static bool psp2_i2c_backlight_needed(void *opaque)
{
    const Psp2I2c *b = opaque;

    return b->bus == 1 && psp2_lcd_model();
}

static const VMStateDescription vmstate_psp2_i2c_backlight = {
    .name = "psp2.i2c/backlight",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = psp2_i2c_backlight_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(backlight, Psp2I2c, 256),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_psp2_i2c = {
    .name = "psp2.i2c",
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = psp2_i2c_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2I2c, 0x100 / 4),
        VMSTATE_UINT8_ARRAY(tx, Psp2I2c, PSP2_I2C_FIFO),
        VMSTATE_INT32(tx_count, Psp2I2c),
        VMSTATE_UINT8_ARRAY(rx, Psp2I2c, PSP2_I2C_FIFO),
        VMSTATE_INT32(rx_head, Psp2I2c),
        VMSTATE_INT32(rx_count, Psp2I2c),
        VMSTATE_UINT8_ARRAY(reg_index, Psp2I2c, 128),
        VMSTATE_UINT8_ARRAY(clockgen, Psp2I2c, 256),
        VMSTATE_UINT16_V(codec_index, Psp2I2c, 2),
        VMSTATE_UINT16_ARRAY_V(codec, Psp2I2c, PSP2_CODEC_REGS, 2),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_psp2_i2c_backlight,
        NULL
    }
};

static void psp2_add_i2c(MemoryRegion *sysmem, int unit, qemu_irq *pic)
{
    Psp2I2c *b = g_new0(Psp2I2c, 1);
    char *name = g_strdup_printf("psp2.i2c%d", unit);

    b->bus = unit;
    b->irq = PSP2_IRQ(pic, PSP2_IRQ_I2C0 + unit);
    /*
     * Clock generator register 0x80 is the vendor id in bits 3:0 and the revision in bits 7:4.
     * SceClockgen's module_start only proceeds for vendors 3, 4, 7, 8, 9, 0xC and 0xF, and
     * SceClockgenForDriver_0BA41732 needs the whole byte above 0x2e before it will report
     * spread-spectrum support, so 0x2f is the lowest value that satisfies both.
     */
    b->clockgen[0x80] = 0x2f;
    if (unit == 1) {
        /* not in the snapshot: an opt-in device, and old snapshots lack it */
        psp2_adv_init();
        if (psp2_lcd_model()) {
            psp2_lcd_backlight = b->backlight;
        }
    }
    /* The DevKit's WM8962: customer id 0, revision D (R1 bits 15:12 and 11:9) */
    b->codec[0x01] = 0x069f;
    b->codec[PSP2_CODEC_WSEQ_STATUS] = 0;
    vmstate_register(NULL, unit, &vmstate_psp2_i2c, b);
    memory_region_init_io(&b->iomem, NULL, &psp2_i2c_ops, b, name, 0x10000);
    memory_region_add_subregion_overlap(sysmem, PSP2_I2C_BASE + unit * 0x10000, &b->iomem, 1);
}

/* --------------------------------------------------------------------------------------
 * SceEmcTop (0xE8200000, secure; wiki Memory Mapping).  Only the control word at +0x24
 * is modeled, from two SKBL users (DevKit 3.65):
 *   - the SMC service at secure VA 0x5f17e8 (ScePamgr's start goes through it) fills
 *     +0x00..+0x3c, writes 0xe0000 to +0x28, sets bit 0 of +0x24 keeping bits 4-5, and
 *     spins until bit 0 reads clear: a self-clearing "go" bit;
 *   - the power-off routine writes 0x10 to +0x24 when the Pervasive word at 0xE3101028
 *     reads zero and waits for bit 5 to come up before it puts the DRAM into self
 *     refresh: bit 5 acknowledges the bit-4 request.
 * Nothing else about the block is known; other registers just retain what was written.
 */
#define PSP2_EMCTOP_BASE        0xE8200000

typedef struct Psp2EmcTop {
    MemoryRegion iomem;
    uint32_t regs[0x1000 / 4];
} Psp2EmcTop;

static uint64_t psp2_emctop_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2EmcTop *e = opaque;
    uint32_t v = e->regs[addr / 4];

    if (addr == 0x24) {
        v &= ~1u;                       /* the command has completed */
        if (v & 0x10) {
            v |= 0x20;                  /* power-down request acknowledged */
        }
    }
    return v;
}

static void psp2_emctop_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2EmcTop *e = opaque;

    e->regs[addr / 4] = value;
}

static const MemoryRegionOps psp2_emctop_ops = {
    .read = psp2_emctop_read,
    .write = psp2_emctop_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void psp2_emctop_reset(void *opaque)
{
    Psp2EmcTop *e = opaque;

    memset(e->regs, 0, sizeof(e->regs));
}

static const VMStateDescription vmstate_psp2_emctop = {
    .name = "psp2.emctop",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2EmcTop, 0x1000 / 4),
        VMSTATE_END_OF_LIST()
    },
};

static void psp2_add_emctop(MemoryRegion *sysmem)
{
    Psp2EmcTop *e = g_new0(Psp2EmcTop, 1);

    memory_region_init_io(&e->iomem, NULL, &psp2_emctop_ops, e, "psp2.emctop", 0x1000);
    memory_region_add_subregion_overlap(sysmem, PSP2_EMCTOP_BASE, &e->iomem, 1);
    vmstate_register(NULL, 0, &vmstate_psp2_emctop, e);
    qemu_register_reset(psp2_emctop_reset, e);
}

void psp2_add_io(MemoryRegion *sysmem, qemu_irq *pic, const char *syscon_nvs_path,
                 const char *syscon_input, const char *syscon_touch, bool has_cp,
                 bool sub_memory)
{
    static const int gpio0_irqs[PSP2_GPIO_GATES] = { 248, 249, 250, 251, 252 };
    static const int gpio1_irqs[PSP2_GPIO_GATES] = { 253, 254, 49, 50, 51 };
    Psp2Spi *spi[PSP2_SPI_UNITS];
    Psp2Gpio *gpio0;
    int n;

    for (n = 0; n < PSP2_SPI_UNITS; n++) {
        spi[n] = psp2_add_spi(sysmem, n);
    }
    for (n = 0; n < PSP2_I2C_UNITS; n++) {
        psp2_add_i2c(sysmem, n, pic);
    }
    gpio0 = psp2_add_gpio(sysmem, 0, PSP2_GPIO0_BASE, pic, gpio0_irqs);
    psp2_gpio0 = gpio0;
    psp2_adv.gpio = gpio0;
    psp2_add_gpio(sysmem, 1, PSP2_GPIO1_BASE, pic, gpio1_irqs);
    psp2_add_syscon(spi[0], gpio0, syscon_nvs_path, syscon_input, syscon_touch, has_cp);
    psp2_add_pervasive(sysmem, pic, sub_memory);
    psp2_add_emctop(sysmem);
}

static void psp2_io_register_types(void)
{
    type_register_static(&psp2_uart_info);
}

type_init(psp2_io_register_types)
