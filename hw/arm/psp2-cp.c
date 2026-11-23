/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita DevKit communication processor (CP) board, GROVER.
 *
 * DevKits carry, next to the Vita motherboard, a board built around a Renesas
 * EMMA Mobile1-S (ARM1176JZF-S) that runs Sony's NBL bootloader and Linux
 * 2.6.23 from its own eMMC.  It relays DECI4p between the Vita's debug SDIO
 * functions and the USB cable to the host PC, and so serves host0:.  Its
 * firmware is in the dump's CpUp, so the board is emulated at register level.
 *
 * The CP runs as a second CPU cluster with its own address space.  Of the
 * board's code only the EM1-S boot ROM is missing from the dump and HLE: see
 * psp2_cp_boot_rom().
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/core/cpu.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/core/sysbus.h"
#include "hw/cpu/cluster.h"
#include "hw/misc/unimp.h"
#include "hw/sd/sd.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "system/memory.h"
#include "target/arm/cpu.h"
#include "target/arm/cpu-qom.h"
#include "psp2.h"
#include "psp2-cp.h"

#define TYPE_PSP2_CP "psp2-cp"
OBJECT_DECLARE_SIMPLE_TYPE(Psp2CpState, PSP2_CP)

struct Psp2CpState {
    SysBusDevice parent_obj;

    CPUClusterState cluster;
    ARMCPU cpu;
    MemoryRegion container;
    MemoryRegion ram;
    MemoryRegion sram;
    AddressSpace as;

    DriveInfo *emmc;
    Chardev *uart_chr[PSP2_CP_NUARTS];
    /* The Vita's debug SDIO controllers, whose cards sit on SDIA and SDIB */
    DeviceState *debug_sdio[2];
    /* What stands for the PC at the far end of the USB cable, if anything */
    Chardev *usb_chr;
    DeviceState *sys;
    DeviceState *sd;
    DeviceState *sdia;
    DeviceState *sdib;
    DeviceState *dmac;
    DeviceState *udc;
    DeviceState *usb_host;
    DeviceState *l2c;
    DeviceState *uart[PSP2_CP_NUARTS];
    /*
     * The board's devices sit on a bus of their own under the CP, so the
     * Vita's resets can pass the whole board by (psp2_cp_reset_child_foreach).
     */
    BusState *bus;
};

/* Realizes a device of the board on the board's bus. */
static void psp2_cp_realize_child(Psp2CpState *s, DeviceState *dev)
{
    qdev_realize_and_unref(dev, s->bus, &error_fatal);
}

/*
 * The EM1-S boot ROM (32 KiB at 0xFFFF0000) is not in the dump.  In its place,
 * this leaves what miniboot takes from it: the eMMC up
 * as card RCA 1 in transfer state, the first 0x1000 bytes of the first active
 * partition in SRAM, read with an 8-block CMD18, and the CPU entering them.
 * Miniboot works out its next read from the argument, block count and block
 * length that read leaves in SDIC, so the ROM drives SDIC through its
 * registers as firmware would.
 */

static void rom_sdic_write(Psp2CpState *s, hwaddr reg, uint32_t value)
{
    address_space_stl_le(&s->as, PSP2_CP_SDIC_BASE + reg, value,
                         MEMTXATTRS_UNSPECIFIED, NULL);
}

static uint32_t rom_sdic_read(Psp2CpState *s, hwaddr reg)
{
    return address_space_ldl_le(&s->as, PSP2_CP_SDIC_BASE + reg,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

/* True when the card answered the command without an error. */
static bool rom_command(Psp2CpState *s, uint16_t cmd, uint32_t arg)
{
    rom_sdic_write(s, 0x038, 0);
    rom_sdic_write(s, 0x03C, 0);
    rom_sdic_write(s, 0x008, arg & 0xffff);
    rom_sdic_write(s, 0x00C, arg >> 16);
    rom_sdic_write(s, 0x000, cmd);
    return !(rom_sdic_read(s, 0x03C) & 0x807F) && (rom_sdic_read(s, 0x038) & 1);
}

static bool rom_read(Psp2CpState *s, uint16_t cmd, uint32_t arg,
                     unsigned blocks, uint8_t *buf)
{
    unsigned i, j;

    rom_sdic_write(s, 0x04C, 0x200);
    rom_sdic_write(s, 0x014, blocks);
    rom_sdic_write(s, 0x010, 0x100);            /* CMD12 after the last block */
    if (!rom_command(s, cmd, arg)) {
        return false;
    }
    for (i = 0; i < blocks; i++) {
        if (!(rom_sdic_read(s, 0x03C) & 0x100)) {
            return false;
        }
        rom_sdic_write(s, 0x03C, 0xfeff);
        for (j = 0; j < 0x200; j += 2) {
            stw_le_p(buf + i * 0x200 + j,
                     address_space_lduw_le(&s->as, PSP2_CP_SDIC_BASE + 0x060,
                                           MEMTXATTRS_UNSPECIFIED, NULL));
        }
    }
    return rom_sdic_read(s, 0x038) & 4;
}

static bool psp2_cp_boot_rom(Psp2CpState *s)
{
    uint8_t mbr[0x200], image[0x1000];
    uint32_t ocr = 0, lba = 0;
    int i;

    rom_command(s, 0x0000, 0);                  /* CMD0 GO_IDLE_STATE */
    for (i = 0; i < 100 && !(ocr & BIT(31)); i++) {
        /* CMD1 SEND_OP_COND, 2.7-3.6 V */
        if (rom_command(s, 0x0701, 0x00ff8000)) {
            ocr = rom_sdic_read(s, 0x018) | rom_sdic_read(s, 0x01C) << 16;
        }
    }
    if (!(ocr & BIT(31))) {
        error_report("psp2-cp: boot ROM: the eMMC did not power up");
        return false;
    }
    if (!rom_command(s, 0x0602, 0) ||           /* CMD2 ALL_SEND_CID */
        !rom_command(s, 0x0403, 1 << 16) ||     /* CMD3 SET_RELATIVE_ADDR 1 */
        !rom_command(s, 0x0507, 1 << 16)) {     /* CMD7 SELECT_CARD */
        error_report("psp2-cp: boot ROM: the eMMC did not enumerate");
        return false;
    }
    if (!rom_read(s, 0x0011, 0, 1, mbr) || lduw_le_p(mbr + 0x1fe) != 0xaa55) {
        error_report("psp2-cp: boot ROM: no MBR on the eMMC");
        return false;
    }
    for (i = 0; i < 4 && mbr[0x1be + i * 16] != 0x80; i++) {
    }
    if (i == 4) {
        error_report("psp2-cp: boot ROM: no active partition on the eMMC");
        return false;
    }
    lba = ldl_le_p(mbr + 0x1be + i * 16 + 8);
    /* Block-addressed cards take sector numbers, the others byte offsets. */
    if (!rom_read(s, 0x0012, ocr & BIT(30) ? lba : lba * 0x200, 8, image)) {
        error_report("psp2-cp: boot ROM: cannot read the active partition");
        return false;
    }
    address_space_write(&s->as, PSP2_CP_SRAM_BASE, MEMTXATTRS_UNSPECIFIED,
                        image, sizeof(image));
    cpu_set_pc(CPU(&s->cpu), PSP2_CP_SRAM_BASE);
    return true;
}

static void psp2_cp_boot(Psp2CpState *s)
{
    CPUState *cs = CPU(&s->cpu);

    cpu_reset(cs);
    if (!psp2_cp_boot_rom(s)) {
        /* Nothing to run: keep the CP stopped rather than faulting in a loop. */
        cs->halted = 1;
    }
}

static void psp2_cp_do_wdt_reset(CPUState *cs, run_on_cpu_data data)
{
    Psp2CpState *s = data.host_ptr;
    int i;

    device_cold_reset(s->sys);
    device_cold_reset(s->sd);
    device_cold_reset(s->sdia);
    device_cold_reset(s->sdib);
    device_cold_reset(s->dmac);
    device_cold_reset(s->udc);
    if (s->usb_host) {
        device_cold_reset(s->usb_host);
    }
    device_cold_reset(s->l2c);
    for (i = 0; i < PSP2_CP_NUARTS; i++) {
        device_cold_reset(s->uart[i]);
    }
    psp2_cp_boot(s);
}

/* The watchdog resets the CP SoC, not the Vita. */
static void psp2_cp_wdt_reset(void *opaque, int n, int level)
{
    Psp2CpState *s = opaque;

    if (level) {
        async_run_on_cpu(CPU(&s->cpu), psp2_cp_do_wdt_reset,
                         RUN_ON_CPU_HOST_PTR(s));
    }
}

static void psp2_cp_map(Psp2CpState *s, DeviceState *dev, int n, hwaddr base)
{
    memory_region_add_subregion(&s->container, base,
                                sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), n));
}

static void psp2_cp_unimp(Psp2CpState *s, const char *name, hwaddr base,
                          uint64_t size)
{
    DeviceState *dev = qdev_new(TYPE_UNIMPLEMENTED_DEVICE);

    qdev_prop_set_string(dev, "name", name);
    qdev_prop_set_uint64(dev, "size", size);
    psp2_cp_realize_child(s, dev);
    memory_region_add_subregion_overlap(&s->container, base,
                                        sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0),
                                        -1000);
}

/* An SD host on its interrupt line and DMA controller channels */
static DeviceState *psp2_cp_add_sd(Psp2CpState *s, hwaddr base, int irq, int dma)
{
    DeviceState *dev = qdev_new(TYPE_PSP2_CP_SD);

    psp2_cp_realize_child(s, dev);
    psp2_cp_map(s, dev, 0, base);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       qdev_get_gpio_in_named(s->sys, "irq", irq));
    qdev_connect_gpio_out_named(dev, "dma-rx", 0,
                                qdev_get_gpio_in_named(s->dmac, "p2m-request", dma));
    qdev_connect_gpio_out_named(dev, "dma-tx", 0,
                                qdev_get_gpio_in_named(s->dmac, "m2p-request", dma));
    return dev;
}

/*
 * The SDIO card of a Vita debug SDIO controller, on SD host @host.  Which
 * controller sits on which host is not known.  The
 * controller's card-up bit drives the host's card detect pin, which Linux
 * takes only as a cue to rescan the host.
 */
static void psp2_cp_add_sdio_card(Psp2CpState *s, DeviceState *host,
                                  DeviceState *controller, int detect_pin)
{
    DeviceState *card = qdev_new(TYPE_PSP2_DEBUG_SDIO_CARD);
    MemoryRegion *function = sysbus_mmio_get_region(SYS_BUS_DEVICE(controller), 1);
    MemoryRegion *fifo = sysbus_mmio_get_region(SYS_BUS_DEVICE(controller), 2);

    object_property_set_link(OBJECT(card), "function", OBJECT(function),
                             &error_abort);
    object_property_set_link(OBJECT(card), "fifo", OBJECT(fifo), &error_abort);
    qdev_realize_and_unref(card, qdev_get_child_bus(host, "sd-bus"), &error_fatal);
    qdev_connect_gpio_out_named(controller, "card-irq", 0,
                                qdev_get_gpio_in_named(card, "function-irq", 0));
    qdev_connect_gpio_out_named(card, "sdio-irq", 0,
                                qdev_get_gpio_in_named(host, "card-irq", 0));
    qdev_connect_gpio_out_named(controller, "card-detect", 0,
                                qdev_get_gpio_in_named(s->sys, "gio", detect_pin));
}

static void psp2_cp_init(Object *obj)
{
    Psp2CpState *s = PSP2_CP(obj);

    object_initialize_child(obj, "cluster", &s->cluster, TYPE_CPU_CLUSTER);
    qdev_prop_set_uint32(DEVICE(&s->cluster), "cluster-id", 1);
    object_initialize_child(OBJECT(&s->cluster), "cpu", &s->cpu,
                            ARM_CPU_TYPE_NAME("arm1176"));
}

static void psp2_cp_realize(DeviceState *dev, Error **errp)
{
    Psp2CpState *s = PSP2_CP(dev);
    DeviceState *card;
    int i;

    memory_region_init(&s->container, OBJECT(dev), "psp2-cp", UINT64_C(1) << 32);
    memory_region_init_ram(&s->ram, OBJECT(dev), "psp2-cp.ram", PSP2_CP_RAM_SIZE,
                           &error_fatal);
    memory_region_add_subregion(&s->container, PSP2_CP_RAM_BASE, &s->ram);
    memory_region_init_ram(&s->sram, OBJECT(dev), "psp2-cp.sram",
                           PSP2_CP_SRAM_SIZE, &error_fatal);
    memory_region_add_subregion(&s->container, PSP2_CP_SRAM_BASE, &s->sram);
    address_space_init(&s->as, &s->container, "psp2-cp");
    s->bus = qbus_new(TYPE_SYSTEM_BUS, dev, "cp-bus");

    object_property_set_link(OBJECT(&s->cpu), "memory", OBJECT(&s->container),
                             &error_abort);
    /* The boot ROM sits at the high vectors. */
    object_property_set_bool(OBJECT(&s->cpu), "reset-hivecs", true, &error_abort);
    /*
     * The cluster goes first: TCG takes the CPU's cluster index into its TB
     * flags when the CPU's thread starts, at CPU realize, and the CP must not
     * share translations with the Vita's CPUs.
     */
    if (!qdev_realize(DEVICE(&s->cluster), NULL, errp) ||
        !qdev_realize(DEVICE(&s->cpu), NULL, errp)) {
        return;
    }

    s->sys = qdev_new(TYPE_PSP2_CP_SYS);
    psp2_cp_realize_child(s, s->sys);
    psp2_cp_map(s, s->sys, 0, PSP2_CP_TIMER_BASE);
    psp2_cp_map(s, s->sys, 1, PSP2_CP_INTC_BASE);
    psp2_cp_map(s, s->sys, 2, PSP2_CP_GIO_BASE);
    psp2_cp_map(s, s->sys, 3, PSP2_CP_MEMC_BASE);
    psp2_cp_map(s, s->sys, 4, PSP2_CP_SMU_BASE);
    psp2_cp_map(s, s->sys, 5, PSP2_CP_CHG_BASE);
    qdev_connect_gpio_out_named(s->sys, "cpu-irq", 0,
                                qdev_get_gpio_in(DEVICE(&s->cpu), ARM_CPU_IRQ));
    qdev_connect_gpio_out_named(s->sys, "wdt-reset", 0,
                                qemu_allocate_irq(psp2_cp_wdt_reset, s, 0));

    for (i = 0; i < PSP2_CP_NUARTS; i++) {
        s->uart[i] = qdev_new(TYPE_PSP2_CP_UART);
        qdev_prop_set_chr(s->uart[i], "chardev", s->uart_chr[i]);
        /* uartclk 0x038A3F06 in the kernel's serial8250 platform data */
        qdev_prop_set_uint32(s->uart[i], "baudbase", 0x038A3F06 / 16);
        psp2_cp_realize_child(s, s->uart[i]);
        psp2_cp_map(s, s->uart[i], 0, PSP2_CP_UART_BASE + i * PSP2_CP_UART_STRIDE);
        sysbus_connect_irq(SYS_BUS_DEVICE(s->uart[i]), 0,
                           qdev_get_gpio_in_named(s->sys, "irq",
                                                  PSP2_CP_IRQ_UART0 + i));
    }

    s->dmac = qdev_new(TYPE_PSP2_CP_DMAC);
    object_property_set_link(OBJECT(s->dmac), "memory", OBJECT(&s->container),
                             &error_abort);
    psp2_cp_realize_child(s, s->dmac);
    psp2_cp_map(s, s->dmac, 0, PSP2_CP_DMAC_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(s->dmac), 0,
                       qdev_get_gpio_in_named(s->sys, "irq", PSP2_CP_IRQ_DMAC));

    /*
     * SDIC carries the eMMC.  SDIA and SDIB, the hosts with card detect,
     * carry the Vita's debug SDIO links.
     */
    s->sd = psp2_cp_add_sd(s, PSP2_CP_SDIC_BASE, PSP2_CP_IRQ_SDIC, PSP2_CP_DMA_SDIC);
    card = qdev_new(TYPE_EMMC);
    qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(s->emmc),
                            &error_fatal);
    qdev_realize_and_unref(card, qdev_get_child_bus(s->sd, "sd-bus"),
                           &error_fatal);
    s->sdia = psp2_cp_add_sd(s, PSP2_CP_SDIA_BASE, PSP2_CP_IRQ_SDIA, PSP2_CP_DMA_SDIA);
    psp2_cp_add_sdio_card(s, s->sdia, s->debug_sdio[0], PSP2_CP_GIO_SDIA_DETECT);
    s->sdib = psp2_cp_add_sd(s, PSP2_CP_SDIB_BASE, PSP2_CP_IRQ_SDIB, PSP2_CP_DMA_SDIB);
    psp2_cp_add_sdio_card(s, s->sdib, s->debug_sdio[1], PSP2_CP_GIO_SDIB_DETECT);

    s->udc = qdev_new(TYPE_PSP2_CP_UDC);
    object_property_set_link(OBJECT(s->udc), "memory", OBJECT(&s->container),
                             &error_abort);
    psp2_cp_realize_child(s, s->udc);
    psp2_cp_map(s, s->udc, 0, PSP2_CP_UDC_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(s->udc), 0,
                       qdev_get_gpio_in_named(s->sys, "irq", PSP2_CP_IRQ_UDC));
    /*
     * The PC at the far end of the USB cable is not part of the board: with a
     * chardev for it, an HLE host enumerates the gadget and carries its bulk
     * endpoints.  Without one the cable is unplugged.
     */
    if (s->usb_chr) {
        s->usb_host = qdev_new(TYPE_PSP2_CP_USB_HOST);
        object_property_set_link(OBJECT(s->usb_host), "udc", OBJECT(s->udc),
                                 &error_abort);
        qdev_prop_set_chr(s->usb_host, "chardev", s->usb_chr);
        psp2_cp_realize_child(s, s->usb_host);
    }

    s->l2c = qdev_new("l2x0");
    psp2_cp_realize_child(s, s->l2c);
    psp2_cp_map(s, s->l2c, 0, PSP2_CP_L2C_BASE);

    /* The rest of the kernel's static I/O map, logged with -d unimp */
    psp2_cp_unimp(s, "psp2-cp.io-2fff", 0x2FFF0000, 0x10000);
    psp2_cp_unimp(s, "psp2-cp.io-4", 0x40000000, 0x10000000);
    psp2_cp_unimp(s, "psp2-cp.io-5", 0x50000000, 0x10000000);
    psp2_cp_unimp(s, "psp2-cp.io-6", 0x60000000, 0x10000000);
    psp2_cp_unimp(s, "psp2-cp.io-8", 0x80000000, 0x10000000);
    psp2_cp_unimp(s, "psp2-cp.io-c", 0xC0000000, 0x10000000);
}

static void psp2_cp_reset_exit(Object *obj, ResetType type)
{
    if (psp2_resetting_vita_only) {
        return;
    }
    /* After the hold phase, in which the eMMC card itself resets */
    psp2_cp_boot(PSP2_CP(obj));
}

static ResettableChildForeach psp2_cp_parent_child_foreach;

/*
 * The CP board has its own supply and keeps running while the Vita resets or
 * loses power: those resets leave the board's devices alone.
 */
static void psp2_cp_reset_child_foreach(Object *obj, ResettableChildCallback cb,
                                        void *opaque, ResetType type)
{
    if (!psp2_resetting_vita_only) {
        psp2_cp_parent_child_foreach(obj, cb, opaque, type);
    }
}

static void psp2_cp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = psp2_cp_realize;
    dc->user_creatable = false;
    rc->phases.exit = psp2_cp_reset_exit;
    psp2_cp_parent_child_foreach = rc->child_foreach;
    rc->child_foreach = psp2_cp_reset_child_foreach;
}

static const TypeInfo psp2_cp_types[] = {
    {
        .name = TYPE_PSP2_CP,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Psp2CpState),
        .instance_init = psp2_cp_init,
        .class_init = psp2_cp_class_init,
    },
};

DEFINE_TYPES(psp2_cp_types)

qemu_irq psp2_cp_gio_input(DeviceState *cp, unsigned pin)
{
    return qdev_get_gpio_in_named(PSP2_CP(cp)->sys, "gio", pin);
}

void psp2_cp_gio_output(DeviceState *cp, unsigned pin, qemu_irq irq)
{
    qdev_connect_gpio_out_named(PSP2_CP(cp)->sys, "gio-out", pin, irq);
}

DeviceState *psp2_add_cp(DriveInfo *emmc, Chardev **uart, DeviceState **debug_sdio,
                         Chardev *usb)
{
    DeviceState *dev = qdev_new(TYPE_PSP2_CP);
    Psp2CpState *s = PSP2_CP(dev);
    int i;

    s->emmc = emmc;
    s->usb_chr = usb;
    for (i = 0; i < PSP2_CP_NUARTS; i++) {
        s->uart_chr[i] = uart[i];
    }
    for (i = 0; i < ARRAY_SIZE(s->debug_sdio); i++) {
        s->debug_sdio[i] = debug_sdio[i];
    }
    object_property_add_child(qdev_get_machine(), "cp", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    return dev;
}
