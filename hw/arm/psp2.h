/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") machine: shared definitions.
 *
 * The machine lives in psp2.c; the device models are split by subsystem into psp2-secmon.c
 * (the secure world behind SMC), psp2-timer.c, psp2-io.c (UART, SPI, GPIO, the Syscon MCU and
 * the pervasive clock block), psp2-display.c (DSI and IFTU) and psp2-dmac.c.
 */
#ifndef HW_ARM_PSP2_H
#define HW_ARM_PSP2_H

#include "system/memory.h"
#include "hw/core/irq.h"
#include "hw/core/qdev.h"
#include "migration/vmstate.h"

typedef struct DriveInfo DriveInfo;

#define PSP2_NCPUS          4
#define PSP2_NSBL_BASE      0x51000000
#define PSP2_NSBL_MAX       0x00100000
#define PSP2_DRAM_BASE      0x40000000
#define PSP2_DRAM_SIZE      (1 * GiB) /* Devkit: 40000000..7fffffff. */
#define PSP2_LOWRAM_SIZE    (16 * MiB)
#define PSP2_VRAM_BASE      0x20000000
#define PSP2_VRAM_SIZE      (128 * MiB)
#define PSP2_SRAM_BASE      0x1C000000
#define PSP2_SRAM_SIZE      (2 * MiB)
#define PSP2_SPAD32_BASE    0x1F000000
#define PSP2_SPAD32_SIZE    0x8000
#define PSP2_SPAD128_BASE   0x1F840000
#define PSP2_SPAD128_SIZE   0x20000
#define PSP2_MPCORE_BASE    0x1A000000
#define PSP2_L2CC_BASE      0x1A002000
#define PSP2_KBL_PARAM      0x40200100
#define PSP2_MONITOR_STUB   0x00F00000
/*
 * Hardware info as Syscon reports it and the boot chain copies into kbl_param. The physical
 * PDEL DevKit capture in hardware.bin reports 0x00416000; advertise that identity consistently
 * instead of the former retail PCH-1000 value 0x00406000.
 */
#define PSP2_HARDWARE_INFO  0x00416000
#define PSP2_UART_BASE      0xE2030000
#define PSP2_UART_STRIDE    0x10000
#define PSP2_NUARTS         7
#define PSP2_MMIO_BASE      0xE0000000
#define PSP2_MMIO_SIZE      0x10000000

#define GIC_INTERNAL        32
#define PSP2_GIC_EXT_IRQS   224     /* the kernel enables IRQs up to 255 */

/* GIC SPI numbers: not yet read from the drivers; placeholders until intrmgr is reached. */
/* SceSdif registers its handlers on 0xdc + controller index (verified in sdif.skprx) */
#define PSP2_IRQ_SDIF0      220
#define PSP2_IRQ_SDIF1      221
#define PSP2_IRQ_SDIF2      222
#define PSP2_IRQ_SDIF3      223
#define PSP2_IRQ_UART0      110
#define PSP2_IRQ_I2C0       142
/* SceMsif registers these directly as INTID 60/61 in msif.skprx. */
#define PSP2_IRQ_MSIF_INS   60
#define PSP2_IRQ_MSIF_SMSHC 61

/* The GIC's first 32 interrupts are per-CPU, so pic[] is indexed by external number - 32. */
#define PSP2_GIC_INTERNAL   32
#define PSP2_IRQ(pic, n)    ((pic)[(n) - PSP2_GIC_INTERNAL])

#define TYPE_PSP2_UART      "psp2-uart"

/* The machine's syscon-rtc-lost property: leave the scratch pad's stored date unset. */
extern bool psp2_syscon_rtc_lost;
bool psp2_gpu_in_reset(void);

/* Legacy direct-NSKBL fallback: an SMC trampoline into the C stand-in device.
 * Full SKBL installs and owns its own MVBAR table. */
void psp2_add_secmon(MemoryRegion *sysmem);
/* Long-range and word timers; unit 5 of the long-range block is the system time. */
void psp2_add_timers(MemoryRegion *sysmem, qemu_irq *pic);
/* SPI0..2 with the Syscon MCU and the OLED panel, GPIO0/1, and the pervasive registers. */
void psp2_add_debug_sdio(MemoryRegion *sysmem);
void psp2_add_lpddr(MemoryRegion *sysmem);
void psp2_add_io(MemoryRegion *sysmem, qemu_irq *pic,
                 const char *syscon_nvs_path);
/* Memory-card presence feeds ScePervasive2 and SceMsif's insertion input. */
void psp2_io_set_msif_present(bool present);
/* Pervasive's MSIF reset and clock gate determine whether transactions run. */
void psp2_msif_set_enabled(bool enabled);
void psp2_msif_set_devnull_enabled(bool enabled);
/* MSIF removable-memory controller.  A third legacy SD drive is its card backend. */
void psp2_add_msif(MemoryRegion *sysmem, qemu_irq ins_irq, qemu_irq smshc_irq,
                   DriveInfo *dinfo);
/* Toshiba UDC2 cores at Kermit's two USB device-controller ports. */
void psp2_add_udcs(MemoryRegion *sysmem, qemu_irq *pic);
void psp2_udc_set_reset(unsigned bus, bool asserted);
void psp2_udc_host_bus_reset(unsigned bus, bool asserted, bool high_speed);
int psp2_udc_host_setup(unsigned bus, const uint8_t setup[8]);
int psp2_udc_host_out(unsigned bus, unsigned ep, const uint8_t *data,
                      size_t length);
int psp2_udc_host_in(unsigned bus, unsigned ep, uint8_t *data,
                     size_t length);
void psp2_udc_host_status(unsigned bus);
/* IFTU0/1 with their control blocks, the IFTU2 blitter and DSI0. */
void psp2_add_display(MemoryRegion *sysmem, qemu_irq *pic);
/* DMAC0..DMAC5 and the DMAC5 key ring. */
void psp2_add_dmacs(MemoryRegion *sysmem, qemu_irq *pic);

/*
 * The Cmep ("F00D") MeP security processor, in psp2-cmep.c.  Off by default:
 * the secure world is answered by the psp2-secmon HLE until the MAIKA mailbox
 * and key ring are modelled well enough to run Sony's secure_kernel for real.
 */
DeviceState *psp2_add_cmep(const char *firmware, const char *auth_firmware);
MemoryRegion *psp2_cmep_container(DeviceState *dev);
bool psp2_cmep_dma_read(DeviceState *dev, uint32_t addr, void *buf,
                        size_t len);
bool psp2_cmep_dma_write(DeviceState *dev, uint32_t addr, const void *buf,
                         size_t len);
bool psp2_hle_update_service(hwaddr ctx);
/* The MAIKA register file at 0xE0000000 that the ARM and the Cmep share. */
typedef struct Psp2Maika Psp2Maika;
typedef void (*Psp2MaikaCry2ArmNotify)(void *opaque, unsigned channel,
                                      uint32_t value);
Psp2Maika *psp2_add_maika(MemoryRegion *sysmem, qemu_irq *pic,
                          DeviceState *cmep);
void psp2_maika_set_arm_notify(Psp2Maika *s,
                               Psp2MaikaCry2ArmNotify notify,
                               void *opaque);
void psp2_maika_arm_write(Psp2Maika *s, hwaddr mailbox_offset,
                          uint32_t value);
void psp2_maika_apply_first_loader_handoff(Psp2Maika *s,
                                            uint16_t device_type);
void psp2_secmon_connect_maika(Psp2Maika *maika);
void psp2_cmep_set_reset(DeviceState *dev, bool assert_reset);

/* Venezia, the MeP media processor (psp2-venezia.c). */
DeviceState *psp2_add_venezia(void);
void psp2_venezia_set_reset(DeviceState *dev, bool assert_reset);
/* The mailbox interrupt into Venezia (source 15), a level: see psp2-venezia.c. */
void psp2_venezia_mailbox_irq(DeviceState *dev, bool asserted);
/* Window n of Venezia's public (0xC0000000) or 0xF0000000 mirror, set by ScePervasive2Reg. */
void psp2_venezia_set_window(DeviceState *dev, bool public_memory, unsigned n,
                             bool enabled, uint32_t pa);
void psp2_io_set_venezia(DeviceState *dev);
/* The SGX543MP4+ GPU and its microkernel (psp2-sgx.c). */
void psp2_add_sgx(MemoryRegion *sysmem, qemu_irq *pic);
bool psp2_cmep_is_running(DeviceState *dev);
uint32_t psp2_cmep_pc(DeviceState *dev);

/* One MeP core (hw/arm/mep/mep-core.h), migrated by both the Cmep and Venezia. */
extern const VMStateDescription vmstate_psp2_mep_cpu;

bool psp2_oled_visible(void);
/* DSI head @head's Pervasive gate, reset and PLL are set up for it to run. */
bool psp2_pervasive_dsi_clocked(int head);

#endif /* HW_ARM_PSP2_H */
