/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita DevKit communication processor (CP) board, GROVER:
 * definitions shared by psp2-cp.c, psp2-cp-sys.c, psp2-cp-sd.c and
 * psp2-cp-dmac.c.
 */
#ifndef HW_ARM_PSP2_CP_H
#define HW_ARM_PSP2_CP_H

#include "qemu/units.h"

#define PSP2_CP_RAM_BASE        0x30000000
#define PSP2_CP_RAM_SIZE        (256 * MiB)
#define PSP2_CP_SRAM_BASE       0xA0000000
#define PSP2_CP_SRAM_SIZE       0x20000
#define PSP2_CP_TIMER_BASE      0xC0000000
#define PSP2_CP_INTC_BASE       0xC0020000
#define PSP2_CP_GIO_BASE        0xC0050000
#define PSP2_CP_MEMC_BASE       0xC00A0000
#define PSP2_CP_SMU_BASE        0xC0110000
#define PSP2_CP_CHG_BASE        0xC0140000
#define PSP2_CP_UART_BASE       0x50000000
#define PSP2_CP_UART_STRIDE     0x10000
#define PSP2_CP_NUARTS          3
#define PSP2_CP_SDIC_BASE       0x50090000
#define PSP2_CP_SDIA_BASE       0x50050000
#define PSP2_CP_SDIB_BASE       0x50060000
#define PSP2_CP_L2C_BASE        0x80010000
#define PSP2_CP_DMAC_BASE       0x40090000
#define PSP2_CP_UDC_BASE        0x60000000

/* Interrupt controller lines */
#define PSP2_CP_NIRQ            96
#define PSP2_CP_IRQ_UART0       9
#define PSP2_CP_IRQ_SDIA        5
#define PSP2_CP_IRQ_SDIB        7
#define PSP2_CP_IRQ_SDIC        29
#define PSP2_CP_IRQ_DMAC        37
#define PSP2_CP_IRQ_UDC         41

/*
 * The DMA controller channel each SD host reads and writes through: channel
 * n of the P2M and M2P groups, 0x60 + n and 0x40 + n in the kernel's numbering
 */
#define PSP2_CP_DMA_SDIA        3
#define PSP2_CP_DMA_SDIB        4
#define PSP2_CP_DMA_SDIC        5

#define PSP2_CP_NGIO            128
/* The SDIA and SDIB card detect pins (Linux IRQs 168 and 178) */
#define PSP2_CP_GIO_SDIA_DETECT 72
#define PSP2_CP_GIO_SDIB_DETECT 82

/*
 * psp2-cp-sys.c: the interrupt controller, timers, SMU, GIO, pin controller
 * and DDR controller, as sysbus MMIO regions 0-5 in that order.  GPIO inputs
 * "irq" (interrupt controller lines) and "gio" (pins); outputs "cpu-irq" and
 * "wdt-reset".
 */
#define TYPE_PSP2_CP_SYS        "psp2-cp-sys"
/* psp2-cp-sys.c: an 8250 behind the NEC register layout. */
#define TYPE_PSP2_CP_UART       "psp2-cp-uart"
/*
 * psp2-cp-sd.c: an SD/MMC host with an "sd-bus" and the DMA request outputs
 * "dma-rx" and "dma-tx".
 */
#define TYPE_PSP2_CP_SD         "psp2-cp-sd"
/*
 * psp2-cp-dmac.c: the DMA controller, which moves data in the address space
 * of its "memory" link.  GPIO inputs "m2p-request" and "p2m-request", one per
 * channel.
 */
#define TYPE_PSP2_CP_DMAC       "psp2-cp-dmac"
/*
 * psp2-cp-udc.c: the USB device controller, which works through its queue
 * heads and transfer descriptors in the address space of its "memory" link.
 */
#define TYPE_PSP2_CP_UDC        "psp2-cp-udc"
/*
 * psp2-cp-usb-host.c: the HLE USB host at the far end of the cable, which
 * enumerates the gadget behind its "udc" link and carries the bulk endpoints
 * to and from its "chardev".
 */
#define TYPE_PSP2_CP_USB_HOST   "psp2-cp-usb-host"

/*
 * The cable side of the USB device controller.  psp2_cp_udc_in() and
 * psp2_cp_udc_out() move one transfer through endpoint @ep's primed transfer
 * descriptors: IN up to @size bytes, ending early at a short or zero-length
 * packet, and OUT @len bytes as packets, the last one short if @len is not a
 * whole number of packets (0 bytes is a zero-length packet).  They return the
 * bytes moved, -EAGAIN while the endpoint would NAK and -EPIPE while it is
 * stalled.
 */
bool psp2_cp_udc_running(DeviceState *udc);
void psp2_cp_udc_attach(DeviceState *udc, bool attached);
void psp2_cp_udc_bus_reset(DeviceState *udc);
void psp2_cp_udc_setup(DeviceState *udc, const uint8_t setup[8]);
int psp2_cp_udc_in(DeviceState *udc, unsigned ep, uint8_t *buf, size_t size);
int psp2_cp_udc_out(DeviceState *udc, unsigned ep, const uint8_t *data, size_t len);

#endif /* HW_ARM_PSP2_CP_H */
