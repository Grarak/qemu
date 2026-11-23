/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita Toshiba UDC2 USB device controller.
 *
 * Kermit's USB device blocks use Toshiba's UDC2 core register interface at
 * +0x200.  The low registers and the per-endpoint DMA windows are a
 * Kermit-specific bridge, so this device models only behavior exercised by
 * Sony's udcd.skprx there and keeps unknown bridge words as storage.
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "hw/arm/psp2.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/address-spaces.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"

#define TYPE_PSP2_UDC "psp2-udc"
OBJECT_DECLARE_SIMPLE_TYPE(Psp2UdcState, PSP2_UDC)

#define PSP2_UDC_MMIO_SIZE       0x1000
#define PSP2_UDC_REG_WORDS       (PSP2_UDC_MMIO_SIZE / 4)
#define PSP2_UDC_ENDPOINTS       8
#define PSP2_UDC_FIFO_SIZE       2048

#define UDC_BRIDGE_INT_STATUS    0x024
#define UDC_BRIDGE_STATE         0x038
#define UDC_DMA_INT_STATUS       0x004
#define UDC_DMA_EP_BASE(ep)      (0x400 + (ep) * 0x100)
#define UDC_DMA_BUSY(ep)         (UDC_DMA_EP_BASE(ep) + 0x04)
#define UDC_DMA_CONTROL(ep)      (UDC_DMA_EP_BASE(ep) + 0x08)
#define UDC_DMA_STATUS(ep)       (UDC_DMA_EP_BASE(ep) + 0x0c)
#define UDC_DMA_CONFIG(ep)       (UDC_DMA_EP_BASE(ep) + 0x10)
#define UDC_DMA_DESCRIPTOR(ep)   (UDC_DMA_EP_BASE(ep) + 0x18)
#define UDC_DMA_ACTUAL(ep)       (UDC_DMA_EP_BASE(ep) + 0x28)

#define UDC_DMA_CONTROL_RUN      1
#define UDC_DMA_CONTROL_CANCEL   2
#define UDC_DMA_STATUS_COMPLETE  1
#define UDC_DMA_STATUS_STOPPED   (1u << 18)
#define UDC_DMA_MAX_DESCRIPTORS  128
#define UDC_DMA_MAX_TRANSFER     (16 * 1024 * 1024)

#define UDC2_ADR                 0x200
#define UDC2_FRM                 0x204
#define UDC2_TMD                 0x208
#define UDC2_CMD                 0x20c
#define UDC2_BRQ                 0x210
#define UDC2_WVL                 0x214
#define UDC2_WIDX                0x218
#define UDC2_WLGTH               0x21c
#define UDC2_INT                 0x220
#define UDC2_INT_EP              0x224
#define UDC2_INT_EP_MASK         0x228
#define UDC2_INT_RX_ZERO         0x22c
#define UDC2_EP_BASE             0x230
#define UDC2_EP_STRIDE           0x010
#define UDC2_INT_NAK             0x330
#define UDC2_INT_NAK_MASK        0x334

#define UDC2_EP_MSZ(ep)          (UDC2_EP_BASE + (ep) * UDC2_EP_STRIDE)
#define UDC2_EP_STS(ep)          (UDC2_EP_MSZ(ep) + 4)
#define UDC2_EP_DSZ(ep)          (UDC2_EP_MSZ(ep) + 8)
#define UDC2_EP_FIFO(ep)         (UDC2_EP_MSZ(ep) + 12)

#define UDC2_ADR_SPEED_FS        (1u << 12)
#define UDC2_ADR_DEFAULT         (1u << 8)
#define UDC2_EP_DSET             (1u << 12)
#define UDC2_EP_TX_ZERO          (1u << 15)
#define UDC2_EP_STATUS_MASK      (7u << 9)
#define UDC2_EP_STATUS_STALL     (3u << 9)
#define UDC2_EP_STATUS_INVALID   (7u << 9)
#define UDC2_EP_DISABLE          (1u << 8)
#define UDC2_EP_TOGGLE_MASK      (3u << 12)

struct Psp2UdcState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq dma_irq;

    uint32_t bus;
    bool held_in_reset;
    bool ready;                 /* USB_Ready given since the last reset */
    bool setup_fin;             /* Setup_Fin given since the last SETUP */
    uint32_t regs[PSP2_UDC_REG_WORDS];
    uint8_t fifo[PSP2_UDC_ENDPOINTS * PSP2_UDC_FIFO_SIZE];
    uint16_t fifo_len[PSP2_UDC_ENDPOINTS];
};

static DeviceState *psp2_udc_devices[3];

static inline uint32_t *psp2_udc_reg(Psp2UdcState *s, hwaddr offset)
{
    return &s->regs[offset >> 2];
}

static bool psp2_udc_endpoint_offset(hwaddr offset, unsigned *ep,
                                     unsigned *field)
{
    hwaddr relative;

    if (offset < UDC2_EP_BASE || offset >= UDC2_EP_BASE +
        PSP2_UDC_ENDPOINTS * UDC2_EP_STRIDE) {
        return false;
    }
    relative = offset - UDC2_EP_BASE;
    *ep = relative / UDC2_EP_STRIDE;
    *field = relative % UDC2_EP_STRIDE;
    return true;
}

static void psp2_udc_sync_summary(Psp2UdcState *s)
{
    uint32_t core = s->regs[UDC2_INT >> 2];
    uint32_t ep = s->regs[UDC2_INT_EP >> 2];
    uint32_t ep_mask = s->regs[UDC2_INT_EP_MASK >> 2];
    uint32_t rx_zero = s->regs[UDC2_INT_RX_ZERO >> 2];
    uint32_t nak = s->regs[UDC2_INT_NAK >> 2];
    uint32_t nak_mask = s->regs[UDC2_INT_NAK_MASK >> 2];
    uint32_t pending;

    if (ep & ~ep_mask & 0xff) {
        core |= 1u << 6;
    } else {
        core &= ~(1u << 6);
    }
    if (rx_zero & ~ep_mask & 0xff) {
        core |= 1u << 3;
    } else {
        core &= ~(1u << 3);
    }
    if (nak & ~nak_mask & 0xff) {
        core |= 1u << 7;
    } else {
        core &= ~(1u << 7);
    }
    s->regs[UDC2_INT >> 2] = core;

    pending = (core & 0xff) & ~((core >> 8) & 0xff);
    pending |= s->regs[UDC_BRIDGE_INT_STATUS >> 2] & 0x003f0000;
    qemu_set_irq(s->irq, pending != 0);
    qemu_set_irq(s->dma_irq,
                 (s->regs[UDC_DMA_INT_STATUS >> 2] & 0xfe) != 0);
}

static bool psp2_udc_dma_offset(hwaddr offset, unsigned *ep,
                                unsigned *field)
{
    unsigned candidate;

    if (offset < UDC_DMA_EP_BASE(1) ||
        offset >= UDC_DMA_EP_BASE(PSP2_UDC_ENDPOINTS)) {
        return false;
    }
    candidate = (offset - 0x400) >> 8;
    if (candidate == 0 || candidate >= PSP2_UDC_ENDPOINTS) {
        return false;
    }
    *ep = candidate;
    *field = offset & 0xff;
    return true;
}

static bool psp2_udc_dma_active(Psp2UdcState *s, unsigned ep)
{
    return (s->regs[UDC_DMA_BUSY(ep) >> 2] & 1) &&
           s->regs[UDC_DMA_CONTROL(ep) >> 2] == UDC_DMA_CONTROL_RUN;
}

static void psp2_udc_dma_cancel(Psp2UdcState *s, unsigned ep)
{
    s->regs[UDC_DMA_BUSY(ep) >> 2] &= ~1u;
    s->regs[UDC_DMA_CONTROL(ep) >> 2] = UDC_DMA_CONTROL_CANCEL;
}

static void psp2_udc_dma_start(Psp2UdcState *s, unsigned ep)
{
    uint32_t descriptor = s->regs[UDC_DMA_DESCRIPTOR(ep) >> 2];

    s->regs[UDC_DMA_CONTROL(ep) >> 2] = UDC_DMA_CONTROL_RUN;
    s->regs[UDC_DMA_ACTUAL(ep) >> 2] = 0;
    if (!descriptor || descriptor == UINT32_MAX) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.udc%u: endpoint %u starts DMA without a descriptor\n",
                      s->bus, ep);
        s->regs[UDC_DMA_CONTROL(ep) >> 2] = 0;
        s->regs[UDC_DMA_STATUS(ep) >> 2] |= 1u << 6;
        s->regs[UDC_DMA_INT_STATUS >> 2] |= 1u << ep;
        psp2_udc_sync_summary(s);
        return;
    }
    s->regs[UDC_DMA_BUSY(ep) >> 2] |= 1;
}

static void psp2_udc_fifo_clear(Psp2UdcState *s, unsigned ep)
{
    s->fifo_len[ep] = 0;
    s->regs[UDC2_EP_DSZ(ep) >> 2] = 0;
    s->regs[UDC2_EP_MSZ(ep) >> 2] &= ~(UDC2_EP_DSET |
                                                UDC2_EP_TX_ZERO);
}

static void psp2_udc_command(Psp2UdcState *s, uint32_t value)
{
    unsigned ep = (value >> 4) & 0xf;
    unsigned command = value & 0xf;
    uint32_t *status;
    unsigned n;

    s->regs[UDC2_CMD >> 2] = value & 0x00008fff;
    if (ep >= PSP2_UDC_ENDPOINTS) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.udc%u: command %x for absent endpoint %u\n",
                      s->bus, command, ep);
        return;
    }
    status = psp2_udc_reg(s, UDC2_EP_STS(ep));

    switch (command) {
    case 0x1: /* Setup_Fin: lets the status stage complete */
        s->setup_fin = true;
        break;
    case 0x2: /* Set_DATA0 */
        *status &= ~UDC2_EP_TOGGLE_MASK;
        break;
    case 0x3: /* EP_Reset */
        *status &= ~(UDC2_EP_TOGGLE_MASK | UDC2_EP_STATUS_MASK |
                     UDC2_EP_DISABLE);
        psp2_udc_fifo_clear(s, ep);
        break;
    case 0x4: /* EP_Stall */
        *status = (*status & ~UDC2_EP_STATUS_MASK) |
                  UDC2_EP_STATUS_STALL;
        break;
    case 0x5: /* EP_Invalid */
        if (ep != 0) {
            *status = (*status & ~UDC2_EP_STATUS_MASK) |
                      UDC2_EP_STATUS_INVALID;
        }
        break;
    case 0x7: /* EP_Disable */
        if (ep != 0) {
            *status |= UDC2_EP_DISABLE;
        }
        break;
    case 0x8: /* EP_Enable */
        if (ep != 0) {
            *status &= ~UDC2_EP_DISABLE;
        }
        break;
    case 0x9: /* All_EP_Invalid */
        for (n = 1; n < PSP2_UDC_ENDPOINTS; n++) {
            uint32_t *ep_status = psp2_udc_reg(s, UDC2_EP_STS(n));
            *ep_status = (*ep_status & ~UDC2_EP_STATUS_MASK) |
                         UDC2_EP_STATUS_INVALID;
            psp2_udc_fifo_clear(s, n);
        }
        break;
    case 0xa: /* USB_Ready: pulls DP up, so a host sees the device connect */
        s->regs[UDC2_ADR >> 2] &= ~((7u << 8) | 0x7f);
        s->regs[UDC2_ADR >> 2] |= UDC2_ADR_DEFAULT;
        s->ready = true;
        break;
    case 0xb: /* Setup_Received */
        *status &= ~(1u << 15); /* ep0_mask */
        break;
    case 0xc: /* EP_EOP */
        s->regs[UDC2_EP_MSZ(ep) >> 2] |= UDC2_EP_DSET;
        break;
    case 0xd: /* EP_FIFO_Clear */
        psp2_udc_fifo_clear(s, ep);
        break;
    case 0xe: /* EP_TX_0DATA */
        s->regs[UDC2_EP_MSZ(ep) >> 2] |= UDC2_EP_TX_ZERO;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.udc%u: reserved UDC2 command %x\n",
                      s->bus, command);
        break;
    }
}

static uint64_t psp2_udc_fifo_read(Psp2UdcState *s, unsigned ep,
                                   unsigned size)
{
    uint8_t *fifo = &s->fifo[ep * PSP2_UDC_FIFO_SIZE];
    uint64_t value = 0;
    unsigned take = MIN(MIN(size, 2), s->fifo_len[ep]);
    unsigned n;

    for (n = 0; n < take; n++) {
        value |= (uint64_t)fifo[n] << (n * 8);
    }
    memmove(fifo, fifo + take, s->fifo_len[ep] - take);
    s->fifo_len[ep] -= take;
    s->regs[UDC2_EP_DSZ(ep) >> 2] = s->fifo_len[ep];
    if (!s->fifo_len[ep]) {
        s->regs[UDC2_EP_MSZ(ep) >> 2] &= ~UDC2_EP_DSET;
    }
    return value;
}

static void psp2_udc_fifo_write(Psp2UdcState *s, unsigned ep,
                                uint64_t value, unsigned size)
{
    uint8_t *fifo = &s->fifo[ep * PSP2_UDC_FIFO_SIZE];
    unsigned available = PSP2_UDC_FIFO_SIZE - s->fifo_len[ep];
    unsigned put = MIN(MIN(size, 2), available);
    unsigned n;
    uint32_t max_packet;

    for (n = 0; n < put; n++) {
        fifo[s->fifo_len[ep]++] = value >> (n * 8);
    }
    s->regs[UDC2_EP_DSZ(ep) >> 2] = s->fifo_len[ep];
    max_packet = s->regs[UDC2_EP_MSZ(ep) >> 2] &
                 (ep == 0 ? 0x7f : 0x7ff);
    if (max_packet && s->fifo_len[ep] >= max_packet) {
        s->regs[UDC2_EP_MSZ(ep) >> 2] |= UDC2_EP_DSET;
    }
}

typedef struct Psp2UdcDmaDescriptor {
    uint32_t control;
    uint32_t address;
    uint32_t length;
    uint32_t next;
} Psp2UdcDmaDescriptor;

static bool psp2_udc_dma_descriptor(uint32_t pa,
                                    Psp2UdcDmaDescriptor *descriptor)
{
    uint8_t raw[16];

    if (address_space_read(&address_space_memory, pa,
                           MEMTXATTRS_UNSPECIFIED, raw, sizeof(raw)) !=
        MEMTX_OK) {
        return false;
    }
    descriptor->control = ldl_le_p(raw);
    descriptor->address = ldl_le_p(raw + 4);
    descriptor->length = ldl_le_p(raw + 8);
    descriptor->next = ldl_le_p(raw + 12);
    return true;
}

static void psp2_udc_dma_complete(Psp2UdcState *s, unsigned ep,
                                  uint32_t status)
{
    s->regs[UDC_DMA_BUSY(ep) >> 2] &= ~1u;
    s->regs[UDC_DMA_CONTROL(ep) >> 2] = 0;
    s->regs[UDC_DMA_STATUS(ep) >> 2] |= status;
    s->regs[UDC_DMA_INT_STATUS >> 2] |= 1u << ep;
    s->regs[UDC2_INT_EP >> 2] |= 1u << ep;
    psp2_udc_sync_summary(s);
}

/* Whether @length bytes for OUT endpoint @ep end with a short or zero-length packet. */
static bool psp2_udc_short_packet(Psp2UdcState *s, unsigned ep, size_t length)
{
    uint32_t max_packet = s->regs[UDC2_EP_MSZ(ep) >> 2] & 0x7ff;

    return !length || (max_packet && length % max_packet);
}

/*
 * Move one host transaction through the descriptor chain prepared by
 * udcd.skprx.  The driver uses four little-endian words per descriptor:
 * control, buffer PA, byte count and next-descriptor PA.  The controller keeps
 * the descriptor pointer stable while +0x28 reports progress, which also lets
 * a transfer span several USB packets.
 */
static int psp2_udc_dma_transfer(Psp2UdcState *s, unsigned ep, bool device_in,
                                 uint8_t *data, size_t length)
{
    uint32_t pa = s->regs[UDC_DMA_DESCRIPTOR(ep) >> 2];
    uint32_t skip = s->regs[UDC_DMA_ACTUAL(ep) >> 2];
    uint32_t total = 0;
    size_t moved = 0;
    unsigned count;

    if (!psp2_udc_dma_active(s, ep)) {
        return -EAGAIN;
    }
    if (!!(s->regs[UDC2_EP_STS(ep) >> 2] & (1u << 7)) != device_in) {
        return -EPIPE;
    }

    for (count = 0; count < UDC_DMA_MAX_DESCRIPTORS; count++) {
        Psp2UdcDmaDescriptor descriptor;
        uint32_t offset;
        size_t amount;
        MemTxResult result;

        if (!pa || pa == UINT32_MAX ||
            !psp2_udc_dma_descriptor(pa, &descriptor) ||
            descriptor.length > UDC_DMA_MAX_TRANSFER - total) {
            psp2_udc_dma_complete(s, ep, 1u << 6);
            return moved ? moved : -EFAULT;
        }
        total += descriptor.length;
        if (skip >= descriptor.length) {
            skip -= descriptor.length;
        } else {
            offset = skip;
            skip = 0;
            amount = MIN(length - moved,
                         (size_t)descriptor.length - offset);
            if (amount) {
                if (device_in) {
                    result = address_space_read(&address_space_memory,
                                                descriptor.address + offset,
                                                MEMTXATTRS_UNSPECIFIED,
                                                data + moved, amount);
                } else {
                    result = address_space_write(&address_space_memory,
                                                 descriptor.address + offset,
                                                 MEMTXATTRS_UNSPECIFIED,
                                                 data + moved, amount);
                }
                if (result != MEMTX_OK) {
                    psp2_udc_dma_complete(s, ep, 1u << 6);
                    return moved ? moved : -EFAULT;
                }
                moved += amount;
            }
        }
        if (descriptor.next == UINT32_MAX) {
            break;
        }
        pa = descriptor.next;
    }

    s->regs[UDC_DMA_ACTUAL(ep) >> 2] += moved;
    /*
     * A transfer ends when its buffers are full or, receiving, at a short or
     * zero-length packet (USB 2.0 5.3.2); udcd then takes the byte count from
     * +0x28 (udcd.skprx 0x81005a1c).
     */
    if (s->regs[UDC_DMA_ACTUAL(ep) >> 2] >= total ||
        (!device_in && psp2_udc_short_packet(s, ep, length))) {
        psp2_udc_dma_complete(s, ep, UDC_DMA_STATUS_COMPLETE);
    }
    return moved;
}

static Psp2UdcState *psp2_udc_host_controller(unsigned bus)
{
    Psp2UdcState *s;

    if (bus >= ARRAY_SIZE(psp2_udc_devices) || !psp2_udc_devices[bus]) {
        return NULL;
    }
    s = PSP2_UDC(psp2_udc_devices[bus]);
    return s->held_in_reset ? NULL : s;
}

void psp2_udc_host_bus_reset(unsigned bus, bool asserted, bool high_speed)
{
    Psp2UdcState *s = psp2_udc_host_controller(bus);
    unsigned ep;

    if (!s) {
        return;
    }
    if (asserted) {
        memset(&s->regs[UDC2_ADR >> 2], 0,
               UDC2_INT_NAK_MASK + 4 - UDC2_ADR);
        memset(s->fifo, 0, sizeof(s->fifo));
        memset(s->fifo_len, 0, sizeof(s->fifo_len));
        s->regs[UDC2_ADR >> 2] = (high_speed ? 2u : 1u) << 12;
        s->regs[UDC2_ADR >> 2] |= UDC2_ADR_DEFAULT;
        s->regs[UDC2_FRM >> 2] = 2u << 12;
        s->regs[UDC2_EP_MSZ(0) >> 2] = 0x40;
        s->regs[UDC_DMA_INT_STATUS >> 2] = 0;
        for (ep = 1; ep < PSP2_UDC_ENDPOINTS; ep++) {
            s->regs[UDC2_EP_STS(ep) >> 2] = UDC2_EP_STATUS_INVALID;
            s->regs[UDC_DMA_BUSY(ep) >> 2] = 0;
            s->regs[UDC_DMA_CONTROL(ep) >> 2] = 0;
            s->regs[UDC_DMA_STATUS(ep) >> 2] = 0;
            s->regs[UDC_DMA_ACTUAL(ep) >> 2] = 0;
        }
        s->regs[UDC_BRIDGE_INT_STATUS >> 2] |= 1u << 16;
    } else {
        s->regs[UDC_BRIDGE_INT_STATUS >> 2] |= 1u << 17;
    }
    psp2_udc_sync_summary(s);
}

bool psp2_udc_host_connected(unsigned bus)
{
    Psp2UdcState *s = psp2_udc_host_controller(bus);

    return s && s->ready;
}

int psp2_udc_host_setup(unsigned bus, const uint8_t setup[8])
{
    Psp2UdcState *s = psp2_udc_host_controller(bus);

    if (!s) {
        return -ENODEV;
    }
    psp2_udc_fifo_clear(s, 0);
    s->setup_fin = false;
    s->regs[UDC2_BRQ >> 2] = lduw_le_p(setup);
    s->regs[UDC2_WVL >> 2] = lduw_le_p(setup + 2);
    s->regs[UDC2_WIDX >> 2] = lduw_le_p(setup + 4);
    s->regs[UDC2_WLGTH >> 2] = lduw_le_p(setup + 6);
    s->regs[UDC2_EP_STS(0) >> 2] &=
        ~(UDC2_EP_STATUS_MASK | UDC2_EP_TOGGLE_MASK);
    s->regs[UDC2_EP_STS(0) >> 2] |= 1u << 15;
    s->regs[UDC2_INT >> 2] |= 1u << 0;
    psp2_udc_sync_summary(s);
    return 0;
}

static bool psp2_udc_stalled(Psp2UdcState *s, unsigned ep)
{
    return (s->regs[UDC2_EP_STS(ep) >> 2] & UDC2_EP_STATUS_MASK) ==
           UDC2_EP_STATUS_STALL;
}

/* A SETUP that the driver has not yet taken with Setup_Received. */
static bool psp2_udc_setup_pending(Psp2UdcState *s)
{
    return s->regs[UDC2_EP_STS(0) >> 2] & (1u << 15);
}

/*
 * An endpoint the driver set to direct access (EPx_Status bus_sel, bit 14)
 * moves data only through the DMA bridge, so it NAKs while no transfer is
 * armed.  udcd sets bus_sel on every endpoint but EP0 (udcd.skprx 0x81006370).
 */
static int psp2_udc_direct_transfer(Psp2UdcState *s, unsigned ep, bool device_in,
                                    uint8_t *data, size_t length)
{
    if (psp2_udc_stalled(s, ep)) {
        return -EPIPE;
    }
    return psp2_udc_dma_transfer(s, ep, device_in, data, length);
}

static bool psp2_udc_direct_access(Psp2UdcState *s, unsigned ep)
{
    return ep && (s->regs[UDC2_EP_STS(ep) >> 2] & (1u << 14));
}

int psp2_udc_host_out(unsigned bus, unsigned ep, const uint8_t *data,
                      size_t length)
{
    Psp2UdcState *s = psp2_udc_host_controller(bus);
    uint8_t *fifo;
    size_t amount;
    int result;

    if (!s || ep >= PSP2_UDC_ENDPOINTS) {
        return -ENODEV;
    }
    if (psp2_udc_direct_access(s, ep)) {
        return psp2_udc_direct_transfer(s, ep, false, (uint8_t *)data, length);
    }
    if (ep == 0) {
        if (psp2_udc_stalled(s, 0)) {
            return -EPIPE;
        }
        /*
         * A control write's data stage NAKs until the driver has taken the
         * SETUP (Setup_Received clears ep0_mask), as the read's IN tokens do:
         * udcd queues the receive for it while it dispatches the SETUP.
         */
        if (psp2_udc_setup_pending(s)) {
            return -EAGAIN;
        }
    }
    fifo = &s->fifo[ep * PSP2_UDC_FIFO_SIZE];
    amount = MIN(length, (size_t)PSP2_UDC_FIFO_SIZE - s->fifo_len[ep]);
    memcpy(fifo + s->fifo_len[ep], data, amount);
    s->fifo_len[ep] += amount;
    s->regs[UDC2_EP_DSZ(ep) >> 2] = s->fifo_len[ep];
    s->regs[UDC2_EP_MSZ(ep) >> 2] |= UDC2_EP_DSET;
    if (!length) {
        s->regs[UDC2_INT_RX_ZERO >> 2] |= 1u << ep;
        s->regs[UDC2_CMD >> 2] =
            (s->regs[UDC2_CMD >> 2] & ~0xf00u) | (ep << 8);
    }
    if (ep) {
        s->regs[UDC2_INT_EP >> 2] |= 1u << ep;
    } else {
        s->regs[UDC2_INT >> 2] |= 1u << 5;
    }
    psp2_udc_sync_summary(s);
    result = amount;
    return result;
}

int psp2_udc_host_in(unsigned bus, unsigned ep, uint8_t *data,
                     size_t length)
{
    Psp2UdcState *s = psp2_udc_host_controller(bus);
    uint8_t *fifo;
    size_t amount;

    if (!s || ep >= PSP2_UDC_ENDPOINTS) {
        return -ENODEV;
    }
    if (psp2_udc_direct_access(s, ep)) {
        return psp2_udc_direct_transfer(s, ep, true, data, length);
    }
    if (ep == 0) {
        if (psp2_udc_stalled(s, 0)) {
            return -EPIPE;
        }
        /*
         * The IN token NAKs until the driver has finished a packet: a full
         * FIFO, EP_EOP or EP_TX_0DATA.  udcd writes a data stage's first packet
         * when the request is queued (udcd.skprx 0x81007ebc) and each further
         * one on i_ep0, which reading a packet raises.
         */
        if (psp2_udc_setup_pending(s) ||
            !(s->regs[UDC2_EP_MSZ(0) >> 2] & (UDC2_EP_DSET | UDC2_EP_TX_ZERO))) {
            return -EAGAIN;
        }
    }
    fifo = &s->fifo[ep * PSP2_UDC_FIFO_SIZE];
    amount = MIN(length, (size_t)s->fifo_len[ep]);
    memcpy(data, fifo, amount);
    memmove(fifo, fifo + amount, s->fifo_len[ep] - amount);
    s->fifo_len[ep] -= amount;
    s->regs[UDC2_EP_DSZ(ep) >> 2] = s->fifo_len[ep];
    if (!s->fifo_len[ep]) {
        s->regs[UDC2_EP_MSZ(ep) >> 2] &=
            ~(UDC2_EP_DSET | UDC2_EP_TX_ZERO);
    }
    if (ep) {
        s->regs[UDC2_INT_EP >> 2] |= 1u << ep;
    } else {
        s->regs[UDC2_INT >> 2] |= 1u << 5;
    }
    psp2_udc_sync_summary(s);
    return amount;
}

int psp2_udc_host_status(unsigned bus)
{
    Psp2UdcState *s = psp2_udc_host_controller(bus);

    if (!s) {
        return -ENODEV;
    }
    if (psp2_udc_stalled(s, 0)) {
        return -EPIPE;
    }
    if (psp2_udc_setup_pending(s)) {
        return -EAGAIN;
    }
    /*
     * UDC2 NAKs the status stage until the driver answers the request with
     * Setup_Fin, and reports each NAK as i_status_nak (INT bit 1); udcd uses
     * that interrupt to finish requests that carry no data stage
     * (udcd.skprx 0x810076d0, INT bit 1).  Only once Setup_Fin has been given
     * does the handshake go through and raise i_status (INT bit 2).
     */
    if (!s->setup_fin) {
        s->regs[UDC2_INT >> 2] |= 1u << 1;
        psp2_udc_sync_summary(s);
        return -EAGAIN;
    }
    s->regs[UDC2_INT >> 2] |= 1u << 2;
    psp2_udc_sync_summary(s);
    return 0;
}

static uint64_t psp2_udc_read(void *opaque, hwaddr offset, unsigned size)
{
    Psp2UdcState *s = opaque;
    hwaddr aligned = offset & ~3;
    unsigned ep, field;
    uint32_t value;

    if (offset >= PSP2_UDC_MMIO_SIZE) {
        return 0;
    }
    if (psp2_udc_endpoint_offset(aligned, &ep, &field) && field == 0xc) {
        return psp2_udc_fifo_read(s, ep, size);
    }

    if (aligned == UDC_BRIDGE_INT_STATUS) {
        value = s->regs[aligned >> 2] & 0x003f0000;
        value |= s->regs[UDC2_INT >> 2] & 0xff;
    } else {
        value = s->regs[aligned >> 2];
    }
    return extract64(value, (offset & 3) * 8, size * 8);
}

static void psp2_udc_write_word(Psp2UdcState *s, hwaddr offset,
                                uint32_t value)
{
    unsigned ep, field;

    if (psp2_udc_dma_offset(offset, &ep, &field)) {
        if (field == 0x04 || field == 0x28) {
            return;
        }
        if (field == 0x08) {
            if (value == UDC_DMA_CONTROL_RUN) {
                psp2_udc_dma_start(s, ep);
            } else if (value == UDC_DMA_CONTROL_CANCEL) {
                psp2_udc_dma_cancel(s, ep);
            } else if (!(value & UDC_DMA_CONTROL_RUN) && psp2_udc_dma_active(s, ep)) {
                /*
                 * udcd stops a busy channel by clearing RUN and leaves its
                 * request to the DMA interrupt (UdcdAbortEndpoint 0x81006260),
                 * whose status bit 18 completes it as cancelled and clears the
                 * endpoint's transfer state (UdcdDmaIntrHandler 0x81006f90).
                 * A host that stops reading mid-transfer (uvcvideo's
                 * CLEAR_FEATURE(HALT) at stream off) leaves it so.
                 */
                psp2_udc_dma_complete(s, ep, UDC_DMA_STATUS_STOPPED);
            } else {
                s->regs[offset >> 2] = value;
            }
            return;
        }
        if (field == 0x0c) {
            s->regs[offset >> 2] &= ~value;
            if (!s->regs[offset >> 2]) {
                s->regs[UDC_DMA_INT_STATUS >> 2] &= ~(1u << ep);
            }
            psp2_udc_sync_summary(s);
            return;
        }
    }

    if (offset == UDC2_CMD) {
        psp2_udc_command(s, value);
        return;
    }
    if (offset == UDC2_ADR) {
        const uint32_t writable = (1u << 14) | (7u << 8) | 0x7f;

        s->regs[offset >> 2] = (s->regs[offset >> 2] & ~writable) |
                                (value & writable);
        return;
    }
    if (offset == UDC2_TMD) {
        s->regs[offset >> 2] = value & 0xff;
        return;
    }
    if (offset == UDC2_INT) {
        uint32_t old = s->regs[offset >> 2];

        old &= ~(value & 0xff);
        old = (old & ~0xff00u) | (value & 0xff00u);
        if (value & (1u << 7)) {
            s->regs[UDC2_INT_NAK >> 2] = 0;
        }
        if (value & (1u << 6)) {
            s->regs[UDC2_INT_EP >> 2] = 0;
        }
        if (value & (1u << 3)) {
            s->regs[UDC2_INT_RX_ZERO >> 2] = 0;
        }
        s->regs[offset >> 2] = old;
        psp2_udc_sync_summary(s);
        return;
    }
    if (offset == UDC2_INT_EP || offset == UDC2_INT_RX_ZERO ||
        offset == UDC2_INT_NAK) {
        s->regs[offset >> 2] &= ~(value & 0xff);
        psp2_udc_sync_summary(s);
        return;
    }
    if (offset == UDC2_INT_EP_MASK || offset == UDC2_INT_NAK_MASK) {
        s->regs[offset >> 2] = value & 0xff;
        psp2_udc_sync_summary(s);
        return;
    }
    if (offset == UDC_BRIDGE_INT_STATUS) {
        s->regs[offset >> 2] &= ~(value & 0x003f0000);
        psp2_udc_sync_summary(s);
        return;
    }
    if (psp2_udc_endpoint_offset(offset, &ep, &field)) {
        if (field == 0) {
            uint32_t writable = ep == 0 ? 0x107f : 0x07ff;
            s->regs[offset >> 2] = (s->regs[offset >> 2] & ~writable) |
                                    (value & writable);
            return;
        }
        if (field == 4 && ep != 0) {
            const uint32_t writable = (1u << 15) | (1u << 14) |
                                      (1u << 7) | 0xf;
            s->regs[offset >> 2] = (s->regs[offset >> 2] & ~writable) |
                                    (value & writable);
            return;
        }
        if (field == 8) {
            return; /* FIFO size is read-only. */
        }
    }
    if (offset == UDC2_FRM || offset == UDC2_BRQ || offset == UDC2_WVL ||
        offset == UDC2_WIDX || offset == UDC2_WLGTH) {
        return;
    }
    s->regs[offset >> 2] = value;
}

static void psp2_udc_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    Psp2UdcState *s = opaque;
    hwaddr aligned = offset & ~3;
    unsigned ep, field;
    uint32_t word;

    if (offset >= PSP2_UDC_MMIO_SIZE) {
        return;
    }
    if (psp2_udc_endpoint_offset(aligned, &ep, &field) && field == 0xc) {
        psp2_udc_fifo_write(s, ep, value, size);
        return;
    }
    word = s->regs[aligned >> 2];
    word = deposit32(word, (offset & 3) * 8, size * 8, value);
    psp2_udc_write_word(s, aligned, word);
}

static const MemoryRegionOps psp2_udc_ops = {
    .read = psp2_udc_read,
    .write = psp2_udc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 8,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void psp2_udc_reset(DeviceState *dev)
{
    Psp2UdcState *s = PSP2_UDC(dev);
    unsigned ep;

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->fifo, 0, sizeof(s->fifo));
    memset(s->fifo_len, 0, sizeof(s->fifo_len));
    s->ready = false;
    s->setup_fin = false;
    s->regs[UDC2_ADR >> 2] = UDC2_ADR_SPEED_FS;
    s->regs[UDC2_FRM >> 2] = 2u << 12; /* frame state: Lost */
    s->regs[UDC2_EP_MSZ(0) >> 2] = 0x40;
    for (ep = 1; ep < PSP2_UDC_ENDPOINTS; ep++) {
        s->regs[UDC2_EP_STS(ep) >> 2] = UDC2_EP_STATUS_INVALID;
    }
    qemu_set_irq(s->irq, false);
    qemu_set_irq(s->dma_irq, false);
}

void psp2_udc_set_reset(unsigned bus, bool asserted)
{
    Psp2UdcState *s;

    if (bus >= 3 || !psp2_udc_devices[bus]) {
        return;
    }
    s = PSP2_UDC(psp2_udc_devices[bus]);
    if (asserted && !s->held_in_reset) {
        device_cold_reset(DEVICE(s));
    }
    s->held_in_reset = asserted;
}

static void psp2_udc_realize(DeviceState *dev, Error **errp)
{
    Psp2UdcState *s = PSP2_UDC(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &psp2_udc_ops, s,
                          TYPE_PSP2_UDC, PSP2_UDC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->dma_irq);
}

static const VMStateDescription vmstate_psp2_udc = {
    .name = "psp2.udc",
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(bus, Psp2UdcState),
        VMSTATE_BOOL(held_in_reset, Psp2UdcState),
        VMSTATE_BOOL_V(ready, Psp2UdcState, 2),
        VMSTATE_BOOL_V(setup_fin, Psp2UdcState, 2),
        VMSTATE_UINT32_ARRAY(regs, Psp2UdcState, PSP2_UDC_REG_WORDS),
        VMSTATE_BUFFER(fifo, Psp2UdcState),
        VMSTATE_UINT16_ARRAY(fifo_len, Psp2UdcState, PSP2_UDC_ENDPOINTS),
        VMSTATE_END_OF_LIST()
    },
};

static const Property psp2_udc_properties[] = {
    DEFINE_PROP_UINT32("bus", Psp2UdcState, bus, 0),
};

static void psp2_udc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = psp2_udc_realize;
    device_class_set_legacy_reset(dc, psp2_udc_reset);
    dc->vmsd = &vmstate_psp2_udc;
    device_class_set_props(dc, psp2_udc_properties);
}

static const TypeInfo psp2_udc_type_info = {
    .name = TYPE_PSP2_UDC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Psp2UdcState),
    .class_init = psp2_udc_class_init,
};

static void psp2_udc_register_types(void)
{
    type_register_static(&psp2_udc_type_info);
}

type_init(psp2_udc_register_types)

void psp2_add_udcs(MemoryRegion *sysmem, qemu_irq *pic)
{
    static const hwaddr base[] = { 0xe40c0000, 0xe40d0000 };
    static const unsigned bus[] = { 1, 2 };
    static const unsigned irq[] = { 0x97, 0x9b };
    unsigned n;

    for (n = 0; n < ARRAY_SIZE(base); n++) {
        DeviceState *dev = qdev_new(TYPE_PSP2_UDC);
        SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

        qdev_prop_set_uint32(dev, "bus", bus[n]);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, base[n]);
        sysbus_connect_irq(sbd, 0, PSP2_IRQ(pic, irq[n]));
        sysbus_connect_irq(sbd, 1, PSP2_IRQ(pic, irq[n] + 1));
        psp2_udc_devices[bus[n]] = dev;
        PSP2_UDC(dev)->held_in_reset = true;
    }
}
