/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * DevKit CP board (GROVER): EMMA Mobile1-S USB 2.0 device controller.
 *
 * The controller at 0x60000000 has the ChipIdea/ARC device register layout
 * from +0x088 on and a ULPI PHY behind its viewport.  The model follows what
 * the mp200_udc Linux driver does with it:
 * endpoint queue heads (dQH) in a list at ENDPOINTLISTADDR, chains of transfer
 * descriptors (dTD) that ENDPTPRIME starts, completion through ENDPTCOMPLETE
 * and USBSTS, and setup packets in the ep0 OUT queue head.
 *
 * The queue heads and descriptors are read and written in the address space
 * of the "memory" link.  A descriptor is {next (bit 0 ends the list),
 * token = bytes << 16 | IOC 0x8000 | status, buffer pointer, page pointers};
 * status bit 7 is "active".  On completion the driver adds up the bytes each
 * descriptor of the request left unused and ORs their status bytes, so every
 * descriptor the controller finishes gets its active bit cleared.
 *
 * Whatever is at the other end of the cable is not part of the board: a host
 * drives the controller through psp2_cp_udc_*() in psp2-cp.h.
 */
#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "system/memory.h"
#include "psp2-cp.h"

OBJECT_DECLARE_SIMPLE_TYPE(Psp2CpUdcState, PSP2_CP_UDC)

#define UDC_SIZE                0x200
#define UDC_GPTIMER1LD          0x088
#define UDC_GPTIMER1CTRL        0x08C
#define UDC_USBCMD              0x140
#define UDC_USBSTS              0x144
#define UDC_USBINTR             0x148
#define UDC_FRINDEX             0x14C
#define UDC_DEVICEADDR          0x154
#define UDC_ENDPOINTLISTADDR    0x158
#define UDC_ULPI_VIEWPORT       0x170
#define UDC_PORTSC1             0x184
#define UDC_USBMODE             0x1A8
#define UDC_ENDPTSETUPSTAT      0x1AC
#define UDC_ENDPTPRIME          0x1B0
#define UDC_ENDPTFLUSH          0x1B4
#define UDC_ENDPTSTAT           0x1B8
#define UDC_ENDPTCOMPLETE       0x1BC
#define UDC_ENDPTCTRL0          0x1C0
#define UDC_ENDPTCTRL15         0x1FC

#define USBCMD_RS               BIT(0)
#define USBCMD_ATDTW            BIT(12)
#define USBCMD_SUTW             BIT(13)

#define USBSTS_UI               BIT(0)
#define USBSTS_PCI              BIT(2)
#define USBSTS_URI              BIT(6)

#define PORTSC_CCS              BIT(0)
#define PORTSC_WRITABLE         (BIT(6) | MAKE_64BIT_MASK(16, 4) | BIT(23))
#define PORTSC_PSPD_HIGH        (2 << 26)
#define PORTSC_PSPD             (3 << 26)

#define EPCTRL_RXS              BIT(0)
#define EPCTRL_RXR              BIT(6)
#define EPCTRL_RXE              BIT(7)
#define EPCTRL_TXS              BIT(16)
#define EPCTRL_TXR              BIT(22)
#define EPCTRL_TXE              BIT(23)

#define ULPI_RUN                BIT(30)
#define ULPI_RW                 BIT(29)
#define ULPI_REGS               0x19

#define DQH_SIZE                0x40
#define DQH_ZLT_OFF             BIT(29)
#define DTD_IOC                 0x8000
#define DTD_ACTIVE              0x80
#define DTD_BYTES               0x7fff0000

/* Endpoint numbering follows the ENDPT* registers: OUT n is bit n, IN n bit 16 + n. */
#define UDC_EP_BITS             32

struct Psp2CpUdcState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    MemoryRegion *memory;
    AddressSpace as;
    qemu_irq irq;

    uint32_t gptimer1ld;
    uint32_t gptimer1ctrl;
    uint32_t usbcmd;
    uint32_t usbsts;
    uint32_t usbintr;
    uint32_t deviceaddr;
    uint32_t listaddr;
    uint32_t ulpi_viewport;
    uint32_t portsc;
    uint32_t usbmode;
    uint32_t setupstat;
    uint32_t endptstat;
    uint32_t complete;
    uint32_t endptctrl[16];
    uint8_t ulpi[ULPI_REGS];

    /* The descriptor each endpoint is working through, and the bytes it moved */
    uint32_t dtd[UDC_EP_BITS];
    uint32_t moved[UDC_EP_BITS];
};

static uint32_t udc_ldl(Psp2CpUdcState *s, hwaddr addr)
{
    return address_space_ldl_le(&s->as, addr, MEMTXATTRS_UNSPECIFIED, NULL);
}

static void udc_stl(Psp2CpUdcState *s, hwaddr addr, uint32_t value)
{
    address_space_stl_le(&s->as, addr, value, MEMTXATTRS_UNSPECIFIED, NULL);
}

static void udc_update_irq(Psp2CpUdcState *s)
{
    qemu_set_irq(s->irq, (s->usbsts & s->usbintr) != 0);
}

static hwaddr udc_dqh(Psp2CpUdcState *s, unsigned bit)
{
    return (s->listaddr & ~0x7ffu) + (2 * (bit & 15) + (bit >= 16)) * DQH_SIZE;
}

static unsigned udc_max_packet(Psp2CpUdcState *s, unsigned bit)
{
    return extract32(udc_ldl(s, udc_dqh(s, bit)), 16, 11) ?: 64;
}

/* Makes @dtd the endpoint's current descriptor, copying it into the queue head's overlay. */
static void udc_activate(Psp2CpUdcState *s, unsigned bit, uint32_t dtd)
{
    hwaddr dqh = udc_dqh(s, bit);

    s->dtd[bit] = dtd;
    s->moved[bit] = 0;
    s->endptstat |= BIT(bit);
    s->usbcmd &= ~USBCMD_ATDTW;
    udc_stl(s, dqh + 4, dtd);
    udc_stl(s, dqh + 8, udc_ldl(s, dtd));
    udc_stl(s, dqh + 12, udc_ldl(s, dtd + 4));
}

static void udc_prime(Psp2CpUdcState *s, uint32_t bits)
{
    unsigned bit;
    uint32_t next;

    for (bit = 0; bit < UDC_EP_BITS; bit++) {
        if (!(bits & BIT(bit)) || s->dtd[bit]) {
            continue;
        }
        next = udc_ldl(s, udc_dqh(s, bit) + 8);
        if (!(next & 1)) {
            udc_activate(s, bit, next & ~0x1fu);
        }
    }
}

static void udc_flush(Psp2CpUdcState *s, uint32_t bits)
{
    unsigned bit;

    for (bit = 0; bit < UDC_EP_BITS; bit++) {
        if (bits & BIT(bit)) {
            s->dtd[bit] = 0;
            s->moved[bit] = 0;
        }
    }
    s->endptstat &= ~bits;
}

/*
 * Finishes the endpoint's current descriptor with @left bytes unused.  A
 * descriptor with IOC, or one a short packet ended, completes the endpoint.
 * The queue then moves to the next descriptor, or stops at the end of the list.
 */
static void udc_retire(Psp2CpUdcState *s, unsigned bit, uint32_t left,
                       bool short_packet)
{
    uint32_t dtd = s->dtd[bit];
    uint32_t token = udc_ldl(s, dtd + 4);
    uint32_t next = udc_ldl(s, dtd);

    udc_stl(s, dtd + 4, (token & ~(DTD_BYTES | 0xff)) | left << 16);
    if ((token & DTD_IOC) || short_packet) {
        s->complete |= BIT(bit);
        s->usbsts |= USBSTS_UI;
    }
    if (next & 1) {
        s->dtd[bit] = 0;
        s->moved[bit] = 0;
        s->endptstat &= ~BIT(bit);
        s->usbcmd &= ~USBCMD_ATDTW;
        udc_stl(s, udc_dqh(s, bit) + 8, next);
    } else {
        udc_activate(s, bit, next & ~0x1fu);
    }
}

/* ULPI registers 0x04 to 0x12 and 0x16 come in threes: write, set, clear. */
static void udc_ulpi_access(Psp2CpUdcState *s, uint32_t value)
{
    unsigned reg = extract32(value, 16, 8);
    unsigned base = reg;
    uint8_t data = value;

    if (reg >= 0x04 && reg <= 0x12) {
        base = reg - (reg - 0x04) % 3;
    } else if (reg >= 0x16 && reg <= 0x18) {
        base = 0x16;
    }
    if (value & ULPI_RW) {
        if (base == reg && (reg < 0x04 || (reg > 0x12 && reg < 0x16) || reg >= ULPI_REGS)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "psp2-cp.udc: ULPI write to read-only register 0x%x\n", reg);
        } else if (reg == base) {
            s->ulpi[base] = data;
        } else if (reg == base + 1) {
            s->ulpi[base] |= data;
        } else {
            s->ulpi[base] &= ~data;
        }
    } else {
        value = deposit32(value, 8, 8, base < ULPI_REGS ? s->ulpi[base] : 0);
    }
    /* The PHY answers at once. */
    s->ulpi_viewport = value & ~ULPI_RUN;
}

static void udc_ulpi_reset(Psp2CpUdcState *s)
{
    memset(s->ulpi, 0, sizeof(s->ulpi));
    s->ulpi[0x04] = 0x41;       /* Function Control */
    s->ulpi[0x0A] = 0x06;       /* OTG Control: DpPulldown, DmPulldown */
    s->ulpi[0x0D] = 0x1f;       /* USB Interrupt Enable Rising */
    s->ulpi[0x10] = 0x1f;       /* USB Interrupt Enable Falling */
}

static uint64_t udc_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2CpUdcState *s = opaque;

    switch (addr) {
    case UDC_GPTIMER1LD:
        return s->gptimer1ld;
    case UDC_GPTIMER1CTRL:
        return s->gptimer1ctrl;
    case UDC_USBCMD:
        return s->usbcmd;
    case UDC_USBSTS:
        return s->usbsts;
    case UDC_USBINTR:
        return s->usbintr;
    case UDC_FRINDEX:
        return 0;
    case UDC_DEVICEADDR:
        return s->deviceaddr;
    case UDC_ENDPOINTLISTADDR:
        return s->listaddr;
    case UDC_ULPI_VIEWPORT:
        return s->ulpi_viewport;
    case UDC_PORTSC1:
        return s->portsc;
    case UDC_USBMODE:
        return s->usbmode;
    case UDC_ENDPTSETUPSTAT:
        return s->setupstat;
    case UDC_ENDPTPRIME:
    case UDC_ENDPTFLUSH:
        return 0;
    case UDC_ENDPTSTAT:
        return s->endptstat;
    case UDC_ENDPTCOMPLETE:
        return s->complete;
    case UDC_ENDPTCTRL0 ... UDC_ENDPTCTRL15:
        if (addr & 3) {
            break;
        }
        /* The control endpoint is always enabled. */
        return s->endptctrl[(addr - UDC_ENDPTCTRL0) / 4] |
               (addr == UDC_ENDPTCTRL0 ? EPCTRL_RXE | EPCTRL_TXE : 0);
    }
    qemu_log_mask(LOG_UNIMP, "psp2-cp.udc: unimplemented read 0x%" HWADDR_PRIx "\n",
                  addr);
    return 0;
}

static void udc_write(void *opaque, hwaddr addr, uint64_t data, unsigned size)
{
    Psp2CpUdcState *s = opaque;
    uint32_t value = data;

    switch (addr) {
    case UDC_GPTIMER1LD:
        s->gptimer1ld = value;
        return;
    case UDC_GPTIMER1CTRL:
        s->gptimer1ctrl = value;
        if (value & BIT(31)) {
            qemu_log_mask(LOG_UNIMP, "psp2-cp.udc: general-purpose timer 1 started\n");
        }
        return;
    case UDC_USBCMD:
        if (value & BIT(1)) {
            qemu_log_mask(LOG_UNIMP, "psp2-cp.udc: controller reset\n");
        }
        if (!(value & USBCMD_RS)) {
            udc_flush(s, ~0u);
        }
        s->usbcmd = value & ~BIT(1);
        break;
    case UDC_USBSTS:
        s->usbsts &= ~value;
        break;
    case UDC_USBINTR:
        s->usbintr = value;
        break;
    case UDC_DEVICEADDR:
        s->deviceaddr = value;
        return;
    case UDC_ENDPOINTLISTADDR:
        s->listaddr = value;
        return;
    case UDC_ULPI_VIEWPORT:
        if (value & ULPI_RUN) {
            udc_ulpi_access(s, value);
        } else {
            s->ulpi_viewport = value;
        }
        return;
    case UDC_PORTSC1:
        s->portsc = (s->portsc & ~PORTSC_WRITABLE) | (value & PORTSC_WRITABLE);
        return;
    case UDC_USBMODE:
        s->usbmode = value;
        return;
    case UDC_ENDPTSETUPSTAT:
        s->setupstat &= ~value;
        break;
    case UDC_ENDPTPRIME:
        udc_prime(s, value);
        break;
    case UDC_ENDPTFLUSH:
        udc_flush(s, value);
        break;
    case UDC_ENDPTCOMPLETE:
        s->complete &= ~value;
        break;
    case UDC_ENDPTCTRL0 ... UDC_ENDPTCTRL15:
        if (addr & 3) {
            goto unimplemented;
        }
        /* The toggle resets act at once and read as 0. */
        s->endptctrl[(addr - UDC_ENDPTCTRL0) / 4] = value & ~(EPCTRL_RXR | EPCTRL_TXR);
        return;
    default:
        goto unimplemented;
    }
    udc_update_irq(s);
    return;

unimplemented:
    qemu_log_mask(LOG_UNIMP, "psp2-cp.udc: unimplemented write 0x%" HWADDR_PRIx
                  " = 0x%" PRIx32 "\n", addr, value);
}

static const MemoryRegionOps udc_ops = {
    .read = udc_read,
    .write = udc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .valid.max_access_size = 8,
};

bool psp2_cp_udc_running(DeviceState *dev)
{
    return PSP2_CP_UDC(dev)->usbcmd & USBCMD_RS;
}

void psp2_cp_udc_attach(DeviceState *dev, bool attached)
{
    Psp2CpUdcState *s = PSP2_CP_UDC(dev);

    if (attached) {
        s->portsc = (s->portsc & ~PORTSC_PSPD) | PORTSC_CCS | PORTSC_PSPD_HIGH;
    } else {
        s->portsc &= ~PORTSC_CCS;
    }
    s->usbsts |= USBSTS_PCI;
    udc_update_irq(s);
}

void psp2_cp_udc_bus_reset(DeviceState *dev)
{
    Psp2CpUdcState *s = PSP2_CP_UDC(dev);

    udc_flush(s, ~0u);
    s->usbsts |= USBSTS_URI | USBSTS_PCI;
    udc_update_irq(s);
}

void psp2_cp_udc_setup(DeviceState *dev, const uint8_t setup[8])
{
    Psp2CpUdcState *s = PSP2_CP_UDC(dev);

    /* A setup packet ends what the control endpoint was doing and clears its stall. */
    udc_flush(s, BIT(0) | BIT(16));
    s->endptctrl[0] &= ~(EPCTRL_RXS | EPCTRL_TXS);
    address_space_write(&s->as, udc_dqh(s, 0) + 0x28, MEMTXATTRS_UNSPECIFIED, setup, 8);
    s->setupstat |= BIT(0);
    s->usbcmd &= ~USBCMD_SUTW;
    s->usbsts |= USBSTS_UI;
    udc_update_irq(s);
}

/* -EAGAIN while the endpoint would NAK, -EPIPE while it is stalled. */
static int udc_endpoint_state(Psp2CpUdcState *s, unsigned ep, bool in)
{
    uint32_t ctrl = ep ? s->endptctrl[ep] : EPCTRL_RXE | EPCTRL_TXE | s->endptctrl[0];

    if (ep >= 16 || !(s->usbcmd & USBCMD_RS) || !(ctrl & (in ? EPCTRL_TXE : EPCTRL_RXE))) {
        return -EAGAIN;
    }
    if (ctrl & (in ? EPCTRL_TXS : EPCTRL_RXS)) {
        return -EPIPE;
    }
    return s->dtd[ep + (in ? 16 : 0)] ? 0 : -EAGAIN;
}

int psp2_cp_udc_in(DeviceState *dev, unsigned ep, uint8_t *buf, size_t size)
{
    Psp2CpUdcState *s = PSP2_CP_UDC(dev);
    unsigned bit = 16 + ep;
    int state = udc_endpoint_state(s, ep, true);
    size_t got = 0;

    if (state < 0) {
        return state;
    }
    while (s->dtd[bit]) {
        uint32_t dtd = s->dtd[bit];
        uint32_t token = udc_ldl(s, dtd + 4);
        uint32_t total = extract32(token, 16, 15);
        uint32_t avail = total - MIN(s->moved[bit], total);
        uint32_t n = MIN(avail, size - got);
        unsigned max_packet = udc_max_packet(s, bit);
        bool end;

        if (!size && total) {
            return -EPROTO;
        }
        address_space_read(&s->as, udc_ldl(s, dtd + 8) + s->moved[bit],
                           MEMTXATTRS_UNSPECIFIED, buf + got, n);
        got += n;
        s->moved[bit] += n;
        if (s->moved[bit] < total) {
            break;
        }
        /*
         * A short packet ends the transfer, and so does the zero-length
         * packet that follows a whole one unless the queue head turns it off.
         */
        end = total % max_packet || !total ||
              !(udc_ldl(s, udc_dqh(s, bit)) & DQH_ZLT_OFF);
        udc_retire(s, bit, 0, false);
        if (end || got == size) {
            break;
        }
    }
    udc_update_irq(s);
    return got;
}

int psp2_cp_udc_out(DeviceState *dev, unsigned ep, const uint8_t *data, size_t len)
{
    Psp2CpUdcState *s = PSP2_CP_UDC(dev);
    unsigned bit = ep;
    int state = udc_endpoint_state(s, ep, false);
    unsigned max_packet;
    size_t put = 0;

    if (state < 0) {
        return state;
    }
    max_packet = udc_max_packet(s, bit);
    do {
        uint32_t dtd = s->dtd[bit];
        uint32_t total, room, packet;

        if (!dtd) {
            break;
        }
        total = extract32(udc_ldl(s, dtd + 4), 16, 15);
        room = total - MIN(s->moved[bit], total);
        packet = MIN(max_packet, len - put);
        if (packet > room) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "psp2-cp.udc: OUT packet of %u bytes overflows a descriptor"
                          " with %u left\n", packet, room);
            break;
        }
        address_space_write(&s->as, udc_ldl(s, dtd + 8) + s->moved[bit],
                            MEMTXATTRS_UNSPECIFIED, data + put, packet);
        put += packet;
        s->moved[bit] += packet;
        if (packet < max_packet) {
            udc_retire(s, bit, room - packet, true);
            break;
        }
        if (s->moved[bit] == total) {
            udc_retire(s, bit, 0, false);
        }
    } while (put < len);
    udc_update_irq(s);
    return put;
}

static void udc_reset(DeviceState *dev)
{
    Psp2CpUdcState *s = PSP2_CP_UDC(dev);

    s->gptimer1ld = 0;
    s->gptimer1ctrl = 0;
    s->usbcmd = 0;
    s->usbsts = 0;
    s->usbintr = 0;
    s->deviceaddr = 0;
    s->listaddr = 0;
    s->ulpi_viewport = 0;
    s->portsc = 0;
    s->usbmode = 0;
    s->setupstat = 0;
    s->endptstat = 0;
    s->complete = 0;
    memset(s->endptctrl, 0, sizeof(s->endptctrl));
    memset(s->dtd, 0, sizeof(s->dtd));
    memset(s->moved, 0, sizeof(s->moved));
    udc_ulpi_reset(s);
    udc_update_irq(s);
}

static void udc_realize(DeviceState *dev, Error **errp)
{
    Psp2CpUdcState *s = PSP2_CP_UDC(dev);

    if (!s->memory) {
        error_setg(errp, "psp2-cp.udc: the memory link is not set");
        return;
    }
    address_space_init(&s->as, s->memory, "psp2-cp.udc");
}

static void udc_init(Object *obj)
{
    Psp2CpUdcState *s = PSP2_CP_UDC(obj);

    memory_region_init_io(&s->mmio, obj, &udc_ops, s, "psp2-cp.udc", UDC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const VMStateDescription vmstate_udc = {
    .name = "psp2-cp.udc",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(gptimer1ld, Psp2CpUdcState),
        VMSTATE_UINT32(gptimer1ctrl, Psp2CpUdcState),
        VMSTATE_UINT32(usbcmd, Psp2CpUdcState),
        VMSTATE_UINT32(usbsts, Psp2CpUdcState),
        VMSTATE_UINT32(usbintr, Psp2CpUdcState),
        VMSTATE_UINT32(deviceaddr, Psp2CpUdcState),
        VMSTATE_UINT32(listaddr, Psp2CpUdcState),
        VMSTATE_UINT32(ulpi_viewport, Psp2CpUdcState),
        VMSTATE_UINT32(portsc, Psp2CpUdcState),
        VMSTATE_UINT32(usbmode, Psp2CpUdcState),
        VMSTATE_UINT32(setupstat, Psp2CpUdcState),
        VMSTATE_UINT32(endptstat, Psp2CpUdcState),
        VMSTATE_UINT32(complete, Psp2CpUdcState),
        VMSTATE_UINT32_ARRAY(endptctrl, Psp2CpUdcState, 16),
        VMSTATE_UINT8_ARRAY(ulpi, Psp2CpUdcState, ULPI_REGS),
        VMSTATE_UINT32_ARRAY(dtd, Psp2CpUdcState, UDC_EP_BITS),
        VMSTATE_UINT32_ARRAY(moved, Psp2CpUdcState, UDC_EP_BITS),
        VMSTATE_END_OF_LIST()
    }
};

static const Property udc_properties[] = {
    DEFINE_PROP_LINK("memory", Psp2CpUdcState, memory, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void udc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = udc_realize;
    dc->vmsd = &vmstate_udc;
    dc->user_creatable = false;
    device_class_set_props(dc, udc_properties);
    device_class_set_legacy_reset(dc, udc_reset);
}

static const TypeInfo udc_types[] = {
    {
        .name = TYPE_PSP2_CP_UDC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Psp2CpUdcState),
        .instance_init = udc_init,
        .class_init = udc_class_init,
    },
};

DEFINE_TYPES(udc_types)
