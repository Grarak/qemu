/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * DevKit CP board: a USB host at the far end of the board's USB cable (HLE).
 *
 * On a DevKit the CP board's USB device port leads to the PC that runs Target
 * Manager.  Neither that PC's USB host nor its software is in the firmware
 * dump, so this device stands in for them at the cable.  It attaches to the
 * controller once the CP firmware runs it, resets the bus, enumerates the
 * gadget with standard requests only (sce_usb.ko stalls all others) and
 * selects configuration 1.  It then carries the gadget's bulk endpoints to and
 * from a chardev as a raw byte stream, which is DECI4p unchanged.  Everything on the board's side of the
 * cable stays LLE.
 *
 * The host works on the virtual clock, one poll per millisecond: 100 ms of
 * attach debounce, the bus reset, 10 ms of reset recovery, then control
 * transfers that the gadget has 5 seconds each to answer.  A chardev write
 * that ends on a whole packet is followed by a zero-length packet, as the
 * gadget does in the other direction (7.2).
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "chardev/char-fe.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "psp2-cp.h"

OBJECT_DECLARE_SIMPLE_TYPE(Psp2CpUsbHostState, PSP2_CP_USB_HOST)

#define HOST_POLL_MS            1
#define HOST_DEBOUNCE_MS        100
#define HOST_RESET_RECOVERY_MS  10
#define HOST_CONTROL_MS         5000
#define HOST_DESC_MAX           512
#define HOST_IN_MAX             0x4000
#define HOST_OUT_MAX            0x11000     /* the largest DECI4p packet */

typedef enum {
    HOST_DETACHED,
    HOST_ATTACHED,
    HOST_RESET,
    HOST_ENUMERATING,
    HOST_CONFIGURED,
    HOST_FAILED,
} HostPhase;

typedef enum {
    CONTROL_DATA_IN,
    CONTROL_STATUS_OUT,
    CONTROL_STATUS_IN,
} ControlStage;

typedef enum {
    ENUM_DEVICE,
    ENUM_ADDRESS,
    ENUM_CONFIG_HEADER,
    ENUM_CONFIG,
    ENUM_SET_CONFIG,
} EnumStep;

struct Psp2CpUsbHostState {
    SysBusDevice parent_obj;

    DeviceState *udc;
    CharFrontend chr;
    QEMUTimer *timer;

    uint32_t phase;             /* HostPhase */
    int32_t wait_ms;

    uint32_t step;              /* EnumStep */
    uint8_t setup[8];
    uint32_t stage;             /* ControlStage */
    uint8_t desc[HOST_DESC_MAX];
    uint32_t desc_len;

    uint32_t bulk_in;
    uint32_t bulk_out;
    uint32_t bulk_max_packet;

    uint8_t out[HOST_OUT_MAX];
    uint32_t out_len;
    bool out_zlp;
};

static void host_control_start(Psp2CpUsbHostState *s, uint8_t type, uint8_t request,
                               uint16_t value, uint16_t length)
{
    s->setup[0] = type;
    s->setup[1] = request;
    stw_le_p(s->setup + 2, value);
    stw_le_p(s->setup + 4, 0);
    stw_le_p(s->setup + 6, length);
    s->desc_len = 0;
    s->stage = length && (type & 0x80) ? CONTROL_DATA_IN : CONTROL_STATUS_IN;
    s->wait_ms = HOST_CONTROL_MS;
    psp2_cp_udc_setup(s->udc, s->setup);
}

/* 1 once the control transfer is done, 0 while it runs, -1 when it failed. */
static int host_control_run(Psp2CpUsbHostState *s)
{
    size_t length = MIN(lduw_le_p(s->setup + 6), HOST_DESC_MAX);
    int r;

    switch (s->stage) {
    case CONTROL_DATA_IN:
        r = psp2_cp_udc_in(s->udc, 0, s->desc + s->desc_len, length - s->desc_len);
        if (r == -EAGAIN) {
            break;
        }
        if (r < 0) {
            return -1;
        }
        s->desc_len += r;
        s->stage = CONTROL_STATUS_OUT;
        /* fall through */
    case CONTROL_STATUS_OUT:
        r = psp2_cp_udc_out(s->udc, 0, NULL, 0);
        if (r == -EAGAIN) {
            break;
        }
        return r < 0 ? -1 : 1;
    case CONTROL_STATUS_IN:
        r = psp2_cp_udc_in(s->udc, 0, NULL, 0);
        if (r == -EAGAIN) {
            break;
        }
        return r < 0 ? -1 : 1;
    }
    return --s->wait_ms > 0 ? 0 : -1;
}

/* Finds the interface's bulk endpoints in the configuration descriptor. */
static bool host_parse_config(Psp2CpUsbHostState *s)
{
    size_t pos = 0;

    s->bulk_in = s->bulk_out = 0;
    while (pos + 2 <= s->desc_len && s->desc[pos] >= 2) {
        const uint8_t *d = s->desc + pos;

        if (d[1] == 5 && d[0] >= 7 && pos + 7 <= s->desc_len && (d[3] & 3) == 2) {
            if (d[2] & 0x80) {
                s->bulk_in = d[2] & 15;
            } else {
                s->bulk_out = d[2] & 15;
            }
            s->bulk_max_packet = lduw_le_p(d + 4) & 0x7ff;
        }
        pos += d[0];
    }
    return s->bulk_in && s->bulk_out && s->bulk_max_packet;
}

static void host_enumerate(Psp2CpUsbHostState *s)
{
    int r = host_control_run(s);

    if (r == 0) {
        return;
    }
    if (r < 0) {
        error_report("psp2-cp.usb-host: the gadget failed standard request %u "
                     "(value 0x%04x)", s->setup[1], lduw_le_p(s->setup + 2));
        s->phase = HOST_FAILED;
        return;
    }
    switch (s->step) {
    case ENUM_DEVICE:
        if (s->desc_len < 18 || s->desc[1] != 1) {
            error_report("psp2-cp.usb-host: no device descriptor");
            s->phase = HOST_FAILED;
            return;
        }
        info_report("psp2-cp.usb-host: device %04x:%04x", lduw_le_p(s->desc + 8),
                    lduw_le_p(s->desc + 10));
        s->step = ENUM_ADDRESS;
        host_control_start(s, 0x00, 5, 1, 0);           /* SET_ADDRESS 1 */
        break;
    case ENUM_ADDRESS:
        s->step = ENUM_CONFIG_HEADER;
        host_control_start(s, 0x80, 6, 0x0200, 9);      /* GET_DESCRIPTOR config */
        break;
    case ENUM_CONFIG_HEADER:
        if (s->desc_len < 9 || s->desc[1] != 2) {
            error_report("psp2-cp.usb-host: no configuration descriptor");
            s->phase = HOST_FAILED;
            return;
        }
        s->step = ENUM_CONFIG;
        host_control_start(s, 0x80, 6, 0x0200,
                           MIN(lduw_le_p(s->desc + 2), HOST_DESC_MAX));
        break;
    case ENUM_CONFIG:
        if (!host_parse_config(s)) {
            error_report("psp2-cp.usb-host: the configuration has no bulk endpoint pair");
            s->phase = HOST_FAILED;
            return;
        }
        s->step = ENUM_SET_CONFIG;
        host_control_start(s, 0x00, 9, 1, 0);           /* SET_CONFIGURATION 1 */
        break;
    case ENUM_SET_CONFIG:
        info_report("psp2-cp.usb-host: configuration 1 set; bulk IN %u, OUT %u, "
                    "%u-byte packets", s->bulk_in, s->bulk_out, s->bulk_max_packet);
        s->phase = HOST_CONFIGURED;
        break;
    }
}

static void host_pump(Psp2CpUsbHostState *s)
{
    uint8_t buf[HOST_IN_MAX];
    int r, i;

    for (i = 0; i < 16; i++) {
        r = psp2_cp_udc_in(s->udc, s->bulk_in, buf, sizeof(buf));
        if (r < 0) {
            break;
        }
        qemu_chr_fe_write_all(&s->chr, buf, r);
    }

    if (s->out_zlp) {
        if (psp2_cp_udc_out(s->udc, s->bulk_out, NULL, 0) < 0) {
            return;
        }
        s->out_zlp = false;
    }
    if (s->out_len) {
        size_t len = s->out_len;

        r = psp2_cp_udc_out(s->udc, s->bulk_out, s->out, len);
        if (r <= 0) {
            return;
        }
        memmove(s->out, s->out + r, s->out_len - r);
        s->out_len -= r;
        s->out_zlp = !s->out_len && !(len % s->bulk_max_packet);
        qemu_chr_fe_accept_input(&s->chr);
    }
}

static void host_tick(void *opaque)
{
    Psp2CpUsbHostState *s = opaque;

    if (!psp2_cp_udc_running(s->udc)) {
        if (s->phase != HOST_DETACHED) {
            psp2_cp_udc_attach(s->udc, false);
            s->phase = HOST_DETACHED;
        }
    } else {
        switch (s->phase) {
        case HOST_DETACHED:
            psp2_cp_udc_attach(s->udc, true);
            s->phase = HOST_ATTACHED;
            s->wait_ms = HOST_DEBOUNCE_MS;
            break;
        case HOST_ATTACHED:
            if (--s->wait_ms <= 0) {
                psp2_cp_udc_bus_reset(s->udc);
                s->phase = HOST_RESET;
                s->wait_ms = HOST_RESET_RECOVERY_MS;
            }
            break;
        case HOST_RESET:
            if (--s->wait_ms <= 0) {
                s->phase = HOST_ENUMERATING;
                s->step = ENUM_DEVICE;
                host_control_start(s, 0x80, 6, 0x0100, 18);   /* GET_DESCRIPTOR device */
            }
            break;
        case HOST_ENUMERATING:
            host_enumerate(s);
            break;
        case HOST_CONFIGURED:
            host_pump(s);
            break;
        case HOST_FAILED:
            break;
        }
    }
    timer_mod(s->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + HOST_POLL_MS);
}

static int host_can_receive(void *opaque)
{
    Psp2CpUsbHostState *s = opaque;

    return s->phase == HOST_CONFIGURED ? sizeof(s->out) - s->out_len : 0;
}

static void host_receive(void *opaque, const uint8_t *buf, int size)
{
    Psp2CpUsbHostState *s = opaque;

    memcpy(s->out + s->out_len, buf, size);
    s->out_len += size;
}

static void host_reset(DeviceState *dev)
{
    Psp2CpUsbHostState *s = PSP2_CP_USB_HOST(dev);

    s->phase = HOST_DETACHED;
    s->out_len = 0;
    s->out_zlp = false;
    timer_mod(s->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + HOST_POLL_MS);
}

static void host_realize(DeviceState *dev, Error **errp)
{
    Psp2CpUsbHostState *s = PSP2_CP_USB_HOST(dev);

    if (!s->udc) {
        error_setg(errp, "psp2-cp.usb-host: the udc link is not set");
        return;
    }
    s->timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, host_tick, s);
    qemu_chr_fe_set_handlers(&s->chr, host_can_receive, host_receive, NULL, NULL,
                             s, NULL, true);
}

static const VMStateDescription vmstate_host = {
    .name = "psp2-cp.usb-host",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, Psp2CpUsbHostState),
        VMSTATE_UINT32(phase, Psp2CpUsbHostState),
        VMSTATE_INT32(wait_ms, Psp2CpUsbHostState),
        VMSTATE_UINT32(step, Psp2CpUsbHostState),
        VMSTATE_UINT8_ARRAY(setup, Psp2CpUsbHostState, 8),
        VMSTATE_UINT32(stage, Psp2CpUsbHostState),
        VMSTATE_UINT8_ARRAY(desc, Psp2CpUsbHostState, HOST_DESC_MAX),
        VMSTATE_UINT32(desc_len, Psp2CpUsbHostState),
        VMSTATE_UINT32(bulk_in, Psp2CpUsbHostState),
        VMSTATE_UINT32(bulk_out, Psp2CpUsbHostState),
        VMSTATE_UINT32(bulk_max_packet, Psp2CpUsbHostState),
        VMSTATE_UINT8_ARRAY(out, Psp2CpUsbHostState, HOST_OUT_MAX),
        VMSTATE_UINT32(out_len, Psp2CpUsbHostState),
        VMSTATE_BOOL(out_zlp, Psp2CpUsbHostState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property host_properties[] = {
    DEFINE_PROP_LINK("udc", Psp2CpUsbHostState, udc, TYPE_DEVICE, DeviceState *),
    DEFINE_PROP_CHR("chardev", Psp2CpUsbHostState, chr),
};

static void host_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = host_realize;
    dc->vmsd = &vmstate_host;
    dc->user_creatable = false;
    device_class_set_props(dc, host_properties);
    device_class_set_legacy_reset(dc, host_reset);
}

static const TypeInfo host_types[] = {
    {
        .name = TYPE_PSP2_CP_USB_HOST,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Psp2CpUsbHostState),
        .class_init = host_class_init,
    },
};

DEFINE_TYPES(host_types)
