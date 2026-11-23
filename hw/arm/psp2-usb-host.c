/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * A PC's USB host on the Vita's own USB port (HLE).
 *
 * On a DevKit the PC is cabled to the Vita's USB device port as well as to
 * the CP board.  With DIP switch 0xC3 clear, SceDbgUsb (os0:kd/dbgusb.skprx)
 * makes that port a vendor-class device, 054C:04CD, with one bulk endpoint
 * pair, and DECI4p's DfMgr sends the protocols of its USB unit there,
 * host0:'s DRFP among them.  Neither the PC's USB
 * host nor its software is in the firmware dump, so this device stands in
 * for the cable and the host.  udcd, SceDbgUsb and DfMgr stay LLE.
 *
 * What happens once the device is enumerated depends on how it was asked for.
 * A chardev carries the bulk endpoints as a DECI4p stream to a Target Manager
 * stand-in.  The usbip property instead hands the enumerated device to the
 * host's own kernel (psp2-usbip.c), which puts it in the host's USB tree, so
 * Target Manager can be an ordinary libusb program.
 *
 * The cable is plugged in from power-on, so the port has VBUS when udcd
 * activates it.  The host works on the virtual clock, one poll per
 * millisecond.  Once the driver pulls DP up with USB_Ready it waits 100 ms of
 * attach debounce, drives a 10 ms high-speed bus reset, allows 10 ms of
 * reset recovery, then enumerates with standard requests only, each with
 * 5 seconds to complete, and selects configuration 1.  With the usbip property
 * it stops short of that last step and leaves the device unconfigured, because
 * the importing kernel is then the host and configures it itself; SceDbgUsb
 * takes a second SET_CONFIGURATION as a disconnection.
 *
 * SceDbgUsb keeps an OUT transfer only if it begins with a DECI4p header, so
 * each DECI4p packet from the chardev goes out as one transfer, followed by a
 * zero-length packet when it is a whole number of packets.  IN transfers go
 * to the chardev as a byte stream: SceDbgUsb sends some packets as two.
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "chardev/char-fe.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "psp2.h"

#define TYPE_PSP2_USB_HOST "psp2-usb-host"
OBJECT_DECLARE_SIMPLE_TYPE(Psp2UsbHostState, PSP2_USB_HOST)

#define HOST_POLL_MS            1
#define HOST_DEBOUNCE_MS        100
#define HOST_RESET_MS           10
#define HOST_RESET_RECOVERY_MS  10
#define HOST_CONTROL_MS         5000
#define HOST_EP0_PACKET         64
#define HOST_DESC_MAX           512
#define HOST_DEVICE_DESC        18
#define HOST_IN_MAX             0x4000
#define HOST_OUT_MAX            0x11000     /* the largest DECI4p packet */
#define HOST_OUT_BURST          16

#define DECI4P_HEADER_SIZE      16
#define DECI4P_VERSION          0x40

typedef enum {
    HOST_DETACHED,
    HOST_ATTACHED,
    HOST_RESET,
    HOST_RECOVERY,
    HOST_ENUMERATING,
    HOST_CONFIGURED,
    HOST_FAILED,
} HostPhase;

typedef enum {
    CONTROL_DATA_IN,
    CONTROL_STATUS,
} ControlStage;

typedef enum {
    ENUM_DEVICE,
    ENUM_ADDRESS,
    ENUM_CONFIG_HEADER,
    ENUM_CONFIG,
    ENUM_SET_CONFIG,
} EnumStep;

struct Psp2UsbHostState {
    SysBusDevice parent_obj;

    uint32_t bus;
    CharFrontend chr;
    char *usbip_addr;
    Psp2Usbip *usbip;
    QEMUTimer *timer;

    uint32_t phase;             /* HostPhase */
    int32_t wait_ms;

    uint32_t step;              /* EnumStep */
    uint8_t setup[8];
    uint32_t stage;             /* ControlStage */
    uint8_t desc[HOST_DESC_MAX];
    uint32_t desc_len;

    /* Kept for psp2-usbip.c, which reports what an enumerated device is. */
    uint8_t device_desc[HOST_DEVICE_DESC];
    uint8_t config_desc[HOST_DESC_MAX];
    uint32_t config_len;

    uint32_t bulk_in;
    uint32_t bulk_out;
    uint32_t bulk_max_packet;

    uint8_t out[HOST_OUT_MAX];
    uint32_t out_len;
    bool out_zlp;
};

static void host_control_start(Psp2UsbHostState *s, uint8_t type, uint8_t request,
                               uint16_t value, uint16_t length)
{
    s->setup[0] = type;
    s->setup[1] = request;
    stw_le_p(s->setup + 2, value);
    stw_le_p(s->setup + 4, 0);
    stw_le_p(s->setup + 6, length);
    s->desc_len = 0;
    s->stage = length && (type & 0x80) ? CONTROL_DATA_IN : CONTROL_STATUS;
    s->wait_ms = HOST_CONTROL_MS;
    psp2_udc_host_setup(s->bus, s->setup);
}

/* 1 once the control transfer is done, 0 while it runs, -1 when it failed. */
static int host_control_run(Psp2UsbHostState *s)
{
    size_t length = MIN(lduw_le_p(s->setup + 6), HOST_DESC_MAX);
    int r;

    switch (s->stage) {
    case CONTROL_DATA_IN:
        r = psp2_udc_host_in(s->bus, 0, s->desc + s->desc_len,
                             MIN(length - s->desc_len, HOST_EP0_PACKET));
        if (r == -EAGAIN) {
            break;
        }
        if (r < 0) {
            return -1;
        }
        s->desc_len += r;
        if (r == HOST_EP0_PACKET && s->desc_len < length) {
            break;
        }
        s->stage = CONTROL_STATUS;
        /* fall through */
    case CONTROL_STATUS:
        r = psp2_udc_host_status(s->bus);
        if (r == -EAGAIN) {
            break;
        }
        return r < 0 ? -1 : 1;
    }
    return --s->wait_ms > 0 ? 0 : -1;
}

/* Finds the interface's bulk endpoints in the configuration descriptor. */
static bool host_parse_config(Psp2UsbHostState *s)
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

static void host_enumerate(Psp2UsbHostState *s)
{
    int r = host_control_run(s);

    if (r == 0) {
        return;
    }
    if (r < 0) {
        error_report("psp2.usb-host: the device failed standard request %u "
                     "(value 0x%04x)", s->setup[1], lduw_le_p(s->setup + 2));
        s->phase = HOST_FAILED;
        return;
    }
    switch (s->step) {
    case ENUM_DEVICE:
        if (s->desc_len < HOST_DEVICE_DESC || s->desc[1] != 1) {
            error_report("psp2.usb-host: no device descriptor");
            s->phase = HOST_FAILED;
            return;
        }
        memcpy(s->device_desc, s->desc, HOST_DEVICE_DESC);
        info_report("psp2.usb-host: bus %u device %04x:%04x", s->bus,
                    lduw_le_p(s->desc + 8), lduw_le_p(s->desc + 10));
        s->step = ENUM_ADDRESS;
        host_control_start(s, 0x00, 5, 1, 0);           /* SET_ADDRESS 1 */
        break;
    case ENUM_ADDRESS:
        s->step = ENUM_CONFIG_HEADER;
        host_control_start(s, 0x80, 6, 0x0200, 9);      /* GET_DESCRIPTOR config */
        break;
    case ENUM_CONFIG_HEADER:
        if (s->desc_len < 9 || s->desc[1] != 2) {
            error_report("psp2.usb-host: no configuration descriptor");
            s->phase = HOST_FAILED;
            return;
        }
        s->step = ENUM_CONFIG;
        host_control_start(s, 0x80, 6, 0x0200,
                           MIN(lduw_le_p(s->desc + 2), HOST_DESC_MAX));
        break;
    case ENUM_CONFIG:
        /*
         * The chardev pump needs a bulk pair; over USB/IP the importing host drives
         * whatever the device has (a UVC camera's bulk IN alone).
         */
        if (!host_parse_config(s) && !s->usbip) {
            error_report("psp2.usb-host: the configuration has no bulk endpoint pair");
            s->phase = HOST_FAILED;
            return;
        }
        s->config_len = s->desc_len;
        memcpy(s->config_desc, s->desc, s->desc_len);
        if (s->usbip) {
            /*
             * A real DevKit has one host, so SceDbgUsb is configured once.  Over
             * USB/IP the importing kernel is that host and sends its own
             * SET_CONFIGURATION, and configuring the device here as well makes
             * SceDbgUsb tear the connection down ("USB: disconnected", then
             * "connecting") and leave its bulk endpoints unarmed, so every later
             * transfer NAKs for good.  The descriptors read so far are all the
             * import reply has to describe.
             */
            info_report("psp2.usb-host: bus %u enumerated; bulk IN %u, OUT %u, "
                        "%u-byte packets, left for the importing host to configure",
                        s->bus, s->bulk_in, s->bulk_out, s->bulk_max_packet);
            s->phase = HOST_CONFIGURED;
            psp2_usbip_export(s->usbip, s->device_desc, s->config_desc,
                              s->config_len);
            break;
        }
        s->step = ENUM_SET_CONFIG;
        host_control_start(s, 0x00, 9, 1, 0);           /* SET_CONFIGURATION 1 */
        break;
    case ENUM_SET_CONFIG:
        info_report("psp2.usb-host: bus %u configuration 1 set; bulk IN %u, OUT %u, "
                    "%u-byte packets", s->bus, s->bulk_in, s->bulk_out,
                    s->bulk_max_packet);
        s->phase = HOST_CONFIGURED;
        break;
    }
}

/* Sends the chardev's next whole DECI4p packet as one OUT transfer. */
static bool host_send_packet(Psp2UsbHostState *s)
{
    uint32_t word, size;
    int r;

    if (s->out_zlp) {
        if (psp2_udc_host_out(s->bus, s->bulk_out, NULL, 0) < 0) {
            return false;
        }
        s->out_zlp = false;
    }
    if (s->out_len < 4) {
        return false;
    }
    word = ldl_le_p(s->out);
    size = word & 0xffffff;
    if (word >> 24 != DECI4P_VERSION || size < DECI4P_HEADER_SIZE || size > HOST_OUT_MAX) {
        error_report("psp2.usb-host: no DECI4p header in the chardev stream (%08x); "
                     "dropping %u bytes", word, s->out_len);
        s->out_len = 0;
        qemu_chr_fe_accept_input(&s->chr);
        return false;
    }
    if (s->out_len < size) {
        return false;
    }
    r = psp2_udc_host_out(s->bus, s->bulk_out, s->out, size);
    if (r == -EAGAIN) {
        return false;
    }
    if (r != (int)size) {
        error_report("psp2.usb-host: bulk OUT took %d of %u bytes", r, size);
        s->phase = HOST_FAILED;
        return false;
    }
    memmove(s->out, s->out + size, s->out_len - size);
    s->out_len -= size;
    s->out_zlp = !(size % s->bulk_max_packet);
    qemu_chr_fe_accept_input(&s->chr);
    return true;
}

static void host_pump(Psp2UsbHostState *s)
{
    uint8_t buf[HOST_IN_MAX];
    int r, i;

    /*
     * A socket chardev drops writes until its peer connects (reconnect-ms polls): leave
     * the Vita's IN data queued instead, as a PC that is not reading yet would. Otherwise
     * dfmgr's early protocol announcements (TTYP0-7) vanish and those ports never open.
     */
    for (i = 0; i < HOST_OUT_BURST && qemu_chr_fe_backend_open(&s->chr); i++) {
        r = psp2_udc_host_in(s->bus, s->bulk_in, buf, sizeof(buf));
        if (r <= 0) {
            break;
        }
        qemu_chr_fe_write_all(&s->chr, buf, r);
    }
    for (i = 0; i < HOST_OUT_BURST && host_send_packet(s); i++) {
    }
}

/*
 * The device left the bus (the Vita dropped its pull-up, or the whole machine was reset):
 * a PC sees its USB device vanish, so the link to the PC goes as well. The socket chardev
 * reconnects by itself (reconnect-ms), and the PC's Target Manager starts a fresh link,
 * as it would for a replugged device.
 */
static void host_unplug(Psp2UsbHostState *s)
{
    if (!s->usbip && qemu_chr_fe_backend_open(&s->chr)) {
        qemu_chr_fe_disconnect(&s->chr);
    }
}

static void host_tick(void *opaque)
{
    Psp2UsbHostState *s = opaque;

    if (!psp2_udc_host_connected(s->bus)) {
        if (s->phase != HOST_DETACHED) {
            info_report("psp2.usb-host: bus %u device disconnected", s->bus);
            s->phase = HOST_DETACHED;
            s->out_len = 0;
            s->out_zlp = false;
            if (s->usbip) {
                psp2_usbip_unexport(s->usbip);
            }
            host_unplug(s);
            qemu_chr_fe_accept_input(&s->chr);
        }
    } else {
        switch (s->phase) {
        case HOST_DETACHED:
            info_report("psp2.usb-host: bus %u device connected", s->bus);
            s->phase = HOST_ATTACHED;
            s->wait_ms = HOST_DEBOUNCE_MS;
            break;
        case HOST_ATTACHED:
            if (--s->wait_ms <= 0) {
                psp2_udc_host_bus_reset(s->bus, true, true);
                s->phase = HOST_RESET;
                s->wait_ms = HOST_RESET_MS;
            }
            break;
        case HOST_RESET:
            if (--s->wait_ms <= 0) {
                psp2_udc_host_bus_reset(s->bus, false, true);
                s->phase = HOST_RECOVERY;
                s->wait_ms = HOST_RESET_RECOVERY_MS;
            }
            break;
        case HOST_RECOVERY:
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
            if (s->usbip) {
                psp2_usbip_pump(s->usbip);
            } else {
                host_pump(s);
            }
            break;
        case HOST_FAILED:
            break;
        }
    }
    timer_mod(s->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + HOST_POLL_MS);
}

static int host_can_receive(void *opaque)
{
    Psp2UsbHostState *s = opaque;

    return sizeof(s->out) - s->out_len;
}

/*
 * What a PC writes while the device is not configured goes nowhere, as a write to an absent
 * USB device fails. Held back instead, it all reached the Vita the moment dbgusb armed its
 * two OUT requests at SET_CONFIGURATION, before DfMgr reads them: both requests then sat
 * unread and the link never took another transfer (DfMgr stuck at "USB: connecting").
 */
static void host_receive(void *opaque, const uint8_t *buf, int size)
{
    Psp2UsbHostState *s = opaque;

    if (s->phase != HOST_CONFIGURED) {
        return;
    }
    memcpy(s->out + s->out_len, buf, size);
    s->out_len += size;
}

static void host_reset(DeviceState *dev)
{
    Psp2UsbHostState *s = PSP2_USB_HOST(dev);

    if (s->phase != HOST_DETACHED) {
        info_report("psp2.usb-host: bus %u device gone with the machine reset", s->bus);
        if (s->usbip) {
            /* The importing host's vhci port goes too; it imports the new device afresh. */
            psp2_usbip_unexport(s->usbip);
        }
        host_unplug(s);
    }
    s->phase = HOST_DETACHED;
    s->out_len = 0;
    s->out_zlp = false;
    timer_mod(s->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + HOST_POLL_MS);
}

static void host_realize(DeviceState *dev, Error **errp)
{
    Psp2UsbHostState *s = PSP2_USB_HOST(dev);

    if (s->usbip_addr) {
        s->usbip = psp2_usbip_new(s->usbip_addr, s->bus, errp);
        if (!s->usbip) {
            return;
        }
    }
    s->timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, host_tick, s);
    qemu_chr_fe_set_handlers(&s->chr, host_can_receive, host_receive, NULL, NULL,
                             s, NULL, true);
    psp2_io_set_usb_cable(s->bus, true);
}

static const VMStateDescription vmstate_host = {
    .name = "psp2-usb-host",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, Psp2UsbHostState),
        VMSTATE_UINT32(phase, Psp2UsbHostState),
        VMSTATE_INT32(wait_ms, Psp2UsbHostState),
        VMSTATE_UINT32(step, Psp2UsbHostState),
        VMSTATE_UINT8_ARRAY(setup, Psp2UsbHostState, 8),
        VMSTATE_UINT32(stage, Psp2UsbHostState),
        VMSTATE_UINT8_ARRAY(desc, Psp2UsbHostState, HOST_DESC_MAX),
        VMSTATE_UINT32(desc_len, Psp2UsbHostState),
        VMSTATE_UINT8_ARRAY(device_desc, Psp2UsbHostState, HOST_DEVICE_DESC),
        VMSTATE_UINT8_ARRAY(config_desc, Psp2UsbHostState, HOST_DESC_MAX),
        VMSTATE_UINT32(config_len, Psp2UsbHostState),
        VMSTATE_UINT32(bulk_in, Psp2UsbHostState),
        VMSTATE_UINT32(bulk_out, Psp2UsbHostState),
        VMSTATE_UINT32(bulk_max_packet, Psp2UsbHostState),
        VMSTATE_UINT8_ARRAY(out, Psp2UsbHostState, HOST_OUT_MAX),
        VMSTATE_UINT32(out_len, Psp2UsbHostState),
        VMSTATE_BOOL(out_zlp, Psp2UsbHostState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property host_properties[] = {
    DEFINE_PROP_UINT32("bus", Psp2UsbHostState, bus, 1),
    DEFINE_PROP_CHR("chardev", Psp2UsbHostState, chr),
    DEFINE_PROP_STRING("usbip", Psp2UsbHostState, usbip_addr),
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
        .name = TYPE_PSP2_USB_HOST,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Psp2UsbHostState),
        .class_init = host_class_init,
    },
};

DEFINE_TYPES(host_types)

void psp2_add_usb_host(unsigned bus, Chardev *chr, const char *usbip)
{
    DeviceState *dev = qdev_new(TYPE_PSP2_USB_HOST);

    qdev_prop_set_uint32(dev, "bus", bus);
    if (chr) {
        qdev_prop_set_chr(dev, "chardev", chr);
    }
    if (usbip) {
        qdev_prop_set_string(dev, "usbip", usbip);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
}
