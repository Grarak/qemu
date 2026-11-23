/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * The Vita's USB device exported to the host's kernel over USB/IP.
 *
 * psp2-usb-host.c stands in for the cable and for the PC kernel that owns it:
 * it attaches, resets the bus and enumerates the device.  This file then does
 * what usbip-host does on a real PC, and hands that enumerated device to
 * another kernel over a TCP socket.  With the host's vhci-hcd driver attached
 * to it the device appears in the host's own USB tree, so Target Manager can
 * be an ordinary libusb program that binds 054C:04CD, and the requests
 * reaching udcd are the Linux USB stack's, not ones written here.
 *
 * vhci-hcd answers a device's SET_ADDRESS itself and simulates the root port's
 * reset (drivers/usb/usbip/vhci_hcd.c), so the attach, the bus reset and the
 * first enumeration stay with psp2-usb-host.c; the importing kernel then
 * enumerates a second time, and those transfers are real.
 *
 * Only one client is served at a time, and the device is offered only once it
 * has enumerated, so `usbip list` shows nothing until the guest has brought
 * its USB port up.  A transfer the device NAKs stays queued, as it would on a
 * real bus: the importing kernel times it out and unlinks it.
 *
 * The protocol is Documentation/usb/usbip_protocol.rst: 8-byte requests in the
 * op phase, then 48-byte headers, everything big-endian.
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/main-loop.h"
#include "qemu/queue.h"
#include "qemu/sockets.h"
#include "qapi/error.h"
#include "psp2.h"

#define USBIP_VERSION           0x0111

#define OP_REQ_DEVLIST          0x8005
#define OP_REP_DEVLIST          0x0005
#define OP_REQ_IMPORT           0x8003
#define OP_REP_IMPORT           0x0003
#define OP_STATUS_OK            0
#define OP_STATUS_NA            1

#define USBIP_CMD_SUBMIT        1
#define USBIP_CMD_UNLINK        2
#define USBIP_RET_SUBMIT        3
#define USBIP_RET_UNLINK        4

/* Every header in the URB phase is the basic header plus the widest union arm. */
#define USBIP_HEADER_SIZE       48
#define USBIP_DEVICE_SIZE       312
#define USBIP_INTERFACE_SIZE    4
#define USBIP_BUSID_SIZE        32
#define USBIP_PATH_SIZE         256

#define USBIP_OP_REQUEST_SIZE   8
#define USBIP_IMPORT_REQUEST_SIZE (USBIP_OP_REQUEST_SIZE + USBIP_BUSID_SIZE)

/* The bus the device is made to sit on; the importing kernel renumbers it. */
#define USBIP_BUSNUM            1
#define USBIP_DEVNUM            2
#define USBIP_BUSID             "1-2"
#define USBIP_SPEED_HIGH        3           /* USB_SPEED_HIGH */

#define URB_SHORT_NOT_OK        0x0001
#define URB_ZERO_PACKET         0x0040

/* No control or bulk transfer the DECI4p stream makes comes near this. */
#define USBIP_TRANSFER_MAX      0x20000
#define USBIP_ISO_PACKETS_MAX   1024
#define USBIP_ISO_DESCRIPTOR    16  /* offset, length, actual_length, status */
#define USBIP_NOT_ISO           0xffffffff
#define USBIP_CONFIG_MAX        512
#define USBIP_ENDPOINTS         16
#define USBIP_READ_CHUNK        4096

#define USBIP_DESC_INTERFACE    4
#define USBIP_DESC_ENDPOINT     5

typedef enum {
    CONTROL_SETUP,
    CONTROL_DATA,
    CONTROL_STATUS,
} ControlStage;

typedef struct UsbipRequest {
    QTAILQ_ENTRY(UsbipRequest) next;

    uint32_t seqnum;
    unsigned ep;
    bool in;                    /* the transfer's direction */
    bool control;
    uint32_t flags;
    uint8_t setup[8];

    uint32_t stage;             /* ControlStage, for a control transfer */
    uint8_t *buf;
    uint32_t length;
    uint32_t done;
    bool zlp;                   /* an OUT still owing its zero-length packet */
    uint32_t packets;           /* an isochronous IN's packets, else 0 */
    uint8_t *iso;               /* their descriptors, as the protocol has them */
} UsbipRequest;

struct Psp2Usbip {
    unsigned bus;
    int listen_fd;
    int fd;
    bool attached;              /* the client took the device and sends URBs */
    bool exported;              /* the device has enumerated and can be taken */

    uint8_t device[18];
    uint8_t config[USBIP_CONFIG_MAX];
    uint32_t config_len;
    uint16_t ep_packet[USBIP_ENDPOINTS];

    GByteArray *in;
    GByteArray *out;

    QTAILQ_HEAD(, UsbipRequest) requests;
};

static void usbip_accept(void *opaque);

/* --- the socket ------------------------------------------------------- */

static void usbip_request_free(UsbipRequest *r)
{
    g_free(r->buf);
    g_free(r->iso);
    g_free(r);
}

static void usbip_disconnect(Psp2Usbip *u)
{
    UsbipRequest *r, *next;

    if (u->fd < 0) {
        return;
    }
    qemu_set_fd_handler(u->fd, NULL, NULL, NULL);
    close(u->fd);
    u->fd = -1;
    u->attached = false;
    g_byte_array_set_size(u->in, 0);
    g_byte_array_set_size(u->out, 0);
    QTAILQ_FOREACH_SAFE(r, &u->requests, next, next) {
        QTAILQ_REMOVE(&u->requests, r, next);
        usbip_request_free(r);
    }
}

/* Writes what the socket will take now; the rest waits for the next poll. */
static void usbip_flush(Psp2Usbip *u)
{
    while (u->fd >= 0 && u->out->len) {
        ssize_t n = send(u->fd, u->out->data, u->out->len, MSG_NOSIGNAL);

        if (n > 0) {
            g_byte_array_remove_range(u->out, 0, n);
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            return;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        error_report("psp2.usbip: the client went away while replying");
        usbip_disconnect(u);
    }
}

/* --- the op phase ----------------------------------------------------- */

static void usbip_put_common(GByteArray *out, uint16_t code, uint32_t status)
{
    uint8_t head[USBIP_OP_REQUEST_SIZE];

    stw_be_p(head, USBIP_VERSION);
    stw_be_p(head + 2, code);
    stl_be_p(head + 4, status);
    g_byte_array_append(out, head, sizeof(head));
}

/*
 * struct usbip_usb_device: the fields sysfs would have held for an enumerated
 * device, which is why they come from the descriptors psp2-usb-host.c read.
 */
static void usbip_put_device(Psp2Usbip *u, GByteArray *out)
{
    uint8_t d[USBIP_DEVICE_SIZE];

    memset(d, 0, sizeof(d));
    snprintf((char *)d, USBIP_PATH_SIZE, "/sys/devices/psp2/usb%u/%s",
             u->bus, USBIP_BUSID);
    memcpy(d + USBIP_PATH_SIZE, USBIP_BUSID, sizeof(USBIP_BUSID));
    stl_be_p(d + 288, USBIP_BUSNUM);
    stl_be_p(d + 292, USBIP_DEVNUM);
    stl_be_p(d + 296, USBIP_SPEED_HIGH);
    stw_be_p(d + 300, lduw_le_p(u->device + 8));    /* idVendor */
    stw_be_p(d + 302, lduw_le_p(u->device + 10));   /* idProduct */
    stw_be_p(d + 304, lduw_le_p(u->device + 12));   /* bcdDevice */
    d[306] = u->device[4];                          /* bDeviceClass */
    d[307] = u->device[5];                          /* bDeviceSubClass */
    d[308] = u->device[6];                          /* bDeviceProtocol */
    d[309] = u->config[5];                          /* bConfigurationValue */
    d[310] = u->device[17];                         /* bNumConfigurations */
    d[311] = u->config[4];                          /* bNumInterfaces */
    g_byte_array_append(out, d, sizeof(d));
}

/* The devlist reply names each interface of the configuration in use. */
static void usbip_put_interfaces(Psp2Usbip *u, GByteArray *out)
{
    unsigned wanted = u->config[4];
    unsigned found = 0;
    size_t pos = 0;

    while (pos + 2 <= u->config_len && u->config[pos] >= 2 && found < wanted) {
        const uint8_t *d = u->config + pos;

        if (d[1] == USBIP_DESC_INTERFACE && d[0] >= 9 &&
            pos + 9 <= u->config_len && d[3] == 0) {
            uint8_t entry[USBIP_INTERFACE_SIZE] = { d[5], d[6], d[7], 0 };

            g_byte_array_append(out, entry, sizeof(entry));
            found++;
        }
        pos += d[0];
    }
    while (found++ < wanted) {
        uint8_t entry[USBIP_INTERFACE_SIZE] = { 0 };

        g_byte_array_append(out, entry, sizeof(entry));
    }
}

static void usbip_devlist(Psp2Usbip *u)
{
    uint8_t count[4];

    usbip_put_common(u->out, OP_REP_DEVLIST, OP_STATUS_OK);
    stl_be_p(count, u->exported ? 1 : 0);
    g_byte_array_append(u->out, count, sizeof(count));
    if (u->exported) {
        usbip_put_device(u, u->out);
        usbip_put_interfaces(u, u->out);
    }
}

static void usbip_import(Psp2Usbip *u, const char *busid)
{
    if (!u->exported || strcmp(busid, USBIP_BUSID)) {
        info_report("psp2.usbip: refusing to export '%s'; %s", busid,
                    u->exported ? "no such device" : "the device has not enumerated");
        usbip_put_common(u->out, OP_REP_IMPORT, OP_STATUS_NA);
        return;
    }
    usbip_put_common(u->out, OP_REP_IMPORT, OP_STATUS_OK);
    usbip_put_device(u, u->out);
    u->attached = true;
    info_report("psp2.usbip: bus %u exported to the client as %s", u->bus,
                USBIP_BUSID);
}

/* --- the URB phase ---------------------------------------------------- */

static void usbip_complete(Psp2Usbip *u, UsbipRequest *r, int32_t status)
{
    uint8_t head[USBIP_HEADER_SIZE];
    uint32_t actual = status ? 0 : r->done;

    memset(head, 0, sizeof(head));
    stl_be_p(head, USBIP_RET_SUBMIT);
    stl_be_p(head + 4, r->seqnum);
    /* usbip's own server leaves devid, direction and ep zero in a reply. */
    stl_be_p(head + 20, status);
    stl_be_p(head + 24, actual);
    stl_be_p(head + 32, r->packets ? r->packets : USBIP_NOT_ISO);
    if (r->packets) {
        uint32_t errors = 0;

        for (uint32_t i = 0; i < r->packets; i++) {
            errors += ldl_be_p(r->iso + i * USBIP_ISO_DESCRIPTOR + 12) != 0;
        }
        stl_be_p(head + 36, errors);
    }
    g_byte_array_append(u->out, head, sizeof(head));
    if (r->packets) {
        /*
         * An isochronous IN's data goes packed, each packet's actual bytes in
         * turn, then the descriptors with their actual lengths; the importing
         * kernel moves the data back to the packets' offsets.
         */
        for (uint32_t i = 0; i < r->packets && actual; i++) {
            const uint8_t *iso = r->iso + i * USBIP_ISO_DESCRIPTOR;

            g_byte_array_append(u->out, r->buf + ldl_be_p(iso),
                                ldl_be_p(iso + 8));
        }
        g_byte_array_append(u->out, r->iso, r->packets * USBIP_ISO_DESCRIPTOR);
    } else if (r->in && actual) {
        g_byte_array_append(u->out, r->buf, actual);
    }
    QTAILQ_REMOVE(&u->requests, r, next);
    usbip_request_free(r);
}

static uint16_t usbip_packet_size(Psp2Usbip *u, const UsbipRequest *r)
{
    if (!r->ep) {
        return u->device[7];                    /* bMaxPacketSize0 */
    }
    return u->ep_packet[r->ep] ? u->ep_packet[r->ep] : 512;
}

/*
 * Moves one control transfer along.  The data stage runs a packet at a time
 * because that is what the FIFO holds, and ends early on a short packet, as
 * USB 2.0 5.5.3 says a control read does.
 */
static int usbip_run_control(Psp2Usbip *u, UsbipRequest *r)
{
    uint16_t packet = usbip_packet_size(u, r);
    int ret;

    switch (r->stage) {
    case CONTROL_SETUP:
        ret = psp2_udc_host_setup(u->bus, r->setup);
        if (ret < 0) {
            return ret;
        }
        r->stage = r->length ? CONTROL_DATA : CONTROL_STATUS;
        /* fall through */
    case CONTROL_DATA:
        while (r->stage == CONTROL_DATA && r->done < r->length) {
            uint32_t chunk = MIN(r->length - r->done, packet);

            if (r->in) {
                ret = psp2_udc_host_in(u->bus, 0, r->buf + r->done, chunk);
            } else {
                ret = psp2_udc_host_out(u->bus, 0, r->buf + r->done, chunk);
            }
            if (ret < 0) {
                return ret;
            }
            r->done += ret;
            if ((uint32_t)ret < chunk) {
                break;                          /* a short packet ends it */
            }
        }
        r->stage = CONTROL_STATUS;
        /* fall through */
    default:
        return psp2_udc_host_status(u->bus);
    }
}

/*
 * Moves one isochronous IN along: each packet takes what the endpoint's armed
 * DMA transfer holds, and one that finds nothing stays empty, as an isochronous
 * packet does rather than being NAKed.  A transfer that would come back with
 * no data at all waits for the device instead, so a stream runs at the rate
 * the driver queues it rather than as fast as the host can resubmit.
 */
static int usbip_run_iso(Psp2Usbip *u, UsbipRequest *r)
{
    uint32_t total = 0;

    for (uint32_t i = 0; i < r->packets; i++) {
        uint8_t *iso = r->iso + i * USBIP_ISO_DESCRIPTOR;
        uint32_t offset = ldl_be_p(iso), length = ldl_be_p(iso + 4);
        int ret = 0;

        if (offset > r->length || length > r->length - offset) {
            ret = -EINVAL;
        } else if (length) {
            ret = psp2_udc_host_in(u->bus, r->ep, r->buf + offset, length);
            if (ret == -EAGAIN) {
                ret = 0;
            }
        }
        stl_be_p(iso + 8, ret > 0 ? ret : 0);
        stl_be_p(iso + 12, ret < 0 ? ret : 0);
        total += ret > 0 ? ret : 0;
    }
    if (!total) {
        return -EAGAIN;
    }
    r->done = total;
    return 0;
}

/*
 * Moves one bulk transfer along.  psp2-udc.c hands over a whole armed DMA
 * transfer at once, so a bulk endpoint needs a single call each way; an OUT
 * that ends on a whole packet owes a zero-length one when the client asked
 * for it, which is how the driver is told the transfer is over.
 */
static int usbip_run_bulk(Psp2Usbip *u, UsbipRequest *r)
{
    int ret;

    if (!r->zlp) {
        if (r->in) {
            ret = psp2_udc_host_in(u->bus, r->ep, r->buf, r->length);
        } else {
            ret = psp2_udc_host_out(u->bus, r->ep, r->buf, r->length);
        }
        if (ret < 0) {
            return ret;
        }
        r->done = ret;
        if (r->in || !(r->flags & URB_ZERO_PACKET) || !r->done ||
            r->done % usbip_packet_size(u, r)) {
            return 0;
        }
        r->zlp = true;
    }
    ret = psp2_udc_host_out(u->bus, r->ep, NULL, 0);
    return ret < 0 ? ret : 0;
}

static void usbip_submit(Psp2Usbip *u, const uint8_t *head, const uint8_t *data)
{
    UsbipRequest *r;
    uint32_t length = ldl_be_p(head + 24);
    uint32_t packets = ldl_be_p(head + 32);
    uint32_t ep = ldl_be_p(head + 16);

    r = g_new0(UsbipRequest, 1);
    r->seqnum = ldl_be_p(head + 4);
    r->ep = ep;
    r->in = ldl_be_p(head + 12) != 0;
    r->flags = ldl_be_p(head + 20);
    r->length = length;
    memcpy(r->setup, head + 40, sizeof(r->setup));
    r->control = !ep;
    r->stage = CONTROL_SETUP;
    QTAILQ_INSERT_TAIL(&u->requests, r, next);

    if (packets != 0 && packets != USBIP_NOT_ISO && r->in && ep &&
        ep < USBIP_ENDPOINTS && length <= USBIP_TRANSFER_MAX) {
        r->packets = packets;
        r->iso = g_memdup2(data, packets * USBIP_ISO_DESCRIPTOR);
        r->buf = g_malloc0(length ? length : 1);
        return;
    }
    if (ep >= USBIP_ENDPOINTS || length > USBIP_TRANSFER_MAX ||
        (packets != 0 && packets != USBIP_NOT_ISO)) {
        error_report("psp2.usbip: rejecting a transfer on endpoint %u of %u "
                     "bytes with %u packets", ep, length, packets);
        usbip_complete(u, r, -EINVAL);
        return;
    }
    if (length) {
        r->buf = g_malloc0(length);
        if (!r->in) {
            memcpy(r->buf, data, length);
        }
    }
}

static void usbip_unlink(Psp2Usbip *u, const uint8_t *head)
{
    uint8_t reply[USBIP_HEADER_SIZE];
    uint32_t seqnum = ldl_be_p(head + 4);
    uint32_t victim = ldl_be_p(head + 20);
    UsbipRequest *r;
    int32_t status = 0;

    QTAILQ_FOREACH(r, &u->requests, next) {
        if (r->seqnum == victim) {
            QTAILQ_REMOVE(&u->requests, r, next);
            usbip_request_free(r);
            status = -ECONNRESET;
            break;
        }
    }
    memset(reply, 0, sizeof(reply));
    stl_be_p(reply, USBIP_RET_UNLINK);
    stl_be_p(reply + 4, seqnum);
    stl_be_p(reply + 20, status);
    g_byte_array_append(u->out, reply, sizeof(reply));
}

/* --- parsing ---------------------------------------------------------- */

static void usbip_parse(Psp2Usbip *u)
{
    while (u->fd >= 0) {
        const uint8_t *d = u->in->data;
        uint32_t command, length, total;

        if (!u->attached) {
            uint16_t version, code;

            if (u->in->len < USBIP_OP_REQUEST_SIZE) {
                return;
            }
            version = lduw_be_p(d);
            code = lduw_be_p(d + 2);
            if (version != USBIP_VERSION) {
                error_report("psp2.usbip: the client speaks version 0x%04x, "
                             "not 0x%04x", version, USBIP_VERSION);
                usbip_disconnect(u);
                return;
            }
            if (code == OP_REQ_DEVLIST) {
                g_byte_array_remove_range(u->in, 0, USBIP_OP_REQUEST_SIZE);
                usbip_devlist(u);
                continue;
            }
            if (code == OP_REQ_IMPORT) {
                char busid[USBIP_BUSID_SIZE + 1];

                if (u->in->len < USBIP_IMPORT_REQUEST_SIZE) {
                    return;
                }
                memcpy(busid, d + USBIP_OP_REQUEST_SIZE, USBIP_BUSID_SIZE);
                busid[USBIP_BUSID_SIZE] = 0;
                g_byte_array_remove_range(u->in, 0, USBIP_IMPORT_REQUEST_SIZE);
                usbip_import(u, busid);
                continue;
            }
            error_report("psp2.usbip: the client asked for 0x%04x, which this "
                         "device does not do", code);
            usbip_disconnect(u);
            return;
        }

        if (u->in->len < USBIP_HEADER_SIZE) {
            return;
        }
        command = ldl_be_p(d);
        total = USBIP_HEADER_SIZE;
        if (command == USBIP_CMD_SUBMIT && !ldl_be_p(d + 12)) {
            length = ldl_be_p(d + 24);
            if (length > USBIP_TRANSFER_MAX) {
                error_report("psp2.usbip: a transfer of %u bytes is too big",
                             length);
                usbip_disconnect(u);
                return;
            }
            total += length;
        }
        if (command == USBIP_CMD_SUBMIT) {
            /* An isochronous transfer's packet descriptors follow its data. */
            uint32_t packets = ldl_be_p(d + 32);

            if (packets != 0 && packets != USBIP_NOT_ISO) {
                if (packets > USBIP_ISO_PACKETS_MAX) {
                    error_report("psp2.usbip: a transfer of %u packets is too "
                                 "many", packets);
                    usbip_disconnect(u);
                    return;
                }
                total += packets * USBIP_ISO_DESCRIPTOR;
            }
        }
        if (u->in->len < total) {
            return;
        }
        switch (command) {
        case USBIP_CMD_SUBMIT:
            usbip_submit(u, d, d + USBIP_HEADER_SIZE);
            break;
        case USBIP_CMD_UNLINK:
            usbip_unlink(u, d);
            break;
        default:
            error_report("psp2.usbip: unknown command %u", command);
            usbip_disconnect(u);
            return;
        }
        g_byte_array_remove_range(u->in, 0, total);
    }
}

static void usbip_read(void *opaque)
{
    Psp2Usbip *u = opaque;
    uint8_t buf[USBIP_READ_CHUNK];
    ssize_t n = recv(u->fd, buf, sizeof(buf), 0);

    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
            return;
        }
        error_report("psp2.usbip: the client's socket failed: %s",
                     strerror(errno));
        usbip_disconnect(u);
        return;
    }
    if (!n) {
        if (u->attached) {
            info_report("psp2.usbip: the client detached the device");
        }
        usbip_disconnect(u);
        return;
    }
    g_byte_array_append(u->in, buf, n);
    usbip_parse(u);
    usbip_flush(u);
}

static void usbip_accept(void *opaque)
{
    Psp2Usbip *u = opaque;
    int fd = qemu_accept(u->listen_fd, NULL, NULL);

    if (fd < 0) {
        return;
    }
    if (u->fd >= 0) {
        /* One client at a time: the device can only be in one USB tree. */
        close(fd);
        return;
    }
    if (!qemu_set_blocking(fd, false, NULL)) {
        close(fd);
        return;
    }
    u->fd = fd;
    qemu_set_fd_handler(fd, usbip_read, NULL, u);
}

/* --- the interface psp2-usb-host.c uses ------------------------------- */

void psp2_usbip_pump(Psp2Usbip *u)
{
    uint32_t blocked[2] = { 0, 0 };
    UsbipRequest *r, *next;

    QTAILQ_FOREACH_SAFE(r, &u->requests, next, next) {
        int ret;

        /* Two transfers queued on one endpoint still go in order. */
        if (blocked[r->in] & (1u << r->ep)) {
            continue;
        }
        ret = r->control ? usbip_run_control(u, r) :
              r->packets ? usbip_run_iso(u, r) : usbip_run_bulk(u, r);
        if (ret == -EAGAIN) {
            blocked[r->in] |= 1u << r->ep;
            continue;
        }
        usbip_complete(u, r, ret < 0 ? ret : 0);
    }
    usbip_flush(u);
}

void psp2_usbip_export(Psp2Usbip *u, const uint8_t *device,
                       const uint8_t *config, size_t config_len)
{
    size_t pos = 0;

    memcpy(u->device, device, sizeof(u->device));
    u->config_len = MIN(config_len, sizeof(u->config));
    memcpy(u->config, config, u->config_len);
    memset(u->ep_packet, 0, sizeof(u->ep_packet));
    while (pos + 2 <= u->config_len && u->config[pos] >= 2) {
        const uint8_t *d = u->config + pos;

        if (d[1] == USBIP_DESC_ENDPOINT && d[0] >= 7 && pos + 7 <= u->config_len) {
            u->ep_packet[d[2] & 15] = lduw_le_p(d + 4) & 0x7ff;
        }
        pos += d[0];
    }
    u->exported = true;
    info_report("psp2.usbip: bus %u is ready to import as %s", u->bus,
                USBIP_BUSID);
}

void psp2_usbip_unexport(Psp2Usbip *u)
{
    u->exported = false;
    usbip_disconnect(u);
}

Psp2Usbip *psp2_usbip_new(const char *addr, unsigned bus, Error **errp)
{
    SocketAddress *address = socket_parse(addr, errp);
    Psp2Usbip *u;
    int fd;

    if (!address) {
        return NULL;
    }
    fd = socket_listen(address, 1, errp);
    qapi_free_SocketAddress(address);
    if (fd < 0) {
        return NULL;
    }
    if (!qemu_set_blocking(fd, false, errp)) {
        close(fd);
        return NULL;
    }
    u = g_new0(Psp2Usbip, 1);
    u->bus = bus;
    u->listen_fd = fd;
    u->fd = -1;
    u->in = g_byte_array_new();
    u->out = g_byte_array_new();
    QTAILQ_INIT(&u->requests);
    qemu_set_fd_handler(fd, usbip_accept, NULL, u);
    return u;
}
