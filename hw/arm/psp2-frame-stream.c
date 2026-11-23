/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") machine: the frame stream.
 *
 * The machine's frame-stream property names a file or pipe; psp2-lle's
 * tools/boot_capture.py passes a pipe and encodes the records into videos on the
 * guest clock.
 *
 * Recording must not change what the guest sees: a reader that falls behind
 * (an encoder starting, a loaded host) would otherwise block the device that
 * produced the frame, and the firmware's GPU lockup watchdog notices a GPU
 * that stops serving events. So records queue for a writer thread, and frames
 * past the queue bound are dropped rather than waited for.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/thread.h"
#include "psp2-frame-stream.h"

#define PSP2_FRAME_STREAM_QUEUE_LIMIT (256u << 20)

/*
 * The producer copies RGBA in one piece; the writer packs it to the stream's RGB
 * in place, off the device thread that produced the frame.
 */
typedef struct Psp2FrameRecord {
    size_t size;        /* bytes queued */
    size_t pixels_at;   /* offset of the RGBA pixels */
    size_t pixels;
    uint8_t data[];
} Psp2FrameRecord;

static QemuMutex psp2_frame_stream_lock;
static QemuCond psp2_frame_stream_cond;
static QemuThread psp2_frame_stream_thread;
static GQueue psp2_frame_stream_queue = G_QUEUE_INIT;
static size_t psp2_frame_stream_queued;      /* bytes in the queue */
static bool psp2_frame_stream_writing;       /* the writer holds a record */
static int psp2_frame_stream_fd = -2;        /* -2: not opened yet, -1: disabled */

static void __attribute__((constructor)) psp2_frame_stream_init(void)
{
    qemu_mutex_init(&psp2_frame_stream_lock);
    qemu_cond_init(&psp2_frame_stream_cond);
}

static bool psp2_frame_stream_put(int fd, const uint8_t *data, size_t size)
{
    while (size) {
        ssize_t done = write(fd, data, size);

        if (done < 0 && errno == EINTR) {
            continue;
        }
        if (done <= 0) {
            return false;
        }
        data += done;
        size -= done;
    }
    return true;
}

static void *psp2_frame_stream_writer(void *opaque)
{
    qemu_mutex_lock(&psp2_frame_stream_lock);
    for (;;) {
        Psp2FrameRecord *record = g_queue_pop_head(&psp2_frame_stream_queue);
        int fd = psp2_frame_stream_fd;
        bool written;

        if (!record) {
            qemu_cond_wait(&psp2_frame_stream_cond, &psp2_frame_stream_lock);
            continue;
        }
        psp2_frame_stream_queued -= record->size;
        psp2_frame_stream_writing = true;
        qemu_mutex_unlock(&psp2_frame_stream_lock);
        if (fd >= 0) {
            uint8_t *pixels = record->data + record->pixels_at;

            for (size_t n = 0; n < record->pixels; n++) {
                pixels[n * 3] = pixels[n * 4];
                pixels[n * 3 + 1] = pixels[n * 4 + 1];
                pixels[n * 3 + 2] = pixels[n * 4 + 2];
            }
        }
        written = fd < 0 || psp2_frame_stream_put(fd, record->data,
                                                  record->pixels_at + record->pixels * 3);
        g_free(record);
        qemu_mutex_lock(&psp2_frame_stream_lock);
        psp2_frame_stream_writing = false;
        if (!written && psp2_frame_stream_fd == fd) {
            error_report("psp2: frame stream write failed (%s); recording stopped",
                         strerror(errno));
            close(fd);
            psp2_frame_stream_fd = -1;
            while ((record = g_queue_pop_head(&psp2_frame_stream_queue))) {
                g_free(record);
            }
            psp2_frame_stream_queued = 0;
        }
        qemu_cond_broadcast(&psp2_frame_stream_cond);
    }
    return NULL;
}

/* Queued records reach the reader before QEMU exits, unless it stopped reading. */
static void psp2_frame_stream_flush(void)
{
    int64_t deadline = g_get_monotonic_time() + 10 * G_USEC_PER_SEC;

    qemu_mutex_lock(&psp2_frame_stream_lock);
    while (psp2_frame_stream_fd >= 0 &&
           (psp2_frame_stream_queued || psp2_frame_stream_writing) &&
           g_get_monotonic_time() < deadline) {
        qemu_cond_timedwait(&psp2_frame_stream_cond, &psp2_frame_stream_lock, 100);
    }
    qemu_mutex_unlock(&psp2_frame_stream_lock);
}

char *psp2_frame_stream_path;
unsigned psp2_frame_stream_fps = 30;

/* Called with the lock held. */
static int psp2_frame_stream_open(void)
{
    if (psp2_frame_stream_fd == -2) {
        const char *path = psp2_frame_stream_path;

        psp2_frame_stream_fd = -1;
        if (path && *path) {
            psp2_frame_stream_fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC,
                                        0644);
            if (psp2_frame_stream_fd < 0) {
                error_report("psp2: cannot open frame stream %s: %s", path,
                             strerror(errno));
                psp2_frame_stream_fd = -1;
            } else {
                qemu_thread_create(&psp2_frame_stream_thread, "psp2.frames",
                                   psp2_frame_stream_writer, NULL, QEMU_THREAD_DETACHED);
                atexit(psp2_frame_stream_flush);
            }
        }
    }
    return psp2_frame_stream_fd;
}

bool psp2_frame_stream_enabled(void)
{
    bool enabled;

    qemu_mutex_lock(&psp2_frame_stream_lock);
    enabled = psp2_frame_stream_open() >= 0;
    qemu_mutex_unlock(&psp2_frame_stream_lock);
    return enabled;
}

void psp2_frame_stream_write(Psp2FrameSource source, int64_t guest_ns,
                             const uint8_t *rgba, unsigned width, unsigned height,
                             uint32_t address, bool supported, const char *meta)
{
    size_t pixels = (size_t)width * height;
    size_t meta_len = meta ? strlen(meta) : 0;
    size_t size = PSP2_FRAME_STREAM_HEADER + meta_len + pixels * 4;
    Psp2FrameRecord *record;
    uint8_t *header;

    qemu_mutex_lock(&psp2_frame_stream_lock);
    if (psp2_frame_stream_open() < 0) {
        qemu_mutex_unlock(&psp2_frame_stream_lock);
        return;
    }
    if (psp2_frame_stream_queued + size > PSP2_FRAME_STREAM_QUEUE_LIMIT) {
        qemu_mutex_unlock(&psp2_frame_stream_lock);
        warn_report_once("psp2: frame stream reader is %u MiB behind; dropping frames",
                         PSP2_FRAME_STREAM_QUEUE_LIMIT >> 20);
        return;
    }
    psp2_frame_stream_queued += size;
    qemu_mutex_unlock(&psp2_frame_stream_lock);

    record = g_malloc(sizeof(*record) + size);
    record->size = size;
    record->pixels_at = PSP2_FRAME_STREAM_HEADER + meta_len;
    record->pixels = pixels;
    header = record->data;
    stl_le_p(header + 0x00, PSP2_FRAME_STREAM_MAGIC);
    stw_le_p(header + 0x04, 1);
    stw_le_p(header + 0x06, source);
    stl_le_p(header + 0x08, width);
    stl_le_p(header + 0x0c, height);
    stq_le_p(header + 0x10, guest_ns);
    stl_le_p(header + 0x18, address);
    stl_le_p(header + 0x1c, supported);
    stl_le_p(header + 0x20, meta_len);
    stl_le_p(header + 0x24, pixels * 3);
    memcpy(header + PSP2_FRAME_STREAM_HEADER, meta, meta_len);
    memcpy(header + record->pixels_at, rgba, pixels * 4);

    qemu_mutex_lock(&psp2_frame_stream_lock);
    g_queue_push_tail(&psp2_frame_stream_queue, record);
    qemu_cond_broadcast(&psp2_frame_stream_cond);
    qemu_mutex_unlock(&psp2_frame_stream_lock);
}
