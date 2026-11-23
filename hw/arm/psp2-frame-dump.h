/* Diagnostic frame capture only: no guest-visible state or completion effects. */
#ifndef PSP2_FRAME_DUMP_H
#define PSP2_FRAME_DUMP_H

#include "qemu/timer.h"
#include "qemu/error-report.h"

static void psp2_dump_frame(const char *directory, const char *source,
                           const uint8_t *rgba, unsigned width, unsigned height,
                           uint32_t address, bool supported)
{
    static unsigned sequence;
    if (!directory) {
        return;
    }
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    g_autofree char *path = g_strdup_printf("%s/frame-%06u-%" PRId64 ".ppm",
                                            directory, sequence++, now);
    g_autoptr(GString) image = g_string_new(NULL);
    g_string_printf(image, "P6\n%u %u\n255\n", width, height);
    for (size_t n = 0; n < (size_t)width * height; n++) {
        g_string_append_len(image, (const char *)rgba + n * 4, 3);
    }
    if (!g_file_set_contents(path, image->str, image->len, NULL)) {
        error_report("%s frame capture failed: %s", source, path);
        return;
    }
    g_autofree char *meta = g_strdup_printf("%s.json", path);
    g_autofree char *json = g_strdup_printf(
        "{\"source\":\"%s\",\"guest_ns\":%" PRId64
        ",\"width\":%u,\"height\":%u,\"address\":%u,\"supported_scanout\":%s}\n",
        source, now, width, height, address, supported ? "true" : "false");
    if (!g_file_set_contents(meta, json, -1, NULL)) {
        error_report("%s frame metadata capture failed: %s", source, meta);
    }
    fprintf(stderr, "%s FRAME guest_ns=%" PRId64 " address=%08x supported=%d file=%s\n",
            source, now, address, supported, path);
}
#endif
