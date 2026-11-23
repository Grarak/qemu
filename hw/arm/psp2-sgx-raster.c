/* Bounded native-parameter consumption and headless host raster submission. */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/sockets.h"
#include "psp2-sgx-internal.h"

#define RASTER_REJECT(s, draw, reason) do {                                 \
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: raster draw %u rejected: %s\n", \
                  (draw), (reason));                                         \
    return false;                                                            \
} while (0)

static bool raster_io(int fd, void *data, size_t size, bool write)
{
    uint8_t *p = data;
    while (size) {
        ssize_t n = write ? send(fd, p, size, MSG_NOSIGNAL) : recv(fd, p, size, 0);
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n <= 0) {
            return false;
        }
        p += n;
        size -= n;
    }
    return true;
}

static bool raster_read(Psp2Sgx *s, uint32_t va, uint8_t *data, unsigned size)
{
    if ((uint64_t)va + size > (1ULL << 32)) {
        return false;
    }
    for (unsigned off = 0; off < size; off += 4) {
        uint32_t word;
        unsigned count = MIN(4, size - off);
        if (!sgx_vread(s, va + off, count, &word, "ISP input")) {
            return false;
        }
        for (unsigned n = 0; n < count; n++) {
            data[off + n] = word >> (n * 8);
        }
    }
    return true;
}

bool sgx_raster_draw(Psp2Sgx *s, const char *path, unsigned draw,
                     uint32_t base, const uint32_t packet[6], uint8_t *pixels)
{
    const uint32_t *state = s->ta_draws + draw * SGX_DRAW_WORDS;
    bool textured = state[19] == 0x06001000, ok = false;
    unsigned vertices = s->ta_draw_vertices[draw];
    unsigned primitive = s->ta_draw_primitive[draw];
    unsigned offset = draw * 128, format = offset + 12 + (textured ? 32 : 0);
    unsigned control = sgx_scene_control(s), texture_bytes = 0;
    const unsigned bytes = 960 * 544 * 4, common = 1096 + vertices * 16;
    unsigned prefix = common, palette_bytes = 64;
    uint32_t native[32], list[2], word, task[4] = { 0 }, secondary_task[4] = { 0 };
    SgxPixelInputs pixel = { 0 };
    float viewport[6];
    uint8_t reply[12];
    g_autofree uint8_t *request = NULL;
    struct sockaddr_un address = { .sun_family = AF_UNIX };
    int fd = -1;

    base += s->scene_page * 4096;
    for (unsigned n = 0; n < ARRAY_SIZE(native); n++) {
        if (!sgx_vread(s, base + offset + n * 4, 4, &native[n], "ISP native record")) {
            RASTER_REJECT(s, draw, "native parameter record read");
        }
    }
    if (vertices < 3 || vertices > SGX_MAX_VERTICES ||
        (primitive != 0 && primitive != 3) ||
        !sgx_vread(s, base + control, 4, &word, "ISP PIM") || word != 0x80000000 ||
        !sgx_vread(s, base + control + 4 + draw * 8, 4, &list[0], "ISP PB0") ||
        !sgx_vread(s, base + control + 8 + draw * 8, 4, &list[1], "ISP PB1") ||
        list[0] != 0x4688ffff || list[1] != (0x0c000000 | ((s->scene_page * 4096 + format) >> 2)) ||
        native[0] != state[1] || native[1] != state[2] || native[2] != 0x0c220820 ||
        native[(format - offset) / 4] != (textured ? 2 : 0) ||
        native[(format - offset) / 4 + 1]) {
        RASTER_REJECT(s, draw, "native parameter record or PIM validation");
    }
    if (!sgx_vread(s, base + control + 4 + s->ta_draw_count * 8, 4, &word, "ISP terminate") ||
        word != 0xc0000000) {
        RASTER_REJECT(s, draw, "terminate record validation");
    }
    memset(s->ta_sa, 0, sizeof(s->ta_sa));
    uint32_t secondary = state[7], primary = state[9];
    if (!sgx_run_pds(s, (secondary & 0x7ffffff) << 4, secondary >> 27,
                     0, 0, 0, 0, false, false, secondary_task, NULL) ||
        !sgx_run_pds(s, (primary & 0x7ffffff) << 4, primary >> 27,
                     0, 0, 0, 0, false, false, task, &pixel) ||
        secondary_task[3] > 1 || task[3] != 1 || s->ta_failed) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.sgx: raster draw %u PDS rejected: secondary=%08x "
                      "task=%08x/%08x/%08x/%u primary=%08x task=%08x/%08x/%08x/%u "
                      "ta_failed=%d\n", draw, secondary, secondary_task[0],
                      secondary_task[1], secondary_task[2], secondary_task[3], primary,
                      task[0], task[1], task[2], task[3], s->ta_failed);
        return false;
    }
    if (secondary_task[3]) {
        SgxThread t = { .active = 1, .next_phase = -1,
                        .cbase = secondary_task[0] & 15, .pc = (secondary_task[0] >> 4) & 0xfffff };
        /* A pixel secondary task's PA bank is the transient secondary
         * attribute image populated by its PDS program. */
        memcpy(t.pa, s->ta_sa, sizeof(t.pa));
        for (unsigned n = 0; n < 1024 && t.active && !s->ta_failed; n++) {
            sgx_step(s, &t);
        }
        if (t.active || s->ta_failed) {
            uint32_t code_base = (s->regs[(SGX_USE_CODE_BASE0 +
                                           (secondary_task[0] & 15) * 4) / 4] &
                                  0x03ffffff) << 6;
            uint32_t entry_pc = (secondary_task[0] >> 4) & 0xfffff;

            qemu_log_mask(LOG_GUEST_ERROR,
                          "psp2.sgx: secondary task draw=%u base=%u pc=%05x "
                          "words=%08x/%08x/%08x active=%u failed=%u\n",
                          draw, secondary_task[0] & 15, entry_pc,
                          secondary_task[0], secondary_task[1], secondary_task[2],
                          t.active, s->ta_failed);
            for (unsigned n = 0; n < 32; n++) {
                uint32_t lo, hi;

                if (!sgx_vread(s, code_base + (entry_pc + n) * 8, 4, &lo,
                               "secondary diagnostic") ||
                    !sgx_vread(s, code_base + (entry_pc + n) * 8 + 4, 4, &hi,
                               "secondary diagnostic")) {
                    break;
                }
                qemu_log_mask(LOG_GUEST_ERROR,
                              "psp2.sgx: secondary +%03x %08x %08x\n",
                              n * 8, lo, hi);
            }
            RASTER_REJECT(s, draw, "secondary USSE task");
        }
        memcpy(s->ta_sa, t.pa, sizeof(t.pa));
    }
    if (textured) {
        bool iterator_ok = (pixel.iterator_words == 1 &&
                            pixel.iterator[0] == 0x0000f900) ||
                           (pixel.iterator_words == 2 &&
                            pixel.iterator[0] == 0x0e400900);

        if (pixel.textures != 1 || pixel.iterators != 1 || pixel.minpack ||
            pixel.conversion != 2 || pixel.tag_words != 2 || !iterator_ok ||
            pixel.texture[0] != 0x80001490 ||
            ((pixel.texture[1] & 0xff000000) != 0x74000000 &&
             (pixel.texture[1] & 0xff000000) != 0x75000000) || (pixel.texture[2] & 3) ||
            (pixel.texture[3] & 0xfc000000) != 0x80000000) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "psp2.sgx: raster draw %u pixel interface: textures=%u "
                          "iterators=%u minpack=%u conversion=%u tag_words=%u "
                          "iterator_words=%u iterator=%08x/%08x/%08x/%08x "
                          "texture=%08x/%08x/%08x/%08x\n", draw, pixel.textures,
                          pixel.iterators, pixel.minpack, pixel.conversion,
                          pixel.tag_words, pixel.iterator_words, pixel.iterator[0],
                          pixel.iterator[1], pixel.iterator[2], pixel.iterator[3],
                          pixel.texture[0], pixel.texture[1], pixel.texture[2],
                          pixel.texture[3]);
            RASTER_REJECT(s, draw, "texture or iterator interface");
        }
        unsigned width = ((pixel.texture[1] >> 12) & 4095) + 1;
        unsigned height = (pixel.texture[1] & 4095) + 1;
        bool p8 = (pixel.texture[1] & 0xff000000) == 0x75000000;
        palette_bytes = p8 ? 1024 : 64;
        texture_bytes = ROUND_UP(width, 8) * height / (p8 ? 1 : 2);
        prefix += vertices * 16 + 24 + texture_bytes + palette_bytes;
    } else if (pixel.textures) {
        TRACE(s, "SGX raster untextured pixel interface textures=%u iterators=%u conversion=%u tag_words=%u iterator_words=%u iterator=%08x/%08x/%08x/%08x texture=%08x/%08x/%08x/%08x minpack=%u\n",
              pixel.textures, pixel.iterators, pixel.conversion, pixel.tag_words,
              pixel.iterator_words, pixel.iterator[0], pixel.iterator[1],
              pixel.iterator[2], pixel.iterator[3], pixel.texture[0],
              pixel.texture[1], pixel.texture[2], pixel.texture[3], pixel.minpack);
        RASTER_REJECT(s, draw, "unexpected untextured texture input");
    } else if (pixel.iterators && (pixel.iterators != 1 ||
               (pixel.iterator_words != 1 && pixel.iterator_words != 2) ||
               pixel.tag_words != 1 || pixel.conversion || pixel.minpack)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.sgx: raster draw %u iterator interface: textures=%u "
                      "iterators=%u conversion=%u tag_words=%u iterator_words=%u "
                      "minpack=%u values=%08x/%08x/%08x/%08x\n", draw,
                      pixel.textures, pixel.iterators, pixel.conversion,
                      pixel.tag_words, pixel.iterator_words, pixel.minpack,
                      pixel.iterator[0], pixel.iterator[1], pixel.iterator[2],
                      pixel.iterator[3]);
        RASTER_REJECT(s, draw, "unsupported iterator interface");
    }
    bool iterator_color = !textured && pixel.iterators == 1;
    if (iterator_color) {
        prefix += vertices * 8;
    }
    request = g_malloc0(prefix + bytes);
    bool iterator_f32 = textured && pixel.iterator_words == 2;
    stl_le_p(request, primitive == 0 ?
             (textured ? (iterator_f32 ? 0x36525853 : 0x34525853) :
              (iterator_color ? 0x38525853 : 0x33525853)) :
             (textured ? (iterator_f32 ? 0x35525853 : 0x32525853) :
              (iterator_color ? 0x37525853 : 0x31525853)));
    stl_le_p(request + 4, vertices);
    stl_le_p(request + 8, 6);
    stl_le_p(request + 12, 512);
    stl_le_p(request + 16, 512);
    uint32_t entry = ((s->regs[(SGX_USE_CODE_BASE0 + (task[0] & 15) * 4) / 4] & 0x3ffffff) << 6) +
                     ((task[0] >> 4) & 0xfffff) * 8;
    if (!raster_read(s, entry, request + 20, 512)) {
        RASTER_REJECT(s, draw, "fragment program read");
    }
    for (unsigned n = 0; n < 128; n++) {
        stl_le_p(request + 532 + n * 4, s->ta_sa[n]);
    }
    for (unsigned n = 0; n < 6; n++) {
        stl_le_p(request + 1044 + n * 4, packet[n]);
        stl_le_p(request + 1072 + n * 4, state[12 + n]);
    }
    stl_le_p(request + 1068, 4);
    memcpy(viewport, state + 12, sizeof(viewport));
    if (!viewport[1] || !viewport[3] || !viewport[5]) {
        RASTER_REJECT(s, draw, "zero viewport scale");
    }
    for (unsigned n = 0; n < vertices; n++) {
        float clip[4];
        memcpy(clip, state + SGX_DRAW_CLIP + n * 4, sizeof(clip));
        for (unsigned k = 0; k < 4; k++) {
            if (!isfinite(clip[k])) {
                RASTER_REJECT(s, draw, "non-finite clip coordinate");
            }
            memcpy(&word, &clip[k], 4);
            stl_le_p(request + 1096 + n * 16 + k * 4, word);
        }
        if (textured) {
            stl_le_p(request + common + n * 16, state[SGX_DRAW_UV + n * 4]);
            stl_le_p(request + common + n * 16 + 4, state[SGX_DRAW_UV + n * 4 + 1]);
        } else if (iterator_color) {
            stl_le_p(request + common + n * 8, state[SGX_DRAW_UV + n * 4]);
            stl_le_p(request + common + n * 8 + 4, state[SGX_DRAW_UV + n * 4 + 1]);
        }
    }
    if (textured) {
        unsigned uv_bytes = vertices * 16;
        for (unsigned n = 0; n < 4; n++) {
            stl_le_p(request + common + uv_bytes + n * 4, pixel.texture[n]);
        }
        stl_le_p(request + common + uv_bytes + 16, texture_bytes);
        stl_le_p(request + common + uv_bytes + 20, palette_bytes);
        if (!raster_read(s, pixel.texture[2], request + common + uv_bytes + 24, texture_bytes) ||
            !raster_read(s, (pixel.texture[3] & 0x3ffffff) << 6,
                         request + common + uv_bytes + 24 + texture_bytes, palette_bytes)) {
            RASTER_REJECT(s, draw, "texture or palette read");
        }
    }
    memcpy(request + prefix, pixels, bytes);
    if (strlen(path) >= sizeof(address.sun_path)) {
        RASTER_REJECT(s, draw, "renderer socket path too long");
    }
    pstrcpy(address.sun_path, sizeof(address.sun_path), path);
    fd = qemu_socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0 || connect(fd, (struct sockaddr *)&address, sizeof(address)) < 0 ||
        !raster_io(fd, request, prefix + bytes, true) || !raster_io(fd, reply, 12, false)) {
        goto out;
    }
    if (ldl_le_p(reply) != 0x31565853 || ldl_le_p(reply + 4) || ldl_le_p(reply + 8) != bytes) {
        if (ldl_le_p(reply + 4) && ldl_le_p(reply + 8) <= 4096) {
            char detail[4097];
            unsigned length = ldl_le_p(reply + 8);
            if (raster_io(fd, detail, length, false)) {
                detail[length] = 0;
                qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: raster draw %u: %s\n", draw, detail);
            }
        }
        goto out;
    }
    ok = raster_io(fd, pixels, bytes, false);
    TRACE(s, "SGX host raster draw=%u textured=%d result=%d\n", draw, textured, ok);
out:
    if (fd >= 0) {
        close(fd);
    }
    return ok;
}
