/* Vita SGX native scene storage and bounded host-backed ISP execution. */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "qemu/sockets.h"
#include "qemu/cutils.h"
#include "system/address-spaces.h"
#include "psp2-sgx-internal.h"
#include "qemu/timer.h"
#include "psp2-frame-stream.h"

bool sgx_region_init(Psp2Sgx *s)
{
    unsigned count = x >> 31 ? 4 : 2;
    unsigned width = count == 4 ? (x >> 22) & 255 : (x >> 12) & 255;
    unsigned height = count == 4 ? (y >> 22) & 255 : (y >> 12) & 255;
    unsigned idx = (s->regs[SGX_BIF_BANK0 / 4] >> 4) & 15;
    uint32_t saved_dir = s->ta_directory;
    bool saved_executing = s->ta_executing, ok = false;
    unsigned bytes;
    g_autofree uint8_t *headers = NULL;
    /* At most 48 pages of headers, plus one when an array starts mid-page. */
    hwaddr pages[4][49];

    if (!width || !height || width % 4 || height % 4 ||
        width * height > 1024 || count * width > 64 || count * height > 64 ||
        xmax >= count * width || ymax >= count * height || idx > 7 ||
        (count == 4 && (((x >> 12) & 255) != width * 2 || (x & 255) != width * 3 ||
                        ((y >> 12) & 255) != height * 2 || (y & 255) != height * 3)) ||
        (s->regs[0x214 / 4] & 0x3ffff) != width * height) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: unsupported region-init layout\n");
        return false;
    }
    bytes = count * count * width * height * 12;
    headers = g_malloc0(bytes);
    s->ta_executing = true;
    s->ta_directory = s->regs[(idx ? SGX_BIF_DIR_LIST_BASE1 + (idx - 1) * 4 :
                              SGX_BIF_DIR_LIST_BASE0) / 4];
    /* Preflight every target page before writing any core's array. Shared
     * dimensions apply to all four cores. Arrays need not start on a page: a
     * 2x2-tile target packs all four 768-byte arrays into one page. */
    for (unsigned core = 0; core < 4; core++) {
        uint32_t base = s->regs[(0x821c + core * 0x4000) / 4];
        if ((uint64_t)base + bytes > (1ULL << 32)) {
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: region init: core %u array 0x%08x "
                          "overflows with %u bytes\n", core, base, bytes);
            goto out;
        }
        for (unsigned offset = 0, n = 0; offset < bytes; n++) {
            if (!sgx_xlate(s, base + offset, &pages[core][n], "region init")) {
                goto out;
            }
            offset += 4096 - ((base + offset) & 4095);
        }
    }
    for (unsigned mx = 0; mx < count; mx++) {
        for (unsigned my = 0; my < count; my++) {
            unsigned macro = mx * count + my;
            for (unsigned ly = 0; ly < height; ly++) {
                for (unsigned lx = 0; lx < width; lx++) {
                    unsigned tx = mx * width + lx, ty = my * height + ly;
                    unsigned local = ((ly / 4) * (width / 4) + lx / 4) * 16 +
                                     (ly % 4) * 4 + lx % 4;
                    unsigned offset = (macro * width * height + local) * 12;
                    uint32_t word = (tx * 4 << 16) | (ty * 4) | (macro << 12) | 0x400;
                    if (tx > xmax || ty > ymax) {
                        word |= 0x200;
                    } else {
                        if (tx == MIN(xmax, (mx + 1) * width - 1) &&
                            ty == MIN(ymax, (my + 1) * height - 1)) {
                            word |= 0x10000000;
                        }
                        if (tx == xmax && ty == ymax) {
                            word |= 0x80000000;
                        }
                    }
                    stl_le_p(headers + offset, word);
                }
            }
        }
    }
    for (unsigned core = 0; core < 4; core++) {
        uint32_t base = s->regs[(0x821c + core * 0x4000) / 4];

        for (unsigned offset = 0, n = 0; offset < bytes; n++) {
            unsigned length = MIN(4096 - ((base + offset) & 4095), bytes - offset);

            if (address_space_write(&address_space_memory, pages[core][n],
                                    MEMTXATTRS_UNSPECIFIED, headers + offset,
                                    length) != MEMTX_OK) {
                qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: region init: core %u write "
                              "failed at +0x%x\n", core, offset);
                goto out;
            }
            offset += length;
        }
    }
    TRACE(s, "SGX experimental region init: %ux%u tiles, %ux%u macrotiles, %u bytes/core\n",
          xmax + 1, ymax + 1, count, count, bytes);
    ok = true;
out:
    s->ta_directory = saved_dir;
    s->ta_executing = saved_executing;
    return ok;
}

/* Host shader RPC is synchronous: host load delays execution, not guest GPU
 * time. Requests contain complete immutable inputs; the server only caches host
 * shader programs and returns positions. It never writes guest memory/events.
 */
static bool sgx_render_io(int fd, void *buffer, size_t length, bool writing)
{
    uint8_t *p = buffer;
    while (length) {
        ssize_t n = writing ? send(fd, p, length, MSG_NOSIGNAL) : recv(fd, p, length, 0);
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n <= 0) {
            return false;
        }
        p += n;
        length -= n;
    }
    return true;
}

static bool sgx_host_vertices(Psp2Sgx *s, const char *path)
{
    struct sockaddr_un address = { .sun_family = AF_UNIX };
    uint32_t task = s->ta_vertex_task[0];
    uint32_t entry = ((s->regs[(SGX_USE_CODE_BASE0 + (task & 15) * 4) / 4] &
                       0x3ffffff) << 6) + ((task >> 4) & 0xfffff) * 8;
    size_t size = 24 + 1024 + s->ta_vertex_count * SGX_NREG * 4;
    g_autofree uint8_t *request = g_malloc0(size);
    uint8_t reply[12], positions[SGX_MAX_VERTICES * 32];
    bool textured = s->ta_draw_state[19] == 0x06001000;
    /* Every non-textured native vertex task uses the same optional output
     * slot.  Solid materials leave it at zero; iterator materials consume it
     * during ISP setup.  Request it for both so the later PDS decision does
     * not discard the vertex shader's interpolant. */
    bool iterator = !textured;
    unsigned stride = textured || iterator ? 32 : 16;
    int fd;
    bool ok = false;

    if (strlen(path) >= sizeof(address.sun_path) || !s->ta_vertex_count) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: host vertices: no vertex tasks\n");
        return false;
    }
    for (unsigned n = 1; n < s->ta_vertex_count; n++) {
        if (memcmp(s->ta_vertex_task, s->ta_vertex_task + n * 3, 12)) {
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: host vertices: vertex %u task "
                          "%08x/%08x/%08x differs from %08x/%08x/%08x\n", n,
                          s->ta_vertex_task[n * 3], s->ta_vertex_task[n * 3 + 1],
                          s->ta_vertex_task[n * 3 + 2], s->ta_vertex_task[0],
                          s->ta_vertex_task[1], s->ta_vertex_task[2]);
            return false;
        }
    }
    /* Native vertex protocol includes the task's instruction index. PHAS
     * successors are absolute within the selected USE code heap. */
    stl_le_p(request, textured ? 0x34565853 : iterator ? 0x35565853 : 0x33565853);
    stl_le_p(request + 4, s->ta_vertex_count);
    stl_le_p(request + 8, SGX_NREG);
    stl_le_p(request + 12, 512);
    stl_le_p(request + 16, 512);
    stl_le_p(request + 20, (task >> 4) & 0xfffff);
    for (unsigned n = 0; n < 128; n++) {
        uint32_t word;
        if (!sgx_vread(s, entry + n * 4, 4, &word, "host vertex shader")) {
            return false;
        }
        stl_le_p(request + 24 + n * 4, word);
        stl_le_p(request + 536 + n * 4, s->ta_sa[n]);
    }
    for (unsigned n = 0; n < s->ta_vertex_count * SGX_NREG; n++) {
        stl_le_p(request + 1048 + n * 4, s->ta_vertex_pa[n]);
    }
    pstrcpy(address.sun_path, sizeof(address.sun_path), path);
    fd = qemu_socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
        return false;
    }
    if (connect(fd, (struct sockaddr *)&address, sizeof(address)) < 0 ||
        !sgx_render_io(fd, request, size, true) ||
        !sgx_render_io(fd, reply, sizeof(reply), false) ||
        ldl_le_p(reply) != 0x31565853) {
        goto done;
    }
    if (ldl_le_p(reply + 4)) {
        uint32_t length = ldl_le_p(reply + 8);
        char detail[4097];
        if (length <= 4096 && sgx_render_io(fd, detail, length, false)) {
            detail[length] = 0;
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: host shader: %s\n", detail);
        }
        goto done;
    }
    if (ldl_le_p(reply + 8) != s->ta_vertex_count * stride ||
        !sgx_render_io(fd, positions, s->ta_vertex_count * stride, false)) {
        goto done;
    }
    if (s->ta_vertex_count < 3 || s->ta_draw_state_count != 24 ||
        s->ta_draw_count >= SGX_MAX_DRAWS) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: host vertices: unsupported draw "
                      "vertices=%u state=%u draws=%u\n", s->ta_vertex_count,
                      s->ta_draw_state_count, s->ta_draw_count);
        goto done;
    }
    uint32_t *draw = s->ta_draws + s->ta_draw_count * SGX_DRAW_WORDS;
    memset(draw, 0, SGX_DRAW_WORDS * 4);
    memcpy(draw, s->ta_draw_state, 24 * 4);
    for (unsigned n = 0; n < s->ta_vertex_count; n++) {
        for (unsigned k = 0; k < 4; k++) {
            s->ta_clip[n * 4 + k] = draw[SGX_DRAW_CLIP + n * 4 + k] =
                ldl_le_p(positions + n * stride + k * 4);
            if (textured || iterator) {
                draw[SGX_DRAW_UV + n * 4 + k] =
                    ldl_le_p(positions + n * stride + 16 + k * 4);
            }
        }
    }
    s->ta_draw_vertices[s->ta_draw_count] = s->ta_vertex_count;
    s->ta_draw_primitive[s->ta_draw_count] = s->ta_primitive;
    s->ta_draw_count++;
    s->ta_clip_count = s->ta_vertex_count;
    TRACE(s, "SGX TA host vertex execution complete count=%u\n", s->ta_clip_count);
    for (unsigned n = 0; n < s->ta_clip_count; n++) {
        TRACE(s, "SGX TA clip[%u]=%08x/%08x/%08x/%08x\n", n,
              s->ta_clip[n * 4], s->ta_clip[n * 4 + 1],
              s->ta_clip[n * 4 + 2], s->ta_clip[n * 4 + 3]);
    }
    ok = true;
done:
    close(fd);
    return ok;
}

/* Reserve one global parameter page for the retained position payload. This
 * is an opt-in allocation stage, not a complete scene or a TA completion. */
/* Publish a conservative tile list for the supported fullscreen opaque quad.
 * Both triangles may be submitted to every tile: ISP coverage clips them.
 * Each tile has one owner among four cores. No completion is emitted here. */
static bool sgx_scene_regions(Psp2Sgx *s, uint32_t control)
{
    uint32_t headers[4][1024];
    uint32_t screen = s->regs[0x210 / 4];
    unsigned xmax = screen & 255, ymax = (screen >> 12) & 255;
    unsigned published = 0;

    /* Bound this reconstruction to the captured shell layout. */
    if (s->regs[0x208 / 4] != 0x82010018 ||
        s->regs[0x20c / 4] != 0x02010018 ||
        s->regs[0x214 / 4] != 0x40 || xmax != 29 || ymax != 16 ||
        (control & ~0x0fffffc0u)) {
        return false;
    }
    for (unsigned core = 0; core < 4; core++) {
        uint32_t base = s->regs[(0x821c + core * 0x4000) / 4];
        if ((base & 4095) || base > UINT32_MAX - 12288) {
            return false;
        }
        for (unsigned index = 0; index < 1024; index++) {
            unsigned macro = index / 64, local = index % 64;
            unsigned tx = (macro / 4) * 8 + (local / 16 % 2) * 4 + local % 4;
            unsigned ty = (macro % 4) * 8 + (local / 32) * 4 + local % 16 / 4;
            uint32_t old;
            if (!sgx_vread(s, base + index * 12, 4, &old, "scene region") ||
                /* Header coordinates and macrotile must match the initializer. */
                (old & 0x00fff0ff) != ((tx * 4 << 16) | (macro << 12) | ty * 4)) {
                return false;
            }
            unsigned owner = (tx & 1) | ((ty & 1) << 1);
            bool covered = tx <= xmax && ty <= ymax && owner == core;
            headers[core][index] = covered ?
                ((old & ~0x03000400u) | (core << 24)) : (old | 0x400);
            published += covered;
        }
    }
    /* A 12-byte header can straddle a page. Use virtual writes, not a linear
     * physical write, after checking every word's mapping. */
    for (unsigned core = 0; core < 4; core++) {
        uint32_t base = s->regs[(0x821c + core * 0x4000) / 4];
        for (unsigned index = 0; index < 1024; index++) {
            hwaddr pa;
            if (!sgx_xlate(s, base + index * 12 + 4, &pa, "scene control pointer") ||
                !sgx_xlate(s, base + index * 12 + 8, &pa, "scene region end")) {
                return false;
            }
        }
    }
    for (unsigned core = 0; core < 4; core++) {
        uint32_t base = s->regs[(0x821c + core * 0x4000) / 4];
        for (unsigned index = 0; index < 1024; index++) {
            uint32_t h = headers[core][index];
            if (!sgx_vwrite(s, base + index * 12 + 4, 4, h & 0x400 ? 0 : control,
                            "scene control pointer") ||
                !sgx_vwrite(s, base + index * 12, 4, h, "scene region publish")) {
                return false;
            }
        }
    }
    return true;
}

static bool sgx_scene_allocate(Psp2Sgx *s)
{
    uint32_t status = s->regs[0x700 / 4], page = status & 65535;
    uint32_t table = s->regs[0x618 / 4] & ~15u, link, next_link, next;
    uint32_t base = s->regs[0xc90 / 4] & 0xfff00000;
    uint8_t payload[4096] = { 0 };
    bool records = true;
    hwaddr pa, link_pa, next_pa;
    unsigned control = sgx_scene_control(s);
    unsigned length = records ? control + 8 + s->ta_draw_count * 8 : 40;
    bool drawless = !s->ta_draw_count && !s->ta_clip_count;

    if (s->scene_owned || (!drawless && s->ta_clip_count < 3) ||
        (!drawless && !s->ta_draw_count) ||
        s->ta_draw_count > SGX_MAX_DRAWS || (!records && s->ta_draw_count != 1) ||
        page == 65535 || page == (status >> 16) || table > 0xfffc0000 ||
        (s->regs[0x724 / 4] & 65535) == 65535 || (s->regs[0x724 / 4] >> 16) == 65535 ||
        (s->regs[0x72c / 4] & 65535) == 65535 || (s->regs[0x72c / 4] >> 16) == 65535 ||
        (uint64_t)base + ((uint64_t)page + 1) * 4096 > (1ULL << 32)) {
        return false;
    }
    for (unsigned draw = 0; draw < s->ta_draw_count; draw++) {
        const uint32_t *state = s->ta_draws + draw * SGX_DRAW_WORDS;
        unsigned vertices = s->ta_draw_vertices[draw];
        bool textured = state[19] == 0x06001000;
        /* SceShell's post-crash/error material uses a compact untextured
         * encoding.  It carries no texture or iterator records, but its
         * state words differ from the ordinary solid-quad material.  Keep
         * this recognition exact until more material variants are captured. */
        bool simple_untextured = !textured &&
                                 state[8] == 0x08018000 &&
                                 state[19] == 0x08001000 &&
                                 state[22] == 7;
        unsigned offset = draw * 128, format = offset + 12 + (textured ? 32 : 0);
        unsigned position_offset = records ? format + 8 : 8;
        float viewport[6], common_w;
        if (vertices < 3 || vertices > SGX_MAX_VERTICES ||
            (s->ta_draw_primitive[draw] != 0 && s->ta_draw_primitive[draw] != 3) ||
            state[0] != 0xdfff ||
            (state[1] != 0x03c00200 && (textured ||
                                        (state[1] != 0x01c00200 && !simple_untextured))) ||
            state[2] ||
            state[3] != 0x0e000000 || state[4] != 0x00c00200 || state[5] ||
            state[6] != 0x0e000000 ||
            /* Full-alpha texture programs omit the secondary colour words. */
            (textured ? (state[8] != 0x10038000 && state[8] != 0x10018000 &&
                         state[8] != 0x1a838000)
                      : (state[8] != 0x08038000 && !simple_untextured &&
                         !(state[1] == 0x03c00200 && state[8] == 0x10038000))) ||
            state[18] || (!simple_untextured &&
                          state[19] != (textured ? 0x06001000 : 0x04001000)) ||
            state[21] != 0x8000 || (!simple_untextured &&
                                    state[22] != (textured ? 1 : 0)) || state[23] ||
            (!records && textured)) {
            if (s->state_trace) {
                fprintf(stderr, "SGX scene material rejected draw=%u vertices=%u "
                        "primitive=%u state=%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x\n",
                        draw, vertices, s->ta_draw_primitive[draw], state[0],
                        state[1], state[3], state[4], state[6], state[8],
                        state[19], state[22]);
            }
            return false;
        }
        memcpy(viewport, state + 12, sizeof(viewport));
        memcpy(&common_w, state + 27, 4);
        for (unsigned n = 0; n < 6; n++) {
            if (!isfinite(viewport[n])) {
                return false;
            }
        }
        if (records) {
            stl_le_p(payload + offset, state[1]);
            stl_le_p(payload + offset + 4, state[2]);
            stl_le_p(payload + offset + 8, 0x0c220820);
            stl_le_p(payload + format, textured ? 2 : 0);
            if (textured) {
                for (unsigned n = 0; n < MIN(vertices, 4); n++) {
                    for (unsigned k = 0; k < 2; k++) {
                        float uv;
                        memcpy(&uv, state + SGX_DRAW_UV + n * 4 + k, 4);
                        if (!isfinite(uv)) {
                            return false;
                        }
                        stl_le_p(payload + offset + 12 + n * 8 + k * 4,
                                 state[SGX_DRAW_UV + n * 4 + k]);
                    }
                }
            }
            stl_le_p(payload + control + 4 + draw * 8, 0x4688ffff);
            stl_le_p(payload + control + 8 + draw * 8,
                     0x0c000000 | ((page * 4096 + format) >> 2));
        }
        for (unsigned n = 0; n < vertices; n++) {
            float clip[4], depth;
            uint32_t xy[2];
            memcpy(clip, state + SGX_DRAW_CLIP + n * 4, sizeof(clip));
            if (!isfinite(clip[3]) || clip[3] <= 0 || clip[3] != common_w) {
                TRACE(s, "SGX native scene rejects position draw=%u vertex=%u clip=%08x/%08x/%08x/%08x common_w=%08x\n",
                      draw, n, state[SGX_DRAW_CLIP + n * 4],
                      state[SGX_DRAW_CLIP + n * 4 + 1],
                      state[SGX_DRAW_CLIP + n * 4 + 2],
                      state[SGX_DRAW_CLIP + n * 4 + 3], state[27]);
                return false; /* perspective-varying W needs native W records */
            }
            for (unsigned k = 0; k < 3; k++) {
                if (!isfinite(clip[k]) || (k == 2 && fabs(clip[k]) > clip[3])) {
                    return false;
                }
            }
            for (unsigned k = 0; k < 2; k++) {
                double value = viewport[k * 2] + viewport[k * 2 + 1] *
                               ((double)clip[k] / clip[3]);
                double fixed = (value + 1024) * 16, rounded = round(fixed);
                /* Native ISP coordinates use four fractional bits. Quantize the
                 * shader result to that grid; arbitrary transformed shell
                 * geometry is not expected to arrive pre-quantized. */
                if (value < -1024 || value > 3071) {
                    TRACE(s, "SGX native scene coordinate out of range draw=%u value=%.9f\n",
                          draw, value);
                    return false;
                }
                xy[k] = rounded;
            }
            if (n >= 4 || clipped) {
                continue;
            }
            depth = viewport[4] + viewport[5] * ((double)clip[2] / clip[3]);
            if (!isfinite(depth)) {
                return false;
            }
            if (n >= 4) {
                continue;
            }
            stl_le_p(payload + position_offset + n * 8, xy[0] << 16 | xy[1]);
            uint32_t depth_bits;
            memcpy(&depth_bits, &depth, 4);
            stl_le_p(payload + position_offset + 4 + n * 8, depth_bits);
        }
    }
    if (records) {
        stl_le_p(payload + control, 0x80000000);
        stl_le_p(payload + control + 4 + s->ta_draw_count * 8, 0xc0000000);
    }
    if (!sgx_vread(s, table + page * 4, 4, &link, "scene free head") ||
        (link >> 16) != 65535) {
        return false;
    }
    next = link & 65535;
    /* Leave at least the two reserved free pages. */
    if (next == 65535 || next == page || next == (status >> 16) ||
        !sgx_vread(s, table + next * 4, 4, &next_link, "scene next page") ||
        (next_link >> 16) != page || (next_link & 65535) == 65535 ||
        (next_link & 65535) == page || (next_link & 65535) == next ||
        !sgx_xlate(s, base + page * 4096, &pa, "scene payload") ||
        !sgx_xlate(s, table + page * 4, &link_pa, "scene head link") ||
        !sgx_xlate(s, table + next * 4, &next_pa, "scene next link")) {
        return false;
    }
    if ((pa >> 12) == (link_pa >> 12) || (pa >> 12) == (next_pa >> 12)) {
        return false;
    }
    if (address_space_write(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED,
                            payload, length) != MEMTX_OK) {
        return false;
    }
    uint8_t detached[4], remaining[4];
    stl_le_p(detached, 0xffffffff);
    stl_le_p(remaining, next_link | 0xffff0000);
    if (address_space_write(&address_space_memory, next_pa, MEMTXATTRS_UNSPECIFIED,
                            remaining, 4) != MEMTX_OK ||
        address_space_write(&address_space_memory, link_pa, MEMTXATTRS_UNSPECIFIED,
                            detached, 4) != MEMTX_OK) {
        /* Restore both links if a physical transaction failed. */
        stl_le_p(remaining, next_link);
        stl_le_p(detached, link);
        address_space_write(&address_space_memory, next_pa, MEMTXATTRS_UNSPECIFIED, remaining, 4);
        address_space_write(&address_space_memory, link_pa, MEMTXATTRS_UNSPECIFIED, detached, 4);
        return false;
    }
    s->regs[0x700 / 4] = (status & 0xffff0000) | next;
    /* When 3D already has this same global pool latched, TA allocation also
     * removes its free head. Firmware reuses the pool for subsequent scenes
     * without issuing another 3D LOAD task. Do not touch a different pool. */
    if ((s->regs[0x600 / 4] & ~15u) == table && s->regs[0x70c / 4] == status) {
        s->regs[0x70c / 4] = s->regs[0x700 / 4];
    }
    s->regs[0x724 / 4] += 0x10001;
    s->regs[0x72c / 4] += 0x10001;
    s->scene_owned = 1;
    s->scene_page = page;
    s->scene_context = (s->regs[0x630 / 4] >> 2) & 1;
    s->scene_directory = s->ta_directory;
    TRACE(s, "SGX scene owns page=%04x context=%u va=%08x bytes=%u free_head=%04x; primitive stream pending\n",
          page, s->scene_context, base + page * 4096, length, next);
    if (records) {
        TRACE(s, "SGX experimental quad records format=%08x control=%08x; region publication pending\n",
              base + page * 4096 + 12, base + page * 4096 + control);
        if (!sgx_scene_regions(s, page * 4096 + control)) {
            TRACE(s, "SGX experimental scene region publication rejected; allocation retained\n");
            return false;
        }
    }
    return true;
}

void sgx_ta_tick(Psp2Sgx *s)
{
    const char *failure = "instruction limit";
    uint32_t head = 0, info = 0;

    if (s->ta_status != 1) {
        return;
    }
    s->ta_executing = true;
    s->ta_failed = false;
    for (unsigned n = 0; n < 256; n++) {
        if (!sgx_vread(s, s->ta_pc, 4, &head, "TA stream")) {
            failure = "stream read";
            break;
        }
        if ((head >> 30) == 0) {
            s->ta_pc = (head & 0x3fffffff) << 2;
            continue;
        }
        if ((head >> 30) == 2) {
            /* The current scene storage holds one draw. Do not silently replace
             * completed geometry when a stream contains another index block. */
            if (s->ta_draw_count == SGX_MAX_DRAWS) {
                failure = "draw capacity";
                break;
            }
            if (!sgx_ta_vertices(s, head)) {
                failure = "index list";
                break;
            }
            const char *backend = getenv("PSP2_SGX_RENDER_SOCKET");
            if (!backend) {
                backend = "/tmp/psp2-sgx-render.sock";
            }
            s->ta_draw_state_count = s->ta_state_count;
            memcpy(s->ta_draw_state, s->ta_state, sizeof(s->ta_state));
            if (!sgx_host_vertices(s, backend)) {
                s->ta_status = 2;
                goto done;
            }
            s->ta_pc = s->ta_next_pc;
            continue;
        }
        if ((head >> 30) == 3) {
            if (!sgx_scene_allocate(s)) {
                failure = "scene allocation";
                break;
            }
            s->ta_status = 4;
            TRACE(s, "SGX TA scene ready vertices=%u draws=%u; DPM completion pending\n",
                  s->ta_clip_count, s->ta_draw_count);
            if (s->scene_owned &&
                (s->regs[0x4a58 / 4] & 0x2000) &&
                s->pds_count < SGX_MAX_PDS) {
                /* Geometry, native records and all region references have
                 * been written successfully. The page remains owned by the
                 * context until downstream work releases it. Deliver the real
                 * TA-finished input through the firmware's event PDS program. */
                s->ta_status = 5;
                s->regs[SGX_EVENT_STATUS / 4] |= 0x2000;
                s->regs[(0x4000 + SGX_EVENT_STATUS) / 4] |= 0x2000;
                sgx_queue_pds(s, s->regs[(SGX_CORE_BANK(0) + SGX_OTHER_PDS_EXEC) / 4] & ~15u,
                              s->regs[(SGX_CORE_BANK(0) + SGX_OTHER_PDS_DATA) / 4] & 31,
                              0x10, 0, 1);
                sgx_update_irq(s);
                TRACE(s, "SGX experimental native scene TA finished; page retained for ISP\n");
            }
            for (unsigned r = 0; r < SGX_NREG; r++) {
                TRACE2(s, "SGX TA EDM sa[%u]=%08x\n", r, s->sa[r]);
            }
            goto done;
        }
        if ((head >> 30) != 1 || (head & (1u << 28))) {
            failure = "command encoding";
            break;
        }
        if (!sgx_vread(s, s->ta_pc + 4, 4, &info, "TA state")) {
            failure = "state word read";
            break;
        }
        if (!sgx_ta_state(s, (head & 0xfffffff) << 4, info, false, 0)) {
            failure = "state PDS";
            break;
        }
        s->ta_pc += 8;
    }
    s->ta_status = 3;
    if (s->state_trace) {
        fprintf(stderr, "SGX TA failed reason=%s pc=%08x head=%08x info=%08x "
                "directory=%08x draws=%u clips=%u state=%u failed=%u\n",
                failure, s->ta_pc, head, info, s->ta_directory,
                s->ta_draw_count, s->ta_clip_count, s->ta_state_count,
                s->ta_failed);
    }
done:
    s->ta_executing = false;
}

/* ------------------------------------------------------------------ *
 * Scheduling
 * ------------------------------------------------------------------ */

static bool sgx_pixel_event(Psp2Sgx *s, unsigned tx, unsigned ty, bool eor)
{
    uint32_t first = s->next_id;
    bool ok = sgx_run_pds(s, s->regs[0xa5c / 4] & ~15u, s->regs[0xa60 / 4] & 31,
                          tx | (ty << 9), 0, 0, 0, !eor, eor, NULL, NULL);
    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        SgxThread *t = &s->thread[n];
        if (t->id > first) {
            for (unsigned step = 0; step < 1024 && ok && t->active && !s->ta_failed; step++) {
                sgx_step(s, t);
            }
            if (t->active || s->ta_failed) {
                if (s->state_trace) {
                    fprintf(stderr, "SGX pixel event failed tile=%u,%u eor=%u "
                            "thread=%u base=%u pc=%x link=%x active=%u failed=%u pbe=%u\n",
                            tx, ty, eor, t->id, t->cbase, t->pc, t->lnk,
                            t->active, s->ta_failed, s->pbe_pending);
                }
                t->active = 0;
                ok = false;
            }
        }
    }
    if ((!ok || s->ta_failed || !s->pbe_pending) && s->state_trace) {
        fprintf(stderr, "SGX pixel event incomplete tile=%u,%u eor=%u "
                "pds_ok=%u failed=%u pbe=%u first_id=%u next_id=%u exec=%08x/%08x "
                "dir=%08x\n",
                tx, ty, eor, ok, s->ta_failed, s->pbe_pending, first, s->next_id,
                s->regs[0xa5c / 4], s->regs[0xa60 / 4], s->ta_directory);
    }
    return ok && !s->ta_failed && s->pbe_pending;
}

/*
 * The end-of-tile tasks of a render in flight, one tile at a time. A tile's task runs as
 * that tile finishes on the hardware, and the tasks read none of the rendered pixels:
 * sgx_pixel_event re-emits the PBE state and this checks it, while only the framebuffer
 * write needs the pixels. So they run while the host raster is still going, which is what
 * lets the microkernel's 3D progress signature move during a render.
 */
typedef struct SgxTilePass {
    Psp2Sgx *s;
    const SgxRegionLayout *l;
    const uint32_t *regions;
    SgxScene *retained;
    uint32_t packet[6];
    unsigned sideband;
    unsigned tx, ty;            /* the next tile whose tasks have to run */
    bool done;
    gint64 released_us;         /* when the last held-back tile was let go */
    const char *failure;
} SgxTilePass;

static bool sgx_tile_pass_tile(SgxTilePass *p)
{
    Psp2Sgx *s = p->s;
    const unsigned tx = p->tx, ty = p->ty;
    unsigned core = (tx & 1) | ((ty & 1) << 1);
    unsigned index = sgx_region_index(p->l, tx, ty);
    uint32_t region = p->regions[core] + index * 12;
    uint32_t header, pointer;

    if (!sgx_vread(s, region, 4, &header, "ISP region") ||
        !sgx_vread(s, region + 4, 4, &pointer, "ISP control") ||
        (header & 0x600) ||
        pointer != p->retained->pages[0] * 4096 + sgx_scene_control(p->retained)) {
        p->failure = "region/control record";
        return false;
    }
    for (unsigned partition = 0; partition < 4; partition++) {
        if ((tx || ty || partition) && !sgx_pixel_event(s, tx, ty, false)) {
            p->failure = "tile pixel event";
            return false;
        }
        if (memcmp(p->packet, s->pbe_words, sizeof(p->packet)) ||
            s->pbe_sideband != p->sideband || s->pbe_flags != 1) {
            p->failure = "tile PBE packet changed";
            return false;
        }
        s->pbe_pending = 0;
    }
    if (++p->tx > p->l->xmax) {
        p->tx = 0;
        if (++p->ty > p->l->ymax) {
            p->done = true;
        }
    }
    return true;
}

/*
 * Called from sgx_isp_render's wait loop, with the lock held.
 *
 * The hardware finishes tiles across the whole render, so the microkernel's 3D progress
 * signature moves until the render ends. How far the host raster has got is not visible, so
 * the last SGX_TILE_RESERVE tiles are held back and let go one every SGX_TILE_RESERVE_US
 * while it is still in flight; sgx_isp_tick runs what is left when it returns. Running every
 * tile at once left the signature still for the rest of a long render - a cold pipeline
 * compile takes 300 ms - and gpu_es4's SGXCheckLockup dumped the GPU before it ended.
 */
#define SGX_TILE_RESERVE        256
#define SGX_TILE_RESERVE_US     10000

static SgxRenderProgressResult sgx_tile_pass_progress(void *opaque)
{
    SgxTilePass *p = opaque;
    const unsigned total = (p->l->xmax + 1) * (p->l->ymax + 1);
    const unsigned left = total - (p->ty * (p->l->xmax + 1) + p->tx);

    if (p->done || p->failure) {
        return SGX_PROGRESS_IDLE;
    }
    if (left <= SGX_TILE_RESERVE) {
        const gint64 now = g_get_monotonic_time();

        if (now - p->released_us < SGX_TILE_RESERVE_US) {
            return SGX_PROGRESS_PACING;
        }
        p->released_us = now;
    }
    return sgx_tile_pass_tile(p) ? SGX_PROGRESS_WORKED : SGX_PROGRESS_IDLE;
}

static bool sgx_scene_reclaim(Psp2Sgx *s)
{
    uint32_t table = s->regs[0x600 / 4] & ~15u;
    uint32_t status = s->regs[0x70c / 4], head = status & 65535;
    uint32_t link, owned;
    hwaddr pa;
    if ((s->regs[0x63c / 4] & 3) != 3 ||
        ((s->regs[0x630 / 4] >> 1) & 1) != s->scene_context ||
        table != (s->regs[0x618 / 4] & ~15u) || table > UINT32_MAX - 0x40000 ||
        status != s->regs[0x700 / 4] || head == 65535 || head == s->scene_page ||
        !(s->regs[0x724 / 4] & 65535) || !(s->regs[0x724 / 4] >> 16) ||
        !(s->regs[0x72c / 4] & 65535) || !(s->regs[0x72c / 4] >> 16) ||
        !sgx_vread(s, table + head * 4, 4, &link, "3D free head") || (link >> 16) != 65535 ||
        !sgx_vread(s, table + s->scene_page * 4, 4, &owned, "3D owned page") || owned != UINT32_MAX ||
        !sgx_xlate(s, table + head * 4, &pa, "3D free head") ||
        !sgx_xlate(s, table + s->scene_page * 4, &pa, "3D released page")) {
        return false;
    }
    if (!sgx_vwrite(s, table + s->scene_page * 4, 4, 0xffff0000 | head, "3D released page")) {
        return false;
    }
    if (!sgx_vwrite(s, table + head * 4, 4, (s->scene_page << 16) | (link & 65535), "3D free head")) {
        sgx_vwrite(s, table + s->scene_page * 4, 4, owned, "3D release rollback");
        return false;
    }
    /* This bounded scene shares one global pool between TA and 3D. Leave
     * the tail and its previous link unchanged when prepending the page. */
    s->regs[0x70c / 4] = s->regs[0x700 / 4] = (status & 0xffff0000) | s->scene_page;
    s->regs[0x724 / 4] -= 0x10001;
    s->regs[0x72c / 4] -= 0x10001;
    TRACE(s, "SGX experimental 3D released page=%04x free_head=%04x\n", s->scene_page, s->scene_page);
    s->scene_owned = 0;
    return true;
}

void sgx_isp_tick(Psp2Sgx *s)
{
    const unsigned width = 960, height = 544, bytes = width * height * 4;
    uint32_t saved_dir = s->ta_directory, saved_sa[SGX_NREG];
    uint32_t packet[6];
    uint32_t directory = (s->regs[SGX_BIF_BANK0 / 4] >> 12) & 15;
    uint32_t base = s->regs[0xcac / 4] & 0xfff00000, framebuffer;
    const unsigned prefix = 0;
    g_autofree uint8_t *request = NULL;
    g_autofree uint8_t *pixels = NULL;
    hwaddr frame_pages[511];
    const char *path = getenv("PSP2_SGX_RENDER_SOCKET");
    const char *failure = "entry state";
    bool saved_executing = s->ta_executing, saved_failed = s->ta_failed;

    if (s->isp_status != 1) {
        return;
    }
    s->isp_status = 2;
    if (!path || directory > 7 || !s->scene_owned || s->pbe_pending ||
        s->ta_draw_count > SGX_MAX_DRAWS) {
        /*
         * Leaving here keeps isp_status at 2, so every later kick is refused and
         * the GPU goes quiet with no completion. Say which condition did it: the
         * silence is otherwise indistinguishable from a render that never returns.
         */
        return;
    }
    memcpy(saved_sa, s->ta_sa, sizeof(saved_sa));
    s->ta_executing = true;
    s->ta_failed = false;
    s->ta_directory = s->regs[(directory ? SGX_BIF_DIR_LIST_BASE1 + (directory - 1) * 4 :
                              SGX_BIF_DIR_LIST_BASE0) / 4];
    memset(s->ta_sa, 0, sizeof(s->ta_sa));
    if (!sgx_pixel_event(s, 0, 0, false)) {
        failure = "first pixel event";
        goto done;
    }
    memcpy(packet, s->pbe_words, sizeof(packet));
    framebuffer = packet[1];
    if (packet[0] != 0x10000 || (framebuffer & 4095) ||
        framebuffer > UINT32_MAX - bytes || packet[2] != 479 || packet[3] ||
        packet[4] != 0x55000000 || packet[5] != 0x21f3bf ||
        s->pbe_sideband != 4 || s->pbe_flags != 1) {
        failure = "PBE surface packet";
        goto done;
    }
    request = g_malloc(bytes);
    pixels = g_malloc(bytes);
    for (unsigned off = 0; off < bytes; off += 4096) {
        if (!sgx_xlate(s, framebuffer + off, &frame_pages[off / 4096], "ISP framebuffer") ||
            address_space_read(&address_space_memory, frame_pages[off / 4096],
                               MEMTXATTRS_UNSPECIFIED, pixels + off,
                               MIN(4096, bytes - off)) != MEMTX_OK) {
            failure = "framebuffer mapping";
            goto done;
        }
    }
    /* No guest pixels are published unless every retained draw succeeds. */
    for (unsigned draw = 0; draw < s->ta_draw_count; draw++) {
        if (!sgx_raster_draw(s, path, draw, base, packet, pixels)) {
            failure = "host raster draw";
            goto done;
        }
    }
    SgxTilePass pass = {
        .s = s, .l = &l, .regions = regions, .retained = retained, .sideband = sideband,
    };

    memcpy(pass.packet, packet, sizeof(pass.packet));
    /* Paired with "render finished": between them the render is on the host GPU. */
    /* Four 256-pixel partitions cover a 32x32 tile. Validate the real EOT
     * output for each partition before committing its eight rows. */
    for (unsigned ty = 0; ty < 17; ty++) {
        for (unsigned tx = 0; tx < 30; tx++) {
            unsigned core = (tx & 1) | ((ty & 1) << 1);
            unsigned local = ((ty % 8) / 4 * 2 + (tx % 8) / 4) * 16 +
                             (ty % 4) * 4 + tx % 4;
            unsigned index = ((tx / 8) * 4 + ty / 8) * 64 + local;
            uint32_t region = regions[core] + index * 12;
            uint32_t header, pointer;
            if (!sgx_vread(s, region, 4, &header, "ISP region") ||
                !sgx_vread(s, region + 4, 4, &pointer, "ISP control") ||
                (header & 0x600) || pointer != s->scene_page * 4096 + sgx_scene_control(s)) {
                failure = "region/control record";
                failure_tx = tx;
                failure_ty = ty;
                goto done;
            }
            for (unsigned partition = 0; partition < 4; partition++) {
                if ((tx || ty || partition) && !sgx_pixel_event(s, tx, ty, false)) {
                    failure = "tile pixel event";
                    failure_tx = tx;
                    failure_ty = ty;
                    failure_partition = partition;
                    goto done;
                }
                if (memcmp(packet, s->pbe_words, sizeof(packet)) ||
                    s->pbe_sideband != 4 || s->pbe_flags != 1) {
                    failure = "tile PBE packet changed";
                    failure_tx = tx;
                    failure_ty = ty;
                    failure_partition = partition;
                    goto done;
                }
                for (unsigned y = ty * 32 + partition * 8;
                     y < MIN(height, ty * 32 + partition * 8 + 8); y++) {
                    unsigned off = (y * width + tx * 32) * 4, left = 128;
                    while (left) {
                        unsigned count = MIN(left, 4096 - (off & 4095));
                        if (address_space_write(&address_space_memory,
                                                frame_pages[off / 4096] + (off & 4095),
                                                MEMTXATTRS_UNSPECIFIED, pixels + off, count) != MEMTX_OK) {
                            failure = "framebuffer write";
                            failure_tx = tx;
                            failure_ty = ty;
                            failure_partition = partition;
                            goto done;
                        }
                        off += count;
                        left -= count;
                    }
                }
            }
        }
    }
    if (!sgx_pixel_event(s, 29, 16, true) || s->pbe_words[0] || s->pbe_flags != 1) {
        failure = "end-of-render event";
        failure_tx = 29;
        failure_ty = 16;
        failure_partition = 4;
        goto done;
    }
    s->pbe_pending = 0;
    for (unsigned off = 0; off < bytes; off += 4096) {
        unsigned count = MIN(4096, bytes - off);
        if (address_space_read(&address_space_memory, frame_pages[off / 4096],
                               MEMTXATTRS_UNSPECIFIED, request + prefix + off, count) != MEMTX_OK ||
            memcmp(request + prefix + off, pixels + off, count)) {
            failure = "framebuffer readback";
            goto done;
        }
    }
    s->isp_status = 3;
    /*
     * Debugging only, with PSP2_SGX_TARGETDUMP set to a directory: each render target's
     * pixels as a PPM beside its alpha as a PGM, named by the target's address. Every
     * render overwrites its target's files periodically, so what is left behind is a late
     * frame rather than the first, empty one.
     */
    if (PSP2_ENV_SET("PSP2_SGX_TARGETDUMP")) {
        static struct { uint32_t address; unsigned renders; } targets[32];
        static unsigned used;
        unsigned t = 0;

        while (t < used && targets[t].address != framebuffer) {
            t++;
        }
        if (t == used && used < ARRAY_SIZE(targets)) {
            targets[used++].address = framebuffer;
        }
        if (t < ARRAY_SIZE(targets) && !(targets[t].renders++ % 64)) {
            const char *dir = g_getenv("PSP2_SGX_TARGETDUMP");
            g_autofree char *name = g_strdup_printf("%s/target-%08x-%ux%u.ppm", dir,
                                                    framebuffer, width, height);
            g_autofree char *alpha_name = g_strdup_printf("%s/target-%08x-%ux%u-a.pgm", dir,
                                                          framebuffer, width, height);
            g_autofree uint8_t *rgba = NULL;
            const uint8_t *src = pixels;
            GString *ppm = g_string_new(NULL);
            GString *pgm = g_string_new(NULL);
            unsigned amin = 255, amax = 0;
            /* Colour under a dead alpha and a target nothing drew into look alike. */
            unsigned cmin = 255, cmax = 0, covered = 0;

            /* An F16 target is clamped to RGBA8 the way the frame recording does it. */
            if (bpp == 8) {
                rgba = g_malloc((size_t)width * height * 4);
                sgx_frame_preview(pixels, rgba, width * height);
                src = rgba;
            }
            g_string_append_printf(ppm, "P6\n%u %u\n255\n", width, height);
            g_string_append_printf(pgm, "P5\n%u %u\n255\n", width, height);
            for (unsigned p = 0; p < width * height; p++) {
                const uint8_t a = src[p * 4 + 3];

                g_string_append_len(ppm, (const char *)src + p * 4, 3);
                g_string_append_len(pgm, (const char *)&a, 1);
                amin = MIN(amin, a);
                amax = MAX(amax, a);
                for (unsigned c = 0; c < 3; c++) {
                    cmin = MIN(cmin, src[p * 4 + c]);
                    cmax = MAX(cmax, src[p * 4 + c]);
                }
                covered += src[p * 4] || src[p * 4 + 1] || src[p * 4 + 2];
            }
            g_file_set_contents(name, ppm->str, ppm->len, NULL);
            g_file_set_contents(alpha_name, pgm->str, pgm->len, NULL);
            fprintf(stderr, "psp2.sgx targetdump: %08x %ux%u format=%08x bpp=%u alpha %u..%u "
                    "rgb %u..%u coloured=%u/%u draws=%u render=%u\n", framebuffer, width, height,
                    format, bpp, amin, amax, cmin, cmax, covered, width * height,
                    retained ? retained->draw_count : 0, targets[t].renders);
            fflush(stderr);
            g_string_free(ppm, TRUE);
            g_string_free(pgm, TRUE);
        }
    }
    TRACE(s, "SGX experimental ISP wrote framebuffer=%08x bytes=%u tiles=510; reclamation pending\n",
          framebuffer, bytes);
    if (psp2_frame_stream_enabled()) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        g_autofree char *meta = g_strdup_printf("{\"gpu_address\":%u,\"physical\":%" PRIu64 "}",
                                                framebuffer, (uint64_t)frame_pages[0]);

        psp2_frame_stream_write(PSP2_FRAME_SGX, now, request + prefix, width, height,
                                framebuffer, true, meta);
        fprintf(stderr, "SGX FRAME guest_ns=%" PRId64 " gpu=%08x physical=%08" PRIx64 "\n",
                now, framebuffer, (uint64_t)frame_pages[0]);
    }
    const char *dump = getenv("PSP2_SGX_FRAME_DUMP");
    if (dump && !g_file_set_contents(dump, (const char *)request + prefix, bytes, NULL)) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: could not write diagnostic frame dump\n");
    }
    if (s->pds_count < SGX_MAX_PDS && (s->regs[0x4a58 / 4] & 0x40001) == 0x40001 &&
        sgx_scene_reclaim(s)) {
        /* Memory-free and pixel-end-render are now results of completed work.
         * The firmware's event handler performs its own fence/host notification. */
        s->regs[SGX_EVENT_STATUS / 4] |= 0x40001;
        s->regs[(0x4000 + SGX_EVENT_STATUS) / 4] |= 0x40001;
        sgx_queue_pds(s, s->regs[(SGX_CORE_BANK(0) + SGX_OTHER_PDS_EXEC) / 4] & ~15u,
                      s->regs[(SGX_CORE_BANK(0) + SGX_OTHER_PDS_DATA) / 4] & 31,
                      0xc, 0, 1);
        sgx_update_irq(s);
        s->ta_status = s->isp_status = 0;
        TRACE(s, "SGX experimental native render finished; firmware completion queued\n");
    } else {
        /*
         * Withholding leaves isp_status at 2, so every later kick is refused and
         * the GPU never speaks again. Name the reason: without this the model
         * simply goes quiet and the guest's lockup watchdog is the only report.
         */
        EVENTLOG(s, "render withheld reason=%s", failure ? failure : "reclaim");
        failure = "DPM reclaim/event queue";
        TRACE(s, "SGX experimental render reclamation unsupported; completion withheld\n");
    }
done:
    memcpy(s->ta_sa, saved_sa, sizeof(saved_sa));
    s->ta_directory = saved_dir;
    s->ta_executing = saved_executing;
    s->ta_failed = saved_failed;
    if (!s->ta_status && s->ta_kick_pending) {
        s->ta_kick_pending = 0;
        sgx_ta_start(s, s->ta_kick_directory, s->ta_kick_pc);
    }
    /* Any status left set here means no completion was generated: the ISP is stranded. */
    if (s->isp_status) {
        EVENTLOG(s, "render incomplete status=%u reason=%s", s->isp_status,
                 failure ? failure : "none");
    }
    if (s->isp_status == 2) {
        TRACE(s, "SGX experimental ISP rejected unsupported work; no render completion\n");
        if (s->state_trace) {
            fprintf(stderr, "SGX ISP failed reason=%s tile=%u,%u partition=%u "
                    "directory=%u draws=%u scene_page=%u pbe=%u "
                    "packet=%08x/%08x/%08x/%08x/%08x/%08x sideband=%x flags=%x\n",
                    failure, failure_tx, failure_ty, failure_partition, directory,
                    s->ta_draw_count, s->scene_page, s->pbe_pending,
                    s->pbe_words[0], s->pbe_words[1], s->pbe_words[2],
                    s->pbe_words[3], s->pbe_words[4], s->pbe_words[5],
                    s->pbe_sideband, s->pbe_flags);
        }
    }
}
