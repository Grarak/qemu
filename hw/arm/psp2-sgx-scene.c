/* Vita SGX native scene storage and bounded host-backed ISP execution. */
#include "qemu/osdep.h"
#include <math.h>
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "system/address-spaces.h"
#include "psp2-sgx-internal.h"
#include "qemu/timer.h"
#include "psp2-frame-stream.h"
#include "psp2-sgx-shader.h"

/*
 * TE_AA (0x204) bits X (31) and Y (30) take two samples per pixel along an
 * axis. libgxm creates 2x MSAA render targets with two samples in Y only and
 * 4x with two in each axis.
 */
bool sgx_region_layout(Psp2Sgx *s, SgxRegionLayout *layout)
{
    uint32_t x = s->regs[0x208 / 4], y = s->regs[0x20c / 4], screen = s->regs[0x210 / 4];
    uint32_t aa = s->regs[0x204 / 4];

    if ((aa & 0x3fffffff) ||
        !sgx_region_decode(x, y, s->regs[0x214 / 4], aa >> 31 ? 2 : 1, (aa >> 30) & 1 ? 2 : 1,
                           screen & 255, (screen >> 12) & 255, layout)) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: unsupported region layout "
                      "%08x/%08x/%08x/%08x aa=%08x/%08x\n", x, y, screen, s->regs[0x214 / 4],
                      aa, s->regs[(SGX_CORE_BANK(0) + 0x204) / 4]);
        return false;
    }
    return true;
}

/*
 * The ISP has its own copies of the layout, which the microkernel programs
 * before ISP_START_RENDER: ISP_MTILE1/2 (0x520/0x524), ISP_MTILE (0x528), core
 * 0's region array at ISP_RGN_BASE (0x408), cores 1-3 at MASTER_ISP_RGN_BASE1-3
 * (0x4510-0x4518), each MASTER_ISP_RGN (0x451c) bytes long. It may program the
 * TE registers for the next TA before the render runs. No ISP register holds
 * the screen size; the region header flagged LASTREGION is the
 * last on-screen tile. 3D_AA_MODE (0x42c) is 1 for 2x and 2 for 4x samples,
 * the numbering gpu_es4 gives its render targets with two samples in Y only
 * and in each axis; MASTER_ISP_RGN must then hold the scaled array.
 */
static bool sgx_isp_regions(Psp2Sgx *s, SgxRegionLayout *l, uint32_t bases[SGX_NCORES])
{
    uint32_t x = s->regs[0x520 / 4], y = s->regs[0x524 / 4], stride = s->regs[0x528 / 4];
    uint32_t size = s->regs[0x451c / 4], mode = s->regs[0x42c / 4];

    if (mode > 2 || !sgx_region_decode(x, y, stride, mode == 2 ? 2 : 1, mode ? 2 : 1, 0, 0, l) ||
        size != l->count * l->count * l->width * l->height * 12) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: unsupported ISP region layout "
                      "%08x/%08x/%08x size=%x aa=%x/%x\n", x, y, stride, size, mode,
                      s->regs[(SGX_CORE_BANK(0) + 0x42c) / 4]);
        return false;
    }
    bases[0] = s->regs[0x408 / 4] & ~3u;
    for (unsigned core = 1; core < SGX_NCORES; core++) {
        bases[core] = s->regs[(0x4510 + (core - 1) * 4) / 4] & ~3u;
    }
    for (unsigned tx = 0; tx < l->count * l->width; tx++) {
        for (unsigned ty = 0; ty < l->count * l->height; ty++) {
            uint32_t header;

            if (!sgx_vread(s, bases[0] + sgx_region_index(l, tx, ty) * 12, 4, &header,
                           "ISP region")) {
                return false;
            }
            if (header & 0x80000000) {
                l->xmax = tx;
                l->ymax = ty;
                return true;
            }
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: ISP region array %08x has no last region\n",
                  bases[0]);
    return false;
}

/* Empty-region initialisation. The layout is checked against the guest's
 * last-region LUT; what else the hardware's init pulse writes is not known.
 * This initializes storage only: it never finishes a TA or an ISP job. */
bool sgx_region_init(Psp2Sgx *s)
{
    SgxRegionLayout l;
    unsigned idx = (s->regs[SGX_BIF_BANK0 / 4] >> 4) & 15;
    uint32_t saved_dir = s->ta_directory;
    bool saved_executing = s->ta_executing, ok = false;
    unsigned bytes;
    g_autofree uint8_t *headers = NULL;
    /* At most 48 pages of headers, plus one when an array starts mid-page. */
    hwaddr pages[4][49];

    if (!sgx_region_layout(s, &l)) {
        return false;
    }
    if (idx > 7) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: region init: TA directory %u\n", idx);
        return false;
    }
    bytes = l.count * l.count * l.width * l.height * 12;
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
    for (unsigned tx = 0; tx < l.count * l.width; tx++) {
        for (unsigned ty = 0; ty < l.count * l.height; ty++) {
            unsigned mx = tx / l.width, my = ty / l.height, macro = mx * l.count + my;
            uint32_t word = (tx * 4 << 16) | (ty * 4) | (macro << 12) | 0x400;

            if (tx > l.xmax || ty > l.ymax) {
                word |= 0x200;
            } else {
                if (tx == MIN(l.xmax, (mx + 1) * l.width - 1) &&
                    ty == MIN(l.ymax, (my + 1) * l.height - 1)) {
                    word |= 0x10000000;
                }
                if (tx == l.xmax && ty == l.ymax) {
                    word |= 0x80000000;
                }
            }
            stl_le_p(headers + sgx_region_index(&l, tx, ty) * 12, word);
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
    ok = true;
out:
    s->ta_directory = saved_dir;
    s->ta_executing = saved_executing;
    return ok;
}

/*
 * A decoded vertex task, kept for as long as the instructions at its entry are
 * unchanged. Decoding a task cost about as much as running it for a few vertices,
 * and every draw that uses a task decoded it again, so the decode is kept. The
 * window is re-read and compared on every use, which is two page translations and
 * a 2 KB compare, so guest code that overwrites a task is decoded again.
 */
typedef struct SgxCachedVertex {
    uint64_t code[SGX_USSE_WINDOW];
    unsigned words;                 /* instructions the window held */
    SgxVertexProgram program;
    /* The program as a compute module, compiled when the host stage first wants it. */
    SgxVertexCompute compute;
    bool compiled, uncompilable;
} SgxCachedVertex;

#define SGX_VERTEX_CACHE_MAX 64

/* Debugging counters; the SGX worker is the only thread that reaches these. */
uint64_t sgx_vertex_lookups, sgx_vertex_decodes;
/*
 * Vertices whose program is straight-line and reads neither memory nor a texture,
 * against those whose program is not: what a host vertex stage could take, and
 * what would stay on the interpreter.
 */
static uint64_t sgx_vertex_simple, sgx_vertex_complex;
/* Why a vertex is excluded; a program may be excluded for more than one reason. */
static uint64_t sgx_vertex_branching, sgx_vertex_loading, sgx_vertex_sampling;
/* Vertices the Vulkan device ran, against the rest, which the interpreter ran. */
static uint64_t sgx_vertex_device;
/* Dispatch batches, the jobs in them, and vertices checked against the interpreter. */
static uint64_t sgx_vertex_batches, sgx_vertex_batched, sgx_vertex_checked;

static void sgx_cached_vertex_free(void *opaque)
{
    SgxCachedVertex *cached = opaque;

    sgx_vertex_free(&cached->program);
    sgx_vertex_compute_free(&cached->compute);
    g_free(cached);
}

void sgx_vertex_cache_init(Psp2Sgx *s)
{
    s->vertex_programs = g_hash_table_new_full(g_direct_hash, g_direct_equal, NULL,
                                               sgx_cached_vertex_free);
}

void sgx_vertex_cache_clear(Psp2Sgx *s)
{
    if (s->vertex_programs) {
        g_hash_table_remove_all(s->vertex_programs);
    }
}

/* Reads the window at entry into code and returns the program it decodes to. */
static SgxCachedVertex *sgx_vertex_cached(Psp2Sgx *s, uint32_t entry,
                                          uint32_t entry_pc, uint64_t *code,
                                          Error **errp)
{
    g_autofree uint8_t *raw = g_malloc0(SGX_USSE_WINDOW * 8);
    SgxCachedVertex *cached;
    unsigned words;

    memset(code, 0, SGX_USSE_WINDOW * sizeof(*code));
    if (sgx_vread_bytes(s, entry, raw, SGX_USSE_WINDOW * 8, "host vertex shader")) {
        words = SGX_USSE_WINDOW;
    } else {
        /* The window may run past the end of the heap; stop at the first unmapped word. */
        for (words = 0; words < SGX_USSE_WINDOW; words++) {
            if (!sgx_vread_bytes(s, entry + words * 8, raw + words * 8, 8,
                                 "host vertex shader")) {
                break;
            }
        }
        if (!words) {
            error_setg(errp, "vertex task at %08x is unmapped", entry);
            return NULL;
        }
    }
    for (unsigned n = 0; n < words; n++) {
        code[n] = ldq_le_p(raw + n * 8);
    }
    cached = g_hash_table_lookup(s->vertex_programs, GUINT_TO_POINTER(entry));
    if (cached && cached->words == words &&
        !memcmp(cached->code, code, words * sizeof(*code))) {
        return cached;
    }
    if (g_hash_table_size(s->vertex_programs) >= SGX_VERTEX_CACHE_MAX) {
        /* Queued jobs point at cached modules, so they run before the turnover. */
        if (!sgx_vertex_flush(s)) {
            error_setg(errp, "queued vertex jobs failed before the program cache "
                       "turned over");
            return NULL;
        }
        g_hash_table_remove_all(s->vertex_programs);
    }
    cached = g_new0(SgxCachedVertex, 1);
    if (!sgx_vertex_decode(code, entry_pc, &cached->program, errp)) {
        g_free(cached);
        return NULL;
    }
    memcpy(cached->code, code, words * sizeof(*code));
    cached->words = words;
    g_hash_table_insert(s->vertex_programs, GUINT_TO_POINTER(entry), cached);
    return cached;
}

/*
 * The vertex stage runs on the Vulkan device where the program compiles to a
 * compute module, and on the interpreter otherwise. PSP2_SGX_VERTEX_COMPUTE=0
 * keeps every program on the interpreter, and "verify" runs both and reports
 * where they differ. The interpreter stays the specification either way.
 */
static int sgx_vertex_compute_mode(void)
{
    static int mode = -1;

    if (mode < 0) {
        const char *value = g_getenv("PSP2_SGX_VERTEX_COMPUTE");

        mode = !value ? 1 : !strcmp(value, "verify") ? 2 : atoi(value) ? 1 : 0;
    }
    return mode;
}

/* The device runs the stage when the program compiled and its textures suit it. */
static bool sgx_vertex_on_device(Psp2Sgx *s, SgxCachedVertex *cached,
                                 const SgxVertexTexture *textures)
{
    if (!sgx_vertex_compute_mode() || !s->renderer || cached->uncompilable) {
        return false;
    }
    if (!cached->compiled) {
        Error *err = NULL;

        if (!sgx_vertex_compile(&cached->program, &cached->compute, &err)) {
            error_free(err);
            cached->uncompilable = true;
            return false;
        }
        cached->compiled = true;
    }
    for (unsigned t = 0; t < SGX_VERTEX_TEXTURES; t++) {
        /* The module samples a texture's top level only. */
        if (textures[t].texels && textures[t].layout.levels > 1) {
            return false;
        }
    }
    return true;
}

static void sgx_vertex_parameters(SgxVertexParameters *parameters, unsigned count,
                                  const SgxVertexTexture *textures)
{
    *parameters = (SgxVertexParameters){ .vertices = count };
    for (unsigned t = 0; t < SGX_VERTEX_TEXTURES; t++) {
        const SgxTextureLayout *layout = &textures[t].layout;

        parameters->width[t] = MAX(layout->width, 1);
        parameters->height[t] = MAX(layout->height, 1);
        parameters->flags[t] = (layout->f16 ? SGX_VERTEX_TEXTURE_F16 : 0) |
                               (layout->nearest ? SGX_VERTEX_TEXTURE_NEAREST : 0) |
                               (layout->repeat_u ? SGX_VERTEX_TEXTURE_REPEAT_U : 0) |
                               (layout->repeat_v ? SGX_VERTEX_TEXTURE_REPEAT_V : 0);
    }
}

/* Diagnostic: a rejected vertex program with its code window and SA image. */
static bool sgx_host_vertices_failed(Psp2Sgx *s, uint32_t task, const uint64_t *code,
                                     Error *err)
{
    g_autoptr(GString) words = g_string_new(NULL);

    for (unsigned n = 0; n < SGX_USSE_WINDOW; n++) {
        g_string_append_printf(words, " %016" PRIx64, code[n]);
    }
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: host shader: %s; task=%08x code:%s\n",
                  error_get_pretty(err), task, words->str);
    for (unsigned n = 0; n < SGX_NREG; n += 8) {
        const uint32_t *sa = s->ta_sa + n;

        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: host shader sa%03u %08x %08x %08x "
                      "%08x %08x %08x %08x %08x\n", n, sa[0], sa[1], sa[2], sa[3],
                      sa[4], sa[5], sa[6], sa[7]);
    }
    error_free(err);
    return false;
}

/* A vertex program's LD reads through the MMU context its code comes from. */
static bool sgx_host_vertex_load(void *opaque, uint32_t address, uint32_t *word)
{
    return sgx_vread(opaque, address, 4, word, "vertex load");
}

/*
 * A draw whose vertex stage the device has not run yet. Its slot in the scene is
 * already reserved, so the draws keep the order the stream gave them; the flush
 * fills the slot's vertices in. The job owns every input it points at, including
 * a reference to the compiled module, so it survives the program cache turning
 * over between the queue and the flush.
 */
typedef struct SgxPendingVertex {
    GArray *spirv;
    SgxVertexParameters parameters;
    uint32_t *primary;                  /* count * SGX_USSE_REGISTERS words */
    uint32_t secondary[SGX_USSE_REGISTERS];
    SgxVertexTexture textures[SGX_VERTEX_TEXTURES];
    GPtrArray *texels;                  /* the decoded texels the textures point at */
    SgxVertexOutput *out;
    unsigned count, scene, draw;
    const SgxVertexProgram *program;    /* verify mode only; owned by the cache */
} SgxPendingVertex;

/* Queue this many attribute bytes at most, so one scene cannot grow unbounded. */
#define SGX_VERTEX_BATCH_BYTES (64u << 20)

static void sgx_pending_vertex_clear(SgxPendingVertex *pending)
{
    g_clear_pointer(&pending->spirv, g_array_unref);
    g_clear_pointer(&pending->primary, g_free);
    g_clear_pointer(&pending->texels, g_ptr_array_unref);
    g_clear_pointer(&pending->out, g_free);
}

/* Drop the queue, leaving the draws it filled in alone. */
static void sgx_vertex_clear(Psp2Sgx *s)
{
    if (s->vertex_jobs) {
        g_array_set_size(s->vertex_jobs, 0);
    }
    s->vertex_job_bytes = 0;
}

/*
 * Drop the queue and take back the draws it reserved. A queued job appends its
 * draw as soon as the TA tiles it and only fills in the vertex words at the
 * flush, so abandoning a job without this would leave the scene holding a draw
 * whose vertices were never written, which the raster would read as geometry.
 */
void sgx_vertex_discard(Psp2Sgx *s)
{
    const unsigned count = s->vertex_jobs ? s->vertex_jobs->len : 0;
    unsigned first[SGX_MAX_SCENES];

    for (unsigned n = 0; n < SGX_MAX_SCENES; n++) {
        first[n] = SGX_MAX_DRAWS;
    }
    for (unsigned n = 0; n < count; n++) {
        const SgxPendingVertex *p = &g_array_index(s->vertex_jobs, SgxPendingVertex, n);

        if (p->scene < SGX_MAX_SCENES) {
            first[p->scene] = MIN(first[p->scene], p->draw);
        }
    }
    for (unsigned n = 0; n < SGX_MAX_SCENES; n++) {
        SgxScene *scene = &s->scene[n];

        if (first[n] < scene->draw_count) {
            scene->draw_words = scene->offset[first[n]];
            scene->draw_count = first[n];
        }
    }
    sgx_vertex_clear(s);
}

/* Put one draw's finished vertices into the scene slot reserved for them. */
static void sgx_vertex_store(Psp2Sgx *s, unsigned index, unsigned draw,
                             const SgxVertexOutput *positions, unsigned count)
{
    SgxScene *scene = &s->scene[index];

    for (unsigned n = 0; n < count; n++) {
        memcpy(s->ta_clip + n * 4, positions[n].position, 16);
        memcpy(sgx_draw_vertex(scene, draw, n), &positions[n], sizeof(positions[n]));
    }
    s->ta_clip_count = count;
}

/* Takes ownership of texels and out. */
static void sgx_vertex_queue(Psp2Sgx *s, SgxCachedVertex *cached,
                             const SgxVertexTexture *textures, GPtrArray *texels,
                             unsigned draw, SgxVertexOutput *out)
{
    const size_t words = (size_t)s->ta_vertex_count * SGX_USSE_REGISTERS;
    SgxPendingVertex pending = {
        .spirv = g_array_ref(cached->compute.spirv),
        .primary = g_memdup2(s->ta_vertex_pa, words * sizeof(uint32_t)),
        .texels = texels,
        .out = out,
        .count = s->ta_vertex_count,
        .scene = s->ta_scene,
        .draw = draw,
        .program = &cached->program,
    };

    sgx_vertex_parameters(&pending.parameters, pending.count, textures);
    memcpy(pending.secondary, s->ta_sa, sizeof(pending.secondary));
    memcpy(pending.textures, textures, sizeof(pending.textures));
    if (!s->vertex_jobs) {
        s->vertex_jobs = g_array_new(FALSE, TRUE, sizeof(SgxPendingVertex));
        g_array_set_clear_func(s->vertex_jobs, (GDestroyNotify)sgx_pending_vertex_clear);
    }
    g_array_append_val(s->vertex_jobs, pending);
    s->vertex_job_bytes += words * sizeof(uint32_t);
}

bool sgx_vertex_flush(Psp2Sgx *s)
{
    const unsigned count = s->vertex_jobs ? s->vertex_jobs->len : 0;
    g_autofree Psp2SgxVertexJob *jobs = NULL;
    Error *err = NULL;
    bool ok;

    if (!count) {
        return true;
    }
    jobs = g_new0(Psp2SgxVertexJob, count);
    for (unsigned n = 0; n < count; n++) {
        const SgxPendingVertex *p = &g_array_index(s->vertex_jobs, SgxPendingVertex, n);

        jobs[n] = (Psp2SgxVertexJob){
            .spirv = &g_array_index(p->spirv, uint32_t, 0),
            .words = p->spirv->len,
            .parameters = p->parameters,
            .primary = p->primary,
            .secondary = p->secondary,
            .textures = p->textures,
            .count = p->count,
            .out = p->out,
        };
    }
    /*
     * Debugging: a scene's whole vertex stage runs inside this one call, so a
     * heavy scene stalls the guest's view of the GPU for however long it takes.
     * The firmware has its own host watchdog, so the time matters.
     */
    const gint64 began = g_get_monotonic_time();
    unsigned batched = 0;

    ok = psp2_sgx_vulkan_vertex_batch(s->renderer, jobs, count, &err);
    for (unsigned n = 0; n < count; n++) {
        batched += jobs[n].count;
    }
    EVENTLOG(s, "vertex batch jobs=%u vertices=%u host_us=%" PRId64 " ok=%d",
             count, batched, g_get_monotonic_time() - began, ok);
    if (!ok) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: vertex batch of %u draws failed: %s\n",
                      count, error_get_pretty(err));
        error_free(err);
    } else {
        /* Verification reads the job's own inputs, not the TA's current ones. */
        const SgxVertexMemory memory = { .read = sgx_host_vertex_load, .opaque = s };

        sgx_vertex_batches++;
        sgx_vertex_batched += count;
        for (unsigned n = 0; n < count; n++) {
            const SgxPendingVertex *p = &g_array_index(s->vertex_jobs, SgxPendingVertex, n);

            sgx_vertex_store(s, p->scene, p->draw, p->out, p->count);
            sgx_vertex_device += p->count;
            if (sgx_vertex_compute_mode() == 2) {
                sgx_vertex_verified(s, p->program, p->secondary, p->primary, p->textures,
                                    &memory, p->count, p->out);
                sgx_vertex_checked += p->count;
            }
        }
    }
    /* The draws are filled in when the batch ran, and unwritten when it did not. */
    if (ok) {
        sgx_vertex_clear(s);
    } else {
        sgx_vertex_discard(s);
    }
    return ok;
}

/* Host vertex execution is synchronous: host load delays execution, not guest
 * GPU time. It never writes guest memory or events.
 */
static bool sgx_host_vertices(Psp2Sgx *s)
{
    uint32_t task = s->ta_vertex_task[0];
    uint32_t entry = ((s->regs[(SGX_USE_CODE_BASE0 + (task & 15) * 4) / 4] &
                       0x3ffffff) << 6) + ((task >> 4) & 0xfffff) * 8;
    uint64_t code[SGX_USSE_WINDOW];
    g_autofree SgxVertexOutput *positions = NULL;
    g_autoptr(GPtrArray) texels = g_ptr_array_new_with_free_func(g_free);
    SgxVertexTexture textures[SGX_VERTEX_TEXTURES] = { 0 };
    const SgxVertexMemory memory = { .read = sgx_host_vertex_load, .opaque = s };
    const SgxVertexProgram *program;
    SgxCachedVertex *cached;
    Error *err = NULL;
    bool ok;

    QEMU_BUILD_BUG_ON(SGX_NREG != SGX_USSE_REGISTERS);
    if (!s->ta_vertex_count) {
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
    /* PHAS successors are absolute within the selected USE code heap, so the
     * task's instruction index goes with its code. The window may run past the
     * end of the heap; unmapped words read as zero. */
    cached = sgx_vertex_cached(s, entry, (task >> 4) & 0xfffff, code, &err);
    if (!cached) {
        return sgx_host_vertices_failed(s, task, code, err);
    }
    program = &cached->program;
    for (unsigned n = 0; n < ARRAY_SIZE(program->primary); n++) {
        uint32_t unloaded = program->primary[n] & ~s->ta_vertex_pa_loaded[n];

        if (unloaded) {
            error_setg(&err, "vertex program reads PA word %u, which the PDS program "
                       "does not load", n * 32 + ctz32(unloaded));
            return sgx_host_vertices_failed(s, task, code, err);
        }
    }
    /* A dependent read takes its texture state from the SA image. */
    for (unsigned t = 0; t < SGX_VERTEX_TEXTURES && program->texture_state[t] >= 0; t++) {
        uint8_t *data = sgx_texture_load(s, s->ta_sa + program->texture_state[t],
                                         &textures[t].layout, &err);

        if (!data) {
            return sgx_host_vertices_failed(s, task, code, err);
        }
        g_ptr_array_add(texels, data);
        textures[t].texels = data;
    }
    /*
     * The retained draw keeps each vertex's output words after the position; the
     * raster iterates the texture coordinate sets its pixel program issues.
     */
    const bool device = sgx_vertex_on_device(s, cached, textures);

    positions = g_new(SgxVertexOutput, s->ta_vertex_count);
    /*
     * The interpreter runs before the draw is reserved, so a program it refuses
     * leaves the scene as it was. A device job reserves its draw first and fills
     * it in at the flush, which is what lets a scene's draws share a dispatch.
     */
    if (!device) {
        ok = sgx_vertex_run(program, s->ta_sa, s->ta_vertex_pa, textures, &memory,
                            s->ta_vertex_count, positions, &err);
        if (!ok) {
            return sgx_host_vertices_failed(s, task, code, err);
        }
    }
    const unsigned draw = s->ta_draw_count;
    const uint64_t words = s->ta_draw_words + SGX_DRAW_STATE +
                           (uint64_t)s->ta_vertex_count * SGX_DRAW_VERTEX;

    QEMU_BUILD_BUG_ON(sizeof(SgxVertexOutput) != SGX_DRAW_VERTEX * 4);
    if (s->ta_vertex_count < (s->ta_primitive == 2 ? 1 : s->ta_primitive == 1 ? 2 : 3) ||
        s->ta_draw_state_count != SGX_DRAW_STATE ||
        draw >= SGX_MAX_DRAWS || words > SGX_MAX_DRAW_WORDS) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: host vertices: unsupported draw "
                      "vertices=%u state=%u draws=%u words=%" PRIu64 "\n",
                      s->ta_vertex_count, s->ta_draw_state_count, draw, words);
        return false;
    }
    if (draw == s->ta_draw_capacity) {
        s->ta_draw_capacity = MAX(draw * 2, 16);
        s->ta_draw_offset = g_renew(uint32_t, s->ta_draw_offset, s->ta_draw_capacity);
        s->ta_draw_vertices = g_renew(uint32_t, s->ta_draw_vertices, s->ta_draw_capacity);
        s->ta_draw_primitive = g_renew(uint32_t, s->ta_draw_primitive, s->ta_draw_capacity);
    }
    if (words > s->ta_draw_word_capacity) {
        s->ta_draw_word_capacity = MIN(MAX(words, (uint64_t)s->ta_draw_word_capacity * 2),
                                       SGX_MAX_DRAW_WORDS);
        s->ta_draw = g_renew(uint32_t, s->ta_draw, s->ta_draw_word_capacity);
    }
    s->ta_draw_offset[draw] = s->ta_draw_words;
    s->ta_draw_vertices[draw] = s->ta_vertex_count;
    s->ta_draw_primitive[draw] = s->ta_primitive;
    memcpy(sgx_draw_state(s, draw), s->ta_draw_state, SGX_DRAW_STATE * 4);
    for (unsigned n = 0; n < s->ta_vertex_count; n++) {
        memcpy(s->ta_clip + n * 4, positions[n].position, 16);
        memcpy(sgx_draw_vertex(s, draw, n), &positions[n], sizeof(positions[n]));
    }
    s->ta_draw_words = words;
    s->ta_draw_count++;
    if (!device) {
        sgx_vertex_store(s, s->ta_scene, draw, positions, s->ta_vertex_count);
        return true;
    }
    /*
     * The clip array is only traced and its count gates scene allocation, so the
     * count can be set now and the positions written at the flush.
     */
    s->ta_clip_count = s->ta_vertex_count;
    sgx_vertex_queue(s, cached, textures, g_steal_pointer(&texels), draw,
                     g_steal_pointer(&positions));
    if (s->vertex_job_bytes >= SGX_VERTEX_BATCH_BYTES) {
        return sgx_vertex_flush(s);
    }
    return true;
}

/* Reserve one global parameter page for the retained position payload. This
 * is an opt-in allocation stage, not a complete scene or a TA completion. */
/* Publish a conservative tile list for the supported fullscreen opaque quad.
 * Both triangles may be submitted to every tile: ISP coverage clips them.
 * Each tile has one owner among four cores. No completion is emitted here. */
static bool sgx_scene_regions(Psp2Sgx *s, uint32_t control)
{
    SgxRegionLayout l;
    unsigned entries, published = 0;
    g_autofree uint32_t *headers = NULL;

    if (!sgx_region_layout(s, &l) || (control & ~0x0fffffc0u)) {
        return false;
    }
    entries = l.count * l.count * l.width * l.height;
    headers = g_new(uint32_t, 4 * entries);
    for (unsigned core = 0; core < 4; core++) {
        uint32_t base = s->regs[(0x821c + core * 0x4000) / 4];
        if ((uint64_t)base + entries * 12 > (1ULL << 32)) {
            return false;
        }
        for (unsigned tx = 0; tx < l.count * l.width; tx++) {
            for (unsigned ty = 0; ty < l.count * l.height; ty++) {
                unsigned macro = tx / l.width * l.count + ty / l.height;
                unsigned index = sgx_region_index(&l, tx, ty);
                uint32_t old;
                if (!sgx_vread(s, base + index * 12, 4, &old, "scene region") ||
                    /* Header coordinates and macrotile must match the initializer. */
                    (old & 0x00fff0ff) != ((tx * 4 << 16) | (macro << 12) | ty * 4)) {
                    return false;
                }
                unsigned owner = (tx & 1) | ((ty & 1) << 1);
                bool covered = tx <= l.xmax && ty <= l.ymax && owner == core;
                headers[core * entries + index] = covered ?
                    ((old & ~0x03000400u) | (core << 24)) : (old | 0x400);
                published += covered;
            }
        }
    }
    /* A 12-byte header can straddle a page. Use virtual writes, not a linear
     * physical write, after checking every word's mapping. */
    for (unsigned core = 0; core < 4; core++) {
        uint32_t base = s->regs[(0x821c + core * 0x4000) / 4];
        for (unsigned index = 0; index < entries; index++) {
            hwaddr pa;
            if (!sgx_xlate(s, base + index * 12 + 4, &pa, "scene control pointer") ||
                !sgx_xlate(s, base + index * 12 + 8, &pa, "scene region end")) {
                return false;
            }
        }
    }
    for (unsigned core = 0; core < 4; core++) {
        uint32_t base = s->regs[(0x821c + core * 0x4000) / 4];
        for (unsigned index = 0; index < entries; index++) {
            uint32_t h = headers[core * entries + index];
            if (!sgx_vwrite(s, base + index * 12 + 4, 4, h & 0x400 ? 0 : control,
                            "scene control pointer") ||
                !sgx_vwrite(s, base + index * 12, 4, h, "scene region publish")) {
                return false;
            }
        }
    }
    return true;
}

/* Allocation rejections name their check under PSP2_SGX_STATE_TRACE. */
static bool scene_reject(Psp2Sgx *s, unsigned draw, unsigned vertex, const char *reason)
{
    if (s->state_trace) {
        fprintf(stderr, "SGX scene allocation rejected reason=%s draw=%u", reason, draw);
        if (draw < s->ta_draw_count && vertex < s->ta_draw_vertices[draw]) {
            float clip[4];

            memcpy(clip, sgx_draw_vertex(s, draw, vertex), sizeof(clip));
            fprintf(stderr, " vertex=%u clip=%.9g/%.9g/%.9g/%.9g", vertex, clip[0], clip[1],
                    clip[2], clip[3]);
        }
        for (unsigned n = 0; draw < s->ta_draw_count && n < SGX_DRAW_STATE; n++) {
            fprintf(stderr, "%s%08x", n ? "/" : " state=", sgx_draw_state(s, draw)[n]);
        }
        fprintf(stderr, "\n");
    }
    return false;
}

/* A native record's format word follows its ISP words and, when textured, TC0's UVs. */
static unsigned sgx_scene_format(Psp2Sgx *s, unsigned draw)
{
    return 12 + (sgx_draw_state(s, draw)[19] == 0x06001000 ? 32 : 0);
}

/*
 * The model's parameter layout, as offsets into a scene's pages numbered in
 * allocation order. Native records take 128-byte slots from the first page's
 * start, below its control stream, and continue on pages of their own. The
 * control stream opens with its PIM word and ends with STREAMTERM. When a
 * primitive block and one word after it no longer fit, a STREAMLINK continues
 * the stream at the start of a new page. The link address fills bits 27..4
 * and is taken to be relative to the parameter
 * base as region control pointers and PB1 vertex pointers are.
 */
typedef struct SgxSceneLayout {
    unsigned pages, links, terminate;
    unsigned used[SGX_SCENE_PAGES];         /* bytes each page holds from its start */
    unsigned link[SGX_SCENE_PAGES];         /* each STREAMLINK word */
    unsigned link_page[SGX_SCENE_PAGES];    /* the page that link continues the stream on */
    uint32_t *record, *block;               /* each draw's record and primitive block */
} SgxSceneLayout;

static bool sgx_scene_layout(Psp2Sgx *s, SgxSceneLayout *l)
{
    const unsigned control = sgx_scene_control(s);
    unsigned record_page = 0, record = 0, record_end = control;
    unsigned stream_page = 0, stream = control + 4;

    l->pages = 1;
    l->links = 0;
    memset(l->used, 0, sizeof(l->used));
    for (unsigned draw = 0; draw < s->ta_draw_count; draw++) {
        /* The format words, then four positions of x, y and depth. */
        const unsigned length = sgx_scene_format(s, draw) + 8 + 4 * 8;

        if (record + length > record_end) {
            if (l->pages == SGX_SCENE_PAGES) {
                return false;
            }
            record_page = l->pages++;
            record = 0;
            record_end = 4096;
        }
        l->record[draw] = record_page * 4096 + record;
        l->used[record_page] = MAX(l->used[record_page], record + length);
        record += 128;
        if (stream + 12 > 4096) {
            if (l->pages == SGX_SCENE_PAGES) {
                return false;
            }
            l->link[l->links] = stream_page * 4096 + stream;
            l->link_page[l->links++] = l->pages;
            l->used[stream_page] = MAX(l->used[stream_page], stream + 4);
            stream_page = l->pages++;
            stream = 0;
        }
        l->block[draw] = stream_page * 4096 + stream;
        stream += 8;
    }
    l->terminate = stream_page * 4096 + stream;
    l->used[stream_page] = MAX(l->used[stream_page], stream + 4);
    return true;
}

/* A layout offset's address relative to the parameter base. */
static uint32_t sgx_scene_address(const uint32_t *pages, unsigned offset)
{
    return pages[offset / 4096] * 4096 + offset % 4096;
}

static bool sgx_scene_allocate(Psp2Sgx *s)
{
    uint32_t status = s->regs[0x700 / 4], tail = status >> 16;
    uint32_t table = s->regs[0x618 / 4] & ~15u;
    uint32_t base = s->regs[0xc90 / 4] & 0xfff00000;
    /* The pages taken, then the new free head and its successor. */
    uint32_t page[SGX_SCENE_PAGES + 2], link[SGX_SCENE_PAGES + 1];
    hwaddr pa[SGX_SCENE_PAGES], link_pa[SGX_SCENE_PAGES + 1];
    const unsigned control = sgx_scene_control(s);
    bool drawless = !s->ta_draw_count && !s->ta_clip_count;
    g_autofree uint32_t *record = g_new(uint32_t, s->ta_draw_count);
    g_autofree uint32_t *block = g_new(uint32_t, s->ta_draw_count);
    g_autofree uint8_t *payload = NULL;
    SgxSceneLayout l = { .record = record, .block = block };
    uint8_t word[4];

    if (s->scene_owned || (!drawless && s->ta_clip_count < 3) ||
        (!drawless && !s->ta_draw_count) ||
        s->ta_draw_count > SGX_MAX_DRAWS || table > 0xfffc0000) {
        return scene_reject(s, 0, UINT_MAX, "entry state");
    }
    if (!sgx_scene_layout(s, &l)) {
        return scene_reject(s, 0, UINT_MAX, "scene pages");
    }
    if ((s->regs[0x724 / 4] & 65535) + l.pages > 65535 ||
        (s->regs[0x724 / 4] >> 16) + l.pages > 65535 ||
        (s->regs[0x72c / 4] & 65535) + l.pages > 65535 ||
        (s->regs[0x72c / 4] >> 16) + l.pages > 65535) {
        return scene_reject(s, 0, UINT_MAX, "entry state");
    }
    payload = g_malloc0(l.pages * 4096);
    for (unsigned draw = 0; draw < s->ta_draw_count; draw++) {
        const uint32_t *state = sgx_draw_state(s, draw);
        unsigned vertices = s->ta_draw_vertices[draw];
        /* The parameter record carries TC0's UVs for this vertex format only. */
        bool textured = state[19] == 0x06001000;
        SgxVertexLayout layout;
        Error *err = NULL;
        bool layout_ok = sgx_vertex_layout(state[19], state[22], &layout, &err);
        uint32_t texcoords = 0;
        float wclamp;
        unsigned offset = record[draw], format = offset + sgx_scene_format(s, draw);
        unsigned position_offset = format + 8;
        float viewport[6], common_w;

        for (unsigned n = 0; layout_ok && n < SGX_TEXCOORDS; n++) {
            texcoords |= (layout.texcoord[n] >= 0) << n;
        }
        if (vertices < 3 || vertices > SGX_MAX_VERTICES ||
            (s->ta_draw_primitive[draw] != 0 && s->ta_draw_primitive[draw] != 3) ||
            state[0] != 0xdfff ||
            /*
             * The ISPA words. The front word sets BPRES and an opaque or
             * translucent PASSTYPE, and the host raster applies its DCMPMODE and
             * DWRITEDIS in submission order: libpaf's offscreen strips are opaque
             * ALWAYS without depth writes, its ripple surface opaque LE, SceShell's
             * quads translucent ALWAYS and InitialSetup's iris translucent LE.
             * Every back word seen is opaque LE, with or without DWRITEDIS.
             * CPRES adds the front ISPC word and SREF: the
             * stencil comparison, its three operations and both masks, which the
             * host raster applies. Without CPRES there is no stencil test, and
             * state[3] is whatever ISPC word an earlier draw left.
             */
            (state[1] & ~(widened ? 0xffd781ffu : 0x0fd001ffu)) != 0x200 ||
            ((state[1] >> 25) & 7) > 1 ||
            state[2] ||
            ((state[1] & 0x100) && state[3] >> 28) ||
            (state[4] & ~0x00100000u) != 0x00c00200 ||
            state[5] || state[6] != 0x0e000000 ||
            /*
             * PDSSTATEPTR's middle word is the pixel DMS information, which libgxm
             * writes between the secondary and primary PDS
             * words. PIXELSIZE, PDSTASKSIZE,
             * SECATTRSIZE and USETASKSIZE size and batch per-pixel work; the host
             * raster runs the PDS and USE programs directly and needs none of
             * them. PDSPARTIAL is unobserved, and the BASEADD_SEC_MSB and
             * BASEADD_PRIM_MSB flags would put a PDS program at 2 GiB or above,
             * where the raster does not look.
             */
            (state[8] & 0x04006000) ||
            state[18] || !layout_ok || (textured && state[22] != 1) ||
            /*
             * MTECTRL sets WCLAMPEN (bit 15) and CULLMODE (bits 1..0:
             * none, clockwise or counterclockwise), which the host raster applies.
             * CULLMODE 3 has no definition. Without WCLAMPEN
             * (SCE_GXM_WCLAMP_MODE_DISABLED) the WCLAMP word does not apply.
             */
            (state[21] & ~0x8003u) || (state[21] & 3) == 3 ||
            /*
             * TEXFLOAT TCn_16B stores a set in 16 bits, as libpaf's medium-precision
             * texcoords are; the host raster reads the executed float outputs.
             */
            (state[23] & ~texcoords)) {
            if (s->state_trace) {
                g_autoptr(GString) words = g_string_new(NULL);

                for (unsigned n = 0; n < 24; n++) {
                    g_string_append_printf(words, "%s%08x", n ? "/" : "", state[n]);
                }
                fprintf(stderr, "SGX scene material rejected draw=%u vertices=%u "
                        "primitive=%u state=%s%s%s\n",
                        draw, vertices, s->ta_draw_primitive[draw], words->str,
                        err ? " layout: " : "", err ? error_get_pretty(err) : "");
            }
            error_free(err);
            return false;
        }
        memcpy(viewport, state + 12, sizeof(viewport));
        memcpy(&common_w, sgx_draw_vertex(s, draw, 0) + 3, 4);
        memcpy(&wclamp, state + 20, 4);
        if (!(state[21] & 0x8000)) {
            wclamp = 0;
        }
        for (unsigned n = 0; n < 6; n++) {
            if (!isfinite(viewport[n])) {
                return scene_reject(s, draw, UINT_MAX, "viewport");
            }
        }
        stl_le_p(payload + offset, state[1]);
        stl_le_p(payload + offset + 4, state[2]);
        stl_le_p(payload + offset + 8, 0x0c220820);
        stl_le_p(payload + format, textured ? 2 : 0);
        if (textured) {
            for (unsigned n = 0; n < MIN(vertices, 4); n++) {
                const uint32_t *outputs = sgx_draw_vertex(s, draw, n) + 4;

                for (unsigned k = 0; k < 2; k++) {
                    float uv;
                    memcpy(&uv, outputs + k, 4);
                    if (!isfinite(uv)) {
                        return scene_reject(s, draw, n, "texcoord");
                    }
                    stl_le_p(payload + offset + 12 + n * 8 + k * 4, outputs[k]);
                }
            }
        }
        for (unsigned n = 0; n < vertices; n++) {
            float clip[4], depth;
            uint32_t xy[2];
            memcpy(clip, sgx_draw_vertex(s, draw, n), sizeof(clip));
            if (!isfinite(clip[3])) {
                return scene_reject(s, draw, n, "clip W");
            }
            /*
             * A varying W is interpolated perspective-correctly, as the host raster
             * does, when the vertex data holds W: OUTSELECTS WPRESENT (bit 12).
             */
            if (clip[3] != common_w && !(state[19] & (1u << 12))) {
                return scene_reject(s, draw, n, "varying W without WPRESENT");
            }
            /*
             * The TA clips primitives crossing the front or rear plane (|z| = w)
             * or leaving the native coordinate range,
             * so such vertices reach the parameter
             * buffer only as clipped vertices. The model writes no clipped
             * records; the raster clips the host vertex data itself.
             */
            bool clipped = fabs(clip[2]) > clip[3];

            /*
             * A vertex behind the eye (w <= 0) is outside the front plane, so the
             * TA clips its primitives and the host raster does the same. gxm's
             * viewport transform replaces a W below the WCLAMP word's value with
             * that value (sceGxmSetViewport); such a vertex is next to the eye and
             * is left to the host raster's clipping too, with its own W.
             */
            if (clip[3] <= 0 || clip[3] < wclamp) {
                clipped = true;
            }

            for (unsigned k = 0; k < 3; k++) {
                if (!isfinite(clip[k])) {
                    return scene_reject(s, draw, n, "clip coordinate");
                }
            }
            for (unsigned k = 0; k < 2 && !clipped; k++) {
                double value = viewport[k * 2] + viewport[k * 2 + 1] *
                               ((double)clip[k] / clip[3]);
                double fixed = (value + 1024) * 16, rounded = round(fixed);
                /* Native ISP coordinates use four fractional bits. Quantize the
                 * shader result to that grid; arbitrary transformed shell
                 * geometry is not expected to arrive pre-quantized. */
                if (value < -1024 || value > 3071) {
                    clipped = true;
                } else {
                    xy[k] = rounded;
                }
            }
            if (n >= 4 || clipped) {
                continue;
            }
            depth = viewport[4] + viewport[5] * ((double)clip[2] / clip[3]);
            if (!isfinite(depth)) {
                return scene_reject(s, draw, n, "depth");
            }
            stl_le_p(payload + position_offset + n * 8, xy[0] << 16 | xy[1]);
            uint32_t depth_bits;
            memcpy(&depth_bits, &depth, 4);
            stl_le_p(payload + position_offset + 4 + n * 8, depth_bits);
        }
    }
    /*
     * Take the pages from the free list's head. At least the two reserved free
     * pages remain: the new head, which is not the tail, and its successor.
     */
    page[0] = status & 65535;
    for (unsigned n = 0; n <= l.pages; n++) {
        bool repeated = page[n] == 65535 || page[n] == tail;

        for (unsigned k = 0; k < n; k++) {
            repeated |= page[k] == page[n];
        }
        if (repeated ||
            (n < l.pages && (uint64_t)base + ((uint64_t)page[n] + 1) * 4096 > (1ULL << 32)) ||
            !sgx_vread(s, table + page[n] * 4, 4, &link[n], "scene free list") ||
            (link[n] >> 16) != (n ? page[n - 1] : 65535) ||
            !sgx_xlate(s, table + page[n] * 4, &link_pa[n], "scene page link") ||
            (n < l.pages && !sgx_xlate(s, base + page[n] * 4096, &pa[n], "scene payload"))) {
            return scene_reject(s, 0, UINT_MAX, n ? "scene next page" : "scene free head");
        }
        page[n + 1] = link[n] & 65535;
    }
    for (unsigned n = 0; n <= l.pages; n++) {
        if (page[l.pages + 1] == 65535 || page[l.pages + 1] == page[n]) {
            return scene_reject(s, 0, UINT_MAX, "scene next page");
        }
        for (unsigned k = 0; n < l.pages && k <= l.pages; k++) {
            if ((pa[n] >> 12) == (link_pa[k] >> 12)) {
                return scene_reject(s, 0, UINT_MAX, "scene page shares a link page");
            }
        }
    }
    stl_le_p(payload + control, 0x80000000);
    for (unsigned draw = 0; draw < s->ta_draw_count; draw++) {
        const uint32_t format = sgx_scene_address(page, record[draw]) + sgx_scene_format(s, draw);

        stl_le_p(payload + block[draw], 0x4688ffff);
        stl_le_p(payload + block[draw] + 4, 0x0c000000 | (format >> 2));
    }
    for (unsigned n = 0; n < l.links; n++) {
        stl_le_p(payload + l.link[n], page[l.link_page[n]] * 4096);
    }
    stl_le_p(payload + l.terminate, 0xc0000000);
    for (unsigned n = 0; n < l.pages; n++) {
        if (address_space_write(&address_space_memory, pa[n], MEMTXATTRS_UNSPECIFIED,
                                payload + n * 4096, l.used[n]) != MEMTX_OK) {
            return scene_reject(s, 0, UINT_MAX, "scene payload write");
        }
    }
    /* Detach the taken pages; the new head has no previous page. */
    for (unsigned n = 0; n <= l.pages; n++) {
        stl_le_p(word, n < l.pages ? 0xffffffff : link[n] | 0xffff0000);
        if (address_space_write(&address_space_memory, link_pa[n], MEMTXATTRS_UNSPECIFIED,
                                word, 4) != MEMTX_OK) {
            /* Restore the links if a physical transaction failed. */
            for (unsigned k = 0; k <= n; k++) {
                stl_le_p(word, link[k]);
                address_space_write(&address_space_memory, link_pa[k], MEMTXATTRS_UNSPECIFIED,
                                    word, 4);
            }
            return false;
        }
    }
    s->regs[0x700 / 4] = (status & 0xffff0000) | page[l.pages];
    /* When 3D already has this same global pool latched, TA allocation also
     * removes its free head. Firmware reuses the pool for subsequent scenes
     * without issuing another 3D LOAD task. Do not touch a different pool. */
    if ((s->regs[0x600 / 4] & ~15u) == table && s->regs[0x70c / 4] == status) {
        s->regs[0x70c / 4] = s->regs[0x700 / 4];
    }
    s->regs[0x724 / 4] += l.pages * 0x10001;
    s->regs[0x72c / 4] += l.pages * 0x10001;
    s->scene_owned = 1;
    s->scene_page_count = l.pages;
    memcpy(s->scene_pages, page, l.pages * sizeof(page[0]));
    s->scene_context = (s->regs[0x630 / 4] >> 2) & 1;
    s->scene_directory = s->ta_directory;
    TRACE(s, "SGX scene owns pages=%u first=%04x context=%u va=%08x free_head=%04x; "
          "region publication pending\n", l.pages, page[0], s->scene_context,
          base + page[0] * 4096, page[l.pages]);
    if (!sgx_scene_regions(s, page[0] * 4096 + control)) {
        return scene_reject(s, 0, UINT_MAX, "region publication");
    }
    return true;
}

void sgx_ta_tick(Psp2Sgx *s)
{
    const char *failure = NULL;
    uint32_t head = 0, info = 0;

    if (s->ta_status != 1) {
        return;
    }
    s->ta_executing = true;
    s->ta_failed = false;
    EVENTLOG(s, "TA tick pc=%08x", s->ta_pc);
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
            /* Retained draws are bounded; never drop geometry a stream still holds. */
            if (s->ta_draw_count == SGX_MAX_DRAWS) {
                failure = "draw capacity";
                break;
            }
            if (!sgx_ta_vertices(s, head)) {
                failure = "index list";
                break;
            }
            s->ta_draw_state_count = s->ta_state_count;
            memcpy(s->ta_draw_state, s->ta_state, sizeof(s->ta_state));
            if (!s->renderer || !sgx_host_vertices(s)) {
                s->ta_status = 2;
                goto done;
            }
            s->ta_pc = s->ta_next_pc;
            continue;
        }
        if ((head >> 30) == 3) {
            /* The scene is complete, so this is where its draws run together. */
            if (!sgx_vertex_flush(s)) {
                failure = "vertex batch";
                break;
            }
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
                EVENTLOG(s, "TA finished vertices=%u draws=%u", s->ta_clip_count,
                         s->scene[s->ta_scene].draw_count);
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
        if (!sgx_ta_state(s, (head & 0xfffffff) << 4, info, false, 0, 0)) {
            failure = "state PDS";
            break;
        }
        s->ta_pc += 8;
    }
    if (!failure) {
        /*
         * The VDM runs its control stream to TERMINATE. A stream with more
         * commands than one tick's slice resumes at the next tick; SceShell's
         * scenes of a hundred instanced draws exceed 256 commands.
         */
        sgx_schedule(s);
        goto done;
    }
    s->ta_status = 3;
    /* The stream stopped, so the draws these jobs were filling in go nowhere. */
    sgx_vertex_discard(s);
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
    /*
     * An end-of-tile task is a pixel task, and the tile belongs to the core its region
     * header names. EVENT_PIXEL_PDS_INFO (0x0a64) holds only an attribute size, where
     * EVENT_OTHER_PDS_INFO has USE_PIPELINE, so the hardware picks the pipe itself; the
     * microkernel's 3D signature XORs all four pipes, so pipe 0 stands for that choice.
     */
    const unsigned owner = (tx & 1) | ((ty & 1) << 1);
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

static bool sgx_scene_reclaim(Psp2Sgx *s, const char **failure)
{
    uint32_t table = s->regs[0x600 / 4] & ~15u;
    uint32_t status = s->regs[0x70c / 4], head = status & 65535;
    const uint32_t *pages = s->scene_pages;
    const uint32_t count = s->scene_page_count;
    uint32_t link = 0, owned = 0;
    hwaddr pa;

    *failure = "3D context";
    if ((s->regs[0x63c / 4] & 3) != 3 ||
        ((s->regs[0x630 / 4] >> 1) & 1) != s->scene_context) {
        return false;
    }
    /*
     * The ISP deallocates into the 3D free list (DPM_3D_PAGE_TABLE_BASE, loaded by
     * DPM_TASK_3D_FREE), which need not be the TA's: before the render runs, the
     * microkernel may load another context's pool for the next TA
     * (DPM_TASK_TA_FREE) and this scene's pool, past its allocated pages, for 3D.
     */
    *failure = "3D pool";
    if (table > UINT32_MAX - 0x40000 || head == 65535 || !count ||
        (s->regs[0x724 / 4] & 65535) < count || (s->regs[0x724 / 4] >> 16) < count ||
        (s->regs[0x72c / 4] & 65535) < count || (s->regs[0x72c / 4] >> 16) < count) {
        return false;
    }
    *failure = "3D page links";
    if (!sgx_vread(s, table + head * 4, 4, &link, "3D free head") || (link >> 16) != 65535 ||
        !sgx_xlate(s, table + head * 4, &pa, "3D free head")) {
        if (s->state_trace) {
            fprintf(stderr, "SGX 3D reclaim links head=%04x link=%08x\n", head, link);
        }
        return false;
    }
    for (unsigned n = 0; n < count; n++) {
        if (pages[n] == head ||
            !sgx_vread(s, table + pages[n] * 4, 4, &owned, "3D owned page") ||
            owned != UINT32_MAX ||
            !sgx_xlate(s, table + pages[n] * 4, &pa, "3D released page")) {
            if (s->state_trace) {
                fprintf(stderr, "SGX 3D reclaim links head=%04x link=%08x page=%04x "
                        "owned=%08x\n", head, link, pages[n], owned);
            }
            return false;
        }
    }
    /*
     * Prepend the pages in allocation order, leaving the tail and its previous
     * link unchanged. Every link translated above, so no write faults.
     */
    *failure = "3D page write";
    for (unsigned n = 0; n < count; n++) {
        const uint32_t previous = n ? pages[n - 1] : 65535;
        const uint32_t next = n + 1 < count ? pages[n + 1] : head;

        if (!sgx_vwrite(s, table + pages[n] * 4, 4, previous << 16 | next,
                        "3D released page")) {
            return false;
        }
    }
    if (!sgx_vwrite(s, table + head * 4, 4, pages[count - 1] << 16 | (link & 65535),
                    "3D free head")) {
        return false;
    }
    /*
     * A TA list that is this pool at the same state follows, as allocation keeps
     * a shared 3D list in step; another context's TA list is untouched.
     */
    if ((s->regs[0x618 / 4] & ~15u) == table && s->regs[0x700 / 4] == status) {
        s->regs[0x700 / 4] = (status & 0xffff0000) | pages[0];
    }
    s->regs[0x70c / 4] = (status & 0xffff0000) | pages[0];
    s->regs[0x724 / 4] -= count * 0x10001;
    s->regs[0x72c / 4] -= count * 0x10001;
    TRACE(s, "SGX experimental 3D released pages=%u free_head=%04x\n", count, pages[0]);
    s->scene_owned = 0;
    return true;
}


/* Guest pixels to the renderer's red-first layout, or back: reversing an RGBA
 * F16 pixel's words is its own inverse. ABGR U8 bytes are already red first. */
static void sgx_frame_swizzle(uint8_t *data, unsigned pixels, uint32_t format)
{
    if (format != SGX_PBE_F16F16F16F16_RGBA) {
        return;
    }
    for (unsigned n = 0; n < pixels; n++) {
        uint8_t *p = data + n * 8;

        for (unsigned k = 0; k < 2; k++) {
            uint16_t low = lduw_le_p(p + k * 2), high = lduw_le_p(p + 6 - k * 2);

            stw_le_p(p + k * 2, high);
            stw_le_p(p + 6 - k * 2, low);
        }
    }
}

/* Physical I/O on a framebuffer that may start mid-page: pages[] maps each page
 * from the one holding the first pixel, which lies origin bytes into it. */
static bool sgx_frame_io(const hwaddr *pages, unsigned origin, unsigned offset,
                         uint8_t *data, unsigned length, bool write)
{
    while (length) {
        unsigned pos = origin + offset, count = MIN(length, 4096 - (pos & 4095));
        hwaddr pa = pages[pos / 4096] + (pos & 4095);
        MemTxResult result = write ?
            address_space_write(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, data, count) :
            address_space_read(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, data, count);

        if (result != MEMTX_OK) {
            return false;
        }
        offset += count;
        data += count;
        length -= count;
    }
    return true;
}

/* Diagnostic recording only: RGBA F16 guest pixels clamped to RGBA8. */
static void sgx_frame_preview(const uint8_t *f16, uint8_t *rgba, unsigned pixels)
{
    for (unsigned n = 0; n < pixels * 4; n++) {
        /* Words A, B, G, R become bytes R, G, B, A. */
        uint16_t h = lduw_le_p(f16 + (n / 4 * 4 + 3 - n % 4) * 2);
        int exponent = (h >> 10) & 31;
        double value = exponent == 31 ? ((h & 1023) ? NAN : INFINITY) :
                       ldexp(exponent ? 1024 + (h & 1023) : (h & 1023),
                             (exponent ? exponent : 1) - 25);

        value = h & 0x8000 ? -value : value;
        rgba[n] = isnan(value) ? 0 : lrint(MIN(MAX(value, 0.0), 1.0) * 255);
    }
}

/* A bounded ISP. Host rasterization batches the retained draws; guest writes
 * remain driven by the real EOT program and partition count. All MMU accesses
 * below use the 3D selector, never the EDM selector. */
void sgx_isp_tick(Psp2Sgx *s)
{
    /*
     * PBE count 256 is a tile of 32x32 samples over four pipes, eight sample rows
     * per partition. Without multisampling a sample is a pixel.
     */
    const unsigned partitions = 4;
    unsigned tile = 32, samples = 1, sideband = 4;
    uint32_t saved_dir = s->ta_directory, saved_sa[SGX_NREG];
    uint32_t packet[6], scissor[4] = { 0 }, regions[SGX_NCORES], word;
    g_autofree uint32_t *record = NULL;
    g_autofree uint32_t *block = NULL;
    SgxSceneLayout scene = { 0 };
    uint32_t directory = (s->regs[SGX_BIF_BANK0 / 4] >> 12) & 15;
    uint32_t base = s->regs[0xcac / 4] & 0xfff00000, framebuffer, format, zls;
    unsigned zloads = 0;
    float background;
    unsigned width, height, right, bpp, bytes, origin, page_count;
    SgxRegionLayout l;
    g_autofree uint8_t *readback = NULL;
    g_autofree uint8_t *pixels = NULL;
    g_autofree hwaddr *frame_pages = NULL;
    Error *err = NULL;
    const char *failure = "entry state";
    bool saved_executing = s->ta_executing, saved_failed = s->ta_failed;

    if (s->isp_status != 1) {
        return;
    }
    s->isp_status = 2;
    if (!s->renderer || directory > 7 || !s->scene_owned || s->pbe_pending ||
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
    /*
     * Source 0 low holds the format, the count and a zero output offset;
     * source 0 high the framebuffer address above the rotation; source 1 low
     * the line stride in two-pixel units, minus one; source 2 the inclusive
     * clip. Source 2's size nibbles only describe twiddled layouts. Tiles the
     * region layout leaves out are never emitted, so they bound the surface.
     */
    format = packet[0] & 0xfffe0000;
    framebuffer = packet[1] & ~3u;
    width = ((packet[2] & 0x3fff) + 1) * 2;
    bpp = format == SGX_PBE_F16F16F16F16_RGBA ? 8 : 4;
    if (!sgx_isp_regions(s, &l, regions)) {
        failure = "region layout";
        goto done;
    }
    if (l.samples_x > 1 || l.samples_y > 1) {
        /*
         * A 4x MSAA tile is 16x16 pixels (libgxm-Overview, "Tile"). gpu_es4's
         * render target setup programs ISP_MULTISAMPLECTL with the rotated grid
         * eaa26e26, Vulkan's standard four sample positions, and
         * MULTISAMPLECTL2 with 0x188, the pixel centre as an enabled fifth
         * position. Vulkan shades once per pixel at that centre; SGX's execution
         * rate is undocumented (libgxm-Overview defers "How MSAA affects shader
         * code"). The sideband's SCALE_AA box-filters
         * each pixel's samples before the store (GPU User's Guide, "Downscale"),
         * and with that downscale the background object loads the colour surface
         * at pixel rate (libgxm-Overview, "Background Object"). Other sample
         * positions, 2x MSAA and sample-rate stores are not modelled.
         */
        if (l.samples_x != 2 || l.samples_y != 2 || s->regs[0x4c8 / 4] != 0xeaa26e26 ||
            s->regs[0x4cc / 4] != 0x188) {
            failure = "multisampled render";
            goto done;
        }
        tile = 16;
        samples = 4;
        sideband = 5;       /* TILERELATIVE and SCALE_AA */
    }
    right = MIN(MIN((packet[5] & 0xfff) + 1, width), (l.xmax + 1) * tile);
    height = MIN(((packet[5] >> 12) & 0xfff) + 1, (l.ymax + 1) * tile);
    bytes = width * height * bpp;
    origin = framebuffer & 4095;
    if ((format != SGX_PBE_U8U8U8U8_ABGR && format != SGX_PBE_F16F16F16F16_RGBA) ||
        ((packet[0] >> 8) & 0x1ff) != 32 * 32 / partitions || (packet[0] & 0xff) ||
        (packet[1] & 3) || (packet[2] & ~0x3fffu) || packet[3] ||
        (packet[4] & 0xffffff) || (packet[5] & 0xff000000) || width > 2048 ||
        (uint64_t)framebuffer + bytes > (1ULL << 32) ||
        s->pbe_sideband != sideband || s->pbe_flags != 1) {
        failure = "PBE surface packet";
        goto done;
    }
    page_count = (origin + bytes + 4095) / 4096;
    readback = g_malloc(bytes);
    pixels = g_malloc(bytes);
    frame_pages = g_new(hwaddr, page_count);
    for (unsigned n = 0; n < page_count; n++) {
        if (!sgx_xlate(s, (framebuffer & ~4095u) + n * 4096, &frame_pages[n],
                       "ISP framebuffer")) {
            failure = "framebuffer mapping";
            goto done;
        }
    }
    if (!sgx_frame_io(frame_pages, origin, 0, pixels, bytes, false)) {
        failure = "framebuffer mapping";
        goto done;
    }
    sgx_frame_swizzle(pixels, width * height, format);
    /*
     * Pixels start at the background depth, EUR_CR_ISP_BGOBJDEPTH (the float
     * gxm's sceGxmDepthStencilSurfaceSetBackgroundDepth sets), unless their tile
     * loads depth, stencil or mask values from memory. ZLSCTL's SLOADEN, ZLOADEN
     * and MLOADEN enable a load; FORCEZLOAD applies it to every tile, and otherwise a
     * region header's
     * ZLOADENABLE selects its tile. Stores follow the same rule. Neither loads
     * nor stores are modelled.
     */
    zls = s->regs[0x0480 / 4];
    memcpy(&background, &s->regs[0x04b8 / 4], sizeof(background));
    for (unsigned ty = 0; ty <= l.ymax; ty++) {
        for (unsigned tx = 0; tx <= l.xmax; tx++) {
            unsigned core = (tx & 1) | ((ty & 1) << 1);
            uint32_t header;

            if (!sgx_vread(s, regions[core] + sgx_region_index(&l, tx, ty) * 12, 4, &header,
                           "ISP region")) {
                failure = "region/control record";
                failure_tx = tx;
                failure_ty = ty;
                goto done;
            }
            zloads += (zls & 0xe000) && ((zls & 2) || (header & 0x20000000));
        }
    }
    if (zloads) {
        failure = "depth, stencil or mask load";
        goto done;
    }
    /* The control stream must still hold what the TA wrote for the retained draws. */
    record = g_new(uint32_t, s->ta_draw_count);
    block = g_new(uint32_t, s->ta_draw_count);
    scene.record = record;
    scene.block = block;
    failure = "control stream";
    if (!sgx_scene_layout(s, &scene) || scene.pages != s->scene_page_count ||
        !sgx_vread(s, base + s->scene_pages[0] * 4096 + sgx_scene_control(s), 4, &word,
                   "ISP PIM") || word != 0x80000000 ||
        !sgx_vread(s, base + sgx_scene_address(s->scene_pages, scene.terminate), 4, &word,
                   "ISP terminate") || word != 0xc0000000) {
        goto done;
    }
    for (unsigned n = 0; n < scene.links; n++) {
        if (!sgx_vread(s, base + sgx_scene_address(s->scene_pages, scene.link[n]), 4, &word,
                       "ISP stream link") ||
            word != s->scene_pages[scene.link_page[n]] * 4096) {
            goto done;
        }
    }
    for (unsigned draw = 0; draw < s->ta_draw_count; draw++) {
        const uint32_t pb = base + sgx_scene_address(s->scene_pages, block[draw]);
        const uint32_t vertices = sgx_scene_address(s->scene_pages, record[draw]) +
                                  sgx_scene_format(s, draw);
        uint32_t list[2];

        if (!sgx_vread(s, pb, 4, &list[0], "ISP PB0") ||
            !sgx_vread(s, pb + 4, 4, &list[1], "ISP PB1") ||
            list[0] != 0x4688ffff || list[1] != (0x0c000000 | (vertices >> 2))) {
            goto done;
        }
    }
    /* No guest pixels are published unless every retained draw succeeds. */
    if (!psp2_sgx_vulkan_begin(s->renderer, pixels, width, height,
                               bpp == 8 ? PSP2_SGX_TARGET_RGBA16F : PSP2_SGX_TARGET_RGBA8,
                               background, samples, &err)) {
        failure = "host raster frame";
        goto done;
    }
    scissor[2] = right;
    scissor[3] = height;
    for (unsigned draw = 0; draw < s->ta_draw_count; draw++) {
        if (!sgx_raster_draw(s, draw, base + sgx_scene_address(s->scene_pages, record[draw]),
                             scissor, bpp == 8)) {
            failure = "host raster draw";
            goto done;
        }
    }
    SgxTilePass pass = {
        .s = s, .l = &l, .regions = regions, .retained = retained, .sideband = sideband,
    };

    memcpy(pass.packet, packet, sizeof(pass.packet));
    /* Paired with "render finished": between them the render is on the host GPU. */
    if (!psp2_sgx_vulkan_end(s->renderer, pixels, &err)) {
        failure = "host raster frame";
        goto done;
    }
    /* A short raster can finish before every tile's task has run; run what is left. */
    while (!pass.done && !pass.failure) {
        sgx_isp_service(s, &ta);
        sgx_tile_pass_tile(&pass);
    }
    if (pass.failure) {
        failure = pass.failure;
        goto done;
    }
    sgx_frame_swizzle(pixels, width * height, format);
    /* The tasks above validated each tile; committing its rows is all that needs pixels. */
    for (unsigned ty = 0; ty <= l.ymax; ty++) {
        for (unsigned tx = 0; tx <= l.xmax; tx++) {
            unsigned core = (tx & 1) | ((ty & 1) << 1);
            unsigned index = sgx_region_index(&l, tx, ty);
            uint32_t region = regions[core] + index * 12;
            uint32_t header, pointer;
            if (!sgx_vread(s, region, 4, &header, "ISP region") ||
                !sgx_vread(s, region + 4, 4, &pointer, "ISP control") ||
                (header & 0x600) ||
                pointer != s->scene_pages[0] * 4096 + sgx_scene_control(s)) {
                failure = "region/control record";
                failure_tx = tx;
                failure_ty = ty;
                goto done;
            }
            for (unsigned partition = 0; partition < 4; partition++) {
                for (unsigned y = ty * tile + partition * (tile / partitions);
                     y < MIN(height, ty * tile + (partition + 1) * (tile / partitions)); y++) {
                    unsigned left = tx * tile, end = MIN(right, left + tile);

                    if (left < end &&
                        !sgx_frame_io(frame_pages, origin, (y * width + left) * bpp,
                                      pixels + (y * width + left) * bpp,
                                      (end - left) * bpp, true)) {
                        failure = "framebuffer write";
                        goto done;
                    }
                }
            }
        }
    }
    if (!sgx_pixel_event(s, l.xmax, l.ymax, true) || s->pbe_words[0] || s->pbe_flags != 1) {
        failure = "end-of-render event";
        goto done;
    }
    s->pbe_pending = 0;
    if (!sgx_frame_io(frame_pages, origin, 0, readback, bytes, false) ||
        memcmp(readback, pixels, bytes)) {
        failure = "framebuffer readback";
        goto done;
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
    TRACE(s, "SGX experimental ISP wrote framebuffer=%08x format=%08x %ux%u tiles=%u; "
          "reclamation pending\n", framebuffer, format, width, height,
          (l.xmax + 1) * (l.ymax + 1));
    if (psp2_frame_stream_enabled()) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        uint64_t physical = frame_pages[0] + origin;
        g_autofree char *meta = g_strdup_printf("{\"gpu_address\":%u,\"physical\":%" PRIu64
                                                ",\"format\":%u}", framebuffer, physical, format);
        g_autofree uint8_t *preview = NULL;

        if (bpp == 8) {
            preview = g_malloc(width * height * 4);
            sgx_frame_preview(readback, preview, width * height);
        }
        psp2_frame_stream_write(PSP2_FRAME_SGX, now, preview ? preview : readback, width, height,
                                framebuffer, true, meta);
        fprintf(stderr, "SGX FRAME guest_ns=%" PRId64 " gpu=%08x physical=%08" PRIx64 "\n",
                now, framebuffer, physical);
    }
    const char *dump = getenv("PSP2_SGX_FRAME_DUMP");
    if (dump && !g_file_set_contents(dump, (const char *)readback, bytes, NULL)) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: could not write diagnostic frame dump\n");
    }
    failure = s->pds_count == SGX_MAX_PDS ? "PDS queue full" :
              (s->regs[0x4a58 / 4] & 0x40001) != 0x40001 ? "event enable" : NULL;
    if (!failure && sgx_scene_reclaim(s, &failure)) {
        /* Memory-free and pixel-end-render are now results of completed work.
         * The firmware's event handler performs its own fence/host notification. */
        EVENTLOG(s, "render finished");
        EVENTLOG(s, "counters ta_state=%" PRIu64 " pds_fetch=%" PRIu64
                 " vertex_lookup=%" PRIu64 " vertex_decode=%" PRIu64
                 " vertex_simple=%" PRIu64 " vertex_complex=%" PRIu64
                 " branching=%" PRIu64 " loading=%" PRIu64 " sampling=%" PRIu64
                 " device=%" PRIu64 " batches=%" PRIu64 " batched=%" PRIu64
                 " checked=%" PRIu64,
                 sgx_pds_state_calls, sgx_pds_state_fetches,
                 sgx_vertex_lookups, sgx_vertex_decodes,
                 sgx_vertex_simple, sgx_vertex_complex,
                 sgx_vertex_branching, sgx_vertex_loading, sgx_vertex_sampling,
                 sgx_vertex_device, sgx_vertex_batches, sgx_vertex_batched,
                 sgx_vertex_checked);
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
        TRACE(s, "SGX experimental render reclamation unsupported; completion withheld\n");
        if (s->state_trace) {
            fprintf(stderr, "SGX ISP reclaim failed reason=%s pds=%u enable=%08x "
                    "context=%08x/%08x scene=%u page=%04x pool=%08x/%08x "
                    "free=%08x/%08x config=%08x/%08x counts=%08x/%08x 3d_counts=%08x/%08x\n",
                    failure, s->pds_count, s->regs[0x4a58 / 4], s->regs[0x63c / 4],
                    s->regs[0x630 / 4], s->scene_context, s->scene_pages[0],
                    s->regs[0x600 / 4], s->regs[0x618 / 4], s->regs[0x70c / 4],
                    s->regs[0x700 / 4], s->regs[0x604 / 4], s->regs[0x61c / 4],
                    s->regs[0x724 / 4], s->regs[0x72c / 4], s->regs[0x728 / 4],
                    s->regs[0x730 / 4]);
        }
    }
done:
    if (err) {
        error_report_err(err);
    }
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
                    "packet=%08x/%08x/%08x/%08x/%08x/%08x sideband=%x flags=%x "
                    "aa=%x/%x isp_ms=%08x/%08x mte_ms=%08x pixelbe=%08x "
                    "isp_mtile=%08x/%08x/%08x\n",
                    failure, failure_tx, failure_ty, failure_partition, directory,
                    s->ta_draw_count, s->scene_pages[0], s->pbe_pending,
                    s->pbe_words[0], s->pbe_words[1], s->pbe_words[2],
                    s->pbe_words[3], s->pbe_words[4], s->pbe_words[5],
                    s->pbe_sideband, s->pbe_flags, s->regs[0x42c / 4],
                    s->regs[(SGX_CORE_BANK(0) + 0x42c) / 4], s->regs[0x4c8 / 4],
                    s->regs[0x4cc / 4], s->regs[0x250 / 4], s->regs[0x400 / 4],
                    s->regs[0x520 / 4], s->regs[0x524 / 4], s->regs[0x528 / 4]);
        }
    }
}
