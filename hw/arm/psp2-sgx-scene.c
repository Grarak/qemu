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
 *
 * MASTER_ISP_RGN may hold whole macrotiles only: Sony's microkernel renders a
 * MACROTILE_SYNC render target one macrotile per kick, with MASTER_ISP_RGN 0xc0
 * of a 0x300 array (2x2 macrotiles of 4x4 tiles). The first header's MACROTILE (bits 12-15)
 * names the first macrotile; *first and *macrotiles return the range, and the
 * bases the arrays' starts.
 */
bool sgx_isp_regions(Psp2Sgx *s, SgxRegionLayout *l, uint32_t bases[SGX_NCORES],
                     unsigned *first, unsigned *macrotiles)
{
    uint32_t x = s->regs[0x520 / 4], y = s->regs[0x524 / 4], stride = s->regs[0x528 / 4];
    uint32_t size = s->regs[0x451c / 4], mode = s->regs[0x42c / 4], first_header = 0;
    unsigned macro_bytes;
    bool found = false;

    if (mode > 2 || !sgx_region_decode(x, y, stride, mode == 2 ? 2 : 1, mode ? 2 : 1, 0, 0, l) ||
        !size || size % (l->width * l->height * 12) ||
        size > l->count * l->count * l->width * l->height * 12) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: unsupported ISP region layout "
                      "%08x/%08x/%08x size=%x aa=%x/%x\n", x, y, stride, size, mode,
                      s->regs[(SGX_CORE_BANK(0) + 0x42c) / 4]);
        return false;
    }
    macro_bytes = l->width * l->height * 12;
    *macrotiles = size / macro_bytes;
    *first = 0;
    bases[0] = s->regs[0x408 / 4] & ~3u;
    for (unsigned core = 1; core < SGX_NCORES; core++) {
        bases[core] = s->regs[(0x4510 + (core - 1) * 4) / 4] & ~3u;
    }
    if (*macrotiles < l->count * l->count) {
        if (!sgx_vread(s, bases[0], 4, &first_header, "ISP region")) {
            return false;
        }
        *first = (first_header >> 12) & 15;
        if (*first + *macrotiles > l->count * l->count) {
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: ISP region array %08x: macrotiles "
                          "%u+%u of %u\n", bases[0], *first, *macrotiles, l->count * l->count);
            return false;
        }
        for (unsigned core = 0; core < SGX_NCORES; core++) {
            bases[core] -= *first * macro_bytes;
        }
    }
    /*
     * A MACROTILE_SYNC target's every on-screen macrotile ends in LASTREGION when its
     * macrotiles are kicked: sgx_region_init marks only the screen's last tile, so Sony's
     * firmware sets the others. A kick's screen is bounded by its own macrotiles'.
     */
    for (unsigned tx = 0; tx < l->count * l->width; tx++) {
        for (unsigned ty = 0; ty < l->count * l->height; ty++) {
            const unsigned macro = tx / l->width * l->count + ty / l->height;
            uint32_t header;

            if (macro - *first >= *macrotiles) {
                continue;
            }
            if (!sgx_vread(s, bases[0] + sgx_region_index(l, tx, ty) * 12, 4, &header,
                           "ISP region")) {
                return false;
            }
            if (header & 0x80000000) {
                l->xmax = found ? MAX(l->xmax, tx) : tx;
                l->ymax = found ? MAX(l->ymax, ty) : ty;
                found = true;
                if (*macrotiles == l->count * l->count) {
                    return true;
                }
            }
        }
    }
    if (!found) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: ISP region array %08x has no last region\n",
                      bases[0]);
    }
    return found;
}

/* Empty-region initialisation. The layout is checked against the guest's
 * last-region LUT; what else the hardware's init pulse writes is not known.
 * This initializes storage only: it never finishes a TA or an ISP job. */
bool sgx_region_init(Psp2Sgx *s)
{
    SgxRegionLayout l;
    unsigned idx = (s->regs[SGX_BIF_BANK0 / 4] >> 4) & 15;
    uint32_t saved_dir = s->ta_directory;
    bool saved_executing = s->exec.ta_executing, ok = false;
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
    s->exec.ta_executing = true;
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

            if (!sgx_phys_write(pages[core][n], headers + offset, length, SGX_SLC_VERTEX)) {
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
    s->exec.ta_executing = saved_executing;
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
 * compute module, and on the interpreter otherwise. The interpreter stays the
 * specification.
 *
 * A device job costs a dispatch however few vertices it has (about 250 us each on
 * lavapipe), while the interpreter takes a few microseconds a vertex, so a list
 * with fewer distinct vertices than this stays on the interpreter.
 */
#define SGX_VERTEX_DEVICE_MIN 64

/* The device runs the stage when the program compiled and its textures suit it. */
static bool sgx_vertex_on_device(Psp2Sgx *s, SgxCachedVertex *cached,
                                 const SgxVertexTexture *textures)
{
    if (!s->renderer || cached->uncompilable || s->ta_vertex_count < SGX_VERTEX_DEVICE_MIN) {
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
                               (layout->mag_nearest ? SGX_VERTEX_TEXTURE_NEAREST : 0) |
                               layout->addr_u * SGX_VERTEX_TEXTURE_MIRROR_U |
                               layout->addr_v * SGX_VERTEX_TEXTURE_MIRROR_V;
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
    uint32_t *primary;                  /* count * primary_words words */
    unsigned primary_first, primary_words;  /* as Psp2SgxVertexJob */
    uint32_t secondary[SGX_USSE_REGISTERS];
    SgxVertexTexture textures[SGX_VERTEX_TEXTURES];
    GPtrArray *texels;                  /* the decoded texels the textures point at */
    SgxVertexOutput *out;
    unsigned count, scene, draw;
    const SgxVertexProgram *program;    /* verify mode only; owned by the cache */
    uint64_t key;                       /* sgx_vertex_output_key(), 0 for none */
    uint32_t *remap;                    /* each index's vertex, as ta_vertex_remap */
    unsigned indices;
} SgxPendingVertex;

/*
 * The device vertex outputs of earlier jobs. A job's outputs are a function of
 * its module, SA words, the PA words its program reads, its parameters and its
 * textures' texels, all of which the key hashes; a program that loads from
 * memory runs on the interpreter and is never keyed. Kept under
 * SGX_VERTEX_OUTPUT_BYTES, least recently used evicted first.
 */
#define SGX_VERTEX_OUTPUT_BYTES (256u << 20)

typedef struct SgxVertexOutputEntry {
    unsigned count;
    SgxVertexOutput *out;
    uint64_t used;
} SgxVertexOutputEntry;

static void sgx_vertex_output_entry_free(gpointer p)
{
    SgxVertexOutputEntry *e = p;

    g_free(e->out);
    g_free(e);
}

static uint64_t sgx_hash_step(uint64_t hash, uint64_t word)
{
    return rol64(hash ^ (word * UINT64_C(0x9e3779b97f4a7c15)), 31) * UINT64_C(0xff51afd7ed558ccd);
}

static uint64_t sgx_hash_bytes(uint64_t hash, const void *data, size_t size)
{
    const uint8_t *p = data;
    size_t n = 0;

    for (; n + 8 <= size; n += 8) {
        hash = sgx_hash_step(hash, ldq_le_p(p + n));
    }
    for (; n < size; n++) {
        hash = sgx_hash_step(hash, p[n]);
    }
    return hash;
}

static uint64_t sgx_vertex_output_key(Psp2Sgx *s, const SgxCachedVertex *cached,
                                      const SgxVertexTexture *textures)
{
    const SgxVertexProgram *program = &cached->program;
    const GArray *spirv = cached->compute.spirv;
    SgxVertexParameters parameters;
    unsigned read[SGX_USSE_REGISTERS], reads = 0;
    uint64_t hash = UINT64_C(0xcbf29ce484222325) ^ s->ta_vertex_count;

    if (program->loads) {
        return 0;
    }
    for (unsigned w = 0; w < SGX_USSE_REGISTERS; w++) {
        if (program->primary[w / 32] & (1u << (w % 32))) {
            read[reads++] = w;
        }
    }
    sgx_vertex_parameters(&parameters, s->ta_vertex_count, textures);
    hash = sgx_hash_bytes(hash, spirv->data, spirv->len * sizeof(uint32_t));
    hash = sgx_hash_bytes(hash, &parameters, sizeof(parameters));
    hash = sgx_hash_bytes(hash, s->ta_sa, SGX_USSE_REGISTERS * sizeof(uint32_t));
    for (unsigned v = 0; v < s->ta_vertex_count; v++) {
        const uint32_t *pa = s->ta_vertex_pa + (size_t)v * SGX_USSE_REGISTERS;

        for (unsigned n = 0; n < reads; n++) {
            hash = sgx_hash_step(hash, pa[read[n]]);
        }
    }
    for (unsigned t = 0; t < SGX_VERTEX_TEXTURES; t++) {
        if (textures[t].texels) {
            hash = sgx_hash_bytes(hash, &textures[t].layout, sizeof(textures[t].layout));
            hash = sgx_hash_bytes(hash, textures[t].texels,
                                  sgx_texture_decoded_bytes(&textures[t].layout));
        }
    }
    hash ^= hash >> 33;
    hash *= UINT64_C(0xff51afd7ed558ccd);
    hash ^= hash >> 33;
    return hash | 1;
}

static gint sgx_vertex_output_older(gconstpointer a, gconstpointer b)
{
    const SgxVertexOutputEntry *x = *(SgxVertexOutputEntry *const *)a;
    const SgxVertexOutputEntry *y = *(SgxVertexOutputEntry *const *)b;

    return x->used < y->used ? -1 : x->used > y->used;
}

static void sgx_vertex_output_insert(Psp2Sgx *s, uint64_t key, const SgxVertexOutput *out,
                                     unsigned count)
{
    const uint64_t bytes = (uint64_t)count * sizeof(SgxVertexOutput);
    SgxVertexOutputEntry *e;

    if (!s->vertex_outputs) {
        s->vertex_outputs = g_hash_table_new_full(g_int64_hash, g_int64_equal, g_free,
                                                  sgx_vertex_output_entry_free);
    }
    if (bytes > SGX_VERTEX_OUTPUT_BYTES / 4 || g_hash_table_contains(s->vertex_outputs, &key)) {
        return;
    }
    if (s->vertex_output_bytes + bytes > SGX_VERTEX_OUTPUT_BYTES) {
        g_autoptr(GPtrArray) entries = g_ptr_array_new();
        GHashTableIter it;
        gpointer v;
        uint64_t cutoff = 0;

        g_hash_table_iter_init(&it, s->vertex_outputs);
        while (g_hash_table_iter_next(&it, NULL, &v)) {
            g_ptr_array_add(entries, v);
        }
        g_ptr_array_sort(entries, sgx_vertex_output_older);
        /* The oldest go until a quarter of the budget is free. */
        for (guint n = 0; n < entries->len &&
             s->vertex_output_bytes + bytes > SGX_VERTEX_OUTPUT_BYTES / 4 * 3; n++) {
            SgxVertexOutputEntry *old = g_ptr_array_index(entries, n);

            s->vertex_output_bytes -= (uint64_t)old->count * sizeof(SgxVertexOutput);
            cutoff = old->used;
        }
        g_hash_table_iter_init(&it, s->vertex_outputs);
        while (g_hash_table_iter_next(&it, NULL, &v)) {
            if (((SgxVertexOutputEntry *)v)->used <= cutoff) {
                g_hash_table_iter_remove(&it);
            }
        }
    }
    e = g_new(SgxVertexOutputEntry, 1);
    *e = (SgxVertexOutputEntry){
        .count = count,
        .out = g_memdup2(out, bytes),
        .used = ++s->vertex_output_clock,
    };
    g_hash_table_insert(s->vertex_outputs, g_memdup2(&key, sizeof(key)), e);
    s->vertex_output_bytes += bytes;
}

static const SgxVertexOutput *sgx_vertex_output_find(Psp2Sgx *s, uint64_t key, unsigned count)
{
    SgxVertexOutputEntry *e = key && s->vertex_outputs ?
                              g_hash_table_lookup(s->vertex_outputs, &key) : NULL;

    if (!e || e->count != count) {
        return NULL;
    }
    e->used = ++s->vertex_output_clock;
    return e->out;
}

void sgx_vertex_output_clear(Psp2Sgx *s)
{
    if (s->vertex_outputs) {
        g_hash_table_remove_all(s->vertex_outputs);
    }
    s->vertex_output_bytes = 0;
}

/* Queue this many attribute bytes at most, so one scene cannot grow unbounded. */
#define SGX_VERTEX_BATCH_BYTES (64u << 20)

static void sgx_pending_vertex_clear(SgxPendingVertex *pending)
{
    g_clear_pointer(&pending->spirv, g_array_unref);
    g_clear_pointer(&pending->primary, g_free);
    g_clear_pointer(&pending->texels, g_ptr_array_unref);
    g_clear_pointer(&pending->out, g_free);
    g_clear_pointer(&pending->remap, g_free);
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
static void sgx_vertex_discard_jobs(Psp2Sgx *s, GArray *jobs)
{
    const unsigned count = jobs ? jobs->len : 0;
    unsigned first[SGX_MAX_SCENES];

    for (unsigned n = 0; n < SGX_MAX_SCENES; n++) {
        first[n] = SGX_MAX_DRAWS;
    }
    for (unsigned n = 0; n < count; n++) {
        const SgxPendingVertex *p = &g_array_index(jobs, SgxPendingVertex, n);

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
    if (jobs) {
        g_array_set_size(jobs, 0);
    }
}

void sgx_vertex_discard(Psp2Sgx *s)
{
    sgx_vertex_partial_clear(s);
    sgx_vertex_discard_jobs(s, s->vertex_jobs);
    sgx_vertex_clear(s);
}

/*
 * Put one draw's finished vertices into the scene slot reserved for them, in
 * index list order: vertex n of the draw is positions[remap[n]].
 */
static void sgx_vertex_store(Psp2Sgx *s, unsigned index, unsigned draw,
                             const SgxVertexOutput *positions, const uint32_t *remap,
                             unsigned count, bool clip)
{
    SgxScene *scene = &s->scene[index];

    for (unsigned n = 0; n < count; n++) {
        const SgxVertexOutput *v = &positions[remap[n]];

        memcpy(sgx_draw_vertex(scene, draw, n), v, sizeof(*v));
    }
    /* A finished batch belongs to an earlier TA than the running one's clip array. */
    if (!clip) {
        return;
    }
    for (unsigned n = 0; n < count; n++) {
        memcpy(s->ta_clip + n * 4, positions[remap[n]].position, 16);
    }
    s->ta_clip_count = count;
}

/* Takes ownership of texels and out. */
static void sgx_vertex_queue(Psp2Sgx *s, SgxCachedVertex *cached,
                             const SgxVertexTexture *textures, GPtrArray *texels,
                             unsigned draw, SgxVertexOutput *out, uint64_t key)
{
    const uint32_t *read = cached->program.primary;
    unsigned first = SGX_USSE_REGISTERS, last = 0;

    /* The span of the primary attributes the program reads. */
    for (unsigned w = 0; w < SGX_USSE_REGISTERS; w++) {
        if (read[w / 32] & (1u << (w % 32))) {
            first = MIN(first, w);
            last = w + 1;
        }
    }
    first = MIN(first, last);
    const unsigned span = last - first;
    uint32_t *primary = g_new(uint32_t, (size_t)s->ta_vertex_count * span + 1);

    for (unsigned v = 0; v < s->ta_vertex_count; v++) {
        memcpy(primary + (size_t)v * span,
               s->ta_vertex_pa + (size_t)v * SGX_USSE_REGISTERS + first, span * 4);
    }
    SgxPendingVertex pending = {
        .spirv = g_array_ref(cached->compute.spirv),
        .primary = primary,
        .primary_first = first,
        .primary_words = span,
        .texels = texels,
        .out = out,
        .count = s->ta_vertex_count,
        .scene = s->ta_scene,
        .draw = draw,
        .program = &cached->program,
        .key = key,
        .remap = g_memdup2(s->ta_vertex_remap, s->ta_index_count * sizeof(uint32_t)),
        .indices = s->ta_index_count,
    };

    sgx_vertex_parameters(&pending.parameters, pending.count, textures);
    memcpy(pending.secondary, s->ta_sa, sizeof(pending.secondary));
    memcpy(pending.textures, textures, sizeof(pending.textures));
    if (!s->vertex_jobs) {
        s->vertex_jobs = g_array_new(FALSE, TRUE, sizeof(SgxPendingVertex));
        g_array_set_clear_func(s->vertex_jobs, (GDestroyNotify)sgx_pending_vertex_clear);
    }
    g_array_append_val(s->vertex_jobs, pending);
    s->vertex_job_bytes += (size_t)s->ta_vertex_count * SGX_USSE_REGISTERS * sizeof(uint32_t);
}

/*
 * A vertex batch runs on the Vulkan device while the worker carries on. Scene
 * allocation writes the positions into the parameter buffer, so the TA cannot
 * finish before its batch has: at the terminate it submits and then returns
 * from each tick until the batch is ready (sgx_vertex_ready), so a render in
 * flight is still serviced and its end noticed meanwhile. One batch is in
 * flight at a time; it is finished before the next is submitted, before a
 * failed TA's slot is reused, and for a save or a reset.
 */
bool sgx_vertex_ready(Psp2Sgx *s)
{
    return !s->vertex_inflight || !s->vertex_inflight->len ||
           psp2_sgx_vulkan_vertex_ready(s->renderer);
}

bool sgx_vertex_finish(Psp2Sgx *s)
{
    const unsigned count = s->vertex_inflight ? s->vertex_inflight->len : 0;
    unsigned batched = 0;
    Error *err = NULL;
    bool ok;

    if (!count) {
        return true;
    }
    ok = psp2_sgx_vulkan_vertex_finish(s->renderer, &err);
    for (unsigned n = 0; n < count; n++) {
        batched += g_array_index(s->vertex_inflight, SgxPendingVertex, n).count;
    }
    /* host_us is how long the worker waited here, not the batch's device time. */
    if (!ok) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: vertex batch of %u draws failed: %s\n",
                      count, error_get_pretty(err));
        error_free(err);
        /* The draws are unwritten when the batch did not run. */
        sgx_vertex_discard_jobs(s, s->vertex_inflight);
        return false;
    }
    for (unsigned n = 0; n < count; n++) {
        const SgxPendingVertex *p = &g_array_index(s->vertex_inflight, SgxPendingVertex, n);

        sgx_vertex_store(s, p->scene, p->draw, p->out, p->remap, p->indices, false);
        if (p->key) {
            sgx_vertex_output_insert(s, p->key, p->out, p->count);
        }
    }
    g_array_set_size(s->vertex_inflight, 0);
    return true;
}

/* Finish the batch in flight if it writes scene slot index, before the slot is reused. */
bool sgx_vertex_finish_scene(Psp2Sgx *s, unsigned index)
{
    for (unsigned n = 0; s->vertex_inflight && n < s->vertex_inflight->len; n++) {
        if (g_array_index(s->vertex_inflight, SgxPendingVertex, n).scene == index) {
            return sgx_vertex_finish(s);
        }
    }
    return true;
}

/* Start the queued jobs on the device; sgx_vertex_finish collects them. */
bool sgx_vertex_submit(Psp2Sgx *s)
{
    const unsigned count = s->vertex_jobs ? s->vertex_jobs->len : 0;
    g_autofree Psp2SgxVertexJob *jobs = NULL;
    Error *err = NULL;
    GArray *swap;

    if (!sgx_vertex_finish(s)) {
        return false;
    }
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
            .primary_first = p->primary_first,
            .primary_words = p->primary_words,
            .secondary = p->secondary,
            .textures = p->textures,
            .count = p->count,
            .out = p->out,
        };
    }
    if (!psp2_sgx_vulkan_vertex_submit(s->renderer, jobs, count, &err)) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: vertex batch of %u draws failed: %s\n",
                      count, error_get_pretty(err));
        error_free(err);
        sgx_vertex_discard(s);
        return false;
    }
    /* The queue's jobs are now the batch in flight; the old in-flight array is empty. */
    if (!s->vertex_inflight) {
        s->vertex_inflight = g_array_new(FALSE, TRUE, sizeof(SgxPendingVertex));
        g_array_set_clear_func(s->vertex_inflight,
                               (GDestroyNotify)sgx_pending_vertex_clear);
    }
    swap = s->vertex_inflight;
    s->vertex_inflight = s->vertex_jobs;
    s->vertex_jobs = swap;
    s->vertex_job_bytes = 0;
    return true;
}

bool sgx_vertex_flush(Psp2Sgx *s)
{
    return sgx_vertex_submit(s) && sgx_vertex_finish(s);
}

/* A reset: wait for the batch in flight, then forget both it and the queue. */
void sgx_vertex_drop(Psp2Sgx *s)
{
    sgx_vertex_partial_clear(s);
    if (s->vertex_inflight && s->vertex_inflight->len) {
        psp2_sgx_vulkan_vertex_finish(s->renderer, NULL);
        g_array_set_size(s->vertex_inflight, 0);
    }
    sgx_vertex_clear(s);
}

/*
 * Takes the running TA's next draw in its scene: its state words now, its vertices
 * when they are stored. False when the scene cannot hold it.
 */
static bool sgx_scene_reserve_draw(Psp2Sgx *s, unsigned *draw_out)
{
    SgxScene *scene = &s->scene[s->ta_scene];
    const unsigned draw = scene->draw_count;
    const uint64_t words = scene->draw_words + SGX_DRAW_STATE +
                           (uint64_t)s->ta_index_count * SGX_DRAW_VERTEX;

    QEMU_BUILD_BUG_ON(sizeof(SgxVertexOutput) != SGX_DRAW_VERTEX * 4);
    if (s->ta_index_count < (s->ta_primitive == 2 ? 1 : s->ta_primitive == 1 ? 2 : 3) ||
        s->ta_draw_state_count != SGX_DRAW_STATE ||
        draw >= SGX_MAX_DRAWS || words > SGX_MAX_DRAW_WORDS) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: host vertices: unsupported draw "
                      "vertices=%u state=%u draws=%u words=%" PRIu64 "\n",
                      s->ta_index_count, s->ta_draw_state_count, draw, words);
        return false;
    }
    if (draw == scene->draw_capacity) {
        scene->draw_capacity = MAX(draw * 2, 16);
        scene->offset = g_renew(uint32_t, scene->offset, scene->draw_capacity);
        scene->vertices = g_renew(uint32_t, scene->vertices, scene->draw_capacity);
        scene->primitive = g_renew(uint32_t, scene->primitive, scene->draw_capacity);
    }
    if (words > scene->word_capacity) {
        scene->word_capacity = MIN(MAX(words, (uint64_t)scene->word_capacity * 2),
                                   SGX_MAX_DRAW_WORDS);
        scene->draw = g_renew(uint32_t, scene->draw, scene->word_capacity);
    }
    scene->offset[draw] = scene->draw_words;
    scene->vertices[draw] = s->ta_index_count;
    scene->primitive[draw] = s->ta_primitive;
    memcpy(sgx_draw_state(scene, draw), s->ta_draw_state, SGX_DRAW_STATE * 4);
    scene->draw_words = words;
    scene->draw_count++;
    *draw_out = draw;
    return true;
}

/*
 * The vertex tasks on the USSE: each vertex's task a thread with the PA words the TA's
 * PDS program loaded and the TA's secondary attributes, run until it ends; its EMITVTX
 * hands the MTE the output buffer, the position in o0..o3 and the outputs after it.
 * Open: what an output buffer word the program does not write holds when the MTE
 * takes it. Zero is taken, but w, which gxm's 2D programs leave unwritten, as 1.
 */
#define SGX_VERTEX_STEPS (1u << 20)

unsigned sgx_vertex_slice(void)
{
    return 64;
}

void sgx_vertex_partial_clear(Psp2Sgx *s)
{
    g_clear_pointer(&s->ta_vertex_results, g_free);
    s->ta_vertex_pending = false;
    s->ta_vertex_cursor = s->ta_vertex_pds_cursor = s->ta_vertex_pds_count = 0;
}

static bool sgx_usse_vertices(Psp2Sgx *s, uint32_t task, SgxVertexOutput *out, Error **errp)
{
    const unsigned end = MIN(s->ta_vertex_count, s->ta_vertex_cursor + sgx_vertex_slice());

    for (unsigned n = s->ta_vertex_cursor; n < end; n++) {
        SgxThread t = { .active = 1, .next_phase = -1, .cbase = task & 15,
                        .pc = (task >> 4) & 0xfffff, .id = ++s->exec.next_id };
        const uint64_t stops = s->exec.usse_stops;
        const float one = 1.0f;
        unsigned steps = 0;

        memcpy(t.pa, s->ta_vertex_pa + (size_t)n * SGX_NREG, sizeof(t.pa));
        memcpy(&t.o[3], &one, sizeof(one));
        s->ta_vertex_emitted = false;
        while (t.active && !s->ta_failed && steps++ < SGX_VERTEX_STEPS) {
            sgx_step(s, &t);
        }
        if (t.active || s->ta_failed || s->exec.usse_stops != stops || !s->ta_vertex_emitted) {
            error_setg(errp, "vertex %u of task %08x %s at %u:0x%05x%s%s", n, task,
                       t.active ? "did not end" : s->exec.usse_stops != stops ? "stopped" :
                       !s->ta_vertex_emitted ? "ended without EMITVTX" : "failed the TA",
                       t.cbase, t.pc, s->exec.usse_stops != stops ? ": " : "",
                       s->exec.usse_stops != stops ? s->exec.usse_stop_why : "");
            if (t.active) {
                sgx_thread_end(s, &t);
            }
            return false;
        }
        memcpy(out[n].position, s->ta_vertex_out, sizeof(out[n].position));
        memcpy(out[n].varying, s->ta_vertex_out + 4, sizeof(out[n].varying));
        s->ta_vertex_cursor = n + 1;
    }
    return true;
}

/*
 * Debugging only, with PSP2_SGX_VERTEX_CHECK=DIR under the software ISP: each draw's
 * outputs from the USSE interpreter against the vertex decoder's (sgx_vertex_run, the
 * host renderer's stage), the first difference of each program on stderr and its code
 * window in DIR/vertex-ENTRY.bin for tools/ussedis.py. Programs that sample a texture
 * are left out.
 */
static void sgx_vertex_check(Psp2Sgx *s, uint32_t task, uint32_t entry,
                             const SgxVertexOutput *usse)
{
    static const char *dir;
    static GHashTable *reported;
    const SgxVertexMemory memory = { .read = sgx_host_vertex_load, .opaque = s };
    const unsigned count = s->ta_vertex_count;
    uint64_t code[SGX_USSE_WINDOW];
    g_autofree SgxVertexOutput *decoder = NULL;
    SgxCachedVertex *cached;
    Error *err = NULL;

    if (!reported) {
        dir = g_getenv("PSP2_SGX_VERTEX_CHECK");
        reported = g_hash_table_new(NULL, NULL);
    }
    if (!dir || g_hash_table_contains(reported, GUINT_TO_POINTER(entry))) {
        return;
    }
    cached = sgx_vertex_cached(s, entry, (task >> 4) & 0xfffff, code, &err);
    if (!cached || cached->program.texture_state[0] >= 0) {
        error_free(err);
        return;
    }
    decoder = g_new0(SgxVertexOutput, count);
    if (!sgx_vertex_run(&cached->program, s->ta_sa, s->ta_vertex_pa, NULL, &memory, count,
                        decoder, &err)) {
        fprintf(stderr, "psp2.sgx: vertex check %08x: the decoder refused it: %s\n", entry,
                error_get_pretty(err));
        error_free(err);
        g_hash_table_add(reported, GUINT_TO_POINTER(entry));
        return;
    }
    for (unsigned n = 0; n < count; n++) {
        for (unsigned k = 0; k < SGX_VERTEX_VARYINGS; k++) {
            const float a = usse[n].varying[k], b = decoder[n].varying[k];
            g_autofree char *path = NULL;

            if (a == b || (isnan(a) && isnan(b))) {
                continue;
            }
            fprintf(stderr, "psp2.sgx: vertex check %08x task %08x: vertex %u of %u, o%u "
                    "usse %.9g decoder %.9g\n", entry, task, n, count, k + 4, a, b);
            for (unsigned m = 0; m < MIN(count, 3u); m++) {
                fprintf(stderr, "psp2.sgx: vertex check %08x vertex %u usse", entry, m);
                for (unsigned w = 0; w < 12; w++) {
                    fprintf(stderr, " %g", usse[m].varying[w]);
                }
                fprintf(stderr, " decoder");
                for (unsigned w = 0; w < 12; w++) {
                    fprintf(stderr, " %g", decoder[m].varying[w]);
                }
                fprintf(stderr, " pa");
                for (unsigned w = 0; w < 8; w++) {
                    fprintf(stderr, " %08x", s->ta_vertex_pa[m * SGX_NREG + w]);
                }
                fputc('\n', stderr);
            }
            path = g_strdup_printf("%s/vertex-%08x.bin", dir, entry);
            if (!g_file_set_contents(path, (const char *)code, sizeof(code), NULL)) {
                fprintf(stderr, "psp2.sgx: vertex check: cannot write %s\n", path);
            }
            g_hash_table_add(reported, GUINT_TO_POINTER(entry));
            return;
        }
    }
}

/* Host vertex execution is synchronous: host load delays execution, not guest
 * GPU time. It never writes guest memory or events.
 */
static bool sgx_host_vertices(Psp2Sgx *s)
{
    uint32_t task = s->ta_vertex_task[0];
    uint32_t entry = sgx_code_base(s, 0, task & 15) + ((task >> 4) & 0xfffff) * 8;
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
    for (unsigned n = 1; !s->ta_vertex_results && n < s->ta_vertex_count; n++) {
        if (memcmp(s->ta_vertex_task, s->ta_vertex_task + n * 3, 12)) {
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: host vertices: vertex %u task "
                          "%08x/%08x/%08x differs from %08x/%08x/%08x\n", n,
                          s->ta_vertex_task[n * 3], s->ta_vertex_task[n * 3 + 1],
                          s->ta_vertex_task[n * 3 + 2], s->ta_vertex_task[0],
                          s->ta_vertex_task[1], s->ta_vertex_task[2]);
            return false;
        }
    }
    if (sgx_isp_soft()) {
        unsigned draw;

        if (!s->ta_vertex_results) {
            s->ta_vertex_results = g_new(SgxVertexOutput, s->ta_vertex_count);
            s->ta_vertex_cursor = 0;
        }
        if (!sgx_usse_vertices(s, task, s->ta_vertex_results, &err)) {
            static unsigned reported;

            /* The TA stops at this draw, so the GPU locks up: say why, the first times. */
            if (reported++ < 16) {
                error_report("psp2.sgx: %s", error_get_pretty(err));
            }
            error_free(err);
            sgx_vertex_partial_clear(s);
            return false;
        }
        if (s->ta_vertex_cursor < s->ta_vertex_count) {
            return true;
        }
        positions = g_steal_pointer(&s->ta_vertex_results);
        if (!sgx_scene_reserve_draw(s, &draw)) {
            return false;
        }
        sgx_vertex_store(s, s->ta_scene, draw, positions, s->ta_vertex_remap,
                         s->ta_index_count, true);
        return true;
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
            const unsigned word = n * 32 + ctz32(unloaded);

            error_setg(&err, "vertex program reads PA word %u at +0x%x, which the PDS "
                       "program does not load", word, program->primary_reader[word] * 8);
            return sgx_host_vertices_failed(s, task, code, err);
        }
    }
    /* A dependent read takes its texture state from the SA image. */
    for (unsigned t = 0; t < SGX_VERTEX_TEXTURES && program->texture_state[t] >= 0; t++) {
        uint8_t *data = sgx_texture_load(s, s->ta_sa + program->texture_state[t],
                                         &textures[t].layout, NULL, &err);

        if (data && (textures[t].layout.f32 || textures[t].layout.cube)) {
            g_free(data);
            data = NULL;
            error_setg(&err, "vertex texture %u: %s textures not modelled", t,
                       textures[t].layout.cube ? "cube map" :
                       textures[t].layout.format == SGX_TEXTURE_F32_R ? "F32" :
                       "depth-stencil");
        } else if (data && sgx_texture_needs_tag(&textures[t].layout)) {
            /* vertex_texture_read addresses the decoded texels as OpenGL does. */
            g_free(data);
            data = NULL;
            error_setg(&err, "vertex texture %u: %s", t,
                       sgx_texture_needs_tag(&textures[t].layout));
        }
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
    unsigned draw;

    if (!sgx_scene_reserve_draw(s, &draw)) {
        return false;
    }
    if (!device) {
        sgx_vertex_store(s, s->ta_scene, draw, positions, s->ta_vertex_remap,
                         s->ta_index_count, true);
        return true;
    }
    /*
     * The clip array is only traced and its count gates scene allocation, so the
     * count can be set now and the positions written at the flush.
     */
    s->ta_clip_count = s->ta_index_count;
    {
        const uint64_t key = sgx_vertex_output_key(s, cached, textures);
        const SgxVertexOutput *reused = sgx_vertex_output_find(s, key, s->ta_vertex_count);

        if (reused) {
            sgx_vertex_store(s, s->ta_scene, draw, reused, s->ta_vertex_remap,
                             s->ta_index_count, true);
            return true;
        }
        sgx_vertex_queue(s, cached, textures, g_steal_pointer(&texels), draw,
                         g_steal_pointer(&positions), key);
    }
    if (s->vertex_job_bytes >= SGX_VERTEX_BATCH_BYTES) {
        return sgx_vertex_submit(s);
    }
    return true;
}

static uint64_t scene_serial;

/*
 * Publish the scene's tiles: those its primitives touch as the TE bins them
 * (sgx_isp_scene_tiles) lose EMPTY in one owner core's array, and the rest stay EMPTY in
 * all four, so the ISP skips them and their pixels keep their bytes, as on the DevKit.
 * Every touched tile's control stream holds the whole
 * scene: ISP coverage clips it. No completion is emitted here.
 */
static bool sgx_scene_regions(Psp2Sgx *s, uint32_t control)
{
    SgxRegionLayout l;
    unsigned entries, published = 0;
    g_autofree uint32_t *headers = NULL;
    g_autofree uint8_t *touched = NULL;

    if (!sgx_region_layout(s, &l) || (control & ~0x0fffffc0u)) {
        return false;
    }
    entries = l.count * l.count * l.width * l.height;
    headers = g_new(uint32_t, 4 * entries);
    touched = g_new(uint8_t, (l.xmax + 1) * (l.ymax + 1));
    sgx_isp_scene_tiles(s, &s->scene[s->ta_scene], &l, touched);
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
                bool covered = tx <= l.xmax && ty <= l.ymax && owner == core &&
                               touched[ty * (l.xmax + 1) + tx];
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
            /* An EMPTY header's CONTROLBASE keeps what was there. */
            if ((!(h & 0x400) &&
                 !sgx_vwrite(s, base + index * 12 + 4, 4, control, SGX_SLC_VERTEX,
                             "scene control pointer")) ||
                !sgx_vwrite(s, base + index * 12, 4, h, SGX_SLC_VERTEX,
                            "scene region publish")) {
                return false;
            }
        }
    }
    return true;
}

/*
 * A render reads the scene whose control stream a non-EMPTY on-screen region header names
 * (word 1, CONTROLBASE), in any core's array. A scene no primitive touched leaves every tile
 * EMPTY and word 1 unwritten, as on the DevKit: the ISP renders
 * none of its tiles, and the model takes the oldest waiting scene of the render's page
 * directory, whose pages the render then frees. Open: how the DPM names an all-EMPTY
 * scene's pages (DPM_STATE_CONTEXT_ID).
 */
SgxScene *sgx_scene_rendered(Psp2Sgx *s, const SgxRegionLayout *l,
                             const uint32_t regions[SGX_NCORES], uint32_t directory)
{
    SgxScene *oldest = NULL;

    for (unsigned ty = 0; ty <= l->ymax; ty++) {
        for (unsigned tx = 0; tx <= l->xmax; tx++) {
            for (unsigned core = 0; core < SGX_NCORES; core++) {
                const uint32_t at = regions[core] + sgx_region_index(l, tx, ty) * 12;
                uint32_t header, control;

                if (!sgx_vread(s, at, 4, &header, "ISP region")) {
                    return NULL;
                }
                if (header & 0x600) {
                    continue;
                }
                if (!sgx_vread(s, at + 4, 4, &control, "ISP control")) {
                    return NULL;
                }
                for (unsigned n = 0; n < SGX_MAX_SCENES; n++) {
                    if (s->scene[n].owned &&
                        control == s->scene[n].pages[0] * 4096 +
                                   sgx_scene_control(&s->scene[n])) {
                        return &s->scene[n];
                    }
                }
                return NULL;
            }
        }
    }
    for (unsigned n = 0; n < SGX_MAX_SCENES; n++) {
        if (s->scene[n].owned && s->scene[n].directory == directory &&
            (!oldest || s->scene[n].serial < oldest->serial)) {
            oldest = &s->scene[n];
        }
    }
    return oldest;
}

/* Allocation rejections name their check under PSP2_SGX_STATE_TRACE. */
static bool scene_reject(Psp2Sgx *s, unsigned draw, unsigned vertex, const char *reason)
{
    /* The TA stops here, so the guest sees its GPU lock up: say why. */
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: scene refused: %s, draw %u of %u\n", reason,
                  draw, s->scene[s->ta_scene].draw_count);
    if (s->state_trace) {
        const SgxScene *scene = &s->scene[s->ta_scene];

        fprintf(stderr, "SGX scene allocation rejected reason=%s draw=%u", reason, draw);
        if (draw < scene->draw_count && vertex < scene->vertices[draw]) {
            float clip[4];

            memcpy(clip, sgx_draw_vertex(scene, draw, vertex), sizeof(clip));
            fprintf(stderr, " vertex=%u clip=%.9g/%.9g/%.9g/%.9g", vertex, clip[0], clip[1],
                    clip[2], clip[3]);
        }
        for (unsigned n = 0; draw < scene->draw_count && n < SGX_DRAW_STATE; n++) {
            fprintf(stderr, "%s%08x", n ? "/" : " state=", sgx_draw_state(scene, draw)[n]);
        }
        fprintf(stderr, "\n");
    }
    return false;
}

/* A native record's format word follows its ISP words and, when textured, TC0's UVs. */
static unsigned sgx_scene_format(const SgxScene *scene, unsigned draw)
{
    return 12 + (sgx_draw_state(scene, draw)[19] == 0x06001000 ? 32 : 0);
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

static bool sgx_scene_layout(const SgxScene *scene, SgxSceneLayout *l)
{
    const unsigned control = sgx_scene_control(scene);
    unsigned record_page = 0, record = 0, record_end = control;
    unsigned stream_page = 0, stream = control + 4;

    l->pages = 1;
    l->links = 0;
    memset(l->used, 0, sizeof(l->used));
    for (unsigned draw = 0; draw < scene->draw_count; draw++) {
        /* The format words, then four positions of x, y and depth. */
        const unsigned length = sgx_scene_format(scene, draw) + 8 + 4 * 8;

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
    SgxScene *scene = &s->scene[s->ta_scene];
    uint32_t status = s->regs[0x700 / 4], tail = status >> 16;
    uint32_t table = s->regs[0x618 / 4] & ~15u;
    uint32_t base = s->regs[0xc90 / 4] & 0xfff00000;
    /* The pages taken, then the new free head and its successor. */
    uint32_t page[SGX_SCENE_PAGES + 2], link[SGX_SCENE_PAGES + 1] = { 0 };
    hwaddr pa[SGX_SCENE_PAGES], link_pa[SGX_SCENE_PAGES + 1];
    const unsigned control = sgx_scene_control(scene);
    bool drawless = !scene->draw_count && !s->ta_clip_count;
    g_autofree uint32_t *record = g_new(uint32_t, scene->draw_count);
    g_autofree uint32_t *block = g_new(uint32_t, scene->draw_count);
    g_autofree uint8_t *payload = NULL;
    SgxSceneLayout l = { .record = record, .block = block };
    uint8_t word[4];

    if (scene->owned || (!drawless && !s->ta_clip_count) ||
        (!drawless && !scene->draw_count) ||
        scene->draw_count > SGX_MAX_DRAWS || table > 0xfffc0000) {
        return scene_reject(s, 0, UINT_MAX, "entry state");
    }
    if (!sgx_scene_layout(scene, &l)) {
        return scene_reject(s, 0, UINT_MAX, "scene pages");
    }
    if ((s->regs[0x724 / 4] & 65535) + l.pages > 65535 ||
        (s->regs[0x724 / 4] >> 16) + l.pages > 65535) {
        return scene_reject(s, 0, UINT_MAX, "entry state");
    }
    payload = g_malloc0(l.pages * 4096);
    for (unsigned draw = 0; draw < scene->draw_count; draw++) {
        const uint32_t *state = sgx_draw_state(scene, draw);
        unsigned vertices = scene->vertices[draw];
        /* The parameter record carries TC0's UVs for this vertex format only. */
        bool textured = state[19] == 0x06001000;
        SgxVertexLayout layout;
        Error *err = NULL;
        bool layout_ok = sgx_vertex_layout(state[19], state[22], &layout, &err);
        uint32_t texcoords = 0;
        float wclamp;
        unsigned offset = record[draw], format = offset + sgx_scene_format(scene, draw);
        unsigned position_offset = format + 8;
        float viewport[6], common_w;

        for (unsigned n = 0; layout_ok && n < SGX_TEXCOORDS; n++) {
            texcoords |= (layout.texcoord[n] >= 0) << n;
        }
        const unsigned primitive = scene->primitive[draw];
        /* VDM lines and points, which the host raster widens into triangles. */
        const bool widened = primitive == 1 || primitive == 2;

        if (vertices < (primitive == 2 ? 1 : primitive == 1 ? 2 : 3) ||
            vertices > SGX_MAX_VERTICES || primitive > 4 ||
            state[0] != 0xdfff ||
            /*
             * The ISPA words. The front word sets BPRES and an opaque or
             * translucent PASSTYPE, and the host raster applies its DCMPMODE and
             * DWRITEDIS in submission order: libpaf's offscreen strips are opaque
             * ALWAYS without depth writes, its ripple surface opaque LE, SceShell's
             * quads translucent ALWAYS and InitialSetup's iris translucent LE.
             * Every back word seen is opaque LE, with or without DWRITEDIS.
             * TAGWRITEDIS (bit 21) marks a game's depth-only draws; the host
             * raster masks their colour store.
             * CPRES adds the front ISPC word and SREF: the
             * stencil comparison, its three operations and both masks, which the
             * host raster applies. Without CPRES there is no stencil test, and
             * state[3] is whatever ISPC word an earlier draw left.
             */
            (state[1] & ~(widened ? 0xfff781ffu : 0x0ff001ffu)) != 0x200 ||
            /*
             * PASSTYPE opaque, translucent or TRANSPT, translucent punch-through:
             * A game's frontend has one. A
             * punch-through pass differs only where its pixel program kills pixels,
             * and the fragment decoder refuses the instructions that do.
             */
            ((state[1] >> 25) & 7) > 2 ||
            state[2] ||
            ((state[1] & 0x100) && state[3] >> 28) ||
            /*
             * The back words apply to back-facing primitives, which the host
             * raster draws with the front words. That is exact when they are
             * the front words, and then the back ISPC word is the front's,
             * stencil included (0x0e4900ff mirrored, say). Default back words keep the
             * ISPC word 0x0e000000.
             */
            ((state[4] & ~0x00100000u) != 0x00c00200 &&
             (state[4] != state[1] || state[5] != state[2] || state[6] != state[3])) ||
            state[5] || (state[6] != 0x0e000000 &&
                         (state[4] != state[1] || state[6] != state[3])) ||
            /*
             * PDSSTATEPTR's middle word is the pixel DMS information, which libgxm
             * writes between the secondary and primary PDS
             * words. PIXELSIZE, PDSTASKSIZE,
             * SECATTRSIZE and USETASKSIZE size and batch per-pixel work; the host
             * raster runs the PDS and USE programs directly and needs none of
             * them. PDSPARTIAL is unobserved. BASEADD_SEC_MSB and
             * BASEADD_PRIM_MSB (bits 14 and 13) are bit 31 of the secondary and
             * primary PDS addresses, for heaps above 2 GiB.
             */
            (state[8] & 0x04000000) ||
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
            g_autoptr(GString) words = g_string_new(NULL);

            for (unsigned n = 0; n < 24; n++) {
                g_string_append_printf(words, "%s%08x", n ? "/" : "", state[n]);
            }
            /* The TA stops here, so the guest sees its GPU lock up: say why. */
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: scene refused: draw %u's material, "
                          "vertices=%u primitive=%u state=%s%s%s\n",
                          draw, vertices, scene->primitive[draw], words->str,
                          err ? " layout: " : "", err ? error_get_pretty(err) : "");
            error_free(err);
            return false;
        }
        memcpy(viewport, state + 12, sizeof(viewport));
        memcpy(&common_w, sgx_draw_vertex(scene, draw, 0) + 3, 4);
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
                const uint32_t *outputs = sgx_draw_vertex(scene, draw, n) + 4;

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
            memcpy(clip, sgx_draw_vertex(scene, draw, n), sizeof(clip));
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
    for (unsigned draw = 0; draw < scene->draw_count; draw++) {
        const uint32_t format = sgx_scene_address(page, record[draw]) +
                                sgx_scene_format(scene, draw);

        stl_le_p(payload + block[draw], 0x4688ffff);
        stl_le_p(payload + block[draw] + 4, 0x0c000000 | (format >> 2));
    }
    for (unsigned n = 0; n < l.links; n++) {
        stl_le_p(payload + l.link[n], page[l.link_page[n]] * 4096);
    }
    stl_le_p(payload + l.terminate, 0xc0000000);
    for (unsigned n = 0; n < l.pages; n++) {
        if (!sgx_phys_write(pa[n], payload + n * 4096, l.used[n], SGX_SLC_VERTEX)) {
            return scene_reject(s, 0, UINT_MAX, "scene payload write");
        }
    }
    /*
     * The taken pages stay linked as a chain of their own, which the 3D frees whole
     * (sgx_scene_reclaim): the last one loses its next page, and the new head its previous
     * one. The DevKit's TA left 0x40 0xffff0041 and 0x41 0x0040ffff, with 0x42 the new head.
     */
    for (unsigned n = 0; n <= l.pages; n++) {
        stl_le_p(word, n + 1 < l.pages ? link[n] :
                       n < l.pages ? link[n] | 65535 : link[n] | 0xffff0000);
        if (!sgx_phys_write(link_pa[n], word, 4, SGX_SLC_VERTEX)) {
            /* Restore the links if a physical transaction failed. */
            for (unsigned k = 0; k <= n; k++) {
                stl_le_p(word, link[k]);
                sgx_phys_write(link_pa[k], word, 4, SGX_SLC_VERTEX);
            }
            return false;
        }
    }
    s->regs[0x700 / 4] = (status & 0xffff0000) | page[l.pages];
    /* A 3D list in the same parameter buffer is this list (sgx_dpm_lists_shared). */
    if (sgx_dpm_lists_shared(s, 0)) {
        s->regs[0x70c / 4] = s->regs[0x700 / 4];
    }
    /* GLOBAL_PAGE_STATUS (0x072c) counts global pages; this model's scenes take none. */
    s->regs[0x724 / 4] += l.pages * 0x10001;
    scene->owned = 1;
    scene->page_count = l.pages;
    memcpy(scene->pages, page, l.pages * sizeof(page[0]));
    scene->context = (s->regs[0x630 / 4] >> 2) & 1;
    scene->directory = s->ta_directory;
    scene->serial = ++scene_serial;
    if (!sgx_scene_regions(s, page[0] * 4096 + control)) {
        return scene_reject(s, 0, UINT_MAX, "region publication");
    }
    return true;
}

void sgx_ta_tick(Psp2Sgx *s)
{
    const char *failure = NULL;
    uint32_t head = 0, info = 0;
    unsigned vertices = 0;

    if (s->ta_status != 1 || !sgx_ta_claim_scene(s)) {
        return;
    }
    s->exec.ta_executing = true;
    s->ta_failed = false;
    for (unsigned n = 0; n < 256; n++) {
        sgx_yield(s);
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
            if (s->scene[s->ta_scene].draw_count == SGX_MAX_DRAWS) {
                failure = "draw capacity";
                break;
            }
            if (!sgx_ta_vertices(s, head)) {
                failure = "index list";
                break;
            }
            if (!s->ta_vertex_cursor) {
                s->ta_draw_state_count = s->ta_state_count;
                memcpy(s->ta_draw_state, s->ta_state, sizeof(s->ta_state));
            }
            if (s->ta_vertex_pds_cursor < s->ta_vertex_pds_count) {
                sgx_schedule(s);
                goto done;
            }
            if ((!s->renderer && !sgx_isp_soft()) || !sgx_host_vertices(s)) {
                s->ta_status = 2;
                goto done;
            }
            if (s->ta_vertex_results) {
                sgx_schedule(s);
                goto done;
            }
            vertices += s->ta_vertex_count;
            sgx_vertex_partial_clear(s);
            s->ta_pc = s->ta_next_pc;
            if (vertices >= sgx_vertex_slice()) {
                sgx_schedule(s);
                goto done;
            }
            continue;
        }
        if ((head >> 30) == 3) {
            /*
             * The scene is complete, so this is where its draws run together. The
             * terminate is read again on every tick until they have run.
             */
            if (s->vertex_jobs && s->vertex_jobs->len && !sgx_vertex_submit(s)) {
                failure = "vertex batch";
                break;
            }
            if (!sgx_vertex_ready(s)) {
                sgx_schedule(s);
                goto done;
            }
            if (!sgx_vertex_finish(s)) {
                failure = "vertex batch";
                break;
            }
            if (!sgx_scene_allocate(s)) {
                failure = "scene allocation";
                break;
            }
            s->ta_status = 4;
            if (s->scene[s->ta_scene].owned &&
                (s->regs[0x4a58 / 4] & 0x2000) &&
                s->pds_count < SGX_MAX_PDS) {
                /* Geometry, native records and all region references have
                 * been written successfully. The page remains owned by the
                 * context until downstream work releases it. Deliver the real
                 * TA-finished input through the firmware's event PDS program. */
                s->ta_status = 5;
                sgx_event_ta_end(s);
                sgx_queue_pds(s, s->regs[(SGX_CORE_BANK(0) + SGX_OTHER_PDS_EXEC) / 4] & ~15u,
                              s->regs[(SGX_CORE_BANK(0) + SGX_OTHER_PDS_DATA) / 4] & 31,
                              0x10, 0, 1, sgx_event_sideband(s, SGX_CORE_BANK(0)));
                sgx_update_irq(s);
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
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: TA stopped at %08x: %s, %u draws; "
                  "no TA_FINISHED\n", s->ta_pc, failure, s->scene[s->ta_scene].draw_count);
done:
    s->exec.ta_executing = false;
}

/* ------------------------------------------------------------------ *
 * Scheduling
 * ------------------------------------------------------------------ */

static bool sgx_pixel_event(Psp2Sgx *s, unsigned tx, unsigned ty, bool eor)
{
    uint32_t first = s->exec.next_id;
    /*
     * An end-of-tile task is a pixel task, and the tile belongs to the core its region
     * header names. EVENT_PIXEL_PDS_INFO (0x0a64) holds only an attribute size, where
     * EVENT_OTHER_PDS_INFO has USE_PIPELINE, so the hardware picks the pipe itself; the
     * microkernel's 3D signature XORs all four pipes, so pipe 0 stands for that choice.
     */
    const unsigned owner = (tx & 1) | ((ty & 1) << 1);
    bool ok = sgx_run_pds(s, s->regs[0xa5c / 4] & ~15u, s->regs[0xa60 / 4] & 31,
                          tx | (ty << 9), 0, 0, owner + 1, SGX_PDSSB3_DM_PIXEL,
                          !eor, eor, NULL, NULL);
    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        SgxThread *t = &s->exec.thread[n];
        if (t->id > first) {
            for (unsigned step = 0; step < 1024 && ok && t->active && !s->ta_failed; step++) {
                sgx_step(s, t);
            }
            if (t->active || s->ta_failed) {
                sgx_thread_end(s, t);
                ok = false;
            }
        }
    }
    return ok && !s->ta_failed && s->exec.pbe_pending;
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
    uint32_t header = 0, pointer = 0;
    const uint32_t expected = p->retained->pages[0] * 4096 +
                              sgx_scene_control(p->retained);
    bool header_read = sgx_vread(s, region, 4, &header, "ISP region");
    bool pointer_read = header_read &&
                        sgx_vread(s, region + 4, 4, &pointer, "ISP control");

    if (!header_read || !pointer_read || (header & 0x600) || pointer != expected) {
        p->failure = "region/control record";
        return false;
    }
    for (unsigned partition = 0; partition < 4; partition++) {
        if ((tx || ty || partition) && !sgx_pixel_event(s, tx, ty, false)) {
            p->failure = "tile pixel event";
            return false;
        }
        if (memcmp(p->packet, s->exec.pbe_words, sizeof(p->packet)) ||
            s->exec.pbe_sideband != p->sideband || s->exec.pbe_flags != 1) {
            p->failure = "tile PBE packet changed";
            return false;
        }
        s->exec.pbe_pending = 0;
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

/*
 * The render's DPM deallocation. It reads and links the page table through the render's
 * memory context (BIF_BANK0 INDEX_3D), which the caller has in place: the ISP's borrowed
 * TA context in sgx_isp_tick, isp_executing in sgx_isp_soft_tick.
 *
 * The DevKit: DEALLOCATE's ENABLE (bit 1)
 * frees the scene's pages, which the TA left linked as a chain of their own
 * (sgx_scene_allocate), to the free list's tail. The old tail links to the chain's first
 * page; both lists' status registers keep their heads and take the chain's last page as
 * the tail. PAGE_STATUS (0x0724) drops by the pages in both halves, DPM_PAGE (0x0728) reads
 * 0xfffe, and GLOBAL_PAGE_STATUS (0x072c) keeps its value: this model's scenes take no
 * global pages. A render without PARTIAL_RENDER also sets both lists' STATUS2 (0x0710,
 * 0x071c) to the new tail's previous page, as it held the old tail's; a partial render
 * leaves them. After a partial render that deallocates, no free-list load completes
 * (sgx_dpm_load_free).
 */
bool sgx_scene_reclaim(Psp2Sgx *s, SgxScene *scene, const char **failure)
{
    uint32_t table = s->regs[0x600 / 4] & ~15u;
    uint32_t status = s->regs[0x70c / 4], tail = status >> 16;
    const uint32_t deallocate = s->regs[0x63c / 4];
    const bool partial = s->regs[0x658 / 4] & 1;
    const uint32_t *pages = scene->pages;
    const uint32_t count = scene->page_count;
    uint32_t link = 0, owned = 0;
    hwaddr pa;

    /*
     * DPM_STATE_CONTEXT_ID's ALLOC and DALLOC bits select the DPM state slots the TA allocates
     * from and the 3D deallocates into; they do not name a scene. The microkernel can load a
     * scene's pool for 3D into the other slot than the TA allocated it from: it wrote 0x4 (ALLOC
     * 1, DALLOC 0) at A 0x0fc0 and loaded the 3D free list of a scene the TA had allocated with
     * ALLOC 1, observed in a boot. The pool and page link checks below tie the scene
     * to the loaded list instead.
     */
    /*
     * EUR_CR_DPM_3D_DEALLOCATE's ENABLE (bit 1) and GLOBAL (bit 0) clear: the render
     * returns no pages, which stay allocated in the table. A driver that renders so
     * relinks its free list itself before the next render loads it.
     */
    if (!(deallocate & 3)) {
        scene->owned = 0;
        return true;
    }
    /* GLOBAL alone would return only global pages; no run has set it alone. */
    *failure = "3D context";
    if (!(deallocate & 2)) {
        return false;
    }
    /*
     * The ISP deallocates into the 3D free list (DPM_3D_PAGE_TABLE_BASE, loaded by
     * DPM_TASK_3D_FREE), which need not be the TA's: before the render runs, the
     * microkernel may load another context's pool for the next TA
     * (DPM_TASK_TA_FREE) and this scene's pool, past its allocated pages, for 3D.
     */
    *failure = "3D pool";
    if (table > UINT32_MAX - 0x40000 || tail == 65535 || !count ||
        (s->regs[0x724 / 4] & 65535) < count || (s->regs[0x724 / 4] >> 16) < count) {
        return false;
    }
    *failure = "3D page links";
    if (!sgx_vread(s, table + tail * 4, 4, &link, "3D free tail") || (link & 65535) != 65535 ||
        !sgx_xlate(s, table + tail * 4, &pa, "3D free tail")) {
        if (s->state_trace) {
            fprintf(stderr, "SGX 3D reclaim links tail=%04x link=%08x\n", tail, link);
        }
        return false;
    }
    for (unsigned n = 0; n < count; n++) {
        const uint32_t chain = (n ? pages[n - 1] : 65535) << 16 |
                               (n + 1 < count ? pages[n + 1] : 65535);

        if (pages[n] == tail ||
            !sgx_vread(s, table + pages[n] * 4, 4, &owned, "3D owned page") ||
            owned != chain ||
            !sgx_xlate(s, table + pages[n] * 4, &pa, "3D released page")) {
            if (s->state_trace) {
                fprintf(stderr, "SGX 3D reclaim links tail=%04x link=%08x page=%04x "
                        "owned=%08x chain=%08x\n", tail, link, pages[n], owned, chain);
            }
            return false;
        }
    }
    /* Every link translated above, so no write faults. */
    *failure = "3D page write";
    if (!sgx_vwrite(s, table + pages[0] * 4, 4, tail << 16 | (count > 1 ? pages[1] : 65535),
                    SGX_SLC_PIXEL, "3D released page") ||
        !sgx_vwrite(s, table + tail * 4, 4, (link & 0xffff0000) | pages[0], SGX_SLC_PIXEL,
                    "3D free tail")) {
        return false;
    }
    s->regs[0x70c / 4] = pages[count - 1] << 16 | (status & 65535);
    /* A TA list in the same parameter buffer is this list (sgx_dpm_lists_shared). */
    if (sgx_dpm_lists_shared(s, 0)) {
        s->regs[0x700 / 4] = pages[count - 1] << 16 | (s->regs[0x700 / 4] & 65535);
    }
    if (!partial) {
        s->regs[0x710 / 4] = s->regs[0x71c / 4] = count > 1 ? pages[count - 2] : tail;
    } else {
        s->dpm_loads_blocked = true;
    }
    s->regs[0x724 / 4] -= count * 0x10001;
    s->regs[0x728 / 4] = 0xfffe;
    TRACE(s, "SGX 3D released pages=%u free_tail=%04x%s\n", count, pages[count - 1],
          partial ? " (partial render)" : "");
    scene->owned = 0;
    return true;
}


/* A half float's value; scene.c has no softfloat. */
static float sgx_half_value(uint16_t h)
{
    const int exponent = (h >> 10) & 31;
    float value = exponent == 31 ? ((h & 1023) ? NAN : INFINITY) :
                  ldexpf(exponent ? 1024 + (h & 1023) : (h & 1023),
                         (exponent ? exponent : 1) - 25);

    return h & 0x8000 ? -value : value;
}

/* A value in [0, 1] as a half float, rounded to nearest. */
static uint16_t sgx_half_unit(float value)
{
    int exponent;
    float mantissa;

    if (!(value > 0)) {
        return 0;
    }
    if (value >= 1) {
        return 0x3c00;
    }
    if (value < 0x1p-14f) {
        return lrintf(ldexpf(value, 24));
    }
    mantissa = frexpf(value, &exponent);        /* value = mantissa * 2^exponent */
    return ((exponent + 14) << 10) + lrintf((mantissa * 2 - 1) * 1024);
}

/*
 * Guest U8 pixels to the renderer's RGBA16F ones, or back, with sRGB red, green and
 * blue under gamma. Alpha is linear either way.
 */
static uint16_t sgx_u8_to_half(uint8_t byte, bool colour)
{
    float c = byte / 255.0f;

    if (colour) {
        c = c <= 0.04045f ? c / 12.92f : powf((c + 0.055f) / 1.055f, 2.4f);
    }
    return sgx_half_unit(c);
}

static uint8_t sgx_half_to_u8(uint16_t h, bool colour)
{
    float c = sgx_half_value(h);

    c = isnan(c) ? 0 : MIN(MAX(c, 0.0f), 1.0f);
    if (colour) {
        c = c <= 0.0031308f ? c * 12.92f : 1.055f * powf(c, 1 / 2.4f) - 0.055f;
    }
    return lrintf(c * 255);
}

/*
 * Both directions for every input, linear and sRGB: the conversion ran per channel
 * on every such render and was most of the SGX worker's time in a game.
 */
static struct {
    uint16_t to_half[2][256];
    uint8_t to_u8[2][65536];
} *sgx_u8_tables;

static gpointer sgx_u8_tables_build(gpointer unused)
{
    typeof(sgx_u8_tables) t = g_new(typeof(*sgx_u8_tables), 1);

    for (unsigned colour = 0; colour < 2; colour++) {
        for (unsigned n = 0; n < 256; n++) {
            t->to_half[colour][n] = sgx_u8_to_half(n, colour);
        }
        for (unsigned n = 0; n < 65536; n++) {
            t->to_u8[colour][n] = sgx_half_to_u8(n, colour);
        }
    }
    return t;
}

static void sgx_frame_u8(uint8_t *packed, uint8_t *half, unsigned pixels, bool to_half,
                         bool gamma)
{
    static GOnce once = G_ONCE_INIT;

    sgx_u8_tables = g_once(&once, sgx_u8_tables_build, NULL);
    for (unsigned n = 0; n < pixels * 4; n++) {
        const unsigned colour = gamma && n % 4 != 3;

        if (to_half) {
            stw_le_p(half + n * 2, sgx_u8_tables->to_half[colour][packed[n]]);
        } else {
            packed[n] = sgx_u8_tables->to_u8[colour][lduw_le_p(half + n * 2)];
        }
    }
}

/* Guest U8 pixels to the renderer's RGBA8 ones as red under opaque alpha, or back. */
static void sgx_frame_r8(uint8_t *packed, uint8_t *rgba, unsigned pixels, bool to_rgba)
{
    for (unsigned n = 0; n < pixels; n++) {
        if (to_rgba) {
            stl_le_p(rgba + n * 4, 0xff000000u | packed[n]);
        } else {
            packed[n] = rgba[n * 4];
        }
    }
}

/* The renderer's target for a guest format, and whether the F10 conversion joins them. */
static Psp2SgxTargetFormat sgx_frame_target(uint32_t format, unsigned bpp, bool converted)
{
    return format == SGX_PBE_U8_R ? PSP2_SGX_TARGET_RGBA8 :
           format == SGX_PBE_F32F32_GR ? PSP2_SGX_TARGET_RG32F :
           format == SGX_PBE_F32_R ? PSP2_SGX_TARGET_R32F :
           bpp == 8 || converted ? PSP2_SGX_TARGET_RGBA16F : PSP2_SGX_TARGET_RGBA8;
}

/*
 * Guest U2F10F10F10 pixels to the renderer's RGBA16F ones, or back. The F10
 * fields share the half float's exponent bias, so they widen by a shift.
 */
static void sgx_frame_f10(uint8_t *packed, uint8_t *half, unsigned pixels, bool to_half)
{
    for (unsigned n = 0; n < pixels; n++) {
        if (to_half) {
            const uint32_t word = ldl_le_p(packed + n * 4);
            static const uint16_t alpha[4] = { 0x0000, 0x3555, 0x3955, 0x3c00 };

            for (unsigned c = 0; c < 3; c++) {
                stw_le_p(half + n * 8 + c * 2, ((word >> (c * 10)) & 0x3ff) << 5);
            }
            stw_le_p(half + n * 8 + 6, alpha[word >> 30]);
        } else {
            /* Alpha rounds to thirds: positive halves order as their bits do. */
            const uint16_t a = lduw_le_p(half + n * 8 + 6);
            uint32_t word = (uint32_t)((a & 0x8000) || a > 0x7c00 ? 0 : a >= 0x3aab ? 3 :
                                       a >= 0x3800 ? 2 : a >= 0x3155 ? 1 : 0) << 30;

            for (unsigned c = 0; c < 3; c++) {
                word |= sgx_f10_from_half(lduw_le_p(half + n * 8 + c * 2)) << (c * 10);
            }
            stl_le_p(packed + n * 4, word);
        }
    }
}

/* Guest pixels to the renderer's red-first layout, or back: reversing an RGBA
 * F16 pixel's words is its own inverse. ABGR U8 bytes are already red first. */
static void sgx_frame_swizzle(uint8_t *data, unsigned pixels, uint32_t format)
{
    if (format != SGX_PBE_F16F16F16F16_RGBA) {
        return;
    }
    /* The four halves of each pixel in reverse order. */
    for (unsigned n = 0; n < pixels; n++) {
        uint64_t v = ldq_le_p(data + n * 8);

        v = (v >> 48) | (v << 48) | ((v >> 16) & 0xffff0000ull) |
            ((v << 16) & 0xffff00000000ull);
        stq_le_p(data + n * 8, v);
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
        if (!(write ? sgx_phys_write(pa, data, count, SGX_SLC_PIXEL) :
              sgx_phys_read(pa, data, count))) {
            return false;
        }
        offset += count;
        data += count;
        length -= count;
    }
    return true;
}

/*
 * A span of pixels [x0, x1) on each row [y0, y1) between the linear image data
 * and the framebuffer. A tiled surface
 * stores 32x32-pixel tiles one after another, row by row across the stride,
 * and each tile's pixels row by row (the layout Vita3K's
 * tiled_texture_to_linear_texture reads back), so a span is contiguous only
 * within one tile.
 */
static bool sgx_frame_span(const hwaddr *pages, unsigned origin, uint8_t *data,
                           unsigned width, unsigned bpp, bool tiled, unsigned y0,
                           unsigned y1, unsigned x0, unsigned x1, bool write)
{
    for (unsigned y = y0; y < y1; y++) {
        for (unsigned x = x0; x < x1;) {
            const unsigned end = tiled ? MIN(x1, (x | 31) + 1) : x1;
            const unsigned at = tiled ? ((y / 32) * (width / 32) + x / 32) * 1024 +
                                        (y % 32) * 32 + x % 32 : y * width + x;

            if (!sgx_frame_io(pages, origin, at * bpp, data + (y * width + x) * bpp,
                              (end - x) * bpp, write)) {
                return false;
            }
            x = end;
        }
    }
    return true;
}

/* A ZLS base register's address: an offset from BIF_ZLS_REQ_BASE (psp2-sgx-isp.c isp_zls). */
static uint32_t sgx_zls_address(Psp2Sgx *s, unsigned reg)
{
    return (s->regs[0x0cb0 / 4] & 0xfff00000) + (s->regs[reg / 4] & ~15u);
}

/*
 * A linear depth-stencil buffer's rows between zs and GPU virtual memory: each
 * row is ZLSEXTENT tiles of I24ZI8S words, of which the frame's width are used.
 */
static bool sgx_zls_rows(Psp2Sgx *s, uint32_t zls, uint32_t base, uint32_t *zs,
                         unsigned width, unsigned height, bool write)
{
    const uint32_t stride = (((zls >> 3) & 0xff) + 1) * 32 * 4;

    for (unsigned y = 0; y < height; y++) {
        uint8_t *row = (uint8_t *)(zs + (size_t)y * width);

        for (unsigned done = 0; done < width * 4;) {
            const uint32_t va = base + y * stride + done;
            const unsigned count = MIN(width * 4 - done, 4096 - (va & 4095));
            hwaddr pa;

            if (!sgx_xlate(s, va, &pa, write ? "ISP depth store" : "ISP depth load")) {
                return false;
            }
            if (write) {
                sgx_phys_write(pa, row + done, count, SGX_SLC_PIXEL);
            } else {
                sgx_phys_read(pa, row + done, count);
            }
            done += count;
        }
    }
    return true;
}

/* Diagnostic recording only: RGBA F16 or RG F32 guest pixels clamped to RGBA8. */
void sgx_frame_preview(const uint8_t *src, uint8_t *rgba, unsigned pixels, uint32_t format)
{
    if (format == SGX_PBE_U8_R) {
        for (unsigned n = 0; n < pixels; n++) {
            stl_le_p(rgba + n * 4, 0xff000000u | src[n] * 0x010101u);
        }
        return;
    }
    if (format == SGX_PBE_F32F32_GR || format == SGX_PBE_F32_R) {
        const unsigned floats = format == SGX_PBE_F32_R ? 1 : 2;

        for (unsigned n = 0; n < pixels; n++) {
            for (unsigned c = 0; c < 4; c++) {
                float value = 0;

                if (c < floats) {
                    memcpy(&value, src + (n * floats + c) * 4, sizeof(value));
                }
                rgba[n * 4 + c] = c == 3 ? 255 : isnan(value) ? 0 :
                                  lrint(MIN(MAX(value, 0.0f), 1.0f) * 255);
            }
        }
        return;
    }
    for (unsigned n = 0; n < pixels * 4; n++) {
        /* Words A, B, G, R become bytes R, G, B, A; ABGR words are R, G, B, A already. */
        uint16_t h = lduw_le_p(src + (format == SGX_PBE_F16F16F16F16_ABGR ? n :
                                      n / 4 * 4 + 3 - n % 4) * 2);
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
    SgxTaContext ta;            /* the TA's execution context while the ISP borrows it */
    uint32_t packet[6], scissor[4] = { 0 }, regions[SGX_NCORES], word = 0;
    g_autofree uint32_t *record = NULL;
    g_autofree uint32_t *block = NULL;
    SgxSceneLayout scene = { 0 };
    SgxScene *retained = NULL;
    uint32_t directory = (s->regs[SGX_BIF_BANK0 / 4] >> 12) & 15;
    uint32_t base = s->regs[0xcac / 4] & 0xfff00000, framebuffer, format, zls;
    unsigned zloads = 0, first_macrotile, macrotiles;
    float background;
    unsigned width, height, right, bpp, bytes, extent, origin, page_count;
    bool tiled;
    SgxRegionLayout l;
    g_autofree uint8_t *readback = NULL;
    g_autofree uint8_t *pixels = NULL;
    g_autofree uint8_t *converted = NULL;  /* the renderer's pixels, when they differ */
    uint8_t *host;
    g_autofree hwaddr *frame_pages = NULL;
    g_autofree uint32_t *zstore = NULL;
    g_autofree uint32_t *zload = NULL;
    Error *err = NULL;
    const char *failure = "entry state";

    if (sgx_isp_soft()) {
        sgx_isp_soft_tick(s);
        return;
    }
    if (s->isp_status != 1) {
        return;
    }
    s->isp_status = 2;
    if (!s->renderer || directory > 7 || !sgx_scenes_owned(s) || s->exec.pbe_pending) {
        /*
         * Leaving here keeps isp_status at 2, so every later kick is refused and
         * the GPU goes quiet with no completion. Say which condition did it: the
         * silence is otherwise indistinguishable from a render that never returns.
         */
        return;
    }
    ta = (SgxTaContext){
        .executing = true,
        .directory = s->regs[(directory ? SGX_BIF_DIR_LIST_BASE1 + (directory - 1) * 4 :
                              SGX_BIF_DIR_LIST_BASE0) / 4],
    };
    sgx_ta_context_swap(s, &ta);
    if (!sgx_pixel_event(s, 0, 0, false)) {
        failure = "first pixel event";
        goto done;
    }
    memcpy(packet, s->exec.pbe_words, sizeof(packet));
    /*
     * Source 0 low holds the format, the count and a zero output offset;
     * source 0 high the framebuffer address above the rotation; source 1 low
     * the line stride in two-pixel units, minus one; source 2 the inclusive
     * clip. Source 2's size nibbles only describe twiddled layouts. Tiles the
     * region layout leaves out are never emitted, so they bound the surface.
     */
    format = packet[0] & 0xf3fe0000;
    tiled = ((packet[0] >> 26) & 3) == 1;
    framebuffer = packet[1] & ~3u;
    width = ((packet[2] & 0x3fff) + 1) * 2;
    bpp = format == SGX_PBE_F16F16F16F16_RGBA || format == SGX_PBE_F16F16F16F16_ABGR ||
          format == SGX_PBE_F32F32_GR ? 8 : format == SGX_PBE_U8_R ? 1 : 4;
    /* This renderer takes a whole array, so no MACROTILE_SYNC target. */
    if (!sgx_isp_regions(s, &l, regions, &first_macrotile, &macrotiles) ||
        macrotiles != l.count * l.count) {
        failure = "region layout";
        goto done;
    }
    failure = "retained scene";
    retained = sgx_scene_rendered(s, &l, regions, ta.directory);
    if (!retained) {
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
    /* GAMMACORRECT on the one format that converts half floats to bytes. */
    if (format == SGX_PBE_U8U8U8U8_ABGR_F16 &&
        (s->exec.pbe_sideband & 0x3000) == SGX_PBESB_GAMMA) {
        sideband |= SGX_PBESB_GAMMA;
    }
    right = MIN(MIN((packet[5] & 0xfff) + 1, width), (l.xmax + 1) * tile);
    height = MIN(((packet[5] >> 12) & 0xfff) + 1, (l.ymax + 1) * tile);
    bytes = width * height * bpp;
    /* A tiled surface takes whole tiles. */
    extent = tiled ? width * ROUND_UP(height, 32) * bpp : bytes;
    origin = framebuffer & 4095;
    if ((format != SGX_PBE_U8U8U8U8_ABGR && format != SGX_PBE_F16F16F16F16_RGBA &&
         format != SGX_PBE_F16F16F16F16_ABGR && format != SGX_PBE_F32F32_GR &&
         format != SGX_PBE_U2F10F10F10_ABGR_F16 && format != SGX_PBE_F32_R &&
         format != SGX_PBE_U8U8U8U8_ABGR_F16 && format != SGX_PBE_U8_R) ||
        ((packet[0] >> 26) & 3) > 1 || (tiled && width % 32) ||
        ((packet[0] >> 8) & 0x1ff) != 32 * 32 / partitions || (packet[0] & 0xff) ||
        (packet[1] & 3) || (packet[2] & ~0x3fffu) || packet[3] ||
        (packet[4] & 0xffffff) || (packet[5] & 0xff000000) || width > 2048 ||
        (uint64_t)framebuffer + extent > (1ULL << 32) ||
        s->exec.pbe_sideband != sideband || s->exec.pbe_flags != 1) {
        failure = "PBE surface packet";
        goto done;
    }
    page_count = (origin + extent + 4095) / 4096;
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
    if (!sgx_frame_span(frame_pages, origin, pixels, width, bpp, tiled, 0, height, 0, width,
                        false)) {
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
    /*
     * The one load modelled mirrors the store below: FORCEZLOAD with ZLOADEN (and
     * SLOADEN, the stencil byte of the same words), no mask, ZLOADFORMAT I24ZI8S,
     * linear (LOADTILED clear), single-sampled, ZLSEXTENT covering the surface.
     * A game's lighting pass loads its scene depth this way (ZLSCTL 013660be).
     */
    if (zloads && (zls & 0x00e0d002) == 0x00204002 && samples == 1 &&
        (((zls >> 3) & 0xff) + 1) * 32 >= width) {
        zload = g_new(uint32_t, (size_t)width * height);
        if (!sgx_zls_rows(s, zls, sgx_zls_address(s, 0x0484), zload, width, height, false)) {
            failure = "depth load mapping";
            goto done;
        }
        zloads = 0;
    }
    if (zloads) {
        failure = "depth, stencil or mask load";
        goto done;
    }
    /* The control stream must still hold what the TA wrote for the retained draws. */
    record = g_new(uint32_t, retained->draw_count);
    block = g_new(uint32_t, retained->draw_count);
    scene.record = record;
    scene.block = block;
    failure = "control stream layout";
    if (!sgx_scene_layout(retained, &scene)) {
        goto done;
    }
    failure = "control stream page count";
    if (scene.pages != retained->page_count) {
        word = scene.pages;
        goto done;
    }
    failure = "control stream PIM";
    if (!sgx_vread(s, base + retained->pages[0] * 4096 + sgx_scene_control(retained), 4, &word,
                   "ISP PIM") || word != 0x80000000) {
        goto done;
    }
    failure = "control stream terminate";
    if (!sgx_vread(s, base + sgx_scene_address(retained->pages, scene.terminate), 4, &word,
                   "ISP terminate") || word != 0xc0000000) {
        goto done;
    }
    failure = "control stream link";
    for (unsigned n = 0; n < scene.links; n++) {
        if (!sgx_vread(s, base + sgx_scene_address(retained->pages, scene.link[n]), 4, &word,
                       "ISP stream link") ||
            word != retained->pages[scene.link_page[n]] * 4096) {
            goto done;
        }
    }
    failure = "control stream block";
    for (unsigned draw = 0; draw < retained->draw_count; draw++) {
        const uint32_t pb = base + sgx_scene_address(retained->pages, block[draw]);
        const uint32_t vertices = sgx_scene_address(retained->pages, record[draw]) +
                                  sgx_scene_format(retained, draw);
        uint32_t list[2];

        if (!sgx_vread(s, pb, 4, &list[0], "ISP PB0") ||
            !sgx_vread(s, pb + 4, 4, &list[1], "ISP PB1") ||
            list[0] != 0x4688ffff || list[1] != (0x0c000000 | (vertices >> 2))) {
            goto done;
        }
    }
    host = pixels;
    if (format == SGX_PBE_U2F10F10F10_ABGR_F16) {
        converted = g_malloc((size_t)width * height * 8);
        sgx_frame_f10(pixels, converted, width * height, true);
        host = converted;
    } else if (format == SGX_PBE_U8U8U8U8_ABGR_F16) {
        converted = g_malloc((size_t)width * height * 8);
        sgx_frame_u8(pixels, converted, width * height, true, sideband & SGX_PBESB_GAMMA);
        host = converted;
    } else if (format == SGX_PBE_U8_R) {
        converted = g_malloc((size_t)width * height * 4);
        sgx_frame_r8(pixels, converted, width * height, true);
        host = converted;
    }
    /* No guest pixels are published unless every retained draw succeeds. */
    if (!psp2_sgx_vulkan_begin(s->renderer, host, width, height,
                               sgx_frame_target(format, bpp, converted),
                               background, samples, &err)) {
        failure = "host raster frame";
        goto done;
    }
    /*
     * The one depth store modelled: FORCEZSTORE with ZSTOREEN, ZSTOREFORMAT
     * I24ZI8S and a linear layout (STORETILED clear), single-sampled, whose
     * ZLSEXTENT (the last tile column) covers the surface. A game stores its
     * 768x384 scene depth this way (ZLSCTL 013660bc) and samples it back as an
     * X8U24 texture. Other stores are still dropped.
     */
    if ((zls & 0x07050004) == 0x01040004 && samples == 1 &&
        (((zls >> 3) & 0xff) + 1) * 32 >= width) {
        zstore = g_new(uint32_t, (size_t)width * height);
        psp2_sgx_vulkan_depth_readback(s->renderer, zstore);
    }
    if (zload) {
        psp2_sgx_vulkan_depth_load(s->renderer, zload);
    }
    scissor[2] = right;
    scissor[3] = height;
    for (unsigned draw = 0; draw < retained->draw_count; draw++) {
        sgx_isp_service(s, &ta);
        if (!sgx_raster_draw(s, retained, draw,
                             base + sgx_scene_address(retained->pages, record[draw]),
                             scissor, sgx_frame_target(format, bpp, converted))) {
            failure = "host raster draw";
            goto done;
        }
    }
    SgxTilePass pass = {
        .s = s, .l = &l, .regions = regions, .retained = retained, .sideband = sideband,
    };

    memcpy(pass.packet, packet, sizeof(pass.packet));
    /* Paired with "render finished": between them the render is on the host GPU. */
    sgx_texture_memo_clear(s);
    if (!sgx_isp_render(s, host, &ta, sgx_tile_pass_progress, &pass, &err)) {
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
    if (converted && format == SGX_PBE_U8_R) {
        sgx_frame_r8(pixels, converted, width * height, false);
    } else if (converted && format == SGX_PBE_U8U8U8U8_ABGR_F16) {
        sgx_frame_u8(pixels, converted, width * height, false, sideband & SGX_PBESB_GAMMA);
    } else if (converted) {
        sgx_frame_f10(pixels, converted, width * height, false);
    }
    /* ZSTORE_BASE is a GPU virtual address. */
    if (zstore && !sgx_zls_rows(s, zls, sgx_zls_address(s, 0x0488), zstore, width, height,
                                true)) {
        failure = "depth store mapping";
        goto done;
    }
    sgx_frame_swizzle(pixels, width * height, format);
    /* The tasks above validated each tile; committing its rows is all that needs pixels. */
    for (unsigned ty = 0; ty <= l.ymax; ty++) {
        for (unsigned tx = 0; tx <= l.xmax; tx++) {
            for (unsigned partition = 0; partition < 4; partition++) {
                for (unsigned y = ty * tile + partition * (tile / partitions);
                     y < MIN(height, ty * tile + (partition + 1) * (tile / partitions)); y++) {
                    unsigned left = tx * tile, end = MIN(right, left + tile);

                    if (left < end &&
                        !sgx_frame_span(frame_pages, origin, pixels, width, bpp, tiled,
                                        y, y + 1, left, end, true)) {
                        failure = "framebuffer write";
                        goto done;
                    }
                }
            }
        }
    }
    if (!sgx_pixel_event(s, l.xmax, l.ymax, true) || s->exec.pbe_words[0] ||
        s->exec.pbe_flags != 1) {
        failure = "end-of-render event";
        goto done;
    }
    s->exec.pbe_pending = 0;
    if (!sgx_frame_span(frame_pages, origin, readback, width, bpp, tiled, 0, height, 0, width,
                        false) ||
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
        g_autofree char *stem = sgx_target_dump_stem(framebuffer, width, height);

        while (t < used && targets[t].address != framebuffer) {
            t++;
        }
        if (t == used && used < ARRAY_SIZE(targets)) {
            targets[used++].address = framebuffer;
        }
        if (t < ARRAY_SIZE(targets) && stem &&
            (!(targets[t].renders++ % 64) || PSP2_ENV_SET("PSP2_SGX_TARGETDUMP_FIRST"))) {
            g_autofree char *name = g_strdup_printf("%s.ppm", stem);
            g_autofree char *alpha_name = g_strdup_printf("%s-a.pgm", stem);
            g_autofree uint8_t *rgba = NULL;
            const uint8_t *src = pixels;
            GString *ppm = g_string_new(NULL);
            GString *pgm = g_string_new(NULL);
            unsigned amin = 255, amax = 0;
            /* Colour under a dead alpha and a target nothing drew into look alike. */
            unsigned cmin = 255, cmax = 0, covered = 0;

            /* A float target is clamped to RGBA8 the way the frame recording does it. */
            if (bpp != 4 || format == SGX_PBE_F32_R) {
                rgba = g_malloc((size_t)width * height * 4);
                sgx_frame_preview(pixels, rgba, width * height, format);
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

        if (bpp != 4 || format == SGX_PBE_F32_R) {
            preview = g_malloc(width * height * 4);
            sgx_frame_preview(readback, preview, width * height, format);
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
    if (!failure && sgx_scene_reclaim(s, retained, &failure)) {
        /* Memory-free and pixel-end-render are now results of completed work.
         * The firmware's event handler performs its own fence/host notification. */
        sgx_event_render_end(s);
        sgx_queue_pds(s, s->regs[(SGX_CORE_BANK(0) + SGX_OTHER_PDS_EXEC) / 4] & ~15u,
                      s->regs[(SGX_CORE_BANK(0) + SGX_OTHER_PDS_DATA) / 4] & 31,
                      0xc, 0, 1, sgx_event_sideband(s, SGX_CORE_BANK(0)));
        sgx_update_irq(s);
        s->isp_status = 0;
    }
done:
    if (err) {
        error_report_err(err);
    }
    sgx_ta_context_swap(s, &ta);
}
