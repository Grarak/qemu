/*
 * PlayStation Vita ("psp2") machine: the SGX543MP4+ GPU, as far as its firmware needs it
 *
 * The SGX microkernel is Sony-shipped firmware: gpuinit_es4.skprx uploads two USSE programs and
 * the event PDS programs that start them, so it runs here as shipped. A host kick raises an
 * event, the event PDS program in EVENT_OTHER_PDS_EXEC runs and starts USSE tasks, the USSE
 * interpreter executes them, and USSE code reaches memory through the SGX MMU and the SGX
 * registers through ldr/str. The TA's input is assembled in psp2-sgx-pds.c and its scenes kept in
 * psp2-sgx-scene.c; the 3D renders them in software (psp2-sgx-isp.c, pixel tasks on the USSE
 * interpreter) or on the host's GPU (psp2-sgx-raster.c, psp2-sgx-vulkan.c). The system-level
 * cache is psp2-sgx-slc.c.
 *
 * The data-processing instructions draw on Vita3K's USSE translator and the firmware's
 * own use. What had to be assumed is marked.
 *
 * Register space, 0x20000 at 0xE8400000: bank 0 (0x0000), the MP master (0x4000) and the cores
 * (0x8000 + core * 0x4000). A register that has no side effect below stores what is written.
 *
 * PSP2_SGX_TRACE=1 prints task, memory, register and periodic runnable-thread state.
 * Level 2 additionally prints each PDS and USSE instruction.
 * PSP2_SGX_STATE_TRACE=1 prints only one compact state sample per guest second.
 * PSP2_SGX_REGTRACE=1 prints every register write alone ("SGXREG ns=.. host|usse off = val").
 * PSP2_SGX_EVENTLOG=1 prints one line per microkernel event (host kick, queued and run PDS
 * events, TA start, tick and finish, ISP kick, render finished) stamped with guest time.
 * PSP2_SGX_SLICE=N overrides the USSE instructions a tick may run, for experiments.
 * PSP2_SGX_ISP_THREADS=N (1 to 16, 8 by default) sets the host threads the software ISP renders
 * a render's tiles on (psp2-sgx-isp.c); the pixels are the same for any N.
 * PSP2_SGX_TA_IN_RENDER=1 lets the TA advance while a render is in flight. It is off by
 * default: with it on the firmware's own core dump reports the GPU halted, so the two
 * pipelines are not independent in the way that change assumed.
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/log.h"
#include "qemu/lockable.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "qemu/sockets.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qemu/main-loop.h"
#include "qemu/rcu.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/cpu.h"
#include "exec/cpu-interrupt.h"
#include "psp2.h"
#include "system/iothread.h"

#include "psp2-sgx-internal.h"
#include "psp2-sgx-tex.h"
#include "psp2-sgx-reset.h"

/*
 * The tick and event timers only flag work for the worker. On the main loop the
 * 100 us tick alone woke it ten thousand times a second, each time retaking the
 * BQL the vCPUs contend for, so the timers expire on a thread of their own.
 */
static IOThread *sgx_timers;

void sgx_schedule(Psp2Sgx *s)
{
    if (!timer_pending(s->timer)) {
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SGX_TICK_NS);
    }
}

/* ------------------------------------------------------------------ *
 * Memory through the SGX MMU
 * ------------------------------------------------------------------ */

/*
 * The guest RAM pages the SGX reaches, by host address, so that reading a word costs
 * no flat view lookup. A memory map change bumps the generation, which forgets them.
 * Each host thread keeps its own, the device's worker and the software ISP's tile
 * workers alike; the generation changes under the BQL.
 *
 * Only RAM is modelled. Dispatch to a device would take the BQL while the device lock
 * is held, and nothing the firmware maps for the GPU is known to be anything but RAM.
 */
#define SGX_RAM_PAGE_SIZE 0x1000
#define SGX_RAM_PAGES 256

typedef struct SgxRamPage {
    hwaddr page;                /* guest physical page address, 1 when empty */
    uint8_t *host;
    bool writable;
} SgxRamPage;

static __thread SgxRamPage sgx_ram_pages[SGX_RAM_PAGES];
static __thread unsigned sgx_ram_cached = UINT_MAX;
static unsigned sgx_ram_generation;

static void sgx_ram_forget(MemoryListener *listener)
{
    qatomic_inc(&sgx_ram_generation);
}

static MemoryListener sgx_ram_listener = {
    .name = "psp2-sgx-ram",
    .commit = sgx_ram_forget,
    .priority = MEMORY_LISTENER_PRIORITY_MIN,
};

/* The page holding pa, or NULL unless the whole page is RAM. */
static SgxRamPage *sgx_ram_page(hwaddr pa)
{
    const unsigned generation = qatomic_read(&sgx_ram_generation);
    hwaddr page = pa & ~(hwaddr)(SGX_RAM_PAGE_SIZE - 1), xlat, len = SGX_RAM_PAGE_SIZE;
    SgxRamPage *entry = &sgx_ram_pages[(page / SGX_RAM_PAGE_SIZE) % SGX_RAM_PAGES];
    MemoryRegion *mr;

    if (generation != sgx_ram_cached) {
        for (unsigned n = 0; n < SGX_RAM_PAGES; n++) {
            sgx_ram_pages[n].page = 1;
        }
        sgx_ram_cached = generation;
    }
    if (entry->page == page) {
        return entry;
    }
    RCU_READ_LOCK_GUARD();
    mr = address_space_translate(&address_space_memory, page, &xlat, &len, false,
                                 MEMTXATTRS_UNSPECIFIED);
    if (len < SGX_RAM_PAGE_SIZE || !memory_access_is_direct(mr, false, MEMTXATTRS_UNSPECIFIED)) {
        return NULL;
    }
    entry->page = page;
    entry->host = qemu_map_ram_ptr(mr->ram_block, xlat);
    entry->writable = memory_access_is_direct(mr, true, MEMTXATTRS_UNSPECIFIED);
    return entry;
}

/* The one SGX, whose system-level cache every GPU memory access goes through. */
static Psp2Sgx *sgx_device;

__thread SgxExec *sgx_exec_current;

/*
 * Reads into out, or writes in by data master dm when out is NULL. A read sees the SLC's dirty
 * bytes over memory; a write lands in the SLC unless sgx-slc is off.
 */
static bool sgx_phys_access(hwaddr pa, uint8_t *out, const uint8_t *in, unsigned length,
                            unsigned dm)
{
    const hwaddr start = pa;
    uint8_t *const data = out;
    const unsigned total = length;

    while (length) {
        const unsigned offset = pa & (SGX_RAM_PAGE_SIZE - 1);
        const unsigned count = MIN(length, SGX_RAM_PAGE_SIZE - offset);
        SgxRamPage *page = sgx_ram_page(pa);

        if (!page || (!out && !page->writable)) {
            warn_report_once("psp2.sgx: GPU %s at physical address 0x%" HWADDR_PRIx
                             ", which is not RAM, is not modelled", out ? "read" : "write", pa);
            if (out) {
                memset(out, 0, length);
            }
            return false;
        }
        if (out) {
            memcpy(out, page->host + offset, count);
            out += count;
        } else if (sgx_slc_enabled() && !(dm & SGX_SLC_BYPASS)) {
            sgx_slc_write(sgx_device, pa, in, count, dm);
            in += count;
        } else {
            /* RAM: the write marks the page dirty and invalidates translated code, BQL-free. */
            address_space_write(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, in, count);
            in += count;
        }
        pa += count;
        length -= count;
    }
    if (data && !sgx_slc_clean(sgx_device, start, total)) {
        sgx_slc_read(sgx_device, start, data, total);
    }
    return true;
}

bool sgx_phys_read(hwaddr pa, uint8_t *data, unsigned length)
{
    return sgx_phys_access(pa, data, NULL, length, 0);
}

bool sgx_phys_write(hwaddr pa, const uint8_t *data, unsigned length, unsigned dm)
{
    return sgx_phys_access(pa, NULL, data, length, dm);
}

void sgx_phys_write_many(const SgxWrite *w, unsigned n, unsigned dm)
{
    if (sgx_slc_enabled() && !(dm & SGX_SLC_BYPASS)) {
        bool ram = true;

        for (unsigned i = 0; i < n && ram; i++) {
            const SgxRamPage *page = sgx_ram_page(w[i].pa);

            ram = page && page->writable;
        }
        if (ram) {
            sgx_slc_write_many(sgx_device, w, n, dm);
            return;
        }
    }
    /* Straight to memory, or a run outside RAM, which sgx_phys_write reports. */
    for (unsigned i = 0; i < n; i++) {
        sgx_phys_write(w[i].pa, w[i].data, w[i].length, dm);
    }
}

static uint32_t sgx_phys_ldl(hwaddr pa)
{
    const unsigned offset = pa & (SGX_RAM_PAGE_SIZE - 1);
    SgxRamPage *page = offset <= SGX_RAM_PAGE_SIZE - 4 ? sgx_ram_page(pa) : NULL;
    uint8_t buf[4];

    if (page && sgx_slc_clean(sgx_device, pa, 4)) {
        return ldl_le_p(page->host + offset);
    }
    sgx_phys_read(pa, buf, 4);
    return ldl_le_p(buf);
}

/* An 8-byte-aligned 64-bit little-endian word, as two sgx_phys_ldl() would read it. */
static uint64_t sgx_phys_ldq(hwaddr pa)
{
    const unsigned offset = pa & (SGX_RAM_PAGE_SIZE - 1);
    SgxRamPage *page = offset <= SGX_RAM_PAGE_SIZE - 8 ? sgx_ram_page(pa) : NULL;
    uint8_t buf[8];

    if (page && sgx_slc_clean(sgx_device, pa, 8)) {
        return ldq_le_p(page->host + offset);
    }
    sgx_phys_read(pa, buf, 8);
    return ldq_le_p(buf);
}

/*
 * A 32-bit device virtual address through the directory the EDM requestor uses: BIF_BANK0's
 * INDEX_EDM (bits 0..3) picks BIF_DIR_LIST_BASE0..7. SGX543 supports variable data-page sizes;
 * the PDE page-size field shrinks the PTE index and expands the page offset.
 */
bool sgx_xlate(Psp2Sgx *s, uint32_t va, hwaddr *pa, const char *what)
{
    uint32_t pte;

    return sgx_xlate_pte(s, va, pa, &pte, what);
}

/* The texture unit's decoded textures (psp2-sgx-tex.h), by their four state words. */
static void sgx_tex_free(gpointer p)
{
    SgxTexture *t = p;

    g_free(t->texels);
    g_free(t);
}

static guint sgx_tex_hash(gconstpointer key)
{
    const uint32_t *w = key;

    return w[0] * 0x9e3779b1u ^ w[1] * 0x85ebca77u ^ w[2] * 0xc2b2ae3du ^ w[3];
}

static gboolean sgx_tex_equal(gconstpointer a, gconstpointer b)
{
    return !memcmp(a, b, 4 * sizeof(uint32_t));
}

void sgx_tex_invalidate(Psp2Sgx *s)
{
    if (s->tex_table) {
        g_hash_table_remove_all(s->tex_table);
    }
}

static GHashTable *sgx_tex_table_new(void)
{
    return g_hash_table_new_full(sgx_tex_hash, sgx_tex_equal, NULL, sgx_tex_free);
}

void sgx_tex_shared_init(SgxTexShared *shared)
{
    qemu_mutex_init(&shared->lock);
    shared->table = sgx_tex_table_new();
}

void sgx_tex_shared_destroy(SgxTexShared *shared)
{
    g_hash_table_destroy(shared->table);
    qemu_mutex_destroy(&shared->lock);
}

void sgx_exec_textures(SgxExec *e, SgxTexShared *shared)
{
    if (!e->texture_front) {
        e->texture_front = g_hash_table_new(sgx_tex_hash, sgx_tex_equal);
    }
    g_hash_table_remove_all(e->texture_front);
    e->texture_last = NULL;
    e->textures = shared;
}

/* The texture in a table, decoded and added to it when it is not there yet. */
static SgxTexture *sgx_tex_find(Psp2Sgx *s, GHashTable *table, const uint32_t words[4],
                                Error **errp)
{
    SgxTexture *t = g_hash_table_lookup(table, words);
    uint64_t content;

    if (t) {
        return t;
    }
    t = g_new0(SgxTexture, 1);
    memcpy(t->words, words, sizeof(t->words));
    t->texels = sgx_texture_load(s, words, &t->layout, &content, errp);
    if (!t->texels) {
        g_free(t);
        return NULL;
    }
    if (t->layout.levels > SGX_TEX_MAX_LEVELS) {
        error_setg(errp, "texture of %u levels", t->layout.levels);
        sgx_tex_free(t);
        return NULL;
    }
    sgx_tex_setup(t);
    g_hash_table_insert(table, t->words, t);
    return t;
}

/*
 * A tile worker looks in the textures it has used before without a lock, then in the ones
 * the render's workers share, which it decodes into when no worker has yet.
 */
SgxTexture *sgx_tex_get(Psp2Sgx *s, const uint32_t words[4], Error **errp)
{
    SgxExec *e = sgx_exec(s);
    SgxTexture *t;

    if (!e->textures) {
        if (!s->tex_table) {
            s->tex_table = sgx_tex_table_new();
        }
        return sgx_tex_find(s, s->tex_table, words, errp);
    }
    if (e->texture_last && !memcmp(e->texture_last->words, words, 4 * sizeof(uint32_t))) {
        return e->texture_last;
    }
    t = g_hash_table_lookup(e->texture_front, words);
    if (t) {
        e->texture_last = t;
        return t;
    }
    WITH_QEMU_LOCK_GUARD(&e->textures->lock) {
        t = sgx_tex_find(s, e->textures->table, words, errp);
    }
    if (t) {
        g_hash_table_insert(e->texture_front, t->words, t);
        e->texture_last = t;
    }
    return t;
}

void sgx_isp_tlb_flush(Psp2Sgx *s)
{
    SgxExec *e = sgx_exec(s);

    memset(e->isp_tlb, 0, sizeof(e->isp_tlb));
}

bool sgx_xlate_pte(Psp2Sgx *s, uint32_t va, hwaddr *pa, uint32_t *pte_out, const char *what)
{
    SgxExec *e = sgx_exec(s);
    uint32_t idx = s->regs[SGX_BIF_BANK0 / 4] & 0xf;
    uint32_t dir, pde, pte, page_shift, pt_entries, pt_index;
    hwaddr pde_pa, pte_pa;
    SgxIspTlb *tlb = NULL;

    if (e->isp_executing) {
        tlb = &e->isp_tlb[(va >> 12) % ARRAY_SIZE(e->isp_tlb)];
        if (tlb->page == (va >> 12) + 1) {
            *pa = tlb->pa | (va & 4095);
            *pte_out = tlb->pte;
            return true;
        }
        dir = e->isp_directory;
    } else if (e->ta_executing) {
        dir = s->ta_directory;
    } else {
        if (e->ptla_executing) {
            idx = (s->regs[SGX_BIF_BANK0 / 4] >> 16) & 0xf;
        }
        if (idx > 7) {
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: %s: invalid EDM directory index %u\n",
                          what, idx);
            return false;
        }
        dir = idx ? s->regs[(SGX_BIF_DIR_LIST_BASE1 + (idx - 1) * 4) / 4]
                  : s->regs[SGX_BIF_DIR_LIST_BASE0 / 4];
    }
    pde_pa = (dir & 0xfffff000) + (va >> 22) * 4;
    pde = sgx_phys_ldl(pde_pa);

    if (!(pde & 1) || (pde & 0xe) > 0xa || ((pde & 0xe) & 1)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.sgx: %s: MMU fault va=0x%08x pde=0x%08x pde-pa=0x%" HWADDR_PRIx
                      " dir=0x%08x edm=%u bank=0x%08x ta=%u\n",
                      what, va, pde, pde_pa, dir, idx,
                      s->regs[SGX_BIF_BANK0 / 4], e->ta_executing);
        return false;
    }
    page_shift = 12 + ((pde & 0xe) >> 1) * 2;
    pt_entries = 1u << (22 - page_shift);
    pt_index = (va >> page_shift) & (pt_entries - 1);
    pte_pa = (pde & 0xfffff000) + pt_index * 4;
    pte = sgx_phys_ldl(pte_pa);
    if (!(pte & 1)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.sgx: %s: MMU fault va=0x%08x pte=0x%08x pte-pa=0x%" HWADDR_PRIx
                      " pde=0x%08x pde-pa=0x%" HWADDR_PRIx " dir=0x%08x edm=%u bank=0x%08x ta=%u\n",
                      what, va, pte, pte_pa, pde, pde_pa, dir, idx,
                      s->regs[SGX_BIF_BANK0 / 4], e->ta_executing);
        return false;
    }
    *pa = (pte & 0xfffff000) | (va & ((1u << page_shift) - 1));
    *pte_out = pte;
    if (tlb) {
        const unsigned generation = qatomic_read(&sgx_ram_generation);
        const SgxRamPage *ram = sgx_ram_page(*pa);

        *tlb = (SgxIspTlb){ (va >> 12) + 1, pte, *pa & ~(hwaddr)4095, ram ? ram->host : NULL,
                            generation };
    }
    return true;
}

/*
 * A tile worker's read of n bytes in a page its TLB holds, RAM the SLC holds nothing of:
 * straight from the host page, as sgx_phys_ldl would read them. NULL otherwise.
 */
static const uint8_t *sgx_isp_direct(Psp2Sgx *s, uint32_t va, unsigned n)
{
    const SgxExec *e = sgx_exec(s);
    const SgxIspTlb *tlb;

    if (!e->isp_executing) {
        return NULL;
    }
    tlb = &e->isp_tlb[(va >> 12) % ARRAY_SIZE(e->isp_tlb)];
    if (tlb->page != (va >> 12) + 1 || !tlb->host || (va & 4095) > 4096 - n ||
        tlb->generation != qatomic_read(&sgx_ram_generation) ||
        !sgx_slc_clean(s, tlb->pa, 4096)) {
        return NULL;
    }
    return tlb->host + (va & 4095);
}

/*
 * MASTER_SLC_CTRL_BYPASS: ALL, DM_VERTEX/PIXEL/EVENT (bits 1..3), BYP_CC (bit 26)
 * and BYP_CC_N (bit 27) are modelled; the requestor and core bits are not. BYP_CC is taken to
 * send a page whose PTE has CACHECONSISTENT (bit 3) past the SLC, and BYP_CC_N every
 * other page. Inferred, not measured: Sony's SGXStart sets BYP_CC alone, its microkernel maps
 * every page it writes with PTE flags 0x9 or 0x19 (its code 0x5), and gpuinit waits for
 * microkernel stores it never flushes; through the SLC, the Vita OS stops in SceGpuEs4Init.
 * On the DevKit, stores to pages whose PTEs are VALID alone sat in the SLC.
 */
unsigned sgx_slc_route(Psp2Sgx *s, uint32_t pte, unsigned dm)
{
    const uint32_t bypass = qatomic_read(&s->regs[SGX_MASTER_SLC_CTRL_BYPASS / 4]);
    const bool cc = pte & 0x8;

    if ((bypass & 1) || (bypass & dm << 1 & 0xe) ||
        (cc && (bypass & 0x04000000)) || (!cc && (bypass & 0x08000000))) {
        return dm | SGX_SLC_BYPASS;
    }
    return dm;
}

bool sgx_vread(Psp2Sgx *s, uint32_t va, unsigned n, uint32_t *val, const char *what)
{
    const uint8_t *direct = n == 4 ? sgx_isp_direct(s, va, 4) : NULL;
    uint8_t buf[4] = { 0 };
    hwaddr pa;

    if (direct) {
        *val = ldl_le_p(direct);
        return true;
    }
    /*
     * DOUTD reads from any byte address (DevKit),
     * so a word may cross into the next GPU page, which maps elsewhere: translate each byte.
     */
    if ((va & 4095) > 4096 - n) {
        for (unsigned i = 0; i < n; i++) {
            if (!sgx_xlate(s, va + i, &pa, what)) {
                return false;
            }
            sgx_phys_read(pa, &buf[i], 1);
        }
        *val = ldl_le_p(buf);
        return true;
    }
    if (!sgx_xlate(s, va, &pa, what)) {
        return false;
    }
    if (n == 4) {
        *val = sgx_phys_ldl(pa);
        return true;
    }
    sgx_phys_read(pa, buf, n);
    *val = ldl_le_p(buf);
    return true;
}

/* A USSE instruction: eight bytes at an eight-byte-aligned address, one page. */
bool sgx_vread_insn(Psp2Sgx *s, uint32_t va, uint64_t *insn)
{
    const uint8_t *direct = sgx_isp_direct(s, va, 8);
    hwaddr pa;

    if (direct) {
        *insn = ldq_le_p(direct);
        return true;
    }
    if (!sgx_xlate(s, va, &pa, "USSE fetch")) {
        return false;
    }
    *insn = sgx_phys_ldq(pa);
    return true;
}

bool sgx_vread_bytes(Psp2Sgx *s, uint32_t va, void *out, unsigned bytes, const char *what)
{
    uint8_t *data = out;

    if ((uint64_t)va + bytes > 1ULL << 32) {
        return false;
    }
    while (bytes) {
        const unsigned count = MIN(bytes, 4096 - (va & 4095));
        hwaddr pa;

        if (!sgx_xlate(s, va, &pa, what)) {
            return false;
        }
        sgx_phys_read(pa, data, count);
        va += count;
        data += count;
        bytes -= count;
    }
    return true;
}

bool sgx_vread_words(Psp2Sgx *s, uint32_t va, uint32_t *out, unsigned words, const char *what)
{
    if (!sgx_vread_bytes(s, va, out, words * 4, what)) {
        return false;
    }
    for (unsigned n = 0; n < words; n++) {
        le32_to_cpus(&out[n]);
    }
    return true;
}

bool sgx_vwrite(Psp2Sgx *s, uint32_t va, unsigned n, uint32_t val, unsigned dm,
                const char *what)
{
    uint8_t buf[4];
    uint32_t pte;
    hwaddr pa;

    if (!sgx_xlate_pte(s, va, &pa, &pte, what)) {
        return false;
    }
    stl_le_p(buf, val);
    sgx_phys_write(pa, buf, n, sgx_slc_route(s, pte, dm));
    return true;
}

/* The SLC data master of a USSE task's data master (SGX_PDSSB3_DM_*). */
static unsigned sgx_thread_slc_dm(Psp2Sgx *s, const SgxThread *t)
{
    const SgxExec *e = sgx_exec(s);

    switch (e->thread_dm[t - e->thread]) {
    case SGX_PDSSB3_DM_VERTEX:
        return SGX_SLC_VERTEX;
    case SGX_PDSSB3_DM_PIXEL:
        return SGX_SLC_PIXEL;
    default:
        return SGX_SLC_EVENT;
    }
}

bool sgx_vstore(Psp2Sgx *s, SgxThread *t, uint32_t va, unsigned n, uint32_t val)
{
    const unsigned dm = sgx_thread_slc_dm(s, t);
    const SgxExec *e = sgx_exec(s);
    SgxRamPage *page;
    uint8_t buf[4];
    uint32_t pte;
    hwaddr pa;

    if (!sgx_xlate_pte(s, va, &pa, &pte, "store")) {
        return false;
    }
    /*
     * EMU_MEM_WRITE counts the core's USSE stores: 0x11 for a program's 16 stores and a
     * marker, 0x50 for four programs' 80 (DevKit). Stores of the software ISP's tile workers, and memory
     * writes of other requestors, which the DevKit has not separated, are not counted.
     */
    if (!e->worker && t >= e->thread && t < e->thread + SGX_MAX_THREADS &&
        e->thread_core[t - e->thread] && e->thread_core[t - e->thread] <= SGX_NCORES) {
        qatomic_inc(&s->regs[(SGX_CORE_BANK(e->thread_core[t - e->thread] - 1) +
                              SGX_EMU_MEM_WRITE) / 4]);
    }
    page = (pa & (SGX_RAM_PAGE_SIZE - 1)) <= SGX_RAM_PAGE_SIZE - n ? sgx_ram_page(pa) : NULL;
    if (!sgx_slc_enabled() || !page || !page->writable ||
        (sgx_slc_route(s, pte, dm) & SGX_SLC_BYPASS)) {
        /* as a plain write, which also reports a store that does not reach RAM */
        stl_le_p(buf, val);
        sgx_phys_write(pa, buf, n, sgx_slc_route(s, pte, dm));
        return true;
    }
    sgx_slc_store(s, t, dm, pa, val, n);
    return true;
}

/* ------------------------------------------------------------------ *
 * Registers and events
 * ------------------------------------------------------------------ */

void sgx_queue_pds(Psp2Sgx *s, uint32_t exec, uint32_t units, uint32_t ir0,
                   uint32_t ir1, unsigned core, uint32_t sideband)
{
    unsigned slot;

    if (s->pds_count == SGX_MAX_PDS) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: PDS queue full, task at 0x%08x dropped\n", exec);
        return;
    }
    slot = (s->pds_head + s->pds_count++) % SGX_MAX_PDS;
    s->pds_exec[slot] = exec;
    s->pds_units[slot] = units;
    s->pds_ir0[slot] = ir0;
    s->pds_ir1[slot] = ir1;
    s->pds_monitor[slot] = 0;
    s->pds_core[slot] = core;
    s->pds_sideband[slot] = sideband;
    sgx_service_refresh(s);
    sgx_schedule(s);
}

/*
 * The PDS sideband of an event program's task, from EVENT_OTHER_PDS_INFO. gpuinit writes
 * 0x12001 to bank 0 and core 0 (SD, attribute size 9, USE_PIPELINE_0, not
 * MULTIPLE), so event tasks run on pipe 0. That the info word's SD is the task's sequential
 * dependency is inferred.
 * What USE_PIPELINE_TOGGLE and MULTIPLE change is not established.
 */
uint32_t sgx_event_sideband(Psp2Sgx *s, uint32_t bank)
{
    uint32_t info = s->regs[(bank + SGX_OTHER_PDS_INFO) / 4];

    if (info & (SGX_OTHER_PDS_INFO_TOGGLE | SGX_OTHER_PDS_INFO_MULTIPLE)) {
        qemu_log_mask(LOG_UNIMP, "psp2.sgx: EVENT_OTHER_PDS_INFO 0x%08x\n", info);
    }
    return SGX_PDSSB3_DM_EVENT | (info & SGX_OTHER_PDS_INFO_SD ? SGX_PDSSB3_SEQ_DEPENDENCY : 0);
}

/*
 * A host kick runs the event program of the core it is written to. Which input bits it presents
 * is not established: the first kick (EVENT_KICK2, once, from gpu_es4's SGX start)
 * runs a boot program that ignores them; EVENT_KICK, after every kernel CCB command, is given
 * SWEVENT, which core 0's dispatcher sends to the microkernel's general handler. On the DevKit
 * a core-0 KICK2 presented IR0 = 0x10000 and IR1 = 0, and a KICK
 * IR0 = 0 and IR1 = 0x40.
 */
static void sgx_kick(Psp2Sgx *s, unsigned core, uint32_t ir0, uint32_t ir1)
{
    unsigned bank = SGX_CORE_BANK(core);

    sgx_queue_pds(s, s->regs[(bank + SGX_OTHER_PDS_EXEC) / 4] & ~0xfu,
                  s->regs[(bank + SGX_OTHER_PDS_DATA) / 4] & 0x1f,
                  ir0, ir1, core + 1, sgx_event_sideband(s, bank));
}

static const uint16_t sgx_service_event_reg[4] = {
    SGX_USE0_SERV_EVENT, SGX_USE1_SERV_EVENT,
    SGX_USE2_SERV_EVENT, SGX_USE3_SERV_EVENT,
};

static const uint16_t sgx_service_pixel_reg[4] = {
    SGX_USE0_SERV_PIXEL, SGX_USE1_SERV_PIXEL,
    SGX_USE2_SERV_PIXEL, SGX_USE3_SERV_PIXEL,
};

static const uint16_t sgx_service_vertex_reg[4] = {
    SGX_USE0_SERV_VERTEX, SGX_USE1_SERV_VERTEX,
    SGX_USE2_SERV_VERTEX, SGX_USE3_SERV_VERTEX,
};

static const uint16_t sgx_dm_slot_reg[4] = {
    SGX_USE0_DM_SLOT, SGX_USE1_DM_SLOT,
    SGX_USE2_DM_SLOT, SGX_USE3_DM_SLOT,
};

/*
 * USE<n>_DM_SLOT holds two bits for each of pipe n's 16 thread slots. The microkernel's data
 * master drain (A 0x0d4f-0x0d84) waits until every slot of USE1..3 reads 2 (0xaaaaaaaa) and
 * core 0's USE0 reads 2 except in the drain's own slot, SLOTNUMBER (g22), which must read 3:
 * the drain runs as an event task on pipe 0 of core 0. SceGpuEs4CoreDump prints the word as one
 * letter per slot (0x81000fec): 0 'V', 1 'P', 3 'S', 2 '.', which with PDS sideband word 3's data
 * master field (0 vertex, 1 pixel, 3 event) makes a slot read its task's data master and 2 when
 * free. A slot reads its own thread's data master: end-of-tile tasks hold one as pixel while
 * they run, and the model's vertex tasks run to completion inside the operation that starts
 * them. A thread's slot is its index in s->exec.thread: how the hardware picks a slot is
 * unknown. The software ISP's tile workers leave the words alone: their pixel tasks start and
 * end within a tile, which the microkernel never sees in between (sgx_thread_end).
 */
/* Slot n's two bits of a pipe's DM_SLOT word: its thread's data master while it runs there. */
static uint32_t sgx_dm_slot_bits(Psp2Sgx *s, unsigned n, unsigned core, unsigned pipe)
{
    const bool here = s->exec.thread_core[n] == core && s->exec.thread_pipe[n] == pipe &&
                      s->exec.thread[n].active;

    return (here ? s->exec.thread_dm[n] & 3 : SGX_DM_SLOT_FREE & 3) << (n * 2);
}

static void sgx_dm_slot_store(Psp2Sgx *s, unsigned core, unsigned pipe)
{
    const uint32_t slots = s->dm_slots[core - 1][pipe];

    s->regs[(SGX_CORE_BANK(core - 1) + sgx_dm_slot_reg[pipe]) / 4] = slots;
    if (core == 1) {
        s->regs[sgx_dm_slot_reg[pipe] / 4] = slots;
    }
}

static bool sgx_dm_slot_compute(Psp2Sgx *s, unsigned core, unsigned pipe)
{
    uint32_t slots = 0;

    if (!core || core > SGX_NCORES || pipe >= ARRAY_SIZE(sgx_dm_slot_reg)) {
        return false;
    }
    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        slots |= sgx_dm_slot_bits(s, n, core, pipe);
    }
    s->dm_slots[core - 1][pipe] = slots;
    return true;
}

void sgx_dm_slot_update_pipe(Psp2Sgx *s, unsigned core, unsigned pipe)
{
    if (sgx_dm_slot_compute(s, core, pipe)) {
        sgx_dm_slot_store(s, core, pipe);
    }
}

void sgx_dm_slot_change(Psp2Sgx *s, unsigned n, unsigned core, unsigned pipe)
{
    if (!core || core > SGX_NCORES || pipe >= ARRAY_SIZE(sgx_dm_slot_reg)) {
        return;
    }
    s->dm_slots[core - 1][pipe] = (s->dm_slots[core - 1][pipe] & ~(3u << (n * 2))) |
                                  sgx_dm_slot_bits(s, n, core, pipe);
    sgx_dm_slot_store(s, core, pipe);
}

void sgx_dm_slot_update(Psp2Sgx *s)
{
    for (unsigned core = 1; core <= SGX_NCORES; core++) {
        for (unsigned pipe = 0; pipe < ARRAY_SIZE(sgx_dm_slot_reg); pipe++) {
            sgx_dm_slot_update_pipe(s, core, pipe);
        }
    }
}

/*
 * A thread that ends leaves the critical sections it holds. The firmware releases
 * every mutex before its threads end, so this matters only for a thread the model
 * stops.
 */
void sgx_thread_end(Psp2Sgx *s, SgxThread *t)
{
    const SgxExec *e = sgx_exec(s);

    t->active = 0;
    for (unsigned n = 0; n < ARRAY_SIZE(s->mutex_owner); n++) {
        if (t->id && qatomic_read(&s->mutex_owner[n]) == t->id) {
            qatomic_cmpxchg(&s->mutex_owner[n], t->id, 0);
        }
    }
    if (e->worker) {
        return;
    }
    /* Only the ending thread's slot changes. */
    if (t >= e->thread && t < e->thread + SGX_MAX_THREADS && e->thread_core[t - e->thread]) {
        sgx_dm_slot_change(s, t - e->thread, e->thread_core[t - e->thread],
                           e->thread_pipe[t - e->thread]);
    } else {
        sgx_dm_slot_update(s);
    }
}

/*
 * EMPTY in USE<n>_SERV_EVENT/PIXEL: no task for that pipe and data master waits in the
 * event queue.  Tasks that have been dispatched do not count, the one reading the register
 * least of all: the microkernel's power-off handler (A 0x610) polls its own pipe's EMPTY
 * from a running event task and defers the power-off until it is set, which counting the
 * reader made unsatisfiable, so the suspend never saved the microkernel's queue state.
 */
/* One service register's EMPTY: dm 0 is the event data master's, 1 the pixel one's. */
static void sgx_service_refresh_one(Psp2Sgx *s, unsigned core, unsigned pipe, unsigned dm)
{
    const uint16_t *reg = dm ? sgx_service_pixel_reg : sgx_service_event_reg;
    const unsigned want = dm ? SGX_PDSSB3_DM_PIXEL : SGX_PDSSB3_DM_EVENT;
    uint32_t *service = &s->regs[(SGX_CORE_BANK(core - 1) + reg[pipe]) / 4];
    bool queued = false;

    for (unsigned k = 0; k < s->pds_count && !queued; k++) {
        unsigned slot = (s->pds_head + k) % SGX_MAX_PDS;
        uint32_t sb = s->pds_sideband[slot];

        queued = s->pds_core[slot] == core && SGX_PDSSB3_PIPE(sb) == pipe &&
                 SGX_PDSSB3_DM(sb) == want;
    }
    /* Atomic: the software ISP's tile workers count in COUNT meanwhile (sgx_new_thread). */
    if (queued) {
        qatomic_and(service, ~SGX_SERV_EVENT_EMPTY);
    } else {
        qatomic_or(service, SGX_SERV_EVENT_EMPTY);
    }
    if (core == 1) {
        qatomic_set(&s->regs[reg[pipe] / 4], qatomic_read(service));
    }
}

void sgx_service_refresh(Psp2Sgx *s)
{
    for (unsigned core = 1; core <= SGX_NCORES; core++) {
        for (unsigned pipe = 0; pipe < 4; pipe++) {
            for (unsigned dm = 0; dm < 2; dm++) {
                sgx_service_refresh_one(s, core, pipe, dm);
            }
        }
    }
}

/*
 * A vertex task that never completes (a vertex secondary without a PHAS, sgx_ta_state) holds
 * USE pipe 0's vertex queue: on the DevKit USE0_SERV_VERTEX read not EMPTY on all four cores,
 * with COUNT 0x16-0x1d. The queue stays so
 * until the device is reset. COUNT is left alone: the model does not queue the tasks behind.
 */
void sgx_service_vertex_stall(Psp2Sgx *s)
{
    for (unsigned core = 0; core <= SGX_NCORES; core++) {
        uint32_t bank = core ? SGX_CORE_BANK(core - 1) : 0;

        qatomic_and(&s->regs[(bank + sgx_service_vertex_reg[0]) / 4], ~SGX_SERV_EVENT_EMPTY);
    }
}

void sgx_service_end(Psp2Sgx *s, SgxThread *t)
{
    SgxExec *e = sgx_exec(s);

    if (t < e->thread || t >= e->thread + SGX_MAX_THREADS) {
        return;
    }
    unsigned thread = t - e->thread;
    unsigned core = e->thread_core[thread];

    if (!core || core > SGX_NCORES || e->thread_pipe[thread] >= 4) {
        return;
    }
    unsigned pipe = e->thread_pipe[thread];
    unsigned dm = e->thread_dm[thread];

    e->thread_core[thread] = 0;
    e->thread_pipe[thread] = 0;
    /*
     * A tile worker's task was never queued, so it leaves EMPTY as the queue has it, and
     * the DM slots as the device's own threads make them (sgx_dm_slot_bits).
     */
    if (e->worker) {
        return;
    }
    /* The queue refreshes every register when it changes; only this one can have moved. */
    sgx_service_refresh_one(s, core, pipe, dm == SGX_PDSSB3_DM_PIXEL);
    sgx_dm_slot_change(s, thread, core, pipe);
}

static int64_t sgx_event_period_ns(uint32_t value)
{
    uint64_t clocks = value & SGX_EVENT_TIMER_VALUE;

    if (!clocks) {
        return 0;
    }
    return MAX(1ULL, (clocks * NANOSECONDS_PER_SECOND + SGX_CLOCK_HZ - 1) /
                     SGX_CLOCK_HZ);
}

static void sgx_event_timer_schedule(Psp2Sgx *s)
{
    int64_t earliest = INT64_MAX;

    for (unsigned core = 0; core < SGX_NCORES; core++) {
        uint32_t value = s->regs[(SGX_CORE_BANK(core) + SGX_EVENT_TIMER) / 4];

        if ((value & SGX_EVENT_TIMER_ENABLE) && (value & SGX_EVENT_TIMER_VALUE)) {
            earliest = MIN(earliest, s->event_deadline[core]);
        }
    }
    if (earliest == INT64_MAX) {
        timer_del(s->event_timer);
    } else {
        timer_mod(s->event_timer, earliest);
    }
}

static void sgx_event_timer_program(Psp2Sgx *s, unsigned core, uint32_t value)
{
    int64_t period = sgx_event_period_ns(value);

    if ((value & SGX_EVENT_TIMER_ENABLE) && period) {
        s->event_deadline[core] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period;
    } else {
        s->event_deadline[core] = INT64_MAX;
    }
    sgx_event_timer_schedule(s);
}

static void sgx_event_expire(Psp2Sgx *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    for (unsigned core = 0; core < SGX_NCORES; core++) {
        uint32_t bank = SGX_CORE_BANK(core);
        uint32_t value = s->regs[(bank + SGX_EVENT_TIMER) / 4];
        int64_t period = sgx_event_period_ns(value);

        if (!(value & SGX_EVENT_TIMER_ENABLE) || !period || s->event_deadline[core] > now) {
            continue;
        }
        s->regs[SGX_EVENT_STATUS / 4] |= SGX_EVENT_TIMER_STATUS;
        if (s->regs[(bank + SGX_EVENT_PDS_ENABLE) / 4] & SGX_EVENT_TIMER_STATUS) {
            /*
             * EVENT_STATUS's timer bit is level state the firmware clears, and one task
             * serves it: a firing while the last timer task still waits for its pipe
             * raises nothing the microkernel has not already been told. Queuing a task
             * per firing is a model artifact, and it costs a render its completion: a
             * render long enough fills all SGX_MAX_PDS slots with timer tasks, leaving
             * no slot for the end-of-render event, so the ISP is left stranded.
             */
            if (!s->timer_pending[core]) {
                const unsigned queued = s->pds_count;

                sgx_queue_pds(s, s->regs[(bank + SGX_OTHER_PDS_EXEC) / 4] & ~0xfu,
                              s->regs[(bank + SGX_OTHER_PDS_DATA) / 4] & 0x1f,
                              SGX_IR0_TIMER, 0, core + 1, sgx_event_sideband(s, bank));
                /* Only a task the queue took is pending; a dropped one never runs. */
                s->timer_pending[core] = s->pds_count != queued;
            }
        }
        s->event_deadline[core] += ((now - s->event_deadline[core]) / period + 1) * period;
    }
    sgx_update_irq(s);
    sgx_event_timer_schedule(s);
}

/*
 * Requests that the microkernel writes and then waits for, as request -> status bits. The drawing
 * hardware behind them (tiler, DPM, caches) is not modelled, so each completes at once: the
 * status bit the firmware polls is set when the request is written. The system-level cache's
 * requests take time and act on its contents (psp2-sgx-slc.c). The
 * pairs come from the poll loops in program A.
 * Offsets below 0x4000 apply in the bank written.
 *
 * A bank-0 request's bit also reads set in the master's copy (0x412C, 0x4118), and those marked
 * cores in every core bank's: on the DevKit bank 0 and the master read equal at every phase,
 * and each core bank with TPC_FLUSH, OTPM_INV, DPM_CONTROL_CLEAR, TCU_INVALCOMPLETE,
 * DCU_INVALCOMPLETE and TE_RGNHDR_INIT_COMPLETE latched, but never DPM_STATE_CLEAR nor the DPM
 * free-list loads. The unmarked ones were not seen in a core.
 */
static const struct {
    uint16_t req;
    uint32_t mask;
    uint16_t status;
    uint32_t bits;
    bool cores;
} sgx_completions[] = {
    { 0x0224, 0x40000000, 0x012C, 0x00000400, true },   /* TE_TPCCONTROL FLUSH -> TPC_FLUSH */
    { 0x0224, 0x80000000, 0x012C, 0x00000800 },         /* TE_TPCCONTROL CLEAR -> TPC_CLEAR */
    { 0x024C, 0x00000001, 0x012C, 0x00100000, true },   /* MTE_OTPM_OP CSM_INV -> OTPM_INV */
    { 0x024C, 0x00000002, 0x012C, 0x00200000 },         /* MTE_OTPM_OP CSM_LOAD -> OTPM_LOADED */
    { 0x024C, 0x00000004, 0x012C, 0x00080000 },         /* MTE_OTPM_OP CSM_FLUSH -> OTPM_FLUSHED */
    { 0x0380, 0x00000001, 0x0118, 0x00000020, true },   /* TE_RGNHDR_INIT -> TE_RGNHDR_INIT_COMPLETE */
    { 0x0694, 0x00000001, 0x012C, 0x00000010 },         /* DPM_TASK_STATE STORE -> DPM_STATE_STORE */
    { 0x0694, 0x00000002, 0x012C, 0x00000040 },         /* DPM_TASK_STATE CLEAR -> DPM_STATE_CLEAR */
    { 0x0694, 0x00000004, 0x012C, 0x00000020 },         /* DPM_TASK_STATE LOAD -> DPM_STATE_LOAD */
    { 0x0698, 0x00000001, 0x012C, 0x00000080 },         /* DPM_TASK_CONTROL STORE -> DPM_CONTROL_STORE */
    { 0x0698, 0x00000002, 0x012C, 0x00000200, true },   /* DPM_TASK_CONTROL CLEAR -> DPM_CONTROL_CLEAR */
    { 0x0698, 0x00000004, 0x012C, 0x00000100 },         /* DPM_TASK_CONTROL LOAD -> DPM_CONTROL_LOAD */
    { 0x06A0, 0x00000001, 0x012C, 0x01000000 },         /* DPM_FREE_CONTEXT NOW -> DPM_TA_MEM_FREE */
    { 0x0808, 0x00000001, 0x012C, 0x04000000, true },   /* TCU_ICTRL -> TCU_INVALCOMPLETE */
    { 0x0810, 0x00000001, 0x0118, 0x00000080, true },   /* DCU_ICTRL -> DCU_INVALCOMPLETE */
    { 0x0AD0, 0x00000001, 0x0138, 0x00000002 },         /* PDS_INV0 DSC -> PDS_CACHE_STATUS DSC_INV0 */
    { 0x0AD4, 0x00000001, 0x0138, 0x00000004 },         /* PDS_INV1 DSC -> DSC_INV1 */
    { 0x0ADC, 0x00000001, 0x0138, 0x00000010 },         /* PDS_INV3 -> DSC_INV3 */
    { 0x0AE0, 0x00000001, 0x0138, 0x00000001 },         /* PDS_INV_CSC KICK -> CSC_INV */
    { 0x435C, 0x00000001, 0x4360, 0x00000001 },         /* MASTER_VDM_PIM CLEAR -> CLEARED */
    { 0x4368, 0x00000001, 0x436C, 0x00000001 },         /* MASTER_DPM_TASK_DPLIST CLEAR -> CLEARED */
    /* MASTER_SLC_CTRL_INVAL, _FLUSH and _FLUSH_INV: sgx_slc_request() */
};

/* The end of a TA and of a render in every bank's EVENT_STATUS (psp2-sgx-internal.h). */
void sgx_event_ta_end(Psp2Sgx *s)
{
    s->regs[SGX_EVENT_STATUS / 4] |= SGX_TA_FINISHED;
    s->regs[(0x4000 + SGX_EVENT_STATUS) / 4] |= SGX_TA_FINISHED;
    for (unsigned core = 0; core < SGX_NCORES; core++) {
        s->regs[(SGX_CORE_BANK(core) + SGX_EVENT_STATUS) / 4] |= SGX_TA_FINISHED;
    }
}

void sgx_event_render_end(Psp2Sgx *s)
{
    const uint32_t bits = SGX_PIXELBE_END_RENDER |
                          (s->regs[SGX_DPM_3D_DEALLOCATE / 4] ? SGX_DPM_3D_MEM_FREE : 0);

    s->regs[SGX_EVENT_STATUS / 4] |= bits;
    s->regs[(0x4000 + SGX_EVENT_STATUS) / 4] |= bits;
    for (unsigned core = 0; core < SGX_NCORES; core++) {
        s->regs[(SGX_CORE_BANK(core) + SGX_EVENT_STATUS) / 4] |= SGX_PIXELBE_END_RENDER;
    }
}

/* Host-clear registers, as clear -> status (write one to clear). */
static const struct {
    uint16_t clear;
    uint16_t status;
} sgx_clears[] = {
    { 0x0114, 0x0118 },         /* EVENT_HOST_CLEAR2 */
    { 0x0134, 0x012C },         /* EVENT_HOST_CLEAR */
    { 0x0140, 0x0138 },         /* PDS_CACHE_HOST_CLEAR */
    { 0x4134, 0x412C },         /* MASTER_EVENT_HOST_CLEAR */
    { 0x4370, 0x436C },         /* MASTER_DPM_DPLIST_CLEAR_EVENT */
    { 0x4D14, 0x4D10 },         /* MASTER_SLC_EVENT_CLEAR */
};

/* The Vita driver registers interrupt 0x34 for this MMIO device. Host IRQ
 * signalling is independent of the PDS event scheduler: masking the ARM line
 * must not discard the GPU's latched events. */
void sgx_update_irq(Psp2Sgx *s)
{
    static const unsigned banks[] = { 0, 0x8000, 0xc000, 0x10000, 0x14000 };
    uint32_t pending = s->regs[0x412c / 4] & s->regs[0x4130 / 4];

    for (unsigned n = 0; n < ARRAY_SIZE(banks); n++) {
        unsigned bank = banks[n];
        pending |= s->regs[(bank + 0x12c) / 4] & s->regs[(bank + 0x130) / 4];
        pending |= s->regs[(bank + 0x118) / 4] & s->regs[(bank + 0x110) / 4];
    }
    int level = pending != 0;
    if (level != s->irq_level) {
        qatomic_set(&s->irq_level, level);
        s->irq_changed = true;          /* presented by sgx_unlock() */
    }
}


/*
 * EUR_CR_DPM_CONTEXT_PB_BASE's CMP bit 1 is set while the TA and 3D free lists come
 * from different parameter buffers. The microkernel programs CMP before every free-list
 * load (A 0x0e52, 0x0e8b), and in a boot's 11 loads it was 7 or 3 whenever
 * DPM_TA_ALLOC_PAGE_TABLE_BASE and DPM_3D_PAGE_TABLE_BASE differed and 5 whenever they
 * matched. Lists in one buffer are one list: the microkernel skips storing a TA list
 * whose buffer the 3D list holds (A 0x0ab5), trusting the 3D list to carry the TA's
 * allocations.
 */
bool sgx_dpm_lists_shared(Psp2Sgx *s, uint32_t bank)
{
    return !(s->regs[(bank + SGX_DPM_CONTEXT_PB_BASE) / 4] & 2);
}

/* The free-list task latches programmed pointers into the DPM's live list.
 * STATUS1 contains head/tail; STATUS2 contains the previous pointer in its low
 * half (unlike the configuration register). Merely programming a new list does
 * not change the active list. These registers are already migration state.
 *
 * A load into the buffer the other list holds continues that list. Each frame the
 * microkernel loads a TA list from the record it stored before the 3D list, now in
 * the same buffer, freed the last frame's pages; adopting the record would lose
 * those pages every frame. */
static void sgx_dpm_load_free(Psp2Sgx *s, uint32_t bank, bool ta)
{
    unsigned config = ta ? 0x061c : 0x0604;
    unsigned previous = ta ? 0x0648 : 0x064c;
    unsigned status1 = ta ? 0x0700 : 0x070c;
    unsigned status2 = ta ? 0x0710 : 0x071c;

    /*
     * After a render with both DPM_PARTIAL_RENDER and DPM_3D_DEALLOCATE set, no TA or 3D
     * free-list load completed on the DevKit: neither the list nor EVENT_STATUS2's load bit
     * changed, until a power cycle.
     */
    if (s->dpm_loads_blocked) {
        return;
    }
    if (sgx_dpm_lists_shared(s, bank)) {
        s->regs[(bank + status1) / 4] = s->regs[(bank + (ta ? 0x070c : 0x0700)) / 4];
        s->regs[(bank + status2) / 4] = s->regs[(bank + (ta ? 0x071c : 0x0710)) / 4];
    } else {
        s->regs[(bank + status1) / 4] = s->regs[(bank + config) / 4];
        s->regs[(bank + status2) / 4] = s->regs[(bank + previous) / 4] >> 16;
    }
    /*
     * A TA list load restarts the context's page count, PAGE_STATUS's high half, from
     * START_OF_CONTEXT_PAGES_ALLOCATED; the low half, the pages allocated now, stays
     * Sony's grow stores PAGE_STATUS whole into 0x0638, so the high half is taken from the
     * high half; the DevKit's runs had both halves equal and do not separate them.
     */
    if (ta) {
        s->regs[0x724 / 4] = (s->regs[0x638 / 4] & 0xffff0000) | (s->regs[0x724 / 4] & 0xffff);
    }
    s->regs[(bank + SGX_EVENT_STATUS2) / 4] |= ta ? 1 : 2;
    TRACE(s, "SGX DPM %s free list loaded head=%04x tail=%04x previous=%04x\n",
          ta ? "TA" : "3D", s->regs[(bank + status1) / 4] & 0xffff,
          s->regs[(bank + status1) / 4] >> 16, s->regs[(bank + status2) / 4]);
}

/*
 * Take a free scene slot for the running TA. The hardware's TA runs ahead of the
 * renders until its parameter buffer runs out: the shell tiles thirteen scenes
 * before the first of them renders. With every host slot waiting for a
 * render, the TA stalls until one is released, as it would on a full parameter
 * buffer, instead of failing.
 */
bool sgx_ta_claim_scene(Psp2Sgx *s)
{
    unsigned n = 0;

    if (s->ta_scene < SGX_MAX_SCENES) {
        return true;
    }
    while (n < SGX_MAX_SCENES && s->scene[n].owned) {
        n++;
    }
    if (n == SGX_MAX_SCENES) {
        return false;
    }
    /* A failed TA's slot can still be the target of its vertex batch. */
    sgx_vertex_finish_scene(s, n);
    s->ta_scene = n;
    s->scene[n].draw_count = s->scene[n].draw_words = 0;
    return true;
}

void sgx_ta_start(Psp2Sgx *s, uint32_t directory, uint32_t pc)
{
    sgx_texture_memo_clear(s);
    /* Vertex tasks sample memory as it is when the TA starts. */
    sgx_tex_invalidate(s);
    s->ta_scene = SGX_MAX_SCENES;
    sgx_ta_claim_scene(s);
    s->ta_directory = directory;
    s->ta_pc = pc;
    s->ta_status = 1;
    s->kicked = true;
    s->ta_clip_count = 0;
    sgx_schedule(s);
}

void sgx_reg_write(Psp2Sgx *s, uint32_t off, uint32_t val, bool host)
{
    uint32_t base = off & 0x3fff, bank = off & ~0x3fffu;
    bool master = bank == 0x4000;

    /*
     * EVENT_STATUS and EVENT_STATUS2 latch: a write sets bits and only the HOST_CLEAR
     * registers clear them. The microkernel raises SW_EVENT with a plain store while
     * completion bits (DPM, OTPM, TA) are pending, and those stay visible to the host;
     * replacing the register lost them.
     *
     * A store to bank 0's latches sets the master's copy too: bank 0's event registers read
     * as the master's on the hardware. With bank 0 alone set, IRQ 52 stayed high while the
     * master read 0, and a handler that reads the master and clears bank 0 cleared nothing.
     */
    if (base == SGX_EVENT_STATUS || base == SGX_EVENT_STATUS2) {
        s->regs[off / 4] |= val;
        if (bank == 0) {
            s->regs[(0x4000 + base) / 4] |= val;
        }
    } else {
        s->regs[off / 4] = val;
    }
    /*
     * The CPU's store to a bank-0 code base sets every core's (sgx_code_base): renders run on the
     * code bases the CPU set. A USSE store reaches only the bank it names: the microkernel's
     * supervised ones go to each core's bank, and an event task's own store to bank 0 takes
     * effect on no core.
     */
    if (host && bank == 0 && base >= SGX_USE_CODE_BASE0 && base < SGX_USE_CODE_BASE0 + 16 * 4) {
        for (unsigned core = 0; core < SGX_NCORES; core++) {
            s->regs[(SGX_CORE_BANK(core) + base) / 4] = val;
        }
    }
    if (off == SGX_MASTER_PTLA_SLAVE_CMD_0) {
        sgx_ptla_write(s, val);
    }
    /*
     * USE_GLOBCOM<n> holds 8 bits: the DevKit's CPU
     * read 0x89abcdef back as 0xef. But one latch holds the last GLOBCOM write's low 14 bits
     * and which register it went to, whether a USSE str or a CPU write made it. The first read
     * of that register, by a USSE ldr or the CPU, returns the 14 bits (0x5678 reads 0x1678) and
     * empties the latch; later reads return 8 bits. It survives task ends and reads of other
     * registers; a write to another GLOBCOM register replaces it. Kept per core; the
     * DevKit measured core 0.
     */
    if (base >= 0x0B40 && base < 0x0B50) {
        for (unsigned core = 0; core < SGX_NCORES; core++) {
            if (bank == 0 || bank == SGX_CORE_BANK(core)) {
                qatomic_set(&s->globcom_latch[core],
                            0x80000000u | (base - 0x0B40) / 4 << 16 | (val & 0x3fff));
            }
        }
    }
    if (base >= 0x0B40 && base < 0x0B50 && bank >= SGX_CORE_BANK(0) &&
        bank < SGX_CORE_BANK(SGX_NCORES)) {
        s->regs[off / 4] = val & 0xff;
    }
    /*
     * A bank-0 write reaches every core's copy; on the
     * DevKit bank-0 ISP writes read back from cores 0 and 1. Sony writes the
     * event PDS registers in bank 0 first and then overrides core 0, which this keeps. The
     * event latches, their clears, the kicks and the event timer keep their own handling.
     */
    if (bank == 0 && base != SGX_EVENT_STATUS && base != SGX_EVENT_STATUS2 &&
        base != 0x0138 && base != 0x0114 && base != 0x0134 && base != 0x0140 &&
        base != SGX_EVENT_KICK && base != SGX_EVENT_KICK2 && base != SGX_EVENT_TIMER) {
        for (unsigned core = 0; core < SGX_NCORES; core++) {
            s->regs[(SGX_CORE_BANK(core) + base) / 4] =
                base >= 0x0B40 && base < 0x0B50 ? val & 0xff : val;
        }
    }
    if (base == SGX_EVENT_TIMER && bank >= SGX_CORE_BANK(0) &&
        bank < SGX_CORE_BANK(SGX_NCORES)) {
        sgx_event_timer_program(s, (bank - SGX_CORE_BANK(0)) >> 14, val);
    }
    /*
     * BIF_CTRL_INVAL PTE or ALL: the MMU drops what it cached (the model caches nothing past a
     * job) and BIF_INT_STAT FLUSH_COMPLETE (bit 19) reads set. The DevKit read 0x00080000 in bank
     * 0, the master and core 0 after an invalidate; nothing seen clears it.
     */
    if (base == SGX_BIF_CTRL_INVAL && (val & (SGX_BIF_CTRL_INVAL_PTE | SGX_BIF_CTRL_INVAL_ALL))) {
        s->regs[(bank + SGX_BIF_INT_STAT) / 4] |= SGX_BIF_INT_STAT_FLUSH_COMPLETE;
        for (unsigned core = 0; bank == 0 && core < SGX_NCORES; core++) {
            s->regs[(SGX_CORE_BANK(core) + SGX_BIF_INT_STAT) / 4] |= SGX_BIF_INT_STAT_FLUSH_COMPLETE;
        }
    }
    if (off == SGX_TE_RGNHDR_INIT && (val & 1)) {
        if (!sgx_region_init(s)) {
            /* Do not acknowledge failed writes as an initialized region array. */
            s->regs[SGX_EVENT_STATUS2 / 4] &= ~SGX_STATUS2_TE_RGNHDR_INIT_COMPLETE;
            sgx_update_irq(s);
            return;
        }
        /*
         * The completion latches in bank 0, the master and every core (the table below): on the
         * DevKit a TA's completion set 0x8118, which cores 1-3 read too, and core 0 read 0xb0
         * with bank 0 cleared. Sony's
         * program A waits on bank 0 (A 0x0bf2) and clears only bank 0.
         */
    }
    if (!master && (val & 1) && (base == 0x0680 || base == 0x0684)) {
        sgx_dpm_load_free(s, bank, base == 0x0684);
    }
    if (base == 0x0200 && (val & 1)) {
        uint32_t idx = (s->regs[SGX_BIF_BANK0 / 4] >> 4) & 0xf;
        uint32_t pc = s->regs[(bank + 0x0238) / 4] & ~3u;

        /* A finished TA takes the next scene while earlier ones wait (SgxScene). */
        if (s->ta_status == 1 || s->ta_status == 2 || s->ta_status == 4) {
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: TA kick while job pending\n");
        } else if (idx > 7) {
            s->ta_status = 3;
        } else {
            sgx_ta_start(s, s->regs[(idx ? SGX_BIF_DIR_LIST_BASE1 + (idx - 1) * 4 :
                                     SGX_BIF_DIR_LIST_BASE0) / 4], pc);
        }
    }
    if (base == 0x0428 && (val & 1)) {
        /* The render finds its scene through its region array (sgx_isp_tick). */
        if (!s->isp_status) {
            s->isp_status = 1;
            s->kicked = true;
            sgx_schedule(s);
        } else {
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: ISP kick while a render is pending\n");
        }
    }
    for (unsigned n = 0; n < ARRAY_SIZE(sgx_completions); n++) {
        uint32_t req = sgx_completions[n].req;

        if ((req >= 0x4000 ? off == req : !master && base == req) && (val & sgx_completions[n].mask)) {
            uint32_t status = sgx_completions[n].status;

            s->regs[((req >= 0x4000 ? 0 : bank) + status) / 4] |= sgx_completions[n].bits;
            if (bank == 0 && req < 0x4000 && (status == SGX_EVENT_STATUS || status == SGX_EVENT_STATUS2)) {
                s->regs[(0x4000 + status) / 4] |= sgx_completions[n].bits;
                for (unsigned core = 0; sgx_completions[n].cores && core < SGX_NCORES; core++) {
                    s->regs[(SGX_CORE_BANK(core) + status) / 4] |= sgx_completions[n].bits;
                }
            }
        }
    }
    for (unsigned n = 0; n < ARRAY_SIZE(sgx_clears); n++) {
        uint32_t clear = sgx_clears[n].clear;

        if (clear >= 0x4000 ? off == clear : !master && base == clear) {
            /* atomic: an SLC request also completes from the host's register reads */
            qatomic_and(&s->regs[((clear >= 0x4000 ? 0 : bank) + sgx_clears[n].status) / 4],
                        ~val);
            /*
             * Bank 0's event clears clear the master's copy too, and leave the cores': on the
             * DevKit, after DCU_INVALCOMPLETE and TCU_INVALCOMPLETE were cleared in bank 0 alone,
             * the master read neither and every core both.
             */
            if (bank == 0 && (clear == 0x0134 || clear == 0x0114)) {
                qatomic_and(&s->regs[(0x4000 + sgx_clears[n].status) / 4], ~val);
            }
        }
    }
    if (off == SGX_MASTER_SLC_CTRL_INVAL || off == SGX_MASTER_SLC_CTRL_FLUSH ||
        off == SGX_MASTER_SLC_CTRL_FLUSH_INV) {
        sgx_slc_request(s, off, val);
    }
    if (off == SGX_MASTER_SLC_CTRL_BYPASS) {
        sgx_slc_bypass(s, val);
    }
    if (off == SGX_MASTER_SOFT_RESET && (val & SGX_MASTER_SOFT_RESET_SLC)) {
        sgx_slc_reset(s);
    }
    if ((base == SGX_EVENT_KICK2 || base == SGX_EVENT_KICK) && host && bank >= SGX_CORE_BANK(0) &&
        (val & 1)) {
        s->regs[off / 4] = 0;
        sgx_kick(s, (bank - SGX_CORE_BANK(0)) >> 14, base == SGX_EVENT_KICK ? 0 : SGX_IR0_KICK2,
                 base == SGX_EVENT_KICK ? SGX_IR1_SWEVENT : 0);
    }
    sgx_update_irq(s);
}

/* ------------------------------------------------------------------ *
 * Locking
 * ------------------------------------------------------------------ */

/*
 * The lock guards all SGX state. The GPU's work runs on the worker thread and the
 * register handlers are lockless I/O, so neither holds the BQL the ARM cores need.
 * The worker never asks for the BQL itself, but a write to a page that stops being
 * RAM between its lookup and the write dispatches with it: a thread holding the BQL
 * therefore releases it while it waits for the lock.
 */
static void sgx_lock(Psp2Sgx *s)
{
    qatomic_inc(&s->waiters);
    if (!bql_locked()) {
        qemu_mutex_lock(&s->lock);
    } else if (qemu_mutex_trylock(&s->lock)) {
        bql_unlock();
        qemu_mutex_lock(&s->lock);
        bql_lock();
    }
    qatomic_dec(&s->waiters);
}

/* Takes the lock once the worker is between two pieces of work. */
static void sgx_quiesce(Psp2Sgx *s)
{
    const bool bql = bql_locked();

    if (bql) {
        bql_unlock();
    }
    qatomic_inc(&s->waiters);
    qemu_mutex_lock(&s->lock);
    qatomic_dec(&s->waiters);
    while (s->busy) {
        qemu_cond_broadcast(&s->cond);
        qemu_cond_wait(&s->cond, &s->lock);
    }
    if (bql) {
        bql_lock();
    }
}

void sgx_yield(Psp2Sgx *s)
{
    while (qatomic_read(&s->waiters)) {
        qemu_cond_wait(&s->cond, &s->lock);
    }
}

static void sgx_irq_bh(void *opaque)
{
    Psp2Sgx *s = opaque;

    qemu_set_irq(s->irq, qatomic_read(&s->irq_level) > 0);
}

/*
 * Releases the lock and presents a changed interrupt level under the BQL, through
 * the main loop when the worker changed it. Every change is followed by a
 * presentation that reads the level after it, so the last presents the latest.
 */
static void sgx_unlock(Psp2Sgx *s)
{
    const bool changed = s->irq_changed;

    s->irq_changed = false;
    qemu_cond_broadcast(&s->cond);
    qemu_mutex_unlock(&s->lock);
    if (!changed) {
        return;
    }
    if (qemu_thread_is_self(&s->worker)) {
        qemu_bh_schedule(s->irq_bh);
    } else {
        BQL_LOCK_GUARD();
        qemu_set_irq(s->irq, qatomic_read(&s->irq_level) > 0);
    }
}

/*
 * For work that reaches the device's own state, such as its task queue or a register write:
 * a tile worker takes the lock the device's work holds, the device's work has it already.
 */
void sgx_exec_lock(Psp2Sgx *s)
{
    if (sgx_exec(s)->worker) {
        sgx_lock(s);
    }
}

void sgx_exec_unlock(Psp2Sgx *s)
{
    if (sgx_exec(s)->worker) {
        sgx_unlock(s);
    }
}

/*
 * A read takes no lock. A register is one word, so a read that races the GPU's work
 * sees it before or after the work's write, as it would on the hardware; a vCPU's own
 * writes are complete before its next read.
 */
/*
 * The hardware bus hangs on an access to the GPU while ScePervasiveReset holds
 * it in reset (the kernel does that right before a standby, and code that
 * takes over the resume must release it first).  Model: log and
 * halt the accessing CPU; a pending interrupt may wake it, so this is a stall,
 * not the hardware's dead bus, but it no longer passes silently.
 */
static bool psp2_sgx_bus_hang(hwaddr addr, bool write)
{
    if (!psp2_gpu_in_reset()) {
        return false;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: %s 0x%05x with the GPU domain off "
                  "(ScePervasiveReset +0x10 or misc +0x34 set): the hardware bus hangs here; "
                  "halting cpu%d\n", write ? "write" : "read", (unsigned)addr,
                  current_cpu ? current_cpu->cpu_index : -1);
    if (current_cpu) {
        cpu_interrupt(current_cpu, CPU_INTERRUPT_HALT);
    }
    return true;
}

static uint64_t psp2_sgx_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2Sgx *s = opaque;
    uint32_t val;

    if (psp2_sgx_bus_hang(addr, false)) {
        return 0;
    }
    if ((addr & ~3) == SGX_MASTER_SLC_EVENT_STATUS) {
        sgx_slc_update(s);
    }
    val = sgx_globcom_read(s, addr & ~3, qatomic_read(&s->regs[(addr & ~3) / 4]));

    return val;
}

static void psp2_sgx_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    Psp2Sgx *s = opaque;

    if (psp2_sgx_bus_hang(addr, true)) {
        return;
    }
    sgx_lock(s);
    sgx_reg_write(s, addr & ~3, val, true);
    sgx_unlock(s);
}

static const MemoryRegionOps psp2_sgx_ops = {
    .read = psp2_sgx_read,
    .write = psp2_sgx_write,
    .valid.min_access_size = 4,
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .valid.max_access_size = 8,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* ------------------------------------------------------------------ *
 * USSE
 * ------------------------------------------------------------------ */

/* ------------------------------------------------------------------ *
 * PDS
 * ------------------------------------------------------------------ */

/*
 * Runs the queued PDS programs and at most SGX_SLICE instructions of the USSE threads;
 * waiting register writes go first between threads. A TA or ISP kick ends the slice:
 * the hardware starts the job at the kick, and the microkernel goes on to its next
 * command without waiting for it (A 0x0c7d), so the job runs before its next instruction.
 */
static bool sgx_pipe_busy(Psp2Sgx *s, unsigned core, unsigned pipe)
{
    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        /* The small per-slot arrays first: a thread's state is a cache line of its own. */
        if (s->exec.thread_core[n] == core && s->exec.thread_pipe[n] == pipe &&
            s->exec.thread[n].active) {
            return true;
        }
    }
    return false;
}

/*
 * Run the queued PDS programs whose tasks may start. A task with a sequential dependency
 * (PDSSEQDEPENDENCY) waits for the tasks already on its pipe.
 * Its program runs once the pipe is free, and
 * later tasks for that pipe stay queued behind it. Returns how many tasks still wait.
 */
static unsigned sgx_run_queued_pds(Psp2Sgx *s)
{
    bool held[SGX_NCORES + 1][4] = { { false } };
    unsigned count = s->pds_count, kept = 0;

    for (unsigned k = 0; k < count; k++) {
        unsigned slot = (s->pds_head + k) % SGX_MAX_PDS;
        unsigned core = s->pds_core[slot];
        uint32_t sideband = s->pds_sideband[slot];
        unsigned pipe = SGX_PDSSB3_PIPE(sideband);

        if (core && core <= SGX_NCORES &&
            (held[core][pipe] ||
             ((sideband & SGX_PDSSB3_SEQ_DEPENDENCY) && sgx_pipe_busy(s, core, pipe)))) {
            unsigned to = (s->pds_head + kept++) % SGX_MAX_PDS;

            held[core][pipe] = true;
            s->pds_exec[to] = s->pds_exec[slot];
            s->pds_units[to] = s->pds_units[slot];
            s->pds_ir0[to] = s->pds_ir0[slot];
            s->pds_ir1[to] = s->pds_ir1[slot];
            s->pds_monitor[to] = s->pds_monitor[slot];
            s->pds_core[to] = core;
            s->pds_sideband[to] = sideband;
            continue;
        }
        if (s->pds_ir0[slot] == SGX_IR0_TIMER && core && core <= SGX_NCORES) {
            /* Its event is served; the next firing queues the next task. */
            s->timer_pending[core - 1] = false;
        }
        sgx_run_pds(s, s->pds_exec[slot], s->pds_units[slot], s->pds_ir0[slot], s->pds_ir1[slot],
                    s->pds_monitor[slot], core, sideband, false, false, NULL, NULL);
    }
    s->pds_count = kept;
    sgx_service_refresh(s);
    return kept;
}

static void sgx_run_usse(Psp2Sgx *s)
{
    unsigned budget = SGX_SLICE, waiting;
    bool any;

    s->kicked = false;
    do {
        waiting = sgx_run_queued_pds(s);
        any = false;
        for (unsigned k = 0; k < SGX_MAX_THREADS && budget && !s->kicked; k++) {
            SgxThread *t = &s->exec.thread[(s->rr + k) % SGX_MAX_THREADS];
            bool was_active = t->active;

            for (unsigned q = 0; q < SGX_THREAD_QUANTUM && t->active && budget && !s->kicked;
                 q++, budget--) {
                s->exec.blocked = false;
                sgx_step(s, t);
                if (s->exec.blocked) {
                    /* It waits for a mutex; the holder runs meanwhile. */
                    break;
                }
                any = true;
            }
            sgx_yield(s);
            /* New tasks, or a task that ended and may free a pipe, go to the PDS first. */
            if (s->pds_count > waiting || (waiting && was_active && !t->active)) {
                s->rr = (s->rr + k + 1) % SGX_MAX_THREADS;
                break;
            }
        }
    } while (budget && !s->kicked && (s->pds_count > waiting || any));

    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        if (s->exec.thread[n].active) {
            sgx_schedule(s);
            break;
        }
    }
    if (s->pds_count) {
        sgx_schedule(s);
    }
}

/*
 * The ISP renders alongside the USSE. The microkernel's timer task samples an in-flight
 * render's progress (program A 0x05b5, armed by the render kick at 0x1ac7), and the host
 * driver's lockup timer expects the event service counts to keep moving meanwhile
 * (SGXOSTimer). So between steps of a render the event timers and the USSE run; the TA
 * and the next render wait for the tick after it.
 */
void sgx_isp_service(Psp2Sgx *s, SgxTaContext *ta)
{
    bool event, tick;

    sgx_yield(s);
    event = s->running && qatomic_xchg(&s->event_due, false);
    tick = s->running && qatomic_xchg(&s->tick_due, false);
    if (!event && !tick) {
        return;
    }
    sgx_ta_context_swap(s, ta);
    if (event) {
        sgx_event_expire(s);
    }
    if (tick) {
        sgx_run_usse(s);
        /*
         * On the hardware the TA tiles the next scene while the ISP renders this
         * one. The firmware's "GPU has halted" core dump this once caused was the
         * model's four scene slots filling; a TA now stalls for a slot
         * (sgx_ta_claim_scene).
         */
        sgx_ta_tick(s);
        sgx_schedule(s);
    }
    sgx_ta_context_swap(s, ta);
}

void sgx_isp_wait(Psp2Sgx *s, SgxTaContext *ta, const unsigned *done, unsigned count)
{
    for (;;) {
        qemu_event_reset(&s->wake);
        sgx_isp_service(s, ta);
        /* Acquire: what the workers wrote before counting themselves done is seen. */
        if (qatomic_load_acquire(done) == count) {
            return;
        }
        if (!s->running || (!qatomic_read(&s->tick_due) && !qatomic_read(&s->event_due))) {
            sgx_unlock(s);
            qemu_event_wait(&s->wake);
            qemu_mutex_lock(&s->lock);
        }
    }
}

typedef struct SgxRenderJob {
    Psp2Sgx *s;
    uint8_t *pixels;
    Error *err;
    bool ok;
    bool done;                  /* atomic */
    QemuSemaphore finished;     /* posted with done, so a paced wait ends at once */
} SgxRenderJob;

/* Touches the renderer and the pixels only. */
static void *sgx_render_thread(void *opaque)
{
    SgxRenderJob *job = opaque;

    job->ok = psp2_sgx_vulkan_end(job->s->renderer, job->pixels, &job->err);
    /*
     * Debugging only, with PSP2_SGX_RENDER_DELAY_MS set: hold one render open for
     * that long, every PSP2_SGX_RENDER_DELAY_EVERY renders. The TA does not
     * advance while the ISP renders, so this asks whether a render that outlasts
     * the firmware's lockup watchdog is what makes it dump the GPU.
     */
    if (PSP2_ENV_SET("PSP2_SGX_RENDER_DELAY_MS")) {
        static guint64 renders;
        const unsigned ms = atoi(g_getenv("PSP2_SGX_RENDER_DELAY_MS"));
        const char *every = g_getenv("PSP2_SGX_RENDER_DELAY_EVERY");
        const unsigned period = every && atoi(every) > 0 ? atoi(every) : 500;

        if (ms && ++renders % period == 0) {
            warn_report("psp2.sgx: holding render %" PRIu64 " for %u ms", renders, ms);
            g_usleep(ms * 1000);
        }
    }
    qatomic_set(&job->done, true);
    qemu_sem_post(&job->finished);
    qemu_event_set(&job->s->wake);
    return NULL;
}

/*
 * EUR_CR_ISP_FPU_CHECKSUM (0x910) accumulates as the ISP processes
 * primitives, and program A 0x03d7 folds it into the 3D progress signature. The
 * model computes no checksum; it advances the register while a host render is in
 * flight and nothing else has moved the signature for SGX_ISP_BUSY_US, since the
 * hardware's would be moving throughout a render. A render llvmpipe takes 1.3 s
 * over (cold shader variants at a game's LEVEL START) otherwise outlasts
 * the tiles held back for progress and trips the lockup watchdog.
 */
#define SGX_ISP_BUSY_US         50000
#define SGX_ISP_FPU_CHECKSUM    0x0910
/*
 * EUR_CR_TE_CHECKSUM (0x90C) is part of the TA signature (program A 0x038f). The
 * hardware tiles the next scene while this one renders. A TA the model holds
 * back, waiting for a scene slot, would sit still for the whole render. A game's
 * G-buffer render of 476 ms parked the microkernel on the TA signature so. The register advances every
 * SGX_ISP_BUSY_US of a render while such a TA waits; a TA refused ("vertex
 * pending", status 2) is a failure and is left to the watchdog.
 */
#define SGX_TE_CHECKSUM         0x090c

static void sgx_checksum_advance(Psp2Sgx *s, unsigned reg)
{
    uint32_t *checksum = &s->regs[reg / 4];

    *checksum = *checksum * 1664525u + 1013904223u;
}

static void sgx_isp_busy(Psp2Sgx *s)
{
    sgx_checksum_advance(s, SGX_ISP_FPU_CHECKSUM);
}

bool sgx_isp_render(Psp2Sgx *s, uint8_t *pixels, SgxTaContext *ta,
                    SgxRenderProgress progress, void *opaque, Error **errp)
{
    SgxRenderJob job = { .s = s, .pixels = pixels };
    gint64 moved_us = g_get_monotonic_time(), ta_moved_us = moved_us;
    QemuThread thread;
    /* Debugging only, with PSP2_SGX_TIMING set: the whole cost of one render,
     * including the thread this call starts and joins for it.
     */
    static gint64 timing_total_us, timing_spawn_us;
    static guint64 timing_renders;
    const gint64 timing_entered = g_get_monotonic_time();

    qemu_sem_init(&job.finished, 0);
    qemu_thread_create(&thread, "psp2-sgx-render", sgx_render_thread, &job,
                       QEMU_THREAD_JOINABLE);
    for (;;) {
        qemu_event_reset(&s->wake);
        sgx_isp_service(s, ta);
        /*
         * On the hardware a tile's end-of-tile task runs as that tile finishes, and the
         * microkernel's 3D progress signature counts those pixel tasks. Running them all
         * after the raster leaves the signature still for the whole render, which the
         * firmware's watchdog reads as a lockup, so the caller runs them here for as long
         * as the raster is in flight.
         */
        const SgxRenderProgressResult did = progress ? progress(opaque) : SGX_PROGRESS_IDLE;
        const bool worked = did == SGX_PROGRESS_WORKED;
        const gint64 now_us = g_get_monotonic_time();

        if (qatomic_read(&job.done)) {
            break;
        }
        if (worked) {
            moved_us = now_us;
        } else if (now_us - moved_us >= SGX_ISP_BUSY_US) {
            sgx_isp_busy(s);
            moved_us = now_us;
        }
        if (now_us - ta_moved_us >= SGX_ISP_BUSY_US) {
            if (s->ta_status == 1 &&
                s->ta_scene == SGX_MAX_SCENES) {
                sgx_checksum_advance(s, SGX_TE_CHECKSUM);
            }
            ta_moved_us = now_us;
        }
        if (did == SGX_PROGRESS_PACING) {
            /*
             * Nothing wakes this loop for the callback's next piece of work, so
             * wait a millisecond for it, or less if the render finishes first.
             */
            sgx_unlock(s);
            if (qemu_sem_timedwait(&job.finished, 1) == 0) {
                qemu_sem_post(&job.finished);
            }
            qemu_mutex_lock(&s->lock);
            continue;
        }
        if (!worked &&
            (!s->running || (!qatomic_read(&s->tick_due) && !qatomic_read(&s->event_due)))) {
            sgx_unlock(s);
            qemu_event_wait(&s->wake);
            qemu_mutex_lock(&s->lock);
        }
    }
    qemu_thread_join(&thread);
    qemu_sem_destroy(&job.finished);

    if (PSP2_ENV_SET("PSP2_SGX_TIMING")) {
        timing_total_us += g_get_monotonic_time() - timing_entered;
        timing_spawn_us += timing_spawned - timing_entered;
        timing_renders++;
        qatomic_set(&sgx_last_finish_us, g_get_monotonic_time());
        if (timing_renders % 200 == 0) {
            fprintf(stderr, "psp2.sgx timing: %" PRIu64 " renders, %.2f ms each, "
                    "of which %.3f ms starting the render thread\n", timing_renders,
                    timing_total_us / 1000.0 / timing_renders,
                    timing_spawn_us / 1000.0 / timing_renders);
            fflush(stderr);
        }
    }

    error_propagate(errp, job.err);
    return job.ok;
}

static void sgx_run(Psp2Sgx *s)
{
    sgx_slc_update(s);
    sgx_run_usse(s);
    sgx_ta_tick(s);
    sgx_isp_tick(s);
}

/* The timers expire on the main loop and leave their work to the worker. */
static void sgx_tick_timer(void *opaque)
{
    Psp2Sgx *s = opaque;

    qatomic_set(&s->tick_due, true);
    qemu_event_set(&s->wake);
}

static void sgx_event_timer(void *opaque)
{
    Psp2Sgx *s = opaque;

    qatomic_set(&s->event_due, true);
    qemu_event_set(&s->wake);
}

static void *sgx_worker(void *opaque)
{
    Psp2Sgx *s = opaque;

    rcu_register_thread();
    for (;;) {
        bool event = false, tick = false;

        qemu_event_reset(&s->wake);
        qemu_mutex_lock(&s->lock);
        if (s->running) {
            event = qatomic_xchg(&s->event_due, false);
            tick = qatomic_xchg(&s->tick_due, false);
        }
        s->busy = event || tick;
        if (event) {
            sgx_event_expire(s);
        }
        if (tick) {
            sgx_run(s);
        }
        s->busy = false;
        sgx_unlock(s);
        if (timing) {
            sgx_worker_occupancy(event || tick ? g_get_monotonic_time() - began : 0);
        }
        if (!event && !tick) {
            qemu_event_wait(&s->wake);
        }
    }
    return NULL;
}

/*
 * The GPU stops and starts with the VM: stopping waits for the work in progress, so
 * that savevm and loadvm see and replace settled state.
 */
static void psp2_sgx_vm_state_change(void *opaque, bool running, RunState state)
{
    Psp2Sgx *s = opaque;

    if (running) {
        sgx_lock(s);
    } else {
        sgx_quiesce(s);
    }
    s->running = running;
    sgx_unlock(s);
    if (running) {
        qemu_event_set(&s->wake);
    }
}

/*
 * A reset of the model. full: the machine's, every register to 0 first. Otherwise the GPU domain's
 * (psp2_sgx_domain_reset): registers keep their values but for those the DevKit read at other
 * values after one (psp2-sgx-reset.h). Both end with those values and the work in flight dropped.
 */
static void sgx_reset(Psp2Sgx *s, bool full)
{
    sgx_quiesce(s);
    qatomic_set(&s->tick_due, false);
    qatomic_set(&s->event_due, false);
    s->isp_status = 0;
    s->pds_fetch_valid = false;
    /* The draws these were filling in are being dropped with the scenes. */
    sgx_vertex_drop(s);
    sgx_vertex_cache_clear(s);
    sgx_vertex_output_clear(s);
    sgx_texture_cache_clear(s);

    timer_del(s->timer);
    timer_del(s->event_timer);
    for (unsigned n = 0; n < SGX_MAX_SCENES; n++) {
        SgxScene *scene = &s->scene[n];

        scene->owned = scene->context = scene->directory = scene->page_count = 0;
        memset(scene->pages, 0, sizeof(scene->pages));
        scene->draw_count = scene->draw_words = 0;
    }
    s->ta_scene = 0;
    s->exec.pbe_pending = s->exec.pbe_sideband = s->exec.pbe_flags = 0;
    memset(s->exec.pbe_words, 0, sizeof(s->exec.pbe_words));
    s->exec.pixel_sa_words = SGX_NREG;
    memset(s->ptla, 0, sizeof(s->ptla));
    s->ta_pc = s->ta_directory = s->ta_status = s->ta_state_count = 0;
    s->exec.ta_executing = s->ta_failed = false;
    s->ta_vertex_count = s->ta_primitive = s->ta_index_count = 0;
    s->ta_next_pc = s->ta_clip_count = s->ta_draw_state_count = 0;
    memset(s->ta_clip, 0, sizeof(s->ta_clip));
    memset(s->ta_draw_state, 0, sizeof(s->ta_draw_state));
    memset(s->ta_vertex_pa, 0, sizeof(s->ta_vertex_pa));
    memset(s->ta_vertex_task, 0, sizeof(s->ta_vertex_task));
    memset(s->ta_sa, 0, sizeof(s->ta_sa));
    memset(s->ta_state, 0, sizeof(s->ta_state));
    if (full) {
        memset(s->regs, 0, sizeof(s->regs));
    }
    /* Counters the DevKit read 0 after a domain reset. */
    for (unsigned core = 0; core <= SGX_NCORES; core++) {
        const uint32_t bank = core ? SGX_CORE_BANK(core - 1) : 0;

        s->regs[(bank + SGX_EMU_MEM_WRITE) / 4] = 0;
        s->regs[(bank + SGX_PDS_EVDM_PC_BASE) / 4] = 0;
    }
    s->dpm_loads_blocked = false;
    memset(s->sa, 0, sizeof(s->sa));
    memset(s->globcom_latch, 0, sizeof(s->globcom_latch));
    sgx_slc_reset(s);
    memset(s->exec.thread, 0, sizeof(s->exec.thread));
    memset(s->mutex_owner, 0, sizeof(s->mutex_owner));
    memset(s->exec.thread_core, 0, sizeof(s->exec.thread_core));
    memset(s->exec.thread_pipe, 0, sizeof(s->exec.thread_pipe));
    memset(s->pds_core, 0, sizeof(s->pds_core));
    memset(s->pds_sideband, 0, sizeof(s->pds_sideband));
    s->pds_head = s->pds_count = s->exec.next_id = s->rr = 0;
    memset(s->timer_pending, 0, sizeof(s->timer_pending));
    for (unsigned core = 0; core < SGX_NCORES; core++) {
        s->event_deadline[core] = INT64_MAX;
    }
    /*
     * LOOPBACK status bit 0, assumed to mean the loopback path is idle: the microkernel waits for it
     * before it emits a task (A 0x0e99, 0x0f33), and nothing here is ever in flight between two
     * instructions.
     */
    s->regs[0x0B04 / 4] = 1;
    /* No event tasks occupy a USSE service pipe after reset.  Firmware waits
     * for EMPTY before disabling its periodic event timer. */
    for (unsigned pipe = 0; pipe < ARRAY_SIZE(sgx_service_event_reg); pipe++) {
        s->regs[sgx_service_event_reg[pipe] / 4] = SGX_SERV_EVENT_EMPTY;
        for (unsigned core = 0; core < SGX_NCORES; core++) {
            s->regs[(SGX_CORE_BANK(core) + sgx_service_event_reg[pipe]) / 4] =
                SGX_SERV_EVENT_EMPTY;
        }
    }
    /*
     * Vertex and pixel tasks never wait in a pipe's service queue here (sgx_dm_slot_update), so
     * those queues read EMPTY; the data master drain (A 0x0d0f-0x0d45) waits for EMPTY on every
     * pipe of every core.
     */
    for (unsigned pipe = 0; pipe < ARRAY_SIZE(sgx_service_pixel_reg); pipe++) {
        for (unsigned core = 0; core <= SGX_NCORES; core++) {
            uint32_t bank = core ? SGX_CORE_BANK(core - 1) : 0;

            s->regs[(bank + sgx_service_pixel_reg[pipe]) / 4] = SGX_SERV_EVENT_EMPTY;
            s->regs[(bank + sgx_service_vertex_reg[pipe]) / 4] = SGX_SERV_EVENT_EMPTY;
        }
    }
    sgx_dm_slot_update(s);
    /*
     * MASTER_DPM_IDLE STATUS bits 0..2: the drain (A 0x0d99-0x0da4) waits until two reads both
     * show all three. The DPM here completes each operation at the write that requests it, so it
     * is idle whenever the firmware reads. The idle GPU reads 0xff on a DevKit after the SGXStart
     * write sequence; bits 3..7 are otherwise unused here.
     */
    s->regs[SGX_MASTER_DPM_IDLE / 4] = 0xff;
    /*
     * CORE_REVISION 2.1.6. The misc-info service (A 0x152) copies this register next to the
     * microkernel's own SW core revision 0x20106, and gpu_es4's compatibility check
     * (0x8100561c) fails the device start (0x1a) unless the two are equal. CORE_ID (0x0020) is
     * copied too but checked nowhere; 0x01174403 is what a DevKit reads, which also confirmed
     * CORE_REVISION.
     */
    s->regs[0x0020 / 4] = 0x01174403;
    s->regs[0x0024 / 4] = 0x00020106;
    /* The DevKit's values after a domain reset: the IDs in every bank among them. */
    for (unsigned n = 0; n < ARRAY_SIZE(sgx_reset_master); n++) {
        s->regs[sgx_reset_master[n].reg / 4] = sgx_reset_master[n].value;
    }
    for (unsigned n = 0; n < ARRAY_SIZE(sgx_reset_core); n++) {
        s->regs[sgx_reset_core[n].reg / 4] = sgx_reset_core[n].value;
        for (unsigned core = 0; core < SGX_NCORES; core++) {
            s->regs[(SGX_CORE_BANK(core) + sgx_reset_core[n].reg) / 4] = sgx_reset_core[n].value;
        }
    }
    s->irq_level = -1;
    sgx_update_irq(s);
    sgx_unlock(s);
}

static void psp2_sgx_reset(void *opaque)
{
    sgx_reset(opaque, true);
}

static Psp2Sgx *psp2_sgx_dev;

/*
 * ScePervasiveReset asserted the GPU's reset (psp2_gpu_in_reset): SceGpu's power-off. After it
 * the DevKit reads reset values where SceGpu had programmed others, and SceGpu's resume programs them again.
 */
void psp2_sgx_domain_reset(void)
{
    if (psp2_sgx_dev) {
        sgx_reset(psp2_sgx_dev, false);
    }
}

static const VMStateDescription vmstate_sgx_thread = {
    .name = "psp2.sgx-thread",
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(active, SgxThread),
        VMSTATE_UINT8(cbase, SgxThread),
        VMSTATE_UINT8_ARRAY(p, SgxThread, 4),
        VMSTATE_UINT8(monitor, SgxThread),
        VMSTATE_INT32(next_phase, SgxThread),
        VMSTATE_UINT32(pc, SgxThread),
        VMSTATE_UINT32(lnk, SgxThread),
        VMSTATE_UINT32_ARRAY(idx, SgxThread, 3),
        VMSTATE_UINT32(id, SgxThread),
        VMSTATE_UINT32_ARRAY(r, SgxThread, SGX_NREG),
        VMSTATE_UINT32_ARRAY(o, SgxThread, SGX_NREG),
        VMSTATE_UINT32_ARRAY(pa, SgxThread, SGX_NREG),
        VMSTATE_UINT32_ARRAY(fpi, SgxThread, 16),
        VMSTATE_END_OF_LIST()
    }
};

/* Loaded draws replace the retained ones; VMS_ALLOC allocates their arrays anew. */
static int psp2_sgx_pre_load(void *opaque)
{
    Psp2Sgx *s = opaque;

    sgx_quiesce(s);
    for (unsigned n = 0; n < SGX_MAX_SCENES; n++) {
        SgxScene *scene = &s->scene[n];

        g_clear_pointer(&scene->draw, g_free);
        g_clear_pointer(&scene->offset, g_free);
        g_clear_pointer(&scene->vertices, g_free);
        g_clear_pointer(&scene->primitive, g_free);
        scene->draw_count = scene->draw_words = 0;
        scene->draw_capacity = scene->word_capacity = 0;
    }
    sgx_unlock(s);
    return 0;
}

/* Bounds a scene's loaded draw and word counts before their arrays are allocated. */
static bool sgx_scene_draws_valid(void *opaque, int version_id)
{
    SgxScene *scene = opaque;

    return scene->draw_count <= SGX_MAX_DRAWS && scene->draw_words <= SGX_MAX_DRAW_WORDS;
}

static const VMStateDescription vmstate_sgx_scene = {
    .name = "psp2.sgx-scene",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(owned, SgxScene),
        VMSTATE_UINT32(context, SgxScene),
        VMSTATE_UINT32(directory, SgxScene),
        VMSTATE_UINT32(page_count, SgxScene),
        VMSTATE_UINT32_ARRAY(pages, SgxScene, SGX_SCENE_PAGES),
        VMSTATE_UINT32(draw_count, SgxScene),
        VMSTATE_UINT32(draw_words, SgxScene),
        VMSTATE_VALIDATE("psp2.sgx draw bounds", sgx_scene_draws_valid),
        VMSTATE_VARRAY_UINT32_ALLOC(draw, SgxScene, draw_words, 0,
                                    vmstate_info_uint32, uint32_t),
        VMSTATE_VARRAY_UINT32_ALLOC(vertices, SgxScene, draw_count, 0,
                                    vmstate_info_uint32, uint32_t),
        VMSTATE_VARRAY_UINT32_ALLOC(primitive, SgxScene, draw_count, 0,
                                    vmstate_info_uint32, uint32_t),
        VMSTATE_END_OF_LIST()
    }
};

/* Checks a loaded scene and rebuilds its draw offsets. */
static int sgx_scene_post_load(SgxScene *scene)
{
    uint64_t words = 0;

    if (scene->owned > 1 || (scene->owned &&
        (!scene->page_count || scene->page_count > SGX_SCENE_PAGES || scene->context > 1))) {
        return -EINVAL;
    }
    for (unsigned n = 0; scene->owned && n < scene->page_count; n++) {
        if (scene->pages[n] >= 65535) {
            return -EINVAL;
        }
    }
    scene->offset = g_new(uint32_t, scene->draw_count);
    for (unsigned n = 0; n < scene->draw_count; n++) {
        if (scene->vertices[n] > SGX_MAX_VERTICES || scene->primitive[n] > 4) {
            return -EINVAL;
        }
        scene->offset[n] = words;
        words += SGX_DRAW_STATE + (uint64_t)scene->vertices[n] * SGX_DRAW_VERTEX;
    }
    if (words != scene->draw_words) {
        return -EINVAL;
    }
    scene->draw_capacity = scene->draw_count;
    scene->word_capacity = scene->draw_words;
    return 0;
}

static int sgx_post_load(Psp2Sgx *s, int version_id)
{
    for (unsigned core = 1; core <= SGX_NCORES; core++) {
        for (unsigned pipe = 0; pipe < SGX_NPIPES; pipe++) {
            sgx_dm_slot_compute(s, core, pipe);
        }
    }
    s->exec.ta_executing = s->ta_failed = false;
    if (version_id < 6) {
        s->isp_status = 0;
    }
    if (version_id < 20) {
        memset(s->ptla, 0, sizeof(s->ptla));
    }
    if (s->isp_status > 3) {
        return -EINVAL;
    }
    if (version_id < 4) {
        s->exec.pbe_pending = s->exec.pbe_sideband = s->exec.pbe_flags = 0;
        memset(s->exec.pbe_words, 0, sizeof(s->exec.pbe_words));
    }
    if (s->exec.pbe_pending > 1) {
        return -EINVAL;
    }
    if (version_id < 2) {
        s->ta_pc = s->ta_directory = s->ta_status = s->ta_state_count = 0;
        memset(s->ta_sa, 0, sizeof(s->ta_sa));
        memset(s->ta_state, 0, sizeof(s->ta_state));
        s->ta_vertex_count = s->ta_index_count = 0;
        memset(s->ta_vertex_pa, 0, sizeof(s->ta_vertex_pa));
        memset(s->ta_vertex_task, 0, sizeof(s->ta_vertex_task));
    }
    if (version_id < 3) {
        s->ta_next_pc = s->ta_clip_count = s->ta_draw_state_count = 0;
        memset(s->ta_clip, 0, sizeof(s->ta_clip));
        memset(s->ta_draw_state, 0, sizeof(s->ta_draw_state));
    }
    if (version_id < 8) {
        memset(s->pds_core, 0, sizeof(s->pds_core));
        memset(s->exec.thread_core, 0, sizeof(s->exec.thread_core));
        memset(s->exec.thread_pipe, 0, sizeof(s->exec.thread_pipe));
        /* Version 7 could not represent event-task ownership.  Treat every
         * service pipe as idle until the next real event dispatch. */
        for (unsigned pipe = 0; pipe < ARRAY_SIZE(sgx_service_event_reg); pipe++) {
            s->regs[sgx_service_event_reg[pipe] / 4] = SGX_SERV_EVENT_EMPTY;
            for (unsigned core = 0; core < SGX_NCORES; core++) {
                s->regs[(SGX_CORE_BANK(core) + sgx_service_event_reg[pipe]) / 4] =
                    SGX_SERV_EVENT_EMPTY;
            }
        }
        for (unsigned core = 0; core < SGX_NCORES; core++) {
            uint32_t value = s->regs[(SGX_CORE_BANK(core) + SGX_EVENT_TIMER) / 4];
            int64_t period = sgx_event_period_ns(value);

            s->event_deadline[core] = (value & SGX_EVENT_TIMER_ENABLE) && period ?
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period : INT64_MAX;
        }
        sgx_event_timer_schedule(s);
    }
    if (version_id < 16) {
        /* Only event tasks were ever given a core before, so that is what a slot held. */
        memset(s->exec.thread_dm, SGX_PDSSB3_DM_EVENT, sizeof(s->exec.thread_dm));
    }
    if (version_id < 19) {
        /* Every pipe shared the one SA, which loaded as core 0's pipe 0. */
        for (unsigned n = 1; n < SGX_NCORES * SGX_NPIPES; n++) {
            memcpy(s->sa[n / SGX_NPIPES][n % SGX_NPIPES], s->sa[0][0], sizeof(s->sa[0][0]));
        }
        memset(s->exec.thread_pa_is_sa, 0, sizeof(s->exec.thread_pa_is_sa));
    }
    for (unsigned n = 0; n < SGX_MAX_PDS; n++) {
        if (s->pds_core[n] > SGX_NCORES) {
            return -EINVAL;
        }
    }
    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        if (s->exec.thread_core[n] > SGX_NCORES ||
            (s->exec.thread_core[n] && s->exec.thread_pipe[n] >= SGX_NPIPES) ||
            s->exec.thread_pa_is_sa[n] > 1) {
            return -EINVAL;
        }
    }
    if (s->ta_status > 5 || s->ta_scene > SGX_MAX_SCENES ||
        (s->ta_scene == SGX_MAX_SCENES && s->ta_status != 1) ||
        s->ta_clip_count > SGX_MAX_VERTICES ||
        s->ta_draw_state_count > SGX_NREG || s->ta_state_count > SGX_NREG ||
        s->ta_vertex_count > SGX_MAX_VERTICES || s->ta_primitive > 4) {
        return -EINVAL;
    }
    for (unsigned n = 0; n < SGX_MAX_SCENES; n++) {
        if (sgx_scene_post_load(&s->scene[n])) {
            return -EINVAL;
        }
    }
    /* A held mutex names a running thread. */
    for (unsigned m = 0; m < ARRAY_SIZE(s->mutex_owner); m++) {
        bool valid = !s->mutex_owner[m];

        for (unsigned n = 0; n < SGX_MAX_THREADS && !valid; n++) {
            valid = s->exec.thread[n].active && s->exec.thread[n].id == s->mutex_owner[m];
        }
        if (!valid) {
            return -EINVAL;
        }
    }
    /* A running TA writes a scene no render waits for yet. */
    if ((s->ta_status == 1 || s->ta_status == 2) && s->ta_scene < SGX_MAX_SCENES &&
        s->scene[s->ta_scene].owned) {
        return -EINVAL;
    }
    s->irq_level = -1;
    sgx_update_irq(s);
    return s->pds_head < SGX_MAX_PDS && s->pds_count <= SGX_MAX_PDS ? 0 : -EINVAL;
}

static int psp2_sgx_post_load(void *opaque, int version_id)
{
    Psp2Sgx *s = opaque;
    int ret;

    sgx_quiesce(s);
    ret = sgx_post_load(s, version_id);
    if (!ret) {
        ret = sgx_slc_post_load(s);
    }
    sgx_unlock(s);
    return ret;
}

static int psp2_sgx_pre_save(void *opaque)
{
    /* A scene's draws are saved, so the vertices they are waiting for have to be
     * in them before the save. */
    if (!sgx_vertex_flush(opaque)) {
        return -EIO;
    }
    sgx_slc_pre_save(opaque);
    return 0;
}

static bool sgx_sa_shared(void *opaque, int version_id)
{
    return version_id < 19;
}

static const VMStateDescription vmstate_psp2_sgx = {
    .name = "psp2.sgx",
    .version_id = 21,
    .minimum_version_id = 14,
    .pre_load = psp2_sgx_pre_load,
    .post_load = psp2_sgx_post_load,
    .pre_save = psp2_sgx_pre_save,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2Sgx, SGX_SIZE / 4),
        /* Before version 19 one SA served every pipe; it loads as core 0's pipe 0. */
        {
            .name = "sa", .field_exists = sgx_sa_shared, .num = SGX_NREG,
            .info = &vmstate_info_uint32, .size = sizeof(uint32_t), .flags = VMS_ARRAY,
            .offset = offsetof(Psp2Sgx, sa),
        }, {
            .name = "sa", .version_id = 19, .num = SGX_NCORES * SGX_NPIPES * SGX_NREG,
            .info = &vmstate_info_uint32, .size = sizeof(uint32_t), .flags = VMS_ARRAY,
            .offset = offsetof(Psp2Sgx, sa),
        },
        VMSTATE_STRUCT_ARRAY(exec.thread, Psp2Sgx, SGX_MAX_THREADS, 1, vmstate_sgx_thread,
                             SgxThread),
        VMSTATE_UINT32_ARRAY(pds_exec, Psp2Sgx, SGX_MAX_PDS),
        VMSTATE_UINT32_ARRAY(pds_units, Psp2Sgx, SGX_MAX_PDS),
        VMSTATE_UINT32_ARRAY(pds_ir0, Psp2Sgx, SGX_MAX_PDS),
        VMSTATE_UINT32_ARRAY(pds_ir1, Psp2Sgx, SGX_MAX_PDS),
        VMSTATE_UINT32_ARRAY(pds_monitor, Psp2Sgx, SGX_MAX_PDS),
        VMSTATE_UINT32_ARRAY_V(pds_core, Psp2Sgx, SGX_MAX_PDS, 8),
        VMSTATE_UINT32_ARRAY_V(pds_sideband, Psp2Sgx, SGX_MAX_PDS, 14),
        VMSTATE_UINT32(pds_head, Psp2Sgx),
        VMSTATE_UINT32(pds_count, Psp2Sgx),
        VMSTATE_UINT32(exec.next_id, Psp2Sgx),
        VMSTATE_UINT32(rr, Psp2Sgx),
        VMSTATE_UINT32_ARRAY_V(mutex_owner, Psp2Sgx, 16, 14),
        VMSTATE_UINT8_ARRAY_V(exec.thread_core, Psp2Sgx, SGX_MAX_THREADS, 8),
        VMSTATE_UINT8_ARRAY_V(exec.thread_pipe, Psp2Sgx, SGX_MAX_THREADS, 8),
        VMSTATE_UINT8_ARRAY_V(exec.thread_dm, Psp2Sgx, SGX_MAX_THREADS, 16),
        VMSTATE_UINT8_ARRAY_V(exec.thread_pa_is_sa, Psp2Sgx, SGX_MAX_THREADS, 19),
        VMSTATE_UINT32_ARRAY_V(ptla, Psp2Sgx, SGX_PTLA_WORDS, 20),
        VMSTATE_UINT32_V(ta_pc, Psp2Sgx, 2),
        VMSTATE_UINT32_V(ta_directory, Psp2Sgx, 2),
        VMSTATE_UINT32_V(ta_status, Psp2Sgx, 2),
        VMSTATE_UINT32_V(ta_state_count, Psp2Sgx, 2),
        VMSTATE_UINT32_V(ta_vertex_count, Psp2Sgx, 2),
        VMSTATE_UINT32_V(ta_primitive, Psp2Sgx, 9),
        VMSTATE_UINT32_V(ta_next_pc, Psp2Sgx, 3),
        VMSTATE_UINT32_V(ta_clip_count, Psp2Sgx, 3),
        VMSTATE_UINT32_V(ta_draw_state_count, Psp2Sgx, 3),
        VMSTATE_UINT32_ARRAY_V(ta_clip, Psp2Sgx, SGX_MAX_VERTICES * 4, 3),
        VMSTATE_UINT32_ARRAY_V(ta_draw_state, Psp2Sgx, SGX_NREG, 3),
        VMSTATE_UINT32_ARRAY_V(ta_vertex_pa, Psp2Sgx, SGX_MAX_VERTICES * SGX_NREG, 2),
        VMSTATE_UINT32_ARRAY_V(ta_vertex_task, Psp2Sgx, SGX_MAX_VERTICES * 3, 2),
        VMSTATE_UINT32_ARRAY_V(ta_sa, Psp2Sgx, SGX_NREG, 2),
        VMSTATE_UINT32_ARRAY_V(ta_state, Psp2Sgx, SGX_NREG, 2),
        VMSTATE_UINT32_V(exec.pbe_pending, Psp2Sgx, 4),
        VMSTATE_UINT32_ARRAY_V(exec.pbe_words, Psp2Sgx, 6, 4),
        VMSTATE_UINT32_V(exec.pbe_sideband, Psp2Sgx, 4),
        VMSTATE_UINT32_V(exec.pbe_flags, Psp2Sgx, 4),
        VMSTATE_UINT32_V(isp_status, Psp2Sgx, 6),
        VMSTATE_UINT32_V(ta_scene, Psp2Sgx, 14),
        VMSTATE_STRUCT_SUB_ARRAY(scene, Psp2Sgx, 0, 4, 14, vmstate_sgx_scene, SgxScene),
        /* Version 17 raised SGX_MAX_SCENES from 4. */
        VMSTATE_STRUCT_SUB_ARRAY(scene, Psp2Sgx, 4, SGX_MAX_SCENES - 4, 17, vmstate_sgx_scene,
                                 SgxScene),
        VMSTATE_TIMER_PTR(timer, Psp2Sgx),
        VMSTATE_TIMER_PTR_V(event_timer, Psp2Sgx, 8),
        VMSTATE_INT64_ARRAY_V(event_deadline, Psp2Sgx, SGX_NCORES, 8),
        VMSTATE_BOOL_ARRAY_V(timer_pending, Psp2Sgx, SGX_NCORES, 15),
        /* Version 18: the system-level cache's lines, stores and requests. */
        VMSTATE_VBUFFER_ALLOC_UINT32(slc.blob, Psp2Sgx, 18, NULL, slc.blob_size),
        VMSTATE_BOOL_V(dpm_loads_blocked, Psp2Sgx, 21),
        VMSTATE_END_OF_LIST()
    }
};

void psp2_add_sgx(MemoryRegion *sysmem, qemu_irq *pic)
{
    Psp2Sgx *s = g_new0(Psp2Sgx, 1);

    sgx_device = s;
    sgx_slc_init(s);
    s->irq = pic[0x34 - 32];
    sgx_vertex_cache_init(s);
    s->renderer = psp2_sgx_vulkan_new();
    memory_listener_register(&sgx_ram_listener, &address_space_memory);
    qemu_mutex_init(&s->lock);
    qemu_cond_init(&s->cond);
    qemu_mutex_init(&s->texture_lock);
    qemu_event_init(&s->wake, false);
    s->irq_bh = qemu_bh_new(sgx_irq_bh, s);
    sgx_timers = iothread_create("psp2-sgx-timers", &error_fatal);
    s->timer = aio_timer_new(iothread_get_aio_context(sgx_timers), QEMU_CLOCK_VIRTUAL,
                             SCALE_NS, sgx_tick_timer, s);
    s->event_timer = aio_timer_new(iothread_get_aio_context(sgx_timers), QEMU_CLOCK_VIRTUAL,
                                   SCALE_NS, sgx_event_timer, s);
    memory_region_init_io(&s->iomem, NULL, &psp2_sgx_ops, s, "psp2.sgx", SGX_SIZE);
    memory_region_enable_lockless_io(&s->iomem);
    memory_region_add_subregion_overlap(sysmem, SGX_BASE, &s->iomem, 1);
    qemu_register_reset(psp2_sgx_reset, s);
    psp2_sgx_dev = s;
    vmstate_register(NULL, 0, &vmstate_psp2_sgx, s);
    s->running = runstate_is_running();
    qemu_add_vm_change_state_handler(psp2_sgx_vm_state_change, s);
    qemu_thread_create(&s->worker, "psp2.sgx", sgx_worker, s, QEMU_THREAD_DETACHED);
}
