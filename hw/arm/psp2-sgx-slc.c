/*
 * PlayStation Vita ("psp2") machine: the SGX's system-level cache (SLC)
 *
 * What the DevKit showed:
 *  - A GPU store reaches memory only through a flush. With nothing else running, stores sat in
 *    the SLC for the whole of a 500 ms wait and the CPU read the old contents.
 *  - A program's last store is no fence: a USSE store reaches the SLC some time after it issues,
 *    and a later store can get there first. The microkernel orders its stores before an event
 *    with IDF.
 *  - An invalidate drops the lines it selects, dirty ones included. A store that arrives after
 *    it starts a fresh line, and the next flush writes back only the bytes stored since.
 *  - A flush after the CPU wrote memory the GPU had stored to writes the GPU's bytes back over
 *    the CPU's.
 *  - MASTER_SLC_CTRL_FLUSH = 1, a bit with no field, completed nothing and raised no event.
 *
 * Model choices, not measurements:
 *  - Lines are 64 bytes with a dirty flag per byte, and only
 *    stores allocate: a GPU read sees the SLC's dirty bytes over memory, never an older clean
 *    copy. Nothing is evicted, so dirty bytes leave only through a flush.
 *  - A line remembers the data masters that stored to it, and a request by data master selects
 *    the lines one of them stored to. A USSE store takes its task's data master; the TA's writes
 *    (region headers, parameter pages) count as vertex, the render's (pixel back end,
 *    depth/stencil) as pixel. Each write takes its page's route (sgx_slc_route): past the
 *    SLC for a CACHECONSISTENT page under BYP_CC. The DPM's page-table links always go past
 *    it (SGX_SLC_DPM_TABLE).
 *  - A USSE store arrives 0.25-6 us after it issues, spread by address and order, and loads see
 *    stores still on their way. IDF lands the thread's stores at once.
 *  - Requests complete in order: a flush 0.5 us plus 4 ns per line it selects after the previous
 *    request, an invalidate 0.25 us. A flush writes back the selected lines that were dirty when
 *    it was requested; an invalidate drops the selected lines present when it completes.
 *  - MASTER_SLC_CTRL_BYPASS's BYP_CC sends writes to pages whose PTE has CACHECONSISTENT straight
 *    to memory (psp2-sgx.c sgx_slc_route). Sony's microkernel pages have it, so the Vita OS
 *    never has to flush for them.
 *
 * The machine's sgx-slc=off writes GPU stores straight to memory and completes requests at once.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "qemu/bitmap.h"
#include "qemu/lockable.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "psp2-sgx-internal.h"
#include "psp2-sgx-slc.h"

#define SLC_LINE                64
#define SLC_PAGE                4096

#define SLC_STORE_MIN_NS        250
#define SLC_STORE_SPREAD_NS     5750
#define SLC_FLUSH_NS            500
#define SLC_FLUSH_LINE_NS       4
#define SLC_INVAL_NS            250

/* MASTER_SLC_EVENT_STATUS bits, which also name a request's kind. */
#define SLC_EVENT_INVAL         0x1
#define SLC_EVENT_FLUSH         0x2
#define SLC_EVENT_FLUSH_INV     0x4

/* MASTER_SLC_CTRL_BYPASS fields psp2-sgx.c's sgx_slc_route() applies: ALL, DM_*, BYP_CC(_N). */
#define SLC_BYPASS_MODELLED     0x0c00000f

typedef struct SgxSlcLine {
    hwaddr pa;
    uint64_t dirty;             /* a bit per byte */
    uint64_t since;             /* the arrival that first dirtied it */
    uint8_t dm;                 /* SGX_SLC_* that stored to it */
    uint8_t data[SLC_LINE];
} SgxSlcLine;

#define SLC_PAGE_LINES          (SLC_PAGE / SLC_LINE)

/*
 * A 4 KiB page the SLC holds lines of, or stores on their way to: the table is kept by page,
 * so that a render's writes, a page's lines in a row, look it up once.
 */
typedef struct SgxSlcPage {
    hwaddr pa;
    unsigned refs;              /* its lines and the stores on their way to it */
    uint64_t present;           /* a bit per line held */
    SgxSlcLine line[SLC_PAGE_LINES];
} SgxSlcPage;

bool psp2_sgx_slc_off;

static bool slc_disabled(void)
{
    return psp2_sgx_slc_off;
}

static gpointer slc_page_key(hwaddr pa)
{
    return GUINT_TO_POINTER((guint)(pa / SLC_PAGE));
}

#define SLC_MAP_PAGES           (1u << 20)      /* the 32-bit physical address space */

/*
 * The words lock-free readers poll change only when their value does, so that a tile worker's
 * cached copy stays valid while other threads use the SLC.
 */
static void slc_busy_update(SgxSlc *c)
{
    const bool busy = c->line_count || c->stores->len;

    if (qatomic_read(&c->busy) != busy) {
        qatomic_set(&c->busy, busy);
    }
}

/* The lock-free page map sgx_slc_clean() reads: a page's bit is set while it holds lines. */
static void slc_map_page(SgxSlc *c, hwaddr pa, bool held)
{
    const hwaddr page = pa / SLC_PAGE;
    unsigned long *word = &c->page_map[BIT_WORD(page)];

    if (page < SLC_MAP_PAGES && !!(*word & BIT_MASK(page)) != held) {
        qatomic_set(word, *word ^ BIT_MASK(page));
    }
}

/* The page holding pa, created when asked for; NULL for none. */
static SgxSlcPage *slc_page(SgxSlc *c, hwaddr pa, bool create)
{
    const hwaddr base = pa & ~(hwaddr)(SLC_PAGE - 1);
    SgxSlcPage *page;

    if (c->last_page && c->last_page->pa == base) {
        return c->last_page;
    }
    page = g_hash_table_lookup(c->pages, slc_page_key(pa));
    if (!page && create) {
        page = g_new(SgxSlcPage, 1);
        page->pa = base;
        page->refs = 0;
        page->present = 0;
        g_hash_table_insert(c->pages, slc_page_key(pa), page);
        slc_map_page(c, pa, true);
    }
    if (page) {
        c->last_page = page;
    }
    return page;
}

/* A page's hold changes; it leaves the table, and the page map, when nothing holds it. */
static void slc_page_ref(SgxSlc *c, hwaddr pa, int delta)
{
    SgxSlcPage *page = slc_page(c, pa, delta > 0);

    page->refs += delta;
    if (!page->refs) {
        if (c->last_page == page) {
            c->last_page = NULL;
        }
        slc_map_page(c, pa, false);
        g_hash_table_remove(c->pages, slc_page_key(pa));
    }
}

/* A store on its way holds the pages it reaches, one or two. */
static void slc_store_ref(SgxSlc *c, const SgxSlcStore *st, int delta)
{
    slc_page_ref(c, st->pa, delta);
    if ((st->pa ^ (st->pa + st->size - 1)) / SLC_PAGE) {
        slc_page_ref(c, st->pa + st->size - 1, delta);
    }
}

/*
 * Without the lock: whether memory alone is what a GPU read of these bytes sees, their pages
 * holding no lines and no stores on their way. What else is pending, a store or request due
 * already included, changes only such pages.
 */
bool sgx_slc_clean(Psp2Sgx *s, hwaddr pa, unsigned length)
{
    SgxSlc *c = &s->slc;

    if (!qatomic_read(&c->busy) || !length) {
        return true;
    }
    for (hwaddr page = pa / SLC_PAGE; page <= (pa + length - 1) / SLC_PAGE; page++) {
        if (page >= SLC_MAP_PAGES ||
            (qatomic_read(&c->page_map[BIT_WORD(page)]) & BIT_MASK(page))) {
            return false;
        }
    }
    return true;
}

static SgxSlcLine *slc_line(SgxSlc *c, hwaddr pa, bool create)
{
    SgxSlcPage *page = slc_page(c, pa, create);
    const unsigned index = (pa & (SLC_PAGE - 1)) / SLC_LINE;
    SgxSlcLine *line;

    if (!page) {
        return NULL;
    }
    line = &page->line[index];
    if (!(page->present & (UINT64_C(1) << index))) {
        if (!create) {
            return NULL;
        }
        page->present |= UINT64_C(1) << index;
        page->refs++;
        c->line_count++;
        line->pa = pa & ~(hwaddr)(SLC_LINE - 1);
        line->dirty = 0;
        line->dm = 0;
        line->since = ++c->arrivals;
    }
    return line;
}

/* Line index of page leaves the SLC. The page may go with it. */
static void slc_line_remove(SgxSlc *c, SgxSlcPage *page, unsigned index)
{
    page->present &= ~(UINT64_C(1) << index);
    c->line_count--;
    slc_page_ref(c, page->pa, -1);
}

/* Bytes arriving in the SLC: they dirty their line, which the data master now selects too. */
static void slc_arrive(SgxSlc *c, hwaddr pa, const uint8_t *data, unsigned length, unsigned dm)
{
    while (length) {
        const unsigned offset = pa & (SLC_LINE - 1);
        const unsigned count = MIN(length, SLC_LINE - offset);
        SgxSlcLine *line = slc_line(c, pa, true);

        memcpy(line->data + offset, data, count);
        line->dirty |= (count == 64 ? UINT64_MAX : ((UINT64_C(1) << count) - 1)) << offset;
        line->dm |= dm;
        pa += count;
        data += count;
        length -= count;
    }
}

/*
 * Memory gets a line's dirty bytes, a run of them at a time: runs that continue one another
 * across a page's lines are gathered into run and written together (slc_write_run).
 */
typedef struct SlcRun {
    hwaddr pa;
    unsigned length;
    uint8_t data[SLC_PAGE];
} SlcRun;

static void slc_write_run(SlcRun *run)
{
    if (run->length) {
        address_space_write(&address_space_memory, run->pa, MEMTXATTRS_UNSPECIFIED, run->data,
                            run->length);
        run->length = 0;
    }
}

static unsigned slc_write_back(SgxSlcLine *line, SlcRun *run)
{
    unsigned written = 0;

    for (unsigned n = 0; n < SLC_LINE;) {
        unsigned end = n;

        if (!(line->dirty >> n & 1)) {
            n++;
            continue;
        }
        while (end < SLC_LINE && (line->dirty >> end & 1)) {
            end++;
        }
        if (run->length && run->pa + run->length != line->pa + n) {
            slc_write_run(run);
        }
        if (!run->length) {
            run->pa = line->pa + n;
        }
        memcpy(run->data + run->length, line->data + n, end - n);
        run->length += end - n;
        written += end - n;
        n = end;
    }
    line->dirty = 0;
    return written;
}

static void slc_land(SgxSlc *c, unsigned index)
{
    SgxSlcStore store = g_array_index(c->stores, SgxSlcStore, index);

    g_array_remove_index(c->stores, index);
    slc_arrive(c, store.pa, store.data, store.size, store.dm);
    slc_store_ref(c, &store, -1);
}

static const char *slc_kind_name(unsigned kind)
{
    return kind == SLC_EVENT_INVAL ? "invalidate" :
           kind == SLC_EVENT_FLUSH ? "flush" : "flush+invalidate";
}

static void slc_complete(Psp2Sgx *s, SgxSlc *c)
{
    const SgxSlcRequest r = c->request[0];
    GHashTableIter it;
    gpointer key, value;
    unsigned written = 0, dropped = 0, lines = 0;
    GPtrArray *done = g_ptr_array_new();
    g_autofree SlcRun *run = g_new(SlcRun, 1);

    memmove(c->request, c->request + 1, --c->requests * sizeof(c->request[0]));
    run->length = 0;
    g_hash_table_iter_init(&it, c->pages);
    while (g_hash_table_iter_next(&it, &key, &value)) {
        SgxSlcPage *page = value;
        uint64_t left = 0;

        for (uint64_t present = page->present; present; present &= present - 1) {
            SgxSlcLine *line = &page->line[ctz64(present)];

            if (!(line->dm & r.dm)) {
                continue;
            }
            if (r.kind != SLC_EVENT_INVAL && line->since <= r.arrivals) {
                written += slc_write_back(line, run);
            }
            if (r.kind != SLC_EVENT_FLUSH) {
                dropped += ctpop64(line->dirty);
                line->dirty = 0;
            }
            if (!line->dirty) {
                left |= present & -present;
                lines++;
            }
        }
        slc_write_run(run);
        if (left) {
            /* removed below: a page leaves the table with its last line */
            g_ptr_array_add(done, page);
            g_ptr_array_add(done, (gpointer)(uintptr_t)left);
        }
    }
    for (unsigned n = 0; n < done->len; n += 2) {
        SgxSlcPage *page = g_ptr_array_index(done, n);
        uint64_t left = (uintptr_t)g_ptr_array_index(done, n + 1);

        for (; left; left &= left - 1) {
            slc_line_remove(c, page, ctz64(left));
        }
    }
    g_ptr_array_free(done, true);
    slc_busy_update(c);
    qatomic_or(&s->regs[SGX_MASTER_SLC_EVENT_STATUS / 4], r.kind);
    if (dropped) {
        c->dropped_bytes += dropped;
        if (c->drop_reports < 32 || !(c->drop_reports & 1023)) {
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: SLC %s (data masters %x) dropped %u dirty "
                          "bytes GPU stores had not written back (%" PRIu64 " so far, report %u)\n",
                          slc_kind_name(r.kind), r.dm, dropped, c->dropped_bytes,
                          c->drop_reports + 1);
        }
        c->drop_reports++;
    }
}

/*
 * Everything due by now, in time order: a store that arrives after an invalidate completes
 * survives it, one that arrives before does not.
 */
static void slc_advance(Psp2Sgx *s, SgxSlc *c, int64_t now)
{
    for (;;) {
        int64_t store = INT64_MAX, request = c->requests ? c->request[0].done : INT64_MAX;
        unsigned first = 0;

        for (unsigned n = 0; n < c->stores->len; n++) {
            SgxSlcStore *st = &g_array_index(c->stores, SgxSlcStore, n);

            if (st->due < store) {
                store = st->due;
                first = n;
            }
        }
        if (MIN(store, request) > now) {
            break;
        }
        if (store <= request) {
            slc_land(c, first);
        } else {
            slc_complete(s, c);
        }
    }
    slc_busy_update(c);
}

void sgx_slc_update(Psp2Sgx *s)
{
    SgxSlc *c = &s->slc;

    if (slc_disabled()) {
        return;
    }
    QEMU_LOCK_GUARD(&c->lock);
    slc_advance(s, c, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

bool sgx_slc_enabled(void)
{
    return !slc_disabled();
}

void sgx_slc_write(Psp2Sgx *s, hwaddr pa, const uint8_t *data, unsigned length, unsigned dm)
{
    SgxSlc *c = &s->slc;

    QEMU_LOCK_GUARD(&c->lock);
    slc_advance(s, c, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    slc_arrive(c, pa, data, length, dm);
    slc_busy_update(c);
}

void sgx_slc_write_many(Psp2Sgx *s, const SgxWrite *w, unsigned n, unsigned dm)
{
    SgxSlc *c = &s->slc;

    QEMU_LOCK_GUARD(&c->lock);
    slc_advance(s, c, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    for (unsigned i = 0; i < n; i++) {
        slc_arrive(c, w[i].pa, w[i].data, w[i].length, dm);
    }
    slc_busy_update(c);
}

void sgx_slc_store(Psp2Sgx *s, const SgxThread *t, unsigned dm, hwaddr pa, uint32_t value,
                   unsigned size)
{
    SgxSlc *c = &s->slc;
    SgxSlcStore store = { .pa = pa, .thread = t->id, .size = size, .dm = dm };
    uint64_t spread;

    QEMU_LOCK_GUARD(&c->lock);
    store.order = ++c->issued;
    /* A fixed spread by address and issue order, so a run repeats. */
    spread = (pa ^ store.order * 0x9e3779b97f4a7c15ull) * 0xff51afd7ed558ccdull;
    spread ^= spread >> 33;
    store.due = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SLC_STORE_MIN_NS +
                spread % SLC_STORE_SPREAD_NS;
    stl_le_p(store.data, value);
    g_array_append_val(c->stores, store);
    slc_store_ref(c, &store, 1);
    slc_busy_update(c);
}

/* IDF: the thread waits until its stores are in the SLC. */
void sgx_slc_fence(Psp2Sgx *s, const SgxThread *t)
{
    SgxSlc *c = &s->slc;

    if (slc_disabled()) {
        return;
    }
    QEMU_LOCK_GUARD(&c->lock);
    slc_advance(s, c, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    for (;;) {
        unsigned first = UINT_MAX;

        for (unsigned n = 0; n < c->stores->len; n++) {
            SgxSlcStore *st = &g_array_index(c->stores, SgxSlcStore, n);

            if (st->thread == t->id &&
                (first == UINT_MAX ||
                 st->order < g_array_index(c->stores, SgxSlcStore, first).order)) {
                first = n;
            }
        }
        if (first == UINT_MAX) {
            break;
        }
        slc_land(c, first);
    }
    slc_busy_update(c);
}

/* A GPU read: the SLC's dirty bytes, then stores on their way in issue order, over memory. */
void sgx_slc_read(Psp2Sgx *s, hwaddr pa, uint8_t *data, unsigned length)
{
    SgxSlc *c = &s->slc;
    const hwaddr end = pa + length;

    QEMU_LOCK_GUARD(&c->lock);
    slc_advance(s, c, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    for (hwaddr page = pa & ~(hwaddr)(SLC_PAGE - 1); page < end; page += SLC_PAGE) {
        if (!slc_page(c, page, false)) {
            continue;
        }
        for (hwaddr at = MAX(page, pa & ~(hwaddr)(SLC_LINE - 1));
             at < MIN(page + SLC_PAGE, end); at += SLC_LINE) {
            SgxSlcLine *line = slc_line(c, at, false);

            if (!line) {
                continue;
            }
            const hwaddr first = MAX(pa, line->pa);
            const hwaddr last_byte = MIN(end, line->pa + SLC_LINE);

            sgx_slc_overlay(data + first - pa, line->data, line->dirty,
                            first - line->pa, last_byte - first);
        }
    }
    sgx_slc_overlay_pending(data, pa, length,
                            (const SgxSlcStore *)c->stores->data,
                            c->stores->len);
}

/* A write to MASTER_SLC_CTRL_INVAL, _FLUSH or _FLUSH_INV. */
void sgx_slc_request(Psp2Sgx *s, uint32_t reg, uint32_t value)
{
    SgxSlc *c = &s->slc;
    const unsigned kind = reg == SGX_MASTER_SLC_CTRL_INVAL ? SLC_EVENT_INVAL :
                          reg == SGX_MASTER_SLC_CTRL_FLUSH ? SLC_EVENT_FLUSH : SLC_EVENT_FLUSH_INV;
    /* INVAL takes ALL in bit 0 and the data masters in bits 1..3; the flushes bits 4..7. */
    const unsigned bits = kind == SLC_EVENT_INVAL ? value & 0xf : value >> 4 & 0xf;
    const unsigned dm = bits & 1 ? SGX_SLC_ALL : bits >> 1;
    const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    SgxSlcRequest *r;
    unsigned selected = 0;

    if (!dm) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: SLC %s 0x%x selects nothing: no request, no "
                      "event\n", slc_kind_name(kind), value);
        return;
    }
    if (slc_disabled()) {
        qatomic_or(&s->regs[SGX_MASTER_SLC_EVENT_STATUS / 4], kind);
        return;
    }
    QEMU_LOCK_GUARD(&c->lock);
    slc_advance(s, c, now);
    if (c->requests == SGX_SLC_REQUESTS) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: more than %u SLC requests pending\n",
                      SGX_SLC_REQUESTS);
        slc_complete(s, c);
    }
    if (kind != SLC_EVENT_INVAL) {
        GHashTableIter it;
        gpointer key, entry;

        g_hash_table_iter_init(&it, c->pages);
        while (g_hash_table_iter_next(&it, &key, &entry)) {
            const SgxSlcPage *page = entry;

            for (uint64_t present = page->present; present; present &= present - 1) {
                selected += (page->line[ctz64(present)].dm & dm) != 0;
            }
        }
    }
    r = &c->request[c->requests++];
    r->kind = kind;
    r->dm = dm;
    r->arrivals = c->arrivals;
    r->done = MAX(now, c->requests > 1 ? r[-1].done : now) +
              (kind == SLC_EVENT_INVAL ? SLC_INVAL_NS :
               SLC_FLUSH_NS + (int64_t)selected * SLC_FLUSH_LINE_NS);
    slc_busy_update(c);
}

/* MASTER_SLC_CTRL_BYPASS: the requestor and core bypasses are not modelled. */
void sgx_slc_bypass(Psp2Sgx *s, uint32_t value)
{
    if (value & ~SLC_BYPASS_MODELLED) {
        qemu_log_mask(LOG_UNIMP, "psp2.sgx: MASTER_SLC_CTRL_BYPASS 0x%08x: requestor or core "
                      "bypass not modelled\n", value);
    }
}

/* A reset (the device's, or MASTER_SOFT_RESET's SLC bit) loses the SLC's contents. */
void sgx_slc_reset(Psp2Sgx *s)
{
    SgxSlc *c = &s->slc;

    QEMU_LOCK_GUARD(&c->lock);
    g_hash_table_remove_all(c->pages);
    c->last_page = NULL;
    c->line_count = 0;
    bitmap_zero(c->page_map, SLC_MAP_PAGES);
    g_array_set_size(c->stores, 0);
    c->requests = 0;
    slc_busy_update(c);
}

void sgx_slc_init(Psp2Sgx *s)
{
    SgxSlc *c = &s->slc;

    qemu_mutex_init(&c->lock);
    c->pages = g_hash_table_new_full(g_direct_hash, g_direct_equal, NULL, g_free);
    c->stores = g_array_new(false, false, sizeof(SgxSlcStore));
    c->page_map = bitmap_new(SLC_MAP_PAGES);
}

/*
 * Migration: the lines, the stores on their way and the requests, as one little-endian blob.
 * Its layout: counts of the three, then each line (pa, dirty, since, dm, data), each store (due,
 * order, pa, thread, size, dm, data) and each request (done, arrivals, kind, dm), then the
 * arrival and issue counters.
 */
#define SLC_BLOB_LINE   (8 + 8 + 8 + 1 + SLC_LINE)
#define SLC_BLOB_STORE  (8 + 8 + 8 + 4 + 1 + 1 + 4)
#define SLC_BLOB_REQ    (8 + 8 + 1 + 1)

void sgx_slc_pre_save(Psp2Sgx *s)
{
    SgxSlc *c = &s->slc;
    GHashTableIter it;
    gpointer key, value;
    uint8_t *p;

    QEMU_LOCK_GUARD(&c->lock);
    g_free(c->blob);
    c->blob_size = 12 + 16 + c->line_count * SLC_BLOB_LINE +
                   c->stores->len * SLC_BLOB_STORE + c->requests * SLC_BLOB_REQ;
    p = c->blob = g_malloc0(c->blob_size);
    stl_le_p(p, c->line_count);
    stl_le_p(p + 4, c->stores->len);
    stl_le_p(p + 8, c->requests);
    p += 12;
    g_hash_table_iter_init(&it, c->pages);
    while (g_hash_table_iter_next(&it, &key, &value)) {
        const SgxSlcPage *page = value;

        for (uint64_t present = page->present; present; present &= present - 1) {
            const SgxSlcLine *line = &page->line[ctz64(present)];

            stq_le_p(p, line->pa);
            stq_le_p(p + 8, line->dirty);
            stq_le_p(p + 16, line->since);
            p[24] = line->dm;
            memcpy(p + 25, line->data, SLC_LINE);
            p += SLC_BLOB_LINE;
        }
    }
    for (unsigned n = 0; n < c->stores->len; n++) {
        const SgxSlcStore *st = &g_array_index(c->stores, SgxSlcStore, n);

        stq_le_p(p, st->due);
        stq_le_p(p + 8, st->order);
        stq_le_p(p + 16, st->pa);
        stl_le_p(p + 24, st->thread);
        p[28] = st->size;
        p[29] = st->dm;
        memcpy(p + 30, st->data, 4);
        p += SLC_BLOB_STORE;
    }
    for (unsigned n = 0; n < c->requests; n++) {
        stq_le_p(p, c->request[n].done);
        stq_le_p(p + 8, c->request[n].arrivals);
        p[16] = c->request[n].kind;
        p[17] = c->request[n].dm;
        p += SLC_BLOB_REQ;
    }
    stq_le_p(p, c->arrivals);
    stq_le_p(p + 8, c->issued);
}

int sgx_slc_post_load(Psp2Sgx *s)
{
    SgxSlc *c = &s->slc;
    const uint8_t *p = c->blob;
    unsigned lines, stores, requests;
    int ret = -EINVAL;

    sgx_slc_reset(s);
    QEMU_LOCK_GUARD(&c->lock);
    if (!p || !c->blob_size) {
        ret = 0;                /* a stream from before the SLC model: an empty SLC */
        goto out;
    }
    if (c->blob_size < 12) {
        goto out;
    }
    lines = ldl_le_p(p);
    stores = ldl_le_p(p + 4);
    requests = ldl_le_p(p + 8);
    if (requests > SGX_SLC_REQUESTS || stores > 1u << 20 || lines > 1u << 24 ||
        c->blob_size != 12 + 16 + (uint64_t)lines * SLC_BLOB_LINE +
                        (uint64_t)stores * SLC_BLOB_STORE + requests * SLC_BLOB_REQ) {
        goto out;
    }
    p += 12;
    for (unsigned n = 0; n < lines; n++, p += SLC_BLOB_LINE) {
        SgxSlcLine *line = slc_line(c, ldq_le_p(p), true);

        if (line->pa != ldq_le_p(p)) {
            goto out;
        }
        line->dirty = ldq_le_p(p + 8);
        line->since = ldq_le_p(p + 16);
        line->dm = p[24];
        memcpy(line->data, p + 25, SLC_LINE);
    }
    for (unsigned n = 0; n < stores; n++, p += SLC_BLOB_STORE) {
        SgxSlcStore st = {
            .due = ldq_le_p(p), .order = ldq_le_p(p + 8), .pa = ldq_le_p(p + 16),
            .thread = ldl_le_p(p + 24), .size = p[28], .dm = p[29],
        };

        if (st.size != 1 && st.size != 2 && st.size != 4) {
            goto out;
        }
        memcpy(st.data, p + 30, 4);
        g_array_append_val(c->stores, st);
        slc_store_ref(c, &st, 1);
    }
    for (unsigned n = 0; n < requests; n++, p += SLC_BLOB_REQ) {
        c->request[n].done = ldq_le_p(p);
        c->request[n].arrivals = ldq_le_p(p + 8);
        c->request[n].kind = p[16];
        c->request[n].dm = p[17];
        if (!c->request[n].dm || (c->request[n].kind != SLC_EVENT_INVAL &&
                                  c->request[n].kind != SLC_EVENT_FLUSH &&
                                  c->request[n].kind != SLC_EVENT_FLUSH_INV)) {
            goto out;
        }
    }
    c->requests = requests;
    c->arrivals = ldq_le_p(p);
    c->issued = ldq_le_p(p + 8);
    ret = 0;
out:
    g_clear_pointer(&c->blob, g_free);
    c->blob_size = 0;
    slc_busy_update(c);
    return ret;
}
