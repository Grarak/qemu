/* Private interfaces between the Vita SGX register, PDS, USSE and scene engines. */
#ifndef PSP2_SGX_INTERNAL_H
#define PSP2_SGX_INTERNAL_H
#include "qemu/timer.h"
#include "system/memory.h"
#include "hw/core/irq.h"
#include "psp2-sgx-vulkan.h"
#include "psp2-sgx-shader.h"
#include "psp2-sgx-region.h"

#define SGX_BASE                0xE8400000
#define SGX_SIZE                0x20000
#define SGX_CORE_BANK(core)     (0x8000 + (core) * 0x4000)
#define SGX_NCORES              4

#define SGX_EVENT_HOST_CLEAR2   0x0114
#define SGX_EVENT_STATUS2       0x0118
#define SGX_EVENT_STATUS        0x012C
#define SGX_EVENT_HOST_CLEAR    0x0134
#define SGX_TE_RGNHDR_INIT      0x0380
#define SGX_DPM_TASK_STATE      0x0694
#define SGX_USE_CODE_BASE0      0x0A0C
#define SGX_OTHER_PDS_EXEC      0x0A68
#define SGX_OTHER_PDS_DATA      0x0A6C
#define SGX_EVENT_PDS_ENABLE    0x0A58
#define SGX_EVENT_KICK2         0x0AC0
#define SGX_EVENT_KICK          0x0AC8
#define SGX_EVENT_TIMER         0x0ACC
#define SGX_USE0_SERV_EVENT     0x0B10
#define SGX_USE1_SERV_EVENT     0x0B1C
#define SGX_USE2_SERV_EVENT     0x0B90
#define SGX_USE3_SERV_EVENT     0x0B9C
#define SGX_USE_SPRV            0x0BA0
#define SGX_BIF_DIR_LIST_BASE1  0x0C38
#define SGX_BIF_BANK0           0x0C78
#define SGX_BIF_DIR_LIST_BASE0  0x0C84

#define SGX_STATUS2_TE_RGNHDR_INIT_COMPLETE 0x20
#define SGX_EVENT_TIMER_STATUS  0x20000000
#define SGX_EVENT_TIMER_ENABLE  0x01000000
#define SGX_EVENT_TIMER_VALUE   0x00ffffff
#define SGX_SERV_EVENT_EMPTY    0x00010000
#define SGX_SERV_EVENT_COUNT    0x0000ffff
#define SGX_IR0_TIMER           0x2
#define SGX_IR1_SWEVENT         0x40

#define SGX_MAX_THREADS         16
#define SGX_MAX_PDS             32
#define SGX_PDS_CODE_WORDS      256         /* a TA state program's instruction bound */
#define SGX_NREG                128
#define SGX_MAX_VERTICES         16384
#define SGX_THREAD_QUANTUM      500         /* USSE instructions before the next thread */
#define SGX_SLICE               4096        /* USSE instructions per tick */
#define SGX_TICK_NS             (100 * SCALE_US)
#define SGX_CLOCK_HZ            111000000

typedef struct SgxThread {
    uint8_t active;
    uint8_t cbase;
    uint8_t p[4];               /* predicates p0..p3 */
    uint8_t monitor;            /* USE_GLOBCOM counter bumped when the thread ends, 0 for none */
    int32_t next_phase;         /* instruction index of the next phase, -1 for none */
    uint32_t pc;                /* instruction index in code base cbase */
    uint32_t lnk;
    uint32_t idx[3];            /* index registers: 1 = i.l, 2 = i.h */
    uint32_t id;
    uint32_t r[SGX_NREG];
    uint32_t o[SGX_NREG];
    uint32_t pa[SGX_NREG];
    uint32_t fpi[16];           /* FPINTERNAL i0..i3, four float lanes each */
} SgxThread;

/*
 * A retained draw's words: its SGX_DRAW_STATE TA state words, then an
 * SgxVertexOutput for each vertex. The bounds limit host storage; the device's
 * limit is its parameter buffer.
 */
#define SGX_DRAW_STATE 24
#define SGX_DRAW_VERTEX (4 + SGX_VERTEX_VARYINGS)
#define SGX_MAX_DRAWS 4096
#define SGX_MAX_DRAW_WORDS (1u << 24)
#define SGX_MULTI_CONTROL 3072
/* Parameter pages holding SGX_MAX_DRAWS draws' records and their control stream. */
#define SGX_SCENE_PAGES 160

#define SGX_PIXEL_ITERATORS 4
#define SGX_PIXEL_TEXTURES 3    /* at most SGX_FRAGMENT_TEXTURES, checked in the raster */

typedef struct SgxPixelInputs {
    /* Each DOUTT's texture state words and its FCONV, in the order the PDS issues them. */
    uint32_t texture[SGX_PIXEL_TEXTURES][4];
    uint8_t conversion[SGX_PIXEL_TEXTURES];
    unsigned textures, iterators;
    bool minpack;
    /* Each iterator issue in PDS order: its DOUTI word, TAGSIZE and ITRSIZE words. */
    uint32_t douti[SGX_PIXEL_ITERATORS];
    uint8_t tag_size[SGX_PIXEL_ITERATORS], itr_size[SGX_PIXEL_ITERATORS];
} SgxPixelInputs;

typedef struct Psp2Sgx {
    MemoryRegion iomem;
    QEMUTimer *timer;
    qemu_irq irq;
    int irq_level; /* derived from event status and host masks */
    uint32_t regs[SGX_SIZE / 4];
    uint32_t sa[SGX_NREG];      /* secondary attributes of core 0's pipe */
    SgxThread thread[SGX_MAX_THREADS];
    uint32_t pds_exec[SGX_MAX_PDS];
    uint32_t pds_units[SGX_MAX_PDS];
    uint32_t pds_ir0[SGX_MAX_PDS];
    uint32_t pds_ir1[SGX_MAX_PDS];
    uint32_t pds_monitor[SGX_MAX_PDS];
    uint32_t pds_core[SGX_MAX_PDS]; /* zero for non-event work, otherwise core + 1 */
    uint32_t pds_head;
    uint32_t pds_count;
    uint8_t thread_core[SGX_MAX_THREADS];
    uint8_t thread_pipe[SGX_MAX_THREADS];
    /* The task's USE data master (SGX_PDSSB3_DM_*), which picks its service register. */
    uint8_t thread_dm[SGX_MAX_THREADS];
    QEMUTimer *event_timer;
    int64_t event_deadline[SGX_NCORES];
    /* A timer task is queued for this core and has not run: its event is already raised. */
    bool timer_pending[SGX_NCORES];
    uint32_t next_id;
    uint32_t rr;
    uint32_t ta_pc, ta_directory, ta_status;
    /* A VDM kick that arrived while the retained scene waits for the ISP. */
    uint32_t ta_kick_pending, ta_kick_pc, ta_kick_directory;
    uint32_t ta_sa[SGX_NREG], ta_state[SGX_NREG], ta_state_count;
    /* Synchronous control-task execution context; never live across a tick. */
    bool ta_executing, ta_failed;
    uint32_t ta_export_words;
    uint32_t ta_vertex_count, ta_primitive;
    uint32_t ta_next_pc, ta_clip_count, ta_draw_state_count;
    uint32_t ta_clip[SGX_MAX_VERTICES * 4], ta_draw_state[SGX_NREG];
    uint32_t ta_vertex_pa[SGX_MAX_VERTICES * SGX_NREG];
    uint32_t ta_vertex_task[SGX_MAX_VERTICES * 3];
    /* PA words every vertex's PDS program loaded, as SgxVertexProgram.primary. */
    uint32_t ta_vertex_pa_loaded[4];
    /*
     * The vertex PDS program of the index list being decoded, fetched once and run
     * for each of its vertices. The hardware's PDS cache holds the program a draw's
     * vertices share, and the control stream cannot rewrite it inside its own list;
     * the fetch is dropped whenever a list starts, and whenever the exec address,
     * data size or MMU directory differs from the one held.
     */
    bool pds_fetch_valid;
    uint32_t pds_fetch_exec, pds_fetch_units, pds_fetch_directory;
    uint32_t pds_fetch_ds[2][64];
    uint32_t pds_fetch_code[SGX_PDS_CODE_WORDS];
    unsigned pds_fetch_code_words;
    /* Decoded vertex tasks by entry address; not guest state. */
    GHashTable *vertex_programs;
    /*
     * Vertex jobs the TA has tiled and the device has not run yet, dispatched
     * together when the scene closes. Not guest state: the draws they belong to
     * are already in the scene, and a flush fills in their vertices.
     */
    GArray *vertex_jobs;
    uint64_t vertex_job_bytes;
    uint32_t pbe_pending, pbe_words[6], pbe_sideband, pbe_flags;
    uint32_t scene_owned, scene_context, scene_directory, scene_page_count;
    /* The scene's parameter pages in allocation order; the first holds its control stream. */
    uint32_t scene_pages[SGX_SCENE_PAGES];
    uint32_t isp_status;
    /*
     * Retained draws. Draw n's words start at ta_draw_offset[n] in ta_draw; the
     * capacities are allocation sizes, not guest state.
     */
    uint32_t ta_draw_count, ta_draw_words;
    uint32_t *ta_draw, *ta_draw_offset, *ta_draw_vertices, *ta_draw_primitive;
    uint32_t ta_draw_capacity, ta_draw_word_capacity;
    int trace;
    bool state_trace;
    bool event_log;             /* PSP2_SGX_EVENTLOG: one line per microkernel event, guest time */
    Psp2SgxVulkan *renderer;    /* host rendering, NULL when disabled; not guest state */
    int64_t next_trace_ns;      /* diagnostic only, not guest state */
    GHashTable *traced_interfaces;  /* raster interfaces already traced; diagnostic only */
} Psp2Sgx;

/* Level 1: events, register and memory writes, stopped threads. Level 2: every instruction too. */
#define TRACE(s, ...) do { if ((s)->trace) { fprintf(stderr, __VA_ARGS__); } } while (0)
#define TRACE2(s, ...) do { if ((s)->trace >= 2) { fprintf(stderr, __VA_ARGS__); } } while (0)
/* Debugging only, with PSP2_SGX_EVENTLOG set: the events between a kick and a render, timed. */
void sgx_event_log(Psp2Sgx *s, const char *fmt, ...) G_GNUC_PRINTF(2, 3);
#define EVENTLOG(s, ...) do { if ((s)->event_log) { sgx_event_log((s), __VA_ARGS__); } } while (0)

void sgx_schedule(Psp2Sgx *s);
bool sgx_xlate(Psp2Sgx *s, uint32_t va, hwaddr *pa, const char *what);
bool sgx_vread(Psp2Sgx *s, uint32_t va, unsigned n, uint32_t *val, const char *what);
bool sgx_vwrite(Psp2Sgx *s, uint32_t va, unsigned n, uint32_t val, const char *what);
/*
 * Consecutive device-virtual bytes, or little-endian words, with one translation
 * per 4 KB page rather than one per word. The SGX reads a task's instructions, a
 * PDS program and a vertex's attributes as contiguous runs.
 */
bool sgx_vread_bytes(Psp2Sgx *s, uint32_t va, void *out, unsigned bytes, const char *what);
bool sgx_vread_words(Psp2Sgx *s, uint32_t va, uint32_t *out, unsigned words, const char *what);
/* Decoded vertex tasks kept across draws; see sgx_vertex_cached(). */
void sgx_vertex_cache_init(Psp2Sgx *s);
void sgx_vertex_cache_clear(Psp2Sgx *s);
/*
 * Run every vertex job the TA has queued, filling in the draws that are waiting
 * for them, or drop them along with the scene that holds their draws.
 */
bool sgx_vertex_flush(Psp2Sgx *s);
void sgx_vertex_discard(Psp2Sgx *s);
void sgx_queue_pds(Psp2Sgx *s, uint32_t exec, uint32_t units, uint32_t ir0,
                   uint32_t ir1, unsigned core);
void sgx_update_irq(Psp2Sgx *s);
void sgx_reg_write(Psp2Sgx *s, uint32_t off, uint32_t val, bool host);
void sgx_service_end(Psp2Sgx *s, SgxThread *t);
void sgx_step(Psp2Sgx *s, SgxThread *t);
bool sgx_run_pds(Psp2Sgx *s, uint32_t exec, uint32_t units, uint32_t ir0, uint32_t ir1,
                 uint32_t monitor, unsigned core, bool if0, bool if1,
                 uint32_t *task, SgxPixelInputs *pixel);
/* Runs a TA state or vertex PDS program; a vertex's IR0 is its index and IR1 its wrap count. */
bool sgx_ta_state(Psp2Sgx *s, uint32_t exec, uint32_t info, bool vertex, uint32_t vertex_index,
                  uint32_t wrap_count);
bool sgx_ta_vertices(Psp2Sgx *s, uint32_t head);
/* Starts the TA on the VDM stream at pc through the given page directory. */
void sgx_ta_start(Psp2Sgx *s, uint32_t directory, uint32_t pc);
/*
 * Region-header arrays as TE_AA (0x204), TE_MTILE1/2 (0x208/0x20c), TE_SCREEN
 * (0x210) and the stride (0x214) program them.
 */
bool sgx_region_layout(Psp2Sgx *s, SgxRegionLayout *layout);

bool sgx_region_init(Psp2Sgx *s);
void sgx_ta_tick(Psp2Sgx *s);
void sgx_isp_tick(Psp2Sgx *s);

/* ISP helper: queues one draw, its native record at the given address, on the
 * renderer's current frame, limited to the x, y, width and height scissor. The
 * caller selects the 3D MMU, validates the control stream and preserves TA
 * registers. */
bool sgx_raster_draw(Psp2Sgx *s, unsigned draw, uint32_t record, const uint32_t scissor[4],
                     bool f16_target);

/*
 * Reads the texture that four texture state words describe through the current
 * directory and returns its sgx_texture_decode() texels, freed with g_free().
 */
uint8_t *sgx_texture_load(Psp2Sgx *s, const uint32_t words[4], SgxTextureLayout *layout,
                          Error **errp);

static inline uint32_t *sgx_draw_state(Psp2Sgx *s, unsigned draw)
{
    return s->ta_draw + s->ta_draw_offset[draw];
}

/* A retained vertex: its clip position, then its output words. */
static inline uint32_t *sgx_draw_vertex(Psp2Sgx *s, unsigned draw, unsigned vertex)
{
    return sgx_draw_state(s, draw) + SGX_DRAW_STATE + vertex * SGX_DRAW_VERTEX;
}

static inline unsigned sgx_scene_control(Psp2Sgx *s)
{
    return s->ta_draw_count == 1 && sgx_draw_state(s, 0)[19] == 0x04001000 ? 64 :
           SGX_MULTI_CONTROL;
}
#endif
