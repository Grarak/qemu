/* Private interfaces between the Vita SGX register, PDS, USSE and scene engines. */
#ifndef PSP2_SGX_INTERNAL_H
#define PSP2_SGX_INTERNAL_H
#include "qemu/timer.h"
#include "system/memory.h"
#include "hw/core/irq.h"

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
#define SGX_NREG                128
#define SGX_MAX_VERTICES         128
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
} SgxThread;

#define SGX_MAX_DRAWS 24
#define SGX_DRAW_CLIP 24
#define SGX_DRAW_UV (SGX_DRAW_CLIP + SGX_MAX_VERTICES * 4)
#define SGX_DRAW_WORDS (SGX_DRAW_UV + SGX_MAX_VERTICES * 4)
#define SGX_MULTI_CONTROL 3072

typedef struct SgxPixelInputs {
    uint32_t texture[4], iterator[4];
    unsigned textures, iterators, conversion, tag_words, iterator_words;
    bool minpack;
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
    QEMUTimer *event_timer;
    int64_t event_deadline[SGX_NCORES];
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
    uint32_t pbe_pending, pbe_words[6], pbe_sideband, pbe_flags;
    uint32_t scene_owned, scene_page, scene_context, scene_directory;
    uint32_t isp_status;
    uint32_t ta_draw_count, ta_draws[SGX_MAX_DRAWS * SGX_DRAW_WORDS];
    uint32_t ta_draw_vertices[SGX_MAX_DRAWS], ta_draw_primitive[SGX_MAX_DRAWS];
    int trace;
    bool state_trace;
    int64_t next_trace_ns;      /* diagnostic only, not guest state */
} Psp2Sgx;

/* Level 1: events, register and memory writes, stopped threads. Level 2: every instruction too. */
#define TRACE(s, ...) do { if ((s)->trace) { fprintf(stderr, __VA_ARGS__); } } while (0)
#define TRACE2(s, ...) do { if ((s)->trace >= 2) { fprintf(stderr, __VA_ARGS__); } } while (0)

void sgx_schedule(Psp2Sgx *s);
bool sgx_xlate(Psp2Sgx *s, uint32_t va, hwaddr *pa, const char *what);
bool sgx_vread(Psp2Sgx *s, uint32_t va, unsigned n, uint32_t *val, const char *what);
bool sgx_vwrite(Psp2Sgx *s, uint32_t va, unsigned n, uint32_t val, const char *what);
void sgx_queue_pds(Psp2Sgx *s, uint32_t exec, uint32_t units, uint32_t ir0,
                   uint32_t ir1, unsigned core);
void sgx_update_irq(Psp2Sgx *s);
void sgx_reg_write(Psp2Sgx *s, uint32_t off, uint32_t val, bool host);
void sgx_service_end(Psp2Sgx *s, SgxThread *t);
void sgx_step(Psp2Sgx *s, SgxThread *t);
bool sgx_run_pds(Psp2Sgx *s, uint32_t exec, uint32_t units, uint32_t ir0, uint32_t ir1,
                 uint32_t monitor, unsigned core, bool if0, bool if1,
                 uint32_t *task, SgxPixelInputs *pixel);
bool sgx_ta_state(Psp2Sgx *s, uint32_t exec, uint32_t info, bool vertex, uint32_t vertex_index);
bool sgx_ta_vertices(Psp2Sgx *s, uint32_t head);
/* Starts the TA on the VDM stream at pc through the given page directory. */
void sgx_ta_start(Psp2Sgx *s, uint32_t directory, uint32_t pc);
bool sgx_region_init(Psp2Sgx *s);
void sgx_ta_tick(Psp2Sgx *s);
void sgx_isp_tick(Psp2Sgx *s);

/* Synchronous ISP helper; caller selects the 3D MMU and preserves TA registers. */
bool sgx_raster_draw(Psp2Sgx *s, const char *path, unsigned draw,
                     uint32_t base, const uint32_t packet[6], uint8_t *pixels);

static inline unsigned sgx_scene_control(Psp2Sgx *s)
{
    return s->ta_draw_count == 1 && s->ta_draws[19] == 0x04001000 ? 64 : SGX_MULTI_CONTROL;
}
#endif
