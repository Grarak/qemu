/* Private interfaces between the Vita SGX register, PDS, USSE and scene engines. */
#ifndef PSP2_SGX_INTERNAL_H
#define PSP2_SGX_INTERNAL_H
#include "qemu/thread.h"
#include "qemu/timer.h"
#include "system/memory.h"
#include "hw/core/irq.h"
#include "psp2-sgx-vulkan.h"

/*
 * The machine's sgx-renderer and sgx-slc properties: the Vulkan back end instead of the
 * software one, and GPU stores made visible at once instead of going through the SLC.
 */
extern bool psp2_sgx_vulkan;
extern bool psp2_sgx_slc_off;
#include "qemu/units.h"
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
#define SGX_DPM_CONTEXT_PB_BASE 0x0664
#define SGX_USE_CODE_BASE0      0x0A0C
#define SGX_OTHER_PDS_EXEC      0x0A68
#define SGX_OTHER_PDS_DATA      0x0A6C
#define SGX_OTHER_PDS_INFO      0x0A70
#define SGX_OTHER_PDS_INFO_SD       0x00000001
#define SGX_OTHER_PDS_INFO_TOGGLE   0x00000100
#define SGX_OTHER_PDS_INFO_MULTIPLE 0x00000400

/*
 * PDS sideband word 3 on the SGX543: bits 0..1 the USE
 * data master, bit 5 the emitting thread's pipe, bit 10 USEATTRIBUTEPERSISTENCE, bit 11
 * PDSSEQDEPENDENCY, bits 12..13 the pipe.
 */
#define SGX_PDSSB3_DM_MASK          3
#define SGX_PDSSB3_DM_VERTEX        0
#define SGX_PDSSB3_DM_PIXEL         1
#define SGX_PDSSB3_DM_EVENT         3
#define SGX_PDSSB3_DM(sb)           ((sb) & SGX_PDSSB3_DM_MASK)
#define SGX_PDSSB3_CURRENT_PIPE     0x00000020
#define SGX_PDSSB3_PERSISTENCE      0x00000400
#define SGX_PDSSB3_SEQ_DEPENDENCY   0x00000800
#define SGX_PDSSB3_PIPE_SHIFT       12
#define SGX_PDSSB3_PIPE_MASK        0x00003000
#define SGX_PDSSB3_PIPE(sb)         (((sb) & SGX_PDSSB3_PIPE_MASK) >> SGX_PDSSB3_PIPE_SHIFT)
#define SGX_EVENT_PDS_ENABLE    0x0A58
#define SGX_EVENT_KICK2         0x0AC0
#define SGX_EVENT_KICK          0x0AC8
#define SGX_EVENT_TIMER         0x0ACC
#define SGX_USE0_SERV_EVENT     0x0B10
#define SGX_PDS_EVDM_PC_BASE    0x0B2C
#define SGX_EMU_MEM_WRITE       0x0EBC
#define SGX_USE1_SERV_EVENT     0x0B1C
#define SGX_USE2_SERV_EVENT     0x0B90
#define SGX_USE3_SERV_EVENT     0x0B9C
#define SGX_USE0_SERV_PIXEL     0x0B08      /* the same COUNT and EMPTY fields as SERV_EVENT */
#define SGX_USE0_SERV_VERTEX    0x0B0C
#define SGX_USE1_SERV_PIXEL     0x0B14
#define SGX_USE1_SERV_VERTEX    0x0B18
#define SGX_USE2_SERV_PIXEL     0x0B88
#define SGX_USE2_SERV_VERTEX    0x0B8C
#define SGX_USE3_SERV_PIXEL     0x0B94
#define SGX_USE3_SERV_VERTEX    0x0B98
#define SGX_USE0_DM_SLOT        0x0AA4
#define SGX_USE1_DM_SLOT        0x0AA8
#define SGX_USE2_DM_SLOT        0x0B80
#define SGX_USE3_DM_SLOT        0x0B84
#define SGX_DM_SLOT_FREE        0xaaaaaaaa  /* 2 in every slot */
#define SGX_MASTER_DPM_IDLE     0x4754
#define SGX_USE_GLOBAL_SLOTNUMBER 22        /* special register g22 */
#define SGX_USE_SPRV            0x0BA0
#define SGX_BIF_INT_STAT        0x0C04
#define SGX_BIF_INT_STAT_FLUSH_COMPLETE 0x00080000u
#define SGX_BIF_CTRL_INVAL      0x0C34
#define SGX_BIF_CTRL_INVAL_PTE  0x4u
#define SGX_BIF_CTRL_INVAL_ALL  0x8u
#define SGX_BIF_DIR_LIST_BASE1  0x0C38
#define SGX_BIF_BANK0           0x0C78
#define SGX_BIF_DIR_LIST_BASE0  0x0C84

#define SGX_STATUS2_TE_RGNHDR_INIT_COMPLETE 0x20
/*
 * A render's end: PIXELBE_END_RENDER in bank 0, the master and every core bank, and
 * DPM_3D_MEM_FREE (bit 0) in bank 0 and the master when the render deallocates. On a DevKit each
 * core read 0x04142600 after a render that deallocates nothing, and bank 0 and the master
 * 0x00040000. A TA's end, TA_FINISHED, likewise reaches every
 * bank. sgx_event_render_end() and sgx_event_ta_end() (below) set them.
 */
#define SGX_PIXELBE_END_RENDER  0x00040000
#define SGX_DPM_3D_MEM_FREE     0x00000001
#define SGX_TA_FINISHED         0x00002000
#define SGX_DPM_3D_DEALLOCATE   0x063C
#define SGX_EVENT_TIMER_STATUS  0x20000000
#define SGX_EVENT_TIMER_ENABLE  0x01000000
#define SGX_EVENT_TIMER_VALUE   0x00ffffff
#define SGX_SERV_EVENT_EMPTY    0x00010000
#define SGX_SERV_EVENT_COUNT    0x0000ffff
#define SGX_IR0_TIMER           0x2
#define SGX_IR0_KICK2           0x10000   /* DevKit: a core-0 KICK2's IR0 */
#define SGX_IR1_SWEVENT         0x40

/* The system-level cache's registers and data masters. */
#define SGX_MASTER_SOFT_RESET           0x4080
#define SGX_MASTER_SOFT_RESET_SLC       0x00000080
#define SGX_MASTER_SLC_CTRL_BYPASS      0x4D04
#define SGX_MASTER_PTLA_SLAVE_CMD_0     0x4180

/* Psp2Sgx.ptla: the block being received, then the state blocks leave for a BLIT. */
enum {
    SGX_PTLA_HEADER, SGX_PTLA_HAVE, SGX_PTLA_NEED, SGX_PTLA_PAYLOAD,
    SGX_PTLA_CKEY = SGX_PTLA_PAYLOAD + 3, SGX_PTLA_CKEY_MASK, SGX_PTLA_UPSCALE,
    SGX_PTLA_SRCOFF, SGX_PTLA_SRCSIZE, SGX_PTLA_SRC_SURF, SGX_PTLA_SRC_ADDR,
    SGX_PTLA_DST_SURF, SGX_PTLA_DST_ADDR, SGX_PTLA_WORDS
};
#define SGX_MASTER_SLC_EVENT_STATUS     0x4D10
#define SGX_MASTER_SLC_EVENT_CLEAR      0x4D14
#define SGX_MASTER_SLC_CTRL_INVAL       0x4D28
#define SGX_MASTER_SLC_CTRL_FLUSH       0x4D2C
#define SGX_MASTER_SLC_CTRL_FLUSH_INV   0x4D34
#define SGX_SLC_VERTEX          1
#define SGX_SLC_PIXEL           2
#define SGX_SLC_EVENT           4
#define SGX_SLC_ALL             7
/* With a data master: the write bypasses the SLC (MASTER_SLC_CTRL_BYPASS, psp2-sgx.c). */
#define SGX_SLC_BYPASS          0x80
#define SGX_SLC_REQUESTS        64          /* requests outstanding at once; host storage only */

#define SGX_MAX_THREADS         16
#define SGX_NPIPES              4           /* USE pipes of a core */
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
    /*
     * A pixel instance its object does not cover: it runs, but skips the instructions that
     * carry SKIPINV (sgx_skipinv). The DevKit shows such an instance's o writes reaching its
     * pixel.
     */
    uint8_t invalid;
    int32_t next_phase;         /* instruction index of the next phase, -1 for none */
    uint32_t pc;                /* instruction index in code base cbase */
    uint32_t lnk;
    uint32_t idx[3];            /* index registers: 1 = i.l, 2 = i.h */
    uint32_t id;
    uint32_t r[SGX_NREG];
    uint32_t o[SGX_NREG];
    uint32_t pa[SGX_NREG];
    uint32_t fpi[16];           /* FPINTERNAL i0..i3, four float lanes each */
    /*
     * The last SMLSI: per-iteration increments or
     * swizzles of the destination and sources 0 to 2, in that order. Until one runs,
     * every operand steps by one.
     */
    bool moe_set;
    int8_t moe_inc[4];
    uint8_t moe_useswiz;        /* bit n: operand n takes its byte as four 2-bit offsets */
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

/*
 * A scene the TA wrote to parameter memory and no render has consumed yet.
 * The TA and the 3D pipeline are separate, and the microkernel kicks the next
 * TA while earlier scenes wait for their render: it allocates in the DPM
 * context the 3D side is not using (STATE_CONTEXT_ID ALLOC = !DALLOC, A
 * 0x0b91). The ISP renders the control stream its region array points to,
 * which names the scene. The scene count bounds host storage only; a TA that
 * finds every slot waiting for a render stalls until one is released
 * (sgx_ta_claim_scene).
 */
#define SGX_MAX_SCENES 32

typedef struct SgxScene {
    uint32_t owned, context, directory, page_count;
    uint64_t serial;                    /* allocation order, for sgx_scene_rendered */
    /* The parameter pages in allocation order; the first holds the control stream. */
    uint32_t pages[SGX_SCENE_PAGES];
    /*
     * Retained draws. Draw n's words start at offset[n] in draw; the
     * capacities are allocation sizes, not guest state.
     */
    uint32_t draw_count, draw_words;
    uint32_t *draw, *offset, *vertices, *primitive;
    uint32_t draw_capacity, word_capacity;
} SgxScene;

#define SGX_PIXEL_ITERATORS 16
#define SGX_PIXEL_TEXTURES 16   /* at most SGX_FRAGMENT_TEXTURES, checked in the raster */

typedef struct SgxPixelInputs SgxPixelInputs;
struct SgxPixelInputs {
    /* Each DOUTT's texture state words and its FCONV, in the order the PDS issues them. */
    uint32_t texture[SGX_PIXEL_TEXTURES][4];
    uint8_t conversion[SGX_PIXEL_TEXTURES];
    unsigned textures, iterators;
    uint16_t minpack;       /* DOUTT MINPACK, a bit per texture issue */
    /* Each iterator issue in PDS order: its DOUTI word, TAGSIZE and ITRSIZE words. */
    uint32_t douti[SGX_PIXEL_ITERATORS];
    uint8_t tag_size[SGX_PIXEL_ITERATORS], itr_size[SGX_PIXEL_ITERATORS];
    /*
     * The software ISP's pixel task (psp2-sgx-isp.c): with emit set, the program's halt
     * hands the task's PA words and its DOUTU's three words to emit, which starts one USSE
     * thread per data instance with the iterated and sampled words the issues above name.
     */
    bool (*emit)(void *opaque, SgxPixelInputs *pixel, const uint32_t *pa,
                 const uint32_t *doutu);
    void *opaque;
    bool task;              /* with emit: the DOUTU seen, its words kept for the halt */
    bool pa_written;        /* with emit: a DOUTA or DOUTD wrote the primary attributes */
    uint32_t doutu[3];
};

/* Decoded textures kept between draws, and the smallest decoded size worth keeping. */
#define SGX_TEXTURE_CACHE_ENTRIES   32
#define SGX_TEXTURE_CACHE_MIN       (16 * KiB)
#define SGX_TEXTURE_MEMO_ENTRIES    64
#define SGX_TEXTURE_CACHE_BUDGET    (96 * MiB)

/* An SLC flush or invalidate on its way (psp2-sgx-slc.c). */
typedef struct SgxSlcRequest {
    int64_t done;               /* QEMU_CLOCK_VIRTUAL ns it completes at */
    uint64_t arrivals;          /* SgxSlc.arrivals when it was requested */
    uint8_t kind, dm;           /* its MASTER_SLC_EVENT_STATUS bit; SGX_SLC_* it selects */
} SgxSlcRequest;

/*
 * The system-level cache: the dirty lines GPU writes left in it, the USSE stores still on their
 * way to it, and the requests in progress. lock guards it and nests inside Psp2Sgx.lock; the
 * host's register reads take it alone.
 */
typedef struct SgxSlc {
    QemuMutex lock;
    GHashTable *pages;          /* SgxSlcPage by 4 KiB page number */
    struct SgxSlcPage *last_page;   /* the page looked up last, or NULL */
    unsigned line_count;
    GArray *stores;             /* SgxSlcStore */
    SgxSlcRequest request[SGX_SLC_REQUESTS];
    unsigned requests;
    uint64_t arrivals, issued;
    bool busy;                  /* holding lines or stores, read without the lock */
    unsigned long *page_map;    /* a bit per 4 KiB page holding lines or stores on their way,
                                 * read without the lock */
    uint64_t dropped_bytes;     /* diagnostics, not guest state */
    unsigned drop_reports;
    uint8_t *blob;              /* migration (sgx_slc_pre_save) */
    uint32_t blob_size;
} SgxSlc;

/* A software ISP TLB entry (SgxExec.isp_tlb). */
typedef struct SgxIspTlb {
    uint32_t page;              /* va >> 12, plus one; 0 for an empty entry */
    uint32_t pte;
    hwaddr pa;                  /* of the 4 KiB page */
    uint8_t *host;              /* the page's RAM, NULL for none */
    unsigned generation;        /* of the memory map host was found in */
} SgxIspTlb;

/* Decoded textures a render's tile workers share (sgx_tex_get). */
typedef struct SgxTexShared {
    QemuMutex lock;
    GHashTable *table;          /* SgxTexture by state words; owns them */
} SgxTexShared;

/*
 * What running USSE and PDS work changes, per host thread (sgx_exec()): the device's own
 * context, Psp2Sgx.exec, runs the microkernel, the TA and a render's start and end, and each
 * of the software ISP's tile workers has one of its own for the tiles of the cores it renders
 * (psp2-sgx-isp.c). Everything else the work reaches is the device's: a worker's pixel tasks
 * read their own core's pixel SA, write memory through the SLC, which has its own lock, and
 * count in the service registers atomically.
 */
typedef struct SgxExec {
    SgxThread thread[SGX_MAX_THREADS];
    uint8_t thread_core[SGX_MAX_THREADS];
    uint8_t thread_pipe[SGX_MAX_THREADS];
    /* The task's USE data master (SGX_PDSSB3_DM_*), which picks its service register. */
    uint8_t thread_dm[SGX_MAX_THREADS];
    /* Emitted with SGX_PDSSB3_PERSISTENCE: its PA is its pipe's SA (sgx_thread_pa()). */
    uint8_t thread_pa_is_sa[SGX_MAX_THREADS];
    /*
     * The pixel feedback of each slot's thread: an ATST8 failed it (sgx_special). Read by
     * the ISP once the thread ends; not guest state.
     */
    uint8_t thread_killed[SGX_MAX_THREADS];
    uint32_t next_id;
    /* Threads sgx_stop() ended, a counter the ISP compares; not guest state. */
    uint64_t usse_stops;
    char usse_stop_why[160];    /* the last stop's reason and instruction, for diagnostics */
    bool blocked;               /* the thread just stepped waits for a mutex */
    /*
     * The pixel SA allocation of the secondary PDS program running now, in dwords: the
     * pixel PDS size word's SECATTRSIZE (bits 17..21) in 32-dword chunks. A pixel
     * secondary's DMA reaches SA only below it (sgx_run_pds).
     */
    uint32_t pixel_sa_words;
    /* The PBE packet the last EMITPIX left (sgx_special). */
    uint32_t pbe_pending, pbe_words[6], pbe_sideband, pbe_flags;
    /* A synchronous control task runs on the TA's behalf: its context is the TA's. */
    bool ta_executing;
    /*
     * The software ISP is rendering (psp2-sgx-isp.c): memory goes through the 3D requestor's
     * directory, isp_directory, and isp_tlb caches its translations for the render. The
     * page tables are the host driver's and do not change under a render in flight; the
     * device's cache is dropped whenever the render lets other work run (sgx_isp_service).
     * Not guest state.
     */
    bool isp_executing;
    uint32_t isp_directory;
    /* A PTLA blit is running: memory goes through BIF_BANK0's INDEX_PTLA (psp2-sgx-ptla.c). */
    bool ptla_executing;
    SgxIspTlb isp_tlb[256];
    /*
     * A tile worker's: the render's shared decoded textures, and the ones this worker has
     * looked up there, which stay valid until the render ends. NULL for the device's.
     */
    bool worker;
    /*
     * A tile worker's pixel tasks started since it last added them to the service
     * registers' COUNT (sgx_service_count), per core and pipe.
     */
    uint32_t dispatched[SGX_NCORES][SGX_NPIPES];
    SgxTexShared *textures;
    GHashTable *texture_front;
    struct SgxTexture *texture_last;    /* the one texture_front gave last */
} SgxExec;

typedef struct Psp2Sgx {
    MemoryRegion iomem;
    /*
     * lock guards everything below (see sgx_lock()). The timers only wake the
     * worker thread, which runs the GPU's work under the lock.
     */
    QemuMutex lock;
    QemuCond cond;              /* signalled whenever another thread gives the lock back */
    QemuThread worker;
    QemuEvent wake;
    QEMUBH *irq_bh;             /* presents irq_level from the main loop */
    unsigned waiters;           /* other threads waiting for the lock; atomic */
    bool busy;                  /* the worker is inside a piece of work */
    bool tick_due, event_due;   /* timer expiries the worker has yet to run; atomic */
    bool running;               /* the VM runs, so the worker may */
    bool irq_changed;           /* irq_level changed while the lock was held */
    bool kicked;                /* the USSE kicked the TA or ISP during its slice */
    QEMUTimer *timer;
    qemu_irq irq;
    int irq_level; /* derived from event status and host masks; atomic */
    uint32_t regs[SGX_SIZE / 4];
    /*
     * The secondary attributes of each core's pipes. A task's DOUTA and DOUTD fill its own
     * PA; a task emitted with SGX_PDSSB3_PERSISTENCE installs its PA as its pipe's SA
     * (measured on a DevKit).
     */
    uint32_t sa[SGX_NCORES][SGX_NPIPES][SGX_NREG];
    /*
     * USE_GLOBCOM<n> holds 8 bits, but each core latches the last GLOBCOM write's low 14 bits
     * for one read (sgx_reg_write, sgx_globcom_read): bit 31 valid, bits 17:16 the register,
     * bits 13:0 the value. Not migrated.
     */
    uint32_t globcom_latch[SGX_NCORES];
    /*
     * The pixel data master's own secondary attributes, per core and pipe: "Each data master
     * (VDM or PDM) has its own secondary attributes" (GPU User's Guide, "USSE"), so a pixel
     * task made persistent replaces these and leaves the event tasks' above alone. That
     * the split also holds per pipe is carried over from the event data master's DevKit
     * measurement. A pixel secondary task replaces the words it loads and the rest stay
     * stale (sgx_run_pds). Not migrated: a snapshot load starts them from zero.
     */
    uint32_t pixel_sa[SGX_NCORES][SGX_NPIPES][SGX_NREG];
    /* The device's own execution context; the software ISP's tile workers have theirs. */
    SgxExec exec;
    uint32_t pds_exec[SGX_MAX_PDS];
    uint32_t pds_units[SGX_MAX_PDS];
    uint32_t pds_ir0[SGX_MAX_PDS];
    uint32_t pds_ir1[SGX_MAX_PDS];
    uint32_t pds_monitor[SGX_MAX_PDS];
    uint32_t pds_core[SGX_MAX_PDS]; /* zero for non-event work, otherwise core + 1 */
    uint32_t pds_sideband[SGX_MAX_PDS]; /* PDS sideband word 3 (SGX_PDSSB3_*) */
    uint32_t pds_head;
    uint32_t pds_count;
    /*
     * Each pipe's USE<n>_DM_SLOT word as the slots above make it: kept up to date one
     * slot at a time (sgx_dm_slot_change) and copied to the registers. Not guest state.
     */
    uint32_t dm_slots[SGX_NCORES][SGX_NPIPES];
    QEMUTimer *event_timer;
    int64_t event_deadline[SGX_NCORES];
    /* A timer task is queued for this core and has not run: its event is already raised. */
    bool timer_pending[SGX_NCORES];
    uint32_t rr;
    uint32_t mutex_owner[16];   /* the thread holding each USE mutex, 0 when free; atomic */
    /* The PTLA's block parser and the surfaces and state its blocks set (psp2-sgx-ptla.c). */
    uint32_t ptla[SGX_PTLA_WORDS];
    uint32_t ta_pc, ta_directory, ta_status;
    uint32_t ta_scene;          /* the scene the TA writes */
    uint32_t ta_sa[SGX_NREG], ta_state[SGX_NREG], ta_state_count;
    /* A control task failed; ta_executing (SgxExec) says one runs. Never live across a tick. */
    bool ta_failed;
    /* A partial render deallocated: no free-list load completes until reset (sgx_dpm_load_free). */
    bool dpm_loads_blocked;
    uint32_t ta_export_words;
    uint32_t ta_vertex_count, ta_primitive;
    bool ta_vertex_pending;
    unsigned ta_vertex_pds_cursor, ta_vertex_pds_count, ta_vertex_cursor;
    uint32_t ta_vertex_exec, ta_vertex_info, ta_vertex_descriptor[8];
    uint32_t ta_vertex_index[SGX_MAX_VERTICES], ta_vertex_instance[SGX_MAX_VERTICES];
    SgxVertexOutput *ta_vertex_results;
    uint32_t ta_next_pc, ta_clip_count, ta_draw_state_count;
    uint32_t ta_clip[SGX_MAX_VERTICES * 4], ta_draw_state[SGX_NREG];
    uint32_t ta_vertex_pa[SGX_MAX_VERTICES * SGX_NREG];
    uint32_t ta_vertex_task[SGX_MAX_VERTICES * 3];
    /*
     * The output buffer the last EMITVTX sent the TA's MTE (psp2-sgx-usse.c), and whether
     * one did since ta_vertex_emitted was cleared. Transient: a vertex task runs to its
     * end inside the TA step that starts it.
     */
    uint32_t ta_vertex_out[SGX_NREG];
    bool ta_vertex_emitted;
    /*
     * The current index list: its length, and for each index the distinct
     * vertex (of ta_vertex_count) it names. Set by sgx_ta_vertices and read by
     * the vertex stage it hands the list to across host slices; not guest state.
     */
    uint32_t ta_index_count;
    uint32_t ta_vertex_remap[SGX_MAX_VERTICES];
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
    GArray *vertex_inflight;        /* the submitted batch, until sgx_vertex_finish */
    uint64_t vertex_job_bytes;
    /*
     * Device vertex outputs by a hash of everything the job reads (module, SA
     * words, the PA words the program reads, parameters, textures), so a draw
     * repeated with the same inputs in a later scene skips the device; not
     * guest state (sgx_vertex_output_*).
     */
    GHashTable *vertex_outputs;
    uint64_t vertex_output_bytes, vertex_output_clock;
    SgxScene scene[SGX_MAX_SCENES];
    uint32_t isp_status;
    /*
     * Decoded textures of the TA in progress and of the device's own work (psp2-sgx-tex.c);
     * a render's tile workers share their own (SgxExec.textures). Not guest state.
     */
    GHashTable *tex_table;
    int trace;
    int64_t trace_after_ns;
    bool state_trace;
    bool regtrace;                  /* PSP2_SGX_REGTRACE */
    bool event_log;             /* PSP2_SGX_EVENTLOG: one line per microkernel event, guest time */
    Psp2SgxVulkan *renderer;    /* host rendering, NULL when disabled; not guest state */
    int64_t next_trace_ns;      /* diagnostic only, not guest state */
    GHashTable *traced_interfaces;  /* raster interfaces already traced; diagnostic only */
    /*
     * Decoded textures by state and source bytes (sgx_texture_load); not guest state.
     * texture_lock guards the cache, which the render's tile workers share with the TA.
     */
    QemuMutex texture_lock;
    struct SgxTextureCacheEntry {
        uint32_t words[4];
        uint64_t hash;
        size_t raw_bytes, decoded_bytes;
        SgxTextureLayout layout;
        bool sampled;               /* sgx_texture_load_sampled's decode */
        uint8_t *texels;
        uint64_t used;
    } texture_cache[SGX_TEXTURE_CACHE_ENTRIES];
    uint64_t texture_cache_clock;
    /*
     * The textures one scene has already loaded, by state words, so the draws after
     * the first that read the same texture skip the source read, hash and decode
     * (sgx_texture_load_borrowed). Cleared at TA start and render start, so a guest
     * write between scenes is always seen; not guest state.
     */
    struct SgxTextureMemo {
        uint32_t words[4];
        SgxTextureLayout layout;
        uint64_t content;
        uint8_t *texels;
    } texture_memo[SGX_TEXTURE_MEMO_ENTRIES];
    unsigned texture_memo_count;
    SgxSlc slc;
} Psp2Sgx;

/* The execution context of the host thread's work: a tile worker's, or the device's. */
extern __thread SgxExec *sgx_exec_current;

static inline SgxExec *sgx_exec(Psp2Sgx *s)
{
    SgxExec *e = sgx_exec_current;

    return e ? e : &s->exec;
}

/*
 * The SA a USSE thread reads: its core's and pipe's, or the TA's while a control task runs.
 * Threads outside the pool, and work not dispatched to a core, use core 0's pipe 0.
 */
static inline uint32_t *sgx_thread_sa(Psp2Sgx *s, const SgxThread *t)
{
    const SgxExec *e = sgx_exec(s);
    unsigned core = 0, pipe = 0;

    if (e->ta_executing) {
        return s->ta_sa;
    }
    if (t >= e->thread && t < e->thread + SGX_MAX_THREADS) {
        const unsigned n = t - e->thread;

        core = e->thread_core[n] ? e->thread_core[n] - 1 : 0;
        pipe = e->thread_pipe[n];
        if (e->thread_dm[n] == SGX_PDSSB3_DM_PIXEL) {
            return s->pixel_sa[core][pipe];
        }
    }
    return s->sa[core][pipe];
}

/*
 * Code base cbase's address on a core: each core executes from its own bank's copy, which the
 * microkernel's supervised stores set core by core and a CPU store to bank 0 sets on every core
 * (sgx_reg_write). The firmware gives the four cores the same values, so work the model does not
 * place on a core reads core 0's.
 */
static inline uint32_t sgx_code_base(const Psp2Sgx *s, unsigned core, unsigned cbase)
{
    return (s->regs[(SGX_CORE_BANK(core) + SGX_USE_CODE_BASE0 + (cbase & 15) * 4) / 4] &
            0x03ffffff) << 6;
}

/* A USSE thread's core: its pool slot's, else core 0. */
static inline unsigned sgx_thread_core(Psp2Sgx *s, const SgxThread *t)
{
    const SgxExec *e = sgx_exec(s);

    if (t >= e->thread && t < e->thread + SGX_MAX_THREADS && e->thread_core[t - e->thread]) {
        return e->thread_core[t - e->thread] - 1;
    }
    return 0;
}

/* The PA a USSE thread reads: its own, or its pipe's SA when it was emitted persistent. */
static inline uint32_t *sgx_thread_pa(Psp2Sgx *s, SgxThread *t)
{
    const SgxExec *e = sgx_exec(s);
    const bool pooled = t >= e->thread && t < e->thread + SGX_MAX_THREADS;

    return pooled && e->thread_pa_is_sa[t - e->thread] && !e->ta_executing ?
           sgx_thread_sa(s, t) : t->pa;
}

/*
 * The context PDS programs run in on the TA's behalf: ta_executing selects it, and its
 * programs read through ta_directory into ta_sa. The ISP's pixel programs borrow it and
 * keep the TA's aside meanwhile.
 */
typedef struct SgxTaContext {
    bool executing, failed;
    uint32_t directory;
    uint32_t sa[SGX_NREG];
} SgxTaContext;

static inline bool sgx_vertex_runnable(const Psp2Sgx *s)
{
    return s->running && s->ta_status == 1 && s->ta_vertex_pending;
}

/* Exchanges the device's TA execution context with *c. */
static inline void sgx_ta_context_swap(Psp2Sgx *s, SgxTaContext *c)
{
    SgxTaContext t = { s->exec.ta_executing, s->ta_failed, s->ta_directory };

    memcpy(t.sa, s->ta_sa, sizeof(t.sa));
    s->exec.ta_executing = c->executing;
    s->ta_failed = c->failed;
    s->ta_directory = c->directory;
    memcpy(s->ta_sa, c->sa, sizeof(s->ta_sa));
    *c = t;
}

/* Level 1: events, register and memory writes, stopped threads. Level 2: every instruction too. */
/* PSP2_SGX_TRACE_AFTER=<seconds>: the trace starts at that guest time. */
#define TRACE_ON(s) ((s)->trace && qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) >= (s)->trace_after_ns)
#define TRACE(s, ...) do { if (TRACE_ON(s)) { fprintf(stderr, __VA_ARGS__); } } while (0)
#define TRACE2(s, ...) do { if (TRACE_ON(s) && (s)->trace >= 2) { fprintf(stderr, __VA_ARGS__); } } while (0)
/* Debugging only, with PSP2_SGX_EVENTLOG set: the events between a kick and a render, timed. */
void sgx_event_log(Psp2Sgx *s, const char *fmt, ...) G_GNUC_PRINTF(2, 3);
#define EVENTLOG(s, ...) do { if ((s)->event_log) { sgx_event_log((s), __VA_ARGS__); } } while (0)

void sgx_schedule(Psp2Sgx *s);
void sgx_event_render_end(Psp2Sgx *s);
void sgx_event_ta_end(Psp2Sgx *s);
/*
 * For the worker, between steps of its work: threads waiting for the lock, such as
 * register writes, go first. Reset, VM stop and loadvm wait for the whole work.
 */
void sgx_yield(Psp2Sgx *s);
bool sgx_dpm_lists_shared(Psp2Sgx *s, uint32_t bank);
/*
 * For the ISP, between steps of a render: the event timers and USSE work that have
 * fallen due run in the TA's execution context, which ta holds while the ISP borrows it.
 */
void sgx_isp_service(Psp2Sgx *s, SgxTaContext *ta);
/*
 * For the ISP while its tile workers render: services the device as above until *done,
 * which the workers count up, reaches count, and sleeps with the lock released meanwhile.
 * A worker's end wakes it (Psp2Sgx.wake).
 */
void sgx_isp_wait(Psp2Sgx *s, SgxTaContext *ta, const unsigned *done, unsigned count);
/* Around a tile worker's use of the device's own state; nothing for the device's work. */
void sgx_exec_lock(Psp2Sgx *s);
void sgx_exec_unlock(Psp2Sgx *s);
/* The decoded textures a render's tile workers share, and a worker's use of them. */
void sgx_tex_shared_init(SgxTexShared *shared);
void sgx_tex_shared_destroy(SgxTexShared *shared);
/* A worker's textures are shared's from now on, or none; it forgets the ones it looked up. */
void sgx_exec_textures(SgxExec *e, SgxTexShared *shared);
/* Finishes the renderer's frame into pixels, servicing the USSE as above meanwhile. */
/*
 * Work the caller runs while a render is in flight, called with the lock held. Returns
 * true when it did some, so the wait loop sleeps only once there is none left.
 */
/* What a render's progress callback did: nothing, some work, or nothing yet because it is
 * spreading its work over the raster and wants calling again shortly. */
typedef enum SgxRenderProgressResult {
    SGX_PROGRESS_IDLE,
    SGX_PROGRESS_WORKED,
    SGX_PROGRESS_PACING,
} SgxRenderProgressResult;
typedef SgxRenderProgressResult (*SgxRenderProgress)(void *opaque);
bool sgx_ta_claim_scene(Psp2Sgx *s);
bool sgx_isp_render(Psp2Sgx *s, uint8_t *pixels, SgxTaContext *ta,
                    SgxRenderProgress progress, void *opaque, Error **errp);
/*
 * Physical memory as the GPU reaches it. Only RAM is modelled: other addresses
 * read as zero and ignore writes, and the call returns false.
 */
/*
 * Reads see the SLC's dirty bytes over memory. A write by data master dm (SGX_SLC_*) lands in the
 * SLC and reaches memory only through a flush that selects it, unless dm has SGX_SLC_BYPASS.
 */
bool sgx_phys_read(hwaddr pa, uint8_t *data, unsigned length);
bool sgx_phys_write(hwaddr pa, const uint8_t *data, unsigned length, unsigned dm);
/* A run of bytes within a page, for sgx_phys_write_many. */
#define SGX_WRITE_RUN           128
typedef struct SgxWrite {
    hwaddr pa;
    unsigned length;
    uint8_t data[SGX_WRITE_RUN];
} SgxWrite;
/* sgx_phys_write of each run in turn, with the SLC's lock taken once for them all. */
void sgx_phys_write_many(const SgxWrite *w, unsigned n, unsigned dm);
bool sgx_xlate(Psp2Sgx *s, uint32_t va, hwaddr *pa, const char *what);
/* sgx_xlate, also giving the PTE */
bool sgx_xlate_pte(Psp2Sgx *s, uint32_t va, hwaddr *pa, uint32_t *pte, const char *what);
/* dm, plus SGX_SLC_BYPASS when MASTER_SLC_CTRL_BYPASS sends writes to pte's page past the SLC */
unsigned sgx_slc_route(Psp2Sgx *s, uint32_t pte, unsigned dm);
bool sgx_vread(Psp2Sgx *s, uint32_t va, unsigned n, uint32_t *val, const char *what);
bool sgx_vwrite(Psp2Sgx *s, uint32_t va, unsigned n, uint32_t val, unsigned dm,
                const char *what);
/* A USSE store: it reaches the SLC some time after it issues (sgx_slc_store). */
bool sgx_vstore(Psp2Sgx *s, SgxThread *t, uint32_t va, unsigned n, uint32_t val);

/*
 * A pixel program compiled for a quad (psp2-sgx-usse.c), for the software ISP: NULL from
 * sgx_quad_compile() for a program outside the forms it takes, which the interpreter runs.
 */
typedef struct SgxQuadProgram SgxQuadProgram;
/* The registers of a quad's four instances, word-major: instance k's word n at [n * 4 + k]. */
typedef struct SgxQuadRegs {
    uint32_t r[SGX_NREG * 4], o[SGX_NREG * 4], pa[SGX_NREG * 4], fpi[16 * 4];
} SgxQuadRegs;
SgxQuadProgram *sgx_quad_compile(Psp2Sgx *s, unsigned cbase, uint32_t pc);
/* Whether the code there is still what was compiled. */
bool sgx_quad_current(Psp2Sgx *s, const SgxQuadProgram *p, unsigned cbase, uint32_t pc);
/* The r, o and pa words from 0 the program may reach; it leaves the rest alone. */
void sgx_quad_words(const SgxQuadProgram *p, unsigned words[3]);
/* Instructions an instance steps through. */
unsigned sgx_quad_steps(const SgxQuadProgram *p);
/* Runs the program on four instances started as the interpreter's threads would be. */
void sgx_quad_run(const SgxQuadProgram *p, SgxQuadRegs *regs, uint32_t *sa,
                  const bool invalid[4]);

/* The system-level cache (psp2-sgx-slc.c). */
void sgx_slc_init(Psp2Sgx *s);
void sgx_slc_reset(Psp2Sgx *s);
bool sgx_slc_enabled(void);
void sgx_slc_update(Psp2Sgx *s);
void sgx_slc_write(Psp2Sgx *s, hwaddr pa, const uint8_t *data, unsigned length, unsigned dm);
void sgx_slc_write_many(Psp2Sgx *s, const SgxWrite *w, unsigned n, unsigned dm);
void sgx_slc_store(Psp2Sgx *s, const SgxThread *t, unsigned dm, hwaddr pa, uint32_t value,
                   unsigned size);
void sgx_slc_fence(Psp2Sgx *s, const SgxThread *t);
void sgx_slc_read(Psp2Sgx *s, hwaddr pa, uint8_t *data, unsigned length);
/*
 * Whether a GPU read of these bytes would see memory alone: no store or request is on its
 * way, and no line of the SLC is in their pages. Lock-free; true means sgx_slc_read() would
 * change nothing.
 */
bool sgx_slc_clean(Psp2Sgx *s, hwaddr pa, unsigned length);
void sgx_slc_request(Psp2Sgx *s, uint32_t reg, uint32_t value);
void sgx_slc_bypass(Psp2Sgx *s, uint32_t value);
void sgx_slc_pre_save(Psp2Sgx *s);
int sgx_slc_post_load(Psp2Sgx *s);
/*
 * Consecutive device-virtual bytes, or little-endian words, with one translation
 * per 4 KB page rather than one per word. The SGX reads a task's instructions, a
 * PDS program and a vertex's attributes as contiguous runs.
 */
bool sgx_vread_insn(Psp2Sgx *s, uint32_t va, uint64_t *insn);
bool sgx_vread_bytes(Psp2Sgx *s, uint32_t va, void *out, unsigned bytes, const char *what);
bool sgx_vread_words(Psp2Sgx *s, uint32_t va, uint32_t *out, unsigned words, const char *what);
/* Decoded vertex tasks kept across draws; see sgx_vertex_cached(). */
void sgx_vertex_cache_init(Psp2Sgx *s);
void sgx_vertex_cache_clear(Psp2Sgx *s);
void sgx_vertex_output_clear(Psp2Sgx *s);
/*
 * Run every vertex job the TA has queued, filling in the draws that are waiting
 * for them, or drop them along with the scene that holds their draws.
 */
bool sgx_vertex_flush(Psp2Sgx *s);
bool sgx_vertex_submit(Psp2Sgx *s);
bool sgx_vertex_finish(Psp2Sgx *s);
bool sgx_vertex_ready(Psp2Sgx *s);
void sgx_vertex_drop(Psp2Sgx *s);
void sgx_vertex_partial_clear(Psp2Sgx *s);
unsigned sgx_vertex_slice(void);
bool sgx_vertex_finish_scene(Psp2Sgx *s, unsigned index);
void sgx_vertex_discard(Psp2Sgx *s);
void sgx_queue_pds(Psp2Sgx *s, uint32_t exec, uint32_t units, uint32_t ir0,
                   uint32_t ir1, unsigned core, uint32_t sideband);
uint32_t sgx_event_sideband(Psp2Sgx *s, uint32_t bank);
void sgx_update_irq(Psp2Sgx *s);
void sgx_reg_write(Psp2Sgx *s, uint32_t off, uint32_t val, bool host);
/* A word written to MASTER_PTLA_SLAVE_CMD_0 (psp2-sgx-ptla.c). */
void sgx_ptla_write(Psp2Sgx *s, uint32_t val);
void sgx_service_end(Psp2Sgx *s, SgxThread *t);
/* Adds n tasks to a service register's COUNT for data master dm (SGX_PDSSB3_DM_*). */
void sgx_service_count(Psp2Sgx *s, unsigned core, unsigned pipe, unsigned dm, unsigned n);
void sgx_service_refresh(Psp2Sgx *s);
void sgx_service_vertex_stall(Psp2Sgx *s);
void sgx_thread_end(Psp2Sgx *s, SgxThread *t);
void sgx_dm_slot_update(Psp2Sgx *s);
void sgx_step(Psp2Sgx *s, SgxThread *t);
/* The instruction at a thread's pc, as sgx_step() would fetch it. */
bool sgx_fetch(Psp2Sgx *s, const SgxThread *t, uint64_t *insn);
/* Whether insn is a PHAS (the OTHER2 phas of sgx_special()). */
bool sgx_insn_is_phas(uint64_t insn);
/* sgx_step() of the instruction sgx_fetch() read at the thread's pc. */
void sgx_step_insn(Psp2Sgx *s, SgxThread *t, uint64_t insn);
/*
 * One SMP for the n threads of a 2x2 pixel quad, all at the same instruction: the texture
 * unit takes the level of detail from the four instances' coordinates (GPU User's Guide:
 * the TSP works on 2x2 spans). Thread k is the quad's pixel (k & 1, k >> 1); a NULL entry
 * is a pixel that runs no instance. insn is the SMP, fetched at their pc.
 */
void sgx_smp_quad(Psp2Sgx *s, SgxThread *t[4], uint64_t insn);
/*
 * Starts a USSE task's thread as a PDS DOUTU does: the three DOUTU words, the PA words
 * and the task's sideband word 3 (SGX_PDSSB3_*). NULL when every slot is taken. A NULL
 * pa leaves the PA of a task without SGX_PDSSB3_PERSISTENCE zero, for the caller to fill.
 */
SgxThread *sgx_start_thread(Psp2Sgx *s, unsigned core, uint32_t sideband, const uint32_t *doutu,
                            uint32_t monitor, const uint32_t *pa);
/* Updates one pipe's USE<n>_DM_SLOT word; sgx_dm_slot_update() does every pipe of every core. */
void sgx_dm_slot_update_pipe(Psp2Sgx *s, unsigned core, unsigned pipe);
/* The same after only thread slot n changed, for the pipe it runs or ran on. */
void sgx_dm_slot_change(Psp2Sgx *s, unsigned n, unsigned core, unsigned pipe);
/* The software ISP (psp2-sgx-isp.c): renders the retained scene the ISP kick names. */
void sgx_isp_soft_tick(Psp2Sgx *s);
/* A render's PSP2_SGX_TARGETDUMP file name without its extension, or NULL (psp2-sgx-isp.c). */
/* Whether the software ISP renders, rather than the host's Vulkan (the machine's sgx-renderer). */
bool sgx_isp_soft(void);
/* Drops the software ISP's cached translations. */
void sgx_isp_tlb_flush(Psp2Sgx *s);
bool sgx_run_pds(Psp2Sgx *s, uint32_t exec, uint32_t units, uint32_t ir0, uint32_t ir1,
                 uint32_t monitor, unsigned core, uint32_t sideband, bool if0, bool if1,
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
bool sgx_raster_draw(Psp2Sgx *s, const SgxScene *scene, unsigned draw, uint32_t record,
                     const uint32_t scissor[4], Psp2SgxTargetFormat target);

/*
 * Reads the texture that four texture state words describe through the current
 * directory and returns its sgx_texture_decode() texels, freed with g_free().
 * A non-NULL content receives a nonzero hash of the state and source bytes, equal
 * for equal texels.
 */
void sgx_texture_cache_clear(Psp2Sgx *s);
/*
 * As sgx_texture_load, but the texels belong to the scene's texture memo and stay
 * valid until sgx_texture_memo_clear(): the caller must not free them. *texels is
 * NULL, and nothing decoded, when the host renderer already holds an image of the
 * content (psp2_sgx_vulkan_resident).
 */
bool sgx_texture_load_borrowed(Psp2Sgx *s, const uint32_t words[4], SgxTextureLayout *layout,
                               uint64_t *content, const uint8_t **texels, Error **errp);
/* The host renderer's description of a texture of this layout. */
Psp2SgxTexture sgx_host_texture(const SgxTextureLayout *layout, const uint8_t *texels,
                                uint64_t content);
void sgx_texture_memo_clear(Psp2Sgx *s);
uint8_t *sgx_texture_load(Psp2Sgx *s, const uint32_t words[4], SgxTextureLayout *layout,
                          uint64_t *content, Error **errp);
/* As sgx_texture_load, in the software sampler's layout (sgx_texture_layout_sampled). */
uint8_t *sgx_texture_load_sampled(Psp2Sgx *s, const uint32_t words[4],
                                  SgxTextureLayout *layout, Error **errp);

#include "psp2-sgx-isp.h"

/*
 * The ISP's region arrays (ISP_MTILE1/2, ISP_MTILE, ISP_RGN_BASE and MASTER_ISP_RGN_BASE1-3)
 * with the last on-screen tile, each core's array base, and the macrotiles the kick renders.
 */
bool sgx_isp_regions(Psp2Sgx *s, SgxRegionLayout *l, uint32_t bases[SGX_NCORES],
                     unsigned *first, unsigned *macrotiles);
/* The on-screen tiles a scene's primitives touch, as the TE bins them: a byte per tile. */
void sgx_isp_scene_tiles(Psp2Sgx *s, const SgxScene *scene, const SgxRegionLayout *l,
                         uint8_t *touched);
/*
 * The waiting scene a render reads, from the region arrays sgx_isp_regions returned and the
 * render's page directory base; NULL for none.
 */
SgxScene *sgx_scene_rendered(Psp2Sgx *s, const SgxRegionLayout *l,
                             const uint32_t regions[SGX_NCORES], uint32_t directory);
/* Returns a rendered scene's parameter pages to the 3D free list and releases the scene. */
bool sgx_scene_reclaim(Psp2Sgx *s, SgxScene *scene, const char **failure);
/* Diagnostic recording only: a float or U8 R target's pixels clamped to RGBA8. */
void sgx_frame_preview(const uint8_t *src, uint8_t *rgba, unsigned pixels, uint32_t format);

static inline uint32_t *sgx_draw_state(const SgxScene *scene, unsigned draw)
{
    return scene->draw + scene->offset[draw];
}

/* A retained vertex: its clip position, then its output words. */
static inline uint32_t *sgx_draw_vertex(const SgxScene *scene, unsigned draw, unsigned vertex)
{
    return sgx_draw_state(scene, draw) + SGX_DRAW_STATE + vertex * SGX_DRAW_VERTEX;
}

static inline unsigned sgx_scene_control(const SgxScene *scene)
{
    return scene->draw_count == 1 && sgx_draw_state(scene, 0)[19] == 0x04001000 ? 64 :
           SGX_MULTI_CONTROL;
}

/* The scenes waiting for a render. */
static inline unsigned sgx_scenes_owned(const Psp2Sgx *s)
{
    unsigned owned = 0;

    for (unsigned n = 0; n < SGX_MAX_SCENES; n++) {
        owned += s->scene[n].owned != 0;
    }
    return owned;
}
/*
 * A read of core <n>'s USE_GLOBCOM<m> (bank address addr, register value v): the first read,
 * by a USSE ldr or the CPU, of the register the core's latch names returns the latched 14 bits
 * and empties the latch (sgx_reg_write).
 */
static inline uint32_t sgx_globcom_read(Psp2Sgx *s, uint32_t addr, uint32_t v)
{
    uint32_t latch, *slot;

    if ((addr & 0x3fff) < 0x0B40 || (addr & 0x3fff) >= 0x0B50 ||
        addr < SGX_CORE_BANK(0) || addr >= SGX_CORE_BANK(SGX_NCORES)) {
        return v;
    }
    slot = &s->globcom_latch[(addr - SGX_CORE_BANK(0)) >> 14];
    latch = qatomic_read(slot);
    if ((latch & 0x80000000u) && (latch >> 16 & 3) == ((addr & 0x3fff) - 0x0B40) / 4 &&
        qatomic_cmpxchg(slot, latch, 0) == latch) {
        return latch & 0x3fff;
    }
    return v;
}

#endif
