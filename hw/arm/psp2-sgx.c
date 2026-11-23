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
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "qemu/sockets.h"
#include "qemu/cutils.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "system/reset.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/core/cpu.h"
#include "exec/cpu-interrupt.h"
#include "psp2.h"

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
#define SGX_EVENT_KICK2         0x0AC0
#define SGX_EVENT_KICK          0x0AC8
#define SGX_USE_SPRV            0x0BA0
#define SGX_BIF_DIR_LIST_BASE1  0x0C38
#define SGX_BIF_BANK0           0x0C78
#define SGX_BIF_DIR_LIST_BASE0  0x0C84

#define SGX_STATUS2_TE_RGNHDR_INIT_COMPLETE 0x20
#define SGX_IR1_SWEVENT         0x40

#define SGX_MAX_THREADS         16
#define SGX_MAX_PDS             32
#define SGX_NREG                128
#define SGX_MAX_VERTICES         128
#define SGX_THREAD_QUANTUM      500         /* USSE instructions before the next thread */
#define SGX_SLICE               4096        /* USSE instructions per tick */
#define SGX_TICK_NS             (100 * SCALE_US)

/* Contiguous bit field hi..lo of a 64-bit USSE instruction. */
#define F(i, hi, lo)    ((uint32_t)(((i) >> (lo)) & ((1ULL << ((hi) - (lo) + 1)) - 1)))

enum { B_R, B_O, B_PA, B_SA, B_IDX1, B_IDX2, B_INDEX, B_SP, B_IMM };

static const uint8_t dest_banks[2][4] = { { B_R, B_O, B_PA, B_IDX1 }, { B_SA, B_SP, B_INDEX, B_IDX2 } };
static const uint8_t src0_banks[2][2] = { { B_R, B_PA }, { B_O, B_SA } };
static const uint8_t src12_banks[2][4] = { { B_R, B_O, B_PA, B_SA }, { B_IDX1, B_SP, B_IMM, B_IDX2 } };
static const uint8_t indexed_banks[4] = { B_R, B_O, B_PA, B_SA };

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
    uint32_t pds_head;
    uint32_t pds_count;
    uint32_t next_id;
    uint32_t rr;
    uint32_t ta_pc, ta_directory, ta_status;
    uint32_t ta_sa[SGX_NREG], ta_state[SGX_NREG], ta_state_count;
    /* Synchronous control-task execution context; never live across a tick. */
    bool ta_executing, ta_failed;
    uint32_t ta_export_words;
    uint32_t ta_vertex_count;
    uint32_t ta_next_pc, ta_clip_count, ta_draw_state_count;
    uint32_t ta_clip[SGX_MAX_VERTICES * 4], ta_draw_state[SGX_NREG];
    uint32_t ta_vertex_pa[SGX_MAX_VERTICES * SGX_NREG];
    uint32_t ta_vertex_task[SGX_MAX_VERTICES * 3];
    uint32_t pbe_pending, pbe_words[6], pbe_sideband, pbe_flags;
    uint32_t scene_owned, scene_page, scene_context, scene_directory;
    int trace;
    int64_t next_trace_ns;      /* diagnostic only, not guest state */
} Psp2Sgx;

/* Level 1: events, register and memory writes, stopped threads. Level 2: every instruction too. */
#define TRACE(s, ...) do { if ((s)->trace) { fprintf(stderr, __VA_ARGS__); } } while (0)
#define TRACE2(s, ...) do { if ((s)->trace >= 2) { fprintf(stderr, __VA_ARGS__); } } while (0)

static void sgx_schedule(Psp2Sgx *s)
{
    if (!timer_pending(s->timer)) {
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SGX_TICK_NS);
    }
}

/* ------------------------------------------------------------------ *
 * Memory through the SGX MMU
 * ------------------------------------------------------------------ */

static uint32_t sgx_phys_ldl(hwaddr pa)
{
    uint8_t buf[4];

    address_space_read(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, buf, 4);
    return ldl_le_p(buf);
}

/*
 * A 32-bit device virtual address through the directory the EDM requestor uses: BIF_BANK0's
 * INDEX_EDM (bits 0..3) picks BIF_DIR_LIST_BASE0..7. 4K pages; a PDE and a PTE are a frame
 * address in bits 12..31 and a valid bit (the tables gpu_es4 builds).
 */
static bool sgx_xlate(Psp2Sgx *s, uint32_t va, hwaddr *pa, const char *what)
{
    uint32_t idx = s->regs[SGX_BIF_BANK0 / 4] & 0xf;
    uint32_t dir, pde, pte;

    if (s->ta_executing) {
        dir = s->ta_directory;
    } else {
        if (idx > 7) {
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: %s: invalid EDM directory index %u\n",
                          what, idx);
            return false;
        }
        dir = idx ? s->regs[(SGX_BIF_DIR_LIST_BASE1 + (idx - 1) * 4) / 4]
                  : s->regs[SGX_BIF_DIR_LIST_BASE0 / 4];
    }
    pde = sgx_phys_ldl((dir & 0xfffff000) + (va >> 22) * 4);

    if (!(pde & 1) || (pde & 0xe)) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: %s: MMU fault at 0x%08x, PDE 0x%08x\n",
                      what, va, pde);
        return false;
    }
    pte = sgx_phys_ldl((pde & 0xfffff000) + ((va >> 12) & 0x3ff) * 4);
    if (!(pte & 1)) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: %s: MMU fault at 0x%08x, PTE 0x%08x\n",
                      what, va, pte);
        return false;
    }
    *pa = (pte & 0xfffff000) | (va & 0xfff);
    return true;
}

static bool sgx_vread(Psp2Sgx *s, uint32_t va, unsigned n, uint32_t *val, const char *what)
{
    uint8_t buf[4] = { 0 };
    hwaddr pa;

    if (!sgx_xlate(s, va, &pa, what)) {
        return false;
    }
    address_space_read(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, buf, n);
    *val = ldl_le_p(buf);
    return true;
}

static bool sgx_vwrite(Psp2Sgx *s, uint32_t va, unsigned n, uint32_t val, const char *what)
{
    uint8_t buf[4];
    hwaddr pa;

    if (!sgx_xlate(s, va, &pa, what)) {
        return false;
    }
    stl_le_p(buf, val);
    address_space_write(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, buf, n);
    return true;
}

/* ------------------------------------------------------------------ *
 * Registers and events
 * ------------------------------------------------------------------ */

static void sgx_queue_pds(Psp2Sgx *s, uint32_t exec, uint32_t units, uint32_t ir0, uint32_t ir1)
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
    sgx_schedule(s);
}

/*
 * A host kick runs the event program of the core it is written to. Which input bits it presents
 * is not established: the first kick (EVENT_KICK2, once, from gpu_es4's SGX start)
 * runs a boot program that ignores them; EVENT_KICK, after every kernel CCB command, is given
 * SWEVENT, which core 0's dispatcher sends to the microkernel's general handler.
 */
static void sgx_kick(Psp2Sgx *s, unsigned core, uint32_t ir1)
{
    unsigned bank = SGX_CORE_BANK(core);

    TRACE(s, "SGX kick core %u IR1 0x%x\n", core, ir1);
    sgx_queue_pds(s, s->regs[(bank + SGX_OTHER_PDS_EXEC) / 4] & ~0xfu,
                  s->regs[(bank + SGX_OTHER_PDS_DATA) / 4] & 0x1f,
                  0, ir1, core + 1);
}

static const uint16_t sgx_service_event_reg[4] = {
    SGX_USE0_SERV_EVENT, SGX_USE1_SERV_EVENT,
    SGX_USE2_SERV_EVENT, SGX_USE3_SERV_EVENT,
};

void sgx_service_end(Psp2Sgx *s, SgxThread *t)
{
    if (t < s->thread || t >= s->thread + SGX_MAX_THREADS) {
        return;
    }
    unsigned thread = t - s->thread;
    unsigned core = s->thread_core[thread];

    if (!core || core > SGX_NCORES || s->thread_pipe[thread] >= 4) {
        return;
    }
    unsigned pipe = s->thread_pipe[thread];
    uint32_t bank = SGX_CORE_BANK(core - 1);
    uint32_t *service = &s->regs[(bank + sgx_service_event_reg[pipe]) / 4];
    uint32_t count = *service & SGX_SERV_EVENT_COUNT;
    bool occupied = false;

    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        if (&s->thread[n] != t && s->thread[n].active &&
            s->thread_core[n] == core && s->thread_pipe[n] == pipe) {
            occupied = true;
            break;
        }
    }
    *service = count | (occupied ? 0 : SGX_SERV_EVENT_EMPTY);
    if (core == 1) {
        s->regs[sgx_service_event_reg[pipe] / 4] = *service;
    }
    TRACE(s, "SGX      event service core %u pipe %u %s count=%u\n",
          core - 1, pipe, occupied ? "busy" : "empty", count);
    s->thread_core[thread] = 0;
    s->thread_pipe[thread] = 0;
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

static void sgx_event_timer_tick(void *opaque)
{
    Psp2Sgx *s = opaque;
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
            TRACE(s, "SGX event timer core %u -> PDS IR0 0x%x\n", core, SGX_IR0_TIMER);
            sgx_queue_pds(s, s->regs[(bank + SGX_OTHER_PDS_EXEC) / 4] & ~0xfu,
                          s->regs[(bank + SGX_OTHER_PDS_DATA) / 4] & 0x1f,
                          SGX_IR0_TIMER, 0, core + 1);
        }
        s->event_deadline[core] += ((now - s->event_deadline[core]) / period + 1) * period;
    }
    sgx_update_irq(s);
    sgx_event_timer_schedule(s);
}

/*
 * Requests that the microkernel writes and then waits for, as request -> status bits. The drawing
 * hardware behind them (tiler, DPM, caches, the system-level cache) is not modelled, so each
 * completes at once: the status bit the firmware polls is set when the request is written. The
 * pairs come from the poll loops in program A.
 * Offsets below 0x4000 apply in the bank written.
 */
static const struct {
    uint16_t req;
    uint32_t mask;
    uint16_t status;
    uint32_t bits;
} sgx_completions[] = {
    { 0x0224, 0x40000000, 0x012C, 0x00000400 },     /* TE_TPCCONTROL FLUSH -> TPC_FLUSH */
    { 0x0224, 0x80000000, 0x012C, 0x00000800 },     /* TE_TPCCONTROL CLEAR -> TPC_CLEAR */
    { 0x024C, 0x00000001, 0x012C, 0x00100000 },     /* MTE_OTPM_OP CSM_INV -> OTPM_INV */
    { 0x024C, 0x00000002, 0x012C, 0x00200000 },     /* MTE_OTPM_OP CSM_LOAD -> OTPM_LOADED */
    { 0x024C, 0x00000004, 0x012C, 0x00080000 },     /* MTE_OTPM_OP CSM_FLUSH -> OTPM_FLUSHED */
    { 0x0380, 0x00000001, 0x0118, 0x00000020 },     /* TE_RGNHDR_INIT -> TE_RGNHDR_INIT_COMPLETE */
    { 0x0694, 0x00000001, 0x012C, 0x00000010 },     /* DPM_TASK_STATE STORE -> DPM_STATE_STORE */
    { 0x0694, 0x00000002, 0x012C, 0x00000040 },     /* DPM_TASK_STATE CLEAR -> DPM_STATE_CLEAR */
    { 0x0694, 0x00000004, 0x012C, 0x00000020 },     /* DPM_TASK_STATE LOAD -> DPM_STATE_LOAD */
    { 0x0698, 0x00000001, 0x012C, 0x00000080 },     /* DPM_TASK_CONTROL STORE -> DPM_CONTROL_STORE */
    { 0x0698, 0x00000002, 0x012C, 0x00000200 },     /* DPM_TASK_CONTROL CLEAR -> DPM_CONTROL_CLEAR */
    { 0x0698, 0x00000004, 0x012C, 0x00000100 },     /* DPM_TASK_CONTROL LOAD -> DPM_CONTROL_LOAD */
    { 0x06A0, 0x00000001, 0x012C, 0x01000000 },     /* DPM_FREE_CONTEXT NOW -> DPM_TA_MEM_FREE */
    { 0x0808, 0x00000001, 0x012C, 0x04000000 },     /* TCU_ICTRL -> TCU_INVALCOMPLETE */
    { 0x0810, 0x00000001, 0x0118, 0x00000080 },     /* DCU_ICTRL -> DCU_INVALCOMPLETE */
    { 0x0AD0, 0x00000001, 0x0138, 0x00000002 },     /* PDS_INV0 DSC -> PDS_CACHE_STATUS DSC_INV0 */
    { 0x0AD4, 0x00000001, 0x0138, 0x00000004 },     /* PDS_INV1 DSC -> DSC_INV1 */
    { 0x0ADC, 0x00000001, 0x0138, 0x00000010 },     /* PDS_INV3 -> DSC_INV3 */
    { 0x0AE0, 0x00000001, 0x0138, 0x00000001 },     /* PDS_INV_CSC KICK -> CSC_INV */
    { 0x435C, 0x00000001, 0x4360, 0x00000001 },     /* MASTER_VDM_PIM CLEAR -> CLEARED */
    { 0x4368, 0x00000001, 0x436C, 0x00000001 },     /* MASTER_DPM_TASK_DPLIST CLEAR -> CLEARED */
    { 0x4D28, 0xffffffff, 0x4D10, 0x00000001 },     /* MASTER_SLC_CTRL_INVAL -> INVAL */
    { 0x4D2C, 0xffffffff, 0x4D10, 0x00000002 },     /* MASTER_SLC_CTRL_FLUSH -> FLUSH */
    { 0x4D34, 0xffffffff, 0x4D10, 0x00000004 },     /* MASTER_SLC_CTRL_FLUSH_INV -> FLUSH_INV */
};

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
static void sgx_update_irq(Psp2Sgx *s)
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
        s->irq_level = level;
    }
    qemu_set_irq(s->irq, level);
}

static void sgx_ta_tick(Psp2Sgx *s);

/* The free-list task latches programmed pointers into the DPM's live list.
 * STATUS1 contains head/tail; STATUS2 contains the previous pointer in its low
 * half (unlike the configuration register). Merely programming a new list does
 * not change the active list. These registers are already migration state. */
static void sgx_dpm_load_free(Psp2Sgx *s, uint32_t bank, bool ta)
{
    unsigned config = ta ? 0x061c : 0x0604;
    unsigned previous = ta ? 0x0648 : 0x064c;
    unsigned status1 = ta ? 0x0700 : 0x070c;
    unsigned status2 = ta ? 0x0710 : 0x071c;

    s->regs[(bank + status1) / 4] = s->regs[(bank + config) / 4];
    s->regs[(bank + status2) / 4] = s->regs[(bank + previous) / 4] >> 16;
    s->regs[(bank + SGX_EVENT_STATUS2) / 4] |= ta ? 1 : 2;
    TRACE(s, "SGX DPM %s free list loaded head=%04x tail=%04x previous=%04x\n",
          ta ? "TA" : "3D", s->regs[(bank + status1) / 4] & 0xffff,
          s->regs[(bank + status1) / 4] >> 16, s->regs[(bank + status2) / 4]);
}

static bool sgx_region_init(Psp2Sgx *s)
{
    uint32_t x = s->regs[0x208 / 4], y = s->regs[0x20c / 4];
    unsigned count = x >> 31 ? 4 : 2;
    unsigned width = count == 4 ? (x >> 22) & 255 : (x >> 12) & 255;
    unsigned height = count == 4 ? (y >> 22) & 255 : (y >> 12) & 255;
    unsigned xmax = s->regs[0x210 / 4] & 255;
    unsigned ymax = (s->regs[0x210 / 4] >> 12) & 255;
    unsigned idx = (s->regs[SGX_BIF_BANK0 / 4] >> 4) & 15;
    uint32_t saved_dir = s->ta_directory;
    bool saved_executing = s->ta_executing, ok = false;
    unsigned bytes;
    g_autofree uint8_t *headers = NULL;
    hwaddr pages[4][48];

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
    /* Preflight every target page before writing any core's array. The observed
     * arrays are page aligned and shared dimensions apply to all four cores. */
    for (unsigned core = 0; core < 4; core++) {
        uint32_t base = s->regs[(0x821c + core * 0x4000) / 4];
        if (base & 4095 || (uint64_t)base + bytes > (1ULL << 32)) {
            goto out;
        }
        for (unsigned page = 0; page < (bytes + 4095) / 4096; page++) {
            if (!sgx_xlate(s, base + page * 4096, &pages[core][page], "region init")) {
                goto out;
            }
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
        for (unsigned offset = 0; offset < bytes; offset += 4096) {
            if (address_space_write(&address_space_memory, pages[core][offset / 4096],
                                    MEMTXATTRS_UNSPECIFIED, headers + offset,
                                    MIN(4096, bytes - offset)) != MEMTX_OK) {
                goto out;
            }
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

static void sgx_reg_write(Psp2Sgx *s, uint32_t off, uint32_t val, bool host)
{
    uint32_t base = off & 0x3fff, bank = off & ~0x3fffu;
    bool master = bank == 0x4000;

    TRACE(s, "SGX      REG WR 0x%05x = 0x%x (%s)\n", off, val, host ? "host" : "usse");
    s->regs[off / 4] = val;
    if (base == SGX_EVENT_TIMER && bank >= SGX_CORE_BANK(0) &&
        bank < SGX_CORE_BANK(SGX_NCORES)) {
        sgx_event_timer_program(s, (bank - SGX_CORE_BANK(0)) >> 14, val);
    }
    if (off == SGX_TE_RGNHDR_INIT && (val & 1) &&
        getenv("PSP2_SGX_REGION_INIT") && !sgx_region_init(s)) {
        /* Do not acknowledge failed writes as an initialized region array. */
        s->regs[SGX_EVENT_STATUS2 / 4] &= ~SGX_STATUS2_TE_RGNHDR_INIT_COMPLETE;
        sgx_update_irq(s);
        return;
    }
    if (!master && (val & 1) && (base == 0x0680 || base == 0x0684)) {
        sgx_dpm_load_free(s, bank, base == 0x0684);
    }
    if (base == 0x0200 && (val & 1)) {
        if (s->ta_status == 1 || s->ta_status == 2 || s->ta_status == 4) {
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: TA kick while job pending\n");
        } else {
            uint32_t idx = (s->regs[SGX_BIF_BANK0 / 4] >> 4) & 0xf;
            if (idx > 7) {
                s->ta_status = 3;
            } else {
                s->ta_directory = s->regs[(idx ? SGX_BIF_DIR_LIST_BASE1 +
                                                   (idx - 1) * 4 : SGX_BIF_DIR_LIST_BASE0) / 4];
                s->ta_pc = s->regs[(bank + 0x0238) / 4] & ~3u;
                s->ta_status = 1;
                s->ta_clip_count = 0;
                sgx_schedule(s);
            }
        }
    }
    for (unsigned n = 0; n < ARRAY_SIZE(sgx_completions); n++) {
        uint32_t req = sgx_completions[n].req;

        if ((req >= 0x4000 ? off == req : !master && base == req) && (val & sgx_completions[n].mask)) {
            uint32_t status = sgx_completions[n].status;

            s->regs[((req >= 0x4000 ? 0 : bank) + status) / 4] |= sgx_completions[n].bits;
        }
    }
    for (unsigned n = 0; n < ARRAY_SIZE(sgx_clears); n++) {
        uint32_t clear = sgx_clears[n].clear;

        if (clear >= 0x4000 ? off == clear : !master && base == clear) {
            s->regs[((clear >= 0x4000 ? 0 : bank) + sgx_clears[n].status) / 4] &= ~val;
        }
    }
    if ((base == SGX_EVENT_KICK2 || base == SGX_EVENT_KICK) && host && bank >= SGX_CORE_BANK(0) &&
        (val & 1)) {
        s->regs[off / 4] = 0;
        sgx_kick(s, (bank - SGX_CORE_BANK(0)) >> 14, base == SGX_EVENT_KICK ? SGX_IR1_SWEVENT : 0);
    }
    sgx_update_irq(s);
}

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
    uint32_t val = s->regs[(addr & ~3) / 4];

    return val;
}

static void psp2_sgx_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    sgx_reg_write(opaque, addr & ~3, val, true);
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

static bool sgx_stop(Psp2Sgx *s, SgxThread *t, const char *why, uint64_t insn)
{
    TRACE(s, "SGX STOP thread=%u base=%u pc=%x insn=%016" PRIx64
          " reason=%s r0=%08x r1=%08x r2=%08x r3=%08x r4=%08x\n",
          t->id, t->cbase, t->pc - 1, insn, why, t->r[0], t->r[1],
          t->r[2], t->r[3], t->r[4]);
    qemu_log_mask(LOG_UNIMP, "psp2.sgx: thread %u stopped at %u:0x%05x (%016" PRIx64 "): %s\n",
                  t->id, t->cbase, t->pc - 1, insn, why);
    t->active = 0;
    if (s->ta_executing) {
        s->ta_failed = true;
    }
    return false;
}

static bool sgx_get(Psp2Sgx *s, SgxThread *t, unsigned bank, unsigned num, uint32_t *v)
{
    unsigned n;

    switch (bank) {
    case B_R:
        if (num >= 124) {
            return false;       /* aliases FPINTERNAL */
        }
        *v = t->r[num];
        return true;
    case B_O:
        *v = t->o[num & 127];
        return true;
    case B_PA:
        *v = t->pa[num & 127];
        return true;
    case B_SA:
        *v = (s->ta_executing ? s->ta_sa : s->sa)[num & 127];
        return true;
    case B_IMM:
        *v = num;
        return true;
    case B_IDX1:
    case B_IDX2:
        /* Assumed VEC34 split: the bank in the top two bits, a 5-bit offset. */
        n = t->idx[bank == B_IDX1 ? 1 : 2] + (num & 0x1f);
        return n < SGX_NREG && sgx_get(s, t, indexed_banks[(num >> 5) & 3], n, v);
    case B_INDEX:
        *v = (num & 1) ? t->idx[1] : t->idx[2];
        return true;
    }
    return false;
}

static bool sgx_put(Psp2Sgx *s, SgxThread *t, unsigned bank, unsigned num, uint32_t v)
{
    unsigned n;

    switch (bank) {
    case B_R:
        if (num >= 124) {
            return false;
        }
        t->r[num] = v;
        break;
    case B_O:
        t->o[num & 127] = v;
        break;
    case B_PA:
        t->pa[num & 127] = v;
        break;
    case B_SA:
        (s->ta_executing ? s->ta_sa : s->sa)[num & 127] = v;
        break;
    case B_IDX1:
    case B_IDX2:
        n = t->idx[bank == B_IDX1 ? 1 : 2] + (num & 0x1f);
        return n < SGX_NREG && sgx_put(s, t, indexed_banks[(num >> 5) & 3], n, v);
    case B_INDEX:
        if (num & 1) {
            t->idx[1] = v;
        }
        if (num & 2) {
            t->idx[2] = v;
        }
        break;
    default:
        return false;
    }
    return true;
}

/* Extended (3-bit) and short (2-bit) instruction predicates; -1 for pn, which is not modelled. */
static int sgx_pred(SgxThread *t, unsigned v, bool ext)
{
    if (!ext) {
        static const int8_t map[4] = { 8, 0, 1, 12 };
        v = map[v];
        return v == 8 ? 1 : v == 12 ? !t->p[0] : t->p[v];
    }
    switch (v) {
    case 0: return 1;
    case 1: case 2: case 3: case 4: return t->p[v - 1];
    case 5: return !t->p[0];
    case 6: return !t->p[1];
    }
    return -1;
}

/*
 * The end of a phase: continue at the next phase a PHAS declared, or end the thread. A thread
 * that carries a monitor (setm after the emitpds that started it) counts its completion in core
 * 0's USE_GLOBCOM<n>, which the emitting thread polls and clears (A 0x0ea5..0x0eaa). That the
 * monitor counts completed tasks is inferred from that use.
 */
static void sgx_end_phase(Psp2Sgx *s, SgxThread *t)
{
    if (t->next_phase >= 0) {
        t->pc = t->next_phase;
        t->next_phase = -1;
        return;
    }
    t->active = 0;
    if (t->monitor) {
        uint32_t *count = &s->regs[(SGX_CORE_BANK(0) + 0x0B40 + t->monitor * 4) / 4];

        *count = (*count & ~0xffu) | ((*count + 1) & 0xff);
        TRACE(s, "SGX      thread %u done: USE_GLOBCOM%u = 0x%x\n", t->id, t->monitor, *count);
    }
}

static int32_t sext32(uint32_t v, unsigned bits)
{
    return bits == 32 ? (int32_t)v : (int32_t)(v << (32 - bits)) >> (32 - bits);
}

static bool sgx_vbw(Psp2Sgx *s, SgxThread *t, uint64_t i)
{
    unsigned bits = F(i, 34, 34) ? 16 : 32, rot;
    uint32_t mask = bits == 16 ? 0xffff : 0xffffffff, a, b, v;
    int take = sgx_pred(t, F(i, 58, 56), true);

    if (take <= 0) {
        return take == 0 || sgx_stop(s, t, "predicate pn", i);
    }
    if (F(i, 47, 44)) {
        unsigned count = F(i, 47, 44) + 1;
        unsigned dest = F(i, 27, 21), src1 = F(i, 13, 7), src2 = F(i, 6, 0);
        unsigned db = dest_banks[F(i, 51, 51)][F(i, 33, 32)];
        unsigned b1 = src12_banks[F(i, 49, 49)][F(i, 31, 30)];
        unsigned b2 = src12_banks[F(i, 48, 48)][F(i, 29, 28)];
        uint64_t scalar = i & ~((15ULL << 44) | (1ULL << 50));
        if (!F(i, 53, 53) || db > B_SA || b1 > B_SA ||
            (b2 > B_SA && b2 != B_IMM) || dest + count > SGX_NREG ||
            src1 + count > SGX_NREG || (b2 != B_IMM && src2 + count > SGX_NREG)) {
            return sgx_stop(s, t, "vbw indexed/MOE repeat", i);
        }
        for (unsigned n = 0; n < count; n++) {
            uint64_t op = (scalar & ~((127ULL << 21) | (127ULL << 7))) |
                          ((uint64_t)(dest + n) << 21) | ((uint64_t)(src1 + n) << 7);
            if (b2 != B_IMM) {
                op = (op & ~127ULL) | (src2 + n);
            }
            if (!sgx_vbw(s, t, op)) {
                return false;
            }
        }
        if (F(i, 50, 50)) {
            sgx_end_phase(s, t);
        }
        return true;
    }
    if (!sgx_get(s, t, src12_banks[F(i, 49, 49)][F(i, 31, 30)], F(i, 13, 7), &a)) {
        return sgx_stop(s, t, "vbw source 1", i);
    }
    if (F(i, 48, 48) && F(i, 29, 28) == 2) {
        b = F(i, 6, 0) | F(i, 20, 14) << 7 | F(i, 37, 36) << 14;
    } else if (!sgx_get(s, t, src12_banks[F(i, 48, 48)][F(i, 29, 28)], F(i, 6, 0), &b)) {
        return sgx_stop(s, t, "vbw source 2", i);
    }
    a &= mask;
    b &= mask;
    rot = F(i, 42, 38) % bits;
    if (rot) {
        b = ((b << rot) | (b >> (bits - rot))) & mask;
    }
    if (F(i, 43, 43)) {
        b = ~b & mask;
    }
    switch (F(i, 61, 59) << 1 | F(i, 35, 35)) {
    case 2 << 1 | 0: v = a & b; break;
    case 2 << 1 | 1: v = a | b; break;
    case 3 << 1 | 0:
    case 3 << 1 | 1: v = a ^ b; break;
    case 4 << 1 | 0: v = b < 32 ? (a << b) & mask : 0; break;
    case 4 << 1 | 1: rot = b % bits; v = rot ? ((a << rot) | (a >> (bits - rot))) & mask : a; break;
    case 5 << 1 | 0: v = b < 32 ? a >> b : 0; break;
    case 5 << 1 | 1: v = (uint32_t)(sext32(a, bits) >> (b > 31 ? 31 : b)) & mask; break;
    default:
        return sgx_stop(s, t, "vbw operation", i);
    }
    if (!sgx_put(s, t, dest_banks[F(i, 51, 51)][F(i, 33, 32)], F(i, 27, 21), v)) {
        return sgx_stop(s, t, "vbw destination", i);
    }
    if (F(i, 50, 50)) {
        sgx_end_phase(s, t);
    }
    return true;
}

/*
 * A test: an ALU operation on the two sources, then a zero test (0 none, 1 zero, 2 non-zero) and a
 * sign test (0 none, 1 negative, 2 positive) combined as Vita3K's translator does. A subtraction
 * compares the sources; other operations test their result. A non-subtract sign test 2 is "sign
 * bit clear", zero included - the microkernel's polls rely on it (SHL by 26, then wait while the
 * sign is clear, at A 0x219).
 */
static bool sgx_vtst(Psp2Sgx *s, SgxThread *t, uint64_t i)
{
    unsigned sel = F(i, 19, 18), op = F(i, 17, 14), zero = F(i, 41, 40), sign = F(i, 43, 42);
    unsigned bits = 32;
    bool sub = false, sgn = false, cond;
    uint32_t a, b, res, mask;
    int64_t x, y;
    int take = sgx_pred(t, F(i, 58, 56), true);

    if (take <= 0) {
        return take == 0 || sgx_stop(s, t, "predicate pn", i);
    }
    if (F(i, 45, 44) || F(i, 38, 36) || F(i, 50, 50)) {
        return sgx_stop(s, t, "vtst repeat, channel or negated source", i);
    }
    if (!sgx_get(s, t, src12_banks[F(i, 49, 49)][F(i, 31, 30)], F(i, 13, 7), &a) ||
        !sgx_get(s, t, src12_banks[F(i, 48, 48)][F(i, 29, 28)], F(i, 6, 0), &b)) {
        return sgx_stop(s, t, "vtst source", i);
    }
    if (sel == 1 && op >= 6 && op <= 11) {
        bits = 16;
    }
    mask = bits == 16 ? 0xffff : 0xffffffff;
    a &= mask;
    b &= mask;
    switch (sel << 4 | op) {
    case 1 << 4 | 6:  sgn = true; /* fall through */
    case 1 << 4 | 9:  res = (a + b) & mask; break;
    case 1 << 4 | 7:  sgn = true; /* fall through */
    case 1 << 4 | 10: res = (a - b) & mask; sub = true; break;
    case 1 << 4 | 8:  sgn = true; /* fall through */
    case 1 << 4 | 11: res = (a * b) & mask; break;
    case 1 << 4 | 12: sgn = true; /* fall through */
    case 1 << 4 | 13: res = a + b; break;
    case 1 << 4 | 14: sgn = true; /* fall through */
    case 1 << 4 | 15: res = a - b; sub = true; break;
    case 3 << 4 | 0:  res = a & b; break;
    case 3 << 4 | 1:  res = a | b; break;
    case 3 << 4 | 2:  res = a ^ b; break;
    case 3 << 4 | 3:  res = b < 32 ? a << b : 0; break;
    case 3 << 4 | 4:  res = b < 32 ? a >> b : 0; break;
    case 3 << 4 | 5:  b %= 32; res = b ? (a << b) | (a >> (32 - b)) : a; break;
    case 3 << 4 | 7:  res = (uint32_t)((int32_t)a >> (b > 31 ? 31 : b)); break;
    default:
        return sgx_stop(s, t, "vtst operation", i);
    }
    if (sub) {
        x = sgn ? sext32(a, bits) : (int64_t)a;
        y = sgn ? sext32(b, bits) : (int64_t)b;
    } else {
        x = sext32(res, bits);
        y = 0;
        if (sign == 2 && zero != 1) {
            zero = 1;
        }
    }
    if (zero == 0 && sign == 0) {
        cond = true;
    } else if (sign == 0) {
        cond = zero == 1 ? x == y : x != y;
    } else if (sign == 1) {
        cond = zero == 1 ? x <= y : x < y;
    } else {
        cond = zero == 1 ? x >= y : x > y;
    }
    t->p[F(i, 35, 34)] = cond;
    TRACE2(s, "SGX      p%u = %d (0x%x, 0x%x -> 0x%x)\n", F(i, 35, 34), cond, a, b, res);
    if (F(i, 20, 20) &&
        !sgx_put(s, t, dest_banks[F(i, 51, 51)][F(i, 33, 32)], F(i, 27, 21), res)) {
        return sgx_stop(s, t, "vtst destination", i);
    }
    return true;
}

static bool sgx_vldst(Psp2Sgx *s, SgxThread *t, uint64_t i)
{
    static const uint8_t sizes[4] = { 4, 2, 1, 8 };
    unsigned size = sizes[F(i, 37, 36)], count = F(i, 47, 44) + 1, imode = F(i, 41, 40), n;
    unsigned bbank = src0_banks[F(i, 50, 50)][F(i, 34, 34)], bn = F(i, 20, 14);
    unsigned s1bank = src12_banks[F(i, 49, 49)][F(i, 31, 30)], s1n = F(i, 13, 7);
    unsigned s2bank = src12_banks[F(i, 48, 48)][F(i, 29, 28)], s2n = F(i, 6, 0);
    uint32_t base, step, addr, v;
    bool fetch = !F(i, 53, 53);
    int take = sgx_pred(t, F(i, 58, 56), true);

    if (take <= 0) {
        return take == 0 || sgx_stop(s, t, "predicate pn", i);
    }
    if (size == 8 || F(i, 43, 42) || F(i, 38, 38) || imode == 3 || (F(i, 53, 53) && count > 1)) {
        return sgx_stop(s, t, "vldst mode", i);
    }
    if (!sgx_get(s, t, bbank, bn, &base)) {
        return sgx_stop(s, t, "vldst base", i);
    }
    if (s1bank == B_IMM) {
        step = s1n * size;
    } else if (!sgx_get(s, t, s1bank, s1n, &step)) {
        return sgx_stop(s, t, "vldst offset", i);
    }
    if (F(i, 35, 35)) {
        step = -step;
    }
    addr = imode == 2 && !fetch ? base : base + step;
    if (fetch && imode == 0) {
        addr += F(i, 35, 35) ? -size : size;
    }
    if (imode == 1 && !sgx_put(s, t, bbank, bn, addr)) {
        return sgx_stop(s, t, "vldst pre-increment base", i);
    }
    if (imode == 2 && !sgx_put(s, t, bbank, bn,
                             base + (fetch ? count * size : step))) {
        return sgx_stop(s, t, "vldst post-increment base", i);
    }
    switch (F(i, 60, 59)) {
    case 1:
        for (n = 0; n < count; n++) {
            if (!sgx_vread(s, addr + n * size, size, &v, "load") ||
                !sgx_put(s, t, F(i, 39, 39) ? B_PA : B_R, F(i, 27, 21) + n,
                         size == 4 ? v : v & ((1u << (8 * size)) - 1))) {
                return sgx_stop(s, t, "vldst load", i);
            }
        }
        return true;
    case 2:
        for (n = 0; n < count; n++) {
            if (s2bank == B_IMM) {
                v = s2n;
            } else if (!sgx_get(s, t, s2bank, s2n + n, &v)) {
                return sgx_stop(s, t, "vldst store source", i);
            }
            if (!sgx_vwrite(s, addr + n * size, size, v, "store")) {
                return sgx_stop(s, t, "vldst store", i);
            }
        }
        return true;
    }
    return sgx_stop(s, t, "vldst operation", i);
}

/* Integer multiply-add: dest = src0 * src1 + src2. */
static bool sgx_imad(Psp2Sgx *s, SgxThread *t, uint64_t i, unsigned op1)
{
    uint32_t g0, g1, g2, v;
    int32_t s0, s1, s2;
    bool ext = op1 == 0x1a;
    int take = sgx_pred(t, ext ? F(i, 58, 56) : F(i, 58, 57), ext);

    if (take <= 0) {
        return take == 0 || sgx_stop(s, t, "predicate pn", i);
    }
    if (!sgx_get(s, t, src0_banks[ext ? F(i, 47, 47) : 0][F(i, 34, 34)], F(i, 20, 14), &g0) ||
        !sgx_get(s, t, src12_banks[F(i, 49, 49)][F(i, 31, 30)], F(i, 13, 7), &g1) ||
        !sgx_get(s, t, src12_banks[F(i, 48, 48)][F(i, 29, 28)], F(i, 6, 0), &g2)) {
        return sgx_stop(s, t, "multiply-add source", i);
    }
    switch (op1) {
    case 0x15:                                  /* i32mad: 16 x 16 + 32 */
        if (F(i, 46, 44) || F(i, 42, 42) || F(i, 56, 56) || F(i, 53, 52) || F(i, 39, 38) != 2) {
            return sgx_stop(s, t, "i32mad variant", i);
        }
        s0 = F(i, 43, 43) ? (int16_t)g0 : (int32_t)(g0 & 0xffff);
        s1 = F(i, 43, 43) ? (int16_t)g1 : (int32_t)(g1 & 0xffff);
        v = (uint32_t)((int64_t)s0 * s1) + g2;
        break;
    case 0x14:                                  /* i16mad; assumed: src2_neg subtracts */
        if (F(i, 46, 44) || (F(i, 43, 42) & 1) || F(i, 41, 38) || F(i, 56, 56)) {
            return sgx_stop(s, t, "i16mad variant", i);
        }
        if (F(i, 43, 42) == 2) {
            s0 = (int16_t)g0, s1 = (int16_t)g1, s2 = (int16_t)g2;
        } else {
            s0 = g0 & 0xffff, s1 = g1 & 0xffff, s2 = g2 & 0xffff;
        }
        v = (uint32_t)(F(i, 53, 53) ? (int64_t)s0 * s1 - s2 : (int64_t)s0 * s1 + s2) & 0xffff;
        break;
    default:                                    /* i32mad2 */
        if (F(i, 53, 52) || F(i, 46, 44) || F(i, 40, 40)) {
            return sgx_stop(s, t, "i32mad2 variant", i);
        }
        v = g0 * g1 + (F(i, 39, 39) ? -g2 : g2);
        break;
    }
    if (!sgx_put(s, t, dest_banks[F(i, 51, 51)][F(i, 33, 32)], F(i, 27, 21), v)) {
        return sgx_stop(s, t, "multiply-add destination", i);
    }
    if (F(i, 50, 50)) {
        sgx_end_phase(s, t);
    }
    return true;
}

/* The special class, op1 = 0x1F. */
static bool sgx_special(Psp2Sgx *s, SgxThread *t, uint64_t i, uint32_t here)
{
    uint32_t hi = i >> 32, lo = (uint32_t)i;
    unsigned cat = F(hi, 21, 20), sub = F(hi, 26, 24);
    uint32_t v, s0, s1, s2, index;
    unsigned b1, b2;
    int take;

    if (cat == 0 && !F(hi, 22, 22)) {                         /* flow control */
        unsigned flow = F(hi, 8, 6);

        if (flow == 5) {                                        /* nop */
            if (F(hi, 18, 18)) {
                sgx_end_phase(s, t);
            }
            return true;
        }
        take = sgx_pred(t, sub, true);
        if (take <= 0) {
            return take == 0 || sgx_stop(s, t, "predicate pn", i);
        }
        switch (flow) {
        case 0:
        case 1:
            if (F(hi, 19, 19)) {
                return sgx_stop(s, t, "branch exception", i);
            }
            if (F(hi, 9, 9)) {
                t->lnk = here + 1;
            }
            t->pc = flow == 0 ? lo & 0xfffff : (here + sext32(lo & 0xfffff, 20)) & 0xfffff;
            return true;
        case 2:                                                 /* lapc */
            t->pc = t->lnk;
            return true;
        case 3:                                                 /* setl: link = source 1 */
            if (!sgx_get(s, t, src12_banks[F(hi, 17, 17)][F(lo, 31, 30)], F(lo, 13, 7), &t->lnk)) {
                return sgx_stop(s, t, "setl source", i);
            }
            return true;
        case 4:                                                 /* savl: destination = link */
            if (!sgx_put(s, t, dest_banks[F(hi, 19, 19)][F(hi, 1, 0)], F(lo, 27, 21), t->lnk)) {
                return sgx_stop(s, t, "savl destination", i);
            }
            return true;
        }
        return sgx_stop(s, t, "flow control operation", i);
    }
    if (cat == 0) {                                             /* OTHER2: phas */
        if (sub != 2) {
            return sgx_stop(s, t, "OTHER2 operation", i);
        }
        if (F(hi, 23, 23)) {
            /*
             * sprvv: the next phase is the supervisor vector. Assumed to be core 0's USE_SPRV, the
             * core whose pipe runs the microkernel; its code returns with a phas.end whose address
             * gpuinit patched to the instruction after the sprvv.
             */
            t->next_phase = s->regs[(SGX_CORE_BANK(0) + SGX_USE_SPRV) / 4] & 0xfffff;
        } else if (F(hi, 18, 18)) {
            t->next_phase = F(hi, 10, 8) == 7 ? -1 : (int32_t)(lo & 0xfffff);
        } else {
            return sgx_stop(s, t, "phas with register operands", i);
        }
        if (F(hi, 19, 19)) {
            sgx_end_phase(s, t);
        }
        return true;
    }
    if (cat == 1) {
        return true;                    /* MOE control: affects repeats only, none are used */
    }
    if (cat != 2) {
        return sgx_stop(s, t, "visibility test operation", i);
    }
    switch (sub) {
    case 0:                             /* idf: memory access here is immediate */
    case 1:                             /* wdf */
    case 5:                             /* lock / release: one thread runs at a time */
    case 7:                             /* wop */
        return true;
    case 2:                             /* setm: attach a monitor to the task just emitted */
        if (s->pds_count) {
            s->pds_monitor[(s->pds_head + s->pds_count - 1) % SGX_MAX_PDS] = F(lo, 3, 0);
        } else {
            qemu_log_mask(LOG_UNIMP, "psp2.sgx: setm #%u with no task queued\n", F(lo, 3, 0));
        }
        return true;
    case 3:                             /* emit */
        if (F(hi, 15, 14) == 0) {       /* SGX543 unified-store EMITPIX */
            unsigned banks[3] = {
                src0_banks[F(hi, 19, 19)][F(hi, 2, 2)],
                src12_banks[F(hi, 17, 17)][F(lo, 31, 30)],
                src12_banks[F(hi, 16, 16)][F(lo, 29, 28)]
            };
            unsigned numbers[3] = { F(lo, 20, 14), F(lo, 13, 7), F(lo, 6, 0) };
            uint32_t words[6];

            if (s->pbe_pending) {
                return sgx_stop(s, t, "PBE command awaits pixel writeback", i);
            }
            for (unsigned k = 0; k < 3; k++) {
                if (banks[k] == B_IMM) {
                    /* Only zero immediate pairs are established by the EOR
                     * program. Do not guess extension rules for other values. */
                    if (numbers[k]) {
                        return sgx_stop(s, t, "nonzero immediate PBE pair", i);
                    }
                    words[k * 2] = words[k * 2 + 1] = 0;
                } else if (numbers[k] >= SGX_NREG / 2 ||
                           !sgx_get(s, t, banks[k], numbers[k] * 2, &words[k * 2]) ||
                           !sgx_get(s, t, banks[k], numbers[k] * 2 + 1, &words[k * 2 + 1])) {
                    return sgx_stop(s, t, "PBE source pair", i);
                }
            }
            memcpy(s->pbe_words, words, sizeof(words));
            s->pbe_sideband = (F(hi, 23, 22) << 12) | (F(hi, 8, 3) << 6) | F(lo, 27, 22);
            s->pbe_flags = F(lo, 21, 21) | (F(hi, 1, 0) << 1);
            s->pbe_pending = 1;
            TRACE(s, "SGX PBE pending words=%08x/%08x/%08x/%08x/%08x/%08x sideband=%x flags=%x\n",
                  words[0], words[1], words[2], words[3], words[4], words[5],
                  s->pbe_sideband, s->pbe_flags);
            /* FREEP releases a pixel partition, not the USSE task. END is
             * independent and ends the phase only when explicitly encoded. */
            if (F(hi, 18, 18)) {
                sgx_end_phase(s, t);
            }
            return true;
        }
        if (s->ta_executing && F(hi, 15, 14) == 1 && !F(hi, 12, 12)) {
            if (!s->ta_export_words || s->ta_export_words > SGX_NREG) {
                return sgx_stop(s, t, "invalid MTE state export size", i);
            }
            s->ta_state_count = s->ta_export_words;
            memcpy(s->ta_state, t->o, s->ta_state_count * sizeof(uint32_t));
            TRACE(s, "SGX TA EMITST words=%u header=%08x\n",
                  s->ta_state_count, s->ta_state[0]);
            for (unsigned n = 0; n < s->ta_state_count; n++) {
                TRACE(s, "SGX TA state[%u]=%08x\n", n, s->ta_state[n]);
            }
            if (F(hi, 16, 16)) {
                sgx_end_phase(s, t);
            }
            return true;
        }
        if (F(hi, 15, 14) != 2) {
            return sgx_stop(s, t, "emit to a target other than the PDS", i);
        }
        b1 = src12_banks[F(hi, 17, 17)][F(lo, 31, 30)];
        b2 = src12_banks[F(hi, 16, 16)][F(lo, 29, 28)];
        if (!sgx_get(s, t, src0_banks[F(hi, 19, 19)][F(hi, 2, 2)], F(lo, 20, 14) * 2, &s0) ||
            !sgx_get(s, t, b1, F(lo, 13, 7) * (b1 == B_IMM ? 1 : 2), &s1) ||
            !sgx_get(s, t, b2, F(lo, 6, 0) * (b2 == B_IMM ? 1 : 2), &s2)) {
            return sgx_stop(s, t, "emit source", i);
        }
        TRACE(s, "SGX      EMITPDS exec 0x%x data %u IR0 0x%x (task word 0x%x)\n",
              s1 << 4, (s0 >> 23) & 0x1f, s2, s0);
        sgx_queue_pds(s, s1 << 4, (s0 >> 23) & 0x1f, s2, 0);
        return true;
    case 4:                             /* limm */
        take = sgx_pred(t, F(hi, 11, 9), true);
        if (take <= 0) {
            return take == 0 || sgx_stop(s, t, "predicate pn", i);
        }
        v = (((((hi & 0x1f0) << 3) | (hi & 0xfffff000)) << 14) | (lo & 0x1fffff));
        if (!sgx_put(s, t, dest_banks[F(hi, 19, 19)][F(hi, 1, 0)], F(lo, 27, 21), v)) {
            return sgx_stop(s, t, "limm destination", i);
        }
        if (F(hi, 18, 18)) {
            sgx_end_phase(s, t);
        }
        return true;
    case 6:                             /* ldr / str: SGX control registers */
        if (F(hi, 15, 12)) {
            return sgx_stop(s, t, "ldr/str repeat", i);
        }
        if (F(hi, 16, 16) && F(lo, 29, 28) == 2) {
            index = F(lo, 6, 0) | F(lo, 20, 14) << 7 | F(hi, 5, 2) << 14;
        } else if (!sgx_get(s, t, src12_banks[F(hi, 16, 16)][F(lo, 29, 28)], F(lo, 6, 0), &index)) {
            return sgx_stop(s, t, "ldr/str register number", i);
        }
        if (index * 4 >= SGX_SIZE) {
            return sgx_stop(s, t, "ldr/str register out of range", i);
        }
        if (F(hi, 19, 19)) {
            take = sgx_pred(t, F(hi, 10, 9), false);
            if (!take) {
                return true;
            }
            if (!sgx_get(s, t, src12_banks[F(hi, 17, 17)][F(lo, 31, 30)], F(lo, 13, 7), &v)) {
                return sgx_stop(s, t, "str source", i);
            }
            sgx_reg_write(s, index * 4, v, false);
            return true;
        }
        v = s->regs[index];
        TRACE2(s, "SGX      REG RD 0x%05x -> 0x%x (usse)\n", index * 4, v);
        if (!sgx_put(s, t, F(hi, 7, 7) ? B_PA : B_R, F(lo, 27, 21), v)) {
            return sgx_stop(s, t, "ldr destination", i);
        }
        return true;
    }
    return sgx_stop(s, t, "special operation", i);
}

static void sgx_step(Psp2Sgx *s, SgxThread *t)
{
    uint32_t base = (s->regs[(SGX_USE_CODE_BASE0 + t->cbase * 4) / 4] & 0x03ffffff) << 6;
    uint32_t lo, hi, here = t->pc;
    uint64_t insn;
    unsigned op1;

    if (!sgx_vread(s, base + here * 8, 4, &lo, "USSE fetch") ||
        !sgx_vread(s, base + here * 8 + 4, 4, &hi, "USSE fetch")) {
        sgx_stop(s, t, "fetch outside the SGX MMU", 0);
        return;
    }
    insn = (uint64_t)hi << 32 | lo;
    t->pc = here + 1;
    TRACE2(s, "SGX T%u %u:0x%05x %016" PRIx64 "\n", t->id, t->cbase, here, insn);
    op1 = insn >> 59;
    switch (op1) {
    case 0x09:
        sgx_vtst(s, t, insn);
        break;
    case 0x0a ... 0x0e:
        sgx_vbw(s, t, insn);
        break;
    case 0x14:
        sgx_imad(s, t, insn, op1);
        break;
    case 0x15:
        if ((insn & 0xf800833800000000ULL) != 0xa800000000000000ULL) {
            sgx_stop(s, t, "unmatched instruction", insn);
            break;
        }
        sgx_imad(s, t, insn, op1);
        break;
    case 0x1a:
        if ((insn & 0xf8000c7800000000ULL) != 0xd000000000000000ULL) {
            sgx_stop(s, t, "unmatched instruction", insn);
            break;
        }
        sgx_imad(s, t, insn, op1);
        break;
    case 0x1d:
    case 0x1e:
        sgx_vldst(s, t, insn);
        break;
    case 0x1f:
        sgx_special(s, t, insn, here);
        break;
    default:
        sgx_stop(s, t, "instruction class not modelled", insn);
        break;
    }
}

/* ------------------------------------------------------------------ *
 * PDS
 * ------------------------------------------------------------------ */

static SgxThread *sgx_new_thread(Psp2Sgx *s)
{
    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        if (!s->thread[n].active) {
            SgxThread *t = &s->thread[n];

            memset(t, 0, sizeof(*t));
            t->active = 1;
            t->next_phase = -1;
            t->id = ++s->next_id;
            return t;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: no free USSE thread\n");
    return NULL;
}

/*
 * One PDS program run: data rows of two dwords interleaved between ds0 and ds1,
 * code after the data. The forms in the Vita's event and task programs are modelled: movs to
 * DOUTU (start a USSE task), DOUTA (primary attribute), DOUTD (DMA load into the secondary
 * attributes), mov32, the tests, branches, call/return, the logic and shift operations.
 */
static void sgx_run_pds(Psp2Sgx *s, uint32_t exec, uint32_t units, uint32_t ir0, uint32_t ir1,
                        uint32_t monitor)
{
    uint32_t ds[2][64] = { { 0 } }, pa[SGX_NREG] = { 0 }, stack[8];
    uint32_t w, code = exec + 16 * units, src[4], out[4], v, a, b, reg[3] = { ir0, ir1, 0 };
    bool p[3] = { 0 }, aluz = false, alun = false, cond;
    unsigned pc = 0, sp = 0, row, steps;

    TRACE(s, "SGX PDS exec 0x%x data %u IR0 0x%x IR1 0x%x\n", exec, units, ir0, ir1);
    for (row = 0; row < units * 4; row++) {
        if (!sgx_vread(s, exec + 4 * row, 4, &w, "PDS data")) {
            return;
        }
        ds[(row % 4) < 2 ? 0 : 1][2 * (row / 4) + (row % 2)] = w;
    }
    for (steps = 0; steps < 10000; steps++) {
        unsigned inst, typ, cc;

        if (!sgx_vread(s, code + 4 * pc, 4, &w, "PDS code")) {
            return;
        }
        inst = w >> 30;
        typ = (w >> 27) & 7;
        cc = (w >> 24) & 7;
        cond = cc == 7 ? true : cc < 3 ? p[cc] : cc == 5 ? aluz : cc == 6 ? alun : false;
        if (inst == 2 && typ >= 2 && typ <= 4 && (w >> 23) & 1) {
            cond = !cond;
        }
        TRACE2(s, "SGX   pds %3u: %08x cond %d\n", pc, w, cond);
        pc++;
        if (!cond && !(inst == 2 && typ == 6)) {
            continue;
        }
        if (inst == 0 && (typ == 0 || typ == 5)) {                  /* movs, movsa */
            unsigned s1 = (w >> 18) & 0x1f, s2 = (w >> 12) & 0x1f, dest = w & 0xf;

            src[0] = (w >> 23) & 1 ? (s1 < 3 ? reg[s1] : 0) : ds[0][2 * s1];
            src[1] = (w >> 23) & 1 ? 0 : ds[0][2 * s1 + 1];
            src[2] = (w >> 17) & 1 ? (s2 < 3 ? reg[s2] : 0) : ds[1][2 * s2];
            src[3] = (w >> 17) & 1 ? 0 : ds[1][2 * s2 + 1];
            out[0] = src[(w >> 10) & 3];
            out[1] = src[(w >> 8) & 3];
            out[2] = src[(w >> 6) & 3];
            out[3] = src[(w >> 4) & 3];
            if (dest == 5) {                                        /* DOUTU */
                SgxThread *t = sgx_new_thread(s);

                if (t) {
                    t->cbase = out[0] & 0xf;
                    t->pc = (out[0] >> 4) & 0xfffff;
                    t->monitor = monitor;
                    memcpy(t->pa, pa, sizeof(pa));
                    TRACE(s, "SGX      DOUTU thread %u code base %u index 0x%x\n", t->id, t->cbase, t->pc);
                }
            } else if (dest == 6) {                                 /* DOUTA */
                pa[((out[1] >> 8) & 0xfff) % SGX_NREG] = out[0];
            } else if (dest == 3) {                                 /* DOUTD */
                /* DMA burst size is encoded as word count minus one. */
                unsigned burst = (out[1] & 0xff) + 1, ao = (out[1] >> 8) & 0xfff;

                for (unsigned n = 0; n < burst && ao + n < SGX_NREG; n++) {
                    if (!sgx_vread(s, out[0] + 4 * n, 4, &s->sa[ao + n], "DOUTD")) {
                        return;
                    }
                }
            } else {
                qemu_log_mask(LOG_UNIMP, "psp2.sgx: PDS movs to output %u\n", dest);
            }
        } else if (inst == 0 && typ == 2) {                         /* mov32 */
            unsigned ssel = (w >> 15) & 3, si = (w >> 9) & 0x3f;

            ds[(w >> 7) & 1][(w >> 1) & 0x3f] = ssel == 2 ? (si < 3 ? reg[si] : 0) : ds[ssel & 1][si];
        } else if (inst == 2 && typ <= 1) {                         /* tstz, tstn */
            unsigned s1 = (w >> 17) & 0x3f;

            v = (w >> 8) & 1 ? ds[1][(w >> 10) & 0x3f] :
                (w >> 23) & 1 ? (s1 < 3 ? reg[s1] : 0) : ds[0][s1];
            p[(w & 7) % 3] = ((typ == 0 ? v == 0 : v >> 31) != 0) ^ ((w >> 3) & 1);
        } else if (inst == 2 && typ == 2) {                         /* bra */
            pc = w & 0x7ffff;
        } else if (inst == 2 && typ == 3 && sp < 8) {               /* call */
            stack[sp++] = pc;
            pc = w & 0x7ffff;
        } else if (inst == 2 && typ == 4 && sp) {                   /* rtn */
            pc = stack[--sp];
        } else if (inst == 2 && typ == 5) {                         /* halt */
            return;
        } else if (inst == 2 && typ == 6) {                         /* nop */
        } else if (inst == 3) {                                     /* logic, shifts */
            unsigned s1 = (w >> 17) & 0x3f, s2 = (w >> 9) & 0x3f;

            if (typ <= 5) {
                a = (w >> 23) & 1 ? (s1 < 3 ? reg[s1] : 0) : ds[0][s1];
                b = (w >> 15) & 1 ? (s2 < 3 ? reg[s2] : 0) : ds[1][s2];
                switch (typ) {
                case 0: v = a | b; break;
                case 1: v = a & b; break;
                case 2: v = a ^ b; break;
                case 3: v = ~((w >> 8) & 1 ? b : a); break;
                case 4: v = ~(a | b); break;
                default: v = ~(a & b); break;
                }
            } else {
                unsigned ssel = (w >> 22) & 3, si = (w >> 16) & 0x3f, amount = (w >> 8) & 0x7f;

                a = ssel == 2 ? (si < 3 ? reg[si] : 0) : ds[ssel & 1][si];
                v = amount >= 32 ? 0 : typ == 6 ? a << amount : a >> amount;
            }
            ds[(w >> 6) & 1][w & 0x3f] = v;
            aluz = v == 0;
            alun = v >> 31;
        } else {
            qemu_log_mask(LOG_UNIMP, "psp2.sgx: PDS instruction %08x at 0x%x not modelled\n",
                          w, code + 4 * (pc - 1));
            return;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: PDS program at 0x%x did not halt\n", exec);
}

/* Live TA state frontend. Vertex shader work remains pending for the host backend.
 * A bounded state task executes real PDS/USSE control instructions. No completion
 * event is manufactured at stream decode or when a vertex job is encountered.
 */
static bool sgx_ta_state(Psp2Sgx *s, uint32_t exec, uint32_t info,
                         bool vertex, uint32_t vertex_index)
{
    uint32_t ds[2][64] = { { 0 } }, pa[SGX_NREG] = { 0 };
    unsigned units = info >> 27;
    bool secondary = !vertex && (info & (1u << 8));
    uint32_t code = exec + units * 16;

    if (units > 32) {
        return false;
    }
    s->ta_export_words = (info & 0xff) * 4;
    if (s->ta_export_words > SGX_NREG) {
        return false;
    }
    for (unsigned n = 0; n < units * 4; n++) {
        if (!sgx_vread(s, exec + n * 4, 4,
                      &ds[(n % 4) / 2][(n / 4) * 2 + n % 2], "TA PDS data")) {
            return false;
        }
    }
    for (unsigned pc = 0; pc < 256; pc++) {
        uint32_t w, src[4], out[4];
        if (!sgx_vread(s, code + pc * 4, 4, &w, "TA PDS code")) {
            return false;
        }
        if (w == 0xaf000000) {
            return true;
        }
        unsigned inst = w >> 30, typ = (w >> 27) & 7, cc = (w >> 24) & 7;
        if (cc != 7 && !(cc == 3 && vertex)) {
            return false;
        }
        if (inst == 1 && typ == 4 && vertex) {
            uint32_t operands[2];
            unsigned si[2] = { (w >> 16) & 127, (w >> 8) & 127 };
            bool reg[2] = { (w >> 23) & 1, (w >> 15) & 1 };
            for (unsigned n = 0; n < 2; n++) {
                if (reg[n] && si[n] / 2 != 0) {
                    return false;
                }
                uint32_t value = reg[n] ? vertex_index : ds[n][si[n] / 2];
                operands[n] = (value >> ((si[n] & 1) * 16)) & 65535;
            }
            ds[(w >> 6) & 1][w & 63] = operands[0] * operands[1];
            continue;
        }
        /* MOVS/MOVSA datastore operands, with an explicit vertex input flag. */
        if (inst != 0 || (typ != 0 && !(typ == 5 && vertex)) ||
            (w & 0x00820000)) {
            TRACE(s, "SGX TA unsupported PDS %08x at %08x\n", w, code + pc * 4);
            return false;
        }
        unsigned i0 = ((w >> 18) & 31) * 2;
        unsigned i1 = ((w >> 12) & 31) * 2;
        src[0] = ds[0][i0]; src[1] = ds[0][i0 + 1];
        src[2] = ds[1][i1]; src[3] = ds[1][i1 + 1];
        for (unsigned n = 0; n < 4; n++) {
            out[n] = src[(w >> (10 - n * 2)) & 3];
        }
        if (typ == 5) {
            if ((w & 15) != 3) {
                return false;
            }
            out[0] += out[2];
        }
        switch (w & 15) {
        case 3: {
            unsigned count = (out[1] & 255) + 1, offset = (out[1] >> 8) & 4095;
            uint32_t *attrs = secondary ? s->ta_sa : pa;
            if ((out[1] & ~0xfffffu) || offset + count > SGX_NREG) {
                return false;
            }
            for (unsigned n = 0; n < count; n++) {
                if (!sgx_vread(s, out[0] + n * 4, 4, &attrs[offset + n], "TA DMA")) {
                    return false;
                }
            }
            TRACE(s, "SGX TA DMA %s offset=%u words=%u va=%08x\n",
                  secondary ? "SA" : "PA", offset, count, out[0]);
            break;
        }
        case 6: {
            unsigned offset = (out[1] >> 8) & 4095;
            if (offset >= SGX_NREG) {
                return false;
            }
            pa[offset] = out[0];
            break;
        }
        case 5: {
            if (vertex) {
                if (s->ta_vertex_count == SGX_MAX_VERTICES) {
                    return false;
                }
                unsigned index = s->ta_vertex_count++;
                memcpy(s->ta_vertex_pa + index * SGX_NREG, pa, sizeof(pa));
                memcpy(s->ta_vertex_task + index * 3, out, 3 * sizeof(uint32_t));
                TRACE(s, "SGX TA vertex[%u] index=%u task=%08x/%08x/%08x "
                      "pa0=%08x pa1=%08x pa2=%08x\n", index, vertex_index,
                      out[0], out[1], out[2], pa[0], pa[1], pa[2]);
                break;
            }
            SgxThread t = { .active = 1, .next_phase = -1,
                            .cbase = out[0] & 15, .pc = (out[0] >> 4) & 0xfffff };
            memcpy(t.pa, pa, sizeof(pa));
            TRACE(s, "SGX TA control task base=%u pc=%x secondary=%d\n",
                  t.cbase, t.pc, secondary);
            for (unsigned n = 0; n < 4096 && t.active && !s->ta_failed; n++) {
                sgx_step(s, &t);
            }
            if (t.active || s->ta_failed) {
                return false;
            }
            break;
        }
        default:
            return false;
        }
    }
    return false;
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
    size_t size = 20 + 1024 + s->ta_vertex_count * SGX_NREG * 4;
    g_autofree uint8_t *request = g_malloc0(size);
    uint8_t reply[12], positions[SGX_MAX_VERTICES * 16];
    int fd;
    bool ok = false;

    if (strlen(path) >= sizeof(address.sun_path) || !s->ta_vertex_count) {
        return false;
    }
    for (unsigned n = 1; n < s->ta_vertex_count; n++) {
        if (memcmp(s->ta_vertex_task, s->ta_vertex_task + n * 3, 12)) {
            return false;
        }
    }
    stl_le_p(request, 0x31565853); /* SXV1 */
    stl_le_p(request + 4, s->ta_vertex_count);
    stl_le_p(request + 8, SGX_NREG);
    stl_le_p(request + 12, 512);
    stl_le_p(request + 16, 512);
    for (unsigned n = 0; n < 128; n++) {
        uint32_t word;
        if (!sgx_vread(s, entry + n * 4, 4, &word, "host vertex shader")) {
            return false;
        }
        stl_le_p(request + 20 + n * 4, word);
        stl_le_p(request + 532 + n * 4, s->ta_sa[n]);
    }
    for (unsigned n = 0; n < s->ta_vertex_count * SGX_NREG; n++) {
        stl_le_p(request + 1044 + n * 4, s->ta_vertex_pa[n]);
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
    if (ldl_le_p(reply + 8) != s->ta_vertex_count * 16 ||
        !sgx_render_io(fd, positions, s->ta_vertex_count * 16, false)) {
        goto done;
    }
    for (unsigned n = 0; n < s->ta_vertex_count * 4; n++) {
        s->ta_clip[n] = ldl_le_p(positions + n * 4);
    }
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

static bool sgx_ta_vertices(Psp2Sgx *s, uint32_t head)
{
    uint32_t words[8] = { head }, va = s->ta_pc + 4;
    unsigned count = head & 0x3fffff;
    bool present[8] = { true, true, head & (1u << 22), head & (1u << 23),
                       head & (1u << 24), head & (1u << 24),
                       head & (1u << 25), head & (1u << 25) };
    if (!count || count > SGX_MAX_VERTICES || !present[4] || present[6] ||
        ((head >> 26) & 15) >= 8) {
        return false;
    }
    for (unsigned n = 1; n < 8; n++) {
        if (present[n]) {
            if (!sgx_vread(s, va, 4, &words[n], "TA index descriptor")) {
                return false;
            }
            va += 4;
        }
    }
    s->ta_next_pc = va;
    unsigned index_bytes = words[2] & (1u << 24) ? 4 : 2;
    uint32_t indices = words[1] & ~(index_bytes - 1);
    uint32_t exec = (words[4] & 0xfffffff) << 4;
    uint32_t info = (words[5] & 31) << 27;
    s->ta_vertex_count = 0;
    for (unsigned n = 0; n < count; n++) {
        uint32_t index;
        if (!sgx_vread(s, indices + n * index_bytes, index_bytes, &index, "TA index") ||
            !sgx_ta_state(s, exec, info, true, index)) {
            return false;
        }
    }
    return s->ta_vertex_count == count;
}

/* Reserve one global parameter page for the retained position payload. This
 * is an opt-in allocation stage, not a complete scene or a TA completion. */
static bool sgx_scene_allocate(Psp2Sgx *s)
{
    uint32_t status = s->regs[0x700 / 4], page = status & 65535;
    uint32_t table = s->regs[0x618 / 4] & ~15u, link, next_link, next;
    uint32_t base = s->regs[0xc90 / 4] & 0xfff00000;
    uint8_t payload[8 + 16 * 8] = { 0 };
    float viewport[6];
    hwaddr pa, link_pa, next_pa;
    unsigned length = 8 + s->ta_clip_count * 8;

    if (s->scene_owned || s->ta_clip_count != 4 ||
        s->ta_draw_state_count != 24 || s->ta_draw_state[0] != 0xdfff ||
        page == 65535 || page == (status >> 16) ||
        table > 0xfffc0000 ||
        (s->regs[0x724 / 4] & 65535) == 65535 || (s->regs[0x724 / 4] >> 16) == 65535 ||
        (s->regs[0x72c / 4] & 65535) == 65535 || (s->regs[0x72c / 4] >> 16) == 65535 ||
        (uint64_t)base + ((uint64_t)page + 1) * 4096 > (1ULL << 32)) {
        return false;
    }
    for (unsigned n = 0; n < 6; n++) {
        memcpy(&viewport[n], &s->ta_draw_state[12 + n], 4);
        if (!isfinite(viewport[n])) {
            return false;
        }
    }
    for (unsigned n = 0; n < s->ta_clip_count; n++) {
        float clip[4], depth;
        uint32_t xy[2];
        memcpy(clip, &s->ta_clip[n * 4], sizeof(clip));
        if (!isfinite(clip[3]) || clip[3] <= 0) {
            return false;
        }
        for (unsigned k = 0; k < 3; k++) {
            if (!isfinite(clip[k]) || fabs(clip[k]) > clip[3]) {
                return false;
            }
        }
        for (unsigned k = 0; k < 2; k++) {
            double value = viewport[k * 2] + viewport[k * 2 + 1] *
                           ((double)clip[k] / clip[3]);
            double fixed = (value + 1024) * 16;
            if (value < -1024 || value > 3071 || fixed != (uint32_t)fixed) {
                return false;
            }
            xy[k] = fixed;
        }
        depth = viewport[4] + viewport[5] * ((double)clip[2] / clip[3]);
        if (!isfinite(depth)) {
            return false;
        }
        stl_le_p(payload + 8 + n * 8, xy[0] << 16 | xy[1]);
        uint32_t depth_bits;
        memcpy(&depth_bits, &depth, 4);
        stl_le_p(payload + 12 + n * 8, depth_bits);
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
    s->regs[0x724 / 4] += 0x10001;
    s->regs[0x72c / 4] += 0x10001;
    s->scene_owned = 1;
    s->scene_page = page;
    s->scene_context = (s->regs[0x630 / 4] >> 2) & 1;
    s->scene_directory = s->ta_directory;
    TRACE(s, "SGX scene owns page=%04x context=%u va=%08x bytes=%u free_head=%04x; primitive stream pending\n",
          page, s->scene_context, base + page * 4096, length, next);
    return true;
}

static void sgx_ta_tick(Psp2Sgx *s)
{
    if (s->ta_status != 1) {
        return;
    }
    s->ta_executing = true;
    s->ta_failed = false;
    for (unsigned n = 0; n < 256; n++) {
        uint32_t head, info;
        if (!sgx_vread(s, s->ta_pc, 4, &head, "TA stream")) {
            break;
        }
        if ((head >> 30) == 0) {
            s->ta_pc = (head & 0x3fffffff) << 2;
            continue;
        }
        if ((head >> 30) == 2) {
            /* The current scene storage holds one draw. Do not silently replace
             * completed geometry when a stream contains another index block. */
            if (s->ta_clip_count) {
                TRACE(s, "SGX TA multiple draws require scene accumulation\n");
                break;
            }
            if (!sgx_ta_vertices(s, head)) {
                break;
            }
            const char *backend = getenv("PSP2_SGX_RENDER_SOCKET");
            s->ta_draw_state_count = s->ta_state_count;
            memcpy(s->ta_draw_state, s->ta_state, sizeof(s->ta_state));
            if (backend) {
                if (!sgx_host_vertices(s, backend)) {
                    break;
                }
                s->ta_pc = s->ta_next_pc;
                continue;
            }
            s->ta_status = 2;
            TRACE(s, "SGX TA vertex pending at %08x state_words=%u\n",
                  s->ta_pc, s->ta_state_count);
            goto done;
        }
        if ((head >> 30) == 3 && s->ta_clip_count) {
            if (getenv("PSP2_SGX_SCENE_ALLOC") && !sgx_scene_allocate(s)) {
                TRACE(s, "SGX scene allocation rejected; no completion generated\n");
                break;
            }
            s->ta_status = 4;
            TRACE(s, "SGX TA geometry ready vertices=%u; DPM completion pending\n",
                  s->ta_clip_count);
            for (unsigned r = 0; r < SGX_NREG; r++) {
                TRACE2(s, "SGX TA EDM sa[%u]=%08x\n", r, s->sa[r]);
            }
            goto done;
        }
        if ((head >> 30) != 1 || (head & (1u << 28)) ||
            !sgx_vread(s, s->ta_pc + 4, 4, &info, "TA state") ||
            !sgx_ta_state(s, (head & 0xfffffff) << 4, info, false, 0)) {
            break;
        }
        s->ta_pc += 8;
    }
    s->ta_status = 3;
    TRACE(s, "SGX TA stopped at %08x; no completion generated\n", s->ta_pc);
done:
    s->ta_executing = false;
}

/* ------------------------------------------------------------------ *
 * Scheduling
 * ------------------------------------------------------------------ */

static void sgx_tick(void *opaque)
{
    Psp2Sgx *s = opaque;
    unsigned budget = SGX_SLICE;
    bool any;

    if (s->trace && qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) >= s->next_trace_ns) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        s->next_trace_ns = now + 1000 * SCALE_MS;
        TRACE(s, "SGX STATE ns=%" PRId64 " pds=%u status=%08x/%08x pim=%08x dplist=%08x\n",
              now, s->pds_count, s->regs[SGX_EVENT_STATUS / 4],
              s->regs[SGX_EVENT_STATUS2 / 4], s->regs[0x4360 / 4], s->regs[0x436c / 4]);
        for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
            SgxThread *t = &s->thread[n];

            if (t->active) {
                TRACE(s, "SGX STATE thread=%u base=%u pc=%x link=%x r0=%08x r1=%08x r2=%08x r3=%08x r4=%08x\n",
                      t->id, t->cbase, t->pc, t->lnk, t->r[0], t->r[1],
                      t->r[2], t->r[3], t->r[4]);
            }
        }
    }

    do {
        while (s->pds_count) {
            unsigned slot = s->pds_head;

            s->pds_head = (s->pds_head + 1) % SGX_MAX_PDS;
            s->pds_count--;
            sgx_run_pds(s, s->pds_exec[slot], s->pds_units[slot], s->pds_ir0[slot], s->pds_ir1[slot],
                        s->pds_monitor[slot]);
        }
        any = false;
        for (unsigned k = 0; k < SGX_MAX_THREADS && budget; k++) {
            SgxThread *t = &s->thread[(s->rr + k) % SGX_MAX_THREADS];

            for (unsigned q = 0; q < SGX_THREAD_QUANTUM && t->active && budget; q++, budget--) {
                sgx_step(s, t);
                any = true;
            }
            if (s->pds_count) {
                s->rr = (s->rr + k + 1) % SGX_MAX_THREADS;
                break;
            }
        }
    } while (budget && (s->pds_count || any));

    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        if (s->thread[n].active) {
            sgx_schedule(s);
            break;
        }
    }
    if (s->pds_count) {
        sgx_schedule(s);
    }
    sgx_ta_tick(s);
}

static void psp2_sgx_reset(void *opaque)
{
    Psp2Sgx *s = opaque;

    timer_del(s->timer);
    timer_del(s->event_timer);
    s->scene_owned = s->scene_page = s->scene_context = s->scene_directory = 0;
    s->pbe_pending = s->pbe_sideband = s->pbe_flags = 0;
    memset(s->pbe_words, 0, sizeof(s->pbe_words));
    s->ta_pc = s->ta_directory = s->ta_status = s->ta_state_count = 0;
    s->ta_executing = s->ta_failed = false;
    s->ta_vertex_count = 0;
    s->ta_next_pc = s->ta_clip_count = s->ta_draw_state_count = 0;
    memset(s->ta_clip, 0, sizeof(s->ta_clip));
    memset(s->ta_draw_state, 0, sizeof(s->ta_draw_state));
    memset(s->ta_vertex_pa, 0, sizeof(s->ta_vertex_pa));
    memset(s->ta_vertex_task, 0, sizeof(s->ta_vertex_task));
    memset(s->ta_sa, 0, sizeof(s->ta_sa));
    memset(s->ta_state, 0, sizeof(s->ta_state));
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->sa, 0, sizeof(s->sa));
    memset(s->thread, 0, sizeof(s->thread));
    memset(s->thread_core, 0, sizeof(s->thread_core));
    memset(s->thread_pipe, 0, sizeof(s->thread_pipe));
    memset(s->pds_core, 0, sizeof(s->pds_core));
    s->pds_head = s->pds_count = s->next_id = s->rr = 0;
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
     * CORE_REVISION 2.1.6. The misc-info service (A 0x152) copies this register next to the
     * microkernel's own SW core revision 0x20106, and gpu_es4's compatibility check
     * (0x8100561c) fails the device start (0x1a) unless the two are equal. CORE_ID (0x0020) is
     * copied too but checked nowhere; 0x01174403 is what a DevKit reads, which also confirmed
     * CORE_REVISION.
     */
    s->regs[0x0020 / 4] = 0x01174403;
    s->regs[0x0024 / 4] = 0x00020106;
    s->irq_level = -1;
    sgx_update_irq(s);
}

static const VMStateDescription vmstate_sgx_thread = {
    .name = "psp2.sgx-thread",
    .version_id = 1,
    .minimum_version_id = 1,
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
        VMSTATE_END_OF_LIST()
    }
};

static int psp2_sgx_post_load(void *opaque, int version_id)
{
    Psp2Sgx *s = opaque;

    s->ta_executing = s->ta_failed = false;
    if (version_id < 5) {
        s->scene_owned = s->scene_page = s->scene_context = s->scene_directory = 0;
    }
    if (s->scene_owned > 1 || (s->scene_owned &&
        (s->scene_page >= 65535 || s->scene_context > 1))) {
        return -EINVAL;
    }
    if (version_id < 4) {
        s->pbe_pending = s->pbe_sideband = s->pbe_flags = 0;
        memset(s->pbe_words, 0, sizeof(s->pbe_words));
    }
    if (s->pbe_pending > 1) {
        return -EINVAL;
    }
    if (version_id < 2) {
        s->ta_pc = s->ta_directory = s->ta_status = s->ta_state_count = 0;
        memset(s->ta_sa, 0, sizeof(s->ta_sa));
        memset(s->ta_state, 0, sizeof(s->ta_state));
        s->ta_vertex_count = 0;
        memset(s->ta_vertex_pa, 0, sizeof(s->ta_vertex_pa));
        memset(s->ta_vertex_task, 0, sizeof(s->ta_vertex_task));
    }
    if (version_id < 3) {
        s->ta_next_pc = s->ta_clip_count = s->ta_draw_state_count = 0;
        memset(s->ta_clip, 0, sizeof(s->ta_clip));
        memset(s->ta_draw_state, 0, sizeof(s->ta_draw_state));
    }
    if (s->ta_status > 4 || s->ta_clip_count > SGX_MAX_VERTICES ||
        s->ta_draw_state_count > SGX_NREG || s->ta_state_count > SGX_NREG ||
        s->ta_vertex_count > SGX_MAX_VERTICES) {
        return -EINVAL;
    }
    s->irq_level = -1;
    sgx_update_irq(s);
    return s->pds_head < SGX_MAX_PDS && s->pds_count <= SGX_MAX_PDS ? 0 : -EINVAL;
}

static const VMStateDescription vmstate_psp2_sgx = {
    .name = "psp2.sgx",
    .version_id = 5,
    .minimum_version_id = 1,
    .post_load = psp2_sgx_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2Sgx, SGX_SIZE / 4),
        VMSTATE_UINT32_ARRAY(sa, Psp2Sgx, SGX_NREG),
        VMSTATE_STRUCT_ARRAY(thread, Psp2Sgx, SGX_MAX_THREADS, 1, vmstate_sgx_thread, SgxThread),
        VMSTATE_UINT32_ARRAY(pds_exec, Psp2Sgx, SGX_MAX_PDS),
        VMSTATE_UINT32_ARRAY(pds_units, Psp2Sgx, SGX_MAX_PDS),
        VMSTATE_UINT32_ARRAY(pds_ir0, Psp2Sgx, SGX_MAX_PDS),
        VMSTATE_UINT32_ARRAY(pds_ir1, Psp2Sgx, SGX_MAX_PDS),
        VMSTATE_UINT32_ARRAY(pds_monitor, Psp2Sgx, SGX_MAX_PDS),
        VMSTATE_UINT32_ARRAY_V(pds_core, Psp2Sgx, SGX_MAX_PDS, 8),
        VMSTATE_UINT32(pds_head, Psp2Sgx),
        VMSTATE_UINT32(pds_count, Psp2Sgx),
        VMSTATE_UINT32(next_id, Psp2Sgx),
        VMSTATE_UINT32(rr, Psp2Sgx),
        VMSTATE_UINT8_ARRAY_V(thread_core, Psp2Sgx, SGX_MAX_THREADS, 8),
        VMSTATE_UINT8_ARRAY_V(thread_pipe, Psp2Sgx, SGX_MAX_THREADS, 8),
        VMSTATE_UINT32_V(ta_pc, Psp2Sgx, 2),
        VMSTATE_UINT32_V(ta_directory, Psp2Sgx, 2),
        VMSTATE_UINT32_V(ta_status, Psp2Sgx, 2),
        VMSTATE_UINT32_V(ta_state_count, Psp2Sgx, 2),
        VMSTATE_UINT32_V(ta_vertex_count, Psp2Sgx, 2),
        VMSTATE_UINT32_V(ta_next_pc, Psp2Sgx, 3),
        VMSTATE_UINT32_V(ta_clip_count, Psp2Sgx, 3),
        VMSTATE_UINT32_V(ta_draw_state_count, Psp2Sgx, 3),
        VMSTATE_UINT32_ARRAY_V(ta_clip, Psp2Sgx, SGX_MAX_VERTICES * 4, 3),
        VMSTATE_UINT32_ARRAY_V(ta_draw_state, Psp2Sgx, SGX_NREG, 3),
        VMSTATE_UINT32_ARRAY_V(ta_vertex_pa, Psp2Sgx, SGX_MAX_VERTICES * SGX_NREG, 2),
        VMSTATE_UINT32_ARRAY_V(ta_vertex_task, Psp2Sgx, SGX_MAX_VERTICES * 3, 2),
        VMSTATE_UINT32_ARRAY_V(ta_sa, Psp2Sgx, SGX_NREG, 2),
        VMSTATE_UINT32_ARRAY_V(ta_state, Psp2Sgx, SGX_NREG, 2),
        VMSTATE_UINT32_V(pbe_pending, Psp2Sgx, 4),
        VMSTATE_UINT32_ARRAY_V(pbe_words, Psp2Sgx, 6, 4),
        VMSTATE_UINT32_V(pbe_sideband, Psp2Sgx, 4),
        VMSTATE_UINT32_V(pbe_flags, Psp2Sgx, 4),
        VMSTATE_UINT32_V(scene_owned, Psp2Sgx, 5),
        VMSTATE_UINT32_V(scene_page, Psp2Sgx, 5),
        VMSTATE_UINT32_V(scene_context, Psp2Sgx, 5),
        VMSTATE_UINT32_V(scene_directory, Psp2Sgx, 5),
        VMSTATE_TIMER_PTR(timer, Psp2Sgx),
        VMSTATE_TIMER_PTR_V(event_timer, Psp2Sgx, 8),
        VMSTATE_INT64_ARRAY_V(event_deadline, Psp2Sgx, SGX_NCORES, 8),
        VMSTATE_END_OF_LIST()
    }
};

void psp2_add_sgx(MemoryRegion *sysmem, qemu_irq *pic)
{
    Psp2Sgx *s = g_new0(Psp2Sgx, 1);

    s->irq = pic[0x34 - 32];
    s->trace = getenv("PSP2_SGX_TRACE") ? atoi(getenv("PSP2_SGX_TRACE")) : 0;
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sgx_tick, s);
    s->event_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sgx_event_timer_tick, s);
    memory_region_init_io(&s->iomem, NULL, &psp2_sgx_ops, s, "psp2.sgx", SGX_SIZE);
    memory_region_add_subregion_overlap(sysmem, SGX_BASE, &s->iomem, 1);
    qemu_register_reset(psp2_sgx_reset, s);
    vmstate_register(NULL, 0, &vmstate_psp2_sgx, s);
}
