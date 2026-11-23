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
 * PSP2_SGX_EVENTLOG=1 prints one line per microkernel event (host kick, queued and run PDS
 * events, TA start, tick and finish, ISP kick, render finished) stamped with guest time.
 * PSP2_SGX_SLICE=N overrides the USSE instructions a tick may run, for experiments.
 * PSP2_SGX_TA_IN_RENDER=1 lets the TA advance while a render is in flight. It is off by
 * default: with it on the firmware's own core dump reports the GPU halted, so the two
 * pipelines are not independent in the way that change assumed.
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

#include "psp2-sgx-internal.h"

void sgx_schedule(Psp2Sgx *s)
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
 * INDEX_EDM (bits 0..3) picks BIF_DIR_LIST_BASE0..7. SGX543 supports variable data-page sizes;
 * the PDE page-size field shrinks the PTE index and expands the page offset.
 */
bool sgx_xlate(Psp2Sgx *s, uint32_t va, hwaddr *pa, const char *what)
{
    uint32_t idx = s->regs[SGX_BIF_BANK0 / 4] & 0xf;
    uint32_t dir, pde, pte, page_shift, pt_entries, pt_index;
    hwaddr pde_pa, pte_pa;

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
    pde_pa = (dir & 0xfffff000) + (va >> 22) * 4;
    pde = sgx_phys_ldl(pde_pa);

    if (!(pde & 1) || (pde & 0xe) > 0xa || ((pde & 0xe) & 1)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.sgx: %s: MMU fault va=0x%08x pde=0x%08x pde-pa=0x%" HWADDR_PRIx
                      " dir=0x%08x edm=%u bank=0x%08x ta=%u\n",
                      what, va, pde, pde_pa, dir, idx,
                      s->regs[SGX_BIF_BANK0 / 4], s->ta_executing);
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
                      s->regs[SGX_BIF_BANK0 / 4], s->ta_executing);
        return false;
    }
    *pa = (pte & 0xfffff000) | (va & ((1u << page_shift) - 1));
    return true;
}

bool sgx_vread(Psp2Sgx *s, uint32_t va, unsigned n, uint32_t *val, const char *what)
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

bool sgx_vwrite(Psp2Sgx *s, uint32_t va, unsigned n, uint32_t val, const char *what)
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

void sgx_queue_pds(Psp2Sgx *s, uint32_t exec, uint32_t units, uint32_t ir0,
                   uint32_t ir1, unsigned core)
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
    EVENTLOG(s, "host kick core=%u ir1=%x", core, ir1);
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
    unsigned dm = s->thread_dm[thread];
    bool occupied = false;

    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        if (&s->thread[n] != t && s->thread[n].active &&
            s->thread_core[n] == core && s->thread_pipe[n] == pipe &&
            s->thread_dm[n] == dm) {
            occupied = true;
            break;
        }
    }
    *service = count | (occupied ? 0 : SGX_SERV_EVENT_EMPTY);
    if (core == 1) {
        s->regs[reg[pipe] / 4] = *service;
    }
    TRACE(s, "SGX      %s service core %u pipe %u %s count=%u\n",
          dm == SGX_PDSSB3_DM_PIXEL ? "pixel" : "event",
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
        s->irq_level = level;
    }
    qemu_set_irq(s->irq, level);
}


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

void sgx_ta_start(Psp2Sgx *s, uint32_t directory, uint32_t pc)
{
    s->ta_directory = directory;
    s->ta_pc = pc;
    s->ta_status = 1;
    s->ta_clip_count = 0;
    s->ta_draw_count = s->ta_draw_words = 0;
    sgx_schedule(s);
}

void sgx_reg_write(Psp2Sgx *s, uint32_t off, uint32_t val, bool host)
{
    uint32_t base = off & 0x3fff, bank = off & ~0x3fffu;
    bool master = bank == 0x4000;

    TRACE(s, "SGX      REG WR 0x%05x = 0x%x (%s)\n", off, val, host ? "host" : "usse");
    s->regs[off / 4] = val;
    if (base == SGX_EVENT_TIMER && bank >= SGX_CORE_BANK(0) &&
        bank < SGX_CORE_BANK(SGX_NCORES)) {
        sgx_event_timer_program(s, (bank - SGX_CORE_BANK(0)) >> 14, val);
    }
    if (off == SGX_TE_RGNHDR_INIT && (val & 1) && !sgx_region_init(s)) {
        /* Do not acknowledge failed writes as an initialized region array. */
        s->regs[SGX_EVENT_STATUS2 / 4] &= ~SGX_STATUS2_TE_RGNHDR_INIT_COMPLETE;
        sgx_update_irq(s);
        return;
    }
    if (!master && (val & 1) && (base == 0x0680 || base == 0x0684)) {
        sgx_dpm_load_free(s, bank, base == 0x0684);
    }
    if (base == 0x0200 && (val & 1)) {
        uint32_t idx = (s->regs[SGX_BIF_BANK0 / 4] >> 4) & 0xf;
        uint32_t pc = s->regs[(bank + 0x0238) / 4] & ~3u;

        if (s->ta_status == 1 || s->ta_status == 2 || s->ta_status == 4 ||
            (s->ta_status == 5 && s->ta_kick_pending)) {
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: TA kick while job pending\n");
        } else if (idx > 7) {
            if (s->ta_status != 5) {
                s->ta_status = 3;
            }
        } else {
            uint32_t directory = s->regs[(idx ? SGX_BIF_DIR_LIST_BASE1 + (idx - 1) * 4 :
                                          SGX_BIF_DIR_LIST_BASE0) / 4];

            if (s->ta_status == 5) {
                /*
                 * TA and 3D are separate pipelines, and the microkernel kicks
                 * the next TA while the ISP renders from its own registers.
                 * The model holds one retained scene, so the TA starts once
                 * the ISP has reclaimed it.
                 */
                s->ta_kick_pending = 1;
                s->ta_kick_directory = directory;
                s->ta_kick_pc = pc;
                TRACE(s, "SGX TA kick deferred until the retained scene is reclaimed\n");
            } else {
                sgx_ta_start(s, directory, pc);
            }
        }
    }
    if (base == 0x0428 && (val & 1)) {
        if (s->ta_status == 5 && s->scene_owned && !s->isp_status) {
            s->isp_status = 1;
            sgx_schedule(s);
        } else {
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: ISP kick without a supported retained scene\n");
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

/* ------------------------------------------------------------------ *
 * PDS
 * ------------------------------------------------------------------ */

static void sgx_tick(void *opaque)
{
    Psp2Sgx *s = opaque;
    unsigned budget = SGX_SLICE;
    bool any;

    if ((s->trace || s->state_trace) &&
        qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) >= s->next_trace_ns) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        unsigned active = 0;

        for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
            active += s->thread[n].active != 0;
        }

        s->next_trace_ns = now + 1000 * SCALE_MS;
        fprintf(stderr, "SGX STATE ns=%" PRId64 " pds=%u active=%u "
                "ta=%u isp=%u scene=%u pbe=%u status=%08x/%08x "
                "service=%08x/%08x pim=%08x dplist=%08x\n",
                now, s->pds_count, active, s->ta_status, s->isp_status,
                s->scene_owned, s->pbe_pending,
                s->regs[SGX_EVENT_STATUS / 4],
                s->regs[SGX_EVENT_STATUS2 / 4],
                s->regs[SGX_USE0_SERV_EVENT / 4],
                s->regs[SGX_USE1_SERV_EVENT / 4],
                s->regs[0x4360 / 4], s->regs[0x436c / 4]);
        for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
            SgxThread *t = &s->thread[n];

            if (t->active) {
                fprintf(stderr, "SGX STATE thread=%u core=%u pipe=%u base=%u pc=%x link=%x "
                        "p=%u%u%u%u r0=%08x r1=%08x r2=%08x r3=%08x r4=%08x\n",
                        t->id, s->thread_core[n], s->thread_pipe[n], t->cbase, t->pc,
                        t->lnk, t->p[0], t->p[1], t->p[2], t->p[3], t->r[0], t->r[1],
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
                        s->pds_monitor[slot], s->pds_core[slot],
                        false, false, NULL, NULL);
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
    sgx_isp_tick(s);
}

static void psp2_sgx_reset(void *opaque)
{
    Psp2Sgx *s = opaque;

    s->isp_status = 0;
    s->pds_fetch_valid = false;
    sgx_vertex_cache_clear(s);
    /* The draws these were filling in are being dropped with the scenes. */
    sgx_vertex_discard(s);

    timer_del(s->timer);
    timer_del(s->event_timer);
    s->scene_owned = s->scene_context = s->scene_directory = s->scene_page_count = 0;
    memset(s->scene_pages, 0, sizeof(s->scene_pages));
    s->pbe_pending = s->pbe_sideband = s->pbe_flags = 0;
    memset(s->pbe_words, 0, sizeof(s->pbe_words));
    s->ta_pc = s->ta_directory = s->ta_status = s->ta_state_count = 0;
    s->ta_kick_pending = s->ta_kick_pc = s->ta_kick_directory = 0;
    s->ta_executing = s->ta_failed = false;
    s->ta_vertex_count = s->ta_primitive = 0;
    s->ta_draw_count = s->ta_draw_words = 0;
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

    g_clear_pointer(&s->ta_draw, g_free);
    g_clear_pointer(&s->ta_draw_offset, g_free);
    g_clear_pointer(&s->ta_draw_vertices, g_free);
    g_clear_pointer(&s->ta_draw_primitive, g_free);
    s->ta_draw_count = s->ta_draw_words = 0;
    s->ta_draw_capacity = s->ta_draw_word_capacity = 0;
    return 0;
}

/* Bounds the loaded draw and word counts before their arrays are allocated. */
static bool psp2_sgx_draws_valid(void *opaque, int version_id)
{
    Psp2Sgx *s = opaque;

    return s->ta_draw_count <= SGX_MAX_DRAWS && s->ta_draw_words <= SGX_MAX_DRAW_WORDS;
}

static int psp2_sgx_post_load(void *opaque, int version_id)
{
    Psp2Sgx *s = opaque;
    uint64_t words = 0;

    s->ta_executing = s->ta_failed = false;
    if (version_id < 6) {
        s->isp_status = 0;
    }
    if (s->isp_status > 3) {
        return -EINVAL;
    }
    if (version_id < 5) {
        s->scene_owned = s->scene_context = s->scene_directory = s->scene_page_count = 0;
    }
    if (s->scene_owned > 1 || (s->scene_owned &&
        (!s->scene_page_count || s->scene_page_count > SGX_SCENE_PAGES ||
         s->scene_context > 1))) {
        return -EINVAL;
    }
    for (unsigned n = 0; s->scene_owned && n < s->scene_page_count; n++) {
        if (s->scene_pages[n] >= 65535) {
            return -EINVAL;
        }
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
    if (version_id < 8) {
        memset(s->pds_core, 0, sizeof(s->pds_core));
        memset(s->thread_core, 0, sizeof(s->thread_core));
        memset(s->thread_pipe, 0, sizeof(s->thread_pipe));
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
        memset(s->thread_dm, SGX_PDSSB3_DM_EVENT, sizeof(s->thread_dm));
    }
    if (version_id < 11) {
        s->ta_kick_pending = s->ta_kick_pc = s->ta_kick_directory = 0;
    }
    if (s->ta_kick_pending > 1 || (s->ta_kick_pending && s->ta_status != 5)) {
        return -EINVAL;
    }
    for (unsigned n = 0; n < SGX_MAX_PDS; n++) {
        if (s->pds_core[n] > SGX_NCORES) {
            return -EINVAL;
        }
    }
    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        if (s->thread_core[n] > SGX_NCORES ||
            (s->thread_core[n] && s->thread_pipe[n] >= 4)) {
            return -EINVAL;
        }
    }
    if (s->ta_draw_count > SGX_MAX_DRAWS || s->ta_status > 5 || s->ta_clip_count > SGX_MAX_VERTICES ||
        s->ta_draw_state_count > SGX_NREG || s->ta_state_count > SGX_NREG ||
        s->ta_vertex_count > SGX_MAX_VERTICES || s->ta_primitive > 4) {
        return -EINVAL;
    }
    s->ta_draw_offset = g_new(uint32_t, s->ta_draw_count);
    for (unsigned n = 0; n < s->ta_draw_count; n++) {
        if (s->ta_draw_vertices[n] > SGX_MAX_VERTICES ||
            s->ta_draw_primitive[n] > 4) {
            return -EINVAL;
        }
        s->ta_draw_offset[n] = words;
        words += SGX_DRAW_STATE + (uint64_t)s->ta_draw_vertices[n] * SGX_DRAW_VERTEX;
    }
    if (words != s->ta_draw_words) {
        return -EINVAL;
    }
    s->ta_draw_capacity = s->ta_draw_count;
    s->ta_draw_word_capacity = s->ta_draw_words;
    s->irq_level = -1;
    sgx_update_irq(s);
    return s->pds_head < SGX_MAX_PDS && s->pds_count <= SGX_MAX_PDS ? 0 : -EINVAL;
}

static int psp2_sgx_pre_save(void *opaque)
{
    /* A scene's draws are saved, so the vertices they are waiting for have to be
     * in them before the save. */
    return sgx_vertex_flush(opaque) ? 0 : -EIO;
}

static const VMStateDescription vmstate_psp2_sgx = {
    .name = "psp2.sgx",
    .version_id = 13,
    .minimum_version_id = 13,
    .pre_load = psp2_sgx_pre_load,
    .post_load = psp2_sgx_post_load,
    .pre_save = psp2_sgx_pre_save,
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
        VMSTATE_UINT8_ARRAY_V(thread_dm, Psp2Sgx, SGX_MAX_THREADS, 16),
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
        VMSTATE_UINT32_V(pbe_pending, Psp2Sgx, 4),
        VMSTATE_UINT32_ARRAY_V(pbe_words, Psp2Sgx, 6, 4),
        VMSTATE_UINT32_V(pbe_sideband, Psp2Sgx, 4),
        VMSTATE_UINT32_V(pbe_flags, Psp2Sgx, 4),
        VMSTATE_UINT32_V(scene_owned, Psp2Sgx, 5),
        VMSTATE_UINT32_V(scene_page_count, Psp2Sgx, 13),
        VMSTATE_UINT32_ARRAY_V(scene_pages, Psp2Sgx, SGX_SCENE_PAGES, 13),
        VMSTATE_UINT32_V(scene_context, Psp2Sgx, 5),
        VMSTATE_UINT32_V(scene_directory, Psp2Sgx, 5),
        VMSTATE_UINT32_V(isp_status, Psp2Sgx, 6),
        VMSTATE_UINT32_V(ta_draw_count, Psp2Sgx, 9),
        VMSTATE_UINT32_V(ta_draw_words, Psp2Sgx, 13),
        VMSTATE_VALIDATE("psp2.sgx draw bounds", psp2_sgx_draws_valid),
        VMSTATE_VARRAY_UINT32_ALLOC(ta_draw, Psp2Sgx, ta_draw_words, 13,
                                    vmstate_info_uint32, uint32_t),
        VMSTATE_VARRAY_UINT32_ALLOC(ta_draw_vertices, Psp2Sgx, ta_draw_count, 13,
                                    vmstate_info_uint32, uint32_t),
        VMSTATE_VARRAY_UINT32_ALLOC(ta_draw_primitive, Psp2Sgx, ta_draw_count, 13,
                                    vmstate_info_uint32, uint32_t),
        VMSTATE_UINT32_V(ta_kick_pending, Psp2Sgx, 11),
        VMSTATE_UINT32_V(ta_kick_pc, Psp2Sgx, 11),
        VMSTATE_UINT32_V(ta_kick_directory, Psp2Sgx, 11),
        VMSTATE_TIMER_PTR(timer, Psp2Sgx),
        VMSTATE_TIMER_PTR_V(event_timer, Psp2Sgx, 8),
        VMSTATE_INT64_ARRAY_V(event_deadline, Psp2Sgx, SGX_NCORES, 8),
        VMSTATE_BOOL_ARRAY_V(timer_pending, Psp2Sgx, SGX_NCORES, 15),
        VMSTATE_END_OF_LIST()
    }
};

void psp2_add_sgx(MemoryRegion *sysmem, qemu_irq *pic)
{
    Psp2Sgx *s = g_new0(Psp2Sgx, 1);

    s->irq = pic[0x34 - 32];
    s->trace = getenv("PSP2_SGX_TRACE") ? atoi(getenv("PSP2_SGX_TRACE")) : 0;
    s->state_trace = getenv("PSP2_SGX_STATE_TRACE") != NULL;
    s->event_log = getenv("PSP2_SGX_EVENTLOG") != NULL;
    sgx_vertex_cache_init(s);
    s->renderer = psp2_sgx_vulkan_new();
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sgx_tick, s);
    s->event_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sgx_event_timer_tick, s);
    memory_region_init_io(&s->iomem, NULL, &psp2_sgx_ops, s, "psp2.sgx", SGX_SIZE);
    memory_region_add_subregion_overlap(sysmem, SGX_BASE, &s->iomem, 1);
    qemu_register_reset(psp2_sgx_reset, s);
    vmstate_register(NULL, 0, &vmstate_psp2_sgx, s);
}
