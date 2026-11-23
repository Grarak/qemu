/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * Venezia, the PlayStation Vita's media processor: a cluster of MeP-c5 MPEs
 * that SceAvcodec hands video work to.
 *
 * The ARM side of the handshake is in vnz_wrapper.skprx: it loads
 * os0:kd/vnzimg.skprx, writes 1 to a shared word, cleans the dcache, releases
 * the cluster through ScePervasive, and then spins until the firmware writes 8
 * back.  That word is at PA 0x1F840000 (SceVeneziaSpram), which Venezia sees at
 * 0xF1840000.  Without this device nothing ever writes the 8 and SceAvcodec's
 * module_start never returns.
 *
 * The address map is the psdevwiki Venezia page, cross-checked against what the
 * image itself reaches for; it is the same map hw/arm/mep/test-mep.c uses for
 * its --venezia mode.  Everything outside the MPE-private windows is aliased
 * onto the machine's own memory, so SPRAM, CDRAM and DRAM are genuinely shared
 * with the ARM rather than being a private copy.
 *
 * SPDX-License-Identifier: MIT
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/main-loop.h"
#include "qemu/thread.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "system/address-spaces.h"
#include "system/runstate.h"
#include "exec/icount.h"

#include "psp2.h"
#include "mep/mep-core.h"

#define TYPE_PSP2_VENEZIA "psp2.venezia"
OBJECT_DECLARE_SIMPLE_TYPE(Psp2VeneziaState, PSP2_VENEZIA)

/*
 * Per-MPE local memory.  The image loads at 0x00800000 and proves the base
 * itself: the reset vector table at offset 0 jumps to 0x80063c, and the RI and
 * ZDIV vectors are self-loops at 0x800008 / 0x80000c.
 */
#define VNZ_LOCAL_BASE      0x00800000
/*
 * 8 MB. The image's own translation at 0x0080529a accepts 0x00800000..0x00FFFFFF
 * and returns address + 0x40000000; 0x81000980 rounds the base it writes to
 * ScePervasive2Reg +0x380 and +0x400 to 8 MB (& 0xff800000). The upper part of
 * the window is not idle: SceVeneziaImage is 4 MB, and the MPE heap that codec
 * memory of kind 1 comes from is its top 2 MB (PA 0x40A00000).
 */
#define VNZ_LOCAL_SIZE      0x00800000
/*
 * Where that window really lives.  ksceSblFwLoaderLoad puts the MeP image in
 * DRAM and the ScePervasive2Reg writes at the top of 0x81000980 point
 * Venezia's low window at it; dumping DRAM at the stall finds exactly one copy
 * of the image, at PA 0x40800000 - the same 0x800000 offset Venezia executes
 * from.  So this is shared memory, not a private copy, and nothing has to be
 * loaded here: the ARM's own load is what the MPEs run.  That base goes to both
 * +0x380 and +0x400 and which of the two moves this window is not known, so it
 * stays fixed.
 */
#define VNZ_LOCAL_PA        0x40800000

/* icache, dcache and their tag arrays, which the boot code writes directly. */
#define VNZ_CACHE_BASE      0x00300000
#define VNZ_CACHE_SIZE      0x00040000

/*
 * MPE-internal registers.  Undocumented by both the wiki and psp2ref.  The
 * core-to-core rendezvous takes a hardware semaphore at 0x004FD030 through the
 * primitives at 0x801bd6 (try-acquire), 0x801be0 (release) and 0x801be6 (spin),
 * so this window is shared between the MPEs rather than private to one.
 *
 * 0x004B0080 in here is cache maintenance, not a mailbox: the helpers at
 * 0x8067d4/0x8067fe pick an operation in $3 and the routine at 0x804cf4 pushes
 * one (physical address | op) word per 256-byte line, after a syncm.  A boot
 * does about three million of them, so do not mistake it for a doorbell.
 */
#define VNZ_INTERNAL_BASE   0x00400000
#define VNZ_INTERNAL_SIZE   0x00200000

/*
 * The two first-fit heaps are protected by read-to-acquire hardware
 * semaphores.  The allocator at 0x00805474 disables interrupts, reads
 * 0x004FD024 + heap * 4 until it gets zero, performs the allocation, then
 * releases with a 32-bit store of zero.  These are not ordinary RAM words:
 * the successful zero read atomically makes subsequent readers see busy.
 */
#define VNZ_HEAP_SEMAPHORE_BASE   0x004FD024
#define VNZ_HEAP_SEMAPHORE_COUNT  2

/* Cache maintenance is coherent in QEMU; hardware clears the command busy bits. */
#define VNZ_CACHE_COMMAND_REG     0x004F0004
#define VNZ_CACHE_BUSY_MASK       0x7

/*
 * Per-MPE register block inside that window, 0x20 apart per core, with a second
 * bank 0x800 higher that is only ever initialised. Each core's init (0x00802048)
 * writes its own +0x00 = 0, +0x08 = 0xff, +0x10 = 0.
 *
 *   +0x10  send: a core that wants another to reschedule writes 1 << target into
 *          its own word - the scheduler at 0x008024b8, and the loop at 0x00801744.
 *   +0x00  pending: channel 17's handler (0x008007fc) clears its own word and reads
 *          it back.
 *   +0x08  initialised to 0xff and polled by the rendezvous at 0x00801328; storage.
 *
 * So a send marks each target's +0x00, and channel 17 on a core follows its +0x00
 * as a level - the cores' inter-processor reschedule interrupt. What the hardware
 * stores in +0x00 is invisible beyond "non-zero"; the sender's bit is used.
 */
#define VNZ_MPEREG_BASE     0x004F1000
#define VNZ_MPEREG_STRIDE   0x20
#define VNZ_MPEREG_PENDING  0x00
#define VNZ_MPEREG_MASK     0x08
#define VNZ_MPEREG_SEND     0x10
#define VNZ_IRQ_RESCHED     17

/*
 * The mirrors of machine memory are windows the ARM programs through
 * ScePervasive2Reg before it releases the cluster (vnz_wrapper.skprx
 * at 0x81000980):
 *
 *   +0x3A0 + n*4   the PA behind 0xC0000000 + n * 128 MB (public memory)
 *   +0x390 + n*4   the PA behind 0xF0000000 + n * 32 MB
 *
 * Both sides of the firmware agree on that. The ARM rounds each value to its
 * window size (& 0xf8000000, & 0xfe000000), and the MeP image hardcodes the
 * resulting translations: 0x00804fde / 0x008050f6 convert PA 0x18000000,
 * 0x20000000, 0x40000000, 0x48000000 to and from 0xC0000000, 0xC8000000,
 * 0xD0000000, 0xD8000000 - the four +0x3A0 values, in order - and 0x0080506a /
 * 0x008051c8 convert 0x1E000000, 0x20000000, 0x22000000, 0x40000000 to and from
 * 0xF0000000..0xF6000000 - the four +0x390 values. That is why SceVeneziaSpram
 * (PA 0x1F840000) is Venezia's 0xF1840000 and the image (PA 0x40800000) its
 * 0xD0800000, and why the MPE heaps' free lists sit at 0xD0BFFFF8 (PA
 * 0x40BFFFF8) and 0xCFFFFFF8 (PA 0x27FFFFF8, the top of VRAM).
 *
 * +0x3B0..+0x3BC receives a copy of the +0x390 values; which window it serves is
 * not known, so psp2-io.c only stores it.
 */
#define VNZ_PUBLIC_BASE     0xC0000000
#define VNZ_PUBLIC_STEP     0x08000000
#define VNZ_PHYS_BASE       0xF0000000
#define VNZ_PHYS_STEP       0x02000000
#define VNZ_WINDOWS         4

/* $id (control register 17) is 0x00300500 + (core << 16): MeP-c5 numbered 48.. */
#define VNZ_ID_BASE         0x00300500
/* Coprocessor and VLIW64 fitted, multiply and divide present. */
#define VNZ_OPT             0x03FD0371

#define VNZ_MAX_CORES       8
/*
 * Deterministic, equal-average slice jitter models independently clocked MPEs
 * without preserving an impossible instruction-for-instruction phase lock.
 */
#define VNZ_CORE_SLICE_MIN  16
#define VNZ_CORE_SLICE_MASK 31
/* Rounds, of one slice per core, between checks for reset and stop. */
#define VNZ_QUANTUM         4096

typedef struct Psp2VeneziaCore {
    MepCpu cpu;
    struct Psp2VeneziaState *s;
    unsigned index;
} Psp2VeneziaCore;

struct Psp2VeneziaState {
    SysBusDevice parent_obj;

    MemoryRegion container;
    MemoryRegion system_alias;
    MemoryRegion local;
    MemoryRegion caches;
    MemoryRegion internal;
    MemoryRegion public_window[VNZ_WINDOWS];    /* 0xC0000000 + n * 128 MB */
    MemoryRegion phys_window[VNZ_WINDOWS];      /* 0xF0000000 + n * 32 MB */
    AddressSpace as;

    uint8_t *cache_ptr;
    uint8_t *internal_ptr;
    uint8_t *local_ptr;         /* host RAM behind VNZ_LOCAL_PA, found on first use */
    bool local_looked;
    uint8_t heap_semaphore_held;


    Psp2VeneziaCore cores[VNZ_MAX_CORES];

    QemuThread thread;  /* runs every MPE, see psp2_venezia_thread() */
    QemuMutex mutex;
    QemuCond wake;
    QemuCond parked;
    bool is_parked;
    bool running;
    bool held_in_reset;
    bool vm_paused;     /* the VM is stopped, so no MPE may run either */
    VMChangeStateEntry *vmse;
};


/* ------------------------------------------------------------------ *
 * Bus
 * ------------------------------------------------------------------ */

static uint8_t *venezia_direct(Psp2VeneziaState *s, uint32_t addr, unsigned size)
{
    /*
     * The local window is where the image, its stacks and most codec buffers
     * live; going through the address space for it was over half of the
     * execution thread.  The RAM behind it does not move once the machine runs.
     */
    if (addr >= VNZ_LOCAL_BASE && addr + size <= VNZ_LOCAL_BASE + VNZ_LOCAL_SIZE) {
        if (!s->local_looked) {
            MemoryRegionSection sec = memory_region_find(get_system_memory(),
                                                         VNZ_LOCAL_PA, VNZ_LOCAL_SIZE);

            s->local_looked = true;
            if (sec.mr && memory_region_is_ram(sec.mr) &&
                int128_get64(sec.size) == VNZ_LOCAL_SIZE) {
                s->local_ptr = (uint8_t *)memory_region_get_ram_ptr(sec.mr) +
                               sec.offset_within_region;
            }
            if (sec.mr) {
                memory_region_unref(sec.mr);
            }
        }
        if (s->local_ptr) {
            return s->local_ptr + (addr - VNZ_LOCAL_BASE);
        }
    }
    if (addr >= VNZ_CACHE_BASE && addr + size <= VNZ_CACHE_BASE + VNZ_CACHE_SIZE) {
        return s->cache_ptr + (addr - VNZ_CACHE_BASE);
    }
    if (addr >= VNZ_INTERNAL_BASE &&
        addr + size <= VNZ_INTERNAL_BASE + VNZ_INTERNAL_SIZE) {
        return s->internal_ptr + (addr - VNZ_INTERNAL_BASE);
    }
    return NULL;
}

static uint64_t venezia_read(void *opaque, uint32_t addr, unsigned size)
{
    Psp2VeneziaCore *c = opaque;
    Psp2VeneziaState *s = c->s;
    uint8_t *host = venezia_direct(s, addr, size);
    uint64_t val;

    if (size == 4 && addr >= VNZ_HEAP_SEMAPHORE_BASE &&
        addr < VNZ_HEAP_SEMAPHORE_BASE + VNZ_HEAP_SEMAPHORE_COUNT * 4 &&
        !(addr & 3)) {
        unsigned index = (addr - VNZ_HEAP_SEMAPHORE_BASE) / 4;
        uint8_t mask = 1u << index;

        val = (s->heap_semaphore_held & mask) != 0;
        s->heap_semaphore_held |= mask;
        return val;
    }
    if (host) {
        switch (size) {
        case 1:  val = ldub_p(host); break;
        case 2:  val = lduw_le_p(host); break;
        case 4:  val = (uint32_t)ldl_le_p(host); break;
        default: val = ldq_le_p(host); break;
        }
        return val;
    }

    switch (size) {
    case 1:  val = address_space_ldub(&s->as, addr, MEMTXATTRS_UNSPECIFIED, NULL); break;
    case 2:  val = address_space_lduw_le(&s->as, addr, MEMTXATTRS_UNSPECIFIED, NULL); break;
    case 4:  val = address_space_ldl_le(&s->as, addr, MEMTXATTRS_UNSPECIFIED, NULL); break;
    default: val = address_space_ldq_le(&s->as, addr, MEMTXATTRS_UNSPECIFIED, NULL); break;
    }
    /*
     * The 0xC0000000 and 0xF0000000 mirrors are not handled by
     * venezia_direct(), so a watch placed only on that fast path would see
     * writes but no reads. Log here too.
     */
    return val;
}

static uint8_t *venezia_mpereg(Psp2VeneziaState *s, unsigned core, unsigned off)
{
    return s->internal_ptr + (VNZ_MPEREG_BASE - VNZ_INTERNAL_BASE) +
           core * VNZ_MPEREG_STRIDE + off;
}

/*
 * A write into the per-MPE register block, after it has been stored: a send marks
 * the targets pending, and every core's channel 17 then follows its pending word.
 * All MPEs run on the one execution thread, so nothing here races the cores.
 */
static void venezia_mpereg_write(Psp2VeneziaCore *c, uint32_t addr, uint64_t value)
{
    Psp2VeneziaState *s = c->s;
    unsigned core = (addr - VNZ_MPEREG_BASE) / VNZ_MPEREG_STRIDE;
    unsigned off = (addr - VNZ_MPEREG_BASE) % VNZ_MPEREG_STRIDE;

    if (off == VNZ_MPEREG_SEND) {
        for (unsigned t = 0; t < VNZ_MAX_CORES; t++) {
            if (t != core && (value & (1u << t))) {
                uint8_t *word = venezia_mpereg(s, t, VNZ_MPEREG_PENDING);

                stl_le_p(word, ldl_le_p(word) | (1u << core));
            }
        }
    } else if (off != VNZ_MPEREG_PENDING) {
        return;
    }
    for (unsigned t = 0; t < VNZ_MAX_CORES; t++) {
        mep_set_irq_level(&s->cores[t].cpu, VNZ_IRQ_RESCHED,
                          ldl_le_p(venezia_mpereg(s, t, VNZ_MPEREG_PENDING)) != 0);
    }
}

static void venezia_write(void *opaque, uint32_t addr, unsigned size, uint64_t value)
{
    Psp2VeneziaCore *c = opaque;
    Psp2VeneziaState *s = c->s;
    uint8_t *host = venezia_direct(s, addr, size);

    if (size == 4 && addr == VNZ_CACHE_COMMAND_REG) {
        value &= ~VNZ_CACHE_BUSY_MASK;
    }
    if (size == 4 && addr >= VNZ_HEAP_SEMAPHORE_BASE &&
        addr < VNZ_HEAP_SEMAPHORE_BASE + VNZ_HEAP_SEMAPHORE_COUNT * 4 &&
        !(addr & 3)) {
        unsigned index = (addr - VNZ_HEAP_SEMAPHORE_BASE) / 4;
        uint8_t mask = 1u << index;

        if (value) {
            s->heap_semaphore_held |= mask;
        } else {
            s->heap_semaphore_held &= ~mask;
        }
    }
    if (host) {
        switch (size) {
        case 1:  stb_p(host, value); break;
        case 2:  stw_le_p(host, value); break;
        case 4:  stl_le_p(host, value); break;
        default: stq_le_p(host, value); break;
        }
        if (addr >= VNZ_MPEREG_BASE &&
            addr < VNZ_MPEREG_BASE + VNZ_MAX_CORES * VNZ_MPEREG_STRIDE) {
            venezia_mpereg_write(c, addr, value);
        }
        return;
    }

    switch (size) {
    case 1:
        address_space_stb(&s->as, addr, value, MEMTXATTRS_UNSPECIFIED, NULL);
        break;
    case 2:
        address_space_stw_le(&s->as, addr, value, MEMTXATTRS_UNSPECIFIED, NULL);
        break;
    case 4:
        address_space_stl_le(&s->as, addr, value, MEMTXATTRS_UNSPECIFIED, NULL);
        break;
    default:
        address_space_stq_le(&s->as, addr, value, MEMTXATTRS_UNSPECIFIED, NULL);
        break;
    }
}

static void venezia_stopped(void *opaque, const char *why)
{
    Psp2VeneziaCore *c = opaque;

    qemu_log_mask(LOG_GUEST_ERROR, "psp2.venezia: core %u stopped at 0x%08x: %s\n",
                  c->index, c->cpu.control.pc, why);
}

/*
 * ldcb/stcb outside the on-core interrupt controller reach the device control
 * bus.  Nothing here models one yet: every such register reads back zero and
 * writes are ignored.
 */
static uint32_t venezia_cbus_read(void *opaque, uint16_t line)
{
    return 0;
}

static void venezia_cbus_write(void *opaque, uint16_t line, uint32_t value)
{
}

static const MepOps venezia_ops = {
    .read = venezia_read,
    .write = venezia_write,
    .cbus_read = venezia_cbus_read,
    .cbus_write = venezia_cbus_write,
    .stopped = venezia_stopped,
};

/* ------------------------------------------------------------------ *
 * Execution: one thread for every MPE
 * ------------------------------------------------------------------ */

/*
 * All eight MPEs run on one host thread, interleaved one instruction each in a
 * fixed core order. What the cores do to one another - the core-to-core
 * rendezvous, the semaphore bank, shared internal memory - then happens in the
 * same order on every run, instead of depending on how the host schedules eight
 * threads, and there is one thread to park when the VM stops. It is still not
 * QEMU's TCG thread, so the MPEs keep running on host time relative to the ARM.
 *
 * The thread parks only between slices of VNZ_QUANTUM rounds, and a slice always
 * starts at core 0, so a VM that is stopped and started again - or saved and
 * restored - continues the interleaving exactly where it left off.
 */
static void *psp2_venezia_thread(void *opaque)
{
    Psp2VeneziaState *s = opaque;
    uint32_t pc_before[VNZ_MAX_CORES];

    qemu_mutex_lock(&s->mutex);
    while (s->running) {
        bool live = false;

        if (!s->vm_paused && !s->held_in_reset) {
            for (unsigned i = 0; i < VNZ_MAX_CORES; i++) {
                MepState state = s->cores[i].cpu.state;

                live |= state != MEP_RESET && state != MEP_HALTED;
            }
        }
        if (!live) {
            s->is_parked = true;
            qemu_cond_broadcast(&s->parked);
            qemu_cond_wait(&s->wake, &s->mutex);
            s->is_parked = false;
            continue;
        }
        qemu_mutex_unlock(&s->mutex);

        /*
         * The local window is plain RAM holding the image, its stacks and most
         * codec buffers, with no register in it (those are in the internal
         * region), so fetches, loads and stores there go straight to it unless a
         * watch needs every access to pass through venezia_read/write().
         */
        if (!s->local_looked) {
            venezia_direct(s, VNZ_LOCAL_BASE, 1);
        }
        for (unsigned i = 0; i < VNZ_MAX_CORES; i++) {
            MepCpu *cpu = &s->cores[i].cpu;

            if (!cpu->ram_host && s->local_ptr) {
                cpu->ram_host = s->local_ptr;
                cpu->ram_base = VNZ_LOCAL_BASE;
                cpu->ram_size = VNZ_LOCAL_SIZE;
            }
        }
        for (unsigned i = 0; i < VNZ_MAX_CORES; i++) {
            pc_before[i] = s->cores[i].cpu.control.pc;
        }
        for (unsigned round = 0; round < VNZ_QUANTUM; round++) {
            bool awake = false;

            for (unsigned i = 0; i < VNZ_MAX_CORES; i++) {
                Psp2VeneziaCore *core = &s->cores[i];
                MepCpu *cpu = &core->cpu;

                if (cpu->state != MEP_RESET && cpu->state != MEP_HALTED) {
                    unsigned slice = VNZ_CORE_SLICE_MIN +
                        ((round * 13 + i * 7) & VNZ_CORE_SLICE_MASK);

                    /* A sleeping core only checks for an interrupt. */
                    awake |= mep_run(cpu, slice) != 0;
                }
            }
            if (!awake) {
                break;
            }
        }

        /*
         * A slice in which no running core got anywhere - each either asleep or
         * spinning within a few instructions, as the rendezvous at 0x8012ec and
         * the semaphore helpers at 0x801be6 do - is a cluster waiting on
         * something outside it, so give the host a breather rather than spin.
         */
        {
            bool headway = false;

            for (unsigned i = 0; i < VNZ_MAX_CORES; i++) {
                MepCpu *cpu = &s->cores[i].cpu;
                int32_t delta = (int32_t)(cpu->control.pc - pc_before[i]);

                headway |= cpu->state == MEP_RUNNING && (delta <= -256 || delta >= 256);
            }
            if (!headway) {
                g_usleep(200);
            }
        }

        qemu_mutex_lock(&s->mutex);
    }
    qemu_mutex_unlock(&s->mutex);
    return NULL;
}

/* ------------------------------------------------------------------ *
 * Control surface
 * ------------------------------------------------------------------ */

/*
 * ScePervasiveForDriver_A7E64C6F sets bit 0 of
 * ScePervasiveReset + 0x30, i.e. 0xE3101030.  That is the release; psp2-io.c
 * calls in here when it sees the write.
 */
/*
 * The Venezia mailbox interrupt. The ARM rings slot n by writing 0x12345678 to
 * Pervasive +0x110 + n*4 (vnz_wrapper.skprx at 0x81001e6c) and waits with no
 * timeout. On the MeP side exactly one handler is registered for it: mpe7's
 * interrupt table (0xD080A740 + 7*0x80, entry 4 + source*4) has source 15 pointing
 * at an "INTH" object whose function, 0x0084bbfc, is the only code in the image
 * that reads the doorbells. It checks +0x130, otherwise walks +0x110 + slot*4 from
 * the slot after the last one it served, acknowledges a non-zero word by writing
 * it back, and clears ISR bit 15 before returning - one slot per interrupt. mpe7 is
 * also the only core with source 15 enabled (ier=0x00028000) and the core the RPC
 * tasks run on.
 *
 * So the line is source 15, held asserted while a doorbell word is set, and driven
 * to every MPE; only mpe7 enables it.
 *
 * Channel 17 is not the mailbox. It has its own vector (0x74 -> 0x008008d8 ->
 * 0x008007fc), acknowledges through this core's word in the per-MPE register block
 * (VNZ_MPEREG_*) and calls the scheduler: it is the cores' reschedule interrupt. Raising it
 * for a doorbell, as this model used to, only made every MPE reschedule with
 * nothing new to run.
 */
#define VNZ_IRQ_MAILBOX     15


void psp2_venezia_mailbox_irq(DeviceState *dev, bool asserted)
{
    Psp2VeneziaState *s = PSP2_VENEZIA(dev);

    for (unsigned i = 0; i < VNZ_MAX_CORES; i++) {
        mep_set_irq_level(&s->cores[i].cpu, VNZ_IRQ_MAILBOX, asserted);
    }
}

/*
 * psp2-io.c calls this when the ARM writes ScePervasive2Reg +0x390 + n*4 (32 MB
 * window n at 0xF0000000) or +0x3A0 + n*4 (128 MB window n at 0xC0000000), and
 * again after a restore; see VNZ_PUBLIC_BASE.
 */
void psp2_venezia_set_window(DeviceState *dev, bool public_memory, unsigned n,
                             bool enabled, uint32_t pa)
{
    Psp2VeneziaState *s = PSP2_VENEZIA(dev);
    MemoryRegion *mr;

    if (n >= VNZ_WINDOWS) {
        return;
    }
    mr = public_memory ? &s->public_window[n] : &s->phys_window[n];
    memory_region_transaction_begin();
    memory_region_set_alias_offset(mr, pa);
    memory_region_set_enabled(mr, enabled);
    memory_region_transaction_commit();
}

/*
 * Wait for the execution thread to park. It takes the BQL for device access, so
 * the BQL is released for the wait, as psp2_cmep_set_reset() does.
 */
static void psp2_venezia_wait_parked(Psp2VeneziaState *s)
{
    bool had_bql = bql_locked();

    if (had_bql) {
        bql_unlock();
    }
    qemu_mutex_lock(&s->mutex);
    while (!s->is_parked && s->running) {
        qemu_cond_wait(&s->parked, &s->mutex);
    }
    qemu_mutex_unlock(&s->mutex);
    if (had_bql) {
        bql_lock();
    }
}

void psp2_venezia_set_reset(DeviceState *dev, bool assert_reset)
{
    Psp2VeneziaState *s;

    if (!dev) {
        return;
    }
    s = PSP2_VENEZIA(dev);

    qemu_mutex_lock(&s->mutex);
    if (s->held_in_reset == assert_reset) {
        qemu_mutex_unlock(&s->mutex);
        return;
    }
    if (assert_reset) {
        s->held_in_reset = true;
        qemu_mutex_unlock(&s->mutex);
        psp2_venezia_wait_parked(s);
        qemu_mutex_lock(&s->mutex);
        s->heap_semaphore_held = 0;
        qemu_mutex_unlock(&s->mutex);
        return;
    }
    /*
     * Released.  Nothing is loaded here: the MPEs execute whatever
     * ksceSblFwLoaderLoad already placed in the shared DRAM window.  The thread
     * is parked while the cluster is held in reset, so the cores can be reset
     * under the mutex.
     */
    for (unsigned i = 0; i < VNZ_MAX_CORES; i++) {
        Psp2VeneziaCore *c = &s->cores[i];
        mep_reset(&c->cpu, VNZ_LOCAL_BASE);
        c->cpu.ops = &venezia_ops;
        c->cpu.opaque = c;
        c->cpu.id = i;
        c->cpu.control.opt = VNZ_OPT;
        c->cpu.control.id = VNZ_ID_BASE + (i << 16);
    }
    s->held_in_reset = false;
    qemu_cond_broadcast(&s->wake);
    qemu_mutex_unlock(&s->mutex);
    qemu_log_mask(LOG_UNIMP, "psp2.venezia: released %u MPE(s)\n", VNZ_MAX_CORES);
}

/* ------------------------------------------------------------------ *
 * Image
 * ------------------------------------------------------------------ */


/* ------------------------------------------------------------------ *
 * Device
 * ------------------------------------------------------------------ */

/* ------------------------------------------------------------------ *
 * Pause and migration
 * ------------------------------------------------------------------ */

/*
 * The MPEs stop and start with the VM, as the Cmep does (psp2_cmep_pause()); the
 * thread parks at the end of its current slice.
 */
static void psp2_venezia_pause(Psp2VeneziaState *s, bool pause)
{
    qemu_mutex_lock(&s->mutex);
    s->vm_paused = pause;
    if (!pause) {
        qemu_cond_broadcast(&s->wake);
    }
    qemu_mutex_unlock(&s->mutex);
    if (pause) {
        psp2_venezia_wait_parked(s);
    }
}

static void psp2_venezia_vm_state_change(void *opaque, bool running, RunState state)
{
    psp2_venezia_pause(opaque, !running);
}

static int psp2_venezia_pre_save(void *opaque)
{
    Psp2VeneziaState *s = opaque;
    bool parked;

    qemu_mutex_lock(&s->mutex);
    parked = s->is_parked;
    qemu_mutex_unlock(&s->mutex);
    if (!parked) {
        error_report("psp2.venezia: the MPEs are still running; stop the VM before saving");
        return -EBUSY;
    }
    return 0;
}

static int psp2_venezia_pre_load(void *opaque)
{
    /* hmp_loadvm and -loadvm both stop the VM first; make sure regardless. */
    psp2_venezia_pause(opaque, true);
    return 0;
}

static int psp2_venezia_post_load(void *opaque, int version_id)
{
    Psp2VeneziaState *s = opaque;

    qemu_mutex_lock(&s->mutex);
    for (unsigned i = 0; i < VNZ_MAX_CORES; i++) {
        Psp2VeneziaCore *c = &s->cores[i];

        c->cpu.ops = &venezia_ops;
        c->cpu.opaque = c;
        c->cpu.id = i;
    }
    /* Re-evaluate reset; the threads stay parked until the VM runs. */
    qemu_cond_broadcast(&s->wake);
    qemu_mutex_unlock(&s->mutex);
    return 0;
}

static const VMStateDescription vmstate_psp2_venezia_core = {
    .name = "psp2.venezia-core",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT(cpu, Psp2VeneziaCore, 1, vmstate_psp2_mep_cpu, MepCpu),
        VMSTATE_END_OF_LIST()
    }
};

/*
 * The memory behind the MPE windows migrates with the machine. Where the
 * programmable windows point is ScePervasive2Reg state, which psp2-io.c saves
 * and re-applies.
 */
static const VMStateDescription vmstate_psp2_venezia = {
    .name = TYPE_PSP2_VENEZIA,
    .version_id = 2,
    .minimum_version_id = 1,
    .pre_save = psp2_venezia_pre_save,
    .pre_load = psp2_venezia_pre_load,
    .post_load = psp2_venezia_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(held_in_reset, Psp2VeneziaState),
        VMSTATE_UINT8_V(heap_semaphore_held, Psp2VeneziaState, 2),
        VMSTATE_STRUCT_ARRAY(cores, Psp2VeneziaState, VNZ_MAX_CORES, 1,
                             vmstate_psp2_venezia_core, Psp2VeneziaCore),
        VMSTATE_END_OF_LIST()
    }
};

static void psp2_venezia_realize(DeviceState *dev, Error **errp)
{
    Psp2VeneziaState *s = PSP2_VENEZIA(dev);
    MemoryRegion *sysmem = get_system_memory();

    memory_region_init(&s->container, OBJECT(dev), "venezia-memory",
                       UINT64_C(1) << 32);

    /*
     * Everything the wiki calls "the standard physical region" is the machine's
     * own memory, so alias it wholesale and let the private windows below take
     * priority.  This is what makes SceVeneziaSpram at PA 0x1F840000 the same
     * bytes the ARM writes its 1 into.
     */
    memory_region_init_alias(&s->system_alias, OBJECT(dev), "venezia-system",
                             sysmem, 0, UINT64_C(1) << 32);
    memory_region_add_subregion_overlap(&s->container, 0, &s->system_alias, 0);

    memory_region_init_alias(&s->local, OBJECT(dev), "venezia-local",
                             sysmem, VNZ_LOCAL_PA, VNZ_LOCAL_SIZE);
    memory_region_add_subregion_overlap(&s->container, VNZ_LOCAL_BASE,
                                        &s->local, 1);

    memory_region_init_ram(&s->caches, OBJECT(dev), "venezia-caches",
                           VNZ_CACHE_SIZE, &error_fatal);
    memory_region_add_subregion_overlap(&s->container, VNZ_CACHE_BASE,
                                        &s->caches, 1);

    memory_region_init_ram(&s->internal, OBJECT(dev), "venezia-internal",
                           VNZ_INTERNAL_SIZE, &error_fatal);
    memory_region_add_subregion_overlap(&s->container, VNZ_INTERNAL_BASE,
                                        &s->internal, 1);

    /*
     * The programmable mirrors. Until ScePervasive2Reg points a window somewhere
     * it is disabled and the address falls through to the physical alias; the
     * ARM programs all eight before it releases the cluster.
     */
    for (unsigned n = 0; n < VNZ_WINDOWS; n++) {
        char name[32];

        snprintf(name, sizeof(name), "venezia-public%u", n);
        memory_region_init_alias(&s->public_window[n], OBJECT(dev), name,
                                 sysmem, 0, VNZ_PUBLIC_STEP);
        memory_region_set_enabled(&s->public_window[n], false);
        memory_region_add_subregion_overlap(&s->container,
                                            VNZ_PUBLIC_BASE + n * VNZ_PUBLIC_STEP,
                                            &s->public_window[n], 1);
        snprintf(name, sizeof(name), "venezia-phys%u", n);
        memory_region_init_alias(&s->phys_window[n], OBJECT(dev), name,
                                 sysmem, 0, VNZ_PHYS_STEP);
        memory_region_set_enabled(&s->phys_window[n], false);
        memory_region_add_subregion_overlap(&s->container,
                                            VNZ_PHYS_BASE + n * VNZ_PHYS_STEP,
                                            &s->phys_window[n], 1);
    }

    address_space_init(&s->as, &s->container, "venezia");

    s->cache_ptr = memory_region_get_ram_ptr(&s->caches);
    s->internal_ptr = memory_region_get_ram_ptr(&s->internal);

    qemu_mutex_init(&s->mutex);
    qemu_cond_init(&s->wake);
    qemu_cond_init(&s->parked);
    s->running = true;
    s->held_in_reset = true;
    /* Parked until the VM first runs: see psp2_venezia_pause(). */
    s->vm_paused = !runstate_is_running();
    s->vmse = qemu_add_vm_change_state_handler(psp2_venezia_vm_state_change, s);

    for (unsigned i = 0; i < VNZ_MAX_CORES; i++) {
        Psp2VeneziaCore *c = &s->cores[i];

        c->s = s;
        c->index = i;
        memset(&c->cpu, 0, sizeof(c->cpu));
        c->cpu.ops = &venezia_ops;
        c->cpu.opaque = c;
        mep_reset(&c->cpu, VNZ_LOCAL_BASE);
        c->cpu.control.opt = VNZ_OPT;
        c->cpu.control.id = VNZ_ID_BASE + (i << 16);
        c->cpu.id = i;
    }
    qemu_thread_create(&s->thread, "psp2.venezia", psp2_venezia_thread, s,
                       QEMU_THREAD_JOINABLE);
}

static void psp2_venezia_unrealize(DeviceState *dev)
{
    Psp2VeneziaState *s = PSP2_VENEZIA(dev);

    qemu_del_vm_change_state_handler(s->vmse);
    qemu_mutex_lock(&s->mutex);
    s->running = false;
    s->held_in_reset = false;
    qemu_cond_broadcast(&s->wake);
    qemu_mutex_unlock(&s->mutex);

    qemu_thread_join(&s->thread);
    for (unsigned i = 0; i < VNZ_MAX_CORES; i++) {
        qemu_log_mask(LOG_UNIMP, "psp2.venezia: core %u final pc 0x%08x state %d\n",
                      i, s->cores[i].cpu.control.pc, (int)s->cores[i].cpu.state);
    }
}

static void psp2_venezia_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = psp2_venezia_realize;
    dc->unrealize = psp2_venezia_unrealize;
    dc->vmsd = &vmstate_psp2_venezia;
    dc->user_creatable = false;
}

static const TypeInfo psp2_venezia_info = {
    .name = TYPE_PSP2_VENEZIA,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Psp2VeneziaState),
    .class_init = psp2_venezia_class_init,
};

static void psp2_venezia_register_types(void)
{
    type_register_static(&psp2_venezia_info);
}

type_init(psp2_venezia_register_types)

DeviceState *psp2_add_venezia(void)
{
    DeviceState *dev = qdev_new(TYPE_PSP2_VENEZIA);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    return dev;
}
