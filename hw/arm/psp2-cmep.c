/*
 * PlayStation Vita Cmep ("F00D") security processor.
 *
 * A Toshiba MeP-c5 core sharing the SoC's address space with the Cortex-A9
 * cluster.  The interpreter itself is hw/arm/mep/mep-core.c, kept free of QEMU
 * headers so it can also be driven by mep/test-mep.c; this file gives it a
 * QEMU address space, a thread, reset control and interrupt inputs.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "elf.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/main-loop.h"
#include "qemu/thread.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "hw/core/loader.h"
#include "system/runstate.h"

#include "psp2.h"
#include "mep/mep-core.h"

#define TYPE_PSP2_CMEP "psp2.cmep"
OBJECT_DECLARE_SIMPLE_TYPE(Psp2CmepState, PSP2_CMEP)

/* Both windows onto the same 128 KB of private SRAM (psp2ref hardware/paddr.h). */
#define CMEP_SRAM_SIZE      0x20000
#define CMEP_SRAM_UNCACHED  0x00040000
#define CMEP_SRAM_CACHED    0x00800000
/* The icache, dcache and their tag arrays, which the boot code writes directly. */
#define CMEP_CACHE_BASE     0x00300000
#define CMEP_CACHE_SIZE     0x40000

/* The core's id, clear of the Venezia cores' 0..7. */
#define CMEP_CPU_ID         100

/* Instructions to run between checks for reset and stop requests. */
#define CMEP_QUANTUM        4096

struct Psp2CmepState {
    SysBusDevice parent_obj;

    MemoryRegion container;
    MemoryRegion system_alias;
    MemoryRegion sram;
    MemoryRegion sram_cached;
    MemoryRegion caches;
    AddressSpace as;

    uint8_t *sram_ptr;
    uint8_t *cache_ptr;

    MepCpu cpu;

    QemuThread thread;
    QemuMutex mutex;
    QemuCond wake;      /* the thread waits on this while parked */
    QemuCond parked;    /* the thread signals this once it has stopped */
    bool running;       /* thread should keep going */
    bool held_in_reset;
    bool is_parked;
    bool vm_paused;     /* the VM is stopped, so the core must not run either */
    VMChangeStateEntry *vmse;
    uint32_t vector_base;
    char *firmware;
    char *auth_firmware;
};

/* Defined below, next to the rest of the machine-facing entry points. */
static bool psp2_cmep_load(Psp2CmepState *s);

/* ------------------------------------------------------------------ *
 * Bus access
 * ------------------------------------------------------------------ */

/*
 * The private SRAM and the cache arrays are plain memory and carry the
 * instruction fetches, so serve them from the host pointer; everything else
 * goes through the address space, which needs the BQL for device dispatch.
 */
static uint8_t *cmep_direct(Psp2CmepState *s, uint32_t addr, unsigned size)
{
    if (addr >= CMEP_SRAM_UNCACHED &&
        addr + size <= CMEP_SRAM_UNCACHED + CMEP_SRAM_SIZE) {
        return s->sram_ptr + (addr - CMEP_SRAM_UNCACHED);
    }
    if (addr >= CMEP_SRAM_CACHED &&
        addr + size <= CMEP_SRAM_CACHED + CMEP_SRAM_SIZE) {
        return s->sram_ptr + (addr - CMEP_SRAM_CACHED);
    }
    if (addr >= CMEP_CACHE_BASE && addr + size <= CMEP_CACHE_BASE + CMEP_CACHE_SIZE) {
        return s->cache_ptr + (addr - CMEP_CACHE_BASE);
    }
    return NULL;
}

static uint64_t cmep_read(void *opaque, uint32_t addr, unsigned size)
{
    Psp2CmepState *s = opaque;
    uint8_t *host = cmep_direct(s, addr, size);
    uint64_t value = 0;

    if (host) {
        switch (size) {
        case 1: return ldub_p(host);
        case 2: return lduw_le_p(host);
        case 4: return (uint32_t)ldl_le_p(host);
        default: return ldq_le_p(host);
        }
    }

    /*
     * No bql_lock() here: address_space_*() takes it itself for any region that
     * needs it (prepare_mmio_access), and skips it for the ones marked lockless
     * - which is what keeps the mailbox poll from starving the ARM cores.
     */
    switch (size) {
    case 1:
        value = address_space_ldub(&s->as, addr, MEMTXATTRS_UNSPECIFIED, NULL);
        break;
    case 2:
        value = address_space_lduw_le(&s->as, addr, MEMTXATTRS_UNSPECIFIED, NULL);
        break;
    case 4:
        value = address_space_ldl_le(&s->as, addr, MEMTXATTRS_UNSPECIFIED, NULL);
        break;
    default:
        value = address_space_ldq_le(&s->as, addr, MEMTXATTRS_UNSPECIFIED, NULL);
        break;
    }
    return value;
}

static void cmep_write(void *opaque, uint32_t addr, unsigned size, uint64_t value)
{
    Psp2CmepState *s = opaque;
    uint8_t *host = cmep_direct(s, addr, size);

    if (host) {
        switch (size) {
        case 1: stb_p(host, value); return;
        case 2: stw_le_p(host, value); return;
        case 4: stl_le_p(host, value); return;
        default: stq_le_p(host, value); return;
        }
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

static void cmep_stopped(void *opaque, const char *why)
{
    Psp2CmepState *s = opaque;

    qemu_log_mask(LOG_GUEST_ERROR, "psp2.cmep: stopped at 0x%08x: %s\n",
                  s->cpu.control.pc, why);
}

static const MepOps cmep_ops = {
    .read = cmep_read,
    .write = cmep_write,
    .stopped = cmep_stopped,
};

/* ------------------------------------------------------------------ *
 * Execution thread
 * ------------------------------------------------------------------ */

static void *psp2_cmep_thread(void *opaque)
{
    Psp2CmepState *s = opaque;

    qemu_mutex_lock(&s->mutex);
    while (s->running) {
        if (s->vm_paused || s->held_in_reset || s->cpu.state == MEP_RESET ||
            s->cpu.state == MEP_HALTED) {
            s->is_parked = true;
            qemu_cond_broadcast(&s->parked);
            qemu_cond_wait(&s->wake, &s->mutex);
            s->is_parked = false;
            continue;
        }
        qemu_mutex_unlock(&s->mutex);

        for (unsigned i = 0; i < CMEP_QUANTUM; i++) {
            /* Supply the credential template absent from wrapped Sony modules.
             * Devkit 3.65 kprx_auth_sm normally accepts only the two debug
             * authorities before selecting their credential templates. For
             * a generated fake SELF carrying a preserved Sony system authority
             * (0x28...), use the standard debug-application template as the
             * initialized shape, retaining the original authority ID. Native
             * debug authorities, secure modules and other fake SELFs take
             * Sony's unmodified rejection path.
             * Check the instruction too, rather than redirecting any code
             * that happens to occupy this address. Firmware bytes stay intact.
             */
            if (s->synthesize_fself_credentials &&
                s->cpu.control.pc == 0x0080ec06 &&
                (int32_t)s->cpu.gpr.r[1] < 0 &&
                (s->cpu.gpr.r[3] & 0xff000000) == 0x28000000 &&
                cmep_read(s, 0x0080ec06, 4) == 0x0032e108) {
                fprintf(stderr, "psp2.cmep: initializing wrapped Sony system "
                        "credentials at 0080ec06\n");
                s->cpu.control.pc = 0x0080ec26;
            }
            if (s->trace_pc_first &&
                s->cpu.control.pc >= s->trace_pc_first &&
                s->cpu.control.pc <= s->trace_pc_last) {
                fprintf(stderr, "psp2.cmep: register trace at 0x%08x\n",
                        s->cpu.control.pc);
                mep_dump_regs(&s->cpu, cmep_trace_out, stderr);
            }
            mep_step(&s->cpu);
            if (s->cpu.state != MEP_RUNNING) {
                break;
            }
        }
        if (s->cpu.state == MEP_SLEEPING) {
            /*
             * Woken by mep_step() itself once an enabled source is pending, so
             * give the host a breather rather than spinning on the check.
             */
            g_usleep(200);
        }

        qemu_mutex_lock(&s->mutex);
    }
    qemu_mutex_unlock(&s->mutex);
    return NULL;
}

/* ------------------------------------------------------------------ *
 * Control surface for the rest of the machine
 * ------------------------------------------------------------------ */

/*
 * Only touch MepCpu while the execution thread is parked, so the interpreter
 * itself needs no locking; mep_raise_irq() is the one exception and is atomic.
 */
void psp2_cmep_set_reset(DeviceState *dev, bool assert_reset)
{
    Psp2CmepState *s = PSP2_CMEP(dev);

    bool had_bql = bql_locked();

    /*
     * The execution thread takes the BQL for any access that is not private
     * SRAM, so waiting for it to park while holding the BQL would deadlock.
     * Drop it for the wait and take it again afterwards; by then the thread is
     * parked and will not ask for it.
     */
    if (had_bql) {
        bql_unlock();
    }
    qemu_mutex_lock(&s->mutex);
    if (assert_reset) {
        s->held_in_reset = true;
        while (!s->is_parked && s->running) {
            qemu_cond_wait(&s->parked, &s->mutex);
        }
        s->cpu.state = MEP_RESET;
    } else if (s->held_in_reset) {
        mep_reset(&s->cpu, s->vector_base);
        s->held_in_reset = false;
        qemu_cond_signal(&s->wake);
    }
    qemu_mutex_unlock(&s->mutex);
    if (had_bql) {
        bql_lock();
    }
}

bool psp2_cmep_is_running(DeviceState *dev)
{
    Psp2CmepState *s = PSP2_CMEP(dev);
    bool running;

    qemu_mutex_lock(&s->mutex);
    running = !s->held_in_reset && s->cpu.state != MEP_HALTED;
    qemu_mutex_unlock(&s->mutex);
    return running;
}

uint32_t psp2_cmep_pc(DeviceState *dev)
{
    return PSP2_CMEP(dev)->cpu.control.pc;
}

/* Arm2Cry and the other on-core interrupt sources, by MeP interrupt number. */
static void psp2_cmep_irq(void *opaque, int n, int level)
{
    Psp2CmepState *s = opaque;

    qemu_log_mask(LOG_UNIMP,
                  "psp2.cmep: irq %d level %d at pc=0x%08x state=%d "
                  "psw=0x%08x imr=0x%08x isr=0x%08x\n",
                  n, level, s->cpu.control.pc, s->cpu.state,
                  s->cpu.control.psw, s->cpu.cbus[MEP_CBUS_IER],
                  s->cpu.cbus[MEP_CBUS_ISR]);

    if (!level) {
        mep_clear_irq(&s->cpu, n);
        return;
    }
    mep_raise_irq(&s->cpu, n);      /* atomic, so no lock here */
    qemu_mutex_lock(&s->mutex);
    if (s->cpu.state == MEP_SLEEPING) {
        s->cpu.state = MEP_RUNNING;
    }
    qemu_cond_signal(&s->wake);
    qemu_mutex_unlock(&s->mutex);
}

/* ------------------------------------------------------------------ *
 * Device
 * ------------------------------------------------------------------ */

/* ------------------------------------------------------------------ *
 * Pause and migration
 * ------------------------------------------------------------------ */

/*
 * The core stops and starts with the VM. A stopped VM must not keep executing
 * MeP code: "stop" in the monitor should stop the whole machine, and savevm and
 * loadvm read and replace this state. The execution thread takes the BQL for
 * device access, so the BQL is released while waiting for it to park - the same
 * reason psp2_cmep_set_reset() drops it.
 */
static void psp2_cmep_pause(Psp2CmepState *s, bool pause)
{
    bool had_bql = pause && bql_locked();

    if (had_bql) {
        bql_unlock();
    }
    qemu_mutex_lock(&s->mutex);
    s->vm_paused = pause;
    if (pause) {
        while (!s->is_parked && s->running) {
            qemu_cond_wait(&s->parked, &s->mutex);
        }
    } else {
        qemu_cond_broadcast(&s->wake);
    }
    qemu_mutex_unlock(&s->mutex);
    if (had_bql) {
        bql_lock();
    }
}

static void psp2_cmep_vm_state_change(void *opaque, bool running, RunState state)
{
    psp2_cmep_pause(opaque, !running);
}

static int psp2_mep_cpu_pre_save(void *opaque)
{
    MepCpu *cpu = opaque;

    cpu->mig_state = cpu->state;
    return 0;
}

static int psp2_mep_cpu_post_load(void *opaque, int version_id)
{
    MepCpu *cpu = opaque;

    if (cpu->mig_state < MEP_RESET || cpu->mig_state > MEP_HALTED ||
        cpu->rpb_in < -1) {
        return -EINVAL;
    }
    cpu->state = cpu->mig_state;
    return 0;
}

/*
 * The guest-visible state of one MeP core, shared with psp2-venezia.c. ops and
 * opaque are host pointers and id is fixed per core, so each device restores
 * those itself.
 */
const VMStateDescription vmstate_psp2_mep_cpu = {
    .name = "psp2.mep-cpu",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = psp2_mep_cpu_pre_save,
    .post_load = psp2_mep_cpu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(gpr.r, MepCpu, 16),
        VMSTATE_UINT32_ARRAY(control.r, MepCpu, 32),
        VMSTATE_UINT64_ARRAY(cp, MepCpu, 32),
        VMSTATE_UINT64_ARRAY(ccr, MepCpu, 32),
        VMSTATE_UINT32(cp_flag, MepCpu),
        VMSTATE_UINT32_ARRAY(cbus, MepCpu, MEP_CBUS_NREG),
        VMSTATE_UINT32(vector_base, MepCpu),
        VMSTATE_UINT32(reset_pc, MepCpu),
        VMSTATE_UINT32(insn_pc, MepCpu),
        VMSTATE_INT32(mig_state, MepCpu),
        VMSTATE_INT32(rpb_in, MepCpu),
        VMSTATE_UINT32(irq_raise, MepCpu),
        VMSTATE_UINT32(irq_level, MepCpu),
        VMSTATE_UINT64(icount, MepCpu),
        VMSTATE_END_OF_LIST()
    }
};

static int psp2_cmep_pre_save(void *opaque)
{
    Psp2CmepState *s = opaque;
    bool parked;

    qemu_mutex_lock(&s->mutex);
    parked = s->is_parked;
    qemu_mutex_unlock(&s->mutex);
    if (!parked) {
        error_report("psp2.cmep: the core is still running; stop the VM before saving");
        return -EBUSY;
    }
    return 0;
}

static int psp2_cmep_pre_load(void *opaque)
{
    /* hmp_loadvm and -loadvm both stop the VM first; make sure regardless. */
    psp2_cmep_pause(opaque, true);
    return 0;
}

static int psp2_cmep_post_load(void *opaque, int version_id)
{
    Psp2CmepState *s = opaque;

    qemu_mutex_lock(&s->mutex);
    s->cpu.ops = &cmep_ops;
    s->cpu.opaque = s;
    s->cpu.id = CMEP_CPU_ID;
    /* Re-evaluate reset; the thread stays parked until the VM runs. */
    qemu_cond_broadcast(&s->wake);
    qemu_mutex_unlock(&s->mutex);
    return 0;
}

static const VMStateDescription vmstate_psp2_cmep = {
    .name = TYPE_PSP2_CMEP,
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = psp2_cmep_pre_save,
    .pre_load = psp2_cmep_pre_load,
    .post_load = psp2_cmep_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT(cpu, Psp2CmepState, 1, vmstate_psp2_mep_cpu, MepCpu),
        VMSTATE_BOOL(held_in_reset, Psp2CmepState),
        VMSTATE_END_OF_LIST()
    }
};

static void psp2_cmep_realize(DeviceState *dev, Error **errp)
{
    Psp2CmepState *s = PSP2_CMEP(dev);

    memory_region_init(&s->container, OBJECT(dev), "cmep-memory", UINT64_C(1) << 32);

    /* The Cmep sees the same peripherals and DRAM as the ARM. */
    memory_region_init_alias(&s->system_alias, OBJECT(dev), "cmep-system",
                             get_system_memory(), 0, UINT64_C(1) << 32);
    memory_region_add_subregion_overlap(&s->container, 0, &s->system_alias, 0);

    memory_region_init_ram(&s->sram, OBJECT(dev), "cmep-sram",
                           CMEP_SRAM_SIZE, &error_fatal);
    memory_region_add_subregion_overlap(&s->container, CMEP_SRAM_UNCACHED,
                                        &s->sram, 1);
    memory_region_init_alias(&s->sram_cached, OBJECT(dev), "cmep-sram-cached",
                             &s->sram, 0, CMEP_SRAM_SIZE);
    memory_region_add_subregion_overlap(&s->container, CMEP_SRAM_CACHED,
                                        &s->sram_cached, 1);

    memory_region_init_ram(&s->caches, OBJECT(dev), "cmep-caches",
                           CMEP_CACHE_SIZE, &error_fatal);
    memory_region_add_subregion_overlap(&s->container, CMEP_CACHE_BASE,
                                        &s->caches, 1);

    address_space_init(&s->as, &s->container, "cmep");
    s->sram_ptr = memory_region_get_ram_ptr(&s->sram);
    s->cache_ptr = memory_region_get_ram_ptr(&s->caches);

    if (s->auth_firmware) {
        uint64_t entry, low, high;
        ssize_t loaded = load_elf_as(s->auth_firmware, NULL, NULL, NULL,
                                     &entry, &low, &high, NULL,
                                     ELFDATA2LSB, EM_NONE, 0, 0, &s->as);

        if (loaded < 0 || entry != 0x0080b000 || low != 0x0080b000 ||
            high > 0x00820000) {
            error_setg(errp, "psp2.cmep: cannot load auth firmware '%s' "
                       "at 0x0080b000", s->auth_firmware);
            return;
        }
    }

    s->cpu.ops = &cmep_ops;
    s->cpu.opaque = s;
    s->cpu.id = CMEP_CPU_ID;
    s->held_in_reset = true;
    s->cpu.state = MEP_RESET;

    qdev_init_gpio_in(dev, psp2_cmep_irq, 32);

    qemu_mutex_init(&s->mutex);
    qemu_cond_init(&s->wake);
    qemu_cond_init(&s->parked);
    s->running = true;
    /* Parked until the VM first runs: see psp2_cmep_pause(). */
    s->vm_paused = !runstate_is_running();
    s->vmse = qemu_add_vm_change_state_handler(psp2_cmep_vm_state_change, s);
    qemu_thread_create(&s->thread, "psp2.cmep", psp2_cmep_thread, s,
                       QEMU_THREAD_JOINABLE);
}

static void psp2_cmep_unrealize(DeviceState *dev)
{
    Psp2CmepState *s = PSP2_CMEP(dev);

    bool had_bql = bql_locked();

    qemu_del_vm_change_state_handler(s->vmse);
    qemu_mutex_lock(&s->mutex);
    s->running = false;
    s->held_in_reset = true;
    qemu_cond_broadcast(&s->wake);
    qemu_mutex_unlock(&s->mutex);
    if (had_bql) {
        bql_unlock();
    }
    qemu_thread_join(&s->thread);
    if (had_bql) {
        bql_lock();
    }
}

/*
 * Reset parks the core, then - if a firmware image was given - reloads it and
 * lets the core go.  Doing the load here rather than at machine init means a
 * system_reset starts the Cmep over from a clean image, as the real First
 * Loader would.
 */
static void psp2_cmep_reset(DeviceState *dev)
{
    Psp2CmepState *s = PSP2_CMEP(dev);

    psp2_cmep_set_reset(dev, true);
    if (!s->firmware) {
        return;
    }
    if (!psp2_cmep_load(s)) {
        exit(1);
    }
    psp2_cmep_set_reset(dev, false);
}

static const Property psp2_cmep_properties[] = {
    /*
     * Where the vector table (and so the reset vector) sits.  Second Loader and
     * Secure Kernel both keep it at the address they were loaded at (CFG.EVM/IVM).
     */
    DEFINE_PROP_UINT32("vector-base", Psp2CmepState, vector_base, CMEP_SRAM_CACHED),
    /*
     * A flat image placed at vector-base and started.  First Loader, the Cmep
     * boot ROM that would decrypt and place it, is in no dump; this stands in
     * for its effect using the plaintext image the firmware dump contains.
     */
    DEFINE_PROP_STRING("firmware", Psp2CmepState, firmware),
    DEFINE_PROP_STRING("auth-firmware", Psp2CmepState, auth_firmware),
};

static void psp2_cmep_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = psp2_cmep_realize;
    dc->unrealize = psp2_cmep_unrealize;
    dc->vmsd = &vmstate_psp2_cmep;
    device_class_set_legacy_reset(dc, psp2_cmep_reset);
    device_class_set_props(dc, psp2_cmep_properties);
    dc->user_creatable = false;
}

static const TypeInfo psp2_cmep_info = {
    .name = TYPE_PSP2_CMEP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Psp2CmepState),
    .class_init = psp2_cmep_class_init,
};

static void psp2_cmep_register_types(void)
{
    type_register_static(&psp2_cmep_info);
}

type_init(psp2_cmep_register_types)

/*
 * Put a flat image into the Cmep's private SRAM.  On hardware First Loader (the
 * Cmep boot ROM, in no dump) decrypts Second Loader into exactly this window
 * before anything else in the machine runs, so this substitutes its effect with
 * the plaintext image the firmware dump already contains.
 */
static bool psp2_cmep_load(Psp2CmepState *s)
{
    uint32_t addr = s->vector_base;
    ssize_t len;

    if (addr < CMEP_SRAM_CACHED || addr >= CMEP_SRAM_CACHED + CMEP_SRAM_SIZE) {
        error_report("psp2.cmep: vector-base 0x%08x is outside the private SRAM", addr);
        return false;
    }
    len = load_image_size(s->firmware, s->sram_ptr + (addr - CMEP_SRAM_CACHED),
                          CMEP_SRAM_CACHED + CMEP_SRAM_SIZE - addr);
    if (len < 0) {
        error_report("psp2.cmep: cannot load '%s'", s->firmware);
        return false;
    }
    memory_region_set_dirty(&s->sram, 0, CMEP_SRAM_SIZE);
    return true;
}

/* The Cmep's address space container, so devices can add a Cmep-side view. */
MemoryRegion *psp2_cmep_container(DeviceState *dev)
{
    return &PSP2_CMEP(dev)->container;
}

bool psp2_cmep_dma_read(DeviceState *dev, uint32_t addr, void *buf, size_t len)
{
    Psp2CmepState *s = PSP2_CMEP(dev);

    return address_space_read(&s->as, addr, MEMTXATTRS_UNSPECIFIED,
                              buf, len) == MEMTX_OK;
}

bool psp2_cmep_dma_write(DeviceState *dev, uint32_t addr, const void *buf,
                         size_t len)
{
    Psp2CmepState *s = PSP2_CMEP(dev);

    return address_space_write(&s->as, addr, MEMTXATTRS_UNSPECIFIED,
                               buf, len) == MEMTX_OK;
}

DeviceState *psp2_add_cmep(const char *firmware, const char *auth_firmware)
{
    DeviceState *dev = qdev_new(TYPE_PSP2_CMEP);

    if (firmware) {
        qdev_prop_set_string(dev, "firmware", firmware);
    }
    if (auth_firmware) {
        qdev_prop_set_string(dev, "auth-firmware", auth_firmware);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    return dev;
}
