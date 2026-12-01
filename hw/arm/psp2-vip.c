/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * VIP (Venezia Image Processing), the PlayStation Vita's video decode unit: two
 * big-endian Toshiba MeP processing units, PU0 and PU1, running os0:kd/vipimg.
 *
 * SceCodecEngineWrapper loads the image into the 1 MiB
 * block SceVipLpddrCode when it starts, and SceAvcodec's first video call
 * brings the unit up (0x8100a5e4): it clears part of the block, writes the
 * lock and mailbox addresses into it, releases ScePervasiveReset +0x34, and
 * polls block offsets 0xC3580 (PU0) and 0xC35A0 (PU1), with no timeout, until
 * the firmware writes 1 (or 2) there. Without this device that poll never ends
 * - a game's avPlayer Controller thread sat in it.
 *
 * The memory and control-bus map is from the firmware itself, statically:
 *
 *   0x00000000  low alias of the block (the reset code reads its table at 0x200)
 *   0x00200000  per-PU local RAM: interrupt vectors at 0x200030 + 4n, code the
 *               local DMA brings in, data, stack top 0x202400, gp 0x20a000
 *   0x00310000  per-PU tag RAM the reset loop clears (I-cache tags, inferred)
 *   0x00800000  SceVipLpddrCode, VIP address = 0x800000 + block offset
 *   elsewhere   the machine's physical address space: the Pervasive mailbox and
 *               test-and-set blocks at 0xE310xxxx, and DRAM
 *
 * The bus is 64 bits wide and the PUs are big-endian: the ARM driver addresses
 * the block as offset ^ 4 so that a 32-bit value reads the same from both
 * sides. In memory terms VIP byte a is ARM byte a ^ 7 of its 8-byte unit, which
 * is how every RAM access below is made. Registers (0xE0000000 and up) are
 * accessed by value.
 *
 * The block's physical address is not programmed into any register we know of:
 * sysmem puts SceVipLpddrCode at the top of its region, PA 0x40C00000 on every
 * boot measured (0x8101a240 of SceCodecEngineWrapper), so the window is fixed
 * there. That is an inference from one configuration.
 *
 * SPDX-License-Identifier: MIT
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/main-loop.h"
#include "qemu/thread.h"
#include "qemu/timer.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/runstate.h"

#include "psp2.h"
#include "mep/mep-core.h"

#define TYPE_PSP2_VIP "psp2.vip"
OBJECT_DECLARE_SIMPLE_TYPE(Psp2VipState, PSP2_VIP)

#define VIP_PUS             2

#define VIP_BLOCK_BASE      0x00800000u
#define VIP_BLOCK_SIZE      0x00100000u
#define VIP_BLOCK_PA        0x40C00000u
#define VIP_ALIAS_SIZE      0x00100000u
#define VIP_LOCAL_BASE      0x00200000u
#define VIP_LOCAL_SIZE      0x00010000u
#define VIP_TAG_BASE        0x00310000u
#define VIP_TAG_SIZE        0x00010000u
#define VIP_REG_BASE        0xE0000000u

/*
 * ID bits 16..17 pick the entry point from the table at 0x200; the rest is not
 * known and only reaches the NMI handler's crash-log slot.
 */
#define VIP_ID(pu)          ((uint32_t)(pu) << 16)
/*
 * RCFG: bits 16..22 instruction RAM and bits 0..7 data RAM, in KB; the DMA
 * chunker splits local RAM with them. 8 KB of instruction RAM
 * from 0x200000 and 40 KB of data from 0x202000, reaching past gp 0x20a000.
 */
#define VIP_RCFG            ((8u << 16) | 40u)
/* CCFG bits 16..22 zero: no I-cache tags to clear. */
#define VIP_CCFG            0x00000000u
#define VIP_OPT             0x00000000u

/* Control bus, beyond the core's interrupt controller (lines 0..7). */
#define VIP_CB_DMA_START    0x1000  /* W 1 starts; R 0 idle */
#define VIP_CB_DMA_IRQEN    0x1001  /* 1: raise channel 0 when a copy completes */
#define VIP_CB_DMA_MODE     0x1002  /* 1: external -> local */
#define VIP_CB_DMA_SRC      0x1003  /* external (VIP bus) address */
#define VIP_CB_DMA_LOCAL    0x1004  /* local offset << 16 | length */
#define VIP_CB_TIMER_CTRL   0x4000
#define VIP_CB_TIMER_COUNT  0x4004  /* loaded, then counts down */
/*
 * 0x9000 block: an engine working on the 8 KiB local buffer at 0x202000
 * (0x9003/0x9004/0x9005 are pointers into it, 0x9002 a mode 0x30/0x32,
 * 0x9010 a result; the firmware saves/restores 0x9002..0x9011 as a context).
 * Probably the bitstream/entropy decoder. Undocumented and NOT modelled:
 * a start (0x9001 = 1) completes at once and leaves every register as
 * written, so the firmware's decode loop proceeds on garbage.
 */
#define VIP_CB_BS_START     0x9001  /* W 1 starts; R nonzero while busy */
#define VIP_IRQ_DMA         0
/* Timer tick, guessed: 250 MHz. The firmware only measures intervals with it. */
#define VIP_TIMER_NS        4

#define VIP_QUANTUM         4096
#define VIP_SLICE           32

typedef struct Psp2VipCore {
    MepCpu cpu;
    struct Psp2VipState *s;
    unsigned index;
    uint8_t local[VIP_LOCAL_SIZE];     /* big-endian: VIP byte order */
    uint8_t tag[VIP_TAG_SIZE];
    GHashTable *cbus;                  /* line -> last value written */
    uint32_t timer_load;
    int64_t timer_base_ns;
} Psp2VipCore;

struct Psp2VipState {
    SysBusDevice parent_obj;

    Psp2VipCore cores[VIP_PUS];
    uint8_t *block;                    /* host RAM behind VIP_BLOCK_PA */
    bool block_looked;

    QemuThread thread;
    QemuMutex mutex;
    QemuCond wake;
    QemuCond parked;
    bool is_parked;
    bool running;
    bool held_in_reset;
    bool vm_paused;
    VMChangeStateEntry *vmse;
};

/* ------------------------------------------------------------------ *
 * Bus
 * ------------------------------------------------------------------ */

static uint8_t *vip_block(Psp2VipState *s)
{
    if (!s->block_looked) {
        MemoryRegionSection sec = memory_region_find(get_system_memory(),
                                                     VIP_BLOCK_PA, VIP_BLOCK_SIZE);

        s->block_looked = true;
        if (sec.mr && memory_region_is_ram(sec.mr) &&
            int128_get64(sec.size) == VIP_BLOCK_SIZE) {
            s->block = (uint8_t *)memory_region_get_ram_ptr(sec.mr) +
                       sec.offset_within_region;
        }
        if (sec.mr) {
            memory_region_unref(sec.mr);
        }
    }
    return s->block;
}

/*
 * Where VIP byte addr lives, for byte-reversed 64-bit RAM: the host pointer of
 * the 8-byte unit, or NULL if it goes to the system address space. *pa gets the
 * physical address of the unit in that case.
 */
static uint8_t *vip_unit(Psp2VipCore *c, uint32_t addr, hwaddr *pa)
{
    Psp2VipState *s = c->s;
    uint32_t unit = addr & ~7u;

    if (unit < VIP_ALIAS_SIZE) {
        return vip_block(s) ? vip_block(s) + unit : NULL;
    }
    if (unit - VIP_BLOCK_BASE < VIP_BLOCK_SIZE) {
        uint8_t *b = vip_block(s);

        if (b) {
            return b + (unit - VIP_BLOCK_BASE);
        }
        *pa = VIP_BLOCK_PA + (unit - VIP_BLOCK_BASE);
        return NULL;
    }
    *pa = unit;
    return NULL;
}

static uint8_t vip_ram_byte(Psp2VipCore *c, uint32_t addr)
{
    hwaddr pa = 0;
    uint8_t *u = vip_unit(c, addr, &pa);

    if (u) {
        return u[(addr & 7) ^ 7];
    }
    return address_space_ldub(&address_space_memory, pa + ((addr & 7) ^ 7),
                              MEMTXATTRS_UNSPECIFIED, NULL);
}

static void vip_ram_set_byte(Psp2VipCore *c, uint32_t addr, uint8_t v)
{
    hwaddr pa = 0;
    uint8_t *u = vip_unit(c, addr, &pa);

    if (u) {
        u[(addr & 7) ^ 7] = v;
        return;
    }
    address_space_stb(&address_space_memory, pa + ((addr & 7) ^ 7), v,
                      MEMTXATTRS_UNSPECIFIED, NULL);
}

static uint8_t *vip_private(Psp2VipCore *c, uint32_t addr, unsigned size)
{
    if (addr - VIP_LOCAL_BASE < VIP_LOCAL_SIZE &&
        addr - VIP_LOCAL_BASE + size <= VIP_LOCAL_SIZE) {
        return c->local + (addr - VIP_LOCAL_BASE);
    }
    if (addr - VIP_TAG_BASE < VIP_TAG_SIZE &&
        addr - VIP_TAG_BASE + size <= VIP_TAG_SIZE) {
        return c->tag + (addr - VIP_TAG_BASE);
    }
    return NULL;
}

static uint64_t vip_read_raw(Psp2VipCore *c, uint32_t addr, unsigned size);

static uint64_t vip_read(void *opaque, uint32_t addr, unsigned size)
{
    return vip_read_raw(opaque, addr, size);
}

static uint64_t vip_read_raw(Psp2VipCore *c, uint32_t addr, unsigned size)
{
    uint8_t *p = vip_private(c, addr, size);
    uint64_t v = 0;

    if (p) {
        for (unsigned i = 0; i < size; i++) {
            v = v << 8 | p[i];
        }
        return v;
    }
    if (addr >= VIP_REG_BASE) {
        switch (size) {
        case 1:
            return address_space_ldub(&address_space_memory, addr,
                                      MEMTXATTRS_UNSPECIFIED, NULL);
        case 2:
            return address_space_lduw_le(&address_space_memory, addr,
                                         MEMTXATTRS_UNSPECIFIED, NULL);
        default:
            return address_space_ldl_le(&address_space_memory, addr,
                                        MEMTXATTRS_UNSPECIFIED, NULL);
        }
    }
    for (unsigned i = 0; i < size; i++) {
        v = v << 8 | vip_ram_byte(c, addr + i);
    }
    return v;
}

static void vip_write(void *opaque, uint32_t addr, unsigned size, uint64_t value)
{
    Psp2VipCore *c = opaque;
    uint8_t *p = vip_private(c, addr, size);

    if (p) {
        for (unsigned i = 0; i < size; i++) {
            p[i] = value >> (8 * (size - 1 - i));
        }
        return;
    }
    if (addr >= VIP_REG_BASE) {
        switch (size) {
        case 1:
            address_space_stb(&address_space_memory, addr, value,
                              MEMTXATTRS_UNSPECIFIED, NULL);
            break;
        case 2:
            address_space_stw_le(&address_space_memory, addr, value,
                                 MEMTXATTRS_UNSPECIFIED, NULL);
            break;
        default:
            address_space_stl_le(&address_space_memory, addr, value,
                                 MEMTXATTRS_UNSPECIFIED, NULL);
            break;
        }
        return;
    }
    for (unsigned i = 0; i < size; i++) {
        vip_ram_set_byte(c, addr + i, value >> (8 * (size - 1 - i)));
    }
}

static void vip_stopped(void *opaque, const char *why)
{
    Psp2VipCore *c = opaque;

    qemu_log_mask(LOG_GUEST_ERROR, "psp2.vip: pu%u stopped at 0x%08x: %s\n",
                  c->index, c->cpu.control.pc, why);
}

/* ------------------------------------------------------------------ *
 * Control bus: local DMA and timer; other lines store what is written
 * ------------------------------------------------------------------ */

static uint32_t vip_cb_get(Psp2VipCore *c, uint16_t line)
{
    return GPOINTER_TO_UINT(g_hash_table_lookup(c->cbus, GUINT_TO_POINTER(line)));
}

/*
 * Local DMA. Every path writes the mode to 0x1002, the external (VIP bus)
 * address to 0x1003, local offset << 16 | length to 0x1004, and 1 to 0x1000 if
 * the engine is idle; a transfer queued behind a running one only loads the
 * registers, and the channel 0 handler (0x20048c) starts it on completion and
 * loads the one after.
 *
 * Mode bit 0 is the direction: the loaders (the synchronous one at 0x804910,
 * which boot uses to bring code into local RAM, and the queued 0x804e5c) write
 * 1 or 3, and the queued storer at 0x804f18 writes 0 or 2 - taking its 0x400
 * bytes at local 0x202000 for a load would overwrite the stack, which is what
 * sent PU0 back through reset. Bit 1 is set when the local address has bit 22;
 * what that selects is unknown, so it is ignored. The completion interrupt,
 * channel 0, is gated by 0x1001 alone: the synchronous path runs with it 0,
 * the queued ones wait for it.
 *
 * Copies are made at once, byte by byte in VIP order.
 */
static void vip_dma_start(Psp2VipCore *c)
{
    uint32_t mode = vip_cb_get(c, VIP_CB_DMA_MODE);
    uint32_t ext = vip_cb_get(c, VIP_CB_DMA_SRC);
    uint32_t desc = vip_cb_get(c, VIP_CB_DMA_LOCAL);
    uint32_t local = VIP_LOCAL_BASE + (desc >> 16);
    uint32_t len = desc & 0xffff;
    bool to_ext = !(mode & 1);

    for (uint32_t i = 0; i < len; i++) {
        if (to_ext) {
            vip_write(c, ext + i, 1, vip_read(c, local + i, 1));
        } else {
            vip_write(c, local + i, 1, vip_read(c, ext + i, 1));
        }
    }
    if (vip_cb_get(c, VIP_CB_DMA_IRQEN) & 1) {
        mep_raise_irq(&c->cpu, VIP_IRQ_DMA);
    }
}

static uint32_t vip_cbus_read(void *opaque, uint16_t line)
{
    Psp2VipCore *c = opaque;
    uint32_t v;

    switch (line) {
    case VIP_CB_DMA_START:
        v = 0;
        break;
    case VIP_CB_TIMER_COUNT: {
        int64_t ticks = (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - c->timer_base_ns) /
                        VIP_TIMER_NS;

        v = c->timer_load - (uint32_t)ticks;
        break;
    }
    default:
        v = vip_cb_get(c, line);
        break;
    }
    return v;
}

static void vip_cbus_write(void *opaque, uint16_t line, uint32_t value)
{
    Psp2VipCore *c = opaque;

    g_hash_table_insert(c->cbus, GUINT_TO_POINTER(line), GUINT_TO_POINTER(value));
    switch (line) {
    case VIP_CB_DMA_START:
        if (value & 1) {
            vip_dma_start(c);
        }
        break;
    case VIP_CB_TIMER_COUNT:
        c->timer_load = value;
        c->timer_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        break;
    case VIP_CB_BS_START:
        g_hash_table_insert(c->cbus, GUINT_TO_POINTER(line), GUINT_TO_POINTER(0));
        break;
    }
}

static const MepOps vip_ops = {
    .read = vip_read,
    .write = vip_write,
    .cbus_read = vip_cbus_read,
    .cbus_write = vip_cbus_write,
    .stopped = vip_stopped,
};

/* ------------------------------------------------------------------ *
 * Execution: both PUs on one thread, as psp2-venezia.c runs its MPEs
 * ------------------------------------------------------------------ */

static void vip_core_reset(Psp2VipCore *c)
{
    mep_reset(&c->cpu, 0);
    c->cpu.ops = &vip_ops;
    c->cpu.opaque = c;
    c->cpu.id = c->index;
    c->cpu.irq_vector_ram = VIP_LOCAL_BASE;
    c->cpu.control.id = VIP_ID(c->index);
    c->cpu.control.rcfg = VIP_RCFG;
    c->cpu.control.ccfg = VIP_CCFG;
    c->cpu.control.opt = VIP_OPT;
    memset(c->local, 0, sizeof(c->local));
    memset(c->tag, 0, sizeof(c->tag));
    g_hash_table_remove_all(c->cbus);
    c->timer_load = 0;
    c->timer_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static void *psp2_vip_thread(void *opaque)
{
    Psp2VipState *s = opaque;

    qemu_mutex_lock(&s->mutex);
    while (s->running) {
        bool live = false;
        uint32_t pc_before[VIP_PUS];

        if (!s->vm_paused && !s->held_in_reset) {
            for (unsigned i = 0; i < VIP_PUS; i++) {
                MepState st = s->cores[i].cpu.state;

                live |= st != MEP_RESET && st != MEP_HALTED;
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

        for (unsigned i = 0; i < VIP_PUS; i++) {
            pc_before[i] = s->cores[i].cpu.control.pc;
        }
        for (unsigned round = 0; round < VIP_QUANTUM; round++) {
            bool awake = false;

            for (unsigned i = 0; i < VIP_PUS; i++) {
                MepCpu *cpu = &s->cores[i].cpu;

                if (cpu->state != MEP_RESET && cpu->state != MEP_HALTED) {
                    awake |= mep_run(cpu, VIP_SLICE) != 0;
                }
            }
            if (!awake) {
                break;
            }
        }

        /* No PU got anywhere: both asleep or in a short spin. Let the host breathe. */
        {
            bool headway = false;

            for (unsigned i = 0; i < VIP_PUS; i++) {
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

static void psp2_vip_wait_parked(Psp2VipState *s)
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

/*
 * ScePervasiveReset +0x34, bit 0 set = held in reset. ScePervasiveForDriver_
 * E2D8F6C3 clears it (the bring-up's kick callback, 0x81007fe8) and 31C0A98B
 * sets it; psp2-io.c calls in here on the write.
 */
void psp2_vip_set_reset(DeviceState *dev, bool assert_reset)
{
    Psp2VipState *s;

    if (!dev) {
        return;
    }
    s = PSP2_VIP(dev);
    qemu_mutex_lock(&s->mutex);
    if (s->held_in_reset == assert_reset) {
        qemu_mutex_unlock(&s->mutex);
        return;
    }
    if (assert_reset) {
        s->held_in_reset = true;
        qemu_mutex_unlock(&s->mutex);
        psp2_vip_wait_parked(s);
        return;
    }
    for (unsigned i = 0; i < VIP_PUS; i++) {
        vip_core_reset(&s->cores[i]);
    }
    s->held_in_reset = false;
    qemu_cond_broadcast(&s->wake);
    qemu_mutex_unlock(&s->mutex);
    qemu_log_mask(LOG_UNIMP, "psp2.vip: released %u PU(s)\n", VIP_PUS);
}

/*
 * The ARM rings PU n through ScePervasiveMailboxReg (+0x6154 for PU0, +0x6150
 * for PU1, psp2-io.c); the word raises interrupt channel 1 on that PU while it
 * is non-zero, and the PU's handler writes it back to acknowledge.
 */
#define VIP_IRQ_MAILBOX     1

/*
 * PSP2_VIP_TRACE=1: each mailbox event with the words the ARM reads at the units' state
 * (block +0xC3580) and the two shared queues (+0x81400, +0x81500), for the protocol.
 */
void psp2_vip_trace(DeviceState *dev, const char *what, unsigned n, uint32_t value)
{
    static const uint32_t areas[] = { 0xC3580, 0x81400, 0x81500 };
    static int enabled = -1;
    Psp2VipState *s = PSP2_VIP(dev);
    uint8_t *b;
    unsigned a, i;

    if (enabled < 0) {
        enabled = getenv("PSP2_VIP_TRACE") != NULL;
    }
    if (!enabled) {
        return;
    }
    b = vip_block(s);
    qemu_log("psp2.vip %s %u = 0x%08x ns=%" PRId64 "\n", what, n, value,
             qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    for (a = 0; b && a < ARRAY_SIZE(areas); a++) {
        qemu_log("  +0x%05x:", areas[a]);
        for (i = 0; i < 16; i++) {
            qemu_log(" %08x", ldl_le_p(b + ((areas[a] + 4 * i) ^ 4)));
        }
        qemu_log("\n");
    }
}

void psp2_vip_mailbox_irq(DeviceState *dev, unsigned pu, bool asserted)
{
    Psp2VipState *s = PSP2_VIP(dev);

    if (pu < VIP_PUS) {
        mep_set_irq_level(&s->cores[pu].cpu, VIP_IRQ_MAILBOX, asserted);
    }
}

/* ------------------------------------------------------------------ *
 * Pause and migration
 * ------------------------------------------------------------------ */

static void psp2_vip_pause(Psp2VipState *s, bool pause)
{
    qemu_mutex_lock(&s->mutex);
    s->vm_paused = pause;
    if (!pause) {
        qemu_cond_broadcast(&s->wake);
    }
    qemu_mutex_unlock(&s->mutex);
    if (pause) {
        psp2_vip_wait_parked(s);
    }
}

static void psp2_vip_vm_state_change(void *opaque, bool running, RunState state)
{
    psp2_vip_pause(opaque, !running);
}

static int psp2_vip_pre_save(void *opaque)
{
    Psp2VipState *s = opaque;
    bool parked;

    qemu_mutex_lock(&s->mutex);
    parked = s->is_parked;
    qemu_mutex_unlock(&s->mutex);
    if (!parked) {
        error_report("psp2.vip: the PUs are still running; stop the VM before saving");
        return -EBUSY;
    }
    return 0;
}

static int psp2_vip_pre_load(void *opaque)
{
    psp2_vip_pause(opaque, true);
    return 0;
}

static int psp2_vip_post_load(void *opaque, int version_id)
{
    Psp2VipState *s = opaque;

    qemu_mutex_lock(&s->mutex);
    for (unsigned i = 0; i < VIP_PUS; i++) {
        Psp2VipCore *c = &s->cores[i];

        c->cpu.ops = &vip_ops;
        c->cpu.opaque = c;
        c->cpu.id = i;
        /* The control-bus registers other than DMA and timer are not saved. */
        c->timer_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    }
    qemu_cond_broadcast(&s->wake);
    qemu_mutex_unlock(&s->mutex);
    return 0;
}

static const VMStateDescription vmstate_psp2_vip_core = {
    .name = "psp2.vip-core",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT(cpu, Psp2VipCore, 1, vmstate_psp2_mep_cpu, MepCpu),
        VMSTATE_UINT8_ARRAY(local, Psp2VipCore, VIP_LOCAL_SIZE),
        VMSTATE_UINT32(timer_load, Psp2VipCore),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_psp2_vip = {
    .name = TYPE_PSP2_VIP,
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = psp2_vip_pre_save,
    .pre_load = psp2_vip_pre_load,
    .post_load = psp2_vip_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(held_in_reset, Psp2VipState),
        VMSTATE_STRUCT_ARRAY(cores, Psp2VipState, VIP_PUS, 1,
                             vmstate_psp2_vip_core, Psp2VipCore),
        VMSTATE_END_OF_LIST()
    }
};

static void psp2_vip_realize(DeviceState *dev, Error **errp)
{
    Psp2VipState *s = PSP2_VIP(dev);

    qemu_mutex_init(&s->mutex);
    qemu_cond_init(&s->wake);
    qemu_cond_init(&s->parked);
    s->running = true;
    s->held_in_reset = true;
    s->vm_paused = !runstate_is_running();
    s->vmse = qemu_add_vm_change_state_handler(psp2_vip_vm_state_change, s);

    for (unsigned i = 0; i < VIP_PUS; i++) {
        Psp2VipCore *c = &s->cores[i];

        c->s = s;
        c->index = i;
        c->cbus = g_hash_table_new(g_direct_hash, g_direct_equal);
        memset(&c->cpu, 0, sizeof(c->cpu));
        vip_core_reset(c);
    }
    qemu_thread_create(&s->thread, "psp2.vip", psp2_vip_thread, s,
                       QEMU_THREAD_JOINABLE);
}

static void psp2_vip_unrealize(DeviceState *dev)
{
    Psp2VipState *s = PSP2_VIP(dev);

    qemu_del_vm_change_state_handler(s->vmse);
    qemu_mutex_lock(&s->mutex);
    s->running = false;
    s->held_in_reset = false;
    qemu_cond_broadcast(&s->wake);
    qemu_mutex_unlock(&s->mutex);
    qemu_thread_join(&s->thread);
    for (unsigned i = 0; i < VIP_PUS; i++) {
        qemu_log_mask(LOG_UNIMP, "psp2.vip: pu%u final pc 0x%08x state %d\n",
                      i, s->cores[i].cpu.control.pc, (int)s->cores[i].cpu.state);
        g_hash_table_destroy(s->cores[i].cbus);
    }
}

static void psp2_vip_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = psp2_vip_realize;
    dc->unrealize = psp2_vip_unrealize;
    dc->vmsd = &vmstate_psp2_vip;
    dc->user_creatable = false;
}

static const TypeInfo psp2_vip_info = {
    .name = TYPE_PSP2_VIP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Psp2VipState),
    .class_init = psp2_vip_class_init,
};

static void psp2_vip_register_types(void)
{
    type_register_static(&psp2_vip_info);
}

type_init(psp2_vip_register_types)

DeviceState *psp2_add_vip(void)
{
    DeviceState *dev = qdev_new(TYPE_PSP2_VIP);

    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    return dev;
}
