/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * Vita devkit LPDDR2SUB interface.
 *
 * Bounded register model derived from DevKit 3.65 SKBL 400216ac..4002194e.
 * The cold path commands both banks with 1 and waits for status 0x11;
 * the resume path commands 5 and waits for 0x44 before commanding 1.
 * The SKBL suspend routine (SMC power-off, copied to scratchpad 0x1f000000)
 * commands 4 on both channels and waits for 0x4444 on CH0 (0xE6008000, four
 * banks) and 0x44 on CH1 before it hands the SoC to Ernie: self refresh entry.
 * Bank status nibbles are inferred from these paired observations. Timing
 * registers are retained, but electrical training and cycle timing are not
 * modeled. Unsupported commands do not produce a successful status.
 * CH0 is the main DRAM interface; its model reports status only and never
 * gates the DRAM region, which the SoC keeps in self refresh across a suspend.
 * A retail PCH-1000 has no sub memory behind CH1, but the SKBL routine still
 * commands its banks (on a ScePower cold reset or standby too): there CH1 is
 * the same status-only block, without which the routine spins on 0x44 forever.
 */
#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "system/memory.h"
#include "system/reset.h"
#include "psp2.h"

typedef struct Psp2Lpddr {
    MemoryRegion iomem;
    MemoryRegion ram;
    uint32_t regs[0x10000 / 4];
    int banks;                  /* 2 on CH1 (LPDDR2SUB), 4 on CH0 */
    bool gates_ram;             /* CH1 with sub memory: ram follows the bank state */
} Psp2Lpddr;

static unsigned lpddr_bank_state(uint32_t command)
{
    switch (command) {
    case 1: return 1;
    case 4: return 4;            /* self refresh entry (suspend) */
    case 5: return 4;
    default: return 0;
    }
}

static uint32_t lpddr_status(Psp2Lpddr *s)
{
    uint32_t status = 0;

    for (int b = 0; b < s->banks; b++) {
        status |= lpddr_bank_state(s->regs[(0x8000 + 8 * b) / 4]) << (4 * b);
    }
    return status;
}

static bool lpddr_ready(Psp2Lpddr *s)
{
    return s->banks == 2 && lpddr_status(s) == 0x11;
}

static uint64_t lpddr_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2Lpddr *s = opaque;
    if (addr == 0x8020) {
        return lpddr_status(s);
    }
    return s->regs[addr / 4];
}

static void lpddr_write(void *opaque, hwaddr addr, uint64_t value,
                        unsigned size)
{
    Psp2Lpddr *s = opaque;
    if (addr == 0x8020) {
        return; /* status is produced by the bank commands */
    }
    s->regs[addr / 4] = value;
    if (addr >= 0x8000 && addr < 0x8000 + 8 * s->banks && !(addr & 7)) {
        if (value != 0 && value != 1 && value != 4 && value != 5) {
            qemu_log_mask(LOG_UNIMP,
                          "psp2.lpddr: unsupported command %" PRIx64
                          " at %" HWADDR_PRIx "\n", value, addr);
        }
        /* The host RAM needs no training delay. Make command completion
         * independent of host scheduling; do not advance guest time here. */
        if (s->gates_ram) {
            memory_region_set_enabled(&s->ram, lpddr_ready(s));
        }
    }
}

static const MemoryRegionOps lpddr_ops = {
    .read = lpddr_read,
    .write = lpddr_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t lpddr_ch0_read(void *opaque, hwaddr addr, unsigned size)
{
    return lpddr_read(opaque, addr + 0x8000, size);
}

static void lpddr_ch0_write(void *opaque, hwaddr addr, uint64_t value,
                            unsigned size)
{
    lpddr_write(opaque, addr + 0x8000, value, size);
}

static const MemoryRegionOps lpddr_ch0_ops = {
    .read = lpddr_ch0_read,
    .write = lpddr_ch0_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void lpddr_reset(void *opaque)
{
    Psp2Lpddr *s = opaque;
    memset(s->regs, 0, sizeof(s->regs));
    if (s->gates_ram) {
        memory_region_set_enabled(&s->ram, false);
    }
}

static int lpddr_post_load(void *opaque, int version_id)
{
    Psp2Lpddr *s = opaque;
    if (s->gates_ram) {
        memory_region_set_enabled(&s->ram, lpddr_ready(s));
    }
    return 0;
}

static const VMStateDescription vmstate_lpddr = {
    .name = "psp2.lpddr-sub",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = lpddr_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Psp2Lpddr, 0x10000 / 4),
        VMSTATE_END_OF_LIST()
    },
};

void psp2_add_lpddr(MemoryRegion *sysmem, bool sub_memory)
{
    Psp2Lpddr *ch0 = g_new0(Psp2Lpddr, 1);
    Psp2Lpddr *s = g_new0(Psp2Lpddr, 1);

    s->banks = 2;
    if (sub_memory) {
        s->gates_ram = true;
        memory_region_init_ram(&s->ram, NULL, "psp2.lpddr-sub-ram", 512 * MiB,
                               &error_fatal);
        memory_region_add_subregion(sysmem, 0x80000000, &s->ram);
        memory_region_init_io(&s->iomem, NULL, &lpddr_ops, s,
                              "psp2.lpddr-sub", 0x10000);
        memory_region_add_subregion_overlap(sysmem, 0xe5880000, &s->iomem, 1);
    } else {
        /* Only the bank command block, as on CH0. */
        memory_region_init_io(&s->iomem, NULL, &lpddr_ch0_ops, s,
                              "psp2.lpddr-ch1", 0x40);
        memory_region_add_subregion_overlap(sysmem, 0xe5888000, &s->iomem, 1);
    }
    vmstate_register(NULL, 0, &vmstate_lpddr, s);
    qemu_register_reset(lpddr_reset, s);
    lpddr_reset(s);

    /*
     * CH0, the main DRAM interface (wiki Physical Memory: 0xE6000000).  Only
     * the bank command block is modeled; the rest of the block stays in the
     * unimplemented region (reads zero, writes dropped), which ScePamgr's
     * performance counters depend on: retaining its writes there hangs its
     * start.
     */
    ch0->banks = 4;
    memory_region_init_io(&ch0->iomem, NULL, &lpddr_ch0_ops, ch0,
                          "psp2.lpddr-ch0", 0x40);
    memory_region_add_subregion_overlap(sysmem, 0xe6008000, &ch0->iomem, 1);
    vmstate_register(NULL, 1, &vmstate_lpddr, ch0);
    qemu_register_reset(lpddr_reset, ch0);
    lpddr_reset(ch0);
}
