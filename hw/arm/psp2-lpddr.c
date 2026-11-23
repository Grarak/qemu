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
 * Bank status nibbles are inferred from these paired observations. Timing
 * registers are retained, but electrical training and cycle timing are not
 * modeled. Unsupported commands do not produce a successful status.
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
} Psp2Lpddr;

static unsigned lpddr_bank_state(uint32_t command)
{
    switch (command) {
    case 1: return 1;
    case 5: return 4;
    default: return 0;
    }
}

static uint32_t lpddr_status(Psp2Lpddr *s)
{
    return lpddr_bank_state(s->regs[0x8000 / 4]) |
           (lpddr_bank_state(s->regs[0x8008 / 4]) << 4);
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
    if (addr == 0x8000 || addr == 0x8008) {
        if (value != 0 && value != 1 && value != 5) {
            qemu_log_mask(LOG_UNIMP,
                          "psp2.lpddr: unsupported command %" PRIx64
                          " at %" HWADDR_PRIx "\n", value, addr);
        }
        /* The host RAM needs no training delay. Make command completion
         * independent of host scheduling; do not advance guest time here. */
        memory_region_set_enabled(&s->ram, lpddr_status(s) == 0x11);
    }
}

static const MemoryRegionOps lpddr_ops = {
    .read = lpddr_read,
    .write = lpddr_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void lpddr_reset(void *opaque)
{
    Psp2Lpddr *s = opaque;
    memset(s->regs, 0, sizeof(s->regs));
    memory_region_set_enabled(&s->ram, false);
}

static int lpddr_post_load(void *opaque, int version_id)
{
    Psp2Lpddr *s = opaque;
    memory_region_set_enabled(&s->ram, lpddr_status(s) == 0x11);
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

void psp2_add_lpddr(MemoryRegion *sysmem)
{
    Psp2Lpddr *s = g_new0(Psp2Lpddr, 1);
    /* Separate performance RAM, not an alias of main DRAM. Physical Memory
     * documents LPDDR2SUB at 80000000..9fffffff; SKBL probes it at 40021918. */
    memory_region_init_ram(&s->ram, NULL, "psp2.lpddr-sub-ram", 512 * MiB,
                           &error_fatal);
    memory_region_add_subregion(sysmem, 0x80000000, &s->ram);
    memory_region_init_io(&s->iomem, NULL, &lpddr_ops, s,
                          "psp2.lpddr-sub", 0x10000);
    memory_region_add_subregion_overlap(sysmem, 0xe5880000, &s->iomem, 1);
    vmstate_register(NULL, 0, &vmstate_lpddr, s);
    qemu_register_reset(lpddr_reset, s);
    lpddr_reset(s);
}
