/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita per-CPU VFP/NEON exception capture block.
 *
 * SceExcpMgr maps four 0x1000-byte banks at 0xE3320000 and stores the
 * corresponding bank in each CPU's vector page.  The interrupt entry/exit
 * assembly context-switches +0x000 and acknowledges +0x100; +0x004 and the
 * 0x200-byte window at +0x200 describe a latched VFP exception.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "psp2.h"

#define TYPE_PSP2_VFPINT "psp2-vfpint"
OBJECT_DECLARE_SIMPLE_TYPE(Psp2VfpIntState, PSP2_VFPINT)

#define PSP2_VFPINT_BASE       0xE3320000
#define PSP2_VFPINT_BANK_SIZE  0x1000
#define PSP2_VFPINT_SIZE       (PSP2_NCPUS * PSP2_VFPINT_BANK_SIZE)
#define PSP2_IRQ_VFPINT0       36

typedef struct Psp2VfpIntCpu {
    uint32_t ctrl;
    uint32_t isr1st;
    uint32_t status;
    uint8_t capture[0x200];
    qemu_irq irq;
} Psp2VfpIntCpu;

struct Psp2VfpIntState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    Psp2VfpIntCpu cpu[PSP2_NCPUS];
};

static uint64_t psp2_vfpint_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2VfpIntState *s = opaque;
    Psp2VfpIntCpu *cpu = &s->cpu[(addr / PSP2_VFPINT_BANK_SIZE) % PSP2_NCPUS];
    hwaddr offset = addr % PSP2_VFPINT_BANK_SIZE;

    switch (offset) {
    case 0x000:
        return cpu->ctrl;
    case 0x004:
        return cpu->isr1st;
    case 0x100:
        return cpu->status;
    default:
        if (offset >= 0x200 && offset < 0x400) {
            return ldl_le_p(&cpu->capture[offset - 0x200]);
        }
        return 0;
    }
}

static void psp2_vfpint_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    Psp2VfpIntState *s = opaque;
    Psp2VfpIntCpu *cpu = &s->cpu[(addr / PSP2_VFPINT_BANK_SIZE) % PSP2_NCPUS];
    hwaddr offset = addr % PSP2_VFPINT_BANK_SIZE;

    switch (offset) {
    case 0x000:
        cpu->ctrl = value;
        break;
    case 0x100:
        if (value & 1) {
            cpu->isr1st = 0;
            cpu->status = 0;
            qemu_set_irq(cpu->irq, 0);
        }
        break;
    default:
        if (offset >= 0x200 && offset < 0x400) {
            stl_le_p(&cpu->capture[offset - 0x200], value);
        }
        break;
    }
}

static const MemoryRegionOps psp2_vfpint_ops = {
    .read = psp2_vfpint_read,
    .write = psp2_vfpint_write,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 8,
    },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void psp2_vfpint_reset(DeviceState *dev)
{
    Psp2VfpIntState *s = PSP2_VFPINT(dev);
    unsigned cpu;

    for (cpu = 0; cpu < PSP2_NCPUS; cpu++) {
        s->cpu[cpu].ctrl = 0;
        s->cpu[cpu].isr1st = 0;
        s->cpu[cpu].status = 0;
        memset(s->cpu[cpu].capture, 0, sizeof(s->cpu[cpu].capture));
        qemu_set_irq(s->cpu[cpu].irq, 0);
    }
}

static void psp2_vfpint_init(Object *obj)
{
    Psp2VfpIntState *s = PSP2_VFPINT(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    unsigned cpu;

    memory_region_init_io(&s->iomem, obj, &psp2_vfpint_ops, s,
                          TYPE_PSP2_VFPINT, PSP2_VFPINT_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    for (cpu = 0; cpu < PSP2_NCPUS; cpu++) {
        sysbus_init_irq(sbd, &s->cpu[cpu].irq);
    }
}

static const VMStateDescription vmstate_psp2_vfpint_cpu = {
    .name = TYPE_PSP2_VFPINT "/cpu",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctrl, Psp2VfpIntCpu),
        VMSTATE_UINT32(isr1st, Psp2VfpIntCpu),
        VMSTATE_UINT32(status, Psp2VfpIntCpu),
        VMSTATE_UINT8_ARRAY(capture, Psp2VfpIntCpu, 0x200),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_psp2_vfpint = {
    .name = TYPE_PSP2_VFPINT,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(cpu, Psp2VfpIntState, PSP2_NCPUS, 1,
                             vmstate_psp2_vfpint_cpu, Psp2VfpIntCpu),
        VMSTATE_END_OF_LIST()
    },
};

static void psp2_vfpint_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, psp2_vfpint_reset);
    dc->vmsd = &vmstate_psp2_vfpint;
    dc->desc = "PlayStation Vita VFP exception capture block";
}

static const TypeInfo psp2_vfpint_info = {
    .name = TYPE_PSP2_VFPINT,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Psp2VfpIntState),
    .instance_init = psp2_vfpint_init,
    .class_init = psp2_vfpint_class_init,
};

static void psp2_vfpint_register_types(void)
{
    type_register_static(&psp2_vfpint_info);
}

type_init(psp2_vfpint_register_types)

void psp2_add_vfpint(qemu_irq *pic)
{
    DeviceState *dev = qdev_new(TYPE_PSP2_VFPINT);
    unsigned cpu;

    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, PSP2_VFPINT_BASE);
    for (cpu = 0; cpu < PSP2_NCPUS; cpu++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), cpu,
                           PSP2_IRQ(pic, PSP2_IRQ_VFPINT0 + cpu));
    }
}
