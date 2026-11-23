/*
 * Interrupts must not discard a pending repeat loop-back (MeP SID model), and
 * the INTC must take a source only above the IVR mask level.
 */
#include <assert.h>
#include <stdio.h>
#include "mep-core.h"

static uint64_t read_nop(void *opaque, uint32_t addr, unsigned size)
{
    return 0; /* mov r0,r0 */
}

static const MepOps ops = { .read = read_nop };

static void check(bool software)
{
    MepCpu cpu = { .ops = &ops };
    mep_reset(&cpu, 0);
    cpu.state = MEP_RUNNING;
    cpu.control.pc = 0x104;
    cpu.control.rpb = 0x100;
    cpu.control.rpe = 0x105; /* endless repeat, penultimate PC 104 */
    cpu.control.psw = 0x11;
    cpu.cbus[MEP_CBUS_IER] = 1;
    cpu.cbus[MEP_CBUS_ILR0] = 1;
    mep_step(&cpu);
    assert(cpu.control.pc == 0x106 && cpu.rpb_in == 1);
    if (software) {
        cpu.control.exc |= 0x10;
    } else {
        mep_raise_irq(&cpu, 0);
    }
    mep_step(&cpu);
    assert(cpu.control.pc == 0x100);
    assert(cpu.control.psw & 1); /* deferred, not discarded */
    mep_step(&cpu);
    assert(cpu.control.epc == 0x100);
    assert(!(cpu.control.psw & 1));
}

/*
 * secure_kernel's shared IRQ dispatcher: mask 6, sources 9 and 10 at level 7,
 * source 8 at 15.  Inside a level-7 handler it raises the mask to the taken level
 * and enables interrupts; another level-7 source must wait, source 8 must not.
 */
static void check_levels(void)
{
    MepCpu cpu = { .ops = &ops };
    mep_reset(&cpu, 0);
    cpu.control.pc = 0x1000;
    cpu.control.psw = 0x1;
    cpu.cbus[MEP_CBUS_IER] = 0x700;
    cpu.cbus[MEP_CBUS_ILR1] = 0x777f;
    cpu.cbus[MEP_CBUS_IVR] = 0x600;
    mep_raise_irq(&cpu, 9);
    mep_step(&cpu);
    assert(cpu.control.epc == 0x1000 && (cpu.cbus[MEP_CBUS_IVR] & 0xf0f8) == 0x7048);
    cpu.cbus[MEP_CBUS_IVR] = (cpu.cbus[MEP_CBUS_IVR] & 0xf000) >> 4;
    cpu.control.pc = 0x2000;
    cpu.control.psw |= 1;
    mep_raise_irq(&cpu, 10);
    mep_step(&cpu);
    assert(cpu.control.pc == 0x2002); /* same level: not taken */
    mep_raise_irq(&cpu, 8);
    mep_step(&cpu);
    assert(cpu.control.epc == 0x2002 && (cpu.cbus[MEP_CBUS_IVR] & 0xf0f8) == 0xf040);
    cpu.cbus[MEP_CBUS_IVR] = 0x600;
    cpu.control.pc = 0x3000;
    cpu.control.psw |= 1;
    mep_step(&cpu);
    assert(cpu.control.epc == 0x3000 && (cpu.cbus[MEP_CBUS_IVR] & 0xf8) == 0x50);
}

int main(void)
{
    check(false);
    check(true);
    puts("repeat-tail IRQ and SWI deferral: PASS");
    check_levels();
    puts("INTC level mask: PASS");
    return 0;
}
