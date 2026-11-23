/*
 * IVC2, the image-recognition VLIW coprocessor on each Venezia MPE.
 *
 * The encodings and the semantics follow Red Hat's SID simulator,
 * sid/component/cgen-cpu/mep/
 * ivc2-cop.cxx, Copyright (C) 2009 Red Hat, which is GPL.  That is why this
 * file is GPL while mep-core.c next to it stays MIT: the core contains no SID
 * code and only calls mep_ivc2_slot().
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <stdio.h>
#include <string.h>

#include "mep-core.h"

#define GR(num)         (cpu->gpr.r[(num)])
#define GRN(regname)    (cpu->gpr.regname)
#define CRN(regname)    (cpu->control.regname)
#define CP(num)         (cpu->cp[(num) & 31])
#define CCR(num)        (cpu->ccr[(num) & 31])

#define GetBits(x, off, len)    (((x) >> (off)) & ((1u << (len)) - 1))
#define SignExt(value, from, to) \
    ((uint32_t)((value) | (((value) & (1u << ((from) - 1))) \
                           ? ((((1u << ((to) - (from))) - 1)) << (from)) : 0u)))

#define LOG(...)        fprintf(stderr, __VA_ARGS__)

/*
 * Coprocessor control registers, by the numbering in ivc2-cop.cxx.  A0 and A1
 * are the two accumulator banks, eight 64-bit lanes each.
 */
#define IVC2_CSAR0      0
#define IVC2_CC         1
#define IVC2_COFR0      4
#define IVC2_COFR1      5
#define IVC2_COFA0      6
#define IVC2_COFA1      7
#define IVC2_CSAR1      15
#define IVC2_ACC0_0     16
#define IVC2_ACC1_0     24

#define A0r(i)          ((int64_t)CCR(IVC2_ACC0_0 + (i)))
#define A0w(i, v)       (CCR(IVC2_ACC0_0 + (i)) = (uint64_t)(v))
#define A1r(i)          ((int64_t)CCR(IVC2_ACC1_0 + (i)))
#define A1w(i, v)       (CCR(IVC2_ACC1_0 + (i)) = (uint64_t)(v))

/*
 * SID's unpack()/pack() templates, one pair per lane width.  Lane 0 is the
 * least significant, which is what `val >> (i * width)` gives.
 */
#define IVC2_LANES(name, type, n, bits)                                     \
    static inline void unpack_##name(uint64_t val, type out[n])             \
    {                                                                       \
        for (int i = 0; i < (n); i++) {                                     \
            out[i] = (type)(val >> (i * (bits)));                           \
        }                                                                   \
    }                                                                       \
    static inline uint64_t pack_##name(const type in[n])                    \
    {                                                                       \
        uint64_t rv = 0;                                                    \
        for (int i = 0; i < (n); i++) {                                     \
            rv |= ((uint64_t)in[i] & (((uint64_t)1 << (bits)) - 1))          \
                  << (i * (bits));                                          \
        }                                                                   \
        return rv;                                                          \
    }

IVC2_LANES(qi,  int8_t,   8,  8)    /* V8QI  */
IVC2_LANES(uqi, uint8_t,  8,  8)    /* V8UQI */
IVC2_LANES(hi,  int16_t,  4, 16)    /* V4HI  */
IVC2_LANES(uhi, uint16_t, 4, 16)    /* V4UHI */
IVC2_LANES(si,  int32_t,  2, 32)    /* V2SI  */
IVC2_LANES(usi, uint32_t, 2, 32)    /* V2USI */

typedef void MepSlotFn(MepCpu *cpu, uint32_t insn);

typedef struct MepSlotInsn {
    MepSlot slot;
    uint32_t mask;
    uint32_t match;
    MepSlotFn *execute;
    const char *name;
} MepSlotInsn;

#define MEP_INSN(name) static void i_##name(MepCpu *cpu, uint32_t insn)

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wunused-variable"
#include "mep-ivc2.h"
#pragma GCC diagnostic pop

bool mep_ivc2_slot(MepCpu *cpu, MepSlot slot, uint32_t insn)
{
    /*
     * An empty slot is all zeros, which is how the assembler pads a bundle that
     * has nothing for the coprocessor to do.
     */
    if (insn == 0) {
        return true;
    }

    for (unsigned i = 0; i < sizeof(mep_ivc2_table) / sizeof(*mep_ivc2_table); i++) {
        const MepSlotInsn *e = &mep_ivc2_table[i];
        if (e->slot == slot && (e->mask & insn) == e->match) {
            if (cpu->trace) {
                LOG("mep:           %-14s slot %d  %08x\n", e->name, slot, insn);
            }
            e->execute(cpu, insn);
            return true;
        }
    }
    return false;
}
