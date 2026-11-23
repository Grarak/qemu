/*
 * IVC2, the image-recognition VLIW coprocessor on each Venezia MPE.
 *
 * The encodings and the per-instruction bodies are generated from the decoders
 * of Red Hat's SID simulator by gen-ivc2.py into mep-ivc2.h.  The ivc2_* helpers
 * they call are in mep-ivc2-cop.c.inc, ported from SID too,
 * sid/component/cgen-cpu/mep/ivc2-cop.cxx, Copyright (C) 2009 Red Hat, which
 * is GPL.  That is why this file is GPL while mep-core.c next to it stays MIT:
 * the core contains no SID code and only calls mep_ivc2_slot() and
 * mep_ivc2_commit().
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mep-core.h"

#define GR(num)         (cpu->gpr.r[(num)])

#define LOG(...)        fprintf(stderr, __VA_ARGS__)

/* SID's CGEN modes. */
typedef int8_t QI;
typedef uint8_t UQI;
typedef int16_t HI;
typedef uint16_t UHI;
typedef int32_t SI;
typedef uint32_t USI;
typedef int64_t DI;
typedef uint64_t UDI;

/*
 * Register access as SID has it (mep.h h_cr64_queue_set / h_ccr_queue_set):
 * reads see the registers as they were before the bundle, writes are queued
 * and land together when the bundle retires, the last one winning.  The
 * control registers, the accumulator lanes included, are 32 bits wide.
 */
static inline DI cr(MepCpu *cpu, unsigned n)
{
    return (DI)cpu->cp[n & 31];
}

static inline void cw(MepCpu *cpu, unsigned n, DI v)
{
    cpu->cp_w[n & 31] = (uint64_t)v;
    cpu->cp_queue |= 1u << (n & 31);
}

static inline SI ccr(MepCpu *cpu, unsigned n)
{
    return (SI)(uint32_t)cpu->ccr[n & 31];
}

static inline void ccw(MepCpu *cpu, unsigned n, SI v)
{
    cpu->ccr_w[n & 31] = (uint32_t)v;
    cpu->ccr_queue |= 1u << (n & 31);
}

#define cr(x)           cr(cpu, (x))
#define cw(x, v)        cw(cpu, (x), (v))
#define ccr(x)          ccr(cpu, (x))
#define ccw(x, v)       ccw(cpu, (x), (v))

void mep_ivc2_commit(MepCpu *cpu)
{
    while (cpu->cp_queue) {
        unsigned n = __builtin_ctz(cpu->cp_queue);
        cpu->cp[n] = cpu->cp_w[n];
        cpu->cp_queue &= cpu->cp_queue - 1;
    }
    while (cpu->ccr_queue) {
        unsigned n = __builtin_ctz(cpu->ccr_queue);
        cpu->ccr[n] = cpu->ccr_w[n];
        cpu->ccr_queue &= cpu->ccr_queue - 1;
    }
}

/*
 * SID's unpack()/pack() templates, one pair per lane type and chosen by the
 * array's type as the C++ overloads were.  Lane 0 is the least significant.
 */
#define IVC2_LANES(T)                                                       \
    static inline void unpack_##T(DI val, T *ptr)                           \
    {                                                                       \
        for (unsigned i = 0; i < sizeof(DI) / sizeof(T); i++) {             \
            ptr[i] = (T)(val >> (i * sizeof(T) * 8));                       \
        }                                                                   \
    }                                                                       \
    static inline DI pack_##T(const T *ptr)                                 \
    {                                                                       \
        DI rv = 0;                                                          \
        for (unsigned i = 0; i < sizeof(DI) / sizeof(T); i++) {             \
            rv |= (DI)((UDI)(ptr[i] & ((1LL << (sizeof(T) * 8)) - 1))      \
                       << (i * sizeof(T) * 8));                             \
        }                                                                   \
        return rv;                                                          \
    }

IVC2_LANES(QI)
IVC2_LANES(UQI)
IVC2_LANES(HI)
IVC2_LANES(UHI)
IVC2_LANES(SI)
IVC2_LANES(USI)

#define unpack(v, p) _Generic((p), QI *: unpack_QI, UQI *: unpack_UQI,      \
                              HI *: unpack_HI, UHI *: unpack_UHI,           \
                              SI *: unpack_SI, USI *: unpack_USI)((v), (p))
#define pack(p) _Generic((p), QI *: pack_QI, UQI *: pack_UQI,               \
                         HI *: pack_HI, UHI *: pack_UHI,                    \
                         SI *: pack_SI, USI *: pack_USI)(p)

/* SID's leading_zeros()/leading_ones() templates. */
static int ivc2_leading(DI v, int bits, int ones)
{
    for (int b = bits - 1; b >= 0; b--) {
        if (((v >> b) & 1) != ones) {
            return bits - 1 - b;
        }
    }
    return bits;
}

#define leading_zeros(v)    ivc2_leading((v), sizeof(v) * 8, 0)
#define leading_ones(v)     ivc2_leading((v), sizeof(v) * 8, 1)

/* Coprocessor control registers, by the numbering in ivc2-cop.cxx. */
#define IVC2_CSAR0      0
#define IVC2_CC         1
#define IVC2_COFR0      4
#define IVC2_COFR1      5
#define IVC2_COFA0      6
#define IVC2_COFA1      7
#define IVC2_CSAR1      15
#define IVC2_ACC0_0     16
#define IVC2_ACC1_0     24

#define A1r(i)          ccr(IVC2_ACC1_0 + (i))
#define A1w(i, d)       ccw(IVC2_ACC1_0 + (i), (d))
#define A0r(i)          ccr(IVC2_ACC0_0 + (i))
#define A0w(i, d)       ccw(IVC2_ACC0_0 + (i), (d))

/* SID's ivc2_slot: saturating shifts report to COFR0 from P0/P0S, else COFR1. */
#define ivc2_slot       (cpu->ivc2_slot)
#define IVC2_C3         MEP_SLOT_C3
#define IVC2_P0S        MEP_SLOT_P0S
#define IVC2_P0         MEP_SLOT_P0
#define IVC2_P1         MEP_SLOT_P1

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wtype-limits"
#include "mep-ivc2-cop.c.inc"
#undef ivc2_slot

typedef void MepSlotFn(MepCpu *cpu, uint32_t insn, uint32_t pc);

typedef struct MepSlotInsn {
    MepSlot slot;
    uint32_t mask;
    uint32_t match;
    MepSlotFn *execute;
    const char *name;
} MepSlotInsn;

/* A field of the slot word, numbered from its most significant bit. */
#define field(insn, start, len) \
    (((insn) >> (32 - (start) - (len))) & ((1u << (len)) - 1))
#define sfield(insn, start, len) \
    ((int32_t)((insn) << (start)) >> (32 - (len)))

#include "mep-ivc2.h"
#pragma GCC diagnostic pop

/*
 * Four P0/P1 instructions the Vita's IVC2 has and SID does not decode:
 * 0010 10kk 10100 qqqqq ppppp ooooo 0000, the gap between cpxor3 (0x27) and
 * cppacku.b (0x2c).  Each is paired with control register 8 + k, which the
 * code loads just before.  Worked out from the image:
 * byte i of the result is byte (ccr >> 4 * i) & 15 of the sixteen bytes of
 * crpp (0-7) and crqp (8-15).  vnzimg's Q24 multiply at 0x878778 needs
 * exactly this with 0x6543edcb, to take bytes 3-6 of each 64-bit product.
 */
static void vita_cpbperm(MepCpu *cpu, uint32_t insn, uint32_t pc)
{
    uint32_t sel = (uint32_t)ccr(8 + field(insn, 6, 2));
    uint64_t lo = (uint64_t)cr(field(insn, 18, 5));
    uint64_t hi = (uint64_t)cr(field(insn, 13, 5));
    uint64_t out = 0;

    for (int i = 0; i < 8; i++) {
        unsigned b = (sel >> (4 * i)) & 15;
        uint64_t v = b < 8 ? lo >> (8 * b) : hi >> (8 * (b - 8));
        out |= (v & 0xff) << (8 * i);
    }
    cw(field(insn, 23, 5), (DI)out);
}

static const MepSlotInsn mep_ivc2_vita[] = {
    { MEP_SLOT_P0, 0xfcf8000f, 0x28a00000, vita_cpbperm, "cpbperm (vita)" },
    { MEP_SLOT_P1, 0xfcf8000f, 0x28a00000, vita_cpbperm, "cpbperm (vita)" },
};

static const MepSlotInsn *ivc2_lookup(MepSlot slot, uint32_t insn)
{
    for (unsigned i = 0; i < sizeof(mep_ivc2_table) / sizeof(*mep_ivc2_table); i++) {
        const MepSlotInsn *e = &mep_ivc2_table[i];
        if (e->slot == slot && (e->mask & insn) == e->match) {
            return e;
        }
    }
    for (unsigned i = 0; i < sizeof(mep_ivc2_vita) / sizeof(*mep_ivc2_vita); i++) {
        const MepSlotInsn *e = &mep_ivc2_vita[i];
        if (e->slot == slot && (e->mask & insn) == e->match) {
            return e;
        }
    }
    return NULL;
}

/*
 * The table search is linear over ~700 entries and cost two thirds of the
 * Venezia thread, so remember the answer per slot word.  Only the Venezia
 * thread decodes, one core at a time.
 */
#define IVC2_CACHE_BITS 14

static struct {
    uint32_t insn;
    uint32_t slot;
    const MepSlotInsn *e;
} ivc2_cache[1u << IVC2_CACHE_BITS];

bool mep_ivc2_slot(MepCpu *cpu, MepSlot slot, uint32_t insn)
{
    /*
     * An empty slot is all zeros, which is how the assembler pads a bundle that
     * has nothing for the coprocessor to do.
     */
    if (insn == 0) {
        return true;
    }
    /*
     * The core fetches a standalone C3 word as two halfwords, first one low;
     * SID's decoders and the generated table number from the first one's top bit.
     */
    if (slot == MEP_SLOT_C3) {
        insn = (insn << 16) | (insn >> 16);
    }

    {
        uint32_t h = (insn ^ (insn >> 15) ^ ((uint32_t)slot << 11)) * 0x9e3779b1u;
        unsigned idx = h >> (32 - IVC2_CACHE_BITS);
        const MepSlotInsn *e;

        if (ivc2_cache[idx].e && ivc2_cache[idx].insn == insn &&
            ivc2_cache[idx].slot == (uint32_t)slot) {
            e = ivc2_cache[idx].e;
        } else {
            e = ivc2_lookup(slot, insn);
            if (!e) {
                return false;
            }
            ivc2_cache[idx].insn = insn;
            ivc2_cache[idx].slot = slot;
            ivc2_cache[idx].e = e;
        }
        if (cpu->trace) {
            LOG("mep:           %-14s slot %d  %08x\n", e->name, slot, insn);
        }
        cpu->ivc2_slot = slot;
        e->execute(cpu, insn, cpu->insn_pc);
        return true;
    }
}
