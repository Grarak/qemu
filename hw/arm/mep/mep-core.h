/*
 * Toshiba MeP-c5 interpreter - the core of the PS Vita's Cmep ("F00D") security
 * processor.  Deliberately free of QEMU headers so the same core can be driven
 * by hw/arm/psp2-cmep.c and by the standalone test harness in this directory.
 *
 * The instruction table started as mepulator's (MIT, Copyright (c) 2018 Ilya
 * Zhuravlev, see LICENSE.mepulator); its encodings agree with SID's core
 * decoder.
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef PSP2_MEP_CORE_H
#define PSP2_MEP_CORE_H

#include <stdint.h>
#include <stdbool.h>

typedef union {
    uint32_t r[16];
    struct {
        uint32_t r0, r1, r2, r3, r4, r5, r6, r7;
        uint32_t r8, r9, r10, r11, r12, tp, gp, sp;
    };
} MepGpr;

/* Control register file, in $0..$31 numbering (ldc/stc index it directly). */
typedef union {
    uint32_t r[32];
    struct {
        uint32_t pc, lp, sar, cr3, rpb, rpe, rpc, hi;
        uint32_t lo, cr9, cr10, cr11, mb0, me0, mb1, me1;
        uint32_t psw, id, tmp, epc, exc, cfg, cr22, npc;
        uint32_t dbg, depc, opt, rcfg, ccfg, cr29, cr30, cr31;
    };
} MepControl;

/* PSW */
#define MEP_PSW_IEC     (1u << 0)   /* interrupt enable, current */
#define MEP_PSW_IEP     (1u << 1)   /* interrupt enable, previous */
#define MEP_PSW_UMC     (1u << 2)   /* user mode, current */
#define MEP_PSW_UMP     (1u << 3)   /* user mode, previous */
#define MEP_PSW_HALT    (1u << 11)
#define MEP_PSW_OM      (1u << 12)  /* operating mode: 1 = VLIW */

/* OPT advertises which VLIW word sizes the core has. */
#define MEP_OPT_COP     (1u << 4)   /* a coprocessor is fitted */
#define MEP_OPT_VLIW32  (1u << 5)
#define MEP_OPT_VLIW64  (1u << 6)

/*
 * EXC cause bits.  They follow the vector order: secure_kernel's SWI handler at
 * 0x80037a clears bit 4 (`mov $12,-17; and $0,$12; stc $0,$exc`), and SWI is the
 * fourth vector after RI, ZDIV and BRK, so those are bits 1, 2 and 3.
 */
#define MEP_EXC_RESERVED_INSN       1
#define MEP_EXC_DIVIDE_BY_ZERO      2
#define MEP_EXC_BREAK               3
#define MEP_EXC_SWI                 4   /* .. 7, one per swi level */

/*
 * Vector layout, from the offset the core was reset at:
 *   0x00 reset, 0x04 NMI, 0x08 RI, 0x0c ZDIV, 0x10 BRK, 0x14 SWI, 0x18 DBG,
 *   0x1c DSP, 0x20 COP, then 32 interrupt vectors from 0x30.
 * CFG.EVM/IVM can move these on real hardware; every image we run keeps them at
 * the base it was loaded at, so the base is state, set at reset.
 */
#define MEP_VEC_RESET   0x00
#define MEP_VEC_NMI     0x04
#define MEP_VEC_RI      0x08
#define MEP_VEC_ZDIV    0x0c
#define MEP_VEC_BRK     0x10
#define MEP_VEC_SWI     0x14
#define MEP_VEC_DBG     0x18
#define MEP_VEC_DSP     0x1c
#define MEP_VEC_COP     0x20
#define MEP_VEC_IRQ     0x30

typedef enum {
    MEP_RESET,      /* held in reset, not fetching */
    MEP_RUNNING,
    MEP_SLEEPING,   /* woken by an interrupt */
    MEP_HALTED,     /* woken by reset only */
} MepState;

/* Control bus (ldcb/stcb) registers: the on-core interrupt controller. */
#define MEP_CBUS_IVR    0
#define MEP_CBUS_ISR    1
#define MEP_CBUS_IER    2
#define MEP_CBUS_IET    3
#define MEP_CBUS_ILR0   4
#define MEP_CBUS_ILR1   5
#define MEP_CBUS_ILR2   6
#define MEP_CBUS_ILR3   7
#define MEP_CBUS_NREG   8

typedef struct MepCpu MepCpu;

/* Everything the core needs from its host. */
typedef struct MepOps {
    /* Data and instruction fetch.  size is 1, 2, 4 or 8. */
    uint64_t (*read)(void *opaque, uint32_t addr, unsigned size);
    void (*write)(void *opaque, uint32_t addr, unsigned size, uint64_t value);
    /* Optional: called on ldcb/stcb outside MEP_CBUS_NREG. */
    uint32_t (*cbus_read)(void *opaque, uint16_t line);
    void (*cbus_write)(void *opaque, uint16_t line, uint32_t value);
    /* Optional: called when the core halts or hits an undecodable word. */
    void (*stopped)(void *opaque, const char *why);
} MepOps;

/*
 * How one fetched word is split, following SID's decode_bundling()
 * (sid/component/cgen-cpu/mep/mep.h).  In core mode a word is 16 or 32 bits, or
 * a 32-bit standalone coprocessor instruction; in VLIW64 mode every bundle is 8
 * bytes and holds a core instruction plus up to two coprocessor slots.
 */
typedef enum {
    MEP_BUNDLE_CORE16,
    MEP_BUNDLE_CORE32,
    MEP_BUNDLE_COP32,           /* the C3 slot, standalone */
    MEP_BUNDLE_IVC2_V1,         /* [core16][p0s 16][p1 32] */
    MEP_BUNDLE_IVC2_V2,         /* [core32][----][p1 32]   */
    MEP_BUNDLE_IVC2_V3,         /* [p0 48][p1 32], no core */
} MepBundle;

/* Which coprocessor slot an instruction word came from. */
typedef enum {
    MEP_SLOT_C3,                /* 32-bit standalone, core mode */
    MEP_SLOT_P0S,               /* 16-bit slot */
    MEP_SLOT_P0,                /* 48-bit slot */
    MEP_SLOT_P1,                /* 64-bit slot */
} MepSlot;

struct MepCpu {
    MepGpr gpr;
    MepControl control;
    uint64_t cp[32];        /* $c0..$c31, the coprocessor data bus registers */
    /*
     * IVC2 coprocessor control registers: 0 CSAR0, 1 CC, 4 COFR0, 5 COFR1,
     * 6 COFA0, 7 COFA1, 15 CSAR1, 16..23 ACC0 lanes, 24..31 ACC1 lanes.
     */
    uint64_t ccr[32];
    /*
     * IVC2 writes queued until the bundle retires, as SID does it: every slot
     * reads the registers as they were before the bundle.
     */
    uint64_t cp_w[32];
    uint64_t ccr_w[32];
    uint32_t cp_queue, ccr_queue;
    MepSlot ivc2_slot;      /* the slot executing, which some saturations depend on */
    uint32_t cp_flag;       /* condition bits tested by bcpeq and friends */

    uint32_t cbus[MEP_CBUS_NREG];
    uint32_t vector_base;   /* where the vector table sits, set at reset */
    /*
     * Optional: where interrupt vectors sit while CFG bit 4 is set, 0 for none.
     * The VIP firmware sets that bit and writes its interrupt vectors only to
     * local RAM at 0x200030 + 4n; the exception
     * vectors stay at vector_base. Inferred from that firmware, not documented.
     */
    uint32_t irq_vector_ram;
    uint32_t reset_pc;

    unsigned id;            /* which core this is, for the trace */
    uint32_t insn_pc;       /* address of the instruction being executed */
    /* The last 64 bundles, bit 0 set in VLIW mode, printed when the core halts. */
    uint32_t history[64];
    uint32_t history_pos;
    MepState state;
    int rpb_in;             /* instructions left in a repeat/erepeat block */
    /*
     * Sources raised from outside the execution thread.  mep_raise_irq() ors
     * into this atomically and mep_step() folds it into ISR, so no lock is
     * needed around the interpreter itself.
     */
    uint32_t irq_raise;
    /*
     * Level-sensitive sources a device holds asserted, changed atomically with
     * mep_set_irq_level(). mep_step() ors them into ISR on every step, so a
     * source the firmware clears in ISR comes straight back while its line is
     * still asserted, as a level-triggered input does.
     */
    uint32_t irq_level;

    const MepOps *ops;
    void *opaque;
    /*
     * Optional direct RAM window: fetches and loads and stores that lie wholly
     * in [ram_base, ram_base + ram_size) use ram_host, little-endian, instead of
     * ops->read and ops->write. The device sets it only over plain RAM, with no
     * side effects on access, and only when it does not watch accesses itself.
     */
    uint8_t *ram_host;
    uint32_t ram_base, ram_size;

    uint64_t icount;
    bool trace;
    /* Migration shadow of `state`, an enum: filled before saving, applied after loading. */
    int32_t mig_state;
};

/*
 * One coprocessor slot, in mep-ivc2.c.  That file is GPL (its bodies come from
 * Red Hat's SID simulator); this header and mep-core.c stay MIT and only call
 * into it.  Returns false if the slot word does not decode.
 */
bool mep_ivc2_slot(MepCpu *cpu, MepSlot slot, uint32_t insn);
/* Lands the slots' queued register writes once the bundle has run. */
void mep_ivc2_commit(MepCpu *cpu);

void mep_reset(MepCpu *cpu, uint32_t vector_base);
void mep_step(MepCpu *cpu);
/*
 * Up to max mep_step()s in one call, stopping after the first that leaves the
 * core not running. Returns how many left it running.
 */
unsigned mep_run(MepCpu *cpu, unsigned max);
void mep_raise_irq(MepCpu *cpu, uint32_t num);
void mep_clear_irq(MepCpu *cpu, uint32_t num);
void mep_set_irq_level(MepCpu *cpu, uint32_t num, bool asserted);
void mep_dump_regs(MepCpu *cpu, void (*out)(void *, const char *), void *arg);
const char *mep_creg_name(unsigned n);

#endif
