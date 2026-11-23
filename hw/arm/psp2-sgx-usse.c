/* Vita SGX microkernel USSE instruction execution. */
#include "qemu/osdep.h"
#include <math.h>
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "qemu/sockets.h"
#include "qemu/cutils.h"
#include "system/address-spaces.h"
#include "psp2-sgx-internal.h"
#include "psp2-sgx-shader.h"
#include "psp2-sgx-tex.h"

/* Contiguous bit field hi..lo of a 64-bit USSE instruction. */
#define F(i, hi, lo)    ((uint32_t)(((i) >> (lo)) & ((1ULL << ((hi) - (lo) + 1)) - 1)))

enum { B_R, B_O, B_PA, B_SA, B_IDX1, B_IDX2, B_INDEX, B_SP, B_IMM };

static bool sgx_put(Psp2Sgx *s, SgxThread *t, unsigned bank,
                    unsigned num, uint32_t v);
static int sgx_pred(SgxThread *t, unsigned v, bool ext);
static void sgx_end_phase(Psp2Sgx *s, SgxThread *t);

static const uint8_t dest_banks[2][4] = { { B_R, B_O, B_PA, B_IDX1 }, { B_SA, B_SP, B_INDEX, B_IDX2 } };
static const uint8_t src0_banks[2][2] = { { B_R, B_PA }, { B_O, B_SA } };
static const uint8_t src12_banks[2][4] = { { B_R, B_O, B_PA, B_SA }, { B_IDX1, B_SP, B_IMM, B_IDX2 } };
static const uint8_t indexed_banks[4] = { B_R, B_O, B_PA, B_SA };

/* Packed MTE updates retain fields absent from the presence mask. The internal
 * canonical layout is the captured 24-word full non-terminate state packet. */
static bool sgx_merge_mte(Psp2Sgx *s, const uint32_t *packet, unsigned count)
{
    static const uint8_t lengths[16] = { 1, 1, 1, 1, 1, 1, 3, 2,
                                        6, 1, 1, 1, 1, 0, 1, 1 };
    uint32_t mask = packet[0], merged[24] = { 0 };
    unsigned source = 1, dest = 1, required = 1;
    if (!mask || (mask & ~0xdfffu)) {
        return false;
    }
    for (unsigned bit = 0; bit < 16; bit++) {
        if (mask & (1u << bit)) {
            required += lengths[bit];
        }
    }
    if (count != ROUND_UP(required, 4)) {
        return false;
    }
    if (s->ta_state_count == 24 && !(s->ta_state[0] & ~0xdfffu)) {
        memcpy(merged, s->ta_state, sizeof(merged));
    }
    for (unsigned bit = 0; bit < 16; bit++) {
        if (mask & (1u << bit)) {
            memcpy(merged + dest, packet + source, lengths[bit] * sizeof(uint32_t));
            source += lengths[bit];
        }
        dest += lengths[bit];
    }
    merged[0] |= mask;
    memcpy(s->ta_state, merged, sizeof(merged));
    s->ta_state_count = 24;
    return true;
}

static bool sgx_stop(Psp2Sgx *s, SgxThread *t, const char *why, uint64_t insn)
{
    SgxExec *e = sgx_exec(s);

    qemu_log_mask(LOG_UNIMP, "psp2.sgx: thread %u stopped at %u:0x%05x (%016" PRIx64 "): %s\n",
                  t->id, t->cbase, t->pc - 1, insn, why);
    e->usse_stops++;
    snprintf(e->usse_stop_why, sizeof(e->usse_stop_why), "%s (%016" PRIx64 ")", why, insn);
    sgx_thread_end(s, t);
    sgx_service_end(s, t);
    if (e->ta_executing) {
        s->ta_failed = true;
    }
    return false;
}

static bool sgx_get(Psp2Sgx *s, SgxThread *t, unsigned bank, unsigned num, uint32_t *v)
{
    unsigned n;

    switch (bank) {
    case B_R:
        /*
         * r124..r127 alias FPINTERNAL i0..i3, and a word access reaches lane x: Sony
         * lists InitialSetup's 50c10008efc03880 as "or.u32 i2.x, sa113.x, 0x0".
         */
        if (num >= 124) {
            if (num > 127) {
                return false;
            }
            *v = t->fpi[(num - 124) * 4];
            return true;
        }
        *v = t->r[num];
        return true;
    case B_O:
        *v = t->o[num & 127];
        return true;
    case B_PA:
        *v = sgx_thread_pa(s, t)[num & 127];
        return true;
    case B_SA:
        *v = sgx_thread_sa(s, t)[num & 127];
        return true;
    case B_SP: {
        /* SGX543's special constant bank.  The generated shaders seen during
         * boot use its exact powers-of-two entries. */
        float value;

        if (num & 0x40) {
            /* This bit selects the global registers;
             * of those only SLOTNUMBER is modelled (sgx_dm_slot_update). */
            const SgxExec *e = sgx_exec(s);

            if ((num & 0x3f) == SGX_USE_GLOBAL_SLOTNUMBER && t >= e->thread &&
                t < e->thread + SGX_MAX_THREADS) {
                *v = t - e->thread;
                return true;
            }
            return false;
        }
        if (num <= 2 || (num >= 48 && num <= 51)) {
            value = 0.0f;
        } else if (num == 3 || (num >= 52 && num <= 55)) {
            value = 1.0f;
        } else if (num >= 4 && num <= 13) {
            value = ldexpf(1.0f, num - 3);
        } else if (num >= 14 && num <= 27) {
            value = ldexpf(1.0f, 13 - num);
        } else {
            return false;
        }
        memcpy(v, &value, sizeof(value));
        return true;
    }
    case B_IMM:
        *v = num;
        return true;
    case B_IDX1:
    case B_IDX2:
        /* Assumed VEC34 split: the bank in the top two bits, a 5-bit offset. */
        n = t->idx[bank == B_IDX1 ? 1 : 2] + (num & 0x1f);
        return n < SGX_NREG && sgx_get(s, t, indexed_banks[(num >> 5) & 3], n, v);
    case B_INDEX:
        *v = (num & 1) ? t->idx[1] : t->idx[2];
        return true;
    }
    return false;
}

/* Operand n's offset (destination, sources 0 to 2) in iteration k of a repeat. */
static int sgx_moe_offset(const SgxThread *t, unsigned n, unsigned k)
{
    if (!t->moe_set) {
        return k;
    }
    if (t->moe_useswiz & (1u << n)) {
        return ((uint8_t)t->moe_inc[n] >> (2 * k)) & 3;
    }
    return k * t->moe_inc[n];
}

static bool sgx_vector_once(Psp2Sgx *s, SgxThread *t, uint64_t insn, const uint8_t *offsets);

/*
 * A repeated VPCK (RCOUNT, 15..12, repeats less one) runs as that many
 * single packs, each with its destination (lo 27..21), source 1 (lo 13..8) and source 2
 * (lo 6..1) fields moved by the SMLSI's increment or swizzle for the iteration, in
 * the field's own units. The Settings vertex program's swizzled move counts its
 * offsets so (see vec_decode_move()). A game's final pass's pixel secondary task
 * packs three F16 vectors into bytes this way under DINC -2 and an S1 swizzle of
 * 0, 1, 3. The units of a byte destination's increment are inferred, not verified.
 */
static bool sgx_vector_repeat(Psp2Sgx *s, SgxThread *t, uint64_t insn)
{
    const uint32_t hi = insn >> 32, lo = insn;
    const unsigned repeats = F(hi, 15, 12) + 1;

    for (unsigned k = 0; k < repeats; k++) {
        const unsigned dest = (F(lo, 27, 21) + sgx_moe_offset(t, 0, k)) & 127;
        const unsigned src1 = (F(lo, 13, 8) + sgx_moe_offset(t, 2, k)) & 63;
        const unsigned src2 = (F(lo, 6, 1) + sgx_moe_offset(t, 3, k)) & 63;
        const uint32_t once_lo = (lo & ~(0x7fu << 21 | 0x3fu << 8 | 0x3fu << 1)) |
                                 dest << 21 | src1 << 8 | src2 << 1;
        const uint32_t once_hi = hi & ~(0xfu << 12);

        if (!sgx_vector_once(s, t, (uint64_t)once_hi << 32 | once_lo, NULL)) {
            return false;
        }
    }
    return true;
}

/*
 * A repeated VMOV (RCNT, hi 13..12) moves its source by source 1's SMLSI increment or
 * swizzle each iteration, the offsets vec_decode_move() takes: libpaf's vertex program
 * runs fa10000201010e01 then 3880252183080080, which Sony lists as moves from sa4, sa5
 * and sa2 into o4, o6 and o8 (the LiveArea's launch transition, base colour and UV).
 * The destination steps by one; another destination step is not modelled.
 */
static bool sgx_vector_move(Psp2Sgx *s, SgxThread *t, uint64_t insn)
{
    const unsigned repeats = F(insn >> 32, 13, 12) + 1;
    uint8_t offsets[SGX_VEC_OPS] = { 0 };

    for (unsigned k = 0; k < repeats; k++) {
        const int offset = sgx_moe_offset(t, 2, k);

        if (sgx_moe_offset(t, 0, k) != (int)k) {
            return sgx_stop(s, t, "repeated VMOV under an SMLSI destination step", insn);
        }
        if (offset < 0 || offset > 63) {
            return sgx_stop(s, t, "repeated VMOV under an SMLSI source step", insn);
        }
        offsets[k] = offset;
    }
    return sgx_vector_once(s, t, insn, offsets);
}

/* Vector instructions, decoded and evaluated by psp2-sgx-shader.c. */
static bool sgx_vector(Psp2Sgx *s, SgxThread *t, uint64_t insn)
{
    /* VPCK with a repeat count; other repeated vector forms fail in the decoder. */
    if ((insn >> 59) == 0x08 && F(insn >> 32, 15, 12) && F(insn >> 32, 11, 9) != 0) {
        return sgx_vector_repeat(s, t, insn);
    }
    if ((insn >> 59) == 0x07 && F(insn >> 32, 13, 12) && !F(insn >> 32, 15, 14) &&
        t->moe_set) {
        return sgx_vector_move(s, t, insn);
    }
    return sgx_vector_once(s, t, insn, NULL);
}

static SgxVecRegisters sgx_vec_registers(Psp2Sgx *s, SgxThread *t);

/*
 * Decoded vector instructions by their word and a repeated move's source offsets, per host
 * thread: the decode depends on those alone, and a pixel program runs its few words for
 * every instance. Host storage only.
 */
#define SGX_VEC_CACHE 256

typedef struct SgxVecCached {
    uint64_t insn;
    uint32_t moe;                       /* the offsets with bit 31, or 0 for none */
    unsigned count;                     /* 0 for an empty entry */
    SgxVecInsn vec[SGX_VEC_OPS];
    SgxVecPlan plan;
    bool planned;
} SgxVecCached;

static const SgxVecCached *sgx_vec_cached(uint64_t insn,
                                         const uint8_t *offsets, Error **errp)
{
    static __thread SgxVecCached *cache;
    static const unsigned words[4] = { 124, SGX_NREG, SGX_NREG, SGX_NREG };
    const uint32_t moe = offsets ? 1u << 31 | ldl_le_p(offsets) : 0;   /* each at most 63 */
    SgxVecCached *e;

    QEMU_BUILD_BUG_ON(SGX_VEC_OPS != 4);
    if (!cache) {
        cache = g_new0(SgxVecCached, SGX_VEC_CACHE);
    }
    e = &cache[((insn ^ moe) * 0x9e3779b97f4a7c15ull) >> 56];
    if (e->count && e->insn == insn && e->moe == moe) {
        return e;
    }
    e->insn = insn;
    e->moe = moe;
    e->count = sgx_vec_decode_moe(insn, offsets, e->vec, errp);
    e->planned = e->count && sgx_vec_plan(e->vec, e->count, words, &e->plan);
    return e;
}

static bool sgx_vector_once(Psp2Sgx *s, SgxThread *t, uint64_t insn, const uint8_t *offsets)
{
    SgxVecRegisters regs = sgx_vec_registers(s, t);
    Error *err = NULL;
    const SgxVecCached *cached = sgx_vec_cached(insn, offsets, &err);
    const SgxVecInsn *vec = cached->vec;

    if (!cached->count) {
        goto fail;
    }
    if (vec->predicate >= 0 && t->p[vec->predicate] == vec->negate_predicate) {
        return true;
    }
    if (cached->planned) {
        uint32_t *const banks[5] = {
            regs.bank[0], regs.bank[1], regs.bank[2], regs.bank[3],
            regs.internal,
        };

        sgx_vec_run(&cached->plan, banks);
    } else if (!sgx_vec_execute(vec, cached->count, &regs, &err)) {
        goto fail;
    }
    if (vec->end) {
        sgx_end_phase(s, t);
    }
    return true;

fail:
    sgx_stop(s, t, error_get_pretty(err), insn);
    error_free(err);
    return false;
}

/*
 * SOP2 and SOPWM, the integer unit's blends of two registers read as four unsigned bytes, x in
 * the low byte and alpha in the top one. SOP2 computes
 * colour = src1 * CSEL1 cop src2 * CSEL2 and alpha = src1.a * ASEL1 aop src2.a * ASEL2; SOPWM
 * scales all four channels by SEL1 and SEL2 and writes the bytes its mask names. The DevKit
 * (raw SOP2s on src1 0x80c04020 and src2 0x4010a0f0) settled:
 * - CSEL 1-5 = SRC1, SRC2, SRC1ALPHA, SRC2ALPHA, MINSRC1A1MSRC2A; CSEL1 6 (SRC2DESTX2) = twice
 *   source 2's channel; CSEL2 6 (ZEROSRC2MINUSHALF) gave 0 in every colour channel;
 * - ASEL 1-2 = SRC1ALPHA, SRC2ALPHA; ASEL1 3 (SRC2ALPHAX2) = twice source 2's alpha;
 * - COP/AOP 0-3 = ADD, SUB (source 1 minus source 2, clamped at 0), MIN and MAX;
 * - SRC1MOD complements source 1's colour and ASRC1MOD its alpha as operands; ADSTMOD negates
 *   the alpha result, which then clamps (-(128 + 64) gave 0);
 * - each result is the sum of byte products divided by 255 and rounded to nearest
 *   (192 * 192 -> 145, 240 * 240 -> 226), clamped to 0..255.
 * Forms outside what was measured fail closed: CSEL2 6 other than as ZERO * src1 + it * src2
 * with ADD, ASEL2 3, a complemented doubled factor, MIN and MAX with factors other than ONE,
 * a factor reading a channel a source modifier changes (whether it sees the modified value is
 * not known), repeats, predicates and bank extensions.
 */
enum {
    SOP_ZERO, SOP_SRC1, SOP_SRC2, SOP_SRC1A, SOP_SRC2A, SOP_MINA, SOP_SRC2X2, SOP_SRC2AX2,
    SOP_REJECT,
};

/* A decoded SOP2 or SOPWM: sources and destination in B_R..B_SA, numbers under 64. */
typedef struct SgxSop {
    uint8_t src_bank[2], src[2], dest_bank, dest;
    uint8_t factor[4];                  /* SOP_*: colour 1, colour 2, alpha 1, alpha 2 */
    uint8_t operation[2];               /* colour, alpha: 0 ADD, 1 SUB, 2 MIN, 3 MAX */
    uint8_t write_bytes;                /* the destination bytes written, byte 0 in bit 0 */
    bool complement[4], src1_complement, src1_alpha_complement, alpha_negate, end;
} SgxSop;

static int sgx_sop_factor(unsigned factor, bool complement, uint32_t first, uint32_t second,
                          unsigned lane)
{
    const int a1 = first >> 24, a2 = second >> 24;
    int value;

    switch (factor) {
    case SOP_ZERO:    value = 0; break;
    case SOP_SRC1:    value = (first >> (lane * 8)) & 0xff; break;
    case SOP_SRC2:    value = (second >> (lane * 8)) & 0xff; break;
    case SOP_SRC1A:   value = a1; break;
    case SOP_SRC2A:   value = a2; break;
    case SOP_MINA:    value = MIN(a1, 255 - a2); break;
    case SOP_SRC2X2:  return 2 * (int)((second >> (lane * 8)) & 0xff);
    case SOP_SRC2AX2: return 2 * a2;
    default:          return 0;
    }
    return complement ? 255 - value : value;
}

/* NULL, or why the form is not modelled. */
static const char *sgx_sop_decode(uint64_t insn, SgxSop *op)
{
    static const uint8_t banks[4] = { B_R, B_O, B_PA, B_SA };
    /* SOP2's CSEL1, CSEL2, ASEL1, ASEL2 and SOPWM's SEL. */
    static const uint8_t csel1[8] = {
        SOP_ZERO, SOP_SRC1, SOP_SRC2, SOP_SRC1A, SOP_SRC2A, SOP_MINA, SOP_SRC2X2, SOP_REJECT
    };
    static const uint8_t csel2[8] = {
        SOP_ZERO, SOP_SRC1, SOP_SRC2, SOP_SRC1A, SOP_SRC2A, SOP_MINA, SOP_ZERO, SOP_REJECT
    };
    static const uint8_t asel1[4] = { SOP_ZERO, SOP_SRC1A, SOP_SRC2A, SOP_SRC2AX2 };
    static const uint8_t asel2[4] = { SOP_ZERO, SOP_SRC1A, SOP_SRC2A, SOP_REJECT };
    const uint32_t hi = insn >> 32, lo = insn;
    const bool wm = (insn >> 59) == 0x12;

    *op = (SgxSop){
        .src_bank = { banks[F(lo, 31, 30)], banks[F(lo, 29, 28)] },
        .src = { F(lo, 13, 7), F(lo, 6, 0) },
        .dest_bank = banks[F(hi, 1, 0)],
        .dest = F(lo, 27, 21),
        .write_bytes = 0xf,
        .end = F(hi, 18, 18),
    };
    if (F(hi, 26, 25) || F(hi, 1, 0) == 3 || op->dest >= 64 ||
        op->src[0] >= 64 || op->src[1] >= 64) {
        return "SOP operand form";
    }
    if (wm) {
        /*
         * SOPWM's WRITEMASK (USE1 bits 14..11) names W, X, Y and Z from bit 0: alpha, then the
         * bytes x, y and z. The patcher's R|A mask is 3 (`9184180190000000`), and the
         * DevKit kept the target's G and B there.
         * Only ZERO and ONE factors with ADD were measured.
         */
        const unsigned mask = F(hi, 14, 11);

        if (F(hi, 21, 20) || F(hi, 10, 9) || F(hi, 8, 3) || (lo & 0x0010c000)) {
            return "SOPWM form not measured";
        }
        op->write_bytes = (mask & 1) << 3 | (mask >> 1);
        op->complement[0] = op->complement[2] = F(hi, 24, 24);
        op->complement[1] = op->complement[3] = F(hi, 15, 15);
        return NULL;
    }
    if (hi & 0x000b7000) {
        return "SOP2 repeat or bank extension";
    }
    op->factor[0] = csel1[F(hi, 8, 6)];
    op->factor[1] = csel2[F(hi, 5, 3)];
    op->factor[2] = asel1[F(hi, 21, 20)];
    op->factor[3] = asel2[F(hi, 10, 9)];
    op->complement[0] = F(hi, 24, 24);
    op->complement[1] = F(hi, 15, 15);
    op->complement[2] = F(hi, 11, 11);
    op->complement[3] = F(hi, 2, 2);
    op->operation[0] = F(lo, 19, 18);
    op->operation[1] = F(lo, 17, 16);
    op->src1_complement = F(lo, 20, 20);
    op->src1_alpha_complement = F(lo, 15, 15);
    op->alpha_negate = F(lo, 14, 14);
    for (unsigned n = 0; n < 4; n++) {
        if (op->factor[n] == SOP_REJECT ||
            ((op->factor[n] == SOP_SRC2X2 || op->factor[n] == SOP_SRC2AX2) &&
             op->complement[n])) {
            return "SOP factor selector not measured";
        }
    }
    if (F(hi, 5, 3) == 6 &&
        (op->factor[0] != SOP_ZERO || op->complement[0] || op->complement[1] ||
         op->operation[0])) {
        return "SOP2 ZEROSRC2MINUSHALF form not measured";
    }
    for (unsigned half = 0; half < 2; half++) {
        if (op->operation[half] >= 2 &&
            (op->factor[half * 2] != SOP_ZERO || !op->complement[half * 2] ||
             op->factor[half * 2 + 1] != SOP_ZERO || !op->complement[half * 2 + 1])) {
            return "SOP2 MIN/MAX with factors not measured";
        }
    }
    if (op->src1_complement &&
        (op->factor[0] == SOP_SRC1 || op->factor[1] == SOP_SRC1)) {
        return "SOP2 SRC1MOD with a factor reading source 1";
    }
    if (op->src1_alpha_complement) {
        for (unsigned n = 0; n < 4; n++) {
            if (op->factor[n] == SOP_SRC1A || op->factor[n] == SOP_MINA) {
                return "SOP2 ASRC1MOD with a factor reading source 1's alpha";
            }
        }
    }
    return NULL;
}

/* The blended word, every byte; SOPWM's write mask applies at the destination (sgx_sop). */
static uint32_t sgx_sop_blend(const SgxSop *op, uint32_t first, uint32_t second)
{
    uint32_t result = 0;

    for (unsigned lane = 0; lane < 4; lane++) {
        const bool alpha = lane == 3;
        const unsigned index = alpha ? 2 : 0;
        const int factor1 = sgx_sop_factor(op->factor[index], op->complement[index], first,
                                           second, lane);
        const int factor2 = sgx_sop_factor(op->factor[index + 1], op->complement[index + 1],
                                           first, second, lane);
        int first_byte = (first >> (lane * 8)) & 0xff;
        const int second_byte = (second >> (lane * 8)) & 0xff;
        int value, term1, term2;

        if (alpha ? op->src1_alpha_complement : op->src1_complement) {
            first_byte = 255 - first_byte;
        }
        term1 = first_byte * factor1;
        term2 = second_byte * factor2;
        switch (op->operation[alpha]) {
        case 0:  value = term1 + term2; break;
        case 1:  value = term1 - term2; break;
        case 2:  value = MIN(term1, term2); break;
        default: value = MAX(term1, term2); break;
        }
        if (alpha && op->alpha_negate) {
            value = -value;
        }
        value = MIN(255, MAX(0, (value + 127) / 255));
        result |= (uint32_t)value << (lane * 8);
    }
    return result;
}

static bool sgx_sop(Psp2Sgx *s, SgxThread *t, uint64_t insn)
{
    uint32_t first, second, value, old;
    SgxSop op;
    const char *why = sgx_sop_decode(insn, &op);

    if (why) {
        return sgx_stop(s, t, why, insn);
    }
    if (!sgx_get(s, t, op.src_bank[0], op.src[0], &first) ||
        !sgx_get(s, t, op.src_bank[1], op.src[1], &second)) {
        return sgx_stop(s, t, "SOP source or operation", insn);
    }
    value = sgx_sop_blend(&op, first, second);
    if (op.write_bytes != 0xf) {
        uint32_t keep = 0;

        if (!sgx_get(s, t, op.dest_bank, op.dest, &old)) {
            return sgx_stop(s, t, "SOP destination", insn);
        }
        for (unsigned lane = 0; lane < 4; lane++) {
            keep |= op.write_bytes & (1u << lane) ? 0 : 0xffu << (lane * 8);
        }
        value = (value & ~keep) | (old & keep);
    }
    if (!sgx_put(s, t, op.dest_bank, op.dest, value)) {
        return sgx_stop(s, t, "SOP destination", insn);
    }
    if (op.end) {
        sgx_end_phase(s, t);
    }
    return true;
}

/*
 * Whether an instruction skips invalid pixel instances: USE1 bit 23 (bit 55 of the
 * word) in the classes that have it: every class but
 * the special operations, and of those LIMM, LDR/STR and IDXSCR/IDXSCW. The same bit is
 * SYNCEND in flow control, SYNCS in NOP and ATST8 and sideband in EMIT, and MOEST is
 * SGX545's. On the DevKit an o0 write without it reaches the uncovered pixels of a
 * partly covered quad, and one with it does not.
 */
static bool sgx_skipinv(uint64_t insn)
{
    const uint32_t hi = insn >> 32;
    const unsigned cat = (hi >> 20) & 3, op2 = (hi >> 24) & 7;

    if (!(hi & 0x00800000)) {
        return false;
    }
    if ((hi >> 27) != 0x1f) {
        return true;
    }
    if (cat == 2) {                                 /* other: LIMM, LDR/STR */
        return op2 == 4 || op2 == 6;
    }
    return cat == 0 && (hi & 0x00400000) && (op2 == 3 || op2 == 4);    /* IDXSCR/IDXSCW */
}

/*
 * SMP, a dependent texture read (op1 0x1c, decoded by
 * sgx_smp_decode()): the coordinates from a register, the four texture state words from
 * the bank the state source names, and the filtered, converted result into two F16 or
 * four F32 words from the destination. The read completes before the next instruction:
 * the WDF a program waits on it with has nothing left to wait for.
 */
typedef struct SgxSmpRead {
    SgxSmpInsn smp;
    SgxTexture *texture;
    float coord[3];
    float lod_source;
} SgxSmpRead;

static SgxVecRegisters sgx_vec_registers(Psp2Sgx *s, SgxThread *t)
{
    return (SgxVecRegisters){
        .bank = { t->r, t->o, sgx_thread_pa(s, t), sgx_thread_sa(s, t) },
        .words = { 124, SGX_NREG, SGX_NREG, SGX_NREG },    /* r124..r127 alias FPINTERNAL */
        .internal = t->fpi,
    };
}

/* Decodes one thread's SMP and reads its sources; false with the thread stopped. */
static bool sgx_smp_prepare(Psp2Sgx *s, SgxThread *t, uint64_t insn, SgxSmpRead *read,
                            bool quiet)
{
    SgxVecRegisters regs = sgx_vec_registers(s, t);
    SgxSmpInsn *smp = &read->smp;
    uint32_t words[4];
    Error *err = NULL;

    if (!sgx_smp_decode(insn, smp, &err)) {
        goto fail;
    }
    if (smp->state.bank > SGX_VEC_SECONDARY ||
        smp->state.number + 4 > regs.words[smp->state.bank]) {
        error_setg(&err, "texture state outside the register banks");
        goto fail;
    }
    memcpy(words, regs.bank[smp->state.bank] + smp->state.number, sizeof(words));
    for (unsigned k = 0; k < 2u + smp->cube; k++) {
        if (!sgx_vec_read(&smp->coord, k, &regs, &read->coord[k], &err)) {
            goto fail;
        }
    }
    if (!smp->cube) {
        read->coord[2] = 0;
    }
    read->lod_source = 0;
    if (smp->lod_mode == 3) {
        error_setg(&err, "SMP with supplied gradients not modelled");
        goto fail;
    }
    if (smp->lod_mode && !sgx_vec_read(&smp->lod, 0, &regs, &read->lod_source, &err)) {
        goto fail;
    }
    read->texture = sgx_tex_get(s, words, &err);
    if (!read->texture) {
        goto fail;
    }
    if (read->texture->layout.cube != smp->cube) {
        error_setg(&err, "texture %08x/%08x/%08x/%08x %s a cube map the SMP samples %s",
                   words[0], words[1], words[2], words[3],
                   read->texture->layout.cube ? "is" : "is not", smp->cube ? "as one" : "in 2D");
        goto fail;
    }
    return true;

fail:
    if (!quiet) {
        sgx_stop(s, t, error_get_pretty(err), insn);
    }
    error_free(err);
    return false;
}

/* The face coordinates the level of detail follows: a cube map's on the face read. */
static void sgx_smp_face(const SgxSmpRead *read, float *u, float *v)
{
    if (read->smp.cube) {
        sgx_tex_cube_face(read->coord, u, v);
    } else {
        *u = read->coord[0];
        *v = read->coord[1];
    }
}

static void sgx_smp_finish(Psp2Sgx *s, SgxThread *t, const SgxSmpRead *read, float lod)
{
    float rgba[4];
    uint32_t words[4];
    unsigned count;

    /* LODM BIAS adds the source to the computed level, REPLACE takes it instead. */
    if (read->smp.lod_mode == 1) {
        lod += read->lod_source;
    } else if (read->smp.lod_mode == 2) {
        lod = read->lod_source + read->texture->bias;
    }
    sgx_tex_sample(read->texture, read->coord, lod, read->smp.f32 ? 3 : 2, rgba);
    count = sgx_tex_result(read->texture, rgba, read->smp.f32 ? 3 : 2, words);
    for (unsigned k = 0; k < count; k++) {
        const unsigned n = read->smp.dest + k;

        if (read->smp.dest_bank == SGX_VEC_PRIMARY) {
            sgx_thread_pa(s, t)[n % SGX_NREG] = words[k];
        } else if (n < 124) {
            t->r[n] = words[k];
        } else {
            /* r124..r127 alias FPINTERNAL i0..i3; a word lands in the register's x lane. */
            memcpy(&t->fpi[(n - 124) * 4], &words[k], sizeof(words[k]));
        }
    }
}

/*
 * A single thread's SMP: no neighbouring instances, so no derivatives, and the level of
 * detail the texture's top level magnifies at, unless the instruction supplies one. This
 * is a vertex task's read, or a pixel instance whose quad has diverged.
 */
static bool sgx_smp(Psp2Sgx *s, SgxThread *t, uint64_t insn)
{
    SgxSmpRead read;

    if (!sgx_smp_prepare(s, t, insn, &read, false)) {
        return false;
    }
    sgx_smp_finish(s, t, &read, -INFINITY);
    return true;
}

/*
 * The level of detail of a quad's read, from the differences between its pixels'
 * coordinates across the quad's top row and down its left column, the same for all four.
 * Open: whether the texture unit takes such coarse derivatives or each pixel's
 * own row and column (fine) is not documented; a texture whose level changes within a
 * quad under a non-affine mapping would tell them apart. An invalid instance skips an
 * SMP with SKIPINV; its
 * coordinates are still taken for the level of detail. Open: whether the texture
 * unit reads a skipped instance's coordinates.
 */
void sgx_smp_quad(Psp2Sgx *s, SgxThread *t[4], uint64_t insn)
{
    SgxSmpRead read[4];
    bool ok[4] = { false }, skip[4] = { false };
    float u[4] = { 0 }, v[4] = { 0 }, lod = -INFINITY;

    for (unsigned k = 0; k < 4; k++) {
        if (t[k] && t[k]->active) {
            t[k]->pc++;
            skip[k] = t[k]->invalid && sgx_skipinv(insn);
            ok[k] = sgx_smp_prepare(s, t[k], insn, &read[k], skip[k]);
            if (ok[k]) {
                sgx_smp_face(&read[k], &u[k], &v[k]);
            }
        }
    }
    if (ok[0] && ok[1] && ok[2]) {
        lod = sgx_tex_lod(read[0].texture, u[1] - u[0], v[1] - v[0], u[2] - u[0], v[2] - v[0]);
    }
    for (unsigned k = 0; k < 4; k++) {
        if (ok[k] && !skip[k]) {
            sgx_smp_finish(s, t[k], &read[k], ok[0] && ok[1] && ok[2] ? lod : -INFINITY);
        }
    }
}

static bool sgx_put(Psp2Sgx *s, SgxThread *t, unsigned bank, unsigned num, uint32_t v)
{
    unsigned n;

    switch (bank) {
    case B_R:
        if (num >= 124) {
            if (num > 127) {
                return false;
            }
            t->fpi[(num - 124) * 4] = v;    /* lane x of FPINTERNAL, as sgx_get() */
            break;
        }
        t->r[num] = v;
        break;
    case B_O:
        t->o[num & 127] = v;
        break;
    case B_PA:
        sgx_thread_pa(s, t)[num & 127] = v;
        break;
    case B_SA:
        sgx_thread_sa(s, t)[num & 127] = v;
        break;
    case B_IDX1:
    case B_IDX2:
        n = t->idx[bank == B_IDX1 ? 1 : 2] + (num & 0x1f);
        return n < SGX_NREG && sgx_put(s, t, indexed_banks[(num >> 5) & 3], n, v);
    case B_INDEX:
        if (num & 1) {
            t->idx[1] = v;
        }
        if (num & 2) {
            t->idx[2] = v;
        }
        break;
    default:
        return false;
    }
    return true;
}

/* Extended (3-bit) and short (2-bit) instruction predicates; -1 for pn, which is not modelled. */
static int sgx_pred(SgxThread *t, unsigned v, bool ext)
{
    if (!ext) {
        static const int8_t map[4] = { 8, 0, 1, 12 };
        v = map[v];
        return v == 8 ? 1 : v == 12 ? !t->p[0] : t->p[v];
    }
    switch (v) {
    case 0: return 1;
    case 1: case 2: case 3: case 4: return t->p[v - 1];
    case 5: return !t->p[0];
    case 6: return !t->p[1];
    }
    return -1;
}

/*
 * The end of a phase: continue at the next phase a PHAS declared, or end the thread. A thread
 * that carries a monitor (setm after the emitpds that started it) counts its completion in core
 * 0's USE_GLOBCOM<n>, which the emitting thread polls and clears (A 0x0ea5..0x0eaa). That the
 * monitor counts completed tasks is inferred from that use.
 */
static void sgx_end_phase(Psp2Sgx *s, SgxThread *t)
{
    if (t->next_phase >= 0) {
        t->pc = t->next_phase;
        t->next_phase = -1;
        return;
    }
    sgx_thread_end(s, t);
    sgx_service_end(s, t);
    if (t->monitor) {
        uint32_t *count = &s->regs[(SGX_CORE_BANK(0) + 0x0B40 + t->monitor * 4) / 4];

        *count = (*count & ~0xffu) | ((*count + 1) & 0xff);
        if (t->monitor < 4 && (s->globcom_latch[0] >> 16 & 3) == t->monitor) {
            s->globcom_latch[0] = 0;    /* a count is not a latched write; not measured */
        }
    }
}

static int32_t sext32(uint32_t v, unsigned bits)
{
    return bits == 32 ? (int32_t)v : (int32_t)(v << (32 - bits)) >> (32 - bits);
}

/*
 * A bitwise operation. SRC2ROT (bits 42..38) rotates an immediate source 2 only:
 * on the DevKit
 * `or r2, r3, r4` with the field at 4 gave plain r3 | r4. PARTIAL (bit 34) left
 * AND/OR/XOR at full width there (`and.partial` of 0x89abcdef, 0x0f0f1234 = 0x090b0024) and makes
 * the shifts work on two 16-bit lanes: SHL, SHR, ASR and ROL of 0x89ab1234 by an immediate 4 (8
 * for ROL) gave 9ab02340, 089a0123, f89a0123 and ab893412: an
 * immediate count shifts both lanes. A register count holds one count per lane: by 0x00080004,
 * SHL, SHR, ASR and ROL of 0x89ab1234 gave ab002340, 00890123, ff890123 and ab892341, the low lane
 * by 4 and the high lane by 8. A full-width shift reads the whole 32-bit count: SHL by 0x00080004,
 * 36 and 0x104 each gave 0. A lane count of 16 or more is not
 * measured; it is taken as for the full width.
 */
static uint32_t sgx_vbw_shift(unsigned op, uint32_t a, uint32_t b, unsigned bits)
{
    uint32_t mask = bits == 16 ? 0xffff : 0xffffffff;
    unsigned rot;

    a &= mask;
    switch (op) {
    case 4 << 1 | 0: return b < 32 ? (a << b) & mask : 0;
    case 4 << 1 | 1: rot = b % bits; return rot ? ((a << rot) | (a >> (bits - rot))) & mask : a;
    case 5 << 1 | 0: return b < 32 ? a >> b : 0;
    default:         return (uint32_t)(sext32(a, bits) >> (b > 31 ? 31 : b)) & mask;
    }
}

static bool sgx_vbw(Psp2Sgx *s, SgxThread *t, uint64_t i)
{
    unsigned bits = F(i, 34, 34) && F(i, 61, 59) >= 4 ? 16 : 32, rot;
    unsigned shape = F(i, 61, 59) << 1 | F(i, 35, 35);
    bool imm2 = false;
    uint32_t mask = bits == 16 ? 0xffff : 0xffffffff, a, b, b_high, v;
    int take = sgx_pred(t, F(i, 58, 56), true);

    if (take <= 0) {
        return take == 0 || sgx_stop(s, t, "predicate pn", i);
    }
    if (F(i, 47, 44)) {
        unsigned count = F(i, 47, 44) + 1;
        unsigned dest = F(i, 27, 21), src1 = F(i, 13, 7), src2 = F(i, 6, 0);
        unsigned db = dest_banks[F(i, 51, 51)][F(i, 33, 32)];
        unsigned b1 = src12_banks[F(i, 49, 49)][F(i, 31, 30)];
        unsigned b2 = src12_banks[F(i, 48, 48)][F(i, 29, 28)];
        uint64_t scalar = i & ~((15ULL << 44) | (1ULL << 50));
        if (!F(i, 53, 53) || db > B_SA || b1 > B_SA ||
            (b2 > B_SA && b2 != B_IMM) || dest + count > SGX_NREG ||
            src1 + count > SGX_NREG || (b2 != B_IMM && src2 + count > SGX_NREG)) {
            return sgx_stop(s, t, "vbw indexed/MOE repeat", i);
        }
        for (unsigned n = 0; n < count; n++) {
            uint64_t op = (scalar & ~((127ULL << 21) | (127ULL << 7))) |
                          ((uint64_t)(dest + n) << 21) | ((uint64_t)(src1 + n) << 7);
            if (b2 != B_IMM) {
                op = (op & ~127ULL) | (src2 + n);
            }
            if (!sgx_vbw(s, t, op)) {
                return false;
            }
        }
        if (F(i, 50, 50)) {
            sgx_end_phase(s, t);
        }
        return true;
    }
    if (!sgx_get(s, t, src12_banks[F(i, 49, 49)][F(i, 31, 30)], F(i, 13, 7), &a)) {
        return sgx_stop(s, t, "vbw source 1", i);
    }
    if (F(i, 48, 48) && F(i, 29, 28) == 2) {
        b = F(i, 6, 0) | F(i, 20, 14) << 7 | F(i, 37, 36) << 14;
        imm2 = true;
    } else if (!sgx_get(s, t, src12_banks[F(i, 48, 48)][F(i, 29, 28)], F(i, 6, 0), &b)) {
        return sgx_stop(s, t, "vbw source 2", i);
    }
    b_high = b >> 16 & mask;
    b &= mask;
    rot = F(i, 42, 38) % bits;
    if (imm2 && rot) {
        b = ((b << rot) | (b >> (bits - rot))) & mask;
    }
    if (F(i, 43, 43)) {
        b = ~b & mask;
        b_high = ~b_high & mask;
    }
    if (imm2) {
        b_high = b;
    }
    switch (shape) {
    case 2 << 1 | 0: v = a & b; break;
    case 2 << 1 | 1: v = a | b; break;
    case 3 << 1 | 0:
    case 3 << 1 | 1: v = a ^ b; break;
    case 4 << 1 | 0:
    case 4 << 1 | 1:
    case 5 << 1 | 0:
    case 5 << 1 | 1:
        v = sgx_vbw_shift(shape, a, b, bits);
        if (bits == 16) {
            v |= sgx_vbw_shift(shape, a >> 16, b_high, bits) << 16;
        }
        break;
    default:
        return sgx_stop(s, t, "vbw operation", i);
    }
    if (!sgx_put(s, t, dest_banks[F(i, 51, 51)][F(i, 33, 32)], F(i, 27, 21), v)) {
        return sgx_stop(s, t, "vbw destination", i);
    }
    if (F(i, 50, 50)) {
        sgx_end_phase(s, t);
    }
    return true;
}

/*
 * A test: an ALU operation on the two sources, then a sign test (0 none, 1 negative, 2 positive)
 * and a zero test (0 none, 1 zero, 2 non-zero) of its result, combined by TEST_CRCOMB_AND (hi bit 7)
 * or else OR. Comparisons are built from these (GTEZERO is positive OR zero, GT is
 * positive AND non-zero, LE is negative OR zero), so
 * the sign test reads the result's sign flag - positive means clear, zero included - and a test
 * that is none is true. The microkernel relies on zero being positive: its data master drain
 * counts cores down with r19 - 1 (A 0x0d71) and must see 0 as positive. A subtraction's flags come
 * from the exact difference of the sources.
 */
/*
 * The high lane of an I16 test's written result. On the DevKit ISUBU of 0x89abcdef
 * and 0x0f0f1234 wrote 0x7a9cbbbb: both halves, not a zero-extended low half. Without a borrow
 * that is also the 32-bit difference; two lanes are assumed, as IMA16 computes. The predicates
 * follow the low lane.
 */
static uint32_t sgx_lane16(unsigned op, uint32_t a, uint32_t b)
{
    switch (op) {
    case 6: case 9: return (a + b) & 0xffff;
    case 7: case 10: return (a - b) & 0xffff;
    default: return (a * b) & 0xffff;
    }
}

/* A vector TESTMASK: the float ALU's NUMMASK form (sgx_vec_testmask()) under EPRED. */
static bool sgx_vtstmsk(Psp2Sgx *s, SgxThread *t, uint64_t i)
{
    SgxVecRegisters regs;
    Error *err = NULL;
    int take = sgx_pred(t, F(i, 58, 56), true);

    if (take <= 0) {
        return take == 0 || sgx_stop(s, t, "predicate pn", i);
    }
    if (F(i, 19, 18)) {
        return sgx_stop(s, t, "integer or bitwise test mask", i);
    }
    regs = sgx_vec_registers(s, t);
    if (!sgx_vec_testmask(i, &regs, &err)) {
        sgx_stop(s, t, error_get_pretty(err), i);
        error_free(err);
        return false;
    }
    return true;
}

static bool sgx_vtst(Psp2Sgx *s, SgxThread *t, uint64_t i)
{
    unsigned sel = F(i, 19, 18), op = F(i, 17, 14), zero = F(i, 41, 40), sign = F(i, 43, 42);
    unsigned bits = 32;
    bool sub = false, sgn = false, cond;
    uint32_t a, b, res, mask, hi;
    int64_t x, y;
    int take = sgx_pred(t, F(i, 58, 56), true);

    if (take <= 0) {
        return take == 0 || sgx_stop(s, t, "predicate pn", i);
    }
    if (sel == 0) {
        /* The float ALU: EPRED, taken above, leaves the predicate where it does not run. */
        SgxVecRegisters regs = sgx_vec_registers(s, t);
        Error *err = NULL;
        unsigned predicate;

        if (!sgx_vec_test(i, &regs, &predicate, &cond, &err)) {
            sgx_stop(s, t, error_get_pretty(err), i);
            error_free(err);
            return false;
        }
        t->p[predicate] = cond;
        return true;
    }
    if (F(i, 45, 44) || F(i, 38, 36) || F(i, 50, 50)) {
        return sgx_stop(s, t, "vtst repeat, channel or negated source", i);
    }
    unsigned ba = src12_banks[F(i, 49, 49)][F(i, 31, 30)], bb = src12_banks[F(i, 48, 48)][F(i, 29, 28)];

    if (!sgx_get(s, t, ba, F(i, 13, 7), &a) || !sgx_get(s, t, bb, F(i, 6, 0), &b)) {
        return sgx_stop(s, t, "vtst source", i);
    }
    /*
     * Immediates, on the DevKit: IADD32 and ISUB32 take source 2's as a signed 7-bit value, IADDU32 and
     * ISUBU32 as unsigned. The 16-bit adds and subtracts take it sign-extended to 16 bits in
     * both lanes, the unsigned ones too (ISUBU16 unmeasured): IADD16 and IADDU16 of 0x00010001
     * and #0x3f gave 0x00400040, and #0x40 0xffc1ffc1. Two encodings read no immediate: source
     * 1 of IADD32 (#0x7f + 5 gave 0x50cc9ee3, #0x10 + 5 0xf35f118b; pa127 held another value)
     * and source 2 of IMUL16 (0x00010001 * #0x7f or #0x3f gave 0x50cc9ede). What they read is
     * unknown; the immediate stands in for it.
     */
    if (sel == 1 && (ba == B_IMM || (bb == B_IMM && (op == 8 || op == 11)))) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: vtst op %u with an immediate the DevKit does "
                      "not read as one\n", op);
    }
    if (sel == 1 && (op == 12 || op == 14)) {
        a = ba == B_IMM ? (uint32_t)sext32(a, 7) : a;
        b = bb == B_IMM ? (uint32_t)sext32(b, 7) : b;
    } else if (sel == 1 && op >= 6 && op <= 10 && op != 8 && bb == B_IMM) {
        b = ((uint32_t)sext32(b, 7) & 0xffff) * 0x10001;
    }
    if (sel == 1 && op >= 6 && op <= 11) {
        bits = 16;
    }
    mask = bits == 16 ? 0xffff : 0xffffffff;
    hi = bits == 16 ? sgx_lane16(op, a >> 16, b >> 16) << 16 : 0;
    a &= mask;
    b &= mask;
    switch (sel << 4 | op) {
    case 1 << 4 | 6:  sgn = true; /* fall through */
    case 1 << 4 | 9:  res = (a + b) & mask; break;
    case 1 << 4 | 7:  sgn = true; /* fall through */
    case 1 << 4 | 10: res = (a - b) & mask; sub = true; break;
    case 1 << 4 | 8:  sgn = true; /* fall through */
    case 1 << 4 | 11: res = (a * b) & mask; break;
    case 1 << 4 | 12: sgn = true; /* fall through */
    case 1 << 4 | 13: res = a + b; break;
    case 1 << 4 | 14: sgn = true; /* fall through */
    case 1 << 4 | 15: res = a - b; sub = true; break;
    case 3 << 4 | 0:  res = a & b; break;
    case 3 << 4 | 1:  res = a | b; break;
    case 3 << 4 | 2:  res = a ^ b; break;
    case 3 << 4 | 3:  res = b < 32 ? a << b : 0; break;
    case 3 << 4 | 4:  res = b < 32 ? a >> b : 0; break;
    case 3 << 4 | 5:  b %= 32; res = b ? (a << b) | (a >> (32 - b)) : a; break;
    case 3 << 4 | 7:  res = (uint32_t)((int32_t)a >> (b > 31 ? 31 : b)); break;
    default:
        return sgx_stop(s, t, "vtst operation", i);
    }
    if (sign == 3 || zero == 3) {
        return sgx_stop(s, t, "vtst reserved sign or zero test", i);
    }
    if (sub) {
        x = sgn ? sext32(a, bits) : (int64_t)a;
        y = sgn ? sext32(b, bits) : (int64_t)b;
    } else {
        x = sext32(res, bits);
        y = 0;
    }
    bool sign_ok = sign == 0 || (sign == 1) == (x < y);
    bool zero_ok = zero == 0 || (zero == 1) == (x == y);

    cond = F(i, 39, 39) ? sign_ok && zero_ok : sign_ok || zero_ok;
    t->p[F(i, 35, 34)] = cond;
    if (F(i, 20, 20) &&
        !sgx_put(s, t, dest_banks[F(i, 51, 51)][F(i, 33, 32)], F(i, 27, 21), res | hi)) {
        return sgx_stop(s, t, "vtst destination", i);
    }
    return true;
}

/*
 * Memory load/store. The offset, source 1, is an immediate in
 * data-size units, or a register holding an offset (bits 15..0) and a stride (bits 31..16) whose
 * product is the byte offset (base + dynamic offset * stride). Both uses on the console fit
 * it: the microkernel's power-off state save (A 0x6a5..0x6ac) stores sa[n] at sa[0] + register
 * n | 0x40000 for n = 0..42 (stride 4: word n, the 43 TA3D words its resume loader DMAs back
 * into the same attributes), and psp2cgc's uniform loads
 * read row n of a float4 array at 16n | 0x10000 (stride 1: byte 16n; such programs run on
 * the console under libgxm). Scaling the whole register by the data size, as this did,
 * kept the microkernel's save right and sent every psp2cgc register load 256 KiB away.
 * IMODE (bits 40..41): 0 addresses base + offset,
 * 1 (pre) and 2 (post) add the offset to the base register before or after the access and write
 * the base back; INCSGN (bit 35) subtracts the offset instead. Fetch post-increment differs:
 * access base + offset and advance the base by the bytes fetched, keeping the offset fixed.
 * A:0x98c..0x991 uses this to copy two-word records without overwriting the destination header.
 * A non-incrementing fetch has an implicit one-element pre-offset, without
 * writing back the base.
 * A fetch (no MOE expand) moves mask_count + 1 values to consecutive registers.
 * Source 2 is a store's data; a load uses it only as a range
 * (RANGEENABLE), which is not modelled. The kernel CCB walk confirms post-increment: A 0x5b..0x5c
 * reads SGXMKIF_COMMAND's service address, then its cache control and data.
 */
static bool sgx_vldst(Psp2Sgx *s, SgxThread *t, uint64_t i)
{
    static const uint8_t sizes[4] = { 4, 2, 1, 8 };
    unsigned size = sizes[F(i, 37, 36)], count = F(i, 47, 44) + 1, imode = F(i, 41, 40), n;
    unsigned bbank = src0_banks[F(i, 50, 50)][F(i, 34, 34)], bn = F(i, 20, 14);
    unsigned s1bank = src12_banks[F(i, 49, 49)][F(i, 31, 30)], s1n = F(i, 13, 7);
    unsigned s2bank = src12_banks[F(i, 48, 48)][F(i, 29, 28)], s2n = F(i, 6, 0);
    uint32_t base, step, addr, v;
    bool fetch = !F(i, 53, 53);
    int take = sgx_pred(t, F(i, 58, 56), true);

    if (take <= 0) {
        return take == 0 || sgx_stop(s, t, "predicate pn", i);
    }
    if (size == 8 || F(i, 43, 42) || F(i, 38, 38) || imode == 3 || (F(i, 53, 53) && count > 1)) {
        return sgx_stop(s, t, "vldst mode", i);
    }
    if (!sgx_get(s, t, bbank, bn, &base)) {
        return sgx_stop(s, t, "vldst base", i);
    }
    if (s1bank == B_IMM) {
        step = s1n * size;
    } else if (!sgx_get(s, t, s1bank, s1n, &step)) {
        return sgx_stop(s, t, "vldst offset", i);
    } else {
        step = (step & 0xffff) * (step >> 16);
    }
    if (F(i, 35, 35)) {
        step = -step;
    }
    addr = imode == 2 && !fetch ? base : base + step;
    if (fetch && imode == 0) {
        addr += F(i, 35, 35) ? -size : size;
    }
    if (imode == 1 && !sgx_put(s, t, bbank, bn, addr)) {
        return sgx_stop(s, t, "vldst pre-increment base", i);
    }
    if (imode == 2 && !sgx_put(s, t, bbank, bn,
                             base + (fetch ? count * size : step))) {
        return sgx_stop(s, t, "vldst post-increment base", i);
    }
    switch (F(i, 60, 59)) {
    case 1:
        for (n = 0; n < count; n++) {
            if (!sgx_vread(s, addr + n * size, size, &v, "load") ||
                !sgx_put(s, t, F(i, 39, 39) ? B_PA : B_R, F(i, 27, 21) + n,
                         size == 4 ? v : v & ((1u << (8 * size)) - 1))) {
                return sgx_stop(s, t, "vldst load", i);
            }
        }
        return true;
    case 2:
        for (n = 0; n < count; n++) {
            if (s2bank == B_IMM) {
                v = s2n;
            } else if (!sgx_get(s, t, s2bank, s2n + n, &v)) {
                return sgx_stop(s, t, "vldst store source", i);
            }
            if (!sgx_vstore(s, t, addr + n * size, size, v)) {
                return sgx_stop(s, t, "vldst store", i);
            }
        }
        return true;
    }
    return sgx_stop(s, t, "vldst operation", i);
}

/* An IMA16 source lane in a byte form; form 0 is the lane. */
static int32_t ima16_byte_form(int32_t lane, unsigned form, bool upper)
{
    uint8_t byte = (uint32_t)lane >> (upper ? 8 : 0);

    switch (form) {
    case 1:
        return byte;
    case 2:
        return (int8_t)byte;
    case 3:
        return byte - 128;
    default:
        return lane;
    }
}

/* Integer multiply-add: dest = src0 * src1 + src2. */
static bool sgx_imad(Psp2Sgx *s, SgxThread *t, uint64_t i, unsigned op1)
{
    uint32_t g0, g1, g2, v;
    int32_t s0, s1, s2;
    bool ext = op1 == 0x1a;
    int take = sgx_pred(t, ext ? F(i, 58, 56) : F(i, 58, 57), ext);

    if (take <= 0) {
        return take == 0 || sgx_stop(s, t, "predicate pn", i);
    }
    unsigned b1 = src12_banks[F(i, 49, 49)][F(i, 31, 30)], b2 = src12_banks[F(i, 48, 48)][F(i, 29, 28)];

    if (!sgx_get(s, t, src0_banks[ext ? F(i, 47, 47) : 0][F(i, 34, 34)], F(i, 20, 14), &g0) ||
        !sgx_get(s, t, b1, F(i, 13, 7), &g1) || !sgx_get(s, t, b2, F(i, 6, 0), &g2)) {
        return sgx_stop(s, t, "multiply-add source", i);
    }
    /*
     * i32mad takes a 7-bit immediate as two's complement (-64..63) where the source is signed:
     * source 2 in its
     * 32-bit and S16 forms, source 1 when the instruction is signed. On the DevKit
     * #0x7f added -1 in those cases and 127 in the
     * Z16 form and as an unsigned source 1. The microkernel counts a render context's kicks
     * down with `i32mad rN, rN, #1, #0x7f` (A 0x05ae, 0x09a0, 0x1cec, 0x1ed2): taken as +127
     * the count stayed at 0x80, and the context's cleanup never completed. i32mad2 (IMA32)
     * took #0x7f as 127 in both sources, with or without bit 41. i16mad takes it sign-extended
     * to 16 bits in both lanes, in the unsigned mode too (signed_imm_lanes: 0x00010001 *
     * 0x00010001 + #0x3f gave 0x00400040, + #0x40 0xffc1ffc1).
     */
    if (op1 == 0x15) {
        g1 = b1 == B_IMM && F(i, 43, 43) ? (uint32_t)sext32(g1, 7) : g1;
        g2 = b2 == B_IMM && F(i, 39, 38) != 0 ? (uint32_t)sext32(g2, 7) : g2;
    } else if (op1 == 0x14) {
        /*
         * The byte forms (S2FORM, bits 41..40) take source 2's 7-bit immediate zero-extended
         * in form 1 and sign-extended in form 2, in both lanes: on the DevKit
         * 1 * 1 + #0x19 gave 0x001a001a and + #0x7f
         * 0x00800080 in form 1, + #0x7f 0x00000000 in form 2. Vertex programs can address
         * with the form 1 immediate (`i16mad a0, ..., #n`). Source 1's byte forms with an
         * immediate, form 3's and form 2's upper byte are unmeasured.
         */
        if ((b1 == B_IMM && F(i, 39, 38)) ||
            (b2 == B_IMM && (F(i, 41, 40) == 3 || (F(i, 41, 40) == 2 && F(i, 37, 37))))) {
            return sgx_stop(s, t, "i16mad immediate in a byte form", i);
        }
        g1 = b1 == B_IMM ? ((uint32_t)sext32(g1, 7) & 0xffff) * 0x10001 : g1;
        g2 = b2 == B_IMM ? ((F(i, 41, 40) == 1 ? g2 & 0x7f : (uint32_t)sext32(g2, 7)) & 0xffff) *
                               0x10001
                         : g2;
    }
    switch (op1) {
    case 0x15:                                  /* i32mad: 16 x 16 + 32 */
        if (F(i, 46, 44) || F(i, 42, 42) || F(i, 56, 56) || F(i, 53, 52) || F(i, 39, 38) == 3) {
            return sgx_stop(s, t, "i32mad variant", i);
        }
        s0 = F(i, 43, 43) ? (int16_t)g0 : (int32_t)(g0 & 0xffff);
        s1 = F(i, 43, 43) ? (int16_t)g1 : (int32_t)(g1 & 0xffff);
        /*
         * Source 2's type: 0 the low 16 bits zero-extended, 1
         * sign-extended, 2 all 32. The DevKit's S16 #0x7f added -1 and Z16 #0x7f 127; the
         * register forms follow the names, unmeasured.
         */
        g2 = F(i, 39, 38) == 0 ? g2 & 0xffff : F(i, 39, 38) == 1 ? (uint32_t)(int16_t)g2 : g2;
        v = (uint32_t)((int64_t)s0 * s1) + g2;
        break;
    case 0x14:                                  /* i16mad; assumed: src2_neg subtracts */
        /* The byte forms are measured in the modes that do not saturate only. */
        if (F(i, 46, 44) || F(i, 56, 56) || (F(i, 41, 38) && (F(i, 43, 42) & 1))) {
            return sgx_stop(s, t, "i16mad variant", i);
        }
        /*
         * Two 16-bit lanes, no carry between them: on the DevKit signed
         * 0x89abcdef * 0x0f0f1234 + 0x00018005 gave 0x16062291.
         */
        v = 0;
        for (unsigned lane = 0; lane < 32; lane += 16) {
            if (F(i, 43, 42) & 2) {
                s0 = (int16_t)(g0 >> lane), s1 = (int16_t)(g1 >> lane), s2 = (int16_t)(g2 >> lane);
            } else {
                s0 = (g0 >> lane) & 0xffff, s1 = (g1 >> lane) & 0xffff, s2 = (g2 >> lane) & 0xffff;
            }
            /*
             * S1FORM (39..38) and S2FORM (41..40): 1 a byte of the lane zero-extended, 2
             * sign-extended, 3 less 128; SEL1H (52) and SEL2H (37) take its upper byte. On
             * the DevKit (ima16_forms) r7 = 0x80fe7f03 added as 00ff0004, 00810080 (upper),
             * ffff0004, ff810080, 007fff84 and 00010000 to 1 * 1, and multiplied as 00fe0003,
             * 0080007f, fffe0003 and 007eff83.
             */
            s1 = ima16_byte_form(s1, F(i, 39, 38), F(i, 52, 52));
            s2 = ima16_byte_form(s2, F(i, 41, 40), F(i, 37, 37));
            int64_t r = F(i, 53, 53) ? (int64_t)s0 * s1 - s2 : (int64_t)s0 * s1 + s2;

            /* Modes 1 and 3 saturate each lane: 0xffff * 0xffff + r6 gave ffffffff on the DevKit. */
            if (F(i, 43, 42) == 1) {
                r = r < 0 ? 0 : r > 0xffff ? 0xffff : r;
            } else if (F(i, 43, 42) == 3) {
                r = r < -0x8000 ? -0x8000 : r > 0x7fff ? 0x7fff : r;
            }
            v |= ((uint32_t)r & 0xffff) << lane;
        }
        break;
    default:                                    /* i32mad2: IMA32 step 1 */
        /*
         * SGX543 multiplies 32 x 16 + 32: step 1
         * (STEP, bits 53..52, = 0) is src0 * low 16 bits of src1 + src2 and step 2 adds
         * src0 * the high half. The DevKit gave 0x0b622291 for
         * 0x89abcdef, 0x0f0f1234, 0x00018005. Step 2 is shifted so
         * that the two steps make a 32 x 32 product: alone it gave 0x1d0d8005, and after
         * step 1 0xa1572291.
         */
        if (F(i, 53, 52) > 1 || F(i, 46, 44) || F(i, 40, 40)) {
            return sgx_stop(s, t, "i32mad2 variant", i);
        }
        v = F(i, 53, 52) ? (g0 * (g1 >> 16) << 16) : g0 * (g1 & 0xffff);
        v += F(i, 39, 39) ? -g2 : g2;
        break;
    }
    if (!sgx_put(s, t, dest_banks[F(i, 51, 51)][F(i, 33, 32)], F(i, 27, 21), v)) {
        return sgx_stop(s, t, "multiply-add destination", i);
    }
    if (F(i, 50, 50)) {
        sgx_end_phase(s, t);
    }
    return true;
}

/*
 * lock #n and release #n enter and leave a critical section, n in its mutex number
 * field. A thread locking a
 * mutex another thread holds waits at the instruction until it is released; that the
 * wait is a USSE thread waiting state, like its hazards (GPU User's Guide), is inferred
 * from the name. Locking is not recursive: the firmware's fault paths (A 0x0000 after
 * MKTC_ZEROPC, 0x047f and 0x066b) branch without a link to lock #0, nop, lock #0 (A
 * 0x0f12, B 0x229a), which only makes sense as the thread stopping itself for good.
 */
static bool sgx_mutex(Psp2Sgx *s, SgxThread *t, uint32_t lo, uint32_t here)
{
    /* Atomic: the software ISP's tile workers run threads of their own. */
    uint32_t *owner = &s->mutex_owner[F(lo, 7, 4)];
    uint32_t held;

    if (lo & 1) {
        held = qatomic_cmpxchg(owner, t->id, 0);
        if (held != t->id) {
            qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: thread %u releases mutex %u held by %u\n",
                          t->id, F(lo, 7, 4), held);
        }
        return true;
    }
    if (qatomic_cmpxchg(owner, 0, t->id)) {
        t->pc = here;
        sgx_exec(s)->blocked = true;
    }
    return true;
}

/* The special class, op1 = 0x1F. */
static bool sgx_special(Psp2Sgx *s, SgxThread *t, uint64_t i, uint32_t here)
{
    uint32_t hi = i >> 32, lo = (uint32_t)i;
    unsigned cat = F(hi, 21, 20), sub = F(hi, 26, 24);
    uint32_t v, s0, s1, s2, index;
    unsigned b1, b2;
    int take;

    if (cat == 0 && !F(hi, 22, 22)) {                         /* flow control */
        unsigned flow = F(hi, 8, 6);

        if (flow == 5) {                                        /* nop */
            if (F(hi, 18, 18)) {
                sgx_end_phase(s, t);
            }
            return true;
        }
        take = sgx_pred(t, sub, true);
        if (take <= 0) {
            return take == 0 || sgx_stop(s, t, "predicate pn", i);
        }
        switch (flow) {
        case 0:
        case 1:
            if (F(hi, 19, 19)) {
                return sgx_stop(s, t, "branch exception", i);
            }
            if (F(hi, 9, 9)) {
                t->lnk = here + 1;
            }
            t->pc = flow == 0 ? lo & 0xfffff : (here + sext32(lo & 0xfffff, 20)) & 0xfffff;
            return true;
        case 2:                                                 /* lapc */
            t->pc = t->lnk;
            return true;
        case 3:                                                 /* setl: link = source 1 */
            if (!sgx_get(s, t, src12_banks[F(hi, 17, 17)][F(lo, 31, 30)], F(lo, 13, 7), &t->lnk)) {
                return sgx_stop(s, t, "setl source", i);
            }
            return true;
        case 4:                                                 /* savl: destination = link */
            if (!sgx_put(s, t, dest_banks[F(hi, 19, 19)][F(hi, 1, 0)], F(lo, 27, 21), t->lnk)) {
                return sgx_stop(s, t, "savl destination", i);
            }
            return true;
        }
        return sgx_stop(s, t, "flow control operation", i);
    }
    if (cat == 0) {                                             /* OTHER2: phas */
        if (sub != 2) {
            return sgx_stop(s, t, "OTHER2 operation", i);
        }
        if (F(hi, 23, 23)) {
            /*
             * sprvv: the next phase is the supervisor vector. Assumed to be core 0's USE_SPRV, the
             * core whose pipe runs the microkernel; its code returns with a phas.end whose address
             * gpuinit patched to the instruction after the sprvv.
             */
            t->next_phase = s->regs[(SGX_CORE_BANK(0) + SGX_USE_SPRV) / 4] & 0xfffff;
        } else if (F(hi, 18, 18)) {
            t->next_phase = F(hi, 10, 8) == 7 ? -1 : (int32_t)(lo & 0xfffff);
        } else {
            return sgx_stop(s, t, "phas with register operands", i);
        }
        if (F(hi, 19, 19)) {
            sgx_end_phase(s, t);
        }
        return true;
    }
    if (cat == 1) {
        /*
         * MOE control only changes repeated instructions. SMLSI is kept for the ones
         * modelled (sgx_vector()); the others are ignored as before.
         */
        if (sub == 2 && !F(hi, 19, 19)) {
            t->moe_set = true;
            t->moe_inc[0] = lo >> 24;           /* DINC */
            t->moe_inc[1] = lo >> 16;           /* S0INC */
            t->moe_inc[2] = lo >> 8;            /* S1INC */
            t->moe_inc[3] = lo;                 /* S2INC */
            /* DUSESWIZ is bit 3, S0 bit 2, S1 bit 1, S2 bit 0. */
            t->moe_useswiz = (F(hi, 3, 3) << 0) | (F(hi, 2, 2) << 1) | (F(hi, 1, 1) << 2) |
                             (F(hi, 0, 0) << 3);
        }
        return true;
    }
    if (cat == 3) {
        /*
         * ATST8 with feedback, as the GXM compiler emits it for a discard: the pixel passes
         * where the SPRED predicate holds (0 is refused, 1 p0, 2 p1, 3 !p0) and source 0's
         * alpha passes the alpha test of ISP feedback word 0, which source 1 names (SGX543
         * layout: AREF 31..24, ACMPMODE 15..13,
         * DWDISABLE bit 3); the ISP takes the result as punch-through feedback. psp2cgc's word
         * is 0xE000, ALWAYS. On the DevKit (with source 0 pa0, which held
         * F32 red 0 in its first phase) NEVER and
         * GREATER c0 killed every pixel, LESS 40 and EQUAL 00 kept the predicate's pixels and
         * EQUAL 3c killed them all: the compared value is 0 and the test is value CMP AREF.
         * Which byte of source 0 it reads is not settled by that (every byte was 0); the
         * top one, where SOP2 keeps alpha, is taken. DWDISABLE left depth written, so it is
         * ignored. The destination takes source 0 (discard_f names pa0 for both).
         * SYNCS, C10, PDSTENABLE, TWOSIDED, OPTDWD and
         * DISABLEFEEDBACK are not modelled and fail closed.
         */
        SgxExec *e = sgx_exec(s);
        const unsigned spred = F(hi, 10, 9);
        const unsigned thread = t >= e->thread && t < e->thread + SGX_MAX_THREADS ?
                                t - e->thread : SGX_MAX_THREADS;
        uint32_t colour, feedback;
        unsigned alpha, aref;
        bool pass;

        if (sub != 1 || !spred || (hi & 0x00c00078)) {
            return sgx_stop(s, t, "visibility test operation", i);
        }
        if (!sgx_get(s, t, src0_banks[F(hi, 19, 19)][F(hi, 2, 2)], F(lo, 20, 14), &colour) ||
            !sgx_get(s, t, src12_banks[F(hi, 17, 17)][F(lo, 31, 30)], F(lo, 13, 7),
                     &feedback)) {
            return sgx_stop(s, t, "ATST8 source", i);
        }
        alpha = colour >> 24;
        aref = feedback >> 24;
        switch (F(feedback, 15, 13)) {
        case 0:  pass = false; break;
        case 1:  pass = alpha < aref; break;
        case 2:  pass = alpha == aref; break;
        case 3:  pass = alpha <= aref; break;
        case 4:  pass = alpha > aref; break;
        case 5:  pass = alpha != aref; break;
        case 6:  pass = alpha >= aref; break;
        default: pass = true; break;
        }
        if (!sgx_put(s, t, dest_banks[0][F(hi, 1, 0)], F(lo, 27, 21), colour)) {
            return sgx_stop(s, t, "ATST8 destination", i);
        }
        if (thread < SGX_MAX_THREADS && !(pass && sgx_pred(t, spred, false))) {
            e->thread_killed[thread] = 1;
        }
        if (F(hi, 18, 18)) {
            sgx_end_phase(s, t);
        }
        return true;
    }
    if (cat != 2) {
        return sgx_stop(s, t, "visibility test operation", i);
    }
    switch (sub) {
    case 0:                             /* idf: the thread's stores reach the SLC */
        sgx_slc_fence(s, t);
        return true;
    case 1:                             /* wdf: loads here are immediate */
    case 7:                             /* wop */
        return true;
    case 5:                             /* lock / release */
        return sgx_mutex(s, t, lo, here);
    case 2:                             /* setm: attach a monitor to the task just emitted */
        sgx_exec_lock(s);
        if (s->pds_count) {
            s->pds_monitor[(s->pds_head + s->pds_count - 1) % SGX_MAX_PDS] = F(lo, 3, 0);
        } else {
            qemu_log_mask(LOG_UNIMP, "psp2.sgx: setm #%u with no task queued\n", F(lo, 3, 0));
        }
        sgx_exec_unlock(s);
        return true;
    case 3:                             /* emit */
        if (F(hi, 15, 14) == 0) {       /* SGX543 unified-store EMITPIX */
            unsigned banks[3] = {
                src0_banks[F(hi, 19, 19)][F(hi, 2, 2)],
                src12_banks[F(hi, 17, 17)][F(lo, 31, 30)],
                src12_banks[F(hi, 16, 16)][F(lo, 29, 28)]
            };
            unsigned numbers[3] = { F(lo, 20, 14), F(lo, 13, 7), F(lo, 6, 0) };
            SgxExec *e = sgx_exec(s);
            uint32_t words[6];

            if (e->pbe_pending) {
                return sgx_stop(s, t, "PBE command awaits pixel writeback", i);
            }
            for (unsigned k = 0; k < 3; k++) {
                if (banks[k] == B_IMM) {
                    /* Only zero immediate pairs are established by the EOR
                     * program. Do not guess extension rules for other values. */
                    if (numbers[k]) {
                        return sgx_stop(s, t, "nonzero immediate PBE pair", i);
                    }
                    words[k * 2] = words[k * 2 + 1] = 0;
                } else if (numbers[k] >= SGX_NREG / 2 ||
                           !sgx_get(s, t, banks[k], numbers[k] * 2, &words[k * 2]) ||
                           !sgx_get(s, t, banks[k], numbers[k] * 2 + 1, &words[k * 2 + 1])) {
                    return sgx_stop(s, t, "PBE source pair", i);
                }
            }
            memcpy(e->pbe_words, words, sizeof(words));
            e->pbe_sideband = (F(hi, 23, 22) << 12) | (F(hi, 8, 3) << 6) | F(lo, 27, 22);
            e->pbe_flags = F(lo, 21, 21) | (F(hi, 1, 0) << 1);
            e->pbe_pending = 1;
            /* FREEP releases a pixel partition, not the USSE task. END is
             * independent and ends the phase only when explicitly encoded. */
            if (F(hi, 18, 18)) {
                sgx_end_phase(s, t);
            }
            return true;
        }
        if (sgx_exec(s)->ta_executing && F(hi, 15, 14) == 1 && !F(hi, 12, 12)) {
            if (!s->ta_export_words || s->ta_export_words > SGX_NREG) {
                return sgx_stop(s, t, "invalid MTE state export size", i);
            }
            if (t->o[0] == 0x2000) {
                /* Terminate state is consumed by the stream boundary, never a
                 * material update for subsequent geometry. */
            } else if (!sgx_merge_mte(s, t->o, s->ta_export_words)) {
                return sgx_stop(s, t, "unsupported MTE state update", i);
            }
            if (F(hi, 16, 16)) {
                sgx_end_phase(s, t);
            }
            return true;
        }
        if (sgx_exec(s)->ta_executing && F(hi, 15, 14) == 1 && F(hi, 13, 12) == 1) {
            /*
             * EMITVTX: the vertex task hands its output
             * buffer to the MTE, which takes the words OUTSELECTS names (VTXSIZE); INCP
             * (bits 1..0) and FREEP release the output partition.
             */
            memcpy(s->ta_vertex_out, t->o, sizeof(s->ta_vertex_out));
            s->ta_vertex_emitted = true;
            if (F(hi, 18, 18)) {
                sgx_end_phase(s, t);
            }
            return true;
        }
        if (F(hi, 15, 14) != 2) {
            return sgx_stop(s, t, "emit to a target other than the PDS", i);
        }
        /* Emit sources count in halves on the SGX543. */
        b1 = src12_banks[F(hi, 17, 17)][F(lo, 31, 30)];
        b2 = src12_banks[F(hi, 16, 16)][F(lo, 29, 28)];
        if (!sgx_get(s, t, src0_banks[F(hi, 19, 19)][F(hi, 2, 2)], F(lo, 20, 14) * 2, &s0) ||
            !sgx_get(s, t, b1, F(lo, 13, 7) * (b1 == B_IMM ? 1 : 2), &s1) ||
            !sgx_get(s, t, b2, F(lo, 6, 0) * (b2 == B_IMM ? 1 : 2), &s2)) {
            return sgx_stop(s, t, "emit source", i);
        }
        /*
         * The emit sideband is bits 0..13 of the task's PDS sideband word 3:
         * the USE data master, the pipe and the sequential dependency, or the emitting
         * thread's own pipe.
         */
        uint32_t sideband = F(hi, 23, 22) << 12 | F(hi, 8, 3) << 6 | F(lo, 27, 22);
        const SgxExec *e = sgx_exec(s);
        unsigned thread = t >= e->thread && t < e->thread + SGX_MAX_THREADS ?
                          t - e->thread : SGX_MAX_THREADS;
        unsigned core = thread < SGX_MAX_THREADS ? e->thread_core[thread] : 0;

        if (sideband & SGX_PDSSB3_CURRENT_PIPE) {
            sideband = (sideband & ~SGX_PDSSB3_PIPE_MASK) |
                       (thread < SGX_MAX_THREADS ? e->thread_pipe[thread] : 0) <<
                       SGX_PDSSB3_PIPE_SHIFT;
        }
        sgx_exec_lock(s);
        sgx_queue_pds(s, s1 << 4, (s0 >> 23) & 0x1f, s2, 0, core, sideband);
        sgx_exec_unlock(s);
        return true;
    case 4:                             /* limm */
        take = sgx_pred(t, F(hi, 11, 9), true);
        if (take <= 0) {
            return take == 0 || sgx_stop(s, t, "predicate pn", i);
        }
        v = (((((hi & 0x1f0) << 3) | (hi & 0xfffff000)) << 14) | (lo & 0x1fffff));
        if (!sgx_put(s, t, dest_banks[F(hi, 19, 19)][F(hi, 1, 0)], F(lo, 27, 21), v)) {
            return sgx_stop(s, t, "limm destination", i);
        }
        if (F(hi, 18, 18)) {
            sgx_end_phase(s, t);
        }
        return true;
    case 6:                             /* ldr / str: SGX control registers */
        if (F(hi, 15, 12)) {
            return sgx_stop(s, t, "ldr/str repeat", i);
        }
        if (F(hi, 16, 16) && F(lo, 29, 28) == 2) {
            index = F(lo, 6, 0) | F(lo, 20, 14) << 7 | F(hi, 5, 2) << 14;
        } else if (!sgx_get(s, t, src12_banks[F(hi, 16, 16)][F(lo, 29, 28)], F(lo, 6, 0), &index)) {
            return sgx_stop(s, t, "ldr/str register number", i);
        }
        if (index * 4 >= SGX_SIZE) {
            return sgx_stop(s, t, "ldr/str register out of range", i);
        }
        if (F(hi, 19, 19)) {
            take = sgx_pred(t, F(hi, 10, 9), false);
            if (!take) {
                return true;
            }
            if (!sgx_get(s, t, src12_banks[F(hi, 17, 17)][F(lo, 31, 30)], F(lo, 13, 7), &v)) {
                return sgx_stop(s, t, "str source", i);
            }
            sgx_exec_lock(s);
            sgx_reg_write(s, index * 4, v, false);
            sgx_exec_unlock(s);
            return true;
        }
        if (index * 4 == SGX_MASTER_SLC_EVENT_STATUS) {
            sgx_slc_update(s);
        }
        v = sgx_globcom_read(s, index * 4, qatomic_read(&s->regs[index]));
        if (!sgx_put(s, t, F(hi, 7, 7) ? B_PA : B_R, F(lo, 27, 21), v)) {
            return sgx_stop(s, t, "ldr destination", i);
        }
        return true;
    }
    return sgx_stop(s, t, "special operation", i);
}

/*
 * Whether an instruction an invalid instance skips (SKIPINV) ends the phase all the same.
 * END (word bit 50) belongs to the task, not to one instance, and compilers
 * end fragment programs on a SKIPINV|END SOP2 blend.
 * Without this, an invalid instance ran on past the program into whatever code followed.
 * In Android's first render that was an end-of-tile program uploaded right after the
 * shader; the instance's EMITPIX left a PBE command pending and the tile's own
 * end-of-tile task then stopped ("PBE command awaits pixel writeback"). That the hardware
 * ends the task here is inferred from those programs, not measured. Bit 50 is END where
 * the executing path takes it: the vector decoder's own flag, SOP2/SOPWM, the bitwise and
 * integer multiply-add classes and LIMM. It is the test flags in VTST and S0BEXT in the
 * texture samples and the loads and stores.
 */
static bool sgx_skipped_end(uint64_t insn)
{
    const uint32_t hi = insn >> 32;

    switch (insn >> 59) {
    case 0x00 ... 0x08: {
        Error *err = NULL;
        const SgxVecCached *cached = sgx_vec_cached(insn, NULL, &err);

        error_free(err);
        return cached->count && cached->vec->end;
    }
    case 0x0a ... 0x0e:
    case 0x10:
    case 0x12:
    case 0x14:
    case 0x15:
    case 0x1a:
        return (hi >> 18) & 1;
    case 0x1f:                                      /* LIMM */
        return ((hi >> 20) & 3) == 2 && ((hi >> 24) & 7) == 4 && ((hi >> 18) & 1);
    default:
        return false;
    }
}

/*
 * Pixel programs compiled for a quad: the software ISP's fast path for straight-line programs
 * of the forms below, each instruction decoded once instead of once for every instance. The
 * interpreter runs every other program. What a compiled program does is what the interpreter
 * would: the vector operations run through sgx_vec_execute() and SOP2 through the helpers
 * sgx_sop() uses, SKIPINV skips an invalid instance's instructions, and the program ends at
 * its first END. Predicates stay zero, since no instruction that sets one is taken, so a
 * predicated operation either always runs or never does. The registers are those of a thread
 * just started, zero but for what the ISP fills in; the program's footprint tells which words
 * it can reach, and only those need clearing.
 */
#define SGX_QUAD_INSNS 16

enum { SGX_QUAD_NOP, SGX_QUAD_VEC, SGX_QUAD_SOP };

typedef struct SgxQuadOp {
    uint8_t kind;
    bool skipinv;
    union {
        SgxVecPlan plan;
        SgxSop sop;
    };
} SgxQuadOp;

struct SgxQuadProgram {
    uint32_t va;                        /* of the first instruction */
    unsigned count;                     /* instructions, the last one ending the program */
    bool shared_writes;                 /* an instruction writes SA, shared by the instances */
    unsigned words[3];                  /* r, o and pa words from 0 it may read or write */
    uint64_t insn[SGX_QUAD_INSNS];
    SgxQuadOp op[SGX_QUAD_INSNS];
};

static uint32_t sgx_quad_va(Psp2Sgx *s, unsigned cbase, uint32_t pc)
{
    return sgx_code_base(s, 0, cbase) + pc * 8;
}

/* The words from 0 of r, o or pa an operand reaches: false for a bank the quad cannot take. */
static bool sgx_quad_operand(SgxQuadProgram *p, const SgxVecOperand *op, bool dest)
{
    const unsigned last = op->number + (op->u8 || (dest && op->norm8) ? 0 : op->f16 ? 1 : 3);

    switch (op->bank) {
    case SGX_VEC_TEMP:
    case SGX_VEC_OUTPUT:
    case SGX_VEC_PRIMARY:
        p->words[op->bank] = MAX(p->words[op->bank], MIN(last + 1, SGX_NREG));
        return true;
    case SGX_VEC_SECONDARY:
    case SGX_VEC_INTERNAL:
        return true;
    case SGX_VEC_CONSTANT:
        return !dest;
    default:
        return false;
    }
}

/* The sources vec_compute() reads for each operation. */
static unsigned sgx_quad_sources(const SgxVecInsn *vec)
{
    unsigned used = 0;

    switch (vec->op) {
    case SGX_VEC_MOV:
        for (unsigned lane = 0; lane < 4; lane++) {
            if (vec->mask & (1u << lane)) {
                used |= 1u << vec->source[lane];
            }
        }
        return used;
    case SGX_VEC_MOVC:
    case SGX_VEC_MAD:
        return 7;
    case SGX_VEC_RSQ:
    case SGX_VEC_RCP:
    case SGX_VEC_LOG:
    case SGX_VEC_EXP:
        return 1;
    default:
        return 3;
    }
}

static bool sgx_quad_vector(SgxQuadProgram *p, SgxQuadOp *op, uint64_t insn, bool *end)
{
    static const unsigned words[4] = { 124, SGX_NREG, SGX_NREG, SGX_NREG };
    uint32_t scratch[4][SGX_NREG] = { { 0 } }, internal[16] = { 0 };
    SgxVecRegisters regs = {
        .bank = { scratch[0], scratch[1], scratch[2], scratch[3] },
        .words = { words[0], words[1], words[2], words[3] },
        .internal = internal,
    };
    SgxVecInsn vec[SGX_VEC_OPS];
    Error *err = NULL;
    unsigned count;
    bool ok;

    /* The repeated forms sgx_vector() routes elsewhere; a VMOV's needs an SMLSI first. */
    if ((insn >> 59) == 0x08 && F(insn >> 32, 15, 12) && F(insn >> 32, 11, 9) != 0) {
        return false;
    }
    op->kind = SGX_QUAD_VEC;
    count = sgx_vec_decode(insn, vec, &err);
    error_free(err);
    err = NULL;
    if (!count) {
        return false;
    }
    for (unsigned n = 0; n < count; n++) {
        const unsigned used = sgx_quad_sources(&vec[n]);

        if (!sgx_quad_operand(p, &vec[n].dest, true)) {
            return false;
        }
        for (unsigned k = 0; k < 3; k++) {
            if ((used & (1u << k)) && !sgx_quad_operand(p, &vec[n].src[k], false)) {
                return false;
            }
        }
    }
    /* What could stop an instance depends on the operands alone: find it once, here. */
    ok = sgx_vec_execute(vec, count, &regs, &err);
    error_free(err);
    if (!ok || !sgx_vec_plan(vec, count, words, &op->plan)) {
        return false;
    }
    if (vec[0].predicate >= 0 && !vec[0].negate_predicate) {
        /* p = 0: never runs. An END on it would end only the instances that skip it. */
        if (vec[0].end) {
            return false;
        }
        op->kind = SGX_QUAD_NOP;
    }
    *end = vec[0].end;
    return true;
}

static bool sgx_quad_special(uint64_t insn, bool *end)
{
    const uint32_t hi = insn >> 32;
    const unsigned cat = F(hi, 21, 20), sub = F(hi, 26, 24);

    if (cat == 0 && !F(hi, 22, 22)) {
        *end = F(hi, 18, 18);
        return F(hi, 8, 6) == 5;                                /* nop */
    }
    if (cat == 0) {
        /* phas with no next phase: the program's last */
        *end = F(hi, 19, 19);
        return sub == 2 && !F(hi, 23, 23) && F(hi, 18, 18) && F(hi, 10, 8) == 7;
    }
    *end = false;
    return cat == 2 && sub == 1;                                /* wdf */
}

SgxQuadProgram *sgx_quad_compile(Psp2Sgx *s, unsigned cbase, uint32_t pc)
{
    g_autofree SgxQuadProgram *p = g_new0(SgxQuadProgram, 1);

    p->va = sgx_quad_va(s, cbase, pc);
    for (unsigned n = 0; n < SGX_QUAD_INSNS && pc + n <= 0xfffff; n++) {
        SgxQuadOp *op = &p->op[n];
        bool end = false;
        uint64_t insn;

        if (!sgx_vread_insn(s, p->va + n * 8, &insn)) {
            return NULL;
        }
        p->insn[n] = insn;
        op->skipinv = sgx_skipinv(insn);
        switch (insn >> 59) {
        case 0x00 ... 0x08:
            if (!sgx_quad_vector(p, op, insn, &end)) {
                return NULL;
            }
            p->shared_writes |= op->kind == SGX_QUAD_VEC && sgx_vec_plan_writes_sa(&op->plan);
            break;
        case 0x10:
            if (sgx_sop_decode(insn, &op->sop)) {
                return NULL;
            }
            for (unsigned k = 0; k < 3; k++) {
                const unsigned bank = k < 2 ? op->sop.src_bank[k] : op->sop.dest_bank;
                const unsigned number = k < 2 ? op->sop.src[k] : op->sop.dest;

                if (bank != B_SA) {
                    p->words[bank] = MAX(p->words[bank], number + 1);
                }
            }
            op->kind = SGX_QUAD_SOP;
            p->shared_writes |= op->sop.dest_bank == B_SA;
            end = op->sop.end;
            break;
        case 0x1f:
            if (!sgx_quad_special(insn, &end)) {
                return NULL;
            }
            op->kind = SGX_QUAD_NOP;
            break;
        default:
            return NULL;
        }
        /* An invalid instance that skips an END ends there too (sgx_skipped_end). */
        if (end != sgx_skipped_end(insn) && op->skipinv) {
            return NULL;
        }
        if (end) {
            p->count = n + 1;
            return g_steal_pointer(&p);
        }
    }
    return NULL;
}

bool sgx_quad_current(Psp2Sgx *s, const SgxQuadProgram *p, unsigned cbase, uint32_t pc)
{
    if (sgx_quad_va(s, cbase, pc) != p->va) {
        return false;
    }
    for (unsigned n = 0; n < p->count; n++) {
        uint64_t insn;

        if (!sgx_vread_insn(s, p->va + n * 8, &insn) || insn != p->insn[n]) {
            return false;
        }
    }
    return true;
}

void sgx_quad_words(const SgxQuadProgram *p, unsigned words[3])
{
    memcpy(words, p->words, sizeof(p->words));
}

unsigned sgx_quad_steps(const SgxQuadProgram *p)
{
    return p->count;
}

/*
 * The four instances at once (sgx_vec_run4), for a program that leaves SA alone, where the
 * order in which the instances take an instruction cannot show.
 */
static void sgx_quad_run4(const SgxQuadProgram *p, SgxQuadRegs *q, uint32_t *sa,
                          const bool invalid[4])
{
    uint32_t *const regs[5] = { q->r, q->o, q->pa, NULL, q->fpi };
    unsigned valid = 0;

    for (unsigned k = 0; k < 4; k++) {
        valid |= !invalid[k] << k;
    }
    for (unsigned n = 0; n < p->count; n++) {
        const SgxQuadOp *op = &p->op[n];

        if (op->kind == SGX_QUAD_VEC) {
            sgx_vec_run4(&op->plan, regs, sa, op->skipinv ? valid : 0xf);
        } else if (op->kind == SGX_QUAD_SOP) {
            const SgxSop *sop = &op->sop;

            for (unsigned k = 0; k < 4; k++) {
                uint32_t first, second;

                if (invalid[k] && op->skipinv) {
                    continue;
                }
                first = sop->src_bank[0] == B_SA ? sa[sop->src[0]] :
                        regs[sop->src_bank[0]][sop->src[0] * 4 + k];
                second = sop->src_bank[1] == B_SA ? sa[sop->src[1]] :
                         regs[sop->src_bank[1]][sop->src[1] * 4 + k];
                regs[sop->dest_bank][sop->dest * 4 + k] = sgx_sop_blend(sop, first, second);
            }
        }
    }
}

/*
 * One instance after another, each instruction in instance order, as the interpreter's
 * threads take it: SA writes of one instance reach the next. The registers go instance-major
 * for the words the program reaches, and o's come back.
 */
static void sgx_quad_run1(const SgxQuadProgram *p, SgxQuadRegs *q, uint32_t *sa,
                          const bool invalid[4])
{
    /* Filled below as far as the program reaches; not zeroed on each call. */
    QEMU_UNINITIALIZED uint32_t words[4][3][SGX_NREG];
    QEMU_UNINITIALIZED uint32_t internal[4][16];
    uint32_t *const bank[3] = { q->r, q->o, q->pa };

    for (unsigned k = 0; k < 4; k++) {
        for (unsigned b = 0; b < 3; b++) {
            for (unsigned w = 0; w < p->words[b]; w++) {
                words[k][b][w] = bank[b][w * 4 + k];
            }
        }
        for (unsigned w = 0; w < 16; w++) {
            internal[k][w] = q->fpi[w * 4 + k];
        }
    }
    for (unsigned n = 0; n < p->count; n++) {
        const SgxQuadOp *op = &p->op[n];

        if (op->kind == SGX_QUAD_NOP) {
            continue;
        }
        for (unsigned k = 0; k < 4; k++) {
            uint32_t *const regs[5] = { words[k][0], words[k][1], words[k][2], sa, internal[k] };

            if (invalid[k] && op->skipinv) {
                continue;
            }
            if (op->kind == SGX_QUAD_VEC) {
                sgx_vec_run(&op->plan, regs);
            } else {
                const SgxSop *sop = &op->sop;

                regs[sop->dest_bank][sop->dest] =
                    sgx_sop_blend(sop, regs[sop->src_bank[0]][sop->src[0]],
                                  regs[sop->src_bank[1]][sop->src[1]]);
            }
        }
    }
    for (unsigned k = 0; k < 4; k++) {
        for (unsigned w = 0; w < p->words[1]; w++) {
            q->o[w * 4 + k] = words[k][1][w];
        }
    }
}

void sgx_quad_run(const SgxQuadProgram *p, SgxQuadRegs *q, uint32_t *sa, const bool invalid[4])
{
    if (p->shared_writes) {
        sgx_quad_run1(p, q, sa, invalid);
    } else {
        sgx_quad_run4(p, q, sa, invalid);
    }
}

/* The OTHER2 phas: op1 0x1F, category 0 with bit 22, operation 2 (sgx_special()). */
bool sgx_insn_is_phas(uint64_t insn)
{
    uint32_t hi = insn >> 32;

    return (insn >> 59) == 0x1f && F(hi, 21, 20) == 0 && F(hi, 22, 22) && F(hi, 26, 24) == 2;
}

bool sgx_fetch(Psp2Sgx *s, const SgxThread *t, uint64_t *insn)
{
    uint32_t base = sgx_code_base(s, sgx_thread_core(s, t), t->cbase);

    return sgx_vread_insn(s, base + t->pc * 8, insn);
}

void sgx_step(Psp2Sgx *s, SgxThread *t)
{
    uint64_t insn;

    if (!sgx_fetch(s, t, &insn)) {
        sgx_stop(s, t, "fetch outside the SGX MMU", 0);
        return;
    }
    sgx_step_insn(s, t, insn);
}

void sgx_step_insn(Psp2Sgx *s, SgxThread *t, uint64_t insn)
{
    uint32_t here = t->pc;
    unsigned op1;

    sgx_usse_trace(t, insn);

    t->pc = here + 1;
    if (t->invalid && sgx_skipinv(insn)) {
        if (sgx_skipped_end(insn)) {
            sgx_end_phase(s, t);
        }
        return;
    }
    op1 = insn >> 59;
    switch (op1) {
    case 0x00 ... 0x08:
        sgx_vector(s, t, insn);
        break;
    case 0x09:
        sgx_vtst(s, t, insn);
        break;
    case 0x0f:
        sgx_vtstmsk(s, t, insn);
        break;
    case 0x0a ... 0x0e:
        sgx_vbw(s, t, insn);
        break;
    case 0x10:
    case 0x12:
        sgx_sop(s, t, insn);
        break;
    case 0x14:
        sgx_imad(s, t, insn, op1);
        break;
    case 0x15:
        if ((insn & 0xf800833800000000ULL) != 0xa800000000000000ULL) {
            sgx_stop(s, t, "unmatched instruction", insn);
            break;
        }
        sgx_imad(s, t, insn, op1);
        break;
    case 0x1a:
        if ((insn & 0xf8000c7800000000ULL) != 0xd000000000000000ULL) {
            sgx_stop(s, t, "unmatched instruction", insn);
            break;
        }
        sgx_imad(s, t, insn, op1);
        break;
    case 0x1c:
        sgx_smp(s, t, insn);
        break;
    case 0x1d:
    case 0x1e:
        sgx_vldst(s, t, insn);
        break;
    case 0x1f:
        sgx_special(s, t, insn, here);
        break;
    default:
        sgx_stop(s, t, "instruction class not modelled", insn);
        break;
    }
}
