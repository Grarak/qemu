/* Vita SGX programmable task dispatch and TA input assembly. */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "qemu/sockets.h"
#include "qemu/cutils.h"
#include "system/address-spaces.h"
#include "psp2-sgx-internal.h"

static const uint16_t sgx_service_event_reg[4] = {
    SGX_USE0_SERV_EVENT, SGX_USE1_SERV_EVENT,
    SGX_USE2_SERV_EVENT, SGX_USE3_SERV_EVENT,
};

static SgxThread *sgx_new_thread(Psp2Sgx *s, unsigned core)
{
    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        if (!s->thread[n].active) {
            SgxThread *t = &s->thread[n];

            memset(t, 0, sizeof(*t));
            t->active = 1;
            t->next_phase = -1;
            t->id = ++s->next_id;
            if (core && core <= SGX_NCORES) {
                unsigned selected = 0;
                uint32_t bank = SGX_CORE_BANK(core - 1);

                for (unsigned pipe = 0; pipe < ARRAY_SIZE(sgx_service_event_reg); pipe++) {
                    if (s->regs[(bank + sgx_service_event_reg[pipe]) / 4] &
                        SGX_SERV_EVENT_EMPTY) {
                        selected = pipe;
                        break;
                    }
                }
                s->thread_core[n] = core;
                s->thread_pipe[n] = selected;
                uint32_t *service = &s->regs[(bank + sgx_service_event_reg[selected]) / 4];
                /* COUNT is a wrapping dispatch counter.  The host recovery
                 * timer reads it to prove that EDM timer tasks are being
                 * scheduled; EMPTY independently describes live occupancy. */
                *service = ((*service + 1) & SGX_SERV_EVENT_COUNT);
                if (core == 1) {
                    s->regs[sgx_service_event_reg[selected] / 4] = *service;
                }
                TRACE(s, "SGX      event service core %u pipe %u busy count=%u\n",
                      core - 1, selected, *service & SGX_SERV_EVENT_COUNT);
            }
            return t;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: no free USSE thread\n");
    return NULL;
}

/*
 * One PDS program run: data rows of two dwords interleaved between ds0 and ds1,
 * code after the data. The forms in the Vita's event and task programs are modelled: movs to
 * DOUTU (start a USSE task), DOUTA (primary attribute), DOUTD (DMA load into the secondary
 * attributes), mov32, the tests, branches, call/return, the logic and shift operations.
 */
bool sgx_run_pds(Psp2Sgx *s, uint32_t exec, uint32_t units, uint32_t ir0, uint32_t ir1,
                 uint32_t monitor, unsigned core, bool if0, bool if1,
                 uint32_t *task, SgxPixelInputs *pixel)
{
    uint32_t ds[2][64] = { { 0 } }, pa[SGX_NREG] = { 0 }, stack[8];
    uint32_t w, code = exec + 16 * units, src[4], out[4], v, a, b, reg[3] = { ir0, ir1, 0 };
    bool p[3] = { 0 }, aluz = false, alun = false, cond;
    unsigned pc = 0, sp = 0, row, steps;

    if (units > 32) {
        return false;
    }
    for (row = 0; row < units * 4; row++) {
        if (!sgx_vread(s, exec + 4 * row, 4, &w, "PDS data")) {
            return false;
        }
        ds[(row % 4) < 2 ? 0 : 1][2 * (row / 4) + (row % 2)] = w;
    }
    for (steps = 0; steps < 10000; steps++) {
        unsigned inst, typ, cc;

        if (!sgx_vread(s, code + 4 * pc, 4, &w, "PDS code")) {
            return false;
        }
        inst = w >> 30;
        typ = (w >> 27) & 7;
        cc = (w >> 24) & 7;
        cond = cc == 7 ? true : cc < 3 ? p[cc] : cc == 3 ? if0 : cc == 4 ? if1 :
               cc == 5 ? aluz : alun;
        if (inst == 2 && typ >= 2 && typ <= 4 && (w >> 23) & 1) {
            cond = !cond;
        }
        pc++;
        if (!cond && !(inst == 2 && typ == 6)) {
            continue;
        }
        if (inst == 0 && (typ == 0 || typ == 5)) {                  /* movs, movsa */
            unsigned s1 = (w >> 18) & 0x1f, s2 = (w >> 12) & 0x1f, dest = w & 0xf;

            src[0] = (w >> 23) & 1 ? (s1 < 3 ? reg[s1] : 0) : ds[0][2 * s1];
            src[1] = (w >> 23) & 1 ? 0 : ds[0][2 * s1 + 1];
            src[2] = (w >> 17) & 1 ? (s2 < 3 ? reg[s2] : 0) : ds[1][2 * s2];
            src[3] = (w >> 17) & 1 ? 0 : ds[1][2 * s2 + 1];
            out[0] = src[(w >> 10) & 3];
            out[1] = src[(w >> 8) & 3];
            out[2] = src[(w >> 6) & 3];
            out[3] = src[(w >> 4) & 3];
            if (pixel && typ == 0 && dest == 4) {
                if (pixel->textures++) {
                    return false;
                }
                for (unsigned n = 0; n < 4; n++) {
                    pixel->texture[n] = src[(n + ((w & (1u << 11)) ? 2 : 0)) % 4];
                }
                pixel->conversion = (w >> 4) & 3;
                pixel->minpack = w & 64;
                continue;
            }
            if (pixel && typ == 0 && dest == 2) {
                if (pixel->iterators++) {
                    return false;
                }
                pixel->iterator[0] = out[0]; pixel->iterator[1] = out[1];
                pixel->iterator[2] = src[2]; pixel->iterator[3] = src[3];
                pixel->tag_words = 1 + ((w >> 6) & 3);
                pixel->iterator_words = 1 + ((w >> 4) & 3);
                continue;
            }
            if (dest == 5) {                                        /* DOUTU */
                if (task) {
                    if (task[3]++) {
                        s->ta_failed = true;
                        return false;
                    }
                    memcpy(task, out, 3 * sizeof(uint32_t));
                    continue;
                }
                SgxThread *t = sgx_new_thread(s, core);

                if (!t) {
                    return false;
                }
                {
                    t->cbase = out[0] & 0xf;
                    t->pc = (out[0] >> 4) & 0xfffff;
                    t->monitor = monitor;
                    memcpy(t->pa, pa, sizeof(pa));
                    TRACE(s, "SGX      DOUTU thread %u code base %u index 0x%x\n", t->id, t->cbase, t->pc);
                }
            } else if (dest == 6) {                                 /* DOUTA */
                pa[((out[1] >> 8) & 0xfff) % SGX_NREG] = out[0];
            } else if (dest == 3) {                                 /* DOUTD */
                /* DMA burst size is encoded as word count minus one. */
                unsigned burst = (out[1] & 0xff) + 1, ao = (out[1] >> 8) & 0xfff;

                if (ao + burst > SGX_NREG) {
                    return false;
                }
                for (unsigned n = 0; n < burst; n++) {
                    uint32_t *sa = s->ta_executing ? s->ta_sa : s->sa;
                    if (!sgx_vread(s, out[0] + 4 * n, 4, &sa[ao + n], "DOUTD")) {
                        s->ta_failed = s->ta_executing;
                        return false;
                    }
                }
            } else {
                qemu_log_mask(LOG_UNIMP, "psp2.sgx: PDS movs to output %u\n", dest);
                return false;
            }
        } else if (inst == 0 && typ == 2) {                         /* mov32 */
            unsigned ssel = (w >> 15) & 3, si = (w >> 9) & 0x3f;

            ds[(w >> 7) & 1][(w >> 1) & 0x3f] = ssel == 2 ? (si < 3 ? reg[si] : 0) : ds[ssel & 1][si];
        } else if (inst == 2 && typ <= 1) {                         /* tstz, tstn */
            unsigned s1 = (w >> 17) & 0x3f;

            v = (w >> 8) & 1 ? ds[1][(w >> 10) & 0x3f] :
                (w >> 23) & 1 ? (s1 < 3 ? reg[s1] : 0) : ds[0][s1];
            p[(w & 7) % 3] = ((typ == 0 ? v == 0 : v >> 31) != 0) ^ ((w >> 3) & 1);
        } else if (inst == 2 && typ == 2) {                         /* bra */
            pc = w & 0x7ffff;
        } else if (inst == 2 && typ == 3 && sp < 8) {               /* call */
            stack[sp++] = pc;
            pc = w & 0x7ffff;
        } else if (inst == 2 && typ == 4 && sp) {                   /* rtn */
            pc = stack[--sp];
        } else if (inst == 2 && typ == 5) {                         /* halt */
            return true;
        } else if (inst == 2 && typ == 6) {                         /* nop */
        } else if (inst == 3) {                                     /* logic, shifts */
            unsigned s1 = (w >> 17) & 0x3f, s2 = (w >> 9) & 0x3f;

            if (typ <= 5) {
                a = (w >> 23) & 1 ? (s1 < 3 ? reg[s1] : 0) : ds[0][s1];
                b = (w >> 15) & 1 ? (s2 < 3 ? reg[s2] : 0) : ds[1][s2];
                switch (typ) {
                case 0: v = a | b; break;
                case 1: v = a & b; break;
                case 2: v = a ^ b; break;
                case 3: v = ~((w >> 8) & 1 ? b : a); break;
                case 4: v = ~(a | b); break;
                default: v = ~(a & b); break;
                }
            } else {
                unsigned ssel = (w >> 22) & 3, si = (w >> 16) & 0x3f, amount = (w >> 8) & 0x7f;

                a = ssel == 2 ? (si < 3 ? reg[si] : 0) : ds[ssel & 1][si];
                v = amount >= 32 ? 0 : typ == 6 ? a << amount : a >> amount;
            }
            ds[(w >> 6) & 1][w & 0x3f] = v;
            aluz = v == 0;
            alun = v >> 31;
        } else {
            qemu_log_mask(LOG_UNIMP, "psp2.sgx: PDS instruction %08x at 0x%x not modelled\n",
                          w, code + 4 * (pc - 1));
            return false;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: PDS program at 0x%x did not halt\n", exec);
    return false;
}

/* Live TA state frontend. Vertex shader work remains pending for the host backend.
 * A bounded state task executes real PDS/USSE control instructions. No completion
 * event is manufactured at stream decode or when a vertex job is encountered.
 */
bool sgx_ta_state(Psp2Sgx *s, uint32_t exec, uint32_t info,
                         bool vertex, uint32_t vertex_index)
{
    uint32_t ds[2][64] = { { 0 } }, pa[SGX_NREG] = { 0 };
    unsigned units = info >> 27;
    bool secondary = !vertex && (info & (1u << 8));
    uint32_t code = exec + units * 16;

    if (units > 32) {
        return false;
    }
    s->ta_export_words = (info & 0xff) * 4;
    if (s->ta_export_words > SGX_NREG) {
        return false;
    }
    for (unsigned n = 0; n < units * 4; n++) {
        if (!sgx_vread(s, exec + n * 4, 4,
                      &ds[(n % 4) / 2][(n / 4) * 2 + n % 2], "TA PDS data")) {
            return false;
        }
    }
    for (unsigned pc = 0; pc < 256; pc++) {
        uint32_t w, src[4], out[4];
        if (!sgx_vread(s, code + pc * 4, 4, &w, "TA PDS code")) {
            return false;
        }
        if (w == 0xaf000000) {
            return true;
        }
        unsigned inst = w >> 30, typ = (w >> 27) & 7, cc = (w >> 24) & 7;
        if (cc != 7 && !(cc == 3 && vertex)) {
            return false;
        }
        if (inst == 1 && typ == 4 && vertex) {
            uint32_t operands[2];
            unsigned si[2] = { (w >> 16) & 127, (w >> 8) & 127 };
            bool reg[2] = { (w >> 23) & 1, (w >> 15) & 1 };
            for (unsigned n = 0; n < 2; n++) {
                if (reg[n] && si[n] / 2 != 0) {
                    return false;
                }
                uint32_t value = reg[n] ? vertex_index : ds[n][si[n] / 2];
                operands[n] = (value >> ((si[n] & 1) * 16)) & 65535;
            }
            ds[(w >> 6) & 1][w & 63] = operands[0] * operands[1];
            continue;
        }
        /* MOVS/MOVSA datastore operands, with an explicit vertex input flag. */
        if (inst != 0 || (typ != 0 && !(typ == 5 && vertex)) ||
            (w & 0x00820000)) {
            return false;
        }
        unsigned i0 = ((w >> 18) & 31) * 2;
        unsigned i1 = ((w >> 12) & 31) * 2;
        src[0] = ds[0][i0]; src[1] = ds[0][i0 + 1];
        src[2] = ds[1][i1]; src[3] = ds[1][i1 + 1];
        for (unsigned n = 0; n < 4; n++) {
            out[n] = src[(w >> (10 - n * 2)) & 3];
        }
        if (typ == 5) {
            if ((w & 15) != 3) {
                return false;
            }
            out[0] += out[2];
        }
        switch (w & 15) {
        case 3: {
            unsigned count = (out[1] & 255) + 1, offset = (out[1] >> 8) & 4095;
            uint32_t *attrs = secondary ? s->ta_sa : pa;
            if ((out[1] & ~0xfffffu) || offset + count > SGX_NREG) {
                return false;
            }
            for (unsigned n = 0; n < count; n++) {
                if (!sgx_vread(s, out[0] + n * 4, 4, &attrs[offset + n], "TA DMA")) {
                    return false;
                }
            }
            break;
        }
        case 6: {
            unsigned offset = (out[1] >> 8) & 4095;
            if (offset >= SGX_NREG) {
                return false;
            }
            pa[offset] = out[0];
            break;
        }
        case 5: {
            if (vertex) {
                if (s->ta_vertex_count == SGX_MAX_VERTICES) {
                    return false;
                }
                unsigned index = s->ta_vertex_count++;
                memcpy(s->ta_vertex_pa + index * SGX_NREG, pa, sizeof(pa));
                memcpy(s->ta_vertex_task + index * 3, out, 3 * sizeof(uint32_t));
                TRACE(s, "SGX TA vertex[%u] index=%u task=%08x/%08x/%08x "
                      "pa0=%08x pa1=%08x pa2=%08x\n", index, vertex_index,
                      out[0], out[1], out[2], pa[0], pa[1], pa[2]);
                break;
            }
            SgxThread t = { .active = 1, .next_phase = -1,
                            .cbase = out[0] & 15, .pc = (out[0] >> 4) & 0xfffff };
            memcpy(t.pa, pa, sizeof(pa));
            for (unsigned n = 0; n < 4096 && t.active && !s->ta_failed; n++) {
                sgx_step(s, &t);
            }
            if (t.active || s->ta_failed) {
                return false;
            }
            break;
        }
        default:
            return false;
        }
    }
    return false;
}

bool sgx_ta_vertices(Psp2Sgx *s, uint32_t head)
{
    uint32_t words[8] = { head }, va = s->ta_pc + 4;
    unsigned count = head & 0x3fffff;
    bool present[8] = { true, true, head & (1u << 22), head & (1u << 23),
                       head & (1u << 24), head & (1u << 24),
                       head & (1u << 25), head & (1u << 25) };
    unsigned primitive = (head >> 26) & 15;
    if (!count || count > SGX_MAX_VERTICES || !present[4] || present[6] ||
        (primitive != 0 && primitive != 3)) {
        return false;
    }
    for (unsigned n = 1; n < 8; n++) {
        if (present[n]) {
            if (!sgx_vread(s, va, 4, &words[n], "TA index descriptor")) {
                return false;
            }
            va += 4;
        }
    }
    s->ta_next_pc = va;
    unsigned index_bytes = words[2] & (1u << 24) ? 4 : 2;
    uint32_t indices = words[1] & ~(index_bytes - 1);
    uint32_t exec = (words[4] & 0xfffffff) << 4;
    uint32_t info = (words[5] & 31) << 27;
    s->ta_vertex_count = 0;
    s->ta_primitive = primitive;
    for (unsigned n = 0; n < count; n++) {
        uint32_t index;
        if (!sgx_vread(s, indices + n * index_bytes, index_bytes, &index, "TA index") ||
            !sgx_ta_state(s, exec, info, true, index)) {
            return false;
        }
    }
    return s->ta_vertex_count == count;
}
