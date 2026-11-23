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

static const uint16_t sgx_service_pixel_reg[4] = {
    SGX_USE0_SERV_PIXEL, SGX_USE1_SERV_PIXEL,
    SGX_USE2_SERV_PIXEL, SGX_USE3_SERV_PIXEL,
};

/*
 * A task takes a free thread slot. It runs on the pipe its PDS sideband names
 * (sgx_event_sideband, the emitpds sideband) and counts in that pipe's service register for
 * its data master: an event task in USE<n>_SERV_EVENT, a pixel task in USE<n>_SERV_PIXEL.
 * The microkernel builds its 3D lockup signature out of the pixel counts of every pipe of
 * every core (program A 0x3d7), so a render's end-of-tile tasks
 * have to reach them.
 */
void sgx_service_count(Psp2Sgx *s, unsigned core, unsigned pipe, unsigned dm, unsigned n)
{
    const uint16_t *reg = dm == SGX_PDSSB3_DM_PIXEL ? sgx_service_pixel_reg :
                                                      sgx_service_event_reg;
    uint32_t *service = &s->regs[(SGX_CORE_BANK(core - 1) + reg[pipe]) / 4];
    uint32_t old = qatomic_read(service), seen;

    /* Atomic: the device's queue refreshes EMPTY meanwhile (sgx_service_refresh). */
    while ((seen = qatomic_cmpxchg(service, old, ((old + n) & SGX_SERV_EVENT_COUNT) |
                                                 (old & ~SGX_SERV_EVENT_COUNT))) != old) {
        old = seen;
    }
    if (core == 1) {
        qatomic_set(&s->regs[reg[pipe] / 4], qatomic_read(service));
    }
}

static SgxThread *sgx_new_thread(Psp2Sgx *s, unsigned core, unsigned pipe, unsigned dm)
{
    SgxExec *e = sgx_exec(s);

    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        if (!e->thread[n].active) {
            SgxThread *t = &e->thread[n];

            memset(t, 0, sizeof(*t));
            t->active = 1;
            t->next_phase = -1;
            t->id = ++e->next_id;
            e->thread_core[n] = 0;
            e->thread_pipe[n] = 0;
            e->thread_dm[n] = dm;
            e->thread_pa_is_sa[n] = 0;
            if (core && core <= SGX_NCORES) {
                e->thread_core[n] = core;
                e->thread_pipe[n] = pipe;
                /* COUNT is a wrapping dispatch counter.  The host recovery
                 * timer reads it to prove that EDM timer tasks are being
                 * scheduled; EMPTY independently describes live occupancy. */
                if (e->worker) {
                    e->dispatched[core - 1][pipe]++;
                } else {
                    sgx_service_count(s, core, pipe, dm, 1);
                    sgx_dm_slot_change(s, n, core, pipe);
                }
            }
            return t;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: no free USSE thread\n");
    return NULL;
}

SgxThread *sgx_start_thread(Psp2Sgx *s, unsigned core, uint32_t sideband, const uint32_t *doutu,
                            uint32_t monitor, const uint32_t *pa)
{
    SgxExec *e = sgx_exec(s);
    SgxThread *t = sgx_new_thread(s, core, SGX_PDSSB3_PIPE(sideband), SGX_PDSSB3_DM(sideband));

    if (!t) {
        return NULL;
    }
    t->cbase = doutu[0] & 0xf;
    t->pc = (doutu[0] >> 4) & 0xfffff;
    t->monitor = monitor;
    e->thread_pa_is_sa[t - e->thread] = !!(sideband & SGX_PDSSB3_PERSISTENCE);
    e->thread_killed[t - e->thread] = 0;
    if (pa) {
        memcpy(sgx_thread_pa(s, t), pa, SGX_NREG * sizeof(uint32_t));
    }
    return t;
}

/*
 * One PDS program run: data rows of two dwords interleaved between ds0 and ds1,
 * code after the data. The forms in the Vita's event and task programs are modelled: movs to
 * DOUTU (start a USSE task), DOUTA (primary attribute), DOUTD (DMA load into the primary
 * attributes), mov32, the tests, branches, call/return, the logic and shift operations.
 * A task emitted with SGX_PDSSB3_PERSISTENCE hands its primary attributes to its pipe as the
 * pipe's secondary attributes; that is how gpuinit's attribute loader fills the microkernel's.
 * On the TA's behalf (ta_executing), DOUTD loads the TA's secondary attributes instead.
 */
bool sgx_run_pds(Psp2Sgx *s, uint32_t exec, uint32_t units, uint32_t ir0, uint32_t ir1,
                 uint32_t monitor, unsigned core, uint32_t sideband, bool if0, bool if1,
                 uint32_t *task, SgxPixelInputs *pixel)
{
    const SgxExec *e = sgx_exec(s);
    uint32_t ds[2][64] = { { 0 } }, pa[SGX_NREG] = { 0 }, stack[8];
    uint32_t written[SGX_NREG / 32] = { 0 };    /* the pa words a DOUTA or DOUTD wrote */
    uint32_t w, code = exec + 16 * units, src[4], out[4], v, a, b, reg[3] = { ir0, ir1, 0 };
    bool p[3] = { 0 }, aluz = false, alun = false, cond;
    unsigned pc = 0, sp = 0, row, steps;

    if (units > 32) {
        return false;
    }
    /*
     * PDS_EVDM_PC_BASE: the event program's first code word, as a word address. The DevKit read
     * 0x0004000c, 0x0004008c and 0x000400cc in core 0 after event programs at 0x00100000,
     * 0x00100200 and 0x00100300 with 3 data units, and 0x100cc888
     * for a 2-unit program at 0x40332200.
     */
    if (SGX_PDSSB3_DM(sideband) == SGX_PDSSB3_DM_EVENT && core && core <= SGX_NCORES &&
        !e->worker) {
        s->regs[(SGX_CORE_BANK(core - 1) + SGX_PDS_EVDM_PC_BASE) / 4] = code >> 2;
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
                /* One texture issue per DOUTT, in PDS order; the raster checks the counts. */
                const unsigned issue = pixel->textures++;

                if (issue >= SGX_PIXEL_TEXTURES) {
                    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: PDS texture issue %u at 0x%x: "
                                  "%08x src=%08x/%08x/%08x/%08x\n", pixel->textures,
                                  code + 4 * (pc - 1), w, src[0], src[1], src[2], src[3]);
                    continue;
                }
                for (unsigned n = 0; n < 4; n++) {
                    pixel->texture[issue][n] = src[(n + ((w & (1u << 11)) ? 2 : 0)) % 4];
                }
                pixel->conversion[issue] = (w >> 4) & 3;
                pixel->minpack |= ((w & 64) != 0) << issue;
                continue;
            }
            if (pixel && typ == 0 && dest == 2) {
                const unsigned issue = pixel->iterators++;

                if (issue >= SGX_PIXEL_ITERATORS) {
                    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: PDS iterator issue %u at 0x%x: "
                                  "%08x src=%08x/%08x/%08x/%08x\n", pixel->iterators,
                                  code + 4 * (pc - 1), w, src[0], src[1], src[2], src[3]);
                    continue;
                }
                /* A MOVS DOUTI's TAGSIZE and ITRSIZE, one less than the words. */
                pixel->douti[issue] = out[0];
                pixel->tag_size[issue] = 1 + ((w >> 6) & 3);
                pixel->itr_size[issue] = 1 + ((w >> 4) & 3);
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
                if (pixel && pixel->emit) {
                    /*
                     * The task starts when the program halts: the DOUTI and DOUTT issues
                     * after its DOUTU still fill its attributes.
                     */
                    if (pixel->task) {
                        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: pixel PDS program at "
                                      "0x%x issues a second task\n", exec);
                        return false;
                    }
                    memcpy(pixel->doutu, out, sizeof(pixel->doutu));
                    pixel->task = true;
                    continue;
                }
                if ((sideband & SGX_PDSSB3_PERSISTENCE) &&
                    SGX_PDSSB3_DM(sideband) == SGX_PDSSB3_DM_PIXEL) {
                    /*
                     * A pixel secondary task: the words its program loaded replace its
                     * pipe's SA below the pixel SA allocation, SECATTRSIZE in the pixel
                     * PDS size word (sgx_pixel_sa_words). Every other SA word keeps what
                     * the pipe held. On a DevKit, with SECATTRSIZE 0 a DOUTD into sa0 had
                     * no effect, with 1 every pipe took it. The words past a nonzero
                     * allocation are not known.
                     */
                    SgxThread *t = sgx_start_thread(s, core, sideband, out, monitor, NULL);
                    uint32_t *sa;

                    if (!t) {
                        return false;
                    }
                    sa = sgx_thread_pa(s, t);
                    for (unsigned n = 0; n < MIN(e->pixel_sa_words, SGX_NREG); n++) {
                        if (written[n / 32] & (1u << (n % 32))) {
                            sa[n] = pa[n];
                        }
                    }
                } else if (!sgx_start_thread(s, core, sideband, out, monitor, pa)) {
                    return false;
                }
            } else if (dest == 6) {                                 /* DOUTA */
                const unsigned ao = ((out[1] >> 8) & 0xfff) % SGX_NREG;

                pa[ao] = out[0];
                written[ao / 32] |= 1u << (ao % 32);
                if (pixel && pixel->emit) {
                    pixel->pa_written = true;
                }
            } else if (dest == 3) {                                 /* DOUTD */
                if (pixel && pixel->emit) {
                    pixel->pa_written = true;
                }
                /* DMA burst size is encoded as word count minus one. */
                unsigned burst = (out[1] & 0xff) + 1, ao = (out[1] >> 8) & 0xfff;

                if (ao + burst > SGX_NREG) {
                    return false;
                }
                uint32_t *attrs = e->ta_executing ? s->ta_sa : pa;

                for (unsigned n = 0; n < burst; n++) {
                    if (!sgx_vread(s, out[0] + 4 * n, 4, &attrs[ao + n], "DOUTD")) {
                        if (e->ta_executing) {
                            s->ta_failed = true;
                        }
                        return false;
                    }
                    written[(ao + n) / 32] |= 1u << ((ao + n) % 32);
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
            if (pixel && pixel->emit && pixel->task) {
                return pixel->emit(pixel->opaque, pixel, pa, pixel->doutu);
            }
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
                         bool vertex, uint32_t vertex_index, uint32_t wrap_count)
{
    uint32_t ds[2][64] = { { 0 } }, pa[SGX_NREG] = { 0 }, loaded[4] = { 0 };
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
    /*
     * Every vertex of an index list runs this same program, so it is fetched once
     * for the list rather than once for each of its vertices: a list of a few
     * thousand vertices otherwise walked the page tables for the same instructions
     * a few hundred thousand times.
     */
    if (!s->pds_fetch_valid || s->pds_fetch_exec != exec || s->pds_fetch_units != units ||
        s->pds_fetch_directory != s->ta_directory) {
        uint32_t words[128];

        QEMU_BUILD_BUG_ON(ARRAY_SIZE(words) < 32 * 4);
        if (units && !sgx_vread_words(s, exec, words, units * 4, "TA PDS data")) {
            return false;
        }
        memset(s->pds_fetch_ds, 0, sizeof(s->pds_fetch_ds));
        for (unsigned n = 0; n < units * 4; n++) {
            s->pds_fetch_ds[(n % 4) / 2][(n / 4) * 2 + n % 2] = words[n];
        }
        s->pds_fetch_code_words = 0;
        while (s->pds_fetch_code_words < SGX_PDS_CODE_WORDS) {
            const unsigned n = s->pds_fetch_code_words;

            if (!sgx_vread(s, code + n * 4, 4, &s->pds_fetch_code[n], "TA PDS code")) {
                break;
            }
            s->pds_fetch_code_words++;
            if (s->pds_fetch_code[n] == 0xaf000000) {
                break;
            }
        }
        s->pds_fetch_exec = exec;
        s->pds_fetch_units = units;
        s->pds_fetch_directory = s->ta_directory;
        s->pds_fetch_valid = true;
    }
    memcpy(ds, s->pds_fetch_ds, sizeof(ds));
    for (unsigned pc = 0; pc < SGX_PDS_CODE_WORDS; pc++) {
        uint32_t w, src[4], out[4];
        if (pc >= s->pds_fetch_code_words) {
            return false;
        }
        w = s->pds_fetch_code[pc];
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
                /*
                 * A register source's low bit selects the high word and the rest
                 * name IR0, IR1 or the timer.
                 */
                if (reg[n] && si[n] / 2 > 1) {
                    return false;
                }
                uint32_t value = !reg[n] ? ds[n][si[n] / 2] :
                                 si[n] / 2 ? wrap_count : vertex_index;
                operands[n] = (value >> ((si[n] & 1) * 16)) & 65535;
            }
            ds[(w >> 6) & 1][w & 63] = operands[0] * operands[1];
            continue;
        }
        /*
         * ADD and SHL on whole datastore words, with the SGX543's extended sources.
         * Settings' vertex streams
         * take a 32-bit index: after the two 16-bit MULs of IR0's halves by the stride
         * they shift the high product left by 16 and add the low one to it.
         */
        if (inst == 1 && typ == 0 && vertex) {
            uint32_t operands[2];
            unsigned si[2] = { (w >> 17) & 63, (w >> 9) & 63 };
            bool reg[2] = { (w >> 23) & 1, (w >> 15) & 1 };

            for (unsigned n = 0; n < 2; n++) {
                if (reg[n] && si[n] > 1) {
                    return false;
                }
                operands[n] = !reg[n] ? ds[n][si[n]] : si[n] ? wrap_count : vertex_index;
            }
            ds[(w >> 6) & 1][w & 63] = operands[0] + operands[1];
            continue;
        }
        if (inst == 3 && typ == 6 && vertex) {
            const unsigned select = (w >> 22) & 3, source = (w >> 16) & 63;
            const unsigned shift = (w >> 8) & 127;

            /* A shift of 0x40 and above is negative, the other direction: not seen. */
            if (select > 1 || shift > 31) {
                return false;
            }
            ds[(w >> 6) & 1][w & 63] = ds[select][source] << shift;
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
            if (!sgx_vread_words(s, out[0], attrs + offset, count, "TA DMA")) {
                return false;
            }
            if (!secondary) {
                for (unsigned n = 0; n < count; n++) {
                    loaded[(offset + n) / 32] |= 1u << ((offset + n) % 32);
                }
            }
            break;
        }
        case 6: {
            unsigned offset = (out[1] >> 8) & 4095;
            if (offset >= SGX_NREG) {
                return false;
            }
            (secondary ? s->ta_sa : pa)[offset] = out[0];
            loaded[offset / 32] |= 1u << (offset % 32);
            break;
        }
        case 5: {
            if (vertex) {
                if (s->ta_vertex_count == SGX_MAX_VERTICES) {
                    return false;
                }
                unsigned index = s->ta_vertex_count++;
                for (unsigned n = 0; n < ARRAY_SIZE(loaded); n++) {
                    s->ta_vertex_pa_loaded[n] &= loaded[n];
                }
                memcpy(s->ta_vertex_pa + index * SGX_NREG, pa, sizeof(pa));
                memcpy(s->ta_vertex_task + index * 3, out, 3 * sizeof(uint32_t));
                break;
            }
            SgxThread t = { .active = 1, .next_phase = -1,
                            .cbase = out[0] & 15, .pc = (out[0] >> 4) & 0xfffff };
            /*
             * A secondary update task addresses the secondary attribute image it
             * computes as its PA bank, as the pixel secondary path does:
             * InitialSetup's vertex secondary program, listed as lda32.fetch3 sa31,
             * [sa74, 0x0], encodes both registers in the PRIMATTR bank
             * (e8c32084a3f28000).
             */
            memcpy(t.pa, secondary ? s->ta_sa : pa, sizeof(t.pa));
            if (secondary) {
                /*
                 * A vertex secondary program that does not open with a PHAS never
                 * completes on the DevKit: every vertex task queues behind it (USE
                 * pipe 0's SERV_VERTEX not EMPTY on all four cores), the TA never
                 * finishes and nothing reaches the MTE. With a PHAS prepended, and
                 * nothing else changed, the same draw renders.
                 */
                uint64_t first;

                if (!sgx_fetch(s, &t, &first)) {
                    return false;
                }
                if (!sgx_insn_is_phas(first)) {
                    qemu_log_mask(LOG_GUEST_ERROR,
                                  "psp2.sgx: TA vertex secondary at base %u pc 0x%x opens "
                                  "with %016" PRIx64 ", not a PHAS; the DevKit's USE never "
                                  "completes such a task\n", t.cbase, t.pc, first);
                    sgx_service_vertex_stall(s);
                    return false;
                }
            }
            for (unsigned n = 0; n < 4096 && t.active && !s->ta_failed; n++) {
                sgx_step(s, &t);
            }
            if (t.active || s->ta_failed) {
                return false;
            }
            if (secondary) {
                memcpy(s->ta_sa, t.pa, sizeof(t.pa));
            }
            break;
        }
        default:
            return false;
        }
    }
    return false;
}

/* Diagnostic: an index list whose vertex state failed, with its PDS program. */
static void sgx_ta_vertex_failure(Psp2Sgx *s, const uint32_t *words, unsigned n,
                                  uint32_t index)
{
    const uint32_t exec = (words[4] & 0xfffffff) << 4, units = words[5] & 31;
    g_autoptr(GString) program = g_string_new(NULL);
    uint32_t w;

    for (unsigned k = 0; k < units * 4 + 64; k++) {
        if (!sgx_vread(s, exec + k * 4, 4, &w, "TA PDS diagnostic")) {
            break;
        }
        g_string_append_printf(program, " %08x", w);
        if (k >= units * 4 && w == 0xaf000000) {
            break;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: TA index list at %08x failed at %u "
                  "(vertex %u, %u emitted) words=%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x "
                  "pds:%s\n", s->ta_pc, n, index, s->ta_vertex_count, words[0], words[1],
                  words[2], words[3], words[4], words[5], words[6], words[7], program->str);
}

static bool sgx_ta_vertex_pds(Psp2Sgx *s)
{
    const unsigned end = MIN(s->ta_vertex_pds_count,
                             s->ta_vertex_pds_cursor + sgx_vertex_slice());

    for (unsigned vertex = s->ta_vertex_pds_cursor; vertex < end; vertex++) {
        if (!sgx_ta_state(s, s->ta_vertex_exec, s->ta_vertex_info, true,
                          s->ta_vertex_index[vertex], s->ta_vertex_instance[vertex])) {
            sgx_ta_vertex_failure(s, s->ta_vertex_descriptor, vertex,
                                   s->ta_vertex_index[vertex]);
            return false;
        }
        s->ta_vertex_pds_cursor = vertex + 1;
    }
    if (s->ta_vertex_pds_cursor == s->ta_vertex_pds_count &&
        s->ta_vertex_count != s->ta_vertex_pds_count) {
        sgx_ta_vertex_failure(s, s->ta_vertex_descriptor, s->ta_index_count, 0);
        return false;
    }
    return true;
}

bool sgx_ta_vertices(Psp2Sgx *s, uint32_t head)
{
    uint32_t words[8] = { head }, va = s->ta_pc + 4;
    unsigned count = head & 0x3fffff;
    bool present[8] = { true, true, head & (1u << 22), head & (1u << 23),
                       head & (1u << 24), head & (1u << 24),
                       head & (1u << 25), head & (1u << 25) };
    unsigned primitive = (head >> 26) & 15;

    if (s->ta_vertex_pending) {
        return sgx_ta_vertex_pds(s);
    }
    if (!count || count > SGX_MAX_VERTICES || !present[4] || present[6] ||
        (primitive > 4)) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: TA index list at %08x not modelled: "
                      "head=%08x primitive=%u count=%u\n", s->ta_pc, head, primitive,
                      count);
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
    memset(s->ta_vertex_pa_loaded, 0xff, sizeof(s->ta_vertex_pa_loaded));
    s->ta_primitive = primitive;
    /* This list's vertices share one PDS program; fetch it again for this list. */
    s->pds_fetch_valid = false;
    /*
     * Word 3's WRAPCOUNT is sceGxmDrawInstanced's indexWrap,
     * which libgxm's index list encoder (0x8101f738) masks to 22 bits beside the
     * caller's unchanged index pointer. The index data holds one instance: the SDK
     * instancing sample allocates 36 indices and draws 36 * CUBE_COUNT with a wrap
     * of 36. The list position therefore wraps every WRAPCOUNT indices, and IR1
     * counts the wraps for an instance stream's
     * PDS program to multiply by its stride. sceGxmDraw writes 0 and the GLES
     * drivers 0x3fffff for lists read end to end.
     */
    const unsigned wrap = words[3] & 0x3fffff;
    if (wrap && wrap < count && primitive != 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: TA index list at %08x not modelled: "
                      "strip wrap=%u count=%u\n", s->ta_pc, wrap, count);
        return false;
    }
    /* The indices are one contiguous run; a wrapped list repeats its first WRAPCOUNT. */
    const unsigned span = wrap ? MIN(wrap, count) : count;
    g_autofree uint8_t *index_data = g_malloc((size_t)span * index_bytes);
    /*
     * A vertex's PDS program reads its attributes by index and instance, so an
     * index the list repeats names the same vertex: each distinct (index,
     * instance) runs the PDS program and the vertex stage once, as the
     * hardware's vertex cache would have it, and ta_vertex_remap puts the
     * results back in list order. Open addressing, at most half full.
     */
    const unsigned bits = 32 - clz32(MAX(count, 8u) * 2 - 1);
    g_autofree uint64_t *seen_key = g_new(uint64_t, 1u << bits);
    g_autofree uint32_t *seen_vertex = g_new(uint32_t, 1u << bits);
    unsigned distinct = 0;

    memset(seen_vertex, 0xff, sizeof(uint32_t) << bits);
    if (!sgx_vread_bytes(s, indices, index_data, span * index_bytes, "TA index")) {
        return false;
    }
    for (unsigned n = 0; n < count; n++) {
        const unsigned slot = wrap ? n % wrap : n;
        uint32_t index = index_bytes == 4 ? ldl_le_p(index_data + slot * 4)
                                          : lduw_le_p(index_data + slot * 2);
        const uint64_t key = (uint64_t)(wrap ? n / wrap : 0) << 32 | index;
        unsigned h = (key * UINT64_C(0x9e3779b97f4a7c15)) >> (64 - bits);

        while (seen_vertex[h] != UINT32_MAX && seen_key[h] != key) {
            h = (h + 1) & ((1u << bits) - 1);
        }
        if (seen_vertex[h] != UINT32_MAX) {
            s->ta_vertex_remap[n] = seen_vertex[h];
            continue;
        }
        s->ta_vertex_index[distinct] = index;
        s->ta_vertex_instance[distinct] = wrap ? n / wrap : 0;
        seen_key[h] = key;
        seen_vertex[h] = distinct;
        s->ta_vertex_remap[n] = distinct++;
    }
    s->ta_index_count = count;
    s->ta_vertex_pds_count = distinct;
    s->ta_vertex_pds_cursor = 0;
    s->ta_vertex_exec = exec;
    s->ta_vertex_info = info;
    memcpy(s->ta_vertex_descriptor, words, sizeof(words));
    s->ta_vertex_pending = true;
    return sgx_ta_vertex_pds(s);
}
