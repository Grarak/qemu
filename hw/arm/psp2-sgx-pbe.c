/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * Vita SGX pixel back end: a tile's output words packed into the surface format an
 * EMITPIX's PBE state names.
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/bswap.h"
#include "psp2-sgx-shader.h"
#include "psp2-sgx-isp.h"

/*
 * The integer pack modes (no EXTMODE2): PACKMODE (bits 28-31) and PMODEEXT (bit 23) give the
 * channel widths, SWIZ (bits 20-21) the order of the channels from the high bits down; gxm's
 * colour formats are these words. Measured on a DevKit: U8U8U8U8 SWIZ 0-3, U8U8U8, U5U6U5 SWIZ 0 and 1, U1U5U5U5,
 * U4U4U4U4, U8U3U3U2 (A R G B), EXTMODE1 U8 (SWIZ 1 A, the others R) and U8U8. The source is
 * the word 0xAABBGGRR, or with SRCFORM_F16 (bit 25) four halves (pbe_pack_int).
 * Channel indices: 0 R, 1 G, 2 B, 3 A.
 */
typedef struct PbeInt {
    unsigned channels;
    const uint8_t *order;               /* channel indices, high bits first */
    uint8_t bits[4];                    /* width of R, G, B, A */
} PbeInt;

static bool pbe_int(uint32_t format, PbeInt *p)
{
    static const uint8_t order4[4][4] = {
        { 3, 2, 1, 0 }, { 3, 0, 1, 2 }, { 0, 1, 2, 3 }, { 2, 1, 0, 3 },
    };
    static const uint8_t order3[2][3] = { { 2, 1, 0 }, { 0, 1, 2 } };
    static const uint8_t order2[4][2] = { { 1, 0 }, { 0, 1 }, { 0, 3 }, { 3, 0 } };
    static const uint8_t one[4][1] = { { 0 }, { 3 }, { 0 }, { 0 } };
    const unsigned swiz = (format >> 20) & 3;

    if (format & 0x014e0000 || (format & 0x02800000) == 0x02800000) {
        return false;
    }
    switch (format & ~0x02300000u) {
    case 0x00000000:
        *p = (PbeInt){ 4, order4[swiz], { 8, 8, 8, 8 } };
        return true;
    case 0x10000000:
        *p = (PbeInt){ 3, order3[swiz & 1], { 8, 8, 8, 0 } };
        return swiz < 2;
    case 0x30000000:
        *p = (PbeInt){ 3, order3[swiz & 1], { 5, 6, 5, 0 } };
        return swiz < 2;
    case 0x40000000:
        *p = (PbeInt){ 4, order4[swiz], { 5, 5, 5, 1 } };
        return true;
    case 0x50000000:
        *p = (PbeInt){ 4, order4[swiz], { 4, 4, 4, 4 } };
        return true;
    case 0x60000000:
        /* SWIZ 0 stores A R G B (red 0xffe0 on the DevKit), unlike the other modes. */
        *p = (PbeInt){ 4, order4[1], { 3, 3, 2, 8 } };
        return swiz == 0;
    case 0x80800000:
        /* SWIZ 1 stores A, 0, 2 and 3 R (DevKit); gxm's SWIZZLE1 G and A are 1. */
        *p = (PbeInt){ 1, one[swiz], { 8, 8, 8, 8 } };
        return true;
    case 0xb0800000:
        *p = (PbeInt){ 2, order2[swiz], { 8, 8, 8, 8 } };
        return true;
    default:
        return false;
    }
}

unsigned sgx_pbe_bytes(uint32_t format)
{
    PbeInt p;

    switch (format) {
    case SGX_PBE_F16F16F16F16_ABGR:
    case SGX_PBE_F16F16F16F16_RGBA:
    case SGX_PBE_F32F32_GR:
        return 8;
    case SGX_PBE_U8U8U8U8_ABGR_F16:
    case SGX_PBE_U2F10F10F10_ABGR_F16:
    case SGX_PBE_F32_R:
        return 4;
    default:
        break;
    }
    if (pbe_int(format, &p)) {
        unsigned bits = 0;

        for (unsigned k = 0; k < p.channels; k++) {
            bits += p.bits[p.order[k]];
        }
        return bits / 8;
    }
    return 0;
}

static double pbe_unit(double c)
{
    return isnan(c) ? 0 : MIN(MAX(c, 0.0), 1.0);
}

/* The sRGB encoding (IEC 61966-2-1) GAMMACORRECT applies to red, green and blue. */
static double pbe_srgb(double c)
{
    c = pbe_unit(c);
    return c <= 0.0031308 ? c * 12.92 : 1.055 * pow(c, 1 / 2.4) - 0.055;
}

/*
 * The sideband's DITHER (bit 3) as the DevKit stores it (exact over every level and position of U5U6U5,
 * U4U4U4U4, U1U5U5U5 and U8U3U3U2): a channel v of `bits` stores (m * (v + c) + 2^s - 1) / 256, m = 2^bits - 1
 * and s = 8 - bits, with c = the 4x4 ordered pattern at the pixel's position scaled to s bits,
 * plus 1: x flipped for G and A and y for B and A. Without it the PBE truncates. One-bit alpha
 * is not dithered.
 */
static unsigned pbe_narrow(unsigned v, unsigned bits, bool dither, unsigned x, unsigned y,
                           unsigned channel)
{
    static const uint8_t pattern[4][4] = {
        { 5, 13, 7, 15 }, { 9, 1, 11, 3 }, { 6, 14, 4, 12 }, { 10, 2, 8, 0 },
    };
    const unsigned s = 8 - bits, m = (1u << bits) - 1;
    unsigned c;

    if (!dither || s == 7) {
        return v >> s;
    }
    c = pattern[(y ^ (channel >> 1)) & 3][(x ^ (channel & 1)) & 3];
    c = (s > 4 ? c << (s - 4) : c >> (4 - s)) + 1;
    return MIN(m, (m * (v + c) + (1u << s) - 1) >> 8);
}

/*
 * An integer pack mode (pbe_int). The downscale averages each channel's bytes and truncates
 * (DevKit: 1 of 4 white samples stores 0x3f). Under GAMMACORRECT, EXTMODE1 U8 and U8U8 read
 * the source as halves, R in o0's low half and G in its high one, and store their sRGB
 * encodings rounded to nearest; libgxm sets sideband 1 for U8_R and 3 for U8U8_GR, taken
 * here as one enable bit per channel. With SRCFORM_F16 the source is o0 and o1 as four
 * halves, R in o0's low half: each rounds to a byte, red, green and blue through the sRGB
 * encoding under GAMMACORRECT 1, and the byte narrows as a U8 source's does (on the
 * DevKit U5U6U5, U4U4U4U4, U1U5U5U5 and U8U8U8 from half4 store the rounded sRGB byte
 * truncated). Gamma on the other U8-source modes is not modelled: a DevKit render
 * stored U8U8U8U8's RGB as they were and alpha 0. Under DITHER, U8U3U3U2 stores its low
 * byte B G R from the high bits (store.dither_table), where it is R G B without.
 */
static unsigned pbe_pack_int(uint32_t format, const PbeInt *p, uint32_t sideband, unsigned x,
                             unsigned y, const uint32_t (*o)[4], const unsigned *samples,
                             unsigned count, uint8_t *out)
{
    static const uint8_t abgr[4] = { 3, 2, 1, 0 };
    const unsigned gamma = (sideband >> 12) & 3;
    const bool halves = gamma && (format & 0x00800000);
    const bool f16 = format & 0x02000000;
    const bool dither = sideband & SGX_PBESB_DITHER;
    const uint8_t *order = (format & 0xf0800000) == 0x60000000 && dither ? abgr : p->order;
    const unsigned bytes = sgx_pbe_bytes(format);
    uint64_t word = 0;

    for (unsigned k = 0; k < p->channels; k++) {
        const unsigned channel = order[k], bits = p->bits[channel];
        unsigned v;

        if (f16) {
            double sum = 0;

            for (unsigned n = 0; n < count; n++) {
                sum += sgx_half_to_float(o[samples[n]][channel / 2] >> (16 * (channel & 1)));
            }
            sum /= count;
            v = lrint((gamma == 1 && channel < 3 ? pbe_srgb(sum) : pbe_unit(sum)) * 255);
        } else if (halves && channel < 2) {
            double sum = 0;

            for (unsigned n = 0; n < count; n++) {
                sum += sgx_half_to_float(o[samples[n]][0] >> (16 * channel));
            }
            sum /= count;
            v = lrint((gamma >> channel & 1 ? pbe_srgb(sum) : pbe_unit(sum)) * 255);
        } else {
            unsigned total = 0;

            for (unsigned n = 0; n < count; n++) {
                total += (o[samples[n]][0] >> (8 * channel)) & 0xff;
            }
            v = total / count;
        }
        word = word << bits | pbe_narrow(v, bits, dither, x, y, channel);
    }
    for (unsigned b = 0; b < bytes; b++) {
        out[b] = word >> (8 * b);
    }
    return bytes;
}

/*
 * The SCALE_AA downscale averages a pixel's samples (GPU User's Guide, "Downscale"). The
 * F16-source formats average the halves as floats, and GAMMACORRECT encodes the average,
 * not the samples. Open: the F16 formats' rounding of the average.
 */
unsigned sgx_pbe_pack(uint32_t format, uint32_t sideband, unsigned x, unsigned y,
                      const uint32_t (*o)[4], const unsigned *samples, unsigned count,
                      uint8_t *out)
{
    double sum[4] = { 0 };
    uint16_t half[4];
    PbeInt p;

    if (!count) {
        return 0;
    }
    if (pbe_int(format, &p)) {
        return pbe_pack_int(format, &p, sideband, x, y, o, samples, count, out);
    }
    switch (format) {
    case SGX_PBE_F32_R:
    case SGX_PBE_F32F32_GR: {
        /* o0 (and o1) as floats, red first. */
        const unsigned floats = format == SGX_PBE_F32_R ? 1 : 2;

        for (unsigned c = 0; c < floats; c++) {
            uint32_t word = o[samples[0]][c];

            if (count > 1) {
                double total = 0;
                float average;

                for (unsigned n = 0; n < count; n++) {
                    float f;

                    memcpy(&f, &o[samples[n]][c], sizeof(f));
                    total += f;
                }
                average = total / count;
                memcpy(&word, &average, sizeof(word));
            }
            stl_le_p(out + c * 4, word);
        }
        return floats * 4;
    }
    case SGX_PBE_F16F16F16F16_ABGR:
    case SGX_PBE_F16F16F16F16_RGBA:
    case SGX_PBE_U2F10F10F10_ABGR_F16:
        break;
    default:
        return 0;
    }
    /* The F16-source formats: o0 and o1 as four halves, red in o0's low half. */
    for (unsigned c = 0; c < 4; c++) {
        half[c] = o[samples[0]][c / 2] >> (16 * (c & 1));
        if (count > 1) {
            for (unsigned n = 0; n < count; n++) {
                sum[c] += sgx_half_to_float(o[samples[n]][c / 2] >> (16 * (c & 1)));
            }
            sum[c] /= count;
            half[c] = sgx_float_to_half(sum[c]);
        } else {
            sum[c] = sgx_half_to_float(half[c]);
        }
    }
    switch (format) {
    case SGX_PBE_F16F16F16F16_ABGR:
    case SGX_PBE_F16F16F16F16_RGBA:
        /* RGBA stores the halves alpha first (SGX_PBE_F16F16F16F16_RGBA). */
        for (unsigned c = 0; c < 4; c++) {
            stw_le_p(out + (format == SGX_PBE_F16F16F16F16_RGBA ? 3 - c : c) * 2, half[c]);
        }
        return 8;
    default: {
        /* Alpha to thirds, rounding at the halves between them as their bits order. */
        const uint16_t a = half[3];
        uint32_t word = (uint32_t)((a & 0x8000) || a > 0x7c00 ? 0 : a >= 0x3aab ? 3 :
                                   a >= 0x3800 ? 2 : a >= 0x3155 ? 1 : 0) << 30;

        for (unsigned c = 0; c < 3; c++) {
            word |= sgx_f10_from_half(half[c]) << (c * 10);
        }
        stl_le_p(out, word);
        return 4;
    }
    }
}
