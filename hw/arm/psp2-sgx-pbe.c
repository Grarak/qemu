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

unsigned sgx_pbe_bytes(uint32_t format)
{
    switch (format) {
    case SGX_PBE_F16F16F16F16_ABGR:
    case SGX_PBE_F16F16F16F16_RGBA:
    case SGX_PBE_F32F32_GR:
        return 8;
    case SGX_PBE_U8_R:
        return 1;
    case SGX_PBE_U8U8U8U8_ABGR:
    case SGX_PBE_U8U8U8U8_ABGR_F16:
    case SGX_PBE_U2F10F10F10_ABGR_F16:
    case SGX_PBE_F32_R:
        return 4;
    default:
        return 0;
    }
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
 * The SCALE_AA downscale averages a pixel's samples (GPU User's Guide, "Downscale"); an
 * average of U8 channels rounds to nearest. The F16-source formats average the halves as
 * floats, and GAMMACORRECT encodes the average, not the samples.
 * DevKit probe: the downscale's rounding, and whether gamma follows or precedes it.
 */
unsigned sgx_pbe_pack(uint32_t format, bool gamma, const uint32_t (*o)[4],
                      const unsigned *samples, unsigned count, uint8_t *out)
{
    double sum[4] = { 0 };
    uint16_t half[4];

    if (!count) {
        return 0;
    }
    switch (format) {
    case SGX_PBE_U8U8U8U8_ABGR:
    case SGX_PBE_U8_R: {
        /* U8 ABGR stores o0's bytes as they are; U8 R its low byte. */
        const unsigned bytes = format == SGX_PBE_U8_R ? 1 : 4;

        for (unsigned c = 0; c < bytes; c++) {
            unsigned total = 0;

            for (unsigned n = 0; n < count; n++) {
                total += (o[samples[n]][0] >> (8 * c)) & 0xff;
            }
            out[c] = (total + count / 2) / count;
        }
        return bytes;
    }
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
    case SGX_PBE_U8U8U8U8_ABGR_F16:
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
    case SGX_PBE_U8U8U8U8_ABGR_F16:
        for (unsigned c = 0; c < 4; c++) {
            out[c] = lrint((gamma && c < 3 ? pbe_srgb(sum[c]) : pbe_unit(sum[c])) * 255);
        }
        return 4;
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
