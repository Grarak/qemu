/*
 * SPDX-License-Identifier: GPL-2.0-or-later AND MIT
 *
 * PlayStation Vita ("psp2") machine: PVRTC and PVRTC-II texture decoding.
 * See psp2-sgx-pvrtc.c for provenance and license notices.
 */
#ifndef PSP2_SGX_PVRTC_H
#define PSP2_SGX_PVRTC_H

/*
 * Decode one PVRTC level to RGBA8.
 *
 * width and height are powers of two. data is the level as it sits in guest
 * memory: 64-bit words in PVRTC's twiddled (Morton) word order, each a
 * little-endian modulation u32 followed by a little-endian colour u32. Levels
 * smaller than one word (8x4 at 2bpp, 4x4 at 4bpp) are decoded at that size
 * and cropped, so data must hold at least
 * max(width, 8 or 4) * max(height, 4) * (2 or 4) / 8 bytes.
 *
 * rgba receives width * height * 4 bytes, row-major, R, G, B, A per texel.
 */
void sgx_pvrtc_decode(const uint8_t *data, unsigned width, unsigned height,
                      bool two_bpp, bool pvrtc2, uint8_t *rgba);

/*
 * Decode a LINEAR PVRTC texture (TEXTYPE LINEAR, which Sony does not list):
 * one 64-bit word per texel in rows of width, width * height * 8 bytes. Each
 * texel is decoded as if it were a block; see psp2-sgx-pvrtc.c.
 */
void sgx_pvrtc_decode_linear(const uint8_t *data, unsigned width,
                             unsigned height, bool two_bpp, bool pvrtc2,
                             uint8_t *rgba);

#endif
