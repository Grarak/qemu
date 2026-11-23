/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
#include "qemu/osdep.h"
#include "psp2-iftu2.h"

typedef struct Psp2IftuImage {
    uint32_t format;
    unsigned width;
    unsigned height;
    unsigned planes;
    size_t stride[3];
    size_t row_bytes[3];
    unsigned rows[3];
    uint64_t address[3];
    uint8_t *data[3];
} Psp2IftuImage;

static bool psp2_iftu_image_init(Psp2IftuImage *image, const uint32_t *regs,
                                bool destination)
{
    unsigned base = destination ? 0x280 : 0x200;
    unsigned config = destination ? 0x2a0 : 0x240;
    uint32_t padding = regs[(config + 0x14) / 4];
    uint32_t chroma_padding = regs[(config + 0x18) / 4];

    image->format = regs[config / 4];
    image->width = regs[(config + 4) / 4];
    image->height = regs[(config + 8) / 4];
    if (!image->width || !image->height || image->width > 4096 ||
        image->height > 4096 || padding > 65536) {
        return false;
    }
    image->planes = 1;
    image->rows[0] = image->height;
    switch (image->format) {
    case 0x10:
    case 0x20:
        image->row_bytes[0] = image->width * 4;
        break;
    case 0x10000:
    case 0x20000:
    case 0x200000:
        if (image->width & 1 ||
            (image->format != 0x200000 && (image->height & 1))) {
            return false;
        }
        image->planes = image->format == 0x10000 ? 2 : 3;
        image->row_bytes[0] = image->width;
        image->row_bytes[1] = image->format == 0x10000 ? image->width :
                              image->width / 2;
        image->row_bytes[2] = image->width / 2;
        image->rows[1] = image->rows[2] = image->format == 0x200000 ?
                                         image->height : image->height / 2;
        break;
    default:
        return false;
    }
    if (image->planes > 1 && chroma_padding > 65536) {
        return false;
    }
    for (unsigned plane = 0; plane < image->planes; plane++) {
        image->address[plane] = regs[base / 4 + plane];
        image->stride[plane] = image->row_bytes[plane] +
                               (plane ? chroma_padding : padding);
    }
    return true;
}

static bool psp2_iftu_image_valid(const Psp2IftuImage *image,
                                 const Psp2IftuMemory *memory, bool write)
{
    for (unsigned plane = 0; plane < image->planes; plane++) {
        for (unsigned row = 0; row < image->rows[plane]; row++) {
            uint64_t address = image->address[plane] + row * image->stride[plane];

            if (address + image->row_bytes[plane] > UINT64_C(0x100000000) ||
                !memory->valid(memory->opaque, address,
                               image->row_bytes[plane], write)) {
                return false;
            }
        }
    }
    return true;
}

static bool psp2_iftu_image_load(Psp2IftuImage *image,
                                const Psp2IftuMemory *memory)
{
    for (unsigned plane = 0; plane < image->planes; plane++) {
        image->data[plane] = g_malloc0(image->row_bytes[plane] * image->rows[plane]);
        for (unsigned row = 0; row < image->rows[plane]; row++) {
            if (!memory->read(memory->opaque,
                              image->address[plane] + row * image->stride[plane],
                              image->data[plane] + row * image->row_bytes[plane],
                              image->row_bytes[plane])) {
                return false;
            }
        }
    }
    return true;
}

static void psp2_iftu_image_pixel(const Psp2IftuImage *image,
                                 unsigned column, unsigned row, int *pixel)
{
    const uint8_t *first = image->data[0] + row * image->row_bytes[0];

    if (image->planes == 1) {
        pixel[0] = first[column * 4 + (image->format == 0x20 ? 2 : 0)] << 2;
        pixel[1] = first[column * 4 + 1] << 2;
        pixel[2] = first[column * 4 + (image->format == 0x20 ? 0 : 2)] << 2;
    } else {
        unsigned chroma_row = image->format == 0x200000 ? row : row / 2;
        const uint8_t *second = image->data[1] + chroma_row * image->row_bytes[1];

        pixel[0] = first[column] << 2;
        if (image->format == 0x10000) {
            pixel[1] = second[(column / 2) * 2] << 2;
            pixel[2] = second[(column / 2) * 2 + 1] << 2;
        } else {
            pixel[1] = second[column / 2] << 2;
            pixel[2] = image->data[2][chroma_row * image->row_bytes[2] + column / 2]
                       << 2;
        }
    }
}

static int psp2_iftu_coefficient(uint32_t value)
{
    return (int)(value & 0x7ff) - (int)(value & 0x800);
}

static void psp2_iftu_csc(const uint32_t *regs, int *pixel, bool output)
{
    int converted[3];
    unsigned matrix = output ? 0x10c : 0x138;

    for (unsigned component = 0; component < 3; component++) {
        int64_t sum = 0;
        int minimum = 0;
        int maximum = 1023;

        for (unsigned channel = 0; channel < 3; channel++) {
            int input = pixel[channel];

            if (output) {
                input -= regs[(channel ? 0x108 : 0x104) / 4] & 0x3ff;
            }
            sum += input * psp2_iftu_coefficient(
                regs[matrix / 4 + component * 3 + channel]);
        }
        sum >>= 9;
        if (!output) {
            sum += regs[(component ? 0x134 : 0x130) / 4] & 0x3ff;
            minimum = regs[(component ? 0x168 : 0x160) / 4] & 0x3ff;
            maximum = regs[(component ? 0x164 : 0x15c) / 4] & 0x3ff;
        }
        converted[component] = MIN(MAX(sum, minimum), maximum);
    }
    memcpy(pixel, converted, sizeof(converted));
}

static void psp2_iftu_image_store(Psp2IftuImage *image, unsigned column,
                                 unsigned row, const int *pixel, uint8_t alpha)
{
    uint8_t *first = image->data[0] + row * image->row_bytes[0];

    if (image->planes == 1) {
        first[column * 4 + (image->format == 0x20 ? 2 : 0)] = pixel[0] >> 2;
        first[column * 4 + 1] = pixel[1] >> 2;
        first[column * 4 + (image->format == 0x20 ? 0 : 2)] = pixel[2] >> 2;
        first[column * 4 + 3] = alpha;
    } else {
        first[column] = pixel[0] >> 2;
        if (!(column & 1) && (image->format == 0x200000 || !(row & 1))) {
            unsigned chroma_row = image->format == 0x200000 ? row : row / 2;
            uint8_t *second = image->data[1] + chroma_row * image->row_bytes[1];

            if (image->format == 0x10000) {
                second[column] = pixel[1] >> 2;
                second[column + 1] = pixel[2] >> 2;
            } else {
                second[column / 2] = pixel[1] >> 2;
                image->data[2][chroma_row * image->row_bytes[2] + column / 2] =
                    pixel[2] >> 2;
            }
        }
    }
}

bool psp2_iftu2_convert(const uint32_t *regs, const Psp2IftuMemory *memory)
{
    Psp2IftuImage source = { 0 }, destination = { 0 };
    unsigned top = regs[0x260 / 4], bottom = regs[0x264 / 4];
    unsigned left = regs[0x268 / 4], right = regs[0x26c / 4];
    bool success = false;

    /*
     * Only 1:1 is modelled (src_w/src_h 0x10000).  dst_x..dst_h (+0x2c8..+0x2d4)
     * place the scaler's output, which at 1:1 is the
     * cropped source either way: udcd_uvc converts each 960x544 frame with
     * dst_x/dst_y 479/271.
     */
    if (regs[0] != 1 || regs[0x90 / 4] || regs[0x24c / 4] & 1 ||
        regs[0x100 / 4] & ~1U || regs[0x180 / 4] > 1 ||
        regs[0x2c0 / 4] != 0x10000 || regs[0x2c4 / 4] != 0x10000 ||
        !psp2_iftu_image_init(&source, regs, false) ||
        !psp2_iftu_image_init(&destination, regs, true)) {
        return false;
    }
    if (top >= source.height || bottom >= source.height - top ||
        left >= source.width || right >= source.width - left ||
        source.width - left - right != destination.width ||
        source.height - top - bottom != destination.height ||
        !psp2_iftu_image_valid(&source, memory, false) ||
        !psp2_iftu_image_valid(&destination, memory, true)) {
        return false;
    }
    if (!psp2_iftu_image_load(&source, memory)) {
        goto finish;
    }
    for (unsigned plane = 0; plane < destination.planes; plane++) {
        destination.data[plane] = g_malloc0(destination.row_bytes[plane] *
                                            destination.rows[plane]);
    }
    for (unsigned row = 0; row < destination.height; row++) {
        for (unsigned column = 0; column < destination.width; column++) {
            int pixel[3];

            psp2_iftu_image_pixel(&source, column + left, row + top, pixel);
            if (regs[0x100 / 4] & 1) {
                psp2_iftu_csc(regs, pixel, false);
            }
            if (destination.planes == 1 &&
                (source.planes != 1 || (regs[0x100 / 4] & 1))) {
                psp2_iftu_csc(regs, pixel, true);
            }
            psp2_iftu_image_store(&destination, column, row, pixel,
                                  regs[0x8c / 4]);
        }
    }
    for (unsigned plane = 0; plane < destination.planes; plane++) {
        for (unsigned row = 0; row < destination.rows[plane]; row++) {
            if (!memory->write(memory->opaque,
                               destination.address[plane] +
                               row * destination.stride[plane],
                               destination.data[plane] +
                               row * destination.row_bytes[plane],
                               destination.row_bytes[plane])) {
                goto finish;
            }
        }
    }
    success = true;
finish:
    for (unsigned plane = 0; plane < 3; plane++) {
        g_free(source.data[plane]);
        g_free(destination.data[plane]);
    }
    return success;
}
