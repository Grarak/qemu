/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
#ifndef PSP2_IFTU2_H
#define PSP2_IFTU2_H

typedef struct Psp2IftuMemory {
    void *opaque;
    bool (*valid)(void *opaque, uint64_t address, size_t size, bool write);
    bool (*read)(void *opaque, uint64_t address, void *data, size_t size);
    bool (*write)(void *opaque, uint64_t address, const void *data, size_t size);
} Psp2IftuMemory;

bool psp2_iftu2_convert(const uint32_t *regs, const Psp2IftuMemory *memory);

#endif
