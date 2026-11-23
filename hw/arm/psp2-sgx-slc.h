/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
#ifndef PSP2_SGX_SLC_H
#define PSP2_SGX_SLC_H

#include "qemu/bitops.h"

typedef struct SgxSlcStore {
    int64_t due;
    uint64_t order;
    uint64_t pa;
    uint32_t thread;
    uint8_t size, dm;
    uint8_t data[4];
} SgxSlcStore;

static inline void sgx_slc_overlay_store(uint8_t *target, uint64_t target_pa,
                                         unsigned length, const uint8_t *source,
                                         uint64_t source_pa,
                                         unsigned source_length)
{
    const uint64_t first = MAX(target_pa, source_pa);
    const uint64_t end = MIN(target_pa + length, source_pa + source_length);

    if (first < end) {
        memcpy(target + first - target_pa, source + first - source_pa,
               end - first);
    }
}

static inline void sgx_slc_overlay(uint8_t *target, const uint8_t *source,
                                   uint64_t dirty, unsigned offset,
                                   unsigned length)
{
    if (!length) {
        return;
    }
    dirty &= MAKE_64BIT_MASK(offset, length);
    while (dirty) {
        const unsigned first = ctz64(dirty);
        const unsigned count = cto64(dirty >> first);

        memcpy(target + first - offset, source + first, count);
        dirty &= ~MAKE_64BIT_MASK(first, count);
    }
}

static inline void sgx_slc_overlay_pending(uint8_t *target, uint64_t pa,
                                           unsigned length,
                                           const SgxSlcStore *stores,
                                           unsigned count)
{
    const uint64_t end = pa + length;
    uint64_t previous = 0;
    bool ordered = true;

    for (unsigned index = 0; index < count; index++) {
        if (stores[index].order <= previous) {
            ordered = false;
            break;
        }
        previous = stores[index].order;
    }
    if (ordered) {
        for (unsigned index = 0; index < count; index++) {
            const SgxSlcStore *store = &stores[index];

            sgx_slc_overlay_store(target, pa, length, store->data,
                                  store->pa, store->size);
        }
        return;
    }
    previous = 0;
    for (;;) {
        const SgxSlcStore *next = NULL;

        for (unsigned index = 0; index < count; index++) {
            const SgxSlcStore *store = &stores[index];

            if (store->order > previous && store->pa < end &&
                store->pa + store->size > pa &&
                (!next || store->order < next->order)) {
                next = store;
            }
        }
        if (!next) {
            return;
        }
        sgx_slc_overlay_store(target, pa, length, next->data,
                              next->pa, next->size);
        previous = next->order;
    }
}

#endif
