/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
#ifndef PSP2_SGX_DPM_H
#define PSP2_SGX_DPM_H

static inline void sgx_dpm_load_counts(uint32_t *regs, uint32_t bank, bool ta)
{
    const uint32_t start = regs[(bank + (ta ? 0x638 : 0x660)) / 4];

    if (ta) {
        regs[(bank + 0x724) / 4] = (start << 16) |
                                  (regs[(bank + 0x724) / 4] & 0xffff);
        regs[(bank + 0x72c) / 4] = (start & 0xffff0000) |
                                  (regs[(bank + 0x72c) / 4] & 0xffff);
    } else {
        regs[(bank + 0x728) / 4] = start & 0xffff;
        regs[(bank + 0x730) / 4] = start >> 16;
    }
}

static inline bool sgx_dpm_can_allocate(uint32_t status, unsigned pages)
{
    return (status & 0xffff) + pages <= 0xffff &&
           (status >> 16) + pages <= 0xffff;
}

static inline bool sgx_dpm_can_reclaim(uint32_t status, unsigned pages,
                                      bool shared)
{
    return (status & 0xffff) >= pages && (!shared || (status >> 16) >= pages);
}

static inline void sgx_dpm_count_local(uint32_t *regs, unsigned pages,
                                      bool allocate, bool shared)
{
    const uint32_t status = regs[0x724 / 4];
    const int delta = allocate ? (int)pages : -(int)pages;
    const uint16_t total = (status & 0xffff) + delta;
    const uint16_t ta = (status >> 16) + (allocate || shared ? delta : 0);

    regs[0x724 / 4] = (uint32_t)ta << 16 | total;
    if (!allocate || shared) {
        regs[0x728 / 4] = (regs[0x728 / 4] + delta) & 0xffff;
    }
}

#endif
