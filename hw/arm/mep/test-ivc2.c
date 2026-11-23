/*
 * IVC2 slot checks.  The expected values are worked out by hand from the
 * instructions' descriptions, not from the SID
 * code mep-ivc2.c is ported from.
 *
 *     gcc -O2 -Wall -o test-ivc2 test-ivc2.c mep-ivc2.c && ./test-ivc2
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "mep-core.h"

static int failures;

static void check(const char *what, uint64_t got, uint64_t want)
{
    if (got != want) {
        printf("FAIL %s: got %016" PRIx64 " want %016" PRIx64 "\n", what, got, want);
        failures++;
    }
}

/* A C3 word as the core fetches it: the first halfword in the low half. */
static uint32_t c3(uint32_t msb_first)
{
    return (msb_first >> 16) | (msb_first << 16);
}

int main(void)
{
    static MepCpu cpu;

    /* 00000000 10110 qqqqq 00iii iiiii   cpmovi.b =crqp,simm8p20: $c6 = -3 */
    memset(&cpu, 0, sizeof(cpu));
    if (!mep_ivc2_slot(&cpu, MEP_SLOT_P0S, 0x00b18000 | (0xfd << 4))) {
        printf("FAIL cpmovi.b does not decode\n");
        failures++;
    }
    mep_ivc2_commit(&cpu);
    check("cpmovi.b", cpu.cp[6], 0xfdfdfdfdfdfdfdfdULL);

    /* 1111 000 ooooo 0111 00000 qqqqq ppppp 0   cpadd3.b $c1 = $c2 + $c3 */
    memset(&cpu, 0, sizeof(cpu));
    cpu.cp[2] = 0x0102037f80fffe10ULL;
    cpu.cp[3] = 0x0101010101010203ULL;
    mep_ivc2_slot(&cpu, MEP_SLOT_C3, c3(0xf0070000 | (1 << 20) | (2 << 6) | (3 << 1)));
    check("cpadd3.b before commit", cpu.cp[1], 0);
    mep_ivc2_commit(&cpu);
    check("cpadd3.b", cpu.cp[1], 0x0203048081000013ULL);

    /*
     * 10000 qqqqq 00000 ooooo   cpmov =crop,crqp, in both slots of one bundle:
     * each reads the registers from before the bundle, so $c4 and $c5 swap.
     */
    memset(&cpu, 0, sizeof(cpu));
    cpu.cp[4] = 0x4444;
    cpu.cp[5] = 0x5555;
    mep_ivc2_slot(&cpu, MEP_SLOT_P0S, 0x10u << 19 | 5 << 14 | 4 << 4);
    mep_ivc2_slot(&cpu, MEP_SLOT_P1, 0x10u << 19 | 4 << 14 | 5 << 4);
    mep_ivc2_commit(&cpu);
    check("bundle swap c4", cpu.cp[4], 0x5555);
    check("bundle swap c5", cpu.cp[5], 0x4444);

    /*
     * 1111 0001 0000 0111 00001 qqqqq ppppp 1   cpmada1u.b: A1 lane += q * p.
     * The RTL zeroes the lanes first, but that write is overtaken by the
     * accumulation in the same instruction, so the old sum survives.
     */
    memset(&cpu, 0, sizeof(cpu));
    for (int i = 0; i < 8; i++) {
        cpu.ccr[24 + i] = 10 + i;
    }
    cpu.cp[2] = 0x0202020202020202ULL;
    cpu.cp[3] = 0xff03030303030303ULL;
    mep_ivc2_slot(&cpu, MEP_SLOT_C3, c3(0xf1070000 | (1 << 11) | (2 << 6) | (3 << 1) | 1));
    mep_ivc2_commit(&cpu);
    for (int i = 0; i < 7; i++) {
        check("cpmada1u.b lane", cpu.ccr[24 + i], 10 + i + 6);
    }
    check("cpmada1u.b lane 7", cpu.ccr[31], 17 + 2 * 255);

    /*
     * vnzimg 0x8787a8: 00101001 10100 01011 01010 01010 0000, the Vita-only
     * byte permute on ccr9 = 0x6543edcb, $c10 = perm($c11:$c10): bytes 3-6
     * of each product, i.e. a Q24 multiply in both word lanes.
     */
    memset(&cpu, 0, sizeof(cpu));
    cpu.ccr[9] = 0x6543edcb;
    cpu.cp[11] = 0x0000001234567890ULL;     /* lane 0 product */
    cpu.cp[10] = 0x00000abcdef01234ULL;     /* lane 1 product */
    mep_ivc2_slot(&cpu, MEP_SLOT_P1, 0x29a2d4a0);
    mep_ivc2_commit(&cpu);
    check("cpbperm", cpu.cp[10], 0x000abcde00001234ULL);

    printf(failures ? "%d failures\n" : "ok\n", failures);
    return failures != 0;
}
