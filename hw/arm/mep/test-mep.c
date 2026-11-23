/*
 * Standalone driver for the MeP core: loads a flat binary into the Cmep
 * address space and runs it, with just enough of a UART for the firmware's
 * console.  Used to validate the interpreter outside QEMU.
 *
 *   ./test-mep bob.bin 0x40000            # SKGleba's bob, loaded like the SPL does
 *   ./test-mep secure_kernel.bin 0x800000 --pc 0x800100
 *
 * SPDX-License-Identifier: MIT
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mep-core.h"

typedef struct Region {
    uint32_t base;
    uint32_t size;
    uint8_t *data;
} Region;

#define MAX_REGIONS 24
static Region regions[MAX_REGIONS];
static unsigned nregions;
static bool trace_mmio;

/* Vita UART: +0x04 enable, +0x28 status, +0x68 rx count, +0x70 tx, +0x78 rx. */
#define UART0_BASE  0xE2030000
#define UART_STRIDE 0x10000
#define UART_COUNT  7

static void add_region(uint32_t base, uint32_t size)
{
    regions[nregions].base = base;
    regions[nregions].size = size;
    regions[nregions].data = calloc(1, size);
    if (!regions[nregions].data) {
        fprintf(stderr, "out of memory for region 0x%08x\n", base);
        exit(1);
    }
    nregions++;
}

/* Map [base, base+size) onto memory that already exists at src. */
static void add_alias(uint32_t base, uint32_t size, uint32_t src)
{
    for (unsigned i = 0; i < nregions; i++) {
        if (src >= regions[i].base && src - regions[i].base + size <= regions[i].size) {
            regions[nregions].base = base;
            regions[nregions].size = size;
            regions[nregions].data = regions[i].data + (src - regions[i].base);
            nregions++;
            return;
        }
    }
    fprintf(stderr, "no region behind alias 0x%08x -> 0x%08x\n", base, src);
    exit(1);
}

static Region *find_region(uint32_t addr, unsigned size)
{
    for (unsigned i = 0; i < nregions; i++) {
        if (addr >= regions[i].base &&
            addr - regions[i].base + size <= regions[i].size) {
            return &regions[i];
        }
    }
    return NULL;
}

static uint64_t bus_read(void *opaque, uint32_t addr, unsigned size)
{
    Region *r = find_region(addr, size);
    uint64_t v = 0;

    if (r) {
        memcpy(&v, r->data + (addr - r->base), size);
        return v;
    }
    if (addr >= UART0_BASE && addr < UART0_BASE + UART_COUNT * UART_STRIDE) {
        switch ((addr - UART0_BASE) % UART_STRIDE) {
        case 0x28:
            return 0x300;   /* tx ready, device initialised */
        case 0x68:
            return 0;       /* rx fifo empty */
        }
        return 0;
    }
    if (trace_mmio) {
        fprintf(stderr, "  mmio read  0x%08x/%u\n", addr, size);
    }
    return 0;
}

static void bus_write(void *opaque, uint32_t addr, unsigned size, uint64_t value)
{
    Region *r = find_region(addr, size);

    if (r) {
        memcpy(r->data + (addr - r->base), &value, size);
        return;
    }
    if (addr >= UART0_BASE && addr < UART0_BASE + UART_COUNT * UART_STRIDE) {
        if ((addr - UART0_BASE) % UART_STRIDE == 0x70) {
            fputc((int)(value & 0xff), stdout);
            fflush(stdout);
        }
        return;
    }
    if (trace_mmio) {
        fprintf(stderr, "  mmio write 0x%08x/%u = 0x%" PRIx64 "\n", addr, size, value);
    }
}

static void stopped(void *opaque, const char *why)
{
    fprintf(stderr, "\nmep: stopped: %s\n", why);
}

static const MepOps ops = {
    .read = bus_read,
    .write = bus_write,
    .stopped = stopped,
};

static void out(void *arg, const char *s)
{
    fputs(s, (FILE *)arg);
}

#define MAX_CORES 8

int main(int argc, char **argv)
{
    MepCpu cores[MAX_CORES];
    MepCpu *cpu = &cores[0];
    unsigned ncores = 1, c;
    const char *path = NULL;
    uint32_t load = 0x40000, pc = 0;
    uint64_t max_insns = 200 * 1000 * 1000;
    uint32_t opt = 0, id = 0;
    bool have_pc = false, have_opt = false, venezia = false, trace = false, window = false;
    FILE *f;
    long len;

    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--pc") && i + 1 < argc) {
            pc = strtoul(argv[++i], NULL, 0);
            have_pc = true;
        } else if (!strcmp(argv[i], "--trace")) {
            trace = true;
        } else if (!strcmp(argv[i], "--trace-mmio")) {
            trace_mmio = true;
        } else if (!strcmp(argv[i], "--max") && i + 1 < argc) {
            max_insns = strtoull(argv[++i], NULL, 0);
        } else if (!strcmp(argv[i], "--opt") && i + 1 < argc) {
            opt = strtoul(argv[++i], NULL, 0);
            have_opt = true;
        } else if (!strcmp(argv[i], "--id") && i + 1 < argc) {
            id = strtoul(argv[++i], NULL, 0);
        } else if (!strcmp(argv[i], "--window")) {
            window = true;      /* local memory through the core's RAM window */
        } else if (!strcmp(argv[i], "--venezia")) {
            venezia = true;
        } else if (!strcmp(argv[i], "--cores") && i + 1 < argc) {
            ncores = strtoul(argv[++i], NULL, 0);
            if (ncores < 1 || ncores > MAX_CORES) {
                fprintf(stderr, "--cores must be 1..%d\n", MAX_CORES);
                return 1;
            }
        } else if (!path) {
            path = argv[i];
        } else {
            load = strtoul(argv[i], NULL, 0);
        }
    }
    if (!path) {
        fprintf(stderr, "usage: %s <flat binary> [load address] [--pc addr] "
                        "[--trace] [--trace-mmio] [--max n] [--opt v] [--id v] "
                        "[--venezia] [--cores n]\n", argv[0]);
        return 1;
    }

    if (venezia) {
        /*
         * A Venezia MPE, per the psdevwiki page: local memory at 0x00800000,
         * the standard physical region from 0x18000000, and the 0xF0000000
         * window that mirrors it in 32 MB sub-regions - 0xF1840000 is the
         * SceVeneziaSpram at PA 0x1F840000, where the boot handshake lives.
         */
        add_region(0x00800000, 0x00200000);     /* MPE local memory          */
        /*
         * The firmware reaches its own image through the public-memory mirror
         * as well: at 0x800d5c it builds 0xD0808BE4 and jumps there, which is
         * offset 0x8be4 of the image, and it indexes per-core structures off
         * 0xD081xxxx using $id bits 16..18.
         */
        add_alias(0xD0800000, 0x00200000, 0x00800000);
        add_region(0x00300000, 0x00040000);     /* icache/dcache and tags    */
        add_region(0x00400000, 0x00200000);     /* MPE-internal registers    */
        add_region(0x1C000000, 0x00200000);     /* Tachyon eDRAM             */
        add_region(0x1F000000, 0x00008000);     /* SPAD32K                   */
        add_region(0x1F840000, 0x00020000);     /* SPRAM128K                 */
        add_alias(0xF1840000, 0x00020000, 0x1F840000);
        add_region(0x40000000, 0x02000000);     /* DRAM                      */
        add_alias(0xC0000000, 0x02000000, 0x40000000);
        goto loaded;
    }

    add_region(0x00800000, 0x00020000);     /* F00D SRAM, cached window      */
    add_alias(0x00040000, 0x00020000, 0x00800000);      /* uncached window   */
    add_region(0x00300000, 0x00040000);     /* icache, dcache and their tags */
    add_region(0x1C000000, 0x00200000);     /* Tachyon eDRAM                 */
    add_region(0x1F000000, 0x00008000);     /* SPAD32K                       */
    add_alias(0x00000000, 0x00008000, 0x1F000000);      /* ARM boot window   */
    add_region(0x1F840000, 0x00020000);     /* SPAD128K                      */
    add_region(0x40000000, 0x00200000);     /* secure DRAM                   */
    add_region(0x50000000, 0x02000000);     /* non-secure DRAM window        */

loaded:
    f = fopen(path, "rb");
    if (!f) {
        perror(path);
        return 1;
    }
    fseek(f, 0, SEEK_END);
    len = ftell(f);
    fseek(f, 0, SEEK_SET);
    for (long off = 0; off < len; off++) {
        int c = fgetc(f);
        bus_write(NULL, load + (uint32_t)off, 1, (uint8_t)c);
    }
    fclose(f);
    fprintf(stderr, "mep: loaded %ld bytes of %s at 0x%08x\n", len, path, load);

    /*
     * Every core shares the regions above; only $id differs, and the firmware
     * takes its core number from bits 16..18 of it.
     */
    for (c = 0; c < ncores; c++) {
        memset(&cores[c], 0, sizeof(cores[c]));
        cores[c].ops = &ops;
        mep_reset(&cores[c], load);
        cores[c].trace = trace;
        if (have_pc) {
            cores[c].control.pc = pc;
        }
        if (venezia) {
            /* coprocessor and VLIW64 fitted, multiply and divide present */
            cores[c].control.opt = have_opt ? opt : 0x03FD0371;
            cores[c].control.id = (id ? id : 0x00300500) + (c << 16);
        } else if (have_opt) {
            cores[c].control.opt = opt;
        }
        if (id && ncores == 1) {
            cores[c].control.id = id;
        }
        if (window && venezia) {
            cores[c].ram_host = find_region(0x00800000, 1)->data;
            cores[c].ram_base = 0x00800000;
            cores[c].ram_size = 0x00200000;
        }
    }

    /* Round robin, a slice at a time, so the cores can rendezvous. */
    for (;;) {
        uint64_t total = 0;
        bool any_running = false;

        for (c = 0; c < ncores; c++) {
            if (cores[c].state == MEP_RUNNING) {
                mep_run(&cores[c], 1024);
            }
            total += cores[c].icount;
            if (cores[c].state == MEP_RUNNING) {
                any_running = true;
            }
        }
        if (!any_running || total >= max_insns) {
            break;
        }
    }

    for (c = 0; c < ncores; c++) {
        fprintf(stderr, "\nmep core %u ($id 0x%08x): %" PRIu64 " instructions, state %d\n",
                c, cores[c].control.id, cores[c].icount, cores[c].state);
        mep_dump_regs(&cores[c], out, stderr);
    }
    (void)cpu;
    return 0;
}
