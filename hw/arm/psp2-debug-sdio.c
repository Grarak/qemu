/* Vita debug SDIO: firmware-observed TX mailbox, with a capture-only receiver.
 * No remote debugger protocol replies or RX interrupts are synthesized.
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "migration/vmstate.h"
#include "system/memory.h"
#include "system/reset.h"
#include "psp2.h"

typedef struct Psp2DebugSdio {
    MemoryRegion iomem;
    unsigned unit;
    uint8_t mem[0x10000];
    uint32_t remaining[4], offset[4], block[4];
} Psp2DebugSdio;

static void debug_sdio_capture(Psp2DebugSdio *s, unsigned port,
                               uint32_t off, uint32_t len)
{
    g_autoptr(GString) line = g_string_new(NULL);
    g_string_append_printf(line, "psp2.debug-sdio: TX unit=%u port=%u bytes=%u data=", s->unit, port, len);
    for (unsigned i = 0; i < len; i++) {
        g_string_append_printf(line, "%02x", s->mem[off + i]);
    }
    qemu_log_mask(LOG_UNIMP, "%s\n", line->str);
}

static void debug_sdio_tx(Psp2DebugSdio *s, unsigned port, uint32_t cmd)
{
    uint32_t status = 0x108 + port * 16;
    uint32_t hdr = 0xc00 + port * 0x100;
    uint32_t off, len, flags, block, done;
    if (cmd == 2) {
        off = ldl_le_p(s->mem + hdr);
        len = ldl_le_p(s->mem + hdr + 4);
        flags = ldl_le_p(s->mem + hdr + 8);
        block = ldl_le_p(s->mem + hdr + 12);
        if (s->remaining[port] || !block || block > 0x100 ||
            off > sizeof(s->mem) - block || (flags != 0 && flags != 2) ||
            (flags == 2 && len > block)) {
            goto unsupported;
        }
        if (flags == 2) {
            debug_sdio_capture(s, port, off, len);
            done = 0x40000;
        } else {
            s->remaining[port] = len;
            s->offset[port] = off;
            s->block[port] = block;
            done = 0x20000; /* header accepted; data follows through command 4 */
        }
    } else if (cmd == 4 && s->remaining[port]) {
        len = MIN(s->remaining[port], s->block[port]);
        debug_sdio_capture(s, port, s->offset[port], len);
        s->remaining[port] -= len;
        done = 0x40000;
    } else {
        goto unsupported;
    }
    stl_le_p(s->mem + status, ldl_le_p(s->mem + status) | done);
    return;
unsupported:
    qemu_log_mask(LOG_UNIMP, "psp2.debug-sdio: unsupported TX unit=%u port=%u cmd=%x\n", s->unit, port, cmd);
}

static uint64_t debug_sdio_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2DebugSdio *s = opaque;
    uint32_t value = 0;
    for (unsigned i = 0; i < size; i++) {
        value |= (uint32_t)s->mem[addr + i] << (i * 8);
    }
    return value;
}

static void debug_sdio_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Psp2DebugSdio *s = opaque;
    if (addr >= 0x100 && addr < 0x140) {
        unsigned port = (addr - 0x100) / 16;
        unsigned reg = addr & 15;
        if (reg >= 8 && reg + size <= 12) {
            unsigned status = 0x108 + port * 16;
            uint32_t ack = value << ((reg - 8) * 8);
            stl_le_p(s->mem + status, ldl_le_p(s->mem + status) & ~ack);
            return;
        }
        if (reg == 0 && size == 4) {
            debug_sdio_tx(s, port, value);
            return;
        }
    }
    for (unsigned i = 0; i < size; i++) {
        s->mem[addr + i] = value >> (i * 8);
    }
}

static const MemoryRegionOps debug_sdio_ops = {
    .read = debug_sdio_read, .write = debug_sdio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void debug_sdio_reset(void *opaque)
{
    Psp2DebugSdio *s = opaque;
    memset(s->mem, 0, sizeof(s->mem));
    memset(s->remaining, 0, sizeof(s->remaining));
    memset(s->offset, 0, sizeof(s->offset));
    memset(s->block, 0, sizeof(s->block));
}

static const VMStateDescription vmstate_debug_sdio = {
    .name = "psp2.debug-sdio", .version_id = 1, .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(mem, Psp2DebugSdio, 0x10000),
        VMSTATE_UINT32_ARRAY(remaining, Psp2DebugSdio, 4),
        VMSTATE_UINT32_ARRAY(offset, Psp2DebugSdio, 4),
        VMSTATE_UINT32_ARRAY(block, Psp2DebugSdio, 4),
        VMSTATE_END_OF_LIST()
    },
};

void psp2_add_debug_sdio(MemoryRegion *sysmem)
{
    for (unsigned unit = 0; unit < 2; unit++) {
        Psp2DebugSdio *s = g_new0(Psp2DebugSdio, 1);
        g_autofree char *name = g_strdup_printf("psp2.debug-sdio%u", unit);
        s->unit = unit;
        memory_region_init_io(&s->iomem, NULL, &debug_sdio_ops, s, name, 0x10000);
        memory_region_add_subregion_overlap(sysmem, 0xe5800000 + unit * 0x10000,
                                            &s->iomem, 1);
        vmstate_register(NULL, unit, &vmstate_debug_sdio, s);
        qemu_register_reset(debug_sdio_reset, s);
    }
}
