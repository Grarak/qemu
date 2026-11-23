/*
 * PlayStation Vita ("psp2") machine: the SGX's PTLA (Present and Texture Load Accelerator),
 * the transfer unit behind sceGxmTransferCopy, Fill and Downscale.
 *
 * The microkernel writes a control stream one word at a time to MASTER_PTLA_SLAVE_CMD_0
 * (0x4180) and ends it with FLUSH. The PTLA reads
 * and writes memory through the page directory BIF_BANK0's INDEX_PTLA (bits 19:16) names,
 * and FLUSH raises MASTER_EVENT_STATUS's TWOD_COMPLETE (bit 27), which the master's
 * EVENT_PDS_ENABLE sends to core 0's event program as IR0 PTLACOMPLETE (0x1000; the handler,
 * A 0x1d9e, clears it through MASTER_EVENT_HOST_CLEAR).
 *
 * What the DevKit showed, driven directly with no microkernel and through libgxm:
 *  - Surfaces: layout (bits 23:22) 0 strided, 1 tiled in 32x32 tiles row-major inside, 2
 *    twiddled (Morton, y in bit 0); format (bits 21:16); stride in bytes (bits 15:0).
 *  - 8888 into 4444, 1555 and 565 truncates. 2101010's 10-bit channels are c << 2 | c >> 6
 *    and its alpha the top 2 bits. U8, S8, U88 and 888 are the low 1, 1, 2 and 3 bytes of
 *    the 8888 word; RAW32 copies.
 *  - DOWNSCALE averages each 2x2 block per channel, truncated.
 *  - The fill colour is an 8888 word the PTLA converts: libgxm sends 0x80402010 whatever the
 *    destination, and the DevKit wrote it converted
 *    into 565, 4444 and 1555 and as the low bytes into U8, U88 and 888. Into 2101010 it wrote
 *    the word unconverted, though a copy into 2101010 converts.
 *  - SRCCK compares the source under the mask with the key: with SRCCK_PASS the matching
 *    pixels are written, without it the others.
 *  - COPYORDER names the corner the start coordinates give (0 TL, 1 BR, 2 TR, 3 BL), for the
 *    source and the destination, and the rectangle extends from there; an overlapping copy
 *    reads the whole source before it writes. Past the surface's edge, x and y differ: a
 *    rectangle reaching left of x 0 (BR, TR from (4, 4)) changed nothing on the surface,
 *    while one reaching above y 0 (BL) wrote its rows from y 0 down, with the source rows
 *    above 0 reading 0. Here the left edge, x - (width - 1), wraps at 13 bits and the row
 *    runs right from it without wrapping again, and each y wraps at 13 bits.
 *  - TWOD_COMPLETE was set at the first poll after FLUSH, and PTLA_STATUS read 0 throughout.
 *    The PTLA runs under CLKGATECTL2 AUTO.
 *
 * Model choices, not measurements:
 *  - A BLIT runs to completion when its last word is written.
 *  - The PTLA writes memory past the SLC. The DevKit test flushed the SLC before reading the
 *    destination back, so where its writes land was not seen; Sony's microkernel flushes and
 *    invalidates the SLC before every stream.
 *  - Sources other than 8888 expand to 8888 by bit replication (U8, S8, U88, 888 and the raw
 *    formats zero-extend) before conversion, colour key and downscale. A copy between equal
 *    formats, or into or out of a raw format of the same size, copies the bytes.
 *  - Tiled surfaces have the stride's width in 32-pixel tiles per row. A twiddled surface is
 *    Morton-ordered in squares of the stride's width (rounded down to a power of two), stacked
 *    down the surface; only 64x64 was measured.
 *  - Not modelled: ROT (copied unrotated), UPSCALE (nearest-neighbour), the YUV formats and
 *    SRCOFF_YUV2/3 (the blit writes nothing), RAW64 and RAW128 conversions, FENCE, and
 *    MASTER_PTLA_REQUEST's counts.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "psp2-sgx-internal.h"

#define PTLA_CTRL               0x0
#define PTLA_SRCOFF             0x1
#define PTLA_SRCOFF_YUV2        0x2
#define PTLA_SRCOFF_YUV3        0x3
#define PTLA_SRC_SURF           0x4
#define PTLA_DST_SURF           0x5
#define PTLA_BLIT               0x6
#define PTLA_FENCE              0x7
#define PTLA_FLUSH              0x8

#define PTLA_CTRL_UPSCALE       0x1
#define PTLA_CTRL_SRC_CKEY      0x2

#define PTLA_BLIT_ROT           (3u << 2)
#define PTLA_BLIT_FILL          (1u << 4)
#define PTLA_BLIT_SRCCK         (1u << 5)
#define PTLA_BLIT_UPSCALE       (1u << 6)
#define PTLA_BLIT_DOWNSCALE     (1u << 7)
#define PTLA_BLIT_SRCCK_PASS    (1u << 8)

#define PTLA_FMT_U8             0
#define PTLA_FMT_4444           1
#define PTLA_FMT_1555           2
#define PTLA_FMT_565            3
#define PTLA_FMT_U88            4
#define PTLA_FMT_888            5
#define PTLA_FMT_8888           6
#define PTLA_FMT_2101010        13
#define PTLA_FMT_S8             14
#define PTLA_FMT_RAW16          15
#define PTLA_FMT_888RSGSBS      16
#define PTLA_FMT_RAW32          17
#define PTLA_FMT_RAW64          18
#define PTLA_FMT_RAW128         19

#define TWOD_COMPLETE           0x08000000u
#define PDS_IR0_PTLACOMPLETE    0x1000u

#define PTLA_COORD(w)           ((w) >> 13 & 0x1fff)
#define PTLA_COORD_Y(w)         ((w) & 0x1fff)

/* Bytes a pixel, 0 for the YUV formats and the undefined ones. */
static unsigned ptla_bpp(unsigned format)
{
    static const uint8_t bpp[20] = {
        1, 2, 2, 2, 2, 3, 4, 0, 0, 0, 0, 0, 0, 4, 1, 2, 3, 4, 8, 16,
    };

    return format < ARRAY_SIZE(bpp) ? bpp[format] : 0;
}

static bool ptla_raw(unsigned format)
{
    return format == PTLA_FMT_RAW16 || format == PTLA_FMT_RAW32 ||
           format == PTLA_FMT_RAW64 || format == PTLA_FMT_RAW128;
}

/* A pixel as 8888 ARGB, false for a format with no 8888 form here. */
static bool ptla_decode(unsigned format, const uint8_t *p, uint32_t *argb)
{
    uint32_t v, a, r, g, b;

    switch (format) {
    case PTLA_FMT_U8:
    case PTLA_FMT_S8:
        *argb = p[0];
        return true;
    case PTLA_FMT_U88:
    case PTLA_FMT_RAW16:
        *argb = lduw_le_p(p);
        return true;
    case PTLA_FMT_888:
    case PTLA_FMT_888RSGSBS:
        *argb = p[0] | p[1] << 8 | p[2] << 16;
        return true;
    case PTLA_FMT_8888:
    case PTLA_FMT_RAW32:
        *argb = ldl_le_p(p);
        return true;
    case PTLA_FMT_4444:
        v = lduw_le_p(p);
        *argb = ((v >> 12 & 15) << 24 | (v >> 8 & 15) << 16 | (v >> 4 & 15) << 8 |
                 (v & 15)) * 0x11;
        return true;
    case PTLA_FMT_1555:
        v = lduw_le_p(p);
        r = v >> 10 & 31;
        g = v >> 5 & 31;
        b = v & 31;
        a = v >> 15 ? 0xff : 0;
        *argb = a << 24 | (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2);
        return true;
    case PTLA_FMT_565:
        v = lduw_le_p(p);
        r = v >> 11;
        g = v >> 5 & 63;
        b = v & 31;
        *argb = 0xff000000u | (r << 3 | r >> 2) << 16 | (g << 2 | g >> 4) << 8 |
                (b << 3 | b >> 2);
        return true;
    case PTLA_FMT_2101010:
        v = ldl_le_p(p);
        *argb = (v >> 30) * 0x55u << 24 | (v >> 22 & 255) << 16 | (v >> 12 & 255) << 8 |
                (v >> 2 & 255);
        return true;
    default:
        return false;
    }
}

static unsigned c10(uint32_t c)
{
    return c << 2 | c >> 6;
}

/* An 8888 ARGB pixel in format's bytes (DevKit). */
static bool ptla_encode(unsigned format, uint32_t p, uint8_t *out)
{
    uint32_t v;

    switch (format) {
    case PTLA_FMT_U8:
    case PTLA_FMT_S8:
        out[0] = p;
        return true;
    case PTLA_FMT_U88:
    case PTLA_FMT_RAW16:
        stw_le_p(out, p);
        return true;
    case PTLA_FMT_888:
    case PTLA_FMT_888RSGSBS:
        out[0] = p;
        out[1] = p >> 8;
        out[2] = p >> 16;
        return true;
    case PTLA_FMT_8888:
    case PTLA_FMT_RAW32:
        stl_le_p(out, p);
        return true;
    case PTLA_FMT_4444:
        v = (p >> 28) << 12 | (p >> 20 & 15) << 8 | (p >> 12 & 15) << 4 | (p >> 4 & 15);
        stw_le_p(out, v);
        return true;
    case PTLA_FMT_1555:
        v = (p >> 31) << 15 | (p >> 19 & 31) << 10 | (p >> 11 & 31) << 5 | (p >> 3 & 31);
        stw_le_p(out, v);
        return true;
    case PTLA_FMT_565:
        v = (p >> 19 & 31) << 11 | (p >> 10 & 63) << 5 | (p >> 3 & 31);
        stw_le_p(out, v);
        return true;
    case PTLA_FMT_2101010:
        stl_le_p(out, (p >> 30) << 30 | c10(p >> 16 & 255) << 20 | c10(p >> 8 & 255) << 10 |
                      c10(p & 255));
        return true;
    default:
        return false;
    }
}

static uint32_t ptla_morton(uint32_t x, uint32_t y, unsigned bits)
{
    uint32_t index = 0;

    for (unsigned b = 0; b < bits; b++) {
        index |= (y >> b & 1) << 2 * b | (x >> b & 1) << (2 * b + 1);
    }
    return index;
}

/* The byte offset of pixel (x, y) in a surface. */
static uint32_t ptla_offset(uint32_t surf, unsigned bpp, uint32_t x, uint32_t y)
{
    const uint32_t stride = surf & 0xffff;
    const uint32_t width = stride / bpp;
    unsigned bits;

    switch (surf >> 22 & 3) {
    case 1: {
        const uint32_t tiles = DIV_ROUND_UP(width, 32);

        return (((y / 32) * tiles + x / 32) * 1024 + (y % 32) * 32 + x % 32) * bpp;
    }
    case 2:
        bits = width ? 31 - clz32(width) : 0;
        return (ptla_morton(x, y, bits) + (y >> bits << bits) * (1u << bits)) * bpp;
    default:
        return y * stride + x * bpp;
    }
}

/* A one-page translation cache, so a blit walks the page tables once a page. */
typedef struct PtlaPage {
    bool valid, ok;
    uint32_t vpage;
    hwaddr pa;
} PtlaPage;

static bool ptla_xlate(Psp2Sgx *s, PtlaPage *c, uint32_t va, hwaddr *pa)
{
    if (!c->valid || c->vpage != va >> 12) {
        hwaddr page = 0;

        c->valid = true;
        c->vpage = va >> 12;
        c->ok = sgx_xlate(s, va & ~0xfffu, &page, "PTLA");
        c->pa = page & ~(hwaddr)0xfff;
    }
    *pa = c->pa | (va & 0xfff);
    return c->ok;
}

/* Physically contiguous bytes gathered into one write. */
typedef struct PtlaRun {
    hwaddr pa;
    unsigned length;
    uint8_t data[4096];
} PtlaRun;

static void ptla_run_flush(PtlaRun *r)
{
    if (r->length) {
        sgx_phys_write(r->pa, r->data, r->length, SGX_SLC_BYPASS);
        r->length = 0;
    }
}

static void ptla_run_put(PtlaRun *r, hwaddr pa, uint8_t byte)
{
    if (r->length && (pa != r->pa + r->length || r->length == sizeof(r->data))) {
        ptla_run_flush(r);
    }
    if (!r->length) {
        r->pa = pa;
    }
    r->data[r->length++] = byte;
}

static void ptla_read(Psp2Sgx *s, PtlaPage *c, uint32_t va, uint8_t *out, unsigned n)
{
    hwaddr pa;

    if ((va & 0xfff) + n <= 4096) {
        if (ptla_xlate(s, c, va, &pa)) {
            sgx_phys_read(pa, out, n);
        } else {
            memset(out, 0, n);
        }
        return;
    }
    for (unsigned k = 0; k < n; k++) {
        ptla_read(s, c, va + k, &out[k], 1);
    }
}

static void ptla_write(Psp2Sgx *s, PtlaPage *c, PtlaRun *r, uint32_t va, const uint8_t *in,
                       unsigned n)
{
    for (unsigned k = 0; k < n; k++) {
        hwaddr pa;

        if (ptla_xlate(s, c, va + k, &pa)) {
            ptla_run_put(r, pa, in[k]);
        }
    }
}

static void ptla_unimp(Psp2Sgx *s, const char *what, uint32_t word)
{
    qemu_log_mask(LOG_UNIMP, "psp2.sgx: PTLA %s (0x%08x) is not modelled\n", what, word);
}

static void ptla_blit(Psp2Sgx *s, uint32_t blit, uint32_t fill, uint32_t start, uint32_t size)
{
    uint32_t *const st = s->ptla;
    const uint32_t src_surf = st[SGX_PTLA_SRC_SURF], dst_surf = st[SGX_PTLA_DST_SURF];
    const unsigned sfmt = src_surf >> 16 & 0x3f, dfmt = dst_surf >> 16 & 0x3f;
    const unsigned sbpp = ptla_bpp(sfmt), dbpp = ptla_bpp(dfmt);
    const unsigned order = blit & 3;
    const int stepx = order == 1 || order == 2 ? -1 : 1;
    const int stepy = order == 1 || order == 3 ? -1 : 1;
    const uint32_t w = PTLA_COORD(size), h = PTLA_COORD_Y(size);
    const uint32_t dx = PTLA_COORD(start), dy = PTLA_COORD_Y(start);
    const uint32_t sx = PTLA_COORD(st[SGX_PTLA_SRCOFF]), sy = PTLA_COORD_Y(st[SGX_PTLA_SRCOFF]);
    uint32_t left;
    const bool fill_op = blit & PTLA_BLIT_FILL;
    const bool down = !fill_op && (blit & PTLA_BLIT_DOWNSCALE);
    const bool up = !fill_op && !down && (blit & PTLA_BLIT_UPSCALE);
    const bool ckey = !fill_op && (blit & PTLA_BLIT_SRCCK);
    const bool pass = blit & PTLA_BLIT_SRCCK_PASS;
    const uint32_t key = st[SGX_PTLA_CKEY], keymask = st[SGX_PTLA_CKEY_MASK];
    uint32_t sw = w, sh = h;
    bool raw;
    uint8_t *src = NULL, pixel[16] = { 0 }, fill_px[16] = { 0 };
    PtlaPage cache = { 0 };
    PtlaRun *run;

    if (!dbpp || (!fill_op && !sbpp)) {
        ptla_unimp(s, "YUV or undefined surface format", fill_op ? dst_surf : src_surf);
        return;
    }
    if (blit & PTLA_BLIT_ROT) {
        ptla_unimp(s, "BLIT rotation; copied unrotated", blit);
    }
    if (up) {
        ptla_unimp(s, "BLIT upscale; scaled nearest-neighbour", st[SGX_PTLA_UPSCALE]);
        sw = PTLA_COORD(st[SGX_PTLA_SRCSIZE]);
        sh = PTLA_COORD_Y(st[SGX_PTLA_SRCSIZE]);
    } else if (down) {
        sw = w * 2;
        sh = h * 2;
    }
    raw = !down && !up && sbpp == dbpp && (sfmt == dfmt || ptla_raw(sfmt) || ptla_raw(dfmt));
    if (fill_op && dfmt == PTLA_FMT_2101010) {
        stl_le_p(fill_px, fill);
    } else if (fill_op) {
        if (!ptla_encode(dfmt, fill, fill_px)) {
            ptla_unimp(s, "fill of a RAW64 or RAW128 surface; low word only", dst_surf);
            stl_le_p(fill_px, fill);
        }
    } else {
        if (!raw && (!ptla_decode(sfmt, pixel, &(uint32_t){ 0 }) ||
                     !ptla_encode(dfmt, 0, pixel))) {
            ptla_unimp(s, "conversion between these formats", src_surf ^ dst_surf);
            return;
        }
        /* The whole source first: an overlapping copy reads before it writes. */
        src = g_malloc((size_t)sw * sh * sbpp);
        left = stepx < 0 ? (sx - (sw - 1)) & 0x1fff : sx;
        for (uint32_t j = 0; j < sh; j++) {
            for (uint32_t i = 0; i < sw; i++) {
                const uint32_t u = stepx < 0 ? left + sw - 1 - i : left + i;
                const uint32_t v = (sy + stepy * (int32_t)j) & 0x1fff;

                ptla_read(s, &cache, st[SGX_PTLA_SRC_ADDR] + ptla_offset(src_surf, sbpp, u, v),
                          &src[((size_t)j * sw + i) * sbpp], sbpp);
            }
        }
    }
    cache.valid = false;
    run = g_new(PtlaRun, 1);
    run->length = 0;
    left = stepx < 0 ? (dx - (w - 1)) & 0x1fff : dx;
    for (uint32_t j = 0; j < h; j++) {
        for (uint32_t i = 0; i < w; i++) {
            const uint32_t x = stepx < 0 ? left + w - 1 - i : left + i;
            const uint32_t y = (dy + stepy * (int32_t)j) & 0x1fff;
            const uint8_t *out = pixel;

            if (fill_op) {
                out = fill_px;
            } else {
                uint32_t argb = 0;

                if (down) {
                    uint32_t sum[4] = { 0 };

                    for (unsigned k = 0; k < 4; k++) {
                        const size_t at = (size_t)(2 * j + k / 2) * sw + 2 * i + k % 2;
                        uint32_t p = 0;

                        ptla_decode(sfmt, &src[at * sbpp], &p);
                        for (unsigned c = 0; c < 4; c++) {
                            sum[c] += p >> 8 * c & 0xff;
                        }
                    }
                    for (unsigned c = 0; c < 4; c++) {
                        argb |= sum[c] / 4 << 8 * c;
                    }
                } else {
                    const uint32_t u = up ? i * sw / w : i, v = up ? j * sh / h : j;
                    const uint8_t *p = &src[((size_t)v * sw + u) * sbpp];

                    if (raw) {
                        out = p;
                    }
                    if (!ptla_decode(sfmt, p, &argb)) {
                        argb = ldl_le_p(p);
                    }
                }
                if (ckey && ((argb & keymask) == (key & keymask)) != pass) {
                    continue;
                }
                if (!raw) {
                    ptla_encode(dfmt, argb, pixel);
                }
            }
            ptla_write(s, &cache, run, st[SGX_PTLA_DST_ADDR] + ptla_offset(dst_surf, dbpp, x, y),
                       out, dbpp);
        }
    }
    ptla_run_flush(run);
    g_free(run);
    g_free(src);
}

/* FLUSH: TWOD_COMPLETE, and the master's event through core 0's event program. */
static void ptla_flush(Psp2Sgx *s)
{
    s->regs[(0x4000 + SGX_EVENT_STATUS) / 4] |= TWOD_COMPLETE;
    if (s->regs[(0x4000 + SGX_EVENT_PDS_ENABLE) / 4] & TWOD_COMPLETE) {
        sgx_queue_pds(s, s->regs[(SGX_CORE_BANK(0) + SGX_OTHER_PDS_EXEC) / 4] & ~15u,
                      s->regs[(SGX_CORE_BANK(0) + SGX_OTHER_PDS_DATA) / 4] & 31,
                      PDS_IR0_PTLACOMPLETE, 0, 1, sgx_event_sideband(s, SGX_CORE_BANK(0)));
    }
    sgx_update_irq(s);
}

/* The payload words a block header takes. */
static unsigned ptla_payload(uint32_t header)
{
    switch (header >> 28) {
    case PTLA_CTRL:
        return (header & PTLA_CTRL_SRC_CKEY ? 2 : 0) + (header & PTLA_CTRL_UPSCALE ? 1 : 0);
    case PTLA_SRCOFF:
    case PTLA_SRCOFF_YUV2:
    case PTLA_SRCOFF_YUV3:
    case PTLA_SRC_SURF:
    case PTLA_DST_SURF:
        return 1;
    case PTLA_BLIT:
        return (header & PTLA_BLIT_FILL ? 1 : 0) + 2;
    default:
        return 0;
    }
}

static void ptla_block(Psp2Sgx *s)
{
    uint32_t *const st = s->ptla;
    const uint32_t header = st[SGX_PTLA_HEADER];
    const uint32_t *p = &st[SGX_PTLA_PAYLOAD];

    switch (header >> 28) {
    case PTLA_CTRL:
        if (header & PTLA_CTRL_SRC_CKEY) {
            st[SGX_PTLA_CKEY] = *p++;
            st[SGX_PTLA_CKEY_MASK] = *p++;
        }
        if (header & PTLA_CTRL_UPSCALE) {
            st[SGX_PTLA_UPSCALE] = *p;
        }
        break;
    case PTLA_SRCOFF_YUV2:
    case PTLA_SRCOFF_YUV3:
        ptla_unimp(s, "YUV source offset", header);
        /* fall through */
    case PTLA_SRCOFF:
        st[SGX_PTLA_SRCOFF] = header & 0x03ffffff;
        st[SGX_PTLA_SRCSIZE] = p[0];
        break;
    case PTLA_SRC_SURF:
        st[SGX_PTLA_SRC_SURF] = header;
        st[SGX_PTLA_SRC_ADDR] = p[0];
        break;
    case PTLA_DST_SURF:
        st[SGX_PTLA_DST_SURF] = header;
        st[SGX_PTLA_DST_ADDR] = p[0];
        break;
    case PTLA_BLIT: {
        SgxExec *e = sgx_exec(s);
        const bool was = e->ptla_executing;

        e->ptla_executing = true;
        if (header & PTLA_BLIT_FILL) {
            ptla_blit(s, header, p[0], p[1], p[2]);
        } else {
            ptla_blit(s, header, 0, p[0], p[1]);
        }
        e->ptla_executing = was;
        break;
    }
    case PTLA_FENCE:
        /* Blits run as they are kicked: nothing is outstanding. */
        break;
    case PTLA_FLUSH:
        ptla_flush(s);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: PTLA block header 0x%08x is undefined\n",
                      header);
        break;
    }
}

/* A word written to MASTER_PTLA_SLAVE_CMD_0. */
void sgx_ptla_write(Psp2Sgx *s, uint32_t val)
{
    uint32_t *const st = s->ptla;

    if (!st[SGX_PTLA_NEED]) {
        st[SGX_PTLA_HEADER] = val;
        st[SGX_PTLA_HAVE] = 0;
        st[SGX_PTLA_NEED] = ptla_payload(val);
    } else {
        st[SGX_PTLA_PAYLOAD + st[SGX_PTLA_HAVE]++] = val;
    }
    if (st[SGX_PTLA_HAVE] == st[SGX_PTLA_NEED]) {
        st[SGX_PTLA_NEED] = 0;
        ptla_block(s);
    }
}
