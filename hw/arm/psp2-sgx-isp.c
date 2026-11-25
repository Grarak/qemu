/*
 * Vita SGX software 3D back end: the ISP, the TSP's iterators and texture issues, and the
 * PBE, per 32x32-sample tile.
 *
 * The ISP rasterises each tile's primitives into a depth, stencil and tag buffer: opaque
 * objects only update depth, stencil and the tag of the object visible at each sample, and
 * the tags are shaded when the tile ends, or before a translucent or punch-through object
 * needs what is under it (the hardware's deferred shading). Shading a pixel quad runs the
 * object's pixel PDS programs, whose DOUTI and DOUTT issues this file iterates and samples
 * into the primary attributes, and the pixel program itself as real USSE threads on the
 * tile's core and the partition's pipe (psp2-sgx-usse.c). The output registers of a pixel
 * instance are its samples' entries in the tile's output buffer: o0 holds the colour
 * already there when the program starts, and what the program leaves there is the new one.
 * A tile ends with the pixel event program once per partition; the PBE packet its EMITPIX
 * leaves stores that partition of the output buffer to memory.
 *
 * The scene still comes from the retained draws (SgxScene): the parameter buffer the TA
 * writes is not read yet.
 *
 * The tiles render on host threads of their own, each pipe's quarter of its core's tiles on one
 * thread in raster order (isp_render_tiles), while the device's worker services the
 * microkernel and the TA.
 *
 * Unknowns are marked "Open" with the reading implemented.
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "psp2-sgx-internal.h"
#include "psp2-sgx-tex.h"
#include "psp2-sgx-isp.h"
#include "psp2-frame-stream.h"

#define ISP_TILE            32                      /* samples on a side */
#define ISP_TILE_SAMPLES    (ISP_TILE * ISP_TILE)
#define ISP_OWORDS          4                       /* output buffer words of a sample */
#define ISP_TAG_NONE        0
#define ISP_TAG_PRIM        1                       /* tag n + ISP_TAG_PRIM is prim n */
#define ISP_DRAW_BG         UINT32_MAX
#define ISP_STEPS           (1u << 20)              /* instructions a pixel thread may run */
/*
 * The TA's guard band: 16.4 positions
 * biased by 1024 pixels. Open: whether a multisampled render's band counts samples.
 */
#define ISP_GUARD_MIN       (-1024.0)
#define ISP_GUARD_MAX       (3072.0 - 1.0 / 16)

#define ZLS_FORCEZLOAD      0x00000002
#define ZLS_FORCEZSTORE     0x00000004
#define ZLS_LOADTILED       0x00001000
#define ZLS_SLOADEN         0x00002000
#define ZLS_ZLOADEN         0x00004000
#define ZLS_MLOADEN         0x00008000
#define ZLS_STORETILED      0x00010000
#define ZLS_SSTOREEN        0x00020000
#define ZLS_ZSTOREEN        0x00040000
#define ZLS_MSTOREEN        0x00080000
#define RGN_EMPTY           0x00000400
#define RGN_ZLOADENABLE     0x20000000
#define RGN_ZSTOREENABLE    0x40000000

/* The PBE sideband's TILERELATIVE and SCALE_AA. */
#define PBESB_SCALE_AA      0x1
#define PBESB_TILERELATIVE  0x4

typedef struct IspVertex {
    int64_t x, y;                       /* device position in 1/16 pixel */
    float z;                            /* device depth */
    float rhw;                          /* 1 / clip w */
    float out[SGX_VERTEX_VARYINGS];     /* the output words from o4 on */
} IspVertex;

typedef struct IspPrim {
    uint32_t v[3];
    uint32_t draw;                      /* retained draw, or ISP_DRAW_BG */
    bool back;                          /* counter-clockwise: the back words apply */
    unsigned edges;                     /* 3, or 4 for the background's parallelogram */
    SgxIspEdge edge[4];
    double area;                        /* E_01(v2) of v[] as given, in 1/256 px^2 */
    double zx, zy, zc;                  /* device depth over 1/16-pixel positions */
    int64_t x0, y0, x1, y1;             /* bounding box, 1/16 pixel */
} IspPrim;

typedef struct IspDraw {
    const uint32_t *state;              /* SGX_DRAW_STATE words */
    SgxVertexLayout layout;
    bool layout_ok;
} IspDraw;

typedef struct IspQuad {
    uint32_t prim;
    unsigned px, py;                    /* tile-relative pixel of the top-left pixel */
    unsigned core, sideband;
    double b[4][3];                     /* each pixel's barycentrics at its iteration point */
    double x[4], y[4];                  /* the iteration point, in pixels */
    bool valid[4];                      /* the object covers some sample of the pixel */
    bool bary_ready;
    SgxThread *t[4];
    bool emitted;
} IspQuad;

typedef struct IspRender IspRender;

/* One core's pipe through a render's tiles (isp_streams). */
typedef struct IspStream {
    unsigned held;                      /* a worker renders its tiles; atomic */
    unsigned next, tiles;               /* its tiles rendered and in all */
    uint64_t secondary;                 /* the secondary PDS program its pipe last ran */
} IspStream;

/* What a render's tile workers share (isp_render_tiles). */
struct IspRender {
    unsigned workers;
    unsigned done;                      /* workers finished; atomic */
    bool failed;                        /* a tile failed, so the others stop; atomic */
    SgxTexShared textures;
    IspStream stream[SGX_NCORES * SGX_NPIPES];
};

/* A worker's compiled pixel programs (isp_quad_program), kept across renders. */
#define ISP_QUAD_PROGRAMS   16

typedef struct IspQuadEntry {
    SgxQuadProgram *program;            /* NULL when the program was not compilable */
    uint32_t cbase, pc;
    unsigned generation;                /* the render that last checked it; 0 for none */
} IspQuadEntry;

typedef struct IspQuadCache {
    IspQuadEntry entry[ISP_QUAD_PROGRAMS];
    SgxQuadRegs regs;
} IspQuadCache;

/*
 * A pixel primary PDS program's run for a tile (isp_pixel_pds): what it issued, the program
 * at va of units data units with IR0 ir0 on a core and pipe.
 */
typedef struct IspPdsRun {
    uint32_t va, units, ir0, core, sideband;
    bool valid, ok, emitted;
    SgxPixelInputs pixel;
} IspPdsRun;
#define ISP_PDS_RUNS        16

typedef struct IspShadePlan {
    uint32_t prim;
    const IspPrim *primitive;
    const IspDraw *draw;
    const IspPdsRun *run;
    const SgxQuadProgram *program;
    unsigned reach[3];
    bool valid;
} IspShadePlan;

#define ISP_PLANES          128

typedef struct IspPlaneEntry {
    uint32_t prim;
    unsigned word, tx, ty;
    bool valid;
    SgxIspPlane plane;
} IspPlaneEntry;

/*
 * A render: what every tile reads, set up once, then each tile's own state. Each tile worker
 * renders from a copy of its own (isp_render_tiles).
 */
typedef struct Isp {
    Psp2Sgx *s;
    SgxExec *e;                         /* the context the tiles' tasks run in */
    IspRender *render;
    SgxTaContext ta;
    SgxScene *scene;
    SgxRegionLayout l;
    uint32_t regions[SGX_NCORES];
    /* the macrotiles this kick renders (all of them but for a MACROTILE_SYNC target) */
    unsigned first_macrotile, macrotiles;
    unsigned packet_tx, packet_ty;      /* the rendered tile whose PBE packet is kept */
    unsigned sx, sy;                    /* samples per pixel along x and y: 1 or 2 */
    unsigned xs, ys;                    /* their log2 */
    uint8_t sample_pos[4][2];           /* each sample's position in its pixel, 1/16 */
    uint8_t iter_pos[2];
    IspDraw *draws;
    IspDraw bg_draw;
    uint32_t bg_state[SGX_DRAW_STATE];
    GArray *vertices, *prims;
    unsigned tiles_x, tiles_y;
    uint32_t *bin_start, *bin;
    bool bg_tag;
    uint32_t bg_prim;
    float bg_depth;
    uint8_t bg_stencil;
    bool bg_mask;
    uint32_t zls;
    /* the tile, and the part of it rendered: one pipe's quarter, samples [x0, x1) x [y0, y1) */
    unsigned tx, ty, owner;
    unsigned pipe, x0, y0, x1, y1;
    bool empty;                         /* the tile's region header says EMPTY */
    int64_t sample_x[ISP_TILE_SAMPLES], sample_y[ISP_TILE_SAMPLES];    /* isp_sample_xy() */
    float depth[ISP_TILE_SAMPLES];
    uint8_t stencil[ISP_TILE_SAMPLES];
    bool mask[ISP_TILE_SAMPLES];        /* isp_zls(): 0 rejects every object */
    uint32_t tag[ISP_TILE_SAMPLES];
    uint32_t o[ISP_TILE_SAMPLES][ISP_OWORDS];
    bool pending;                       /* some tag waits to be shaded */
    IspQuad *quad;
    /* a tile worker's: a tile failed; tile (0, 0)'s last PBE packet, for diagnostics */
    bool failed, packet_set;
    uint32_t packet[6], packet_sideband;
    IspPdsRun pds_runs[ISP_PDS_RUNS];   /* a worker's this render */
    IspPlaneEntry planes[ISP_PLANES];
    /* a worker's memory writes through the SLC, held until the render ends (isp_write) */
    GArray *writes;
    IspQuadCache *quad_cache;           /* a worker's */
    unsigned generation;                /* the render's, never 0 */
} Isp;

/*
 * Diagnostics: say what went wrong once for each distinct message, not for every pixel, and
 * stop after 256 of them, so one draw's repeated failure leaves room for the others.
 */
static void G_GNUC_PRINTF(2, 3) isp_warn(Isp *isp, const char *fmt, ...)
{
    static GMutex lock;
    static GHashTable *seen;
    static bool full;
    g_autofree char *message = NULL;
    va_list ap;

    if (qatomic_read(&full)) {
        return;
    }
    va_start(ap, fmt);
    message = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    g_mutex_lock(&lock);
    if (!seen) {
        seen = g_hash_table_new_full(g_str_hash, g_str_equal, g_free, NULL);
    }
    if (g_hash_table_size(seen) < 256 && !g_hash_table_contains(seen, message)) {
        g_hash_table_add(seen, g_strdup(message));
        qemu_log_mask(LOG_UNIMP, "psp2.sgx: software ISP: %s\n", message);
    }
    qatomic_set(&full, g_hash_table_size(seen) >= 256);
    g_mutex_unlock(&lock);
}

bool psp2_sgx_vulkan;

bool sgx_isp_soft(void)
{
    return !psp2_sgx_vulkan;
}

/*
 * A tile's memory write. A page's PTE routes it as it does a USSE store's (sgx_slc_route):
 * under Sony's BYP_CC a cache-consistent page takes it straight to memory. A worker holds the
 * rest until the render ends (isp_render_tiles), when they reach the SLC together, as the
 * host renderer's frame does. Nothing in a render reads back what it wrote.
 *
 * On the hardware a render takes a few milliseconds; here it takes tens of the guest's, and
 * the device services the microkernel meanwhile. For the next frame's TA the microkernel
 * flushes the whole SLC and then invalidates it, and quarters that reached the SLC in
 * between were dropped: the LiveArea's fade-in showed 16x16 squares of the frame before
 * last, the double buffer's older and darker step.
 */
static bool isp_write(Isp *isp, uint32_t va, const uint8_t *data, unsigned length,
                      const char *what)
{
    while (length) {
        const unsigned count = MIN(MIN(length, 4096 - (va & 4095)), SGX_WRITE_RUN);
        unsigned dm;
        uint32_t pte;
        SgxWrite *w;
        hwaddr pa;

        if (!sgx_xlate_pte(isp->s, va, &pa, &pte, what)) {
            return false;
        }
        dm = sgx_slc_route(isp->s, pte, SGX_SLC_PIXEL);
        if (!isp->writes || (dm & SGX_SLC_BYPASS)) {
            sgx_phys_write(pa, data, count, dm);
            va += count;
            data += count;
            length -= count;
            continue;
        }
        g_array_set_size(isp->writes, isp->writes->len + 1);
        w = &g_array_index(isp->writes, SgxWrite, isp->writes->len - 1);
        w->pa = pa;
        w->length = count;
        memcpy(w->data, data, count);
        va += count;
        data += count;
        length -= count;
    }
    return true;
}

static const IspDraw *isp_draw(const Isp *isp, uint32_t draw)
{
    return draw == ISP_DRAW_BG ? &isp->bg_draw : &isp->draws[draw];
}

static IspVertex *isp_vertex(const Isp *isp, uint32_t n)
{
    return &g_array_index(isp->vertices, IspVertex, n);
}

static IspPrim *isp_prim(const Isp *isp, uint32_t n)
{
    return &g_array_index(isp->prims, IspPrim, n);
}

/* ------------------------------------------------------------------ *
 * Primitive setup
 * ------------------------------------------------------------------ */

typedef struct IspClipVertex {
    double c[4];                        /* clip x, y, z, w */
    float out[SGX_VERTEX_VARYINGS];
} IspClipVertex;

/* A triangle or the background's parallelogram of vertices already in isp->vertices. */
static void isp_add_prim(Isp *isp, uint32_t draw, const uint32_t v[3], bool rect, bool cull,
                         unsigned cull_mode)
{
    IspPrim p = { .v = { v[0], v[1], v[2] }, .draw = draw };
    const IspVertex *a = isp_vertex(isp, v[0]), *b = isp_vertex(isp, v[1]);
    const IspVertex *c = isp_vertex(isp, v[2]);
    const int64_t area = (b->x - a->x) * (c->y - a->y) - (c->x - a->x) * (b->y - a->y);
    const IspVertex *order[4];
    IspVertex d;

    if (!area) {
        return;
    }
    /*
     * Culling and facing follow the winding on the screen, x right and y down, where a
     * positive area is clockwise: MTECTRL CULLMODE 1 (gxm's SCE_GXM_CULL_CW) culls it, 2 a
     * counterclockwise one. The shell's 64x64 composites submit a strip whose first
     * triangle is (0,0) (0,64) (64,0), area -4096, under CULLMODE 1, and must be drawn.
     * The back
     * words are taken for the culled sense of CULL_CW, clockwise.
     * Open: which winding selects the ISP's back-face words.
     */
    if (cull && ((cull_mode == 1 && area > 0) || (cull_mode == 2 && area < 0))) {
        return;
    }
    p.back = area > 0;
    p.area = area;
    order[0] = a;
    order[1] = area > 0 ? b : c;
    order[2] = area > 0 ? c : b;
    if (rect) {
        /* The fourth corner completes the parallelogram: v1 + v2 - v0. */
        d = *a;
        d.x = b->x + c->x - a->x;
        d.y = b->y + c->y - a->y;
        /* a, b, d, c in the same winding as a, b, c. */
        const IspVertex *ring[4] = { a, area > 0 ? b : c, &d, area > 0 ? c : b };

        for (unsigned e = 0; e < 4; e++) {
            sgx_isp_edge(&p.edge[e], ring[e]->x, ring[e]->y, ring[(e + 1) % 4]->x,
                         ring[(e + 1) % 4]->y);
        }
        p.edges = 4;
        p.x0 = MIN(MIN(a->x, b->x), MIN(c->x, d.x));
        p.x1 = MAX(MAX(a->x, b->x), MAX(c->x, d.x));
        p.y0 = MIN(MIN(a->y, b->y), MIN(c->y, d.y));
        p.y1 = MAX(MAX(a->y, b->y), MAX(c->y, d.y));
    } else {
        for (unsigned e = 0; e < 3; e++) {
            sgx_isp_edge(&p.edge[e], order[e]->x, order[e]->y, order[(e + 1) % 3]->x,
                         order[(e + 1) % 3]->y);
        }
        p.edges = 3;
        p.x0 = MIN(MIN(a->x, b->x), c->x);
        p.x1 = MAX(MAX(a->x, b->x), c->x);
        p.y0 = MIN(MIN(a->y, b->y), c->y);
        p.y1 = MAX(MAX(a->y, b->y), c->y);
    }
    /*
     * Depth is a plane over the snapped positions, evaluated per sample in double
     * precision and rounded to a float. Open: the ISP's depth precision.
     */
    {
        const IspVertex *w[3] = { a, b, c };
        double zx = 0, zy = 0;

        for (unsigned k = 0; k < 3; k++) {
            const IspVertex *e0 = w[(k + 1) % 3], *e1 = w[(k + 2) % 3];

            zx += w[k]->z * -(double)(e1->y - e0->y) / area;
            zy += w[k]->z * (double)(e1->x - e0->x) / area;
        }
        p.zx = zx;
        p.zy = zy;
        p.zc = a->z - zx * a->x - zy * a->y;
    }
    g_array_append_val(isp->prims, p);
}

/* Sutherland-Hodgman against plane . (x, y, z, w) + plane[4] >= 0. */
static unsigned isp_clip_plane(const IspClipVertex *in, unsigned count, IspClipVertex *out,
                               const double plane[5])
{
    unsigned n = 0;

    for (unsigned k = 0; k < count; k++) {
        const IspClipVertex *a = &in[k], *b = &in[(k + 1) % count];
        const double da = plane[0] * a->c[0] + plane[1] * a->c[1] + plane[2] * a->c[2] +
                          plane[3] * a->c[3] + plane[4];
        const double db = plane[0] * b->c[0] + plane[1] * b->c[1] + plane[2] * b->c[2] +
                          plane[3] * b->c[3] + plane[4];

        if (da >= 0) {
            out[n++] = *a;
        }
        if ((da >= 0) != (db >= 0)) {
            const double t = da / (da - db);
            IspClipVertex *v = &out[n++];

            for (unsigned c = 0; c < 4; c++) {
                v->c[c] = a->c[c] + (b->c[c] - a->c[c]) * t;
            }
            for (unsigned w = 0; w < SGX_VERTEX_VARYINGS; w++) {
                v->out[w] = a->out[w] + (b->out[w] - a->out[w]) * (float)t;
            }
        }
    }
    return n;
}

/*
 * One triangle of a draw, in clip space: the TA clips it to -w <= z <= w (gxm's viewport
 * transform takes depth = zOffset + zScale * z / w) and to its guard band, and the
 * viewport transform snaps the positions to 16.4 fixed point, to nearest with ties up
 * (DevKit, 4x multisampling: an edge at 6.5/16 covers a sample at 6/16). Open: ties below zero.
 */
static void isp_triangle(Isp *isp, uint32_t draw, const IspClipVertex *tri, bool cull)
{
    const uint32_t *state = isp->draws[draw].state;
    float vp[6], wclamp;
    IspClipVertex a[16], b[16];
    unsigned count = 3, planes = 6;
    /* x_device = xoff + xscale * x / w in the guard band: xscale * x + (xoff - min) w >= 0. */
    double plane[7][5] = {
        { 0, 0, 1, 1, 0 },
        { 0, 0, -1, 1, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 0, 0 },
        { 0, 0, 0, 1, 0 },
    };

    memcpy(vp, state + 12, sizeof(vp));
    plane[2][0] = vp[1];
    plane[2][3] = vp[0] - ISP_GUARD_MIN;
    plane[3][0] = -vp[1];
    plane[3][3] = ISP_GUARD_MAX - vp[0];
    plane[4][1] = vp[3];
    plane[4][3] = vp[2] - ISP_GUARD_MIN;
    plane[5][1] = -vp[3];
    plane[5][3] = ISP_GUARD_MAX - vp[2];
    /*
     * MTECTRL WCLAMPEN (bit 15) with MTE_WCLAMP (state word 20): W below the clamp is
     * clipped away (w - wclamp >= 0). Open: whether the MTE clamps such W instead.
     */
    memcpy(&wclamp, &state[20], sizeof(wclamp));
    if ((state[21] & (1u << 15)) && isfinite(wclamp)) {
        plane[6][4] = -(double)wclamp;
        planes = 7;
    }
    memcpy(a, tri, 3 * sizeof(*tri));
    for (unsigned p = 0; p < planes && count >= 3; p++) {
        count = isp_clip_plane(a, count, b, plane[p]);
        memcpy(a, b, count * sizeof(*a));
    }
    if (count < 3) {
        return;
    }
    {
        const uint32_t first = isp->vertices->len;

        for (unsigned k = 0; k < count; k++) {
            IspVertex v;
            const double w = a[k].c[3];

            if (!(w > 0)) {
                g_array_set_size(isp->vertices, first);
                return;
            }
            v.x = floor(((double)vp[0] + (double)vp[1] * (a[k].c[0] / w)) * 16 + 0.5);
            v.y = floor(((double)vp[2] + (double)vp[3] * (a[k].c[1] / w)) * 16 + 0.5);
            v.z = (float)((double)vp[4] + (double)vp[5] * (a[k].c[2] / w));
            v.rhw = (float)(1 / w);
            memcpy(v.out, a[k].out, sizeof(v.out));
            g_array_append_val(isp->vertices, v);
        }
        for (unsigned k = 1; k + 1 < count; k++) {
            const uint32_t v[3] = { first, first + k, first + k + 1 };

            isp_add_prim(isp, draw, v, false, cull, state[21] & 3);
        }
    }
}

static void isp_clip_vertex(const SgxScene *scene, unsigned draw, unsigned n, IspClipVertex *v)
{
    const uint32_t *vertex = sgx_draw_vertex(scene, draw, n);

    for (unsigned k = 0; k < 4; k++) {
        float f;

        memcpy(&f, &vertex[k], sizeof(f));
        v->c[k] = f;
    }
    /* The vertex task's own output (sgx_usse_vertices): the viewport below is gxm's. */
    memcpy(v->out, vertex + 4, sizeof(v->out));
}

/*
 * Line and point lists: a line is the quad 'width' pixels across its minor axis,
 * as OpenGL's non-antialiased lines are, and a point the square 'width' pixels on a side,
 * each new corner keeping its source's W and outputs (as the host raster expands them).
 * Open: which pixels the ISP's line and point objects cover at their edges.
 */
static void isp_expand(Isp *isp, unsigned draw, const IspClipVertex *a, const IspClipVertex *b,
                       bool line, double width)
{
    const float *vp = (const float *)(isp->draws[draw].state + 12);
    double ox[2] = { width / 2, width / 2 }, oy[2] = { width / 2, -width / 2 };
    IspClipVertex corner[4];

    if (line) {
        const double dx = vp[1] * (b->c[0] / b->c[3] - a->c[0] / a->c[3]);
        const double dy = vp[3] * (b->c[1] / b->c[3] - a->c[1] / a->c[3]);

        if (fabs(dx) >= fabs(dy)) {
            ox[0] = ox[1] = 0;
            oy[1] = oy[0];
        } else {
            oy[0] = oy[1] = 0;
        }
    }
    for (unsigned k = 0; k < 4; k++) {
        const IspClipVertex *p = line && k >= 2 ? b : a;
        const double sign = k & 1 ? -1 : 1;

        corner[k] = *p;
        corner[k].c[0] += sign * ox[k / 2] / vp[1] * p->c[3];
        corner[k].c[1] += sign * oy[k / 2] / vp[3] * p->c[3];
    }
    {
        const IspClipVertex t0[3] = { corner[0], corner[line ? 1 : 2], corner[line ? 2 : 1] };
        const IspClipVertex t1[3] = { corner[line ? 2 : 0], corner[1], corner[3] };

        isp_triangle(isp, draw, t0, false);
        isp_triangle(isp, draw, t1, false);
    }
}

static void isp_setup_draw(Isp *isp, unsigned draw)
{
    const SgxScene *scene = isp->scene;
    IspDraw *d = &isp->draws[draw];
    const unsigned vertices = scene->vertices[draw], primitive = scene->primitive[draw];
    Error *err = NULL;
    IspClipVertex t[3];

    d->state = sgx_draw_state(scene, draw);
    d->layout_ok = sgx_vertex_layout(d->state[19], d->state[22], &d->layout, &err);
    if (!d->layout_ok) {
        isp_warn(isp, "draw %u: %s; its outputs iterate as zeros", draw,
                 error_get_pretty(err));
        error_free(err);
    }
    if (primitive == 0) {
        for (unsigned n = 0; n + 2 < vertices; n += 3) {
            for (unsigned k = 0; k < 3; k++) {
                isp_clip_vertex(scene, draw, n + k, &t[k]);
            }
            isp_triangle(isp, draw, t, true);
        }
    } else if (primitive == 3) {
        /* Strip triangles alternate their first two vertices to keep one winding. */
        for (unsigned n = 0; n + 2 < vertices; n++) {
            isp_clip_vertex(scene, draw, n + (n & 1), &t[0]);
            isp_clip_vertex(scene, draw, n + 1 - (n & 1), &t[1]);
            isp_clip_vertex(scene, draw, n + 2, &t[2]);
            isp_triangle(isp, draw, t, true);
        }
    } else if (primitive == 4) {
        /* A triangle fan: every triangle starts at the first vertex. */
        for (unsigned n = 1; n + 1 < vertices; n++) {
            isp_clip_vertex(scene, draw, 0, &t[0]);
            isp_clip_vertex(scene, draw, n, &t[1]);
            isp_clip_vertex(scene, draw, n + 1, &t[2]);
            isp_triangle(isp, draw, t, true);
        }
    } else if (primitive == 1 || primitive == 2) {
        /* ISPA PLWIDTH (bits 31..28) as the width less one, as the host raster reads it. */
        const unsigned width = (d->state[1] >> 28) + 1;

        for (unsigned n = 0; n + (primitive == 1) < vertices; n += primitive == 1 ? 2 : 1) {
            double size = width;

            isp_clip_vertex(scene, draw, n, &t[0]);
            if (primitive == 1) {
                isp_clip_vertex(scene, draw, n + 1, &t[1]);
            } else if (d->layout_ok && d->layout.point_size >= 4) {
                size = t[0].out[d->layout.point_size - 4];
            }
            if (!(t[0].c[3] > 0) || (primitive == 1 && !(t[1].c[3] > 0)) || !(size > 0)) {
                continue;
            }
            isp_expand(isp, draw, &t[0], primitive == 1 ? &t[1] : &t[0], primitive == 1, size);
        }
    }
}

/*
 * The background object (EUR_CR_ISP_BGOBJTAG, gpu_es4 0x8100c008): an opaque rectangle
 * at the BGOBJDEPTH depth behind everything, shaded through its own PDS programs wherever
 * no other object covers it. Its record lies VERTEXPTR 16-byte units into the 3D request
 * base: the PDS state words (secondary pointer, DMS info, primary pointer) as a draw's
 * words 7..9, TSPDATASIZE varying words for each of three corners, two words, then each
 * corner's 16.4 X and Y (biased by 1024 pixels) and Z. The corners are the rectangle's
 * origin and the ends of its two sides.
 */
static bool isp_setup_background(Isp *isp)
{
    Psp2Sgx *s = isp->s;
    const uint32_t bgobj = s->regs[0x4bc / 4], tag = s->regs[0x4c4 / 4];
    const unsigned tsp = MIN((tag >> 24) & 63, 4u);
    const uint32_t record = (s->regs[0xcac / 4] & 0xfff00000) + (tag & 0xffffff) * 16;
    uint32_t words[3 + 12 + 2 + 6];
    uint32_t v[3];

    memcpy(&isp->bg_depth, &s->regs[0x4b8 / 4], sizeof(isp->bg_depth));
    isp->bg_stencil = bgobj & 0xff;
    isp->bg_mask = bgobj & 0x100;
    isp->bg_tag = bgobj & 0x200;
    isp->bg_prim = UINT32_MAX;
    if (!isp->bg_tag) {
        return true;
    }
    if (!sgx_vread_words(s, record, words, 3 + tsp * 3 + 2 + 6, "ISP background")) {
        return false;
    }
    memset(isp->bg_state, 0, sizeof(isp->bg_state));
    isp->bg_state[1] = 0x01c00000;          /* opaque, DCMPMODE ALWAYS */
    isp->bg_state[3] = 0x0e000000;
    memcpy(&isp->bg_state[7], words, 3 * sizeof(uint32_t));
    isp->bg_draw.state = isp->bg_state;
    isp->bg_draw.layout = (SgxVertexLayout){ .words = 4 + tsp, .base = -1, .base_set = -1,
                                             .point_size = -1 };
    for (unsigned n = 0; n < SGX_TEXCOORDS; n++) {
        isp->bg_draw.layout.texcoord[n] = -1;
    }
    if (tsp) {
        isp->bg_draw.layout.texcoord[0] = 4;
        isp->bg_draw.layout.lanes[0] = tsp;
    }
    isp->bg_draw.layout_ok = true;
    for (unsigned k = 0; k < 3; k++) {
        const uint32_t xy = words[3 + tsp * 3 + 2 + k * 2];
        IspVertex vertex = {
            .x = (int64_t)(xy >> 16) - 0x4000,
            .y = (int64_t)(xy & 0xffff) - 0x4000,
            .z = isp->bg_depth,
            .rhw = 1,
        };

        memcpy(vertex.out, words + 3 + k * tsp, tsp * sizeof(uint32_t));
        v[k] = isp->vertices->len;
        g_array_append_val(isp->vertices, vertex);
    }
    isp_add_prim(isp, ISP_DRAW_BG, v, true, false, 0);
    if (isp->prims->len) {
        isp->bg_prim = isp->prims->len - 1;
    }
    return true;
}

/* Each tile's primitives in submission order. */
static void isp_bin(Isp *isp)
{
    const unsigned tiles = isp->tiles_x * isp->tiles_y;
    uint32_t *count = g_new0(uint32_t, tiles + 1);
    const int64_t tile_w = ISP_TILE / isp->sx * 16, tile_h = ISP_TILE / isp->sy * 16;

    for (unsigned pass = 0; pass < 2; pass++) {
        if (pass) {
            uint32_t total = 0;

            for (unsigned t = 0; t < tiles; t++) {
                const uint32_t n = count[t];

                count[t] = total;
                isp->bin_start[t] = total;
                total += n;
            }
            isp->bin_start[tiles] = total;
            isp->bin = g_new(uint32_t, MAX(total, 1u));
        }
        for (uint32_t n = 0; n < isp->prims->len; n++) {
            const IspPrim *p = isp_prim(isp, n);
            int64_t x0, x1, y0, y1;

            if (n == isp->bg_prim) {
                continue;
            }
            x0 = MAX(p->x0 / tile_w - (p->x0 < 0), 0);
            y0 = MAX(p->y0 / tile_h - (p->y0 < 0), 0);
            x1 = MIN(p->x1 / tile_w, (int64_t)isp->tiles_x - 1);
            y1 = MIN(p->y1 / tile_h, (int64_t)isp->tiles_y - 1);
            for (int64_t ty = y0; ty <= y1; ty++) {
                for (int64_t tx = x0; tx <= x1; tx++) {
                    const unsigned t = ty * isp->tiles_x + tx;

                    if (pass) {
                        isp->bin[count[t]++] = n;
                    } else {
                        count[t]++;
                    }
                }
            }
        }
    }
    g_free(count);
}

/* floor(a / b) for b > 0. */
static int64_t isp_floordiv(int64_t a, int64_t b)
{
    return a / b - (a % b < 0);
}

/*
 * The TE's binning, which decides the tiles a TA clears EMPTY in (sgx_scene_regions): a
 * primitive goes to a tile when its bounding box, floor(min / tile)..floor(max / tile) in
 * 1/16 pixel, includes the tile and sgx_isp_tile_touched holds. Zero-area and culled primitives go nowhere, and neither does one whose bounding
 * box holds no pixel centre (measured at one sample per pixel, so the centre test is applied
 * there only). The DevKit's rectangle over x 96..352 and y 96..256 touched tile columns 3..11
 * and rows 3..8.
 * The primitives are the ISP's own setup: its clipping, snapping and culling.
 * touched[] holds a byte per on-screen tile, x fastest.
 */
void sgx_isp_scene_tiles(Psp2Sgx *s, const SgxScene *scene, const SgxRegionLayout *l,
                         uint8_t *touched)
{
    const unsigned tiles_x = l->xmax + 1, tiles_y = l->ymax + 1;
    const int64_t tw = ISP_TILE / l->samples_x * 16, th = ISP_TILE / l->samples_y * 16;
    const bool centres = l->samples_x == 1 && l->samples_y == 1;
    Isp *isp = g_new0(Isp, 1);

    memset(touched, 0, tiles_x * tiles_y);
    isp->s = s;
    isp->scene = (SgxScene *)scene;
    isp->vertices = g_array_new(false, false, sizeof(IspVertex));
    isp->prims = g_array_new(false, false, sizeof(IspPrim));
    isp->draws = g_new0(IspDraw, MAX(scene->draw_count, 1u));
    for (unsigned draw = 0; draw < scene->draw_count; draw++) {
        isp_setup_draw(isp, draw);
    }
    for (uint32_t n = 0; n < isp->prims->len; n++) {
        const IspPrim *p = isp_prim(isp, n);
        int64_t x0, x1, y0, y1;

        /* Pixel centres lie at 16 i + 8. */
        if (centres && (isp_floordiv(p->x1 - 8, 16) < -isp_floordiv(8 - p->x0, 16) ||
                        isp_floordiv(p->y1 - 8, 16) < -isp_floordiv(8 - p->y0, 16))) {
            continue;
        }
        x0 = MAX(isp_floordiv(p->x0, tw), 0);
        y0 = MAX(isp_floordiv(p->y0, th), 0);
        x1 = MIN(isp_floordiv(p->x1, tw), (int64_t)tiles_x - 1);
        y1 = MIN(isp_floordiv(p->y1, th), (int64_t)tiles_y - 1);
        for (int64_t ty = y0; ty <= y1; ty++) {
            for (int64_t tx = x0; tx <= x1; tx++) {
                uint8_t *t = &touched[ty * tiles_x + tx];

                *t = *t || sgx_isp_tile_touched(p->edge, p->edges, tx * tw, ty * th, tw, th);
            }
        }
    }
    g_array_free(isp->vertices, true);
    g_array_free(isp->prims, true);
    g_free(isp->draws);
    g_free(isp);
}

/* ------------------------------------------------------------------ *
 * Iteration
 * ------------------------------------------------------------------ */

/* A sample's position in 1/16 pixel, from its index in the tile. */
static inline void isp_sample_xy(const Isp *isp, unsigned sample, int64_t *x, int64_t *y)
{
    *x = isp->sample_x[sample];
    *y = isp->sample_y[sample];
}

/* The tile's sample that is sample i of tile-relative pixel (px, py). */
static inline unsigned isp_sample(const Isp *isp, unsigned px, unsigned py, unsigned i)
{
    return ((py << isp->ys) + (i >> isp->xs)) * ISP_TILE + (px << isp->xs) + (i & (isp->sx - 1));
}

/* Each sample n of the part of the tile being rendered (Isp x0..x1, y0..y1). */
#define ISP_FOR_SAMPLES(isp, n) \
    for (unsigned n##_row = (isp)->y0; n##_row < (isp)->y1; n##_row++) \
        for (unsigned n = n##_row * ISP_TILE + (isp)->x0; \
             n < n##_row * ISP_TILE + (isp)->x1; n++)

/* Each pixel quad (px, py), its top-left pixel, of that part. */
#define ISP_FOR_QUADS(isp, px, py) \
    for (unsigned py = (isp)->y0 >> (isp)->ys; py < (isp)->y1 >> (isp)->ys; py += 2) \
        for (unsigned px = (isp)->x0 >> (isp)->xs; px < (isp)->x1 >> (isp)->xs; px += 2)

/*
 * Each sample's position in 1/16 pixel for the tile at (isp->tx, isp->ty), in the part of
 * it being rendered.
 */
static void isp_tile_samples(Isp *isp)
{
    ISP_FOR_SAMPLES(isp, sample) {
        const unsigned col = sample % ISP_TILE, row = sample / ISP_TILE;
        const unsigned i = (col & (isp->sx - 1)) + ((row & (isp->sy - 1)) << isp->xs);

        isp->sample_x[sample] = ((int64_t)isp->tx * (ISP_TILE >> isp->xs) + (col >> isp->xs)) *
                                16 + isp->sample_pos[i][0];
        isp->sample_y[sample] = ((int64_t)isp->ty * (ISP_TILE >> isp->ys) + (row >> isp->ys)) *
                                16 + isp->sample_pos[i][1];
    }
}

/* The samples of an IspRange, and the pixel quads holding any of them, in the same orders. */
typedef struct IspRange {
    unsigned c0, c1, r0, r1;            /* sample columns and rows, ends excluded */
} IspRange;

#define ISP_FOR_RANGE(isp, r, n) \
    for (unsigned n##_row = (r)->r0; n##_row < (r)->r1; n##_row++) \
        for (unsigned n = n##_row * ISP_TILE + (r)->c0; n < n##_row * ISP_TILE + (r)->c1; n++)

#define ISP_FOR_RANGE_QUADS(isp, r, px, py) \
    for (unsigned py = ((r)->r0 >> (isp)->ys) & ~1u; \
         py < ((r)->r1 + (isp)->sy - 1) >> (isp)->ys; py += 2) \
        for (unsigned px = ((r)->c0 >> (isp)->xs) & ~1u; \
             px < ((r)->c1 + (isp)->sx - 1) >> (isp)->xs; px += 2)

/* Barycentrics of the prim's v[0..2] at a 1/16-pixel point. */
static void isp_barycentric(const Isp *isp, const IspPrim *p, double x, double y, double b[3])
{
    const IspVertex *v[3] = { isp_vertex(isp, p->v[0]), isp_vertex(isp, p->v[1]),
                              isp_vertex(isp, p->v[2]) };

    for (unsigned k = 0; k < 3; k++) {
        const IspVertex *a = v[(k + 1) % 3], *c = v[(k + 2) % 3];

        b[k] = ((double)(c->x - a->x) * (y - a->y) - (double)(c->y - a->y) * (x - a->x)) /
               p->area;
    }
}

static void isp_quad_barycentric(const Isp *isp, IspQuad *quad)
{
    if (!quad->bary_ready) {
        const IspPrim *primitive = isp_prim(isp, quad->prim);

        for (unsigned pixel = 0; pixel < 4; pixel++) {
            isp_barycentric(isp, primitive, quad->x[pixel] * 16,
                            quad->y[pixel] * 16, quad->b[pixel]);
        }
        quad->bary_ready = true;
    }
}

/*
 * The TITR iterates texture coordinates at 32 bits and quantises them to 24 bits before the
 * perspective division (GPU User's Guide, "TITR"). The 24-bit format is not documented; a
 * float with a 16-bit mantissa, as FP24 formats of the time had, is taken.
 * Open: the 24-bit format.
 */
static double isp_fp24(double value)
{
    uint64_t bits;
    int exponent;

    /*
     * 17 significant bits, nearest and ties to even: the 36 low bits of a normal double's
     * 53 rounded away on the bits, a carry moving into the exponent.
     */
    memcpy(&bits, &value, sizeof(bits));
    if (((bits >> 52) & 0x7ff) - 1 < 0x7fe) {
        bits += 0x7ffffffffull + ((bits >> 36) & 1);
        bits &= ~0xfffffffffull;
        memcpy(&value, &bits, sizeof(value));
        return value;
    }
    if (!isfinite(value) || !value) {
        return value;
    }
    value = frexp(value, &exponent);                /* a subnormal double */
    return ldexp(nearbyint(ldexp(value, 17)), exponent - 17);
}

/* v rounded to nearest (ties to even) or truncated to a significand of bits bits. */
static double isp_significand(double v, int bits, bool nearest)
{
    return sgx_isp_significand_reference(v, bits, nearest);
}

/*
 * A screen-linear USE iterator (the UITR) at the point (x, y) in pixels, as the DevKit
 * computes it. The TSP sets the plane up for
 * each tile, with the vertices relative to the tile's top-left corner:
 * - R is 1/det truncated to 24 significant bits;
 * - the x and y slopes are rounded to nearest at 16;
 * - the value at the corner is Cramer's rule (the vertex values over det) rounded at 25.
 * The value at the point follows exactly from those and is truncated to 16 significant bits,
 * so the F32 the USSE reads has its low 8 mantissa bits clear. Over 24 rectangles in four lanes
 * (r, g of V0; u, v of TC0) it matches 99.0% of the DevKit's values bit for bit (97.9 to 99.6%
 * per lane; the plain plane matched 12.9%). Most of the rest are one unit low where the exact
 * value lies on a 16-bit boundary, which the DevKit reaches and this model misses.
 * Not measured: back faces (a negative det), multisampled tiles, colours other than 0 and 1.
 * NaN for a degenerate triangle.
 */
static double isp_uitr_linear(const Isp *isp, const IspVertex *const v[3], unsigned word,
                              double x, double y)
{
    const double tx = (double)isp->tx * (ISP_TILE / isp->sx);
    const double ty = (double)isp->ty * (ISP_TILE / isp->sy);
    double X[3], Y[3], a[3], det, r, dx, dy, c;

    for (unsigned i = 0; i < 3; i++) {
        X[i] = v[i]->x / 16.0 - tx;
        Y[i] = v[i]->y / 16.0 - ty;
        a[i] = v[i]->out[word];
    }
    det = (X[1] - X[0]) * (Y[2] - Y[0]) - (X[2] - X[0]) * (Y[1] - Y[0]);
    if (!det) {
        return NAN;
    }
    r = isp_significand(1.0 / det, 24, false);
    dx = isp_significand(((a[1] - a[0]) * (Y[2] - Y[0]) - (a[2] - a[0]) * (Y[1] - Y[0])) * r,
                         16, true);
    dy = isp_significand(((X[1] - X[0]) * (a[2] - a[0]) - (X[2] - X[0]) * (a[1] - a[0])) * r,
                         16, true);
    c = isp_significand((a[0] * (X[1] * Y[2] - X[2] * Y[1]) + a[1] * (X[2] * Y[0] - X[0] * Y[2]) +
                         a[2] * (X[0] * Y[1] - X[1] * Y[0])) * r, 25, true);
    return isp_significand(c + dx * (x - tx) + dy * (y - ty), 16, false);
}

/* The output word and lanes a DOUTI set names for a draw; -1 for none. */
static int isp_set_word(const IspDraw *d, unsigned use, unsigned *lanes)
{
    const SgxVertexLayout *l = &d->layout;

    if (!d->layout_ok) {
        return -1;
    }
    if (use == 10) {
        /* USEISSUE V0, the base colour. */
        *lanes = 4;
        return l->base >= 4 ? l->base - 4 : -1;
    }
    if (use >= SGX_VERTEX_SETS) {
        return -1;
    }
    /*
     * A vertex's sets are packed in set order, so an absent set has no words and its
     * offset is the next present set's: an iterator of it reads that one (Settings' DOUTI
     * 0x2ec01900, a TC1 iterator under TEXSIZE 0x1c1, as the host raster reads it).
     */
    while (use < SGX_VERTEX_SETS - 1 && l->texcoord[use] < 0) {
        use++;
    }
    if (l->texcoord[use] < 4) {
        return -1;
    }
    *lanes = l->lanes[use];
    return l->texcoord[use] - 4;
}

/*
 * Lane values of a set for quad pixel k: perspective-correct, the vertex values weighted
 * by 1/w, or linear in screen space. Lanes past the set's own are zero, as the host raster
 * iterates them, except the third lane of a texture coordinate (quantise) from a two-lane
 * set, which is 1: a CUBE texture read with texture2D on the DevKit took (u, v, 1), face +Z
 * at x = 16 + 16u in a 32x32 target. The other padding lanes were not measured.
 */
static void isp_attribute(const Isp *isp, IspQuad *q, unsigned k,
                          const IspDraw *d, unsigned use, unsigned lanes,
                          bool perspective, bool quantise, double value[4])
{
    const IspPrim *p = isp_prim(isp, q->prim);
    const IspVertex *v[3] = { isp_vertex(isp, p->v[0]), isp_vertex(isp, p->v[1]),
                              isp_vertex(isp, p->v[2]) };
    const double *b = q->b[k];
    unsigned set_lanes = 0;
    const int word = isp_set_word(d, use, &set_lanes);
    double rhw = 0;

    isp_quad_barycentric(isp, q);
    for (unsigned c = 0; c < 4; c++) {
        value[c] = 0;
    }
    if (use == 13) {
        /*
         * USEISSUE POSITION: the pixel's position at its iteration point,
         * its depth there and 1/w, as psp2cgc's WPOS reads it.
         */
        value[0] = q->x[k];
        value[1] = q->y[k];
        value[2] = p->zc + p->zx * q->x[k] * 16 + p->zy * q->y[k] * 16;
        for (unsigned i = 0; i < 3; i++) {
            value[3] += b[i] * v[i]->rhw;
        }
        return;
    }
    if (word < 0) {
        return;
    }
    for (unsigned i = 0; i < 3; i++) {
        rhw += b[i] * v[i]->rhw;
    }
    for (unsigned c = 0; c < MIN(lanes, set_lanes); c++) {
        double sum = 0;

        if (word + c >= SGX_VERTEX_VARYINGS) {
            break;
        }
        for (unsigned i = 0; i < 3; i++) {
            sum += b[i] * v[i]->out[word + c] * (perspective ? v[i]->rhw : 1);
        }
        if (quantise) {
            sum = isp_fp24(sum);
        }
        if (!perspective && !quantise) {
            const double linear = isp_uitr_linear(isp, v, word + c, q->x[k], q->y[k]);

            sum = isnan(linear) ? sum : linear;
        }
        value[c] = perspective ? sum / (quantise ? isp_fp24(rhw) : rhw) : sum;
    }
    if (quantise && set_lanes == 2 && lanes > 2) {
        value[2] = 1;
    }
}

/* Lanes into words: one F32 lane a word, or two F16 lanes, an odd last one alone. */
static void isp_pack_lanes(const double value[4], unsigned lanes, bool f16, uint32_t *words,
                           unsigned stride, unsigned count)
{
    for (unsigned w = 0; w < count; w++) {
        uint32_t word = 0;

        if (f16) {
            for (unsigned h = 0; h < 2; h++) {
                if (w * 2 + h < lanes) {
                    word |= (uint32_t)sgx_float_to_half(value[w * 2 + h]) << (16 * h);
                }
            }
        } else if (w < lanes) {
            const float f = value[w];

            memcpy(&word, &f, sizeof(f));
        }
        words[w * stride] = word;
    }
}

static const SgxIspPlane *isp_plane(Isp *isp, uint32_t prim, unsigned word)
{
    IspPlaneEntry *entry = &isp->planes[(prim * 17 + word) & (ISP_PLANES - 1)];

    if (!entry->valid || entry->prim != prim || entry->word != word ||
        entry->tx != isp->tx || entry->ty != isp->ty) {
        const IspPrim *primitive = isp_prim(isp, prim);
        int64_t xy[3][2];
        double attribute[3];

        for (unsigned vertex = 0; vertex < 3; vertex++) {
            const IspVertex *position = isp_vertex(isp, primitive->v[vertex]);

            xy[vertex][0] = position->x;
            xy[vertex][1] = position->y;
            attribute[vertex] = position->out[word];
        }
        sgx_isp_plane_setup(&entry->plane, xy, attribute,
                             (double)isp->tx * (ISP_TILE / isp->sx),
                             (double)isp->ty * (ISP_TILE / isp->sy));
        entry->prim = prim;
        entry->word = word;
        entry->tx = isp->tx;
        entry->ty = isp->ty;
        entry->valid = true;
    }
    return &entry->plane;
}

static void isp_attribute_quad(Isp *isp, IspQuad *quad, const IspDraw *draw,
                               unsigned use, unsigned lanes, bool perspective,
                               double value[4][4])
{
    unsigned set_lanes = 0;
    const int word = isp_set_word(draw, use, &set_lanes);

    if (perspective || use == 13) {
        for (unsigned pixel = 0; pixel < 4; pixel++) {
            isp_attribute(isp, quad, pixel, draw, use, lanes, perspective, false, value[pixel]);
        }
        return;
    }
    memset(value, 0, sizeof(double) * 16);
    if (word < 0) {
        return;
    }
    for (unsigned lane = 0; lane < MIN(lanes, set_lanes) && word + lane < SGX_VERTEX_VARYINGS;
         lane++) {
        double linear[4];

        sgx_isp_plane_quad(isp_plane(isp, quad->prim, word + lane), quad->x, quad->y, linear);
        for (unsigned pixel = 0; pixel < 4; pixel++) {
            if (isnan(linear[pixel])) {
                const IspPrim *primitive = isp_prim(isp, quad->prim);
                double sum = 0;

                isp_quad_barycentric(isp, quad);
                for (unsigned vertex = 0; vertex < 3; vertex++) {
                    sum += quad->b[pixel][vertex] *
                           isp_vertex(isp, primitive->v[vertex])->out[word + lane];
                }
                linear[pixel] = sum;
            }
            value[pixel][lane] = linear[pixel];
        }
    }
}

static void isp_pack_quad(const double value[4][4], unsigned lanes, bool f16,
                           uint32_t *words[4], unsigned at, unsigned stride, unsigned count)
{
    if (!f16) {
        for (unsigned pixel = 0; pixel < 4; pixel++) {
            isp_pack_lanes(value[pixel], lanes, false, words[pixel] + at * stride, stride, count);
        }
        return;
    }
    for (unsigned word = 0; word < count; word++) {
        uint32_t packed[4] = { 0 };

        for (unsigned half = 0; half < 2 && word * 2 + half < lanes; half++) {
            float lane[4];
            uint16_t narrowed[4];

            for (unsigned pixel = 0; pixel < 4; pixel++) {
                lane[pixel] = value[pixel][word * 2 + half];
            }
            sgx_float_to_half4(lane, narrowed);
            for (unsigned pixel = 0; pixel < 4; pixel++) {
                packed[pixel] |= (uint32_t)narrowed[pixel] << (16 * half);
            }
        }
        for (unsigned pixel = 0; pixel < 4; pixel++) {
            words[pixel][(at + word) * stride] = packed[pixel];
        }
    }
}

/*
 * The PDS program's DOUTU: each of the quad's four pixels becomes a data instance of the
 * task, a USSE thread whose PA holds the issues in PDS order (a DOUTI's USE iterator words,
 * then its texture result), and whose output registers are the pixel's entry in the output
 * buffer. A pixel the object does not cover is an invalid instance (SgxThread.invalid).
 * A DOUTA in a pixel primary program writes dword AO of the task's attribute chunk, which
 * is instance-major: USEATTRIBUTESIZE x 4 dwords an instance, instance 1 the pixel right of
 * instance 0. On the DevKit only one task per primitive and tile read those words back;
 * every other instance read stale unified-store words. Which task is not settled, so pa, the program's own attribute writes, is not
 * used: the words the program's issues leave alone start at zero, standing in for stale.
 * Open: which task reads the words, and DOUTD in a pixel primary.
 * isp_attributes() writes the iterated and sampled words into the instances' PA words,
 * words[k] instance k's first and stride apart.
 */
static bool isp_attributes(Isp *isp, IspQuad *q, const SgxPixelInputs *pixel,
                           uint32_t *words[4], unsigned stride)
{
    Psp2Sgx *s = isp->s;
    const IspDraw *d = isp_draw(isp, isp_prim(isp, q->prim)->draw);
    unsigned at = 0, unit = 0;
    static bool warned_pa;

    if (pixel->pa_written && !warned_pa) {
        warned_pa = true;
        isp_warn(isp, "a pixel primary PDS program writes attributes with DOUTA or DOUTD; "
                 "on the DevKit most instances read stale words there, here zero");
    }
    /*
     * DOUTU1 TEXTUREDEPENDENCY (bit 3) holds the
     * task until its issued samples land. Without it the DevKit's program read stale words
     * where the samples go; here they are there at once.
     */
    if (pixel->textures && !(pixel->doutu[1] & (1u << 3))) {
        isp_warn(isp, "a pixel primary issues %u texture(s) without DOUTU TEXTUREDEPENDENCY; "
                 "on the DevKit the program reads stale words for them, here the samples",
                 pixel->textures);
    }
    for (unsigned i = 0; i < MIN(pixel->iterators, SGX_PIXEL_ITERATORS); i++) {
        const uint32_t douti = pixel->douti[i];
        const unsigned use = (douti >> 12) & 15, texture = douti & 15;

        if (use != 15) {
            /* USEDIM counts lanes less one; USEFORMAT 0 iterates F32 lanes, 2 F16 ones. */
            const unsigned lanes = ((douti >> 22) & 3) + 1;
            const bool f16 = ((douti >> 28) & 3) == 2;
            const unsigned count = pixel->itr_size[i];
            double value[4][4];

            isp_attribute_quad(isp, q, d, use, lanes, douti & (1u << 24), value);
            if (at + count <= SGX_NREG) {
                isp_pack_quad(value, lanes, f16, words, at, stride, count);
            }
            at += count;
        }
        if (texture != 15) {
            /*
             * The n-th issuing DOUTI takes the n-th DOUTT's state words; TEXISSUE names the
             * coordinate set. TEXPROJ RHW (1) iterates perspective-correct coordinates, T (2)
             * also divides them by the set's fourth lane. The result takes TAGSIZE words of
             * the FCONV conversion: 0 the texel's format (one word for bytes), 2 F16 (two words),
             * 3 F32 (four), fewer under MINPACK.
             */
            const unsigned u = unit++;
            const unsigned projection = (douti >> 8) & 3;
            const unsigned count = pixel->tag_size[i];
            float coord[4][3] = { { 0 } };
            SgxTexture *tex;
            Error *err = NULL;
            float lod = -INFINITY;

            if (u >= MIN(pixel->textures, SGX_PIXEL_TEXTURES)) {
                isp_warn(isp, "DOUTI %08x issues texture %u of %u", douti, u, pixel->textures);
                return false;
            }
            tex = sgx_tex_get(s, pixel->texture[u], &err);
            if (!tex) {
                isp_warn(isp, "texture %08x/%08x/%08x/%08x: %s", pixel->texture[u][0],
                         pixel->texture[u][1], pixel->texture[u][2], pixel->texture[u][3],
                         error_get_pretty(err));
                error_free(err);
                return false;
            }
            for (unsigned k = 0; k < 4; k++) {
                double value[4];

                isp_attribute(isp, q, k, d, texture, 4, projection != 0, true, value);
                if (projection == 2) {
                    for (unsigned c = 0; c < 3; c++) {
                        value[c] /= value[3];
                    }
                }
                for (unsigned c = 0; c < 3; c++) {
                    coord[k][c] = value[c];
                }
            }
            if (!tex->layout.cube) {
                lod = sgx_tex_lod(tex, coord[1][0] - coord[0][0], coord[1][1] - coord[0][1],
                                  coord[2][0] - coord[0][0], coord[2][1] - coord[0][1]);
            } else {
                float fu[3], fv[3];

                for (unsigned k = 0; k < 3; k++) {
                    sgx_tex_cube_face(coord[k], &fu[k], &fv[k]);
                }
                lod = sgx_tex_lod(tex, fu[1] - fu[0], fv[1] - fv[0], fu[2] - fu[0], fv[2] - fv[0]);
            }
            for (unsigned k = 0; k < 4; k++) {
                float rgba[4];
                uint32_t result[4] = { 0 };

                sgx_tex_sample(tex, coord[k], lod, pixel->conversion[u], rgba);
                sgx_tex_result(tex, rgba, pixel->conversion[u], result);
                for (unsigned w = 0; w < count && at + w < SGX_NREG; w++) {
                    words[k][(at + w) * stride] = w < 4 ? result[w] : 0;
                }
            }
            at += count;
        }
    }
    return true;
}

static bool isp_emit(void *opaque, SgxPixelInputs *pixel, const uint32_t *pa,
                     const uint32_t *doutu)
{
    Isp *isp = opaque;
    Psp2Sgx *s = isp->s;
    IspQuad *q = isp->quad;
    uint32_t *words[4];

    /* The instances start with zero PA words, which the issues fill in place. */
    for (unsigned k = 0; k < 4; k++) {
        SgxThread *t = sgx_start_thread(s, q->core, q->sideband, doutu, 0, NULL);
        const unsigned sample = isp_sample(isp, q->px + (k & 1), q->py + (k >> 1), 0);

        if (!t) {
            return false;
        }
        t->invalid = !q->valid[k];
        memcpy(t->o, isp->o[sample], sizeof(isp->o[sample]));
        q->t[k] = t;
        words[k] = sgx_thread_pa(s, t);
    }
    if (!isp_attributes(isp, q, pixel, words, 1)) {
        return false;
    }
    q->emitted = true;
    return true;
}

/* ------------------------------------------------------------------ *
 * Output partitions
 * ------------------------------------------------------------------ */

/*
 * The output buffer is eight partitions of 128 words (16x16 pixels a pipe, two
 * partitions a pipe for one-word pixels). The DevKit
 * shows a partition as the end-of-tile task's o0..o127: of a one-word format, a 16x8
 * block whose word n is at x = n0 n2 n3 n5, y = n1 n4 n6 (bit 0 first), in every 16x8
 * block of the tile. Here pipe p takes the 16x16-sample quarter (p & 1, p >> 1) and its
 * partitions 2p and 2p + 1 the upper and lower halves.
 * Open: which pipe takes which quarter, the partition order, and the layout of a
 * two-word format and of a multisampled tile (samples are taken for pixels here).
 */
static unsigned isp_pipe(unsigned sample_x, unsigned sample_y)
{
    return (sample_x >= 16) | (sample_y >= 16) << 1;
}

static unsigned isp_partition_sample(unsigned partition, unsigned n)
{
    return sgx_partition_sample(partition, n);
}

/* ------------------------------------------------------------------ *
 * Shading
 * ------------------------------------------------------------------ */

/* Steps new threads (ids after first) to their end; false when one did not end. */
static bool isp_run_new_threads(Isp *isp, uint32_t first, const char *what)
{
    Psp2Sgx *s = isp->s;
    SgxExec *e = isp->e;
    bool ok = true;

    for (unsigned n = 0; n < SGX_MAX_THREADS; n++) {
        SgxThread *t = &e->thread[n];

        if (t->active && t->id > first) {
            const uint64_t stops = e->usse_stops;
            unsigned steps = 0;

            while (t->active && steps++ < ISP_STEPS) {
                sgx_step(s, t);
            }
            if (t->active) {
                isp_warn(isp, "%s thread %u did not end at %u:0x%05x", what, t->id, t->cbase,
                         t->pc);
                sgx_thread_end(s, t);
                sgx_service_end(s, t);
                ok = false;
            } else if (e->usse_stops != stops) {
                isp_warn(isp, "%s thread stopped at %u:0x%05x: %s", what, t->cbase, t->pc - 1,
                         e->usse_stop_why);
                ok = false;
            }
        }
    }
    return ok;
}

/*
 * The secondary PDS program of a draw on the pipe a pixel task runs on: a task emitted with
 * USEATTRIBUTEPERSISTENCE, whose PA becomes the pipe's pixel SA. Each pipe has its own SA
 * (DevKit: sa0 held one value per 16x16 quadrant). The words the program loads reach SA
 * only within SECATTRSIZE, bits 17..21 of the size word (d->state[8]), in 32-dword chunks
 * (sgx_run_pds). It runs again only when the program or its size differs from what the
 * pipe ran last, as the TSP issues a secondary task for a state change. Open:
 * whether the ISP reissues it for every object, and the secondary's IR0.
 */
static bool isp_secondary(Isp *isp, const IspDraw *d, unsigned pipe)
{
    Psp2Sgx *s = isp->s;
    SgxExec *e = isp->e;
    const uint32_t word = d->state[7], dms = d->state[8];
    const uint64_t key = (uint64_t)word << 32 | (dms & 0x3e4000) | 1;
    const uint32_t va = (word & 0x7ffffff) << 4 | (dms & 0x4000 ? 0x80000000u : 0);
    const uint32_t first = e->next_id;
    bool ok;

    uint64_t *last = &isp->render->stream[isp->owner * SGX_NPIPES + pipe].secondary;

    if (*last == key) {
        return true;
    }
    *last = key;
    if (!(word & 0x7ffffff)) {
        return true;
    }
    e->pixel_sa_words = ((dms >> 17) & 31) * 32;
    ok = sgx_run_pds(s, va, word >> 27, 0, 0, 0, isp->owner + 1,
                     SGX_PDSSB3_DM_PIXEL | pipe << SGX_PDSSB3_PIPE_SHIFT | SGX_PDSSB3_PERSISTENCE,
                     false, false, NULL, NULL);
    e->pixel_sa_words = SGX_NREG;
    if (!ok) {
        isp_warn(isp, "secondary PDS program at %08x failed", va);
        return false;
    }
    return isp_run_new_threads(isp, first, "secondary");
}

/*
 * Runs one pixel quad of an object: covered[k] are the samples of quad pixel k whose output
 * words the instance writes. A pixel with none is an invalid instance: it runs too, skips
 * the SKIPINV instructions, and what it writes to its output words reaches its pixel.
 * killed[k] reports an instance its ATST8 failed, or one that did not run to its end;
 * neither writes. The instances run in lockstep, and an SMP the four reach together
 * samples as one quad (sgx_smp_quad).
 */
static bool isp_pds_record(void *opaque, SgxPixelInputs *pixel, const uint32_t *pa,
                           const uint32_t *doutu)
{
    IspPdsRun *run = opaque;

    run->pixel = *pixel;
    run->emitted = true;
    return true;
}

/*
 * A quad's pixel primary PDS program, whose halt starts the quad's task (isp_emit). What the
 * program issues depends on its data and code words and on IR0, the tile's origin: IR1, IF0
 * and IF1 are zero here, the attribute words it writes are not used (isp_emit), and a program
 * writes nothing else. A worker runs a program once for each tile and replays what it issued
 * for the tile's other quads. The words are the render's: the microkernel invalidates the PDS
 * caches before a kick, and the program is not rewritten while the render runs.
 */
static const IspPdsRun *isp_pixel_pds(Isp *isp, uint32_t va, unsigned units, uint32_t ir0,
                                      unsigned core, uint32_t sideband)
{
    IspPdsRun *run = &isp->pds_runs[(va / 16 ^ ir0 * 0x9e3779b1u) % ISP_PDS_RUNS];

    if (!run->valid || run->va != va || run->units != units || run->ir0 != ir0 ||
        run->core != core || run->sideband != sideband) {
        SgxPixelInputs record = { .emit = isp_pds_record };

        *run = (IspPdsRun){ .va = va, .units = units, .ir0 = ir0, .core = core,
                            .sideband = sideband, .valid = true };
        record.opaque = run;
        run->ok = sgx_run_pds(isp->s, va, units, ir0, 0, 0, core, sideband, false, false, NULL,
                              &record);
    }
    return run;
}

/*
 * Quad pixel k's output words o, from an instance that ran to its end: those of the samples
 * the object covers, or for an invalid instance the words it changed, which reach the pixel.
 * Open: which samples an invalid instance's words reach in a multisampled tile (all
 * of the pixel's here).
 */
static void isp_store(Isp *isp, unsigned px, unsigned py, unsigned k, unsigned covered,
                      const uint32_t *o)
{
    const unsigned x = px + (k & 1), y = py + (k >> 1);

    if (covered) {
        for (unsigned i = 0; i < isp->sx * isp->sy; i++) {
            if (covered & (1u << i)) {
                memcpy(isp->o[isp_sample(isp, x, y, i)], o, sizeof(isp->o[0]));
            }
        }
        return;
    }
    {
        const unsigned first = isp_sample(isp, x, y, 0);

        for (unsigned w = 0; w < ISP_OWORDS; w++) {
            if (o[w] != isp->o[first][w]) {
                for (unsigned i = 0; i < isp->sx * isp->sy; i++) {
                    isp->o[isp_sample(isp, x, y, i)][w] = o[w];
                }
            }
        }
    }
}

/* The program a pixel task starts at doutu compiled, from the worker's cache; NULL for none. */
static const SgxQuadProgram *isp_quad_program(Isp *isp, const uint32_t *doutu)
{
    const unsigned cbase = doutu[0] & 0xf;
    const uint32_t pc = (doutu[0] >> 4) & 0xfffff;
    IspQuadEntry *e = &isp->quad_cache->entry[((pc ^ cbase << 20) * 0x9e3779b1u) >> 28];

    if (e->generation && e->cbase == cbase && e->pc == pc) {
        if (e->generation == isp->generation) {
            return e->program;
        }
        if (e->program && sgx_quad_current(isp->s, e->program, cbase, pc)) {
            e->generation = isp->generation;
            return e->program;
        }
    }
    g_free(e->program);
    *e = (IspQuadEntry){
        .program = sgx_quad_compile(isp->s, cbase, pc),
        .cbase = cbase, .pc = pc, .generation = isp->generation,
    };
    return e->program;
}

/*
 * A quad whose program sgx_quad_compile() took: its instances run on the quad's registers
 * instead of USSE threads, to the same effect.
 */
static bool isp_shade_quad(Isp *isp, IspQuad *q, const SgxQuadProgram *program,
                           const SgxPixelInputs *pixel, const uint8_t covered[4],
                           bool killed[4], unsigned pipe, const unsigned reach[3])
{
    SgxQuadRegs *regs = &isp->quad_cache->regs;
    uint32_t *words[4];
    bool invalid[4];

    memset(regs->r, 0, reach[0] * 4 * sizeof(uint32_t));
    if (reach[1] > ISP_OWORDS) {
        memset(regs->o + ISP_OWORDS * 4, 0, (reach[1] - ISP_OWORDS) * 4 * sizeof(uint32_t));
    }
    memset(regs->pa, 0, reach[2] * 4 * sizeof(uint32_t));
    memset(regs->fpi, 0, sizeof(regs->fpi));
    for (unsigned k = 0; k < 4; k++) {
        const unsigned sample = isp_sample(isp, q->px + (k & 1), q->py + (k >> 1), 0);

        invalid[k] = !q->valid[k];
        for (unsigned w = 0; w < ISP_OWORDS; w++) {
            regs->o[w * 4 + k] = isp->o[sample][w];
        }
        words[k] = regs->pa + k;
    }
    if (!isp_attributes(isp, q, pixel, words, 4)) {
        return false;
    }
    sgx_quad_run(program, regs, isp->s->pixel_sa[isp->owner][pipe], invalid);
    /* What the four threads' start counts (sgx_new_thread) and the steps they take. */
    isp->e->dispatched[isp->owner][pipe] += 4;
    for (unsigned k = 0; k < 4; k++) {
        uint32_t o[ISP_OWORDS];

        for (unsigned w = 0; w < ISP_OWORDS; w++) {
            o[w] = regs->o[w * 4 + k];
        }
        killed[k] = false;
        isp_store(isp, q->px, q->py, k, covered[k], o);
    }
    return true;
}

static bool isp_shade(Isp *isp, IspShadePlan *plan, uint32_t prim, unsigned px,
                      unsigned py, const uint8_t covered[4], bool killed[4])
{
    Psp2Sgx *s = isp->s;
    SgxExec *e = isp->e;
    const bool reuse = plan->valid && plan->prim == prim;
    const IspPrim *p = reuse ? plan->primitive : isp_prim(isp, prim);
    const IspDraw *d = reuse ? plan->draw : isp_draw(isp, p->draw);
    /* The pipe whose partitions hold the quad (isp_pipe). */
    const unsigned pipe = isp_pipe(px * isp->sx, py * isp->sy);
    const uint32_t word = d->state[9], dms = d->state[8];
    const uint32_t va = (word & 0x7ffffff) << 4 | (dms & 0x2000 ? 0x80000000u : 0);
    /*
     * IR0 is the tile's origin in 16-pixel units, X in bits 0..7 and Y in 8..15 (DevKit:
     * 0, 2, 0x200 and 0x202 for the four tiles of a 64x64 render). Open: under
     * multisampling, where a tile covers fewer pixels.
     */
    const uint32_t ir0 = (isp->tx * (ISP_TILE / isp->sx) / 16) |
                         (isp->ty * (ISP_TILE / isp->sy) / 16) << 8;
    IspQuad q = {
        .prim = prim, .px = px, .py = py, .core = isp->owner + 1,
        .sideband = SGX_PDSSB3_DM_PIXEL | pipe << SGX_PDSSB3_PIPE_SHIFT,
    };
    SgxPixelInputs pixel;
    const IspPdsRun *run;
    const SgxQuadProgram *program = NULL;
    unsigned reach[3];
    uint64_t stops;
    bool failed[4] = { false };

    for (unsigned k = 0; k < 4; k++) {
        killed[k] = true;
        q.valid[k] = covered[k] != 0;
    }
    if (!reuse && !isp_secondary(isp, d, pipe)) {
        return false;
    }
    for (unsigned k = 0; k < 4; k++) {
        const int64_t x = ((int64_t)isp->tx * (ISP_TILE / isp->sx) + px + (k & 1)) * 16 +
                          isp->iter_pos[0];
        const int64_t y = ((int64_t)isp->ty * (ISP_TILE / isp->sy) + py + (k >> 1)) * 16 +
                          isp->iter_pos[1];

        q.x[k] = x / 16.0;
        q.y[k] = y / 16.0;
    }
    if (reuse) {
        run = plan->run;
        program = plan->program;
        memcpy(reach, plan->reach, sizeof(reach));
    } else {
        run = isp_pixel_pds(isp, va, word >> 27, ir0, q.core, q.sideband);
        if (run->ok && run->emitted) {
            program = isp_quad_program(isp, run->pixel.doutu);
            if (program) {
                sgx_quad_words(program, reach);
            }
        }
        *plan = (IspShadePlan){ .prim = prim, .primitive = p, .draw = d,
                                .run = run, .program = program,
                                .valid = true };
        if (program) {
            memcpy(plan->reach, reach, sizeof(reach));
        }
    }
    if (run->ok && run->emitted && program) {
        if (isp_shade_quad(isp, &q, program, &run->pixel, covered, killed, pipe, reach)) {
            return true;
        }
        isp_warn(isp, "pixel PDS program at %08x (draw %d) emitted no task", va,
                 p->draw == ISP_DRAW_BG ? -1 : (int)p->draw);
        return false;
    }
    isp->quad = &q;
    stops = e->usse_stops;
    if (run->ok && run->emitted) {
        pixel = run->pixel;
        pixel.emit = isp_emit;
        pixel.opaque = isp;
        isp_emit(isp, &pixel, NULL, pixel.doutu);
    }
    if (!run->ok || !q.emitted) {
        isp->quad = NULL;
        for (unsigned k = 0; k < 4; k++) {
            if (q.t[k] && q.t[k]->active) {
                sgx_thread_end(s, q.t[k]);
                sgx_service_end(s, q.t[k]);
            }
        }
        isp_warn(isp, "pixel PDS program at %08x (draw %d) emitted no task", va,
                 p->draw == ISP_DRAW_BG ? -1 : (int)p->draw);
        return false;
    }
    isp->quad = NULL;
    for (unsigned k = 0; k < 4; k++) {
    }
    for (unsigned steps = 0; steps < ISP_STEPS; steps++) {
        SgxThread *group[4] = { NULL };
        unsigned active = 0, together = 0;
        int lead = -1;

        for (unsigned k = 0; k < 4; k++) {
            if (q.t[k]->active) {
                active++;
                if (lead < 0) {
                    lead = k;
                }
                if (q.t[k]->pc == q.t[lead]->pc && q.t[k]->cbase == q.t[lead]->cbase) {
                    together++;
                }
            }
        }
        if (!active) {
            break;
        }
        /* Instances at one instruction fetch it once, and an SMP samples as a quad. */
        if (together == active) {
            uint64_t insn;

            if (!sgx_fetch(s, q.t[lead], &insn)) {
                /* Each thread's own fetch fails and stops it below. */
            } else if ((insn >> 59) == 0x1c) {
                for (unsigned k = 0; k < 4; k++) {
                    group[k] = q.t[k]->active ? q.t[k] : NULL;
                }
                stops = e->usse_stops;
                sgx_smp_quad(s, group, insn);
                if (e->usse_stops != stops) {
                    for (unsigned k = 0; k < 4; k++) {
                        failed[k] |= group[k] && !group[k]->active;
                    }
                }
                continue;
            } else {
                for (unsigned k = 0; k < 4; k++) {
                    if (q.t[k]->active) {
                        stops = e->usse_stops;
                        sgx_step_insn(s, q.t[k], insn);
                        failed[k] |= e->usse_stops != stops;
                    }
                }
                continue;
            }
        }
        for (unsigned k = 0; k < 4; k++) {
            if (q.t[k]->active) {
                stops = e->usse_stops;
                sgx_step(s, q.t[k]);
                failed[k] |= e->usse_stops != stops;
            }
        }
    }
    for (unsigned k = 0; k < 4; k++) {
        SgxThread *t = q.t[k];

        if (t->active) {
            sgx_thread_end(s, t);
            sgx_service_end(s, t);
            failed[k] = true;
        }
        if (failed[k] && covered[k]) {
            isp_warn(isp, "pixel program of draw %d did not complete at %u:0x%05x: %s",
                     p->draw == ISP_DRAW_BG ? -1 : (int)p->draw, t->cbase, t->pc - 1,
                     e->usse_stop_why);
        }
        killed[k] = failed[k] || e->thread_killed[t - e->thread];
        if (!killed[k]) {
            isp_store(isp, px, py, k, covered[k], t->o);
        }
    }
    return true;
}

/*
 * Shades every tag waiting in the tile: each object visible in a quad runs once for the
 * quad, and writes the samples it is visible at, the background object first and then the
 * primitives in submission order. An invalid instance's writes make that order visible:
 * on the DevKit, a quad a SKIPINV-less triangle covered only partly took the triangle's
 * colour in all four pixels, although the triangle held the quad's first sample, so the
 * background ran before it. The order
 * among primitives is inferred from that.
 */
static uint64_t isp_tag_order(const Isp *isp, uint32_t tag)
{
    return tag - ISP_TAG_PRIM == isp->bg_prim ? 0 : (uint64_t)tag - ISP_TAG_PRIM + 1;
}

static void isp_flush(Isp *isp)
{
    const unsigned samples = isp->sx * isp->sy;
    IspShadePlan plan = { 0 };

    if (!isp->pending) {
        return;
    }
    ISP_FOR_QUADS(isp, px, py) {
        {
            uint32_t order[16];
            unsigned count = 0;

            for (unsigned k = 0; k < 4 * samples; k++) {
                const unsigned pixel = k >> (isp->xs + isp->ys), i = k & (samples - 1);
                const uint32_t tag =
                    isp->tag[isp_sample(isp, px + (pixel & 1), py + (pixel >> 1), i)];
                unsigned n = count;

                if (tag == ISP_TAG_NONE) {
                    continue;
                }
                for (unsigned m = 0; m < count && n == count; m++) {
                    n = order[m] == tag ? m : n;
                }
                if (n < count) {
                    continue;
                }
                while (n && isp_tag_order(isp, order[n - 1]) > isp_tag_order(isp, tag)) {
                    order[n] = order[n - 1];
                    n--;
                }
                order[n] = tag;
                count++;
            }
            for (unsigned n = 0; n < count; n++) {
                const uint32_t tag = order[n];
                uint8_t covered[4] = { 0 };
                bool killed[4];

                for (unsigned m = 0; m < 4 * samples; m++) {
                    const unsigned pm = m >> (isp->xs + isp->ys), im = m & (samples - 1);

                    if (isp->tag[isp_sample(isp, px + (pm & 1), py + (pm >> 1), im)] == tag) {
                        covered[pm] |= 1u << im;
                    }
                }
                isp_shade(isp, &plan, tag - ISP_TAG_PRIM, px, py,
                           covered, killed);
            }
        }
    }
    ISP_FOR_SAMPLES(isp, n) {
        isp->tag[n] = ISP_TAG_NONE;
    }
    isp->pending = false;
}

/* ------------------------------------------------------------------ *
 * Depth and stencil
 * ------------------------------------------------------------------ */

/*
 * The TA's region clip in 32-pixel units, inclusive: MODE 2
 * (SCE_GXM_REGION_CLIP_OUTSIDE) and MODE 3 (SCE_GXM_REGION_CLIP_INSIDE) both keep the tiles
 * inside the rectangle, 0 keeps all. On the DevKit an INSIDE draw is kept
 * at (220,30) inside the rectangle and dropped at (140,40) outside it. What else distinguishes MODE 3 is not known.
 * Open: whether a multisampled render's clip counts 32-sample tiles instead.
 */
static bool isp_region_clip(const uint32_t *state, int64_t x, int64_t y)
{
    const unsigned mode = state[10] >> 30;
    const int64_t px = x >> 4, py = y >> 4;
    const bool inside = px >= ((state[10] >> 16) & 0x1ff) * 32 &&
                        px < ((state[10] & 0x1ff) + 1) * 32 &&
                        py >= ((state[11] >> 16) & 0x1ff) * 32 &&
                        py < ((state[11] & 0x1ff) + 1) * 32;

    return mode >= 2 ? inside : true;
}

/*
 * The samples of the tile's part a primitive's bounding box can reach, tile_x0 and tile_y0
 * the tile's corner in sixteenths: a pixel's samples lie 0 to 15 sixteenths right of and
 * below its own corner. Empty when it reaches none.
 */
static IspRange isp_prim_range(const Isp *isp, const IspPrim *p, int64_t tile_x0,
                               int64_t tile_y0)
{
    const int64_t c0 = ((p->x0 - tile_x0) >> 4) * isp->sx;
    const int64_t c1 = (((p->x1 - tile_x0) >> 4) + 1) * isp->sx;
    const int64_t r0 = ((p->y0 - tile_y0) >> 4) * isp->sy;
    const int64_t r1 = (((p->y1 - tile_y0) >> 4) + 1) * isp->sy;
    IspRange r = {
        .c0 = MAX(c0, (int64_t)isp->x0), .c1 = MIN(c1, (int64_t)isp->x1),
        .r0 = MAX(r0, (int64_t)isp->y0), .r1 = MIN(r1, (int64_t)isp->y1),
    };

    if (r.c0 >= r.c1 || r.r0 >= r.r1) {
        r.c1 = r.c0;
        r.r1 = r.r0;
    }
    return r;
}

/*
 * One primitive over the tile. The ISP state words are the front words, or the back words
 * (4..6) for a back-facing primitive of a draw whose front ISPA sets 2SIDED (bit 11). BPRES
 * (bit 9) only says ISP word B follows, and a driver can set it on every draw;
 * it emits back words for two-sided
 * stencil alone, with 2SIDED, and otherwise the feedback state duplicates the front words.
 * gxm sends back words with every draw, opaque LE without 2SIDED: taking them for SceShell's
 * back-facing translucent quads drew those opaque over what lay under them, as black.
 * PASSTYPE (27..25) decides when it is shaded: an opaque object only updates depth, stencil
 * and the tag; a translucent one has what is under it shaded first and is shaded at once; a
 * punch-through one is shaded at once too, and only the samples its program keeps update
 * depth, stencil and, for FASTPT, the colour behind later objects.
 */
static void isp_prim_tile(Isp *isp, uint32_t index)
{
    const IspPrim *p = isp_prim(isp, index);
    const IspDraw *d = isp_draw(isp, p->draw);
    const uint32_t *words = p->back && (d->state[1] & (1u << 11)) ? d->state + 4 : d->state + 1;
    const uint32_t ispa = words[0];
    const uint32_t ispc = ispa & (1u << 8) ? words[2] : SGX_ISPC_DEFAULT;
    const unsigned pass = (ispa >> 25) & 7;
    const bool tag_write = !(ispa & (1u << 21)), depth_write = !(ispa & (1u << 20));
    const int64_t tile_x0 = (int64_t)isp->tx * (ISP_TILE / isp->sx) * 16;
    const int64_t tile_y0 = (int64_t)isp->ty * (ISP_TILE / isp->sy) * 16;
    const int64_t tile_x1 = tile_x0 + ISP_TILE / isp->sx * 16;
    const int64_t tile_y1 = tile_y0 + ISP_TILE / isp->sy * 16;
    /* PASSTYPE: 0 OPAQUE, 1 TRANS, 2 TRANSPT, 4 FASTPT, 5 DEPTHFEEDBACK punch through. */
    const bool punch = pass == 2 || pass == 4 || pass == 5;
    const unsigned samples = isp->sx * isp->sy;
    static bool warned_pass[8];
    float z_at[ISP_TILE_SAMPLES];
    uint32_t *mark = isp->tag;
    unsigned hits = 0;
    IspRange range;
    IspShadePlan plan = { 0 };
    int64_t edge_step[2][2][4], edge_value[4];
    double depth_x[2][ISP_TILE];
    bool walk, cache_depth, inside_box = false;

    if (p->x1 < tile_x0 || p->x0 >= tile_x1 || p->y1 < tile_y0 || p->y0 >= tile_y1) {
        return;
    }
    if (pass > 5 && !warned_pass[pass]) {
        warned_pass[pass] = true;
        isp_warn(isp, "PASSTYPE %u not modelled; drawn as translucent", pass);
    }
    /*
     * A translucent or punch-through object needs what lies under it shaded first: its
     * program reads the colour there, and its visibility decides what later objects hide.
     * A mask update is never shaded and leaves the tags as they are.
     */
    if (pass != 0 && pass != 3) {
        isp_flush(isp);
    }
    /* The samples and quads outside the bounding box are passed over, as below. */
    range = isp_prim_range(isp, p, tile_x0, tile_y0);
    if (range.c0 == range.c1 || range.r0 == range.r1) {
        return;
    }
    cache_depth = (range.c1 - range.c0) * (range.r1 - range.r0) >= 64;
    if (cache_depth) {
        const SgxIspCoverage coverage = sgx_isp_box_coverage(
            p->edge, p->edges, tile_x0 + (range.c0 / isp->sx) * 16,
            tile_y0 + (range.r0 / isp->sy) * 16,
            tile_x0 + ((range.c1 - 1) / isp->sx) * 16 + 15,
            tile_y0 + ((range.r1 - 1) / isp->sy) * 16 + 15);

        if (coverage == SGX_ISP_OUTSIDE) {
            return;
        }
        inside_box = coverage == SGX_ISP_INSIDE;
    }
    walk = cache_depth && !inside_box && range.c1 - range.c0 >= 8;
    for (unsigned phase = 0; phase < isp->sy; phase++) {
        if (walk) {
            int64_t dx[2], dy[2];

            for (unsigned column = 0; column < 2; column++) {
                const unsigned current = phase * isp->sx +
                                         (column & (isp->sx - 1));
                const unsigned next = phase * isp->sx +
                                      ((column + 1) & (isp->sx - 1));

                dx[column] = isp->sample_pos[next][0] -
                             isp->sample_pos[current][0] +
                             (isp->sx == 1 || column ? 16 : 0);
                dy[column] = isp->sample_pos[next][1] -
                             isp->sample_pos[current][1];
            }
            sgx_isp_edge_steps(p->edge, p->edges, dx, dy, edge_step[phase]);
        }
        if (cache_depth) {
            const unsigned row = (range.r0 & ~(isp->sy - 1)) + phase;

            for (unsigned column = range.c0; column < range.c1; column++) {
                depth_x[phase][column] = sgx_isp_depth_x(
                    p->zc, p->zx, isp->sample_x[row * ISP_TILE + column]);
            }
        }
    }
    ISP_FOR_RANGE(isp, &range, n) {
        int64_t x, y;
        bool in = true;
        float z;

        isp_sample_xy(isp, n, &x, &y);
        if (inside_box) {
            in = true;
        } else if (walk) {
            const unsigned column = n % ISP_TILE;
            const unsigned phase = (n / ISP_TILE) & (isp->sy - 1);

            if (column == range.c0) {
                sgx_isp_edge_values(p->edge, p->edges, x, y, edge_value);
            } else {
                sgx_isp_edge_advance(
                    edge_value,
                    edge_step[phase][(column - 1) & (isp->sx - 1)], p->edges);
            }
            in = sgx_isp_edges_inside(p->edge, p->edges, edge_value);
        }
        if (x < p->x0 || x > p->x1 || y < p->y0 || y > p->y1) {
            continue;
        }
        if (!walk && !inside_box) {
            for (unsigned edge = 0; edge < p->edges && in; edge++) {
                in = sgx_isp_inside(&p->edge[edge], x, y);
            }
        }
        if (!in || !isp_region_clip(d->state, x, y)) {
            continue;
        }
        /*
         * Open: the ISP's depth format and whether it clamps the interpolated
         * depth to [0, 1]; a float compare of the unclamped plane is taken.
         */
        if (cache_depth) {
            z = sgx_isp_depth_finish(
                depth_x[(n / ISP_TILE) & (isp->sy - 1)][n % ISP_TILE],
                p->zy, y);
        } else {
            z = p->zc + p->zx * x + p->zy * y;
        }
        if (pass == 3) {
            /*
             * A mask update (SCE_GXM_PASS_TYPE_MASK_UPDATE): every sample it covers, masked
             * or not, takes its test's result as the mask. Sony's draws compare depth
             * ALWAYS and stencil NEVER (clear) or ALWAYS (set).
             */
            isp->mask[n] = sgx_isp_test(ispa, ispc, z, isp->depth[n], &isp->stencil[n], true);
            continue;
        }
        if (!isp->mask[n] ||
            !sgx_isp_test(ispa, ispc, z, isp->depth[n], &isp->stencil[n], !punch)) {
            continue;
        }
        if (!punch && depth_write) {
            isp->depth[n] = z;
        }
        z_at[n] = z;
        if (pass == 0) {
            if (tag_write) {
                mark[n] = index + ISP_TAG_PRIM;
                isp->pending = true;
            }
        } else {
            /* After the flush the tag buffer is empty: it marks this object's samples. */
            mark[n] = index + ISP_TAG_PRIM;
            hits++;
        }
    }
    if (pass == 0 || !hits) {
        return;
    }
    ISP_FOR_RANGE_QUADS(isp, &range, px, py) {
        {
            uint8_t covered[4] = { 0 };
            bool killed[4] = { false }, any = false;

            for (unsigned m = 0; m < 4 * samples; m++) {
                const unsigned pm = m >> (isp->xs + isp->ys), im = m & (samples - 1);

                if (mark[isp_sample(isp, px + (pm & 1), py + (pm >> 1), im)] != ISP_TAG_NONE) {
                    covered[pm] |= 1u << im;
                    any = true;
                }
            }
            if (!any) {
                continue;
            }
            /* TAGWRITEDIS: the object is not shaded, only tested. */
            if (tag_write) {
                isp_shade(isp, &plan, index, px, py, covered, killed);
            }
            if (!punch) {
                continue;
            }
            /* A punch-through object's survivors take SOP3 and its depth. */
            for (unsigned m = 0; m < 4 * samples; m++) {
                const unsigned pm = m >> (isp->xs + isp->ys), im = m & (samples - 1);
                const unsigned n = isp_sample(isp, px + (pm & 1), py + (pm >> 1), im);

                if ((covered[pm] & (1u << im)) && !killed[pm]) {
                    isp->stencil[n] = sgx_isp_stencil_pass(ispa, ispc, isp->stencil[n]);
                    if (depth_write) {
                        isp->depth[n] = z_at[n];
                    }
                }
            }
        }
    }
    ISP_FOR_RANGE(isp, &range, n) {
        mark[n] = ISP_TAG_NONE;
    }
}

/* ------------------------------------------------------------------ *
 * Depth and stencil loads and stores
 * ------------------------------------------------------------------ */

/*
 * ZLS (EUR_CR_ISP_ZLSCTL): a tile's depth and stencil come from, and go to, a buffer of
 * ZLSEXTENT + 1 tiles a row, in samples: rows of samples (LOADTILED/STORETILED clear) or
 * 32x32-sample tiles one after another. The base registers are offsets from
 * BIF_ZLS_REQ_BASE (0x0cb0), as the 3D and PDS requestors' addresses are from theirs: a
 * DevKit store faulted at the sum of the two. A tile loads or stores with ZLSCTL's FORCE bit
 * or its region header's ZLOAD/ZSTOREENABLE. The formats, as measured on a DevKit:
 * - F32Z: float words, their stencil bytes in the STENCIL_LOAD/STORE buffer laid out alike.
 *   A load keeps all but the sign: -0.25 comes back as 0.25, 1.5 as 1.5.
 * - I24ZI8S: depth as a 24-bit fraction under the stencil byte.
 * - I16ZI16Z: 16-bit fractions, two samples to a word.
 * The fractions load as v / 2^24 or v / 2^16, the top value as 1.0, and store truncated,
 * trunc(z * 2^24) or trunc(z * 2^16), clamped to the top value, so 1.0 goes back as it came.
 * The separate stencil buffer (libgxm's DF32_S8, S8, DF32M_S8) is a byte a sample in the
 * depth buffer's layout, and loads or stores only with its base register's ENABLE (bit 0).
 * Every sample has a mask bit: it starts as ISP_BGOBJ's
 * MASK (bit 8, as the stencil starts as its bits 7:0), MLOADEN loads it from bit 31 of an
 * F32 word and MSTOREEN stores it there (libgxm's DF32M), and a sample whose mask is 0
 * rejects every object but the background, whatever the ZLS format; a mask update
 * pass sets it (isp_prim_tile). Not modelled: F32ZI8S, which hung the DevKit every
 * time and which libgxm never selects.
 * Open: the sample order of a multisampled buffer.
 */
static void isp_zls(Isp *isp, uint32_t header, bool store)
{
    Psp2Sgx *s = isp->s;
    const uint32_t zls = isp->zls;
    const unsigned format = store ? (zls >> 24) & 7 : (zls >> 21) & 7;
    const bool tiled = zls & (store ? ZLS_STORETILED : ZLS_LOADTILED);
    const bool depth = zls & (store ? ZLS_ZSTOREEN : ZLS_ZLOADEN);
    const bool stencil = zls & (store ? ZLS_SSTOREEN : ZLS_SLOADEN);
    const bool mask = format == 0 && (zls & (store ? ZLS_MSTOREEN : ZLS_MLOADEN));
    const bool enabled = (zls & (store ? ZLS_FORCEZSTORE : ZLS_FORCEZLOAD)) ||
                         (header & (store ? RGN_ZSTOREENABLE : RGN_ZLOADENABLE));
    const unsigned extent = ((zls >> 3) & 0xff) + 1;
    const uint32_t window = s->regs[0xcb0 / 4] & 0xfff00000;
    const uint32_t base = window + (s->regs[(store ? 0x488 : 0x484) / 4] & ~15u);
    const uint32_t sbase_reg = s->regs[(store ? 0x490 : 0x48c) / 4];
    const uint32_t sbase = window + (sbase_reg & ~15u);
    const bool separate = format == 0 && stencil && (sbase_reg & 1);
    const unsigned size = format == 2 ? 2 : 4;
    static bool warned[2][8];

    if (!enabled || (!depth && !stencil && !mask) || (format == 2 && !depth)) {
        return;
    }
    if (format > 2) {
        if (!warned[store][format]) {
            warned[store][format] = true;
            isp_warn(isp, "depth %s format %u (ZLSCTL %08x) not modelled", store ? "store" :
                     "load", format, zls);
        }
        return;
    }
    /* The rows of the part of the tile being rendered. */
    for (unsigned row = isp->y0; row < isp->y1; row++) {
        const unsigned count = isp->x1 - isp->x0;
        const uint32_t offset = isp->x0 + (tiled ?
            ((isp->ty * extent + isp->tx) * ISP_TILE_SAMPLES + row * ISP_TILE) :
            ((isp->ty * ISP_TILE + row) * extent * ISP_TILE + isp->tx * ISP_TILE));
        uint8_t data[ISP_TILE * 4];
        uint8_t bytes[ISP_TILE];

        if (!store) {
            if (!sgx_vread_bytes(s, base + offset * size, data, count * size,
                                 "ISP depth load") ||
                (separate && !sgx_vread_bytes(s, sbase + offset, bytes, count,
                                              "ISP stencil load"))) {
                return;
            }
            for (unsigned c = 0; c < count; c++) {
                const unsigned n = row * ISP_TILE + isp->x0 + c;
                const uint32_t w = format == 2 ? lduw_le_p(data + c * 2) : ldl_le_p(data + c * 4);

                if (format == 2) {
                    isp->depth[n] = w == 0xffff ? 1.0f : w / 65536.0f;
                } else if (format == 1) {
                    if (depth) {
                        isp->depth[n] = (w & 0xffffff) == 0xffffff ? 1.0f :
                                        (w & 0xffffff) / 16777216.0f;
                    }
                    if (stencil) {
                        isp->stencil[n] = w >> 24;
                    }
                } else {
                    const uint32_t magnitude = w & 0x7fffffff;

                    if (depth) {
                        memcpy(&isp->depth[n], &magnitude, sizeof(magnitude));
                    }
                    if (mask) {
                        isp->mask[n] = w >> 31;
                    }
                    if (separate) {
                        isp->stencil[n] = bytes[c];
                    }
                }
            }
            continue;
        }
        for (unsigned c = 0; c < count; c++) {
            const unsigned n = row * ISP_TILE + isp->x0 + c;
            const float z = MIN(MAX(isp->depth[n], 0.0f), 1.0f);
            uint32_t w;

            if (format == 2) {
                stw_le_p(data + c * 2, MIN((uint32_t)(z * 65536.0f), 0xffff));
            } else if (format == 1) {
                stl_le_p(data + c * 4, MIN((uint32_t)(z * 16777216.0f), 0xffffff) |
                                       (uint32_t)isp->stencil[n] << 24);
            } else {
                memcpy(&w, &isp->depth[n], sizeof(w));
                stl_le_p(data + c * 4, mask ? (w & 0x7fffffff) | (uint32_t)isp->mask[n] << 31 : w);
                bytes[c] = isp->stencil[n];
            }
        }
        if (depth || format == 1) {
            isp_write(isp, base + offset * size, data, count * size, "ISP depth store");
        }
        if (separate) {
            isp_write(isp, sbase + offset, bytes, count, "ISP stencil store");
        }
    }
}

/* ------------------------------------------------------------------ *
 * Pixel back end
 * ------------------------------------------------------------------ */

/*
 * The PBE packet an EMITPIX left (sgx_special): source 0's format, COUNT and MEMLAYOUT
 * (26..27, 0 linear, 1 tiled, 3 as 0: linear on the DevKit), the surface address, the stride in two-pixel units less one, and the inclusive
 * clip; the sideband's TILERELATIVE, SCALE_AA, DITHER and GAMMACORRECT.
 * It stores one partition of the tile, a 16x8-sample block (isp_partition_sample), from the
 * output buffer; a COUNT of 0 stores nothing.
 * SCALE_AA averages a pixel's samples, and on a 1x render each 2x2 block of pixels (DevKit).
 * Open: a COUNT of 256, a pipe's pixels, would be two partitions.
 */
static bool isp_pbe(Isp *isp, unsigned partition)
{
    SgxExec *e = isp->e;
    const uint32_t *w = e->pbe_words;
    const uint32_t format = w[0] & 0xf3fe0000;
    const unsigned layout = (w[0] >> 26) & 3;
    const uint32_t address = w[1] & ~3u;
    const unsigned stride = ((w[2] & 0x3fff) + 1) * 2;
    const bool scale = e->pbe_sideband & PBESB_SCALE_AA;
    const bool single = isp->sx == 1 && isp->sy == 1;
    const unsigned bx = scale ? (single ? 2 : isp->sx) : 1;
    const unsigned by = scale ? (single ? 2 : isp->sy) : 1;
    const unsigned out_w = ISP_TILE / bx;
    const unsigned origin = isp_partition_sample(partition, 0);
    const unsigned col0 = origin % ISP_TILE / bx, row0 = origin / ISP_TILE / by;
    static uint32_t warned_format = UINT32_MAX;
    uint8_t line[16 * 8];

    if (!sgx_pbe_bytes(format) || layout == 2) {
        if (warned_format != w[0]) {
            warned_format = w[0];
            isp_warn(isp, "PBE format %08x layout %u not modelled", w[0], layout);
        }
        return true;
    }
    if (!(e->pbe_sideband & PBESB_TILERELATIVE)) {
        isp_warn(isp, "PBE sideband %x without TILERELATIVE not modelled", e->pbe_sideband);
        return true;
    }
    if (!((w[0] >> 8) & 0x1ff)) {
        return true;
    }
    for (unsigned row = row0; row < row0 + 8 / by; row++) {
        const unsigned y = isp->ty * (ISP_TILE / by) + row;
        const unsigned partition_x = isp->tx * out_w + col0;
        unsigned bytes = 0, bpp = 0, count, x0;

        if (!sgx_pbe_clip_row(w[4], w[5], partition_x, y, 16 / bx,
                              &x0, &count)) {
            continue;
        }
        for (unsigned c = 0; c < count; c++) {
            unsigned samples[4], n = 0;

            for (unsigned sy = 0; sy < by; sy++) {
                for (unsigned sx = 0; sx < bx; sx++) {
                    samples[n++] = (row * by + sy) * ISP_TILE +
                                   (col0 + x0 - partition_x + c) * bx + sx;
                }
            }
            bpp = sgx_pbe_pack(format, e->pbe_sideband, x0 + c, y, isp->o, samples, n,
                               line + bytes);
            bytes += bpp;
        }
        if (!bpp) {
            continue;
        }
        if (layout == 1) {
            /* 32x32-pixel tiles, row by row across the stride, each row-major. */
            for (unsigned c = 0; c < count;) {
                const unsigned x = x0 + c, end = MIN(count, c + (32 - x % 32));
                const uint32_t at = sgx_pbe_offset(true, stride, x, y);

                if (!isp_write(isp, address + at * bpp, line + c * bpp, (end - c) * bpp,
                               "PBE store")) {
                    return false;
                }
                c = end;
            }
        } else if (!isp_write(isp, address + (y * stride + x0) * bpp, line, bytes,
                              "PBE store")) {
            return false;
        }
    }
    return true;
}

/* Source words a pixel of PBE format takes in the output buffer (sgx_pbe_pack). */
static unsigned isp_pbe_words(uint32_t format)
{
    switch (format) {
    case SGX_PBE_F16F16F16F16_ABGR:
    case SGX_PBE_F16F16F16F16_RGBA:
    case SGX_PBE_U2F10F10F10_ABGR_F16:
    case SGX_PBE_F32F32_GR:
        return 2;
    default:
        return format & 0x02000000 ? 2 : 1;     /* SRCFORM_F16: four halves */
    }
}

/*
 * The pixel event program for a tile (EVENT_PIXEL_PDS_EXEC/DATA), run on the tile's core
 * for each partition with IF0, or with IF1 for the end of the render. Its EMITPIX leaves
 * the PBE packet. An end-of-tile task's o0..o127 are the partition (isp_partition_sample):
 * it starts with the pixels' first words there, and what it writes there is what the PBE
 * stores. EVENT_PIXEL_PDS_INFO names no pipe; a partition's task runs on the pipe that
 * holds it. Open: the pipe, how many end-of-tile tasks a tile runs, and a
 * two-word format's partition, whose writes are not kept here.
 */
static bool isp_pixel_event(Isp *isp, unsigned tx, unsigned ty, unsigned partition, bool eor)
{
    Psp2Sgx *s = isp->s;
    SgxExec *e = isp->e;
    const unsigned owner = (tx & 1) | ((ty & 1) << 1);
    const uint32_t first = e->next_id;
    SgxThread *task[SGX_MAX_THREADS];
    unsigned tasks = 0;
    static bool warned_wide;
    bool ok;

    if (!sgx_run_pds(s, s->regs[0xa5c / 4] & ~15u, s->regs[0xa60 / 4] & 31, tx | (ty << 9), 0, 0,
                     owner + 1, SGX_PDSSB3_DM_PIXEL | (partition / 2) << SGX_PDSSB3_PIPE_SHIFT,
                     !eor, eor, NULL, NULL)) {
        return false;
    }
    for (unsigned n = 0; n < SGX_MAX_THREADS && !eor; n++) {
        SgxThread *t = &e->thread[n];

        if (t->active && t->id > first) {
            for (unsigned w = 0; w < SGX_NREG; w++) {
                t->o[w] = isp->o[isp_partition_sample(partition, w)][0];
            }
            task[tasks++] = t;
        }
    }
    ok = isp_run_new_threads(isp, first, eor ? "end-of-render" : "end-of-tile") &&
         e->pbe_pending;
    for (unsigned k = 0; k < tasks && ok; k++) {
        const bool wide = isp_pbe_words(e->pbe_words[0] & 0xf3fe0000) > 1;

        for (unsigned w = 0; w < SGX_NREG; w++) {
            uint32_t *word = &isp->o[isp_partition_sample(partition, w)][0];

            if (task[k]->o[w] == *word) {
                continue;
            }
            if (!wide) {
                *word = task[k]->o[w];
            } else if (!warned_wide) {
                warned_wide = true;
                isp_warn(isp, "end-of-tile task writes the partition of PBE format %08x; "
                         "not modelled", e->pbe_words[0]);
            }
        }
    }
    return ok;
}

/* ------------------------------------------------------------------ *
 * The render
 * ------------------------------------------------------------------ */

/*
 * One pipe's quarter of a tile: the 16x16 samples its partitions hold (isp_pipe). Nothing in
 * a tile crosses quarters: depth, stencil and tags are per sample, a pixel quad lies in one
 * quarter and shades on that quarter's pipe, and a pipe's end-of-tile tasks take its own two
 * partitions. A translucent object anywhere in the tile still flushes every quarter, as it
 * flushed the whole tile (isp_prim_tile), so each quarter shades what it did before, in the
 * same order.
 */
static bool isp_tile(Isp *isp, unsigned tx, unsigned ty, unsigned pipe)
{
    Psp2Sgx *s = isp->s;
    const unsigned owner = (tx & 1) | ((ty & 1) << 1);
    const unsigned t = ty * isp->tiles_x + tx;
    uint32_t header = 0;

    isp->tx = tx;
    isp->ty = ty;
    isp->owner = owner;
    isp->pipe = pipe;
    isp->x0 = (pipe & 1) * (ISP_TILE / 2);
    isp->y0 = (pipe >> 1) * (ISP_TILE / 2);
    isp->x1 = isp->x0 + ISP_TILE / 2;
    isp->y1 = isp->y0 + ISP_TILE / 2;
    isp_tile_samples(isp);
    if (!sgx_vread(s, isp->regions[owner] + sgx_region_index(&isp->l, tx, ty) * 12, 4, &header,
                   "ISP region")) {
        return false;
    }
    /*
     * TE_RGNHDR_INIT marks every tile EMPTY in all four cores' arrays, and a TA clears it
     * in the array of the TE core it ran on for the tiles its geometry touches. A tile
     * EMPTY in all four is skipped whole: no background, depth load or store, or pixels,
     * and the target keeps its bytes.
     */
    isp->empty = header & RGN_EMPTY;
    for (unsigned core = 0; core < SGX_NCORES && isp->empty; core++) {
        uint32_t other;

        if (core != owner &&
            !sgx_vread(s, isp->regions[core] + sgx_region_index(&isp->l, tx, ty) * 12, 4,
                       &other, "ISP region")) {
            return false;
        }
        isp->empty = core == owner || (other & RGN_EMPTY);
    }
    if (isp->empty) {
        return true;
    }
    ISP_FOR_SAMPLES(isp, n) {
        isp->depth[n] = isp->bg_depth;
        isp->stencil[n] = isp->bg_stencil;
        isp->mask[n] = isp->bg_mask;
        isp->tag[n] = ISP_TAG_NONE;
        memset(isp->o[n], 0, sizeof(isp->o[n]));
    }
    isp_zls(isp, header, false);
    if (isp->bg_prim != UINT32_MAX) {
        const IspPrim *p = isp_prim(isp, isp->bg_prim);

        ISP_FOR_SAMPLES(isp, n) {
            int64_t x, y;
            bool in = true;

            isp_sample_xy(isp, n, &x, &y);
            for (unsigned e = 0; e < p->edges && in; e++) {
                in = sgx_isp_inside(&p->edge[e], x, y);
            }
            if (in) {
                isp->tag[n] = isp->bg_prim + ISP_TAG_PRIM;
                isp->pending = true;
            }
        }
    }
    for (uint32_t n = isp->bin_start[t]; n < isp->bin_start[t + 1]; n++) {
        isp_prim_tile(isp, isp->bin[n]);
    }
    isp_flush(isp);
    isp_zls(isp, header, true);
    for (unsigned partition = pipe * 2; partition < pipe * 2 + 2; partition++) {
        if (!isp_pixel_event(isp, tx, ty, partition, false)) {
            isp_warn(isp, "tile %u,%u partition %u: no PBE packet", tx, ty, partition);
            return false;
        }
        if (!isp_pbe(isp, partition)) {
            return false;
        }
        isp->e->pbe_pending = 0;
    }
    /*
     * The tile's core goes into its region header's RENDERCORE (bits 24..25): the DevKit's
     * 2x2-tile render reads back cores 0 to 3 for tiles (0,0), (1,0), (0,1) and (1,1).
     * Open: when in the tile the ISP writes it, and whether through the SLC. Pipe 0's
     * quarter writes it here; the other quarters read only the Z load and store bits.
     *
     * DPM_PARTIAL_RENDER (0x0658 bit 0) also marks the tile EMPTY, so the scene's next render
     * skips it and draws only what a later TA bins there: A's headers went from 0x00020000
     * to 0x01020400.
     */
    if (pipe) {
        return true;
    }
    header = cpu_to_le32((header & ~0x03000000u) | owner << 24 |
                         (s->regs[0x658 / 4] & 1 ? RGN_EMPTY : 0));
    return isp_write(isp, isp->regions[owner] + sgx_region_index(&isp->l, tx, ty) * 12,
                     (const uint8_t *)&header, 4, "ISP region header");
}

/* The rendered surface read back as the PBE stored it, for the frame stream. */
static void isp_frame_record(Isp *isp, uint32_t packet0, uint32_t address, unsigned stride,
                            unsigned width, unsigned height)
{
    Psp2Sgx *s = isp->s;
    const uint32_t format = packet0 & 0xf3fe0000;
    const bool tiled = ((packet0 >> 26) & 3) == 1;
    const unsigned bpp = sgx_pbe_bytes(format);
    g_autofree uint8_t *pixels = NULL;
    g_autofree uint8_t *rgba = NULL;
    const uint8_t *src;

    if (!psp2_frame_stream_enabled() || !width || !height || width > 4096 ||
        height > 4096 || !bpp) {
        return;
    }
    pixels = g_malloc0((size_t)width * height * bpp);
    for (unsigned y = 0; y < height; y++) {
        for (unsigned x = 0; x < width; x += tiled ? 32 - x % 32 : width) {
            const unsigned run = tiled ? MIN(width - x, 32 - x % 32) : width;
            const uint32_t at = sgx_pbe_offset(tiled, stride, tiled ? x : 0, y);

            sgx_vread_bytes(s, address + at * bpp, pixels + ((size_t)y * width + x) * bpp,
                            run * bpp, "ISP frame readback");
        }
    }
    src = pixels;
    if (bpp != 4 || format == SGX_PBE_F32_R || format == SGX_PBE_U8U8U8U8_ABGR_F16 ||
        format == SGX_PBE_U2F10F10F10_ABGR_F16) {
        if (bpp != 4 || format == SGX_PBE_F32_R) {
            rgba = g_malloc((size_t)width * height * 4);
            sgx_frame_preview(pixels, rgba, width * height, format);
            src = rgba;
        }
    }
    {
        const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        g_autofree char *meta = g_strdup_printf("{\"gpu_address\":%u,\"format\":%u,"
                                                "\"renderer\":\"software\"}", address, format);

        psp2_frame_stream_write(PSP2_FRAME_SGX, now, src, width, height, address, true, meta);
    }
}

/* ------------------------------------------------------------------ *
 * Tile workers
 * ------------------------------------------------------------------ */

/*
 * The tiles of a render go to host threads of their own, ISP_WORKERS of them. A stream is one pipe of one core: its quarter of each
 * of that core's tiles, in raster order (isp_tile). What a pipe's pixel SA and the secondary
 * programs it ran hold from tile to tile is its own, so a stream sees it as one thread
 * rendering every tile in order did, and a render is the same whatever the count. A worker
 * takes a stream's next ISP_STREAM_CHUNK tiles while no other worker holds the stream, so
 * the streams' tiles stay in order however their costs differ. The device's worker services
 * the microkernel and the TA meanwhile (sgx_isp_wait).
 */
#define ISP_STREAMS         (SGX_NCORES * SGX_NPIPES)
#define ISP_WORKERS         8
#define ISP_STREAM_CHUNK    4
typedef struct IspWorker {
    QemuThread thread;
    QemuSemaphore go;
    unsigned index;
    SgxExec *exec;
    Isp *isp;                           /* this render's copy */
    GArray *writes;                     /* its writes, kept for the next render */
    IspQuadCache *quad_cache;           /* its compiled pixel programs */
} IspWorker;

static struct {
    IspWorker *worker;
    unsigned count;
} isp_pool;

/*
 * A worker's thread ids: its own range, apart from the device's and from the other
 * workers', restarted each render.
 */
#define ISP_WORKER_ID(n)    (0x80000000u + (n) * 0x00800000u)

/* The pixel tasks a worker started, into the service registers' counts. */
static void isp_publish(Isp *isp)
{
    SgxExec *e = isp->e;

    for (unsigned core = 0; core < SGX_NCORES; core++) {
        for (unsigned pipe = 0; pipe < SGX_NPIPES; pipe++) {
            if (e->dispatched[core][pipe]) {
                sgx_service_count(isp->s, core + 1, pipe, SGX_PDSSB3_DM_PIXEL,
                                  e->dispatched[core][pipe]);
                e->dispatched[core][pipe] = 0;
            }
        }
    }
}

/* A tile's macrotile: macrotiles in mx * count + my order (sgx_region_index). */
static unsigned isp_macrotile(const Isp *isp, unsigned tx, unsigned ty)
{
    return tx / isp->l.width * isp->l.count + ty / isp->l.height;
}

static bool isp_tile_rendered(const Isp *isp, unsigned tx, unsigned ty)
{
    return isp_macrotile(isp, tx, ty) - isp->first_macrotile < isp->macrotiles;
}

/* The tile of a core's the n-th in raster order. */
static void isp_stream_tile(const Isp *isp, unsigned core, unsigned n, unsigned *tx,
                            unsigned *ty)
{
    const unsigned row = (isp->tiles_x + 1 - (core & 1)) / 2;

    *ty = (n / row) * 2 + (core >> 1);
    *tx = (n % row) * 2 + (core & 1);
}

/*
 * A worker's part of the render: chunks of streams no other worker holds, until none is left.
 * Each worker starts at its own stream and goes on from the one it rendered last, so the
 * streams advance together.
 */
static void isp_streams(IspWorker *w, Isp *isp, IspRender *r)
{
    unsigned from = w->index * ISP_STREAMS / r->workers;
    bool left = true;

    while (left && !isp->failed && !qatomic_read(&r->failed)) {
        left = false;
        for (unsigned i = 0; i < ISP_STREAMS && !isp->failed; i++) {
            const unsigned index = (from + i) % ISP_STREAMS;
            const unsigned core = index / SGX_NPIPES, pipe = index % SGX_NPIPES;
            IspStream *st = &r->stream[index];
            unsigned next, end;

            if (qatomic_read(&st->next) >= st->tiles || qatomic_read(&st->held) ||
                qatomic_cmpxchg(&st->held, 0, 1)) {
                continue;
            }
            next = st->next;
            end = MIN(next + ISP_STREAM_CHUNK, st->tiles);
            for (; next < end && !isp->failed; next++) {
                unsigned tx, ty;

                isp_stream_tile(isp, core, next, &tx, &ty);
                if (!isp_tile_rendered(isp, tx, ty)) {
                    continue;
                }
                if (!isp_tile(isp, tx, ty, pipe)) {
                    isp->failed = true;
                    qatomic_set(&r->failed, true);
                } else if (tx == isp->packet_tx && ty == isp->packet_ty &&
                           pipe == SGX_NPIPES - 1 && !isp->empty) {
                    /* the tile's last partition's packet, as one thread left it */
                    memcpy(isp->packet, w->exec->pbe_words, sizeof(isp->packet));
                    isp->packet_sideband = w->exec->pbe_sideband;
                    isp->packet_set = true;
                }
                isp_publish(isp);
            }
            qatomic_set(&st->next, next);
            qatomic_store_release(&st->held, 0);
            from = index + 1;
            left = true;
            break;
        }
    }
}

static void *isp_worker(void *opaque)
{
    IspWorker *w = opaque;

    rcu_register_thread();
    sgx_exec_current = w->exec;
    for (;;) {
        Isp *isp;
        IspRender *r;
        Psp2Sgx *s;

        qemu_sem_wait(&w->go);
        isp = w->isp;
        r = isp->render;
        s = isp->s;
        isp_streams(w, isp, r);
        /* The render, r included, is the device's again from here on. */
        qatomic_inc(&r->done);
        qemu_event_set(&s->wake);
    }
    return NULL;
}

static unsigned isp_pool_start(void)
{
    if (!isp_pool.count) {
        const unsigned count = MIN(ISP_WORKERS, ISP_STREAMS);

        isp_pool.worker = g_new0(IspWorker, count);
        for (unsigned n = 0; n < count; n++) {
            IspWorker *w = &isp_pool.worker[n];
            g_autofree char *name = g_strdup_printf("psp2-sgx-isp%u", n);

            w->index = n;
            w->exec = g_new0(SgxExec, 1);
            w->exec->worker = true;
            w->isp = g_new0(Isp, 1);
            w->writes = g_array_new(false, false, sizeof(SgxWrite));
            w->quad_cache = g_new0(IspQuadCache, 1);
            qemu_sem_init(&w->go, 0);
            qemu_thread_create(&w->thread, name, isp_worker, w, QEMU_THREAD_DETACHED);
        }
        isp_pool.count = count;
    }
    return isp_pool.count;
}

/* Renders every tile on the workers; false when one failed, isp->tx and ty naming it. */
static bool isp_render_tiles(Isp *isp)
{
    Psp2Sgx *s = isp->s;
    IspRender render = { .workers = isp_pool_start() };
    bool ok = true;

    for (unsigned n = 0; n < ISP_STREAMS; n++) {
        const unsigned core = n / SGX_NPIPES;

        render.stream[n].tiles = ((isp->tiles_x + 1 - (core & 1)) / 2) *
                                 ((isp->tiles_y + 1 - (core >> 1)) / 2);
    }

    sgx_tex_shared_init(&render.textures);
    for (unsigned n = 0; n < render.workers; n++) {
        IspWorker *w = &isp_pool.worker[n];
        SgxExec *e = w->exec;

        *w->isp = *isp;
        w->isp->e = e;
        w->isp->writes = w->writes;
        w->isp->quad_cache = w->quad_cache;
        w->isp->render = &render;
        e->isp_executing = true;
        e->isp_directory = s->exec.isp_directory;
        memset(e->isp_tlb, 0, sizeof(e->isp_tlb));
        e->next_id = ISP_WORKER_ID(n);
        e->pbe_pending = 0;
        e->pixel_sa_words = SGX_NREG;
        sgx_exec_textures(e, &render.textures);
        qemu_sem_post(&w->go);
    }
    s->exec.isp_executing = false;
    sgx_isp_wait(s, &isp->ta, &render.done, render.workers);
    for (unsigned n = 0; n < render.workers; n++) {
        GArray *writes = isp_pool.worker[n].writes;

        if (writes->len) {
            sgx_phys_write_many(&g_array_index(writes, SgxWrite, 0), writes->len,
                                SGX_SLC_PIXEL);
            g_array_set_size(writes, 0);
        }
    }
    sgx_isp_tlb_flush(s);
    s->exec.isp_executing = true;
    for (unsigned n = 0; n < render.workers; n++) {
        const Isp *w = isp_pool.worker[n].isp;

        if (w->failed) {
            ok = false;
            isp->tx = w->tx;
            isp->ty = w->ty;
        }
        if (w->packet_set) {
            memcpy(isp->packet, w->packet, sizeof(isp->packet));
            isp->packet_sideband = w->packet_sideband;
            isp->packet_set = true;
        }
        sgx_exec_textures(isp_pool.worker[n].exec, NULL);
    }
    sgx_tex_shared_destroy(&render.textures);
    return ok;
}

static unsigned isp_generation;

void sgx_isp_soft_tick(Psp2Sgx *s)
{
    const uint32_t directory = (s->regs[SGX_BIF_BANK0 / 4] >> 12) & 15;
    Isp *isp;
    const char *failure = NULL;
    bool ok = false;

    if (s->isp_status != 1) {
        return;
    }
    s->isp_status = 2;
    if (directory > 7 || !sgx_scenes_owned(s) || s->exec.pbe_pending) {
        return;
    }
    isp = g_new0(Isp, 1);
    isp->s = s;
    isp->e = &s->exec;
    /* The compiled programs a worker keeps are checked again once in each render. */
    isp->generation = ++isp_generation ? isp_generation : ++isp_generation;
    isp->vertices = g_array_new(false, false, sizeof(IspVertex));
    isp->prims = g_array_new(false, false, sizeof(IspPrim));
    /* The ISP's own context: not the TA's, which isp->ta keeps meanwhile. */
    sgx_ta_context_swap(s, &isp->ta);
    s->exec.isp_directory = s->regs[(directory ? SGX_BIF_DIR_LIST_BASE1 + (directory - 1) * 4 :
                                SGX_BIF_DIR_LIST_BASE0) / 4];
    sgx_isp_tlb_flush(s);
    s->exec.isp_executing = true;

    failure = "region layout";
    if (!sgx_isp_regions(s, &isp->l, isp->regions, &isp->first_macrotile, &isp->macrotiles)) {
        goto done;
    }
    /*
     * A MACROTILE_SYNC kick's first tile, the first macrotile's origin, gives the PBE packet
     * that tile (0,0) gives a whole render. The microkernel kicks on-screen macrotiles only.
     */
    isp->packet_tx = isp->first_macrotile / isp->l.count * isp->l.width;
    isp->packet_ty = isp->first_macrotile % isp->l.count * isp->l.height;
    failure = "retained scene";
    isp->scene = sgx_scene_rendered(s, &isp->l, isp->regions, s->exec.isp_directory);
    if (!isp->scene) {
        goto done;
    }
    isp->sx = isp->l.samples_x;
    isp->sy = isp->l.samples_y;
    isp->xs = isp->sx == 2;
    isp->ys = isp->sy == 2;
    isp->tiles_x = isp->l.xmax + 1;
    isp->tiles_y = isp->l.ymax + 1;
    /*
     * ISP_MULTISAMPLECTL (0x4c8) holds sample i's position in its pixel in sixteenths, x
     * in nibble 2i and y in 2i + 1; sample i is the (i % samples_x, i / samples_x) sample of
     * the pixel in the tile. MULTISAMPLECTL2's XY4 (0x4cc, enabled by bit 8) is the point
     * the iterators evaluate at, otherwise sample 0's.
     * Open: the sample order within a pixel, and where a pixel iterates.
     */
    {
        const uint32_t ctl = s->regs[0x4c8 / 4], ctl2 = s->regs[0x4cc / 4];

        for (unsigned i = 0; i < 4; i++) {
            isp->sample_pos[i][0] = (ctl >> (8 * i)) & 15;
            isp->sample_pos[i][1] = (ctl >> (8 * i + 4)) & 15;
        }
        isp->iter_pos[0] = ctl2 & 0x100 ? ctl2 & 15 : isp->sample_pos[0][0];
        isp->iter_pos[1] = ctl2 & 0x100 ? (ctl2 >> 4) & 15 : isp->sample_pos[0][1];
    }
    isp->zls = s->regs[0x480 / 4];
    failure = "background object";
    if (!isp_setup_background(isp)) {
        goto done;
    }
    isp->draws = g_new0(IspDraw, MAX(isp->scene->draw_count, 1u));
    for (unsigned draw = 0; draw < isp->scene->draw_count; draw++) {
        isp_setup_draw(isp, draw);
    }
    isp->bin_start = g_new0(uint32_t, isp->tiles_x * isp->tiles_y + 1);
    isp_bin(isp);
    failure = "tile";
    if (!isp_render_tiles(isp)) {
        goto done;
    }
    /* The end of render at the last tile rendered: the screen's, or its macrotile's. */
    failure = "end-of-render event";
    {
        const unsigned last = isp->first_macrotile + isp->macrotiles - 1;
        const unsigned ex = MIN(isp->l.xmax, (last / isp->l.count + 1) * isp->l.width - 1);
        const unsigned ey = MIN(isp->l.ymax, (last % isp->l.count + 1) * isp->l.height - 1);

        if (!isp_pixel_event(isp, ex, ey, 0, true) || s->exec.pbe_words[0]) {
            goto done;
        }
    }
    s->exec.pbe_pending = 0;
    s->isp_status = 3;
    ok = true;
    failure = NULL;

done:
    s->exec.isp_executing = false;
    sgx_isp_tlb_flush(s);
    sgx_ta_context_swap(s, &isp->ta);
    if (ok) {
        const unsigned width = MIN((isp->packet[5] & 0xfff) + 1,
                                   isp->tiles_x * (ISP_TILE / isp->sx));
        const unsigned height = MIN(((isp->packet[5] >> 12) & 0xfff) + 1,
                                    isp->tiles_y * (ISP_TILE / isp->sy));
        bool reclaimed;

        s->exec.isp_executing = true;
        /* Not when the packet's tile was EMPTY and skipped: no packet names the target. */
        if (isp->packet_set) {
            isp_frame_record(isp, isp->packet[0], isp->packet[1] & ~3u,
                            ((isp->packet[2] & 0x3fff) + 1) * 2, width, height);
        }
        failure = s->pds_count == SGX_MAX_PDS ? "PDS queue full" : NULL;
        /*
         * The render returns its pages to the 3D free list in its own memory context,
         * BIF_BANK0 INDEX_3D (isp_directory), the one it read its control stream in.
         * DPM_3D_PAGE_TABLE_BASE is a device address in the parameter buffer's context:
         * a libgxm render ran with BIF_BANK0 0x1017 (3D and TA directory 1, EDM 7) and
         * its table at 0x24fa2000, the TA's table. With the TA's context back in place and
         * no TA running, the reclaim translated through the EDM's directory 7, read the
         * free head's link as 0 and withheld the render's completion.
         */
        /*
         * A MACROTILE_SYNC kick with DPM_3D_DEALLOCATE's GLOBAL clear (2) leaves the scene for
         * the next kick. Every macrotile ends in LASTREGION (sgx_isp_regions), so that does not
         * tell the last kick. The DPM frees each macrotile's pages as it finishes on hardware
         * (DPM_TSP_MTILEFREE); this model returns the scene's pages with the last kick.
         */
        if (!failure && isp->macrotiles < isp->l.count * isp->l.count &&
            !(s->regs[SGX_DPM_3D_DEALLOCATE / 4] & 1)) {
            reclaimed = true;
        } else {
            reclaimed = !failure && sgx_scene_reclaim(s, isp->scene, &failure);
        }
        s->exec.isp_executing = false;
        if (reclaimed) {
            sgx_event_render_end(s);
            sgx_render_end_pds(s);
            sgx_update_irq(s);
            s->isp_status = 0;
        } else {
            isp_warn(isp, "render completion withheld: %s", failure ? failure : "reclaim");
        }
    } else {
        isp_warn(isp, "render failed: %s (tile %u,%u)", failure ? failure : "?", isp->tx,
                 isp->ty);
        s->exec.pbe_pending = 0;
    }
    g_array_free(isp->vertices, true);
    g_array_free(isp->prims, true);
    g_free(isp->draws);
    g_free(isp->bin_start);
    g_free(isp->bin);
    g_free(isp);
}
