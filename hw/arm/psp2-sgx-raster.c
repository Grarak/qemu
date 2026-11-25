/* Bounded native-parameter consumption and host raster submission. */
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include <math.h>
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/lockable.h"
#include "psp2-sgx-internal.h"
#include "psp2-sgx-raster.h"
#include "psp2-sgx-shader.h"

#define RASTER_REJECT(s, draw, reason) do {                                 \
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: raster draw %u rejected: %s\n", \
                  (draw), (reason));                                         \
    return false;                                                            \
} while (0)

/*
 * Guest bytes through the SGX MMU, translated once per 4 KiB page: every data page size
 * the PDE selects is a multiple of it. As with sgx_vread(), memory that is not RAM
 * reads as zero.
 */
static bool raster_read(Psp2Sgx *s, uint32_t va, uint8_t *data, unsigned size)
{
    if ((uint64_t)va + size > (1ULL << 32)) {
        return false;
    }
    while (size) {
        const unsigned count = MIN(size, 4096 - (va & 4095));
        hwaddr pa;

        if (!sgx_xlate(s, va, &pa, "ISP input")) {
            return false;
        }
        sgx_phys_read(pa, data, count);
        va += count;
        data += count;
        size -= count;
    }
    return true;
}

/* Eight bytes a step and a fmix64 finish, as vulkan_texel_hash. */
static uint64_t texture_source_hash(const uint8_t *data, size_t size)
{
    uint64_t hash = UINT64_C(0xcbf29ce484222325) ^ size;
    size_t n = 0;

    for (; n + 8 <= size; n += 8) {
        hash = rol64(hash ^ (ldq_le_p(data + n) * UINT64_C(0x9e3779b97f4a7c15)), 31) *
               UINT64_C(0xff51afd7ed558ccd);
    }
    for (; n < size; n++) {
        hash = (hash ^ data[n]) * UINT64_C(0x100000001b3);
    }
    hash ^= hash >> 33;
    hash *= UINT64_C(0xff51afd7ed558ccd);
    hash ^= hash >> 33;
    hash *= UINT64_C(0xc4ceb9fe1a85ec53);
    return hash ^ (hash >> 33);
}

/*
 * Decoding is most of a draw's setup for a game, whose scenes read the same
 * large textures (the G-buffer, its cube maps) in draw after draw. The source bytes
 * are read every time, so a texture the guest has rewritten, a render target
 * above all, misses; one whose state and bytes are unchanged takes a copy of its
 * earlier decode. A first sighting only notes the state and hash (no texels), and
 * the decode is kept when the same state and bytes come back: render targets change
 * every frame and would otherwise be copied in on every read. Large textures only,
 * the least recently used replaced first, within SGX_TEXTURE_CACHE_BUDGET.
 */
/* sampled: the software sampler's decode (sgx_texture_layout_sampled), which differs. */
static struct SgxTextureCacheEntry *texture_cache_find(Psp2Sgx *s, const uint32_t words[4],
                                                       uint64_t hash, size_t raw_bytes,
                                                       bool sampled)
{
    for (unsigned n = 0; n < SGX_TEXTURE_CACHE_ENTRIES; n++) {
        struct SgxTextureCacheEntry *e = &s->texture_cache[n];

        if (e->used && e->hash == hash && e->raw_bytes == raw_bytes &&
            e->sampled == sampled && !memcmp(e->words, words, sizeof(e->words))) {
            return e;
        }
    }
    return NULL;
}

static void texture_cache_insert(Psp2Sgx *s, const uint32_t words[4], uint64_t hash,
                                 size_t raw_bytes, const SgxTextureLayout *layout,
                                 const uint8_t *texels, size_t decoded_bytes, bool sampled)
{
    struct SgxTextureCacheEntry *slot;
    size_t total = decoded_bytes;

    if (decoded_bytes > SGX_TEXTURE_CACHE_BUDGET) {
        return;
    }
    for (unsigned n = 0; n < SGX_TEXTURE_CACHE_ENTRIES; n++) {
        total += s->texture_cache[n].decoded_bytes;
    }
    /* Free the least recently used until the new one fits in a free slot. */
    for (;;) {
        struct SgxTextureCacheEntry *oldest = NULL;

        slot = NULL;
        for (unsigned n = 0; n < SGX_TEXTURE_CACHE_ENTRIES; n++) {
            struct SgxTextureCacheEntry *e = &s->texture_cache[n];

            if (!e->used) {
                slot = slot ? slot : e;
            } else if (!oldest || e->used < oldest->used) {
                oldest = e;
            }
        }
        if (slot && total <= SGX_TEXTURE_CACHE_BUDGET) {
            break;
        }
        total -= oldest->decoded_bytes;
        g_free(oldest->texels);
        *oldest = (struct SgxTextureCacheEntry){ 0 };
    }
    *slot = (struct SgxTextureCacheEntry){
        .hash = hash,
        .raw_bytes = raw_bytes,
        .decoded_bytes = decoded_bytes,
        .layout = *layout,
        .sampled = sampled,
        .texels = texels ? g_memdup2(texels, decoded_bytes) : NULL,
        .used = ++s->texture_cache_clock,
    };
    memcpy(slot->words, words, sizeof(slot->words));
}

void sgx_texture_memo_clear(Psp2Sgx *s)
{
    for (unsigned n = 0; n < s->texture_memo_count; n++) {
        g_free(s->texture_memo[n].texels);
    }
    s->texture_memo_count = 0;
}

void sgx_texture_cache_clear(Psp2Sgx *s)
{
    sgx_texture_memo_clear(s);
    for (unsigned n = 0; n < SGX_TEXTURE_CACHE_ENTRIES; n++) {
        g_free(s->texture_cache[n].texels);
        s->texture_cache[n] = (struct SgxTextureCacheEntry){ 0 };
    }
}

Psp2SgxTexture sgx_host_texture(const SgxTextureLayout *layout, const uint8_t *texels,
                                uint64_t content)
{
    return (Psp2SgxTexture){
        .width = layout->width,
        .height = layout->height,
        .levels = layout->levels,
        .format = layout->f32 ? PSP2_SGX_TARGET_RG32F :
                  layout->f16 ? PSP2_SGX_TARGET_RGBA16F : PSP2_SGX_TARGET_RGBA8,
        .mag_nearest = layout->mag_nearest,
        .min_nearest = layout->min_nearest,
        .addr_u = layout->addr_u,
        .addr_v = layout->addr_v,
        .mip_linear = layout->mip_linear,
        .dadjust = layout->dadjust,
        .cube = layout->cube,
        .texels = texels,
        .hash = content,
    };
}

static bool texture_resident(Psp2Sgx *s, const SgxTextureLayout *layout, uint64_t content)
{
    const Psp2SgxTexture texture = sgx_host_texture(layout, NULL, content);

    return s->renderer && psp2_sgx_vulkan_resident(s->renderer, &texture);
}

/*
 * sgx_texture_load, except that with a non-NULL resident a texture whose content
 * the host renderer already holds is read and hashed but not decoded: NULL, with
 * *resident set.
 */
static uint8_t *texture_load(Psp2Sgx *s, const uint32_t words[4], SgxTextureLayout *layout,
                             uint64_t *content, bool *resident, bool sampled, Error **errp)
{
    g_autofree uint8_t *data = NULL;
    struct SgxTextureCacheEntry *cached;
    size_t raw_bytes, decoded_bytes;
    uint64_t hash, identity;
    uint8_t *texels;

    if (!(sampled ? sgx_texture_layout_sampled : sgx_texture_layout)(words, layout, errp)) {
        return NULL;
    }
    raw_bytes = layout->index_bytes + layout->palette_bytes;
    data = g_malloc(raw_bytes);
    /* TEXADDR is word 2's bits 31..2; bits 1..0 are LODMIN's high bits (DevKit). */
    if (!raster_read(s, words[2] & ~3u, data, layout->index_bytes) ||
        !raster_read(s, (words[3] & 0x3ffffff) << 6, data + layout->index_bytes,
                     layout->palette_bytes)) {
        error_setg(errp, "texture or palette read at %08x/%08x", words[2], words[3]);
        return NULL;
    }
    decoded_bytes = sgx_texture_decoded_bytes(layout);
    hash = texture_source_hash(data, raw_bytes);
    /*
     * The same state and source bytes decode to the same texels, so the renderer
     * takes this in place of hashing the decoded texels to share uploads.
     */
    identity = (hash ^ ldq_le_p(words) * UINT64_C(0x9e3779b97f4a7c15) ^
                ldq_le_p(words + 2) * UINT64_C(0xc2b2ae3d27d4eb4f)) | 1;
    if (content) {
        *content = identity;
    }
    if (resident) {
        *resident = texture_resident(s, layout, identity);
        if (*resident) {
            return NULL;
        }
    }
    /* The render's tile workers share the cache with the TA (Psp2Sgx.texture_lock). */
    if (decoded_bytes >= SGX_TEXTURE_CACHE_MIN) {
        QEMU_LOCK_GUARD(&s->texture_lock);

        cached = texture_cache_find(s, words, hash, raw_bytes, sampled);
        if (cached && cached->texels) {
            cached->used = ++s->texture_cache_clock;
            *layout = cached->layout;
            return g_memdup2(cached->texels, cached->decoded_bytes);
        }
    }
    texels = g_malloc(decoded_bytes);
    sgx_texture_decode(layout, data, data + layout->index_bytes, texels);
    if (decoded_bytes >= SGX_TEXTURE_CACHE_MIN) {
        QEMU_LOCK_GUARD(&s->texture_lock);

        /* Seen before with these bytes: worth keeping now. */
        cached = texture_cache_find(s, words, hash, raw_bytes, sampled);
        if (cached && !cached->texels) {
            *cached = (struct SgxTextureCacheEntry){ 0 };
            texture_cache_insert(s, words, hash, raw_bytes, layout, texels, decoded_bytes,
                                 sampled);
        } else if (!cached) {
            texture_cache_insert(s, words, hash, raw_bytes, layout, NULL, 0, sampled);
        }
    }
    return texels;
}

uint8_t *sgx_texture_load(Psp2Sgx *s, const uint32_t words[4], SgxTextureLayout *layout,
                          uint64_t *content, Error **errp)
{
    return texture_load(s, words, layout, content, NULL, false, errp);
}

uint8_t *sgx_texture_load_sampled(Psp2Sgx *s, const uint32_t words[4],
                                  SgxTextureLayout *layout, Error **errp)
{
    return texture_load(s, words, layout, NULL, NULL, true, errp);
}

bool sgx_texture_load_borrowed(Psp2Sgx *s, const uint32_t words[4], SgxTextureLayout *layout,
                               uint64_t *content, const uint8_t **texels_out, Error **errp)
{
    struct SgxTextureMemo *m;
    uint64_t hash;
    uint8_t *texels;
    bool resident;

    for (unsigned n = 0; n < s->texture_memo_count; n++) {
        m = &s->texture_memo[n];
        if (!memcmp(m->words, words, sizeof(m->words))) {
            /* Most recent last, so a draw's own textures are never the ones evicted. */
            struct SgxTextureMemo hit = *m;

            memmove(m, m + 1, sizeof(*m) * (s->texture_memo_count - n - 1));
            m = &s->texture_memo[s->texture_memo_count - 1];
            *m = hit;
            if (!m->texels && !texture_resident(s, &m->layout, m->content)) {
                /* Resident when first loaded but evicted since: decode after all. */
                m->texels = sgx_texture_load(s, words, &m->layout, &m->content, errp);
                if (!m->texels) {
                    return false;
                }
            }
            *layout = m->layout;
            *content = m->content;
            *texels_out = m->texels;
            return true;
        }
    }
    texels = texture_load(s, words, layout, &hash, &resident, false, errp);
    if (!texels && !resident) {
        return false;
    }
    if (s->texture_memo_count == SGX_TEXTURE_MEMO_ENTRIES) {
        /* Full: the oldest goes, which no draw still holds once it was queued. */
        g_free(s->texture_memo[0].texels);
        memmove(&s->texture_memo[0], &s->texture_memo[1],
                sizeof(s->texture_memo[0]) * (SGX_TEXTURE_MEMO_ENTRIES - 1));
        s->texture_memo_count--;
    }
    m = &s->texture_memo[s->texture_memo_count++];
    memcpy(m->words, words, sizeof(m->words));
    m->layout = *layout;
    m->content = hash;
    m->texels = texels;
    *content = hash;
    *texels_out = texels;
    return true;
}

/* Diagnostic: the SA image after the secondary task and the pixel task's code window. */
static void raster_log_inputs(Psp2Sgx *s, unsigned draw, uint32_t entry)
{
    for (unsigned n = 0; n < SGX_NREG; n += 8) {
        const uint32_t *sa = s->ta_sa + n;

        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: draw %u sa%03u %08x %08x %08x %08x "
                      "%08x %08x %08x %08x\n", draw, n, sa[0], sa[1], sa[2], sa[3],
                      sa[4], sa[5], sa[6], sa[7]);
    }
    for (unsigned n = 0; n < SGX_USSE_WINDOW; n++) {
        uint32_t lo, hi;

        if (!sgx_vread(s, entry + n * 8, 4, &lo, "fragment diagnostic") ||
            !sgx_vread(s, entry + n * 8 + 4, 4, &hi, "fragment diagnostic")) {
            break;
        }
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: fragment +%03x %08x%08x\n", n * 8, hi, lo);
    }
}

static bool raster_failed(unsigned draw, Error *err)
{
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: raster draw %u: %s\n", draw,
                  error_get_pretty(err));
    error_free(err);
    return false;
}

/*
 * Line and point lists as triangles for the host: a line
 * becomes the quad 'width' pixels across its minor axis, as OpenGL's
 * non-antialiased lines are, and a point the square 'width' pixels on a side.
 * Each new vertex keeps its source's W and varyings, so the offsets are scaled
 * back into clip space. How the ISP's own line and point objects cover pixels on
 * their edges is not known.
 */
static unsigned raster_expand(float **positions, float **varyings, unsigned sets,
                              unsigned vertices, const float viewport[6], bool lines,
                              double line_width, const float *point_sizes, uint32_t *index)
{
    const unsigned step = lines ? 2 : 1, count = vertices / step;
    float *from = *positions, *from_varyings = *varyings;
    float *to = g_new(float, count * 16);
    float *to_varyings = sets ? g_new(float, count * 4 * sets * 4) : NULL;
    unsigned indices = 0;

    for (unsigned n = 0; n < count; n++) {
        const float *a = from + n * step * 4, *b = lines ? a + 4 : a;
        const double width = lines ? line_width : point_sizes[n];
        /* The half-width offset in pixels of corners 0 and 2; 1 and 3 mirror them. */
        double ox[2] = { width / 2, width / 2 }, oy[2] = { width / 2, -width / 2 };

        if (lines) {
            double dx = viewport[1] * ((double)b[0] / b[3] - (double)a[0] / a[3]);
            double dy = viewport[3] * ((double)b[1] / b[3] - (double)a[1] / a[3]);

            if (fabs(dx) >= fabs(dy)) {
                ox[0] = ox[1] = 0;
                oy[1] = oy[0];
            } else {
                oy[0] = oy[1] = 0;
            }
        }
        for (unsigned k = 0; k < 4; k++) {
            const float *p = lines && k >= 2 ? b : a;
            const unsigned source = n * step + (lines && k >= 2);
            const double sign = k & 1 ? -1 : 1;
            float *q = to + (n * 4 + k) * 4;

            memcpy(q, p, 16);
            q[0] += sign * ox[k / 2] / viewport[1] * p[3];
            q[1] += sign * oy[k / 2] / viewport[3] * p[3];
            if (sets) {
                memcpy(to_varyings + (n * 4 + k) * sets * 4,
                       from_varyings + source * sets * 4, sets * 16);
            }
        }
        /* Corners 0 and 1 are a line's first end, and a point's opposite corners. */
        index[indices++] = n * 4;
        index[indices++] = n * 4 + (lines ? 1 : 2);
        index[indices++] = n * 4 + (lines ? 2 : 1);
        index[indices++] = n * 4 + (lines ? 2 : 0);
        index[indices++] = n * 4 + 1;
        index[indices++] = n * 4 + 3;
    }
    g_free(from);
    g_free(from_varyings);
    *positions = to;
    *varyings = to_varyings;
    return indices;
}

QEMU_BUILD_BUG_ON(SGX_FRAGMENT_ISSUES > SGX_PIXEL_ITERATORS);
QEMU_BUILD_BUG_ON(SGX_PIXEL_TEXTURES > SGX_FRAGMENT_TEXTURES);

/*
 * The pixel PDS program's iterator issues as
 * issues of the draw's texture coordinate sets, with the sets they read in
 * *used. Modelled are Gouraud-shaded USE iterators of one to four F32 or F16
 * lanes and up to SGX_PIXEL_TEXTURES texture issues projected by RHW, with the ITRSIZE and TAGSIZE
 * the MOVS words give them. USEPERSPECTIVE (bit 24) selects
 * perspective-correct iteration; an iterator without it is linear
 * in screen space. FLATSHADE is checked on USE iterators only: libpaf's blur
 * issues its texture from DOUTI 0x0000f900, FLATSHADE 0, and what that field
 * does to a texture issue is not known.
 */
/* The output word and lanes behind a host varying: a set, or the base colour's stand-in. */
static int layout_word(const SgxVertexLayout *layout, unsigned set)
{
    return (int)set == layout->base_set ? layout->base : layout->texcoord[set];
}

static unsigned layout_lanes(const SgxVertexLayout *layout, unsigned set)
{
    return (int)set == layout->base_set ? 4 : layout->lanes[set];
}

static bool raster_interface(const SgxPixelInputs *pixel, const SgxVertexLayout *layout,
                             SgxFragmentInterface *interface, uint32_t *used, Error **errp)
{
    unsigned textures = 0;
    int last_use = -1, last_texture = -1;

    if (pixel->iterators > SGX_FRAGMENT_ISSUES || pixel->textures > SGX_PIXEL_TEXTURES) {
        error_setg(errp, "%u iterator issues and %u texture issues not modelled",
                   pixel->iterators, pixel->textures);
        return false;
    }
    interface->issues = pixel->iterators;
    /*
     * USELASTISSUE (bit 25) and TEXLASTISSUE (bit 11) mark the last DOUTI that issues to the
     * USE and the last that issues a texture.
     * A list that marks any other one has been misread.
     */
    for (unsigned i = 0; i < pixel->iterators; i++) {
        if (((pixel->douti[i] >> 12) & 15) != 15) {
            last_use = i;
        }
        if ((pixel->douti[i] & 15) != 15) {
            last_texture = i;
        }
    }
    for (unsigned i = 0; i < pixel->iterators; i++) {
        if (!!(pixel->douti[i] & (1u << 25)) != ((int)i == last_use) ||
            !!(pixel->douti[i] & (1u << 11)) != ((int)i == last_texture)) {
            error_setg(errp, "DOUTI %u %08x: last-issue marks do not match the list",
                       i, pixel->douti[i]);
            return false;
        }
    }
    for (unsigned i = 0; i < pixel->iterators; i++) {
        const uint32_t douti = pixel->douti[i];
        unsigned use = (douti >> 12) & 15;
        const unsigned texture = douti & 15;
        SgxFragmentIssue *issue = &interface->issue[i];
        /*
         * USEISSUE POSITION (13) iterates the pixel's own position:
         * psp2cgc issues WPOS from it (a GXP input 0x0e40d00f, two F32 lanes).
         * The lanes are modelled as the host fragment's
         * FragCoord: pixel centres from the top left, depth, 1/w. The x, y and depth
         * lanes follow from those sources; the fourth is inferred.
         */
        const bool position = use == 13;

        if (position) {
            /* no vertex set behind it */
        } else if (use == 10 && layout->base >= 0) {
            /* USEISSUE V0, the base colour. */
            use = layout->base_set;
        } else {
            /*
             * Settings draws with TEXSIZE 0x1c1, a UV set 0 and a UVST set 2, under
             * DOUTI 0x2ec01900, a four-lane USE iterator of TC1. A vertex's sets are
             * packed in set order, so an absent set has no words and its offset is the
             * next present set's: the iterator is taken to read that one. Inferred from
             * this one pairing, not from a hardware description.
             */
            while (use < SGX_VERTEX_SETS - 1 && layout->texcoord[use] < 0) {
                use++;
            }
        }
        /*
         * A game draws with TEXSIZE 9, UV sets 0 and 1 only, and a DOUTI 0x2ec02100
         * whose USE iterator reads four F16 lanes of TC2. What the hardware iterates
         * for a set the vertex program writes no words of is not known; zeros are
         * issued (psp2-sgx-shader.c), a guess the log flags.
         */
        const bool absent = !position && use != 15 && use < SGX_VERTEX_SETS &&
                            layout_word(layout, use) < 0;

        /*
         * No centroid, wrap, per-triangle or point sprite fields. USECOLFLOAT (bit 20)
         * iterates the base colour as the float lanes USEFORMAT names instead of a
         * packed 8-bit colour, which is how this model iterates it anyway: a colour
         * program issuing V0 as 0x0ed0a00f asks for four F32 lanes.
         */
        if ((douti & (((douti >> 12) & 15) == 10 ? 0xc02f04f0 : 0xc03f04f0)) ||
            (use == 15 && texture == 15)) {
            error_setg(errp, "DOUTI %08x not modelled", douti);
            return false;
        }
        *issue = (SgxFragmentIssue){ 0 };
        if (use != 15) {
            /* USEDIM counts lanes less one; USEFORMAT 0 iterates F32 lanes, 2 F16 ones. */
            const unsigned lanes = ((douti >> 22) & 3) + 1, format = (douti >> 28) & 3;

            if (((douti >> 26) & 3) != 3 || (format != 0 && format != 2) ||
                (use >= SGX_VERTEX_SETS && !position) ||
                pixel->itr_size[i] != (format ? (lanes + 1) / 2 : lanes)) {
                error_setg(errp, "USE iterator DOUTI %08x with ITRSIZE %u not modelled "
                           "(set %u has %d lanes)", douti, pixel->itr_size[i], use,
                           use < SGX_VERTEX_SETS && layout_word(layout, use) >= 0 ?
                           (int)layout_lanes(layout, use) : -1);
                return false;
            }
            issue->use_set = position ? 0 : use;
            issue->use_position = position;
            issue->use_lanes = lanes;
            issue->use_f16 = format == 2;
            issue->use_linear = !(douti & (1u << 24));
            issue->use_zero = absent;
            /*
             * F16 lanes go two to a word, so an iterator over a UVS set is issued as
             * USEDIM_4D with ITRSIZE 2 (Settings' DOUTI 0x2ec00900 over a three-lane
             * TEXCOORD0): the fourth lane only fills the word. A game's DOUTI
             * 0x2e801202 iterates three F16 lanes of a UV set. Lanes past a set's own
             * take the host varying's, which are zero; what the hardware iterates there
             * is not known, and any beyond the word-filling one are logged.
             */
            if (!absent && !position && lanes > layout_lanes(layout, use) +
                                   (format == 2 && (layout_lanes(layout, use) & 1))) {
                qemu_log_mask(LOG_UNIMP, "psp2.sgx: DOUTI %08x iterates %u lanes of a "
                              "%u-lane set: zeros past it\n", douti, lanes,
                              layout_lanes(layout, use));
            }
            if (absent) {
                qemu_log_mask(LOG_UNIMP, "psp2.sgx: DOUTI %08x iterates set %u, which the "
                              "vertex program does not write: zeros issued\n", douti, use);
            } else if (!position) {
                *used |= 1u << use;
            }
        }
        if (texture != 15) {
            /*
             * The DOUTI's TEXISSUE field names the coordinate set the issue is projected
             * from, never a texture, so
             * the n-th issuing DOUTI takes the n-th DOUTT's state words, both in PDS order.
             * DOUTT FCONV 2 samples into two F16 words, 3 into four F32 words. MINPACK
             * packs the converted sample into as few words as its channels take
             * (minimal packing); modelled for
             * F32 with TAGSIZE 1, one channel's word, as a game reads its depth.
             */
            const unsigned unit = textures++;
            const unsigned conversion = unit < SGX_PIXEL_TEXTURES ? pixel->conversion[unit] : 0;
            const bool minpack = unit < SGX_PIXEL_TEXTURES && (pixel->minpack >> unit) & 1;
            /*
             * FCONV NONE returns a byte format's fields as they are, in field order,
             * whatever the swizzle (psp2-sgx-tex.c tex_raw_words): for U8U8U8U8 one word,
             * the texel's memory word. A program can sample its RGBA8 textures so and
             * modulate the word with U8 SOP2.
             */
            SgxTextureLayout raw = { 0 };
            Error *raw_err = NULL;
            const bool u8 = conversion == 0 && !minpack && unit < SGX_PIXEL_TEXTURES &&
                            sgx_texture_layout(pixel->texture[unit], &raw, &raw_err) &&
                            (raw.format == SGX_TEXTURE_U8U8U8U8_ABGR ||
                             raw.format == SGX_TEXTURE_U8U8U8U8_ARGB);
            const unsigned words = u8 ? 1 :
                                   minpack ? (conversion == 3 ? 1 : 0) : conversion == 3 ? 4 : 2;

            error_free(raw_err);

            /*
             * TEXPROJ (9..8) RHW (1) iterates perspective-correct coordinates; T (2) also
             * divides them by their fourth lane, T in U, V, S, T, as texture2DProj needs.
             * A game's
             * lighting pass projects its G-buffer reads so.
             */
            const unsigned projection = (douti >> 8) & 3;
            /*
             * A game's DOUTI 0x2e801202 issues a texture from TC2 under TEXSIZE 9,
             * which has sets 0 and 1 only. As for a USE iterator of an absent set, what
             * the hardware samples is not known; the model samples at (0, 0), a guess
             * the log flags.
             */
            const bool texture_absent = texture < SGX_VERTEX_SETS &&
                                        layout_word(layout, texture) < 0;

            if (texture >= SGX_VERTEX_SETS ||
                (projection != 1 && projection != 2) ||
                (!texture_absent && projection == 2 && layout_lanes(layout, texture) != 4) ||
                unit >= pixel->textures ||
                (conversion != 2 && conversion != 3 && !u8) ||
                pixel->tag_size[i] != words) {
                error_setg(errp, "texture issue DOUTI %08x with TAGSIZE %u and FCONV %u "
                           "%snot modelled", douti, pixel->tag_size[i], conversion,
                           minpack ? "and MINPACK " : "");
                return false;
            }
            issue->texture_set = texture;
            issue->texture_words = words;
            issue->texture_u8 = u8;
            issue->texture_bgra = u8 && raw.format == SGX_TEXTURE_U8U8U8U8_ARGB;
            issue->texture_project = projection == 2;
            issue->texture_zero = texture_absent;
            if (texture_absent) {
                qemu_log_mask(LOG_UNIMP, "psp2.sgx: DOUTI %08x issues a texture from set "
                              "%u, which the vertex program does not write: sampled at "
                              "(0, 0)\n", douti, texture);
            } else {
                *used |= 1u << texture;
            }
        }
    }
    if (textures != pixel->textures) {
        error_setg(errp, "%u texture issues for %u DOUTT words", textures, pixel->textures);
        return false;
    }
    return true;
}

/* Diagnostic: the pixel PDS program's issues. */
static void raster_log_interface(unsigned draw, const SgxPixelInputs *pixel)
{
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: raster draw %u issues: iterators=%u "
                  "textures=%u minpack=%u\n", draw, pixel->iterators, pixel->textures,
                  pixel->minpack);
    for (unsigned t = 0; t < MIN(pixel->textures, SGX_PIXEL_TEXTURES); t++) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: raster draw %u texture %u conversion=%u "
                      "%08x/%08x/%08x/%08x\n", draw, t, pixel->conversion[t],
                      pixel->texture[t][0], pixel->texture[t][1], pixel->texture[t][2],
                      pixel->texture[t][3]);
    }
    for (unsigned i = 0; i < MIN(pixel->iterators, SGX_PIXEL_ITERATORS); i++) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: raster draw %u DOUTI %08x TAGSIZE %u "
                      "ITRSIZE %u\n", draw, pixel->douti[i], pixel->tag_size[i],
                      pixel->itr_size[i]);
    }
}

/*
 * The TA region clip words: MODE in bits 31..30 over
 * LEFT and RIGHT, then TOP and BOTTOM, inclusive and in 32-pixel tiles. MODE 2
 * (OUTSIDE, SCE_GXM_REGION_CLIP_OUTSIDE) keeps the tiles inside the rectangle, and so
 * does MODE 3, which SCE_GXM_REGION_CLIP_INSIDE sends
 * (DevKit; isp_region_clip). MODE 0 keeps
 * everything; MODE 1 is unobserved. The scissor (x, y, width, height) clipped to the
 * region, or false when nothing is left.
 */
static bool raster_region(const uint32_t *state, const uint32_t scissor[4], uint32_t rect[4])
{
    const unsigned mode = state[10] >> 30;
    int64_t x0 = scissor[0], y0 = scissor[1];
    int64_t x1 = x0 + scissor[2], y1 = y0 + scissor[3];

    if (mode >= 2) {
        x0 = MAX(x0, ((state[10] >> 16) & 0x1ff) * 32);
        x1 = MIN(x1, ((state[10] & 0x1ff) + 1) * 32);
        y0 = MAX(y0, ((state[11] >> 16) & 0x1ff) * 32);
        y1 = MIN(y1, ((state[11] & 0x1ff) + 1) * 32);
    }
    if (x0 >= x1 || y0 >= y1) {
        return false;
    }
    rect[0] = x0;
    rect[1] = y0;
    rect[2] = x1 - x0;
    rect[3] = y1 - y0;
    return true;
}

/*
 * A mask update (SCE_GXM_PASS_TYPE_MASK_UPDATE, scene.c's check): never shaded, it sets
 * the mask of the pixels its triangles cover inside the region to its stencil test's
 * result, NEVER clearing it and ALWAYS setting it.
 */
static bool raster_mask_update(Psp2Sgx *s, unsigned draw, const uint32_t *state,
                               const uint32_t scissor[4], SgxIspMask *mask,
                               const float *positions, const float viewport[6],
                               const uint32_t *index, unsigned indices)
{
    const bool value = state[3] >> 25;
    uint32_t rect[4];

    if (mask->samples != 1) {
        RASTER_REJECT(s, draw, "mask update in a multisampled render");
    }
    if ((state[10] >> 30) == 1) {
        RASTER_REJECT(s, draw, "region clip mode 1");
    }
    if (!raster_region(state, scissor, rect)) {
        return true;
    }
    const unsigned clip[4] = { rect[0], rect[1], rect[0] + rect[2], rect[1] + rect[3] };

    for (unsigned triangle = 0; triangle < indices; triangle += 3) {
        double x[3], y[3];

        for (unsigned vertex = 0; vertex < 3; vertex++) {
            const float *p = positions + index[triangle + vertex] * 4;

            if (!(p[3] > 0)) {
                RASTER_REJECT(s, draw, "mask update vertex behind the eye");
            }
            x[vertex] = viewport[0] + viewport[1] * ((double)p[0] / p[3]);
            y[vertex] = viewport[2] + viewport[3] * ((double)p[1] / p[3]);
        }
        sgx_isp_mask_triangle(mask, x, y, clip, value);
    }
    if (value && mask->bits) {
        sgx_isp_mask_shrink(mask);
    }
    return true;
}

bool sgx_raster_draw(Psp2Sgx *s, const SgxScene *scene, unsigned draw, uint32_t record,
                     const uint32_t scissor[4], Psp2SgxTargetFormat target,
                     SgxIspMask *mask)
{
    const uint32_t *state = sgx_draw_state(scene, draw);
    bool textured = state[19] == 0x06001000, ok;
    unsigned vertices = scene->vertices[draw];
    unsigned primitive = scene->primitive[draw];
    unsigned format = 12 + (textured ? 32 : 0), indices = 0, sets;
    uint32_t native[32], task[4] = { 0 }, secondary_task[4] = { 0 }, used = 0;
    uint64_t fragment[SGX_USSE_WINDOW] = { 0 };
    float viewport[6];
    g_autofree float *positions = NULL;
    g_autofree float *varyings = NULL;
    g_autofree float *point_sizes = NULL;
    g_autofree uint32_t *index = NULL;
    SgxPixelInputs pixel = { 0 };
    SgxVertexLayout vertex_layout;
    SgxFragmentInterface interface = { .output_f16 = target == PSP2_SGX_TARGET_RGBA16F,
                                       .output_f32 = target == PSP2_SGX_TARGET_RG32F ||
                                                     target == PSP2_SGX_TARGET_R32F,
                                       .output_one = target == PSP2_SGX_TARGET_R32F,
                                       .dest_read = true };
    SgxFragmentProgram program;
    g_autoptr(GArray) spirv = NULL;
    g_autoptr(GPtrArray) texels = g_ptr_array_new_with_free_func(g_free);
    Psp2SgxDraw host;
    Error *err = NULL;

    for (unsigned n = 0; n < ARRAY_SIZE(native); n++) {
        if (!sgx_vread(s, record + n * 4, 4, &native[n], "ISP native record")) {
            RASTER_REJECT(s, draw, "native parameter record read");
        }
    }
    if (vertices < (primitive == 2 ? 1 : primitive == 1 ? 2 : 3) ||
        vertices > SGX_MAX_VERTICES || primitive > 4 ||
        native[0] != state[1] || native[1] != state[2] || native[2] != 0x0c220820 ||
        native[format / 4] != (textured ? 2 : 0) || native[format / 4 + 1]) {
        RASTER_REJECT(s, draw, "native parameter record validation");
    }
    memset(s->ta_sa, 0, sizeof(s->ta_sa));
    uint32_t secondary = state[7], primary = state[9];
    /* Word 8's BASEADD_SEC_MSB and BASEADD_PRIM_MSB are the addresses' bit 31. */
    uint32_t secondary_va = (secondary & 0x7ffffff) << 4 |
                            (state[8] & 0x4000 ? 0x80000000u : 0);
    uint32_t primary_va = (primary & 0x7ffffff) << 4 |
                          (state[8] & 0x2000 ? 0x80000000u : 0);
    if (!sgx_run_pds(s, secondary_va, secondary >> 27,
                     0, 0, 0, 0, 0, false, false, secondary_task, NULL) ||
        !sgx_run_pds(s, primary_va, primary >> 27,
                     0, 0, 0, 0, 0, false, false, task, &pixel) ||
        secondary_task[3] > 1 || task[3] != 1 || s->ta_failed) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "psp2.sgx: raster draw %u PDS rejected: secondary=%08x "
                      "task=%08x/%08x/%08x/%u primary=%08x task=%08x/%08x/%08x/%u "
                      "ta_failed=%d\n", draw, secondary, secondary_task[0],
                      secondary_task[1], secondary_task[2], secondary_task[3], primary,
                      task[0], task[1], task[2], task[3], s->ta_failed);
        return false;
    }
    if (secondary_task[3]) {
        SgxThread t = { .active = 1, .next_phase = -1,
                        .cbase = secondary_task[0] & 15, .pc = (secondary_task[0] >> 4) & 0xfffff };
        /* A pixel secondary task's PA bank is the transient secondary
         * attribute image populated by its PDS program. */
        memcpy(t.pa, s->ta_sa, sizeof(t.pa));
        for (unsigned n = 0; n < 1024 && t.active && !s->ta_failed; n++) {
            sgx_step(s, &t);
        }
        if (t.active || s->ta_failed) {
            uint32_t code_base = sgx_code_base(s, 0, secondary_task[0] & 15);
            uint32_t entry_pc = (secondary_task[0] >> 4) & 0xfffff;

            qemu_log_mask(LOG_GUEST_ERROR,
                          "psp2.sgx: secondary task draw=%u base=%u pc=%05x "
                          "words=%08x/%08x/%08x active=%u failed=%u stopped after +%03x "
                          "(the reason is logged under -d unimp)\n",
                          draw, secondary_task[0] & 15, entry_pc,
                          secondary_task[0], secondary_task[1], secondary_task[2],
                          t.active, s->ta_failed, (t.pc - 1 - entry_pc) * 8);
            for (unsigned n = 0; n < 32; n++) {
                uint32_t lo, hi;

                if (!sgx_vread(s, code_base + (entry_pc + n) * 8, 4, &lo,
                               "secondary diagnostic") ||
                    !sgx_vread(s, code_base + (entry_pc + n) * 8 + 4, 4, &hi,
                               "secondary diagnostic")) {
                    break;
                }
                qemu_log_mask(LOG_GUEST_ERROR,
                              "psp2.sgx: secondary +%03x %08x %08x\n",
                              n * 8, lo, hi);
            }
            RASTER_REJECT(s, draw, "secondary USSE task");
        }
        memcpy(s->ta_sa, t.pa, sizeof(t.pa));
    }
    uint32_t entry = sgx_code_base(s, 0, task[0] & 15) + ((task[0] >> 4) & 0xfffff) * 8;
    /* sgx_texture_load() decodes the issued texture's state words and rejects unknown ones. */
    if (!sgx_vertex_layout(state[19], state[22], &vertex_layout, &err) ||
        !raster_interface(&pixel, &vertex_layout, &interface, &used, &err)) {
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: raster draw %u outselects=%08x "
                      "texsize=%08x\n", draw, state[19], state[22]);
        raster_log_interface(draw, &pixel);
        raster_log_inputs(s, draw, entry);
        return raster_failed(draw, err);
    }
    sets = used ? 32 - clz32(used) : 0;
    /* The window may run past the end of the code heap; unmapped words read as zero. */
    for (unsigned n = 0; n < SGX_USSE_WINDOW; n++) {
        uint32_t lo, hi;

        if (!sgx_vread(s, entry + n * 8, 4, &lo, "fragment program") ||
            !sgx_vread(s, entry + n * 8 + 4, 4, &hi, "fragment program")) {
            if (!n) {
                RASTER_REJECT(s, draw, "fragment program read");
            }
            break;
        }
        fragment[n] = (uint64_t)hi << 32 | lo;
    }
    memcpy(viewport, state + 12, sizeof(viewport));
    if (!viewport[1] || !viewport[3] || !viewport[5]) {
        RASTER_REJECT(s, draw, "zero viewport scale");
    }
    if (!(viewport[1] > 0) || !(viewport[5] >= 0)) {
        RASTER_REJECT(s, draw, "unsupported viewport orientation");
    }
    /*
     * gxm's viewport transform computes depth = zOffset + zScale * z / w
     * (sceGxmSetViewport), and the TA clips primitives to -w <= z <= w. The host
     * clips to 0 <= z' <= w, so z' = (z + w) / 2 with the host depth range
     * zOffset - zScale to zOffset + zScale gives the same clipping and depth.
     */
    double depth_min = (double)viewport[4] - viewport[5];
    double depth_max = (double)viewport[4] + viewport[5];
    bool beyond = false;
    /*
     * A depth range beyond [0, 1], such as gallium's blitter's scale 1 and offset 0
     * (z already a depth), exceeds the host's. The depth is then computed here and
     * the host given the unit range: z' = depth * w. That is exact while every
     * vertex's depth lies in [0, 1] and within the TA's -w <= z <= w, as depth is
     * linear across a primitive and neither side clips it.
     */
    const bool own_depth = !(depth_min >= 0 && depth_max <= 1);

    if (own_depth) {
        depth_min = 0;
        depth_max = 1;
    }
    positions = g_new(float, vertices * 4);
    index = g_new(uint32_t, vertices * 3);
    varyings = sets ? g_new0(float, vertices * sets * 4) : NULL;
    if (primitive == 2 && vertex_layout.point_size >= 0) {
        point_sizes = g_new(float, vertices);
    }
    for (unsigned n = 0; n < vertices; n++) {
        const float *p = positions + n * 4;
        const uint32_t *vertex = sgx_draw_vertex(scene, draw, n), *outputs = vertex + 4;

        for (unsigned k = 0; k < 4; k++) {
            memcpy(&positions[n * 4 + k], &vertex[k], 4);
            if (!isfinite(positions[n * 4 + k])) {
                RASTER_REJECT(s, draw, "non-finite clip coordinate");
            }
        }
        /*
         * A vertex behind the eye (w <= 0) is outside the TA's front plane
         * -w <= z, which is the host's 0 <= z' with z' = (z + w) / 2, so the
         * host's homogeneous clipping removes the same part of the primitive.
         * Only a depth computed here divides by w.
         */
        if (own_depth && !(p[3] > 0)) {
            RASTER_REJECT(s, draw, "non-positive clip W under a wider viewport range");
        }
        beyond |= fabs(p[0]) > p[3] || fabs(p[1]) > p[3];
        if (own_depth) {
            double depth = viewport[4] + (double)viewport[5] * p[2] / p[3];

            if (!(depth >= 0 && depth <= 1) || fabs(p[2]) > p[3]) {
                RASTER_REJECT(s, draw, "depth outside [0, 1] under a wider viewport range");
            }
            positions[n * 4 + 2] = depth * p[3];
        } else {
            positions[n * 4 + 2] = ((double)p[2] + p[3]) / 2;
        }
        if (point_sizes) {
            memcpy(&point_sizes[n], outputs + vertex_layout.point_size - 4, sizeof(float));
            if (!isfinite(point_sizes[n]) || !(point_sizes[n] > 0)) {
                RASTER_REJECT(s, draw, "invalid point size");
            }
        }
        /* The sets the issues read, from output words kept from o4 onwards. */
        for (unsigned set = 0; set < sets; set++) {
            if (used & (1u << set)) {
                memcpy(varyings + (n * sets + set) * 4,
                       outputs + layout_word(&vertex_layout, set) - 4,
                       layout_lanes(&vertex_layout, set) * sizeof(float));
            }
        }
    }
    if (primitive == 1 || primitive == 2) {
        /*
         * ISPA PLWIDTH (bits 31..28) is taken
         * as the width less one; OBJTYPE (bits 18..15) is traced and not checked.
         */
        const unsigned width = (state[1] >> 28) + 1;

        if (primitive == 1 && (vertices & 1)) {
            RASTER_REJECT(s, draw, "incomplete line list");
        }
        if (primitive == 2 && !point_sizes) {
            RASTER_REJECT(s, draw, "point list without vertex point size");
        }
        g_free(index);
        index = g_new(uint32_t, vertices * 6);
        indices = raster_expand(&positions, &varyings, sets, vertices, viewport,
                                primitive == 1, width, point_sizes, index);
        vertices = vertices / (primitive == 1 ? 2 : 1) * 4;
    } else if (primitive == 0) {
        if (vertices % 3) {
            RASTER_REJECT(s, draw, "incomplete triangle list");
        }
        for (unsigned n = 0; n < vertices; n++) {
            index[indices++] = n;
        }
    } else if (primitive == 4) {
        /* A triangle fan: every triangle starts at the first vertex (Settings' quads). */
        for (unsigned n = 1; n + 1 < vertices; n++) {
            index[indices++] = 0;
            index[indices++] = n;
            index[indices++] = n + 1;
        }
    } else {
        /* Strip triangles alternate their first two vertices to keep one winding. */
        for (unsigned n = 0; n + 2 < vertices; n++) {
            index[indices++] = n + (n & 1);
            index[indices++] = n + 1 - (n & 1);
            index[indices++] = n + 2;
        }
    }
    /* The positions' x, y and w are still the program's clip coordinates. */
    if (primitive != 1 && primitive != 2) {
        indices = sgx_raster_cull(positions, viewport, index, indices, state[21] & 3);
    }
    if (((state[1] >> 25) & 7) == 3) {
        if (primitive == 1 || primitive == 2) {
            RASTER_REJECT(s, draw, "mask update of lines or points");
        }
        return raster_mask_update(s, draw, state, scissor, mask, positions, viewport, index,
                                  indices);
    }
    if (!indices) {
        return true;
    }
    /*
     * The host clips x and y to its viewport, the TA only at its guard band.
     * When geometry reaches
     * beyond the guest viewport, the host viewport becomes the scissor rectangle,
     * which bounds every pixel the draw can write, and each position moves by the
     * linear map that keeps its device coordinates:
     *   x' = (2 (xoffset - x0) / width - 1) w + 2 xscale / width x,
     * the same for y. W is kept, so clipping at the host viewport is clipping at the
     * scissor and interpolation is unchanged. Host y runs from y0 over a height with
     * the sign of the guest's y scale, as the guest viewport's own does.
     */
    float host_viewport[4];

    sgx_raster_viewport(viewport, scissor, beyond, positions, vertices, host_viewport);
    if (!sgx_fragment_compile(fragment, (task[0] >> 4) & 0xfffff, &interface, &program, &err)) {
        /* A PHAS successor is an absolute instruction index, so say where this window starts. */
        qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: raster draw %u fragment task %08x base %u "
                      "pc %05x entry %08x\n", draw, task[0], task[0] & 15,
                      (task[0] >> 4) & 0xfffff, entry);
        raster_log_interface(draw, &pixel);
        raster_log_inputs(s, draw, entry);
        return raster_failed(draw, err);
    }
    spirv = program.spirv;
    host = (Psp2SgxDraw){
        .fragment = &g_array_index(program.spirv, uint32_t, 0),
        .fragment_words = program.spirv->len,
        .reads_dest = program.reads_dest,
        .blend = program.blend,
        /*
         * ISPA DCMPMODE (bits 24..22) and DWRITEDIS (bit 20). The front-face
         * words apply to every primitive: gxm uses them for both faces unless
         * two-sided rendering is enabled, and which primitives the back-face
         * words select is not known.
         */
        .depth_compare = (state[1] >> 22) & 7,
        .depth_write = !(state[1] & (1u << 20)),
        /* ISPC where ISPA CPRES says it is present, otherwise ALWAYS and KEEP, and ISPA SREF. */
        .stencil = (state[1] & 0x100) ? state[3] : 0x0e000000,
        .stencil_ref = state[1] & 0xff,
        /* Evaluated in double precision and rounded to float once. */
        .viewport = {
            host_viewport[0], host_viewport[1], host_viewport[2], host_viewport[3],
            depth_min, depth_max,
        },
        .scissor = { scissor[0], scissor[1], scissor[2], scissor[3] },
        .vertices = vertices,
        .positions = positions,
        .varyings = varyings,
        .varying_sets = sets,
        .indices = indices,
        .index = index,
    };
    /*
     * ISPA TAGWRITEDIS (bit 21): the primitive updates depth and stencil but writes
     * no tag, so no pixel is shaded or stored. A game's depth-only passes set it;
     * the host raster keeps the depth and stencil state and masks the colour store.
     */
    if (state[1] & (1u << 21)) {
        host.blend.write_mask = 0;
    }
    /*
     * The issued texture is texture 0 and dependent reads follow. A dependent
     * read's texture state is in the SA image the program reads.
     */
    for (unsigned t = 0; t < SGX_FRAGMENT_TEXTURES; t++) {
        const unsigned issued = pixel.textures;
        const uint32_t *words = t < issued ? pixel.texture[t] :
                                program.texture_state[t - issued] >= 0 ?
                                s->ta_sa + program.texture_state[t - issued] : NULL;
        SgxTextureLayout layout = { 0 };
        uint64_t content;
        const uint8_t *texture = NULL;
        bool loaded;

        if (!words) {
            break;
        }
        /* The scene's memo owns these texels; they outlive the queued draw. */
        loaded = sgx_texture_load_borrowed(s, words, &layout, &content, &texture, &err);
        if (loaded && layout.cube != ((program.texture_cube >> t) & 1)) {
            loaded = false;
            error_setg(&err, "texture %u state %08x/%08x/%08x/%08x %s a cube map the "
                       "program samples %s", t, words[0], words[1], words[2], words[3],
                       layout.cube ? "is" : "is not", layout.cube ? "in 2D" : "as one");
        } else if (loaded && sgx_texture_needs_tag(&layout)) {
            /* The host sampler addresses the decoded texels as OpenGL does. */
            loaded = false;
            error_setg(&err, "texture %u state %08x/%08x/%08x/%08x: %s", t, words[0],
                       words[1], words[2], words[3], sgx_texture_needs_tag(&layout));
        }
        if (!loaded) {
            raster_log_inputs(s, draw, entry);
            return raster_failed(draw, err);
        }
        host.texture[host.textures++] = sgx_host_texture(&layout, texture, content);
    }
    memcpy(host.secondary, s->ta_sa, sizeof(host.secondary));
    /* The region clip, and within it the pixels the mask keeps. */
    {
        g_autoptr(GArray) rects = g_array_new(false, false, sizeof(uint32_t));
        uint32_t region[4];

        if ((state[10] >> 30) == 1) {
            RASTER_REJECT(s, draw, "region clip mode 1");
        }
        if (raster_region(state, scissor, region)) {
            sgx_isp_mask_rectangles(mask, region, rects);
        }
        for (unsigned n = 0; n < rects->len / 4; n++) {
            memcpy(host.scissor, &g_array_index(rects, uint32_t, n * 4), sizeof(host.scissor));
            ok = psp2_sgx_vulkan_draw(s->renderer, &host, &err);
            if (!ok) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "psp2.sgx: raster draw %u rejected host input: "
                              "entry=%08x task=%08x outselects=%08x "
                              "texsize=%08x texfloat=%08x used=%08x "
                              "vertices=%u primitive=%u\n",
                              draw, entry, task[0], state[19], state[22],
                              state[23], used, vertices, primitive);
                raster_log_interface(draw, &pixel);
                for (unsigned set = 0; set < sets; set++) {
                    if (used & (1u << set)) {
                        qemu_log_mask(LOG_GUEST_ERROR,
                                      "psp2.sgx: raster draw %u set %u "
                                      "output=%d lanes=%u\n",
                                      draw, set,
                                      layout_word(&vertex_layout, set),
                                      layout_lanes(&vertex_layout, set));
                    }
                }
                for (unsigned word = 0; word < SGX_NREG; word += 8) {
                    const uint32_t *sa = s->ta_sa + word;

                    qemu_log_mask(LOG_GUEST_ERROR,
                                  "psp2.sgx: draw %u sa%03u "
                                  "%08x %08x %08x %08x "
                                  "%08x %08x %08x %08x\n",
                                  draw, word, sa[0], sa[1], sa[2], sa[3],
                                  sa[4], sa[5], sa[6], sa[7]);
                }
                for (unsigned word = 0; word < program.instructions; word++) {
                    qemu_log_mask(LOG_GUEST_ERROR,
                                  "psp2.sgx: fragment +%03x %016" PRIx64 "\n",
                                  word * 8, fragment[word]);
                }
                return raster_failed(draw, err);
            }
        }
    }
    return true;
}
