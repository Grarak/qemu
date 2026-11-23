/*
 * PlayStation Vita ("psp2") machine: host execution of native SGX USSE tasks.
 *
 * Supported vertex and fragment task subsets are decoded straight from task
 * instructions; every other operation or operand fails closed. Vertex tasks
 * run on the CPU, fragment tasks become SPIR-V for the Vulkan raster backend.
 * Nothing here touches device or guest state.
 */
#ifndef PSP2_SGX_SHADER_H
#define PSP2_SGX_SHADER_H

#define SGX_USSE_WINDOW     256     /* instructions decoded from a task entry */
#define SGX_USSE_REGISTERS  128     /* words per PA, SA and output bank */
#define SGX_TEXCOORDS       10
#define SGX_VERTEX_VARYINGS 32      /* output words after the position a vertex keeps */
/*
 * Texture coordinate sets a host draw iterates, each at two locations: Vulkan
 * guarantees 64 vertex output and fragment input components.
 */
#define SGX_VERTEX_SETS     10

typedef struct SgxVertexOutput {
    float position[4];      /* raw guest clip space */
    float varying[SGX_VERTEX_VARYINGS];     /* o4 onwards */
} SgxVertexOutput;

/*
 * The vertex the TA's OUTSELECTS and TEXSIZE state words describe: VTXSIZE
 * output words, the position in o0..o3 and the texture coordinate sets packed
 * after it in set order.
 */
typedef struct SgxVertexLayout {
    unsigned words;
    int8_t texcoord[SGX_TEXCOORDS];     /* first output word of each set, or -1 */
    uint8_t lanes[SGX_TEXCOORDS];       /* 2 (UV), 3 (UVS) or 4 (UVST) */
    int8_t base;                        /* first word of the base colour, or -1 */
    int8_t base_set;                    /* the absent set whose host varying carries it */
    int8_t point_size;                  /* point-size output word, or -1 */
} SgxVertexLayout;

bool sgx_vertex_layout(uint32_t outselects, uint32_t texsize, SgxVertexLayout *layout,
                       Error **errp);

/* The PDS_DOUTT1 TEXFORMAT and PDS_DOUTT3 SWIZ pairs sgx_texture_decode() knows. */
typedef enum SgxTextureFormat {
    SGX_TEXTURE_P4,
    SGX_TEXTURE_P8,
    SGX_TEXTURE_P4_1BGR,
    SGX_TEXTURE_P8_1BGR,
    SGX_TEXTURE_U8_R000,
    SGX_TEXTURE_U8_1RRR,
    SGX_TEXTURE_U8_000R,
    SGX_TEXTURE_F16_R000,
    SGX_TEXTURE_U8U8U8U8_ABGR,
    SGX_TEXTURE_U8U8U8U8_1BGR,
    SGX_TEXTURE_U8U8U8U8_ARGB,
    SGX_TEXTURE_U8U8U8_BGR,         /* three bytes, red first; decodes with alpha one */
    SGX_TEXTURE_U8U8U8_RGB,         /* three bytes, blue first */
    SGX_TEXTURE_U5U6U5_BGR,         /* 16 bits, red in 4..0; decodes with alpha one */
    SGX_TEXTURE_U5U6U5_RGB,         /* 16 bits, red in 15..11 */
    SGX_TEXTURE_F16F16F16F16_RGBA,
    SGX_TEXTURE_F16F16F16F16_ABGR,
    SGX_TEXTURE_S8S8S8S8_ABGR,      /* signed normalised; decodes to half floats */
    SGX_TEXTURE_U2F10F10F10_ABGR,   /* three unsigned F10 and a 2-bit alpha; to halves */
    /* One-component formats under layout.swizzle1 (SCE_GXM_TEXTURE_SWIZZLE1_*). */
    SGX_TEXTURE_U8_SWIZZLE1,
    SGX_TEXTURE_F16_SWIZZLE1,       /* to half floats */
    SGX_TEXTURE_F32_R,              /* SWIZZLE1_R: red, then 0, 0, 1 as two F32 words */
    /* Twiddled compressed formats (TEXTYPE 2D with TEXFEXT); texels decode to RGBA bytes. */
    SGX_TEXTURE_PVRT2BPP,
    SGX_TEXTURE_PVRT4BPP,
    SGX_TEXTURE_PVRTII2BPP,
    SGX_TEXTURE_PVRTII4BPP,
    SGX_TEXTURE_BC1,
    SGX_TEXTURE_BC2,
    SGX_TEXTURE_BC3,
    SGX_TEXTURE_ETC1,               /* TEXFEXT TEXFORMAT 4, gxm's 0x84000000 */
    /* RGTC (0x88-0x8b): red, or red and green; the signed ones decode to half floats. */
    SGX_TEXTURE_UBC4,
    SGX_TEXTURE_SBC4,
    SGX_TEXTURE_UBC5,
    SGX_TEXTURE_SBC5,
    /* A depth-stencil store sampled back; texels decode to F32 depth and stencil words. */
    SGX_TEXTURE_X8U24,
    /*
     * The software sampler's uncompressed formats (sgx_texture_layout_sampled): each texel
     * decodes to its bits, zero-extended to 64, and a sample converts them for the query
     * (psp2-sgx-tex.c). layout.code names the format.
     */
    SGX_TEXTURE_RAW,
} SgxTextureFormat;

/*
 * PDS_DOUTT0 UADDRMODE and VADDRMODE (GPU User's Guide): bit 0 mirrors, bit 1 clamps.
 * The border modes (4 to 7) are the software sampler's (SgxTextureLayout border_side).
 */
typedef enum {
    SGX_TEXTURE_ADDR_REPEAT = 0,
    SGX_TEXTURE_ADDR_MIRROR = 1,
    SGX_TEXTURE_ADDR_CLAMP = 2,
    SGX_TEXTURE_ADDR_MIRROR_CLAMP = 3,
    SGX_TEXTURE_ADDR_REPEAT_IGNORE_BORDER = 4,
    SGX_TEXTURE_ADDR_CLAMP_FULL_BORDER = 5,
    SGX_TEXTURE_ADDR_CLAMP_IGNORE_BORDER = 6,
    SGX_TEXTURE_ADDR_CLAMP_HALF_BORDER = 7,
} SgxTextureAddr;

typedef struct SgxTextureLayout {
    unsigned width, height;                 /* of the top mip level */
    unsigned levels;                        /* mip levels sampling reads */
    unsigned index_bytes, palette_bytes;    /* texel data and palette sizes */
    SgxTextureFormat format;
    bool f16;               /* decodes to half-float words, otherwise to bytes */
    bool f32;               /* decodes to two float words (depth, stencil) instead */
    bool gamma;             /* DOUTT0 GAMMA: sRGB colour bytes decode to linear halves */
    bool tiled;             /* TEXTYPE TILED: 32x32 tiles, each row-major, in row-major order */
    bool twiddled;          /* TEXTYPE 2D: power-of-two sides, texels in Morton order */
    bool cube;              /* TEXTYPE CEM: six faces of face_bytes, +X, -X, +Y, -Y, +Z, -Z */
    size_t face_bytes;
    bool mag_nearest;       /* POINT, otherwise LINEAR, MAGFILTER */
    bool min_nearest;       /* POINT, otherwise LINEAR, MINFILTER */
    uint8_t addr_u, addr_v; /* UADDRMODE and VADDRMODE, SgxTextureAddr */
    bool mip_linear;        /* MIPFILTER: filtering between mip levels */
    uint8_t dadjust;        /* DADJUST: level of detail bias in eighths from -3.875, 0 at 31 */
    unsigned stride;        /* texels a row in memory, where the format has its own */
    /*
     * TEXTYPE NP2_STRIDE_EXT (LINEAR_STRIDED): REPEAT and MIRROR wrap over the size
     * rounded up to a power of two, and the address then clamps to the texture (DevKit).
     */
    bool strided;
    /* A TEXFEXT block format under TEXTYPE LINEAR: blocks at the 4bpp texel address. */
    bool block_linear;
    uint8_t swizzle1;       /* DOUTT3 SWIZ of a *_SWIZZLE1 or RAW format */
    /* SGX_TEXTURE_RAW: TEXFEXT << 7 | TEXFORMAT, its texel bytes, NORM and GAMMA (w0 28:27). */
    uint8_t code, texel_bytes;
    bool norm;
    uint8_t gamma_mode;
    uint8_t lod_min;        /* LODMIN, w2 1:0 and w3 27:26: the lowest level sampled */
    /*
     * SGX_TEXTURE_RAW decoded from a palette (4 or 8 index bits) or from YUV (the code, 0x90
     * to 0x92, under yuv_swizzle), each texel as the U8U8U8U8 word it names.
     */
    uint8_t palette_bits, yuv, yuv_swizzle;
    /*
     * An SGX_TEXTURE_RAW texture under a border address mode: its memory starts with the
     * border block for side border_side (the larger side rounded up to a power of two) and
     * the image follows image_offset bytes in. border_texels raw texels from the start
     * decode after the image; the left and right edges step border_step texels a row.
     */
    unsigned border_side, border_texels, border_step;
    size_t image_offset;
    /*
     * An SGX_TEXTURE_RAW texture of a block format (BC1-5, ETC1, PVRT): block_format's
     * decode, kept as the bytes of code's texel (U8U8U8U8, U8/S8 for BC4, U8U8/S8S8 for BC5).
     */
    bool blocks;
    SgxTextureFormat block_format;
    /*
     * The size the coordinates scale by, where it exceeds the decoded texels: a SWIZZLED
     * side of 8192 to 32768 addresses its first 4096 texels (DevKit). 0: width, height.
     */
    unsigned scale_width, scale_height;
} SgxTextureLayout;

/*
 * Whether a sampler with OpenGL's addressing over the decoded texels reads this layout as
 * the TAG does; NULL, or what it lacks. The software sampler (psp2-sgx-tex.c) reads all.
 */
const char *sgx_texture_needs_tag(const SgxTextureLayout *layout);

#define SGX_VERTEX_TEXTURES 2

/* A texture a vertex program reads: its layout and sgx_texture_decode() texels. */
typedef struct SgxVertexTexture {
    SgxTextureLayout layout;
    const uint8_t *texels;
} SgxVertexTexture;

typedef struct SgxVertexProgram {
    GArray *ops;            /* decoded operations, private to the decoder */
    bool position_w;        /* o3 is written; otherwise it reads as 1 */
    bool loads;             /* LD instructions read device memory */
    bool branches;          /* the program's control flow is not straight-line */
    bool samples;           /* the program reads a texture */
    /* PA words read before the program writes them, bit n % 32 of element n / 32. */
    uint32_t primary[4];
    /* The instruction offset of the first read of each PA word in primary. */
    uint16_t primary_reader[128];
    /* First SA word of each texture's state, in first-read order, or -1. */
    int texture_state[SGX_VERTEX_TEXTURES];
} SgxVertexProgram;

/*
 * Decode the vertex task whose instructions start at code[0] (instruction
 * index entry_pc). On failure the program holds nothing to free.
 */
bool sgx_vertex_decode(const uint64_t *code, uint32_t entry_pc, SgxVertexProgram *program,
                       Error **errp);

/* Reads the device-virtual word an LD loads; false when it cannot. */
typedef struct SgxVertexMemory {
    bool (*read)(void *opaque, uint32_t address, uint32_t *word);
    void *opaque;
} SgxVertexMemory;

/*
 * Run a decoded program for count vertices. primary holds SGX_USSE_REGISTERS PA
 * words per vertex, secondary the SA bank; textures follows texture_state and
 * may be NULL when the program reads none, memory likewise when it loads none.
 * Each output keeps the position and the SGX_VERTEX_VARYINGS words after it;
 * words the program leaves unwritten are zero.
 */
bool sgx_vertex_run(const SgxVertexProgram *program, const uint32_t *secondary,
                    const uint32_t *primary, const SgxVertexTexture *textures,
                    const SgxVertexMemory *memory, unsigned count, SgxVertexOutput *out,
                    Error **errp);
void sgx_vertex_free(SgxVertexProgram *program);

/*
 * A decoded vertex program as a SPIR-V compute module, one invocation a vertex.
 * Descriptor set 0 holds, as storage buffers: the PA words of every vertex in
 * turn at binding 0, SGX_USSE_REGISTERS each; the SA words at binding 1; the
 * SgxVertexOutput of every vertex at binding 2; the parameters below at binding
 * 3; and each texture's sgx_texture_decode() texels at binding 4 onwards, always
 * SGX_VERTEX_TEXTURES of them, unread ones bound to any buffer.
 *
 * Programs that read device memory do not compile, and the module samples a
 * texture's top level only, so a draw whose texture has more than one level
 * belongs on the interpreter. Local size is SGX_VERTEX_LOCAL_SIZE, so a dispatch
 * rounds up and the module discards invocations past the count.
 */
#define SGX_VERTEX_LOCAL_SIZE 64

/* Binding 3, in words: what the module needs that is not a register. */
typedef struct SgxVertexParameters {
    uint32_t vertices;
    /* Per texture: its top level's size, and the layout bits below. */
    uint32_t width[SGX_VERTEX_TEXTURES], height[SGX_VERTEX_TEXTURES];
    uint32_t flags[SGX_VERTEX_TEXTURES];
} SgxVertexParameters;

enum {
    SGX_VERTEX_TEXTURE_F16 = 1,         /* texels are half-float words, not bytes */
    SGX_VERTEX_TEXTURE_NEAREST = 2,     /* POINT MAGFILTER */
    SGX_VERTEX_TEXTURE_MIRROR_U = 4,    /* SgxTextureAddr bits 0 and 1 of each axis */
    SGX_VERTEX_TEXTURE_CLAMP_U = 8,
    SGX_VERTEX_TEXTURE_MIRROR_V = 16,
    SGX_VERTEX_TEXTURE_CLAMP_V = 32,
};

typedef struct SgxVertexCompute {
    GArray *spirv;          /* uint32_t words */
    unsigned textures;      /* textures the module reads, in first-read order */
} SgxVertexCompute;

bool sgx_vertex_compile(const SgxVertexProgram *program, SgxVertexCompute *compute,
                        Error **errp);
void sgx_vertex_compute_free(SgxVertexCompute *compute);

/* Decode and run a vertex task that reads no texture. */
bool sgx_vertex_execute(const uint64_t *code, uint32_t entry_pc, const uint32_t *secondary,
                        const uint32_t *primary, unsigned count, SgxVertexOutput *out,
                        Error **errp);

#define SGX_FRAGMENT_ISSUES 16

/*
 * One PDS iterator issue (DOUTI) of a fragment task, as its PA words receive it:
 * the USE iterator's words, then the texture result's. A zero lane or word count
 * issues nothing.
 */
typedef struct SgxFragmentIssue {
    uint8_t use_set;        /* texture coordinate set the USE iterator reads */
    uint8_t use_lanes;      /* 1 to 4 */
    bool use_f16;           /* two lanes a word, an odd last one alone; else one F32 lane a word */
    bool use_linear;        /* linear in screen space, otherwise perspective-correct */
    bool use_zero;          /* a set the vertex program does not write: zero words */
    bool use_position;      /* USEISSUE_POSITION: the pixel centre, depth and 1/w, no set */
    uint8_t texture_set;    /* coordinates of the texture issue, perspective-correct */
    uint8_t texture_words;  /* the sample's 2 F16 or 4 F32 words, or 1 MINPACK F32 word */
    /*
     * FCONV NONE of a U8U8U8U8 texture: one word, the texel's bytes in memory order, which
     * texture_bgra says the decoded lanes hold as blue, green, red and alpha (ARGB).
     */
    bool texture_u8, texture_bgra;
    bool texture_project;   /* TEXPROJ_T: the coordinate's x and y over its fourth lane */
    bool texture_zero;      /* a set the vertex program does not write: sampled at (0, 0) */
} SgxFragmentIssue;

/* The PDS issues in order and the format of the render target. */
typedef struct SgxFragmentInterface {
    unsigned issues;
    SgxFragmentIssue issue[SGX_FRAGMENT_ISSUES];
    bool output_f16;        /* o0/o1 hold four half-float colour lanes */
    bool output_f32;        /* o0/o1 hold two float lanes (an F32F32 target) */
    bool output_one;        /* with output_f32: o0 alone, an F32 target's one lane */
    /* A program that reads o0 or o1 before writing them may read the target's pixel. */
    bool dest_read;
} SgxFragmentInterface;

#define SGX_FRAGMENT_SECONDARY_WORDS 128    /* SA words in the fragment uniform block */
#define SGX_FRAGMENT_TEXTURES 16

/*
 * The blend that ends a fragment program: factors and equations as VkBlendFactor
 * and VkBlendOp values, for the colour the program leaves and the target's colour.
 */
typedef struct SgxBlend {
    bool enable;
    uint8_t src_color, dst_color, color_op;
    uint8_t src_alpha, dst_alpha, alpha_op;
    uint8_t write_mask;                  /* VkColorComponentFlags */
} SgxBlend;

typedef struct SgxFragmentProgram {
    GArray *spirv;          /* uint32_t words; unreferenced by the caller */
    SgxBlend blend;         /* the SOP2 or SOPWM over the target */
    unsigned instructions;
    /* First SA word of each dependent read's texture state, or -1. */
    int texture_state[SGX_FRAGMENT_TEXTURES];
    /* Bit n: texture n is sampled as a cube map (SMP CDIM UVS), otherwise as 2D. */
    uint16_t texture_cube;
    /* o0 and o1 start as the target's pixel, a subpass input at set 1, binding 0. */
    bool reads_dest;
} SgxFragmentProgram;

/*
 * The SPIR-V reads the SGX_FRAGMENT_SECONDARY_WORDS SA words from a std140
 * uniform block of uvec4 elements at set 0, binding 0, texture coordinate set n
 * as a vec4 at input location 2n, perspective-correct, or 2n + 1, linear in
 * screen space, and texture n at set 0, binding n + 1, and writes RGBA8 colour,
 * or RGBA16F with output_f16. The issued texture is texture 0; dependent reads
 * number theirs in the order the program first reads them.
 *
 * code[0] is the task's entry, at instruction index entry_pc: a PHAS names its
 * successor by absolute index, so the entry places the window it opens.
 */
bool sgx_fragment_compile(const uint64_t *code, uint32_t entry_pc,
                          const SgxFragmentInterface *interface,
                          SgxFragmentProgram *program, Error **errp);

/*
 * Vertex stage for executed vertices: the clip position from input location 0 and
 * texture coordinate set n from location n + 1, output at location 2n and, without
 * perspective, at 2n + 1.
 */
GArray *sgx_vertex_passthrough(unsigned sets);

/* Fragment stage writing the texel at its pixel of the image at set 0, binding 1. */
GArray *sgx_fragment_background(void);

/*
 * Texel data is at words[2], a palette at (words[3] & 0x3ffffff) << 6;
 * index_bytes covers every mip level sampling reads. Palette, U8 and U8U8U8U8
 * layouts decode to RGBA8 bytes and F16 layouts to RGBA16F half-float words,
 * each level's rows in turn, sgx_texture_decoded_bytes() in all.
 */
bool sgx_texture_layout(const uint32_t words[4], SgxTextureLayout *layout,
                        Error **errp);
/*
 * As sgx_texture_layout, for the software sampler: every uncompressed format, swizzle, NORM
 * and gamma the DevKit measured becomes SGX_TEXTURE_RAW.
 */
bool sgx_texture_layout_sampled(const uint32_t words[4], SgxTextureLayout *layout,
                                Error **errp);
size_t sgx_texture_decoded_bytes(const SgxTextureLayout *layout);
void sgx_texture_decode(const SgxTextureLayout *layout, const uint8_t *indices,
                        const uint8_t *palette, uint8_t *rgba);

/*
 * SGX543 vector instructions (VECMAD, VECNONMAD, the single-issue VDP/VMAD
 * forms, the dual-issue DVEC3/DVEC4 forms, VECCOMPLEX, float VMOVC and float
 * VPCK) as operations on up to four destination lanes.
 */
typedef enum SgxVecBank {
    SGX_VEC_TEMP,
    SGX_VEC_OUTPUT,
    SGX_VEC_PRIMARY,
    SGX_VEC_SECONDARY,
    SGX_VEC_INTERNAL,       /* FPINTERNAL register, four float lanes */
    SGX_VEC_CONSTANT,       /* FPCONSTANT table entry */
} SgxVecBank;

typedef enum SgxVecOp {
    SGX_VEC_MOV,            /* src0 */
    SGX_VEC_MAD,            /* src0 * src1 + src2 */
    SGX_VEC_MUL,            /* src0 * src1 */
    SGX_VEC_ADD,            /* src0 + src1 */
    SGX_VEC_FRC,            /* src0 - floor(src1) */
    SGX_VEC_DOT,            /* src0 . src1 over dot_lanes, into every written lane */
    SGX_VEC_RSQ,            /* 1 / sqrt(src0) */
    SGX_VEC_RCP,            /* 1 / src0 */
    SGX_VEC_LOG,            /* log2(src0) */
    SGX_VEC_EXP,            /* 2 ^ src0 */
    SGX_VEC_MIN,            /* min(src0, src1) */
    SGX_VEC_MAX,            /* max(src0, src1) */
    SGX_VEC_MOVC,           /* src0 passes the test ? src1 : src2 */
} SgxVecOp;

enum { SGX_VEC_NEGATE = 1, SGX_VEC_ABS = 2 };

/*
 * A VPCK.scl destination byte (lane n is byte n of the word): U8 stores
 * round(v * 255) of v in 0..1, S8 round(v * 127) of v in -1..1 as two's
 * complement, and O8 round((v + 1) / 2 * 255), the byte an O8 unpack reads
 * back as byte / 255 * 2 - 1. U8_INT is the unscaled U8 pack: round(v) in
 * 0..255.
 */
enum {
    SGX_VEC_NORM8_NONE, SGX_VEC_NORM8_U8, SGX_VEC_NORM8_S8, SGX_VEC_NORM8_O8,
    SGX_VEC_NORM8_U8_INT,
};

/*
 * The signed sources of an unscaled VPCK to F32: S8 is a U8 operand (u8, u8_unscaled) whose
 * bytes are signed, S16 an F16 operand (f16: a pair's halves) whose halves are signed integers.
 */
enum { SGX_VEC_INTEGER_NONE, SGX_VEC_INTEGER_S8, SGX_VEC_INTEGER_S16 };

typedef struct SgxVecOperand {
    uint8_t bank;
    bool f16;               /* unified-store words and constants hold half floats */
    bool u8;                /* the word at number holds four bytes */
    bool u8_unscaled;       /* VPCK without SCALE converts the byte to a float integer */
    uint8_t integer;        /* SGX_VEC_INTEGER_*: an unscaled VPCK's signed source */
    uint8_t norm8;          /* a destination word of four normalised bytes, SGX_VEC_NORM8_* */
    bool half_saturate;     /* VPCK to F16: a finite value beyond the largest half writes it */
    bool s16;               /* VPCK to S16: signed 16-bit integer lanes where F16 has halves */
    uint8_t modifier;       /* SGX_VEC_ABS, then SGX_VEC_NEGATE */
    uint16_t number;        /* first word, internal register or constant */
    uint8_t lane[4];        /* per destination lane: x, y, z, w, 0, 1, 2 or 0.5 */
} SgxVecOperand;

typedef struct SgxVecInsn {
    uint8_t op;
    uint8_t mask;           /* destination lanes, bit 0 = x */
    uint8_t dot_lanes;
    uint8_t source[4];      /* SGX_VEC_MOV: the operand each lane reads */
    /* SGX_VEC_MOVC: zero (1 zero, 2 non-zero) and sign (1 negative, 2 positive) tests. */
    uint8_t zero, sign;
    bool crcomb_and;        /* both tests pass, otherwise either; an absent test passes */
    int8_t predicate;       /* p0..p3, -1 for none */
    bool negate_predicate;
    bool end;
    SgxVecOperand dest, src[3];
} SgxVecInsn;

/* Operations per instruction: two for the dual-issue forms, up to four for a repeated move. */
#define SGX_VEC_OPS 4

/*
 * Returns the number of operations, which share the predicate, or 0 for other
 * instruction classes and for vector forms not modelled.
 */
unsigned sgx_vec_decode(uint64_t insn, SgxVecInsn vec[SGX_VEC_OPS], Error **errp);

/*
 * SMLSI, the MOE control word that sets each operand's step between the
 * iterations of a repeat. Returns whether insn is a MOE control instruction;
 * errp is set for the forms not modelled. offsets are source 1's, and swizzle
 * tells whether they differ from the default 0, 1, 2, 3.
 */
bool sgx_moe_decode(uint64_t insn, uint8_t offsets[SGX_VEC_OPS], bool *swizzle, Error **errp);
unsigned sgx_vec_decode_moe(uint64_t insn, const uint8_t *offsets,
                            SgxVecInsn vec[SGX_VEC_OPS], Error **errp);

typedef struct SgxVecRegisters {
    uint32_t *bank[4];      /* temporary, output, primary and secondary words */
    unsigned words[4];
    uint32_t *internal;     /* 16 float lanes, i0.x first */
} SgxVecRegisters;

/*
 * Runs count decoded operations, reading every source lane of each before
 * writing any destination; the caller tests the predicate.
 */
bool sgx_vec_execute(const SgxVecInsn *vec, unsigned count, SgxVecRegisters *regs,
                     Error **errp);

/*
 * Decoded operations with each lane a source reads and each lane written resolved to a
 * register word or a constant, for sgx_vec_run(): the same reads, arithmetic and writes as
 * sgx_vec_execute() without deciding them again for every instance.
 */
typedef struct SgxVecLane {
    uint8_t kind;           /* SGX_VEC_LANE_* */
    uint8_t base;           /* 0-3 a bank, 4 the internal lanes */
    uint8_t shift;          /* of the byte or half in the word */
    uint8_t modifier;       /* a read's SGX_VEC_ABS and SGX_VEC_NEGATE; a write's norm8 */
    uint16_t word;
    float value;            /* SGX_VEC_LANE_CONSTANT: with its modifiers applied */
} SgxVecLane;

typedef struct SgxVecPlan {
    unsigned count;
    struct {
        uint8_t op, mask, dot_lanes, zero, sign;
        uint8_t source[4];      /* SGX_VEC_MOV */
        bool crcomb_and;
        SgxVecLane src[3][4];   /* the lanes vec_compute reads: source, lane */
        SgxVecLane dest[4];
    } op[SGX_VEC_OPS];
} SgxVecPlan;

/*
 * Resolves count decoded operations for banks of words[] words; false when a lane read
 * or written would fail in sgx_vec_execute(). The caller tests the predicate.
 */
bool sgx_vec_plan(const SgxVecInsn *vec, unsigned count, const unsigned words[4],
                  SgxVecPlan *plan);
/* sgx_vec_execute() of a plan: regs are the four banks and the 16 internal lanes. */
void sgx_vec_run(const SgxVecPlan *plan, uint32_t *const regs[5]);
/*
 * sgx_vec_run() of four instances at once. Their registers are word-major, instance k's word
 * n of bank b at regs[b][n * 4 + k], regs[3] unused: the secondary words, sa, are shared and
 * only read, which the caller checks with sgx_vec_plan_writes_sa(). Only the instances in
 * mask take the writes.
 */
void sgx_vec_run4(const SgxVecPlan *plan, uint32_t *const regs[5], const uint32_t *sa,
                  unsigned mask);
bool sgx_vec_plan_writes_sa(const SgxVecPlan *plan);

/* IEEE binary16 to and from float: nearest, ties to even; NaN becomes 0x7e00. */
float sgx_half_to_float(uint16_t half);
uint16_t sgx_float_to_half(float value);
/* The same of four values at once, as sgx_vec_run4() converts them. */
void sgx_half_to_float4(const uint16_t half[4], float value[4]);
void sgx_float_to_half4(const float value[4], uint16_t half[4]);
/* A half float as an unsigned 10-bit float, rounded to nearest even; negatives are 0. */
uint32_t sgx_f10_from_half(uint16_t h);

/*
 * A decoded SMP: the result goes to the temporary or PA
 * words at an undoubled destination number; the coordinate, state and LOD sources
 * count doubled units. fconv: 2 F16, 3 F32.
 */
typedef struct SgxSmpInsn {
    uint8_t dest_bank;          /* SGX_VEC_TEMP or SGX_VEC_PRIMARY */
    uint8_t dest;               /* first result word */
    bool f32;                   /* FCONV F32: four result words, otherwise two F16 words */
    uint8_t lod_mode;
    uint8_t drc;                /* the dependent read counter a WDF waits on */
    bool cube;                  /* CDIM UVS: three coordinates, a cube map direction */
    SgxVecOperand coord, state, lod;
} SgxSmpInsn;

bool sgx_smp_decode(uint64_t insn, SgxSmpInsn *smp, Error **errp);

/*
 * A vector TEST on the float ALU (ALUSEL 0): the
 * tested channel of VADD, VSUB, VMIN, VMAX or VMUL of its sources, its zero and sign
 * tests combined into *condition for predicate *predicate. EPRED is the caller's.
 */
bool sgx_vec_test(uint64_t insn, const SgxVecRegisters *regs, unsigned *predicate,
                  bool *condition, Error **errp);

/*
 * A vector TESTMASK on the float ALU with the NUMMASK type: 1.0 or 0.0 to the destination's x
 * as the test of its x lane holds. EPRED is the caller's.
 */
bool sgx_vec_testmask(uint64_t insn, SgxVecRegisters *regs, Error **errp);

/* One lane of a decoded vector operand, as sgx_vec_execute() reads it. */
bool sgx_vec_read(const SgxVecOperand *op, unsigned lane, const SgxVecRegisters *regs,
                  float *value, Error **errp);

#endif
