/*
 * PlayStation Vita ("psp2") machine: host execution of native SGX USSE tasks.
 *
 * No GXP metadata or shader-name matching: operations and operands are decoded
 * one instruction at a time and anything unsupported fails closed.
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "psp2-sgx-shader.h"
#include "psp2-sgx-pvrtc.h"

/*
 * MAD forms multiply and then add. Never contract them into a fused
 * multiply-add, whose rounding would depend on the host's FMA support.
 */
#ifdef __clang__
#pragma STDC FP_CONTRACT OFF
#else
#pragma GCC optimize("fp-contract=off")
#endif

#define USSE_PHAS   UINT64_C(0xfa44070000000000)    /* final phase, no successor */
#define USSE_NOP    UINT64_C(0xf800094000000000)
#define USSE_EMIT   UINT64_C(0xfb275000a0200000)    /* EMITVTX */
#define USSE_END    (UINT64_C(1) << 50)
#define USSE_NOP_END UINT64_C(0xf804014000000000)   /* libgxm's NOP.end */

/*
 * An immediate PHAS, whose USE1 half carries IMM (bit 18, always set
 * here), END (19), MODE (13), RATE (11..12), WAITCOND (8..10) and TCOUNT (0..7) in fours,
 * and whose USE0 half is the successor phase's absolute instruction index. In the whole
 * 64-bit instruction those sit at 50, 51, 45, 43..44, 40..42 and 32..39.
 */
static inline bool usse_phas_imm(uint64_t insn)
{
    return ((insn >> 32) & ~UINT64_C(0x83fff)) == UINT64_C(0xfa440000);
}

enum { CH_X, CH_Y, CH_Z, CH_W, CH_ZERO, CH_ONE, CH_TWO, CH_HALF };

static const char *const usse_channel[] = {
    "x", "y", "z", "w", "0.0", "1.0", "2.0", "0.5",
};
static const float usse_constant[] = {
    [CH_ZERO] = 0.0f, [CH_ONE] = 1.0f, [CH_TWO] = 2.0f, [CH_HALF] = 0.5f,
};

static const uint8_t usse_vec34_swizzle[16][4] = {
    { CH_X, CH_X, CH_X, CH_X }, { CH_Y, CH_Y, CH_Y, CH_Y },
    { CH_Z, CH_Z, CH_Z, CH_Z }, { CH_W, CH_W, CH_W, CH_W },
    { CH_X, CH_Y, CH_Z, CH_W }, { CH_Y, CH_Z, CH_W, CH_W },
    { CH_X, CH_Y, CH_Z, CH_Z }, { CH_X, CH_X, CH_Y, CH_Z },
    { CH_X, CH_Y, CH_X, CH_Y }, { CH_X, CH_Y, CH_W, CH_Z },
    { CH_Z, CH_X, CH_Y, CH_W }, { CH_Z, CH_W, CH_Z, CH_W },
    { CH_Y, CH_Z, CH_X, CH_Z }, { CH_X, CH_X, CH_Y, CH_Y },
    { CH_X, CH_Z, CH_W, CH_W }, { CH_X, CH_Y, CH_Z, CH_ONE },
};

/* Defined with the vector instructions below. */
static bool vec_constant_value(const SgxVecOperand *op, unsigned channel, float *value,
                               Error **errp);

/* A decoded texture sample; see smp_decode(). */
typedef SgxSmpInsn SmpInsn;

static bool smp_decode(uint64_t insn, SmpInsn *smp, Error **errp);
static void smp_quirks(const uint64_t *code, unsigned index, const SmpInsn *smp);

/*
 * Encodings whose hardware result is not known run as the model
 * always ran them, but say so under -d guest_errors, once per program and rule.
 * A program is its words up to the instruction: fragment tasks compile per draw,
 * and the same code reaches here from every draw that uses it.
 */
enum { USSE_QUIRK_SMP_ALIGN, USSE_QUIRK_SMP_DRC, USSE_QUIRK_KILLS };

G_LOCK_DEFINE_STATIC(usse_quirk_lock);

static void G_GNUC_PRINTF(4, 5) usse_quirk(const uint64_t *code, unsigned index,
                                           unsigned rule, const char *fmt, ...)
{
    static GHashTable *seen;
    uint64_t key = UINT64_C(0xcbf29ce484222325) ^ rule;
    g_autofree char *message = NULL;
    va_list ap;
    bool fresh;

    for (unsigned n = 0; n <= index; n++) {
        key = (key ^ code[n]) * UINT64_C(0x100000001b3);
    }
    G_LOCK(usse_quirk_lock);
    if (!seen || g_hash_table_size(seen) >= 4096) {
        g_clear_pointer(&seen, g_hash_table_unref);
        seen = g_hash_table_new_full(g_int64_hash, g_int64_equal, g_free, NULL);
    }
    fresh = g_hash_table_add(seen, g_memdup2(&key, sizeof(key)));
    G_UNLOCK(usse_quirk_lock);
    if (!fresh) {
        return;
    }
    va_start(ap, fmt);
    message = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    qemu_log_mask(LOG_GUEST_ERROR, "psp2.sgx: USSE +0x%x %016" PRIx64 ": %s\n",
                  index * 8, code[index], message);
}

/*
 * SPIR-V
 *
 * Fragment tasks are straight-line, so register words are SSA values while the
 * program is decoded: no function variables are needed.
 */
enum {
    SPV_OP_UNDEF = 1,
    SPV_OP_EXT_INST_IMPORT = 11,
    SPV_OP_EXT_INST = 12,
    SPV_OP_ENTRY_POINT = 15,
    SPV_OP_EXECUTION_MODE = 16,
    SPV_OP_CAPABILITY = 17,
    SPV_OP_TYPE_VOID = 19,
    SPV_OP_TYPE_INT = 21,
    SPV_OP_TYPE_FLOAT = 22,
    SPV_OP_TYPE_VECTOR = 23,
    SPV_OP_TYPE_IMAGE = 25,
    SPV_OP_TYPE_SAMPLED_IMAGE = 27,
    SPV_OP_TYPE_ARRAY = 28,
    SPV_OP_TYPE_STRUCT = 30,
    SPV_OP_TYPE_POINTER = 32,
    SPV_OP_TYPE_FUNCTION = 33,
    SPV_OP_CONSTANT = 43,
    SPV_OP_CONSTANT_COMPOSITE = 44,
    SPV_OP_MEMORY_MODEL = 14,
    SPV_OP_FUNCTION = 54,
    SPV_OP_FUNCTION_END = 56,
    SPV_OP_VARIABLE = 59,
    SPV_OP_LOAD = 61,
    SPV_OP_STORE = 62,
    SPV_OP_ACCESS_CHAIN = 65,
    SPV_OP_DECORATE = 71,
    SPV_OP_MEMBER_DECORATE = 72,
    SPV_OP_VECTOR_SHUFFLE = 79,
    SPV_OP_COMPOSITE_CONSTRUCT = 80,
    SPV_OP_COMPOSITE_EXTRACT = 81,
    SPV_OP_COMPOSITE_INSERT = 82,
    SPV_OP_IMAGE_SAMPLE_IMPLICIT_LOD = 87,
    SPV_OP_IMAGE_FETCH = 95,
    SPV_OP_IMAGE_READ = 98,
    SPV_OP_IMAGE = 100,
    SPV_OP_CONVERT_F_TO_S = 110,
    SPV_OP_BITCAST = 124,
    SPV_OP_FNEGATE = 127,
    SPV_OP_FADD = 129,
    SPV_OP_FSUB = 131,
    SPV_OP_FMUL = 133,
    SPV_OP_FDIV = 136,
    /* Compute modules need integer, logical and control-flow operations too. */
    SPV_OP_TYPE_BOOL = 20,
    SPV_OP_TYPE_RUNTIME_ARRAY = 29,
    SPV_OP_CONSTANT_TRUE = 41,
    SPV_OP_CONSTANT_FALSE = 42,
    SPV_OP_CONVERT_F_TO_U = 109,
    SPV_OP_CONVERT_S_TO_F = 111,
    SPV_OP_CONVERT_U_TO_F = 112,
    SPV_OP_IADD = 128,
    SPV_OP_ISUB = 130,
    SPV_OP_IMUL = 132,
    SPV_OP_UMOD = 137,
    SPV_OP_LOGICAL_OR = 166,
    SPV_OP_LOGICAL_AND = 167,
    SPV_OP_LOGICAL_NOT = 168,
    SPV_OP_SELECT = 169,
    SPV_OP_IEQUAL = 170,
    SPV_OP_INOT_EQUAL = 171,
    SPV_OP_UGREATER_THAN_EQUAL = 174,
    SPV_OP_ULESS_THAN = 176,
    SPV_OP_FORD_EQUAL = 180,
    SPV_OP_FORD_LESS_THAN = 184,
    SPV_OP_FORD_LESS_THAN_EQUAL = 188,
    SPV_OP_FORD_GREATER_THAN_EQUAL = 190,
    SPV_OP_SHIFT_RIGHT_LOGICAL = 194,
    SPV_OP_SHIFT_RIGHT_ARITHMETIC = 195,
    SPV_OP_SHIFT_LEFT_LOGICAL = 196,
    SPV_OP_BITWISE_AND = 199,
    SPV_OP_BIT_FIELD_INSERT = 201,
    SPV_OP_SELECTION_MERGE = 247,
    SPV_OP_LABEL = 248,
    SPV_OP_BRANCH = 249,
    SPV_OP_BRANCH_CONDITIONAL = 250,
    SPV_OP_KILL = 252,
    SPV_OP_RETURN = 253,
};

enum {
    SPV_DECORATION_BLOCK = 2,
    SPV_DECORATION_BUFFER_BLOCK = 3,    /* a storage buffer, as SPIR-V 1.0 declares one */
    SPV_DECORATION_ARRAY_STRIDE = 6,
    SPV_DECORATION_BUILT_IN = 11,
    SPV_DECORATION_NO_PERSPECTIVE = 13,
    SPV_DECORATION_LOCATION = 30,
    SPV_DECORATION_BINDING = 33,
    SPV_DECORATION_DESCRIPTOR_SET = 34,
    SPV_DECORATION_INPUT_ATTACHMENT_INDEX = 43,
    SPV_DECORATION_OFFSET = 35,
    SPV_BUILT_IN_POSITION = 0,
    SPV_BUILT_IN_FRAG_COORD = 15,
    SPV_BUILT_IN_FRONT_FACING = 17,
    SPV_IMAGE_OPERAND_LOD = 2,
    SPV_STORAGE_UNIFORM_CONSTANT = 0,
    SPV_STORAGE_INPUT = 1,
    SPV_STORAGE_UNIFORM = 2,
    SPV_STORAGE_OUTPUT = 3,
    SPV_STORAGE_PRIVATE = 6,
    SPV_STORAGE_FUNCTION = 7,
    SPV_STORAGE_STORAGE_BUFFER = 12,
    SPV_DECORATION_NON_WRITABLE = 24,
    SPV_BUILT_IN_GLOBAL_INVOCATION_ID = 28,
    SPV_MODEL_VERTEX = 0,
    SPV_MODEL_FRAGMENT = 4,
    SPV_MODEL_GLCOMPUTE = 5,
    SPV_MODE_ORIGIN_UPPER_LEFT = 7,
    SPV_MODE_LOCAL_SIZE = 17,
    SPV_CAPABILITY_SHADER = 1,
    SPV_CAPABILITY_INPUT_ATTACHMENT = 40,
    SPV_DIM_2D = 1,
    SPV_DIM_CUBE = 3,
    SPV_DIM_SUBPASS_DATA = 6,
    GLSL_ROUND = 1,
    GLSL_FABS = 4,
    GLSL_FLOOR = 8,
    GLSL_EXP2 = 29,
    GLSL_LOG2 = 30,
    GLSL_INVERSE_SQRT = 32,
    GLSL_FMIN = 37,
    GLSL_FMAX = 40,
    GLSL_FCLAMP = 43,
    GLSL_PACK_UNORM4X8 = 55,
    GLSL_PACK_HALF2X16 = 58,
    GLSL_UNPACK_HALF2X16 = 62,
    GLSL_UNPACK_UNORM4X8 = 64,
};

/* Sections in the order of the module's logical layout. */
enum { SPV_PREAMBLE, SPV_ANNOTATIONS, SPV_GLOBALS, SPV_CODE, SPV_SECTIONS };

/* Entry point interface variables: the vertex stage has up to 11 inputs and 21 outputs. */
#define SPV_INTERFACE_MAX 48

typedef struct SpvConstant {
    uint32_t type, value, id;
} SpvConstant;

typedef struct SpvModule {
    GArray *section[SPV_SECTIONS];
    GArray *constants;
    uint32_t interface[SPV_INTERFACE_MAX];
    unsigned interfaces;
    uint32_t bound, glsl, main;
    uint32_t type_void, type_function, type_int, type_uint, type_float;
    uint32_t type_vec2, type_vec3, type_vec4, undef_uint, undef_float;
} SpvModule;

#define SPV_WORDS(...) ((const uint32_t[]){ __VA_ARGS__ })
#define SPV_COUNT(...) (sizeof(SPV_WORDS(__VA_ARGS__)) / sizeof(uint32_t))
#define SPV_EMIT(m, section, opcode, ...) \
    spv_emit((m), (section), (opcode), SPV_WORDS(__VA_ARGS__), SPV_COUNT(__VA_ARGS__))
#define SPV_OP(m, opcode, type, ...) \
    spv_op((m), (opcode), (type), SPV_WORDS(__VA_ARGS__), SPV_COUNT(__VA_ARGS__))

static uint32_t spv_id(SpvModule *m)
{
    return m->bound++;
}

static void spv_emit(SpvModule *m, unsigned section, uint32_t opcode,
                     const uint32_t *operand, unsigned count)
{
    uint32_t head = (count + 1) << 16 | opcode;

    g_array_append_val(m->section[section], head);
    g_array_append_vals(m->section[section], operand, count);
}

/* A function-body instruction with a result. */
static uint32_t spv_op(SpvModule *m, uint32_t opcode, uint32_t type,
                       const uint32_t *operand, unsigned count)
{
    uint32_t head[3] = { (count + 3) << 16 | opcode, type, spv_id(m) };

    g_array_append_vals(m->section[SPV_CODE], head, 3);
    g_array_append_vals(m->section[SPV_CODE], operand, count);
    return head[2];
}

static void spv_init(SpvModule *m)
{
    *m = (SpvModule){ .bound = 1 };
    for (unsigned i = 0; i < SPV_SECTIONS; i++) {
        m->section[i] = g_array_new(FALSE, FALSE, sizeof(uint32_t));
    }
    m->constants = g_array_new(FALSE, FALSE, sizeof(SpvConstant));
    m->glsl = spv_id(m);
    m->main = spv_id(m);
    m->type_void = spv_id(m);
    m->type_function = spv_id(m);
    m->type_int = spv_id(m);
    m->type_uint = spv_id(m);
    m->type_float = spv_id(m);
    m->type_vec2 = spv_id(m);
    m->type_vec3 = spv_id(m);
    m->type_vec4 = spv_id(m);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_VOID, m->type_void);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_FUNCTION, m->type_function, m->type_void);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_INT, m->type_int, 32, 1);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_INT, m->type_uint, 32, 0);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_FLOAT, m->type_float, 32);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_VECTOR, m->type_vec2, m->type_float, 2);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_VECTOR, m->type_vec3, m->type_float, 3);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_VECTOR, m->type_vec4, m->type_float, 4);
    SPV_EMIT(m, SPV_CODE, SPV_OP_FUNCTION, m->type_void, m->main, 0, m->type_function);
    SPV_EMIT(m, SPV_CODE, SPV_OP_LABEL, spv_id(m));
}

static void spv_free(SpvModule *m)
{
    for (unsigned i = 0; i < SPV_SECTIONS; i++) {
        g_array_unref(m->section[i]);
    }
    g_array_unref(m->constants);
}

static GArray *spv_finish(SpvModule *m, uint32_t model)
{
    /* "GLSL.std.450" and "main", NUL-terminated, in little-endian words. */
    static const uint32_t glsl_name[] = { 0x4c534c47, 0x6474732e, 0x3035342e, 0 };
    uint32_t entry[4 + SPV_INTERFACE_MAX] = { model, m->main, 0x6e69616d, 0 };
    GArray *module = g_array_new(FALSE, FALSE, sizeof(uint32_t));
    uint32_t header[5];

    spv_emit(m, SPV_CODE, SPV_OP_RETURN, NULL, 0);
    spv_emit(m, SPV_CODE, SPV_OP_FUNCTION_END, NULL, 0);
    SPV_EMIT(m, SPV_PREAMBLE, SPV_OP_CAPABILITY, SPV_CAPABILITY_SHADER);
    spv_emit(m, SPV_PREAMBLE, SPV_OP_EXT_INST_IMPORT,
             SPV_WORDS(m->glsl, glsl_name[0], glsl_name[1], glsl_name[2], glsl_name[3]), 5);
    memcpy(entry + 4, m->interface, m->interfaces * sizeof(uint32_t));
    /* Logical addressing, GLSL450 memory model: required before the entry point. */
    SPV_EMIT(m, SPV_PREAMBLE, SPV_OP_MEMORY_MODEL, 0, 1);
    spv_emit(m, SPV_PREAMBLE, SPV_OP_ENTRY_POINT, entry, 4 + m->interfaces);
    if (model == SPV_MODEL_FRAGMENT) {
        SPV_EMIT(m, SPV_PREAMBLE, SPV_OP_EXECUTION_MODE, m->main, SPV_MODE_ORIGIN_UPPER_LEFT);
    } else if (model == SPV_MODEL_GLCOMPUTE) {
        SPV_EMIT(m, SPV_PREAMBLE, SPV_OP_EXECUTION_MODE, m->main, SPV_MODE_LOCAL_SIZE,
                 SGX_VERTEX_LOCAL_SIZE, 1, 1);
    }
    header[0] = 0x07230203;
    header[1] = 0x00010000;
    header[2] = 0;
    header[3] = m->bound;
    header[4] = 0;
    g_array_append_vals(module, header, 5);
    for (unsigned i = 0; i < SPV_SECTIONS; i++) {
        g_array_append_vals(module, m->section[i]->data, m->section[i]->len);
    }
    spv_free(m);
    return module;
}

static uint32_t spv_constant(SpvModule *m, uint32_t type, uint32_t value)
{
    SpvConstant constant = { type, value, 0 };

    for (guint i = 0; i < m->constants->len; i++) {
        const SpvConstant *known = &g_array_index(m->constants, SpvConstant, i);

        if (known->type == type && known->value == value) {
            return known->id;
        }
    }
    constant.id = spv_id(m);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_CONSTANT, type, constant.id, value);
    g_array_append_val(m->constants, constant);
    return constant.id;
}

static uint32_t spv_float(SpvModule *m, float value)
{
    uint32_t bits;

    memcpy(&bits, &value, sizeof(bits));
    return spv_constant(m, m->type_float, bits);
}

static uint32_t spv_undef(SpvModule *m, uint32_t type, uint32_t *id)
{
    if (!*id) {
        *id = spv_id(m);
        SPV_EMIT(m, SPV_GLOBALS, SPV_OP_UNDEF, type, *id);
    }
    return *id;
}

static uint32_t spv_undef_uint(SpvModule *m)
{
    return spv_undef(m, m->type_uint, &m->undef_uint);
}

static uint32_t spv_undef_float(SpvModule *m)
{
    return spv_undef(m, m->type_float, &m->undef_float);
}

static uint32_t spv_variable(SpvModule *m, uint32_t storage, uint32_t type)
{
    uint32_t pointer = spv_id(m), variable = spv_id(m);

    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_POINTER, pointer, storage, type);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_VARIABLE, pointer, variable, storage);
    if (storage == SPV_STORAGE_INPUT || storage == SPV_STORAGE_OUTPUT) {
        assert(m->interfaces < SPV_INTERFACE_MAX);
        m->interface[m->interfaces++] = variable;
    }
    return variable;
}

static uint32_t spv_located(SpvModule *m, uint32_t storage, uint32_t type,
                            uint32_t location)
{
    uint32_t variable = spv_variable(m, storage, type);

    SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, variable, SPV_DECORATION_LOCATION, location);
    return variable;
}

GArray *sgx_vertex_passthrough(unsigned sets)
{
    SpvModule m;
    uint32_t position, output;

    assert(sets <= SGX_VERTEX_SETS);
    spv_init(&m);
    position = spv_located(&m, SPV_STORAGE_INPUT, m.type_vec4, 0);
    output = spv_variable(&m, SPV_STORAGE_OUTPUT, m.type_vec4);
    SPV_EMIT(&m, SPV_ANNOTATIONS, SPV_OP_DECORATE, output, SPV_DECORATION_BUILT_IN,
             SPV_BUILT_IN_POSITION);
    SPV_EMIT(&m, SPV_CODE, SPV_OP_STORE, output,
             SPV_OP(&m, SPV_OP_LOAD, m.type_vec4, position));
    for (unsigned n = 0; n < sets; n++) {
        uint32_t input = spv_located(&m, SPV_STORAGE_INPUT, m.type_vec4, n + 1);
        uint32_t value = SPV_OP(&m, SPV_OP_LOAD, m.type_vec4, input);

        output = spv_located(&m, SPV_STORAGE_OUTPUT, m.type_vec4, n * 2);
        SPV_EMIT(&m, SPV_CODE, SPV_OP_STORE, output, value);
        output = spv_located(&m, SPV_STORAGE_OUTPUT, m.type_vec4, n * 2 + 1);
        SPV_EMIT(&m, SPV_ANNOTATIONS, SPV_OP_DECORATE, output, SPV_DECORATION_NO_PERSPECTIVE);
        SPV_EMIT(&m, SPV_CODE, SPV_OP_STORE, output, value);
    }
    return spv_finish(&m, SPV_MODEL_VERTEX);
}

GArray *sgx_fragment_background(void)
{
    SpvModule m;
    uint32_t image, sampled, ivec2, texture, coord, output, value, texel;

    spv_init(&m);
    image = spv_id(&m);
    sampled = spv_id(&m);
    ivec2 = spv_id(&m);
    SPV_EMIT(&m, SPV_GLOBALS, SPV_OP_TYPE_IMAGE, image, m.type_float, SPV_DIM_2D, 0, 0, 0, 1, 0);
    SPV_EMIT(&m, SPV_GLOBALS, SPV_OP_TYPE_SAMPLED_IMAGE, sampled, image);
    SPV_EMIT(&m, SPV_GLOBALS, SPV_OP_TYPE_VECTOR, ivec2, m.type_int, 2);
    texture = spv_variable(&m, SPV_STORAGE_UNIFORM_CONSTANT, sampled);
    SPV_EMIT(&m, SPV_ANNOTATIONS, SPV_OP_DECORATE, texture, SPV_DECORATION_DESCRIPTOR_SET, 0);
    SPV_EMIT(&m, SPV_ANNOTATIONS, SPV_OP_DECORATE, texture, SPV_DECORATION_BINDING, 1);
    coord = spv_variable(&m, SPV_STORAGE_INPUT, m.type_vec4);
    SPV_EMIT(&m, SPV_ANNOTATIONS, SPV_OP_DECORATE, coord, SPV_DECORATION_BUILT_IN,
             SPV_BUILT_IN_FRAG_COORD);
    output = spv_located(&m, SPV_STORAGE_OUTPUT, m.type_vec4, 0);
    value = SPV_OP(&m, SPV_OP_LOAD, m.type_vec4, coord);
    value = SPV_OP(&m, SPV_OP_VECTOR_SHUFFLE, m.type_vec2, value, value, 0, 1);
    value = SPV_OP(&m, SPV_OP_CONVERT_F_TO_S, ivec2, value);
    texel = SPV_OP(&m, SPV_OP_LOAD, sampled, texture);
    texel = SPV_OP(&m, SPV_OP_IMAGE, image, texel);
    texel = SPV_OP(&m, SPV_OP_IMAGE_FETCH, m.type_vec4, texel, value, SPV_IMAGE_OPERAND_LOD,
                   spv_constant(&m, m.type_int, 0));
    SPV_EMIT(&m, SPV_CODE, SPV_OP_STORE, output, texel);
    return spv_finish(&m, SPV_MODEL_FRAGMENT);
}

/*
 * Fragment tasks
 *
 * Supports straight-line F16 SA colour moves, texture sampling and
 * multiplication, U8 packing and the SOP2 and SOPWM blends, which are lowered
 * to fixed-function Vulkan blending with the same factors: the patched
 * program's final blend, and the fx8 SOP2s a program composites its own layers
 * over the target with, whose chain becomes one premultiplied source-over.
 * Other vector
 * instructions are lowered lane by lane from sgx_vec_decode(), with word copies,
 * dependent texture reads and an F16 output. This is not a generic USSE
 * compiler: branches, predicates and other instruction classes fail. A register
 * word read before any write is undefined in the shell forms. In the vector path
 * only temporaries are, as the unified store is not cleared. Undefined lanes can
 * reach the stored colour, where they become OpUndef; as a texture coordinate or
 * a blend input they fail.
 */
/* A zero test and a sign test combined, as vec_condition() evaluates them. */
/* vec_half_saturate(): a finite value clamps to the largest half; others pass. */
static uint32_t spv_half_saturate(SpvModule *m, uint32_t type_bool, uint32_t value)
{
    const uint32_t finite =
        SPV_OP(m, SPV_OP_FORD_LESS_THAN, type_bool,
               SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl, GLSL_FABS, value),
               spv_float(m, INFINITY));

    return SPV_OP(m, SPV_OP_SELECT, m->type_float, finite,
                  SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl, GLSL_FCLAMP, value,
                         spv_float(m, -65504.0f), spv_float(m, 65504.0f)),
                  value);
}

static uint32_t spv_condition(SpvModule *m, uint32_t type_bool, uint32_t true_id,
                              unsigned zero, unsigned sign, bool crcomb_and, uint32_t value)
{
    uint32_t zero_pass = 0, sign_pass = 0;

    if (zero) {
        zero_pass = SPV_OP(m, SPV_OP_FORD_EQUAL, type_bool, value, spv_float(m, 0.0f));
        if (zero == 2) {
            zero_pass = SPV_OP(m, SPV_OP_LOGICAL_NOT, type_bool, zero_pass);
        }
    }
    if (sign) {
        const uint32_t negative =
            SPV_OP(m, SPV_OP_INOT_EQUAL, type_bool,
                   SPV_OP(m, SPV_OP_SHIFT_RIGHT_LOGICAL, m->type_uint,
                          SPV_OP(m, SPV_OP_BITCAST, m->type_uint, value), spv_constant(m, m->type_uint, 31)),
                   spv_constant(m, m->type_uint, 0));

        sign_pass = sign == 1 ? negative :
                    SPV_OP(m, SPV_OP_LOGICAL_NOT, type_bool, negative);
    }
    /* An absent test passes, so it decides an OR and drops out of an AND. */
    if (!zero_pass && !sign_pass) {
        return true_id;
    }
    if (!zero_pass || !sign_pass) {
        if (!crcomb_and) {
            return true_id;
        }
        return zero_pass ? zero_pass : sign_pass;
    }
    return SPV_OP(m, crcomb_and ? SPV_OP_LOGICAL_AND : SPV_OP_LOGICAL_OR, type_bool,
                  zero_pass, sign_pass);
}

typedef struct FragmentState {
    SpvModule m;
    uint32_t pa[SGX_USSE_REGISTERS], r[SGX_USSE_REGISTERS], o[SGX_USSE_REGISTERS];
    bool initialized[SGX_USSE_REGISTERS], r_initialized[SGX_USSE_REGISTERS];
    bool o_initialized[SGX_USSE_REGISTERS];
    bool dest_wanted;       /* a read of o0 or o1 found them unwritten */
    /*
     * F16 halves (bit 0 low, bit 1 high) with no defined value in a word that is
     * not initialized; a write computed them from an unwritten FPINTERNAL lane or
     * temporary word.
     */
    uint8_t pa_undefined[SGX_USSE_REGISTERS], r_undefined[SGX_USSE_REGISTERS];
    uint8_t o_undefined[SGX_USSE_REGISTERS];
    bool packed[SGX_USSE_REGISTERS], packed_output[SGX_USSE_REGISTERS];
    bool packed_temp[SGX_USSE_REGISTERS];   /* U8 pack destinations among the temporaries */
    uint8_t o_packed_undefined[SGX_USSE_REGISTERS];     /* U8 pack lanes, bit 0 = x */
    /*
     * The colour an fx8 SOP2 chain has composited over the target, by bank
     * (SGX_VEC_TEMP, SGX_VEC_OUTPUT or SGX_VEC_PRIMARY) and word: a vec4 already
     * scaled by its own coverage, which the target's colour joins with one minus
     * its alpha lane. Zero where a word holds no such colour.
     */
    uint32_t over[SGX_VEC_SECONDARY][SGX_USSE_REGISTERS];
    uint32_t fpi[16];           /* FPINTERNAL lanes as float values, 0 while undefined */
    bool fpi_lost[16];          /* written before a WDF, which the hardware does not keep */
    uint32_t secondary[SGX_FRAGMENT_SECONDARY_WORDS];
    uint32_t half_unpack_word[64], half_unpack_value[64];
    uint32_t sa_block, sa_word, texture[SGX_FRAGMENT_TEXTURES], texture_type, unit[2];
    uint32_t cube_type;         /* the sampled cube image type, made on first use */
    bool output_one;            /* an F32 target: o0 is the only output word */
    uint16_t texture_cube;      /* bindings less one declared as cube maps */
    uint32_t varying[SGX_VERTEX_SETS][2];   /* perspective-correct, then linear */
    uint32_t predicate[4];      /* p0..p3 as SPIR-V bools, 0 while unwritten */
    uint32_t type_bool, true_id;
    uint32_t front_facing;      /* the gl_FrontFacing input, made on first use */
    uint32_t frag_coord;        /* the FragCoord input, loaded on first use */
} FragmentState;

static void frag_bool(FragmentState *f)
{
    SpvModule *m = &f->m;

    if (!f->type_bool) {
        f->type_bool = spv_id(m);
        SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_BOOL, f->type_bool);
        f->true_id = spv_id(m);
        SPV_EMIT(m, SPV_GLOBALS, SPV_OP_CONSTANT_TRUE, f->type_bool, f->true_id);
    }
}

static uint32_t frag_word(FragmentState *f, const uint32_t *bank, unsigned index)
{
    return bank[index] ? bank[index] : spv_undef_uint(&f->m);
}

static uint32_t frag_pack_half(FragmentState *f, uint32_t pair)
{
    return SPV_OP(&f->m, SPV_OP_EXT_INST, f->m.type_uint, f->m.glsl, GLSL_PACK_HALF2X16, pair);
}

static uint32_t frag_unpack_half(FragmentState *f, uint32_t word)
{
    unsigned slot = word % ARRAY_SIZE(f->half_unpack_word);

    if (!f->half_unpack_value[slot] || f->half_unpack_word[slot] != word) {
        f->half_unpack_word[slot] = word;
        f->half_unpack_value[slot] =
            SPV_OP(&f->m, SPV_OP_EXT_INST, f->m.type_vec2, f->m.glsl,
                   GLSL_UNPACK_HALF2X16, word);
    }
    return f->half_unpack_value[slot];
}

static uint32_t frag_lane(FragmentState *f, uint32_t vector, unsigned lane)
{
    return SPV_OP(&f->m, SPV_OP_COMPOSITE_EXTRACT, f->m.type_float, vector, lane);
}

/* xy (first = 0) or zw (first = 2) of a vec4. */
static uint32_t frag_pair(FragmentState *f, uint32_t vector, unsigned first)
{
    return SPV_OP(&f->m, SPV_OP_VECTOR_SHUFFLE, f->m.type_vec2, vector, vector, first, first + 1);
}

static uint32_t frag_float(FragmentState *f, uint32_t word)
{
    return SPV_OP(&f->m, SPV_OP_BITCAST, f->m.type_float, word);
}

static uint32_t frag_bits(FragmentState *f, uint32_t value)
{
    return SPV_OP(&f->m, SPV_OP_BITCAST, f->m.type_uint, value);
}

/* Constant vec4 of 0.0 or 1.0, the clamp bounds of normalized packing. */
static uint32_t frag_unit(FragmentState *f, bool one)
{
    if (!f->unit[one]) {
        uint32_t lane = spv_float(&f->m, one ? 1.0f : 0.0f);

        f->unit[one] = spv_id(&f->m);
        SPV_EMIT(&f->m, SPV_GLOBALS, SPV_OP_CONSTANT_COMPOSITE, f->m.type_vec4, f->unit[one],
                 lane, lane, lane, lane);
    }
    return f->unit[one];
}

/*
 * An SA word from the uniform block at set 0, binding 0. std140 aligns array
 * elements to 16 bytes, so the block holds the words as uvec4 elements.
 */
static uint32_t frag_secondary(FragmentState *f, unsigned word)
{
    SpvModule *m = &f->m;

    if (!f->sa_block) {
        uint32_t uvec4 = spv_id(m), array = spv_id(m), block = spv_id(m);

        SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_VECTOR, uvec4, m->type_uint, 4);
        SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_ARRAY, array, uvec4,
                 spv_constant(m, m->type_uint, SGX_FRAGMENT_SECONDARY_WORDS / 4));
        SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_STRUCT, block, array);
        SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, array, SPV_DECORATION_ARRAY_STRIDE, 16);
        SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, block, SPV_DECORATION_BLOCK);
        SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_MEMBER_DECORATE, block, 0, SPV_DECORATION_OFFSET, 0);
        f->sa_block = spv_variable(m, SPV_STORAGE_UNIFORM, block);
        SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, f->sa_block,
                 SPV_DECORATION_DESCRIPTOR_SET, 0);
        SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, f->sa_block, SPV_DECORATION_BINDING, 0);
        f->sa_word = spv_id(m);
        SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_POINTER, f->sa_word, SPV_STORAGE_UNIFORM,
                 m->type_uint);
    }
    if (!f->secondary[word]) {
        uint32_t pointer = SPV_OP(m, SPV_OP_ACCESS_CHAIN, f->sa_word, f->sa_block,
                                  spv_constant(m, m->type_int, 0),
                                  spv_constant(m, m->type_int, word / 4),
                                  spv_constant(m, m->type_int, word % 4));

        f->secondary[word] = SPV_OP(m, SPV_OP_LOAD, m->type_uint, pointer);
    }
    return f->secondary[word];
}

/*
 * Texture coordinate set n as a vec4: perspective-correct at input location 2n,
 * linear in screen space at 2n + 1.
 */
static uint32_t frag_varying(FragmentState *f, unsigned set, bool linear)
{
    if (!f->varying[set][linear]) {
        uint32_t input = spv_located(&f->m, SPV_STORAGE_INPUT, f->m.type_vec4,
                                     set * 2 + linear);

        if (linear) {
            SPV_EMIT(&f->m, SPV_ANNOTATIONS, SPV_OP_DECORATE, input,
                     SPV_DECORATION_NO_PERSPECTIVE);
        }
        f->varying[set][linear] = SPV_OP(&f->m, SPV_OP_LOAD, f->m.type_vec4, input);
    }
    return f->varying[set][linear];
}

/* The pixel's FragCoord, which USEISSUE_POSITION issues (psp2-sgx-raster.c). */
static uint32_t frag_coord(FragmentState *f)
{
    if (!f->frag_coord) {
        uint32_t input = spv_variable(&f->m, SPV_STORAGE_INPUT, f->m.type_vec4);

        SPV_EMIT(&f->m, SPV_ANNOTATIONS, SPV_OP_DECORATE, input, SPV_DECORATION_BUILT_IN,
                 SPV_BUILT_IN_FRAG_COORD);
        f->frag_coord = SPV_OP(&f->m, SPV_OP_LOAD, f->m.type_vec4, input);
    }
    return f->frag_coord;
}

/*
 * Samples texture binding + 1 at a vec2 coordinate, or with cube at a vec3 direction
 * from a cube map. A binding keeps the type its first sample declares it with.
 */
static uint32_t frag_sample(FragmentState *f, unsigned binding, uint32_t coordinate,
                            bool cube)
{
    SpvModule *m = &f->m;
    uint32_t *type = cube ? &f->cube_type : &f->texture_type;
    uint32_t sampler;

    if (!*type) {
        uint32_t image = spv_id(m);

        *type = spv_id(m);
        SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_IMAGE, image, m->type_float,
                 cube ? SPV_DIM_CUBE : SPV_DIM_2D, 0, 0, 0, 1, 0);
        SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_SAMPLED_IMAGE, *type, image);
    }
    if (!f->texture[binding]) {
        f->texture[binding] = spv_variable(m, SPV_STORAGE_UNIFORM_CONSTANT, *type);
        SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, f->texture[binding],
                 SPV_DECORATION_DESCRIPTOR_SET, 0);
        SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, f->texture[binding],
                 SPV_DECORATION_BINDING, binding + 1);
        f->texture_cube |= cube << binding;
    }
    sampler = SPV_OP(m, SPV_OP_LOAD, *type, f->texture[binding]);
    return SPV_OP(m, SPV_OP_IMAGE_SAMPLE_IMPLICIT_LOD, m->type_vec4, sampler, coordinate);
}

/* The SSA words and written flags of the temporary, output or primary bank. */
static uint32_t *frag_bank(FragmentState *f, unsigned bank, bool **written, uint8_t **undefined)
{
    switch (bank) {
    case SGX_VEC_TEMP:
        *written = f->r_initialized;
        *undefined = f->r_undefined;
        return f->r;
    case SGX_VEC_OUTPUT:
        *written = f->o_initialized;
        *undefined = f->o_undefined;
        return f->o;
    default:
        *written = f->initialized;
        *undefined = f->pa_undefined;
        return f->pa;
    }
}

/* Stores a word whose undefined F16 halves leave it uninitialized. */
static void frag_store(FragmentState *f, unsigned bank, unsigned word, uint32_t bits,
                       uint8_t undefined)
{
    bool *written;
    uint8_t *halves;
    uint32_t *words = frag_bank(f, bank, &written, &halves);

    words[word] = bits;
    written[word] = !undefined;
    halves[word] = undefined;
    if (bank < SGX_VEC_SECONDARY) {
        f->over[bank][word] = 0;
    }
    if (bank == SGX_VEC_PRIMARY) {
        f->packed[word] = false;
    } else if (bank == SGX_VEC_OUTPUT) {
        f->packed_output[word] = false;
    } else if (bank == SGX_VEC_TEMP) {
        f->packed_temp[word] = false;
    }
}

/*
 * Loads a word a vector write or the interface defined, with its undefined halves.
 * The unified store is not cleared, so a temporary nothing wrote is wholly
 * undefined; primary and output words nothing wrote fail.
 */
static bool frag_load(FragmentState *f, unsigned bank, unsigned word, uint32_t *bits,
                      uint8_t *undefined, Error **errp)
{
    const uint32_t *words;
    uint8_t *halves;
    bool *written;

    *undefined = 0;
    if (bank == SGX_VEC_SECONDARY) {
        if (word >= SGX_FRAGMENT_SECONDARY_WORDS) {
            error_setg(errp, "SA word %u is beyond the uniform block", word);
            return false;
        }
        *bits = frag_secondary(f, word);
        return true;
    }
    words = frag_bank(f, bank, &written, &halves);
    if (word < SGX_USSE_REGISTERS && bank == SGX_VEC_TEMP && !written[word] && !halves[word]) {
        *bits = spv_undef_uint(&f->m);
        *undefined = 3;
        return true;
    }
    if (word >= SGX_USSE_REGISTERS || (!written[word] && !halves[word])) {
        f->dest_wanted |= bank == SGX_VEC_OUTPUT && word < 2;
        error_setg(errp, "read of unwritten word %u in bank %u", word, bank);
        return false;
    }
    *bits = words[word];
    *undefined = written[word] ? 0 : halves[word];
    return true;
}

/*
 * The halves of a stored F16 word as float lanes, low half first. A half with no
 * defined value reads as 0.0 and sets its bit in the result.
 */
static uint8_t frag_halves(FragmentState *f, uint32_t bits, bool written, uint8_t halves,
                           uint32_t *lane)
{
    const uint8_t undefined = written ? 0 : halves;
    const uint32_t pair = undefined == 3 ? 0 : frag_unpack_half(f, bits);

    for (unsigned k = 0; k < 2; k++) {
        lane[k] = (undefined & (1u << k)) ? spv_float(&f->m, 0) : frag_lane(f, pair, k);
    }
    return undefined;
}

/*
 * The stored colour, with OpUndef in the lanes (bit 0 = x) that have no defined
 * value. They become OpUndef only here, so no arithmetic or packing combines
 * them with defined lanes.
 */
static uint32_t frag_color(FragmentState *f, uint32_t color, uint8_t undefined)
{
    for (unsigned lane = 0; lane < 4; lane++) {
        if (undefined & (1u << lane)) {
            color = SPV_OP(&f->m, SPV_OP_COMPOSITE_INSERT, f->m.type_vec4,
                           spv_undef_float(&f->m), color, lane);
        }
    }
    return color;
}

/* A word a U8 pack wrote with all four bytes defined, as raw bits. */
static bool frag_packed_word(FragmentState *f, unsigned bank, unsigned word, uint32_t *bits)
{
    if (word >= SGX_USSE_REGISTERS) {
        return false;
    }
    switch (bank) {
    case SGX_VEC_PRIMARY:
        *bits = f->pa[word];
        return f->packed[word];
    case SGX_VEC_TEMP:
        *bits = f->r[word];
        return f->packed_temp[word];
    case SGX_VEC_OUTPUT:
        *bits = f->o[word];
        return f->packed_output[word] && !f->o_packed_undefined[word];
    default:
        return false;
    }
}

/*
 * A source lane as a float value, as vec_read() evaluates it, or 0 when the lane
 * has no defined value: an unwritten FPINTERNAL lane or temporary word, or a value
 * computed from one.
 */
static bool frag_vec_read(FragmentState *f, const SgxVecOperand *op, unsigned lane,
                          uint32_t *value, Error **errp)
{
    SpvModule *m = &f->m;
    const unsigned channel = op->lane[lane];
    uint32_t bits;
    uint8_t undefined;
    float constant;

    if ((op->u8 || op->integer) && channel < CH_ZERO) {
        /*
         * A VPCK's byte or signed source, as vec_run_read() converts it: a byte over 255,
         * or unscaled its integer, or a signed byte or half. A program that blends by
         * hand unpacks the destination's bytes from o0 this way.
         */
        const unsigned word = op->number + (op->u8 ? 0 : channel / 2);
        const unsigned shift = op->u8 ? channel * 8 : channel & 1 ? 16 : 0;
        const unsigned half = shift / 16;

        if (op->bank == SGX_VEC_INTERNAL || op->bank == SGX_VEC_CONSTANT) {
            error_setg(errp, "integer unpack from bank %u", op->bank);
            return false;
        }
        if (!frag_load(f, op->bank, word, &bits, &undefined, errp)) {
            return false;
        }
        if (undefined & (1u << half)) {
            *value = 0;
            return true;
        }
        if (op->integer) {
            const unsigned width = op->integer == SGX_VEC_INTEGER_S8 ? 8 : 16;

            *value = SPV_OP(m, SPV_OP_CONVERT_S_TO_F, m->type_float,
                            SPV_OP(m, SPV_OP_SHIFT_RIGHT_ARITHMETIC, m->type_int,
                                   SPV_OP(m, SPV_OP_BITCAST, m->type_int,
                                          SPV_OP(m, SPV_OP_SHIFT_LEFT_LOGICAL, m->type_uint,
                                                 bits, spv_constant(m, m->type_uint,
                                                                    32 - width - shift))),
                                   spv_constant(m, m->type_uint, 32 - width)));
        } else {
            const uint32_t byte =
                SPV_OP(m, SPV_OP_CONVERT_U_TO_F, m->type_float,
                       SPV_OP(m, SPV_OP_BITWISE_AND, m->type_uint,
                              SPV_OP(m, SPV_OP_SHIFT_RIGHT_LOGICAL, m->type_uint, bits,
                                     spv_constant(m, m->type_uint, shift)),
                              spv_constant(m, m->type_uint, 0xff)));

            *value = op->u8_unscaled ? byte :
                     SPV_OP(m, SPV_OP_FDIV, m->type_float, byte, spv_float(m, 255.0f));
        }
    } else if (channel >= CH_ZERO) {
        *value = spv_float(m, usse_constant[channel]);
    } else if (op->bank == SGX_VEC_INTERNAL) {
        if (f->fpi_lost[op->number * 4 + channel]) {
            error_setg(errp, "i%u.%c read after a WDF, across which the hardware keeps no "
                       "FPINTERNAL register", op->number, "xyzw"[channel]);
            return false;
        }
        *value = f->fpi[op->number * 4 + channel];
    } else if (op->bank == SGX_VEC_CONSTANT) {
        if (!vec_constant_value(op, channel, &constant, errp)) {
            return false;
        }
        *value = spv_float(m, constant);
    } else if (!op->f16 && frag_packed_word(f, op->bank, op->number + channel, &bits)) {
        /*
         * An F32 read of a word a U8 pack wrote takes its bits: a game's
         * fragment programs end with vmov.f32 of packed colour and normal
         * words into the outputs of a 64-bit target.
         */
        *value = frag_float(f, bits);
    } else if (!frag_load(f, op->bank, op->number + (op->f16 ? channel / 2 : channel),
                          &bits, &undefined, errp)) {
        return false;
    } else if (op->f16 ? undefined & (1u << (channel & 1)) : undefined) {
        *value = 0;
    } else {
        *value = op->f16 ? frag_lane(f, frag_unpack_half(f, bits), channel & 1) :
                           frag_float(f, bits);
    }
    if (!*value) {
        return true;
    }
    if (op->modifier & SGX_VEC_ABS) {
        *value = SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl, GLSL_FABS, *value);
    }
    if (op->modifier & SGX_VEC_NEGATE) {
        *value = SPV_OP(m, SPV_OP_FNEGATE, m->type_float, *value);
    }
    return true;
}

/* Writes the destination lanes from results computed before any of them. */
/*
 * A VPCK.scl into normalised bytes: each written lane replaces its byte of the
 * destination word, as vec_norm8_byte() computes it. Undefined values are
 * tracked per half word: a half is defined once both its bytes are.
 */
static bool frag_vec_write_norm8(FragmentState *f, const SgxVecInsn *vec,
                                 const uint32_t *result, Error **errp)
{
    SpvModule *m = &f->m;
    const SgxVecOperand *dest = &vec->dest;
    const unsigned word = dest->number;
    const bool u8 = dest->norm8 == SGX_VEC_NORM8_U8 || dest->norm8 == SGX_VEC_NORM8_U8_INT;
    const bool integer = dest->norm8 == SGX_VEC_NORM8_U8_INT;
    uint8_t undefined = 3, *halves, next = 0;
    uint32_t bits, *words;
    bool *written;

    if (dest->bank != SGX_VEC_TEMP && dest->bank != SGX_VEC_OUTPUT &&
        dest->bank != SGX_VEC_PRIMARY) {
        error_setg(errp, "8-bit pack to bank %u", dest->bank);
        return false;
    }
    if (word >= SGX_USSE_REGISTERS) {
        error_setg(errp, "8-bit pack beyond unified-store word %u", word);
        return false;
    }
    words = frag_bank(f, dest->bank, &written, &halves);
    if (written[word] || halves[word]) {
        bits = words[word];
        undefined = written[word] ? 0 : halves[word];
    } else {
        bits = spv_constant(m, m->type_uint, 0);
    }
    for (unsigned lane = 0; lane < 4; lane++) {
        uint32_t value, byte;

        if (!(vec->mask & (1u << lane)) || !result[lane]) {
            continue;
        }
        value = SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl, GLSL_FCLAMP, result[lane],
                       spv_float(m, u8 ? 0.0f : -1.0f), spv_float(m, integer ? 255.0f : 1.0f));
        if (dest->norm8 == SGX_VEC_NORM8_O8) {
            value = SPV_OP(m, SPV_OP_FADD, m->type_float, value, spv_float(m, 1.0f));
        }
        if (!integer) {
            value = SPV_OP(m, SPV_OP_FMUL, m->type_float, value,
                           spv_float(m, u8 ? 255.0f :
                                        dest->norm8 == SGX_VEC_NORM8_S8 ? 127.0f : 127.5f));
        }
        value = SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl, GLSL_ROUND, value);
        byte = SPV_OP(m, SPV_OP_BITCAST, m->type_uint,
                      SPV_OP(m, SPV_OP_CONVERT_F_TO_S, m->type_int, value));
        bits = SPV_OP(m, SPV_OP_BIT_FIELD_INSERT, m->type_uint, bits, byte,
                      spv_constant(m, m->type_uint, lane * 8),
                      spv_constant(m, m->type_uint, 8));
    }
    for (unsigned half = 0; half < 2; half++) {
        const unsigned lanes = vec->mask >> (half * 2) & 3;
        bool bad = false;

        for (unsigned k = 0; k < 2; k++) {
            bad |= (lanes & (1u << k)) && !result[half * 2 + k];
        }
        if (bad || (lanes != 3 && (undefined & (1u << half)))) {
            next |= 1u << half;
        }
    }
    frag_store(f, dest->bank, word, bits, next);
    /*
     * The word now holds bytes, as after the other U8 pack form: a SOP2 or the end
     * reads it packed, and an F16 read of a primary or temporary takes the undefined
     * path instead of reading bytes as halves.
     */
    if (dest->bank == SGX_VEC_OUTPUT) {
        f->packed_output[word] = true;
        f->o_packed_undefined[word] = (next & 1 ? 3 : 0) | (next & 2 ? 12 : 0);
    } else if (!next && dest->bank == SGX_VEC_PRIMARY) {
        f->packed[word] = true;
        f->initialized[word] = false;
    } else if (!next) {
        f->packed_temp[word] = true;
        f->r_initialized[word] = false;
    }
    return true;
}

static bool frag_vec_write(FragmentState *f, const SgxVecInsn *vec, const uint32_t *result,
                           Error **errp)
{
    SpvModule *m = &f->m;
    const SgxVecOperand *dest = &vec->dest;

    if (dest->norm8) {
        return frag_vec_write_norm8(f, vec, result, errp);
    }
    if (dest->s16) {
        error_setg(errp, "S16 pack not modelled on the host");
        return false;
    }
    if (dest->f16 && dest->half_saturate) {
        frag_bool(f);
    }

    for (unsigned lane = 0; lane < 4; lane++) {
        const unsigned word = dest->number + (dest->f16 ? lane / 2 : lane);
        const unsigned pair = lane & ~1u;
        uint32_t half[2], bits, *words;
        uint8_t undefined = 0, *halves;
        bool *written;

        if (!(vec->mask & (1u << lane))) {
            continue;
        }
        if (dest->bank == SGX_VEC_INTERNAL) {
            f->fpi[dest->number * 4 + lane] = result[lane];
            f->fpi_lost[dest->number * 4 + lane] = false;
            continue;
        }
        if (dest->bank != SGX_VEC_TEMP && dest->bank != SGX_VEC_OUTPUT &&
            dest->bank != SGX_VEC_PRIMARY) {
            error_setg(errp, "vector write to bank %u", dest->bank);
            return false;
        }
        if (word >= SGX_USSE_REGISTERS) {
            error_setg(errp, "vector write beyond unified-store word %u", word);
            return false;
        }
        if (!dest->f16) {
            frag_store(f, dest->bank, word,
                       result[lane] ? frag_bits(f, result[lane]) : spv_undef_uint(m),
                       result[lane] ? 0 : 3);
            continue;
        }
        if (lane != pair && (vec->mask & (1u << pair))) {
            continue;       /* written with the low half of its word */
        }
        /*
         * A half the instruction does not write keeps its previous value, which
         * is undefined in a word nothing wrote; keeping it is not a read.
         */
        words = frag_bank(f, dest->bank, &written, &halves);
        for (unsigned k = 0; k < 2; k++) {
            if (vec->mask & (1u << (pair + k))) {
                half[k] = result[pair + k] && dest->half_saturate ?
                          spv_half_saturate(m, f->type_bool, result[pair + k]) :
                          result[pair + k];
            } else if (written[word] || (halves[word] && !(halves[word] & (1u << k)))) {
                half[k] = frag_lane(f, frag_unpack_half(f, words[word]), k);
            } else {
                half[k] = 0;
            }
            if (!half[k]) {
                half[k] = spv_float(m, 0);
                undefined |= 1u << k;
            }
        }
        bits = SPV_OP(m, SPV_OP_COMPOSITE_CONSTRUCT, m->type_vec2, half[0], half[1]);
        frag_store(f, dest->bank, word, frag_pack_half(f, bits), undefined);
    }
    return true;
}

/*
 * A predicated operation's lanes keep the destination's previous value where the
 * predicate fails. An undefined side leaves the other: an unwritten destination
 * may hold anything, so the new value serves for it.
 */
static bool frag_vec_predicate(FragmentState *f, const SgxVecInsn *vec, uint32_t *result,
                               Error **errp)
{
    SpvModule *m = &f->m;
    SgxVecOperand old = vec->dest;
    uint32_t pass = f->predicate[vec->predicate];

    old.modifier = 0;
    for (unsigned lane = 0; lane < 4; lane++) {
        old.lane[lane] = lane;
    }
    if (vec->negate_predicate) {
        pass = SPV_OP(m, SPV_OP_LOGICAL_NOT, f->type_bool, pass);
    }
    for (unsigned lane = 0; lane < 4; lane++) {
        uint32_t previous;

        if (!(vec->mask & (1u << lane))) {
            continue;
        }
        if (!frag_vec_read(f, &old, lane, &previous, errp)) {
            return false;
        }
        if (!result[lane]) {
            result[lane] = previous;
        } else if (previous) {
            result[lane] = SPV_OP(m, SPV_OP_SELECT, m->type_float, pass, result[lane], previous);
        }
    }
    return true;
}

/* The written lanes of a decoded vector operation, as sgx_vec_execute() computes them. */
static bool frag_vec_compute(FragmentState *f, const SgxVecInsn *vec, uint32_t *result,
                             Error **errp)
{
    SpvModule *m = &f->m;

    if (vec->predicate >= 0 && (vec->predicate > 3 || !f->predicate[vec->predicate])) {
        error_setg(errp, "vector instruction predicated on unwritten p%d", vec->predicate);
        return false;
    }
    if (vec->predicate >= 0 && vec->dest.norm8) {
        error_setg(errp, "predicated normalised-byte write not modelled");
        return false;
    }
    if (!vec->mask) {
        /* A zero word is such a VECMAD; compiled programs write something. */
        error_setg(errp, "vector instruction writes no lane");
        return false;
    }
    if (vec->op == SGX_VEC_MOVC) {
        error_setg(errp, "conditional vector move in a fragment program not modelled");
        return false;
    }
    for (unsigned lane = 0; lane < 4; lane++) {
        uint32_t a, b, c = 0;

        if (!(vec->mask & (1u << lane))) {
            continue;
        }
        /* A lane computed from an undefined value stays undefined (0). */
        switch (vec->op) {
        case SGX_VEC_MOV:
            if (!frag_vec_read(f, &vec->src[vec->source[lane]], lane, &result[lane], errp)) {
                return false;
            }
            break;
        case SGX_VEC_DOT:
            for (unsigned k = 0; k < vec->dot_lanes; k++) {
                if (!frag_vec_read(f, &vec->src[0], k, &a, errp) ||
                    !frag_vec_read(f, &vec->src[1], k, &b, errp)) {
                    return false;
                }
                if (!a || !b || (k && !result[lane])) {
                    result[lane] = 0;
                    continue;
                }
                a = SPV_OP(m, SPV_OP_FMUL, m->type_float, a, b);
                result[lane] = k ? SPV_OP(m, SPV_OP_FADD, m->type_float, result[lane], a) : a;
            }
            break;
        case SGX_VEC_RSQ:
        case SGX_VEC_RCP:
        case SGX_VEC_LOG:
        case SGX_VEC_EXP:
            if (!frag_vec_read(f, &vec->src[0], lane, &a, errp)) {
                return false;
            }
            if (!a) {
                result[lane] = 0;
            } else if (vec->op == SGX_VEC_RCP) {
                result[lane] = SPV_OP(m, SPV_OP_FDIV, m->type_float, spv_float(m, 1.0f), a);
            } else {
                result[lane] = SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl,
                                      vec->op == SGX_VEC_RSQ ? GLSL_INVERSE_SQRT :
                                      vec->op == SGX_VEC_LOG ? GLSL_LOG2 : GLSL_EXP2, a);
            }
            break;
        default:
            if (!frag_vec_read(f, &vec->src[0], lane, &a, errp) ||
                !frag_vec_read(f, &vec->src[1], lane, &b, errp) ||
                (vec->op == SGX_VEC_MAD && !frag_vec_read(f, &vec->src[2], lane, &c, errp))) {
                return false;
            }
            if (!a || !b || (vec->op == SGX_VEC_MAD && !c)) {
                result[lane] = 0;
            } else if (vec->op == SGX_VEC_MAD || vec->op == SGX_VEC_MUL) {
                a = SPV_OP(m, SPV_OP_FMUL, m->type_float, a, b);
                result[lane] = vec->op == SGX_VEC_MUL ? a :
                               SPV_OP(m, SPV_OP_FADD, m->type_float, a, c);
            } else if (vec->op == SGX_VEC_ADD) {
                result[lane] = SPV_OP(m, SPV_OP_FADD, m->type_float, a, b);
            } else if (vec->op == SGX_VEC_MIN || vec->op == SGX_VEC_MAX) {
                result[lane] = SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl,
                                      vec->op == SGX_VEC_MIN ? GLSL_FMIN : GLSL_FMAX, a, b);
            } else {
                b = SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl, GLSL_FLOOR, b);
                result[lane] = SPV_OP(m, SPV_OP_FSUB, m->type_float, a, b);
            }
            break;
        }
    }
    return vec->predicate < 0 || frag_vec_predicate(f, vec, result, errp);
}

/* Decoded vector operations on SSA values: every operation reads before any writes. */
static bool frag_vector(FragmentState *f, const SgxVecInsn *vec, unsigned count,
                        Error **errp)
{
    uint32_t result[SGX_VEC_OPS][4] = { { 0 } };

    for (unsigned n = 0; n < count; n++) {
        if (!frag_vec_compute(f, &vec[n], result[n], errp)) {
            return false;
        }
    }
    for (unsigned n = 0; n < count; n++) {
        if (!frag_vec_write(f, &vec[n], result[n], errp)) {
            return false;
        }
    }
    return true;
}

typedef struct UsseWordCopy {
    uint8_t dest_bank, dest, source_bank, source;
    bool end;               /* END: the program ends after the copy */
    bool immediate;         /* LIMM: `value` is the word, no source register */
    uint32_t value;
    uint8_t count;          /* the repeat: words dest.. from source.. (an immediate's once) */
} UsseWordCopy;

/*
 * VBW OR with a zero immediate, the compiler's word copy in pixel and vertex
 * programs, in the field layout of the interpreter's sgx_vbw(): no predicate,
 * rotation or inversion, 32-bit, standard banks. It may carry END: a game's
 * 32x32 F32 pass ends with 50a50009a0000000, or.end o0, pa0, #0. A repeat
 * with the increment mode copies consecutive words, as sgx_vbw() repeats it:
 * a vertex program can copy two words so: 50a11009a1000100, or o8 = pa2, #0 x2.
 */
static bool usse_word_copy(uint64_t insn, UsseWordCopy *copy)
{
    static const uint8_t dest_banks[3] = { SGX_VEC_TEMP, SGX_VEC_OUTPUT, SGX_VEC_PRIMARY };
    static const uint8_t source_banks[4] = {
        SGX_VEC_TEMP, SGX_VEC_OUTPUT, SGX_VEC_PRIMARY, SGX_VEC_SECONDARY,
    };
    const uint32_t hi = insn >> 32, lo = insn;

    if ((insn >> 59) != 0x0a || (hi & 0xc) != 0x8 || ((hi >> 24) & 7) ||
        ((hi >> 16) & 11) != 1 || (hi & 0xff0) || ((hi & 0xf000) && !((hi >> 21) & 1)) ||
        (hi & 3) == 3 || ((lo >> 28) & 3) != 2 || (lo & 0x1fc07f)) {
        return false;
    }
    copy->dest_bank = dest_banks[hi & 3];
    copy->dest = (lo >> 21) & 127;
    copy->source_bank = source_banks[lo >> 30];
    copy->source = (lo >> 7) & 127;
    copy->end = (hi >> 18) & 1;
    copy->immediate = false;
    copy->count = ((hi >> 12) & 15) + 1;
    if (copy->count > 1 &&
        ((copy->dest_bank == SGX_VEC_TEMP && copy->dest + copy->count > 124) ||
         (copy->source_bank == SGX_VEC_TEMP && copy->source + copy->count > 124))) {
        return false;   /* a repeat into the FPINTERNAL aliases */
    }
    /*
     * The top four temporary numbers alias FPINTERNAL i0..i3, and a copy moves
     * lane x: InitialSetup's 50c10008efc03880 is Sony's "or.u32 i2.x, sa113.x, 0x0".
     */
    if (copy->dest_bank == SGX_VEC_TEMP && copy->dest >= 124) {
        copy->dest_bank = SGX_VEC_INTERNAL;
        copy->dest -= 124;
    }
    if (copy->source_bank == SGX_VEC_TEMP && copy->source >= 124) {
        copy->source_bank = SGX_VEC_INTERNAL;
        copy->source -= 124;
    }
    return true;
}

/*
 * LIMM, a 32-bit immediate into a register: unpredicated, into a standard bank but the
 * indexed one, the word scattered over both halves as the interpreter's sgx_exec() gathers
 * it. A vertex program can set its texture coordinates' constant lanes with it:
 * fc20f18100400000, limm o2 = 0x3f000000.
 */
static bool usse_limm(uint64_t insn, UsseWordCopy *copy)
{
    static const uint8_t dest_banks[3] = { SGX_VEC_TEMP, SGX_VEC_OUTPUT, SGX_VEC_PRIMARY };
    const uint32_t hi = insn >> 32, lo = insn;

    if ((insn >> 59) != 0x1f || ((hi >> 20) & 3) != 2 || ((hi >> 24) & 7) != 4 ||
        ((hi >> 9) & 7) || ((hi >> 19) & 1) || (hi & 3) == 3) {
        return false;
    }
    copy->dest_bank = dest_banks[hi & 3];
    copy->dest = (lo >> 21) & 127;
    copy->source_bank = copy->source = 0;
    copy->end = (hi >> 18) & 1;
    copy->immediate = true;
    copy->count = 1;
    copy->value = ((((hi & 0x1f0) << 3) | (hi & 0xfffff000)) << 14) | (lo & 0x1fffff);
    if (copy->dest_bank == SGX_VEC_TEMP && copy->dest >= 124) {
        copy->dest_bank = SGX_VEC_INTERNAL;
        copy->dest -= 124;
    }
    return true;
}

typedef struct UssePack {
    uint8_t dest_bank, dest;        /* the packed word; its number counts words */
    uint8_t source_bank, source;    /* the first of the source's two F16 words */
    bool end;
} UssePack;

/*
 * VPCK U8 <- F16 with the scale flag, Sony's "pack.u8.f16.scl": the four half
 * floats of a register pair become the four bytes of one destination word, the
 * low byte from the lane the first component select names. libpaf's glow
 * program (the GXP at libpaf.elf offset 0x301660, which the initial setup's
 * date and time page draws) packs into temporaries with 40810a3c201d8000,
 * which psp2shaderperf lists as "pack.u8.f16.scl r0.xyzw, r0.xyzw"; the
 * patcher's output pack 40a40a3da01d8000 is the same conversion into o0.
 *
 * The fields:
 * USE1 bits 11..9 hold the source format (5, F16), 8..6 the destination format
 * (0, U8), 5..2 the destination mask and 1..0 its bank; USE0 bit 18 is the
 * scale flag, bits 27..21 the destination word, 13..8 the doubled source pair
 * and bits 1..0, 17..16, 15..14 and 20..19 the source component each
 * destination lane takes. The scale flag makes the integer side normalised,
 * and is the only combination the assembler accepts for a float and an integer
 * format (SCALE applies only when converting between integer and
 * floating point). Normalised U8 is also one of the
 * conversions the hardware runs over a whole vector, four channels with a
 * sparse swizzle, so the selects
 * name destination lanes directly. Unscaled U8 instead converts two channels
 * and replicates them into both halves of the destination, which no program
 * here needs.
 *
 * An F16 source leaves source 2 undecoded, so its bank, number and extension
 * bit carry whatever the assembler left there. USE1 bit 21 is ignored:
 * Sony's compiler sets it in the patcher's
 * packs and clears it in libpaf's.
 */
static bool usse_pack_decode(uint64_t insn, UssePack *pck)
{
    static const uint8_t dest_banks[3] = { SGX_VEC_TEMP, SGX_VEC_OUTPUT, SGX_VEC_PRIMARY };
    static const uint8_t source_banks[4] = {
        SGX_VEC_TEMP, SGX_VEC_OUTPUT, SGX_VEC_PRIMARY, SGX_VEC_SECONDARY,
    };
    const uint32_t hi = insn >> 32, lo = insn;

    /* PCKUNPCK, unpredicated, unrepeated, no destination or source 1 bank extension. */
    if ((insn >> 59) != 0x08 || ((hi >> 24) & 7) || (hi & 0x000a0000) || ((hi >> 12) & 15) ||
        ((hi >> 9) & 7) != 5 || ((hi >> 6) & 7) != 0 || ((hi >> 2) & 15) != 15 ||
        (hi & 3) == 3) {
        return false;
    }
    /* The scale flag, and the identity component selection x, y, z, w. */
    if (!(lo & (UINT32_C(1) << 18)) || (lo & 3) || ((lo >> 16) & 3) != 1 ||
        ((lo >> 14) & 3) != 2 || ((lo >> 19) & 3) != 3) {
        return false;
    }
    pck->dest_bank = dest_banks[hi & 3];
    pck->dest = (lo >> 21) & 127;
    pck->source_bank = source_banks[lo >> 30];
    pck->source = ((lo >> 8) & 63) * 2;
    pck->end = insn & USSE_END;
    return true;
}

/*
 * The factor a SOP2 selector names, once its complement bit is added: a
 * complement turns ZERO into ONE and source 1's alpha into one minus it, and
 * takes anything else out of the modelled range.
 */
enum { SOP2_ZERO, SOP2_ONE, SOP2_ALPHA, SOP2_ONE_MINUS_ALPHA, SOP2_OTHER };

typedef struct UsseSop2 {
    uint64_t insn;
    uint8_t dest_bank, dest;            /* every number counts words */
    uint8_t source_bank[2], source[2];  /* source 1, a layer's colour, then source 2 */
    uint8_t color[2], alpha[2];         /* the factor each source is scaled by */
    bool modifier;                      /* a complemented source 1 or a negated alpha */
    uint8_t color_op, alpha_op;         /* ADD, SUB, MIN, MAX */
    bool end;
} UsseSop2;

/*
 * SOP2, the integer unit's two-source blend.
 * One word holds both halves
 * of the operation: USE1 bits 8..6 and 5..3 select the factor the colour
 * channels scale source 1 and source 2 by, complemented by bits 24 and 15, and
 * bits 21..20 and 10..9 select the alpha factors, complemented by bits 11 and 2.
 * USE0 bits 19..18 and 17..16 hold the colour and alpha operations, bits 20, 15
 * and 14 complement a source or negate the alpha result, and the destination and
 * two sources are the usual undoubled 7-bit numbers. psp2shaderperf prints the
 * alpha half as a second "+add.fx8" line under the same entry number, not as a
 * second instruction word.
 *
 * Only the ZERO and SRC1ALPHA selectors are decoded, which with their complement
 * bits give the four factors 0, 1, source 1's alpha and one minus it. Everything
 * else (SRC1, SRC2, SRC2ALPHA, MINSRC1A1MSRC2A, the doubled and offset
 * selectors, a predicate, a repeat, a bank extension or a secondary-bank
 * destination) is left to the fixed-function blend path and its message. NOSCHED
 * and SKIPINV are ignored: neither changes a result.
 */
static bool usse_sop2_decode(uint64_t insn, UsseSop2 *sop)
{
    static const uint8_t color_select[8] = {
        SOP2_ZERO, SOP2_OTHER, SOP2_OTHER, SOP2_ALPHA,
        SOP2_OTHER, SOP2_OTHER, SOP2_OTHER, SOP2_OTHER,
    };
    static const uint8_t alpha_select[4] = { SOP2_ZERO, SOP2_ALPHA, SOP2_OTHER, SOP2_OTHER };
    static const uint8_t banks[4] = {
        SGX_VEC_TEMP, SGX_VEC_OUTPUT, SGX_VEC_PRIMARY, SGX_VEC_SECONDARY,
    };
    const uint32_t hi = insn >> 32, lo = insn;

    /* SOP2, unpredicated, unrepeated, no bank extension, unified-store destination. */
    if ((insn >> 59) != 16 || ((hi >> 25) & 3) || (hi & 0x000b7000) || (hi & 3) == 3) {
        return false;
    }
    sop->insn = insn;
    sop->dest_bank = banks[hi & 3];
    sop->dest = (lo >> 21) & 127;
    sop->source_bank[0] = banks[lo >> 30];
    sop->source[0] = (lo >> 7) & 127;
    sop->source_bank[1] = banks[(lo >> 28) & 3];
    sop->source[1] = lo & 127;
    sop->color[0] = color_select[(hi >> 6) & 7] + ((hi >> 24) & 1);
    sop->color[1] = color_select[(hi >> 3) & 7] + ((hi >> 15) & 1);
    sop->alpha[0] = alpha_select[(hi >> 20) & 3] + ((hi >> 11) & 1);
    sop->alpha[1] = alpha_select[(hi >> 9) & 3] + ((hi >> 2) & 1);
    sop->modifier = lo & 0x0010c000;
    sop->color_op = (lo >> 18) & 3;
    sop->alpha_op = (lo >> 16) & 3;
    sop->end = insn & USSE_END;
    return true;
}

/* One source's contribution: its lane, scaled by the factor its selector named. */
static uint32_t frag_sop2_term(FragmentState *f, uint8_t factor, const uint32_t *scale,
                               uint32_t color, unsigned lane)
{
    uint32_t value;

    if (factor == SOP2_ZERO) {
        return 0;
    }
    value = frag_lane(f, color, lane);
    return factor == SOP2_ONE ? value :
           SPV_OP(&f->m, SPV_OP_FMUL, f->m.type_float, value, scale[factor]);
}

/*
 * An fx8 SOP2 that composites a packed layer over the target's colour and
 * carries on, which libpaf's glow program (the GXP at libpaf.elf offset
 * 0x301660) blends its three layers with: 80808ade10200000 is Sony's
 *   "add.fx8 pa1.xyz, r0.www * r0.xyz, (1.0 - r0.www) * o0.xyz"
 *   "+add.fx8 pa1.---w, r0.---w, (1.0 - r0.---w) * o0.---w".
 * fx8 is the unit's unsigned 8-bit fixed-point format: each byte of a register
 * is a channel from 0 to 1, x in the low byte, exactly what the scaled VPCK
 * before it wrote, so a layer arrives as UnpackUnorm4x8 of its packed word.
 *
 * The target's own colour is never a value here. o0 holds it until the program
 * writes o0 (psp2shaderperf's User's Guide, "Output Registers": o0 and o1
 * "contain the current color value and can be considered as read/write"), and
 * the target's contribution is left to the blend state. So each register a chain
 * writes keeps only the part that does not depend on the target, premultiplied,
 * and the target follows it with the factor one minus that colour's alpha.
 *
 * That invariant holds for the two factor combinations accepted here, and for
 * the zero colour standing for an unwritten o0. With source 1's alpha a, the
 * target's factor t and the alpha half's factors g1 and g2, one step gives
 * alpha g1 * a + g2 * A over a chain whose alpha is A and factor 1 - A, so the
 * new factor t = g2 * (1 - A) equals one minus the new alpha only when t = g2
 * and g2 = 1 - g1 * a: either g1 = 1 and g2 = 1 - a (a layer over what is
 * already there) or g1 = 0 and g2 = 1 (an additive pass that keeps the alpha).
 * The colour factor for source 1 is free.
 *
 * Not modelled, and unreachable in this program: the hardware's saturation and
 * 8-bit rounding of each step, which cannot apply to a colour the target's part
 * has not been added to yet. A composite that never leaves 0..1 is exact, and
 * Vulkan clamps source, destination and factors for a fixed-point attachment
 * before it blends.
 */
static bool frag_sop2_over(FragmentState *f, const UsseSop2 *sop, bool output_f16,
                           uint32_t *output, SgxBlend *blend, Error **errp)
{
    SpvModule *m = &f->m;
    uint32_t scale[SOP2_OTHER] = { 0 }, lane[4], bits = 0, color, target, result;
    uint8_t undefined = 0, *halves;
    bool packed = false, *written;
    uint32_t *words;

    if (sop->modifier) {
        error_setg(errp, "fx8 SOP2 source complement or negated alpha not modelled");
        return false;
    }
    if (sop->color_op || sop->alpha_op) {
        error_setg(errp, "fx8 SOP2 SUB, MIN or MAX not modelled");
        return false;
    }
    if (sop->color[0] >= SOP2_OTHER || sop->color[1] >= SOP2_OTHER ||
        sop->alpha[0] >= SOP2_OTHER || sop->alpha[1] >= SOP2_OTHER) {
        error_setg(errp, "fx8 SOP2 factor selectors %08x not modelled",
                   (uint32_t)(sop->insn >> 32));
        return false;
    }
    /* The target keeps the same factor on every channel, and it is one minus the alpha. */
    if (sop->color[1] != sop->alpha[1] ||
        sop->alpha[1] != (sop->alpha[0] == SOP2_ONE ? SOP2_ONE_MINUS_ALPHA :
                          sop->alpha[0] == SOP2_ZERO ? SOP2_ONE : SOP2_OTHER)) {
        error_setg(errp, "fx8 SOP2 does not composite over the target");
        return false;
    }
    /* Source 1 is a layer the program packed; the target is never a layer. */
    if (sop->source_bank[0] == SGX_VEC_TEMP) {
        packed = f->packed_temp[sop->source[0]];
        bits = f->r[sop->source[0]];
    } else if (sop->source_bank[0] == SGX_VEC_PRIMARY) {
        packed = f->packed[sop->source[0]];
        bits = f->pa[sop->source[0]];
    } else if (sop->source_bank[0] == SGX_VEC_OUTPUT) {
        packed = f->packed_output[sop->source[0]];
        bits = f->o[sop->source[0]];
        undefined = f->o_packed_undefined[sop->source[0]];
    }
    if (!packed) {
        error_setg(errp, "fx8 SOP2 source 1 is not a packed colour");
        return false;
    }
    if (undefined) {
        error_setg(errp, "fx8 SOP2 blends undefined lanes");
        return false;
    }
    color = SPV_OP(m, SPV_OP_EXT_INST, m->type_vec4, m->glsl, GLSL_UNPACK_UNORM4X8, bits);
    /* Source 2 is an earlier step's colour, or the target's own in an unwritten o0. */
    target = sop->source_bank[1] < SGX_VEC_SECONDARY ?
             f->over[sop->source_bank[1]][sop->source[1]] : 0;
    if (!target) {
        if (sop->source_bank[1] != SGX_VEC_OUTPUT || sop->source[1] || f->o_initialized[0] ||
            f->o_undefined[0] || f->packed_output[0]) {
            error_setg(errp, "fx8 SOP2 source 2 is not a colour over the target");
            return false;
        }
        target = frag_unit(f, false);
    }
    scale[SOP2_ALPHA] = frag_lane(f, color, 3);
    scale[SOP2_ONE_MINUS_ALPHA] = SPV_OP(m, SPV_OP_FSUB, m->type_float, spv_float(m, 1.0f),
                                         scale[SOP2_ALPHA]);
    for (unsigned k = 0; k < 4; k++) {
        const uint8_t *factor = k == 3 ? sop->alpha : sop->color;
        uint32_t a = frag_sop2_term(f, factor[0], scale, color, k);
        uint32_t b = frag_sop2_term(f, factor[1], scale, target, k);

        lane[k] = a && b ? SPV_OP(m, SPV_OP_FADD, m->type_float, a, b) :
                  a ? a : b ? b : spv_float(m, 0);
    }
    result = SPV_OP(m, SPV_OP_COMPOSITE_CONSTRUCT, m->type_vec4, lane[0], lane[1], lane[2],
                    lane[3]);
    /*
     * The destination holds an fx8 colour, neither halves nor bytes, so the word
     * itself is left uninitialized: a later F16 read of it fails or reads
     * undefined, as a pack's destination does.
     */
    words = frag_bank(f, sop->dest_bank, &written, &halves);
    words[sop->dest] = 0;
    written[sop->dest] = false;
    halves[sop->dest] = 0;
    if (sop->dest_bank == SGX_VEC_PRIMARY) {
        f->packed[sop->dest] = false;
    } else if (sop->dest_bank == SGX_VEC_OUTPUT) {
        f->packed_output[sop->dest] = false;
        f->o_packed_undefined[sop->dest] = 0;
    } else {
        f->packed_temp[sop->dest] = false;
    }
    f->over[sop->dest_bank][sop->dest] = result;
    if (!sop->end) {
        return true;
    }
    if (sop->dest_bank != SGX_VEC_OUTPUT || sop->dest) {
        error_setg(errp, "end instruction does not write output zero");
        return false;
    }
    if (output_f16) {
        error_setg(errp, "U8 output into an F16 target");
        return false;
    }
    /*
     * The composited colour is the shader's, and the target joins it with one
     * minus its alpha: VkBlendFactor ONE and ONE_MINUS_SRC_ALPHA with
     * VK_BLEND_OP_ADD on both colour and alpha.
     */
    *output = result;
    *blend = (SgxBlend){
        .enable = true,
        .src_color = 1,
        .dst_color = 7,
        .src_alpha = 1,
        .dst_alpha = 7,
        .write_mask = 15,
    };
    return true;
}

/*
 * An fx8 SOP2 of two packed colours that leaves a packed colour, as when an interface
 * modulates its vertex colour with its texture's word: 80a00082a0000004 is
 * colour = src1 * src2 and alpha = src1.a * src2.a. The factors ZERO, SRC1, SRC2,
 * SRC1ALPHA and SRC2ALPHA, complemented or not, under ADD, as the interpreter's
 * sgx_sop_blend() computes them; the pack rounds each channel to a byte once, as the
 * hardware rounds each sum. False, and nothing written, for any other form or a source
 * that is not a packed colour (a composite over the target is frag_sop2_over's).
 */
static bool frag_sop2_packed(FragmentState *f, uint64_t insn)
{
    static const uint8_t banks[4] = {
        SGX_VEC_TEMP, SGX_VEC_OUTPUT, SGX_VEC_PRIMARY, SGX_VEC_SECONDARY,
    };
    SpvModule *m = &f->m;
    const uint32_t hi = insn >> 32, lo = insn;
    const unsigned select[4] = { (hi >> 6) & 7, (hi >> 3) & 7, (hi >> 20) & 3, (hi >> 9) & 3 };
    const bool complement[4] = { (hi >> 24) & 1, (hi >> 15) & 1, (hi >> 11) & 1, (hi >> 2) & 1 };
    const unsigned dest_bank = banks[hi & 3], dest = (lo >> 21) & 127;
    uint32_t bits[2], color[2], lane[4], word;

    if ((insn >> 59) != 16 || ((hi >> 25) & 3) || (hi & 0x000b7000) || (hi & 3) == 3 ||
        (lo & 0x001fc000) || (insn & USSE_END) || select[0] > 4 || select[1] > 4 ||
        select[2] > 2 || select[3] > 2 ||
        !frag_packed_word(f, banks[lo >> 30], (lo >> 7) & 127, &bits[0]) ||
        !frag_packed_word(f, banks[(lo >> 28) & 3], lo & 127, &bits[1])) {
        return false;
    }
    for (unsigned n = 0; n < 2; n++) {
        color[n] = SPV_OP(m, SPV_OP_EXT_INST, m->type_vec4, m->glsl, GLSL_UNPACK_UNORM4X8,
                          bits[n]);
    }
    for (unsigned k = 0; k < 4; k++) {
        uint32_t sum = 0;

        for (unsigned n = 0; n < 2; n++) {
            /* Colour: ZERO, SRC1, SRC2, SRC1ALPHA, SRC2ALPHA; alpha: ZERO, SRC1A, SRC2A. */
            const unsigned which = k == 3 ? 2 + n : n;
            const unsigned sel = k == 3 && select[which] ? select[which] + 2 : select[which];
            uint32_t factor = sel == 0 ? spv_float(m, 0.0f) :
                              frag_lane(f, color[(sel - 1) & 1], sel <= 2 ? k : 3);
            uint32_t term;

            if (complement[which]) {
                factor = SPV_OP(m, SPV_OP_FSUB, m->type_float, spv_float(m, 1.0f), factor);
            }
            term = SPV_OP(m, SPV_OP_FMUL, m->type_float, frag_lane(f, color[n], k), factor);
            sum = sum ? SPV_OP(m, SPV_OP_FADD, m->type_float, sum, term) : term;
        }
        lane[k] = sum;
    }
    word = SPV_OP(m, SPV_OP_COMPOSITE_CONSTRUCT, m->type_vec4, lane[0], lane[1], lane[2],
                  lane[3]);
    word = SPV_OP(m, SPV_OP_EXT_INST, m->type_vec4, m->glsl, GLSL_FCLAMP, word,
                  frag_unit(f, false), frag_unit(f, true));
    word = SPV_OP(m, SPV_OP_EXT_INST, m->type_uint, m->glsl, GLSL_PACK_UNORM4X8, word);
    /* A packed word, as a U8 pack leaves it (its halves uninitialized). */
    f->over[dest_bank][dest] = 0;
    if (dest_bank == SGX_VEC_OUTPUT) {
        f->o[dest] = word;
        f->packed_output[dest] = true;
        f->o_packed_undefined[dest] = 0;
    } else if (dest_bank == SGX_VEC_PRIMARY) {
        f->pa[dest] = word;
        f->packed[dest] = true;
        f->initialized[dest] = false;
        f->pa_undefined[dest] = 0;
    } else {
        f->r[dest] = word;
        f->packed_temp[dest] = true;
        f->r_initialized[dest] = false;
        f->r_undefined[dest] = 0;
    }
    return true;
}

typedef struct FragmentMove {
    uint64_t insn;
    uint8_t dest, source;       /* the destination is a temporary */
    bool source_pa;
} FragmentMove;

/* Scalar copies and F32 moves observed in shell programs. */
static const FragmentMove fragment_moves[] = {
    { 0x5001000820000300, 0, 6, false },
    { 0x50010008a0000000, 0, 0, true },
    { 0x3800050802000080, 1, 5, false },
    { 0x38000508020800c0, 5, 7, false },
    { 0x38000508020000c0, 1, 7, false },
    { 0x3800050882080000, 5, 1, true },
    { 0x38000508820c0000, 7, 1, true },
};

typedef struct FragmentHalfAdd {
    uint64_t insn;
    uint8_t dest;               /* PA word; its y lane is kept */
    bool pa[2];                 /* left, right: PA or temporary */
    uint8_t word[2], lane[2];
} FragmentHalfAdd;

/* VF16ADD forms observed in shell programs. */
static const FragmentHalfAdd fragment_half_adds[] = {
    { 0x10a43086006d9001, 2, { false, false }, { 1, 3 }, { 1, 1 } },
    { 0x1080308280401040, 2, { true, false }, { 2, 1 }, { 0, 1 } },
    { 0x1080308280001040, 0, { true, false }, { 2, 1 }, { 0, 1 } },
    { 0x1080308280401000, 2, { true, false }, { 0, 1 }, { 0, 1 } },
    { 0x10803082a0001040, 0, { true, true }, { 2, 1 }, { 0, 1 } },
    { 0x10803082a0001001, 0, { true, true }, { 0, 3 }, { 0, 1 } },
};

/*
 * The framebuffer blend that ends a patched fragment program: an SOP2 or SOPWM
 * of the colour packed into PA0 (source 1) and the target's colour in o0
 * (source 2), into o0: o0 holds the destination and PA0 the source, both in
 * 8888 format.
 *
 * Each source is scaled by the factor its selector names, complemented by its
 * modifier, and the operation adds the scaled sources or subtracts source 2's
 * from source 1's. GL's ONE is a complemented ZERO. SOP2 selects its alpha
 * factors apart; SOPWM's selectors
 * scale all four channels, which alpha-only writes need.
 * When the sources are swapped, source 1 is the target, so
 * each selector's source and destination factors trade places. ADSTMOD negates
 * the alpha result, which can turn a subtraction the
 * wrong way round into the other one. Doubled or offset selectors, SOPWM's
 * MINSRC1A1MSRC2A, source complements, a negated sum, the saturated alpha on
 * the target, repeats, partial SOP2 write masks, MIN and MAX are not modelled.
 */
static bool frag_blend_decode(uint64_t insn, SgxBlend *blend, Error **errp)
{
    /* The VkBlendFactor each selector names; a complement is the ONE_MINUS_ factor after it. */
    static const uint8_t sop2_color[8] = { 0, 2, 4, 6, 8, 14, UINT8_MAX, UINT8_MAX };
    static const uint8_t sop2_alpha[4] = { 0, 6, 8, UINT8_MAX };
    static const uint8_t sopwm[8] = { 0, UINT8_MAX, 2, 6, UINT8_MAX, UINT8_MAX, 4, 8 };
    const uint32_t hi = insn >> 32, lo = insn;
    const bool wm = (hi >> 27) == 18;
    const char *name = wm ? "SOPWM" : "SOP2";
    uint8_t select[4], complement[4], op[2];
    bool swapped;

    /* SPRED, NOSCHED, DBEXT, S1BEXT and S2BEXT, SOP2's repeat count and SOPWM's bit 2. */
    if ((hi & 0x064b0000) || (hi & (wm ? 4 : 0x7000))) {
        error_setg(errp, "%s predicate, repeat or bank extension not modelled", name);
        return false;
    }
    if (!(hi & 0x00040000)) {
        error_setg(errp, "%s without END not modelled", name);
        return false;
    }
    /*
     * A colour mask: SOPWM.colormask o0,
     * MAX(t0.rgba, t0.rgba) with PA0 for both sources (0xa0000000), MAX in both
     * operations and the mask in WRITEMASK. The source reaches the masked bytes
     * unblended, and the others keep the target's. A game's blur ends so
     * (90b41601a0000000, mask 2).
     */
    if (wm && (hi & 3) == 1 && lo == 0xa0000000 &&
        ((hi >> 20) & 3) == 3 && ((hi >> 9) & 3) == 3) {
        *blend = (SgxBlend){ .write_mask = (hi >> 11) & 15 };
        return true;
    }
    /* A D1BANK of OUTPUT. The usual sources are PA0 then o0; reverse
     * subtract swaps them because SGX SOP2 only encodes source 1 minus source 2. */
    swapped = !wm && (lo & 0xffe03fff) == 0x60000000;
    if ((hi & 3) != 1 || (!swapped &&
        (lo & (wm ? 0xffffffff : 0xffe03fff)) != 0x90000000)) {
        error_setg(errp, "%s registers %x/%08x not modelled", name, hi & 3, lo);
        return false;
    }
    if (wm) {
        select[0] = select[2] = sopwm[(hi >> 6) & 7];
        select[1] = select[3] = sopwm[(hi >> 3) & 7];
        complement[0] = complement[2] = (hi >> 24) & 1;
        complement[1] = complement[3] = (hi >> 15) & 1;
        op[0] = (hi >> 20) & 3;
        op[1] = (hi >> 9) & 3;
    } else {
        /* SRC1MOD and ASRC1MOD; ADSTMOD negates only a subtraction. */
        if ((lo & 0x00108000) || ((lo & 0x4000) && !(lo & 0x10000))) {
            error_setg(errp, "SOP2 source complement or negated sum not modelled");
            return false;
        }
        select[0] = sop2_color[(hi >> 6) & 7];
        select[1] = sop2_color[(hi >> 3) & 7];
        select[2] = sop2_alpha[(hi >> 20) & 3];
        select[3] = sop2_alpha[(hi >> 9) & 3];
        complement[0] = (hi >> 24) & 1;
        complement[1] = (hi >> 15) & 1;
        complement[2] = (hi >> 11) & 1;
        complement[3] = (hi >> 2) & 1;
        op[0] = (lo >> 18) & 3;
        op[1] = (lo >> 16) & 3;
    }
    for (unsigned k = 0; k < 4; k++) {
        if (select[k] == UINT8_MAX || (complement[k] && select[k] > 8) ||
            (swapped && select[k] > 8)) {
            error_setg(errp, "%s factor selectors %08x not modelled", name, hi);
            return false;
        }
        /* SRC_COLOR and DST_COLOR, SRC_ALPHA and DST_ALPHA trade places. */
        if (swapped && select[k] != 0) {
            select[k] ^= select[k] == 2 || select[k] == 4 ? 6 : 14;
        }
    }
    /* ADD and SUB are VK_BLEND_OP_ADD and VK_BLEND_OP_SUBTRACT. */
    if (op[0] > 1 || op[1] > 1) {
        error_setg(errp, "%s MIN or MAX not modelled", name);
        return false;
    }
    *blend = (SgxBlend){
        .enable = true,
        .src_color = select[swapped ? 1 : 0] + complement[swapped ? 1 : 0],
        .dst_color = select[swapped ? 0 : 1] + complement[swapped ? 0 : 1],
        .color_op = op[0] && swapped ? 2 : op[0],
        .src_alpha = select[swapped ? 3 : 2] + complement[swapped ? 3 : 2],
        .dst_alpha = select[swapped ? 2 : 3] + complement[swapped ? 2 : 3],
        /* A negated subtraction is the subtraction the other way round. */
        .alpha_op = op[1] && swapped != !!(lo & 0x4000) ? 2 : op[1],
        .write_mask = wm ? (hi >> 11) & 15 : 15,
    };
    return true;
}

/*
 * o0 and o1 as the target holds the pixel before the program runs: the output
 * buffer is the tile's colour, and a program that reads it before writing blends
 * in the shader (a game's lighting adds each light with VMAD2 o0, ..., o0).
 * The host reads the pixel from the colour attachment as a subpass input at set
 * 1, binding 0, and packs it as the end of the program unpacks it: two half
 * words, two float words or one U8 word.
 */
/*
 * The colour of a float target from o0 and o1 as the program ends: an F32F32
 * target's two floats, or an F16 target's four halves, which the PBE orders
 * x..w, red to alpha, as its swizzle says. Returns 0 when a word is unwritten.
 */
static uint32_t frag_end_float(FragmentState *f, bool output_f32, Error **errp)
{
    SpvModule *m = &f->m;
    uint32_t lane[4];
    uint8_t undefined = 0;

    for (unsigned k = 0; k < 2; k++) {
        if (output_f32 && f->output_one && k) {
            lane[k] = spv_float(m, 0);      /* an F32 target has no second lane */
            continue;
        }
        if (!f->o_initialized[k] && !f->o_undefined[k]) {
            error_setg(errp, "%s output words are unwritten", output_f32 ? "F32" : "F16");
            return 0;
        }
        if (output_f32) {
            undefined |= (!f->o_initialized[k]) << k;
            lane[k] = f->o_initialized[k] ? SPV_OP(m, SPV_OP_BITCAST, m->type_float, f->o[k]) :
                                            spv_float(m, 0);
        } else {
            undefined |= frag_halves(f, f->o[k], f->o_initialized[k], f->o_undefined[k],
                                     lane + k * 2) << (k * 2);
        }
    }
    if (output_f32) {
        /* An F32F32 target stores o0 and o1 as its two float components. */
        return frag_color(f, SPV_OP(m, SPV_OP_COMPOSITE_CONSTRUCT, m->type_vec4,
                                    lane[0], lane[1], spv_float(m, 0), spv_float(m, 0)),
                          undefined);
    }
    return frag_color(f, SPV_OP(m, SPV_OP_COMPOSITE_CONSTRUCT, m->type_vec4,
                                lane[0], lane[1], lane[2], lane[3]),
                      undefined);
}

static void frag_dest(FragmentState *f, bool output_f16, bool output_f32)
{
    SpvModule *m = &f->m;
    uint32_t image = spv_id(m), ivec2 = spv_id(m), origin = spv_id(m), variable, texel;
    const uint32_t zero = spv_constant(m, m->type_int, 0);

    SPV_EMIT(m, SPV_PREAMBLE, SPV_OP_CAPABILITY, SPV_CAPABILITY_INPUT_ATTACHMENT);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_IMAGE, image, m->type_float, SPV_DIM_SUBPASS_DATA,
             0, 0, 0, 2, 0);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_VECTOR, ivec2, m->type_int, 2);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_CONSTANT_COMPOSITE, ivec2, origin, zero, zero);
    variable = spv_variable(m, SPV_STORAGE_UNIFORM_CONSTANT, image);
    SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, variable, SPV_DECORATION_DESCRIPTOR_SET, 1);
    SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, variable, SPV_DECORATION_BINDING, 0);
    SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, variable,
             SPV_DECORATION_INPUT_ATTACHMENT_INDEX, 0);
    texel = SPV_OP(m, SPV_OP_IMAGE_READ, m->type_vec4, SPV_OP(m, SPV_OP_LOAD, image, variable),
                   origin);
    for (unsigned k = 0; k < 2; k++) {
        f->o[k] = output_f16 ? frag_pack_half(f, frag_pair(f, texel, k * 2)) :
                  output_f32 ? frag_bits(f, frag_lane(f, texel, k)) :
                  SPV_OP(m, SPV_OP_EXT_INST, m->type_uint, m->glsl, GLSL_PACK_UNORM4X8, texel);
        f->o_initialized[k] = true;
        f->o_undefined[k] = 0;
    }
}

static bool frag_compile(const uint64_t *code, uint32_t entry_pc,
                         const SgxFragmentInterface *interface, bool read_dest,
                         SgxFragmentProgram *program, bool *dest_wanted, Error **errp);
static bool frag_test(FragmentState *f, uint64_t insn, Error **errp);

/*
 * ATST8 with feedback, as the GXM compiler emits it for a discard: the pixel
 * passes where the instruction predicate holds and is killed elsewhere (Vita3K's
 * usse_program_analyzer reads SPRED as the negated kill predicate). The sources
 * are unused temporaries; the ISP takes the pass or fail as punch-through
 * feedback, which a phase waiting on WAITCOND_PT follows.
 */
static bool frag_visibility_test(FragmentState *f, uint64_t insn, Error **errp)
{
    SpvModule *m = &f->m;
    const uint32_t hi = insn >> 32;
    const unsigned spred = (hi >> 9) & 3;
    const unsigned predicate = spred == 2 ? 1 : 0;
    uint32_t pass, merge = spv_id(m), kill = spv_id(m);

    /* END, SYNCS, C10, PDSTENABLE, TWOSIDED, OPTDWD, DISABLEFEEDBACK. */
    if ((insn & USSE_END) || (hi & 0x00c00078) || !spred) {
        error_setg(errp, "ATST8 form not modelled");
        return false;
    }
    if (!f->predicate[predicate]) {
        error_setg(errp, "ATST8 predicate p%u is unwritten", predicate);
        return false;
    }
    pass = f->predicate[predicate];
    if (spred == 3) {
        pass = SPV_OP(m, SPV_OP_LOGICAL_NOT, f->type_bool, pass);
    }
    SPV_EMIT(m, SPV_CODE, SPV_OP_SELECTION_MERGE, merge, 0);
    SPV_EMIT(m, SPV_CODE, SPV_OP_BRANCH_CONDITIONAL, pass, merge, kill);
    SPV_EMIT(m, SPV_CODE, SPV_OP_LABEL, kill);
    spv_emit(m, SPV_CODE, SPV_OP_KILL, NULL, 0);
    SPV_EMIT(m, SPV_CODE, SPV_OP_LABEL, merge);
    memset(f->half_unpack_value, 0, sizeof(f->half_unpack_value));
    return true;
}

bool sgx_fragment_compile(const uint64_t *code, uint32_t entry_pc,
                          const SgxFragmentInterface *interface,
                          SgxFragmentProgram *program, Error **errp)
{
    bool dest_wanted = false;
    Error *local = NULL;

    program->reads_dest = false;
    if (frag_compile(code, entry_pc, interface, false, program, &dest_wanted, &local)) {
        return true;
    }
    if (!dest_wanted || !interface->dest_read) {
        error_propagate(errp, local);
        return false;
    }
    error_free(local);
    program->reads_dest = true;
    return frag_compile(code, entry_pc, interface, true, program, &dest_wanted, errp);
}

static bool frag_compile(const uint64_t *code, uint32_t entry_pc,
                         const SgxFragmentInterface *interface, bool read_dest,
                         SgxFragmentProgram *program, bool *dest_wanted, Error **errp)
{
    const bool output_f16 = interface->output_f16;
    const bool output_f32 = interface->output_f32;
    g_autofree FragmentState *f = g_new0(FragmentState, 1);
    SpvModule *m = &f->m;
    Error *local = NULL;
    uint32_t output = 0;
    unsigned count = 0, words = 0, issued = 0, phase_end = 0, kills = 0;
    uint64_t u8_words = 0;      /* PA words a raw U8 sample issued */
    int texture_state[SGX_FRAGMENT_TEXTURES];
    SgxBlend blend = { .write_mask = 15 };

    f->output_one = interface->output_one;

    for (unsigned t = 0; t < SGX_FRAGMENT_TEXTURES; t++) {
        texture_state[t] = -1;
    }

#define FRAG_FAIL(...) do { error_setg(errp, __VA_ARGS__); goto fail; } while (0)

    spv_init(m);
    if (interface->issues > SGX_FRAGMENT_ISSUES) {
        FRAG_FAIL("%u PDS issues not modelled", interface->issues);
    }
    /*
     * Issues fill the PA words in PDS order, a DOUTI's USE iterator before its
     * texture result: one F32 lane or two F16 lanes a word, then the sample's two
     * F16 or four F32 words. An odd F16 lane takes a word of its own (SceDbRecovery's
     * DOUTI 0x2e00100f is USEDIM_1D with ITRSIZE 1). psp2cgc's TEXCOORD0 F32 iterator with an F16 sample
     * issues PA0..PA3 in that order, and libpaf's blur reads its F32 sample in
     * PA0..PA3 and a second DOUTI's F16 iterator in PA4 (psp2shaderperf).
     */
    for (unsigned i = 0; i < interface->issues; i++) {
        const SgxFragmentIssue *issue = &interface->issue[i];

        if ((!issue->use_lanes && !issue->texture_words) ||
            (issue->use_lanes && (issue->use_lanes > 4 ||
                                  (issue->use_set >= SGX_VERTEX_SETS &&
                                   !issue->use_position))) ||
            (issue->texture_words && ((issue->texture_words != 1 &&
                                       issue->texture_words != 2 &&
                                       issue->texture_words != 4) ||
                                      issue->texture_set >= SGX_VERTEX_SETS))) {
            FRAG_FAIL("PDS issue %u not modelled", i);
        }
        if (issue->use_lanes && issue->use_zero) {
            for (unsigned lane = 0; lane < issue->use_lanes; lane += issue->use_f16 ? 2 : 1) {
                f->pa[words++] = spv_constant(m, m->type_uint, 0);
            }
        } else if (issue->use_lanes) {
            const uint32_t use = issue->use_position ? frag_coord(f) :
                                 frag_varying(f, issue->use_set, issue->use_linear);

            for (unsigned lane = 0; lane < issue->use_lanes; lane += issue->use_f16 ? 2 : 1) {
                uint32_t word = issue->use_f16 ? frag_pack_half(f, frag_pair(f, use, lane)) :
                                frag_bits(f, frag_lane(f, use, lane));

                /* An odd last F16 lane has the word to itself, in its low half. */
                if (issue->use_f16 && lane + 1 == issue->use_lanes) {
                    word = SPV_OP(m, SPV_OP_BITWISE_AND, m->type_uint, word,
                                  spv_constant(m, m->type_uint, 0xffff));
                }
                f->pa[words++] = word;
            }
        }
        if (issue->texture_words) {
            uint32_t texel;

            if (issued >= SGX_FRAGMENT_TEXTURES) {
                FRAG_FAIL("more than %u PDS texture issues", SGX_FRAGMENT_TEXTURES);
            }
            uint32_t coordinate;

            if (issue->texture_zero) {
                const uint32_t zero = spv_float(m, 0.0f);

                coordinate = SPV_OP(m, SPV_OP_COMPOSITE_CONSTRUCT, m->type_vec2, zero, zero);
            } else {
                coordinate = frag_pair(f, frag_varying(f, issue->texture_set, false), 0);
            }
            if (issue->texture_project && !issue->texture_zero) {
                const uint32_t t = frag_lane(f, frag_varying(f, issue->texture_set, false), 3);

                coordinate = SPV_OP(m, SPV_OP_FDIV, m->type_vec2, coordinate,
                                    SPV_OP(m, SPV_OP_COMPOSITE_CONSTRUCT, m->type_vec2, t, t));
            }
            /* Issues take the low texture units in PDS order; dependent reads follow them. */
            texel = frag_sample(f, issued++, coordinate, false);
            if (issue->texture_u8) {
                if (issue->texture_bgra) {
                    texel = SPV_OP(m, SPV_OP_VECTOR_SHUFFLE, m->type_vec4, texel, texel,
                                   2, 1, 0, 3);
                }
                u8_words |= UINT64_C(1) << words;
                f->pa[words++] = SPV_OP(m, SPV_OP_EXT_INST, m->type_uint, m->glsl,
                                        GLSL_PACK_UNORM4X8, texel);
                continue;
            }
            for (unsigned lane = 0; lane < 4; lane += 4 / issue->texture_words) {
                f->pa[words++] = issue->texture_words != 2 ?
                                 frag_bits(f, frag_lane(f, texel, lane)) :
                                 frag_pack_half(f, frag_pair(f, texel, lane));
            }
        }
    }
    for (unsigned word = 0; word < words; word++) {
        /* A raw U8 sample's word holds bytes, as a U8 pack's does. */
        f->initialized[word] = !((u8_words >> word) & 1);
        f->packed[word] = (u8_words >> word) & 1;
    }
    if (read_dest) {
        frag_dest(f, output_f16, output_f32);
    }
    /*
     * A PHAS at the entry hands over to a successor phase, which the shell's textured
     * programs use: the first phase leaves its result in the PA bank and the successor,
     * whose own PHAS is the final one, writes the colour. RATE_SELECTIVE (1) lets the
     * hardware run a phase per sample where it matters; the host raster runs one fragment
     * invocation a pixel, so such a phase is evaluated at pixel rate here, and RATE_SAMPLE
     * is refused rather than approximated. A successor is an absolute instruction index,
     * so it has to land in the window this entry opened. WAITCOND_PT (1) holds the
     * successor until the ISP has the first phase's punch-through feedback, which a
     * fragment's kill already settles here.
     */
    if (usse_phas_imm(code[0]) && code[0] != USSE_PHAS) {
        const unsigned rate = (code[0] >> 43) & 3, wait = (code[0] >> 40) & 7;
        const unsigned temps = ((code[0] >> 32) & 0xff) * 4;
        const uint32_t successor = code[0] & 0xfffff;

        if (rate > 1 || wait > 1 || temps || ((code[0] >> 45) & 1) || ((code[0] >> 51) & 1)) {
            FRAG_FAIL("phase %016" PRIx64 " not modelled", code[0]);
        }
        if (successor <= entry_pc || successor - entry_pc >= SGX_USSE_WINDOW) {
            FRAG_FAIL("phase successor 0x%05x outside the window at 0x%05x",
                      successor, entry_pc);
        }
        phase_end = successor - entry_pc;
    }
    for (unsigned n = 0; n < SGX_USSE_WINDOW && !output; n++) {
        /* The END that closes the first phase continues at its successor. */
        const uint64_t insn = n + 1 == phase_end ? code[n] & ~USSE_END : code[n];
        const uint32_t lo = insn, hi = insn >> 32;
        const unsigned src1_swizzle = ((lo >> 15) & 0x7f) | ((hi >> 2) & 3) << 7 |
                                      ((hi >> 18) & 1) << 9 | ((hi >> 21) & 3) << 10;
        const uint64_t vmov_f16 = (63ULL << 18) | (63ULL << 6) | (1ULL << 43) | USSE_END;
        const uint64_t vf16mul = (63ULL << 22) | (63ULL << 6) | 63 | (1ULL << 43);
        const FragmentMove *move = NULL;
        const FragmentHalfAdd *add = NULL;
        UssePack pck;

        count = n + 1;
        /* A NOP.end that closes the first phase is a NOP with its END cleared. */
        if (insn == USSE_PHAS || insn == USSE_NOP || insn == (USSE_NOP_END & ~USSE_END) ||
            (!n && phase_end)) {
            continue;
        }
        if (insn == USSE_NOP_END) {
            /* The previous instruction left the output words; the NOP ends the program. */
            if (output_f16 || output_f32) {
                output = frag_end_float(f, output_f32, &local);
                if (!output) {
                    goto unsupported;
                }
            } else {
                if (!f->o_initialized[0]) {
                    FRAG_FAIL("U8 output word is unwritten at NOP.end");
                }
                output = frag_color(f, SPV_OP(m, SPV_OP_EXT_INST, m->type_vec4, m->glsl,
                                              GLSL_UNPACK_UNORM4X8, f->o[0]),
                                    f->o_packed_undefined[0]);
            }
            continue;
        }
        if ((insn >> 59) == 1 && ((lo >> 12) & 7) == 1 && ((hi >> 7) & 15) == 3 &&
            src1_swizzle == 0x688 && ((hi >> 12) & 15) == 4 && (hi & 3) == 0 &&
            !(hi & (1 << 19)) && (lo >> 30) == 2 && !(hi & (1 << 17)) &&
            ((lo >> 28) & 3) == 3 && !(hi & (1 << 16)) && ((hi >> 5) & 3) == 0) {
            /* VADD.f32, identity swizzles, PA + SA -> temporary, XY unified-store mask. */
            unsigned dest = ((lo >> 22) & 63) * 2, primary = ((lo >> 6) & 63) * 2;
            unsigned secondary = (lo & 63) * 2;
            uint32_t sum[2];

            if (!f->initialized[primary] || !f->initialized[primary + 1] ||
                secondary + 1 >= SGX_FRAGMENT_SECONDARY_WORDS) {
                FRAG_FAIL("VADD source outside initialized interface");
            }
            for (unsigned lane = 0; lane < 2; lane++) {
                sum[lane] = SPV_OP(m, SPV_OP_FADD, m->type_float,
                                   frag_float(f, f->pa[primary + lane]),
                                   frag_float(f, frag_secondary(f, secondary + lane)));
            }
            for (unsigned lane = 0; lane < 2; lane++) {
                f->r[dest + lane] = frag_bits(f, sum[lane]);
                f->r_initialized[dest + lane] = true;
            }
            continue;
        }
        if ((insn >> 59) == 0x1c) {
            /*
             * F32-coordinate 2D sample with an F16 (FCONV 2, two words) or F32
             * (FCONV 3, four words) result. The descriptor was validated by the
             * PDS frontend and is represented by the bound Vulkan sampler.
             */
            SmpInsn smp;
            uint32_t coordinate[3], sample;
            unsigned index = 0;

            if (!smp_decode(insn, &smp, &local)) {
                goto unsupported;
            }
            smp_quirks(code, n, &smp);
            if (smp.lod_mode) {
                FRAG_FAIL("SMP2D LOD mode %u not modelled", smp.lod_mode);
            }
            /*
             * r124..r127 alias FPINTERNAL: a game's level samples a cube map at the
             * direction a vector op left in i0 (e0018880e01f0300, SMP r124, sa6).
             */
            if (smp.coord.bank != SGX_VEC_TEMP && smp.coord.bank != SGX_VEC_PRIMARY &&
                smp.coord.bank != SGX_VEC_INTERNAL) {
                FRAG_FAIL("SMP2D coordinate bank %u not modelled", smp.coord.bank);
            }
            if (smp.coord.number + (smp.coord.f16 ? smp.cube : 1 + smp.cube) >=
                SGX_USSE_REGISTERS) {
                FRAG_FAIL("SMP2D coordinate outside register bank");
            }
            /*
             * F32 coordinates occupy a word each, F16 coordinates the halves of words.
             * A cube sample's third lane is its direction's z.
             */
            for (unsigned k = 0; k < 2u + smp.cube; k++) {
                if (!frag_vec_read(f, &smp.coord, k, &coordinate[k], &local)) {
                    goto unsupported;
                }
                if (!coordinate[k]) {
                    FRAG_FAIL("SMP2D coordinate lane is undefined");
                }
            }
            /*
             * A USSE sample is a dependent read: its state source names four texture
             * state words in the SA bank. The PDS-issued texture is texture 0, and
             * dependent reads take the next textures in first-read order.
             */
            if (smp.state.bank != SGX_VEC_SECONDARY || smp.state.number + 4 > SGX_USSE_REGISTERS) {
                FRAG_FAIL("dependent SMP2D state is not in the SA bank");
            }
            while (index < SGX_FRAGMENT_TEXTURES && texture_state[index] >= 0 &&
                   texture_state[index] != smp.state.number) {
                index++;
            }
            if (index + issued >= SGX_FRAGMENT_TEXTURES) {
                FRAG_FAIL("dependent SMP2D reads more than %u textures",
                          SGX_FRAGMENT_TEXTURES - issued);
            }
            if (f->texture[index + issued] &&
                ((f->texture_cube >> (index + issued)) & 1) != smp.cube) {
                FRAG_FAIL("texture state sa%u sampled both as a cube map and in 2D",
                          smp.state.number);
            }
            texture_state[index] = smp.state.number;
            if (smp.dest + (smp.f32 ? 3 : 1) >= SGX_USSE_REGISTERS) {
                FRAG_FAIL("SMP2D destination outside register bank");
            }
            sample = frag_sample(f, index + issued,
                                 smp.cube ?
                                 SPV_OP(m, SPV_OP_COMPOSITE_CONSTRUCT, m->type_vec3,
                                        coordinate[0], coordinate[1], coordinate[2]) :
                                 SPV_OP(m, SPV_OP_COMPOSITE_CONSTRUCT, m->type_vec2,
                                        coordinate[0], coordinate[1]), smp.cube);
            if (smp.f32) {
                for (unsigned lane = 0; lane < 4; lane++) {
                    frag_store(f, smp.dest_bank, smp.dest + lane,
                               frag_bits(f, frag_lane(f, sample, lane)), 0);
                }
            } else {
                frag_store(f, smp.dest_bank, smp.dest, frag_pack_half(f, frag_pair(f, sample, 0)), 0);
                frag_store(f, smp.dest_bank, smp.dest + 1,
                           frag_pack_half(f, frag_pair(f, sample, 2)), 0);
            }
            continue;
        }
        if ((insn & ~(UINT64_C(0x800) << 32)) == UINT64_C(0xf920000000000000) ||
            (insn & ~(UINT64_C(0x800) << 32)) == UINT64_C(0xf920000100000000)) {
            /*
             * WDF, with or without nosched, after the synchronous Vulkan sample. It
             * deschedules the instance, so FPINTERNAL does not survive it;
             * the Vulkan values would, and hide a program that
             * reads one afterwards.
             */
            for (unsigned i = 0; i < ARRAY_SIZE(f->fpi); i++) {
                f->fpi_lost[i] = f->fpi[i] != 0;
            }
            continue;
        }
        if ((insn >> 59) == 0x09) {
            if (!frag_test(f, insn, &local)) {
                goto unsupported;
            }
            continue;
        }
        if ((hi >> 27) == 0x1f && ((hi >> 24) & 7) == 1 && ((hi >> 20) & 3) == 3) {
            if (!frag_visibility_test(f, insn, &local)) {
                goto unsupported;
            }
            /* A second kill has been seen to lock the console's GPU up. */
            if (kills++) {
                usse_quirk(code, n, USSE_QUIRK_KILLS,
                           "kill %u in one program; the console took at most one", kills);
            }
            continue;
        }
        for (unsigned i = 0; i < ARRAY_SIZE(fragment_moves); i++) {
            if (fragment_moves[i].insn == insn) {
                move = &fragment_moves[i];
            }
        }
        if (move) {
            if (!(move->source_pa ? f->initialized : f->r_initialized)[move->source]) {
                FRAG_FAIL("scalar move source is uninitialized");
            }
            f->r[move->dest] = (move->source_pa ? f->pa : f->r)[move->source];
            f->r_initialized[move->dest] = true;
            continue;
        }
        for (unsigned i = 0; i < ARRAY_SIZE(fragment_half_adds); i++) {
            if (fragment_half_adds[i].insn == insn) {
                add = &fragment_half_adds[i];
            }
        }
        if (add) {
            uint32_t value[2], old;

            for (unsigned side = 0; side < 2; side++) {
                if (!(add->pa[side] ? f->initialized : f->r_initialized)[add->word[side]]) {
                    FRAG_FAIL("VF16ADD source is uninitialized");
                }
            }
            old = frag_unpack_half(f, frag_word(f, f->pa, add->dest));
            for (unsigned side = 0; side < 2; side++) {
                const uint32_t *bank = add->pa[side] ? f->pa : f->r;

                value[side] = frag_lane(f, frag_unpack_half(f, bank[add->word[side]]),
                                        add->lane[side]);
            }
            value[0] = SPV_OP(m, SPV_OP_FADD, m->type_float, value[0], value[1]);
            f->pa[add->dest] = frag_pack_half(f, SPV_OP(m, SPV_OP_COMPOSITE_CONSTRUCT,
                                                        m->type_vec2, value[0],
                                                        frag_lane(f, old, 1)));
            f->initialized[add->dest] = true;
            continue;
        }
        if (insn == UINT64_C(0x10800402b0400004)) {
            /* VF16MUL pa2.w, pa0.x, sa8.x */
            uint32_t old, product;

            if (!f->initialized[0]) {
                FRAG_FAIL("VF16MUL primary source is uninitialized");
            }
            old = frag_unpack_half(f, frag_word(f, f->pa, 3));
            product = SPV_OP(m, SPV_OP_FMUL, m->type_float,
                             frag_lane(f, frag_unpack_half(f, f->pa[0]), 0),
                             frag_lane(f, frag_unpack_half(f, frag_secondary(f, 8)), 0));
            f->pa[3] = frag_pack_half(f, SPV_OP(m, SPV_OP_COMPOSITE_CONSTRUCT, m->type_vec2,
                                                frag_lane(f, old, 0), product));
            f->initialized[3] = true;
            continue;
        }
        if ((insn & ~vmov_f16) == (UINT64_C(0x38800422c5000000) & ~vmov_f16)) {
            /* VMOV.f16, unconditional SA -> PA, identity swizzle, all four lanes. */
            unsigned dest = ((insn >> 18) & 63) * 2, source = ((insn >> 6) & 63) * 2;

            if (source + 1 >= 4) {
                FRAG_FAIL("VMOV.f16 SA source beyond the modelled words");
            }
            for (unsigned word = 0; word < 2; word++) {
                f->pa[dest + word] = frag_secondary(f, source + word);
                f->initialized[dest + word] = true;
                f->packed[dest + word] = false;
                f->over[SGX_VEC_PRIMARY][dest + word] = 0;
            }
            if (insn & USSE_END) {
                FRAG_FAIL("F16 output requires a native PBE format interface");
            }
            continue;
        }
        if ((insn & ~vf16mul) == (UINT64_C(0x10a44786e0040000) & ~vf16mul)) {
            /* VF16MUL: identity swizzles, unmodified SA * PA -> PA, all lanes. */
            unsigned dest = ((insn >> 22) & 63) * 2, secondary = ((insn >> 6) & 63) * 2;
            unsigned primary = (insn & 63) * 2;
            uint32_t product[2];

            if (secondary + 1 >= 4 || !f->initialized[primary] || !f->initialized[primary + 1]) {
                FRAG_FAIL("VF16MUL source outside initialized interface");
            }
            /* Read both source pairs before writing either destination word. */
            for (unsigned word = 0; word < 2; word++) {
                product[word] = SPV_OP(m, SPV_OP_FMUL, m->type_vec2,
                                       frag_unpack_half(f, frag_secondary(f, secondary + word)),
                                       frag_unpack_half(f, f->pa[primary + word]));
            }
            for (unsigned word = 0; word < 2; word++) {
                f->pa[dest + word] = frag_pack_half(f, product[word]);
                f->initialized[dest + word] = true;
                f->packed[dest + word] = false;
                f->over[SGX_VEC_PRIMARY][dest + word] = 0;
            }
            continue;
        }
        if (usse_pack_decode(insn, &pck)) {
            /* VPCK.scl F16 -> U8: four half floats become the bytes of one word. */
            const bool to_output = pck.dest_bank == SGX_VEC_OUTPUT;
            uint32_t lane[4], color, word;
            uint8_t undefined = 0;

            /* The top unified-store words alias FPINTERNAL, whose lanes are not words. */
            if ((pck.dest_bank == SGX_VEC_TEMP && pck.dest >= SGX_USSE_REGISTERS - 4) ||
                (pck.source_bank == SGX_VEC_TEMP && pck.source >= SGX_USSE_REGISTERS - 8)) {
                FRAG_FAIL("VPCK through FPINTERNAL not modelled");
            }
            for (unsigned k = 0; k < 2; k++) {
                uint32_t bits;
                uint8_t halves;

                if (!frag_load(f, pck.source_bank, pck.source + k, &bits, &halves, &local)) {
                    goto unsupported;
                }
                undefined |= frag_halves(f, bits, !halves, halves, lane + k * 2) << (k * 2);
            }
            if (undefined && !to_output) {
                FRAG_FAIL("packing undefined lanes into %s",
                          pck.dest_bank == SGX_VEC_PRIMARY ? "PA" : "a temporary");
            }
            color = SPV_OP(m, SPV_OP_COMPOSITE_CONSTRUCT, m->type_vec4,
                           lane[0], lane[1], lane[2], lane[3]);
            color = SPV_OP(m, SPV_OP_EXT_INST, m->type_vec4, m->glsl, GLSL_FCLAMP, color,
                           frag_unit(f, false), frag_unit(f, true));
            word = SPV_OP(m, SPV_OP_EXT_INST, m->type_uint, m->glsl, GLSL_PACK_UNORM4X8, color);
            /*
             * A packed word holds bytes, not halves, so its destination is left
             * uninitialized: a later F16 read of it takes the undefined path
             * instead of reading bytes as lanes.
             */
            f->over[pck.dest_bank][pck.dest] = 0;
            if (to_output) {
                f->o[pck.dest] = word;
                f->packed_output[pck.dest] = true;
                f->o_packed_undefined[pck.dest] = undefined;
            } else if (pck.dest_bank == SGX_VEC_PRIMARY) {
                f->pa[pck.dest] = word;
                f->packed[pck.dest] = true;
                f->initialized[pck.dest] = false;
                f->pa_undefined[pck.dest] = 0;
            } else {
                f->r[pck.dest] = word;
                f->packed_temp[pck.dest] = true;
                f->r_initialized[pck.dest] = false;
                f->r_undefined[pck.dest] = 0;
            }
            if (pck.end) {
                if (!to_output || pck.dest != 0) {
                    FRAG_FAIL("end instruction does not write output zero");
                }
                if (output_f16 || output_f32) {
                    FRAG_FAIL("U8 output into a float target");
                }
                output = frag_color(f, SPV_OP(m, SPV_OP_EXT_INST, m->type_vec4, m->glsl,
                                              GLSL_UNPACK_UNORM4X8, f->o[0]),
                                    f->o_packed_undefined[0]);
            }
            continue;
        }
        if ((insn >> 59) == 16 || (insn >> 59) == 18) {
            /* SOP2 or SOPWM, lowered to the target's blend state. */
            const char *name = (insn >> 59) == 16 ? "SOP2" : "SOPWM";
            UsseSop2 sop;

            if (!frag_blend_decode(insn, &blend, &local)) {
                /*
                 * Not the patched program's final blend: libpaf's glow blends
                 * its own layers with fx8 SOP2s that write a register and carry
                 * on. Where that is what the instruction is, its message is the
                 * one worth keeping.
                 */
                if (!usse_sop2_decode(insn, &sop)) {
                    goto unsupported;
                }
                error_free(local);
                local = NULL;
                if (frag_sop2_packed(f, insn)) {
                    continue;
                }
                if (!frag_sop2_over(f, &sop, output_f16, &output, &blend, &local)) {
                    goto unsupported;
                }
                continue;
            }
            if (!f->packed[0] && !f->packed_output[0]) {
                FRAG_FAIL("%s input has not been packed", name);
            }
            if (!f->packed[0] && f->o_packed_undefined[0]) {
                FRAG_FAIL("%s blends undefined lanes", name);
            }
            if (output_f16 || output_f32) {
                FRAG_FAIL("U8 output into a float target");
            }
            output = SPV_OP(m, SPV_OP_EXT_INST, m->type_vec4, m->glsl, GLSL_UNPACK_UNORM4X8,
                            f->packed[0] ? f->pa[0] : f->o[0]);
            continue;
        }
        {
            const unsigned op1 = insn >> 59;
            UsseWordCopy copy;
            SgxVecInsn vec[SGX_VEC_OPS];
            unsigned operations;
            uint32_t bits;
            uint8_t undefined = 0;

            if (usse_word_copy(insn, &copy)) {
                if (copy.source_bank == SGX_VEC_INTERNAL || copy.dest_bank == SGX_VEC_INTERNAL) {
                    FRAG_FAIL("FPINTERNAL word copy at +0x%x not modelled", n * 8);
                }
                for (unsigned k = 0; k < copy.count; k++) {
                    if (!frag_load(f, copy.source_bank, copy.source + k, &bits, &undefined,
                                   &local)) {
                        goto unsupported;
                    }
                    frag_store(f, copy.dest_bank, copy.dest + k, bits, undefined);
                }
                if (copy.end) {
                    /* The copy leaves the last output word; a float target reads them. */
                    if (!output_f16 && !output_f32) {
                        FRAG_FAIL("word copy end into a U8 target not modelled");
                    }
                    output = frag_end_float(f, output_f32, &local);
                    if (!output) {
                        goto unsupported;
                    }
                }
                continue;
            }
            if (op1 <= 0x08) {
                operations = sgx_vec_decode(insn, vec, &local);
                if (!operations || !frag_vector(f, vec, operations, &local)) {
                    goto unsupported;
                }
                if (vec->end && (output_f16 || output_f32)) {
                    output = frag_end_float(f, output_f32, &local);
                    if (!output) {
                        goto unsupported;
                    }
                } else if (vec->end) {
                    /*
                     * A U8 target takes o0's bytes as they are: Mesa's programs end on
                     * a VPCK of the colour into normalised bytes there.
                     */
                    if (vec->dest.norm8 != SGX_VEC_NORM8_U8 ||
                        vec->dest.bank != SGX_VEC_OUTPUT || vec->dest.number != 0) {
                        FRAG_FAIL("vector end instruction into a U8 target is not a byte "
                                  "pack of output zero");
                    }
                    output = frag_color(f, SPV_OP(m, SPV_OP_EXT_INST, m->type_vec4, m->glsl,
                                                  GLSL_UNPACK_UNORM4X8, f->o[0]),
                                        f->o_packed_undefined[0]);
                }
                continue;
            }
        }
        FRAG_FAIL("unsupported USSE at +0x%x: %016" PRIx64, n * 8, insn);
    }
    if (!output) {
        FRAG_FAIL("no supported shader end instruction");
    }
#undef FRAG_FAIL
    SPV_EMIT(m, SPV_CODE, SPV_OP_STORE, spv_located(m, SPV_STORAGE_OUTPUT, m->type_vec4, 0),
             output);
    program->spirv = spv_finish(m, SPV_MODEL_FRAGMENT);
    program->blend = blend;
    program->instructions = count;
    memcpy(program->texture_state, texture_state, sizeof(texture_state));
    program->texture_cube = f->texture_cube;
    return true;

unsupported:
    error_propagate_prepend(errp, local, "unsupported USSE at +0x%x: %016" PRIx64 ": ",
                            (count - 1) * 8, code[count - 1]);
fail:
    *dest_wanted = f->dest_wanted;
    spv_free(m);
    return false;
}

/*
 * Vector instructions
 *
 * Doubled register numbers count words. An
 * F32 register holds x and y in its two words, and reads of z and w continue
 * into the next register; an F16 register holds x and y in the low and high
 * halves of its first word, z and w in its second. The top temporary words
 * alias the four FPINTERNAL registers.
 */
#define VEC_BITS(value, hi, lo) (((value) >> (lo)) & ((UINT32_C(2) << ((hi) - (lo))) - 1))
#define VEC_NONE            0xff
#define VEC_SW(a, b, c, d)  { CH_##a, CH_##b, CH_##c, CH_##d }
#define VEC_UNDEFINED       { VEC_NONE, VEC_NONE, VEC_NONE, VEC_NONE }

enum { PCK_U8 = 0, PCK_S8 = 1, PCK_O8 = 2, PCK_S16 = 4, PCK_F16 = 5, PCK_F32 = 6 };

static const uint8_t vec_dest_bank[2][4] = {
    { SGX_VEC_TEMP, SGX_VEC_OUTPUT, SGX_VEC_PRIMARY, VEC_NONE },
    { SGX_VEC_SECONDARY, VEC_NONE, VEC_NONE, VEC_NONE },
};
static const uint8_t vec_src_bank[2][4] = {
    { SGX_VEC_TEMP, SGX_VEC_OUTPUT, SGX_VEC_PRIMARY, SGX_VEC_SECONDARY },
    { VEC_NONE, SGX_VEC_CONSTANT, VEC_NONE, VEC_NONE },
};
static const uint8_t vec_src0_bank[2] = { SGX_VEC_TEMP, SGX_VEC_PRIMARY };

/* Predicate codes: 0 none, 1..4 p0..p3, 5..8 negated, VEC_NONE for pn or per channel. */
static const uint8_t vec_predicate_generic[8] = { 0, 1, 2, 3, 4, 5, 6, VEC_NONE };
static const uint8_t vec_predicate_extended[8] = { 0, 1, 2, 3, 5, 6, 7, VEC_NONE };
static const uint8_t vec_predicate_short[4] = { 0, 1, 5, VEC_NONE };

static const uint8_t vec_mad_swizzle[3][8][4] = {
    {
        VEC_SW(X, X, X, X), VEC_SW(Y, Y, Y, Y), VEC_SW(Z, Z, Z, Z), VEC_SW(W, W, W, W),
        VEC_SW(X, Y, Z, W), VEC_SW(Y, Z, X, W), VEC_SW(X, Y, W, W), VEC_SW(Z, W, X, Y),
    }, {
        VEC_SW(X, X, X, X), VEC_SW(Y, Y, Y, Y), VEC_SW(Z, Z, Z, Z), VEC_SW(W, W, W, W),
        VEC_SW(X, Y, Z, W), VEC_SW(X, Y, Y, Z), VEC_SW(Y, Y, W, W), VEC_SW(W, Y, Z, W),
    }, {
        VEC_SW(X, X, X, X), VEC_SW(Y, Y, Y, Y), VEC_SW(Z, Z, Z, Z), VEC_SW(W, W, W, W),
        VEC_SW(X, Y, Z, W), VEC_SW(X, Z, W, W), VEC_SW(X, X, Y, Z), VEC_SW(X, Y, Z, Z),
    },
};

/* Standard and extended single-issue vec3 swizzles; their w lane is never read. */
static const uint8_t vec3_swizzle[2][16][4] = {
    {
        VEC_SW(X, X, X, X), VEC_SW(Y, Y, Y, X), VEC_SW(Z, Z, Z, X), VEC_SW(W, W, W, X),
        VEC_SW(X, Y, Z, X), VEC_SW(Y, Z, W, X), VEC_SW(X, X, Y, X), VEC_SW(X, Y, X, X),
        VEC_SW(Y, Y, X, X), VEC_SW(Y, Y, Z, X), VEC_SW(Z, X, Y, X), VEC_SW(X, Z, Y, X),
        VEC_SW(Y, Z, X, X), VEC_SW(Z, Y, X, X), VEC_SW(Z, Z, Y, X), VEC_SW(X, Y, ONE, X),
    }, {
        VEC_SW(X, Y, Y, X), VEC_SW(Y, X, Y, X), VEC_SW(X, X, Z, X), VEC_SW(Y, X, X, X),
        VEC_SW(X, Y, ZERO, X), VEC_SW(X, ONE, ZERO, X), VEC_SW(ZERO, ZERO, ZERO, X),
        VEC_SW(ONE, ONE, ONE, X), VEC_SW(HALF, HALF, HALF, X), VEC_SW(TWO, TWO, TWO, X),
        VEC_SW(X, ZERO, ZERO, X), VEC_UNDEFINED, VEC_UNDEFINED, VEC_UNDEFINED,
        VEC_UNDEFINED, VEC_UNDEFINED,
    },
};

/* Extended vec4 swizzles; the standard set is usse_vec34_swizzle. */
static const uint8_t vec4_swizzle_extended[16][4] = {
    VEC_SW(Y, Z, X, W), VEC_SW(Z, W, X, Y), VEC_SW(X, Z, W, Y), VEC_SW(Y, Y, W, W),
    VEC_SW(W, Y, Z, W), VEC_SW(W, Z, W, Z), VEC_SW(X, Y, Z, X), VEC_SW(Z, Z, W, W),
    VEC_SW(X, W, Z, X), VEC_SW(Y, Y, Y, X), VEC_SW(Y, Y, Y, Z), VEC_SW(X, Z, Y, W),
    VEC_SW(X, X, X, Y), VEC_SW(Z, Y, X, W), VEC_SW(Y, Y, Z, Z), VEC_SW(Z, Z, Z, Y),
};

/*
 * FPCONSTANT entries as two words: F32 operands read x and y from the words,
 * F16 operands the four halves. The Taylor-series entries 28..31,
 * 48 and 49 hold the sine expansion terms 1/(7!*128) .. 1;
 * shaderperf lists entry 29 as 0.00026042. The reserved entries
 * from 50 and the integer masks after them are rejected.
 */
static const uint32_t vec_constant[2][50] = {
    {
        0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x40000000, 0x41000000,
        0x42000000, 0x43000000, 0x44000000, 0x45000000, 0x46000000, 0x47000000,
        0x3f000000, 0x3e000000, 0x3d000000, 0x3c000000, 0x3b000000, 0x3a000000,
        0x39000000, 0x38000000, 0x402df854, 0x3fb504f3, 0x40490fdb, 0x3f490fdb,
        0x40c90fdb, 0x41c90fdb, 0x37800000, 0x37800080, 0x35d00d01, 0x39888889,
        0x3caaaaab, 0x3f000000, 0x00000000, 0x00000000, 0x3c003c00, 0x44004000,
        0x54005000, 0x64006000, 0x74007000, 0x34003800, 0x24002800, 0x14001800,
        0x04000800, 0x35e2416f, 0x39a83da8, 0x3e484248, 0x4a484648, 0x00000000,
        0x00000000, 0x30002555,
    }, {
        0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x40800000, 0x41800000,
        0x42800000, 0x43800000, 0x44800000, 0x45800000, 0x46800000, 0x47800000,
        0x3e800000, 0x3d800000, 0x3c800000, 0x3b800000, 0x3a800000, 0x39800000,
        0x38800000, 0x37800000, 0x3ebc5ab2, 0x3f3504f3, 0x3fc90fdb, 0x3ec90fdb,
        0x41490fdb, 0x00000000, 0x38000000, 0x38000100, 0x37b60b61, 0x3b2aaaab,
        0x3e000000, 0x3f800000, 0x3c000000, 0x00000000, 0x3c003c00, 0x4c004800,
        0x5c005800, 0x6c006800, 0x00007800, 0x2c003000, 0x1c002000, 0x0c001000,
        0x00000000, 0x00000000, 0x00000000, 0x36483a48, 0x00004e48, 0x00000000,
        0x19550c44, 0x3c003800,
    },
};

static bool vec_predicate(SgxVecInsn *vec, uint8_t code, Error **errp)
{
    if (code == VEC_NONE) {
        error_setg(errp, "vector predicate pn or per channel not modelled");
        return false;
    }
    vec->predicate = code ? (code - 1) % 4 : -1;
    vec->negate_predicate = code > 4;
    return true;
}

/*
 * A register field. Doubled numbers count register pairs; space is the
 * number range whose top eight words, or four undoubled numbers, alias
 * FPINTERNAL. The special bank is the constant table without doubling.
 */
static bool vec_register(SgxVecOperand *op, uint8_t bank, unsigned number, bool doubled,
                         unsigned space, bool f16, Error **errp)
{
    const unsigned aliased = doubled ? 8 : 4;

    *op = (SgxVecOperand){ .bank = bank, .f16 = f16 };
    if (bank == VEC_NONE) {
        /* Only a read of a register lane needs the bank: sgx_vec_decode() checks it. */
        return true;
    }
    if (bank == SGX_VEC_CONSTANT) {
        if (number >= 64) {
            error_setg(errp, "global register %u not modelled", number & 63);
            return false;
        }
        op->number = number;
        return true;
    }
    number <<= doubled;
    if (bank == SGX_VEC_TEMP && number >= space - aliased) {
        op->bank = SGX_VEC_INTERNAL;
        number = (number - (space - aliased)) >> doubled;
        if (number >= 4) {
            error_setg(errp, "FPINTERNAL register %u out of range", number);
            return false;
        }
    }
    op->number = number;
    return true;
}

static bool vec_lanes(SgxVecOperand *op, const uint8_t *lanes, Error **errp)
{
    if (lanes[0] == VEC_NONE) {
        error_setg(errp, "undefined vector swizzle");
        return false;
    }
    memcpy(op->lane, lanes, sizeof(op->lane));
    return true;
}

static const uint8_t *vec_single_swizzle(bool vec4, bool extended, unsigned index)
{
    if (vec4) {
        return extended ? vec4_swizzle_extended[index] : usse_vec34_swizzle[index];
    }
    return vec3_swizzle[extended][index];
}

/*
 * Write mask bits name lanes for FPINTERNAL destinations and for forms with
 * per-lane masks. Otherwise
 * F32 unified-store bits 0 and 1 write x and y and F16 bits 0 and 2 write the
 * x/y and z/w halves. The F16 decode reads bits 0 and 2 only, so bits 1 and 3 do
 * nothing: a game's VMAD2 048097a4500c0000 writes an F16 temp with mask 0xf.
 * Other F32 unified-store bits are rejected.
 */
static bool vec_mask(SgxVecInsn *vec, unsigned mask, bool lanes, Error **errp)
{
    const SgxVecOperand *dest = &vec->dest;

    if (dest->bank == SGX_VEC_INTERNAL || (dest->f16 && lanes) || dest->norm8) {
        vec->mask = mask;
    } else if (!dest->f16 && !(mask & 12)) {
        vec->mask = mask;
    } else if (dest->f16) {
        vec->mask = (mask & 1 ? 3 : 0) | (mask & 4 ? 12 : 0);
    } else {
        error_setg(errp, "vector write mask 0x%x not modelled", mask);
        return false;
    }
    return true;
}

static bool vec_decode_mad(uint32_t hi, uint32_t lo, SgxVecInsn *vec, Error **errp)
{
    const bool f16 = VEC_BITS(hi, 26, 26);

    vec->op = SGX_VEC_MAD;
    if (!vec_predicate(vec, vec_predicate_short[VEC_BITS(hi, 25, 24)], errp) ||
        !vec_register(&vec->dest, vec_dest_bank[VEC_BITS(hi, 19, 19)][VEC_BITS(hi, 1, 0)],
                      VEC_BITS(lo, 27, 22), true, 128, f16, errp) ||
        !vec_register(&vec->src[0], vec_src0_bank[VEC_BITS(hi, 2, 2)],
                      VEC_BITS(lo, 17, 12), true, 128, f16, errp) ||
        !vec_lanes(&vec->src[0],
                   vec_mad_swizzle[0][VEC_BITS(lo, 19, 18) | VEC_BITS(hi, 21, 21) << 2], errp) ||
        !vec_register(&vec->src[1], vec_src_bank[VEC_BITS(hi, 17, 17)][VEC_BITS(lo, 31, 30)],
                      VEC_BITS(lo, 11, 6), true, 128, f16, errp) ||
        !vec_lanes(&vec->src[1],
                   vec_mad_swizzle[1][VEC_BITS(lo, 21, 20) | VEC_BITS(hi, 12, 12) << 2], errp) ||
        !vec_register(&vec->src[2], vec_src_bank[VEC_BITS(hi, 16, 16)][VEC_BITS(lo, 29, 28)],
                      VEC_BITS(lo, 5, 0), true, 128, f16, errp) ||
        !vec_lanes(&vec->src[2], vec_mad_swizzle[2][VEC_BITS(hi, 15, 13)], errp)) {
        return false;
    }
    vec->src[0].modifier = VEC_BITS(hi, 18, 18) ? SGX_VEC_ABS : 0;
    vec->src[1].modifier = VEC_BITS(hi, 6, 5);
    vec->src[2].modifier = VEC_BITS(hi, 4, 3);
    return vec_mask(vec, VEC_BITS(hi, 10, 7), false, errp);
}

static bool vec_decode_nonmad(uint32_t hi, uint32_t lo, bool f16, SgxVecInsn *vec,
                              Error **errp)
{
    /* DSX and DSY are not modelled. */
    static const uint8_t ops[8] = {
        SGX_VEC_MUL, SGX_VEC_ADD, SGX_VEC_FRC, VEC_NONE,
        VEC_NONE, SGX_VEC_MIN, SGX_VEC_MAX, SGX_VEC_DOT,
    };
    /* Three bits per lane: x, y, z, w, 0, 1, 2 or 0.5. */
    const unsigned swizzle = VEC_BITS(lo, 21, 15) | VEC_BITS(hi, 3, 2) << 7 |
                             VEC_BITS(hi, 18, 18) << 9 | VEC_BITS(hi, 22, 21) << 10;
    const unsigned op2 = VEC_BITS(lo, 14, 12);

    vec->op = ops[op2];
    if (vec->op == VEC_NONE) {
        error_setg(errp, "vector non-MAD operation %u not modelled", op2);
        return false;
    }
    /*
     * VDP dots all four lanes: its sources are live in XYZW and its result is
     * replicated into every written lane.
     * psp2shaderperf lists a three-lane dot as dot.f16 pa2.x, r2.xyz0, sa18.xyz1.
     */
    if (vec->op == SGX_VEC_DOT) {
        vec->dot_lanes = 4;
    }
    if (!vec_predicate(vec, vec_predicate_extended[VEC_BITS(hi, 26, 24)], errp) ||
        !vec_register(&vec->dest, vec_dest_bank[VEC_BITS(hi, 19, 19)][VEC_BITS(hi, 1, 0)],
                      VEC_BITS(lo, 27, 22), true, 128, f16, errp) ||
        !vec_register(&vec->src[0], vec_src_bank[VEC_BITS(hi, 17, 17)][VEC_BITS(lo, 31, 30)],
                      VEC_BITS(lo, 11, 6), true, 128, f16, errp) ||
        !vec_register(&vec->src[1], vec_src_bank[VEC_BITS(hi, 16, 16)][VEC_BITS(lo, 29, 28)],
                      VEC_BITS(lo, 5, 0), true, 128, f16, errp) ||
        !vec_lanes(&vec->src[1], usse_vec34_swizzle[VEC_BITS(hi, 15, 12)], errp)) {
        return false;
    }
    for (unsigned lane = 0; lane < 4; lane++) {
        vec->src[0].lane[lane] = (swizzle >> (lane * 3)) & 7;
    }
    vec->src[0].modifier = VEC_BITS(hi, 6, 5);
    vec->src[1].modifier = VEC_BITS(hi, 4, 4) ? SGX_VEC_ABS : 0;
    /* F16 masks name lanes: psp2shaderperf lists mask 1 as r0.x and mask 6 as pa0.-yz. */
    return vec_mask(vec, VEC_BITS(hi, 10, 7), true, errp);
}

/* VDP3/VDP4 and VMAD3/VMAD4: a unified-store source with FPINTERNAL operands. */
static bool vec_decode_single(uint32_t hi, uint32_t lo, SgxVecInsn *vec, Error **errp)
{
    const unsigned op2 = VEC_BITS(hi, 21, 20), mask = VEC_BITS(hi, 10, 7);
    const bool vec4 = op2 & 1, mad = op2 >= 2;

    if (!vec_predicate(vec, vec_predicate_extended[VEC_BITS(hi, 26, 24)], errp)) {
        return false;
    }
    if (VEC_BITS(hi, 13, 12)) {
        error_setg(errp, "repeated vector instruction not modelled");
        return false;
    }
    if (!mad && VEC_BITS(hi, 22, 22)) {
        error_setg(errp, "clip-plane dot product not modelled");
        return false;
    }
    if (mad && !vec4 && (mask & 8)) {
        error_setg(errp, "VMAD3 write to w");
        return false;
    }
    vec->op = mad ? SGX_VEC_MAD : SGX_VEC_DOT;
    vec->dot_lanes = vec4 ? 4 : 3;
    vec->end = VEC_BITS(hi, 18, 18);
    if (!vec_register(&vec->dest, vec_dest_bank[VEC_BITS(hi, 19, 19)][VEC_BITS(hi, 1, 0)],
                      VEC_BITS(lo, 27, 22), true, 128, false, errp) ||
        !vec_register(&vec->src[0], vec_src_bank[VEC_BITS(hi, 17, 17)][VEC_BITS(lo, 31, 30)],
                      VEC_BITS(lo, 5, 0), true, 128, false, errp)) {
        return false;
    }
    if (mad) {
        if (!vec_lanes(&vec->src[0], vec_single_swizzle(vec4, VEC_BITS(lo, 10, 10),
                                                        VEC_BITS(lo, 9, 6)), errp)) {
            return false;
        }
    } else {
        for (unsigned lane = 0; lane < 4; lane++) {
            vec->src[0].lane[lane] = VEC_BITS(lo, 8 + lane * 3, 6 + lane * 3);
        }
    }
    vec->src[0].modifier = (VEC_BITS(hi, 6, 6) ? SGX_VEC_NEGATE : 0) |
                           (VEC_BITS(hi, 5, 5) ? SGX_VEC_ABS : 0);
    vec->src[1] = (SgxVecOperand){
        .bank = SGX_VEC_INTERNAL, .number = VEC_BITS(lo, 29, 28),
        .modifier = VEC_BITS(hi, 14, 14) ? SGX_VEC_ABS : 0,
    };
    if (!vec_lanes(&vec->src[1], vec_single_swizzle(vec4, mad && VEC_BITS(hi, 2, 2),
                                                    VEC_BITS(lo, 21, 18)), errp)) {
        return false;
    }
    if (mad) {
        vec->src[2] = (SgxVecOperand){
            .bank = SGX_VEC_INTERNAL, .number = VEC_BITS(lo, 13, 12),
            .modifier = (VEC_BITS(hi, 4, 4) ? SGX_VEC_NEGATE : 0) |
                        (VEC_BITS(hi, 3, 3) ? SGX_VEC_ABS : 0),
        };
        if (!vec_lanes(&vec->src[2], vec_single_swizzle(vec4, VEC_BITS(hi, 22, 22),
                                                        VEC_BITS(lo, 17, 14)), errp)) {
            return false;
        }
    }
    return vec_mask(vec, mask, false, errp);
}

/*
 * VECCOMPLEX: one source channel through a scalar function into every written
 * lane. OP2 is RCP, RSQ, LOG or EXP. EXP is
 * base 2, and LOG is its inverse.
 */
static bool vec_decode_complex(uint32_t hi, uint32_t lo, SgxVecInsn *vec, Error **errp)
{
    static const uint8_t ops[4] = { SGX_VEC_RCP, SGX_VEC_RSQ, SGX_VEC_LOG, SGX_VEC_EXP };
    const unsigned dest_type = VEC_BITS(hi, 22, 21), source_type = VEC_BITS(hi, 8, 7);
    const unsigned op2 = VEC_BITS(hi, 10, 9), channel = VEC_BITS(hi, 4, 3);

    if (!vec_predicate(vec, vec_predicate_generic[VEC_BITS(hi, 26, 24)], errp)) {
        return false;
    }
    if (VEC_BITS(hi, 15, 12)) {
        error_setg(errp, "repeated vector instruction not modelled");
        return false;
    }
    if (dest_type > 1 || source_type > 1) {
        error_setg(errp, "C10 vector complex operand not modelled");
        return false;
    }
    vec->op = ops[op2];
    vec->end = VEC_BITS(hi, 18, 18);
    if (!vec_register(&vec->dest, vec_dest_bank[VEC_BITS(hi, 19, 19)][VEC_BITS(hi, 1, 0)],
                      VEC_BITS(lo, 28, 21), true, 256, dest_type, errp) ||
        !vec_register(&vec->src[0], vec_src_bank[VEC_BITS(hi, 17, 17)][VEC_BITS(lo, 31, 30)],
                      VEC_BITS(lo, 14, 7), true, 256, source_type, errp)) {
        return false;
    }
    memset(vec->src[0].lane, channel, sizeof(vec->src[0].lane));
    vec->src[0].modifier = VEC_BITS(hi, 6, 5);
    return vec_mask(vec, VEC_BITS(lo, 3, 0), true, errp);
}

/*
 * A conditional VMOVC: the
 * destination takes source 1 where source 0 passes the test and source 2
 * elsewhere. With
 * TESTCCEXT, TESTCC selects LTZERO (non-zero AND negative) or
 * LTEZERO (zero OR negative), without it EQZERO or NEQZERO. Each lane tests
 * source 0's own channel: the instruction's one swizzle selects sources 1 and
 * 2 only. Sony lists InitialSetup's
 * 38c04d0051f03001 as cmov.ltzero.f32 i0.x, r6.x, o0.x, o2.x.
 */
static bool vec_decode_movc(uint32_t hi, uint32_t lo, SgxVecInsn *vec, Error **errp)
{
    const unsigned type = VEC_BITS(hi, 10, 8);
    const bool ext = VEC_BITS(hi, 22, 22), cc = VEC_BITS(hi, 7, 7);
    const uint8_t *lanes = usse_vec34_swizzle[VEC_BITS(hi, 6, 3)];

    *vec = (SgxVecInsn){
        .op = SGX_VEC_MOVC, .end = VEC_BITS(hi, 18, 18),
        .zero = ext == cc ? 1 : 2, .sign = ext, .crcomb_and = !(ext && cc),
    };
    if (!vec_predicate(vec, vec_predicate_generic[VEC_BITS(hi, 26, 24)], errp)) {
        return false;
    }
    /* RCNT, S0ULSEL and data types other than F16 and F32. */
    if (VEC_BITS(hi, 13, 12) || VEC_BITS(hi, 21, 21) || (type != 4 && type != 5)) {
        error_setg(errp, "conditional vector move modifiers not modelled");
        return false;
    }
    if (!vec_register(&vec->dest, vec_dest_bank[VEC_BITS(hi, 19, 19)][VEC_BITS(hi, 1, 0)],
                      VEC_BITS(lo, 23, 18), true, 128, type == 4, errp) ||
        !vec_register(&vec->src[0], vec_src0_bank[VEC_BITS(hi, 2, 2)], VEC_BITS(lo, 17, 12),
                      true, 128, type == 4, errp) ||
        !vec_register(&vec->src[1], vec_src_bank[VEC_BITS(hi, 17, 17)][VEC_BITS(lo, 31, 30)],
                      VEC_BITS(lo, 11, 6), true, 128, type == 4, errp) ||
        !vec_register(&vec->src[2], vec_src_bank[VEC_BITS(hi, 16, 16)][VEC_BITS(lo, 29, 28)],
                      VEC_BITS(lo, 5, 0), true, 128, type == 4, errp) ||
        !vec_mask(vec, VEC_BITS(lo, 27, 24), false, errp)) {
        return false;
    }
    for (unsigned lane = 0; lane < 4; lane++) {
        vec->src[0].lane[lane] = lane;
    }
    memcpy(vec->src[1].lane, lanes, sizeof(vec->src[1].lane));
    memcpy(vec->src[2].lane, lanes, sizeof(vec->src[2].lane));
    return true;
}

/*
 * VMOVC. RCNT repeats the move RCNT + 1 times, each
 * time on the next destination and source registers: Sony lists
 * 38801521c3080000, with RCNT 1, as mov.f32 o4.xy, sa0.xy and
 * mov.f32 o6.xy, sa2.xy. Repeats run in order, so one that reads a register an
 * earlier repeat wrote, or that passes FPINTERNAL or constants, is rejected.
 *
 * An SMLSI can replace source 1's increment with a swizzle, the offset each
 * iteration adds to the source register:
 * libpaf's fa10000201010e01 before 3880252183080080 moves sa4, sa5 and sa2.
 */
static unsigned vec_decode_move(uint32_t hi, uint32_t lo, const uint8_t *offsets,
                                SgxVecInsn vec[SGX_VEC_OPS], Error **errp)
{
    const unsigned type = VEC_BITS(hi, 10, 8), count = VEC_BITS(hi, 13, 12) + 1;
    const unsigned dest = VEC_BITS(lo, 23, 18), source = VEC_BITS(lo, 11, 6);
    SgxVecInsn move = { .op = SGX_VEC_MOV, .end = VEC_BITS(hi, 18, 18) };

    if (VEC_BITS(hi, 15, 14) == 1) {
        return vec_decode_movc(hi, lo, vec, errp) ? 1 : 0;
    }
    if (VEC_BITS(hi, 15, 14)) {
        error_setg(errp, "U8 conditional or reserved vector move not modelled");
        return 0;
    }
    if (!vec_predicate(&move, vec_predicate_generic[VEC_BITS(hi, 26, 24)], errp)) {
        return 0;
    }
    if (type != 4 && type != 5) {
        error_setg(errp, "vector move data type %u not modelled", type);
        return 0;
    }
    for (unsigned n = 0; n < count; n++) {
        vec[n] = move;
        if (!vec_register(&vec[n].dest, vec_dest_bank[VEC_BITS(hi, 19, 19)][VEC_BITS(hi, 1, 0)],
                          dest + n, true, 128, type == 4, errp) ||
            !vec_register(&vec[n].src[0],
                          vec_src_bank[VEC_BITS(hi, 17, 17)][VEC_BITS(lo, 31, 30)],
                          source + (offsets ? offsets[n] : n), true, 128, type == 4,
                          errp) ||
            !vec_lanes(&vec[n].src[0], usse_vec34_swizzle[VEC_BITS(hi, 6, 3)], errp) ||
            !vec_mask(&vec[n], VEC_BITS(lo, 27, 24), false, errp)) {
            return 0;
        }
        if (count == 1) {
            break;
        }
        if (dest + n > 63 || source + (offsets ? offsets[n] : n) > 63 || vec[n].dest.bank >= SGX_VEC_INTERNAL ||
            vec[n].src[0].bank >= SGX_VEC_INTERNAL) {
            error_setg(errp, "repeated vector move through FPINTERNAL or constants not modelled");
            return 0;
        }
        /* A register's lanes span its two words, and z and w reach into the next. */
        for (unsigned k = 0; k < n; k++) {
            if (vec[k].dest.bank == vec[n].src[0].bank &&
                vec[k].dest.number + 2 > vec[n].src[0].number &&
                vec[n].src[0].number + 4 > vec[k].dest.number) {
                error_setg(errp, "repeated vector move reads an earlier repeat's destination");
                return 0;
            }
        }
    }
    return count;
}

/*
 * An F32 unified-store destination holds two lanes in its register pair; mask bits 2 and 3 write
 * nothing. On the DevKit a mask-0xf U8 unpack into r16 wrote r16 and
 * r17 (bytes 0 and 1 / 255) and left r18-r21 alone.
 */
static unsigned pack_mask(const SgxVecInsn *vec, unsigned mask, unsigned dest)
{
    return dest == PCK_F32 && vec->dest.bank != SGX_VEC_INTERNAL ? mask & 3 : mask;
}

/*
 * VPCK between float formats selects a source channel for each destination
 * lane. An F32 unified-store source takes x and y from source 1 and z and w
 * from source 2; source 2 is decoded only when a written lane selects z or w,
 * as libpaf's pack.f16.f32 of x alone encodes it as an immediate. An FPINTERNAL
 * source 1 holds all four lanes: the lighting pass's pack.f16.f32 pa0.xyzw,
 * i0.xyzw carries source 2 as the assembler's unused-source immediate.
 * The assembler rejects a GPI source 2 only after a
 * unified-store source 1.
 */
static bool vec_decode_pack(uint32_t hi, uint32_t lo, SgxVecInsn *vec, Error **errp)
{
    const unsigned source = VEC_BITS(hi, 11, 9), dest = VEC_BITS(hi, 8, 6);
    /* An F32 or S16 source's lane x is x, then the pair's second register (lo bit 7). */
    const unsigned select[4] = {
        source == PCK_F32 || source == PCK_S16 ? VEC_BITS(lo, 0, 0) | VEC_BITS(lo, 7, 7) << 1 :
                                                 VEC_BITS(lo, 1, 0),
        VEC_BITS(lo, 17, 16), VEC_BITS(lo, 15, 14), VEC_BITS(lo, 20, 19),
    };
    const bool float_source = source == PCK_F16 || source == PCK_F32;
    const bool byte_dest = dest == PCK_U8 || dest == PCK_S8 || dest == PCK_O8;
    /*
     * S8 and S16 to F32 without SCALE under mask x, as a vertex program unpacks byte and
     * short integer attributes. On the DevKit the bytes
     * ff 01 7f 80 unpacked to -1, 1, 127 and -128 (as U8 to 255, 1, 127 and 128), the halves
     * 7fff 8000 0003 fffe of a register pair to 32767, -32768, 3 and -2, and the destination
     * pair's second word kept its sentinel. Other masks, SCALE and F16 are not measured.
     */
    const bool signed_unpack = (source == PCK_S8 || source == PCK_S16) && dest == PCK_F32 &&
                               !VEC_BITS(lo, 18, 18) && VEC_BITS(hi, 5, 2) == 1;
    bool split, second = false;

    if (!vec_predicate(vec, vec_predicate_generic[VEC_BITS(hi, 26, 24)], errp)) {
        return false;
    }
    if (VEC_BITS(hi, 15, 12)) {
        error_setg(errp, "repeated vector instruction not modelled");
        return false;
    }
    if (!(source == PCK_U8 && (dest == PCK_F16 || dest == PCK_F32)) && !signed_unpack &&
        !(float_source && (dest == PCK_F16 || dest == PCK_F32 || dest == PCK_S16 ||
                           byte_dest))) {
        error_setg(errp, "vector pack format %u to %u not modelled", source, dest);
        return false;
    }
    /*
     * A float source packed into normalised bytes: pack.s8.f16.scl and
     * pack.o8.f16.scl in a game's fragment programs. Scaled, it is a
     * whole-vector conversion with a sparse swizzle, as for U8 below.
     * Unscaled, the hardware converts two channels and writes the converted
     * data to both halves of the destination:
     * on the DevKit F32 3, 200, 7 and 300
     * packed to U8 as 0xc803c803, with or without USE1 bit 21. Each lane rounds to the nearest integer and
     * saturates to 0..255 here, which the integral values measured do not show.
     * Only F32 to U8 with a full mask was measured; the rest fails closed.
     */
    if (float_source && byte_dest) {
        const bool unscaled = !VEC_BITS(lo, 18, 18);

        if (unscaled &&
            (dest != PCK_U8 || source != PCK_F32 || VEC_BITS(hi, 5, 2) != 15)) {
            error_setg(errp, "unscaled pack to 8-bit integers other than F32 to U8 under a "
                       "full mask not measured");
            return false;
        }
        vec->op = SGX_VEC_MOV;
        vec->end = VEC_BITS(hi, 18, 18);
        if (!vec_register(&vec->dest, vec_dest_bank[VEC_BITS(hi, 19, 19)][VEC_BITS(hi, 1, 0)],
                          VEC_BITS(lo, 27, 21), false, 128, false, errp)) {
            return false;
        }
        if (vec->dest.bank == SGX_VEC_INTERNAL) {
            error_setg(errp, "8-bit pack into FPINTERNAL not modelled");
            return false;
        }
        /* Mask bits name bytes. */
        vec->dest.norm8 = unscaled ? SGX_VEC_NORM8_U8_INT :
                          dest == PCK_U8 ? SGX_VEC_NORM8_U8 :
                          dest == PCK_S8 ? SGX_VEC_NORM8_S8 : SGX_VEC_NORM8_O8;
        if (!vec_mask(vec, VEC_BITS(hi, 5, 2), true, errp) ||
            !vec_register(&vec->src[0], vec_src_bank[VEC_BITS(hi, 17, 17)][VEC_BITS(lo, 31, 30)],
                          VEC_BITS(lo, 13, 8), true, 128, source == PCK_F16, errp)) {
            return false;
        }
        /* The replicated form converts the lanes x and y select into bytes 2 and 3 too. */
        const unsigned lanes[4] = {
            select[0], select[1], unscaled ? select[0] : select[2],
            unscaled ? select[1] : select[3],
        };

        split = source == PCK_F32 && vec->src[0].bank != SGX_VEC_INTERNAL;
        for (unsigned lane = 0; lane < 4; lane++) {
            second |= split && lanes[lane] >= 2 && (vec->mask & (1u << lane));
        }
        if (second &&
            !vec_register(&vec->src[1], vec_src_bank[VEC_BITS(hi, 16, 16)][VEC_BITS(lo, 29, 28)],
                          VEC_BITS(lo, 6, 1), true, 128, false, errp)) {
            return false;
        }
        for (unsigned lane = 0; lane < 4; lane++) {
            if (split && lanes[lane] >= 2) {
                vec->source[lane] = 1;
                vec->src[1].lane[lane] = lanes[lane] - 2;
            } else {
                vec->src[0].lane[lane] = lanes[lane];
            }
        }
        return true;
    }
    /*
     * A U8 source is one unified-store word of four bytes under an undoubled
     * source 1 number, and with SCALE each byte reads as
     * byte / 255 through a sparse swizzle. A
     * colour program unpacks its colour attribute with 40a0018ea0c70202 and
     * 40a4018ea0850200: o6.xy from pa4.zw, then o4.xy from pa4.xy.
     */
    if (source != PCK_U8 && VEC_BITS(lo, 18, 18)) {
        error_setg(errp, "scaled float pack not modelled");
        return false;
    }
    /*
     * S16: each lane a signed 16-bit integer where
     * F16 has its halves. On the DevKit F32 3.0, -2.0, 40000.0 and -40000.0 packed to 3,
     * 0xfffe, 0x7fff and 0x8000 under mask x, the destination's upper half kept, from a
     * temporary and from i0, predicated or not. Rounding of
     * a fraction is not measured; nearest is taken, the only mode SGX543 has.
     */
    /* Mask xy (G4) and mask x (vpck_int) both wrote lane x alone. */
    if (source == PCK_U8 && !VEC_BITS(lo, 18, 18) &&
        (dest != PCK_F32 || (VEC_BITS(hi, 5, 2) != 3 && VEC_BITS(hi, 5, 2) != 1))) {
        error_setg(errp, "unscaled U8 unpack form not measured");
        return false;
    }
    vec->op = SGX_VEC_MOV;
    vec->end = VEC_BITS(hi, 18, 18);
    if (!vec_register(&vec->dest, vec_dest_bank[VEC_BITS(hi, 19, 19)][VEC_BITS(hi, 1, 0)],
                      VEC_BITS(lo, 27, 21), false, 128, dest == PCK_F16 || dest == PCK_S16,
                      errp) ||
        !vec_mask(vec, pack_mask(vec, VEC_BITS(hi, 5, 2), dest), true, errp) ||
        !vec_register(&vec->src[0], vec_src_bank[VEC_BITS(hi, 17, 17)][VEC_BITS(lo, 31, 30)],
                      source == PCK_U8 || source == PCK_S8 ? VEC_BITS(lo, 13, 7) :
                                                             VEC_BITS(lo, 13, 8),
                      source != PCK_U8 && source != PCK_S8, 128,
                      source == PCK_F16 || source == PCK_S16, errp)) {
        return false;
    }
    /*
     * F32 to F16 saturates: 262016 packed to 0x7bff, the largest finite half, not to
     * infinity. An infinite source is not measured and stays one.
     */
    vec->dest.half_saturate = source == PCK_F32 && dest == PCK_F16;
    if (dest == PCK_S16) {
        if (vec->dest.bank == SGX_VEC_INTERNAL) {
            error_setg(errp, "S16 pack into FPINTERNAL not modelled");
            return false;
        }
        vec->dest.s16 = true;
    }
    if (source == PCK_U8 || source == PCK_S8 || source == PCK_S16) {
        if (vec->src[0].bank == SGX_VEC_INTERNAL || vec->src[0].bank == SGX_VEC_CONSTANT) {
            error_setg(errp, "integer unpack from bank %u not modelled", vec->src[0].bank);
            return false;
        }
    }
    if (source == PCK_S16) {
        vec->src[0].integer = SGX_VEC_INTEGER_S16;
    }
    if (source == PCK_U8 || source == PCK_S8) {
        vec->src[0].u8 = true;
        vec->src[0].u8_unscaled = !VEC_BITS(lo, 18, 18);
        vec->src[0].integer = source == PCK_S8 ? SGX_VEC_INTEGER_S8 : SGX_VEC_INTEGER_NONE;
        if (vec->src[0].u8_unscaled) {
            vec->mask = 1;
        }
    }
    split = source == PCK_F32 && vec->src[0].bank != SGX_VEC_INTERNAL;
    for (unsigned lane = 0; lane < 4; lane++) {
        second |= split && select[lane] >= 2 && (vec->mask & (1u << lane));
    }
    if (second &&
        !vec_register(&vec->src[1], vec_src_bank[VEC_BITS(hi, 16, 16)][VEC_BITS(lo, 29, 28)],
                      VEC_BITS(lo, 6, 1), true, 128, false, errp)) {
        return false;
    }
    for (unsigned lane = 0; lane < 4; lane++) {
        if (split && select[lane] >= 2) {
            vec->source[lane] = 1;
            vec->src[1].lane[lane] = select[lane] - 2;
        } else {
            vec->src[0].lane[lane] = select[lane];
        }
    }
    return true;
}

/*
 * Dual-issue swizzles, by vec4, then extended. They
 * differ from the single-issue sets; vec3 w lanes are never read.
 */
static const uint8_t vec_dual_swizzle[2][2][16][4] = {
    {
        {
            VEC_SW(X, X, X, X), VEC_SW(Y, Y, Y, X), VEC_SW(Z, Z, Z, X), VEC_SW(W, W, W, X),
            VEC_SW(X, Y, Z, X), VEC_SW(Y, Z, W, X), VEC_SW(X, X, Y, X), VEC_SW(X, Y, X, X),
            VEC_SW(Y, Y, X, X), VEC_SW(Y, Y, Z, X), VEC_SW(Z, X, Y, X), VEC_SW(X, Z, Y, X),
            VEC_SW(ZERO, ZERO, ZERO, X), VEC_SW(HALF, HALF, HALF, X),
            VEC_SW(ONE, ONE, ONE, X), VEC_SW(TWO, TWO, TWO, X),
        }, {
            VEC_SW(X, Y, Y, X), VEC_SW(Y, X, Y, X), VEC_SW(X, X, Z, X), VEC_SW(Y, X, X, X),
            VEC_SW(X, Y, ZERO, X), VEC_SW(X, ONE, ZERO, X), VEC_SW(X, Z, Y, X),
            VEC_SW(Y, Z, X, X), VEC_SW(Z, Y, X, X), VEC_SW(Z, Z, Y, X),
            VEC_SW(X, Y, ONE, X), VEC_UNDEFINED, VEC_UNDEFINED, VEC_UNDEFINED,
            VEC_UNDEFINED, VEC_UNDEFINED,
        },
    }, {
        {
            VEC_SW(X, X, X, X), VEC_SW(Y, Y, Y, Y), VEC_SW(Z, Z, Z, Z), VEC_SW(W, W, W, W),
            VEC_SW(X, Y, Z, W), VEC_SW(Y, Z, W, W), VEC_SW(X, Y, Z, Z), VEC_SW(X, X, Y, Z),
            VEC_SW(X, Y, X, Y), VEC_SW(X, Y, W, Z), VEC_SW(Z, X, Y, W), VEC_SW(Z, W, Z, W),
            VEC_SW(ZERO, ZERO, ZERO, ZERO), VEC_SW(HALF, HALF, HALF, HALF),
            VEC_SW(ONE, ONE, ONE, ONE), VEC_SW(TWO, TWO, TWO, TWO),
        }, {
            VEC_SW(Y, Z, X, W), VEC_SW(Z, W, X, Y), VEC_SW(X, Z, W, Y), VEC_SW(Y, Y, W, W),
            VEC_SW(W, Y, Z, W), VEC_SW(W, Z, W, Z), VEC_SW(X, Y, Z, X), VEC_SW(Z, Z, W, W),
            VEC_SW(X, W, Z, X), VEC_SW(Y, Y, Y, X), VEC_SW(Y, Y, Y, Z), VEC_SW(Z, W, Z, W),
            VEC_SW(Y, Z, X, Z), VEC_SW(X, X, Y, Y), VEC_SW(X, Z, W, W), VEC_SW(X, Y, Z, ONE),
        },
    },
};

/* Dual-issue source slots: the unified store and FPINTERNAL operands GPI0..GPI2. */
enum { DV_U, DV_G0, DV_G1, DV_G2 };
#define DV_INVALID { VEC_NONE }

/*
 * The dual-issue source maps:
 * the slot of each source by operation source counts and SRCCFG.
 */
static const uint8_t vec_dual_primary[3][4][3] = {
    { { DV_U }, { DV_G0 }, { DV_G1 }, { DV_G2 } },
    { { DV_U, DV_G1 }, { DV_G0, DV_U }, { DV_G0, DV_G1 }, DV_INVALID },
    {
        { DV_U, DV_G1, DV_G2 }, { DV_G0, DV_U, DV_G2 }, { DV_G0, DV_G1, DV_U },
        { DV_G0, DV_G1, DV_G2 },
    },
};
static const uint8_t vec_dual_secondary[3][3][4][3] = {
    {
        { { DV_G0 }, { DV_U }, { DV_U }, { DV_U } },
        { { DV_G0, DV_G1 }, { DV_U, DV_G1 }, { DV_G0, DV_U }, { DV_G0, DV_U } },
        {
            { DV_G0, DV_G1, DV_G2 }, { DV_U, DV_G1, DV_G2 }, { DV_G0, DV_U, DV_G2 },
            { DV_G0, DV_U, DV_G1 },
        },
    }, {
        { { DV_G0 }, { DV_G1 }, { DV_U }, DV_INVALID },
        { { DV_G0, DV_G2 }, { DV_G1, DV_G2 }, { DV_G2, DV_U }, DV_INVALID },
        { DV_INVALID, DV_INVALID, DV_INVALID, DV_INVALID },
    }, {
        { { DV_G0 }, { DV_G1 }, { DV_G2 }, { DV_U } },
        { DV_INVALID, DV_INVALID, DV_INVALID, DV_INVALID },
        { DV_INVALID, DV_INVALID, DV_INVALID, DV_INVALID },
    },
};

typedef struct VecDualOp {
    uint8_t op, sources;    /* no sources: reserved */
    bool vector_source;     /* sources read lanewise and count register pairs */
    bool vector_result;     /* otherwise one lane, counting single registers */
} VecDualOp;

/*
 * The dual-issue operation codes, which OP2 shares: VMAD, VDP,
 * VSSQ, VMUL, VADD, VMOV, FRSQ, FRCP, then FMAD, FADD, FMUL, FSUBFLR, FEXP and
 * FLOG. OP2's standard code 0 is reserved.
 */
static const VecDualOp vec_dual_ops[2][8] = {
    {
        { SGX_VEC_MAD, 3, true, true }, { SGX_VEC_DOT, 2, true, false },
        { SGX_VEC_DOT, 1, true, false }, { SGX_VEC_MUL, 2, true, true },
        { SGX_VEC_ADD, 2, true, true }, { SGX_VEC_MOV, 1, true, true },
        { SGX_VEC_RSQ, 1, false, false }, { SGX_VEC_RCP, 1, false, false },
    }, {
        { SGX_VEC_MAD, 3, false, false }, { SGX_VEC_ADD, 2, false, false },
        { SGX_VEC_MUL, 2, false, false }, { SGX_VEC_FRC, 2, false, false },
        { SGX_VEC_EXP, 1, false, false }, { SGX_VEC_LOG, 1, false, false },
    },
};

static bool vec_dual_source(uint32_t hi, uint32_t lo, bool vec4, unsigned sources1,
                            const VecDualOp *op, unsigned slot, SgxVecOperand *src,
                            Error **errp)
{
    unsigned swizzle = 4;       /* identity */
    bool extended = false;

    switch (slot) {
    case DV_U:
        if (!vec_register(src, vec_src_bank[0][VEC_BITS(lo, 31, 30)], VEC_BITS(lo, 6, 0),
                          op->vector_source, op->vector_source ? 256 : 128,
                          VEC_BITS(hi, 21, 21), errp)) {
            return false;
        }
        /* With fewer than two OP1 sources, GPI2NUM's bits are USSWIZEXT and USABS. */
        src->modifier = (VEC_BITS(hi, 15, 15) ? SGX_VEC_NEGATE : 0) |
                        (sources1 < 2 && VEC_BITS(lo, 14, 14) ? SGX_VEC_ABS : 0);
        swizzle = VEC_BITS(hi, 19, 16);
        extended = sources1 < 2 && VEC_BITS(lo, 15, 15);
        break;
    case DV_G0:
        *src = (SgxVecOperand){ .bank = SGX_VEC_INTERNAL, .number = VEC_BITS(lo, 11, 10) };
        swizzle = VEC_BITS(hi, 9, 6);
        break;
    case DV_G1:
        *src = (SgxVecOperand){
            .bank = SGX_VEC_INTERNAL, .number = VEC_BITS(lo, 13, 12),
            .modifier = VEC_BITS(hi, 26, 26) ? SGX_VEC_NEGATE : 0,
        };
        swizzle = VEC_BITS(hi, 5, 2);
        extended = VEC_BITS(hi, 20, 20);
        break;
    default:
        *src = (SgxVecOperand){
            .bank = SGX_VEC_INTERNAL, .number = sources1 >= 2 ? VEC_BITS(lo, 15, 14) : 2,
        };
        break;
    }
    if (!vec_lanes(src, vec_dual_swizzle[vec4][extended][swizzle], errp)) {
        return false;
    }
    if (!op->vector_source) {
        memset(src->lane, src->lane[0], sizeof(src->lane));
    }
    return true;
}

/*
 * DVEC3/DVEC4: two
 * operations, one writing FPINTERNAL register GPIDNUM and the other the
 * unified-store destination, as DCFG_PRIWRITETOUS assigns them. Sources are
 * the unified store and GPI0..GPI2. Scalar operations read the first lane of
 * their swizzle. A unified-store destination writes xy for vector results and
 * x for scalar ones, or xyz(w) when it aliases FPINTERNAL. DVEC_F16
 * formats the unified-store operands as F16 without changing register units,
 * so the implied masks double in lanes: xyzw for a vector result and xy for a
 * scalar one.
 *
 * Nothing states the order of the two operations. Paired operations appear
 * not to depend on each other, and the lighting pass pairs
 * exp.f32 i2.x, i0.x with mul.f32 pa0.x, i2.x, sa89.x, whose i2.x is the
 * earlier value: both read their sources before either writes. Other scalar
 * results into more than lane x and overlapping destinations appear in no
 * program and are rejected. A DVEC3 F16 vector result into the unified store
 * writes all four 16-bit channels; lane w is
 * computed like the others, which is inferred: a vec3 operation has no
 * documented w. A game's frontend raster pass has one (20a4210090350082). An F16 unified-store scalar result is the exception: its one 32-bit
 * register holds lanes x and y, and like every scalar result
 * the value fills each lane it writes. A game's lighting pass writes a VSSQ.f16
 * into a unified-store register this way. So is a scalar result into one GPIDNUM lane
 * other than x, the lane GPIWMSK names: a game's 32x32 F32 pass writes a dot
 * product into i2.y. And so is a scalar result whose unified-store destination
 * aliases FPINTERNAL, which writes xyz(w) like any result there: a game's
 * frontend skinning pass pairs one with a GPI write (20807800df8900a2).
 */
static bool vec_decode_dual(uint32_t hi, uint32_t lo, SgxVecInsn vec[2], Error **errp)
{
    const bool vec4 = VEC_BITS(hi, 31, 27) == 0x05, wide = VEC_BITS(hi, 22, 22);
    const bool f16 = VEC_BITS(hi, 21, 21);
    const unsigned op2 = VEC_BITS(lo, 20, 18), config = VEC_BITS(lo, 17, 16);
    const VecDualOp *ops[2] = {
        /* DVEC3 bit 22 is OP1EXT, DVEC4 bit 22 WMSKW. */
        &vec_dual_ops[!vec4 && wide][VEC_BITS(hi, 14, 12)],
        &vec_dual_ops[VEC_BITS(hi, 11, 11)][op2],
    };
    SgxVecInsn shared = { .predicate = -1 };
    const uint8_t *slots[2];

    if (!ops[0]->sources || !ops[1]->sources || (!VEC_BITS(hi, 11, 11) && !op2)) {
        error_setg(errp, "reserved dual-issue vector operation");
        return false;
    }
    slots[0] = vec_dual_primary[ops[0]->sources - 1][config];
    slots[1] = vec_dual_secondary[ops[0]->sources - 1][ops[1]->sources - 1][config];
    if (slots[0][0] == VEC_NONE || slots[1][0] == VEC_NONE) {
        error_setg(errp, "invalid dual-issue source configuration %u", config);
        return false;
    }
    if (!vec_predicate(&shared, vec_predicate_short[VEC_BITS(hi, 25, 24)], errp)) {
        return false;
    }
    for (unsigned n = 0; n < 2; n++) {
        const VecDualOp *op = ops[n];
        SgxVecInsn *insn = &vec[n];

        *insn = (SgxVecInsn){
            .op = op->op, .dot_lanes = vec4 ? 4 : 3,
            .predicate = shared.predicate, .negate_predicate = shared.negate_predicate,
        };
        if (VEC_BITS(hi, 10, 10) == !n) {
            if (!vec_register(&insn->dest, vec_dest_bank[0][VEC_BITS(hi, 1, 0)],
                              VEC_BITS(lo, 27, 21), op->vector_result,
                              op->vector_result ? 256 : 128, f16, errp)) {
                return false;
            }
            insn->mask = insn->dest.bank == SGX_VEC_INTERNAL ? (vec4 ? 15 : 7) :
                         op->vector_result ? (f16 ? 15 : 3) : (f16 ? 3 : 1);
        } else {
            insn->dest = (SgxVecOperand){
                .bank = SGX_VEC_INTERNAL, .number = VEC_BITS(lo, 29, 28),
            };
            insn->mask = VEC_BITS(lo, 9, 7) | (vec4 && wide ? 8 : 0);
        }
        if (!op->vector_result && insn->mask != 1 &&
            !(insn->mask == 3 && f16 && VEC_BITS(hi, 10, 10) == !n &&
              insn->dest.bank != SGX_VEC_INTERNAL) &&
            !(VEC_BITS(hi, 10, 10) == !n && insn->dest.bank == SGX_VEC_INTERNAL) &&
            !(VEC_BITS(hi, 10, 10) != !n && is_power_of_2(insn->mask))) {
            error_setg(errp, "dual-issue scalar result into lanes 0x%x not modelled",
                       insn->mask);
            return false;
        }
        for (unsigned k = 0; k < op->sources; k++) {
            if (!vec_dual_source(hi, lo, vec4, ops[0]->sources, op, slots[n][k],
                                 &insn->src[k], errp)) {
                return false;
            }
        }
        if (op->op == SGX_VEC_DOT && op->sources == 1) {
            insn->src[1] = insn->src[0];        /* VSSQ */
        }
    }
    if (vec[0].dest.bank == vec[1].dest.bank && vec[0].dest.number == vec[1].dest.number &&
        (vec[0].mask & vec[1].mask)) {
        error_setg(errp, "overlapping dual-issue destinations not modelled");
        return false;
    }
    return true;
}

/* Calls check for each source lane an operation reads, as vec_compute() reads them. */
static bool vec_each_read(const SgxVecInsn *vec,
                          bool (*check)(const SgxVecOperand *op, unsigned lane, void *opaque,
                                        Error **errp),
                          void *opaque, Error **errp)
{
    for (unsigned lane = 0; lane < 4; lane++) {
        if (!(vec->mask & (1u << lane))) {
            continue;
        }
        switch (vec->op) {
        case SGX_VEC_MOV:
            if (!check(&vec->src[vec->source[lane]], lane, opaque, errp)) {
                return false;
            }
            break;
        case SGX_VEC_DOT:
            for (unsigned k = 0; k < vec->dot_lanes; k++) {
                if (!check(&vec->src[0], k, opaque, errp) ||
                    !check(&vec->src[1], k, opaque, errp)) {
                    return false;
                }
            }
            break;
        case SGX_VEC_RSQ:
        case SGX_VEC_RCP:
        case SGX_VEC_LOG:
        case SGX_VEC_EXP:
            if (!check(&vec->src[0], lane, opaque, errp)) {
                return false;
            }
            break;
        default:
            if (!check(&vec->src[0], lane, opaque, errp) ||
                !check(&vec->src[1], lane, opaque, errp) ||
                ((vec->op == SGX_VEC_MAD || vec->op == SGX_VEC_MOVC) &&
                 !check(&vec->src[2], lane, opaque, errp))) {
                return false;
            }
            break;
        }
    }
    return true;
}

/* A zero test and a sign test; an absent test passes. */
static bool vec_condition(unsigned zero, unsigned sign, bool crcomb_and, float value)
{
    const bool zero_pass = !zero || (zero == 1) == (value == 0.0f);
    const bool sign_pass = !sign || (sign == 1) == !!signbit(value);

    return crcomb_and ? zero_pass && sign_pass : zero_pass || sign_pass;
}

static bool vec_bank_read(const SgxVecOperand *op, unsigned lane, void *opaque, Error **errp)
{
    if (op->bank == VEC_NONE && op->lane[lane] < CH_ZERO) {
        error_setg(errp, "vector register bank not modelled");
        return false;
    }
    return true;
}

unsigned sgx_vec_decode(uint64_t insn, SgxVecInsn vec[SGX_VEC_OPS], Error **errp)
{
    return sgx_vec_decode_moe(insn, NULL, vec, errp);
}

bool sgx_moe_decode(uint64_t insn, uint8_t offsets[SGX_VEC_OPS], bool *swizzle, Error **errp)
{
    const uint32_t hi = insn >> 32, lo = insn;

    if ((hi >> 27) != 0x1f || VEC_BITS(hi, 21, 20) != 1) {
        return false;
    }
    /* SMLSI without REGDAT; NOSCHED (bit 18) does not change what it sets. */
    if (VEC_BITS(hi, 26, 24) != 2 || VEC_BITS(hi, 19, 19)) {
        error_setg(errp, "MOE control other than SMLSI not modelled");
        return true;
    }
    /* The register limits (bits 15..4) only bound the repeats; all unset here. */
    if ((hi & 0xfffd) || (lo & 0xff0000ff) != 0x01000001 ||
        (!(hi & 2) && (lo & 0x00ffff00) != 0x00010100) || VEC_BITS(lo, 23, 16) != 1) {
        error_setg(errp, "SMLSI increments other than a source 1 swizzle not modelled");
        return true;
    }
    *swizzle = hi & 2;
    for (unsigned n = 0; n < SGX_VEC_OPS; n++) {
        offsets[n] = *swizzle ? (lo >> (8 + n * 2)) & 3 : n;
    }
    return true;
}

unsigned sgx_vec_decode_moe(uint64_t insn, const uint8_t *offsets,
                            SgxVecInsn vec[SGX_VEC_OPS], Error **errp)
{
    const uint32_t hi = insn >> 32, lo = insn;
    unsigned count;

    vec[0] = (SgxVecInsn){ .predicate = -1 };
    switch (hi >> 27) {
    case 0x00:
        count = vec_decode_mad(hi, lo, vec, errp);
        break;
    case 0x01:
    case 0x02:
        count = vec_decode_nonmad(hi, lo, (hi >> 27) == 0x02, vec, errp);
        break;
    case 0x03:
        count = vec_decode_single(hi, lo, vec, errp);
        break;
    case 0x04:
    case 0x05:
        count = vec_decode_dual(hi, lo, vec, errp) ? 2 : 0;
        break;
    case 0x06:
        count = vec_decode_complex(hi, lo, vec, errp);
        break;
    case 0x07:
        count = vec_decode_move(hi, lo, offsets, vec, errp);
        break;
    case 0x08:
        count = vec_decode_pack(hi, lo, vec, errp);
        break;
    default:
        error_setg(errp, "not a vector instruction");
        return 0;
    }
    /*
     * Other decoders reject their repeat counts, so what they decode runs once:
     * iteration 0, whose source 1 moves by the swizzle's first offset. An offset of
     * 0 changes nothing. A game's vertex program runs a VPCK straight after the
     * repeated move its SMLSI swizzles by 0, 2, 3.
     */
    if (offsets && (hi >> 27) != 0x07 && offsets[0]) {
        error_setg(errp, "instruction under an SMLSI swizzle offset %u not modelled",
                   offsets[0]);
        return 0;
    }
    /*
     * A lane that selects a constant reads no register, so its operand may name
     * a bank that is not modelled. Sony lists 0883118190568001, whose source 1
     * is in the extended immediate bank, as mul.f32 o2.xy, {1, 1}, {1, 1}.
     */
    for (unsigned n = 0; n < count; n++) {
        if (vec[n].dest.bank == VEC_NONE) {
            error_setg(errp, "vector register bank not modelled");
            return 0;
        }
        if (!vec_each_read(&vec[n], vec_bank_read, NULL, errp)) {
            return 0;
        }
    }
    return count;
}

/*
 * IEEE binary16 to float, exactly: a normal half rebiases its exponent (15 to 127), a
 * subnormal one is its mantissa times 2^-24, and every NaN is the quiet NaN.
 */
static float vec_from_half(uint16_t half)
{
    const unsigned exponent = (half >> 10) & 31, mantissa = half & 1023;
    uint32_t bits = (uint32_t)(half & 0x8000) << 16;
    float value;

    if (exponent == 31) {
        bits |= mantissa ? 0x7fc00000 : 0x7f800000;
    } else if (exponent) {
        bits |= (exponent + 112) << 23 | mantissa << 13;
    } else {
        value = mantissa * 0x1p-24f;
        return half & 0x8000 ? -value : value;
    }
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/*
 * IEEE binary16 conversion: nearest, ties to even, overflowing to infinity, NaN
 * to the quiet 0x7e00. Integer arithmetic on the bits (the texture decode converts
 * every texel through here): a subnormal result is the FPU's own rounding of the
 * magnitude added to 0.5, whose unit in the last place is 2^-24; a normal one
 * rebiases the exponent and rounds the 13 dropped bits, a carry moving into the
 * exponent. Checked against the frexpf/nearbyintf form over all 2^32 inputs; the
 * two differ only at the infinities, which that form turned into -65504.
 */
static uint16_t vec_to_half(float value)
{
    uint32_t bits, magnitude;

    memcpy(&bits, &value, sizeof(bits));
    const uint16_t sign = (bits >> 16) & 0x8000;

    magnitude = bits & 0x7fffffff;
    if (magnitude > 0x7f800000) {
        return sign | 0x7e00;
    }
    if (magnitude >= 0x477ff000) {          /* 65520 and up round to infinity */
        return sign | 0x7c00;
    }
    if (magnitude < 0x38800000) {           /* under 2^-14: a subnormal half */
        float sum;
        uint32_t sum_bits;

        memcpy(&sum, &magnitude, sizeof(sum));
        sum += 0.5f;
        memcpy(&sum_bits, &sum, sizeof(sum_bits));
        return sign | (sum_bits - 0x3f000000);
    }
    magnitude += 0xc8000fffu + ((magnitude >> 13) & 1);    /* -112 << 23, round */
    return sign | (magnitude >> 13);
}

/* An FPCONSTANT lane: F32 x and y are the entry's words, F16 lanes their halves. */
static bool vec_constant_value(const SgxVecOperand *op, unsigned channel, float *value,
                               Error **errp)
{
    uint32_t bits;

    if (op->number >= ARRAY_SIZE(vec_constant[0]) || (!op->f16 && channel > CH_Y)) {
        error_setg(errp, "FPCONSTANT %u channel %u not modelled", op->number, channel);
        return false;
    }
    bits = vec_constant[op->f16 ? channel / 2 : channel][op->number];
    if (op->f16) {
        *value = vec_from_half(bits >> (channel & 1 ? 16 : 0));
    } else {
        memcpy(value, &bits, sizeof(*value));
    }
    return true;
}

static bool vec_read(const SgxVecOperand *op, unsigned lane, const SgxVecRegisters *regs,
                     float *value, Error **errp)
{
    const unsigned channel = op->lane[lane];
    uint32_t bits;

    if (channel >= CH_ZERO) {
        *value = usse_constant[channel];
    } else if (op->bank == SGX_VEC_CONSTANT) {
        if (!vec_constant_value(op, channel, value, errp)) {
            return false;
        }
    } else {
        unsigned word;

        switch (op->bank) {
        case SGX_VEC_INTERNAL:
            bits = regs->internal[op->number * 4 + channel];
            break;
        default:
            word = op->number + (op->u8 ? 0 : op->f16 ? channel / 2 : channel);
            if (word >= regs->words[op->bank]) {
                error_setg(errp, "vector read beyond unified-store word %u", word);
                return false;
            }
            bits = regs->bank[op->bank][word];
            break;
        }
        if (op->u8) {
            unsigned byte = (bits >> (channel * 8)) & 0xff;

            *value = op->integer == SGX_VEC_INTEGER_S8 ? (float)(int8_t)byte :
                     op->u8_unscaled ? (float)byte : byte / 255.0f;
        } else if (op->integer == SGX_VEC_INTEGER_S16) {
            *value = (float)(int16_t)(bits >> (channel & 1 ? 16 : 0));
        } else if (op->f16 && op->bank != SGX_VEC_INTERNAL) {
            *value = vec_from_half(bits >> (channel & 1 ? 16 : 0));
        } else {
            memcpy(value, &bits, sizeof(*value));
        }
    }
    if (op->modifier & SGX_VEC_ABS) {
        *value = fabsf(*value);
    }
    if (op->modifier & SGX_VEC_NEGATE) {
        *value = -*value;
    }
    return true;
}

/* SGX_VEC_NORM8_*: nearest, ties away from zero; the hardware's tie direction is unknown. */
static uint8_t vec_norm8_byte(unsigned norm8, float value)
{
    const float low = norm8 == SGX_VEC_NORM8_U8 ? 0.0f : -1.0f;

    if (norm8 == SGX_VEC_NORM8_U8_INT) {
        return isnan(value) ? 0 : (uint8_t)roundf(fminf(fmaxf(value, 0.0f), 255.0f));
    }
    value = isnan(value) ? 0.0f : fminf(fmaxf(value, low), 1.0f);
    switch (norm8) {
    case SGX_VEC_NORM8_U8:
        return (uint8_t)roundf(value * 255.0f);
    case SGX_VEC_NORM8_S8:
        return (uint8_t)(int8_t)roundf(value * 127.0f);
    default:
        return (uint8_t)roundf((value + 1.0f) * 127.5f);
    }
}

/* A VPCK S16 lane: nearest, saturated; NaN, which was not measured, gives 0. */
static uint16_t vec_s16(float value)
{
    return isnan(value) ? 0 : (uint16_t)(int16_t)roundf(fminf(fmaxf(value, -32768.0f), 32767.0f));
}

/* A VPCK F32 to F16 lane: a finite value beyond the largest half saturates to it. */
static float vec_half_saturate(float value)
{
    return !isfinite(value) ? value : fminf(fmaxf(value, -65504.0f), 65504.0f);
}

static bool vec_write(const SgxVecOperand *op, unsigned lane, float value,
                      SgxVecRegisters *regs, Error **errp)
{
    const unsigned word = op->number + (op->norm8 ? 0 : op->f16 ? lane / 2 : lane);
    uint32_t bits, *target;

    memcpy(&bits, &value, sizeof(bits));
    if (op->bank == SGX_VEC_INTERNAL) {
        regs->internal[op->number * 4 + lane] = bits;
        return true;
    }
    if (word >= regs->words[op->bank]) {
        error_setg(errp, "vector write beyond unified-store word %u", word);
        return false;
    }
    target = &regs->bank[op->bank][word];
    if (op->norm8) {
        const unsigned shift = lane * 8;

        target = &regs->bank[op->bank][op->number];
        *target = (*target & ~(UINT32_C(0xff) << shift)) |
                  (uint32_t)vec_norm8_byte(op->norm8, value) << shift;
    } else if (op->f16) {
        const unsigned shift = lane & 1 ? 16 : 0;

        *target = (*target & ~(UINT32_C(0xffff) << shift)) |
                  (uint32_t)(op->s16 ? vec_s16(value) :
                             vec_to_half(op->half_saturate ? vec_half_saturate(value) : value))
                  << shift;
    } else {
        *target = bits;
    }
    return true;
}

static __attribute__((noinline)) float vec_min(float first, float second)
{
    return fminf(first, second);
}

static __attribute__((noinline)) float vec_max(float first, float second)
{
    return fmaxf(first, second);
}

/* The written lanes of one decoded operation. */
static bool vec_compute(const SgxVecInsn *vec, const SgxVecRegisters *regs, float *result,
                        Error **errp)
{
    for (unsigned lane = 0; lane < 4; lane++) {
        float a, b, c = 0.0f;
        unsigned source;

        if (!(vec->mask & (1u << lane))) {
            continue;
        }
        switch (vec->op) {
        case SGX_VEC_MOV:
            if (!vec_read(&vec->src[vec->source[lane]], lane, regs, &result[lane], errp)) {
                return false;
            }
            break;
        case SGX_VEC_MOVC:
            if (!vec_read(&vec->src[0], lane, regs, &a, errp)) {
                return false;
            }
            source = vec_condition(vec->zero, vec->sign, vec->crcomb_and, a) ? 1 : 2;
            if (!vec_read(&vec->src[source], lane, regs, &result[lane], errp)) {
                return false;
            }
            break;
        case SGX_VEC_DOT:
            for (unsigned k = 0; k < vec->dot_lanes; k++) {
                if (!vec_read(&vec->src[0], k, regs, &a, errp) ||
                    !vec_read(&vec->src[1], k, regs, &b, errp)) {
                    return false;
                }
                result[lane] = k ? result[lane] + a * b : a * b;
            }
            break;
        case SGX_VEC_RSQ:
        case SGX_VEC_RCP:
        case SGX_VEC_LOG:
        case SGX_VEC_EXP:
            if (!vec_read(&vec->src[0], lane, regs, &a, errp)) {
                return false;
            }
            result[lane] = vec->op == SGX_VEC_RSQ ? 1.0f / sqrtf(a) :
                           vec->op == SGX_VEC_RCP ? 1.0f / a :
                           vec->op == SGX_VEC_LOG ? log2f(a) : exp2f(a);
            break;
        default:
            if (!vec_read(&vec->src[0], lane, regs, &a, errp) ||
                !vec_read(&vec->src[1], lane, regs, &b, errp) ||
                (vec->op == SGX_VEC_MAD && !vec_read(&vec->src[2], lane, regs, &c, errp))) {
                return false;
            }
            result[lane] = vec->op == SGX_VEC_MAD ? a * b + c :
                           vec->op == SGX_VEC_MUL ? a * b :
                           vec->op == SGX_VEC_ADD ? a + b :
                           vec->op == SGX_VEC_MIN ? vec_min(a, b) :
                           vec->op == SGX_VEC_MAX ? vec_max(a, b) : a - floorf(b);
            break;
        }
    }
    return true;
}

bool sgx_vec_execute(const SgxVecInsn *vec, unsigned count, SgxVecRegisters *regs,
                     Error **errp)
{
    float result[SGX_VEC_OPS][4] = { { 0 } };

    assert(count && count <= SGX_VEC_OPS);
    for (unsigned n = 0; n < count; n++) {
        if (!vec_compute(&vec[n], regs, result[n], errp)) {
            return false;
        }
    }
    for (unsigned n = 0; n < count; n++) {
        for (unsigned lane = 0; lane < 4; lane++) {
            if ((vec[n].mask & (1u << lane)) &&
                !vec_write(&vec[n].dest, lane, result[n][lane], regs, errp)) {
                return false;
            }
        }
    }
    return true;
}

enum {
    SGX_VEC_LANE_CONSTANT, SGX_VEC_LANE_F32, SGX_VEC_LANE_F16, SGX_VEC_LANE_U8,
    SGX_VEC_LANE_U8_UNSCALED, SGX_VEC_LANE_NORM8, SGX_VEC_LANE_S8, SGX_VEC_LANE_S16_SOURCE,
    SGX_VEC_LANE_F16_SATURATE, SGX_VEC_LANE_S16,   /* writes: vec_half_saturate, vec_s16 */
};

/* How vec_read() reads lane of op, or false where it fails. */
static bool vec_plan_read(const SgxVecOperand *op, unsigned lane, const unsigned words[4],
                          SgxVecLane *r)
{
    const unsigned channel = op->lane[lane];

    *r = (SgxVecLane){ .modifier = op->modifier };
    if (channel >= CH_ZERO || op->bank == SGX_VEC_CONSTANT) {
        float value = channel >= CH_ZERO ? usse_constant[channel] : 0;

        if (channel < CH_ZERO && !vec_constant_value(op, channel, &value, NULL)) {
            return false;
        }
        if (op->modifier & SGX_VEC_ABS) {
            value = fabsf(value);
        }
        if (op->modifier & SGX_VEC_NEGATE) {
            value = -value;
        }
        r->kind = SGX_VEC_LANE_CONSTANT;
        r->value = value;
        return true;
    }
    if (op->bank == SGX_VEC_INTERNAL) {
        if (op->number * 4 + channel >= 16) {
            return false;
        }
        r->base = 4;
        r->word = op->number * 4 + channel;
    } else if (op->bank < SGX_VEC_INTERNAL) {
        const unsigned word = op->number + (op->u8 ? 0 : op->f16 ? channel / 2 : channel);

        if (word >= words[op->bank]) {
            return false;
        }
        r->base = op->bank;
        r->word = word;
    } else {
        return false;
    }
    if (op->u8) {
        r->kind = op->integer == SGX_VEC_INTEGER_S8 ? SGX_VEC_LANE_S8 :
                  op->u8_unscaled ? SGX_VEC_LANE_U8_UNSCALED : SGX_VEC_LANE_U8;
        r->shift = channel * 8;
    } else if (op->integer == SGX_VEC_INTEGER_S16) {
        r->kind = SGX_VEC_LANE_S16_SOURCE;
        r->shift = channel & 1 ? 16 : 0;
    } else if (op->f16 && op->bank != SGX_VEC_INTERNAL) {
        r->kind = SGX_VEC_LANE_F16;
        r->shift = channel & 1 ? 16 : 0;
    } else {
        r->kind = SGX_VEC_LANE_F32;
    }
    return true;
}

/* How vec_write() writes lane of op, or false where it fails. */
static bool vec_plan_write(const SgxVecOperand *op, unsigned lane, const unsigned words[4],
                           SgxVecLane *w)
{
    const unsigned word = op->number + (op->norm8 ? 0 : op->f16 ? lane / 2 : lane);

    *w = (SgxVecLane){ .kind = SGX_VEC_LANE_F32 };
    if (op->bank == SGX_VEC_INTERNAL) {
        if (op->number * 4 + lane >= 16) {
            return false;
        }
        w->base = 4;
        w->word = op->number * 4 + lane;
        return true;
    }
    if (op->bank >= SGX_VEC_INTERNAL || word >= words[op->bank]) {
        return false;
    }
    w->base = op->bank;
    w->word = word;
    if (op->norm8) {
        w->kind = SGX_VEC_LANE_NORM8;
        w->modifier = op->norm8;
        w->shift = lane * 8;
    } else if (op->f16) {
        w->kind = op->s16 ? SGX_VEC_LANE_S16 :
                  op->half_saturate ? SGX_VEC_LANE_F16_SATURATE : SGX_VEC_LANE_F16;
        w->shift = lane & 1 ? 16 : 0;
    }
    return true;
}

bool sgx_vec_plan(const SgxVecInsn *vec, unsigned count, const unsigned words[4],
                  SgxVecPlan *plan)
{
    memset(plan, 0, sizeof(*plan));
    plan->count = count;
    for (unsigned n = 0; n < count; n++) {
        const SgxVecInsn *v = &vec[n];
        typeof(plan->op[0]) *o = &plan->op[n];

        o->op = v->op;
        o->mask = v->mask;
        memcpy(o->source, v->source, sizeof(o->source));
        o->dot_lanes = v->dot_lanes;
        o->zero = v->zero;
        o->sign = v->sign;
        o->crcomb_and = v->crcomb_and;
        for (unsigned lane = 0; lane < 4; lane++) {
            unsigned reads = 0;

            if (!(v->mask & (1u << lane))) {
                continue;
            }
            if (!vec_plan_write(&v->dest, lane, words, &o->dest[lane])) {
                return false;
            }
            switch (v->op) {
            case SGX_VEC_MOV:
                reads = 1u << v->source[lane];
                break;
            case SGX_VEC_MOVC:
            case SGX_VEC_MAD:
                reads = 7;
                break;
            case SGX_VEC_DOT:
                /* Lanes 0 to dot_lanes - 1 of both, whichever lane is written. */
                for (unsigned k = 0; k < v->dot_lanes; k++) {
                    if (!vec_plan_read(&v->src[0], k, words, &o->src[0][k]) ||
                        !vec_plan_read(&v->src[1], k, words, &o->src[1][k])) {
                        return false;
                    }
                }
                break;
            case SGX_VEC_RSQ:
            case SGX_VEC_RCP:
            case SGX_VEC_LOG:
            case SGX_VEC_EXP:
                reads = 1;
                break;
            default:
                reads = 3;
                break;
            }
            for (unsigned k = 0; k < 3; k++) {
                if ((reads & (1u << k)) &&
                    !vec_plan_read(&v->src[k], lane, words, &o->src[k][lane])) {
                    return false;
                }
            }
        }
    }
    return true;
}

static inline float vec_run_read(const SgxVecLane *r, uint32_t *const regs[5])
{
    uint32_t bits;
    float value;

    if (r->kind == SGX_VEC_LANE_CONSTANT) {
        return r->value;
    }
    bits = regs[r->base][r->word];
    switch (r->kind) {
    case SGX_VEC_LANE_U8:
        value = ((bits >> r->shift) & 0xff) / 255.0f;
        break;
    case SGX_VEC_LANE_U8_UNSCALED:
        value = (float)((bits >> r->shift) & 0xff);
        break;
    case SGX_VEC_LANE_S8:
        value = (float)(int8_t)(bits >> r->shift);
        break;
    case SGX_VEC_LANE_S16_SOURCE:
        value = (float)(int16_t)(bits >> r->shift);
        break;
    case SGX_VEC_LANE_F16:
        value = vec_from_half(bits >> r->shift);
        break;
    default:
        memcpy(&value, &bits, sizeof(value));
        break;
    }
    if (r->modifier & SGX_VEC_ABS) {
        value = fabsf(value);
    }
    if (r->modifier & SGX_VEC_NEGATE) {
        value = -value;
    }
    return value;
}

void sgx_vec_run(const SgxVecPlan *plan, uint32_t *const regs[5])
{
    float result[SGX_VEC_OPS][4] = { { 0 } };

    for (unsigned n = 0; n < plan->count; n++) {
        const typeof(plan->op[0]) *o = &plan->op[n];

        for (unsigned lane = 0; lane < 4; lane++) {
            float a, b, c;

            if (!(o->mask & (1u << lane))) {
                continue;
            }
            switch (o->op) {
            case SGX_VEC_MOV:
                result[n][lane] = vec_run_read(&o->src[o->source[lane]][lane], regs);
                break;
            case SGX_VEC_MOVC:
                a = vec_run_read(&o->src[0][lane], regs);
                result[n][lane] = vec_run_read(&o->src[vec_condition(o->zero, o->sign,
                                                                     o->crcomb_and, a) ? 1 : 2]
                                                      [lane], regs);
                break;
            case SGX_VEC_DOT:
                for (unsigned k = 0; k < o->dot_lanes; k++) {
                    a = vec_run_read(&o->src[0][k], regs);
                    b = vec_run_read(&o->src[1][k], regs);
                    result[n][lane] = k ? result[n][lane] + a * b : a * b;
                }
                break;
            case SGX_VEC_RSQ:
                result[n][lane] = 1.0f / sqrtf(vec_run_read(&o->src[0][lane], regs));
                break;
            case SGX_VEC_RCP:
                result[n][lane] = 1.0f / vec_run_read(&o->src[0][lane], regs);
                break;
            case SGX_VEC_LOG:
                result[n][lane] = log2f(vec_run_read(&o->src[0][lane], regs));
                break;
            case SGX_VEC_EXP:
                result[n][lane] = exp2f(vec_run_read(&o->src[0][lane], regs));
                break;
            default:
                a = vec_run_read(&o->src[0][lane], regs);
                b = vec_run_read(&o->src[1][lane], regs);
                switch (o->op) {
                case SGX_VEC_MAD:
                    c = vec_run_read(&o->src[2][lane], regs);
                    result[n][lane] = a * b + c;
                    break;
                case SGX_VEC_MUL:
                    result[n][lane] = a * b;
                    break;
                case SGX_VEC_ADD:
                    result[n][lane] = a + b;
                    break;
                case SGX_VEC_MIN:
                    result[n][lane] = vec_min(a, b);
                    break;
                case SGX_VEC_MAX:
                    result[n][lane] = vec_max(a, b);
                    break;
                default:
                    result[n][lane] = a - floorf(b);
                    break;
                }
                break;
            }
        }
    }
    for (unsigned n = 0; n < plan->count; n++) {
        const typeof(plan->op[0]) *o = &plan->op[n];

        for (unsigned lane = 0; lane < 4; lane++) {
            const SgxVecLane *w = &o->dest[lane];
            const float value = result[n][lane];
            uint32_t *target, bits;

            if (!(o->mask & (1u << lane))) {
                continue;
            }
            target = &regs[w->base][w->word];
            switch (w->kind) {
            case SGX_VEC_LANE_NORM8:
                *target = (*target & ~(UINT32_C(0xff) << w->shift)) |
                          (uint32_t)vec_norm8_byte(w->modifier, value) << w->shift;
                break;
            case SGX_VEC_LANE_F16:
                *target = (*target & ~(UINT32_C(0xffff) << w->shift)) |
                          (uint32_t)vec_to_half(value) << w->shift;
                break;
            case SGX_VEC_LANE_F16_SATURATE:
                *target = (*target & ~(UINT32_C(0xffff) << w->shift)) |
                          (uint32_t)vec_to_half(vec_half_saturate(value)) << w->shift;
                break;
            case SGX_VEC_LANE_S16:
                *target = (*target & ~(UINT32_C(0xffff) << w->shift)) |
                          (uint32_t)vec_s16(value) << w->shift;
                break;
            default:
                memcpy(&bits, &value, sizeof(bits));
                *target = bits;
                break;
            }
        }
    }
}

bool sgx_vec_plan_writes_sa(const SgxVecPlan *plan)
{
    for (unsigned n = 0; n < plan->count; n++) {
        for (unsigned lane = 0; lane < 4; lane++) {
            if ((plan->op[n].mask & (1u << lane)) &&
                plan->op[n].dest[lane].base == SGX_VEC_SECONDARY) {
                return true;
            }
        }
    }
    return false;
}

/* Four instances' lanes: the same operations lane by lane as their scalar forms above. */
typedef float VecF4 __attribute__((vector_size(16)));
typedef uint32_t VecU4 __attribute__((vector_size(16)));
typedef int32_t VecI4 __attribute__((vector_size(16)));
typedef _Float16 VecH4 __attribute__((vector_size(8)));
typedef uint16_t VecU16x4 __attribute__((vector_size(8)));

/*
 * vec_from_half() of four halves in the low bits of each word: IEEE conversion is exact,
 * and every NaN becomes the quiet NaN with its sign.
 */
static inline VecF4 vec_from_half4(VecU4 half)
{
#if defined(__aarch64__) || defined(__F16C__)
    const VecU16x4 narrow = __builtin_convertvector(half & 0xffff, VecU16x4);
    const VecU4 nan = (VecU4)((half & 0x7c00) == 0x7c00) & (VecU4)((half & 0x3ff) != 0);
    VecH4 h;
    VecF4 value;
    VecU4 bits;

    memcpy(&h, &narrow, sizeof(h));
    value = __builtin_convertvector(h, VecF4);
    memcpy(&bits, &value, sizeof(bits));
    bits = (bits & ~nan) | ((((half & 0x8000) << 16) | 0x7fc00000) & nan);
    memcpy(&value, &bits, sizeof(value));
    return value;
#else
    const VecU4 sign = (half & 0x8000) << 16;
    const VecU4 exponent = half & 0x7c00;
    const VecU4 mantissa = half & 0x3ff;
    const VecU4 small = (VecU4)(exponent == 0);
    const VecU4 special = (VecU4)(exponent == 0x7c00);
    const VecU4 nan = (VecU4)(mantissa != 0);
    const VecF4 subnormal = __builtin_convertvector((VecI4)mantissa, VecF4) * 0x1p-24f;
    VecU4 bits, subnormal_bits;
    VecF4 value;

    memcpy(&subnormal_bits, &subnormal, sizeof(subnormal_bits));
    bits = (((half & 0x7fff) << 13) + 0x38000000) & ~(small | special);
    bits |= subnormal_bits & small;
    bits |= (0x7f800000 | (nan & 0x00400000)) & special;
    bits |= sign;
    memcpy(&value, &bits, sizeof(value));
    return value;
#endif
}

/*
 * vec_to_half() of four floats: IEEE conversion rounds to nearest, ties to even, and
 * overflows to infinity; every NaN becomes 0x7e00 with its sign.
 */
static inline VecU4 vec_to_half4(VecF4 value)
{
#if defined(__aarch64__) || defined(__F16C__)
    const VecH4 h = __builtin_convertvector(value, VecH4);
    VecU16x4 narrow;
    VecU4 bits, half, nan;

    memcpy(&narrow, &h, sizeof(narrow));
    half = __builtin_convertvector(narrow, VecU4);
    memcpy(&bits, &value, sizeof(bits));
    nan = (VecU4)((bits & 0x7fffffff) > 0x7f800000);
    return (half & ~nan) | ((((bits >> 16) & 0x8000) | 0x7e00) & nan);
#else
    VecU4 bits, small_bits;
    VecF4 small_value;

    memcpy(&bits, &value, sizeof(bits));
    const VecU4 magnitude = bits & 0x7fffffff;
    const VecU4 sign = (bits >> 16) & 0x8000;
    const VecU4 small = (VecU4)(magnitude < 0x38800000);
    const VecU4 overflow = (VecU4)(magnitude >= 0x477ff000);
    const VecU4 nan = (VecU4)(magnitude > 0x7f800000);
    const VecU4 rounded = (magnitude + 0xc8000fff + ((magnitude >> 13) & 1)) >> 13;
    const VecU4 small_magnitude = magnitude & small;

    memcpy(&small_value, &small_magnitude, sizeof(small_value));
    small_value += 0.5f;
    memcpy(&small_bits, &small_value, sizeof(small_bits));
    small_bits -= 0x3f000000;
    const VecU4 finite = (rounded & ~small) | (small_bits & small);
    const VecU4 half = (finite & ~overflow) | (overflow & 0x7c00);

    return sign | (half & ~nan) | (nan & 0x7e00);
#endif
}

void sgx_half_to_float4(const uint16_t half[4], float value[4])
{
    const VecF4 v = vec_from_half4((VecU4){ half[0], half[1], half[2], half[3] });

    memcpy(value, &v, sizeof(v));
}

void sgx_float_to_half4(const float value[4], uint16_t half[4])
{
    VecF4 v;
    VecU4 h;

    memcpy(&v, value, sizeof(v));
    h = vec_to_half4(v);
    for (unsigned k = 0; k < 4; k++) {
        half[k] = h[k];
    }
}

static inline VecF4 vec_run4_read(const SgxVecLane *r, uint32_t *const regs[5],
                                  const uint32_t *sa)
{
    VecU4 bits;
    VecF4 value;

    if (r->kind == SGX_VEC_LANE_CONSTANT) {
        return (VecF4){ r->value, r->value, r->value, r->value };
    }
    if (r->base == SGX_VEC_SECONDARY) {
        bits = (VecU4){ sa[r->word], sa[r->word], sa[r->word], sa[r->word] };
    } else {
        memcpy(&bits, &regs[r->base][r->word * 4], sizeof(bits));
    }
    switch (r->kind) {
    case SGX_VEC_LANE_U8:
        value = __builtin_convertvector((bits >> r->shift) & 0xff, VecF4) / 255.0f;
        break;
    case SGX_VEC_LANE_U8_UNSCALED:
        value = __builtin_convertvector((bits >> r->shift) & 0xff, VecF4);
        break;
    case SGX_VEC_LANE_S8:
        value = __builtin_convertvector((VecI4)(bits << (24 - r->shift)) >> 24, VecF4);
        break;
    case SGX_VEC_LANE_S16_SOURCE:
        value = __builtin_convertvector((VecI4)(bits << (16 - r->shift)) >> 16, VecF4);
        break;
    case SGX_VEC_LANE_F16:
        value = vec_from_half4(bits >> r->shift);
        break;
    default:
        memcpy(&value, &bits, sizeof(value));
        break;
    }
    /* fabsf and negation: the sign bit alone, NaNs included. */
    if (r->modifier & (SGX_VEC_ABS | SGX_VEC_NEGATE)) {
        memcpy(&bits, &value, sizeof(bits));
        if (r->modifier & SGX_VEC_ABS) {
            bits &= 0x7fffffff;
        }
        if (r->modifier & SGX_VEC_NEGATE) {
            bits ^= 0x80000000;
        }
        memcpy(&value, &bits, sizeof(value));
    }
    return value;
}

void sgx_vec_run4(const SgxVecPlan *plan, uint32_t *const regs[5], const uint32_t *sa,
                  unsigned mask)
{
    VecF4 result[SGX_VEC_OPS][4] = { { { 0 } } };

    for (unsigned n = 0; n < plan->count; n++) {
        const typeof(plan->op[0]) *o = &plan->op[n];

        for (unsigned lane = 0; lane < 4; lane++) {
            VecF4 a, b, c, r;

            if (!(o->mask & (1u << lane))) {
                continue;
            }
            switch (o->op) {
            case SGX_VEC_MOV:
                r = vec_run4_read(&o->src[o->source[lane]][lane], regs, sa);
                break;
            case SGX_VEC_MOVC:
                a = vec_run4_read(&o->src[0][lane], regs, sa);
                b = vec_run4_read(&o->src[1][lane], regs, sa);
                c = vec_run4_read(&o->src[2][lane], regs, sa);
                for (unsigned k = 0; k < 4; k++) {
                    r[k] = vec_condition(o->zero, o->sign, o->crcomb_and, a[k]) ? b[k] : c[k];
                }
                break;
            case SGX_VEC_DOT:
                r = (VecF4){ 0 };
                for (unsigned k = 0; k < o->dot_lanes; k++) {
                    a = vec_run4_read(&o->src[0][k], regs, sa);
                    b = vec_run4_read(&o->src[1][k], regs, sa);
                    r = k ? r + a * b : a * b;
                }
                break;
            case SGX_VEC_RSQ:
                a = vec_run4_read(&o->src[0][lane], regs, sa);
                for (unsigned k = 0; k < 4; k++) {
                    a[k] = sqrtf(a[k]);
                }
                r = 1.0f / a;
                break;
            case SGX_VEC_RCP:
                r = 1.0f / vec_run4_read(&o->src[0][lane], regs, sa);
                break;
            case SGX_VEC_LOG:
            case SGX_VEC_EXP:
                a = vec_run4_read(&o->src[0][lane], regs, sa);
                for (unsigned k = 0; k < 4; k++) {
                    r[k] = o->op == SGX_VEC_LOG ? log2f(a[k]) : exp2f(a[k]);
                }
                break;
            default:
                a = vec_run4_read(&o->src[0][lane], regs, sa);
                b = vec_run4_read(&o->src[1][lane], regs, sa);
                switch (o->op) {
                case SGX_VEC_MAD:
                    c = vec_run4_read(&o->src[2][lane], regs, sa);
                    r = a * b + c;
                    break;
                case SGX_VEC_MUL:
                    r = a * b;
                    break;
                case SGX_VEC_ADD:
                    r = a + b;
                    break;
                case SGX_VEC_MIN:
                    for (unsigned k = 0; k < 4; k++) {
                        r[k] = vec_min(a[k], b[k]);
                    }
                    break;
                case SGX_VEC_MAX:
                    for (unsigned k = 0; k < 4; k++) {
                        r[k] = vec_max(a[k], b[k]);
                    }
                    break;
                default:
                    for (unsigned k = 0; k < 4; k++) {
                        r[k] = a[k] - floorf(b[k]);
                    }
                    break;
                }
                break;
            }
            result[n][lane] = r;
        }
    }
    for (unsigned n = 0; n < plan->count; n++) {
        const typeof(plan->op[0]) *o = &plan->op[n];

        for (unsigned lane = 0; lane < 4; lane++) {
            const SgxVecLane *w = &o->dest[lane];
            uint32_t *target;

            if (!(o->mask & (1u << lane))) {
                continue;
            }
            target = &regs[w->base][w->word * 4];
            if (w->kind == SGX_VEC_LANE_F16) {
                const VecU4 half = vec_to_half4(result[n][lane]);

                for (unsigned k = 0; k < 4; k++) {
                    if (mask & (1u << k)) {
                        target[k] = (target[k] & ~(UINT32_C(0xffff) << w->shift)) |
                                    half[k] << w->shift;
                    }
                }
                continue;
            }
            for (unsigned k = 0; k < 4; k++) {
                const float value = result[n][lane][k];

                if (!(mask & (1u << k))) {
                    continue;
                }
                if (w->kind == SGX_VEC_LANE_NORM8) {
                    target[k] = (target[k] & ~(UINT32_C(0xff) << w->shift)) |
                                (uint32_t)vec_norm8_byte(w->modifier, value) << w->shift;
                } else if (w->kind == SGX_VEC_LANE_F16_SATURATE ||
                           w->kind == SGX_VEC_LANE_S16) {
                    target[k] = (target[k] & ~(UINT32_C(0xffff) << w->shift)) |
                                (uint32_t)(w->kind == SGX_VEC_LANE_S16 ? vec_s16(value) :
                                           vec_to_half(vec_half_saturate(value)))
                                << w->shift;
                } else {
                    memcpy(&target[k], &value, sizeof(value));
                }
            }
        }
    }
}

/*
 * Texture samples
 *
 * SMP: the result goes to the temporary
 * or PA words at an undoubled destination number, and the coordinate, state
 * and LOD sources count doubled units in eight-bit ranges. Only UV (2D) and UVS
 * (a cube map direction) samples of F32 or F16 coordinates
 * with an F16 or F32 result are modelled; vertex_read()
 * rejects F16 coordinates in vertex tasks. A game's lighting pass reads a BC1
 * cube map at an F16 direction.
 */
static bool smp_decode(uint64_t insn, SmpInsn *smp, Error **errp)
{
    /* Source 0's standard banks and, with S0BEXT, its extended ones. */
    static const uint8_t coord_bank[2][2] = {
        { SGX_VEC_TEMP, SGX_VEC_PRIMARY }, { SGX_VEC_OUTPUT, SGX_VEC_SECONDARY },
    };
    const uint32_t hi = insn >> 32, lo = insn;
    const unsigned fconv = VEC_BITS(hi, 15, 14);

    *smp = (SmpInsn){
        .dest_bank = VEC_BITS(hi, 7, 7) ? SGX_VEC_PRIMARY : SGX_VEC_TEMP,
        .dest = VEC_BITS(lo, 27, 21),
        .f32 = fconv == 3,
        .lod_mode = VEC_BITS(hi, 9, 8),
        .drc = VEC_BITS(hi, 1, 0),
    };
    if (VEC_BITS(hi, 31, 27) != 0x1c) {
        error_setg(errp, "not a texture sample");
        return false;
    }
    if (VEC_BITS(hi, 26, 24)) {
        error_setg(errp, "predicated texture sample not modelled");
        return false;
    }
    /*
     * SYNCSTART, MINPACK, the repeat count and the raw-sample mode. RMSKCNT
     * (13..12) is two bits; SGX543 has no SMP repeat mask,
     * so it counts samples less one whatever RCNTSEL (bit 21)
     * says, and 0 is the single sample every compiler emits. An SMP writes whole
     * results: there is no masked or partial form to decode.
     */
    if (VEC_BITS(hi, 20, 19) || VEC_BITS(hi, 13, 12) || VEC_BITS(hi, 6, 5)) {
        error_setg(errp, "texture sample modifiers 0x%08x not modelled", hi & 0x00183060);
        return false;
    }
    /* FCONV: 0 NONE (the texel's own format), 1 reserved, 2 F16, 3 F32. */
    if (fconv == 1) {
        error_setg(errp, "texture sample with the reserved FCONV 1");
        return false;
    }
    if (VEC_BITS(hi, 11, 10) == 0 || VEC_BITS(hi, 11, 10) == 3 || VEC_BITS(hi, 4, 3) > 1 ||
        fconv < 2) {
        error_setg(errp, "texture sample dimension %u, coordinate type %u or conversion %u "
                   "not modelled", VEC_BITS(hi, 11, 10), VEC_BITS(hi, 4, 3), fconv);
        return false;
    }
    if (!vec_register(&smp->coord, coord_bank[VEC_BITS(hi, 18, 18)][VEC_BITS(hi, 2, 2)],
                      VEC_BITS(lo, 20, 14), true, 256, VEC_BITS(hi, 4, 3) == 1, errp) ||
        !vec_register(&smp->state, vec_src_bank[VEC_BITS(hi, 17, 17)][VEC_BITS(lo, 31, 30)],
                      VEC_BITS(lo, 13, 7), true, 256, false, errp) ||
        (smp->lod_mode &&
         !vec_register(&smp->lod, vec_src_bank[VEC_BITS(hi, 16, 16)][VEC_BITS(lo, 29, 28)],
                       VEC_BITS(lo, 6, 0), true, 256, false, errp))) {
        return false;
    }
    if (smp->state.bank == VEC_NONE || (smp->lod_mode && smp->lod.bank == VEC_NONE)) {
        error_setg(errp, "texture sample source bank not modelled");
        return false;
    }
    smp->coord.lane[1] = CH_Y;
    smp->coord.lane[2] = CH_Z;
    smp->cube = VEC_BITS(hi, 11, 10) == 2;
    return true;
}

/*
 * Encodings with no defined hardware result.
 * The destination field is
 * undoubled, so an odd one encodes, though an F16 or F32 destination should be
 * aligned to 64 bits; the model still writes the
 * result words from there. DRCSEL is two bits and only DRC 0 and 1 exist;
 * the model's WDFs name 0 or 1, so a
 * result on DRC 2 or 3 is never waited for.
 */
static void smp_quirks(const uint64_t *code, unsigned index, const SmpInsn *smp)
{
    if (smp->dest & 1) {
        usse_quirk(code, index, USSE_QUIRK_SMP_ALIGN,
                   "SMP F16/F32 result at odd %s word %u; SGX543 wants it 64-bit aligned",
                   smp->dest_bank == SGX_VEC_PRIMARY ? "PA" : "temporary", smp->dest);
    }
    if (smp->drc > 1) {
        usse_quirk(code, index, USSE_QUIRK_SMP_DRC,
                   "SMP on DRC %u; SGX543 has only DRC 0 and 1", smp->drc);
    }
}

/*
 * Vertex tasks
 *
 * A vertex program is decoded once into operations, which every vertex then
 * runs on its own PA, temporary, output, FPINTERNAL and predicate state.
 * Decoding follows the words, lanes and predicates that instructions write
 * along every path, so a read of one that some path leaves unwritten fails
 * instead of producing a value.
 */
#define VERTEX_TEMPS 124        /* r124..r127 alias FPINTERNAL */

static const uint64_t vertex_prefix[5] = {
    0xf800094000000000, 0x48830282a00c0000, 0xe9833084a0000000,
    0xf920000000000000, 0xf804014000000000,
};

/*
 * A vector TEST with an F32 ALU operation:
 * source 1 with swizzle xyzw, source 2 with
 * xyzw or, with VSCOMP, xxxx, and zero and sign tests of the CHANCC channel
 * combined into a predicate. The tests' meaning:
 * GT_ZERO is NONZERO AND POSITIVE and SIGN_BIT_CLEAR is POSITIVE
 * alone, so the sign test reads the sign bit and an absent test is true.
 */
typedef struct VertexTest {
    SgxVecInsn alu;             /* the tested channel's operation, written nowhere */
    uint8_t channel, zero, sign, predicate;
    bool crcomb_and;
    bool f16;                   /* PREC_ALUFLOAT_F16: the sources hold half floats */
    uint8_t epred;              /* EPRED: 0 always, 1..4 p0..p3, 5 and 6 !p0 and !p1 */
} VertexTest;

static bool vertex_test_decode(uint64_t insn, VertexTest *test, Error **errp)
{
    static const uint8_t xyzw[4] = VEC_SW(X, Y, Z, W), xxxx[4] = VEC_SW(X, X, X, X);
    const uint32_t hi = insn >> 32, lo = insn;
    const unsigned aluop = VEC_BITS(lo, 17, 14);
    SgxVecInsn *alu = &test->alu;

    *test = (VertexTest){
        .alu = { .predicate = -1 },
        .channel = VEC_BITS(hi, 6, 4), .zero = VEC_BITS(hi, 9, 8), .sign = VEC_BITS(hi, 11, 10),
        .predicate = VEC_BITS(hi, 3, 2), .crcomb_and = VEC_BITS(hi, 7, 7),
        .f16 = !VEC_BITS(hi, 15, 15), .epred = VEC_BITS(hi, 26, 24),
    };
    /*
     * PNMOD4, SYNCSTART, RCNT, WBEN, and ALUSEL other than F32. ONCEONLY (bit 21) runs the
     * test once for the task's instances, for a test whose
     * predicate steers branches alone in a program without dynamic branches, so every
     * instance computes the same result and each instance here evaluates it itself.
     * psp2cgc's uint4 texture query tests a uniform so: 48a98a81d003800c, vsub p0 sa0.
     */
    if (VEC_BITS(hi, 26, 24) == 7 || VEC_BITS(hi, 20, 20) || VEC_BITS(hi, 13, 12) ||
        VEC_BITS(lo, 20, 18)) {
        error_setg(errp, "vector test modifiers not modelled");
        return false;
    }
    if (test->channel > 3 || test->zero == 3 || test->sign == 3) {
        error_setg(errp, "vector test channel combine %u or reserved test not modelled",
                   test->channel);
        return false;
    }
    switch (aluop) {
    case 2:     /* VADD */
    case 14:    /* VSUB: source 1 plus the negated source 2 */
        alu->op = SGX_VEC_ADD;
        break;
    case 9:
        alu->op = SGX_VEC_MIN;
        break;
    case 10:
        alu->op = SGX_VEC_MAX;
        break;
    case 13:
        alu->op = SGX_VEC_MUL;
        break;
    default:
        error_setg(errp, "vector test operation %u not modelled", aluop);
        return false;
    }
    alu->mask = 1u << test->channel;
    /* Doubled numbers in eight bits. */
    if (!vec_register(&alu->src[0], vec_src_bank[VEC_BITS(hi, 17, 17)][VEC_BITS(lo, 31, 30)],
                      VEC_BITS(lo, 13, 7), true, 256, test->f16, errp) ||
        !vec_register(&alu->src[1], vec_src_bank[VEC_BITS(hi, 16, 16)][VEC_BITS(lo, 29, 28)],
                      VEC_BITS(lo, 6, 0), true, 256, test->f16, errp)) {
        return false;
    }
    memcpy(alu->src[0].lane, xyzw, sizeof(xyzw));
    memcpy(alu->src[1].lane, VEC_BITS(hi, 14, 14) ? xxxx : xyzw, sizeof(xyzw));
    alu->src[0].modifier = VEC_BITS(hi, 18, 18) ? SGX_VEC_NEGATE : 0;  /* NEGATESRC1 */
    alu->src[1].modifier = aluop == 14 ? SGX_VEC_NEGATE : 0;
    return vec_each_read(alu, vec_bank_read, NULL, errp);
}

/* The vertex decoder evaluates F32 tests only. */
static bool vertex_f16_test(Error **errp)
{
    error_setg(errp, "vector test modifiers not modelled");
    return false;
}

/*
 * A scalar source of an integer TEST as its bits (seven-bit word numbers,
 * S1BEXT/S2BEXT select the extended banks). The one
 * special register modelled is global 16, BFCONTROL, whose bit 0 is set for a
 * back-facing primitive. The
 * host pipeline's frontFace agrees with the software ISP's front/back selection.
 */
static bool frag_test_source(FragmentState *f, unsigned bank, bool extended,
                             unsigned number, uint32_t *bits, Error **errp)
{
    static const uint8_t banks[4] = {
        SGX_VEC_TEMP, SGX_VEC_OUTPUT, SGX_VEC_PRIMARY, SGX_VEC_SECONDARY,
    };
    SpvModule *m = &f->m;
    uint8_t undefined;

    if (!extended) {
        if (!frag_load(f, banks[bank], number, bits, &undefined, errp)) {
            return false;
        }
        if (undefined) {
            error_setg(errp, "integer test of an undefined word");
            return false;
        }
        return true;
    }
    if (bank != 1 || number != (0x40 | 16)) {
        error_setg(errp, "integer test source bank %u number %u not modelled", bank, number);
        return false;
    }
    frag_bool(f);
    if (!f->front_facing) {
        f->front_facing = spv_variable(m, SPV_STORAGE_INPUT, f->type_bool);
        SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, f->front_facing,
                 SPV_DECORATION_BUILT_IN, SPV_BUILT_IN_FRONT_FACING);
    }
    *bits = SPV_OP(m, SPV_OP_SELECT, m->type_uint,
                   SPV_OP(m, SPV_OP_LOAD, f->type_bool, f->front_facing),
                   spv_constant(m, m->type_uint, 0), spv_constant(m, m->type_uint, 1));
    return true;
}

/*
 * A TEST on the I16 ALU (ALUSEL 1): ISUB16 or ISUBU16 of two scalar words, the
 * zero test on the low 16-bit channel. A game's two-sided foliage compares
 * BFCONTROL with an SA word: 488a01817006a803, isubu16 p0 = g16 - sa3 == 0.
 */
static bool frag_test_int(FragmentState *f, uint64_t insn, Error **errp)
{
    SpvModule *m = &f->m;
    const uint32_t hi = insn >> 32, lo = insn;
    const unsigned aluop = VEC_BITS(lo, 17, 14), zero = VEC_BITS(hi, 9, 8);
    uint32_t a, b, difference;

    /* EPRED, ONCEONLY, SYNCSTART, PREDMASK, the sign test, a channel other than 0, WBEN. */
    if (VEC_BITS(hi, 26, 24) || VEC_BITS(hi, 21, 20) || VEC_BITS(hi, 13, 10) ||
        VEC_BITS(hi, 6, 4) || VEC_BITS(lo, 20, 20) || (aluop != 7 && aluop != 10) ||
        zero == 3) {
        error_setg(errp, "integer test form not modelled");
        return false;
    }
    if (!frag_test_source(f, VEC_BITS(lo, 31, 30), VEC_BITS(hi, 17, 17), VEC_BITS(lo, 13, 7),
                          &a, errp) ||
        !frag_test_source(f, VEC_BITS(lo, 29, 28), VEC_BITS(hi, 16, 16), VEC_BITS(lo, 6, 0),
                          &b, errp)) {
        return false;
    }
    frag_bool(f);
    difference = SPV_OP(m, SPV_OP_BITWISE_AND, m->type_uint,
                        SPV_OP(m, SPV_OP_ISUB, m->type_uint, a, b),
                        spv_constant(m, m->type_uint, 0xffff));
    f->predicate[VEC_BITS(hi, 3, 2)] =
        !zero ? f->true_id :
        SPV_OP(m, zero == 1 ? SPV_OP_IEQUAL : SPV_OP_INOT_EQUAL, f->type_bool, difference,
               spv_constant(m, m->type_uint, 0));
    return true;
}

/*
 * A vector TEST in a fragment program, into a SPIR-V predicate. The GXM
 * compiler's alpha test (a game's punch-through foliage) compares the F16
 * alpha with its reference, VSUB pa2.x, sa2.x, and sets p1 where the
 * difference is zero or positive.
 */
static bool frag_test(FragmentState *f, uint64_t insn, Error **errp)
{
    SpvModule *m = &f->m;
    VertexTest test;
    uint32_t result[4] = { 0 }, condition;

    if (VEC_BITS((uint32_t)insn, 19, 18) == 1) {
        return frag_test_int(f, insn, errp);
    }
    if (!vertex_test_decode(insn, &test, errp) ||
        !frag_vec_compute(f, &test.alu, result, errp)) {
        return false;
    }
    if (!result[test.channel]) {
        error_setg(errp, "vector test of an undefined lane");
        return false;
    }
    frag_bool(f);
    condition = spv_condition(m, f->type_bool, f->true_id, test.zero, test.sign,
                              test.crcomb_and, result[test.channel]);
    /*
     * Under EPRED the test runs where the predicate holds and leaves its
     * destination elsewhere; one nothing wrote may take the new value. A game's
     * second alpha test (4a880905b0038201) is p1 vtst p1: p1 AND the new test.
     */
    if (test.epred && f->predicate[test.predicate]) {
        const unsigned source = (test.epred - 1) % 4;
        uint32_t run = f->predicate[source];

        if (!run) {
            error_setg(errp, "vector test predicated on unwritten p%u", source);
            return false;
        }
        if (test.epred > 4) {
            run = SPV_OP(m, SPV_OP_LOGICAL_NOT, f->type_bool, run);
        }
        condition = SPV_OP(m, SPV_OP_SELECT, f->type_bool, run, condition,
                           f->predicate[test.predicate]);
    }
    f->predicate[test.predicate] = condition;
    return true;
}

static bool vertex_test(const VertexTest *test, const SgxVecRegisters *regs, bool *predicate,
                        Error **errp)
{
    float result[4] = { 0 };

    /* EPRED (vertex_test_epred): where the predicate does not hold the destination stays. */
    if (test->epred && predicate[(test->epred - 1) % 4] == (test->epred > 4)) {
        return true;
    }
    if (!vec_compute(&test->alu, regs, result, errp)) {
        return false;
    }
    predicate[test->predicate] = vec_condition(test->zero, test->sign, test->crcomb_and,
                                               result[test->channel]);
    return true;
}

bool sgx_vec_test(uint64_t insn, const SgxVecRegisters *regs, unsigned *predicate,
                  bool *condition, Error **errp)
{
    VertexTest test;
    float result[4] = { 0 };

    if (!vertex_test_decode(insn, &test, errp) || !vec_compute(&test.alu, regs, result, errp)) {
        return false;
    }
    *predicate = test.predicate;
    *condition = vec_condition(test.zero, test.sign, test.crcomb_and, result[test.channel]);
    return true;
}

/*
 * A vector TESTMASK on the F32 ALU. It takes VTEST's fields apart
 * from CHANCC, whose bits 5:4 hold the mask type, PDST, and WBEN, which it sets. Its
 * destination is a doubled register at DST (bits 27:21) with the DBANK and DBEXT of the other
 * vector forms. NUMMASK (2) writes 1.0 where the test
 * holds and 0.0 where it fails. A vector test has the x mask for
 * each repeat, so without a repeat the test and the write are on x alone.
 * psp2cgc's float4 texture query picks its high lanes so, in its secondary program:
 * 7881caa29013800c, vtstmsk.num pa0 = pa0 - sp12.x > 0.
 * Not modelled: the byte and precision masks (types 0 and 1), F16 sources, repeats.
 */
bool sgx_vec_testmask(uint64_t insn, SgxVecRegisters *regs, Error **errp)
{
    const uint32_t hi = insn >> 32, lo = insn;
    /* Channel x, predicate 0 and no WBEN: the test as vertex_test_decode() reads it. */
    const uint64_t as_test = insn & ~((0x7cull << 32) | (1u << 20));
    VertexTest test;
    SgxVecOperand dest;
    float result[4] = { 0 };

    if (VEC_BITS(hi, 5, 4) != 2) {
        error_setg(errp, "vector test mask type %u not modelled", VEC_BITS(hi, 5, 4));
        return false;
    }
    if (!vertex_test_decode(as_test, &test, errp)) {
        return false;
    }
    if (test.f16 || test.epred) {
        error_setg(errp, "vector test mask of F16 sources or under EPRED not modelled");
        return false;
    }
    if (!vec_register(&dest, vec_dest_bank[VEC_BITS(hi, 19, 19)][VEC_BITS(hi, 1, 0)],
                      VEC_BITS(lo, 27, 21), true, 256, false, errp)) {
        return false;
    }
    if (dest.bank == VEC_NONE) {
        error_setg(errp, "vector test mask destination bank not modelled");
        return false;
    }
    memcpy(dest.lane, (const uint8_t[4])VEC_SW(X, Y, Z, W), sizeof(dest.lane));
    if (!vec_compute(&test.alu, regs, result, errp)) {
        return false;
    }
    return vec_write(&dest, 0, vec_condition(test.zero, test.sign, test.crcomb_and,
                                             result[0]) ? 1.0f : 0.0f, regs, errp);
}

/*
 * An LD of 32-bit words:
 * absolute addressing without increment, a unified-store
 * base in source 0 and an immediate offset in source 1, counted in words. A
 * fetch (no MOEEXPAND) moves RMSKCNT + 1 words to consecutive temporary or PA
 * words, starting one word past base + offset: the implicit pre-offset of the
 * microkernel's fetches (psp2-sgx-usse.c sgx_vldst). A load with MOEEXPAND and
 * no repeat reads the one word at base + offset: psp2cgc compiles big[0].x of a
 * uniform buffer whose LDST base is the buffer minus 4 into lda32 sa3, [sa0, 0x1]
 * (e8a30085a0600080), and big[1] to big[3] into lda32.fetch12 sa4, [sa0, 0x4].
 * As with a sample, the words are defined only after a WDF on the load's DRC.
 * SceShell's instanced vertex program loads uniforms with
 * lda32.fetch4 r0, [sa94, #0] (e8873004a0178000) and waits on drc0.
 */
typedef struct VertexLoad {
    SgxVecOperand base;         /* one word, read as an address */
    uint32_t offset;            /* bytes from the base to the first word */
    uint8_t dest_bank, dest, count, drc;
} VertexLoad;

typedef struct VertexOp {
    bool sample, copy, test, branch, load, planned;
    uint8_t count;              /* vector operations */
    uint8_t texture;            /* a sample's index into the program's textures */
    int8_t predicate;           /* a branch's p0..p3, or -1 */
    bool negate_predicate;
    unsigned target;            /* a branch's operation index */
    SgxVecInsn vec[SGX_VEC_OPS];
    SgxVecPlan plan;
    SmpInsn smp;
    UsseWordCopy word;
    VertexTest cmp;
    VertexLoad ld;
} VertexOp;

typedef struct VertexDecode {
    SgxVertexProgram *program;
    bool written[3][SGX_USSE_REGISTERS];    /* temporary, output and PA words */
    uint8_t halves[3][SGX_USSE_REGISTERS];  /* F16 halves written into words not wholly written */
    uint8_t pending[3][SGX_USSE_REGISTERS]; /* a sample or load result's DRC + 1 until its WDF */
    uint8_t internal[4];                    /* written lanes of i0..i3 */
    unsigned positions;                     /* written o0..o3 words */
    unsigned predicates;                    /* written p0..p3 */
    /*
     * The reads of one instruction: the result lanes fed by an unwritten
     * FPINTERNAL lane, and the first such read.  Programs read lanes they
     * never wrote (SceShell's post-resume scene adds o0.xyzw to an i0 whose w
     * no instruction wrote), and the hardware simply carries the stale value
     * into the result; only a result that reaches an output register or a
     * test consumes it, so the error is raised there instead.
     */
    uint8_t stale;
    char stale_lane[16];
    unsigned offset;                        /* the instruction being decoded */
    /*
     * Predicate values this path has established (a branch or a predicated
     * instruction on p0..p3 splits the paths on its value), and words written
     * exactly when one of them holds: (predicate << 1 | value) + 1, or 0.
     */
    uint8_t known, known_value;
    uint8_t written_if[3][SGX_USSE_REGISTERS];
} VertexDecode;

/*
 * Under EPRED a test runs where its predicate holds (p0..p3, or !p0 and !p1 for 5 and 6) and
 * leaves its destination elsewhere, as frag_test() reads it. The decoder needs that predicate
 * written; a destination nothing wrote before takes the new value, as in frag_test().
 * For example 4bc8c6993003be87, a test under p2.
 */
static bool vertex_test_epred(const VertexDecode *d, const VertexTest *test, Error **errp)
{
    const unsigned source = (test->epred - 1) % 4;

    if (!(d->predicates & (1u << source))) {
        error_setg(errp, "vector test predicated on unwritten p%u", source);
        return false;
    }
    return true;
}

static const char *const vertex_bank[] = { "temporary", "output", "PA" };

static unsigned vertex_words(unsigned bank)
{
    return bank == SGX_VEC_TEMP ? VERTEX_TEMPS : SGX_USSE_REGISTERS;
}

static bool vertex_read(const SgxVecOperand *op, unsigned lane, void *opaque, Error **errp)
{
    VertexDecode *d = opaque;
    /* F16 unified-store lanes pair up in words, as vec_read() reads them. */
    const unsigned channel = op->lane[lane];
    const unsigned word = op->number + (op->u8 ? 0 : op->f16 ? channel / 2 : channel);
    float value;

    if (channel >= CH_ZERO) {
        return true;
    }
    if (op->bank == SGX_VEC_CONSTANT) {
        return vec_constant_value(op, channel, &value, errp);
    }
    if (op->bank == SGX_VEC_INTERNAL) {
        if (!(d->internal[op->number] & (1u << channel))) {
            if (!d->stale) {
                snprintf(d->stale_lane, sizeof(d->stale_lane), "i%u.%s", op->number,
                         usse_channel[channel]);
            }
            d->stale |= 1u << lane;
        }
        return true;
    }
    if (word >= vertex_words(op->bank)) {
        error_setg(errp, "vector read beyond unified-store word %u", word);
        return false;
    }
    if (op->bank == SGX_VEC_SECONDARY) {
        return true;
    }
    if (d->pending[op->bank][word]) {
        error_setg(errp, "dependent read result in %s word %u read before its WDF",
                   vertex_bank[op->bank], word);
        return false;
    }
    if (d->written[op->bank][word] ||
        (op->f16 && (d->halves[op->bank][word] & (1u << (channel & 1))))) {
        return true;
    }
    if (op->bank != SGX_VEC_PRIMARY) {
        error_setg(errp, "vector reads uninitialized %s word %u", vertex_bank[op->bank], word);
        return false;
    }
    /* An input word: the caller checks that the PDS program loads it. */
    if (!(d->program->primary[word / 32] & (1u << (word % 32)))) {
        d->program->primary_reader[word] = d->offset;
    }
    d->program->primary[word / 32] |= 1u << (word % 32);
    return true;
}

static bool vertex_destination(const SgxVecInsn *vec, Error **errp)
{
    if (vec->predicate >= 0 || vec->end || !vec->mask) {
        error_setg(errp, "predicated, ending or empty vertex vector instruction");
        return false;
    }
    if (vec->dest.bank == SGX_VEC_SECONDARY) {
        error_setg(errp, "vertex vector destination bank %u", vec->dest.bank);
        return false;
    }
    return true;
}

/* F16 lanes pair up in words as vec_write() stores them; a word is written once both halves are. */
static bool vertex_stale_read(VertexDecode *d, Error **errp)
{
    error_setg(errp, "vector reads uninitialized internal lane %s", d->stale_lane);
    return false;
}

/* A result lane fed by an unwritten FPINTERNAL lane is itself unwritten. */
static bool vertex_write(VertexDecode *d, const SgxVecOperand *dest, unsigned lane,
                         Error **errp)
{
    const unsigned word = dest->number + (dest->f16 ? lane / 2 : lane);
    const bool stale = d->stale & (1u << lane);

    if (dest->norm8 || dest->s16) {
        error_setg(errp, "%s pack in a vertex program not modelled",
                   dest->s16 ? "S16" : "8-bit");
        return false;
    }

    if (dest->bank == SGX_VEC_INTERNAL) {
        if (stale) {
            d->internal[dest->number] &= ~(1u << lane);
        } else {
            d->internal[dest->number] |= 1u << lane;
        }
        return true;
    }
    if (word >= vertex_words(dest->bank)) {
        error_setg(errp, "vector write beyond unified-store word %u", word);
        return false;
    }
    if (stale) {
        if (dest->bank == SGX_VEC_OUTPUT) {
            return vertex_stale_read(d, errp);
        }
        d->written[dest->bank][word] = false;
        d->halves[dest->bank][word] &= dest->f16 ? ~(1u << (lane & 1)) : 0;
        return true;
    }
    if (d->pending[dest->bank][word]) {
        error_setg(errp, "dependent read result in %s word %u overwritten before its WDF",
                   vertex_bank[dest->bank], word);
        return false;
    }
    if (dest->f16 && (d->halves[dest->bank][word] |= 1u << (lane & 1)) != 3) {
        return true;
    }
    d->written[dest->bank][word] = true;
    if (dest->bank == SGX_VEC_OUTPUT && word < 4) {
        d->positions |= 1u << word;
    }
    return true;
}

/* Every operation of an instruction reads its sources before any operation writes. */
static bool vertex_vector(VertexDecode *d, const VertexOp *op, Error **errp)
{
    uint8_t stale[SGX_VEC_OPS];

    for (unsigned n = 0; n < op->count; n++) {
        d->stale = 0;
        if (!vertex_destination(&op->vec[n], errp) ||
            !vec_each_read(&op->vec[n], vertex_read, d, errp)) {
            return false;
        }
        /* A dot product's lanes all depend on every source lane. */
        stale[n] = d->stale && op->vec[n].op == SGX_VEC_DOT ? 15 : d->stale;
    }
    for (unsigned n = 0; n < op->count; n++) {
        d->stale = stale[n];
        for (unsigned lane = 0; lane < 4; lane++) {
            if ((op->vec[n].mask & (1u << lane)) &&
                !vertex_write(d, &op->vec[n].dest, lane, errp)) {
                return false;
            }
        }
    }
    d->stale = 0;
    return true;
}

/*
 * A 2D sample with a replaced LOD. Its result is defined only after a WDF on its
 * dependent read counter.
 */
static bool vertex_sample_decode(VertexDecode *d, VertexOp *op, Error **errp)
{
    const SmpInsn *smp = &op->smp;
    const unsigned words = smp->f32 ? 4 : 2;
    int *state = d->program->texture_state;
    unsigned t = 0;

    if (smp->lod_mode != 2) {
        error_setg(errp, "vertex texture sample LOD mode %u not modelled", smp->lod_mode);
        return false;
    }
    if (smp->cube) {
        error_setg(errp, "vertex cube map sample not modelled");
        return false;
    }
    if (smp->state.bank != SGX_VEC_SECONDARY || smp->state.number + 4 > SGX_USSE_REGISTERS) {
        error_setg(errp, "vertex texture state outside the SA bank");
        return false;
    }
    if (!vertex_read(&smp->coord, 0, d, errp) || !vertex_read(&smp->coord, 1, d, errp) ||
        !vertex_read(&smp->lod, 0, d, errp)) {
        return false;
    }
    if (smp->dest + words > vertex_words(smp->dest_bank)) {
        error_setg(errp, "texture result beyond unified-store word %u", smp->dest + words - 1);
        return false;
    }
    for (unsigned k = 0; k < words; k++) {
        if (d->pending[smp->dest_bank][smp->dest + k]) {
            error_setg(errp, "texture result in %s word %u overwritten before its WDF",
                       vertex_bank[smp->dest_bank], smp->dest + k);
            return false;
        }
        d->pending[smp->dest_bank][smp->dest + k] = smp->drc + 1;
    }
    while (t < SGX_VERTEX_TEXTURES && state[t] >= 0 && state[t] != smp->state.number) {
        t++;
    }
    if (t == SGX_VERTEX_TEXTURES) {
        error_setg(errp, "vertex program reads more than %u textures", SGX_VERTEX_TEXTURES);
        return false;
    }
    state[t] = smp->state.number;
    op->texture = t;
    return true;
}

static bool vertex_load_decode(VertexDecode *d, uint64_t insn, VertexLoad *ld, Error **errp)
{
    static const uint8_t base_bank[2][2] = {
        { SGX_VEC_TEMP, SGX_VEC_PRIMARY }, { SGX_VEC_OUTPUT, SGX_VEC_SECONDARY },
    };
    const uint32_t hi = insn >> 32, lo = insn;
    const bool fetch = !VEC_BITS(hi, 21, 21);

    /*
     * EPRED, SYNCSTART, DCCTLEXT, AMODE, IMODE, RANGEENABLE, DTYPE, INCSGN and
     * FCLFILL, and a repeat without fetch (MOEEXPAND).
     */
    if (VEC_BITS(hi, 26, 24) || VEC_BITS(hi, 20, 19) || VEC_BITS(hi, 11, 8) || (hi & 0x7a) ||
        (!fetch && VEC_BITS(hi, 15, 12))) {
        error_setg(errp, "vertex load modifiers not modelled");
        return false;
    }
    /* S1BEXT bank 2 is the immediate, as sgx_vldst's src12_banks has it. */
    if (!VEC_BITS(hi, 17, 17) || VEC_BITS(lo, 31, 30) != 2) {
        error_setg(errp, "vertex load offset register not modelled");
        return false;
    }
    *ld = (VertexLoad){
        .base = {
            .bank = base_bank[VEC_BITS(hi, 18, 18)][VEC_BITS(hi, 2, 2)],
            .number = VEC_BITS(lo, 20, 14), .lane = { CH_X },
        },
        .offset = (VEC_BITS(lo, 13, 7) + fetch) * 4,
        .dest_bank = VEC_BITS(hi, 7, 7) ? SGX_VEC_PRIMARY : SGX_VEC_TEMP,
        .dest = VEC_BITS(lo, 27, 21), .count = VEC_BITS(hi, 15, 12) + 1,
        .drc = VEC_BITS(hi, 0, 0),
    };
    if (!vertex_read(&ld->base, 0, d, errp)) {
        return false;
    }
    if (ld->dest + ld->count > vertex_words(ld->dest_bank)) {
        error_setg(errp, "load result beyond unified-store word %u", ld->dest + ld->count - 1);
        return false;
    }
    for (unsigned k = 0; k < ld->count; k++) {
        if (d->pending[ld->dest_bank][ld->dest + k]) {
            error_setg(errp, "dependent read result in %s word %u overwritten before its WDF",
                       vertex_bank[ld->dest_bank], ld->dest + k);
            return false;
        }
        d->pending[ld->dest_bank][ld->dest + k] = ld->drc + 1;
    }
    d->program->loads = true;
    return true;
}

/*
 * A WDF completes the samples on its dependent read counter. It deschedules the
 * instance, so FPINTERNAL registers do not survive it.
 */
static void vertex_wait(VertexDecode *d, unsigned drc)
{
    for (unsigned bank = 0; bank < ARRAY_SIZE(d->pending); bank++) {
        for (unsigned word = 0; word < SGX_USSE_REGISTERS; word++) {
            if (d->pending[bank][word] == drc + 1) {
                d->pending[bank][word] = 0;
                d->written[bank][word] = true;
            }
        }
    }
    memset(d->internal, 0, sizeof(d->internal));
}

/* A word copy moves the bits of one word, whatever precision later reads them. */
static bool vertex_copy_decode(VertexDecode *d, const UsseWordCopy *copy, Error **errp)
{
    if (copy->end) {
        error_setg(errp, "vertex word copy with END not modelled");
        return false;
    }
    for (unsigned k = 0; k < copy->count; k++) {
        const SgxVecOperand source = {
            .bank = copy->source_bank, .number = copy->source + k, .lane = { CH_X },
        };
        const SgxVecOperand dest = { .bank = copy->dest_bank, .number = copy->dest + k };

        d->stale = 0;
        if ((!copy->immediate && !vertex_read(&source, 0, d, errp)) ||
            !vertex_write(d, &dest, 0, errp)) {
            return false;
        }
        d->stale = 0;
    }
    return true;
}

/*
 * This path now knows that predicate p holds value v: words written if it
 * holds are written, and words written if it does not never will be.
 */
static void vertex_know(VertexDecode *d, int p, bool v)
{
    if (p < 0) {
        return;
    }
    d->known |= 1u << p;
    d->known_value = (d->known_value & ~(1u << p)) | v << p;
    for (unsigned bank = 0; bank < ARRAY_SIZE(d->written_if); bank++) {
        for (unsigned word = 0; word < SGX_USSE_REGISTERS; word++) {
            const uint8_t literal = d->written_if[bank][word];

            if (literal && (literal - 1) >> 1 == p) {
                if (((literal - 1) & 1) == v) {
                    d->written[bank][word] = true;
                }
                d->written_if[bank][word] = 0;
            }
        }
    }
}

/* A write to predicate p forgets what the path knew of its old value. */
static void vertex_forget(VertexDecode *d, int p)
{
    d->known &= ~(1u << p);
    for (unsigned bank = 0; bank < ARRAY_SIZE(d->written_if); bank++) {
        for (unsigned word = 0; word < SGX_USSE_REGISTERS; word++) {
            if (d->written_if[bank][word] && (d->written_if[bank][word] - 1) >> 1 == p) {
                d->written_if[bank][word] = 0;
            }
        }
    }
}

/*
 * The literal under which a word one path wrote and the other did not (or
 * wrote only under a literal) is written after the join: a predicate the two
 * paths know with opposite values, the written side's.
 */
static uint8_t vertex_join_literal(const VertexDecode *w, uint8_t w_if,
                                   const VertexDecode *o, uint8_t o_if)
{
    const uint8_t split = w->known & o->known & (w->known_value ^ o->known_value);

    if (!w_if && !o_if && split) {
        const unsigned p = ctz32(split);

        return (p << 1 | ((w->known_value >> p) & 1)) + 1;
    }
    if (!w_if && o_if) {
        /* Written on w; on o only if the literal holds, which w must know holds. */
        const unsigned p = (o_if - 1) >> 1;

        if ((w->known & (1u << p)) && ((w->known_value >> p) & 1) == ((o_if - 1) & 1)) {
            return o_if;
        }
    }
    return 0;
}

/*
 * A forward branch's target keeps the decode state that every path to it
 * shares: a word, F16 half, lane or predicate counts as written only when all
 * paths wrote it.  A word only some paths wrote stays written under a
 * predicate literal when the paths split on that predicate: a game's
 * vertex program that culls writes pa4..pa6 under !p0 and then branches on !p0
 * to where it reads them, and the other path writes them itself.
 */
static bool vertex_join(VertexDecode *into, const VertexDecode *from, Error **errp)
{
    if (memcmp(into->pending, from->pending, sizeof(into->pending))) {
        error_setg(errp, "dependent read pending on only some paths to a branch target");
        return false;
    }
    for (unsigned bank = 0; bank < ARRAY_SIZE(into->written); bank++) {
        for (unsigned word = 0; word < SGX_USSE_REGISTERS; word++) {
            const uint8_t halves =
                (into->written[bank][word] ? 3 : into->halves[bank][word]) &
                (from->written[bank][word] ? 3 : from->halves[bank][word]);

            const bool a = into->written[bank][word], b = from->written[bank][word];
            const uint8_t a_if = into->written_if[bank][word];
            const uint8_t b_if = from->written_if[bank][word];
            uint8_t literal = 0;

            if (a && !b) {
                literal = vertex_join_literal(into, 0, from, b_if);
            } else if (b && !a) {
                literal = vertex_join_literal(from, 0, into, a_if);
            } else if (!a && !b && a_if == b_if) {
                literal = a_if;
            }
            into->written[bank][word] = halves == 3;
            into->halves[bank][word] = halves;
            into->written_if[bank][word] = into->written[bank][word] ? 0 : literal;
        }
    }
    const uint8_t agree = into->known & from->known & ~(into->known_value ^ from->known_value);

    into->known = agree;
    into->known_value &= agree;
    for (unsigned n = 0; n < ARRAY_SIZE(into->internal); n++) {
        into->internal[n] &= from->internal[n];
    }
    into->positions &= from->positions;
    into->predicates &= from->predicates;
    return true;
}

/*
 * BR: EPRED, then an offset from
 * the branch itself in SGX543's 20 PC bits.
 * Sony lists InitialSetup's f900004000000009 as p0 br to the ninth instruction
 * after it. Only forward branches inside the decoded window are modelled.
 */
static bool vertex_branch_decode(VertexDecode *d, uint64_t insn, unsigned offset, VertexOp *op,
                                 VertexDecode **join, Error **errp)
{
    const uint32_t hi = insn >> 32, lo = insn;
    const int32_t delta = sextract32(lo, 0, 20);
    SgxVecInsn branch = { 0 };

    /* BA, SYNCEND, EXCEPTION, PWAIT, SYNCEXT, NOSCHED, SAVELINK and the instance flags. */
    if ((hi & ~0x07000000u) != 0xf8000040 || (lo & 0xfff00000)) {
        error_setg(errp, "flow control instruction not modelled");
        return false;
    }
    if (!vec_predicate(&branch, vec_predicate_generic[VEC_BITS(hi, 26, 24)], errp)) {
        return false;
    }
    if (branch.predicate >= 0 && !(d->predicates & (1u << branch.predicate))) {
        error_setg(errp, "branch on unwritten predicate p%d", branch.predicate);
        return false;
    }
    if (delta <= 0 || offset + delta >= SGX_USSE_WINDOW) {
        error_setg(errp, "branch by %d instructions not modelled", delta);
        return false;
    }
    op->branch = true;
    op->predicate = branch.predicate;
    op->negate_predicate = branch.negate_predicate;
    op->target = offset + delta;
    /* Taken when the predicate reads !negate, and falls through otherwise. */
    g_autofree VertexDecode *taken = g_memdup2(d, sizeof(*d));

    vertex_know(taken, branch.predicate, !branch.negate_predicate);
    vertex_know(d, branch.predicate, branch.negate_predicate);
    if (!join[op->target]) {
        join[op->target] = g_steal_pointer(&taken);
        return true;
    }
    return vertex_join(join[op->target], taken, errp);
}

/*
 * A predicated vector instruction runs as a branch over it on the opposite
 * condition followed by the instruction itself, so both executors need only
 * branches: a game's vertex program that culls with VTST writes its
 * results under !p0 before a !p0 br.  The instruction after is where the
 * two paths join, and it sees a word as written only if both paths wrote it.
 */
static bool vertex_predicated(VertexDecode *d, VertexOp *op, unsigned offset, unsigned next,
                              SgxVertexProgram *program, VertexDecode **join, Error **errp)
{
    const int8_t predicate = op->vec[0].predicate;
    const bool negate = op->vec[0].negate_predicate;
    VertexOp skip = { .branch = true };

    if (predicate < 0) {
        return true;
    }
    for (unsigned n = 1; n < op->count; n++) {
        if (op->vec[n].predicate != predicate || op->vec[n].negate_predicate != negate) {
            error_setg(errp, "vector operations under different predicates");
            return false;
        }
    }
    if (!(d->predicates & (1u << predicate))) {
        error_setg(errp, "vector instruction on unwritten predicate p%d", predicate);
        return false;
    }
    if (next <= offset || next >= SGX_USSE_WINDOW) {
        error_setg(errp, "predicated vector instruction at the end of the window");
        return false;
    }
    /* The branch is taken exactly when the instruction would not run. */
    skip.predicate = predicate;
    skip.negate_predicate = !negate;
    skip.target = next;
    g_array_append_val(program->ops, skip);
    g_autofree VertexDecode *skipped = g_memdup2(d, sizeof(*d));

    vertex_know(skipped, predicate, negate);
    vertex_know(d, predicate, !negate);
    if (!join[next]) {
        join[next] = g_steal_pointer(&skipped);
    } else if (!vertex_join(join[next], skipped, errp)) {
        return false;
    }
    for (unsigned n = 0; n < op->count; n++) {
        op->vec[n].predicate = -1;
    }
    return true;
}

bool sgx_vertex_decode(const uint64_t *code, uint32_t entry_pc, SgxVertexProgram *program,
                       Error **errp)
{
    g_autofree VertexDecode *d = g_new0(VertexDecode, 1);
    VertexDecode *join[SGX_USSE_WINDOW] = { NULL };
    unsigned pc = 0, phase_end = 0, phase_next = 0, start[SGX_USSE_WINDOW];
    bool emitted = false, reachable = true, per_instance = false, moe_swizzle = false;
    uint8_t moe_offsets[SGX_VEC_OPS] = { 0, 1, 2, 3 };

    *program = (SgxVertexProgram){
        .ops = g_array_new(false, false, sizeof(VertexOp)),
        .texture_state = { -1, -1 },
    };
    d->program = program;
    if ((code[0] & ~(UINT64_C(0xfffff) | UINT64_C(1) << 45)) == UINT64_C(0xfa44000000000000)) {
        /*
         * VTST AND #0,#0 != 0 leaves p0 false, so the p0-predicated load does
         * not execute. libgxm's patcher then either ends the phase with NOP.end
         * or copies the GXP's own first-phase instructions, the last of which
         * ends the phase; shell programs unpack F16 attributes there with VPCK.
         * Either way the PHAS successor runs next. PHAS IMM MODE (USE1 bit 13)
         * runs the successor phase in parallel (0) or per
         * instance (1); each vertex runs the whole program on its own registers
         * here, which gives both for programs without branches. InitialSetup's
         * patched vertex tasks start with fa44200000000172.
         */
        const uint64_t successor = (code[0] & 0xfffff) - (uint64_t)entry_pc;
        bool prefix = !memcmp(code + 1, vertex_prefix, 4 * sizeof(*code)) &&
                      successor >= 6 && successor < SGX_USSE_WINDOW;

        if (prefix && code[5] == vertex_prefix[4]) {
            prefix = successor == 6;
            pc = 6;
        } else if (prefix) {
            /*
             * The copied instructions run to the first END. A colour
             * program can have two and then a zero word before the successor, which
             * the PHAS alignment leaves there and nothing executes.
             */
            prefix = code[successor] == USSE_PHAS;
            for (unsigned n = 5; prefix && n < successor; n++) {
                if (phase_end) {
                    prefix = !code[n];
                } else {
                    prefix = (code[n] >> 59) <= 0x08;
                    phase_end = (code[n] & USSE_END) ? n + 1 : 0;
                }
            }
            prefix = prefix && phase_end;
            pc = 5;
            phase_next = successor;
        }
        if (!prefix) {
            error_setg(errp, "unsupported phase prefix: cannot omit memory/control effects");
            goto fail;
        }
        per_instance = (code[0] >> 45) & 1;
    }
    for (unsigned offset = pc; offset < SGX_USSE_WINDOW && !emitted; offset++) {
        if (phase_end && offset == phase_end) {
            offset = phase_next;
        }
        /* The END that closes the first phase continues at its successor. */
        const uint64_t insn = offset + 1 == phase_end ? code[offset] & ~USSE_END : code[offset];
        VertexOp op = { 0 };
        Error *local = NULL;
        bool ok;

        start[offset] = program->ops->len;
        d->offset = offset;
        if (join[offset]) {
            if (reachable && !vertex_join(join[offset], d, &local)) {
                error_propagate_prepend(errp, local, "vertex branch target +0x%x: ",
                                        offset * 8);
                goto fail;
            }
            memcpy(d, join[offset], sizeof(*d));
            d->offset = offset;
            g_clear_pointer(&join[offset], g_free);
            reachable = true;
        }
        if (!reachable) {
            error_setg(errp, "unreachable vertex USSE at +0x%x: %016" PRIx64, offset * 8, insn);
            goto fail;
        }
        if (insn == USSE_PHAS || insn == USSE_NOP) {
            continue;
        }
        if (insn == USSE_EMIT) {
            if ((d->positions & 3) != 3) {
                error_setg(errp, "vertex emission before position is initialized");
                goto fail;
            }
            emitted = true;
            continue;
        }
        if ((insn & ~(UINT64_C(0x801) << 32)) == UINT64_C(0xf920000000000000)) {
            /* WDF on DRC 0 or 1, with or without nosched. */
            vertex_wait(d, (insn >> 32) & 1);
            continue;
        }
        if (sgx_moe_decode(insn, moe_offsets, &moe_swizzle, &local)) {
            if (local) {
                error_propagate_prepend(errp, local, "unsupported vertex USSE at +0x%x: %016"
                                        PRIx64 ": ", offset * 8, insn);
                goto fail;
            }
            continue;
        }
        if (moe_swizzle && (insn >> 59) > 0x08) {
            error_setg(errp, "vertex USSE at +0x%x under an SMLSI swizzle not modelled: %016"
                       PRIx64, offset * 8, insn);
            goto fail;
        }
        if ((insn >> 59) == 0x1c) {
            op.sample = true;
            ok = smp_decode(insn, &op.smp, &local);
            if (ok) {
                smp_quirks(code, offset, &op.smp);
            }
            ok = ok && vertex_sample_decode(d, &op, &local);
        } else if (usse_word_copy(insn, &op.word) || usse_limm(insn, &op.word)) {
            op.copy = true;
            ok = vertex_copy_decode(d, &op.word, &local);
        } else if ((insn >> 59) <= 0x08) {
            static const unsigned words[4] = {
                VERTEX_TEMPS, SGX_USSE_REGISTERS,
                SGX_USSE_REGISTERS, SGX_USSE_REGISTERS,
            };

            op.count = sgx_vec_decode_moe(insn, moe_swizzle ? moe_offsets : NULL, op.vec,
                                          &local);
            ok = op.count && vertex_predicated(d, &op, offset,
                                               phase_end && offset + 1 == phase_end ?
                                               phase_next : offset + 1,
                                               program, join, &local) &&
                 vertex_vector(d, &op, &local);
            op.planned = ok && sgx_vec_plan(op.vec, op.count, words, &op.plan);
        } else if ((insn >> 59) == 0x1d) {
            op.load = true;
            ok = vertex_load_decode(d, insn, &op.ld, &local);
        } else if ((insn >> 59) == 0x09) {
            op.test = true;
            d->stale = 0;
            ok = vertex_test_decode(insn, &op.cmp, &local) &&
                 (!op.cmp.f16 || vertex_f16_test(&local)) &&
                 (!op.cmp.epred || vertex_test_epred(d, &op.cmp, &local)) &&
                 vec_each_read(&op.cmp.alu, vertex_read, d, &local) &&
                 (!d->stale || vertex_stale_read(d, &local));
            d->predicates |= 1u << op.cmp.predicate;
            vertex_forget(d, op.cmp.predicate);
        } else if ((insn >> 59) == 0x1f && !VEC_BITS(insn >> 32, 22, 20)) {
            /*
             * BR's ALLINSTANCES and ANYINSTANCES flags couple the instances of
             * a parallel phase; only per-instance phases are modelled.
             */
            if (per_instance) {
                ok = vertex_branch_decode(d, insn, offset, &op, join, &local);
                reachable = op.predicate >= 0;
            } else {
                error_setg(&local, "branch in a parallel phase not modelled");
                ok = false;
            }
        } else {
            error_setg(errp, "unsupported vertex USSE at +0x%x: %016" PRIx64, offset * 8, insn);
            goto fail;
        }
        if (!ok) {
            error_propagate_prepend(errp, local, "unsupported vertex USSE at +0x%x: %016"
                                    PRIx64 ": ", offset * 8, insn);
            goto fail;
        }
        g_array_append_val(program->ops, op);
    }
    if (!emitted) {
        error_setg(errp, "missing vertex emission");
        goto fail;
    }
    for (unsigned n = 0; n < SGX_USSE_WINDOW; n++) {
        if (join[n]) {
            error_setg(errp, "branch to +0x%x past the vertex emission not modelled", n * 8);
            goto fail;
        }
    }
    for (guint i = 0; i < program->ops->len; i++) {
        VertexOp *op = &g_array_index(program->ops, VertexOp, i);

        if (op->branch) {
            op->target = start[op->target];
            program->branches = true;
        }
        program->samples |= op->sample;
    }
    program->position_w = d->positions & 8;
    return true;

fail:
    for (unsigned n = 0; n < SGX_USSE_WINDOW; n++) {
        g_free(join[n]);
    }
    sgx_vertex_free(program);
    return false;
}

/*
 * One axis of a texel address under an SgxTextureAddr mode, OpenGL's REPEAT,
 * MIRRORED_REPEAT, CLAMP_TO_EDGE and MIRROR_CLAMP_TO_EDGE: MIRROR reflects every
 * other repeat, MIRROR_CLAMP reflects about zero once and then clamps.
 */
static unsigned vertex_texel_address(double position, unsigned size, unsigned mode)
{
    if (mode == SGX_TEXTURE_ADDR_REPEAT) {
        double wrapped = fmod(position, size);

        return (unsigned)(wrapped < 0 ? wrapped + size : wrapped) % size;
    }
    if (mode == SGX_TEXTURE_ADDR_MIRROR) {
        double wrapped = fmod(position, 2.0 * size);

        wrapped = wrapped < 0 ? wrapped + 2.0 * size : wrapped;
        position = wrapped < size ? wrapped : 2.0 * size - 1 - wrapped;
    } else if (mode == SGX_TEXTURE_ADDR_MIRROR_CLAMP && position < 0) {
        position = -1 - position;
    }
    return position <= 0 ? 0 : position >= size - 1 ? size - 1 : (unsigned)position;
}

static void vertex_texel(const SgxVertexTexture *texture, unsigned x, unsigned y,
                         float rgba[4])
{
    const SgxTextureLayout *layout = &texture->layout;
    const size_t texel = (size_t)y * layout->width + x;

    for (unsigned k = 0; k < 4; k++) {
        rgba[k] = layout->f16 ? vec_from_half(lduw_le_p(texture->texels + texel * 8 + k * 2)) :
                                texture->texels[texel * 4 + k] / 255.0f;
    }
}

/*
 * A read at the LOD a sample replaces, filtered and addressed as OpenGL ES
 * defines them. The modelled layouts adjust no LOD
 * (DADJUST 31, no LODMIN), so an LOD of 0 or less magnifies the top level under
 * MAGFILTER ("Texture Minification" in OpenGL ES 2.0), and a single level is
 * read at any LOD, under MAGFILTER too. Minifying a mip chain is not modelled.
 */
static bool vertex_texture_read(const SgxVertexTexture *texture, float u, float v, float lod,
                                float rgba[4], Error **errp)
{
    const SgxTextureLayout *layout = &texture->layout;
    const double s = (double)u * layout->width, t = (double)v * layout->height;
    const double x = floor(s - 0.5), y = floor(t - 0.5);
    const float fx = s - 0.5 - x, fy = t - 0.5 - y;
    float corner[4][4];

    if (layout->levels > 1 && !(lod <= 0)) {
        error_setg(errp, "vertex texture read at LOD %g of %u mip levels not modelled",
                   lod, layout->levels);
        return false;
    }
    if (!isfinite(s) || !isfinite(t)) {
        error_setg(errp, "non-finite vertex texture coordinate");
        return false;
    }
    if (layout->mag_nearest) {
        vertex_texel(texture, vertex_texel_address(floor(s), layout->width, layout->addr_u),
                     vertex_texel_address(floor(t), layout->height, layout->addr_v), rgba);
        return true;
    }
    for (unsigned k = 0; k < 4; k++) {
        vertex_texel(texture, vertex_texel_address(x + (k & 1), layout->width, layout->addr_u),
                     vertex_texel_address(y + (k >> 1), layout->height, layout->addr_v),
                     corner[k]);
    }
    for (unsigned k = 0; k < 4; k++) {
        rgba[k] = (corner[0][k] * (1.0f - fx) + corner[1][k] * fx) * (1.0f - fy) +
                  (corner[2][k] * (1.0f - fx) + corner[3][k] * fx) * fy;
    }
    return true;
}

/* The result lanes are red, green, blue and alpha; the LOD is an F32 lane. */
static bool vertex_sample(const VertexOp *op, const SgxVertexTexture *texture,
                          SgxVecRegisters *regs, Error **errp)
{
    const SmpInsn *smp = &op->smp;
    uint32_t *bank = regs->bank[smp->dest_bank];
    float coord[2], lod, rgba[4];

    for (unsigned lane = 0; lane < 2; lane++) {
        if (!vec_read(&smp->coord, lane, regs, &coord[lane], errp)) {
            return false;
        }
    }
    if (!vec_read(&smp->lod, 0, regs, &lod, errp) ||
        !vertex_texture_read(texture, coord[0], coord[1], lod, rgba, errp)) {
        return false;
    }
    for (unsigned k = 0; k < 4; k++) {
        if (smp->f32) {
            memcpy(&bank[smp->dest + k], &rgba[k], sizeof(rgba[k]));
        } else if (!(k & 1)) {
            bank[smp->dest + k / 2] = vec_to_half(rgba[k]) |
                                      (uint32_t)vec_to_half(rgba[k + 1]) << 16;
        }
    }
    return true;
}

static bool vertex_load(const VertexLoad *ld, const SgxVertexMemory *memory,
                        SgxVecRegisters *regs, Error **errp)
{
    const uint32_t address = regs->bank[ld->base.bank][ld->base.number] + ld->offset;

    for (unsigned k = 0; k < ld->count; k++) {
        if (!memory->read(memory->opaque, address + k * 4,
                          &regs->bank[ld->dest_bank][ld->dest + k])) {
            error_setg(errp, "vertex load of word %08x failed", address + k * 4);
            return false;
        }
    }
    return true;
}

bool sgx_vertex_run(const SgxVertexProgram *program, const uint32_t *secondary,
                    const uint32_t *primary, const SgxVertexTexture *textures,
                    const SgxVertexMemory *memory, unsigned count, SgxVertexOutput *out,
                    Error **errp)
{
    static const float one = 1.0f;
    uint32_t temp[VERTEX_TEMPS] = { 0 }, output[SGX_USSE_REGISTERS];
    uint32_t pa[SGX_USSE_REGISTERS], sa[SGX_USSE_REGISTERS], internal[16] = { 0 };
    SgxVecRegisters regs = {
        .bank = { temp, output, pa, sa },
        .words = { VERTEX_TEMPS, SGX_USSE_REGISTERS, SGX_USSE_REGISTERS, SGX_USSE_REGISTERS },
        .internal = internal,
    };
    uint32_t *const run[5] = { temp, output, pa, sa, internal };
    float position[4];

    for (unsigned t = 0; t < SGX_VERTEX_TEXTURES; t++) {
        if (program->texture_state[t] >= 0 && (!textures || !textures[t].texels)) {
            error_setg(errp, "vertex texture %u has no texels", t);
            return false;
        }
    }
    if (program->loads && !memory) {
        error_setg(errp, "vertex program loads memory without a reader");
        return false;
    }
    memcpy(sa, secondary, sizeof(sa));
    for (unsigned n = 0; n < count; n++) {
        bool predicate[4] = { false };

        memcpy(pa, primary + n * SGX_USSE_REGISTERS, sizeof(pa));
        memset(output, 0, sizeof(output));
        /*
         * 2-D programs commonly write only x/y of o0; SGX's position export
         * supplies the homogeneous w = 1 that is not written.
         */
        if (!program->position_w) {
            memcpy(&output[3], &one, sizeof(one));
        }
        for (guint i = 0; i < program->ops->len; i++) {
            const VertexOp *op = &g_array_index(program->ops, VertexOp, i);

            if (op->branch) {
                /* A branch target is an operation after the branch. */
                if (op->predicate < 0 || predicate[op->predicate] != op->negate_predicate) {
                    i = op->target - 1;
                }
                continue;
            }
            if (op->copy) {
                /* An FPINTERNAL register moves its x lane. */
                const UsseWordCopy *copy = &op->word;

                for (unsigned k = 0; k < copy->count; k++) {
                    const uint32_t bits = copy->immediate ? copy->value :
                                          copy->source_bank == SGX_VEC_INTERNAL ?
                                          regs.internal[copy->source * 4] :
                                          regs.bank[copy->source_bank][copy->source + k];

                    if (copy->dest_bank == SGX_VEC_INTERNAL) {
                        regs.internal[copy->dest * 4] = bits;
                    } else {
                        regs.bank[copy->dest_bank][copy->dest + k] = bits;
                    }
                }
                continue;
            }
            if (op->planned) {
                sgx_vec_run(&op->plan, run);
                continue;
            }
            if (op->test ? !vertex_test(&op->cmp, &regs, predicate, errp) :
                op->sample ? !vertex_sample(op, &textures[op->texture], &regs, errp) :
                op->load ? !vertex_load(&op->ld, memory, &regs, errp) :
                !sgx_vec_execute(op->vec, op->count, &regs, errp)) {
                return false;
            }
        }
        memcpy(position, output, sizeof(position));
        out[n] = (SgxVertexOutput){
            .position = { position[0], position[1], position[2], position[3] },
        };
        memcpy(out[n].varying, output + 4, sizeof(out[n].varying));
    }
    return true;
}

void sgx_vertex_free(SgxVertexProgram *program)
{
    if (program->ops) {
        g_array_unref(program->ops);
        program->ops = NULL;
    }
}

bool sgx_vertex_execute(const uint64_t *code, uint32_t entry_pc, const uint32_t *secondary,
                        const uint32_t *primary, unsigned count, SgxVertexOutput *out,
                        Error **errp)
{
    SgxVertexProgram program;
    bool ok = sgx_vertex_decode(code, entry_pc, &program, errp) &&
              sgx_vertex_run(&program, secondary, primary, NULL, NULL, count, out, errp);

    sgx_vertex_free(&program);
    return ok;
}

/*
 * Vertex programs as SPIR-V compute
 *
 * sgx_vertex_run() above is the specification: one invocation is one vertex, and
 * every read, operation and write here is emitted to match it. The register banks
 * are function-local arrays of words as the interpreter's are, so F16 halves,
 * conditional moves and word copies keep their behaviour exactly. The interpreter
 * carries its temporary and FPINTERNAL words across vertices while an invocation
 * starts them at zero, which is unobservable: the decoder refuses a program that
 * reads a word some path leaves unwritten.
 *
 * Branches are forward only (vertex_branch_decode), so control flow becomes a
 * resume index rather than structured jumps: an operation runs when its index is
 * at or past the resume point, and a taken branch moves that point to its target.
 * Programs that read device memory are refused, and a sample reads its texture's
 * top level, so the caller keeps a draw whose texture has mip levels on the
 * interpreter.
 */
#define VC_BANKS 4      /* temporary, output, primary and secondary words */

/* Descriptor set 0 bindings; see SgxVertexCompute. */
enum { VC_PA, VC_SA, VC_OUT, VC_PARAMS, VC_TEXTURE };

typedef struct VertexCompute {
    SpvModule m;
    uint32_t type_bool, true_id;
    uint32_t ptr_function_uint, ptr_function_float, ptr_function_bool;
    uint32_t ptr_uniform_uint, ptr_uniform_float;
    uint32_t bank[VC_BANKS];        /* the banks as arrays of words */
    unsigned bank_words[VC_BANKS];
    uint32_t internal;              /* 16 float lanes, i0.x first */
    uint32_t predicate;             /* p0..p3 */
    uint32_t resume;                /* the operation index execution resumes at */
    uint32_t buffer[VC_TEXTURE + SGX_VERTEX_TEXTURES];
    uint32_t index;                 /* this invocation's vertex */
} VertexCompute;

static uint32_t vc_uint(VertexCompute *vc, uint32_t value)
{
    return spv_constant(&vc->m, vc->m.type_uint, value);
}

static uint32_t vc_pointer(VertexCompute *vc, uint32_t storage, uint32_t type)
{
    const uint32_t id = spv_id(&vc->m);

    SPV_EMIT(&vc->m, SPV_GLOBALS, SPV_OP_TYPE_POINTER, id, storage, type);
    return id;
}

static uint32_t vc_type_array(VertexCompute *vc, uint32_t element, unsigned length)
{
    const uint32_t id = spv_id(&vc->m);

    SPV_EMIT(&vc->m, SPV_GLOBALS, SPV_OP_TYPE_ARRAY, id, element, vc_uint(vc, length));
    return id;
}

/* A buffer of one runtime array of element, as SPIR-V 1.0 declares a storage buffer. */
static uint32_t vc_type_buffer(VertexCompute *vc, uint32_t element)
{
    SpvModule *m = &vc->m;
    const uint32_t array = spv_id(m), block = spv_id(m);

    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_RUNTIME_ARRAY, array, element);
    SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, array, SPV_DECORATION_ARRAY_STRIDE, 4);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_STRUCT, block, array);
    SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, block, SPV_DECORATION_BUFFER_BLOCK);
    SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_MEMBER_DECORATE, block, 0, SPV_DECORATION_OFFSET, 0);
    return block;
}

static uint32_t vc_buffer_variable(VertexCompute *vc, uint32_t pointer, unsigned binding)
{
    SpvModule *m = &vc->m;
    const uint32_t id = spv_id(m);

    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_VARIABLE, pointer, id, SPV_STORAGE_UNIFORM);
    SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, id, SPV_DECORATION_DESCRIPTOR_SET, 0);
    SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, id, SPV_DECORATION_BINDING, binding);
    return id;
}

/* Function variables are the entry block's first instructions, so emit them first. */
static uint32_t vc_local(VertexCompute *vc, uint32_t pointer)
{
    const uint32_t id = spv_id(&vc->m);

    SPV_EMIT(&vc->m, SPV_CODE, SPV_OP_VARIABLE, pointer, id, SPV_STORAGE_FUNCTION);
    return id;
}

static uint32_t vc_buffer_pointer(VertexCompute *vc, unsigned buffer, uint32_t index,
                                  bool real)
{
    return SPV_OP(&vc->m, SPV_OP_ACCESS_CHAIN,
                  real ? vc->ptr_uniform_float : vc->ptr_uniform_uint,
                  vc->buffer[buffer], vc_uint(vc, 0), index);
}

static uint32_t vc_buffer_load(VertexCompute *vc, unsigned buffer, uint32_t index, bool real)
{
    return SPV_OP(&vc->m, SPV_OP_LOAD, real ? vc->m.type_float : vc->m.type_uint,
                  vc_buffer_pointer(vc, buffer, index, real));
}

static uint32_t vc_word_pointer(VertexCompute *vc, unsigned bank, unsigned word)
{
    return SPV_OP(&vc->m, SPV_OP_ACCESS_CHAIN, vc->ptr_function_uint, vc->bank[bank],
                  vc_uint(vc, word));
}

static uint32_t vc_load_word(VertexCompute *vc, unsigned bank, unsigned word)
{
    return SPV_OP(&vc->m, SPV_OP_LOAD, vc->m.type_uint, vc_word_pointer(vc, bank, word));
}

static void vc_store_word(VertexCompute *vc, unsigned bank, unsigned word, uint32_t value)
{
    SPV_EMIT(&vc->m, SPV_CODE, SPV_OP_STORE, vc_word_pointer(vc, bank, word), value);
}

static uint32_t vc_internal_pointer(VertexCompute *vc, unsigned lane)
{
    return SPV_OP(&vc->m, SPV_OP_ACCESS_CHAIN, vc->ptr_function_float, vc->internal,
                  vc_uint(vc, lane));
}

static uint32_t vc_predicate_pointer(VertexCompute *vc, unsigned number)
{
    return SPV_OP(&vc->m, SPV_OP_ACCESS_CHAIN, vc->ptr_function_bool, vc->predicate,
                  vc_uint(vc, number));
}

/* A source lane as a float value, as vec_read() evaluates it. */
static bool vc_read(VertexCompute *vc, const SgxVecOperand *op, unsigned lane,
                    uint32_t *value, Error **errp)
{
    SpvModule *m = &vc->m;
    const unsigned channel = op->lane[lane];
    float constant;

    if (channel >= CH_ZERO) {
        *value = spv_float(m, usse_constant[channel]);
    } else if (op->bank == SGX_VEC_CONSTANT) {
        if (!vec_constant_value(op, channel, &constant, errp)) {
            return false;
        }
        *value = spv_float(m, constant);
    } else if (op->bank == SGX_VEC_INTERNAL) {
        *value = SPV_OP(m, SPV_OP_LOAD, m->type_float,
                        vc_internal_pointer(vc, op->number * 4 + channel));
    } else {
        const unsigned word = op->number + (op->u8 ? 0 : op->f16 ? channel / 2 : channel);
        uint32_t bits;

        if (op->bank >= VC_BANKS || word >= vc->bank_words[op->bank]) {
            error_setg(errp, "vector read beyond unified-store word %u", word);
            return false;
        }
        bits = vc_load_word(vc, op->bank, word);
        if (op->integer) {
            /* The byte or half moved to the top, shifted back down with its sign. */
            const unsigned width = op->integer == SGX_VEC_INTEGER_S8 ? 8 : 16;
            const unsigned shift = op->u8 ? channel * 8 : channel & 1 ? 16 : 0;

            *value = SPV_OP(m, SPV_OP_CONVERT_S_TO_F, m->type_float,
                            SPV_OP(m, SPV_OP_SHIFT_RIGHT_ARITHMETIC, m->type_uint,
                                   SPV_OP(m, SPV_OP_SHIFT_LEFT_LOGICAL, m->type_uint, bits,
                                          vc_uint(vc, 32 - width - shift)),
                                   vc_uint(vc, 32 - width)));
        } else if (op->u8) {
            const uint32_t byte =
                SPV_OP(m, SPV_OP_CONVERT_U_TO_F, m->type_float,
                       SPV_OP(m, SPV_OP_BITWISE_AND, m->type_uint,
                              SPV_OP(m, SPV_OP_SHIFT_RIGHT_LOGICAL, m->type_uint, bits,
                                     vc_uint(vc, channel * 8)),
                              vc_uint(vc, 0xff)));

            /* Unscaled, the byte's integer value, as vec_read() takes it. */
            *value = op->u8_unscaled ? byte :
                     SPV_OP(m, SPV_OP_FDIV, m->type_float, byte, spv_float(m, 255.0f));
        } else {
            *value = op->f16 ?
                SPV_OP(m, SPV_OP_COMPOSITE_EXTRACT, m->type_float,
                       SPV_OP(m, SPV_OP_EXT_INST, m->type_vec2, m->glsl,
                              GLSL_UNPACK_HALF2X16, bits), channel & 1) :
                SPV_OP(m, SPV_OP_BITCAST, m->type_float, bits);
        }
    }
    if (op->modifier & SGX_VEC_ABS) {
        *value = SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl, GLSL_FABS, *value);
    }
    if (op->modifier & SGX_VEC_NEGATE) {
        *value = SPV_OP(m, SPV_OP_FNEGATE, m->type_float, *value);
    }
    return true;
}

/* One destination lane, as vec_write() stores it: an F16 half keeps the other. */
static bool vc_write(VertexCompute *vc, const SgxVecOperand *dest, unsigned lane,
                     uint32_t value, Error **errp)
{
    SpvModule *m = &vc->m;
    const unsigned word = dest->number + (dest->f16 ? lane / 2 : lane);

    if (dest->norm8 || dest->s16) {
        error_setg(errp, "%s pack in a vertex program not modelled",
                   dest->s16 ? "S16" : "8-bit");
        return false;
    }
    if (dest->bank == SGX_VEC_INTERNAL) {
        SPV_EMIT(m, SPV_CODE, SPV_OP_STORE,
                 vc_internal_pointer(vc, dest->number * 4 + lane), value);
        return true;
    }
    if (dest->f16 && dest->half_saturate) {
        value = spv_half_saturate(m, vc->type_bool, value);
    }
    if (dest->bank >= VC_BANKS || word >= vc->bank_words[dest->bank]) {
        error_setg(errp, "vector write beyond unified-store word %u", word);
        return false;
    }
    if (!dest->f16) {
        vc_store_word(vc, dest->bank, word, SPV_OP(m, SPV_OP_BITCAST, m->type_uint, value));
        return true;
    }
    vc_store_word(vc, dest->bank, word,
                  SPV_OP(m, SPV_OP_EXT_INST, m->type_uint, m->glsl, GLSL_PACK_HALF2X16,
                         SPV_OP(m, SPV_OP_COMPOSITE_INSERT, m->type_vec2, value,
                                SPV_OP(m, SPV_OP_EXT_INST, m->type_vec2, m->glsl,
                                       GLSL_UNPACK_HALF2X16,
                                       vc_load_word(vc, dest->bank, word)),
                                lane & 1)));
    return true;
}

/* A zero test and a sign test combined, as vec_condition() evaluates them. */
static uint32_t vc_condition(VertexCompute *vc, unsigned zero, unsigned sign,
                             bool crcomb_and, uint32_t value)
{
    return spv_condition(&vc->m, vc->type_bool, vc->true_id, zero, sign, crcomb_and, value);
}

/* The written lanes of one decoded operation, as vec_compute() computes them. */
static bool vc_compute(VertexCompute *vc, const SgxVecInsn *vec, uint32_t *result,
                       Error **errp)
{
    SpvModule *m = &vc->m;

    for (unsigned lane = 0; lane < 4; lane++) {
        uint32_t a, b, c = 0, taken, first, second;

        if (!(vec->mask & (1u << lane))) {
            continue;
        }
        switch (vec->op) {
        case SGX_VEC_MOV:
            if (!vc_read(vc, &vec->src[vec->source[lane]], lane, &result[lane], errp)) {
                return false;
            }
            break;
        case SGX_VEC_MOVC:
            if (!vc_read(vc, &vec->src[0], lane, &a, errp) ||
                !vc_read(vc, &vec->src[1], lane, &first, errp) ||
                !vc_read(vc, &vec->src[2], lane, &second, errp)) {
                return false;
            }
            taken = vc_condition(vc, vec->zero, vec->sign, vec->crcomb_and, a);
            result[lane] = SPV_OP(m, SPV_OP_SELECT, m->type_float, taken, first, second);
            break;
        case SGX_VEC_DOT:
            for (unsigned k = 0; k < vec->dot_lanes; k++) {
                if (!vc_read(vc, &vec->src[0], k, &a, errp) ||
                    !vc_read(vc, &vec->src[1], k, &b, errp)) {
                    return false;
                }
                a = SPV_OP(m, SPV_OP_FMUL, m->type_float, a, b);
                result[lane] = k ? SPV_OP(m, SPV_OP_FADD, m->type_float, result[lane], a) : a;
            }
            break;
        case SGX_VEC_RSQ:
        case SGX_VEC_RCP:
        case SGX_VEC_LOG:
        case SGX_VEC_EXP:
            if (!vc_read(vc, &vec->src[0], lane, &a, errp)) {
                return false;
            }
            result[lane] = vec->op == SGX_VEC_RCP ?
                SPV_OP(m, SPV_OP_FDIV, m->type_float, spv_float(m, 1.0f), a) :
                SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl,
                       vec->op == SGX_VEC_RSQ ? GLSL_INVERSE_SQRT :
                       vec->op == SGX_VEC_LOG ? GLSL_LOG2 : GLSL_EXP2, a);
            break;
        default:
            if (!vc_read(vc, &vec->src[0], lane, &a, errp) ||
                !vc_read(vc, &vec->src[1], lane, &b, errp) ||
                (vec->op == SGX_VEC_MAD && !vc_read(vc, &vec->src[2], lane, &c, errp))) {
                return false;
            }
            if (vec->op == SGX_VEC_MAD || vec->op == SGX_VEC_MUL) {
                a = SPV_OP(m, SPV_OP_FMUL, m->type_float, a, b);
                result[lane] = vec->op == SGX_VEC_MUL ? a :
                               SPV_OP(m, SPV_OP_FADD, m->type_float, a, c);
            } else if (vec->op == SGX_VEC_ADD) {
                result[lane] = SPV_OP(m, SPV_OP_FADD, m->type_float, a, b);
            } else if (vec->op == SGX_VEC_MIN || vec->op == SGX_VEC_MAX) {
                result[lane] = SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl,
                                      vec->op == SGX_VEC_MIN ? GLSL_FMIN : GLSL_FMAX, a, b);
            } else {
                result[lane] = SPV_OP(m, SPV_OP_FSUB, m->type_float, a,
                                      SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl,
                                             GLSL_FLOOR, b));
            }
            break;
        }
    }
    return true;
}

/* Every operation reads its sources before any operation writes. */
static bool vc_vector(VertexCompute *vc, const SgxVecInsn *vec, unsigned count, Error **errp)
{
    uint32_t result[SGX_VEC_OPS][4] = { { 0 } };

    for (unsigned n = 0; n < count; n++) {
        if (!vc_compute(vc, &vec[n], result[n], errp)) {
            return false;
        }
    }
    for (unsigned n = 0; n < count; n++) {
        for (unsigned lane = 0; lane < 4; lane++) {
            if ((vec[n].mask & (1u << lane)) &&
                !vc_write(vc, &vec[n].dest, lane, result[n][lane], errp)) {
                return false;
            }
        }
    }
    return true;
}

static uint32_t vc_flag(VertexCompute *vc, uint32_t flags, uint32_t bit)
{
    SpvModule *m = &vc->m;

    return SPV_OP(m, SPV_OP_INOT_EQUAL, vc->type_bool,
                  SPV_OP(m, SPV_OP_BITWISE_AND, m->type_uint, flags, vc_uint(vc, bit)),
                  vc_uint(vc, 0));
}

/* position less size times floor(position / size): a floored modulus, as a float */
static uint32_t vc_floored_mod(VertexCompute *vc, uint32_t position, uint32_t size)
{
    SpvModule *m = &vc->m;

    return SPV_OP(m, SPV_OP_FSUB, m->type_float, position,
                  SPV_OP(m, SPV_OP_FMUL, m->type_float,
                         SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl, GLSL_FLOOR,
                                SPV_OP(m, SPV_OP_FDIV, m->type_float, position, size)), size));
}

/*
 * One axis of a texel address, as vertex_texel_address() computes it: mirror
 * and clamp are the two bits of the axis's SgxTextureAddr.
 */
static uint32_t vc_texel_address(VertexCompute *vc, uint32_t position, uint32_t size,
                                 uint32_t mirror, uint32_t clamp)
{
    SpvModule *m = &vc->m;
    const uint32_t zero = spv_float(m, 0.0f), minus_one = spv_float(m, -1.0f);
    const uint32_t real = SPV_OP(m, SPV_OP_CONVERT_U_TO_F, m->type_float, size);
    const uint32_t twice = SPV_OP(m, SPV_OP_FADD, m->type_float, real, real);
    const uint32_t last = SPV_OP(m, SPV_OP_ISUB, m->type_uint, size, vc_uint(vc, 1));
    const uint32_t repeated =
        SPV_OP(m, SPV_OP_UMOD, m->type_uint,
               SPV_OP(m, SPV_OP_CONVERT_F_TO_U, m->type_uint,
                      vc_floored_mod(vc, position, real)), size);
    /* MIRROR: position modulo twice the size, the upper half counted back down */
    const uint32_t period = vc_floored_mod(vc, position, twice);
    const uint32_t mirrored =
        SPV_OP(m, SPV_OP_CONVERT_F_TO_U, m->type_uint,
               SPV_OP(m, SPV_OP_SELECT, m->type_float,
                      SPV_OP(m, SPV_OP_FORD_LESS_THAN, vc->type_bool, period, real),
                      period,
                      SPV_OP(m, SPV_OP_FADD, m->type_float, minus_one,
                             SPV_OP(m, SPV_OP_FSUB, m->type_float, twice, period))));
    /* MIRROR_CLAMP reflects about zero once, then clamps */
    const uint32_t reflected =
        SPV_OP(m, SPV_OP_SELECT, m->type_float,
               SPV_OP(m, SPV_OP_LOGICAL_AND, vc->type_bool, mirror,
                      SPV_OP(m, SPV_OP_FORD_LESS_THAN, vc->type_bool, position, zero)),
               SPV_OP(m, SPV_OP_FSUB, m->type_float, minus_one, position), position);
    const uint32_t clamped =
        SPV_OP(m, SPV_OP_SELECT, m->type_uint,
               SPV_OP(m, SPV_OP_FORD_LESS_THAN_EQUAL, vc->type_bool, reflected, zero),
               vc_uint(vc, 0),
               SPV_OP(m, SPV_OP_SELECT, m->type_uint,
                      SPV_OP(m, SPV_OP_FORD_GREATER_THAN_EQUAL, vc->type_bool, reflected,
                             SPV_OP(m, SPV_OP_CONVERT_U_TO_F, m->type_float, last)),
                      last, SPV_OP(m, SPV_OP_CONVERT_F_TO_U, m->type_uint, reflected)));

    return SPV_OP(m, SPV_OP_SELECT, m->type_uint, clamp, clamped,
                  SPV_OP(m, SPV_OP_SELECT, m->type_uint, mirror, mirrored, repeated));
}

/* One lane of one texel, as vertex_texel() reads it: F16 words or RGBA8 bytes. */
static uint32_t vc_texel_lane(VertexCompute *vc, unsigned texture, uint32_t texel,
                              unsigned k, uint32_t f16)
{
    SpvModule *m = &vc->m;
    const uint32_t word =
        vc_buffer_load(vc, VC_TEXTURE + texture,
                       SPV_OP(m, SPV_OP_SELECT, m->type_uint, f16,
                              SPV_OP(m, SPV_OP_IADD, m->type_uint,
                                     SPV_OP(m, SPV_OP_IMUL, m->type_uint, texel,
                                            vc_uint(vc, 2)), vc_uint(vc, k / 2)),
                              texel), false);
    const uint32_t half =
        SPV_OP(m, SPV_OP_COMPOSITE_EXTRACT, m->type_float,
               SPV_OP(m, SPV_OP_EXT_INST, m->type_vec2, m->glsl, GLSL_UNPACK_HALF2X16, word),
               k & 1);
    const uint32_t byte =
        SPV_OP(m, SPV_OP_FDIV, m->type_float,
               SPV_OP(m, SPV_OP_CONVERT_U_TO_F, m->type_float,
                      SPV_OP(m, SPV_OP_BITWISE_AND, m->type_uint,
                             SPV_OP(m, SPV_OP_SHIFT_RIGHT_LOGICAL, m->type_uint, word,
                                    vc_uint(vc, k * 8)), vc_uint(vc, 255))),
               spv_float(m, 255.0f));

    return SPV_OP(m, SPV_OP_SELECT, m->type_float, f16, half, byte);
}

/*
 * A 2D sample of the top level, as vertex_texture_read() takes it. Point
 * sampling reads the same texel four times with zero weights, so one expression
 * serves both filters.
 */
static bool vc_sample(VertexCompute *vc, const VertexOp *op, Error **errp)
{
    SpvModule *m = &vc->m;
    const SmpInsn *smp = &op->smp;
    const unsigned t = op->texture;
    const uint32_t half_texel = spv_float(m, 0.5f), one = spv_float(m, 1.0f);
    uint32_t size[2], flags, nearest, f16, coord[2], low[2], high[2], weight[2];
    uint32_t corner[4][4], rgba[4];

    if (t >= SGX_VERTEX_TEXTURES) {
        error_setg(errp, "vertex texture %u", t);
        return false;
    }
    for (unsigned lane = 0; lane < 2; lane++) {
        if (!vc_read(vc, &smp->coord, lane, &coord[lane], errp)) {
            return false;
        }
    }
    size[0] = vc_buffer_load(vc, VC_PARAMS,
                             vc_uint(vc, offsetof(SgxVertexParameters, width) / 4 + t), false);
    size[1] = vc_buffer_load(vc, VC_PARAMS,
                             vc_uint(vc, offsetof(SgxVertexParameters, height) / 4 + t), false);
    flags = vc_buffer_load(vc, VC_PARAMS,
                           vc_uint(vc, offsetof(SgxVertexParameters, flags) / 4 + t), false);
    nearest = vc_flag(vc, flags, SGX_VERTEX_TEXTURE_NEAREST);
    f16 = vc_flag(vc, flags, SGX_VERTEX_TEXTURE_F16);
    for (unsigned axis = 0; axis < 2; axis++) {
        const uint32_t mirror = vc_flag(vc, flags, axis ? SGX_VERTEX_TEXTURE_MIRROR_V :
                                                          SGX_VERTEX_TEXTURE_MIRROR_U);
        const uint32_t clamp = vc_flag(vc, flags, axis ? SGX_VERTEX_TEXTURE_CLAMP_V :
                                                         SGX_VERTEX_TEXTURE_CLAMP_U);
        const uint32_t scaled =
            SPV_OP(m, SPV_OP_FMUL, m->type_float, coord[axis],
                   SPV_OP(m, SPV_OP_CONVERT_U_TO_F, m->type_float, size[axis]));
        const uint32_t centred = SPV_OP(m, SPV_OP_FSUB, m->type_float, scaled, half_texel);
        const uint32_t point = SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl, GLSL_FLOOR,
                                      scaled);
        const uint32_t base = SPV_OP(m, SPV_OP_EXT_INST, m->type_float, m->glsl, GLSL_FLOOR,
                                     centred);
        const uint32_t first = SPV_OP(m, SPV_OP_SELECT, m->type_float, nearest, point, base);
        const uint32_t second =
            SPV_OP(m, SPV_OP_SELECT, m->type_float, nearest, point,
                   SPV_OP(m, SPV_OP_FADD, m->type_float, base, one));

        low[axis] = vc_texel_address(vc, first, size[axis], mirror, clamp);
        high[axis] = vc_texel_address(vc, second, size[axis], mirror, clamp);
        weight[axis] = SPV_OP(m, SPV_OP_SELECT, m->type_float, nearest, spv_float(m, 0.0f),
                              SPV_OP(m, SPV_OP_FSUB, m->type_float, centred, base));
    }
    for (unsigned k = 0; k < 4; k++) {
        const uint32_t x = k & 1 ? high[0] : low[0], y = k >> 1 ? high[1] : low[1];
        const uint32_t texel = SPV_OP(m, SPV_OP_IADD, m->type_uint,
                                      SPV_OP(m, SPV_OP_IMUL, m->type_uint, y, size[0]), x);

        for (unsigned lane = 0; lane < 4; lane++) {
            corner[k][lane] = vc_texel_lane(vc, t, texel, lane, f16);
        }
    }
    for (unsigned k = 0; k < 4; k++) {
        const uint32_t fx = weight[0], fy = weight[1];
        const uint32_t nfx = SPV_OP(m, SPV_OP_FSUB, m->type_float, one, fx);
        const uint32_t top =
            SPV_OP(m, SPV_OP_FADD, m->type_float,
                   SPV_OP(m, SPV_OP_FMUL, m->type_float, corner[0][k], nfx),
                   SPV_OP(m, SPV_OP_FMUL, m->type_float, corner[1][k], fx));
        const uint32_t bottom =
            SPV_OP(m, SPV_OP_FADD, m->type_float,
                   SPV_OP(m, SPV_OP_FMUL, m->type_float, corner[2][k], nfx),
                   SPV_OP(m, SPV_OP_FMUL, m->type_float, corner[3][k], fx));

        rgba[k] = SPV_OP(m, SPV_OP_FADD, m->type_float,
                         SPV_OP(m, SPV_OP_FMUL, m->type_float, top,
                                SPV_OP(m, SPV_OP_FSUB, m->type_float, one, fy)),
                         SPV_OP(m, SPV_OP_FMUL, m->type_float, bottom, fy));
    }
    if (smp->dest_bank >= VC_BANKS ||
        smp->dest + (smp->f32 ? 4u : 2u) > vc->bank_words[smp->dest_bank]) {
        error_setg(errp, "texture result beyond unified-store word %u", smp->dest);
        return false;
    }
    for (unsigned k = 0; k < 4; k++) {
        if (smp->f32) {
            vc_store_word(vc, smp->dest_bank, smp->dest + k,
                          SPV_OP(m, SPV_OP_BITCAST, m->type_uint, rgba[k]));
        } else if (!(k & 1)) {
            vc_store_word(vc, smp->dest_bank, smp->dest + k / 2,
                          SPV_OP(m, SPV_OP_EXT_INST, m->type_uint, m->glsl,
                                 GLSL_PACK_HALF2X16,
                                 SPV_OP(m, SPV_OP_COMPOSITE_CONSTRUCT, m->type_vec2,
                                        rgba[k], rgba[k + 1])));
        }
    }
    return true;
}

/* One decoded operation, without its resume guard. */
static bool vc_operation(VertexCompute *vc, const VertexOp *op, Error **errp)
{
    SpvModule *m = &vc->m;

    if (op->load) {
        error_setg(errp, "vertex program loads device memory");
        return false;
    }
    if (op->branch) {
        uint32_t taken = vc->true_id;

        if (op->predicate >= 0) {
            taken = SPV_OP(m, SPV_OP_LOAD, vc->type_bool,
                           vc_predicate_pointer(vc, op->predicate));
            if (op->negate_predicate) {
                taken = SPV_OP(m, SPV_OP_LOGICAL_NOT, vc->type_bool, taken);
            }
        }
        SPV_EMIT(m, SPV_CODE, SPV_OP_STORE, vc->resume,
                 SPV_OP(m, SPV_OP_SELECT, m->type_uint, taken, vc_uint(vc, op->target),
                        SPV_OP(m, SPV_OP_LOAD, m->type_uint, vc->resume)));
        return true;
    }
    if (op->copy) {
        const UsseWordCopy *copy = &op->word;

        for (unsigned k = 0; k < copy->count; k++) {
            uint32_t bits;

            if (copy->immediate) {
                bits = vc_uint(vc, copy->value);
            } else if (copy->source_bank == SGX_VEC_INTERNAL) {
                bits = SPV_OP(m, SPV_OP_BITCAST, m->type_uint,
                              SPV_OP(m, SPV_OP_LOAD, m->type_float,
                                     vc_internal_pointer(vc, copy->source * 4)));
            } else if (copy->source_bank >= VC_BANKS ||
                       copy->source + k >= vc->bank_words[copy->source_bank]) {
                error_setg(errp, "word copy beyond unified-store word %u", copy->source + k);
                return false;
            } else {
                bits = vc_load_word(vc, copy->source_bank, copy->source + k);
            }
            if (copy->dest_bank == SGX_VEC_INTERNAL) {
                SPV_EMIT(m, SPV_CODE, SPV_OP_STORE, vc_internal_pointer(vc, copy->dest * 4),
                         SPV_OP(m, SPV_OP_BITCAST, m->type_float, bits));
                continue;
            }
            if (copy->dest_bank >= VC_BANKS ||
                copy->dest + k >= vc->bank_words[copy->dest_bank]) {
                error_setg(errp, "word copy beyond unified-store word %u", copy->dest + k);
                return false;
            }
            vc_store_word(vc, copy->dest_bank, copy->dest + k, bits);
        }
        return true;
    }
    if (op->test) {
        uint32_t result[4] = { 0 };

        if (!vc_compute(vc, &op->cmp.alu, result, errp)) {
            return false;
        }
        uint32_t condition = vc_condition(vc, op->cmp.zero, op->cmp.sign, op->cmp.crcomb_and,
                                          result[op->cmp.channel]);

        /* EPRED (vertex_test_epred): where the predicate does not hold the destination stays. */
        if (op->cmp.epred) {
            uint32_t run = SPV_OP(m, SPV_OP_LOAD, vc->type_bool,
                                  vc_predicate_pointer(vc, (op->cmp.epred - 1) % 4));

            if (op->cmp.epred > 4) {
                run = SPV_OP(m, SPV_OP_LOGICAL_NOT, vc->type_bool, run);
            }
            condition = SPV_OP(m, SPV_OP_SELECT, vc->type_bool, run, condition,
                               SPV_OP(m, SPV_OP_LOAD, vc->type_bool,
                                      vc_predicate_pointer(vc, op->cmp.predicate)));
        }
        SPV_EMIT(m, SPV_CODE, SPV_OP_STORE, vc_predicate_pointer(vc, op->cmp.predicate),
                 condition);
        return true;
    }
    if (op->sample) {
        return vc_sample(vc, op, errp);
    }
    return vc_vector(vc, op->vec, op->count, errp);
}

void sgx_vertex_compute_free(SgxVertexCompute *compute)
{
    if (compute->spirv) {
        g_array_unref(compute->spirv);
        compute->spirv = NULL;
    }
}

bool sgx_vertex_compile(const SgxVertexProgram *program, SgxVertexCompute *compute,
                        Error **errp)
{
    static const unsigned bank_words[VC_BANKS] = {
        VERTEX_TEMPS, SGX_USSE_REGISTERS, SGX_USSE_REGISTERS, SGX_USSE_REGISTERS,
    };
    const unsigned output_floats = sizeof(SgxVertexOutput) / sizeof(float);
    VertexCompute vc = { 0 };
    SpvModule *m = &vc.m;
    uint32_t type_uvec3, invocation, uint_buffer, float_buffer, uint_block, float_block;
    uint32_t array_words[VC_BANKS], pointer_words[VC_BANKS], internal_type, predicate_type;
    uint32_t count, inside, body, merge, base;

    *compute = (SgxVertexCompute){ 0 };
    if (program->loads) {
        error_setg(errp, "vertex program loads device memory");
        return false;
    }
    spv_init(m);
    memcpy(vc.bank_words, bank_words, sizeof(bank_words));
    vc.type_bool = spv_id(m);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_BOOL, vc.type_bool);
    vc.true_id = spv_id(m);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_CONSTANT_TRUE, vc.type_bool, vc.true_id);
    type_uvec3 = spv_id(m);
    SPV_EMIT(m, SPV_GLOBALS, SPV_OP_TYPE_VECTOR, type_uvec3, m->type_uint, 3);
    vc.ptr_function_uint = vc_pointer(&vc, SPV_STORAGE_FUNCTION, m->type_uint);
    vc.ptr_function_float = vc_pointer(&vc, SPV_STORAGE_FUNCTION, m->type_float);
    vc.ptr_function_bool = vc_pointer(&vc, SPV_STORAGE_FUNCTION, vc.type_bool);
    vc.ptr_uniform_uint = vc_pointer(&vc, SPV_STORAGE_UNIFORM, m->type_uint);
    vc.ptr_uniform_float = vc_pointer(&vc, SPV_STORAGE_UNIFORM, m->type_float);
    /*
     * The banks that hold the same number of words share one array type, because
     * SPIR-V keeps pointer types unique and a pointer names the type it points to.
     */
    for (unsigned b = 0; b < VC_BANKS; b++) {
        array_words[b] = pointer_words[b] = 0;
        for (unsigned k = 0; k < b; k++) {
            if (bank_words[k] == bank_words[b]) {
                array_words[b] = array_words[k];
                pointer_words[b] = pointer_words[k];
            }
        }
        if (!array_words[b]) {
            array_words[b] = vc_type_array(&vc, m->type_uint, bank_words[b]);
            pointer_words[b] = vc_pointer(&vc, SPV_STORAGE_FUNCTION, array_words[b]);
        }
    }
    internal_type = vc_pointer(&vc, SPV_STORAGE_FUNCTION,
                               vc_type_array(&vc, m->type_float, 16));
    predicate_type = vc_pointer(&vc, SPV_STORAGE_FUNCTION,
                                vc_type_array(&vc, vc.type_bool, 4));
    uint_block = vc_type_buffer(&vc, m->type_uint);
    float_block = vc_type_buffer(&vc, m->type_float);
    uint_buffer = vc_pointer(&vc, SPV_STORAGE_UNIFORM, uint_block);
    float_buffer = vc_pointer(&vc, SPV_STORAGE_UNIFORM, float_block);
    for (unsigned n = 0; n < ARRAY_SIZE(vc.buffer); n++) {
        vc.buffer[n] = vc_buffer_variable(&vc, n == VC_OUT ? float_buffer : uint_buffer, n);
    }
    invocation = spv_variable(m, SPV_STORAGE_INPUT, type_uvec3);
    SPV_EMIT(m, SPV_ANNOTATIONS, SPV_OP_DECORATE, invocation, SPV_DECORATION_BUILT_IN,
             SPV_BUILT_IN_GLOBAL_INVOCATION_ID);

    /* Function variables first, as the entry block requires. */
    for (unsigned b = 0; b < VC_BANKS; b++) {
        vc.bank[b] = vc_local(&vc, pointer_words[b]);
    }
    vc.internal = vc_local(&vc, internal_type);
    vc.predicate = vc_local(&vc, predicate_type);
    vc.resume = vc_local(&vc, vc.ptr_function_uint);

    vc.index = SPV_OP(m, SPV_OP_COMPOSITE_EXTRACT, m->type_uint,
                      SPV_OP(m, SPV_OP_LOAD, type_uvec3, invocation), 0);
    count = vc_buffer_load(&vc, VC_PARAMS,
                           vc_uint(&vc, offsetof(SgxVertexParameters, vertices) / 4), false);
    inside = SPV_OP(m, SPV_OP_ULESS_THAN, vc.type_bool, vc.index, count);
    body = spv_id(m);
    merge = spv_id(m);
    SPV_EMIT(m, SPV_CODE, SPV_OP_SELECTION_MERGE, merge, 0);
    SPV_EMIT(m, SPV_CODE, SPV_OP_BRANCH_CONDITIONAL, inside, body, merge);
    SPV_EMIT(m, SPV_CODE, SPV_OP_LABEL, body);

    /*
     * The interpreter's per-vertex state: the PA words of this vertex, the SA
     * bank, cleared temporaries, outputs and FPINTERNAL lanes, and predicates
     * that start false.
     */
    base = SPV_OP(m, SPV_OP_IMUL, m->type_uint, vc.index, vc_uint(&vc, SGX_USSE_REGISTERS));
    for (unsigned word = 0; word < SGX_USSE_REGISTERS; word++) {
        vc_store_word(&vc, SGX_VEC_PRIMARY, word,
                      vc_buffer_load(&vc, VC_PA,
                                     SPV_OP(m, SPV_OP_IADD, m->type_uint, base,
                                            vc_uint(&vc, word)), false));
        vc_store_word(&vc, SGX_VEC_SECONDARY, word,
                      vc_buffer_load(&vc, VC_SA, vc_uint(&vc, word), false));
        vc_store_word(&vc, SGX_VEC_OUTPUT, word, vc_uint(&vc, 0));
        if (word < VERTEX_TEMPS) {
            vc_store_word(&vc, SGX_VEC_TEMP, word, vc_uint(&vc, 0));
        }
    }
    for (unsigned lane = 0; lane < 16; lane++) {
        SPV_EMIT(m, SPV_CODE, SPV_OP_STORE, vc_internal_pointer(&vc, lane),
                 spv_float(m, 0.0f));
    }
    for (unsigned n = 0; n < 4; n++) {
        uint32_t no = spv_id(m);

        SPV_EMIT(m, SPV_GLOBALS, SPV_OP_CONSTANT_FALSE, vc.type_bool, no);
        SPV_EMIT(m, SPV_CODE, SPV_OP_STORE, vc_predicate_pointer(&vc, n), no);
    }
    if (!program->position_w) {
        vc_store_word(&vc, SGX_VEC_OUTPUT, 3,
                      SPV_OP(m, SPV_OP_BITCAST, m->type_uint, spv_float(m, 1.0f)));
    }
    SPV_EMIT(m, SPV_CODE, SPV_OP_STORE, vc.resume, vc_uint(&vc, 0));

    for (guint i = 0; i < program->ops->len; i++) {
        const VertexOp *op = &g_array_index(program->ops, VertexOp, i);
        uint32_t run = 0, after = 0;
        Error *local = NULL;

        if (program->branches) {
            /* An operation runs once the resume point is no later than its index. */
            const uint32_t active =
                SPV_OP(m, SPV_OP_UGREATER_THAN_EQUAL, vc.type_bool, vc_uint(&vc, i),
                       SPV_OP(m, SPV_OP_LOAD, m->type_uint, vc.resume));

            run = spv_id(m);
            after = spv_id(m);
            SPV_EMIT(m, SPV_CODE, SPV_OP_SELECTION_MERGE, after, 0);
            SPV_EMIT(m, SPV_CODE, SPV_OP_BRANCH_CONDITIONAL, active, run, after);
            SPV_EMIT(m, SPV_CODE, SPV_OP_LABEL, run);
        }
        if (!vc_operation(&vc, op, &local)) {
            error_propagate_prepend(errp, local, "vertex operation %u: ", i);
            spv_free(m);
            return false;
        }
        if (program->branches) {
            SPV_EMIT(m, SPV_CODE, SPV_OP_BRANCH, after);
            SPV_EMIT(m, SPV_CODE, SPV_OP_LABEL, after);
        }
    }

    base = SPV_OP(m, SPV_OP_IMUL, m->type_uint, vc.index, vc_uint(&vc, output_floats));
    for (unsigned k = 0; k < output_floats; k++) {
        uint32_t value = SPV_OP(m, SPV_OP_BITCAST, m->type_float,
                                vc_load_word(&vc, SGX_VEC_OUTPUT, k));

        SPV_EMIT(m, SPV_CODE, SPV_OP_STORE,
                 vc_buffer_pointer(&vc, VC_OUT,
                                   SPV_OP(m, SPV_OP_IADD, m->type_uint, base,
                                          vc_uint(&vc, k)), true), value);
    }
    SPV_EMIT(m, SPV_CODE, SPV_OP_BRANCH, merge);
    SPV_EMIT(m, SPV_CODE, SPV_OP_LABEL, merge);

    for (unsigned t = 0; t < SGX_VERTEX_TEXTURES; t++) {
        compute->textures += program->texture_state[t] >= 0;
    }
    compute->spirv = spv_finish(m, SPV_MODEL_GLCOMPUTE);
    return true;
}

/*
 * The MTE output selects: VTXSIZE (bits 30..24) counts the output words
 * and WPRESENT (bit 12) keeps the position's W. TEXSIZE gives each texture
 * coordinate set three bits, UV (1), UVS (3), UVT (5) or
 * UVST (7), and ten sets fit. Sony's compiler packs the
 * sets present after the position in set order: psp2cgc's outputs 0x0e001000
 * with TEXSIZE 0x1cf put a UVST TEXCOORD0 in o4..o7, a UV TEXCOORD1 in o8/o9 and
 * a UVST TEXCOORD2 in o10..o13, and 0x09001000 with 0xc1 a UV TEXCOORD0 in o4/o5
 * and a UVS TEXCOORD2 in o6..o8. BASE (bit 11) is the base colour, four words
 * between the position and the sets: Settings' 0x0a001800 with TEXSIZE 1 has
 * it in o4..o7 and a UV
 * TEXCOORD0 in o8/o9. SIZE (bit 8) appends the point size after the texture
 * coordinates.
 * The offset colour, fog, clip planes and UVT sets are not modelled.
 */
bool sgx_vertex_layout(uint32_t outselects, uint32_t texsize, SgxVertexLayout *layout,
                       Error **errp)
{
    unsigned words = 4;

    *layout = (SgxVertexLayout){ .words = (outselects >> 24) & 0x7f, .base = -1,
                                 .base_set = -1, .point_size = -1 };
    if ((outselects & ~0x7f000900u) != (1u << 12)) {
        error_setg(errp, "output selects %08x not modelled", outselects);
        return false;
    }
    if (outselects & (1u << 11)) {
        layout->base = words;
        words += 4;
    }
    if (texsize >> (SGX_TEXCOORDS * 3)) {
        error_setg(errp, "TEXSIZE %08x not modelled", texsize);
        return false;
    }
    for (unsigned n = 0; n < SGX_TEXCOORDS; n++) {
        const unsigned dim = (texsize >> (n * 3)) & 7;

        layout->texcoord[n] = -1;
        if (!dim) {
            continue;
        }
        if (dim != 1 && dim != 3 && dim != 7) {
            error_setg(errp, "texture coordinate set %u dimensions %u not modelled", n, dim);
            return false;
        }
        layout->texcoord[n] = words;
        layout->lanes[n] = dim == 1 ? 2 : dim == 3 ? 3 : 4;
        words += layout->lanes[n];
    }
    if (outselects & (1u << 8)) {
        layout->point_size = words++;
    }
    /* The host has a varying for each set; the colour takes the first one free. */
    for (unsigned n = 0; layout->base >= 0 && n < SGX_VERTEX_SETS; n++) {
        if (layout->texcoord[n] < 0) {
            layout->base_set = n;
            break;
        }
    }
    if (layout->base >= 0 && layout->base_set < 0) {
        error_setg(errp, "a base colour with all %u sets present not modelled",
                   SGX_VERTEX_SETS);
        return false;
    }
    if (words != layout->words) {
        error_setg(errp, "VTXSIZE %u, but the selected outputs take %u words",
                   layout->words, words);
        return false;
    }
    if (words - 4 > SGX_VERTEX_VARYINGS) {
        error_setg(errp, "%u texture coordinate words beyond the host's %u", words - 4,
                   SGX_VERTEX_VARYINGS);
        return false;
    }
    return true;
}

/*
 * PDS_DOUTT0 of a texture (GPU User's Guide, "PDS_DOUTT0"): no TEXFEXT or
 * GAMMA, no anisotropy, a MIPMAPCLAMP (20..17), a POINT or LINEAR MINFILTER
 * (11..10) and MAGFILTER (13..12), either MIPFILTER (bit 9), and a REPEAT,
 * MIRROR, CLAMP or MIRROR_CLAMP UADDRMODE (8..6) and VADDRMODE (5..3), which
 * share an encoding and apply independently. MIPMAPCLAMP 0 and NOTMIPMAP (15)
 * supply the top level only; 1 to 14 supply that many levels after it, which the
 * layout ends at the 1x1 level. The guide reserves 13 and 14; on the DevKit (run
 * 5 fields) they sampled level 2 of a 32x32 chain as 5 to 12 do.
 *
 * The guide allows MIRROR only on SWIZZLED textures, CLAMP only on
 * LINEAR_STRIDED and cube ones, and gxm refuses the rest, but those are gxm's
 * rules: the hardware addresses and filters every texture type alike, with
 * MINFILTER and MAGFILTER independent.
 */
static bool texture_sampling(uint32_t word, SgxTextureLayout *layout)
{
    const unsigned clamp = (word >> 17) & 15;
    const unsigned mag = (word >> 12) & 3, min = (word >> 10) & 3;
    const unsigned u = (word >> 6) & 7, v = (word >> 3) & 7;
    const unsigned dadjust = (word >> 21) & 63;
    /*
     * The software sampler's raw formats also take the border modes, ANISOCTL (16:14) and
     * SADDRMODE (2:0), which changed nothing on the DevKit, and the
     * ANISO (2) and ANISOPOINT (3) filters, which chose the same level as LINEAR.
     * How they filter inside a level was not measured (the levels were constants): ANISO
     * filters as LINEAR here and ANISOPOINT as POINT.
     */
    const bool raw = layout->format == SGX_TEXTURE_RAW;

    if ((word & ~(raw ? 0x07ffffffu : 0x07fe3ff8u)) ||
        (!raw && (mag > 1 || min > 1 || u > SGX_TEXTURE_ADDR_MIRROR_CLAMP ||
                  v > SGX_TEXTURE_ADDR_MIRROR_CLAMP))) {
        return false;
    }
    layout->levels = clamp == 15 ? 1 : clamp + 1;
    /*
     * DADJUST (26..21) is the level of detail bias in eighths from -3.875, zero at 31.
     * The bias only chooses between mip levels, so a texture that
     * supplies one level samples the same texels whatever it asks for. The shell's
     * home screen issues single-level textures with DADJUST 0 next to the base-level
     * palette textures it also draws; A game's mip-mapped PVRT-II textures carry
     * 24, a bias of -0.875, which the host sampler applies.
     */
    layout->dadjust = layout->levels > 1 ? dadjust : 31;
    layout->mag_nearest = mag == 0 || mag == 3;
    layout->min_nearest = min == 0 || min == 3;
    layout->addr_u = u;
    layout->addr_v = v;
    layout->mip_linear = word & (1u << 9);
    return true;
}

/* Mip level n is MAX(size >> n, 1) texels on each side. */
static unsigned texture_level_size(unsigned size, unsigned level)
{
    return MAX(size >> level, 1u);
}

/* Bytes per texel in guest memory; P4 packs two texels in a byte. */
static unsigned texture_texel_bytes(const SgxTextureLayout *layout)
{
    switch (layout->format) {
    case SGX_TEXTURE_RAW:
        return layout->texel_bytes;
    case SGX_TEXTURE_F16_R000:
    case SGX_TEXTURE_F16_SWIZZLE1:
    case SGX_TEXTURE_U5U6U5_BGR:
    case SGX_TEXTURE_U5U6U5_RGB:
        return 2;
    case SGX_TEXTURE_F32_R:
    case SGX_TEXTURE_U8U8U8U8_ABGR:
    case SGX_TEXTURE_U8U8U8U8_1BGR:
    case SGX_TEXTURE_U8U8U8U8_ARGB:
    case SGX_TEXTURE_S8S8S8S8_ABGR:
    case SGX_TEXTURE_U2F10F10F10_ABGR:
    case SGX_TEXTURE_X8U24:
        return 4;
    case SGX_TEXTURE_F16F16F16F16_RGBA:
    case SGX_TEXTURE_F16F16F16F16_ABGR:
        return 8;
    case SGX_TEXTURE_U8U8U8_BGR:
    case SGX_TEXTURE_U8U8U8_RGB:
        return 3;
    default:
        return 1;
    }
}

/*
 * The texel offset of a LINEAR texture's mip level (GPU User's Guide, "Mip
 * Maps" and Table 5): each level before it takes the smallest enclosing power
 * of two of the top level, halved per level, with the width clamped to at least
 * 8 texels. The clamp holds from the top level on: the width rounds up to the
 * 8-texel stride alignment
 * before rounding it to a power of two.
 */
static uint64_t texture_level_offset(const SgxTextureLayout *layout, unsigned level)
{
    const uint64_t width = pow2ceil(layout->width), height = pow2ceil(layout->height);
    uint64_t offset = 0;

    /* A twiddled level is its texels alone; linear rows are padded to 8 texels. */
    for (unsigned n = 0; n < level; n++) {
        offset += MAX(width >> n, layout->twiddled ? 1u : 8u) * MAX(height >> n, 1u);
    }
    return offset;
}

/*
 * A twiddled texel's index: Morton order over the square the shorter side
 * spans, y in the low bit, and the longer side's remaining bits above the
 * interleaved ones (Vita3K's swizzled_texture_to_linear_texture, as the BC
 * block order above). width and height are powers of two; a SWIZZLED_ARBITRARY
 * texture passes its sides rounded up to them.
 */
static size_t texture_twiddle(unsigned x, unsigned y, unsigned width, unsigned height)
{
    const unsigned bits = ctz32(MIN(width, height));
    size_t at = 0;

    for (unsigned b = 0; b < bits; b++) {
        at |= (size_t)((y >> b) & 1) << (2 * b);
        at |= (size_t)((x >> b) & 1) << (2 * b + 1);
    }
    return at | (size_t)((width >= height ? x : y) >> bits) << (2 * bits);
}

/* The 4x4-block formats: BC1 to BC5 and ETC1. */
static bool texture_bc(SgxTextureFormat format)
{
    return (format >= SGX_TEXTURE_BC1 && format <= SGX_TEXTURE_BC3) ||
           (format >= SGX_TEXTURE_UBC4 && format <= SGX_TEXTURE_SBC5) ||
           format == SGX_TEXTURE_ETC1;
}

static bool texture_bc_signed(SgxTextureFormat format)
{
    return format == SGX_TEXTURE_SBC4 || format == SGX_TEXTURE_SBC5;
}

static unsigned texture_bc_block_bytes(SgxTextureFormat format)
{
    return format == SGX_TEXTURE_BC1 || format == SGX_TEXTURE_ETC1 ||
           format == SGX_TEXTURE_UBC4 || format == SGX_TEXTURE_SBC4 ? 8 : 16;
}

/*
 * A block-format mip level: 8 (BC1, ETC1) or 16 bytes per 4x4 block. Under TEXTYPE
 * LINEAR the level is its texels at 4 (8-byte blocks) or 8 bits each, rows of the width
 * rounded up to 8, in whole blocks.
 */
static size_t texture_bc_level_bytes(const SgxTextureLayout *layout, unsigned level)
{
    const size_t blocks_x = DIV_ROUND_UP(texture_level_size(layout->width, level), 4);
    const size_t blocks_y = DIV_ROUND_UP(texture_level_size(layout->height, level), 4);
    const unsigned block_bytes = texture_bc_block_bytes(layout->format);

    if (layout->block_linear) {
        return ROUND_UP((size_t)ROUND_UP(texture_level_size(layout->width, level), 8) *
                        texture_level_size(layout->height, level) * block_bytes / 16,
                        block_bytes);
    }
    return blocks_x * blocks_y * texture_bc_block_bytes(layout->format);
}

/* RGB565 as bytes, each channel's high bits repeated into its low bits. */
static void texture_bc_rgb565(uint16_t c, uint8_t *rgb)
{
    const unsigned r = c >> 11, g = (c >> 5) & 63, b = c & 31;

    rgb[0] = r << 3 | r >> 2;
    rgb[1] = g << 2 | g >> 4;
    rgb[2] = b << 3 | b >> 2;
}

/*
 * One ETC1 block as sixteen RGBA texels, row by row, with the block's 64 bits numbered as
 * OES_compressed_ETC1_RGB8_texture numbers them: bits 63..32 hold the base colours, the
 * tables, DIFF (33) and FLIP (32), bits 31..0 each texel's index, the LSBs in 15..0 and
 * the MSBs in 31..16, texel (x, y) at bit x * 4 + y. On the SGX each 32-bit half is a
 * little-endian word, the colour half first: the DevKit decoded the bytes ff 00 88 00
 * 00 00 00 00 to 2f bb 2f,
 * which is the word 0x008800ff read as bits 63..32: differential, table 7, green base
 * 17, index 0 (+47). The KTX byte order (big-endian) would have given ff 02 8a.
 */
static void texture_etc1_block(const uint8_t *block, uint8_t *texel)
{
    static const int modifier[8][2] = {
        { 2, 8 }, { 5, 17 }, { 9, 29 }, { 13, 42 },
        { 18, 60 }, { 24, 80 }, { 33, 106 }, { 47, 183 },
    };
    const uint32_t high = ldl_le_p(block), indices = ldl_le_p(block + 4);
    const bool diff = high & 2, flip = high & 1;
    const unsigned table[2] = { (high >> 5) & 7, (high >> 2) & 7 };
    int base[2][3];

    for (unsigned c = 0; c < 3; c++) {
        const unsigned shift = 24 - 8 * c;     /* R 31..24, G 23..16, B 15..8 */

        if (diff) {
            const int first = (high >> (shift + 3)) & 31;
            const int second = (first + sextract32(high, shift, 3)) & 31;

            base[0][c] = first << 3 | first >> 2;
            base[1][c] = second << 3 | second >> 2;
        } else {
            base[0][c] = ((high >> (shift + 4)) & 15) * 17;
            base[1][c] = ((high >> shift) & 15) * 17;
        }
    }
    for (unsigned y = 0; y < 4; y++) {
        for (unsigned x = 0; x < 4; x++) {
            const unsigned bit = x * 4 + y, sub = flip ? y >= 2 : x >= 2;
            const unsigned index = ((indices >> (bit + 16)) & 1) << 1 | ((indices >> bit) & 1);
            const int delta = (index & 2 ? -1 : 1) * modifier[table[sub]][index & 1];
            uint8_t *out = texel + (y * 4 + x) * 4;

            for (unsigned c = 0; c < 3; c++) {
                out[c] = MIN(255, MAX(0, base[sub][c] + delta));
            }
            out[3] = 255;
        }
    }
}

/*
 * One 4x4 block as sixteen RGBA texels, row by row (the S3TC formats BC1, BC2
 * and BC3), as the DevKit decodes them: the interpolated colours
 * and alphas round to nearest, and BC2 and BC3 colour follows BC1's rule too:
 * three colours and black when colour 0 is not above colour 1. In BC2 and BC3
 * that black keeps the alpha block's alpha.
 */
/* Floor division, as the alpha interpolation rounds for signed endpoints too. */
static int texture_floor_div(int n, int d)
{
    return n >= 0 ? n / d : -((-n + d - 1) / d);
}

/*
 * An 8-byte alpha block (BC3's alpha, BC4, each BC5 half) as 16 values, texel by texel:
 * (n a0 + (d - n) a1 + d / 2) / d rounded down, with d 7 when a0 > a1, else 5 and the two
 * constants. The signed forms read -128 as -127 and end in -127 and 127 (DevKit,
 * every BC3, BC4 and BC5 sample).
 */
static void texture_bc_alpha(const uint8_t *block, bool is_signed, int *out)
{
    const int a0 = is_signed ? MAX((int8_t)block[0], -127) : block[0];
    const int a1 = is_signed ? MAX((int8_t)block[1], -127) : block[1];
    const uint64_t codes = ldq_le_p(block) >> 16;
    int value[8] = { a0, a1 };

    for (int k = 1; k < 7; k++) {
        if (a0 > a1) {
            value[k + 1] = texture_floor_div((7 - k) * a0 + k * a1 + 3, 7);
        } else if (k < 5) {
            value[k + 1] = texture_floor_div((5 - k) * a0 + k * a1 + 2, 5);
        }
    }
    if (a0 <= a1) {
        value[6] = is_signed ? -127 : 0;
        value[7] = is_signed ? 127 : 255;
    }
    for (unsigned i = 0; i < 16; i++) {
        out[i] = value[(codes >> (3 * i)) & 7];
    }
}

static void texture_bc_block(SgxTextureFormat format, const uint8_t *block, uint8_t *texel)
{
    if (format == SGX_TEXTURE_ETC1) {
        texture_etc1_block(block, texel);
        return;
    }
    /*
     * BC4 fills red and BC5 red and green; the other lanes are undefined on the DevKit and
     * read 0, 0 and 1 here. A signed block's values stay two's complement bytes, which
     * sgx_texture_decode turns into half floats.
     */
    if (format >= SGX_TEXTURE_UBC4 && format <= SGX_TEXTURE_SBC5) {
        const bool two = format >= SGX_TEXTURE_UBC5;
        int red[16], green[16] = { 0 };

        texture_bc_alpha(block, texture_bc_signed(format), red);
        if (two) {
            texture_bc_alpha(block + 8, texture_bc_signed(format), green);
        }
        for (unsigned i = 0; i < 16; i++) {
            texel[i * 4] = red[i];
            texel[i * 4 + 1] = green[i];
            texel[i * 4 + 2] = 0;
            texel[i * 4 + 3] = 0xff;
        }
        return;
    }
    const uint8_t *color = format == SGX_TEXTURE_BC1 ? block : block + 8;
    const uint16_t c0 = lduw_le_p(color), c1 = lduw_le_p(color + 2);
    const uint32_t indices = ldl_le_p(color + 4);
    const bool four = c0 > c1;
    uint8_t palette[4][4];

    texture_bc_rgb565(c0, palette[0]);
    texture_bc_rgb565(c1, palette[1]);
    for (unsigned k = 0; k < 3; k++) {
        palette[2][k] = four ? (2 * palette[0][k] + palette[1][k] + 1) / 3 :
                               (palette[0][k] + palette[1][k] + 1) / 2;
        palette[3][k] = four ? (palette[0][k] + 2 * palette[1][k] + 1) / 3 : 0;
    }
    palette[0][3] = palette[1][3] = palette[2][3] = 255;
    palette[3][3] = four ? 255 : 0;
    for (unsigned i = 0; i < 16; i++) {
        memcpy(texel + i * 4, palette[(indices >> (2 * i)) & 3], 4);
    }
    if (format == SGX_TEXTURE_BC2) {
        const uint64_t alpha = ldq_le_p(block);

        for (unsigned i = 0; i < 16; i++) {
            texel[i * 4 + 3] = ((alpha >> (4 * i)) & 15) * 17;
        }
    } else if (format == SGX_TEXTURE_BC3) {
        int alpha[16];

        texture_bc_alpha(block, false, alpha);
        for (unsigned i = 0; i < 16; i++) {
            texel[i * 4 + 3] = alpha[i];
        }
    }
}

/*
 * A twiddled BC level: blocks in Morton order over the block grid, y in the
 * low bit, the longer side's remaining bits above the interleaved ones (as
 * Vita3K's resolve_z_order_compressed_image lays out gxm's swizzled BCn).
 */
static void texture_bc_decode(SgxTextureFormat format, const uint8_t *data, unsigned width,
                              unsigned height, uint8_t *rgba)
{
    const unsigned blocks_x = DIV_ROUND_UP(width, 4), blocks_y = DIV_ROUND_UP(height, 4);
    const unsigned least = MIN(blocks_x, blocks_y), bits = ctz32(least);
    const unsigned block_bytes = texture_bc_block_bytes(format);

    for (unsigned i = 0; i < blocks_x * blocks_y; i++) {
        unsigned x = 0, y = 0;
        uint8_t texel[64];

        for (unsigned b = 0; b < bits; b++) {
            y |= ((i >> (2 * b)) & 1) << b;
            x |= ((i >> (2 * b + 1)) & 1) << b;
        }
        if (blocks_x >= blocks_y) {
            x |= (i >> (2 * bits)) << bits;
        } else {
            y |= (i >> (2 * bits)) << bits;
        }
        texture_bc_block(format, data + (size_t)i * block_bytes, texel);
        for (unsigned ty = 0; ty < 4 && y * 4 + ty < height; ty++) {
            for (unsigned tx = 0; tx < 4 && x * 4 + tx < width; tx++) {
                memcpy(rgba + ((size_t)(y * 4 + ty) * width + x * 4 + tx) * 4,
                       texel + (ty * 4 + tx) * 4, 4);
            }
        }
    }
}

/*
 * A block-format level under TEXTYPE LINEAR: texel i = y * stride + x, rows of the width
 * rounded up to 8 texels, is texel i % 16 (row by row) of block i / 16, for 8- and 16-byte
 * blocks alike. On the DevKit a 16x8 LINEAR UBC1 read block 1 across the second texel row
 * and block 5 across the sixth, every 8x8
 * LINEAR BC1-5 and ETC1 sample measured fits, and so do
 * BC1, BC3 and ETC1 at widths 4, 12 and 20, which a stride of the width misses.
 */
static void texture_block_linear_decode(SgxTextureFormat format, const uint8_t *data,
                                        unsigned width, unsigned height, uint8_t *rgba)
{
    const size_t stride = ROUND_UP(width, 8);
    const unsigned block_bytes = texture_bc_block_bytes(format);
    const uint8_t *decoded = NULL;
    uint8_t texel[64];

    for (unsigned y = 0; y < height; y++) {
        for (unsigned x = 0; x < width; x++) {
            const size_t i = y * stride + x;
            const uint8_t *block = data + i / 16 * block_bytes;

            if (block != decoded) {
                texture_bc_block(format, block, texel);
                decoded = block;
            }
            memcpy(rgba + ((size_t)y * width + x) * 4, texel + (i % 16) * 4, 4);
        }
    }
}

static bool texture_pvrtc(SgxTextureFormat format)
{
    return format >= SGX_TEXTURE_PVRT2BPP && format <= SGX_TEXTURE_PVRTII4BPP;
}

static bool texture_pvrtc_2bpp(SgxTextureFormat format)
{
    return format == SGX_TEXTURE_PVRT2BPP || format == SGX_TEXTURE_PVRTII2BPP;
}

/*
 * Bytes of a PVRTC mip level: a 64-bit word per 4x4 (4bpp) or 8x4 (2bpp)
 * block, at least one word (GPU User's Guide, "Cubic Environment Maps"; an 8x8 2bpp
 * texture is one word wide on the DevKit).
 */
static size_t texture_pvrtc_level_bytes(const SgxTextureLayout *layout, unsigned level)
{
    const bool two = texture_pvrtc_2bpp(layout->format);
    const size_t width = MAX(texture_level_size(layout->width, level), two ? 8u : 4u);
    const size_t height = MAX(texture_level_size(layout->height, level), 4u);

    if (layout->block_linear) {
        /* A word a texel (sgx_pvrtc_decode_linear); LINEAR has one level. */
        return (size_t)layout->width * layout->height * 8;
    }
    return width * height * (two ? 2 : 4) / 8;
}

/*
 * TEXFEXT with TEXTYPE 2D: a power-of-two texture, USIZE (19..16) and VSIZE
 * (3..0) its log2 sizes, in the twiddled order the extended PVRTC formats
 * (TEXFORMAT 0 to 3: PVRT 2bpp, PVRT 4bpp, PVRT-II 2bpp, PVRT-II 4bpp)
 * store their blocks in, or the Morton block order of BC1, BC2 and
 * BC3 (TEXFORMAT 5 to 7, gxm's UBC1 to UBC3 formats 0x85 to 0x87; the
 * numbering is inferred from that order, not documented). A game's first
 * scene samples 256x256 PVRT-II 4bpp and BC3 textures
 * (83101600/03080008/.../80000000, 83101600/07080008/.../80000000).
 * Normalised, ABGR swizzle only.
 */
/*
 * sRGB colour bytes as linear half floats, alpha as stored (DOUTT0 GAMMA). A byte
 * has 256 values, so both curves are tables, filled on first use.
 */
static void texture_srgb_half(const uint8_t *srgb, uint8_t *out)
{
    static uint16_t linear[256], plain[256];
    static bool filled;

    if (!qatomic_load_acquire(&filled)) {
        for (unsigned n = 0; n < 256; n++) {
            const float c = n / 255.0f;

            plain[n] = vec_to_half(c);
            linear[n] = vec_to_half(c <= 0.04045f ? c / 12.92f :
                                    powf((c + 0.055f) / 1.055f, 2.4f));
        }
        qatomic_store_release(&filled, true);
    }
    for (unsigned k = 0; k < 4; k++) {
        stw_le_p(out + k * 2, (k == 3 ? plain : linear)[srgb[k]]);
    }
}

static bool texture_layout_compressed(const uint32_t words[4], SgxTextureLayout *layout,
                                      bool sampled, Error **errp)
{
    /*
     * TEXFORMAT 4 is ETC1: gxm's undocumented 0x84000000, which vitaGL uses; the DevKit
     * samples it under plain sceGxmInitialize (texture_etc1_block). Its blocks are taken
     * in the BC formats' Morton order, which one solid colour does not show.
     */
    static const SgxTextureFormat formats[12] = {
        SGX_TEXTURE_PVRT2BPP, SGX_TEXTURE_PVRT4BPP,
        SGX_TEXTURE_PVRTII2BPP, SGX_TEXTURE_PVRTII4BPP,
        SGX_TEXTURE_ETC1, SGX_TEXTURE_BC1, SGX_TEXTURE_BC2, SGX_TEXTURE_BC3,
        SGX_TEXTURE_UBC4, SGX_TEXTURE_SBC4, SGX_TEXTURE_UBC5, SGX_TEXTURE_SBC5,
    };
    const unsigned format = (words[1] >> 24) & 31;
    const unsigned usize = (words[1] >> 16) & 15, vsize = words[1] & 15;
    const bool cube = (words[1] >> 29) == 2;
    /*
     * TEXTYPE LINEAR, 12-bit sizes less one: the block formats (texture_block_linear_decode)
     * and PVRTC, a word a texel (sgx_pvrtc_decode_linear).
     */
    const bool linear = (words[1] >> 29) == 3;
    /*
     * GAMMA (bit 27) on a compressed format: the decoded colour is sRGB, as for
     * U8888 below. A game's level samples a 32x32 BC3 cube map so
     * (8bea1690/47050005).
     */
    const bool gamma = !sampled && (words[0] & (1u << 27));
    size_t bytes = 0;

    /*
     * The software sampler reads a block format as the RAW texel of its decode (below), so
     * its swizzle, NORM and GAMMA mode (28:27) apply as there. The host raster takes the
     * decoded colour under swizzle 0 with NORM, and sRGB under GAMMA; GAMMA on BC4 and BC5
     * is not modelled there.
     */
    layout->format = sampled ? SGX_TEXTURE_RAW : SGX_TEXTURE_P4;
    if (format >= ARRAY_SIZE(formats) || (gamma && format >= 8) ||
        (linear ? !texture_bc(formats[format]) && !texture_pvrtc(formats[format]) :
                  usize > 12 || vsize > 12 || (words[1] & 0x00f0fff0)) ||
        (cube && usize != vsize) ||
        (!sampled && ((words[2] & 3) || (words[3] & 0xfc000000) != 0x80000000)) ||
        !texture_sampling(words[0] & (sampled ? 0x67ffffff : 0x77ffffff), layout) ||
        (sampled && (layout->addr_u >= SGX_TEXTURE_ADDR_REPEAT_IGNORE_BORDER ||
                     layout->addr_v >= SGX_TEXTURE_ADDR_REPEAT_IGNORE_BORDER)) ||
        (linear && layout->levels > 1)) {
        error_setg(errp, "unsupported texture state %08x/%08x/%08x/%08x",
                   words[0], words[1], words[2], words[3]);
        return false;
    }
    layout->format = formats[format];
    layout->gamma = gamma;
    layout->block_linear = linear;
    layout->width = linear ? ((words[1] >> 12) & 4095) + 1 : 1u << usize;
    layout->height = linear ? (words[1] & 4095) + 1 : 1u << vsize;
    /* A MIPMAPCLAMP past the 1x1 level ends there, as for the uncompressed formats. */
    layout->levels = MIN(layout->levels, 1 + MAX(usize, vsize));
    layout->dadjust = layout->levels > 1 ? layout->dadjust : 31;
    for (unsigned level = 0; level < layout->levels; level++) {
        bytes += texture_bc(layout->format) ? texture_bc_level_bytes(layout, level) :
                                              texture_pvrtc_level_bytes(layout, level);
    }
    layout->f16 = gamma || texture_bc_signed(layout->format);
    layout->cube = cube;
    layout->index_bytes = bytes;
    layout->palette_bytes = 0;
    if (cube) {
        /*
         * TEXTYPE CEM (2): six square faces, +X, -X, +Y, -Y, +Z, -Z, each its whole mip
         * chain. Following Vita3K's texture cache (renderer/texture/cache.cpp, GPL-2.0):
         * a face with mip maps holds every level down to 1x1 whatever MIPMAPCLAMP
         * supplies and starts on a 2 KiB boundary once it is 32x32 texels or larger,
         * otherwise on a 4-byte one; a NOTMIPMAP (15) face is its top level alone.
         */
        const bool mipmapped = ((words[0] >> 17) & 15) != 15;
        size_t face = 0;

        for (unsigned level = 0; level < (mipmapped ? usize + 1 : 1); level++) {
            face += texture_bc(layout->format) ? texture_bc_level_bytes(layout, level) :
                                                 texture_pvrtc_level_bytes(layout, level);
        }
        layout->face_bytes = ROUND_UP(face, mipmapped && usize >= 5 ? 2048 : 4);
        layout->index_bytes = 5 * layout->face_bytes + bytes;
    }
    if (sampled) {
        /*
         * The DevKit read a block format as the bytes of its decoded texel: BC4 as U8 or S8 and BC5 as U8U8 or S8S8, under their swizzles,
         * and the four-channel formats as U8U8U8U8, whose swizzle only makes alpha one
         * (bit 2; the red and blue swap and the mirror did nothing). NORM off reads the
         * bytes as integers; the raw query returns them in word 0.
         */
        const SgxTextureFormat block = layout->format;
        const bool one = block == SGX_TEXTURE_UBC4 || block == SGX_TEXTURE_SBC4;
        const bool two = block == SGX_TEXTURE_UBC5 || block == SGX_TEXTURE_SBC5;
        const unsigned swizzle = (words[3] >> 28) & 7;

        layout->blocks = true;
        layout->block_format = block;
        layout->format = SGX_TEXTURE_RAW;
        layout->code = one ? (texture_bc_signed(block) ? 0x01 : 0x00) :
                       two ? (texture_bc_signed(block) ? 0x08 : 0x07) : 0x0c;
        layout->texel_bytes = one ? 1 : two ? 2 : 4;
        layout->swizzle1 = one || two ? swizzle : swizzle & 4;
        layout->norm = words[3] >> 31;
        layout->gamma_mode = (words[0] >> 27) & 3;
        layout->lod_min = (words[2] & 3) << 2 | ((words[3] >> 26) & 3);
        layout->f16 = layout->f32 = layout->gamma = false;
    }
    return true;
}

/*
 * The decoded format of an uncompressed TEXFORMAT (as TEXTYPE LINEAR's 0x6X/0x7X000000) and
 * DOUTT3 word, into layout's format, f16, f32 and swizzle1; false if it is not modelled.
 */
static bool texture_uncompressed_format(uint32_t format, uint32_t word3, bool fext,
                                        SgxTextureLayout *layout)
{
    /*
     * T1_TEXTYPE LINEAR (3) formats with NORM (T3 bit 31) and neither LODMIN
     * nor a palette, by T1_TEXFORMAT (28..24) and T3_SWIZ (30..28). SWIZ orders
     * the ABGR result of a 1-component format (GPU User's Guide Table 72), so
     * R000 reads the texel as alpha and 1RRR as red, green and blue under an
     * alpha of one. It orders the memory of a 4-component format from high to
     * low: ABGR and ARGB U8U8U8U8 texels start with their red and blue bytes,
     * and an RGBA F16F16F16F16 texel ends with its red word. The initial setup's
     * iris reads U8 R000 and an ARGB mip chain, and a later draw into its target
     * a U8 1RRR texture; SWIZ takes gxm's SCE_GXM_TEXTURE_SWIZZLE1 numbering (R000 6,
     * 1RRR 5), so a game's 384x192 U8 with SWIZ 1 is 000R, the texel in red alone; libpaf reads F16 R000, its ABGR and RGBA render targets
     * and ABGR textures; A game samples a 960x544 X8U8U8U8_1BGR (SWIZ 4) texture.
     */
    static const struct {
        uint32_t format, word3;
        SgxTextureFormat decoded;
        bool f16;
        bool fext;              /* DOUTT0 TEXFEXT selects the extended format set */
    } linear[] = {
        { 0x60000000, 0xe0000000, SGX_TEXTURE_U8_R000, false },
        { 0x60000000, 0xd0000000, SGX_TEXTURE_U8_1RRR, false },
        { 0x60000000, 0x90000000, SGX_TEXTURE_U8_000R, false },
        { 0x6b000000, 0xe0000000, SGX_TEXTURE_F16_R000, true },
        { 0x6c000000, 0x80000000, SGX_TEXTURE_U8U8U8U8_ABGR, false },
        { 0x6c000000, 0xc0000000, SGX_TEXTURE_U8U8U8U8_1BGR, false },
        { 0x6c000000, 0x90000000, SGX_TEXTURE_U8U8U8U8_ARGB, false },
        { 0x7b000000, 0xa0000000, SGX_TEXTURE_F16F16F16F16_RGBA, true },
        { 0x7b000000, 0x80000000, SGX_TEXTURE_F16F16F16F16_ABGR, true },
        /*
         * SGX543's TEXFORMAT 13 is S8888:
         * A game reads each 32-bit half of its F32F32 G-buffer, whose normals it
         * packs with VPCK S8, as a strided S8888 texture twice the target's width.
         */
        { 0x6d000000, 0x80000000, SGX_TEXTURE_S8S8S8S8_ABGR, true },
        /*
         * With TEXFEXT, TEXFORMAT 26 is 2F10F10F10: red in bits 9..0,
         * green and blue above it, alpha in 31..30, as the PBE's U2F10F10F10 stores
         * them. A game samples its lighting pass's F10 result so.
         */
        { 0x7a000000, 0x80000000, SGX_TEXTURE_U2F10F10F10_ABGR, true, true },
        /*
         * With TEXFEXT, TEXFORMAT 24 is U8U8U8 (code 0x98), which a three-component SWIZ
         * mirrors (psp2-sgx-tex.c tex_raw_swizzle): SWIZ 0 reads red from the first byte,
         * SWIZ 1 blue. An RGB8 framebuffer with the bytes blue, green and red reads as a
         * linear U8U8U8 under SWIZ 1.
         */
        { 0x78000000, 0x80000000, SGX_TEXTURE_U8U8U8_BGR, false, true },
        { 0x78000000, 0x90000000, SGX_TEXTURE_U8U8U8_RGB, false, true },
        /*
         * TEXFORMAT 5 is U5U6U5: red in bits 4..0, green 10..5 and blue 15..11 under SWIZ 0,
         * the fields mirrored under SWIZ 1 (the hardware's rule for a three-component
         * format, psp2-sgx-tex.c tex_raw_swizzle), each widened by repeating its bits, alpha
         * one.
         */
        { 0x65000000, 0x80000000, SGX_TEXTURE_U5U6U5_BGR, false },
        { 0x65000000, 0x90000000, SGX_TEXTURE_U5U6U5_RGB, false },
    };

    for (unsigned n = 0; n < ARRAY_SIZE(linear); n++) {
        if (format == linear[n].format && word3 == linear[n].word3 && fext == linear[n].fext) {
            layout->format = linear[n].decoded;
            layout->f16 = linear[n].f16;
            layout->f32 = false;
            return true;
        }
    }
    /*
     * The one-component U8 (TEXFORMAT 0), F16 (11) and F32 (18) under the other SWIZ values
     * of GPU User's Guide Table 11, gxm's SCE_GXM_TEXTURE_SWIZZLE1 numbering: R, 000R, 111R,
     * RRRR, 0RRR, 1RRR, R000, R111, each in ABGR order. SWIZZLE1_R leaves green, blue and
     * alpha undefined; they read 0, 0 and 1 here. The DevKit filtered an F16 RRRR texture.
     * F32 is modelled under
     * SWIZZLE1_R alone, which returns one F32 word (the guide's "float" query format).
     */
    if (!fext && (word3 & ~0x70000000u) == 0x80000000) {
        layout->swizzle1 = (word3 >> 28) & 7;
        layout->f16 = format == 0x6b000000;
        layout->f32 = format == 0x72000000;
        if (format == 0x60000000) {
            layout->format = SGX_TEXTURE_U8_SWIZZLE1;
            return true;
        }
        if (format == 0x6b000000) {
            layout->format = SGX_TEXTURE_F16_SWIZZLE1;
            return true;
        }
        if (format == 0x72000000 && !layout->swizzle1) {
            layout->format = SGX_TEXTURE_F32_R;
            return true;
        }
    }
    return false;
}

/*
 * F32 does not filter: the DevKit magnified a 2x1 F32 texture of 0 and 1 under MAGFILTER
 * LINEAR as 0 0 0 0 255 255 255 255 across it, where F16 gave a ramp (the GPU User's Guide filters F32 only for a
 * shadow compare). MINFILTER is taken the same way, which the guide's rule implies but
 * which was not measured.
 */
static void texture_f32_point(SgxTextureLayout *layout)
{
    if (layout->format == SGX_TEXTURE_F32_R ||
        (layout->format == SGX_TEXTURE_RAW &&
         (layout->code == 0x12 || layout->code == 0x13 || layout->code == 0x1e))) {
        layout->mag_nearest = layout->min_nearest = true;
    }
}

/*
 * The software sampler's uncompressed formats (sgx_texture_layout_sampled): the standard codes
 * 0x00-0x1f and the extended 0x98-0x9a (TEXFEXT << 7 | TEXFORMAT) under every swizzle, NORM
 * and gamma mode, which psp2-sgx-tex.c converts per query as measured on a DevKit
 * across every format, swizzle and mode. Gamma 1 or 3 page-faults the GPU
 * on the 64-bit formats and those with 9-, 10- or 11-bit fields (0x0e, 0x19, 0x1a, 0x9a):
 * those are not taken. U8U8U8 and S8S8S8 are three bytes a texel.
 */
static bool texture_raw_format(const uint32_t words[4], bool fext, SgxTextureLayout *layout)
{
    static const uint8_t bytes[32] = {
        1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 4, 4, 4, 4,
        4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 8, 8, 8, 8, 8,
    };
    const unsigned format = (words[1] >> 24) & 31;
    const unsigned code = (unsigned)fext << 7 | format;
    const unsigned gamma = (words[0] >> 27) & 3;
    const bool yuv = code >= 0x90 && code <= 0x92;
    const bool palette = code == 0x94 || code == 0x95;

    if ((fext && !yuv && !palette && (format < 0x18 || format > 0x1a)) ||
        ((gamma & 1) && (code == 0x0e || code == 0x19 || code == 0x1a || code == 0x9a ||
                         (!fext && format >= 0x1b)))) {
        return false;
    }
    layout->format = SGX_TEXTURE_RAW;
    layout->code = code;
    layout->texel_bytes = !fext ? bytes[format] : code == 0x9a ? 4 : yuv || palette ? 1 : 3;
    layout->norm = words[3] >> 31;
    layout->gamma_mode = gamma;
    layout->swizzle1 = (words[3] >> 28) & 7;
    layout->lod_min = (words[2] & 3) << 2 | ((words[3] >> 26) & 3);
    layout->f16 = layout->f32 = false;
    /*
     * P4 and P8 look up PALETTEADDR << 6, one U8U8U8U8 word an index, which then reads as a
     * U8U8U8U8 texel under the texture's swizzle, NORM and gamma (SWIZZLED and LINEAR
     * draws on the DevKit and the shell's LINEAR palettes). YUV decodes to U8U8U8U8 words with
     * alpha one; its swizzle picks the order and the CSC. How gamma changes YUV was not
     * measured (not by the sRGB curve): it is not applied.
     */
    if (palette || yuv) {
        layout->code = 0x0c;
        layout->palette_bits = palette ? (code == 0x94 ? 4 : 8) : 0;
        layout->yuv = yuv ? code : 0;
        if (yuv) {
            layout->yuv_swizzle = layout->swizzle1;
            layout->swizzle1 = 0;
            layout->gamma_mode = 0;
        }
    }
    return true;
}

/*
 * DOUTT3's PALETTEADDR (25:0) matters to P4 and P8 alone: with a palette address in every
 * texture's word 3, the DevKit sampled the other formats as if it were 0. Only NORM, SWIZ and LODMIN's low bits (31:26)
 * are compared below.
 */
static bool texture_layout(const uint32_t words[4], SgxTextureLayout *layout, bool sampled,
                           Error **errp)
{
    const unsigned type = words[1] >> 29;
    const bool fext = words[0] >> 31;
    /*
     * U8U8U8, S8S8S8, U2F10F10F10, YUV, P4 and P8 take the uncompressed layouts in the
     * software sampler.
     */
    const unsigned ext = (words[1] >> 24) & 31;
    const bool raw_fext = sampled && fext && ((ext >= 0x18 && ext <= 0x1a) ||
                                              (ext >= 0x10 && ext <= 0x12) ||
                                              ext == 0x14 || ext == 0x15);
    const unsigned usize = (words[1] >> 16) & 15, vsize = words[1] & 15;
    /*
     * TEXTYPE TILED (4) takes the formats and swizzles of STRIDE (3) in 32x32-texel
     * tiles, each row-major, the tiles row-major across the width rounded up to a
     * tile: the layout a tiled PBE surface
     * writes, which a game's lighting pass reads back from its F16x4 G-buffer.
     * One level only.
     */
    const bool tiled = type == 4;
    /*
     * TEXTYPE 2D (0) without TEXFEXT is gxm's SCE_GXM_TEXTURE_SWIZZLED of an
     * uncompressed format: log2 sizes in bits 19..16 and 3..0, as the compressed
     * formats have them, and the texels twiddled. A game's level draws a 16x16
     * U8888 so (0c040004, sampling word 0). TEXTYPE CEM (2) is gxm's
     * SCE_GXM_TEXTURE_CUBE: six square twiddled faces, as the compressed cube maps
     * below lay them out. A game's level samples a 32x32 U8888 one with GAMMA
     * (0bea1690/4c050005).
     *
     * A 2D side of 8192 to 32768 (log2 13 to 15, beyond gxm's 4096) scales the
     * coordinates by its size but addresses texel x & 4095: the DevKit sampled a
     * 8192x1, 16384x1 and 32768x1 U8888 (and 1xN) at the texel wanted modulo 4096.
     * Such a texture decodes its
     * first 4096 texels on that side, whose Morton order the wider one shares, and has
     * one level here.
     */
    const bool cube = type == 2;
    /*
     * TEXTYPE 1 is reserved on SGX543:
     * the DevKit sampled it as SWIZZLED with log2 sizes, USIZE 19:16 and VSIZE 3:0, the
     * other bits of the size fields ignored (0x017013, a 24x20's sizes less one, sampled
     * as 2x8).
     */
    const bool twiddled = (type == 0 || (sampled && type == 1) || cube) &&
                          (!fext || raw_fext) && (type == 1 || !(words[1] & 0x00f0fff0)) &&
                          (!cube || (usize == vsize && usize <= 12));
    /*
     * TEXTYPE 5 is SWIZZLED_ARBITRARY: the sizes less one in 12-bit
     * fields as STRIDE has them, the texels twiddled over the sides rounded up to powers
     * of two, as gxm's sceGxmTextureInitSwizzledArbitrary lays them out. On the DevKit a
     * 6x5 one sampled its texels, and REPEAT and MIRROR worked over its own size.
     * Uncompressed and one level only.
     * TEXTYPE 7, CUBE_ARBITRARY, is six such faces back to back, each its twiddled square
     * of the rounded-up sides: a 24x20 one read face +Z at texel 4096 + t(x, y) (32x32
     * faces).
     */
    const bool arbitrary = (type == 5 || type == 7) && (!fext || raw_fext);
    const uint32_t format = tiled || twiddled || arbitrary ?
                            (words[1] & 0x1f000000) | 0x60000000 : words[1] & 0xff000000;

    /* No format taken yet: texture_sampling tells SGX_TEXTURE_RAW's by it. */
    layout->format = SGX_TEXTURE_P4;
    layout->width = twiddled ? 1u << MIN(usize, 12) : ((words[1] >> 12) & 4095) + 1;
    layout->height = twiddled ? 1u << MIN(vsize, 12) : (words[1] & 4095) + 1;
    layout->scale_width = twiddled && usize > 12 ? 1u << usize : 0;
    layout->scale_height = twiddled && vsize > 12 ? 1u << vsize : 0;
    layout->levels = 1;
    layout->f32 = false;
    layout->gamma = false;
    layout->tiled = tiled;
    layout->twiddled = twiddled || arbitrary;
    layout->stride = 0;
    layout->strided = false;
    layout->block_linear = false;
    layout->swizzle1 = 0;
    layout->code = layout->texel_bytes = layout->gamma_mode = 0;
    layout->norm = true;
    layout->border_side = layout->border_texels = layout->border_step = 0;
    layout->image_offset = 0;
    layout->lod_min = layout->palette_bits = layout->yuv = layout->yuv_swizzle = 0;
    layout->addr_u = layout->addr_v = SGX_TEXTURE_ADDR_CLAMP;
    layout->mip_linear = false;
    layout->cube = false;
    layout->face_bytes = 0;
    layout->blocks = false;
    if (fext && (type == 0 || type == 2 || type == 3) && ((words[1] >> 24) & 31) < 12) {
        return texture_layout_compressed(words, layout, sampled, errp);
    }
    /*
     * Observed normalized, base-level P4 or P8 with T3_SWIZ ABGR (0) or
     * 1BGR (4), which reads the palette entry's colour under an alpha of one (GPU User's
     * Guide Table 72, as for the 1RRR single-component order above). DOUTT0 carries
     * TEXFEXT (bit 31), which the palette formats need, over the sampling fields of any
     * other texture: the shell's are clamp/clamp (0x80001490) and SceDbRecovery's 64x14
     * P8 repeats in U (0x80001410); Settings draws a 960x544 P8 with POINT filters
     * (0x83e00090), which the decoded texels take like any other texture. Other LOD, filter, gamma, swizzle or packing modes
     * are rejected.
     */
    if (!sampled && fext && (format == 0x74000000 || format == 0x75000000) &&
        !(words[2] & 3) && ((words[3] & 0xfc000000) == 0x80000000 ||
                            (words[3] & 0xfc000000) == 0xc0000000) &&
        texture_sampling(words[0] & 0x7fffffff, layout) && layout->levels == 1 &&
        !layout->mip_linear) {
        const bool p8 = format == 0x75000000;
        const bool opaque = (words[3] & 0x70000000) == 0x40000000;

        layout->format = p8 ? (opaque ? SGX_TEXTURE_P8_1BGR : SGX_TEXTURE_P8) :
                              (opaque ? SGX_TEXTURE_P4_1BGR : SGX_TEXTURE_P4);
        layout->f16 = false;
        layout->index_bytes = ROUND_UP(layout->width, 8) / (p8 ? 1 : 2) * layout->height;
        layout->palette_bytes = p8 ? 1024 : 64;
        return true;
    }
    /*
     * TEXTYPE 6 is SGX543's NP2_STRIDE_EXT, gxm's LINEAR_STRIDED. The stride, less one,
     * in 32-bit words, takes DOUTT0 bits 26..17 (stride bits 12..3), 11..9 (2..0) and
     * 2..1 (14..13), over the LOD, filter
     * and address fields it borrows; what is left samples as usual, MINFILTER (whose bits
     * carry stride) taken as MAGFILTER, one level and no bias. On the DevKit:
     * - REPEAT and MIRROR wrap over the size rounded up to a power of two and then clamp
     *   to the texture: a 6x5 U8888 at stride 40 read u 2 3 4 5 5 5 | 0..5 | 5 5 0 1 2 3
     *   under REPEAT and 5..0 | 0..5 | 5 5 5 5 5 4 under MIRROR; MIRROR_CLAMP clamps as usual (psp2-sgx-tex.c tex_address);
     * - an 8-byte format reads a row every stride rounded down to 8 bytes: an F16x4 4x4
     *   at stride 36 read as one at 32.
     * TEXFORMAT 21 X8U24, gxm's X8U24 base format 0x15000000, is a
     * depth-stencil surface read back, as a game samples the I24ZI8S depth its scene
     * render stores: depth decodes to the red lane as an unsigned normalised float and
     * the stencil byte to green, as written; the channel order of other swizzles than
     * the observed 80000000 is not known. The other formats are those of TEXTYPE
     * LINEAR. U8U8U8 (TEXFEXT 24) read its first row and then zeros on the DevKit:
     * where its later rows are is not known, and it is not modelled.
     */
    if (type == 6 && (!fext || raw_fext)) {
        const unsigned words32 = ((((words[0] >> 17) & 0x3ff) << 3) | ((words[0] >> 9) & 7) |
                                  (((words[0] >> 1) & 3) << 13)) + 1;
        const uint32_t base = (words[1] & 0x1f000000) | 0x60000000;
        const bool raw = sampled && texture_raw_format(words, fext, layout);
        const bool gamma = !raw && (words[0] & (1u << 27)) && base == 0x6c000000;
        unsigned texel, stride;

        if (raw) {
            /* taken above */
        } else if (base == 0x75000000 && (words[3] & 0xfc000000) == 0x80000000) {
            layout->format = SGX_TEXTURE_X8U24;
            layout->f16 = false;
            layout->f32 = true;
        } else if (!texture_uncompressed_format(base, words[3] & 0xfc000000, false, layout)) {
            error_setg(errp, "unsupported texture state %08x/%08x/%08x/%08x",
                       words[0], words[1], words[2], words[3]);
            return false;
        }
        if ((!raw && (words[2] & 3)) ||
            !texture_sampling(words[0] & ~0x07fe0e06u & ~(raw ? 0x98000000u : gamma ? 1u << 27 : 0),
                              layout)) {
            error_setg(errp, "unsupported texture state %08x/%08x/%08x/%08x",
                       words[0], words[1], words[2], words[3]);
            return false;
        }
        texel = texture_texel_bytes(layout);
        stride = words32 * 4 / texel;
        if (stride < layout->width) {
            error_setg(errp, "LINEAR_STRIDED stride %u texels under its width %u", stride,
                       layout->width);
            return false;
        }
        layout->gamma = gamma;
        layout->f16 |= gamma;
        layout->min_nearest = layout->mag_nearest;
        layout->stride = stride;
        layout->strided = true;
        layout->index_bytes = ((size_t)stride * (layout->height - 1) + layout->width) * texel;
        layout->palette_bytes = 0;
        texture_f32_point(layout);
        return true;
    }
    /*
     * DOUTT0 GAMMA (bit 27) is gxm's SCE_GXM_TEXTURE_GAMMA_BGR on
     * a four-component format: the red, green and blue bytes are sRGB and read as linear,
     * alpha as stored. Such a texture decodes to half floats, which keep the dark end's
     * precision. A game's lighting pass reads its albedo this way, a 1536x384 U8888.
     */
    const bool raw = sampled && (type == 3 || tiled || twiddled || arbitrary) &&
                     (!fext || raw_fext) && texture_raw_format(words, fext, layout);
    const bool gamma = !raw && (words[0] & (1u << 27)) && format == 0x6c000000;

    if ((type == 3 || tiled || twiddled || arbitrary) &&
        (raw || texture_uncompressed_format(format, words[3] & 0xfc000000, fext, layout)) &&
        (raw || !(words[2] & 3)) &&
        texture_sampling(words[0] & ~(raw ? 0x18000000u : gamma ? 1u << 27 : 0) & 0x7fffffff,
                         layout)) {
        /*
         * MIPMAPCLAMP past the 1x1 level: on the DevKit a 32x32 with clamp 6-14 sampled
         * level 2 as clamp 5 does. Levels past 1x1 were not sampled; the chain stops there.
         */
        const unsigned last = MIN(layout->levels - 1,
                                  31 - clz32(MAX(layout->width, layout->height)));
        const unsigned width = texture_level_size(layout->width, last);
        const unsigned height = texture_level_size(layout->height, last);

        layout->levels = last + 1;
        layout->dadjust = layout->levels > 1 ? layout->dadjust : 31;
        if (layout->levels != 1 &&
            (arbitrary || layout->scale_width || layout->scale_height)) {
            error_setg(errp, "%u mip levels of a %s texture not modelled", layout->levels,
                       arbitrary ? "SWIZZLED_ARBITRARY" : "wider than 4096");
            return false;
        }
        layout->f16 |= gamma;
        layout->gamma = gamma;
        texture_f32_point(layout);
        if (tiled) {
            if (layout->levels != 1) {
                error_setg(errp, "%u mip levels of a tiled texture not modelled",
                           layout->levels);
                return false;
            }
            layout->index_bytes = ROUND_UP(layout->width, 32) *
                                  ROUND_UP(layout->height, 32) *
                                  texture_texel_bytes(layout);
            layout->palette_bytes = 0;
            return true;
        }
        if (twiddled || arbitrary) {
            const unsigned texel = texture_texel_bytes(layout);

            layout->index_bytes = texture_level_offset(layout, layout->levels) * texel;
            layout->palette_bytes = 0;
            if (type == 7) {
                /*
                 * Measured with NOTMIPMAP; a face with MIPMAPCLAMP 0 keeps
                 * the same four-byte alignment here, unmeasured.
                 */
                layout->cube = true;
                layout->face_bytes = ROUND_UP(layout->index_bytes, 4);
                layout->index_bytes = 6 * layout->face_bytes;
            } else if (cube) {
                /*
                 * As for the compressed faces, following Vita3K's texture cache
                 * (renderer/texture/cache.cpp, GPL-2.0): a mip-mapped face holds
                 * every level down to 1x1 and starts on 2 KiB once it is 16x16 at
                 * 16 or 32 bits a texel (32x32 at 8, 8x8 at 64), otherwise on 4
                 * bytes; a NOTMIPMAP (15) face is its top level alone.
                 */
                const bool mipmapped = ((words[0] >> 17) & 15) != 15;
                const unsigned side = layout->width;
                const unsigned align = !mipmapped ? 4 :
                    texel == 8 ? (side >= 8 ? 2048 : 4) :
                    texel >= 2 ? (side >= 16 ? 2048 : 4) : (side >= 32 ? 2048 : 4);
                size_t face = 0;

                for (unsigned level = 0; side >> level && level < (mipmapped ? 32 : 1); level++) {
                    face += (size_t)(side >> level) * (side >> level) * texel;
                }
                layout->cube = true;
                layout->face_bytes = ROUND_UP(face, align);
                layout->index_bytes += 5 * layout->face_bytes;
            }
            return true;
        }
        /* Stride is the level's width rounded up to a multiple of 8 texels. */
        layout->index_bytes = (texture_level_offset(layout, last) +
                               (uint64_t)ROUND_UP(width, 8) * height) *
                              texture_texel_bytes(layout);
        layout->palette_bytes = 0;
        return true;
    }
    error_setg(errp, "unsupported texture state %08x/%08x/%08x/%08x",
               words[0], words[1], words[2], words[3]);
    return false;
}

bool sgx_texture_layout(const uint32_t words[4], SgxTextureLayout *layout,
                        Error **errp)
{
    return texture_layout(words, layout, false, errp);
}

/*
 * The border modes (4-7) on either axis: the texture's memory starts with a border block and
 * the image follows it (DevKit). For side S, the larger side rounded up
 * to a power of two, the block is a 52-texel corner table (four corners for each side 1 ...
 * 4096), then for each side s = 1, 2 ... S the bottom, left, right and top edges of s texels
 * each; the image starts at texel 52 + 4 (2S - 1). The left and right edges step one texel
 * a row on the SWIZZLED types and the image's row stride on LINEAR, LINEAR_STRIDED and TILED,
 * so they can reach into the image. Every offset counts texels of the format. A mip chain
 * keeps level 0 there (an 8x8 of four levels magnified, DevKit); where
 * the other levels and their borders are was not measured, so the model samples level 0 at
 * every level of detail and logs the texture.
 */
static bool texture_border_layout(const uint32_t words[4], SgxTextureLayout *layout,
                                  Error **errp)
{
    const unsigned bytes = texture_texel_bytes(layout);
    const unsigned side = pow2ceil(MAX(layout->width, layout->height));
    const unsigned edges = 52 + 4 * (side - 1);
    size_t last;

    if (layout->cube || layout->scale_width || layout->scale_height ||
        layout->palette_bits || layout->yuv) {
        error_setg(errp, "border address modes%s not modelled",
                   layout->cube ? " of a cube map" :
                   layout->palette_bits || layout->yuv ? " of a palette or YUV texture" : "");
        return false;
    }
    if (layout->levels != 1) {
        qemu_log_mask(LOG_UNIMP, "psp2.sgx: texture %08x/%08x/%08x/%08x: border address "
                      "modes on %u levels sample level 0 only\n", words[0], words[1],
                      words[2], words[3], layout->levels);
        layout->levels = 1;
        layout->dadjust = 31;
    }
    layout->border_side = side;
    layout->border_step = layout->tiled ? 32 : layout->twiddled ? 1 :
                          layout->strided ? layout->stride : ROUND_UP(layout->width, 8);
    /* The furthest texel a border read takes: the right edge's last row, or the top edge. */
    last = MAX((size_t)edges + 2 * side + (size_t)(layout->height - 1) * layout->border_step,
               (size_t)edges + 3 * side + layout->width - 1);
    layout->border_texels = last + 1;
    layout->image_offset = (size_t)(edges + 4 * side) * bytes;
    layout->index_bytes = MAX(layout->index_bytes + layout->image_offset,
                              layout->border_texels * (size_t)bytes);
    return true;
}

/*
 * YUV (0x90-0x92), each texel decoded from its Y, U and V bytes (DevKit). LINEAR planes follow each other, rows the width in
 * samples rounded up to 8: 420P2's Y plane, then V, U byte pairs; 420P3's Y, U and V planes;
 * 422's four bytes a texel pair. SWIZZLED twiddles each plane: 422 reads V, Y, U at bytes
 * 4 t(x, y) + 0, 1, 2; 420's chroma index is t(x / 2, y / 2) over half the width and the full
 * height, at offsets computed from the log2 size fields (Lw Lh, then Lw / 2 Lh / 2 more).
 * One level; SWIZZLED only for swizzle 0's byte roles were measured, the others follow
 * LINEAR's.
 */
static uint32_t texture_yuv_texel(const SgxTextureLayout *l, const uint8_t *data, unsigned x,
                                  unsigned y)
{
    static const int csc[2][4][2] = {
        { { 0, 817 }, { -201, -416 }, { 1033, 0 }, { -64, 0 } },
        { { 0, 918 }, { -109, -273 }, { 1082, 0 }, { 64, 0 } },
    };
    /* 422 byte roles by swizzle bits 1:0: Y0, Y1, U, V. */
    static const uint8_t roles[4][4] = { { 1, 3, 2, 0 }, { 1, 3, 0, 2 }, { 0, 2, 3, 1 },
                                         { 0, 2, 1, 3 } };
    const unsigned w = l->width, h = l->height, sw = l->yuv_swizzle;
    unsigned Y, U, V, table;
    uint32_t word = 0xff000000;

    if (l->yuv == 0x92) {
        const uint8_t *r = roles[sw & 3];
        const size_t at = l->twiddled ? 4 * texture_twiddle(x, y, w, h) :
                          (size_t)y * 2 * ROUND_UP(w, 8) + (x / 2) * 4;

        Y = data[at + (l->twiddled ? r[0] : r[x & 1]) ];
        U = data[at + r[2]];
        V = data[at + r[3]];
        table = (sw >> 2) & 1;
    } else {
        size_t u, v;

        if (l->twiddled) {
            const unsigned lw = ctz32(w), lh = ctz32(h);
            const size_t c = texture_twiddle(x / 2, y / 2, MAX(w / 2, 1u), h);

            Y = data[texture_twiddle(x, y, w, h)];
            if (l->yuv == 0x91) {
                u = (size_t)lw * lh + c;
                v = (size_t)lw * lh + (lw / 2) * (lh / 2) + c;
            } else {
                v = ((size_t)lw * lh + c) & ~(size_t)1;
                u = v + 1;
            }
        } else {
            const size_t luma = (size_t)ROUND_UP(w, 8) * h, cq = ROUND_UP(w / 2, 8);

            Y = data[(size_t)y * ROUND_UP(w, 8) + x];
            if (l->yuv == 0x91) {
                u = luma + (y / 2) * cq + x / 2;
                v = luma + cq * (h / 2) + (y / 2) * cq + x / 2;
            } else {
                v = luma + (y / 2) * cq * 2 + (x / 2) * 2;
                u = v + 1;
            }
        }
        if (sw & 1) {
            const size_t swap = u;

            u = v;
            v = swap;
        }
        U = data[u];
        V = data[v];
        table = (sw >> 1) & 1;
    }
    for (unsigned k = 0; k < 3; k++) {
        const int c = (596 * ((int)Y - 16) + csc[table][k][0] * ((int)U - 128) +
                       csc[table][k][1] * ((int)V - 128) + csc[table][3][0]) >> 9;

        word |= (uint32_t)MIN(MAX(c, 0), 255) << (8 * k);
    }
    return word;
}

bool sgx_texture_layout_sampled(const uint32_t words[4], SgxTextureLayout *layout,
                                Error **errp)
{
    if (!texture_layout(words, layout, true, errp)) {
        return false;
    }
    if (layout->palette_bits) {
        layout->index_bytes = layout->palette_bits == 4 ? DIV_ROUND_UP(layout->index_bytes, 2) :
                              layout->index_bytes;
        layout->palette_bytes = 4u << layout->palette_bits;
    }
    if (layout->yuv) {
        const unsigned w = layout->width, h = layout->height;

        if (layout->levels != 1 || !(layout->twiddled || (!layout->tiled && !layout->strided)) ||
            (layout->twiddled && (!is_power_of_2(w) || !is_power_of_2(h) || layout->cube))) {
            error_setg(errp, "YUV texture state %08x/%08x/%08x/%08x not modelled", words[0],
                       words[1], words[2], words[3]);
            return false;
        }
        layout->index_bytes = layout->twiddled ?
            (layout->yuv == 0x92 ? (size_t)4 * w * h : (size_t)w * h + 2) :
            layout->yuv == 0x92 ? (size_t)2 * ROUND_UP(w, 8) * h :
            (size_t)ROUND_UP(w, 8) * h + (size_t)2 * ROUND_UP(w / 2, 8) * DIV_ROUND_UP(h, 2);
    }
    if (layout->addr_u >= SGX_TEXTURE_ADDR_REPEAT_IGNORE_BORDER ||
        layout->addr_v >= SGX_TEXTURE_ADDR_REPEAT_IGNORE_BORDER) {
        return texture_border_layout(words, layout, errp);
    }
    return true;
}

const char *sgx_texture_needs_tag(const SgxTextureLayout *layout)
{
    if (layout->scale_width || layout->scale_height) {
        return "a SWIZZLED side beyond 4096 texels addresses its first 4096";
    }
    if (layout->strided &&
        ((layout->addr_u <= SGX_TEXTURE_ADDR_MIRROR && !is_power_of_2(layout->width)) ||
         (layout->addr_v <= SGX_TEXTURE_ADDR_MIRROR && !is_power_of_2(layout->height)))) {
        return "LINEAR_STRIDED REPEAT or MIRROR wraps over the next power of two";
    }
    return NULL;
}

/* Level `level` of a block format decoded to U8U8U8U8 texels; returns the bytes it takes. */
static size_t texture_block_level(SgxTextureFormat format, const SgxTextureLayout *layout,
                                  unsigned level, const uint8_t *data, uint8_t *decoded)
{
    SgxTextureLayout l = *layout;
    const unsigned width = texture_level_size(layout->width, level);
    const unsigned height = texture_level_size(layout->height, level);

    l.format = format;
    if (l.block_linear && texture_pvrtc(format)) {
        sgx_pvrtc_decode_linear(data, width, height, texture_pvrtc_2bpp(format),
                                format >= SGX_TEXTURE_PVRTII2BPP, decoded);
        return texture_pvrtc_level_bytes(&l, level);
    }
    if (l.block_linear) {
        texture_block_linear_decode(format, data, width, height, decoded);
        return texture_bc_level_bytes(&l, level);
    }
    if (texture_bc(format)) {
        texture_bc_decode(format, data, width, height, decoded);
        return texture_bc_level_bytes(&l, level);
    }
    sgx_pvrtc_decode(data, width, height, texture_pvrtc_2bpp(format),
                     format >= SGX_TEXTURE_PVRTII2BPP, decoded);
    return texture_pvrtc_level_bytes(&l, level);
}

size_t sgx_texture_decoded_bytes(const SgxTextureLayout *layout)
{
    size_t bytes = layout->border_texels * (size_t)8;

    for (unsigned level = 0; level < layout->levels; level++) {
        bytes += (size_t)texture_level_size(layout->width, level) *
                 texture_level_size(layout->height, level) *
                 (layout->f16 || layout->f32 || layout->format == SGX_TEXTURE_RAW ? 8 : 4);
    }
    return layout->cube ? bytes * 6 : bytes;
}

void sgx_texture_decode(const SgxTextureLayout *layout, const uint8_t *indices,
                        const uint8_t *palette, uint8_t *rgba)
{
    const unsigned bytes = texture_texel_bytes(layout);

    if (layout->yuv) {
        for (unsigned y = 0; y < layout->height; y++) {
            for (unsigned x = 0; x < layout->width; x++) {
                stq_le_p(rgba, texture_yuv_texel(layout, indices, x, y));
                rgba += 8;
            }
        }
        return;
    }
    if (layout->border_texels) {
        /* A border block's raw texels follow the image's, in memory order. */
        uint8_t *border = rgba + sgx_texture_decoded_bytes(layout) -
                          layout->border_texels * (size_t)8;

        for (size_t k = 0; k < layout->border_texels; k++) {
            memset(border + k * 8, 0, 8);
            memcpy(border + k * 8, indices + k * bytes, bytes);
        }
        indices += layout->image_offset;
    }

    if (layout->format == SGX_TEXTURE_X8U24) {
        for (unsigned y = 0; y < layout->height; y++) {
            for (unsigned x = 0; x < layout->width; x++) {
                const uint32_t zs = ldl_le_p(indices + ((size_t)y * layout->stride + x) * 4);
                const float depth = (zs & 0xffffff) / 16777215.0f, stencil = zs >> 24;

                memcpy(rgba, &depth, 4);
                memcpy(rgba + 4, &stencil, 4);
                rgba += 8;
            }
        }
        return;
    }
    if (layout->blocks) {
        /* A block format read RAW: each decoded texel's code bytes, zero-extended to 64. */
        const unsigned size = layout->texel_bytes;

        for (unsigned face = 0; face < (layout->cube ? 6 : 1); face++) {
            const uint8_t *data = indices + face * layout->face_bytes;

            for (unsigned level = 0; level < layout->levels; level++) {
                const unsigned width = texture_level_size(layout->width, level);
                const unsigned height = texture_level_size(layout->height, level);
                const size_t texels = (size_t)width * height;
                g_autofree uint8_t *decoded = g_malloc(texels * 4);

                data += texture_block_level(layout->block_format, layout, level, data,
                                            decoded);
                for (size_t t = 0; t < texels; t++) {
                    memset(rgba, 0, 8);
                    memcpy(rgba, decoded + t * 4, size);
                    rgba += 8;
                }
            }
        }
        return;
    }
    if (texture_bc(layout->format) || texture_pvrtc(layout->format)) {
        /* A cube map's faces follow each other, each a face_bytes chain; others have one. */
        for (unsigned face = 0; face < (layout->cube ? 6 : 1); face++) {
            const uint8_t *data = indices + face * layout->face_bytes;

            for (unsigned level = 0; level < layout->levels; level++) {
                const unsigned width = texture_level_size(layout->width, level);
                const unsigned height = texture_level_size(layout->height, level);

                const size_t texels = (size_t)width * height;
                const bool snorm = texture_bc_signed(layout->format);
                g_autofree uint8_t *srgb = layout->gamma || snorm ? g_malloc(texels * 4) : NULL;
                uint8_t *const decoded = srgb ? srgb : rgba;

                data += texture_block_level(layout->format, layout, level, data, decoded);
                for (size_t t = 0; srgb && t < texels; t++) {
                    if (snorm) {
                        /* Two's complement red and green over 127; blue 0, alpha 1. */
                        for (unsigned k = 0; k < 4; k++) {
                            const float v = k < 2 ? (int8_t)srgb[t * 4 + k] / 127.0f : k == 3;

                            stw_le_p(rgba + t * 8 + k * 2, vec_to_half(v));
                        }
                    } else {
                        texture_srgb_half(srgb + t * 4, rgba + t * 8);
                    }
                }
                rgba += texels * (srgb ? 8 : 4);
            }
        }
        return;
    }
    /* A twiddled cube map's faces follow each other, face_bytes apart. */
    for (unsigned n = 0; n < (layout->cube ? 6 : 1) * layout->levels; n++) {
        const unsigned face = n / layout->levels, level = n % layout->levels;
        const unsigned width = texture_level_size(layout->width, level);
        const unsigned height = texture_level_size(layout->height, level);
        /*
         * Rows are padded to eight texels, or LINEAR_STRIDED's own; P4 packs the low
         * nibble first. A SWIZZLED_ARBITRARY texture twiddles over its sides rounded up
         * to powers of two.
         */
        const unsigned stride = layout->strided ? layout->stride : ROUND_UP(width, 8);
        const uint8_t *data = indices + face * layout->face_bytes +
                              texture_level_offset(layout, level) * bytes;

        for (unsigned y = 0; y < height; y++) {
            for (unsigned x = 0; x < width; x++) {
                const size_t at = layout->tiled ?
                    ((size_t)(y / 32) * (ROUND_UP(width, 32) / 32) + x / 32) * 1024 +
                    (y % 32) * 32 + x % 32 :
                    layout->twiddled ? texture_twiddle(x, y, pow2ceil(width), pow2ceil(height)) :
                    (size_t)y * stride + x;
                const uint8_t *texel = data + at * bytes;
                uint8_t srgb[4];
                uint8_t *const out = rgba;

                if (layout->gamma) {
                    rgba = srgb;    /* U8U8U8U8 bytes, converted below */
                }

                switch (layout->format) {
                case SGX_TEXTURE_P4:
                case SGX_TEXTURE_P4_1BGR:
                    memcpy(rgba, palette + ((data[at / 2] >> (4 * (x & 1))) & 15) * 4, 4);
                    break;
                case SGX_TEXTURE_P8:
                case SGX_TEXTURE_P8_1BGR:
                    memcpy(rgba, palette + texel[0] * 4, 4);
                    break;
                case SGX_TEXTURE_U8_R000:
                    /* R000: zero red, green and blue, the texel as alpha. */
                    memset(rgba, 0, 3);
                    rgba[3] = texel[0];
                    break;
                case SGX_TEXTURE_U8_1RRR:
                    /* 1RRR: the texel as red, green and blue, alpha one. */
                    memset(rgba, texel[0], 3);
                    rgba[3] = 0xff;
                    break;
                case SGX_TEXTURE_U8_000R:
                    /* 000R: the texel as red, zero green, blue and alpha. */
                    rgba[0] = texel[0];
                    memset(rgba + 1, 0, 3);
                    break;
                case SGX_TEXTURE_F16_R000:
                    memset(rgba, 0, 6);
                    memcpy(rgba + 6, texel, 2);
                    break;
                case SGX_TEXTURE_U8_SWIZZLE1:
                case SGX_TEXTURE_F16_SWIZZLE1: {
                    /* Red, green, blue, alpha of each SWIZ: 0 zero, 1 one, 2 the texel. */
                    static const uint8_t lanes[8][4] = {
                        { 2, 0, 0, 1 }, { 2, 0, 0, 0 }, { 2, 1, 1, 1 }, { 2, 2, 2, 2 },
                        { 2, 2, 2, 0 }, { 2, 2, 2, 1 }, { 0, 0, 0, 2 }, { 1, 1, 1, 2 },
                    };
                    const bool half = layout->format == SGX_TEXTURE_F16_SWIZZLE1;

                    for (unsigned k = 0; k < 4; k++) {
                        const unsigned lane = lanes[layout->swizzle1][k];

                        if (half) {
                            stw_le_p(rgba + k * 2, lane == 2 ? lduw_le_p(texel) :
                                                   lane ? 0x3c00 : 0);
                        } else {
                            rgba[k] = lane == 2 ? texel[0] : lane ? 0xff : 0;
                        }
                    }
                    break;
                }
                case SGX_TEXTURE_F32_R:
                    /* Red and a zero green as floats; tex_texel adds blue 0 and alpha 1. */
                    memcpy(rgba, texel, 4);
                    memset(rgba + 4, 0, 4);
                    break;
                case SGX_TEXTURE_U8U8U8U8_ABGR:
                    memcpy(rgba, texel, 4);
                    break;
                case SGX_TEXTURE_U8U8U8U8_1BGR:
                    /* 1BGR: the ABGR bytes' colour, alpha one (a game's 960x544 X8U8U8U8). */
                    memcpy(rgba, texel, 3);
                    rgba[3] = 0xff;
                    break;
                case SGX_TEXTURE_U8U8U8_BGR:
                    memcpy(rgba, texel, 3);
                    rgba[3] = 0xff;
                    break;
                case SGX_TEXTURE_U8U8U8_RGB:
                    rgba[0] = texel[2];
                    rgba[1] = texel[1];
                    rgba[2] = texel[0];
                    rgba[3] = 0xff;
                    break;
                case SGX_TEXTURE_U5U6U5_BGR:
                case SGX_TEXTURE_U5U6U5_RGB: {
                    const unsigned v = lduw_le_p(texel);
                    const unsigned r = layout->format == SGX_TEXTURE_U5U6U5_RGB ? v >> 11 : v & 31;
                    const unsigned g = (v >> 5) & 63;
                    const unsigned b = layout->format == SGX_TEXTURE_U5U6U5_RGB ? v & 31 : v >> 11;

                    rgba[0] = r << 3 | r >> 2;
                    rgba[1] = g << 2 | g >> 4;
                    rgba[2] = b << 3 | b >> 2;
                    rgba[3] = 0xff;
                    break;
                }
                case SGX_TEXTURE_U8U8U8U8_ARGB:
                    /* Blue, green, red and alpha bytes. */
                    rgba[0] = texel[2];
                    rgba[1] = texel[1];
                    rgba[2] = texel[0];
                    rgba[3] = texel[3];
                    break;
                case SGX_TEXTURE_S8S8S8S8_ABGR:
                    /* Signed normalised: -128 and -127 both read as -1. */
                    for (unsigned k = 0; k < 4; k++) {
                        stw_le_p(rgba + k * 2,
                                 vec_to_half(MAX((int8_t)texel[k] / 127.0f, -1.0f)));
                    }
                    break;
                case SGX_TEXTURE_U2F10F10F10_ABGR: {
                    /* An F10 has the half float's bias and five fewer mantissa bits. */
                    static const uint16_t alpha[4] = { 0x0000, 0x3555, 0x3955, 0x3c00 };
                    const uint32_t word = ldl_le_p(texel);

                    for (unsigned k = 0; k < 3; k++) {
                        stw_le_p(rgba + k * 2, ((word >> (k * 10)) & 0x3ff) << 5);
                    }
                    stw_le_p(rgba + 6, alpha[word >> 30]);
                    break;
                }
                case SGX_TEXTURE_F16F16F16F16_ABGR:
                    /* Words R, G, B, A: red first, as the PBE's F16x4 writes them. */
                    memcpy(rgba, texel, 8);
                    break;
                case SGX_TEXTURE_RAW:
                    /*
                     * The texel's bits, zero-extended to 64: psp2-sgx-tex.c converts them. A
                     * palette index names a U8U8U8U8 word; P4 packs the low nibble first.
                     */
                    memset(rgba, 0, 8);
                    if (layout->palette_bits == 4) {
                        memcpy(rgba, palette + ((data[at / 2] >> (4 * (at & 1))) & 15) * 4, 4);
                    } else if (layout->palette_bits) {
                        memcpy(rgba, palette + texel[0] * 4, 4);
                    } else {
                        memcpy(rgba, texel, bytes);
                    }
                    break;
                case SGX_TEXTURE_F16F16F16F16_RGBA:
                    /* Words A, B, G, R become red first. */
                    for (unsigned k = 0; k < 4; k++) {
                        memcpy(rgba + k * 2, texel + (3 - k) * 2, 2);
                    }
                    break;
                default:
                    g_assert_not_reached();     /* compressed: decoded above */
                }
                if (layout->format == SGX_TEXTURE_P4_1BGR ||
                    layout->format == SGX_TEXTURE_P8_1BGR) {
                    rgba[3] = 0xff;     /* 1BGR: the palette's colour, alpha one */
                }
                if (layout->gamma) {
                    rgba = out;
                    texture_srgb_half(srgb, rgba);
                }
                rgba += layout->f16 || layout->f32 || layout->format == SGX_TEXTURE_RAW ? 8 : 4;
            }
        }
    }
}

float sgx_half_to_float(uint16_t half)
{
    return vec_from_half(half);
}

uint16_t sgx_float_to_half(float value)
{
    return vec_to_half(value);
}

/* A half float as an unsigned 10-bit float, rounded to nearest even; negatives are 0. */
uint32_t sgx_f10_from_half(uint16_t h)
{
    if (h & 0x8000) {
        return (h & 0x7fff) > 0x7c00 ? 0x3ff : 0;       /* a NaN stays one */
    }
    if (h >= 0x7c00) {
        return h > 0x7c00 ? 0x3ff : 0x3e0;
    }
    return (h + 0xf + ((h >> 5) & 1)) >> 5;
}

bool sgx_smp_decode(uint64_t insn, SgxSmpInsn *smp, Error **errp)
{
    return smp_decode(insn, smp, errp);
}

bool sgx_vec_read(const SgxVecOperand *op, unsigned lane, const SgxVecRegisters *regs,
                  float *value, Error **errp)
{
    return vec_read(op, lane, regs, value, errp);
}
