/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") audio output cluster: eight I2S units, three
 * SrcMix sample rate converters, SPDIF and the Aclkgen clock generator, in
 * 0xE0420000..0xE04DFFFF.
 *
 * Addresses and interrupt numbers come from two tables in audio.skprx's
 * read-only segment rather than from its code: 0x81007FC8 the pervasive unit
 * id per index, 0x81007FD0 the GIC INTID (0 meaning no handler), 0x81007FD8
 * the physical base, 0x81007FF8 the unit each index slaves to.  Index 6 has
 * base 0 and is not mapped.  This matches the PS Vita developer wiki's address
 * map, I2S4/I2S5 base swap included.
 *
 * SceAudio never stores a sample through these registers.  Its mixer thread
 * builds 16-bit stereo in guest memory and hands SceKernelDmacMgr a tag chain
 * whose destination is a SrcMix data port, so the samples arrive as DMAC4
 * writes, and what releases sceAudioOutOutput is a DMAC4 channel completion
 * interrupt, not anything this device does.  psp2-dmac.c moves them one
 * stereo frame per sample-clock edge, so they show up here as MMIO accesses.
 *
 * SrcMix is a functional model, not LLE: the firmware's microcode (its ISA is
 * unknown) is accepted and ignored, and each unit converts and mixes its two
 * input streams into its output itself - see "SrcMix" below.  Playback goes
 * DRAM -> SrcMix0 stream A -> SrcMix1 stream B -> I2S7, each hop a DMAC4
 * channel, so without this the I2S FIFO only ever received silence.
 *
 * module_start runs I2S, then SPDIF, then SrcMix, and fails the whole module
 * if any of the three returns negative.
 *
 * The machine's audio-stream property names a file or pipe that collects the
 * PCM the guest emits, so a capture can carry sound as well as video; it
 * observes writes and changes no guest-visible state or timing.
 */
#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/audio.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "system/system.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "system/memory.h"
#include "psp2.h"
#include "trace.h"

#define TYPE_PSP2_AUDIO "psp2-audio"
OBJECT_DECLARE_SIMPLE_TYPE(Psp2AudioState, PSP2_AUDIO)

/* The largest window in the cluster is SPDIF's. */
#define PSP2_AUDIO_MAX_WINDOW   0x4000

enum {
    PSP2_AUDIO_KIND_I2S,
    PSP2_AUDIO_KIND_SRCMIX,
    PSP2_AUDIO_KIND_PLAIN,      /* SPDIF's registers and Aclkgen */
    PSP2_AUDIO_KIND_DMAPORT,    /* 0xE04D8000, a DMA destination only */
};

/* I2S: the only register the driver reads, and the bit it must not see set. */
#define PSP2_I2S_STATUS         0x014
#define PSP2_I2S_STATUS_ERROR   BIT(1)
#define PSP2_I2S_FIFO           0x100

/* SrcMix command port. */
#define PSP2_SRCMIX_COMMAND     0x000
#define PSP2_SRCMIX_COMMIT      0x080
#define PSP2_SRCMIX_STATUS      0x084

/*
 * The DMA data ports.  DMAC4 reaches them with a destination modulo selector
 * (psp2-dmac.c:95), which confines a transfer to an aligned window of at most
 * 64 bytes and walks it in 4-byte steps, so a port's samples arrive repeatedly
 * inside [port, port + 0x40) and in order.  The four ports are exactly 0x40
 * apart, so the window a write belongs to is addr & ~0x3f.
 */
#define PSP2_SRCMIX_PORT_SIZE   0x40
#define PSP2_SRCMIX_DATA0       0x100   /* stream 0: the main mix */
#define PSP2_SRCMIX_DATA1       0x140
#define PSP2_SRCMIX_DATA2       0x200
#define PSP2_SRCMIX_DATA3       0x240

/*
 * SrcMix input FIFOs, in stereo frames.  Each input starts feeding the output
 * only once PRIME frames are queued: the DMA channel that fills it and the one
 * that drains the output tick independently, and a fresh stream would
 * otherwise alternate between one frame and none.  512 frames is 10.7 ms at
 * 48 kHz, which also absorbs the bursts a delayed timer delivers at once.
 */
#define PSP2_SRCMIX_FIFO        4096
#define PSP2_SRCMIX_PRIME       512
/*
 * The two output ports (+0x200, +0x240) carry the same mix, each through its own
 * DMA chain.  Frames are kept this long so a port that is a little behind the
 * other reads what it missed instead of consuming the inputs a second time.
 */
#define PSP2_SRCMIX_HISTORY     256
/* The longest command the model decodes is 0x201206: the word and 7 more. */
#define PSP2_SRCMIX_CMD_WORDS   8
#define PSP2_SRCMIX_CMD_VOLUME  0x201206
#define PSP2_SRCMIX_CMD_RESET   0x20
/* Unity gain, Q16. */
#define PSP2_SRCMIX_GAIN_ONE    0x10000
/* The boot sends volL = volR = 0x8000, so (0x8000 << 7) is unity. */
#define PSP2_SRCMIX_VOLUME_GAIN(v) ((int32_t)((v) & 0xffffff) >> 6)

typedef struct Psp2SrcMixInput {
    int16_t fifo[PSP2_SRCMIX_FIFO][2];
    uint32_t head;
    uint32_t used;
    uint8_t partial[4];
    uint32_t partial_used;
    bool primed;
    int16_t s0[2];              /* the two frames the output interpolates */
    int16_t s1[2];
    uint64_t phase;             /* position between s0 and s1, Q32 */
} Psp2SrcMixInput;

/* Hold roughly a chain's worth of samples before writing a record. */
#define PSP2_AUDIO_TAP_BUFFER   4096
#define PSP2_AUDIO_HOST_BUFFER  65536

struct Psp2AudioState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq;               /* never raised: see the I2S status note above */

    uint32_t kind;
    uint32_t unit;
    uint32_t size;

    uint8_t regs[PSP2_AUDIO_MAX_WINDOW];

    /* Debug tap, not migrated. */
    uint8_t tap[PSP2_AUDIO_TAP_BUFFER];
    uint32_t tap_used;
    uint32_t tap_port;
    int64_t tap_first_ns;
    AudioBackend *audio_be;
    SWVoiceOut *voice_out;
    SWVoiceIn *voice_in;
    uint8_t host_buffer[PSP2_AUDIO_HOST_BUFFER];
    uint32_t host_head;
    uint32_t host_used;
    bool host_overflow;
    char *input_file;
    bool host_capture;
    int input_fd;
    uint64_t input_position;
    Notifier host_exit;
    bool host_exit_registered;
    GChecksum *src_trace_checksum;
    uint32_t src_trace_command;
    uint64_t src_trace_bytes;
    bool src_trace_header;
    bool src_trace_word_access;

    /* SrcMix functional model, not migrated: a restore starts it empty. */
    Psp2SrcMixInput src_in[2];
    int16_t src_out[PSP2_SRCMIX_HISTORY][2];
    uint64_t src_out_made;      /* frames generated so far */
    uint64_t src_port_frame[2]; /* the frame each output port reads next */
    uint32_t src_port_byte[2];
    uint32_t src_cmd[PSP2_SRCMIX_CMD_WORDS];
    uint32_t src_cmd_len;
    int32_t src_gain[2];
};

static void psp2_audio_host_drain(void *opaque, int available)
{
    Psp2AudioState *state = opaque;

    while (available > 0 && state->host_used) {
        size_t count = MIN((unsigned)available, state->host_used);
        size_t written;

        count = MIN(count, sizeof(state->host_buffer) - state->host_head);
        written = audio_be_write(state->audio_be, state->voice_out,
                                state->host_buffer + state->host_head, count);
        if (!written) {
            break;
        }
        state->host_head = (state->host_head + written) % sizeof(state->host_buffer);
        state->host_used -= written;
        available -= written;
    }
    if (!state->host_used) {
        state->host_overflow = false;
        audio_be_set_active_out(state->audio_be, state->voice_out, false);
    }
}

static void psp2_audio_host_capture(void *opaque, int available)
{
    Psp2AudioState *state = opaque;

    while (available > 0) {
        size_t tail = (state->host_head + state->host_used) % sizeof(state->host_buffer);
        size_t count = MIN((unsigned)available,
                           sizeof(state->host_buffer) - state->host_used);

        count = MIN(count, sizeof(state->host_buffer) - tail);
        if (!count) {
            break;
        }
        count = audio_be_read(state->audio_be, state->voice_in,
                             state->host_buffer + tail, count);
        if (!count) {
            break;
        }
        state->host_used += count;
        available -= count;
    }
}

static bool psp2_i2s_host_running(Psp2AudioState *state)
{
    return (ldl_le_p(state->regs + 4) & 1) &&
           ldl_le_p(state->regs + 0x10) == 0x2810;
}

static void psp2_audio_host_output(Psp2AudioState *state, uint64_t value,
                                   unsigned size)
{
    if (!state->voice_out ||
        (state->kind == PSP2_AUDIO_KIND_I2S && !psp2_i2s_host_running(state))) {
        return;
    }
    if (sizeof(state->host_buffer) - state->host_used < size) {
        if (!state->host_overflow) {
            warn_report("psp2.audio: host playback queue overflow; "
                        "dropping host samples, not guest DMA data");
            state->host_overflow = true;
        }
        return;
    }
    for (unsigned byte = 0; byte < size; byte++) {
        state->host_buffer[(state->host_head + state->host_used++) %
                       sizeof(state->host_buffer)] = value >> (byte * 8);
    }
    audio_be_set_active_out(state->audio_be, state->voice_out, true);
}

static uint64_t psp2_audio_host_input(Psp2AudioState *state, unsigned size)
{
    uint8_t samples[4] = { 0 };

    if (!psp2_i2s_host_running(state)) {
        return 0;
    }
    if (state->input_fd >= 0) {
        ssize_t count = pread(state->input_fd, samples, size, state->input_position);

        if (count > 0) {
            state->input_position += count;
        }
    } else {
        for (unsigned byte = 0; byte < size && state->host_used; byte++) {
            samples[byte] = state->host_buffer[state->host_head];
            state->host_head = (state->host_head + 1) % sizeof(state->host_buffer);
            state->host_used--;
        }
    }
    return size == 1 ? samples[0] : size == 2 ? lduw_le_p(samples) :
           ldl_le_p(samples);
}

static void psp2_audio_host_close(Psp2AudioState *state)
{
    if (state->voice_out) {
        audio_be_close_out(state->audio_be, state->voice_out);
        state->voice_out = NULL;
    }
    if (state->voice_in) {
        audio_be_close_in(state->audio_be, state->voice_in);
        state->voice_in = NULL;
    }
    if (state->input_fd >= 0) {
        close(state->input_fd);
        state->input_fd = -1;
    }
    if (state->host_exit_registered && state->audio_be) {
        object_unref(OBJECT(state->audio_be));
        state->audio_be = NULL;
    }
}

static void psp2_audio_host_exit(Notifier *notifier, void *data)
{
    Psp2AudioState *state = container_of(notifier, Psp2AudioState, host_exit);

    psp2_audio_host_close(state);
}

/* ------------------------------------------------------------------ *
 * PCM tap
 * ------------------------------------------------------------------ */

/*
 * Record layout, little-endian, matching tools/frame_video.py:
 *   +0x00 u32 magic "P2AU"   +0x04 u16 version (1)   +0x06 u16 SrcMix unit
 *   +0x08 u16 port offset    +0x0a u16 port kind     +0x0c u32 payload bytes
 *   +0x10 i64 guest ns of the first sample in the record
 * The payload is 16-bit signed stereo at the rate the driver programmed, which
 * is 48 kHz for everything the boot plays.
 *
 * Three different addresses can be the destination, so all three are tapped
 * and the kind distinguishes them.  audio.skprx at 0x81003D0C picks the
 * main stream's destination: the I2S FIFO returned by 0x81003580 (0xE0420100
 * for I2S0), or 0xE04D8000 in SPDIF mode, or the 0x1D000000 null page when
 * there is nothing to play.  The mixer's own ping-pong chain is separate and
 * was aimed once at init at a SrcMix data port.
 *
 * The guest sends nothing while it has nothing to play, because the chain then
 * points at that null page.  So records are islands of sound rather than a
 * continuous stream, and the reader pads the gaps using these timestamps.
 */
#define PSP2_AUDIO_STREAM_MAGIC   0x55413250
#define PSP2_AUDIO_STREAM_HEADER  0x18

static int psp2_audio_stream_fd = -2;       /* -2 unopened, -1 disabled */
char *psp2_audio_stream_path;

static int psp2_audio_stream_open(void)
{
    if (psp2_audio_stream_fd == -2) {
        const char *path = psp2_audio_stream_path;

        psp2_audio_stream_fd = -1;
        if (path && *path) {
            /*
             * A file, not a pipe: this writes from the vCPU thread that made
             * the access, so a full pipe would stall the guest.
             */
            int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);

            if (fd < 0) {
                error_report("psp2.audio: cannot open the audio stream %s: %s",
                             path, strerror(errno));
            } else {
                psp2_audio_stream_fd = fd;
            }
        }
    }
    return psp2_audio_stream_fd;
}

static bool psp2_audio_write_all(int fd, const void *data, size_t len)
{
    const uint8_t *p = data;
    size_t done = 0;

    while (done < len) {
        ssize_t n = write(fd, p + done, len - done);

        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n <= 0) {
            return false;
        }
        done += n;
    }
    return true;
}

static void psp2_audio_tap_flush(Psp2AudioState *s)
{
    uint8_t header[PSP2_AUDIO_STREAM_HEADER];
    int fd = psp2_audio_stream_open();

    if (!s->tap_used) {
        return;
    }
    if (fd < 0) {
        s->tap_used = 0;
        return;
    }

    stl_le_p(header + 0x00, PSP2_AUDIO_STREAM_MAGIC);
    stw_le_p(header + 0x04, 1);
    stw_le_p(header + 0x06, s->unit);
    stw_le_p(header + 0x08, s->tap_port);
    stw_le_p(header + 0x0a, s->kind);
    stl_le_p(header + 0x0c, s->tap_used);
    stq_le_p(header + 0x10, s->tap_first_ns);

    if (!psp2_audio_write_all(fd, header, sizeof(header)) ||
        !psp2_audio_write_all(fd, s->tap, s->tap_used)) {
        error_report("psp2.audio: PSP2_AUDIO_STREAM write failed (%s); "
                     "capture stopped", strerror(errno));
        close(fd);
        psp2_audio_stream_fd = -1;
    }
    s->tap_used = 0;
}

static void psp2_audio_tap_append(Psp2AudioState *s, uint32_t port,
                                  uint64_t value, unsigned size)
{
    unsigned i;

    if (psp2_audio_stream_open() < 0) {
        return;
    }
    if (s->tap_used && s->tap_port != port) {
        psp2_audio_tap_flush(s);
    }
    if (!s->tap_used) {
        s->tap_port = port;
        s->tap_first_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    }
    for (i = 0; i < size && s->tap_used < sizeof(s->tap); i++) {
        s->tap[s->tap_used++] = (value >> (i * 8)) & 0xff;
    }
    if (s->tap_used == sizeof(s->tap)) {
        psp2_audio_tap_flush(s);
    }
}

/* ------------------------------------------------------------------ *
 * Read-back storage, shared by every window
 * ------------------------------------------------------------------ */

static uint64_t psp2_audio_load(const uint8_t *mem, hwaddr addr, unsigned size)
{
    switch (size) {
    case 1:
        return mem[addr];
    case 2:
        return lduw_le_p(mem + addr);
    default:
        return ldl_le_p(mem + addr);
    }
}

static void psp2_audio_store(uint8_t *mem, hwaddr addr, uint64_t value,
                             unsigned size)
{
    switch (size) {
    case 1:
        mem[addr] = value;
        break;
    case 2:
        stw_le_p(mem + addr, value);
        break;
    default:
        stl_le_p(mem + addr, value);
        break;
    }
}

static uint64_t psp2_plain_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2AudioState *s = opaque;

    return psp2_audio_load(s->regs, addr, size);
}

static void psp2_plain_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned size)
{
    Psp2AudioState *s = opaque;

    psp2_audio_store(s->regs, addr, value, size);
    if (s->kind == PSP2_AUDIO_KIND_PLAIN && s->unit == 2) {
        psp2_dmac_audio_clock_changed();
    }
}

static const MemoryRegionOps psp2_plain_ops = {
    .read = psp2_plain_read,
    .write = psp2_plain_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/*
 * 0xE04D8000 is reached only as a DMA destination, in the SPDIF case of
 * 0x81003D0C, so everything written to it is sample data.
 */
static void psp2_dmaport_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned size)
{
    Psp2AudioState *s = opaque;

    psp2_audio_tap_append(s, addr & ~(hwaddr)(PSP2_SRCMIX_PORT_SIZE - 1),
                          value, size);
    psp2_audio_host_output(s, value, size);
}

static const MemoryRegionOps psp2_dmaport_ops = {
    .read = psp2_plain_read,
    .write = psp2_dmaport_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* ------------------------------------------------------------------ *
 * I2S
 * ------------------------------------------------------------------ */

static uint64_t psp2_i2s_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2AudioState *s = opaque;
    uint64_t value = psp2_audio_load(s->regs, addr, size);

    if (s->unit == 1 &&
        (addr & ~(hwaddr)(PSP2_SRCMIX_PORT_SIZE - 1)) == PSP2_I2S_FIFO) {
        return psp2_audio_host_input(s, size);
    }
    if (addr <= PSP2_I2S_STATUS && addr + size > PSP2_I2S_STATUS) {
        /* The underrun condition, which cannot occur with a synchronous DMA. */
        value &= ~((uint64_t)PSP2_I2S_STATUS_ERROR
                   << ((PSP2_I2S_STATUS - addr) * 8));
    }
    return value;
}

static void psp2_i2s_write(void *opaque, hwaddr addr, uint64_t value,
                           unsigned size)
{
    Psp2AudioState *s = opaque;

    if ((addr & ~(hwaddr)(PSP2_SRCMIX_PORT_SIZE - 1)) == PSP2_I2S_FIFO) {
        /*
         * The sample FIFO, and one of the three destinations 0x81003D0C can
         * aim the main stream at.  It is a FIFO, so the samples are taken and
         * not stored.
         */
        psp2_audio_tap_append(s, PSP2_I2S_FIFO, value, size);
        psp2_audio_host_output(s, value, size);
        return;
    }
    psp2_audio_store(s->regs, addr, value, size);
    if (addr == 4 || addr == 0x10) {
        bool running = psp2_i2s_host_running(s);

        if (s->voice_in) {
            audio_be_set_active_in(s->audio_be, s->voice_in, running);
        }
        if (!running) {
            s->host_used = 0;
            s->host_head = 0;
            if (s->voice_out) {
                audio_be_set_active_out(s->audio_be, s->voice_out, false);
            }
        }
    }
}

static const MemoryRegionOps psp2_i2s_ops = {
    .read = psp2_i2s_read,
    .write = psp2_i2s_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* ------------------------------------------------------------------ *
 * SrcMix
 * ------------------------------------------------------------------ */

/* The data port window a write belongs to, or -1 if it is a register. */
static int psp2_srcmix_port(hwaddr addr)
{
    hwaddr base = addr & ~(hwaddr)(PSP2_SRCMIX_PORT_SIZE - 1);

    switch (base) {
    case PSP2_SRCMIX_DATA0:
    case PSP2_SRCMIX_DATA1:
    case PSP2_SRCMIX_DATA2:
    case PSP2_SRCMIX_DATA3:
        return base;
    default:
        return -1;
    }
}

static void psp2_srcmix_trace_reset(Psp2AudioState *state)
{
    g_clear_pointer(&state->src_trace_checksum, g_checksum_free);
    state->src_trace_command = 0;
    state->src_trace_bytes = 0;
    state->src_trace_header = false;
    state->src_trace_word_access = true;
}

static void psp2_srcmix_trace_commit(Psp2AudioState *state, uint64_t value,
                                     unsigned size)
{
    if (value == 0) {
        psp2_srcmix_trace_reset(state);
        state->src_trace_word_access = size == 4;
        if (trace_event_get_state_backends(TRACE_PSP2_SRCMIX_COMMAND)) {
            state->src_trace_checksum = g_checksum_new(G_CHECKSUM_SHA256);
        }
    } else if (state->src_trace_checksum) {
        const char *digest = g_checksum_get_string(state->src_trace_checksum);

        state->src_trace_word_access &= size == 4;
        trace_psp2_srcmix_command(state->unit, state->src_trace_command,
                                  state->src_trace_bytes, value,
                                  state->src_trace_header &&
                                  state->src_trace_word_access,
                                  digest,
                                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        psp2_srcmix_trace_reset(state);
    }
}

static void psp2_srcmix_trace_word(Psp2AudioState *state, uint64_t value,
                                   unsigned size)
{
    uint8_t bytes[4];

    if (!state->src_trace_checksum) {
        return;
    }
    state->src_trace_word_access &= size == 4;
    if (!state->src_trace_header) {
        state->src_trace_command = value;
        state->src_trace_header = true;
        return;
    }
    stl_le_p(bytes, value);
    g_checksum_update(state->src_trace_checksum, bytes, size);
    state->src_trace_bytes += size;
}

static uint32_t psp2_aclkgen_rate(unsigned unit, unsigned k);

/*
 * Functional conversion and mixing.
 *
 * A unit has two inputs, stream A at +0x100 (Aclkgen clock A) and stream B at
 * +0x140 (clock B), and two outputs at +0x200 and +0x240 (clock C).  Both
 * outputs carry the mix: +0x200 feeds the next unit or I2S, and SceAudio reads
 * SrcMix0's +0x240 into RAM through its own chain (SceAudioForDriver_81EB0AE5).  Each
 * output frame is the sum of both inputs, each linearly resampled from its
 * clock to clock C, times the unit's volume, saturated to 16 bits.  That is
 * what the routing in SceAudioForDriver_28B3AF10 implies: boot gives unit 0
 * stream A (the mix) and unit 1 stream B (unit 0's output); a BGM port puts
 * its own rate on unit 1's stream A, which unit 1 then mixes in.
 *
 * Samples are taken as 16-bit stereo, the only format SceAudio's mixer
 * produces.  An input with nothing queued contributes silence, and an input
 * that runs dry stops contributing until it is primed again.
 */
static void psp2_srcmix_reset_stream(Psp2AudioState *s)
{
    memset(s->src_in, 0, sizeof(s->src_in));
    s->src_out_made = 0;
    memset(s->src_port_frame, 0, sizeof(s->src_port_frame));
    memset(s->src_port_byte, 0, sizeof(s->src_port_byte));
}

static bool psp2_srcmix_pop(Psp2SrcMixInput *in, int16_t frame[2])
{
    if (!in->used) {
        return false;
    }
    frame[0] = in->fifo[in->head][0];
    frame[1] = in->fifo[in->head][1];
    in->head = (in->head + 1) % PSP2_SRCMIX_FIFO;
    in->used--;
    return true;
}

static void psp2_srcmix_push(Psp2SrcMixInput *in, uint64_t value, unsigned size)
{
    for (unsigned byte = 0; byte < size; byte++) {
        in->partial[in->partial_used++] = value >> (byte * 8);
        if (in->partial_used < sizeof(in->partial)) {
            continue;
        }
        in->partial_used = 0;
        if (in->used == PSP2_SRCMIX_FIFO) {
            continue;           /* full: the newest frame is dropped */
        }
        uint32_t tail = (in->head + in->used) % PSP2_SRCMIX_FIFO;

        in->fifo[tail][0] = lduw_le_p(in->partial);
        in->fifo[tail][1] = lduw_le_p(in->partial + 2);
        in->used++;
    }
    if (!in->primed && in->used >= PSP2_SRCMIX_PRIME) {
        psp2_srcmix_pop(in, in->s0);
        psp2_srcmix_pop(in, in->s1);
        in->phase = 0;
        in->primed = true;
    }
}

static void psp2_srcmix_frame(Psp2AudioState *s)
{
    int16_t *out = s->src_out[s->src_out_made++ % PSP2_SRCMIX_HISTORY];
    uint32_t rate_out = psp2_aclkgen_rate(s->unit, 2);
    int64_t mix[2] = { 0, 0 };

    for (unsigned k = 0; k < ARRAY_SIZE(s->src_in); k++) {
        Psp2SrcMixInput *in = &s->src_in[k];
        uint32_t rate_in = psp2_aclkgen_rate(s->unit, k);
        uint64_t step = 1ull << 32;

        if (!in->primed) {
            continue;
        }
        if (rate_in && rate_out) {
            step = ((uint64_t)rate_in << 32) / rate_out;
        }
        for (unsigned ch = 0; ch < 2; ch++) {
            int64_t delta = (int64_t)in->s1[ch] - in->s0[ch];

            mix[ch] += in->s0[ch] + ((delta * (int64_t)(in->phase >> 16)) >> 16);
        }
        in->phase += step;
        while (in->phase >= (1ull << 32)) {
            in->phase -= 1ull << 32;
            in->s0[0] = in->s1[0];
            in->s0[1] = in->s1[1];
            if (!psp2_srcmix_pop(in, in->s1)) {
                memset(in, 0, sizeof(*in));     /* ran dry: wait to re-prime */
                break;
            }
        }
    }
    for (unsigned ch = 0; ch < 2; ch++) {
        int64_t sample = (mix[ch] * s->src_gain[ch]) >> 16;

        out[ch] = MIN(MAX(sample, INT16_MIN), INT16_MAX);
    }
}

/*
 * Output port `port` (0 for +0x200, 1 for +0x240): the port furthest ahead
 * generates each new frame, and a port that falls more than the history behind,
 * or starts reading late, joins at the newest frame.
 */
static uint64_t psp2_srcmix_output(Psp2AudioState *s, unsigned port, unsigned size)
{
    uint64_t value = 0;

    for (unsigned byte = 0; byte < size; byte++) {
        uint64_t *frame = &s->src_port_frame[port];
        uint8_t bytes[4];

        if (*frame + PSP2_SRCMIX_HISTORY <= s->src_out_made) {
            *frame = s->src_out_made;
            s->src_port_byte[port] = 0;
        }
        if (*frame == s->src_out_made) {
            psp2_srcmix_frame(s);
        }
        stw_le_p(bytes, s->src_out[*frame % PSP2_SRCMIX_HISTORY][0]);
        stw_le_p(bytes + 2, s->src_out[*frame % PSP2_SRCMIX_HISTORY][1]);
        value |= (uint64_t)bytes[s->src_port_byte[port]++] << (byte * 8);
        if (s->src_port_byte[port] == sizeof(bytes)) {
            s->src_port_byte[port] = 0;
            (*frame)++;
        }
    }
    return value;
}

/*
 * 0x201206 is the volume command: its first two parameters
 * are volL << 7 and volR << 7.  The rest of the command set only configures
 * the microcode and is accepted without effect.
 */
static void psp2_srcmix_execute(Psp2AudioState *s)
{
    if (!s->src_cmd_len) {
        return;
    }
    switch (s->src_cmd[0]) {
    case PSP2_SRCMIX_CMD_RESET:
        psp2_srcmix_reset_stream(s);
        break;
    case PSP2_SRCMIX_CMD_VOLUME:
        if (s->src_cmd_len >= 3) {
            trace_psp2_srcmix_volume(s->unit, s->src_cmd[1], s->src_cmd[2]);
            s->src_gain[0] = PSP2_SRCMIX_VOLUME_GAIN(s->src_cmd[1]);
            s->src_gain[1] = PSP2_SRCMIX_VOLUME_GAIN(s->src_cmd[2]);
        }
        break;
    }
}

static uint64_t psp2_srcmix_read(void *opaque, hwaddr addr, unsigned size)
{
    Psp2AudioState *s = opaque;
    int port = psp2_srcmix_port(addr);

    if (addr == PSP2_SRCMIX_STATUS) {
        /* Idle: any other value either spins the driver or fails it. */
        return 0;
    }
    if (port == PSP2_SRCMIX_DATA2 || port == PSP2_SRCMIX_DATA3) {
        return psp2_srcmix_output(s, port == PSP2_SRCMIX_DATA3, size);
    }
    return psp2_audio_load(s->regs, addr, size);
}

static void psp2_srcmix_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    Psp2AudioState *s = opaque;
    int port;

    if (addr == PSP2_SRCMIX_COMMAND) {
        psp2_srcmix_trace_word(s, value, size);
        if (s->src_cmd_len < PSP2_SRCMIX_CMD_WORDS) {
            s->src_cmd[s->src_cmd_len] = value;
        }
        s->src_cmd_len++;
        return;
    }
    if (addr == PSP2_SRCMIX_STATUS) {
        qemu_log_mask(LOG_UNIMP, "psp2.audio: srcmix%u write to the status "
                      "register (0x%" PRIx64 ")\n", s->unit, value);
        return;
    }
    port = psp2_srcmix_port(addr);
    if (port >= 0) {
        psp2_audio_tap_append(s, port, value, size);
        if (port == PSP2_SRCMIX_DATA0 || port == PSP2_SRCMIX_DATA1) {
            psp2_srcmix_push(&s->src_in[port == PSP2_SRCMIX_DATA1], value, size);
        }
        return;
    }
    if (addr == PSP2_SRCMIX_COMMIT) {
        psp2_srcmix_trace_commit(s, value, size);
        if (value == 0) {
            s->src_cmd_len = 0;
        } else if (value == 1) {
            psp2_srcmix_execute(s);
        }
    }
    psp2_audio_store(s->regs, addr, value, size);
}

static const MemoryRegionOps psp2_srcmix_ops = {
    .read = psp2_srcmix_read,
    .write = psp2_srcmix_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* ------------------------------------------------------------------ *
 * Sample clocks, and the DMA flow control they impose
 * ------------------------------------------------------------------ */

/*
 * Aclkgen derives every SrcMix unit's three sample clocks from the 24.576 MHz
 * audio master clock.  0x8100385C (audio.skprx) programs it from the table
 * at 0x8100C6C8, eight bytes per rate:
 *
 *     rate   48000 44100 44184 32000 24000 22050 16000 12000 11025  8000
 *     +2       512   558   557   768  1024  1115  1536  2048  2230  3072
 *     +4         1    41    70     1     1    82     1     1    17     1
 *     +6         0   106   249     0     0    65     0     0   130     0
 *
 * and writes word0 = d | n0 << 16 and word1 = (d - 1) | n1 << 16 (word1 =
 * word0 when n1 is 0).  Every row is a dual-modulus divider of 24.576 MHz:
 * n0 periods of d and n1 of d - 1 average to exactly the rate, 44100 for
 * example being 24576000 * 147 / (41 * 558 + 106 * 557).  The pair for unit
 * u's clock k sits at +0x08 + u * 0x18 + k * 8, and bit 3u + k of +0x00
 * enables it.  Clock A (k = 0) is the rate of input stream 0 (data port
 * +0x100), B that of input stream 1 (+0x140) and C the output rate: the three
 * arguments of SceAudioForDriver_28B3AF10, which boot calls as
 * (0, 48000, -, 48000) and (1, -, 48000, 48000) and a BGM port as
 * (1, rate, -, -).  The output is read at +0x200 (sub-stream 2's tags,
 * 0x810055C8) and +0x240 (unit 0).
 *
 * A DMA to an input port, or from the output port, can go no faster than the
 * converter takes or produces samples, which is what paces sceAudioOutOutput:
 * 0x81004A98 waits for the DMA completion of each buffer and nothing else.
 */
#define PSP2_AUDIO_MCLK_HZ      24576000u
#define PSP2_ACLKGEN_BASE       0xE04DC000
#define PSP2_ACLKGEN_ENABLE     0x000
#define PSP2_ACLKGEN_CLOCK(u, k) (0x008 + (u) * 0x18 + (k) * 8)
#define PSP2_SRCMIX_BASE        0xE04A0000
#define PSP2_SRCMIX_UNITS       3
#define PSP2_I2S_WINDOW_FIRST   0xE0420000
#define PSP2_I2S_WINDOW_LAST    0xE049FFFF
/*
 * The I2S units run at the codec's frame rate.  Which clock they take is not
 * established; the codec is set up for 48 kHz (SceClockgen's audio clock
 * defaults to 48000, wiki SceClockgen) and every stream the firmware plays
 * reaches the I2S FIFO from a SrcMix output clocked at 48000.
 */
#define PSP2_I2S_RATE_HZ        48000u
/*
 * SPDIF's data port takes the same 16-bit stereo frames at the same rate: from Linux on the
 * DevKit, memory into it on request 0x1B ran at 48 kHz (docs/audio.md, SPDIF).  The firmware
 * only feeds it from a paced SrcMix output, so before Linux nothing needed it paced.
 */
#define PSP2_SPDIF_PORT         0xE04D8000
#define PSP2_SPDIF_PORT_SIZE    0x1000

static Psp2AudioState *psp2_aclkgen;

/* The rate of clock k of SrcMix unit u in Hz, or 0 if it is off or unset. */
static uint32_t psp2_aclkgen_rate(unsigned unit, unsigned k)
{
    const uint8_t *r;
    uint32_t w0, w1, d0, n0, d1, n1;

    if (!psp2_aclkgen || !psp2_pervasive_srcmix_clocked(unit)) {
        return 0;
    }
    r = psp2_aclkgen->regs;
    if (!(ldl_le_p(r + PSP2_ACLKGEN_ENABLE) & BIT(unit * 3 + k))) {
        return 0;
    }
    w0 = ldl_le_p(r + PSP2_ACLKGEN_CLOCK(unit, k));
    w1 = ldl_le_p(r + PSP2_ACLKGEN_CLOCK(unit, k) + 4);
    d0 = w0 & 0xffff;
    n0 = w0 >> 16;
    d1 = w1 & 0xffff;
    n1 = w1 >> 16;
    if (!d0 || !n0) {
        return 0;
    }
    if (w1 == w0 || !d1 || !n1) {
        return PSP2_AUDIO_MCLK_HZ / d0;
    }
    return (uint64_t)PSP2_AUDIO_MCLK_HZ * (n0 + n1) /
           ((uint64_t)d0 * n0 + (uint64_t)d1 * n1);
}

int psp2_audio_dma_rate(hwaddr pa)
{
    uint32_t rate = 0;

    if (pa >= PSP2_SRCMIX_BASE &&
        pa < PSP2_SRCMIX_BASE + PSP2_SRCMIX_UNITS * 0x10000) {
        unsigned unit = (pa - PSP2_SRCMIX_BASE) >> 16;
        int port = psp2_srcmix_port(pa & 0xffff);

        switch (port) {
        case PSP2_SRCMIX_DATA0:
            rate = psp2_aclkgen_rate(unit, 0);
            break;
        case PSP2_SRCMIX_DATA1:
            rate = psp2_aclkgen_rate(unit, 1);
            break;
        case PSP2_SRCMIX_DATA2:
        case PSP2_SRCMIX_DATA3:
            rate = psp2_aclkgen_rate(unit, 2);
            break;
        default:
            return -1;
        }
    } else if (pa >= PSP2_I2S_WINDOW_FIRST && pa <= PSP2_I2S_WINDOW_LAST &&
               ((pa & 0xffff) & ~(hwaddr)(PSP2_SRCMIX_PORT_SIZE - 1)) ==
               PSP2_I2S_FIFO) {
        rate = PSP2_I2S_RATE_HZ;
    } else if (pa >= PSP2_SPDIF_PORT && pa < PSP2_SPDIF_PORT + PSP2_SPDIF_PORT_SIZE) {
        rate = PSP2_I2S_RATE_HZ;
    } else {
        return -1;
    }
    return rate;
}

/* ------------------------------------------------------------------ *
 * Device
 * ------------------------------------------------------------------ */

static void psp2_audio_reset(DeviceState *dev)
{
    Psp2AudioState *s = PSP2_AUDIO(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->tap_used = 0;
    s->host_used = 0;
    s->host_head = 0;
    s->host_overflow = false;
    s->input_position = 0;
    psp2_srcmix_trace_reset(s);
    psp2_srcmix_reset_stream(s);
    s->src_cmd_len = 0;
    s->src_gain[0] = s->src_gain[1] = PSP2_SRCMIX_GAIN_ONE;
    if (s->voice_out) {
        audio_be_set_active_out(s->audio_be, s->voice_out, false);
    }
    if (s->voice_in) {
        audio_be_set_active_in(s->audio_be, s->voice_in, false);
    }
}

static void psp2_audio_realize(DeviceState *dev, Error **errp)
{
    Psp2AudioState *s = PSP2_AUDIO(dev);
    const MemoryRegionOps *ops;
    const char *name;
    struct audsettings settings = {
        .freq = 48000,
        .nchannels = 2,
        .fmt = AUDIO_FORMAT_S16,
        .big_endian = false,
    };

    s->input_fd = -1;

    if (s->size == 0 || s->size > PSP2_AUDIO_MAX_WINDOW) {
        error_setg(errp, "psp2.audio: window size 0x%x out of range", s->size);
        return;
    }
    switch (s->kind) {
    case PSP2_AUDIO_KIND_I2S:
        ops = &psp2_i2s_ops;
        name = "psp2.audio.i2s";
        break;
    case PSP2_AUDIO_KIND_SRCMIX:
        ops = &psp2_srcmix_ops;
        name = "psp2.audio.srcmix";
        break;
    case PSP2_AUDIO_KIND_DMAPORT:
        ops = &psp2_dmaport_ops;
        name = "psp2.audio.spdif-dma";
        break;
    default:
        ops = &psp2_plain_ops;
        name = "psp2.audio.regs";
        break;
    }
    memory_region_init_io(&s->mmio, OBJECT(dev), ops, s, name, s->size);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mmio);
    qdev_init_gpio_out_named(dev, &s->irq, "irq", 1);
    if (s->kind == PSP2_AUDIO_KIND_I2S && s->unit == 1 && s->input_file) {
        struct stat input_stat;

        s->input_fd = open(s->input_file, O_RDONLY | O_CLOEXEC);
        if (s->input_fd < 0) {
            error_setg_errno(errp, errno, "psp2.audio: cannot open microphone PCM %s",
                             s->input_file);
            return;
        }
        if (fstat(s->input_fd, &input_stat) < 0 ||
            !S_ISREG(input_stat.st_mode) || input_stat.st_size % 4) {
            error_setg(errp, "psp2.audio: microphone input must be a regular "
                       "48 kHz S16LE stereo PCM file with complete frames");
            close(s->input_fd);
            s->input_fd = -1;
            return;
        }
    }
    if (s->audio_be && (s->kind == PSP2_AUDIO_KIND_DMAPORT ||
        (s->kind == PSP2_AUDIO_KIND_I2S && s->unit == 7))) {
        s->voice_out = audio_be_open_out(s->audio_be, NULL, name, s,
                                         psp2_audio_host_drain, &settings);
        if (!s->voice_out) {
            error_setg(errp, "psp2.audio: cannot open playback voice");
        }
    } else if (s->audio_be && s->host_capture &&
               s->kind == PSP2_AUDIO_KIND_I2S && s->unit == 1 &&
               s->input_fd < 0) {
        s->voice_in = audio_be_open_in(s->audio_be, NULL, name, s,
                                       psp2_audio_host_capture, &settings);
        if (!s->voice_in) {
            error_setg(errp, "psp2.audio: cannot open capture voice");
        }
    }
    if (s->voice_out || s->voice_in || s->input_fd >= 0) {
        if (s->audio_be) {
            object_ref(OBJECT(s->audio_be));
        }
        s->host_exit_registered = true;
        s->host_exit.notify = psp2_audio_host_exit;
        qemu_add_exit_notifier(&s->host_exit);
    }
}

static void psp2_audio_unrealize(DeviceState *dev)
{
    Psp2AudioState *state = PSP2_AUDIO(dev);

    if (state->host_exit_registered) {
        qemu_remove_exit_notifier(&state->host_exit);
    }
    psp2_audio_host_close(state);
    psp2_srcmix_trace_reset(state);
}

static int psp2_audio_post_load(void *opaque, int version_id)
{
    Psp2AudioState *state = opaque;

    state->host_used = 0;
    state->host_head = 0;
    state->host_overflow = false;
    psp2_srcmix_trace_reset(state);
    psp2_srcmix_reset_stream(state);
    state->src_cmd_len = 0;
    if (state->voice_in) {
        audio_be_set_active_in(state->audio_be, state->voice_in,
                               psp2_i2s_host_running(state));
    }
    if (state->voice_out) {
        audio_be_set_active_out(state->audio_be, state->voice_out, false);
    }
    return 0;
}

static const VMStateDescription vmstate_psp2_audio = {
    .name = "psp2.audio",
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = psp2_audio_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(regs, Psp2AudioState, PSP2_AUDIO_MAX_WINDOW),
        VMSTATE_UINT64_V(input_position, Psp2AudioState, 2),
        VMSTATE_END_OF_LIST()
    },
};

static const Property psp2_audio_properties[] = {
    DEFINE_PROP_UINT32("kind", Psp2AudioState, kind, PSP2_AUDIO_KIND_PLAIN),
    DEFINE_PROP_UINT32("unit", Psp2AudioState, unit, 0),
    DEFINE_PROP_UINT32("size", Psp2AudioState, size, 0x1000),
    DEFINE_PROP_STRING("input-file", Psp2AudioState, input_file),
    DEFINE_PROP_BOOL("host-capture", Psp2AudioState, host_capture, false),
    DEFINE_AUDIO_PROPERTIES(Psp2AudioState, audio_be),
};

static void psp2_audio_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = psp2_audio_realize;
    dc->unrealize = psp2_audio_unrealize;
    dc->vmsd = &vmstate_psp2_audio;
    dc->user_creatable = false;
    device_class_set_props(dc, psp2_audio_properties);
    device_class_set_legacy_reset(dc, psp2_audio_reset);
}

static const TypeInfo psp2_audio_types[] = {
    {
        .name = TYPE_PSP2_AUDIO,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Psp2AudioState),
        .class_init = psp2_audio_class_init,
    },
};

DEFINE_TYPES(psp2_audio_types)

void psp2_add_audio(MemoryRegion *sysmem, qemu_irq *pic)
{
    static const struct {
        hwaddr base;
        uint32_t size;
        uint32_t kind;
        uint32_t unit;
        int intid;
    } units[] = {
        /* I2S, in the order of the table at audio.skprx 0x81007FD8.  Index 6
         * has base 0 there and is not mapped; I2S4 and I2S5 are swapped. */
        { 0xE0420000, 0x1000, PSP2_AUDIO_KIND_I2S, 0, 193 },
        { 0xE0430000, 0x1000, PSP2_AUDIO_KIND_I2S, 1, 194 },
        { 0xE0440000, 0x1000, PSP2_AUDIO_KIND_I2S, 2, 196 },
        { 0xE0450000, 0x1000, PSP2_AUDIO_KIND_I2S, 3, 0 },
        { 0xE0470000, 0x1000, PSP2_AUDIO_KIND_I2S, 4, 0 },
        { 0xE0460000, 0x1000, PSP2_AUDIO_KIND_I2S, 5, 0 },
        { 0xE0490000, 0x1000, PSP2_AUDIO_KIND_I2S, 7, 0 },
        /* The rate converters: unit n is at 0xE04A0000 + n * 0x10000. */
        { 0xE04A0000, 0x1000, PSP2_AUDIO_KIND_SRCMIX, 0, 0 },
        { 0xE04B0000, 0x1000, PSP2_AUDIO_KIND_SRCMIX, 1, 0 },
        { 0xE04C0000, 0x1000, PSP2_AUDIO_KIND_SRCMIX, 2, 0 },
        { 0xE04D0000, 0x4000, PSP2_AUDIO_KIND_PLAIN, 0, 0 },   /* SPDIF */
        { 0xE04D8000, 0x1000, PSP2_AUDIO_KIND_DMAPORT, 1, 0 }, /* its DMA port */
        { 0xE04DC000, 0x1000, PSP2_AUDIO_KIND_PLAIN, 2, 0 },   /* Aclkgen */
    };
    unsigned i;

    for (i = 0; i < ARRAY_SIZE(units); i++) {
        DeviceState *dev = qdev_new(TYPE_PSP2_AUDIO);

        qdev_prop_set_uint32(dev, "kind", units[i].kind);
        qdev_prop_set_uint32(dev, "unit", units[i].unit);
        qdev_prop_set_uint32(dev, "size", units[i].size);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        if (units[i].base == PSP2_ACLKGEN_BASE) {
            psp2_aclkgen = PSP2_AUDIO(dev);
        }
        /* Priority 1: these sit over the psp2.mmio catch-all. */
        memory_region_add_subregion_overlap(sysmem, units[i].base,
                                            sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0),
                                            1);
        if (units[i].intid) {
            qdev_connect_gpio_out_named(dev, "irq", 0,
                                        PSP2_IRQ(pic, units[i].intid));
        }
    }
}
