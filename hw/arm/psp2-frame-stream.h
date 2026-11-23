/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") machine: diagnostic frame stream.
 *
 * Frames are copied out for recording only; nothing here changes guest-visible
 * state, timing or completion events.
 */
#ifndef PSP2_FRAME_STREAM_H
#define PSP2_FRAME_STREAM_H

typedef enum Psp2FrameSource {
    PSP2_FRAME_DISPLAY = 0,     /* IFTU0 scanout: what the panel shows */
    PSP2_FRAME_SGX = 1,         /* completed SGX render target */
} Psp2FrameSource;

/*
 * Record layout, little-endian, written to PSP2_FRAME_STREAM:
 *   +0x00 u32 magic "P2FR"   +0x04 u16 version (1)   +0x06 u16 source
 *   +0x08 u32 width          +0x0c u32 height        +0x10 i64 guest ns
 *   +0x18 u32 address        +0x1c u32 flags (bit 0: supported scanout)
 *   +0x20 u32 metadata bytes +0x24 u32 pixel bytes
 * followed by the metadata (JSON text) and top-down RGB24 pixels.
 */
#define PSP2_FRAME_STREAM_MAGIC   0x52463250
#define PSP2_FRAME_STREAM_HEADER  0x28

/*
 * The machine's frame-stream and frame-stream-fps properties: the file the display and
 * the SGX renders are recorded to (none by default), and how often the display is
 * sampled for it.
 */
extern char *psp2_frame_stream_path;
extern unsigned psp2_frame_stream_fps;

bool psp2_frame_stream_enabled(void);
void psp2_frame_stream_write(Psp2FrameSource source, int64_t guest_ns,
                             const uint8_t *rgba, unsigned width, unsigned height,
                             uint32_t address, bool supported, const char *meta);

#endif
