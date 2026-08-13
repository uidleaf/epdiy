#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * RLE v2 Decoder for ED043WC3 2-bit framebuffers.
 *
 * Format:
 *   Header (8 bytes):
 *     [0-1] Magic: 0xE0 0x43
 *     [2-3] Version: 0x02 0x00 (little-endian) or 0x01 0x00 (legacy)
 *     [4-7] Uncompressed size: uint32 LE (96000 for this panel)
 *
 *   Tag byte (bit 7 = 0):
 *     Bits[6:5] = pixel code (01 = BLACK, 10 = WHITE)
 *     Bits[4:0] = run_length - 1 (0..31 → 1..32 pixels)
 *
 *   Continuation byte (bit 7 = 1):
 *     Bits[6:0] = extra pixels (0..127)
 *     Can chain for arbitrarily long runs.
 *
 * The decoder writes directly into the global framebuffer (fb).
 * Caller must hold fb_mutex before calling.
 */

#define RLE_MAGIC_0  0xE0
#define RLE_MAGIC_1  0x43
#define RLE_VERSION_MAJOR 0x02
#define RLE_VERSION_MINOR 0x00

/**
 * Decode RLE data into the global framebuffer.
 *
 * @param data      Pointer to RLE-encoded data (with 8-byte header).
 * @param len       Length of data in bytes.
 * @param fb_out    Destination framebuffer (must be at least FB_SIZE bytes).
 * @param fb_size   Size of fb_out in bytes (should be 96000).
 * @return Number of bytes written to fb_out, or -1 on error.
 */
int rle_decode_to_fb(const uint8_t *data, int len,
                     uint8_t *fb_out, int fb_size);

#ifdef __cplusplus
}
#endif
