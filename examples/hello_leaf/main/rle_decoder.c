#include "rle_decoder.h"
#include <string.h>
#include <esp_log.h>

static const char *TAG = "rle_decode";

int rle_decode_to_fb(const uint8_t *data, int len,
                     uint8_t *fb_out, int fb_size) {
    if (!data || !fb_out) return -1;
    if (len < 8) {
        ESP_LOGE(TAG, "Data too short for header: %d bytes", len);
        return -1;
    }

    // Verify header
    if (data[0] != RLE_MAGIC_0 || data[1] != RLE_MAGIC_1) {
        ESP_LOGE(TAG, "Bad magic: %02X %02X (expected %02X %02X)",
                 data[0], data[1], RLE_MAGIC_0, RLE_MAGIC_1);
        return -1;
    }

    uint8_t ver_major = data[2];
    uint8_t ver_minor = data[3];
    if (ver_major > RLE_VERSION_MAJOR) {
        ESP_LOGW(TAG, "RLE version %d.%d may be incompatible (decoder is v%d.%d)",
                 ver_major, ver_minor, RLE_VERSION_MAJOR, RLE_VERSION_MINOR);
    }

    uint32_t uncompressed_size = data[4] | (data[5] << 8) | (data[6] << 16) | (data[7] << 24);
    if (uncompressed_size != (uint32_t)fb_size) {
        ESP_LOGE(TAG, "Size mismatch: expected %d, header says %lu",
                 fb_size, (unsigned long)uncompressed_size);
        return -1;
    }

    // Clear output framebuffer (we OR pixels into it)
    memset(fb_out, 0, fb_size);

    int total_pixels = fb_size * 4;  // 384000
    int pixel_idx = 0;
    int pos = 8;  // skip header

    while (pos < len && pixel_idx < total_pixels) {
        uint8_t byte_val = data[pos];
        pos++;

        if (byte_val & 0x80) {
            // Stray continuation byte — skip (should not appear as run start)
            ESP_LOGW(TAG, "Unexpected continuation byte at pos %d", pos - 1);
            continue;
        }

        // Tag byte: bits[6:5] = code, bits[4:0] = run_len - 1
        uint8_t code = (byte_val >> 5) & 0x03;
        int run_len = (byte_val & 0x1F) + 1;  // 1..32

        // Read continuation bytes
        while (pos < len && (data[pos] & 0x80)) {
            run_len += (data[pos] & 0x7F);
            pos++;
        }

        // Write `run_len` pixels of `code` into fb_out
        // Layout: each byte holds 4 pixels, MSB-first.
        //   bits[7:6] = pixel 0, bits[5:4] = pixel 1,
        //   bits[3:2] = pixel 2, bits[1:0] = pixel 3
        for (int i = 0; i < run_len && pixel_idx < total_pixels; i++) {
            int byte_idx = pixel_idx / 4;
            int bit_pos = 6 - (pixel_idx % 4) * 2;
            fb_out[byte_idx] |= (code << bit_pos);
            pixel_idx++;
        }
    }

    if (pixel_idx != total_pixels) {
        ESP_LOGW(TAG, "Decoded %d pixels, expected %d", pixel_idx, total_pixels);
    }

    return pixel_idx / 4;  // Return bytes written
}
