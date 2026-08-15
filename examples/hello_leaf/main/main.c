#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/gpio_ll.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "nvs_flash.h"
#include "my_wifi_prov.h"
#include "qrcode.h"
#include "soc/gpio_reg.h"
#include "my_image.h"
#include <string.h>
#include "novel_pages.h"
#include "bookshelf_ui.h"
#include "epd_internals.h"
#define TAG "pure_gpio_fb"
// ============================================================
// DIRECT GPIO pin definitions
// ============================================================
// Data bus
const int DATA_PINS[] = {4, 5, 6, 7, 8, 9, 10, 11};

#define XCL         GPIO_NUM_12
#define XSTL        GPIO_NUM_13
#define CKV         GPIO_NUM_14

#define REAL_XLE    GPIO_NUM_48
#define REAL_SPV    GPIO_NUM_45

#define CFG_CLK     GPIO_NUM_16
#define CFG_DATA    GPIO_NUM_15
#define CFG_STR     GPIO_NUM_17
#define BORDER_PIN  GPIO_NUM_18

static inline void IRAM_ATTR fast_gpio_hi(int pin) { gpio_ll_set_level(&GPIO, pin, 1); }
static inline void IRAM_ATTR fast_gpio_lo(int pin) { gpio_ll_set_level(&GPIO, pin, 0); }

static inline void IRAM_ATTR delay_ns(void) {
    __asm__ volatile("nop; nop; nop; nop; nop; nop; nop; nop;");
}

// ============================================================
// Framebuffer
// ============================================================
// ED060KC1/XC3 scan geometry:
// 1448 source pixels are clocked by XCL, 1072 gate lines by CKV.
// The panel's ACTIVE area is 1024 x 768 (XC3-class), so the portrait UI
// (768 gate lines wide x 1024 source pixels tall) fills the whole visible
// area when the panel is held vertically.
//   source active window: 212 .. 1235 (offset 212 = (1448-1024)/2)
//   gate   active window: 152 .. 919  (offset 152 = (1072-768)/2)
#define SOURCE_PIXELS 1448
#define TOTAL_SOURCE_PIXELS 1448
#define START_DUMMY_PIXELS 0
#define GATE_LINES 1072
#define PHYSICAL_GATE_LINES 1072
#define GATE_DUMMY_TOP 0
#define BYTES_PER_GATE_LINE (SOURCE_PIXELS / 4)
#define FB_SIZE (SOURCE_PIXELS * GATE_LINES / 4)

// BORDER Pin Drive Mode:
// 0: Constant LOW (GND)
// 1: Constant HIGH (3.3V)
// 2: INPUT (High impedance / Floating) - allows the border to float and couple to VCOM
// 3: Synchronous Waveform - drives HIGH during White phases, LOW during Black phases
// Was 2 (always float): the border electrode had no defined level, so the
// edge/border area of the panel grayed out on power-off while the center held.
// Drive the border so it holds its white state when the rails drop.
#define BORDER_DRIVE_MODE 0   // Constant LOW — border held at a defined level

// Refresh tuning. Increase frame counts or delays if ghosting remains.
#define CLEAN_LINE_DELAY_US 12  // 12us
#define IMAGE_LINE_DELAY_US 12  // 12us
// Global Refresh �?thorough full-screen reset for state transitions and deep clean
#define GLOBAL_SHAKE_CYCLES 1   // 改为1次循环，大幅减少闪烁次数和时�?
#define GLOBAL_SHAKE_FRAMES 15  // 每阶�?5帧（�?0ms，足够粒子移动）
#define GLOBAL_SETTLE_FRAMES 25 // 稳定阶段25�?
#define IMAGE_FRAMES 25         // 图像绘制减小�?5�?
#define EXTRA_GATE_DUMMY_PULSES 0
// ED043WC3 drive codes:
// Original mapping BLACK=1, WHITE=2 produced correct colors.
// The ONLY problem was HOLD=0 (code 00) actively driving black.
// Fix: keep original BLACK/WHITE, change HOLD to a VCOM code.
// Binary black/white �?only 2 codes used. No grayscale, no HOLD.
#define DRIVE_CODE_BLACK 1    // code 01 �?black
#define DRIVE_CODE_WHITE 2    // code 10 �?white

#define BORDER_INVERT 1       // Set to 1 if border color is inverted relative to driver state

// Set to 1 to identify the panel/source-driver 2-bit drive codes.
// Runs the boot drive-code diagnostic (round-10: mode-2 O1..O4) then hangs so
// the screen can be observed. Set to 0 for normal operation (splash + homepage).
#define DIAG_DRIVE_CODE_MAP 0
#define DIAG_CODE_FRAMES 80

// Direct-drive test mode: bypasses the waveform LUT and cycles through
// clean-black/clean-white/homepage/four-layouts/drive-code-map stages using
// plain frame drives, to isolate panel drive issues from waveform issues.
// NOTE: keep 0 for normal operation. Round-8 finding: the "boot stripes" are
// NOT a power-cycle latch — they are caused by the KD1-style frame sequence
// (pre-data start pulse + NO frame-end flush). The proven round-5 sequence
// (SPV across line-0 + flush) clears them on the next drive. See the DIAG
// block comment for the full picture.
#define ED060KC1_TEST_MODE 0

// Portrait logical layout: full active area when held vertically
// (768 gate lines wide x 1024 source pixels tall), mapped 1:1 to the panel.
#define LOGICAL_W 768
#define LOGICAL_H 1024
#define CONTENT_SOURCE_OFFSET ((SOURCE_PIXELS - LOGICAL_H) / 2)  // 212
#define CONTENT_GATE_OFFSET ((GATE_LINES - LOGICAL_W) / 2)       // 152

uint8_t *fb;  // 2-bit per pixel: only BLACK(1) and WHITE(2) used
uint8_t *prev_fb; // Tracks previous state to prevent overdriving pixels
static bool epd_mode1 = true; // MODE1 (SLEEP pin on this panel); test toggles it
static bool s_fast_waveform = false; // Skip hold frames when set — for ~0.2s page turns

// Simple full-frame drive �?no differential, no tracking.
#define FULL_DRIVE_FRMS     60          // Set to 60 frames based on visual White Calibration
#define ASYMMETRIC_CLEAR_FRMS 25        // Extra frames ONLY for erasing White (White -> Black transition)
#define FULL_DRIVE_LINE_DELAY_US 15

// Fast drive for UI menu interactions (scrolling, highlighting)
#define FAST_UI_FRMS 12
#define FAST_UI_LINE_DELAY_US 10
// Warm-up before the first drive after a fresh power-on: a couple of slow
// all-white frames charge the far end of the source bus, so the first
// refresh reaches the right edge (fixes "first refresh: right ~1cm white").
#define WARMUP_FRAMES 1
#define WARMUP_LINE_DELAY_US 200

// 1-frame fast page refresh: skip the slow GC16 waveform entirely.
// One direct frame at UI_FAST_DWELL_US (~0.3s per page) instead of ~6s.
#define UI_FAST_FRAMES 1
#define UI_FAST_DWELL_US 150

// Proper full refresh (particle flip): black flash -> white flash -> content.
// The flash phases are full-screen uniform rows, so drive_framebuffer's
// static-template scan shifts ONE line and then only CKV+dwells the rest —
// the frame cost is roughly (dwell+4us)*1072 instead of (shift+dwell)*1072.
#define FULL_FLASH_FRAMES 1
// Flash strength = refresh cleanliness. The static-template flash scan is
// cheap per frame. Black flash only needs to pre-darken (the content frames
// finish the black); the WHITE flash is what paints the background, so it
// gets the longer dwell. Raise FULL_FLASH_WHITE_DWELL_US if white looks pale.
#define FULL_FLASH_BLACK_DWELL_US 60
#define FULL_FLASH_WHITE_DWELL_US 100
#define FULL_CONTENT_FRAMES 2
// Content dwell 100us: with the margin-skip fast path this runs ~130ms/frame,
// and 2 frames give ~490us of content drive — back near the old contrast level.
#define FULL_CONTENT_DWELL_US 100

// Margin rows (the all-white rows outside the 600x800 portrait UI) only
// need to HOLD white during the FULL-refresh content phase, because the white
// flash (100us) just parked them — so give them a short dwell there and spend
// the time on real image rows. The FAST page-turn path has NO white flash:
// its margins must keep the full dwell or they relax to gray after power-off.
#define MARGIN_DWELL_US 20

// ---- power-off tuning (gray-on-power-off experiments) ----
// Park: re-drive the current image slowly BEFORE cutting the rails, so
// pixels sit at their rails instead of mid-flight (1-frame refreshes leave
// particles under-saturated -> they relax to gray when the field drops).
// Set to 0 to disable.
#define POWEROFF_PARK_FRAMES 3
#define POWEROFF_PARK_DWELL_US 300
// Settle with the field still up after the park drive.
#define POWEROFF_SETTLE_MS 500
// How long the rails decay with XOE (source outputs) still enabled.
#define POWEROFF_DECAY_MS 800
// Rail-cut order: 0 = original (POS off first), 1 = SMPS off first so POS
// and NEG decay together, keeping the pixel differential while XOE is on.
#define POWEROFF_SMPS_FIRST 0
// 1 = isolate the panel BEFORE cutting the rails: source outputs (XOE) go
// high-Z while the rails are still up, so the pixel charge is trapped (gates
// off) and the VPOS/VEE/VCOM decay order no longer pushes particles to gray.
// Fixes "VCOM still holds voltage after power-off -> slow uniform gray".
#define POWEROFF_XOE_FIRST 1
// 1 = rails decay one at a time while SMPS (gate bias / VGG) stays alive LAST.
// If VGG collapses when SMPS is cut, every TFT loses its off-bias and the
// pixel charge leaks -> uniform gray. Keeping the gate bias up until after the
// source rails have fully decayed prevents that (no scope needed to test).
#define POWEROFF_GATE_LAST 1
// After the rails decay, park the direct panel control pins in the same state
// as a truly-depowered board (physically unplugging holds the image; firmware
// power-off otherwise leaves XSTL/CKV/SPV driven HIGH, a different state):
//   1 = pull every direct pin LOW
//   2 = set them INPUT / high-Z (exact dead-board state; restored in power_on)
#define POWEROFF_GPIO_IDLE 2

// ══════════════════════════════════════════════════════════�?// 时序测试预设 �?修改 TIMING_PROFILE 值切�?(1~8)
//   1=原始   2=CL加长  3=LE加长  4=OE加长
//   5=全加�? 6=极限�? 7=CKV翻�?8=全翻�?// ══════════════════════════════════════════════════════════�?
#define TIMING_PROFILE 8

#if TIMING_PROFILE == 1   // 原始时序（基线）
  
#define T_CL_SETTLE_US   0
  #define T_LE_PULSE_US    1
  #define T_OE_SETTLE_US   0
  #define T_LINE_DELAY_US  CLEAN_LINE_DELAY_US
#elif TIMING_PROFILE == 2 // CL加长：移位寄存器传播延迟
  
#define T_CL_SETTLE_US   3
  #define T_LE_PULSE_US    1
  #define T_OE_SETTLE_US   0
  #define T_LINE_DELAY_US  CLEAN_LINE_DELAY_US
#elif TIMING_PROFILE == 3 // LE加长：锁存脉冲加�?  
#define T_CL_SETTLE_US   0
  #define T_LE_PULSE_US    4
  #define T_OE_SETTLE_US   0
  #define T_LINE_DELAY_US  CLEAN_LINE_DELAY_US
#elif TIMING_PROFILE == 4 // OE加长：输出使能建立时�?  
#define T_CL_SETTLE_US   0
  #define T_LE_PULSE_US    1
  #define T_OE_SETTLE_US   5
  #define T_LINE_DELAY_US  CLEAN_LINE_DELAY_US
#elif TIMING_PROFILE == 5 // 全加长：CL+LE+OE都延�?  
#define T_CL_SETTLE_US   3
  #define T_LE_PULSE_US    3
  #define T_OE_SETTLE_US   3
  #define T_LINE_DELAY_US  CLEAN_LINE_DELAY_US
#elif TIMING_PROFILE == 6 // 极限长：所有时序拉到最�?  
#define T_CL_SETTLE_US   6
  #define T_LE_PULSE_US    6
  #define T_OE_SETTLE_US   8
  #define T_LINE_DELAY_US  CLEAN_LINE_DELAY_US
#elif TIMING_PROFILE == 7 // CKV翻倍：延长行驱动时�?  
#define T_CL_SETTLE_US   2
  #define T_LE_PULSE_US    2
  #define T_OE_SETTLE_US   3
  #define T_LINE_DELAY_US  (CLEAN_LINE_DELAY_US * 2)
#elif TIMING_PROFILE == 8 // 全翻倍：所有时序�?
  
#define T_CL_SETTLE_US   4
  #define T_LE_PULSE_US    4
  #define T_OE_SETTLE_US   6
  #define T_LINE_DELAY_US  (CLEAN_LINE_DELAY_US * 2)
#endif

static void fill_fb_code(uint8_t code);
static void global_refresh(int target_bg);
static void drive_framebuffer(int frames, int line_delay_us, int border_val);
static bool drive_ed060xc3_waveform(int line_delay_us, int border_val, bool update_prev);
static void ui_fast_refresh(int border_val);
static void ui_full_refresh(int border_val);
static bool power_on(void);
static void power_off(void);

// 0: no change, 1: black, 2: white, 3: inverse
static inline void set_pixel(int logical_x, int logical_y, uint8_t color) {
    if (logical_x < 0 || logical_x >= LOGICAL_W || logical_y < 0 || logical_y >= LOGICAL_H) return;

    // Portrait UI (600x800) mapped to the physical source/gate scan order
    // and centered on the ED060KC1 active area.
    int source = CONTENT_SOURCE_OFFSET + logical_y;
    int gate = CONTENT_GATE_OFFSET + (LOGICAL_W - 1) - logical_x;

    int byte_idx = gate * BYTES_PER_GATE_LINE + source / 4;
    int bit_shift = (3 - (source % 4)) * 2;

    uint8_t current_val = (fb[byte_idx] >> bit_shift) & 0x03;
    uint8_t new_val = current_val;

    if (color == 1) new_val = DRIVE_CODE_BLACK;
    else if (color == 2) new_val = DRIVE_CODE_WHITE;
    else if (color == 3) {            // Inverse
        if (current_val == DRIVE_CODE_BLACK) new_val = DRIVE_CODE_WHITE;
        else if (current_val == DRIVE_CODE_WHITE) new_val = DRIVE_CODE_BLACK;
    }

    fb[byte_idx] &= ~(0x03 << bit_shift);
    fb[byte_idx] |= (new_val << bit_shift);
}

static void clear_fb(uint8_t color) {
    uint8_t code;
    if (color == 1) code = DRIVE_CODE_BLACK;
    else if (color == 2) code = DRIVE_CODE_WHITE;
    else if (color == 3) code = 3; // Discharge (11)
    else code = 0;                 // Hold (00)
    fill_fb_code(code);
}

static void fill_fb_code(uint8_t code) {
    code &= 0x03;
    uint8_t byte_val = (code << 6) | (code << 4) | (code << 2) | code;
    memset(fb, byte_val, FB_SIZE);
}
// Padded 127x60 logo for "leaf" word (MSB first, 1 bit per pixel)
#define LOGO_WIDTH 127
#define LOGO_HEIGHT 60
const uint8_t logo_leaf_bits[] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0xFC, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0F, 0xFE, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0xFE, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7F, 0xFE, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFE, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0xFF, 0xFE, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0xFF, 0x06, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0xFC, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0xF8, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xF8, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x07, 0xF8, 0x00, 0x00, 0x00, 0x0F, 0xFC, 0x00, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x3F, 0xFF, 0x00, 0x00, 0x00, 0x7F, 0xFF, 0x00, 0x03, 0xFF, 0xFF, 0xF8, 0x03, 0xF8, 0x00, 0x00, 0xFF, 0xFF, 0xC0, 0x00, 0x01, 0xFF, 0xFF, 0xC0, 0x03, 0xFF, 0xFF, 0xF8, 0x03, 0xF8, 0x00, 0x01, 0xFF, 0xFF, 0xE0, 0x00, 0x07, 0xFF, 0xFF, 0xE0, 0x03, 0xFF, 0xFF, 0xF8, 0x03, 0xF8, 0x00, 0x07, 0xFF, 0xFF, 0xF0, 0x00, 0x0F, 0xFF, 0xFF, 0xF0, 0x03, 0xFF, 0xFF, 0xF8, 0x03, 0xF8, 0x00, 0x0F, 0xFF, 0xFF, 0xF8, 0x00, 0x1F, 0xFF, 0xFF, 0xF8, 0x03, 0xFF, 0xFF, 0xF8, 0x03, 0xF8, 0x00, 0x0F, 0xFC, 0x0F, 0xFC, 0x00, 0x1F, 0xF0, 0x1F, 0xF8, 0x03, 0xFF, 0xFF, 0xF8, 0x03, 0xF8, 0x00, 0x1F, 0xF0, 0x03, 0xFC, 0x00, 0x1F, 0x80, 0x07, 0xFC, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x3F, 0xC0, 0x01, 0xFE, 0x00, 0x1E, 0x00, 0x03, 0xFC, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x3F, 0x80, 0x00, 0xFE, 0x00, 0x18, 0x00, 0x01, 0xFC, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x7F, 0x00, 0x00, 0x7F, 0x00, 0x10, 0x00, 0x01, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x7F, 0x00, 0x00, 0x7F, 0x00, 0x00, 0x00, 0x00, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0xFE, 0x00, 0x00, 0x7F, 0x00, 0x00, 0x00, 0x00, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0xFE, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x00, 0x00, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0xFE, 0x00, 0x00, 0x3F, 0x80, 0x00, 0x00, 0x00, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x01, 0xFC, 0x00, 0x00, 0x3F, 0x80, 0x00, 0x00, 0x03, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x01, 0xFC, 0x00, 0x00, 0x3F, 0x80, 0x00, 0x03, 0xFF, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0x80, 0x00, 0x7F, 0xFF, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0x80, 0x03, 0xFF, 0xFF, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0x80, 0x0F, 0xFF, 0xFF, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0x80, 0x1F, 0xFF, 0xFE, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0x80, 0x3F, 0xFF, 0x00, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0x80, 0x7F, 0xE0, 0x00, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x80, 0x00, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0xFE, 0x00, 0x00, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0xFE, 0x00, 0x00, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x01, 0xFC, 0x00, 0x00, 0x00, 0x01, 0xFC, 0x00, 0x00, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0xFE, 0x00, 0x00, 0x00, 0x01, 0xFC, 0x00, 0x00, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0xFE, 0x00, 0x00, 0x00, 0x01, 0xFC, 0x00, 0x01, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0xFF, 0x00, 0x00, 0x00, 0x01, 0xFC, 0x00, 0x01, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x7F, 0x00, 0x00, 0x00, 0x01, 0xFC, 0x00, 0x03, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x7F, 0x80, 0x00, 0x04, 0x01, 0xFE, 0x00, 0x07, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x7F, 0xC0, 0x00, 0x1C, 0x01, 0xFE, 0x00, 0x0F, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x3F, 0xF0, 0x00, 0x7C, 0x00, 0xFF, 0x00, 0x1F, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x1F, 0xFC, 0x03, 0xFC, 0x00, 0xFF, 0xC0, 0x7E, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x0F, 0xFF, 0xFF, 0xFC, 0x00, 0xFF, 0xFF, 0xFE, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x0F, 0xFF, 0xFF, 0xFC, 0x00, 0x7F, 0xFF, 0xFC, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x03, 0xFF, 0xFF, 0xF8, 0x00, 0x3F, 0xFF, 0xF8, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x01, 0xFF, 0xFF, 0xF0, 0x00, 0x1F, 0xFF, 0xF0, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x7F, 0xFF, 0x80, 0x00, 0x07, 0xFF, 0xC0, 0xFE, 0x00, 0x07, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0F, 0xFC, 0x00, 0x00, 0x01, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

// Graphics and Font Drawing Utilities (specifically for 2-bit per pixel framebuffer)
static void draw_bitmap_2bit(int x_start, int y_start, int w, int h, const uint8_t *bitmap, uint8_t color) {
    int w_bytes = (w + 7) / 8;
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            int byte_idx = y * w_bytes + x / 8;
            int bit_idx = 7 - (x % 8);
            if (bitmap[byte_idx] & (1 << bit_idx)) {
                set_pixel(x_start + x, y_start + y, color);
            }
        }
    }
}

static void __attribute__((unused)) draw_bitmap_2bit_scaled(int x_start, int y_start, int w, int h, const uint8_t *bitmap, uint8_t color, int scale) {
    int w_bytes = (w + 7) / 8;
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            int byte_idx = y * w_bytes + x / 8;
            int bit_idx = 7 - (x % 8);
            if (bitmap[byte_idx] & (1 << bit_idx)) {
                for (int sy = 0; sy < scale; sy++) {
                    for (int sx = 0; sx < scale; sx++) {
                        set_pixel(x_start + x * scale + sx, y_start + y * scale + sy, color);
                    }
                }
            }
        }
    }
}

static void draw_hline(int x, int y, int w, uint8_t color) {
    for (int i = 0; i < w; i++) set_pixel(x + i, y, color);
}

static void draw_vline(int x, int y, int h, uint8_t color) {
    for (int i = 0; i < h; i++) set_pixel(x, y + i, color);
}

static void __attribute__((unused)) draw_rect_2bit(int x, int y, int w, int h, uint8_t color) {
    draw_hline(x, y, w, color);
    draw_hline(x, y + h - 1, w, color);
    draw_vline(x, y, h, color);
    draw_vline(x + w - 1, y, h, color);
}

static void draw_fill_rect_2bit(int x, int y, int w, int h, uint8_t color) {
    for (int yy = y; yy < y + h; yy++) {
        for (int xx = x; xx < x + w; xx++) {
            set_pixel(xx, yy, color);
        }
    }
}

static void __attribute__((unused)) draw_rounded_rect_2bit(int x, int y, int w, int h, int r, uint8_t color) {
    draw_hline(x + r, y, w - 2*r, color);
    draw_hline(x + r, y + h - 1, w - 2*r, color);
    draw_vline(x, y + r, h - 2*r, color);
    draw_vline(x + w - 1, y + r, h - 2*r, color);
    for (int dy = 0; dy <= r; dy++) {
        for (int dx = 0; dx <= r; dx++) {
            if (dx*dx + dy*dy <= r*r && dx*dx + dy*dy > (r-1.5)*(r-1.5)) {
                set_pixel(x + r - dx, y + r - dy, color);
                set_pixel(x + w - 1 - r + dx, y + r - dy, color);
                set_pixel(x + r - dx, y + h - 1 - r + dy, color);
                set_pixel(x + w - 1 - r + dx, y + h - 1 - r + dy, color);
            }
        }
    }
}

static void __attribute__((unused)) draw_fill_rounded_rect_2bit(int x, int y, int w, int h, int r, uint8_t color) {
    draw_fill_rect_2bit(x + r, y, w - 2*r, h, color);
    draw_fill_rect_2bit(x, y + r, r, h - 2*r, color);
    draw_fill_rect_2bit(x + w - r, y + r, r, h - 2*r, color);
    for (int dy = 0; dy <= r; dy++) {
        for (int dx = 0; dx <= r; dx++) {
            if (dx*dx + dy*dy <= r*r) {
                set_pixel(x + r - dx, y + r - dy, color);
                set_pixel(x + w - 1 - r + dx, y + r - dy, color);
                set_pixel(x + r - dx, y + h - 1 - r + dy, color);
                set_pixel(x + w - 1 - r + dx, y + h - 1 - r + dy, color);
            }
        }
    }
}

static void draw_home_icon(int icon, int x, int row, bool selected) {
    const int icon_size = 72;
    // Erase any previous highlight ring so deselecting fully clears it.
    draw_fill_rect_2bit(x - 5, row - 5, icon_size + 10, icon_size + 10, 2);
    if (selected) {
        draw_rounded_rect_2bit(x - 5, row - 5, icon_size + 10, icon_size + 10, 20, 1);
        draw_rounded_rect_2bit(x - 4, row - 4, icon_size + 8, icon_size + 8, 19, 1);
    }
    draw_rounded_rect_2bit(x, row, icon_size, icon_size, 16, 1);
    switch (icon) {
        case 0: // 配网
            draw_fill_rect_2bit(x + 34, row + 44, 4, 4, 1); // dot
            draw_fill_rect_2bit(x + 30, row + 36, 12, 3, 1); // arc1
            draw_fill_rect_2bit(x + 24, row + 28, 24, 3, 1); // arc2
            draw_fill_rect_2bit(x + 18, row + 20, 36, 3, 1); // arc3
            draw_bitmap_2bit(x + 4, row + 82, 32, 32, glyph_pei_32x32, 1);
            draw_bitmap_2bit(x + 36, row + 82, 32, 32, glyph_wang_32x32, 1);
            break;
        case 1: // 测试
            draw_hline(x + 16, row + 36, 40, 1);
            draw_vline(x + 36, row + 16, 40, 1);
            draw_fill_rect_2bit(x + 22, row + 22, 8, 8, 1);
            draw_fill_rect_2bit(x + 42, row + 42, 8, 8, 1);
            draw_bitmap_2bit(x + 4, row + 82, 32, 32, glyph_ce_32x32, 1);
            draw_bitmap_2bit(x + 36, row + 82, 32, 32, glyph_shi_32x32, 1);
            break;
        case 2: // 方块
            draw_fill_rect_2bit(x + 20, row + 20, 32, 32, 1);
            draw_bitmap_2bit(x + 4, row + 82, 32, 32, glyph_fang_32x32, 1);
            draw_bitmap_2bit(x + 36, row + 82, 32, 32, glyph_kuai_32x32, 1);
            break;
        case 3: // 校准
            draw_rounded_rect_2bit(x + 16, row + 16, 40, 40, 20, 1);
            draw_fill_rect_2bit(x + 10, row + 20, 15, 10, 2); // gap
            draw_fill_rect_2bit(x + 22, row + 16, 8, 8, 1); // arrow head
            draw_bitmap_2bit(x + 4, row + 82, 32, 32, glyph_shua_32x32, 1);
            draw_bitmap_2bit(x + 36, row + 82, 32, 32, glyph_xin_32x32, 1);
            break;
        case 4: // 阅读
            draw_hline(x + 20, row + 26, 32, 1);
            draw_hline(x + 20, row + 36, 32, 1);
            draw_hline(x + 20, row + 46, 32, 1);
            draw_bitmap_2bit(x + 4, row + 82, 32, 32, glyph_yue_32x32, 1);
            draw_bitmap_2bit(x + 36, row + 82, 32, 32, glyph_du_32x32, 1);
            break;
        case 5: // 相册
            draw_fill_rect_2bit(x + 12, row + 16, 48, 36, 1);
            draw_fill_rect_2bit(x + 14, row + 18, 44, 32, 2); // inner white
            draw_fill_rect_2bit(x + 42, row + 22, 8, 8, 1); // sun
            for (int i = 0; i < 10; i++) draw_fill_rect_2bit(x + 14 + i, row + 40 - i, 2, 10 + i, 1); // mountain
            draw_bitmap_2bit(x + 4, row + 82, 32, 32, glyph_xiang_32x32, 1);
            draw_bitmap_2bit(x + 36, row + 82, 32, 32, glyph_ce2_32x32, 1);
            break;
        case 6: // 全刷
            draw_fill_rect_2bit(x + 10, row + 14, 52, 44, 1);
            draw_fill_rect_2bit(x + 16, row + 20, 10, 32, 2);
            draw_fill_rect_2bit(x + 32, row + 20, 10, 32, 2);
            draw_bitmap_2bit(x + 4, row + 82, 32, 32, glyph_quan_32x32, 1);
            draw_bitmap_2bit(x + 36, row + 82, 32, 32, glyph_shua_32x32, 1);
            break;
        case 7: // 快刷
            draw_fill_rect_2bit(x + 30, row + 12, 8, 24, 1);
            draw_fill_rect_2bit(x + 18, row + 28, 20, 8, 1);
            draw_fill_rect_2bit(x + 34, row + 30, 8, 26, 1);
            draw_fill_rect_2bit(x + 22, row + 44, 20, 8, 1);
            draw_bitmap_2bit(x + 4, row + 82, 32, 32, glyph_kuai_32x32, 1);
            draw_bitmap_2bit(x + 36, row + 82, 32, 32, glyph_shua_32x32, 1);
            break;
        case 8: // 书架
            draw_fill_rect_2bit(x + 12, row + 16, 48, 12, 1);
            draw_fill_rect_2bit(x + 16, row + 30, 44, 12, 1);
            draw_fill_rect_2bit(x + 20, row + 44, 40, 12, 1);
            draw_bitmap_2bit(x + 4, row + 82, 32, 32, glyph_shu_32x32, 1);
            draw_bitmap_2bit(x + 36, row + 82, 32, 32, glyph_jia_32x32, 1);
            break;
        default:
            break;
    }
}

// ED060KC1/XC3 portrait homepage (768x1024, full active area):
//   status bar (leaf + signal/wifi/battery), 3x3 icon grid, leaf logo footer.
static void draw_homepage(int selected) {
    clear_fb(2); // Clear to white background

    // 1. Status Bar (Top Header)
    draw_hline(10, 28, LOGICAL_W - 20, 1);

    int sig_x = 668;
    int sig_y = 10;
    draw_fill_rect_2bit(sig_x,      sig_y + 9,  3, 4,  1);
    draw_fill_rect_2bit(sig_x + 5,  sig_y + 6,  3, 7,  1);
    draw_fill_rect_2bit(sig_x + 10, sig_y + 3,  3, 10, 1);
    draw_fill_rect_2bit(sig_x + 15, sig_y,      3, 13, 1);

    int wifi_x = 693;
    int wifi_y = 10;
    set_pixel(wifi_x + 6, wifi_y + 11, 1);
    set_pixel(wifi_x + 7, wifi_y + 11, 1);
    set_pixel(wifi_x + 4, wifi_y + 8, 1);
    set_pixel(wifi_x + 5, wifi_y + 7, 1);
    set_pixel(wifi_x + 6, wifi_y + 7, 1);
    set_pixel(wifi_x + 7, wifi_y + 7, 1);
    set_pixel(wifi_x + 8, wifi_y + 7, 1);
    set_pixel(wifi_x + 9, wifi_y + 8, 1);
    set_pixel(wifi_x + 1, wifi_y + 4, 1);
    set_pixel(wifi_x + 2, wifi_y + 3, 1);
    for (int i = 3; i <= 10; i++) set_pixel(wifi_x + i, wifi_y + 2, 1);
    set_pixel(wifi_x + 11, wifi_y + 3, 1);
    set_pixel(wifi_x + 12, wifi_y + 4, 1);

    int bat_x = 718;
    int bat_y = 10;
    draw_rect_2bit(bat_x, bat_y, 22, 12, 1);
    draw_fill_rect_2bit(bat_x + 22, bat_y + 3, 2, 6, 1); // Battery tip
    draw_fill_rect_2bit(bat_x + 2, bat_y + 2, 14, 8, 1); // Battery level (70%)

    int lf_x = 20;
    int lf_y = 10;
    draw_fill_rect_2bit(lf_x, lf_y + 4, 3, 5, 1);
    draw_fill_rect_2bit(lf_x + 3, lf_y + 2, 4, 7, 1);
    draw_fill_rect_2bit(lf_x + 7, lf_y + 4, 3, 4, 1);
    draw_fill_rect_2bit(lf_x + 10, lf_y + 6, 4, 2, 1); // stem

    // 2. Icons (3x3 grid, spans the full 768px width)
    int row1_y = 120;
    int row2_y = 410;
    int row3_y = 700;
    int col_x[3] = { 67, 348, 629 };
    for (int i = 0; i < 9; i++) {
        int ry = (i < 3) ? row1_y : (i < 6) ? row2_y : row3_y;
        draw_home_icon(i, col_x[i % 3], ry, (i == selected));
    }

    // 3. Center leaf logo at the bottom
    int x_logo = (LOGICAL_W - LOGO_WIDTH) / 2;
    int y_logo = 930;
    draw_bitmap_2bit(x_logo, y_logo, LOGO_WIDTH, LOGO_HEIGHT, logo_leaf_bits, 1);
}

// Partial refresh: redraw only the two icons whose selection state changed.
static void draw_homepage_selection(int old_sel, int new_sel) {
    if (old_sel == new_sel) return;
    int col_x[3] = { 67, 348, 629 };
    int row1_y = 120;
    int row2_y = 410;
    int row3_y = 700;
    int ry_old = (old_sel < 3) ? row1_y : (old_sel < 6) ? row2_y : row3_y;
    draw_home_icon(old_sel, col_x[old_sel % 3], ry_old, false);
    int ry_new = (new_sel < 3) ? row1_y : (new_sel < 6) ? row2_y : row3_y;
    draw_home_icon(new_sel, col_x[new_sel % 3], ry_new, true);
}


// Helper function declarations moved above drawing logic

static void set_drive_code(int logical_x, int logical_y, uint8_t code) {
    if (logical_x < 0 || logical_x >= LOGICAL_W || logical_y < 0 || logical_y >= LOGICAL_H) return;

    int source = CONTENT_SOURCE_OFFSET + logical_y;
    int gate = CONTENT_GATE_OFFSET + (LOGICAL_W - 1) - logical_x;
    int byte_idx = gate * BYTES_PER_GATE_LINE + source / 4;
    int bit_shift = (3 - (source % 4)) * 2;

    fb[byte_idx] &= ~(0x03 << bit_shift);
    fb[byte_idx] |= ((code & 0x03) << bit_shift);
}

// ============================================================
// Fast Hardware Blasting
// ============================================================
static inline void IRAM_ATTR pulse_xcl(void) {
    fast_gpio_hi(XCL);
    delay_ns();
    fast_gpio_lo(XCL);
    delay_ns();
}

// Fast byte clock: set the 8-bit data bus (GPIO4-11) then pulse XCL (GPIO12).
// Hardcoded registers + always_inline so the per-byte hot loop has zero call
// overhead. Nop counts are sized for 240MHz/-O2: data setup ~12.5ns, XCL high
// ~25ns, low ~16.7ns -> ~50ns/bit period (~20MHz, at the source driver rating).
static inline void IRAM_ATTR __attribute__((always_inline)) clock_byte_fast(uint32_t val) {
    REG_WRITE(GPIO_OUT_W1TC_REG, 0xFF << 4);
    REG_WRITE(GPIO_OUT_W1TS_REG, (val & 0xFF) << 4);
    __asm__ volatile("nop; nop; nop;");            // data setup before XCL rise
    REG_WRITE(GPIO_OUT_W1TS_REG, (1 << XCL));      // XCL rising edge (latches data)
    __asm__ volatile("nop; nop; nop; nop; nop; nop;"); // XCL high pulse width
    REG_WRITE(GPIO_OUT_W1TC_REG, (1 << XCL));      // XCL low
    __asm__ volatile("nop; nop; nop; nop;");       // XCL low time before next byte
}

// CKV polarity is runtime-switchable (boot diagnostic only). The KD1
// reference driver idles CKV HIGH and pulses LOW (falling-edge gate chain);
// the flipped polarity was ruled out empirically (everything turned black).
// s_swap_spv_ckv swaps the SPV and CKV GPIO roles for the boot diagnostic
// Phase B: the ED060KC1's FPC may assign SPV/CKV to different pins than the
// old ED043WC3 panel this board's netlist was verified against. Both pins
// idle HIGH, so a role swap only changes which waveform each pin carries.
static bool s_ckv_flipped = false;
static bool s_swap_spv_ckv = false;
static int s_spv_mode = 2;          // 2 = KC1-PROVEN sequence (round 10): SPV low during
                                    // EVERY line's shift+latch, raised only around CKV so the
                                    // gate chain still advances. Mode 1 (SPV low across line-0
                                    // only) renders only line-0 on the KC1; mode 0 (KD1
                                    // start-pulse + no flush) triggers the striped failure.
static bool s_flush_enable = true;  // frame-end flush pulses: part of the proven sequence

static inline int IRAM_ATTR spv_pin(void) {
    return s_swap_spv_ckv ? CKV : REAL_SPV;
}

static inline void IRAM_ATTR pulse_ckv(void) {
    int pin = s_swap_spv_ckv ? REAL_SPV : CKV;
    if (s_ckv_flipped) {
        fast_gpio_hi(pin);
        esp_rom_delay_us(2);
        fast_gpio_lo(pin);
        esp_rom_delay_us(2);
    } else {
        fast_gpio_lo(pin);
        esp_rom_delay_us(2);
        fast_gpio_hi(pin);
        esp_rom_delay_us(2);
    }
}

static inline void IRAM_ATTR push_bit(bool bit) {
    fast_gpio_lo(CFG_CLK);
    if (bit) fast_gpio_hi(CFG_DATA);
    else     fast_gpio_lo(CFG_DATA);
    delay_ns();
    fast_gpio_hi(CFG_CLK);
    delay_ns();
}

static void IRAM_ATTR set_shift_reg(bool spv, bool mode1, bool xoe, bool neg, bool pos, bool smps, bool xle) {
    fast_gpio_lo(CFG_STR);
    push_bit(xoe);   // 1st -> QP7 (Pin 11) = XOE
    push_bit(mode1); // 2nd -> QP6 (Pin 12) = MODE1
    push_bit(false); // 3rd -> QP5 (Pin 13) = NC
    push_bit(spv);   // 4th -> QP4 (Pin 14) = SPV
    push_bit(neg);   // 5th -> QP3 (Pin 7)  = NEG_CTRL
    push_bit(pos);   // 6th -> QP2 (Pin 6)  = POS_CTRL
    push_bit(smps);  // 7th -> QP1 (Pin 5)  = SMPS_CTRL
    push_bit(xle);   // 8th -> QP0 (Pin 4)  = XLE
    fast_gpio_hi(CFG_STR);
    fast_gpio_lo(CFG_STR);
}

// Extremely fast parallel output via GPIO_OUT_REG (Using DATA_PINS 4-11)
static inline void IRAM_ATTR set_data_byte_fast(uint32_t val) {
    REG_WRITE(GPIO_OUT_W1TC_REG, 0xFF << 4);
    REG_WRITE(GPIO_OUT_W1TS_REG, (val & 0xFF) << 4);
}

// Static-template fast path: all-white / all-black row templates. When the
// source shift register already holds a row's uniform code, that row skips the
// 362-byte shift entirely (CKV + dwell only). Full-screen flash frames and the
// white margins around the centered 480x800 UI are uniform, so this removes
// the dominant per-line cost on those rows.
static uint8_t s_white_tmpl[BYTES_PER_GATE_LINE] __attribute__((aligned(4)));
static uint8_t s_black_tmpl[BYTES_PER_GATE_LINE] __attribute__((aligned(4)));
static bool s_tmpl_ready = false;
// Margin-row dwell override (0 = use line_delay_us). Set by the refresh
// helpers around content drives; see MARGIN_DWELL_US.
static int s_margin_dwell_us = 0;
// Warm-up frames force every row to re-shift so the far end of the source bus
// charges edge-to-edge on first power-on (right-edge fix).
static bool s_force_full_shift = false;

// Drive the current framebuffer to the screen for `frames` count
void IRAM_ATTR drive_framebuffer(int frames, int line_delay_us, int border_val) {
    bool xoe_enable = true; // XOE is typically OEB (Active Low) on E-ink panels!
    bool xle_idle = false;

    // CRITICAL SPEED FIX: fb/phase_fb are allocated in PSRAM (internal RAM is
    // only ~335KB, framebuffers are 388KB each). Reading PSRAM byte-by-byte
    // inside the bit-bang loop makes every byte pay PSRAM latency (~300-500ns)
    // because the volatile GPIO writes block load pipelining -> ~600us/line.
    // Burst-copying each line into this internal-RAM buffer first makes the
    // whole line cost ~6us of PSRAM latency instead of ~200us/line.
    static uint8_t line_buf[BYTES_PER_GATE_LINE] __attribute__((aligned(4)));

    if (!s_tmpl_ready) {
        memset(s_white_tmpl, 0xAA, BYTES_PER_GATE_LINE);
        memset(s_black_tmpl, 0x55, BYTES_PER_GATE_LINE);
        s_tmpl_ready = true;
    }

    // Set border pin according to BORDER_DRIVE_MODE and border_val
    int actual_border = -1;
#if BORDER_DRIVE_MODE == 0
    actual_border = 0;
#elif BORDER_DRIVE_MODE == 1
    actual_border = 1;
#elif BORDER_DRIVE_MODE == 2
    actual_border = 2; // Floating
#elif BORDER_DRIVE_MODE == 3
    if (border_val == 0) actual_border = BORDER_INVERT ? 1 : 0;
    else if (border_val == 1) actual_border = BORDER_INVERT ? 0 : 1;
    else actual_border = 2; // Settle/Hold -> Floating
#endif

    if (actual_border == 0) {
        gpio_set_direction(BORDER_PIN, GPIO_MODE_OUTPUT);
        fast_gpio_lo(BORDER_PIN);
    } else if (actual_border == 1) {
        gpio_set_direction(BORDER_PIN, GPIO_MODE_OUTPUT);
        fast_gpio_hi(BORDER_PIN);
    } else if (actual_border == 2) {
        gpio_set_direction(BORDER_PIN, GPIO_MODE_INPUT); // Floating / High Impedance
    }
    
    bool fresh_power = power_on();

    // First drive after a fresh power-on: warm up the far end of the source
    // bus with a couple of slow all-white frames before showing the target,
    // so the right edge of the panel doesn't under-drive on the first refresh.
    if (fresh_power) {
        ESP_LOGI(TAG, "Warm-up: %d slow white frames...", WARMUP_FRAMES);
        uint8_t *target_fb = fb;
        uint8_t *warm_fb = heap_caps_malloc(FB_SIZE, MALLOC_CAP_8BIT);
        if (warm_fb) {
            fb = warm_fb;
            fill_fb_code(DRIVE_CODE_WHITE);
            s_force_full_shift = true;
            drive_framebuffer(WARMUP_FRAMES, WARMUP_LINE_DELAY_US, 1);
            s_force_full_shift = false;
            if (prev_fb) memcpy(prev_fb, fb, FB_SIZE); // panel is now white
            heap_caps_free(warm_fb);
            fb = target_fb;
        } else {
            ESP_LOGW(TAG, "Warm-up skipped: no memory");
        }
    }

    // Set static states of the shift register once before starting the frame loop
    set_shift_reg(true, epd_mode1, xoe_enable, true, true, true, xle_idle);
    esp_rom_delay_us(1);  // OE settle

    int64_t t_drive0 = esp_timer_get_time();
    int gate_total = 0;
    for (int frame = 0; frame < frames; frame++) {
        // Code currently latched in the source shift register (0 = mixed/unknown).
        int held_code = 0;

        // Frame start — schemes, boot diagnostic selects:
        //   s_spv_mode 0 (KD1-exact): dedicated start pulse BEFORE any line
        //     data — SPV LOW -> one CKV pulse -> SPV HIGH (~6us total). The
        //     gate chain loads the scan marker on this first CKV edge.
        //     WARNING: on the KC1 this releases SPV before any data, so the
        //     source driver never shifts/latches -> frozen boot-stripe output.
        //   s_spv_mode 1 (round-5): SPV LOW across line-0's whole 362-byte
        //     shift, released right after line-0's CKV. KC1: only line-0
        //     latches (source needs SPV low to shift/latch) -> the screen
        //     shows line-0's data for every gate.
        //   s_spv_mode 2 (KC1 fix): like mode 1, but SPV is held LOW during
        //     EVERY line's shift+latch and raised only around CKV, so every
        //     line latches while the gate chain still advances.
        if (s_spv_mode == 0) {
            fast_gpio_lo(spv_pin());
            pulse_ckv();             // start pulse: marker -> stage 0
            fast_gpio_hi(spv_pin());
        } else {
            fast_gpio_lo(spv_pin()); // SPV active LOW across line-0
            esp_rom_delay_us(2);
        }

        for (int gate = 0; gate < PHYSICAL_GATE_LINES; gate++) {

            const uint8_t *line;
            uint8_t dummy_line[BYTES_PER_GATE_LINE];
            if (gate >= GATE_DUMMY_TOP && gate < GATE_DUMMY_TOP + GATE_LINES) {
                line = fb + (gate - GATE_DUMMY_TOP) * BYTES_PER_GATE_LINE;
            } else {
                memset(dummy_line, 0xAA, BYTES_PER_GATE_LINE); // white (code 10)
                line = dummy_line;
            }

            // Static-template check: is this whole row uniform (all white or
            // all black)? If so and the register already holds that code, skip
            // the shift+latch — just advance the gate and dwell.
            int row_code = 0;
            if (memcmp(line, s_white_tmpl, BYTES_PER_GATE_LINE) == 0) row_code = DRIVE_CODE_WHITE;
            else if (memcmp(line, s_black_tmpl, BYTES_PER_GATE_LINE) == 0) row_code = DRIVE_CODE_BLACK;
            if (!s_force_full_shift && row_code != 0 && row_code == held_code) {
                if (s_spv_mode == 2 && gate > 0) fast_gpio_hi(spv_pin());
                pulse_ckv();
                if (s_spv_mode >= 1 && gate == 0) fast_gpio_hi(spv_pin());
                int dwell = (s_margin_dwell_us > 0) ? s_margin_dwell_us
                          : ((line_delay_us > 0) ? line_delay_us : T_LINE_DELAY_US);
                if (dwell > 0) esp_rom_delay_us(dwell);
                if (s_spv_mode == 2) fast_gpio_lo(spv_pin());
                continue;
            }

            // Speed fix: burst-copy the PSRAM line into internal RAM so the
            // per-byte bit-bang loop doesn't stall on PSRAM latency.
            memcpy(line_buf, line, BYTES_PER_GATE_LINE);
            line = line_buf;
            held_code = row_code; // register will now hold this row's code

            int dummy_bytes_start = START_DUMMY_PIXELS / 4;
            int active_bytes = BYTES_PER_GATE_LINE;
            int total_bytes = TOTAL_SOURCE_PIXELS / 4;

            // ED060KD1/KC1 source driver: XSTL stays LOW for the ENTIRE
            // shift-in window (all 362 bytes), closes HIGH, then one extra
            // XCL flushes the last byte out of the pipeline before latching.
            // Mirrors the working esp32-s2-eink ED060KD1 driver.
            fast_gpio_lo(XSTL); // open shift-in window (active LOW)
            int b = 0;
            // 1. Clock start dummy bytes (if any)
            for (; b < dummy_bytes_start; b++) {
                clock_byte_fast(0xAA);  // white for dummy pixels
            }

            // 2. Clock active data bytes
            for (int i = 0; i < active_bytes; i++) {
                clock_byte_fast(line[i]);
                b++;
            }

            // 3. Clock remaining end dummy bytes (if any)
            for (; b < total_bytes; b++) {
                clock_byte_fast(0xAA);  // white for dummy pixels
            }
            fast_gpio_hi(XSTL); // close shift-in window
            clock_byte_fast(line[active_bytes - 1]); // extra XCL flush (KD1)

            // CL settle: 最后几级移位寄存器输出稳定
            if (T_CL_SETTLE_US > 0) esp_rom_delay_us(T_CL_SETTLE_US);

            // XLE latch: 锁存数据到输出级
            fast_gpio_hi(REAL_XLE);
            esp_rom_delay_us(T_LE_PULSE_US);
            fast_gpio_lo(REAL_XLE);

            // XOE已常开，等输出驱动稳定后开Gate
            if (T_OE_SETTLE_US > 0) esp_rom_delay_us(T_OE_SETTLE_US);

            // Mode 2 (KC1 fix): SPV must be LOW while the source latches. It is
            // low through line-0 (frame start, marker loads on line-0's CKV);
            // for lines 1.. raise it right before CKV so the gate chain still
            // advances, then lower it again for the next line's shift+latch.
            if (s_spv_mode == 2 && gate > 0) fast_gpio_hi(spv_pin());

            // CKV advances the gate scan one row; the latched source data is
            // now applied to this gate's row while we dwell.
            pulse_ckv();

            // Round-5/mode-2 SPV scheme: release SPV right after line-0's CKV.
            if (s_spv_mode >= 1 && gate == 0) fast_gpio_hi(spv_pin());

            // Keep CKV well below the 200 kHz panel limit while the source output settles.
            int dwell = (line_delay_us > 0) ? line_delay_us : T_LINE_DELAY_US;
            if (dwell > 0) esp_rom_delay_us(dwell);

            // Mode 2: hold SPV low during the NEXT line's shift+latch too.
            if (s_spv_mode == 2) fast_gpio_lo(spv_pin());
        }

        // Mode 2: frame ends with SPV high (source holds the last latched line).
        if (s_spv_mode == 2) fast_gpio_hi(spv_pin());

        // Round-5 scheme: flush pulses push the marker past the last gate so
        // the next frame's SPV+start reloads cleanly. KD1-exact (flush off):
        // the marker has already shifted off the end of the chain.
        if (s_flush_enable) {
            esp_rom_delay_us(150);
            for (int i = 0; i < 6; i++) pulse_ckv();
        }

        
        // Feed watchdog BETWEEN frames, but do it less frequently to speed up transitions
        if (frame % 8 == 0) {
            vTaskDelay(1);
        }
    }

    // TEMP diagnostic: log the first drive's timing to find the frame bottleneck
    static bool s_logged_drive_timing = false;
    if (!s_logged_drive_timing) {
        s_logged_drive_timing = true;
        int64_t dt = esp_timer_get_time() - t_drive0;
        ESP_LOGI(TAG, "[diag] drive: %d frames in %lld ms = %.0f ms/frame = %.1f us/line",
                 frames, (long long)(dt / 1000),
                 dt / (double)frames / 1000.0,
                 dt / (double)frames / (double)PHYSICAL_GATE_LINES);
    }
    (void)gate_total;
}

#define ED060KC1_WAVEFORM_MODE 2  // MODE_GC16 in epdiy.h
#define ED060KC1_BLACK_GRAY 0
#define ED060KC1_WHITE_GRAY 15

// Per-line GPIO bit-bang overhead (data clocking + CKV/XLE/OE settle) in us.
// Measured at 139 us/line total with 12 us dwell under the old -Og/160MHz
// build → ~127 us overhead. After the -O2/240MHz switch this shrinks a lot;
// re-measure via the [diag] drive log if the waveform path timing matters.
#define ED060KC1_LINE_OVERHEAD_US 130
// Extra frames driving the target image directly after the waveform, so every
// pixel is parked at its final rail and the image holds after power-off.
// Reduced from 15 to 5: ED060KC1_LINE_OVERHEAD_US is now accurate, so each
// hold frame is ~65ms instead of ~120ms, and 5 frames still give enough
// saturation for image retention without the 8-second tail.
#define ED060KC1_HOLD_FRAMES 5

// Full-refresh (Kindle-style flash) test: frames per black/white flash.
// ~150 ms/frame -> 3 frames is about 0.45 s per flash.
#define REFRESH_TEST_FLASH_FRAMES 3

#define ED060KC1_WF_OUT_0 0
#define ED060KC1_WF_OUT_1 DRIVE_CODE_BLACK
#define ED060KC1_WF_OUT_2 DRIVE_CODE_WHITE
#define ED060KC1_WF_OUT_3 0

static const EpdWaveformPhases *ed060xc3_get_phases(uint8_t mode_type) {
    for (int i = 0; i < epdiy_ED060XC3.num_modes; i++) {
        const EpdWaveformMode *mode = epdiy_ED060XC3.mode_data[i];
        if (mode && mode->type == mode_type && mode->temp_ranges > 0) {
            return mode->range_data[0];
        }
    }
    return NULL;
}

static inline uint8_t epdiy_gray_from_drive_code(uint8_t code) {
    return (code == DRIVE_CODE_BLACK) ? ED060KC1_BLACK_GRAY : ED060KC1_WHITE_GRAY;
}

static inline uint8_t epdiy_phase_drive_code(const EpdWaveformPhases *phases, int phase, uint8_t from_code, uint8_t to_code) {
    uint8_t from = epdiy_gray_from_drive_code(from_code);
    uint8_t to = epdiy_gray_from_drive_code(to_code);
    const uint8_t *phase_lut = phases->luts + (phase * 16 * 4);
    uint8_t from_index = from >> 2;
    uint8_t from_shift = 6 - 2 * (from & 3);
    uint8_t code = (phase_lut[(to << 2) + from_index] >> from_shift) & 0x03;
    switch (code) {
        case 0: return ED060KC1_WF_OUT_0;
        case 1: return ED060KC1_WF_OUT_1;
        case 2: return ED060KC1_WF_OUT_2;
        default: return ED060KC1_WF_OUT_3;
    }
}

static void build_ed060xc3_phase_fb(uint8_t *phase_fb, const uint8_t *target_fb, const uint8_t *old_fb, const EpdWaveformPhases *phases, int phase) {
    // SPEED FIX: precompute the drive code for all 16 (from,to) 2-bit-code
    // pairs ONCE per phase, then the per-pixel loop is a plain table lookup
    // (no per-pixel function call / LUT indexing). Was ~590ms/build, now ~ms.
    uint8_t tbl[4][4];
    for (int f = 0; f < 4; f++) {
        for (int t = 0; t < 4; t++) {
            tbl[f][t] = epdiy_phase_drive_code(phases, phase, f, t);
        }
    }
    for (int i = 0; i < FB_SIZE; i++) {
        uint8_t target = target_fb[i];
        uint8_t old = old_fb[i];
        phase_fb[i] =
            (uint8_t)(tbl[(old >> 6) & 3][(target >> 6) & 3] << 6) |
            (uint8_t)(tbl[(old >> 4) & 3][(target >> 4) & 3] << 4) |
            (uint8_t)(tbl[(old >> 2) & 3][(target >> 2) & 3] << 2) |
            (uint8_t)(tbl[old & 3][target & 3]);
    }
}

static bool drive_ed060xc3_waveform(int line_delay_us, int border_val, bool update_prev) {
    if (!prev_fb) return false;

    const EpdWaveformPhases *phases = ed060xc3_get_phases(ED060KC1_WAVEFORM_MODE);
    if (!phases || !phases->luts || phases->phases <= 0) return false;

    uint8_t *target_fb = fb;
    uint8_t *phase_fb = heap_caps_malloc(FB_SIZE, MALLOC_CAP_8BIT);
    if (!phase_fb) return false;

    int dwell_us = (line_delay_us > 0) ? line_delay_us : T_LINE_DELAY_US;
    int frame_time_us = PHYSICAL_GATE_LINES * (dwell_us + ED060KC1_LINE_OVERHEAD_US);
    if (frame_time_us <= 0) frame_time_us = 1;

    int64_t t_wf = esp_timer_get_time();
    int total_frames = 0;
    for (int phase = 0; phase < phases->phases; phase++) {
        build_ed060xc3_phase_fb(phase_fb, target_fb, prev_fb, phases, phase);

        int phase_time_ms = phases->phase_times ? phases->phase_times[phase] : 12;
        int repeats = (phase_time_ms * 1000 + frame_time_us - 1) / frame_time_us;
        if (repeats < 1) repeats = 1;
        total_frames += repeats;

        fb = phase_fb;
        drive_framebuffer(repeats, line_delay_us, border_val);
    }

    fb = target_fb;
    heap_caps_free(phase_fb);
    total_frames += ED060KC1_HOLD_FRAMES;
    ESP_LOGI(TAG, "[diag] waveform: %d phases, %d frames, %lld ms total, %.0f ms/frame",
             phases->phases, total_frames,
             (long long)((esp_timer_get_time() - t_wf) / 1000),
             (esp_timer_get_time() - t_wf) / (double)total_frames / 1000.0);

    // Final hold: drive the target image a few frames directly so black pixels
    // end up at the black rail (the waveform's last phase parks them at the
    // hold code). Keeps the image from relaxing to gray after the drive.
    // Skipped in fast-waveform mode for ~0.2s page turns.
    if (!s_fast_waveform) {
        int hold_dwell = (line_delay_us > 0 && line_delay_us < 30) ? 30 : line_delay_us;
        if (hold_dwell <= 0) hold_dwell = 30;
        drive_framebuffer(ED060KC1_HOLD_FRAMES, hold_dwell, border_val);
    }

    if (update_prev) {
        memcpy(prev_fb, fb, FB_SIZE);
    }
    return true;
}
void IRAM_ATTR drive_framebuffer_diff(int frames, int line_delay_us, int border_val, bool use_asym) {
    (void)frames;
    (void)use_asym;

    if (!prev_fb) {
        drive_framebuffer(frames, line_delay_us, border_val);
        return;
    }

    if (drive_ed060xc3_waveform(line_delay_us, border_val, true)) {
        return;
    }
    
    uint8_t *diff_fb = heap_caps_malloc(FB_SIZE, MALLOC_CAP_8BIT);
    if (!diff_fb) {
        drive_framebuffer(frames, line_delay_us, border_val);
        return;
    }
    
    // Generate diff buffer
    for (int i = 0; i < FB_SIZE; i++) {
        uint8_t diff_byte = 0;
        uint8_t cur = fb[i];
        uint8_t prev = prev_fb[i];
        
        for (int p = 0; p < 4; p++) {
            int shift = (3 - p) * 2;
            uint8_t p_cur = (cur >> shift) & 0x03;
            uint8_t p_prev = (prev >> shift) & 0x03;
            
            if (p_cur != p_prev) {
                diff_byte |= (p_cur << shift); // Drive new target (01 or 10)
            } else {
                // p_cur == p_prev -> DO NOT OVERDRIVE
                // Based on standard source driver specs (and your Verilog), 
                // Code 0 (00) is the correct "No action" / HOLD state.
                diff_byte |= (0 << shift);     
            }
        }
        diff_fb[i] = diff_byte;
    }
    
    // Swap pointers to drive the base diff buffer
    uint8_t *temp_fb = fb;
    fb = diff_fb;
    
    // 1. Drive both Black and White for the base frames
    drive_framebuffer(frames, line_delay_us, border_val);
    
    // 2. ==== ASYMMETRIC EXTRA DRIVE ====
    // The user observed ghosting is visible on BLACK backgrounds!
    // This means the WHITE particles are getting stuck.
    // We generate a new diff buffer that ONLY drives pixels changing from White(2) to Black(1).
    if (use_asym && ASYMMETRIC_CLEAR_FRMS > 0) {
        for (int i = 0; i < FB_SIZE; i++) {
            uint8_t diff_byte = 0;
            uint8_t cur = temp_fb[i];
            uint8_t prev = prev_fb[i];
            
            for (int p = 0; p < 4; p++) {
                int shift = (3 - p) * 2;
                uint8_t p_cur = (cur >> shift) & 0x03;
                uint8_t p_prev = (prev >> shift) & 0x03;
                
                // If it's transitioning from White(2) to Black(1), give it an extra push!
                if (p_cur == 1 && p_prev == 2) {
                    diff_byte |= (1 << shift); // Extra drive to Black!
                } else {
                    diff_byte |= (0 << shift); // Hold everything else
                }
            }
            diff_fb[i] = diff_byte;
        }
        
        // Drive ONLY the White->Black pixels for an extra 25 frames
        drive_framebuffer(ASYMMETRIC_CLEAR_FRMS, line_delay_us, border_val);
    }
    
    // Restore and update prev
    fb = temp_fb;
    heap_caps_free(diff_fb);
    memcpy(prev_fb, fb, FB_SIZE);
}

// Scan-direction test patterns: left/right split and top/bottom split
static void __attribute__((unused)) draw_vertical_split(void) {
    for (int y = 0; y < LOGICAL_H; y++) {
        for (int x = 0; x < LOGICAL_W; x++) {
            set_pixel(x, y, (x < LOGICAL_W / 2) ? 1 : 2);
        }
    }
}

static void __attribute__((unused)) draw_horizontal_split(void) {
    for (int y = 0; y < LOGICAL_H; y++) {
        for (int x = 0; x < LOGICAL_W; x++) {
            set_pixel(x, y, (y < LOGICAL_H / 2) ? 1 : 2);
        }
    }
}

// ============================================================
// Layout Generation (Adaptive Orientation)
// ============================================================
void draw_four_layouts() {
    clear_fb(2); // White background
    
    int half_w = LOGICAL_W / 2;
    int half_h = LOGICAL_H / 2;
    
    for (int y = 0; y < LOGICAL_H; y++) {
        for (int x = 0; x < LOGICAL_W; x++) {
            uint8_t color = 2; // White
            
            if (y < half_h) {
                if (x < half_w) {
                    // Q1: Horizontal Stripes
                    if ((y % 8) < 4) color = 1;
                } else {
                    // Q2: Vertical Stripes
                    if ((x % 8) < 4) color = 1;
                }
            } else {
                if (x < half_w) {
                    // Q3: Checkerboard (16x16 squares)
                    int cx = x / 16;
                    int cy = y / 16;
                    if ((cx + cy) % 2 == 0) color = 1;
                } else {
                    // Q4: Diagonal Lines
                    if (((x + y) % 16) < 8) color = 1;
                }
            }
            
            // Draw a cross border between quadrants
            if (x == half_w - 1 || x == half_w || y == half_h - 1 || y == half_h) color = 1;
            
            set_pixel(x, y, color);
        }
    }
}

static void __attribute__((unused)) draw_drive_code_map(void) {
    fill_fb_code(DRIVE_CODE_WHITE);  // White baseline (VCOM holds white from global refresh)
    for (int y = 0; y < LOGICAL_H; y++) {
        for (int x = 0; x < LOGICAL_W; x++) {
            uint8_t code;
            if (y < LOGICAL_H / 2) {
                code = (x < LOGICAL_W / 2) ? 0 : 1;
            } else {
                code = (x < LOGICAL_W / 2) ? 2 : 3;
            }

            if (x == LOGICAL_W / 2 || y == LOGICAL_H / 2) {
                code = 3;
            }
            set_drive_code(x, y, code);
        }
    }
}

// ============================================================
// High-Level Sequences
// ============================================================

static void draw_eink_qrcode(esp_qrcode_handle_t qrcode) {
    int size = esp_qrcode_get_size(qrcode);
    int scale = 8;
    int x_offset = (LOGICAL_W - size * scale) / 2;
    int y_offset = 300;
    draw_fill_rect_2bit(x_offset - 20, y_offset - 20, size*scale + 40, size*scale + 40, 2);
    for (int y = 0; y < size; y++) {
        for (int x = 0; x < size; x++) {
            if (esp_qrcode_get_module(qrcode, x, y)) {
                draw_fill_rect_2bit(x_offset + x*scale, y_offset + y*scale, scale, scale, 1);
            }
        }
    }
}

// ══════════════════════════════════════════════════════════�?// Waveform LUTs �?direct driver IC control
// Index: 0=VCOM, 1=WW, 2=BW, 3=WB, 4=BB
// Format: [mode_byte, phase_count, ...]
//   mode: 0x80=strong neg(erase), 0x40=strong pos(write), 0x00=hold
// ══════════════════════════════════════════════════════════�?
static const uint8_t lut_vcom1[] = {
    0x00,0x19,0x01,0x00,0x00,0x01,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00
};
static const uint8_t lut_ww1[] = { // W->W hold
    0x00,0x19,0x01,0x00,0x00,0x01,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00
};
static const uint8_t lut_bw1[] = { // B->W erase
    0x80,0x19,0x01,0x00,0x00,0x01,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00
};
static const uint8_t lut_wb1[] = { // W->B write
    0x40,0x19,0x01,0x00,0x00,0x01,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00
};
static const uint8_t lut_bb1[] = { // B->B hold
    0x00,0x19,0x01,0x00,0x00,0x01,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00
};

// Waveform pointer array: [VCOM, WW, BW, WB, BB] for unified driver access
const unsigned char *lut_all[] = {
    (const unsigned char *)lut_vcom1,
    (const unsigned char *)lut_ww1,
    (const unsigned char *)lut_bw1,
    (const unsigned char *)lut_wb1,
    (const unsigned char *)lut_bb1
};
const int lut_length[] = {
    sizeof(lut_vcom1),
    sizeof(lut_ww1),
    sizeof(lut_bw1),
    sizeof(lut_wb1),
    sizeof(lut_bb1)
};

// LUT-based driving �?each phase time ×2
#define LUT_PHASES (lut_vcom1[1])  // 25 frames per phase from LUT

// ── LUT waveform runner: run one complete LUT (all frames) with full gate scan ──
static void IRAM_ATTR epd_run_lut(const uint8_t *lut, int lut_len) {
    int frames = lut[1];  // phase count from LUT
    uint8_t mode = lut[0];
    bool neg = (mode & 0x80) != 0;
    bool pos = (mode & 0x40) != 0;

    for (int frame = 0; frame < frames; frame++) {
        set_shift_reg(true, true, true, neg, pos, true, false);
        esp_rom_delay_us(1);  // OE 稳定时间
        gpio_set_direction(BORDER_PIN, GPIO_MODE_INPUT);

        fast_gpio_lo(REAL_SPV); esp_rom_delay_us(2);
        pulse_ckv(); pulse_ckv(); esp_rom_delay_us(2);
        fast_gpio_hi(REAL_SPV);
        for (int i = 0; i < 2 + EXTRA_GATE_DUMMY_PULSES; i++) pulse_ckv();

        for (int gate = 0; gate < PHYSICAL_GATE_LINES; gate++) {
            const uint8_t *line;
            uint8_t dummy_line[BYTES_PER_GATE_LINE];
            if (gate >= GATE_DUMMY_TOP && gate < GATE_DUMMY_TOP + GATE_LINES) {
                line = fb + (gate - GATE_DUMMY_TOP) * BYTES_PER_GATE_LINE;
            } else {
                memset(dummy_line, 0xAA, BYTES_PER_GATE_LINE);
                line = dummy_line;
            }
            int dummy_bytes_start = START_DUMMY_PIXELS / 4;
            int total_bytes = TOTAL_SOURCE_PIXELS / 4;
            fast_gpio_lo(XSTL); // open shift-in window; KD1 driver keeps it
            int b = 0;          // LOW for the whole line
            for (; b < dummy_bytes_start; b++) {
                set_data_byte_fast(0xAA); delay_ns(); pulse_xcl();
            }
            for (int i = 0; i < BYTES_PER_GATE_LINE; i++) {
                set_data_byte_fast(line[i]); delay_ns(); pulse_xcl(); b++;
            }
            for (; b < total_bytes; b++) {
                set_data_byte_fast(0xAA); delay_ns(); pulse_xcl();
            }
            fast_gpio_hi(XSTL); // close shift-in window
            set_data_byte_fast(line[BYTES_PER_GATE_LINE - 1]);
            delay_ns(); pulse_xcl(); // extra XCL flush (KD1 driver)
            esp_rom_delay_us(2);  // CL settle
            fast_gpio_hi(REAL_XLE); esp_rom_delay_us(2); fast_gpio_lo(REAL_XLE);
            esp_rom_delay_us(2);  // OE settle
            pulse_ckv();
            esp_rom_delay_us(CLEAN_LINE_DELAY_US);
        }
        for (int i = 0; i < 10; i++) pulse_ckv();
        if (frame % 8 == 0) vTaskDelay(1);
    }
}

// ── LUT-based per-pixel waveform scan ──
// For each gate line: output new pixel data, then per-pixel select LUT waveform
static void IRAM_ATTR epd_scan_with_lut(void) {
    if (!prev_fb) return;

    power_on();

    // 设置驱动电压：NEG+POS全开，高压ON
    set_shift_reg(true, true, true, true, true, true, false);
    esp_rom_delay_us(1);

    fast_gpio_lo(REAL_SPV); esp_rom_delay_us(2);
    pulse_ckv(); pulse_ckv(); esp_rom_delay_us(2);
    fast_gpio_hi(REAL_SPV);
    for (int i = 0; i < 2 + EXTRA_GATE_DUMMY_PULSES; i++) pulse_ckv();

    for (int gate = 0; gate < PHYSICAL_GATE_LINES; gate++) {
        const uint8_t *new_line, *old_line;
        uint8_t dummy_new[BYTES_PER_GATE_LINE], dummy_old[BYTES_PER_GATE_LINE];
        uint8_t out_line[BYTES_PER_GATE_LINE];

        if (gate >= GATE_DUMMY_TOP && gate < GATE_DUMMY_TOP + GATE_LINES) {
            new_line = fb + (gate - GATE_DUMMY_TOP) * BYTES_PER_GATE_LINE;
            old_line = prev_fb + (gate - GATE_DUMMY_TOP) * BYTES_PER_GATE_LINE;
        } else {
            memset(dummy_new, 0xAA, BYTES_PER_GATE_LINE); new_line = dummy_new;
            memset(dummy_old, 0xAA, BYTES_PER_GATE_LINE); old_line = dummy_old;
        }

        // Per-pixel waveform selection: look at old→new transition
        for (int b = 0; b < BYTES_PER_GATE_LINE; b++) {
            uint8_t out_byte = 0;
            for (int p = 0; p < 4; p++) {
                int shift = (3 - p) * 2;
                uint8_t old_px = (old_line[b] >> shift) & 0x03;
                uint8_t new_px = (new_line[b] >> shift) & 0x03;
                uint8_t src;

                if (old_px == DRIVE_CODE_BLACK && new_px == DRIVE_CODE_WHITE)
                    src = DRIVE_CODE_BLACK;   // BW: drive black to erase
                else if (old_px == DRIVE_CODE_WHITE && new_px == DRIVE_CODE_BLACK)
                    src = DRIVE_CODE_BLACK;   // WB: drive black to write
                else if (old_px == DRIVE_CODE_WHITE && new_px == DRIVE_CODE_WHITE)
                    src = DRIVE_CODE_WHITE;   // WW: hold white
                else
                    src = DRIVE_CODE_BLACK;   // BB: hold black

                out_byte |= (src << shift);
            }
            out_line[b] = out_byte;
        }

        // Open gate, output row, latch
        int dummy_bytes_start = START_DUMMY_PIXELS / 4;
        int total_bytes = TOTAL_SOURCE_PIXELS / 4;
        fast_gpio_lo(XSTL); // open shift-in window; KD1 driver keeps it
        int b = 0;          // LOW for the whole line
        for (; b < dummy_bytes_start; b++) {
            set_data_byte_fast(0xAA); delay_ns(); pulse_xcl();
        }
        for (int i = 0; i < BYTES_PER_GATE_LINE; i++) {
            set_data_byte_fast(out_line[i]); delay_ns(); pulse_xcl(); b++;
        }
        for (; b < total_bytes; b++) {
            set_data_byte_fast(0xAA); delay_ns(); pulse_xcl();
        }
        fast_gpio_hi(XSTL); // close shift-in window
        set_data_byte_fast(out_line[BYTES_PER_GATE_LINE - 1]);
        delay_ns(); pulse_xcl(); // extra XCL flush (KD1 driver)
        esp_rom_delay_us(2);  // CL settle
        fast_gpio_hi(REAL_XLE); esp_rom_delay_us(2); fast_gpio_lo(REAL_XLE);
        esp_rom_delay_us(2);  // OE settle
        pulse_ckv();
        esp_rom_delay_us(CLEAN_LINE_DELAY_US);  // CKV dwell
        esp_rom_delay_us(CLEAN_LINE_DELAY_US);
    }
    for (int i = 0; i < 10; i++) pulse_ckv();
}

// ── LUT Global Refresh ──
// 【关�?】前置VCOM全局复位 �?【关�?】逐行扫描+逐像素波形选择 �?【关�?】收尾VCOM放电
static void __attribute__((unused)) global_refresh(int target_bg) {
    if (target_bg != 1 && target_bg != 2) target_bg = 2;

    if (!prev_fb) {
        clear_fb(target_bg);
        drive_framebuffer(LUT_PHASES, CLEAN_LINE_DELAY_US, target_bg == 1 ? 0 : 1);
        return;
    }

    memset(prev_fb, 0xAA, FB_SIZE);
    clear_fb(1);
    drive_ed060xc3_waveform(CLEAN_LINE_DELAY_US, 0, true);

    clear_fb(2);
    drive_ed060xc3_waveform(CLEAN_LINE_DELAY_US, 1, true);

    vTaskDelay(1);
}

static void deep_refresh(void) {
    ESP_LOGI(TAG, "Deep Refresh (ED060XC3 waveform)...");
    if (!prev_fb) return;

    memset(prev_fb, 0xAA, FB_SIZE);
    for (int i = 0; i < 2; i++) {
        clear_fb(1);
        drive_ed060xc3_waveform(CLEAN_LINE_DELAY_US, 0, true);
        clear_fb(2);
        drive_ed060xc3_waveform(CLEAN_LINE_DELAY_US, 1, true);
        vTaskDelay(1);
    }

    clear_fb(2);
    drive_ed060xc3_waveform(CLEAN_LINE_DELAY_US, 1, true);
    vTaskDelay(1);
}
static bool is_power_on = false;

// Restore the direct panel GPIOs to outputs after a high-Z power-off park.
static void epd_restore_gpio_outputs(void) {
    for (int i = 0; i < 8; i++) {
        gpio_set_direction(DATA_PINS[i], GPIO_MODE_OUTPUT);
        gpio_set_level(DATA_PINS[i], 0);
    }
    gpio_set_direction(XCL, GPIO_MODE_OUTPUT); gpio_set_level(XCL, 0);
    gpio_set_direction(XSTL, GPIO_MODE_OUTPUT); gpio_set_level(XSTL, 1); // idle HIGH
    gpio_set_direction(CKV, GPIO_MODE_OUTPUT); gpio_set_level(CKV, 1);   // idle HIGH
    gpio_set_direction(REAL_XLE, GPIO_MODE_OUTPUT); gpio_set_level(REAL_XLE, 0);
    gpio_set_direction(REAL_SPV, GPIO_MODE_OUTPUT); gpio_set_level(REAL_SPV, 1);
}

static bool power_on(void) {
    if (is_power_on) return false;
    ESP_LOGI(TAG, "Powering ON...");
    epd_restore_gpio_outputs(); // undo the high-Z park from power_off
    // Rails MUST be given time to ramp to full voltage before driving, or the
    // pixels are under-driven and relax to gray when power is removed. The old
    // 10ms waits were far too short for the boost/caps (matches the 100ms
    // waits in ed043wc3_board.c). Order: SMPS+NEG -> POS -> XOE.
    set_shift_reg(true, true, false, true, false, true, false);  // SMPS + NEG on
    vTaskDelay(pdMS_TO_TICKS(300));
    set_shift_reg(true, true, false, true, true, true, false);   // + POS on
    vTaskDelay(pdMS_TO_TICKS(300));
    set_shift_reg(true, true, true, true, true, true, false);    // + XOE on
    vTaskDelay(pdMS_TO_TICKS(200)); // let source outputs + far end settle
    is_power_on = true;
    return true;
}

static void power_off(void) {
    if (!is_power_on) return;
    ESP_LOGI(TAG, "Powering OFF...");

    // 0) Park: re-drive the current image a few slow frames so every pixel is
    //    parked at its final rail before the field is removed. The 1-frame UI
    //    refreshes leave particles under-saturated, and cutting the rails
    //    then lets them relax to gray. A slow park drive fixes that.
#if POWEROFF_PARK_FRAMES > 0
    if (fb && prev_fb) {
        drive_framebuffer(POWEROFF_PARK_FRAMES, POWEROFF_PARK_DWELL_US, 2);
        memcpy(prev_fb, fb, FB_SIZE);
    }
#endif

    // 1) Let the ink settle with the field still up.
    vTaskDelay(pdMS_TO_TICKS(POWEROFF_SETTLE_MS));

    // 2) Cut the rails while the source outputs (XOE) stay enabled so the
    //    pixel charge discharges gradually instead of collapsing to gray.
#if POWEROFF_GATE_LAST
    // POS off -> decay, NEG off -> decay, SMPS off LAST.
    set_shift_reg(true, true, true, true, false, true, false);  // POS off, NEG+SMPS+XOE on
    vTaskDelay(pdMS_TO_TICKS(POWEROFF_DECAY_MS));
    set_shift_reg(true, true, true, false, false, true, false); // NEG off, SMPS+XOE on
    vTaskDelay(pdMS_TO_TICKS(POWEROFF_DECAY_MS));
    // Keep XOE ON while the rails finish decaying: the source lines stay
    // clamped to a common potential, so when the gate bias finally collapses
    // the pixels can't redistribute through floating lines (cutting XOE early
    // made the gray worse).
    set_shift_reg(true, true, true, false, false, false, false); // SMPS off, XOE on
    vTaskDelay(pdMS_TO_TICKS(POWEROFF_DECAY_MS));
#elif POWEROFF_XOE_FIRST
    // Isolate first: XOE off (source outputs -> high-Z) with all rails still
    // up. Pixels hold their charge; the rails/VCOM can now decay in any order.
    set_shift_reg(true, true, false, true, true, true, false); // XOE off, rails on
    vTaskDelay(pdMS_TO_TICKS(10));
    set_shift_reg(true, true, false, true, false, true, false); // POS off
    vTaskDelay(pdMS_TO_TICKS(10));
    set_shift_reg(true, true, false, false, false, false, false); // NEG + SMPS off
    vTaskDelay(pdMS_TO_TICKS(POWEROFF_DECAY_MS));
#elif POWEROFF_SMPS_FIRST
    // SMPS off first: POS and NEG decay together through the caps, keeping
    // the pixel differential roughly constant during the decay.
    set_shift_reg(true, true, true, true, true, false, false); // SMPS off, POS+NEG+XOE on
    vTaskDelay(pdMS_TO_TICKS(POWEROFF_DECAY_MS));
    set_shift_reg(true, true, true, true, false, false, false); // POS off (NEG already low)
    vTaskDelay(pdMS_TO_TICKS(200));
#else
    // Original order: POS off, then NEG+SMPS off, XOE last.
    set_shift_reg(true, true, true, true, false, true, false);   // POS off, XOE still on
    vTaskDelay(pdMS_TO_TICKS(10));
    set_shift_reg(true, true, true, false, false, false, false); // NEG + SMPS off
    vTaskDelay(pdMS_TO_TICKS(POWEROFF_DECAY_MS));
#endif

    // 3) XOE off + MODE1 sleep + SPV idle LAST.
    set_shift_reg(false, false, false, false, false, false, false);
    vTaskDelay(pdMS_TO_TICKS(10));
#if POWEROFF_GPIO_IDLE
    // Mimic physical power removal: all panel control pins pulled LOW (the
    // firmware otherwise leaves XSTL/CKV/SPV at 3.3V, unlike a dead board).
#if POWEROFF_GPIO_IDLE == 1
    fast_gpio_lo(XSTL);
    fast_gpio_lo(XCL);
    fast_gpio_lo(CKV);
    fast_gpio_lo(REAL_XLE);
    fast_gpio_lo(REAL_SPV);
    for (int i = 0; i < 8; i++) fast_gpio_lo(DATA_PINS[i]);
#else
    // High-Z: the exact state of a physically-depowered ESP32. Restored to
    // outputs by epd_restore_gpio_outputs() on the next power_on.
    gpio_set_direction(XSTL, GPIO_MODE_INPUT);
    gpio_set_direction(XCL, GPIO_MODE_INPUT);
    gpio_set_direction(CKV, GPIO_MODE_INPUT);
    gpio_set_direction(REAL_XLE, GPIO_MODE_INPUT);
    gpio_set_direction(REAL_SPV, GPIO_MODE_INPUT);
    for (int i = 0; i < 8; i++) gpio_set_direction(DATA_PINS[i], GPIO_MODE_INPUT);
#endif
#endif
    is_power_on = false;
}

static int settings_font_size = 1;
static int settings_font_style = 0;
static int settings_font_color = 0;
static int current_page = 0;

static uint8_t *novel_page_buf = NULL; // NOVEL_RLE_W x NOVEL_RLE_H / 8

// 1bpp RLE decoder for the generated novel pages (format in gen_novel_pages.py).
static int rle_decode_1bpp(const uint8_t *data, int len, uint8_t *out) {
    if (!data || !out || len < 6) return -1;
    if (data[0] != 'L' || data[1] != 'R') return -1;
    int w = data[2] | (data[3] << 8);
    int h = data[4] | (data[5] << 8);
    int out_bytes = (w * h + 7) / 8;
    if (w != NOVEL_RLE_W || h != NOVEL_RLE_H) return -1;
    memset(out, 0, out_bytes); // white
    int total = w * h, px = 0, pos = 6;
    while (px < total && pos < len) {
        uint8_t b = data[pos++];
        if (b & 0x80) continue; // stray continuation
        int run = (b & 0x3F) + 1;
        while (pos < len && (data[pos] & 0x80)) {
            run += data[pos] & 0x7F;
            pos++;
        }
        if (b & 0x40) { // black run
            for (int i = 0; i < run && px < total; i++, px++)
                out[px >> 3] |= (uint8_t)(0x80 >> (px & 7));
        } else { // white run
            px += (run < total - px) ? run : total - px;
        }
    }
    return out_bytes;
}

static void draw_reading_page(int page) {
    if (page < 0) page = 0;
    if (page >= NOVEL_PAGES_PER_COMBO) page = NOVEL_PAGES_PER_COMBO - 1;

    const uint8_t *data = novel_rle_pages[settings_font_style][settings_font_size][page];
    int len = novel_rle_sizes[settings_font_style][settings_font_size][page];

    if (!novel_page_buf) {
        novel_page_buf = heap_caps_malloc(NOVEL_RLE_W * NOVEL_RLE_H / 8, MALLOC_CAP_8BIT);
    }
    if (!novel_page_buf) {
        clear_fb(2);
        return;
    }
    rle_decode_1bpp(data, len, novel_page_buf);

    if (settings_font_color == 0) { // Black on White
        clear_fb(2); // White background
        draw_bitmap_2bit(0, 0, NOVEL_RLE_W, NOVEL_RLE_H, novel_page_buf, 1);
    } else { // White on Black
        clear_fb(1); // Black background
        draw_bitmap_2bit(0, 0, NOVEL_RLE_W, NOVEL_RLE_H, novel_page_buf, 2);
    }
}

static void fast_page_turn(int page) {
    // 1-frame page turn: draw + one direct drive (~0.15s), no slow waveform.
    uint8_t border_normal = (settings_font_color == 0) ? 2 : 0;
    draw_reading_page(page);
    ui_full_refresh(border_normal);
}

// Kindle-style full refresh (flash): 全屏黑 -> 全屏白 -> 正文.
// The page content and final waveform drive are the SAME as the fast
// refresh path, so the resulting image must be identical (only the
// intermediate flash differs).
static void full_refresh_page(int page) {
    uint8_t border_normal = (settings_font_color == 0) ? 2 : 0;

    ESP_LOGI(TAG, "Full refresh test: BLACK flash...");
    clear_fb(1);
    drive_framebuffer(REFRESH_TEST_FLASH_FRAMES, FULL_DRIVE_LINE_DELAY_US, 0);

    ESP_LOGI(TAG, "Full refresh test: WHITE flash...");
    clear_fb(2);
    drive_framebuffer(REFRESH_TEST_FLASH_FRAMES, FULL_DRIVE_LINE_DELAY_US, 1);
    memcpy(prev_fb, fb, FB_SIZE); // waveform start: clean white

    ESP_LOGI(TAG, "Full refresh test: drawing page %d...", page);
    draw_reading_page(page);
    drive_framebuffer_diff(FULL_DRIVE_FRMS, FULL_DRIVE_LINE_DELAY_US, border_normal, true);
}

// Fast cleanup to a clean white screen (same 2-cycle flash as boot).
static void __attribute__((unused)) clean_to_white_fast(void) {
    clear_fb(1);
    drive_framebuffer(1, CLEAN_LINE_DELAY_US, 0);
    clear_fb(2);
    drive_framebuffer(1, CLEAN_LINE_DELAY_US, 1);
    memcpy(prev_fb, fb, FB_SIZE);
}

// One-frame fast page refresh: draw -> one direct drive -> sync prev_fb.
// Much faster than the GC16 waveform; bigger state changes may show
// slight ghosting, tune UI_FAST_DWELL_US if the ink looks too light.
static void ui_fast_refresh(int border_val) {
    drive_framebuffer(UI_FAST_FRAMES, UI_FAST_DWELL_US, border_val);
    if (prev_fb) memcpy(prev_fb, fb, FB_SIZE);
}

// Full refresh: 黑闪 -> 白闪 -> 内容. Flips every particle so the image has
// full contrast instead of a weak 1-frame sweep. ~1.5s per refresh.
static void ui_full_refresh(int border_val) {
    uint8_t *target = fb;
    uint8_t *flash = heap_caps_malloc(FB_SIZE, MALLOC_CAP_8BIT);
    if (!flash) {
        ui_fast_refresh(border_val);
        return;
    }
    fb = flash;
    fill_fb_code(DRIVE_CODE_BLACK);
    drive_framebuffer(FULL_FLASH_FRAMES, FULL_FLASH_BLACK_DWELL_US, 0);
    fill_fb_code(DRIVE_CODE_WHITE);
    drive_framebuffer(FULL_FLASH_FRAMES, FULL_FLASH_WHITE_DWELL_US, 1);
    fb = target;
    s_margin_dwell_us = MARGIN_DWELL_US; // margins only need to hold white
    drive_framebuffer(FULL_CONTENT_FRAMES, FULL_CONTENT_DWELL_US, border_val);
    s_margin_dwell_us = 0;
    if (prev_fb) memcpy(prev_fb, fb, FB_SIZE);
    heap_caps_free(flash);
}

static void draw_settings_menu(int selected_row) {
    int menu_w = 340;
    int menu_h = 280;
    int menu_x = (LOGICAL_W - menu_w) / 2;
    int menu_y = (LOGICAL_H - menu_h) / 2;
    
    // Draw box
    draw_fill_rect_2bit(menu_x, menu_y, menu_w, menu_h, 2); // White box
    draw_rect_2bit(menu_x, menu_y, menu_w, menu_h, 1); // Black border
    draw_rect_2bit(menu_x+1, menu_y+1, menu_w-2, menu_h-2, 1); 
    
    // Rows: 0=Size, 1=Style, 2=Color
    int row_y = menu_y + 30;
    int spacing = 50;
    
    // Row 0: Size
    draw_bitmap_2bit(menu_x + 20, row_y, 120, 32, menu_lbl_size, 1);
    const uint8_t* size_vals[] = {menu_val_size0, menu_val_size1, menu_val_size2};
    draw_bitmap_2bit(menu_x + 160, row_y, 120, 32, size_vals[settings_font_size], 1);
    if (selected_row == 0) draw_rect_2bit(menu_x + 155, row_y - 2, 130, 36, 1);
    
    // Row 1: Style
    row_y += spacing;
    draw_bitmap_2bit(menu_x + 20, row_y, 120, 32, menu_lbl_style, 1);
    const uint8_t* style_vals[] = {menu_val_style0, menu_val_style1};
    draw_bitmap_2bit(menu_x + 160, row_y, 120, 32, style_vals[settings_font_style], 1);
    if (selected_row == 1) draw_rect_2bit(menu_x + 155, row_y - 2, 130, 36, 1);
    
    // Row 2: Color
    row_y += spacing;
    draw_bitmap_2bit(menu_x + 20, row_y, 120, 32, menu_lbl_color, 1);
    const uint8_t* color_vals[] = {menu_val_color0, menu_val_color1};
    draw_bitmap_2bit(menu_x + 160, row_y, 120, 32, color_vals[settings_font_color], 1);
    if (selected_row == 2) draw_rect_2bit(menu_x + 155, row_y - 2, 130, 36, 1);
    
    // Buttons text
    row_y += spacing + 20;
    draw_bitmap_2bit(menu_x + 10, row_y, 160, 32, menu_btn_save, 1);
    draw_bitmap_2bit(menu_x + 170, row_y, 160, 32, menu_btn_cancel, 1);
}


static void run_white_calibration(void) {
    ESP_LOGI(TAG, "Starting White Calibration...");
    
    // 1. Reset to solid Black
    clear_fb(1);
    drive_framebuffer(60, CLEAN_LINE_DELAY_US, 0); 
    
    // 2. Drive slightly White to create a uniform mid-gray background
    clear_fb(2);
    drive_framebuffer(15, CLEAN_LINE_DELAY_US, 1); 
    
    vTaskDelay(pdMS_TO_TICKS(500));
    
    int frames[5] = {15, 30, 45, 60, 80};
    int sqs[5][2] = {
        {110, 150},  // Top Left (1 dot)
        {380, 150},  // Top Right (2 dots)
        {110, 430},  // Mid Left (3 dots)
        {380, 430},  // Mid Right (4 dots)
        {270, 760}   // Bottom (5 dots)
    };
    
    for (int i = 0; i < 5; i++) {
        fill_fb_code(0); // 00 is HOLD, so the gray background stays untouched!
        
        // Draw the square in White (2)
        draw_fill_rect_2bit(sqs[i][0], sqs[i][1], 150, 150, 2);
        
        // Draw Black (1) dots below the square to indicate its ID (1 to 5)
        for (int d = 0; d <= i; d++) {
            draw_fill_rect_2bit(sqs[i][0] + 5 + d*25, sqs[i][1] + 160, 15, 15, 1);
        }
        
        // Drive ONLY this square and its dots!
        ESP_LOGI(TAG, "Driving square %d for %d frames", i+1, frames[i]);
        drive_framebuffer(frames[i], IMAGE_LINE_DELAY_US, 1);
        
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    
    // Force the next UI update to completely refresh
    if(prev_fb) memset(prev_fb, 0, FB_SIZE);
}

void app_main(void) {
    ESP_LOGI(TAG, "=== PURE GPIO FAST DRIVER (4 LAYOUTS) ===");
    
    // Allocate framebuffers in heap
    fb = heap_caps_malloc(FB_SIZE, MALLOC_CAP_8BIT);
    prev_fb = heap_caps_malloc(FB_SIZE, MALLOC_CAP_8BIT);
    if (!fb || !prev_fb) {
        ESP_LOGE(TAG, "Failed to allocate Framebuffers!");
        return;
    }
    memset(prev_fb, 0xAA, FB_SIZE); // Assume initial state is White (Code 2 = 10)

    // Configure all pins
    for (int i = 0; i < 8; i++) {
        gpio_set_direction(DATA_PINS[i], GPIO_MODE_OUTPUT);
        gpio_set_level(DATA_PINS[i], 0);
    }
    gpio_set_direction(XCL,  GPIO_MODE_OUTPUT); gpio_set_level(XCL, 0);
    gpio_set_direction(XSTL, GPIO_MODE_OUTPUT); gpio_set_level(XSTL, 1); // Idle HIGH
    gpio_set_direction(CKV,  GPIO_MODE_OUTPUT); gpio_set_level(CKV, 1); // KC1: idle HIGH (pulse LOW)
    gpio_set_direction(CFG_CLK,  GPIO_MODE_OUTPUT); gpio_set_level(CFG_CLK, 0);
    gpio_set_direction(CFG_DATA, GPIO_MODE_OUTPUT); gpio_set_level(CFG_DATA, 0);
    gpio_set_direction(CFG_STR,  GPIO_MODE_OUTPUT); gpio_set_level(CFG_STR, 0);
    
    // Configure direct GPIOs for XLE and SPV
    gpio_set_direction(REAL_XLE, GPIO_MODE_OUTPUT); gpio_set_level(REAL_XLE, 0); // Idle LOW
    gpio_set_direction(REAL_SPV, GPIO_MODE_OUTPUT); gpio_set_level(REAL_SPV, 1); // Idle HIGH
    
    // Initialize BORDER_PIN based on BORDER_DRIVE_MODE
#if BORDER_DRIVE_MODE == 0
    gpio_set_direction(BORDER_PIN, GPIO_MODE_OUTPUT); gpio_set_level(BORDER_PIN, 0);
#elif BORDER_DRIVE_MODE == 1
    gpio_set_direction(BORDER_PIN, GPIO_MODE_OUTPUT); gpio_set_level(BORDER_PIN, 1);
#else
    gpio_set_direction(BORDER_PIN, GPIO_MODE_INPUT); // Floating
#endif

    set_shift_reg(true, true, false, false, false, false, false);
    vTaskDelay(pdMS_TO_TICKS(100));

    power_on();

    // Configure buttons GPIO 38 and 39 with internal pull-ups
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << GPIO_NUM_38) | (1ULL << GPIO_NUM_39),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    ESP_LOGI(TAG, "1. Performing Optimized Global Refresh...");
#if ED060KC1_TEST_MODE
    // Test mode runs BEFORE the normal refresh so it starts immediately at
    // boot. Power-cycles the panel rails between stages (full off -> wait ->
    // on) to try to wake a panel latched in sleep, and toggles MODE1 0/1.
    ESP_LOGI(TAG, "=== DIRECT DRIVE TEST MODE ===");
    while (1) {
        power_off();
        vTaskDelay(pdMS_TO_TICKS(500));
        epd_mode1 = 0;
        power_on();
        ESP_LOGI(TAG, "T1: LEFT black / RIGHT white");
        draw_vertical_split();
        drive_framebuffer(20, IMAGE_LINE_DELAY_US, 2);
        vTaskDelay(pdMS_TO_TICKS(3000));

        ESP_LOGI(TAG, "T2: TOP black / BOTTOM white");
        draw_horizontal_split();
        drive_framebuffer(20, IMAGE_LINE_DELAY_US, 2);
        vTaskDelay(pdMS_TO_TICKS(3000));

        ESP_LOGI(TAG, "T3: all black");
        clear_fb(1);
        drive_framebuffer(20, IMAGE_LINE_DELAY_US, 0);
        vTaskDelay(pdMS_TO_TICKS(2500));

        ESP_LOGI(TAG, "T4: all white");
        clear_fb(2);
        drive_framebuffer(20, IMAGE_LINE_DELAY_US, 1);
        vTaskDelay(pdMS_TO_TICKS(2500));
    }
#endif
    // Fast 2-cycle black-white flash to clear the panel (~0.6 s).
    // Each frame: 1072 lines × ~139 µs/line ≈ 149 ms.
    // 4 frames × 149 ms ≈ 0.6 s — replaces the 24 s waveform global_refresh.
    ESP_LOGI(TAG, "Fast B&W flash (2 cycles)...");
    clear_fb(1); drive_framebuffer(1, CLEAN_LINE_DELAY_US, 0);  // black
    clear_fb(2); drive_framebuffer(1, CLEAN_LINE_DELAY_US, 1);  // white
    clear_fb(1); drive_framebuffer(1, CLEAN_LINE_DELAY_US, 0);  // black
    clear_fb(2); drive_framebuffer(1, CLEAN_LINE_DELAY_US, 1);  // white
    memcpy(prev_fb, fb, FB_SIZE);

#if DIAG_DRIVE_CODE_MAP
    // =========================================================================
    // Round 10: round-9 verdict — the screen renders ONLY LINE-0's data,
    // screen-wide ("first-row-only law"): O3 (top-half rows black) = full
    // black, O4 (left-half cols black) = top/bottom split, G2/G3/K2 all black
    // (= line-0 black), G1 (swap) no reaction (panel-SPV saw CKV pulses, so
    // no line ever latched). Root cause hypothesis: on the KC1 the SPV pin
    // also gates the SOURCE driver — data shifts/latches only while SPV is
    // LOW. Round-5 keeps SPV low through line-0 only, so only line-0 loads;
    // the KD1 sequence releases SPV before ANY data, so nothing loads and
    // the output freezes at boot garbage = the zebra (which therefore
    // survives power cycles and clears on the first round-5 drive).
    // Round 10 tests the fix: mode 2 = SPV low during EVERY line's
    // shift+latch, raised right before CKV so the gate chain still advances.
    // O3 (row probe) showing a LEFT/RIGHT split = mechanism confirmed.
    // =========================================================================
    s_ckv_flipped = false;
    s_swap_spv_ckv = false;
    s_spv_mode = 2;      // KC1 fix attempt: SPV low during every line's latch
    s_flush_enable = true;

    ESP_LOGI(TAG, "=== DIAG O: mode-2 sequence (SPV low per-line shift+latch) ===");
    fast_gpio_hi(CKV);

    fill_fb_code(DRIVE_CODE_BLACK);
    ESP_LOGI(TAG, "O1: full BLACK  <- clean black expected");
    drive_framebuffer(30, 300, 2);
    vTaskDelay(pdMS_TO_TICKS(3000));

    fill_fb_code(DRIVE_CODE_WHITE);
    ESP_LOGI(TAG, "O2: full WHITE  <- clean white expected");
    drive_framebuffer(30, 300, 2);
    vTaskDelay(pdMS_TO_TICKS(2500));

    fill_fb_code(DRIVE_CODE_WHITE);
    memset(fb, 0x55, (PHYSICAL_GATE_LINES / 2) * BYTES_PER_GATE_LINE);
    ESP_LOGI(TAG, "O3: TOP-half fb BLACK  <- KEY: expect LEFT/RIGHT split if fix works");
    drive_framebuffer(30, 300, 2);
    vTaskDelay(pdMS_TO_TICKS(3000));

    fill_fb_code(DRIVE_CODE_WHITE);
    for (int g = 0; g < PHYSICAL_GATE_LINES; g++) {
        memset(fb + g * BYTES_PER_GATE_LINE, 0x55, SOURCE_PIXELS / 8);
    }
    ESP_LOGI(TAG, "O4: LEFT-half fb BLACK  <- expect TOP/BOTTOM split (control)");
    drive_framebuffer(30, 300, 2);
    vTaskDelay(pdMS_TO_TICKS(3000));

    power_off();
    ESP_LOGI(TAG, "=== DIAG FINISHED (report O1..O4) ===");
    while(1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#endif
    
    enum State {
        STATE_PROVISIONING,
        STATE_HOMEPAGE,
        STATE_TEST_LAYOUT,
        STATE_FULL_REFRESH_TEST,
        STATE_FAST_REFRESH_TEST,
        STATE_BOOKSHELF,
        STATE_BOOKSHELF_MENU,
        STATE_BOOKSHELF_READER,
        STATE_WHITE_CALIBRATION,
        STATE_READING,
        STATE_READING_SETTINGS,
        STATE_ALBUM
    };

    enum State state = STATE_HOMEPAGE;
    int selected_idx = 0; // 0 for "测试" (Icon 1), 1 for "方块" (Icon 2)
    bool bookshelf_started = false; // shelf session lives across shelf/menu/reader
    
    // Boot splash: the leaf logo, centered on the portrait 768x1024 panel.
    // Selection moves draw icons on top of it
    // until a state is entered/left (which draws the full homepage).
    ESP_LOGI(TAG, "Drawing 'leaf' splash...");
    clear_fb(2); // white background
    int splash_scale = 4;
    int splash_x = (LOGICAL_W - LOGO_WIDTH * splash_scale) / 2;
    int splash_y = (LOGICAL_H - LOGO_HEIGHT * splash_scale) / 2;
    draw_bitmap_2bit_scaled(splash_x, splash_y, LOGO_WIDTH, LOGO_HEIGHT, logo_leaf_bits, 1, splash_scale);
    ui_full_refresh(2);

    // E-ink is bistable: drop the rails once the image is settled so the
    // panel is not left powered indefinitely ("voltage always on").
    // Every subsequent drive calls power_on() internally and re-ramps.
    power_off();

    int btn38_duration = 0;
    int btn39_duration = 0;
    bool btn38_long_triggered = false;
    bool btn39_long_triggered = false;

    while (1) {
        if (state == STATE_HOMEPAGE) {
            vTaskDelay(pdMS_TO_TICKS(10));
            
            // Poll GPIO 38 (Confirm / Switch selection)
            if (gpio_get_level(GPIO_NUM_38) == 0) {
                btn38_duration += 10;
                if (btn38_duration >= 500 && !btn38_long_triggered) {
                    btn38_long_triggered = true;
                    ESP_LOGI(TAG, "Btn 38 Long Press - Confirm Selection");
                    if (selected_idx == 0) {
                        state = STATE_PROVISIONING;
                    } else if (selected_idx == 1) {
                        state = STATE_TEST_LAYOUT;
                    } else if (selected_idx == 2) {
                        state = STATE_WHITE_CALIBRATION;
                    } else if (selected_idx == 3) {
                        state = STATE_READING;
                    } else if (selected_idx == 4) {
                        ESP_LOGI(TAG, "Deep Clean Refresh Triggered.");
                        deep_refresh();
                    } else if (selected_idx == 5) {
                        state = STATE_ALBUM;
                    } else if (selected_idx == 6) {
                        state = STATE_FULL_REFRESH_TEST;
                    } else if (selected_idx == 7) {
                        state = STATE_FAST_REFRESH_TEST;
                    } else if (selected_idx == 8) {
                        state = STATE_BOOKSHELF;
                    }
                }
            } else {
                if (btn38_duration >= 30 && btn38_duration < 500) {
                    ESP_LOGI(TAG, "Btn 38 Short Press - Toggle Selection (Previous)");
                    int old_sel = selected_idx;
                    selected_idx = (selected_idx - 1 + 9) % 9; // Go backwards
                    draw_homepage_selection(old_sel, selected_idx);
                    ui_fast_refresh(2);
                }
                btn38_duration = 0;
                btn38_long_triggered = false;
            }
            
            // Poll GPIO 39 (Global Refresh / Switch selection)
            if (gpio_get_level(GPIO_NUM_39) == 0) {
                btn39_duration += 10;
                if (btn39_duration >= 500 && !btn39_long_triggered) {
                    btn39_long_triggered = true;
                    ESP_LOGI(TAG, "Btn 39 Long Press - Clean Screen Global Refresh");
                    draw_homepage(selected_idx);
                    ui_full_refresh(2);
                }
            } else {
                if (btn39_duration >= 30 && btn39_duration < 500) {
                    ESP_LOGI(TAG, "Btn 39 Short Press - Toggle Selection");
                    int old_sel = selected_idx;
                    selected_idx = (selected_idx + 1) % 9; // Now 9 options
                    draw_homepage_selection(old_sel, selected_idx);
                    ui_fast_refresh(2);
                }
                btn39_duration = 0;
                btn39_long_triggered = false;
            }
        }
        else if (state == STATE_WHITE_CALIBRATION) {
            ESP_LOGI(TAG, "Entering White Calibration State...");
            run_white_calibration();
            
            // Wait for any button press to exit
            while (gpio_get_level(GPIO_NUM_38) == 1 && gpio_get_level(GPIO_NUM_39) == 1) {
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            
            state = STATE_HOMEPAGE;
            draw_homepage(selected_idx);
            ui_full_refresh(2);
            
            // Wait for release
            vTaskDelay(pdMS_TO_TICKS(500));
            btn38_duration = 0;
            btn39_duration = 0;
            btn38_long_triggered = false;
            btn39_long_triggered = false;
        }
        else if (state == STATE_ALBUM) {
            ESP_LOGI(TAG, "Entering Album State...");
            
            // Clear screen to white
            clear_fb(2);
            
            // Draw the generated full-screen image array
            draw_bitmap_2bit(0, 0, LOGICAL_W, LOGICAL_H, my_image_data, 1);
            
            ui_full_refresh(2);
            
            // Wait for any button press to exit back to homepage
            while (gpio_get_level(GPIO_NUM_38) == 1 && gpio_get_level(GPIO_NUM_39) == 1) {
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            
            state = STATE_HOMEPAGE;
            draw_homepage(selected_idx);
            ui_full_refresh(2);
            
            vTaskDelay(pdMS_TO_TICKS(500));
            btn38_duration = 0;
            btn39_duration = 0;
            btn38_long_triggered = false;
            btn39_long_triggered = false;
        }
        else if (state == STATE_PROVISIONING) {
            ESP_LOGI(TAG, "Entering Provisioning State...");
            
            // Start provisioning if not already
            wifi_prov_start();
            
            bool exit_prov = false;
            char last_status[64] = "";
            bool prov_first_draw = true;
            
            while (!exit_prov && state == STATE_PROVISIONING) {
                // Check if user submitted via Web UI
                wifi_prov_check_custom_web();
                
                // Check if status changed
                char current_status[64];
                wifi_prov_get_status_text(current_status, sizeof(current_status));
                
                if (strcmp(current_status, last_status) != 0) {
                    strcpy(last_status, current_status);
                    
                    clear_fb(2);
                    draw_bitmap_2bit(352, 50, 32, 32, glyph_pei_32x32, 1);
                    draw_bitmap_2bit(384, 50, 32, 32, glyph_wang_32x32, 1);
                    
                    // Custom mapping for "未已配网0-9.:IP "
                    int start_x = 384 - (strlen(current_status) * 16);
                    int cursor_x = start_x > 20 ? start_x : 20;
                    
                    int cursor_y = 100;
                    for (int i = 0; current_status[i] != '\0'; ) {
                        const uint8_t *glyph = NULL;
                        int step = 1;
                        if ((unsigned char)current_status[i] == 0xE6 && (unsigned char)current_status[i+1] == 0x9C && (unsigned char)current_status[i+2] == 0xAA) { glyph = glyph_wei_32x32; step = 3; }
                        else if ((unsigned char)current_status[i] == 0xE5 && (unsigned char)current_status[i+1] == 0xB7 && (unsigned char)current_status[i+2] == 0xB2) { glyph = glyph_yi_32x32; step = 3; }
                        else if ((unsigned char)current_status[i] == 0xE9 && (unsigned char)current_status[i+1] == 0x85 && (unsigned char)current_status[i+2] == 0x8D) { glyph = glyph_pei_32x32; step = 3; }
                        else if ((unsigned char)current_status[i] == 0xE7 && (unsigned char)current_status[i+1] == 0xBD && (unsigned char)current_status[i+2] == 0x91) { glyph = glyph_wang_32x32; step = 3; }
                        else if (current_status[i] >= '0' && current_status[i] <= '9') {
                            const uint8_t* nums[] = {glyph_0_32x32, glyph_1_32x32, glyph_2_32x32, glyph_3_32x32, glyph_4_32x32, glyph_5_32x32, glyph_6_32x32, glyph_7_32x32, glyph_8_32x32, glyph_9_32x32};
                            glyph = nums[current_status[i] - '0'];
                        }
                        else if (current_status[i] == '.') glyph = glyph_dot_32x32;
                        else if (current_status[i] == ':') glyph = glyph_colon_32x32;
                        else if (current_status[i] == 'I') glyph = glyph_I_32x32;
                        else if (current_status[i] == 'P') glyph = glyph_P_32x32;
                        else if (current_status[i] == ' ') glyph = glyph_space_32x32;
                        
                        if (glyph) {
                            if (cursor_x + 32 > 748) {
                                cursor_x = 20;
                                cursor_y += 40; // Wrap to next line
                            }
                            draw_bitmap_2bit(cursor_x, cursor_y, 32, 32, glyph, 1);
                            
                            // Adjust spacing for narrower characters
                            if (current_status[i] == ' ' || current_status[i] == '.') {
                                cursor_x += 16;
                            } else if (current_status[i] == ':' || current_status[i] == 'I') {
                                cursor_x += 24;
                            } else {
                                cursor_x += 32;
                            }
                        }
                        i += step;
                    }
                    
                    char qr_url[200];
                    wifi_prov_get_qr_payload(qr_url, sizeof(qr_url));
                    if (qr_url[0] != '\0') {
                        // We do a hacky local display func since qrcode config expects a function ptr
                        static char qr_data[200];
                        strcpy(qr_data, qr_url);
                        
                        esp_qrcode_config_t cfg = ESP_QRCODE_CONFIG_DEFAULT();
                        cfg.display_func = draw_eink_qrcode;
                        esp_qrcode_generate(&cfg, qr_data);
                    }
                    
                    if (prov_first_draw) {
                        prov_first_draw = false;
                        ui_full_refresh(2); // page entry: full flash
                    } else {
                        ui_fast_refresh(2); // in-state status update: keep snappy
                    }
                }
                
                vTaskDelay(pdMS_TO_TICKS(50));
                
                // Exit on any button press
                if (gpio_get_level(GPIO_NUM_38) == 0 || gpio_get_level(GPIO_NUM_39) == 0) {
                    exit_prov = true;
                    while (gpio_get_level(GPIO_NUM_38) == 0 || gpio_get_level(GPIO_NUM_39) == 0) {
                        vTaskDelay(10);
                    }
                }
            }
            
            state = STATE_HOMEPAGE;
            draw_homepage(selected_idx);
            ui_full_refresh(2);
            
            btn38_duration = 0;
            btn39_duration = 0;
            btn38_long_triggered = false;
            btn39_long_triggered = false;
        }
        else if (state == STATE_READING) {
            ESP_LOGI(TAG, "Entering Reading State...");
            draw_reading_page(current_page);
            ui_full_refresh(2);
            
            vTaskDelay(pdMS_TO_TICKS(500));
            int btn38_len = 0;
            int btn39_len = 0;
            bool exit_reading = false;
            
            while (!exit_reading && state == STATE_READING) {
                vTaskDelay(pdMS_TO_TICKS(10));
                
                // GPIO 38: Prev Page or Exit
                if (gpio_get_level(GPIO_NUM_38) == 0) {
                    btn38_len += 10;
                    if (btn38_len >= 800) {
                        // Long press 38: Exit to Homepage
                        exit_reading = true;
                        while (gpio_get_level(GPIO_NUM_38) == 0) vTaskDelay(10);
                        break;
                    }
                } else {
                    if (btn38_len >= 50 && btn38_len < 800) {
                        // Short press 38: Prev page
                        if (current_page > 0) {
                            current_page--;
                            // Snappy fast refresh with anti-ghosting flash (approx 190ms total)
                            fast_page_turn(current_page);
                        }
                    }
                    btn38_len = 0;
                }
                
                // GPIO 39: Next Page or Enter Settings
                if (gpio_get_level(GPIO_NUM_39) == 0) {
                    btn39_len += 10;
                    if (btn39_len >= 800) {
                        // Long press 39: Enter Settings
                        state = STATE_READING_SETTINGS;
                        while (gpio_get_level(GPIO_NUM_39) == 0) vTaskDelay(10);
                        break;
                    }
                } else {
                    if (btn39_len >= 50 && btn39_len < 800) {
                        // Short press 39: Next page
                        if (current_page < NOVEL_PAGES_PER_COMBO - 1) {
                            current_page++;
                            // Snappy fast refresh with anti-ghosting flash (approx 190ms total)
                            fast_page_turn(current_page);
                        }
                    }
                    btn39_len = 0;
                }
            }
            
            if (state == STATE_READING) {
                // We exited back to homepage
                state = STATE_HOMEPAGE;
                draw_homepage(selected_idx);
                ui_full_refresh(2);
                
                vTaskDelay(pdMS_TO_TICKS(500));
                btn38_duration = 0;
                btn39_duration = 0;
                btn38_long_triggered = false;
                btn39_long_triggered = false;
            }
        }
        else if (state == STATE_READING_SETTINGS) {
            ESP_LOGI(TAG, "Entering Reading Settings...");
            int selected_row = 0; // 0=Size, 1=Style, 2=Color
            
            // Backup settings to restore if cancelled
            int backup_size = settings_font_size;
            int backup_style = settings_font_style;
            int backup_color = settings_font_color;
            
            draw_settings_menu(selected_row);
            ui_full_refresh(2);
            
            vTaskDelay(pdMS_TO_TICKS(500));
            int btn38_len = 0;
            int btn39_len = 0;
            bool exit_settings = false;
            
            while (!exit_settings) {
                vTaskDelay(pdMS_TO_TICKS(10));
                
                // GPIO 38: Next row or Save
                if (gpio_get_level(GPIO_NUM_38) == 0) {
                    btn38_len += 10;
                    if (btn38_len >= 800) {
                        // Long press 38: Save and Exit
                        state = STATE_READING;
                        while (gpio_get_level(GPIO_NUM_38) == 0) vTaskDelay(10);
                        break;
                    }
                } else {
                    if (btn38_len >= 50 && btn38_len < 800) {
                        // Short press 38: Next row
                        selected_row = (selected_row + 1) % 3;
                        draw_reading_page(current_page); // redraw background
                        draw_settings_menu(selected_row);
                        ui_fast_refresh(2);
                    }
                    btn38_len = 0;
                }
                
                // GPIO 39: Toggle option or Cancel
                if (gpio_get_level(GPIO_NUM_39) == 0) {
                    btn39_len += 10;
                    if (btn39_len >= 800) {
                        // Long press 39: Cancel and Exit
                        settings_font_size = backup_size;
                        settings_font_style = backup_style;
                        settings_font_color = backup_color;
                        state = STATE_READING;
                        while (gpio_get_level(GPIO_NUM_39) == 0) vTaskDelay(10);
                        break;
                    }
                } else {
                    if (btn39_len >= 50 && btn39_len < 800) {
                        // Short press 39: Toggle option
                        if (selected_row == 0) settings_font_size = (settings_font_size + 1) % 3;
                        else if (selected_row == 1) settings_font_style = (settings_font_style + 1) % 2;
                        else if (selected_row == 2) settings_font_color = (settings_font_color + 1) % 2;
                        
                        draw_reading_page(current_page); // redraw background
                        draw_settings_menu(selected_row);
                        ui_fast_refresh(2);
                    }
                    btn39_len = 0;
                }
            }
            
            // Exiting settings
            draw_reading_page(current_page);
            ui_full_refresh(2);
            
            vTaskDelay(pdMS_TO_TICKS(500));
            btn38_duration = 0;
            btn39_duration = 0;
            btn38_long_triggered = false;
            btn39_long_triggered = false;
        }
        else if (state == STATE_TEST_LAYOUT) {
            ESP_LOGI(TAG, "Entering 4 Layouts Test State...");
            draw_four_layouts();
            ui_full_refresh(2);
            
            // Wait for buttons release first, then scan inputs
            vTaskDelay(pdMS_TO_TICKS(500));
            int btn39_len = 0;
            bool should_exit = false;
            while (!should_exit) {
                vTaskDelay(pdMS_TO_TICKS(10));
                
                // Read GPIO 38: any press exits
                if (gpio_get_level(GPIO_NUM_38) == 0) {
                    should_exit = true;
                    break;
                }
                
                // Read GPIO 39
                if (gpio_get_level(GPIO_NUM_39) == 0) {
                    btn39_len += 10;
                    if (btn39_len >= 800) {
                        // Long press GPIO 39 - Global Refresh and stay in layout
                        ESP_LOGI(TAG, "Test Layout: GPIO 39 Long Press - Clean Screen");
                        draw_four_layouts();
                        ui_full_refresh(2);
                        
                        // Wait for release
                        while (gpio_get_level(GPIO_NUM_39) == 0) {
                            vTaskDelay(pdMS_TO_TICKS(20));
                        }
                        btn39_len = 0;
                    }
                } else {
                    if (btn39_len >= 50 && btn39_len < 800) {
                        // Short press GPIO 39 - Exit
                        should_exit = true;
                        break;
                    }
                    btn39_len = 0;
                }
            }
            
            ESP_LOGI(TAG, "Exiting Test Layout, returning to Homepage...");
            state = STATE_HOMEPAGE;
            draw_homepage(selected_idx);
            ui_full_refresh(2);
            
            // Wait for release
            vTaskDelay(pdMS_TO_TICKS(500));
            btn38_duration = 0;
            btn39_duration = 0;
            btn38_long_triggered = false;
            btn39_long_triggered = false;
        }
        else if (state == STATE_FULL_REFRESH_TEST) {
            ESP_LOGI(TAG, "Entering Full-Refresh Test (flash)...");

            // Wait until the selecting button is fully released
            while (gpio_get_level(GPIO_NUM_38) == 0 || gpio_get_level(GPIO_NUM_39) == 0) {
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            vTaskDelay(pdMS_TO_TICKS(300));

            // Test 1: full refresh (black flash -> white flash -> same page)
            full_refresh_page(0);

            ESP_LOGI(TAG, "Full-refresh test done, press any button to exit...");
            while (gpio_get_level(GPIO_NUM_38) == 1 && gpio_get_level(GPIO_NUM_39) == 1) {
                vTaskDelay(pdMS_TO_TICKS(50));
            }

            state = STATE_HOMEPAGE;
            draw_homepage(selected_idx);
            ui_full_refresh(2);

            vTaskDelay(pdMS_TO_TICKS(500));
            btn38_duration = 0;
            btn39_duration = 0;
            btn38_long_triggered = false;
            btn39_long_triggered = false;
        }
        else if (state == STATE_FAST_REFRESH_TEST) {
            ESP_LOGI(TAG, "Entering Fast-Refresh Test (no flash)...");

            while (gpio_get_level(GPIO_NUM_38) == 0 || gpio_get_level(GPIO_NUM_39) == 0) {
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            vTaskDelay(pdMS_TO_TICKS(300));

            // Test 2: fast refresh (exact same path as the reading page turn)
            fast_page_turn(0);

            ESP_LOGI(TAG, "Fast-refresh test done, press any button to exit...");
            while (gpio_get_level(GPIO_NUM_38) == 1 && gpio_get_level(GPIO_NUM_39) == 1) {
                vTaskDelay(pdMS_TO_TICKS(50));
            }

            state = STATE_HOMEPAGE;
            draw_homepage(selected_idx);
            ui_full_refresh(2);

            vTaskDelay(pdMS_TO_TICKS(500));
            btn38_duration = 0;
            btn39_duration = 0;
            btn38_long_triggered = false;
            btn39_long_triggered = false;
        }
        else if (state == STATE_BOOKSHELF) {
            ESP_LOGI(TAG, "Entering Bookshelf...");
            if (!bookshelf_started) {
                bookshelf_started = true;
                bookshelf_enter();
            }
            bookshelf_draw_shelf();
            ui_full_refresh(2);

            while (gpio_get_level(GPIO_NUM_38) == 0 || gpio_get_level(GPIO_NUM_39) == 0) {
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            vTaskDelay(pdMS_TO_TICKS(300));

            int bs38_len = 0, bs39_len = 0;
            bool bs38_long = false, bs39_long = false;
            while (state == STATE_BOOKSHELF) {
                vTaskDelay(pdMS_TO_TICKS(10));

                // 上键(38)：短按上一本，长按呼出菜单
                if (gpio_get_level(GPIO_NUM_38) == 0) {
                    bs38_len += 10;
                    if (bs38_len >= 800 && !bs38_long) {
                        bs38_long = true;
                        ESP_LOGI(TAG, "Bookshelf: long up -> menu");
                        state = STATE_BOOKSHELF_MENU;
                        while (gpio_get_level(GPIO_NUM_38) == 0) vTaskDelay(pdMS_TO_TICKS(10));
                        break;
                    }
                } else {
                    if (bs38_len >= 30 && bs38_len < 800) {
                        bookshelf_move(-1);
                        bookshelf_draw_shelf();
                        ui_full_refresh(2);
                    }
                    bs38_len = 0;
                    bs38_long = false;
                }

                // 下键(39)：短按下一本，长按打开
                if (gpio_get_level(GPIO_NUM_39) == 0) {
                    bs39_len += 10;
                    if (bs39_len >= 800 && !bs39_long) {
                        bs39_long = true;
                        ESP_LOGI(TAG, "Bookshelf: long down -> open book");
                        state = STATE_BOOKSHELF_READER;
                        while (gpio_get_level(GPIO_NUM_39) == 0) vTaskDelay(pdMS_TO_TICKS(10));
                        break;
                    }
                } else {
                    if (bs39_len >= 30 && bs39_len < 800) {
                        bookshelf_move(1);
                        bookshelf_draw_shelf();
                        ui_full_refresh(2);
                    }
                    bs39_len = 0;
                    bs39_long = false;
                }
            }
        }
        else if (state == STATE_BOOKSHELF_MENU) {
            ESP_LOGI(TAG, "Bookshelf Menu...");
            bookshelf_open_menu();
            bookshelf_draw_menu();
            ui_full_refresh(2);

            while (gpio_get_level(GPIO_NUM_38) == 0 || gpio_get_level(GPIO_NUM_39) == 0) {
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            vTaskDelay(pdMS_TO_TICKS(300));

            int m38_len = 0, m39_len = 0;
            bool m38_long = false, m39_long = false;
            while (state == STATE_BOOKSHELF_MENU) {
                vTaskDelay(pdMS_TO_TICKS(10));

                if (gpio_get_level(GPIO_NUM_38) == 0) {
                    m38_len += 10;
                    if (m38_len >= 800 && !m38_long) {
                        m38_long = true;
                        ESP_LOGI(TAG, "Bookshelf menu: long up -> close");
                        state = STATE_BOOKSHELF;
                        while (gpio_get_level(GPIO_NUM_38) == 0) vTaskDelay(pdMS_TO_TICKS(10));
                        break;
                    }
                } else {
                    if (m38_len >= 30 && m38_len < 800) {
                        bookshelf_menu_move(-1);
                        bookshelf_draw_menu();
                        ui_full_refresh(2);
                    }
                    m38_len = 0;
                    m38_long = false;
                }

                if (gpio_get_level(GPIO_NUM_39) == 0) {
                    m39_len += 10;
                    if (m39_len >= 800 && !m39_long) {
                        m39_long = true;
                        ESP_LOGI(TAG, "Bookshelf menu: long down -> confirm");
                        if (bookshelf_menu_confirm()) {
                            state = STATE_HOMEPAGE;
                        } else {
                            state = STATE_BOOKSHELF;
                        }
                        while (gpio_get_level(GPIO_NUM_39) == 0) vTaskDelay(pdMS_TO_TICKS(10));
                        break;
                    }
                } else {
                    if (m39_len >= 30 && m39_len < 800) {
                        bookshelf_menu_move(1);
                        bookshelf_draw_menu();
                        ui_full_refresh(2);
                    }
                    m39_len = 0;
                    m39_long = false;
                }
            }

            if (state == STATE_HOMEPAGE) {
                bookshelf_started = false;
                draw_homepage(selected_idx);
                ui_full_refresh(2);
                vTaskDelay(pdMS_TO_TICKS(500));
                btn38_duration = 0;
                btn39_duration = 0;
                btn38_long_triggered = false;
                btn39_long_triggered = false;
            }
        }
        else if (state == STATE_BOOKSHELF_READER) {
            ESP_LOGI(TAG, "Bookshelf Reader...");
            bookshelf_open_book();
            bookshelf_draw_reader();
            ui_full_refresh(2);

            while (gpio_get_level(GPIO_NUM_38) == 0 || gpio_get_level(GPIO_NUM_39) == 0) {
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            vTaskDelay(pdMS_TO_TICKS(300));

            int r38_len = 0;
            bool r38_long = false;
            while (state == STATE_BOOKSHELF_READER) {
                vTaskDelay(pdMS_TO_TICKS(10));
                if (gpio_get_level(GPIO_NUM_38) == 0) {
                    r38_len += 10;
                    if (r38_len >= 800 && !r38_long) {
                        r38_long = true;
                        ESP_LOGI(TAG, "Bookshelf reader: long up -> back to shelf");
                        state = STATE_BOOKSHELF;
                        while (gpio_get_level(GPIO_NUM_38) == 0) vTaskDelay(pdMS_TO_TICKS(10));
                        break;
                    }
                } else {
                    r38_len = 0;
                    r38_long = false;
                }
            }
        }
    }
}
