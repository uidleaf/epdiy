#include "ed043wc3_board.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "epdiy.h"
#include "hal/gpio_hal.h"
#include "esp_rom_gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "output_lcd/lcd_driver.h"
#include "hal/gpio_ll.h"
#include "hal/lcd_ll.h"
#include "soc/lcd_cam_struct.h"

// ===========================================================================
// ESP32-S3 Pin Mapping (verified against PCB netlist)
// ===========================================================================
#define CFG_CLK     GPIO_NUM_16  // U1.9  → U5.3  (CLK)
#define CFG_DATA    GPIO_NUM_15  // U1.8  → U5.2  (DATA)
#define CFG_STR     GPIO_NUM_17  // U1.10 -> U5.1  (STR)
#define BORDER_PIN  GPIO_NUM_18  // BORDER pin
#define REAL_XLE    GPIO_NUM_48  // Direct hardware connection for XLE
#define REAL_SPV    GPIO_NUM_45  // Direct hardware connection for SPV

// ===========================================================================
// 74HC4094 / CD4094 Output Mapping (from PCB netlist U5 connections)
// ===========================================================================
// U5.4  (Q1) → XLE         FPC1.6
// U5.5  (Q2) → SMPS_CTRL   R23.2
// U5.6  (Q3) → POS_CTRL    R9.2
// U5.7  (Q4) → NEG_CTRL    R8.2
// U5.11 (Q5) → XOE         FPC1.7
// U5.12 (Q6) → MODE1       FPC1.28 (Acts as SLEEP pin on this screen)
// U5.13 (Q7) → NC
// U5.14 (Q8) → SPV         FPC1.32
//
// Push order for 8 bits: 1st bit → Q8, 8th bit → Q1
// ===========================================================================

// State tracking — matches V5 board exactly:
// current_ep_oe: direct value from framework (NOT inverted)
//   ep_output_enable=true  → current_ep_oe=true  → source outputs ON
//   ep_output_enable=false → current_ep_oe=false  → source outputs OFF
static bool current_ep_oe   = false;  // matches V5: false = disabled at start
static bool current_ep_mode = false;  // matches V5
static bool current_ep_stv  = true;   // SPV idle state
static volatile bool is_rendering = false;

static struct {
    bool smps_ctrl;
    bool pos_ctrl;
    bool neg_ctrl;
} config_reg = {false, false, false};

// ===========================================================================
// LCD bus configuration
// ===========================================================================
static lcd_bus_config_t lcd_config = {
    .clock       = GPIO_NUM_12, // XCL  → FPC1.5
    .ckv         = GPIO_NUM_14, // CKV  → FPC1.33
    .leh         = REAL_XLE,    // Direct hardware connection
    .start_pulse = GPIO_NUM_13, // XSTL → FPC1.11
    .stv         = REAL_SPV,    // Direct hardware connection
    .data[0]     = GPIO_NUM_4,
    .data[1]     = GPIO_NUM_5,
    .data[2]     = GPIO_NUM_6,
    .data[3]     = GPIO_NUM_7,
    .data[4]     = GPIO_NUM_8,
    .data[5]     = GPIO_NUM_9,
    .data[6]     = GPIO_NUM_10,
    .data[7]     = GPIO_NUM_11,
    .data[8]     = -1, .data[9]  = -1, .data[10] = -1, .data[11] = -1,
    .data[12]    = -1, .data[13] = -1, .data[14] = -1, .data[15] = -1,
};

// ===========================================================================
// Fast GPIO + shift register helpers
// ===========================================================================
static inline void IRAM_ATTR fast_gpio_hi(int pin) {
    gpio_ll_set_level(&GPIO, pin, 1);
}
static inline void IRAM_ATTR fast_gpio_lo(int pin) {
    gpio_ll_set_level(&GPIO, pin, 0);
}

// IMPORTANT: V5 board does NOT use shift_reg_delay().
// The 74HC4094 at 3.3V with short PCB traces works fine
// with just the GPIO register write latency (~20-40ns).
// Adding delays made the ISR too slow and caused underruns.
static inline void IRAM_ATTR push_cfg_bit(bool bit) {
    fast_gpio_lo(CFG_CLK);
    if (bit) fast_gpio_hi(CFG_DATA);
    else     fast_gpio_lo(CFG_DATA);
    fast_gpio_hi(CFG_CLK);
}

// Push 8 bits and strobe — correct order for our PCB wiring
static inline void IRAM_ATTR push_all_and_strobe(
    bool spv, bool mode1, bool xoe,
    bool neg, bool pos, bool smps, bool xle)
{
    fast_gpio_lo(CFG_STR);

    // 1st bit → Q8 (pin 14) = SPV
    push_cfg_bit(spv);
    
    // 2nd bit → Q7 (pin 13) = NC
    push_cfg_bit(false);
    
    // 3rd bit → Q6 (pin 12) = MODE1 (Acts as SLEEP, must be HIGH to wake up source driver!)
    // We push mode1 which is true during rendering.
    push_cfg_bit(mode1);
    
    // 4th bit → Q5 (pin 11) = XOE
    // XOE is active HIGH on this board.
    push_cfg_bit(xoe);
    
    // 5th bit → Q4 (pin 7) = NEG_CTRL
    push_cfg_bit(neg);
    
    // 6th bit → Q3 (pin 6) = POS_CTRL
    push_cfg_bit(pos);
    
    // 7th bit → Q2 (pin 5) = SMPS_CTRL
    push_cfg_bit(smps);
    
    // 8th bit → Q1 (pin 4) = XLE
    push_cfg_bit(xle);

    fast_gpio_hi(CFG_STR);
    fast_gpio_lo(CFG_STR);
}

// ===========================================================================
// set_ctrl – matches V5 epd_board_set_ctrl logic
// ===========================================================================
// CRITICAL: V5 stores ep_output_enable DIRECTLY (not inverted).
// The V5 board's shift register has Q8=ep_oe, and the PCB inverts.
// Our PCB: QP7=XOE (active LOW). So we pass current_ep_oe directly
// to the XOE position — when ep_output_enable=false, XOE=0=enabled? No...
//
// Actually looking at V5 line 187:
//   if (mask->ep_output_enable) current_ep_oe = state->ep_output_enable;
// And V5 poweron line 219:
//   state->ep_output_enable = false;  // "Active LOW Output Enable"
// This means in V5: current_ep_oe=false → Q8 pin goes LOW → XOE=LOW → enabled
//
// Our board: XOE is on QP7, active LOW. We want:
//   ep_output_enable=false during startup → XOE pin HIGH → disabled
//   ep_output_enable=true  after startup  → XOE pin LOW  → enabled
// Wait, V5 says ep_output_enable=false means "active low output enable"
// meaning they set it false to ENABLE outputs (because XOE is active low).
//
// Let me just match V5 exactly: store directly, push directly.
// ===========================================================================
static void IRAM_ATTR ed043wc3_set_ctrl(
    epd_ctrl_state_t* state, const epd_ctrl_state_t* const mask)
{
    // Match V5 exactly — store directly, no inversion
    if (mask->ep_output_enable) current_ep_oe   = state->ep_output_enable;
    if (mask->ep_mode)          current_ep_mode = state->ep_mode;

    if (mask->ep_output_enable || mask->ep_mode ||
        mask->ep_stv || mask->ep_latch_enable) {

        push_all_and_strobe(
            state->ep_stv,              // SPV
            current_ep_mode,            // MODE1
            current_ep_oe,              // XOE (direct, like V5)
            config_reg.neg_ctrl,
            config_reg.pos_ctrl,
            config_reg.smps_ctrl,
            state->ep_latch_enable      // XLE
        );
    }
}

// Interrupt service routines removed; XLE and SPV are now driven directly in hardware.

// ===========================================================================
// Board initialization
// ===========================================================================
static void ed043wc3_init(uint32_t epd_row_width, const EpdInitConfig* init_config) {
    (void)init_config;

    gpio_set_direction(CFG_DATA, GPIO_MODE_OUTPUT);
    gpio_set_direction(CFG_CLK,  GPIO_MODE_OUTPUT);
    gpio_set_direction(CFG_STR,  GPIO_MODE_OUTPUT);
    fast_gpio_lo(CFG_STR);

    gpio_set_direction(BORDER_PIN, GPIO_MODE_OUTPUT);
    fast_gpio_lo(BORDER_PIN);

    config_reg.smps_ctrl = false;
    config_reg.pos_ctrl  = false;
    config_reg.neg_ctrl  = false;

    const EpdDisplay_t* display = epd_get_display();
    LcdEpdConfig_t config = {
        .pixel_clock = display->bus_speed * 1000 * 1000,
        .ckv_high_time = 60,
        .line_front_porch = 4,   // Fast hardware timing front porch
        .le_high_time = 4,       // Fast hardware latch enable high time
        .bus_width = display->bus_width,
        .bus = lcd_config,
    };
    // CRITICAL: We found that CKV must idle HIGH and pulse LOW on this board.
    // The ESP32 LCD peripheral doesn't control CKV directly in epdiy (RMT does),
    // but we can set flags for other signals if needed.
    epd_lcd_init(&config, display->width, display->height);

    ESP_LOGI("ed043wc3", "Init OK (Hardware Timing): %dx%d @ %d MHz",
             display->width, display->height, display->bus_speed);
}

// ===========================================================================
// Power-on — matches V5 exactly
// ===========================================================================
static void ed043wc3_poweron(epd_ctrl_state_t* state) {
    is_rendering = false;

    epd_ctrl_state_t mask = {
        .ep_stv            = true,
        .ep_latch_enable   = true,
        .ep_output_enable  = true,
        .ep_mode           = true,
    };

    state->ep_stv            = true;
    state->ep_latch_enable   = true;   // V5 sets this true
    state->ep_output_enable  = false;  // XOE active HIGH: keep source outputs disabled while rails start.
    state->ep_mode           = true;

    // Enable main switch AND Negative voltage FIRST
    config_reg.smps_ctrl = true;
    config_reg.neg_ctrl = true;
    config_reg.pos_ctrl = false;
    ed043wc3_set_ctrl(state, &mask);
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Enable positive voltage NEXT
    config_reg.pos_ctrl = true;
    ed043wc3_set_ctrl(state, &mask);
    vTaskDelay(pdMS_TO_TICKS(100));

    state->ep_output_enable = true;
    ed043wc3_set_ctrl(state, &mask);
    vTaskDelay(pdMS_TO_TICKS(10));

    // CRITICAL: Force is_rendering=true like V5 does
    is_rendering = true;

    ESP_LOGI("ed043wc3", "Power-on: SMPS=%d POS=%d NEG=%d ep_oe=%d",
             config_reg.smps_ctrl, config_reg.pos_ctrl,
             config_reg.neg_ctrl, current_ep_oe);
}

// ===========================================================================
// Power-off — matches V5 exactly
// ===========================================================================
static void ed043wc3_poweroff(epd_ctrl_state_t* state) {
    is_rendering = false;

    epd_ctrl_state_t mask = {
        .ep_stv            = true,
        .ep_latch_enable   = true,
        .ep_output_enable  = true,
        .ep_mode           = true,
    };

    // Disable positive voltage FIRST
    config_reg.pos_ctrl = false;
    ed043wc3_set_ctrl(state, &mask);
    vTaskDelay(pdMS_TO_TICKS(10));
    
    // Disable negative voltage AND SMPS LAST
    config_reg.neg_ctrl = false;
    config_reg.smps_ctrl = false;
    ed043wc3_set_ctrl(state, &mask);
    vTaskDelay(pdMS_TO_TICKS(100));

    state->ep_stv            = false;
    state->ep_output_enable  = false;
    state->ep_mode           = false;

    ed043wc3_set_ctrl(state, &mask);

    ESP_LOGI("ed043wc3", "Power-off complete");
}

// ===========================================================================
// Board definition structure
// ===========================================================================
const EpdBoardDefinition ed043wc3_board = {
    .init     = ed043wc3_init,
    .poweron  = ed043wc3_poweron,
    .poweroff = ed043wc3_poweroff,
    .set_ctrl = ed043wc3_set_ctrl,
};
