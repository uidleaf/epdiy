#include "epd_board.h"
#include "epdiy.h"
#include <sdkconfig.h>
#include "epd_board_common.h"
#include "driver/gpio.h"
#include "hal/gpio_ll.h"
#include "driver/rtc_io.h"
#include "../output_lcd/lcd_driver.h"
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define D0 GPIO_NUM_4
#define D1 GPIO_NUM_5
#define D2 GPIO_NUM_6
#define D3 GPIO_NUM_7
#define D4 GPIO_NUM_8
#define D5 GPIO_NUM_9
#define D6 GPIO_NUM_10
#define D7 GPIO_NUM_11

#define CKH GPIO_NUM_12
#define STH GPIO_NUM_13
#define CKV GPIO_NUM_14

#define CFG_DATA GPIO_NUM_15
#define CFG_CLK GPIO_NUM_16
#define CFG_STR GPIO_NUM_17

// =========================================================================
// SOFTWARE WORKAROUND FOR ESP32-S3 HARDWARE LCD_CAM LIMITATION
// =========================================================================
// ESP32-S3 uses the LCD_CAM hardware which REQUIRES dedicated pins for 
// LEH (Latch Enable) and STV (Start Vertical) to automatically toggle them.
// Since the ED043WC3 board hides XLE and SPV behind a 74HC4094 shift register,
// the LCD hardware cannot toggle them.
// 
// WORKAROUND: We map the hardware LEH and STV to internal dummy GPIOs.
// We then attach interrupts to these dummy pins. When the LCD hardware
// toggles the dummy pins, the interrupts fire, and we quickly bit-bang
// the SPI shift register to toggle the real XLE and SPV signals.
#define DUMMY_LEH GPIO_NUM_1
#define DUMMY_STV GPIO_NUM_2

typedef struct {
    bool smps_ctrl : 1;
    bool pos_ctrl : 1;
    bool neg_ctrl : 1;
} epd_config_register_t;

static epd_config_register_t config_reg;
static volatile int line_counter = 0;
static volatile bool is_rendering = false;
static bool current_ep_oe = false;
static bool current_ep_mode = false;

static lcd_bus_config_t lcd_config = {
    .clock = CKH,
    .ckv = CKV,
    .leh = DUMMY_LEH,
    .start_pulse = STH,
    .stv = DUMMY_STV,
    .data[0] = D0,
    .data[1] = D1,
    .data[2] = D2,
    .data[3] = D3,
    .data[4] = D4,
    .data[5] = D5,
    .data[6] = D6,
    .data[7] = D7,
    .data[8] = -1,
    .data[9] = -1,
    .data[10] = -1,
    .data[11] = -1,
    .data[12] = -1,
    .data[13] = -1,
    .data[14] = -1,
    .data[15] = -1,
};

static inline void IRAM_ATTR fast_gpio_hi(int pin) {
    gpio_ll_set_level(&GPIO, pin, 1);
}

static inline void IRAM_ATTR fast_gpio_lo(int pin) {
    gpio_ll_set_level(&GPIO, pin, 0);
}

static inline void IRAM_ATTR push_cfg_bit(bool bit) {
    fast_gpio_lo(CFG_CLK);
    if (bit) fast_gpio_hi(CFG_DATA);
    else fast_gpio_lo(CFG_DATA);
    fast_gpio_hi(CFG_CLK);
}

static void IRAM_ATTR stv_isr(void *arg) {
    int stv_level = gpio_ll_get_level(&GPIO, DUMMY_STV);
    
    fast_gpio_lo(CFG_STR);
    push_cfg_bit(current_ep_oe);       // Q8
    push_cfg_bit(current_ep_mode);     // Q7
    push_cfg_bit(false);               // Q6
    push_cfg_bit(stv_level);           // Q5 (SPV matches STV)
    push_cfg_bit(config_reg.neg_ctrl); // Q4
    push_cfg_bit(config_reg.pos_ctrl); // Q3
    push_cfg_bit(config_reg.smps_ctrl);// Q2
    push_cfg_bit(false);               // Q1 (XLE = 0)
    fast_gpio_hi(CFG_STR);
    fast_gpio_lo(CFG_STR);

    if (stv_level == 1) {
        line_counter = 0;
        is_rendering = true; 
    }
}

static void IRAM_ATTR leh_isr(void *arg) {
    if (!is_rendering) return;

    line_counter++;

    // Pulse XLE high then low via shift register
    // SPV must stay 1 (idle) during frame rendering
    fast_gpio_lo(CFG_STR);
    push_cfg_bit(current_ep_oe);       // Q8
    push_cfg_bit(current_ep_mode);     // Q7
    push_cfg_bit(false);               // Q6
    push_cfg_bit(true);                // Q5 (SPV = 1)
    push_cfg_bit(config_reg.neg_ctrl); // Q4
    push_cfg_bit(config_reg.pos_ctrl); // Q3
    push_cfg_bit(config_reg.smps_ctrl);// Q2
    push_cfg_bit(true);                // Q1 (XLE = 1)
    fast_gpio_hi(CFG_STR);
    fast_gpio_lo(CFG_STR);

    // XLE = 0
    fast_gpio_lo(CFG_STR);
    push_cfg_bit(current_ep_oe);
    push_cfg_bit(current_ep_mode);
    push_cfg_bit(false);
    push_cfg_bit(true);                // Q5 (SPV = 1)
    push_cfg_bit(config_reg.neg_ctrl);
    push_cfg_bit(config_reg.pos_ctrl);
    push_cfg_bit(config_reg.smps_ctrl);
    push_cfg_bit(false);               // Q1 (XLE = 0)
    fast_gpio_hi(CFG_STR);
    fast_gpio_lo(CFG_STR);
}

static void epd_board_init(uint32_t epd_row_width, const EpdInitConfig* init_config) {
    (void)init_config;

    gpio_set_direction(CFG_DATA, GPIO_MODE_OUTPUT);
    gpio_set_direction(CFG_CLK, GPIO_MODE_OUTPUT);
    gpio_set_direction(CFG_STR, GPIO_MODE_OUTPUT);
    fast_gpio_lo(CFG_STR);

    config_reg.smps_ctrl = false;
    config_reg.pos_ctrl = false;
    config_reg.neg_ctrl = false;

    // Use LCD peripheral!
    const EpdDisplay_t* display = epd_get_display();
    LcdEpdConfig_t config = {
        .pixel_clock = display->bus_speed * 1000 * 1000,
        .ckv_high_time = 60,
        .line_front_porch = 200, // Very important: give our software ISR time to bit-bang
        .le_high_time = 200,     // Ensure LE pulse is long enough to cover ISR latency
        .bus_width = display->bus_width,
        .bus = lcd_config,
    };
    epd_lcd_init(&config, display->width, display->height);

    // Setup dummy pins for interrupt interception
    // Enable input path so output level changes trigger interrupts
    PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[DUMMY_LEH]);
    PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[DUMMY_STV]);

    gpio_install_isr_service(0);
    gpio_set_intr_type(DUMMY_LEH, GPIO_INTR_POSEDGE);
    gpio_set_intr_type(DUMMY_STV, GPIO_INTR_ANYEDGE);
    gpio_isr_handler_add(DUMMY_LEH, leh_isr, NULL);
    gpio_isr_handler_add(DUMMY_STV, stv_isr, NULL);
}

static void epd_board_set_ctrl(epd_ctrl_state_t* state, const epd_ctrl_state_t* const mask) {
    if (mask->ep_output_enable) current_ep_oe = state->ep_output_enable;
    if (mask->ep_mode) current_ep_mode = state->ep_mode;

    if (mask->ep_output_enable || mask->ep_mode || mask->ep_stv || mask->ep_latch_enable) {
        fast_gpio_lo(CFG_STR);

        push_cfg_bit(current_ep_oe);
        push_cfg_bit(current_ep_mode);
        push_cfg_bit(false);
        push_cfg_bit(state->ep_stv);

        push_cfg_bit(config_reg.neg_ctrl);
        push_cfg_bit(config_reg.pos_ctrl);
        push_cfg_bit(config_reg.smps_ctrl);
        push_cfg_bit(state->ep_latch_enable);

        fast_gpio_hi(CFG_STR);
        fast_gpio_lo(CFG_STR);
    }
}

static void epd_board_poweron(epd_ctrl_state_t* state) {
    is_rendering = false; // Disable ISR bit-banging during power sequence

    epd_ctrl_state_t mask = {
        .ep_stv = true,
        .ep_latch_enable = true,
        .ep_output_enable = true,
        .ep_mode = true,
    };
    state->ep_stv = true;
    state->ep_latch_enable = true;
    state->ep_output_enable = false;  // Active LOW Output Enable
    state->ep_mode = true;            // MODE1 = HIGH as per datasheet timing
    
    // Enable main switch
    config_reg.smps_ctrl = true;
    epd_board_set_ctrl(state, &mask);
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Enable positive voltage
    config_reg.pos_ctrl = true;
    epd_board_set_ctrl(state, &mask);
    vTaskDelay(pdMS_TO_TICKS(500));
    
    // Enable negative voltage
    config_reg.neg_ctrl = true;
    epd_board_set_ctrl(state, &mask);
    vTaskDelay(pdMS_TO_TICKS(500));
    
    is_rendering = true; // FORCE rendering to true in case STV ISR fails
}

static void epd_board_poweroff(epd_ctrl_state_t* state) {
    is_rendering = false;

    epd_ctrl_state_t mask = {
        .ep_stv = true,
        .ep_latch_enable = true,
        .ep_output_enable = true,
        .ep_mode = true,
    };
    
    config_reg.neg_ctrl = false;
    epd_board_set_ctrl(state, &mask);
    vTaskDelay(pdMS_TO_TICKS(10));
    
    config_reg.pos_ctrl = false;
    epd_board_set_ctrl(state, &mask);
    vTaskDelay(pdMS_TO_TICKS(100));
    
    config_reg.smps_ctrl = false;

    state->ep_stv = false;
    state->ep_output_enable = false;
    state->ep_mode = false;
    
    epd_board_set_ctrl(state, &mask);
}

static void epd_board_deinit() {
    epd_lcd_deinit();
    gpio_isr_handler_remove(DUMMY_LEH);
    gpio_isr_handler_remove(DUMMY_STV);
}

const EpdBoardDefinition epd_board_v5 = {
    .init = epd_board_init,
    .deinit = epd_board_deinit,
    .set_ctrl = epd_board_set_ctrl,
    .poweron = epd_board_poweron,
    .poweroff = epd_board_poweroff,
    .get_temperature = NULL,
    .set_vcom = NULL,
};
