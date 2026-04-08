#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

// Uncomment to use PxMatrix C++ class
#define USE_PXMATRIX 1

#ifdef USE_PXMATRIX
#include "PxMatrix.h"

static const char *TAG = "hub75_pxmatrix";

// GPIO mapping for the HUB75 64x64 wiring diagram
#define PIN_R1 GPIO_NUM_25      // HUB75 pin 1 (R1)
#define PIN_G1 GPIO_NUM_26      // HUB75 pin 2 (G1)
#define PIN_B1 GPIO_NUM_27      // HUB75 pin 3 (B1)
#define PIN_R2 GPIO_NUM_14      // HUB75 pin 4 (R2)
#define PIN_G2 GPIO_NUM_12      // HUB75 pin 5 (G2)
#define PIN_B2 GPIO_NUM_13      // HUB75 pin 6 (B2)
#define PIN_A GPIO_NUM_23       // HUB75 pin 7 (A)
#define PIN_B GPIO_NUM_19       // HUB75 pin 8 (B)
#define PIN_C GPIO_NUM_5        // HUB75 pin 9 (C)
#define PIN_D GPIO_NUM_17       // HUB75 pin 10 (D)
#define PIN_E GPIO_NUM_22       // HUB75 pin 11 (E)
#define PIN_LAT GPIO_NUM_4      // HUB75 pin 12 (LAT)
#define PIN_OE GPIO_NUM_15      // HUB75 pin 13 (OE)
#define PIN_CLK GPIO_NUM_16     // HUB75 pin 14 (CLK)

// Global PxMatrix display instance
static PxMatrix display(64, 64, PIN_R1, PIN_G1, PIN_B1, PIN_R2, PIN_G2, PIN_B2,
                        PIN_A, PIN_B, PIN_C, PIN_D, PIN_E,
                        PIN_LAT, PIN_OE, PIN_CLK);

void draw_pxmatrix_test_pattern(void)
{
    // Fill screen with black for clear start
    display.fillScreen(display.color(0, 0, 0));

    // Top-left: Red
    for (int x = 0; x < 32; ++x) {
        for (int y = 0; y < 32; ++y) {
            display.drawPixel(x, y, display.color(255, 0, 0));
        }
    }

    // Top-right: Green
    for (int x = 32; x < 64; ++x) {
        for (int y = 0; y < 32; ++y) {
            display.drawPixel(x, y, display.color(0, 255, 0));
        }
    }

    // Bottom-left: Blue
    for (int x = 0; x < 32; ++x) {
        for (int y = 32; y < 64; ++y) {
            display.drawPixel(x, y, display.color(0, 0, 255));
        }
    }

    // Bottom-right: White
    for (int x = 32; x < 64; ++x) {
        for (int y = 32; y < 64; ++y) {
            display.drawPixel(x, y, display.color(255, 255, 255));
        }
    }

    // Update display
    display.show();
}

void app_main(void)
{
    esp_log_level_set(TAG, ESP_LOG_INFO);
    ESP_LOGI(TAG, "Starting HUB75 64x64 PxMatrix test");

    // Initialize PxMatrix display
    display.begin(PxMatrix::SCAN_MODE_1_32);
    display.setMuxDelay(2);

    // Draw test pattern
    draw_pxmatrix_test_pattern();

    ESP_LOGI(TAG, "Display initialized and test pattern shown");

    // Main loop: continuously update display
    while (1) {
        display.show();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

#else
// Fallback to simple GPIO control for testing without PxMatrix
#include "driver/gpio.h"
#include "rom/ets_sys.h"

static const char *TAG = "hub75";

#define PANEL_WIDTH 64
#define PANEL_HEIGHT 64
#define PANEL_ROWS (PANEL_HEIGHT / 2)

#define PIN_R1 GPIO_NUM_25
#define PIN_G1 GPIO_NUM_26
#define PIN_B1 GPIO_NUM_27
#define PIN_R2 GPIO_NUM_14
#define PIN_G2 GPIO_NUM_12
#define PIN_B2 GPIO_NUM_13
#define PIN_A GPIO_NUM_23
#define PIN_B GPIO_NUM_19
#define PIN_C GPIO_NUM_5
#define PIN_D GPIO_NUM_17
#define PIN_E GPIO_NUM_22
#define PIN_LAT GPIO_NUM_4
#define PIN_OE GPIO_NUM_15
#define PIN_CLK GPIO_NUM_16

static uint8_t frame[PANEL_HEIGHT][PANEL_WIDTH][3];

static const gpio_num_t output_pins[] = {
    PIN_R1, PIN_G1, PIN_B1,
    PIN_R2, PIN_G2, PIN_B2,
    PIN_A, PIN_B, PIN_C, PIN_D, PIN_E,
    PIN_LAT, PIN_OE, PIN_CLK,
};

static void init_pins(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 0,
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    for (size_t i = 0; i < sizeof(output_pins) / sizeof(output_pins[0]); ++i) {
        io_conf.pin_bit_mask = 1ULL << output_pins[i];
        ESP_ERROR_CHECK(gpio_config(&io_conf));
        gpio_set_level(output_pins[i], 0);
    }
}

static inline void set_data(uint8_t r1, uint8_t g1, uint8_t b1, uint8_t r2, uint8_t g2, uint8_t b2)
{
    gpio_set_level(PIN_R1, r1);
    gpio_set_level(PIN_G1, g1);
    gpio_set_level(PIN_B1, b1);
    gpio_set_level(PIN_R2, r2);
    gpio_set_level(PIN_G2, g2);
    gpio_set_level(PIN_B2, b2);
}

static inline void set_row_address(uint8_t row)
{
    gpio_set_level(PIN_A, (row >> 0) & 0x01);
    esp_rom_delay_us(2);
    gpio_set_level(PIN_B, (row >> 1) & 0x01);
    esp_rom_delay_us(2);
    gpio_set_level(PIN_C, (row >> 2) & 0x01);
    esp_rom_delay_us(2);
    gpio_set_level(PIN_D, (row >> 3) & 0x01);
    esp_rom_delay_us(2);
    gpio_set_level(PIN_E, (row >> 4) & 0x01);
    esp_rom_delay_us(2);
}

static void latch_row(void)
{
    gpio_set_level(PIN_LAT, 1);
    esp_rom_delay_us(2);
    gpio_set_level(PIN_LAT, 0);
    esp_rom_delay_us(2);
}

static void clock_pulse(void)
{
    gpio_set_level(PIN_CLK, 1);
    esp_rom_delay_us(2);
    gpio_set_level(PIN_CLK, 0);
    esp_rom_delay_us(2);
}

static void show_row_bitplane(uint8_t row, uint8_t bitplane)
{
    if (row >= PANEL_ROWS) {
        return;
    }

    gpio_set_level(PIN_OE, 1);
    esp_rom_delay_us(50);
    set_row_address(row);
    esp_rom_delay_us(30);

    for (int x = 0; x < PANEL_WIDTH; ++x) {
        uint8_t *top = frame[row][x];
        uint8_t *bot = frame[row + PANEL_ROWS][x];

        uint8_t bit_mask = (1 << bitplane);
        uint8_t r1 = (top[0] & bit_mask) ? 1 : 0;
        uint8_t g1 = (top[1] & bit_mask) ? 1 : 0;
        uint8_t b1 = (top[2] & bit_mask) ? 1 : 0;
        uint8_t r2 = (bot[0] & bit_mask) ? 1 : 0;
        uint8_t g2 = (bot[1] & bit_mask) ? 1 : 0;
        uint8_t b2 = (bot[2] & bit_mask) ? 1 : 0;

        set_data(r1, g1, b1, r2, g2, b2);
        clock_pulse();
    }

    latch_row();
    esp_rom_delay_us(200);
    gpio_set_level(PIN_OE, 0);
    esp_rom_delay_us(2000 << bitplane);
}

static void refresh_display(void)
{
    for (uint8_t bitplane = 0; bitplane < 4; ++bitplane) {
        for (uint8_t row = 0; row < PANEL_ROWS; ++row) {
            show_row_bitplane(row, bitplane);
        }
    }
}

static void draw_test_pattern(void)
{
    for (int y = 0; y < PANEL_HEIGHT; ++y) {
        for (int x = 0; x < PANEL_WIDTH; ++x) {
            frame[y][x][0] = (x < PANEL_WIDTH / 2) ? 255 : 0;
            frame[y][x][1] = (y < PANEL_HEIGHT / 2) ? 255 : 0;
            frame[y][x][2] = ((x + y) % 2) ? 255 : 0;
        }
    }
}

void app_main(void)
{
    esp_log_level_set(TAG, ESP_LOG_INFO);
    ESP_LOGI(TAG, "Starting HUB75 64x64 test project (fallback mode)");

    init_pins();
    draw_test_pattern();

    while (1) {
        refresh_display();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

#endif // USE_PXMATRIX
