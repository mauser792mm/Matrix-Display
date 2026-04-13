#include "PxMatrix.h"
#include "driver/gpio.h"
#include "rom/ets_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"
#include "soc/gpio_struct.h"
#include <esp_log.h>

static const char *TAG = "PxMatrix";
static portMUX_TYPE matrix_spinlock = portMUX_INITIALIZER_UNLOCKED;

PxMatrix::PxMatrix(uint16_t width, uint16_t height, gpio_num_t r1, gpio_num_t g1, gpio_num_t b1,
                   gpio_num_t r2, gpio_num_t g2, gpio_num_t b2, gpio_num_t a, gpio_num_t b, 
                   gpio_num_t c, gpio_num_t d, gpio_num_t e, gpio_num_t lat, gpio_num_t oe, 
                   gpio_num_t clk)
    : _width(width), _height(height), _r1(r1), _g1(g1), _b1(b1), _r2(r2), _g2(g2), _b2(b2),
      _a(a), _b(b), _c(c), _d(d), _e(e), _lat(lat), _oe(oe), _clk(clk),
      _scan_mode(32), _scan_pattern(LINE), _mux_pattern(BINARY) {
    
    // Initialize mux delays
    for (int i = 0; i < 5; i++) {
        _mux_delay[i] = 1;
    }
    
    // Allocate frame buffer (width x height x 2 bytes for 565 color)
    _frame = (uint8_t *)malloc(width * height * 3);
    if (_frame) {
        memset(_frame, 0, width * height * 3);
    }
}

void PxMatrix::begin(uint8_t scan_mode) {
    _scan_mode = scan_mode;
    
    // Configure all GPIO pins as outputs
    gpio_config_t io_conf = {};
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    
    gpio_num_t pins[] = {_r1, _g1, _b1, _r2, _g2, _b2, _a, _b, _c, _d, _e, _lat, _oe, _clk};
    for (uint8_t i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
        io_conf.pin_bit_mask = (1ULL << pins[i]);
        gpio_config(&io_conf);
        gpio_set_level(pins[i], 0);
    }

    _r1_mask = 1u << _r1;
    _g1_mask = 1u << _g1;
    _b1_mask = 1u << _b1;
    _r2_mask = 1u << _r2;
    _g2_mask = 1u << _g2;
    _b2_mask = 1u << _b2;
    _a_mask = 1u << _a;
    _b_mask = 1u << _b;
    _c_mask = 1u << _c;
    _d_mask = 1u << _d;
    _e_mask = 1u << _e;
    _lat_mask = 1u << _lat;
    _oe_mask = 1u << _oe;
    _clk_mask = 1u << _clk;
    _data_mask = _r1_mask | _g1_mask | _b1_mask | _r2_mask | _g2_mask | _b2_mask;
    _addr_mask = _a_mask | _b_mask | _c_mask | _d_mask | _e_mask;
    
    ESP_LOGI(TAG, "PxMatrix initialized: %dx%d, scan=%d", _width, _height, _scan_mode);
}

void PxMatrix::setScanPattern(uint8_t pattern) {
    _scan_pattern = pattern;
}

void PxMatrix::setMuxPattern(uint8_t pattern) {
    _mux_pattern = pattern;
}

void PxMatrix::setMuxDelay(uint8_t a, uint8_t b, uint8_t c, uint8_t d, uint8_t e) {
    _mux_delay[0] = a;
    _mux_delay[1] = b;
    _mux_delay[2] = c;
    _mux_delay[3] = d;
    _mux_delay[4] = e;
}

void PxMatrix::drawPixel(int16_t x, int16_t y, uint16_t color) {
    if (x < 0 || x >= _width || y < 0 || y >= _height) {
        return;
    }
    
    uint32_t idx = (y * _width + x) * 3;
    _frame[idx] = (color >> 11) << 3;      // R
    _frame[idx + 1] = ((color >> 5) & 0x3F) << 2;  // G
    _frame[idx + 2] = (color & 0x1F) << 3; // B
}

void PxMatrix::fillScreen(uint16_t color) {
    for (int y = 0; y < _height; y++) {
        for (int x = 0; x < _width; x++) {
            drawPixel(x, y, color);
        }
    }
}

void PxMatrix::clearScreen() {
    fillScreen(0);
}

uint16_t PxMatrix::color(uint8_t r, uint8_t g, uint8_t b) {
    // Convert 8-bit RGB to 565 format
    return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
}

void PxMatrix::clockPulse() {
    GPIO.out_w1ts = _clk_mask;
    esp_rom_delay_us(1);
    GPIO.out_w1tc = _clk_mask;
}

void PxMatrix::latchRow() {
    GPIO.out_w1ts = _lat_mask;
    esp_rom_delay_us(1);
    GPIO.out_w1tc = _lat_mask;
}

void PxMatrix::setRowAddress(uint8_t row) {
    uint32_t set_mask = 0;
    if (row & 0x01) set_mask |= _a_mask;
    if (row & 0x02) set_mask |= _b_mask;
    if (row & 0x04) set_mask |= _c_mask;
    if (row & 0x08) set_mask |= _d_mask;
    if (row & 0x10) set_mask |= _e_mask;

    GPIO.out_w1tc = _addr_mask;
    GPIO.out_w1ts = set_mask;

    uint8_t delay = 1 + _mux_delay[0] + _mux_delay[1] + _mux_delay[2] + _mux_delay[3] + _mux_delay[4];
    esp_rom_delay_us(delay);
}

void PxMatrix::setData(uint8_t r1, uint8_t g1, uint8_t b1, uint8_t r2, uint8_t g2, uint8_t b2) {
    uint32_t set_mask = 0;
    if (r1) set_mask |= _r1_mask;
    if (g1) set_mask |= _g1_mask;
    if (b1) set_mask |= _b1_mask;
    if (r2) set_mask |= _r2_mask;
    if (g2) set_mask |= _g2_mask;
    if (b2) set_mask |= _b2_mask;

    GPIO.out_w1tc = _data_mask;
    GPIO.out_w1ts = set_mask;
}

void PxMatrix::show() {
    updateDisplay();
}

void PxMatrix::display() {
    updateDisplay();
}

void PxMatrix::updateDisplay() {
    // 2-bit color depth per channel. Keep timing tight to reduce visible flicker.
    uint8_t rows = _height / 2;

    for (uint8_t color_depth = 0; color_depth < 2; color_depth++) {
        // MSB gets longer hold time for proper bit-plane weighting.
        // Increased base hold time to boost overall brightness.
        uint8_t row_hold_us = (uint8_t)(80U << color_depth);
        for (uint8_t row = 0; row < rows; row++) {
            portENTER_CRITICAL(&matrix_spinlock);
            // Keep output disabled while shifting/latching to avoid ghosting.
            GPIO.out_w1ts = _oe_mask;

            // Shift in pixel data for the current row pair
            for (int x = 0; x < _width; x++) {
                uint8_t top_y = row;
                uint8_t bot_y = row + rows;

                uint32_t top_idx = (top_y * _width + x) * 3;
                uint32_t bot_idx = (bot_y * _width + x) * 3;

                uint8_t r1 = (_frame[top_idx] >> (color_depth + 6)) & 0x01;
                uint8_t g1 = (_frame[top_idx + 1] >> (color_depth + 6)) & 0x01;
                uint8_t b1 = (_frame[top_idx + 2] >> (color_depth + 6)) & 0x01;

                uint8_t r2 = (_frame[bot_idx] >> (color_depth + 6)) & 0x01;
                uint8_t g2 = (_frame[bot_idx + 1] >> (color_depth + 6)) & 0x01;
                uint8_t b2 = (_frame[bot_idx + 2] >> (color_depth + 6)) & 0x01;

                setData(r1, g1, b1, r2, g2, b2);
                clockPulse();
            }

            // Latch row data, then switch address, then enable output.
            latchRow();
            setRowAddress(row);
            esp_rom_delay_us(1);
            // Enable output for this row.
            GPIO.out_w1tc = _oe_mask;
            esp_rom_delay_us(row_hold_us);
            // Disable before moving to next row.
            GPIO.out_w1ts = _oe_mask;
            portEXIT_CRITICAL(&matrix_spinlock);
        }
    }
}

