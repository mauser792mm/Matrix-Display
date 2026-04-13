/*
PxMatrix - LED matrix panel driver for ESP32
Simplified integration for HUB75 64x64 panels
*/

#ifndef PXMATRIX_H
#define PXMATRIX_H

#include <stdint.h>
#include <string.h>
#include "driver/gpio.h"

// Scan pattern options
#define LINE 0
#define ZIGZAG 1

// Mux pattern options
#define BINARY 0
#define STRAIGHT 1

class PxMatrix {
public:
    PxMatrix(uint16_t width, uint16_t height, gpio_num_t r1, gpio_num_t g1, gpio_num_t b1,
             gpio_num_t r2, gpio_num_t g2, gpio_num_t b2, gpio_num_t a, gpio_num_t b, 
             gpio_num_t c, gpio_num_t d, gpio_num_t e, gpio_num_t lat, gpio_num_t oe, 
             gpio_num_t clk);
    
    void begin(uint8_t scan_mode = 32);
    void setScanPattern(uint8_t pattern);
    void setMuxPattern(uint8_t pattern);
    void setMuxDelay(uint8_t a, uint8_t b, uint8_t c, uint8_t d, uint8_t e);
    
    void drawPixel(int16_t x, int16_t y, uint16_t color);
    void fillScreen(uint16_t color);
    void clearScreen();
    void show();
    void display();
    
    uint16_t color(uint8_t r, uint8_t g, uint8_t b);
    
    uint16_t width() const { return _width; }
    uint16_t height() const { return _height; }
    
private:
    uint16_t _width, _height;
    
    // GPIO pins (stored as gpio_num_t)
    gpio_num_t _r1, _g1, _b1, _r2, _g2, _b2;
    gpio_num_t _a, _b, _c, _d, _e;
    gpio_num_t _lat, _oe, _clk;
    
    // Configuration
    uint8_t _scan_mode;
    uint8_t _scan_pattern;
    uint8_t _mux_pattern;
    uint8_t _mux_delay[5];

    // GPIO masks for faster direct writes
    uint32_t _r1_mask, _g1_mask, _b1_mask, _r2_mask, _g2_mask, _b2_mask;
    uint32_t _a_mask, _b_mask, _c_mask, _d_mask, _e_mask;
    uint32_t _lat_mask, _oe_mask, _clk_mask;
    uint32_t _data_mask, _addr_mask;
    
    // Frame buffer
    uint8_t *_frame;
    
    void updateDisplay();
    void latchRow();
    void clockPulse();
    void setRowAddress(uint8_t row);
    void setData(uint8_t r1, uint8_t g1, uint8_t b1, uint8_t r2, uint8_t g2, uint8_t b2);
};

#endif
