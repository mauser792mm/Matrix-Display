#include <stdint.h>
#include <string.h>
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>

#include "driver/uart.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "PxMatrix.h"
#include "lwip/ip4_addr.h"

static const char *TAG = "matrix_vas";

static constexpr int PANEL_WIDTH = 64;
static constexpr int PANEL_HEIGHT = 64;

// Demo update/toggle period.
static constexpr uint32_t DISPLAY_STEP_MS = 500;
// Demo simulator frame period.
static constexpr uint32_t SIM_FRAME_MS = 700;
// AP/web UI defaults.
static constexpr int DEFAULT_SPEED_LIMIT = 30;
static constexpr int DEFAULT_DARK_LOWER_LIMIT = 20;
static constexpr int DEFAULT_DARK_UPPER_LIMIT = 40;
static constexpr char DEFAULT_AP_SSID[] = "Matrix-VAS";
static constexpr char DEFAULT_AP_PASS[] = "matrix123";
static constexpr char DEFAULT_AP_IP[] = "192.168.4.1";

static constexpr uart_port_t RADAR_UART_PORT = UART_NUM_2;
static constexpr int RADAR_UART_BAUD = 9600;
static constexpr gpio_num_t RADAR_UART_RX_PIN = GPIO_NUM_18;  // Adjust to your RS232 adapter RX pin

enum OperationMode : int {
    MODE_NORMAL = 0,
    MODE_DEMO = 1
};

static const char *mode_to_str(int mode);

static volatile int g_current_speed = 0;
static volatile bool g_have_radar_speed = false;
static volatile bool g_show_alert_text = false;
static volatile int g_speed_limit = DEFAULT_SPEED_LIMIT;
static volatile int g_dark_lower_limit = DEFAULT_DARK_LOWER_LIMIT;
static volatile int g_dark_upper_limit = DEFAULT_DARK_UPPER_LIMIT;
static volatile int g_mode = MODE_DEMO;
static char g_ap_ssid[33] = "Matrix-VAS";
static char g_ap_pass[65] = "matrix123";
static char g_ap_ip[16] = "192.168.4.1";
static esp_netif_t *g_ap_netif = nullptr;
static bool g_wifi_initialized = false;

static void start_wifi_ap(void);

static void load_settings_from_nvs(void)
{
    nvs_handle_t nvs = 0;
    esp_err_t err = nvs_open("vas_cfg", NVS_READONLY, &nvs);
    if (err != ESP_OK) {
        ESP_LOGI(TAG, "No saved settings yet, using defaults");
        return;
    }

    int32_t limit = DEFAULT_SPEED_LIMIT;
    int32_t dark_lower = DEFAULT_DARK_LOWER_LIMIT;
    int32_t dark_upper = DEFAULT_DARK_UPPER_LIMIT;
    int32_t mode = MODE_DEMO;
    if (nvs_get_i32(nvs, "speed_limit", &limit) == ESP_OK) {
        if (limit < 1) limit = 1;
        if (limit > 99) limit = 99;
        g_speed_limit = limit;
    }
    if (nvs_get_i32(nvs, "mode", &mode) == ESP_OK) {
        if (mode != MODE_NORMAL && mode != MODE_DEMO) {
            mode = MODE_DEMO;
        }
        g_mode = mode;
    }
    if (nvs_get_i32(nvs, "dark_low", &dark_lower) == ESP_OK) {
        if (dark_lower < 1) dark_lower = 1;
        if (dark_lower > 99) dark_lower = 99;
        g_dark_lower_limit = dark_lower;
    }
    if (nvs_get_i32(nvs, "dark_high", &dark_upper) == ESP_OK) {
        if (dark_upper < 1) dark_upper = 1;
        if (dark_upper > 99) dark_upper = 99;
        g_dark_upper_limit = dark_upper;
    }
    // Enforce required gap: upper must be at least lower + 10.
    if (g_dark_upper_limit < (g_dark_lower_limit + 10)) {
        g_dark_upper_limit = g_dark_lower_limit + 10;
        if (g_dark_upper_limit > 99) {
            g_dark_upper_limit = 99;
            g_dark_lower_limit = g_dark_upper_limit - 10;
        }
    }

    size_t len = sizeof(g_ap_ssid);
    if (nvs_get_str(nvs, "ap_ssid", g_ap_ssid, &len) != ESP_OK) {
        strncpy(g_ap_ssid, DEFAULT_AP_SSID, sizeof(g_ap_ssid) - 1);
        g_ap_ssid[sizeof(g_ap_ssid) - 1] = '\0';
    }

    len = sizeof(g_ap_pass);
    if (nvs_get_str(nvs, "ap_pass", g_ap_pass, &len) != ESP_OK) {
        strncpy(g_ap_pass, DEFAULT_AP_PASS, sizeof(g_ap_pass) - 1);
        g_ap_pass[sizeof(g_ap_pass) - 1] = '\0';
    }

    len = sizeof(g_ap_ip);
    if (nvs_get_str(nvs, "ap_ip", g_ap_ip, &len) != ESP_OK) {
        strncpy(g_ap_ip, DEFAULT_AP_IP, sizeof(g_ap_ip) - 1);
        g_ap_ip[sizeof(g_ap_ip) - 1] = '\0';
    }

    nvs_close(nvs);
    ESP_LOGI(TAG, "Loaded settings: mode=%s speed_limit=%d dark=[%d..%d] ssid=%s ip=%s",
             mode_to_str(g_mode), g_speed_limit, g_dark_lower_limit, g_dark_upper_limit, g_ap_ssid, g_ap_ip);
}

static void save_settings_to_nvs(void)
{
    nvs_handle_t nvs = 0;
    esp_err_t err = nvs_open("vas_cfg", NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS for save: %s", esp_err_to_name(err));
        return;
    }

    ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_set_i32(nvs, "speed_limit", g_speed_limit));
    ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_set_i32(nvs, "dark_low", g_dark_lower_limit));
    ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_set_i32(nvs, "dark_high", g_dark_upper_limit));
    ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_set_i32(nvs, "mode", g_mode));
    ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_set_str(nvs, "ap_ssid", g_ap_ssid));
    ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_set_str(nvs, "ap_pass", g_ap_pass));
    ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_set_str(nvs, "ap_ip", g_ap_ip));
    ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_commit(nvs));
    nvs_close(nvs);
}

static constexpr bool PANEL_FLIP_X = false;
static constexpr bool PANEL_FLIP_Y = false;
static constexpr bool PANEL_SWAP_XY = false;

// HUB75 pin mapping.
static constexpr gpio_num_t PIN_R1 = GPIO_NUM_25;
static constexpr gpio_num_t PIN_G1 = GPIO_NUM_26;
static constexpr gpio_num_t PIN_B1 = GPIO_NUM_27;
static constexpr gpio_num_t PIN_R2 = GPIO_NUM_14;
static constexpr gpio_num_t PIN_G2 = GPIO_NUM_12;
static constexpr gpio_num_t PIN_B2 = GPIO_NUM_13;
static constexpr gpio_num_t PIN_A = GPIO_NUM_23;
static constexpr gpio_num_t PIN_B = GPIO_NUM_19;
static constexpr gpio_num_t PIN_C = GPIO_NUM_5;
static constexpr gpio_num_t PIN_D = GPIO_NUM_17;
static constexpr gpio_num_t PIN_E = GPIO_NUM_22;
static constexpr gpio_num_t PIN_LAT = GPIO_NUM_4;
static constexpr gpio_num_t PIN_OE = GPIO_NUM_15;
static constexpr gpio_num_t PIN_CLK = GPIO_NUM_16;

static PxMatrix display(
    PANEL_WIDTH, PANEL_HEIGHT,
    PIN_R1, PIN_G1, PIN_B1, PIN_R2, PIN_G2, PIN_B2,
    PIN_A, PIN_B, PIN_C, PIN_D, PIN_E, PIN_LAT, PIN_OE, PIN_CLK);

static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b)
{
    return display.color(r, g, b);
}

static inline void draw_pixel_oriented(int x, int y, uint16_t color)
{
    if (PANEL_SWAP_XY) {
        int t = x;
        x = y;
        y = t;
    }

    if (PANEL_FLIP_X) {
        x = (PANEL_WIDTH - 1) - x;
    }

    if (PANEL_FLIP_Y) {
        y = (PANEL_HEIGHT - 1) - y;
    }

    if (x < 0 || x >= PANEL_WIDTH || y < 0 || y >= PANEL_HEIGHT) {
        return;
    }

    display.drawPixel(x, y, color);
}

static void fill_rect_oriented(int x, int y, int w, int h, uint16_t color)
{
    for (int yy = 0; yy < h; yy++) {
        for (int xx = 0; xx < w; xx++) {
            draw_pixel_oriented(x + xx, y + yy, color);
        }
    }
}

static void fill_ring_oriented(int cx, int cy, int outer_radius, int inner_radius, uint16_t color)
{
    int outer2 = outer_radius * outer_radius;
    int inner2 = inner_radius * inner_radius;
    for (int y = -outer_radius; y <= outer_radius; y++) {
        for (int x = -outer_radius; x <= outer_radius; x++) {
            int d2 = (x * x) + (y * y);
            if (d2 <= outer2 && d2 >= inner2) {
                draw_pixel_oriented(cx + x, cy + y, color);
            }
        }
    }
}

static const uint8_t DIGIT_5X7[10][7] = {
    {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}, // 0 (no slash)
    {0x04, 0x0C, 0x14, 0x04, 0x04, 0x04, 0x1F}, // 1
    {0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F}, // 2
    {0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E}, // 3
    {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02}, // 4
    {0x1F, 0x10, 0x10, 0x1E, 0x01, 0x01, 0x1E}, // 5
    {0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E}, // 6
    {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08}, // 7
    {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E}, // 8
    {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E}  // 9
};

static void draw_digit_solid(int digit, int x, int y, int scale, uint16_t color)
{
    if (digit < 0 || digit > 9) {
        return;
    }

    for (int row = 0; row < 7; row++) {
        uint8_t bits = DIGIT_5X7[digit][row];
        for (int col = 0; col < 5; col++) {
            if (bits & (1 << (4 - col))) {
                int px = x + (col * scale);
                int py = y + (row * scale);
                fill_rect_oriented(px, py, scale, scale, color);
            }
        }
    }
}

static const uint8_t LETTER_5X7_SPACE[7] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t LETTER_5X7_S[7] = {0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E};
static const uint8_t LETTER_5X7_L[7] = {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F};
static const uint8_t LETTER_5X7_O[7] = {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E};
static const uint8_t LETTER_5X7_W[7] = {0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A};
static const uint8_t LETTER_5X7_D[7] = {0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E};
static const uint8_t LETTER_5X7_N[7] = {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11};
static const uint8_t LETTER_5X7_Y[7] = {0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04};
static const uint8_t LETTER_5X7_U[7] = {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E};
static const uint8_t LETTER_5X7_R[7] = {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11};
static const uint8_t LETTER_5X7_P[7] = {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10};
static const uint8_t LETTER_5X7_E[7] = {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F};

static const uint8_t *get_letter_5x7(char c)
{
    switch (c) {
        case 'S': return LETTER_5X7_S;
        case 'L': return LETTER_5X7_L;
        case 'O': return LETTER_5X7_O;
        case 'W': return LETTER_5X7_W;
        case 'D': return LETTER_5X7_D;
        case 'N': return LETTER_5X7_N;
        case 'Y': return LETTER_5X7_Y;
        case 'U': return LETTER_5X7_U;
        case 'R': return LETTER_5X7_R;
        case 'P': return LETTER_5X7_P;
        case 'E': return LETTER_5X7_E;
        case ' ': return LETTER_5X7_SPACE;
        default:  return LETTER_5X7_SPACE;
    }
}

static void draw_letter_bold(char c, int x, int y, int scale, uint16_t color)
{
    const uint8_t *glyph = get_letter_5x7(c);
    // Slightly under-fill each scaled pixel to reduce "blocky" appearance and
    // introduce clearer gaps inside/around letters.
    int block_w = (scale > 1) ? (scale - 1) : 1;
    int block_h = (scale > 1) ? (scale - 1) : 1;
    for (int row = 0; row < 7; row++) {
        uint8_t bits = glyph[row];
        for (int col = 0; col < 5; col++) {
            if (bits & (1 << (4 - col))) {
                int px = x + (col * scale);
                int py = y + (row * scale);
                fill_rect_oriented(px, py, block_w, block_h, color);
            }
        }
    }
}

static void draw_text_line_centered_bold(const char *text, int y, int scale, int char_gap, uint16_t color)
{
    int len = (int)strlen(text);
    if (len <= 0) {
        return;
    }

    int char_advance = (5 * scale) + char_gap;
    int total_w = (len * char_advance) - char_gap;
    int x = (PANEL_WIDTH - total_w) / 2;

    for (int i = 0; i < len; i++) {
        draw_letter_bold(text[i], x + (i * char_advance), y, scale, color);
    }
}

static void render_speed_sign(int speed)
{
    uint16_t black = rgb565(0, 0, 0);
    uint16_t red = rgb565(255, 0, 0);
    uint16_t white = rgb565(255, 255, 255);

    if (speed < 0) speed = 0;
    if (speed > 99) speed = 99;

    int tens = speed / 10;
    int ones = speed % 10;

    display.fillScreen(black);

    // Large red circular border, close to panel edges.
    fill_ring_oriented(32, 32, 31, 25, red);

    // Large centered solid number (no leading zero for 0-9).
    int scale = 4;
    int digit_w = 5 * scale;
    int digit_h = 7 * scale;
    int gap = 2;
    bool two_digits = (speed >= 10);
    int total_w = two_digits ? ((2 * digit_w) + gap) : digit_w;
    int x0 = (PANEL_WIDTH - total_w) / 2;
    int y0 = (PANEL_HEIGHT - digit_h) / 2;

    if (two_digits) {
        draw_digit_solid(tens, x0, y0, scale, white);
        draw_digit_solid(ones, x0 + digit_w + gap, y0, scale, white);
    } else {
        draw_digit_solid(ones, x0, y0, scale, white);
    }
}

static void render_slow_down_message(void)
{
    uint16_t black = rgb565(0, 0, 0);
    uint16_t white = rgb565(255, 255, 255);

    display.fillScreen(black);

    // Use almost full 64x64 area for maximum readability.
    int scale = 3;
    int char_gap = 1;
    int line_h = (7 * scale);
    int line_gap = 10;
    int total_h = (2 * line_h) + line_gap;
    int y0 = (PANEL_HEIGHT - total_h) / 2;

    draw_text_line_centered_bold("SLOW", y0, scale, char_gap, white);
    draw_text_line_centered_bold("DOWN", y0 + line_h + line_gap, scale, char_gap, white);
}

static void render_your_speed_message(int speed)
{
    uint16_t black = rgb565(0, 0, 0);
    uint16_t white = rgb565(255, 255, 255);
    uint16_t green = rgb565(0, 255, 0);

    if (speed < 0) speed = 0;
    if (speed > 99) speed = 99;

    int tens = speed / 10;
    int ones = speed % 10;
    bool two_digits = (speed >= 10);

    display.fillScreen(black);

    // Two-line top label without red ring for below-limit speeds.
    int label_scale = 2;
    int label_gap = 1;
    int label_line_h = 7 * label_scale;
    int label_line_gap = 1;
    int label_top = 0;
    draw_text_line_centered_bold("YOUR", label_top, label_scale, label_gap, white);
    draw_text_line_centered_bold("SPEED", label_top + label_line_h + label_line_gap, label_scale, label_gap, white);

    // Large speed digits underneath.
    int digit_scale = 5;
    int digit_w = 5 * digit_scale;
    int digit_h = 7 * digit_scale;
    int digit_gap = 4;
    int total_w = two_digits ? ((2 * digit_w) + digit_gap) : digit_w;
    int x0 = (PANEL_WIDTH - total_w) / 2;
    int y0 = PANEL_HEIGHT - digit_h;

    if (two_digits) {
        draw_digit_solid(tens, x0, y0, digit_scale, green);
        draw_digit_solid(ones, x0 + digit_w + digit_gap, y0, digit_scale, green);
    } else {
        draw_digit_solid(ones, x0, y0, digit_scale, green);
    }
}

static bool parse_radar_speed_line(const char *line, int len, int *speed_out)
{
    // Message types 1..6 all contain speed as the first 3 ASCII digits.
    for (int i = 0; i <= len - 3; i++) {
        if (isdigit((unsigned char)line[i]) &&
            isdigit((unsigned char)line[i + 1]) &&
            isdigit((unsigned char)line[i + 2])) {
            int speed = (line[i] - '0') * 100 + (line[i + 1] - '0') * 10 + (line[i + 2] - '0');
            *speed_out = speed;
            return true;
        }
    }
    return false;
}

static void process_radar_frame(const char *line, int len)
{
    int parsed_speed = 0;
    if (parse_radar_speed_line(line, len, &parsed_speed)) {
        if (parsed_speed < 0) parsed_speed = 0;
        if (parsed_speed > 99) parsed_speed = 99;
        g_current_speed = parsed_speed;
        g_have_radar_speed = true;
        ESP_LOGI(TAG, "RADAR frame='%.*s' -> speed=%d", len, line, parsed_speed);
    } else {
        ESP_LOGW(TAG, "RADAR frame parse failed: '%.*s'", len, line);
    }
}

static const char *mode_to_str(int mode)
{
    return (mode == MODE_DEMO) ? "demo" : "normal";
}

static esp_err_t root_get_handler(httpd_req_t *req)
{
    char html[5200];
    int mode = g_mode;
    int speed_limit = g_speed_limit;
    int dark_low = g_dark_lower_limit;
    int dark_high = g_dark_upper_limit;
    int speed = g_current_speed;
    const char *ap_ssid = g_ap_ssid;
    const char *ap_pass = g_ap_pass;
    const char *ap_ip = g_ap_ip;

    int n = snprintf(
        html, sizeof(html),
        "<!doctype html><html><head><meta charset='utf-8'>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<title>Matrix VAS Config</title>"
        "<script>"
        "async function refreshStatus(){"
        "  try {"
        "    const r = await fetch('/status');"
        "    if(!r.ok) return;"
        "    const s = await r.json();"
        "    const setTxt = (id,v)=>{ const e=document.getElementById(id); if(e) e.textContent=v; };"
        "    setTxt('cur_mode', s.mode);"
        "    setTxt('cur_speed', s.speed);"
        "    setTxt('cur_limit', s.speed_limit);"
        "    setTxt('cur_dark_low', s.dark_low);"
        "    setTxt('cur_dark_high', s.dark_high);"
        "    setTxt('cur_ssid', s.ssid);"
        "    setTxt('cur_ip', s.ap_ip);"
        "  } catch(e) {}"
        "}"
        "setInterval(refreshStatus, 500);"
        "window.addEventListener('load', refreshStatus);"
        "</script></head>"
        "<body style='font-family:Arial,sans-serif;max-width:680px;margin:20px auto;padding:0 12px;'>"
        "<h2>Matrix VAS Settings</h2>"
        "<p><b>Current mode:</b> <span id='cur_mode'>%s</span><br>"
        "<b>Current speed:</b> <span id='cur_speed'>%d</span><br>"
        "<b>Speed limit:</b> <span id='cur_limit'>%d</span><br>"
        "<b>Go dark window:</b> <span id='cur_dark_low'>%d</span> to <span id='cur_dark_high'>%d</span> mph<br>"
        "<b>AP SSID:</b> <span id='cur_ssid'>%s</span><br>"
        "<b>AP IP:</b> <span id='cur_ip'>%s</span></p>"
        "<form method='get' action='/set'>"
        "<label>Speed limit (1-99):</label><br>"
        "<input type='number' name='limit' min='1' max='99' value='%d' style='width:120px;font-size:18px;'><br><br>"
        "<fieldset style='margin:12px 0;padding:10px;'><legend>Go Dark Limits</legend>"
        "<label>Lower limit (1-99 mph):</label><br>"
        "<input type='number' name='dark_low' min='1' max='99' value='%d' style='width:120px;font-size:18px;'><br><br>"
        "<label>Upper limit (1-99 mph):</label><br>"
        "<input type='number' name='dark_high' min='1' max='99' value='%d' style='width:120px;font-size:18px;'><br>"
        "<small>Rule: upper must be at least 10 mph above lower.</small>"
        "</fieldset>"
        "<label>Mode:</label><br>"
        "<select name='mode' style='font-size:18px;'>"
        "<option value='normal'%s>Normal (Radar)</option>"
        "<option value='demo'%s>Demo (Simulated)</option>"
        "</select><br><br>"
        "<fieldset style='margin:12px 0;padding:10px;'><legend>Wi-Fi AP</legend>"
        "<label>SSID:</label><br>"
        "<input type='text' name='ssid' maxlength='32' value='%s' style='width:260px;font-size:18px;'><br><br>"
        "<label>Password (empty=open, or 8-63 chars):</label><br>"
        "<input type='text' name='pass' maxlength='63' value='%s' style='width:260px;font-size:18px;'><br><br>"
        "<label>AP IP address:</label><br>"
        "<input type='text' name='ip' maxlength='15' value='%s' style='width:180px;font-size:18px;'>"
        "</fieldset>"
        "<button type='submit' style='font-size:18px;'>Save</button>"
        "</form>"
        "<p style='margin:10px 0;color:#2e7d32;'><b>Speed/mode save applies immediately.</b></p>"
        "<p style='margin:6px 0;color:#555;'><b>Wi-Fi AP changes: click Apply Wi-Fi Now or Reboot.</b></p>"
        "<form method='get' action='/apply_wifi' style='margin-top:8px;'>"
        "<button type='submit' style='font-size:18px;background:#1565c0;color:#fff;'>Apply Wi-Fi Now</button>"
        "</form>"
        "<form method='get' action='/reboot' style='margin-top:12px;'>"
        "<button type='submit' style='font-size:18px;background:#c62828;color:#fff;'>Reboot Device</button>"
        "</form>"
        "</body></html>",
        mode_to_str(mode), speed, speed_limit, dark_low, dark_high, ap_ssid, ap_ip, speed_limit,
        dark_low, dark_high,
        (mode == MODE_NORMAL) ? " selected" : "",
        (mode == MODE_DEMO) ? " selected" : "",
        ap_ssid, ap_pass, ap_ip
    );

    if (n <= 0 || n >= (int)sizeof(html)) {
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t status_get_handler(httpd_req_t *req)
{
    char json[256];
    int n = snprintf(
        json, sizeof(json),
        "{\"mode\":\"%s\",\"speed\":%d,\"speed_limit\":%d,\"dark_low\":%d,"
        "\"dark_high\":%d,\"ssid\":\"%s\",\"ap_ip\":\"%s\"}",
        mode_to_str(g_mode), g_current_speed, g_speed_limit,
        g_dark_lower_limit, g_dark_upper_limit, g_ap_ssid, g_ap_ip
    );

    if (n <= 0 || n >= (int)sizeof(json)) {
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t set_get_handler(httpd_req_t *req)
{
    int old_mode = g_mode;
    char query[320] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char value[65] = {0};

        if (httpd_query_key_value(query, "limit", value, sizeof(value)) == ESP_OK) {
            int limit = atoi(value);
            if (limit < 1) limit = 1;
            if (limit > 99) limit = 99;
            g_speed_limit = limit;
        }

        if (httpd_query_key_value(query, "dark_low", value, sizeof(value)) == ESP_OK) {
            int dark_low = atoi(value);
            if (dark_low < 1) dark_low = 1;
            if (dark_low > 99) dark_low = 99;
            g_dark_lower_limit = dark_low;
        }
        if (httpd_query_key_value(query, "dark_high", value, sizeof(value)) == ESP_OK) {
            int dark_high = atoi(value);
            if (dark_high < 1) dark_high = 1;
            if (dark_high > 99) dark_high = 99;
            g_dark_upper_limit = dark_high;
        }

        if (httpd_query_key_value(query, "mode", value, sizeof(value)) == ESP_OK) {
            if (strcmp(value, "demo") == 0) {
                g_mode = MODE_DEMO;
            } else if (strcmp(value, "normal") == 0) {
                g_mode = MODE_NORMAL;
            }
        }

        if (httpd_query_key_value(query, "ssid", value, sizeof(value)) == ESP_OK) {
            if (value[0] != '\0') {
                strncpy(g_ap_ssid, value, sizeof(g_ap_ssid) - 1);
                g_ap_ssid[sizeof(g_ap_ssid) - 1] = '\0';
            }
        }

        char pass_value[65] = {0};
        if (httpd_query_key_value(query, "pass", pass_value, sizeof(pass_value)) == ESP_OK) {
            size_t plen = strlen(pass_value);
            if (plen == 0 || plen >= 8) {
                strncpy(g_ap_pass, pass_value, sizeof(g_ap_pass) - 1);
                g_ap_pass[sizeof(g_ap_pass) - 1] = '\0';
            } else {
                ESP_LOGW(TAG, "AP password ignored (must be empty or 8-63 chars)");
            }
        }

        char ip_value[16] = {0};
        if (httpd_query_key_value(query, "ip", ip_value, sizeof(ip_value)) == ESP_OK) {
            ip4_addr_t tmp = {};
            if (ip4addr_aton(ip_value, &tmp)) {
                strncpy(g_ap_ip, ip_value, sizeof(g_ap_ip) - 1);
                g_ap_ip[sizeof(g_ap_ip) - 1] = '\0';
            } else {
                ESP_LOGW(TAG, "Invalid AP IP ignored: %s", ip_value);
            }
        }
    }

    // Apply new settings live without requiring reboot.
    g_show_alert_text = false;
    if (g_mode != old_mode) {
        g_have_radar_speed = false;
        g_current_speed = 0;
    }
    // Enforce go-dark rule: upper must be >= lower + 10.
    if (g_dark_upper_limit < (g_dark_lower_limit + 10)) {
        g_dark_upper_limit = g_dark_lower_limit + 10;
        if (g_dark_upper_limit > 99) {
            g_dark_upper_limit = 99;
            g_dark_lower_limit = g_dark_upper_limit - 10;
        }
    }

    ESP_LOGI(TAG, "Web config updated: mode=%s speed_limit=%d dark=[%d..%d] ssid=%s ip=%s",
             mode_to_str(g_mode), g_speed_limit, g_dark_lower_limit, g_dark_upper_limit, g_ap_ssid, g_ap_ip);
    save_settings_to_nvs();

    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "/");
    return httpd_resp_send(req, nullptr, 0);
}

static void reboot_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_restart();
}

static void apply_wifi_task(void *arg)
{
    (void)arg;
    // Let HTTP response finish before bouncing AP.
    vTaskDelay(pdMS_TO_TICKS(300));
    start_wifi_ap();
    vTaskDelete(nullptr);
}

static esp_err_t reboot_get_handler(httpd_req_t *req)
{
    const char *msg =
        "<!doctype html><html><head><meta charset='utf-8'>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<title>Rebooting</title></head><body style='font-family:Arial,sans-serif;'>"
        "<h3>Rebooting device...</h3><p>Reconnect to Wi-Fi in a few seconds.</p>"
        "</body></html>";

    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, msg, HTTPD_RESP_USE_STRLEN);
    xTaskCreate(reboot_task, "reboot_task", 2048, nullptr, 2, nullptr);
    return ESP_OK;
}

static esp_err_t apply_wifi_get_handler(httpd_req_t *req)
{
    const char *msg =
        "<!doctype html><html><head><meta charset='utf-8'>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<title>Applying Wi-Fi</title></head><body style='font-family:Arial,sans-serif;'>"
        "<h3>Applying Wi-Fi settings...</h3>"
        "<p>You may disconnect briefly. Reconnect using the configured SSID/IP.</p>"
        "</body></html>";

    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, msg, HTTPD_RESP_USE_STRLEN);
    xTaskCreate(apply_wifi_task, "apply_wifi_task", 3072, nullptr, 2, nullptr);
    return ESP_OK;
}

static httpd_handle_t start_webserver(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.max_uri_handlers = 8;
    // Web UI handler builds large HTML buffers; default stack is too small on ESP32.
    config.stack_size = 8192;

    httpd_handle_t server = nullptr;
    if (httpd_start(&server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start webserver");
        return nullptr;
    }

    httpd_uri_t root_uri = {};
    root_uri.uri = "/";
    root_uri.method = HTTP_GET;
    root_uri.handler = root_get_handler;
    httpd_register_uri_handler(server, &root_uri);

    httpd_uri_t set_uri = {};
    set_uri.uri = "/set";
    set_uri.method = HTTP_GET;
    set_uri.handler = set_get_handler;
    httpd_register_uri_handler(server, &set_uri);

    httpd_uri_t status_uri = {};
    status_uri.uri = "/status";
    status_uri.method = HTTP_GET;
    status_uri.handler = status_get_handler;
    httpd_register_uri_handler(server, &status_uri);

    httpd_uri_t reboot_uri = {};
    reboot_uri.uri = "/reboot";
    reboot_uri.method = HTTP_GET;
    reboot_uri.handler = reboot_get_handler;
    httpd_register_uri_handler(server, &reboot_uri);

    httpd_uri_t apply_wifi_uri = {};
    apply_wifi_uri.uri = "/apply_wifi";
    apply_wifi_uri.method = HTTP_GET;
    apply_wifi_uri.handler = apply_wifi_get_handler;
    httpd_register_uri_handler(server, &apply_wifi_uri);

    ESP_LOGI(TAG, "Web UI started: http://192.168.4.1/");
    return server;
}

static void start_wifi_ap(void)
{
    if (!g_wifi_initialized) {
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        ESP_ERROR_CHECK(esp_wifi_init(&cfg));
        g_wifi_initialized = true;
    } else {
        // If already running, stop first so new AP settings/IP can be applied.
        esp_err_t stop_err = esp_wifi_stop();
        if (stop_err != ESP_OK && stop_err != ESP_ERR_WIFI_NOT_INIT && stop_err != ESP_ERR_WIFI_NOT_STARTED) {
            ESP_LOGW(TAG, "esp_wifi_stop returned: %s", esp_err_to_name(stop_err));
        }
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));

    wifi_config_t ap_cfg = {};
    strncpy((char *)ap_cfg.ap.ssid, g_ap_ssid, sizeof(ap_cfg.ap.ssid) - 1);
    strncpy((char *)ap_cfg.ap.password, g_ap_pass, sizeof(ap_cfg.ap.password) - 1);
    ap_cfg.ap.ssid_len = strlen(g_ap_ssid);
    ap_cfg.ap.channel = 1;
    ap_cfg.ap.max_connection = 4;
    ap_cfg.ap.authmode = WIFI_AUTH_WPA_WPA2_PSK;
    if (strlen(g_ap_pass) < 8) {
        ap_cfg.ap.authmode = WIFI_AUTH_OPEN;
    }

    ip4_addr_t ip = {};
    if (!ip4addr_aton(g_ap_ip, &ip)) {
        ip4addr_aton(DEFAULT_AP_IP, &ip);
    }
    esp_netif_ip_info_t ip_info = {};
    ip_info.ip.addr = ip.addr;
    ip_info.gw.addr = ip.addr;
    ip4_addr_t netmask = {};
    ip4addr_aton("255.255.255.0", &netmask);
    ip_info.netmask.addr = netmask.addr;

    if (g_ap_netif) {
        esp_netif_dhcps_stop(g_ap_netif);
        esp_netif_set_ip_info(g_ap_netif, &ip_info);
        esp_netif_dhcps_start(g_ap_netif);
    }

    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "AP started: SSID=%s PASS=%s IP=%s", g_ap_ssid, g_ap_pass, g_ap_ip);
}

static void radar_uart_task(void *arg)
{
    (void)arg;

    uart_config_t uart_cfg = {};
    uart_cfg.baud_rate = RADAR_UART_BAUD;
    uart_cfg.data_bits = UART_DATA_8_BITS;
    uart_cfg.parity = UART_PARITY_DISABLE;
    uart_cfg.stop_bits = UART_STOP_BITS_1;
    uart_cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart_cfg.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(uart_driver_install(RADAR_UART_PORT, 1024, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(RADAR_UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(
        RADAR_UART_PORT,
        UART_PIN_NO_CHANGE,
        RADAR_UART_RX_PIN,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE));

    ESP_LOGI(TAG, "Radar UART started: port=%d baud=%d rx_pin=%d",
             (int)RADAR_UART_PORT, RADAR_UART_BAUD, (int)RADAR_UART_RX_PIN);

    uint8_t rx_buf[64];
    char line_buf[64];
    int line_len = 0;

    while (true) {
        if (g_mode != MODE_NORMAL) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        int n = uart_read_bytes(RADAR_UART_PORT, rx_buf, sizeof(rx_buf), pdMS_TO_TICKS(50));
        if (n <= 0) {
            continue;
        }

        for (int i = 0; i < n; i++) {
            char c = (char)rx_buf[i];

            if (c == '\r') {
                continue;
            }

            if (c == '\n') {
                if (line_len > 0) {
                    process_radar_frame(line_buf, line_len);
                }
                line_len = 0;
                continue;
            }

            if (line_len < (int)sizeof(line_buf) - 1) {
                line_buf[line_len++] = c;
                line_buf[line_len] = '\0';
            } else {
                // Overflow safety: reset and wait for next frame delimiter.
                line_len = 0;
            }
        }
    }
}

static void radar_sim_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Radar simulator enabled");
    int sim_speed = 22;
    char frame[32];
    while (true) {
        if (g_mode != MODE_DEMO) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        // Simulate message type 1: <+|->SSS<SP>(km/h|mi/h)
        snprintf(frame, sizeof(frame), "+%03d km/h", sim_speed);
        process_radar_frame(frame, (int)strlen(frame));

        sim_speed++;
        if (sim_speed > 35) {
            sim_speed = 22;
        }
        vTaskDelay(pdMS_TO_TICKS(SIM_FRAME_MS));
    }
}

static void display_logic_task(void *arg)
{
    (void)arg;
    while (true) {
        int speed = g_have_radar_speed ? g_current_speed : 0;
        int display_speed = speed;
        int dark_low = g_dark_lower_limit;
        int dark_high = g_dark_upper_limit;

        if (speed < dark_low || speed > dark_high) {
            // Outside go-dark window: keep panel fully off to save power.
            display.fillScreen(rgb565(0, 0, 0));
            g_show_alert_text = false;
            vTaskDelay(pdMS_TO_TICKS(DISPLAY_STEP_MS));
            continue;
        }

        if (speed >= g_speed_limit) {
            // Over the threshold: hold displayed number at the configured speed limit.
            display_speed = g_speed_limit;
            if (g_show_alert_text) {
                render_slow_down_message();
            } else {
                render_speed_sign(display_speed);
            }
            g_show_alert_text = !g_show_alert_text;
        } else {
            render_your_speed_message(display_speed);
            g_show_alert_text = false;
        }

        vTaskDelay(pdMS_TO_TICKS(DISPLAY_STEP_MS));
    }
}

static void display_refresh_task(void *arg)
{
    (void)arg;
    while (true) {
        display.show();
        // Cooperative yield; with idle priority this won't starve IDLE task.
        taskYIELD();
    }
}

extern "C" void app_main(void)
{
    esp_log_level_set(TAG, ESP_LOG_INFO);
    ESP_LOGI(TAG, "Starting 64x64 VAS sign demo");

    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES || nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    } else {
        ESP_ERROR_CHECK(nvs_ret);
    }
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    g_ap_netif = esp_netif_create_default_wifi_ap();
    load_settings_from_nvs();
    start_wifi_ap();
    start_webserver();

    display.begin(32);
    display.setMuxDelay(1, 1, 1, 1, 1);
    display.setScanPattern(LINE);
    display.setMuxPattern(BINARY);
    display.clearScreen();

    // Refresh runs continuously on CPU1; remove IDLE1 from task WDT to avoid false trips.
    TaskHandle_t idle1 = xTaskGetIdleTaskHandleForCPU(1);
    if (idle1 != nullptr) {
        esp_err_t err = esp_task_wdt_delete(idle1);
        if (err != ESP_OK && err != ESP_ERR_NOT_FOUND) {
            ESP_LOGW(TAG, "Failed to remove IDLE1 from task WDT: %s", esp_err_to_name(err));
        }
    }

    render_speed_sign(0);

    // Run refresh on CPU1 at higher priority for stable image.
    xTaskCreatePinnedToCore(display_refresh_task, "display_refresh", 4096, nullptr, 1, nullptr, 1);
    // Radar inputs.
    xTaskCreatePinnedToCore(radar_sim_task, "radar_sim", 3072, nullptr, 1, nullptr, 0);
    xTaskCreatePinnedToCore(radar_uart_task, "radar_uart", 4096, nullptr, 1, nullptr, 0);
    // Display state machine (speed vs SLOW DOWN alternation).
    xTaskCreatePinnedToCore(display_logic_task, "display_logic", 3072, nullptr, 1, nullptr, 0);
}
