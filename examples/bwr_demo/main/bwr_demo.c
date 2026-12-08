/*
 * 4.2" e-paper example  –  400 x 300, black / white / red, SSD1683 controller
 *
 * Shows three screens, one per refresh mode:
 *   1. Black and white image, fast refresh      (~10 s)
 *   2. Color chart and shapes, normal refresh   (~20 s)
 *   3. Room monitor dashboard, fast refresh     (~10 s)
 *
 * Each screen follows the sequence a real application should use:
 *   draw in RAM -> wake the panel -> refresh -> put the panel to sleep
 *
 * The image stays visible without power, so the last screen remains displayed
 * once the example is finished. There is no need to clear the panel before a
 * new image: every refresh redraws all the pixels.
 *
 * Tested with the WeAct Studio 4.2" BWR module on an ESP32-C3. Change
 * EPD_CONFIG below to match your wiring.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_log.h"
#include "epd_gdey042t81.h"

static const char *TAG = "epd_example";

/* Wiring. On the ESP32-C3, GPIO9 is a boot strapping pin (low at reset = download
 * mode) and GPIO20/21 are the default UART0 console pins. */
static const epd_config_t EPD_CONFIG = {
    .host = SPI2_HOST,
    .mosi = GPIO_NUM_7,
    .sclk = GPIO_NUM_6,
    .cs   = GPIO_NUM_10,
    .dc   = GPIO_NUM_20,
    .rst  = GPIO_NUM_21,
    .busy = GPIO_NUM_9,
};

/* How long each screen stays before the next one */
#define SCREEN_PAUSE_MS  5000

/* ══════════════════════════════════════════════════════════════════════
 *  CANVAS  –  drawing functions with a color parameter
 *
 *  The panel uses two 1-bit images: black/white and red. Red has priority:
 *  a pixel set in the red image is red whatever the black/white image says.
 * ══════════════════════════════════════════════════════════════════════ */

typedef enum {
    WHITE,
    BLACK,
    RED,
} color_t;

static uint8_t s_bw_image[EPD_ARRAY];    /* 1 = white, 0 = black   */
static uint8_t s_red_image[EPD_ARRAY];   /* 1 = red,   0 = not red */

static void canvas_clear(void)
{
    memset(s_bw_image, 0xFF, sizeof(s_bw_image));
    memset(s_red_image, 0x00, sizeof(s_red_image));
}

/* Pixels outside of the screen are ignored by the driver. */
static void draw_pixel(int x, int y, color_t color)
{
    epd_set_pixel(s_bw_image, x, y, color == BLACK);
    epd_set_pixel_red(s_red_image, x, y, color == RED);
}

static void fill_rect(int x, int y, int w, int h, color_t color)
{
    for (int row = y; row < y + h; row++) {
        for (int col = x; col < x + w; col++) {
            draw_pixel(col, row, color);
        }
    }
}

/* Rectangle outline, drawn inside the given area. */
static void draw_rect(int x, int y, int w, int h, int thickness, color_t color)
{
    fill_rect(x, y, w, thickness, color);
    fill_rect(x, y + h - thickness, w, thickness, color);
    fill_rect(x, y, thickness, h, color);
    fill_rect(x + w - thickness, y, thickness, h, color);
}

/* Bresenham line */
static void draw_line(int x0, int y0, int x1, int y1, color_t color)
{
    int dx = abs(x1 - x0), step_x = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), step_y = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    while (true) {
        draw_pixel(x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        int err2 = 2 * err;
        if (err2 >= dy) { err += dy; x0 += step_x; }
        if (err2 <= dx) { err += dx; y0 += step_y; }
    }
}

static void fill_circle(int cx, int cy, int radius, color_t color)
{
    for (int y = -radius; y <= radius; y++) {
        for (int x = -radius; x <= radius; x++) {
            if (x * x + y * y <= radius * radius) {
                draw_pixel(cx + x, cy + y, color);
            }
        }
    }
}

static int text_width(const char *text, int scale)
{
    return (int)strlen(text) * 8 * scale;
}

/* Draw text on a solid background. Characters are 8 x 8 pixels times scale.
 * The font only has uppercase letters, digits and basic punctuation. */
static void draw_text(int x, int y, int scale, const char *text, color_t color, color_t background)
{
    fill_rect(x, y, text_width(text, scale), 8 * scale, background);
    if (color == background) return;

    /* Each image only needs the text if one of the two colors belongs to it */
    if (color == BLACK || background == BLACK) {
        epd_draw_string(s_bw_image, text, x, y, scale, color == BLACK);
    }
    if (color == RED || background == RED) {
        epd_draw_string_red(s_red_image, text, x, y, scale, color == RED);
    }
}

/* Filled box with centered text */
static void draw_label(int x, int y, int w, int h, int scale, const char *text,
                       color_t color, color_t background)
{
    fill_rect(x, y, w, h, background);
    draw_text(x + (w - text_width(text, scale)) / 2, y + (h - 8 * scale) / 2,
              scale, text, color, background);
}

/* ══════════════════════════════════════════════════════════════════════
 *  REFRESH  –  send the canvas to the panel
 * ══════════════════════════════════════════════════════════════════════ */

typedef enum {
    REFRESH_BW_FAST,      /* ignores the red image              */
    REFRESH_COLOR,        /* waveform for the real temperature  */
    REFRESH_COLOR_FAST,   /* short waveform, twice as fast      */
} refresh_mode_t;

static esp_err_t wake_and_refresh(refresh_mode_t mode)
{
    /* The init functions reset the panel, which also wakes it from deep sleep */
    switch (mode) {
    case REFRESH_BW_FAST:
        ESP_RETURN_ON_ERROR(epd_init_fast(), TAG, "B/W init failed");
        return epd_display_fast(s_bw_image);

    case REFRESH_COLOR:
        ESP_RETURN_ON_ERROR(epd_init_color(), TAG, "color init failed");
        return epd_display_color(s_bw_image, s_red_image);

    case REFRESH_COLOR_FAST:
        ESP_RETURN_ON_ERROR(epd_init_color_fast(), TAG, "fast color init failed");
        return epd_display_color(s_bw_image, s_red_image);
    }
    return ESP_ERR_INVALID_ARG;
}

/* Blocks until the image is displayed. The panel is always left in deep sleep. */
static esp_err_t canvas_show(refresh_mode_t mode)
{
    esp_err_t ret = wake_and_refresh(mode);
    esp_err_t sleep_ret = epd_sleep();
    return ret != ESP_OK ? ret : sleep_ret;
}

/* ══════════════════════════════════════════════════════════════════════
 *  SCREEN 1  –  black and white: text sizes, pattern, lines
 * ══════════════════════════════════════════════════════════════════════ */

static void draw_bw_screen(void)
{
    canvas_clear();

    draw_label(0, 0, EPD_WIDTH, 32, 2, "BLACK AND WHITE", WHITE, BLACK);

    /* Text sizes */
    draw_text(12, 46, 1, "SCALE 1", BLACK, WHITE);
    draw_text(12, 62, 2, "SCALE 2", BLACK, WHITE);
    draw_text(12, 86, 3, "SCALE 3", BLACK, WHITE);
    draw_text(12, 118, 4, "SCALE 4", BLACK, WHITE);

    /* Checkerboard */
    const int cell = 8;
    for (int row = 0; row < 13; row++) {
        for (int col = 0; col < 16; col++) {
            if ((row + col) % 2 == 0) {
                fill_rect(260 + col * cell, 46 + row * cell, cell, cell, BLACK);
            }
        }
    }

    /* Lines from both bottom corners */
    draw_rect(12, 166, 376, 122, 2, BLACK);
    for (int x = 14; x <= 385; x += 53) {
        draw_line(14, 285, x, 168, BLACK);
        draw_line(385, 285, x, 168, BLACK);
    }
}

/* ══════════════════════════════════════════════════════════════════════
 *  SCREEN 2  –  color: every text/background pair and some shapes
 * ══════════════════════════════════════════════════════════════════════ */

static void draw_color_screen(void)
{
    canvas_clear();

    draw_label(0, 0, EPD_WIDTH, 32, 2, "BLACK WHITE RED", WHITE, RED);

    draw_label(12, 44, 182, 36, 2, "BLACK", BLACK, WHITE);
    draw_label(206, 44, 182, 36, 2, "RED", RED, WHITE);
    draw_label(12, 88, 182, 36, 2, "ON BLACK", WHITE, BLACK);
    draw_label(206, 88, 182, 36, 2, "ON BLACK", RED, BLACK);
    draw_label(12, 132, 182, 36, 2, "ON RED", WHITE, RED);
    draw_label(206, 132, 182, 36, 2, "ON RED", BLACK, RED);

    /* Target */
    fill_circle(66, 234, 50, RED);
    fill_circle(66, 234, 34, WHITE);
    fill_circle(66, 234, 18, BLACK);

    /* Nested rectangles */
    draw_rect(150, 184, 100, 100, 4, BLACK);
    draw_rect(162, 196, 76, 76, 4, RED);
    fill_rect(174, 208, 52, 52, BLACK);

    /* Crossed box */
    draw_rect(284, 184, 100, 100, 2, RED);
    draw_line(286, 186, 381, 281, BLACK);
    draw_line(286, 281, 381, 186, BLACK);
}

/* ══════════════════════════════════════════════════════════════════════
 *  SCREEN 3  –  dashboard: red is used to highlight what matters
 * ══════════════════════════════════════════════════════════════════════ */

#define CO2_HISTORY_LEN  12
#define CO2_LIMIT_PPM    1000
#define CO2_CHART_MAX    1500

typedef struct {
    const char *room;
    const char *time;
    int temperature_dc;             /* tenths of a degree Celsius */
    int humidity_pct;
    int co2_ppm[CO2_HISTORY_LEN];   /* one value per hour, latest last */
} room_data_t;

static void draw_co2_chart(const int *co2_ppm, int x, int y, int h)
{
    const int bar_pitch = 31, bar_w = 25;
    const int chart_w = CO2_HISTORY_LEN * bar_pitch;

    for (int i = 0; i < CO2_HISTORY_LEN; i++) {
        int value = co2_ppm[i] > CO2_CHART_MAX ? CO2_CHART_MAX : co2_ppm[i];
        int bar_h = value * h / CO2_CHART_MAX;
        fill_rect(x + i * bar_pitch + (bar_pitch - bar_w) / 2, y + h - bar_h, bar_w, bar_h,
                  co2_ppm[i] > CO2_LIMIT_PPM ? RED : BLACK);
    }

    /* Axis and dashed limit line */
    fill_rect(x, y + h, chart_w, 2, BLACK);
    int limit_y = y + h - CO2_LIMIT_PPM * h / CO2_CHART_MAX;
    for (int dash = 0; dash < chart_w; dash += 8) {
        fill_rect(x + dash, limit_y, 4, 1, BLACK);
    }
}

static void draw_dashboard_screen(const room_data_t *data)
{
    char text[32];
    int co2 = data->co2_ppm[CO2_HISTORY_LEN - 1];
    bool co2_high = co2 > CO2_LIMIT_PPM;

    canvas_clear();

    /* Title bar */
    fill_rect(0, 0, EPD_WIDTH, 36, BLACK);
    draw_text(12, 10, 2, data->room, WHITE, BLACK);
    draw_text(EPD_WIDTH - 12 - text_width(data->time, 2), 10, 2, data->time, WHITE, BLACK);

    /* Temperature */
    int temperature = abs(data->temperature_dc);
    snprintf(text, sizeof(text), "%s%d.%d", data->temperature_dc < 0 ? "-" : "",
             temperature / 10, temperature % 10);
    draw_text(12, 66, 6, text, BLACK, WHITE);
    draw_text(12 + text_width(text, 6), 66, 3, "C", BLACK, WHITE);

    /* Humidity and CO2 */
    fill_rect(262, 48, 2, 88, BLACK);
    draw_text(276, 50, 1, "HUMIDITY", BLACK, WHITE);
    snprintf(text, sizeof(text), "%d%%", data->humidity_pct);
    draw_text(276, 62, 3, text, BLACK, WHITE);

    draw_text(276, 98, 1, "CO2 (PPM)", BLACK, WHITE);
    snprintf(text, sizeof(text), "%d", co2);
    draw_text(276, 110, 3, text, co2_high ? RED : BLACK, WHITE);

    /* Status */
    if (co2_high) {
        draw_label(12, 146, 376, 30, 2, "OPEN A WINDOW!", WHITE, RED);
    } else {
        draw_label(12, 146, 376, 30, 2, "AIR QUALITY OK", BLACK, WHITE);
        draw_rect(12, 146, 376, 30, 2, BLACK);
    }

    draw_text(14, 186, 1, "CO2, LAST 12 HOURS", BLACK, WHITE);
    draw_co2_chart(data->co2_ppm, 14, 200, 88);
}

/* ══════════════════════════════════════════════════════════════════════
 *  MAIN
 * ══════════════════════════════════════════════════════════════════════ */

static esp_err_t run_example(void)
{
    ESP_RETURN_ON_ERROR(epd_spi_init(&EPD_CONFIG), TAG, "SPI init failed");

    ESP_LOGI(TAG, "Screen 1/3: black and white, fast refresh (~10 s)");
    draw_bw_screen();
    ESP_RETURN_ON_ERROR(canvas_show(REFRESH_BW_FAST), TAG, "screen 1 failed");
    vTaskDelay(pdMS_TO_TICKS(SCREEN_PAUSE_MS));

    ESP_LOGI(TAG, "Screen 2/3: color, normal refresh (~20 s)");
    draw_color_screen();
    ESP_RETURN_ON_ERROR(canvas_show(REFRESH_COLOR), TAG, "screen 2 failed");
    vTaskDelay(pdMS_TO_TICKS(SCREEN_PAUSE_MS));

    /* Sample values: replace them with your sensors and clock */
    const room_data_t data = {
        .room = "LIVING ROOM",
        .time = "18:30",
        .temperature_dc = 235,
        .humidity_pct = 48,
        .co2_ppm = { 520, 480, 450, 610, 740, 690, 820, 960, 1080, 930, 1140, 1250 },
    };
    ESP_LOGI(TAG, "Screen 3/3: dashboard, fast color refresh (~10 s)");
    draw_dashboard_screen(&data);
    ESP_RETURN_ON_ERROR(canvas_show(REFRESH_COLOR_FAST), TAG, "screen 3 failed");

    return ESP_OK;
}

void app_main(void)
{
    esp_err_t ret = run_example();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Example stopped: %s. Check the wiring and the power supply.",
                 esp_err_to_name(ret));
        return;
    }

    /* The panel is in deep sleep and keeps its image. A battery powered
     * application would now call esp_deep_sleep() until the next update. */
    ESP_LOGI(TAG, "Example finished");
}

// one update is 4mA avg and lasts 20s = 80mC @3.3V
// last two updates (all white and fast write black) takes 11s and 5mA avgg and 55mC @3.3V
// quiescent is 630uA @ 3.3V

//2.7V:
// slightly less joule consumption for updates (more intensity ofc)
//quiescent is 340uA

// WITHOUT LDO, 3.3V:
// 3.22mA Avg, 65mC
// 4.51mA Avg, 48mC
//quiescent 7uA !!
// peaks 20mA