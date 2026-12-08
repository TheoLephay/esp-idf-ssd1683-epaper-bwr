/*
 * GDEY042T81 4.2" E-Paper Display Driver
 * Based on GxEPD2 by Jean-Marc Zingg (https://github.com/ZinggJM/GxEPD2)
 * File: GxEPD2_420_GDEY042T81 – Version 1.6.0
 * Controller: SSD1683  |  Resolution: 400 × 300 (B/W and B/W/R)
 * Interface:  SPI via DESPI-C02 connector board
 * Target:     ESP32-C3 (ESP-IDF v6.0.2)
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── Display parameters ─────────────────────────────────────────────── */
#define EPD_WIDTH       400
#define EPD_HEIGHT      300
#define EPD_ARRAY       (EPD_WIDTH * EPD_HEIGHT / 8)  /* 15 000 bytes */

/* ── Wiring ─────────────────────────────────────────────────────────────
 * All fields are required. */
typedef struct {
    spi_host_device_t host;   /* SPI peripheral, e.g. SPI2_HOST */
    gpio_num_t mosi;          /* SDA on the panel               */
    gpio_num_t sclk;          /* SCL on the panel               */
    gpio_num_t cs;            /* Chip select                    */
    gpio_num_t dc;            /* Data / command                 */
    gpio_num_t rst;           /* Hardware reset                 */
    gpio_num_t busy;          /* Busy flag (input)              */
} epd_config_t;

/* ── SPI parameters ─────────────────────────────────────────────────── */
#define EPD_SPI_SPEED_HZ    (4 * 1000 * 1000)   /* 4 MHz (more stable for e-paper) */
#define EPD_SPI_MODE        0                     /* CPOL=0, CPHA=0    */

/* ══════════════════════════════════════════════════════════════════════
 *  PUBLIC API  –  matches official example capabilities
 * ══════════════════════════════════════════════════════════════════════ */

/* All refresh functions return ESP_ERR_TIMEOUT if the panel stays busy too
 * long. Call one of the init functions (hardware reset) to recover. */

/* ── SPI bus and GPIO init ────────────────────────────────────────────
 * Call once, before any other function that talks to the panel. The config is
 * copied. Returns ESP_ERR_INVALID_ARG if a pin is not usable or used twice.
 * The init functions below return ESP_ERR_INVALID_STATE if this was not done. */
esp_err_t epd_spi_init(const epd_config_t *config);

/* ── Full screen refresh ────────────────────────────────────────────── */
esp_err_t epd_init(void);                              /* EPD_HW_Init()            */
esp_err_t epd_init_180(void);                           /* EPD_HW_Init_180()        */
esp_err_t epd_display(const uint8_t *buf);              /* EPD_WhiteScreen_ALL()    */
esp_err_t epd_clear_white(void);                        /* EPD_WhiteScreen_White()  */
esp_err_t epd_clear_black(void);                        /* EPD_WhiteScreen_Black()  */

/* ── Fast refresh (~1.5s on B/W panels, ~10s on BWR panels) ─────────── */
esp_err_t epd_init_fast(void);                          /* EPD_HW_Init_Fast()       */
esp_err_t epd_display_fast(const uint8_t *buf);         /* EPD_WhiteScreen_ALL_Fast */

/* ── Partial refresh (B/W panels only) ────────────────────────────────
 * Tested on the WeAct 4.2" BWR panel: takes 9 s, washes out the black and
 * erases the red. Use epd_init_color_fast() there. */
esp_err_t epd_init_partial(void);                       /* partial mode config (no reset) */
esp_err_t epd_set_basemap(const uint8_t *buf);          /* EPD_SetRAMValue_BaseMap  */
esp_err_t epd_display_part(int x_start, int y_start,
                           const uint8_t *buf,
                           int part_column, int part_line);  /* EPD_Dis_Part */
esp_err_t epd_display_part_all(const uint8_t *buf);     /* EPD_Dis_PartAll          */

/* ── Deep sleep ─────────────────────────────────────────────────────── */
esp_err_t epd_sleep(void);                              /* EPD_DeepSleep()          */

/* ── Color (BWR) mode  –  GDEY042Z98 tri-color ────────────────────────
 * Red always requires a full refresh. No partial.
 * In the red buffer (0x26): 1=red, 0=not-red. */
esp_err_t epd_init_color(void);                         /* normal refresh, ~20s    */
esp_err_t epd_init_color_fast(void);                    /* short waveform, ~10s    */
#define EPD_COLOR_FAST_TEMP_DEFAULT  0x5A               /* 90 C, from GxEPD2       */
void epd_set_color_fast_temp(uint8_t celsius);          /* waveform used by fast color */
esp_err_t epd_display_color(const uint8_t *bw_buf,      /* B/W + Red full refresh  */
                            const uint8_t *red_buf);
esp_err_t epd_display_red(const uint8_t *red_buf);      /* red-only on black bg    */
esp_err_t epd_clear_color(uint8_t bw_val, uint8_t red_val);  /* clear both buffers */

/* ── Framebuffer helpers ────────────────────────────────────────────── */
void epd_set_pixel(uint8_t *buf, int x, int y, bool black);
void epd_draw_char(uint8_t *buf, char ch, int x, int y, int scale, bool black);
void epd_draw_string(uint8_t *buf, const char *str, int x, int y, int scale, bool black);

/* ── Red framebuffer helpers ──────────────────────────────────────────
 * Operate on a separate red buffer (0x26): 1=red, 0=not-red. */
void epd_set_pixel_red(uint8_t *buf, int x, int y, bool red);
void epd_draw_char_red(uint8_t *buf, char ch, int x, int y, int scale, bool red);
void epd_draw_string_red(uint8_t *buf, const char *str, int x, int y, int scale, bool red);

#ifdef __cplusplus
}
#endif