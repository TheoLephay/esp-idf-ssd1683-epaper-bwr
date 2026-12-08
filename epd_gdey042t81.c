/*
 * GDEY042T81 4.2" E-Paper Display Driver  –  ESP-IDF Implementation
 * Based on GxEPD2 by Jean-Marc Zingg (https://github.com/ZinggJM/GxEPD2)
 * File: GxEPD2_420_GDEY042T81.cpp  –  Version 1.6.0
 *
 * CS and DC are controlled MANUALLY per byte:
 *   CS_LOW → DC_LOW → SPI(cmd) → CS_HIGH        (for commands)
 *   CS_LOW → DC_HIGH → SPI(data) → CS_HIGH       (for data)
 *
 * Controller: SSD1683  |  400 × 300  B/W (and B/W/R on Z98 panel)
 * SPI via DESPI-C02 connector board on ESP32-C3
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"

#include "epd_gdey042t81.h"
#include "font8x8.h"

static const char *TAG = "EPD";

/* ── Private state ──────────────────────────────────────────────────── */
static spi_device_handle_t s_spi = NULL;
static epd_config_t s_cfg;           /* set by epd_spi_init() */
static bool s_power_is_on  = false;
static bool s_use_fast     = true;   /* useFastFullUpdate – matches GxEPD2 default */
static bool s_color_mode   = false;  /* true when operating in BWR tri-color mode */

/* Longest refresh we accept. A normal color refresh takes ~20 s at room
 * temperature and gets longer in the cold. */
#define EPD_REFRESH_TIMEOUT_MS  60000
#define EPD_SHORT_TIMEOUT_MS    1000    /* power off, LUT / temperature load */

/* Fake temperature (°C) that selects the waveform of the fast color refresh.
 * Default from GxEPD2_420c_GDEY042Z98. */
static uint8_t s_color_fast_temp = EPD_COLOR_FAST_TEMP_DEFAULT;

/* ══════════════════════════════════════════════════════════════════════
 *  LOW-LEVEL SPI  –  Manual CS/DC control, matching Arduino byte order
 * ══════════════════════════════════════════════════════════════════════ */

/** Send one raw byte over SPI (no CS/DC handling). */
static void spi_write_byte(uint8_t val)
{
    spi_transaction_t t = {
        .length   = 8,
        .tx_data  = {val},
        .flags    = SPI_TRANS_USE_TXDATA,
    };
    spi_device_polling_transmit(s_spi, &t);
}

/** Send a buffer over SPI (no CS/DC handling). */
static void spi_write_buf(const uint8_t *buf, size_t len)
{
    /* For large buffers, send in chunks to avoid watchdog issues */
    const size_t CHUNK = 4096;
    size_t offset = 0;

    while (offset < len) {
        size_t chunk_len = (len - offset > CHUNK) ? CHUNK : (len - offset);
        spi_transaction_t t = {
            .length    = chunk_len * 8,
            .tx_buffer = buf + offset,
        };
        spi_device_polling_transmit(s_spi, &t);
        offset += chunk_len;
    }
}

/**
 * Send command byte – exactly matches Arduino EPD_W21_WriteCMD():
 *   CS_LOW → DC_LOW → SPI(cmd) → CS_HIGH
 */
static void epd_write_cmd(uint8_t cmd)
{
    gpio_set_level(s_cfg.dc, 0);   /* D/C = 0: command */
    gpio_set_level(s_cfg.cs, 0);
    esp_rom_delay_us(1);             /* Hold time before SPI */
    spi_write_byte(cmd);
    esp_rom_delay_us(1);             /* Hold time after SPI */
    gpio_set_level(s_cfg.cs, 1);
}

/**
 * Send single data byte – exactly matches Arduino EPD_W21_WriteDATA():
 *   CS_LOW → DC_HIGH → SPI(data) → CS_HIGH
 */
static void epd_write_data(uint8_t data)
{
    gpio_set_level(s_cfg.dc, 1);   /* D/C = 1: data */
    gpio_set_level(s_cfg.cs, 0);
    esp_rom_delay_us(1);
    spi_write_byte(data);
    esp_rom_delay_us(1);
    gpio_set_level(s_cfg.cs, 1);
}

/**
 * Send data buffer – bulk version for framebuffer transfer.
 *   CS_LOW → DC_HIGH → SPI(buf...) → CS_HIGH
 */
static void epd_write_data_buf(const uint8_t *buf, size_t len)
{
    gpio_set_level(s_cfg.dc, 1);
    gpio_set_level(s_cfg.cs, 0);
    esp_rom_delay_us(1);
    spi_write_buf(buf, len);
    esp_rom_delay_us(1);
    gpio_set_level(s_cfg.cs, 1);
}

/* ── Busy wait – matches Epaper_READBUSY() ──────────────────────────── */
static esp_err_t epd_wait_busy(uint32_t timeout_ms)
{
    uint32_t elapsed = 0;
    const uint32_t step = 10;
    while (gpio_get_level(s_cfg.busy) != 0) {
        if (elapsed >= timeout_ms) {
            ESP_LOGE(TAG, "Still busy after %lu ms", (unsigned long)timeout_ms);
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(step));
        elapsed += step;
    }
    return ESP_OK;
}

/** Run an update sequence (0x22 + 0x20) and wait until it is finished. */
static esp_err_t epd_activate(uint8_t sequence, uint32_t timeout_ms)
{
    epd_write_cmd(0x22);         /* Display Update Control 2 */
    epd_write_data(sequence);
    epd_write_cmd(0x20);         /* Master Activation */
    esp_rom_delay_us(1000);      /* let BUSY go high before polling it */
    return epd_wait_busy(timeout_ms);
}

/* ── Hardware reset ─────────────────────────────────────────────────── */
static void epd_hw_reset(void)
{
    gpio_set_level(s_cfg.rst, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(s_cfg.rst, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    s_power_is_on = false;
}

/* ══════════════════════════════════════════════════════════════════════
 *  SPI BUS + GPIO INIT
 * ══════════════════════════════════════════════════════════════════════ */

/** Check that every pin exists, can be used in its direction and is used once. */
static esp_err_t epd_check_pins(const epd_config_t *config)
{
    const struct {
        const char *name;
        int num;
        bool output;
    } pins[] = {
        { "MOSI", config->mosi, true  },
        { "SCLK", config->sclk, true  },
        { "CS",   config->cs,   true  },
        { "DC",   config->dc,   true  },
        { "RST",  config->rst,  true  },
        { "BUSY", config->busy, false },
    };
    uint64_t used = 0;

    for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
        int num = pins[i].num;
        bool valid = pins[i].output ? GPIO_IS_VALID_OUTPUT_GPIO(num) : GPIO_IS_VALID_GPIO(num);
        if (!valid) {
            ESP_LOGE(TAG, "%s: GPIO%d is not usable", pins[i].name, num);
            return ESP_ERR_INVALID_ARG;
        }
        if (used & (1ULL << num)) {
            ESP_LOGE(TAG, "%s: GPIO%d is already used by another signal", pins[i].name, num);
            return ESP_ERR_INVALID_ARG;
        }
        used |= 1ULL << num;
    }
    return ESP_OK;
}

esp_err_t epd_spi_init(const epd_config_t *config)
{
    if (config == NULL) return ESP_ERR_INVALID_ARG;
    if (s_spi != NULL) {
        ESP_LOGE(TAG, "epd_spi_init() was already called");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t ret = epd_check_pins(config);
    if (ret != ESP_OK) return ret;
    s_cfg = *config;

    /* GPIO: DC, RST, CS as output; BUSY as input */
    gpio_config_t out_cfg = {
        .pin_bit_mask = (1ULL << s_cfg.dc) |
                        (1ULL << s_cfg.rst) |
                        (1ULL << s_cfg.cs),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ret = gpio_config(&out_cfg);
    if (ret != ESP_OK) return ret;
    gpio_set_level(s_cfg.cs, 1);   /* CS idle HIGH */
    gpio_set_level(s_cfg.rst, 1);

    gpio_config_t in_cfg = {
        .pin_bit_mask = (1ULL << s_cfg.busy),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ret = gpio_config(&in_cfg);
    if (ret != ESP_OK) return ret;

    /* SPI bus – CS managed by GPIO (not SPI peripheral) */
    const spi_bus_config_t bus_cfg = {
        .mosi_io_num     = s_cfg.mosi,
        .miso_io_num     = -1,
        .sclk_io_num     = s_cfg.sclk,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = 4096,
    };

    ret = spi_bus_initialize(s_cfg.host, &bus_cfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI bus init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* SPI device – CS = -1 (we control CS manually via GPIO) */
    const spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = EPD_SPI_SPEED_HZ,
        .mode           = EPD_SPI_MODE,
        .spics_io_num   = -1,            /* Manual CS! */
        .queue_size     = 1,
        .flags          = 0,             /* No special flags needed */
    };

    ret = spi_bus_add_device(s_cfg.host, &dev_cfg, &s_spi);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI add device failed: %s", esp_err_to_name(ret));
    }
    return ret;
}

static bool epd_spi_is_ready(void)
{
    if (s_spi == NULL) {
        ESP_LOGE(TAG, "Call epd_spi_init() first");
        return false;
    }
    return true;
}

/* ══════════════════════════════════════════════════════════════════════
 *  UPDATE / POWER FUNCTIONS  –  from GxEPD2_420_GDEY042T81.cpp
 * ══════════════════════════════════════════════════════════════════════ */

/* GxEPD2: _PowerOff() */
static esp_err_t epd_power_off(void)
{
    esp_err_t ret = ESP_OK;
    if (s_power_is_on) {
        ret = epd_activate(s_color_mode ? 0xC3 : 0x83, EPD_SHORT_TIMEOUT_MS);
    }
    s_power_is_on = false;
    return ret;
}

/* GxEPD2: _Update_Full()
 * On a BWR panel 0xD7/0xF7 still run the 3-color waveform, so the "fast" mode
 * takes ~10 s there (~1.5 s on a B/W panel). */
static esp_err_t epd_update_full(void)
{
    epd_write_cmd(0x21);         /* Display Update Control */
    epd_write_data(0x40);        /* bypass RED as 0 */
    epd_write_data(0x00);        /* single chip application */
    if (s_use_fast) {
        epd_write_cmd(0x1A);     /* Write to temperature register */
        epd_write_data(0x6E);    /* 2024 version, ok for 2023 version */
    }
    s_power_is_on = false;       /* both sequences end with power off */
    return epd_activate(s_use_fast ? 0xD7 : 0xF7, EPD_REFRESH_TIMEOUT_MS);
}

/* GxEPD2: _Update_Full() of GxEPD2_420c_GDEY042Z98.
 * Normal: waveform for the measured temperature.
 * Fast:   short waveform, selected with a fake temperature. */
static esp_err_t epd_update_full_color(void)
{
    epd_write_cmd(0x21);         /* Display Update Control */
    epd_write_data(0x00);        /* RED normal (not bypass) */
    epd_write_data(0x00);        /* single chip application */
    s_power_is_on = false;       /* both sequences end with power off */

    if (!s_use_fast) {
        return epd_activate(0xF7, EPD_REFRESH_TIMEOUT_MS);
    }

    epd_write_cmd(0x1A);         /* Write to temperature register */
    epd_write_data(s_color_fast_temp);
    epd_write_data(0x00);
    /* The LUT must be completely loaded before the refresh starts */
    esp_err_t ret = epd_activate(0x91, EPD_SHORT_TIMEOUT_MS);
    if (ret != ESP_OK) return ret;
    return epd_activate(0xC7, EPD_REFRESH_TIMEOUT_MS);
}

/* Differential refresh with the black/white waveform (display mode 2), then
 * power off. Not usable on the WeAct 4.2" BWR panel, see the header. */
static esp_err_t epd_update_part(void)
{
    epd_write_cmd(0x21);         /* Display Update Control */
    epd_write_data(0x00);        /* RED normal: 0x26 holds the previous image */
    epd_write_data(0x00);        /* single chip application */
    s_power_is_on = false;
    return epd_activate(0xFF, EPD_REFRESH_TIMEOUT_MS);
}

/* GxEPD2: _setPartialRamArea() */
static void epd_set_ram_area(uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    epd_write_cmd(0x11);         /* Data entry mode */
    epd_write_data(0x03);        /* x increase, y increase : normal mode */
    epd_write_cmd(0x44);
    epd_write_data(x / 8);
    epd_write_data((x + w - 1) / 8);
    epd_write_cmd(0x45);
    epd_write_data(y % 256);
    epd_write_data(y / 256);
    epd_write_data((y + h - 1) % 256);
    epd_write_data((y + h - 1) / 256);
    epd_write_cmd(0x4E);
    epd_write_data(x / 8);
    epd_write_cmd(0x4F);
    epd_write_data(y % 256);
    epd_write_data(y / 256);
}

/* ══════════════════════════════════════════════════════════════════════
 *  INIT  –  GxEPD2 _InitDisplay()
 * ══════════════════════════════════════════════════════════════════════ */

static void epd_init_display(bool color)
{
    vTaskDelay(pdMS_TO_TICKS(10));   /* 10 ms according to specs */
    epd_write_cmd(0x12);             /* SWRESET */
    vTaskDelay(pdMS_TO_TICKS(10));   /* 10 ms according to specs */

    epd_write_cmd(0x01);             /* Set MUX as 300 */
    epd_write_data(0x2B);
    epd_write_data(0x01);
    epd_write_data(0x00);

    epd_write_cmd(0x3C);             /* BorderWaveform: 0x01=B/W, 0x05=color */
    epd_write_data(color ? 0x05 : 0x01);

    epd_write_cmd(0x18);             /* Read built-in temperature sensor */
    epd_write_data(0x80);

    epd_set_ram_area(0, 0, EPD_WIDTH, EPD_HEIGHT);
}

esp_err_t epd_init(void)
{
    ESP_LOGI(TAG, "Init: full refresh mode (400x300) [GxEPD2]");

    if (!epd_spi_is_ready()) return ESP_ERR_INVALID_STATE;

    epd_hw_reset();
    epd_init_display(false);
    s_use_fast = true;   /* default: use fast full update */
    s_color_mode = false;
    return ESP_OK;
}

/* ── 180° rotation ──────────────────────────────────────────────────── */
esp_err_t epd_init_180(void)
{
    ESP_LOGI(TAG, "Init: 180° mode [GxEPD2]");

    if (!epd_spi_is_ready()) return ESP_ERR_INVALID_STATE;

    epd_hw_reset();
    vTaskDelay(pdMS_TO_TICKS(10));
    epd_write_cmd(0x12);
    vTaskDelay(pdMS_TO_TICKS(10));

    epd_write_cmd(0x01);
    epd_write_data(0x2B);
    epd_write_data(0x01);
    epd_write_data(0x00);

    epd_write_cmd(0x3C);
    epd_write_data(0x01);

    epd_write_cmd(0x18);
    epd_write_data(0x80);

    /* 180° rotation: X decreases, Y decreases */
    epd_write_cmd(0x11);
    epd_write_data(0x00);   /* x decrease, y decrease */
    epd_write_cmd(0x44);
    epd_write_data((EPD_WIDTH - 1) / 8);
    epd_write_data(0x00);
    epd_write_cmd(0x45);
    epd_write_data((EPD_HEIGHT - 1) % 256);
    epd_write_data((EPD_HEIGHT - 1) / 256);
    epd_write_data(0x00);
    epd_write_data(0x00);
    epd_write_cmd(0x4E);
    epd_write_data((EPD_WIDTH - 1) / 8);
    epd_write_cmd(0x4F);
    epd_write_data((EPD_HEIGHT - 1) % 256);
    epd_write_data((EPD_HEIGHT - 1) / 256);

    s_use_fast = true;
    s_color_mode = false;
    return ESP_OK;
}

/* ══════════════════════════════════════════════════════════════════════
 *  FAST INIT  –  loads temperature register for fast full updates.
 *  Matches WeActStudio epd_init_fast(): after base init, write temp
 *  register and load the LUT for the temperature value.
 * ══════════════════════════════════════════════════════════════════════ */

esp_err_t epd_init_fast(void)
{
    ESP_LOGI(TAG, "Init: fast refresh mode [GxEPD2]");

    if (!epd_spi_is_ready()) return ESP_ERR_INVALID_STATE;

    epd_hw_reset();
    epd_init_display(false);
    s_use_fast = true;
    s_color_mode = false;

    /* Load temperature register – critical for fast update timing.
     * Matches WeActStudio epd_init_fast() and GxEPD2 fast full update. */
    esp_err_t ret = epd_activate(0xB1, EPD_SHORT_TIMEOUT_MS);  /* Load temperature value */
    if (ret != ESP_OK) return ret;

    epd_write_cmd(0x1A);   /* Write to temperature register */
    epd_write_data(0x6E);  /* 2024 version, ok for 2023 version */

    return epd_activate(0x91, EPD_SHORT_TIMEOUT_MS);  /* Load LUT for temperature value */
}

/* ══════════════════════════════════════════════════════════════════════
 *  COLOR INIT  –  BWR tri-color mode for GDEY042Z98.
 *  BorderWaveform 0x05, color power sequences (0xC0/0xC3).
 *  Red always requires a full refresh: ~20 s normal, ~10 s fast.
 * ══════════════════════════════════════════════════════════════════════ */

static esp_err_t epd_init_color_mode(bool fast)
{
    ESP_LOGI(TAG, "Init: %s color mode (BWR) [GxEPD2]", fast ? "fast" : "normal");

    if (!epd_spi_is_ready()) return ESP_ERR_INVALID_STATE;

    epd_hw_reset();
    epd_init_display(true);
    s_use_fast = fast;
    s_color_mode = true;
    return ESP_OK;
}

esp_err_t epd_init_color(void)
{
    return epd_init_color_mode(false);
}

esp_err_t epd_init_color_fast(void)
{
    return epd_init_color_mode(true);
}

void epd_set_color_fast_temp(uint8_t celsius)
{
    s_color_fast_temp = celsius;
}

/* ══════════════════════════════════════════════════════════════════════
 *  PARTIAL INIT  –  sets up partial refresh mode on BWR panels.
 *  Call after epd_init() or epd_init_fast(). Does NOT reset.
 *  Matches WeActStudio epd_init_partial() for EPD420.
 * ══════════════════════════════════════════════════════════════════════ */

esp_err_t epd_init_partial(void)
{
    ESP_LOGI(TAG, "Init: partial refresh mode (BWR)");

    if (!epd_spi_is_ready()) return ESP_ERR_INVALID_STATE;

    /* BorderWaveform for partial: 0x80 = LUT1 (for partial refresh border) */
    epd_write_cmd(0x3C);
    epd_write_data(0x80);

    /* RED normal, single chip – required for partial on BWR panels */
    epd_write_cmd(0x21);   /* Display Update Control */
    epd_write_data(0x00);  /* RED normal */
    epd_write_data(0x00);  /* single chip application */

    return ESP_OK;
}

/* ══════════════════════════════════════════════════════════════════════
 *  DISPLAY  –  Send framebuffer to display
 * ══════════════════════════════════════════════════════════════════════ */

/**
 * Full refresh: write to RAM 0x26 (previous) + 0x24 (current), then update.
 * Matches GxEPD2 clearScreen() / writeImageForFullRefresh() pattern.
 */
esp_err_t epd_display(const uint8_t *buf)
{
    if (buf == NULL) return ESP_ERR_INVALID_ARG;

    epd_set_ram_area(0, 0, EPD_WIDTH, EPD_HEIGHT);

    epd_write_cmd(0x26);   /* set previous */
    epd_write_data_buf(buf, EPD_ARRAY);

    epd_write_cmd(0x24);   /* set current */
    epd_write_data_buf(buf, EPD_ARRAY);

    return epd_update_full();
}

/** Fast refresh display – same as epd_display, GxEPD2 handles speed in update. */
esp_err_t epd_display_fast(const uint8_t *buf)
{
    return epd_display(buf);  /* s_use_fast flag controls the update speed */
}

/** Clear to white – GxEPD2 clearScreen(0xFF). */
esp_err_t epd_clear_white(void)
{
    uint8_t *buf = heap_caps_malloc(EPD_ARRAY, MALLOC_CAP_DMA);
    if (!buf) return ESP_ERR_NO_MEM;
    memset(buf, 0xFF, EPD_ARRAY);

    epd_set_ram_area(0, 0, EPD_WIDTH, EPD_HEIGHT);

    epd_write_cmd(0x26);
    epd_write_data_buf(buf, EPD_ARRAY);
    epd_write_cmd(0x24);
    epd_write_data_buf(buf, EPD_ARRAY);

    heap_caps_free(buf);
    return epd_update_full();
}

/** Clear to black – GxEPD2 clearScreen(0x00). */
esp_err_t epd_clear_black(void)
{
    uint8_t *buf = heap_caps_malloc(EPD_ARRAY, MALLOC_CAP_DMA);
    if (!buf) return ESP_ERR_NO_MEM;
    memset(buf, 0x00, EPD_ARRAY);

    epd_set_ram_area(0, 0, EPD_WIDTH, EPD_HEIGHT);

    epd_write_cmd(0x26);
    epd_write_data_buf(buf, EPD_ARRAY);
    epd_write_cmd(0x24);
    epd_write_data_buf(buf, EPD_ARRAY);

    heap_caps_free(buf);
    return epd_update_full();
}

/* ══════════════════════════════════════════════════════════════════════
 *  COLOR (BWR) DISPLAY  –  Tri-color full refresh
 *  Red always requires a full refresh, there is no partial mode for it.
 * ══════════════════════════════════════════════════════════════════════ */

/**
 * Color full refresh: write B/W (0x24) + Red (0x26), then update.
 * In the red buffer, 1=red, 0=not-red (opposite polarity from B/W).
 * Call epd_init_color() or epd_init_color_fast() before using this function.
 */
esp_err_t epd_display_color(const uint8_t *bw_buf, const uint8_t *red_buf)
{
    if (bw_buf == NULL || red_buf == NULL) return ESP_ERR_INVALID_ARG;

    epd_set_ram_area(0, 0, EPD_WIDTH, EPD_HEIGHT);

    epd_write_cmd(0x24);   /* B/W buffer: 1=white, 0=black */
    epd_write_data_buf(bw_buf, EPD_ARRAY);

    epd_write_cmd(0x26);   /* Red buffer: 1=red, 0=not-red */
    epd_write_data_buf(red_buf, EPD_ARRAY);

    return epd_update_full_color();
}

/**
 * Display red-only image. Writes black to B/W (0x24) and red_buf to 0x26.
 * Red areas show red; non-red areas show black.
 * Call epd_init_color() or epd_init_color_fast() before using this function.
 */
esp_err_t epd_display_red(const uint8_t *red_buf)
{
    if (red_buf == NULL) return ESP_ERR_INVALID_ARG;

    epd_set_ram_area(0, 0, EPD_WIDTH, EPD_HEIGHT);

    /* Fill B/W buffer with black (0x00) so red shows as red, not white */
    uint8_t *black_buf = heap_caps_malloc(EPD_ARRAY, MALLOC_CAP_DMA);
    if (!black_buf) return ESP_ERR_NO_MEM;
    memset(black_buf, 0x00, EPD_ARRAY);

    epd_write_cmd(0x24);
    epd_write_data_buf(black_buf, EPD_ARRAY);
    heap_caps_free(black_buf);

    epd_write_cmd(0x26);   /* Red buffer: 1=red, 0=not-red */
    epd_write_data_buf(red_buf, EPD_ARRAY);

    return epd_update_full_color();
}

/**
 * Clear screen in color mode.
 * bw_val:  0xFF=white, 0x00=black
 * red_val: 0x00=not-red, 0xFF=all-red
 */
esp_err_t epd_clear_color(uint8_t bw_val, uint8_t red_val)
{
    uint8_t *bw_buf = heap_caps_malloc(EPD_ARRAY, MALLOC_CAP_DMA);
    uint8_t *red_buf = heap_caps_malloc(EPD_ARRAY, MALLOC_CAP_DMA);
    if (!bw_buf || !red_buf) {
        if (bw_buf) heap_caps_free(bw_buf);
        if (red_buf) heap_caps_free(red_buf);
        return ESP_ERR_NO_MEM;
    }
    memset(bw_buf, bw_val, EPD_ARRAY);
    memset(red_buf, red_val, EPD_ARRAY);

    epd_set_ram_area(0, 0, EPD_WIDTH, EPD_HEIGHT);
    epd_write_cmd(0x24);
    epd_write_data_buf(bw_buf, EPD_ARRAY);
    epd_write_cmd(0x26);
    epd_write_data_buf(red_buf, EPD_ARRAY);

    heap_caps_free(bw_buf);
    heap_caps_free(red_buf);

    return epd_update_full_color();
}

/* ══════════════════════════════════════════════════════════════════════
 *  PARTIAL REFRESH
 * ══════════════════════════════════════════════════════════════════════ */

/**
 * Set base map for partial refresh – writes both buffers, full update.
 * Matches GxEPD2 writeScreenBufferAgain() + refresh(false) pattern.
 */
esp_err_t epd_set_basemap(const uint8_t *buf)
{
    if (buf == NULL) return ESP_ERR_INVALID_ARG;

    epd_set_ram_area(0, 0, EPD_WIDTH, EPD_HEIGHT);

    epd_write_cmd(0x26);
    epd_write_data_buf(buf, EPD_ARRAY);
    epd_write_cmd(0x24);
    epd_write_data_buf(buf, EPD_ARRAY);

    return epd_update_full();
}

/**
 * Partial refresh – GxEPD2 drawImage() pattern.
 * After updating the screen, copies current → previous (0x24 → 0x26)
 * so the next partial refresh can do a proper differential update.
 */
esp_err_t epd_display_part(int x_start, int y_start,
                           const uint8_t *buf,
                           int part_column, int part_line)
{
    if (buf == NULL) return ESP_ERR_INVALID_ARG;

    /* Align to byte boundary */
    int w = part_line;
    w += x_start % 8;
    if (w % 8 > 0) w += 8 - w % 8;
    int x = x_start - (x_start % 8);

    epd_set_ram_area(x, y_start, w, part_column);

    /* Write current buffer (0x24) */
    epd_write_cmd(0x24);
    epd_write_data_buf(buf, part_column * part_line / 8);

    /* Trigger partial refresh */
    esp_err_t ret = epd_update_part();
    if (ret != ESP_OK) return ret;

    /* Sync previous buffer (0x26) with current so the next differential
     * update compares correctly. Without this, the controller may fall
     * back to a slow full-refresh path. */
    epd_set_ram_area(x, y_start, w, part_column);
    epd_write_cmd(0x26);
    epd_write_data_buf(buf, part_column * part_line / 8);

    return ESP_OK;
}

/**
 * Full-screen partial refresh – writes current (0x24), refreshes, then
 * syncs previous (0x26) for correct differential updates next time.
 */
esp_err_t epd_display_part_all(const uint8_t *buf)
{
    if (buf == NULL) return ESP_ERR_INVALID_ARG;

    epd_set_ram_area(0, 0, EPD_WIDTH, EPD_HEIGHT);

    /* Write current buffer (0x24) */
    epd_write_cmd(0x24);
    epd_write_data_buf(buf, EPD_ARRAY);

    esp_err_t ret = epd_update_part();
    if (ret != ESP_OK) return ret;

    /* Sync previous buffer (0x26) with current for next differential update */
    epd_set_ram_area(0, 0, EPD_WIDTH, EPD_HEIGHT);
    epd_write_cmd(0x26);
    epd_write_data_buf(buf, EPD_ARRAY);

    return ESP_OK;
}

/* ══════════════════════════════════════════════════════════════════════
 *  DEEP SLEEP
 * ══════════════════════════════════════════════════════════════════════ */

esp_err_t epd_sleep(void)
{
    ESP_LOGI(TAG, "Deep sleep (hibernate)");
    esp_err_t ret = epd_power_off();
    epd_write_cmd(0x10);   /* deep sleep mode */
    epd_write_data(0x01);  /* enter deep sleep */
    vTaskDelay(pdMS_TO_TICKS(100));
    return ret;
}

/* ══════════════════════════════════════════════════════════════════════
 *  FRAMEBUFFER HELPERS
 * ══════════════════════════════════════════════════════════════════════ */

void epd_set_pixel(uint8_t *buf, int x, int y, bool black)
{
    if (!buf || x < 0 || x >= EPD_WIDTH || y < 0 || y >= EPD_HEIGHT) return;

    int byte_idx = y * (EPD_WIDTH / 8) + (x / 8);
    uint8_t bit_mask = 0x80 >> (x % 8);

    if (black) {
        buf[byte_idx] &= ~bit_mask;   /* 0 = black */
    } else {
        buf[byte_idx] |= bit_mask;    /* 1 = white */
    }
}

void epd_draw_char(uint8_t *buf, char ch, int x, int y, int scale, bool black)
{
    if (ch < FONT8X8_FIRST_CHAR || ch > FONT8X8_LAST_CHAR) ch = ' ';
    const uint8_t *glyph = font8x8[ch - FONT8X8_FIRST_CHAR];

    for (int row = 0; row < FONT8X8_CHAR_H; row++) {
        uint8_t line = glyph[row];
        for (int col = 0; col < FONT8X8_CHAR_W; col++) {
            bool pixel_on = (line >> (7 - col)) & 1;
            bool draw_black = pixel_on ? black : !black;
            for (int sy = 0; sy < scale; sy++) {
                for (int sx = 0; sx < scale; sx++) {
                    epd_set_pixel(buf,
                                  x + col * scale + sx,
                                  y + row * scale + sy,
                                  draw_black);
                }
            }
        }
    }
}

void epd_draw_string(uint8_t *buf, const char *str, int x, int y, int scale, bool black)
{
    int cursor_x = x;
    int char_w = FONT8X8_CHAR_W * scale;

    while (*str) {
        epd_draw_char(buf, *str, cursor_x, y, scale, black);
        cursor_x += char_w;
        str++;
    }
}

/* ── Red framebuffer helpers ──────────────────────────────────────────
 * In the red buffer (0x26): 1=red, 0=not-red.
 * This is opposite polarity from the B/W buffer where 1=white, 0=black. */

void epd_set_pixel_red(uint8_t *buf, int x, int y, bool red)
{
    if (!buf || x < 0 || x >= EPD_WIDTH || y < 0 || y >= EPD_HEIGHT) return;

    int byte_idx = y * (EPD_WIDTH / 8) + (x / 8);
    uint8_t bit_mask = 0x80 >> (x % 8);

    if (red) {
        buf[byte_idx] |= bit_mask;    /* 1 = red */
    } else {
        buf[byte_idx] &= ~bit_mask;   /* 0 = not-red */
    }
}

void epd_draw_char_red(uint8_t *buf, char ch, int x, int y, int scale, bool red)
{
    if (ch < FONT8X8_FIRST_CHAR || ch > FONT8X8_LAST_CHAR) ch = ' ';
    const uint8_t *glyph = font8x8[ch - FONT8X8_FIRST_CHAR];

    for (int row = 0; row < FONT8X8_CHAR_H; row++) {
        uint8_t line = glyph[row];
        for (int col = 0; col < FONT8X8_CHAR_W; col++) {
            bool pixel_on = (line >> (7 - col)) & 1;
            bool draw_red = pixel_on ? red : !red;
            for (int sy = 0; sy < scale; sy++) {
                for (int sx = 0; sx < scale; sx++) {
                    epd_set_pixel_red(buf,
                                      x + col * scale + sx,
                                      y + row * scale + sy,
                                      draw_red);
                }
            }
        }
    }
}

void epd_draw_string_red(uint8_t *buf, const char *str, int x, int y, int scale, bool red)
{
    int cursor_x = x;
    int char_w = FONT8X8_CHAR_W * scale;

    while (*str) {
        epd_draw_char_red(buf, *str, cursor_x, y, scale, red);
        cursor_x += char_w;
        str++;
    }
}
