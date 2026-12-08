# 4.2" black/white/red e-paper driver for ESP-IDF

Driver for 400 x 300 e-paper panels with the SSD1683 controller, with support for red.

Tested with the WeAct Studio 4.2" black/white/red module on an ESP32-C3, with ESP-IDF v6.0.2.

All the modifications made to the original library (see [Credits](#credits) are LLM-generated.

## Refresh modes

Times measured on the WeAct module at room temperature:

| Init function | Display function | Time | Notes |
|---|---|---|---|
| `epd_init_color()` | `epd_display_color()` | 19.5 s | Best red |
| `epd_init_color_fast()` | `epd_display_color()` | 10.1 s | Red is darker |
| `epd_init_fast()` | `epd_display_fast()` | 10.1 s | Black and white only |

Partial refresh (`epd_display_part()`, `epd_display_part_all()`) comes from the original driver and is meant for black/white panels. On the WeAct black/white/red module it takes 9 s, washes out the black and erases the red.

## Wiring

The pins are chosen by your application, in the `epd_config_t` given to `epd_spi_init()`. The example uses these on an ESP32-C3:

| Panel | `epd_config_t` field | Pin in the example |
|---|---|---|
| SDA (MOSI) | `mosi` | GPIO7 |
| SCL (SCLK) | `sclk` | GPIO6 |
| CS | `cs` | GPIO10 |
| D/C | `dc` | GPIO20 |
| RES (RST) | `rst` | GPIO21 |
| BUSY | `busy` | GPIO9 |


## Usage

Clone this repository into the `components/` folder of your ESP-IDF project, then:

```c
#include <string.h>
#include "epd_gdey042t81.h"

static uint8_t bw[EPD_ARRAY];    // 1 = white, 0 = black
static uint8_t red[EPD_ARRAY];   // 1 = red, has priority over bw

void app_main(void)
{
    memset(bw, 0xFF, sizeof(bw));
    memset(red, 0x00, sizeof(red));
    epd_draw_string(bw, "HELLO", 10, 10, 4, true);
    epd_draw_string_red(red, "WORLD", 10, 60, 4, true);

    const epd_config_t config = {
        .host = SPI2_HOST,
        .mosi = GPIO_NUM_7,
        .sclk = GPIO_NUM_6,
        .cs   = GPIO_NUM_10,
        .dc   = GPIO_NUM_20,
        .rst  = GPIO_NUM_21,
        .busy = GPIO_NUM_9,
    };
    ESP_ERROR_CHECK(epd_spi_init(&config));   // once, at startup

    ESP_ERROR_CHECK(epd_init_color());        // wakes the panel
    epd_display_color(bw, red);               // returns when the refresh is finished
    epd_sleep();                              // the image stays on screen
}
```

The built-in font only has uppercase letters, digits and basic punctuation.

## Example

[`examples/bwr_demo`](examples/bwr_demo) shows one screen per refresh mode, with text, shapes and a small dashboard:

```bash
cd examples/bwr_demo
idf.py set-target esp32c3
idf.py build flash monitor
```

## Credits

- Based on [antunesls/esp32-despi_co02](https://github.com/antunesls/esp32-despi_co02) v0.0.2, a driver for the black/white GDEY042T81 panel. This version adds red, the fast color refresh, refresh timeouts and a new example.
- The panel command sequences come from [GxEPD2](https://github.com/ZinggJM/GxEPD2) by Jean-Marc Zingg.
- The [WeAct Studio e-paper examples](https://github.com/WeActStudio/WeActStudio.EpaperModule) were also used as a reference.
