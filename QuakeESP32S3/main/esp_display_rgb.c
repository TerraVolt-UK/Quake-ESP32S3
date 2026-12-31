/**
 * @file esp_display_rgb.c
 * @brief Display backend for the Guition ESP32-S3-4848S040: a 480x480 ST7701S
 * panel scanned out continuously by the esp_lcd RGB peripheral, replacing the
 * SPI push driver of the small panels (esp_display.c).
 *
 * The game delivers 320-wide RGB565 lines (palette output already byte-swapped
 * for the SPI panels). This backend nearest-neighbor scales them to the panel:
 * every input pair becomes an output triple (320 -> 480 horizontally) and every
 * line is written twice (240 -> 480 vertically), filling the whole square panel
 * with the correct aspect-tolerant geometry, while un-swapping the bytes into
 * little-endian memory order for the scanout hardware.
 *
 * The frame buffer lives in PSRAM; the DMA streams from two small bounce
 * buffers in internal SRAM. This is the Espressif-documented mitigation for
 * PSRAM starvation starving the scanout FIFO, which on this exact panel can
 * latch a permanent horizontal shift (observed and patched in the GuitionOS
 * firmware). The bounce copy also makes cache coherency a non-issue: every
 * byte reaches the bounce buffers through the CPU.
 *
 * Possible v2 optimization: CONFIG with no_fb + on_bounce_empty to convert
 * indexed pixels straight into the bounce buffers, eliminating the PSRAM
 * frame buffer and one full copy pass — at the cost of doing the conversion
 * in ISR context. The simple path first.
 *
 *  This program is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU General Public License
 *  as published by the Free Software Foundation; either version 2
 *  of the License, or (at your option) any later version.
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "display.h"
#include "board_config.h"

#if DISPLAY_CONTROLLER == DISPLAY_CONTROLLER_RGB_ST7701

#define TAG                 "display-rgb"

// ------- ST7701S register initialization (3-wire SPI, bit-banged) ----------
// The sequence is the panel manufacturer's, carried verbatim from the working
// GuitionOS firmware (lvgl_micropython st7701 type-9 init). It runs once at
// boot; GPIO47/48 are then handed to the SD card driver.

static void spi3WriteBit(int bit)
{
    gpio_set_level(ST7701_PIN_SDA, bit);
    gpio_set_level(ST7701_PIN_SCL, 0);
    gpio_set_level(ST7701_PIN_SCL, 1);
}

static void spi3WriteByte(uint8_t dc, uint8_t data)
{
    spi3WriteBit(dc);
    for (int i = 7; i >= 0; i--)
    {
        spi3WriteBit((data >> i) & 1);
    }
}

static void st7701Cmd(uint8_t cmd)
{
    gpio_set_level(ST7701_PIN_CS, 0);
    spi3WriteByte(0, cmd);
    gpio_set_level(ST7701_PIN_CS, 1);
}

static void st7701CmdParams(uint8_t cmd, const uint8_t *params, int len)
{
    gpio_set_level(ST7701_PIN_CS, 0);
    spi3WriteByte(0, cmd);
    for (int i = 0; i < len; i++)
    {
        spi3WriteByte(1, params[i]);
    }
    gpio_set_level(ST7701_PIN_CS, 1);
}

#define ST7701_INIT_CMD(cmd, ...)                                   \
    do                                                              \
    {                                                               \
        static const uint8_t params[] = { __VA_ARGS__ };            \
        st7701CmdParams(cmd, params, sizeof(params));               \
    } while (0)

static void st7701Init(void)
{
    gpio_config_t io = { 0 };
    io.mode = GPIO_MODE_OUTPUT;
    io.pin_bit_mask = (1ULL << ST7701_PIN_CS) | (1ULL << ST7701_PIN_SCL) | (1ULL << ST7701_PIN_SDA);
    gpio_config(&io);
    gpio_set_level(ST7701_PIN_CS, 1);
    gpio_set_level(ST7701_PIN_SCL, 1);

    ST7701_INIT_CMD(0xFF, 0x77, 0x01, 0x00, 0x00, 0x10);
    ST7701_INIT_CMD(0xC0, 0x3B, 0x00);
    ST7701_INIT_CMD(0xC1, 0x0D, 0x02);
    ST7701_INIT_CMD(0xC2, 0x31, 0x05);
    ST7701_INIT_CMD(0xCD, 0x00);            // changed by manufacturer
    // positive voltage gamma control
    ST7701_INIT_CMD(0xB0, 0x00, 0x11, 0x18, 0x0E, 0x11, 0x06, 0x07, 0x08,
                    0x07, 0x22, 0x04, 0x12, 0x0F, 0xAA, 0x31, 0x18);
    // negative voltage gamma control
    ST7701_INIT_CMD(0xB1, 0x00, 0x11, 0x19, 0x0E, 0x12, 0x07, 0x08, 0x08,
                    0x08, 0x22, 0x04, 0x11, 0x11, 0xA9, 0x32, 0x18);
    // page 1
    ST7701_INIT_CMD(0xFF, 0x77, 0x01, 0x00, 0x00, 0x11);
    ST7701_INIT_CMD(0xB0, 0x60);            // Vop = 4.7375 V
    ST7701_INIT_CMD(0xB1, 0x32);            // VCOM = 32
    ST7701_INIT_CMD(0xB2, 0x07);            // VGH = 15 V
    ST7701_INIT_CMD(0xB3, 0x80);
    ST7701_INIT_CMD(0xB5, 0x49);            // VGL = -10.17 V
    ST7701_INIT_CMD(0xB7, 0x85);
    ST7701_INIT_CMD(0xB8, 0x21);            // AVDD = 6.6 V, AVCL = -4.6 V
    ST7701_INIT_CMD(0xC1, 0x78);
    ST7701_INIT_CMD(0xC2, 0x78);
    ST7701_INIT_CMD(0xE0, 0x00, 0x1B, 0x02);
    ST7701_INIT_CMD(0xE1, 0x08, 0xA0, 0x00, 0x00, 0x07, 0xA0,
                    0x00, 0x00, 0x00, 0x44, 0x44);
    ST7701_INIT_CMD(0xE2, 0x11, 0x11, 0x44, 0x44, 0xED, 0xA0,
                    0x00, 0x00, 0xEC, 0xA0, 0x00, 0x00);
    ST7701_INIT_CMD(0xE3, 0x00, 0x00, 0x11, 0x11);
    ST7701_INIT_CMD(0xE4, 0x44, 0x44);
    ST7701_INIT_CMD(0xE5, 0x0A, 0xE9, 0xD8, 0xA0, 0x0C, 0xEB, 0xD8, 0xA0,
                    0x0E, 0xED, 0xD8, 0xA0, 0x10, 0xEF, 0xD8, 0xA0);
    ST7701_INIT_CMD(0xE6, 0x00, 0x00, 0x11, 0x11);
    ST7701_INIT_CMD(0xE7, 0x44, 0x44);
    ST7701_INIT_CMD(0xE8, 0x09, 0xE8, 0xD8, 0xA0, 0x0B, 0xEA, 0xD8, 0xA0,
                    0x0D, 0xEC, 0xD8, 0xA0, 0x0F, 0xEE, 0xD8, 0xA0);
    ST7701_INIT_CMD(0xEB, 0x02, 0x00, 0xE4, 0xE4, 0x88, 0x00, 0x40);
    ST7701_INIT_CMD(0xEC, 0x3C, 0x00);
    ST7701_INIT_CMD(0xED, 0xAB, 0x89, 0x76, 0x54, 0x02, 0xFF, 0xFF, 0xFF,
                    0xFF, 0xFF, 0xFF, 0x20, 0x45, 0x67, 0x98, 0xBA);
    // VAP & VAN
    ST7701_INIT_CMD(0xFF, 0x77, 0x01, 0x00, 0x00, 0x13);
    ST7701_INIT_CMD(0xE5, 0xE4);
    ST7701_INIT_CMD(0xFF, 0x77, 0x01, 0x00, 0x00, 0x00);
    ST7701_INIT_CMD(0x3A, 0x60);            // RGB666 interface, as the working firmware uses
    st7701Cmd(0x11);                        // sleep out
    vTaskDelay(pdMS_TO_TICKS(120));
    st7701Cmd(0x29);                        // display on
}

// ------------------------- RGB scanout panel -------------------------------

static esp_lcd_panel_handle_t panel;
static uint16_t *frameBuffer;
static int windowFirstLine;                 // first output line of the frame, in game lines
static int curLine;                         // next input line index within the window
static bool ready;

bool displayIsReady(void)
{
    return ready;
}

void displayInit(void)
{
    // the ST7701 setup bus shares GPIO47/48 with the SD card: the panel must
    // be configured before the SD driver claims the pins
    st7701Init();

    esp_lcd_rgb_panel_config_t cfg =
    {
        .clk_src = LCD_CLK_SRC_DEFAULT,
        .timings =
        {
            .pclk_hz = RGB_PCLK_HZ,
            .h_res = RGB_PANEL_WIDTH,
            .v_res = RGB_PANEL_HEIGHT,
            .hsync_pulse_width = RGB_HSYNC_PULSE,
            .hsync_back_porch = RGB_HSYNC_BACK,
            .hsync_front_porch = RGB_HSYNC_FRONT,
            .vsync_pulse_width = RGB_VSYNC_PULSE,
            .vsync_back_porch = RGB_VSYNC_BACK,
            .vsync_front_porch = RGB_VSYNC_FRONT,
            .flags =
            {
                .pclk_active_neg = RGB_PCLK_NEG,
            },
        },
        .data_width = 16,
        .bits_per_pixel = 16,
        .num_fbs = 1,
        .bounce_buffer_size_px = RGB_PANEL_WIDTH * RGB_BOUNCE_LINES,
        .dma_burst_size = 64,
        .hsync_gpio_num = RGB_PIN_HSYNC,
        .vsync_gpio_num = RGB_PIN_VSYNC,
        .de_gpio_num = RGB_PIN_DE,
        .pclk_gpio_num = RGB_PIN_PCLK,
        .disp_gpio_num = -1,
        .data_gpio_nums =
        {
            RGB_PIN_DATA0, RGB_PIN_DATA1, RGB_PIN_DATA2, RGB_PIN_DATA3,
            RGB_PIN_DATA4, RGB_PIN_DATA5, RGB_PIN_DATA6, RGB_PIN_DATA7,
            RGB_PIN_DATA8, RGB_PIN_DATA9, RGB_PIN_DATA10, RGB_PIN_DATA11,
            RGB_PIN_DATA12, RGB_PIN_DATA13, RGB_PIN_DATA14, RGB_PIN_DATA15,
        },
        .flags =
        {
            .fb_in_psram = 1,
        },
    };
    esp_err_t err = esp_lcd_new_rgb_panel(&cfg, &panel);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "rgb panel creation failed: %s", esp_err_to_name(err));
        return;
    }
    err = esp_lcd_panel_init(panel);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "rgb panel init failed: %s", esp_err_to_name(err));
        return;
    }
    void *fb = NULL;
    esp_lcd_rgb_panel_get_frame_buffer(panel, 1, &fb);
    frameBuffer = (uint16_t *) fb;
    memset(frameBuffer, 0, RGB_PANEL_WIDTH * RGB_PANEL_HEIGHT * sizeof(uint16_t));
    ready = true;
    ESP_LOGI(TAG, "ST7701S scanout running, frame buffer %d bytes at %p",
             RGB_PANEL_WIDTH * RGB_PANEL_HEIGHT * (int) sizeof(uint16_t), fb);
}

// --------------------- display.h pixel feed interface ----------------------

void displaySetWindow(int firstLine, int numLines)
{
    (void) numLines;
    windowFirstLine = firstLine;
    curLine = 0;
}

// 1.5x horizontal nearest neighbor: every input pair (a, b) becomes the
// output triple (a, a, b); the palette output is byte-swapped for the SPI
// panels, so un-swap into little-endian memory order for the scanout.
static inline uint16_t le(uint16_t p)
{
    return (uint16_t) ((p >> 8) | (p << 8));
}

static void expandLine(const uint16_t *src, uint16_t *dst)
{
    for (int i = 0; i < LCD_WIDTH; i += 2)
    {
        uint16_t a = le(src[i]);
        uint16_t b = le(src[i + 1]);
        dst[0] = a;
        dst[1] = a;
        dst[2] = b;
        dst += 3;
    }
}

void displaySendPixels(const uint16_t *data, size_t numPixels, bool last)
{
    (void) last;
    if (!ready || !frameBuffer)
    {
        return;
    }
    int lines = numPixels / LCD_WIDTH;
    for (int l = 0; l < lines; l++)
    {
        int gameLine = windowFirstLine + curLine;
        int outRow = gameLine * 2;      // 240 game lines -> 480 panel rows
        if (outRow + 1 < RGB_PANEL_HEIGHT)
        {
            uint16_t *row = frameBuffer + outRow * RGB_PANEL_WIDTH;
            expandLine(data + l * LCD_WIDTH, row);
            memcpy(row + RGB_PANEL_WIDTH, row, RGB_PANEL_WIDTH * sizeof(uint16_t));
        }
        curLine++;
    }
}

int displayWaitOne(void)
{
    return 0;       // the copy in displaySendPixels is synchronous
}

void displayWaitAll(void)
{
}
#endif // DISPLAY_CONTROLLER == DISPLAY_CONTROLLER_RGB_ST7701
