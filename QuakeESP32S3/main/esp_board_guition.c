/**
 * @file esp_board_guition.c
 * @brief Guition ESP32-S3-4848S040 bring-up: GT911 touch on a direct I2C bus
 * (no GPIO expander, reset and interrupt unwired) and a plain GPIO backlight.
 * The ST7701S panel itself is initialized in esp_display_rgb.c; its setup bus
 * shares GPIO47/48 with the SD card, so display init must run before the SD
 * driver claims those pins.
 *
 *  This program is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU General Public License
 *  as published by the Free Software Foundation; either version 2
 *  of the License, or (at your option) any later version.
 */
#include "esp_board.h"
#include "board_config.h"

#if BOARD == BOARD_GUITION_4848
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "display.h"

#define TAG                     "board-guition"

#define I2C_FREQ_HZ             100000
#define GT911_I2C_FREQ_HZ       400000
#define GT911_ADDR              0x5D        // power-on default on this board (INT/RST unwired)
#define GT911_ADDR_ALT          0x14
#define GT911_REG_CONFIG_XMAX   0x8048
#define GT911_REG_PRODUCT_ID    0x8140
#define GT911_REG_STATUS        0x814E
#define GT911_REG_POINTS        0x814F      // first byte of each point is the track id
#define GT911_POINT_SIZE        8

static i2c_master_bus_handle_t i2cBus;
static i2c_master_dev_handle_t gt911;
static int touchMaxX, touchMaxY;

static esp_err_t gt911Read(uint16_t reg, uint8_t *data, size_t len)
{
    uint8_t addr[2] = { reg >> 8, reg & 0xFF };
    return i2c_master_transmit_receive(gt911, addr, 2, data, len, 50);
}

static esp_err_t gt911Write8(uint16_t reg, uint8_t value)
{
    uint8_t buf[3] = { reg >> 8, reg & 0xFF, value };
    return i2c_master_transmit(gt911, buf, 3, 50);
}

static void touchInit(void)
{
    uint8_t address = GT911_ADDR;
    if (i2c_master_probe(i2cBus, address, 100) != ESP_OK)
    {
        address = GT911_ADDR_ALT;
        if (i2c_master_probe(i2cBus, address, 100) != ESP_OK)
        {
            ESP_LOGE(TAG, "GT911 touch controller not found");
            return;
        }
    }
    i2c_device_config_t cfg =
    {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = GT911_I2C_FREQ_HZ,
    };
    if (i2c_master_bus_add_device(i2cBus, &cfg, &gt911) != ESP_OK)
    {
        ESP_LOGE(TAG, "GT911 device init failed");
        return;
    }
    char id[5] = { 0 };
    uint8_t res[4] = { 0 };
    gt911Read(GT911_REG_PRODUCT_ID, (uint8_t *) id, 4);
    gt911Read(GT911_REG_CONFIG_XMAX, res, 4);
    touchMaxX = res[0] | (res[1] << 8);
    touchMaxY = res[2] | (res[3] << 8);
    if (touchMaxX <= 0 || touchMaxY <= 0)
    {
        touchMaxX = TOUCH_NATIVE_WIDTH;
        touchMaxY = TOUCH_NATIVE_HEIGHT;
    }
    ESP_LOGI(TAG, "Touch controller GT%s at 0x%02x, %dx%d", id, address, touchMaxX, touchMaxY);
}

void boardInit(void)
{
    i2c_master_bus_config_t busCfg =
    {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = BOARD_I2C_SDA,
        .scl_io_num = BOARD_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&busCfg, &i2cBus));
    touchInit();
    // backlight stays off until the panel scanout runs (boardBacklightOn())
    gpio_config_t io = { 0 };
    io.mode = GPIO_MODE_OUTPUT;
    io.pin_bit_mask = 1ULL << DISPLAY_PIN_BACKLIGHT;
    gpio_config(&io);
    gpio_set_level(DISPLAY_PIN_BACKLIGHT, !DISPLAY_BACKLIGHT_ON_LEVEL);
}

void boardBacklightOn(void)
{
    gpio_set_level(DISPLAY_PIN_BACKLIGHT, DISPLAY_BACKLIGHT_ON_LEVEL);
}

void boardAudioCodecInit(void)
{
    // no codec: audio is either disabled or a plain I2S amplifier on the
    // opt-in pins, which needs no configuration
}

bool boardWakeButtonPressed(void)
{
    return false;
}

bool boardHasTouch(void)
{
    return gt911 != NULL;
}

int boardTouchRead(boardTouchPoint_t *points)
{
    uint8_t status;
    if (!gt911 || gt911Read(GT911_REG_STATUS, &status, 1) != ESP_OK || !(status & 0x80))
    {
        return -1;      // no new data
    }
    int n = status & 0x0F;
    if (n > BOARD_TOUCH_MAX_POINTS)
        n = BOARD_TOUCH_MAX_POINTS;
    uint8_t buf[BOARD_TOUCH_MAX_POINTS * GT911_POINT_SIZE];
    if (n && gt911Read(GT911_REG_POINTS, buf, n * GT911_POINT_SIZE) != ESP_OK)
    {
        n = -1;
    }
    gt911Write8(GT911_REG_STATUS, 0);
    for (int i = 0; i < n; i++)
    {
        const uint8_t *p = &buf[i * GT911_POINT_SIZE];
        int rx = p[1] | (p[2] << 8);
        int ry = p[3] | (p[4] << 8);
        // native 480x480 panel space -> 320x240 game space, same scaling the
        // display backend applies to the image (x * 2/3, y * 1/2)
        int x = rx * LCD_WIDTH / touchMaxX;
        int y = ry * LCD_HEIGHT / touchMaxY;
#if TOUCH_INVERT_X
        x = LCD_WIDTH - 1 - x;
#endif
#if TOUCH_INVERT_Y
        y = LCD_HEIGHT - 1 - y;
#endif
        if (x < 0) x = 0;
        if (x >= LCD_WIDTH) x = LCD_WIDTH - 1;
        if (y < 0) y = 0;
        if (y >= LCD_HEIGHT) y = LCD_HEIGHT - 1;
        points[i].id = p[0];
        points[i].x = x;
        points[i].y = y;
#if TOUCH_DEBUG
        ESP_LOGI(TAG, "touch %d: raw %d,%d -> %d,%d", p[0], rx, ry, x, y);
#endif
    }
    return n;
}
#endif // BOARD == BOARD_GUITION_4848
