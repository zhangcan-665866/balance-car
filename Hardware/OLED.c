// OLED显示初始化模块（SSD1306/I2C）：配置屏幕并清屏；显示刷新由 main.c 的 Draw 负责。
#include "Board.h"
#include "Config.h"
// SSD1306 初始化与清屏。分块刷新由 App/main.c 的 Draw 负责。
static uint8_t Position(uint8_t y, uint8_t x)
{
    uint8_t cmd[] = {0xB0 | y, 0x10 | (x >> 4), x & 15};
    return Bus_Write(OLED_ADDR, 0x00, cmd, sizeof cmd);
}
uint8_t OLED_Init(void)
{
    const uint8_t cmd[] = {0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0,0x40,0xA1,0xC8,
                           0xDA,0x12,0x81,0x7F,0xD9,0xF1,0xDB,0x30,0xA4,
                           0xA6,0x8D,0x14,0x20,2};
    if (!Bus_Write(OLED_ADDR, 0, cmd, sizeof cmd)) return 0;
    static const uint8_t zeros[128] = {0};
    for (int y = 0; y < 8; y++)
        if (!Position(y, 0) || !Bus_Write(OLED_ADDR, 0x40, zeros, 128)) return 0;
    const uint8_t on = 0xAF;
    return Bus_Write(OLED_ADDR, 0, &on, 1);
}
