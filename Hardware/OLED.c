#include "Board.h"
#include "Config.h"
#include <string.h>
#include "Car.h"
#include "Text.h"

/* SSD1306 128×64。沿用江协 OLED_F6x8，每次只更新一个字符。
 * 一页是高度 8 像素的一行。每个字符 6 列，每列 1 字节。
 * 启动阶段清屏，运行时不反复整屏刷新，给同一条总线上的 MPU 留出时间。 */
extern const uint8_t OLED_F6x8[][6];
static char line[8][22];
static uint8_t page, col;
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
// 每行最多 21 个字符。显示值和实际运算值分开，防止刷新屏幕影响控制。
static void Row(int y, const char *label, float value)
{
    strcpy(line[y], label);
    Text_Add(line[y], sizeof line[y], value);
}
void OLED_Show(void)
{
    strcpy(line[0], "R4 ");
    strcat(line[0], Car_Status());
    if (!car.page) {
        Row(1, "Angle ", angle);
        Row(2, "GY bias ", car.gyroBias);
        Row(3, "L ticks ", car.leftDelta);
        Row(4, "R ticks ", car.rightDelta);
        Row(5, "PWM L ", car.leftPWM);
        Row(6, "PWM R ", car.rightPWM);
        if (car.calibrated) Row(7, "Speed ", (car.leftSpeed + car.rightSpeed)/2);
        else Row(7, "Cal % ", car.samples);
    } else {
        strcpy(line[1], "     P     I     D");
        PID_t *loop[] = {&AnglePID, &SpeedPID, &TurnPID};
        for (int i = 0; i < 3; i++) {
            char *row = line[i+2];
            row[0] = "AST"[i];   // A 角度，S 速度，T 转向
            row[1] = 0;
            float gains[] = {loop[i]->Kp, loop[i]->Ki, loop[i]->Kd};
            for (int k = 0; k < 3; k++) {
                strcat(row, " ");
                Text_Add(row, 22, gains[k]);
            }
        }
        Row(5, "Target ", AnglePID.Target);
        Row(6, "Speed ", SpeedPID.Target);
        Row(7, "Turn ", TurnPID.Target);
    }
}
uint8_t OLED_Step(void)
{
    char c = col < strlen(line[page]) ? line[page][col] : ' ';
    if (!Position(page, col * 6) ||
        !Bus_Write(OLED_ADDR, 0x40, OLED_F6x8[c - ' '], 6)) return 0;
    if (++col == 21) {
        col = 0;
        page = (page + 1) % 8;
    }
    return 1;
}
