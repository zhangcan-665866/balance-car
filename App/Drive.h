// 驱动换算模块（电机方向/PWM占空比）：将有符号百分比转换为方向位和定时器比较值。
#pragma once
#include <stdint.h>

/* 方向和占空比是两件事。比如 -25 表示反向、占空比 25%。
 * 与定时器解耦后，可以在电脑上先验证这些运算。 */
typedef struct {
    uint8_t in1, in2;
    uint16_t compare;
} Drive;

static inline Drive Drive_FromPercent(int16_t percent)
{
    if (percent > 100) percent = 100;
    if (percent < -100) percent = -100;
    Drive d;
    d.in1 = percent > 0;
    d.in2 = percent < 0;
    d.compare = (percent < 0 ? -percent : percent) * 9; // 900 拍 × 百分比
    return d;
}
