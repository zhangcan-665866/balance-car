/* 第一课。不接板也能 F5。F10 执行当前行，F11 进入函数。
 * 电脑用 SimGPIO.c 模拟电平，按键判断和点灯代码与实板共用 Hardware/KeyLED.c。
 * 此处的 assert(条件) 用于检查答案，条件为假时练习程序会中止。 */
#include "SimGPIO.h"
#include "CarTest.h"
#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "Drive.h"
void CheckKeys(void)
{
    KeyLED_Init();                  // 在这里按 F11，找到 GPIO_Init(GPIOA, &cfg)
    uint8_t key = Key_Read();       // 松开按键，刚初始化的 PA4 是高电平
    LED_Set(key == 1);
    assert(key == 0 && (portC.output & LED_PIN));

    portA.input &= ~KEY1_PIN;       // 模拟按下 SW1，只把第 4 位清零
    key = Key_Read();               // 先猜一猜 key，再按 F10
    LED_Set(key == 1);              // 断点：看 key、portA.input、portC.output
    assert(key == 1 && !(portC.output & LED_PIN));
    printf("SW1 down: key=%u, PC13=0\n", (unsigned)key);
    portA.input |= KEY1_PIN;        // 松开
    key = Key_Read();
    LED_Set(key == 1);
    assert(key == 0 && (portC.output & LED_PIN));
    printf("SW1 up:   key=%u, PC13=1\n", (unsigned)key);

    // 后面的内容可以下次再看。逐个测试按键 2、3、4。
    portA.input &= ~KEY2_PIN;
    assert(Key_Read() == 2);
    portA.input |= KEY2_PIN;
    portB.input &= ~KEY3_PIN;
    assert(Key_Read() == 3);
    portB.input |= KEY3_PIN;
    portB.input &= ~KEY4_PIN;
    assert(Key_Read() == 4);
    portB.input |= KEY4_PIN;

    return;
}
