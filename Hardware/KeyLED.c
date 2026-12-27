// 按键与指示灯模块（GPIO）：初始化按键输入和LED输出，并提供指示灯控制接口。
#include "Board.h"

/* 第一课。按键 SW1 的一端连 PA4，另一端接地。
 * 先开端口时钟，再填配置结构体，最后把配置写进硬件。 */
void KeyLED_Init(void)
{
    // RCC 是时钟控制外设。GPIOA/B/C 都挂在 APB2 总线上，| 把三个时钟的位合在一起。
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC, ENABLE);

    GPIO_InitTypeDef cfg;       // 在内存中创建一份配置表，此时还没有改变引脚
    GPIO_StructInit(&cfg);      // &cfg 取地址，让函数通过指针把默认值填进 cfg
    cfg.GPIO_Pin = KEY1_PIN | KEY2_PIN;
    cfg.GPIO_Mode = GPIO_Mode_IPU; // 上拉输入。松开读到 1，按下接地读到 0
    GPIO_Init(GPIOA, &cfg);     // 断点 A。实板 F11 看 GPIO_InitStruct->GPIO_Pin

    cfg.GPIO_Pin = KEY3_PIN | KEY4_PIN;
    GPIO_Init(GPIOB, &cfg);     // 同一份表可以复用，PA4 的配置已经写入硬件

    GPIO_SetBits(GPIOC, LED_PIN);       // 先预置高电平，避免切成输出时闪亮
    cfg.GPIO_Pin = LED_PIN;
    cfg.GPIO_Mode = GPIO_Mode_Out_PP;   // 推挽输出，能主动输出高或低
    cfg.GPIO_Speed = GPIO_Speed_2MHz;   // 输出驱动速度档位，和闪烁频率无关
    GPIO_Init(GPIOC, &cfg);
}

void LED_Set(uint8_t on)
{
    // 板载 LED 若接成低电平有效，输出 0 才亮。即便没装灯，也可以观察 key。
    if (on) GPIO_ResetBits(GPIOC, LED_PIN);
    else    GPIO_SetBits(GPIOC, LED_PIN);
}
