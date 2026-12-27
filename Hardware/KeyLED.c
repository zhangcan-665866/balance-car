#ifdef PC_LAB
#include "SimGPIO.h" // 仅电脑练习，给同一份驱动提供虚拟引脚
#else
#include "Board.h"
#endif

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
    GPIO_Init(GPIOA, &cfg);     // 断点 A。实板 F11 看 GPIO_InitStruct->GPIO_Pin，电脑练习看 cfg->GPIO_Pin

    cfg.GPIO_Pin = KEY3_PIN | KEY4_PIN;
    GPIO_Init(GPIOB, &cfg);     // 同一份表可以复用，PA4 的配置已经写入硬件

    GPIO_SetBits(GPIOC, LED_PIN);       // 先预置高电平，避免切成输出时闪亮
    cfg.GPIO_Pin = LED_PIN;
    cfg.GPIO_Mode = GPIO_Mode_Out_PP;   // 推挽输出，能主动输出高或低
    cfg.GPIO_Speed = GPIO_Speed_2MHz;   // 输出驱动速度档位，和闪烁频率无关
    GPIO_Init(GPIOC, &cfg);
}

uint8_t Key_Read(void)
{
    // GPIO_ReadInputDataBit 读一个输入位。Bit_RESET 就是低电平。
    // 这里按住返回键号，松开返回 0。多个键同时按时优先 SW1，未做按次消抖。
    if (GPIO_ReadInputDataBit(GPIOA, KEY1_PIN) == Bit_RESET) return 1;
    if (GPIO_ReadInputDataBit(GPIOA, KEY2_PIN) == Bit_RESET) return 2;
    if (GPIO_ReadInputDataBit(GPIOB, KEY3_PIN) == Bit_RESET) return 3;
    if (GPIO_ReadInputDataBit(GPIOB, KEY4_PIN) == Bit_RESET) return 4;
    return 0;
}

void LED_Set(uint8_t on)
{
    // 板载 LED 若接成低电平有效，输出 0 才亮。即便没装灯，也可以观察 key。
    if (on) GPIO_ResetBits(GPIOC, LED_PIN);
    else    GPIO_SetBits(GPIOC, LED_PIN);
}
