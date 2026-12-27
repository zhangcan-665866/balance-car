// 编码器模块（测速/定时器计数）：初始化左右轮编码器，读取有符号计数增量供速度环使用。
#include "Board.h"

/* 编码器的 A/B 两路脉冲有先后顺序，定时器自己判断方向并加减计数。
 * 不需要在 while 循环里一次次手工读取电平。 */
static void Setup(TIM_TypeDef *timer)
{
    TIM_TimeBaseInitTypeDef base;
    TIM_TimeBaseStructInit(&base);
    base.TIM_Period = 65535;
    base.TIM_Prescaler = 0;
    TIM_TimeBaseInit(timer, &base);
    // TI12 表示同时使用两路输入的边沿。11 脉冲/电机轴转 → 44 计数/转。
    TIM_EncoderInterfaceConfig(timer, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_SetCounter(timer, 0);
    TIM_Cmd(timer, ENABLE);
}

static uint16_t lastL, lastR;
void Encoder_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM3, ENABLE);
    GPIO_InitTypeDef io;
    GPIO_StructInit(&io);
    io.GPIO_Mode = GPIO_Mode_IPU;
    io.GPIO_Pin = ENC_L | ENC_R;
    GPIO_Init(GPIOA, &io);
    lastL = lastR = 0;
    Setup(TIM2); // J6 左
    Setup(TIM3); // J7 右
}

int16_t Encoder_Delta(TIM_TypeDef *timer)
{
    // 选上次读数的地址。*last 就是这次要更新的那个变量。
    uint16_t *last = (timer == TIM2) ? &lastL : &lastR;
    uint16_t now = TIM_GetCounter(timer);
    uint16_t d = (uint16_t)(now - *last);
    *last = now;  // 不清零硬件计数器，读取期间的新脉冲留给下一次
    // 例：65534 → 1 是 +3。要求两次读取间位移绝对值小于 32768。
    return d < 32768u ? (int16_t)d : (int16_t)((int32_t)d - 65536);
}
