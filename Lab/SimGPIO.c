#include "SimGPIO.h"
#include <assert.h>

GPIO_TypeDef portA, portB, portC;
static unsigned clocks;
void RCC_APB2PeriphClockCmd(unsigned mask, int enable)
{
    if (enable) clocks |= mask;
    else clocks &= ~mask;
}
void GPIO_StructInit(GPIO_InitTypeDef *cfg)
{
    cfg->GPIO_Pin = 0xffff;
    cfg->GPIO_Mode = 4;
    cfg->GPIO_Speed = 2;
}
void GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *cfg)
{
    unsigned clock = port == GPIOA ? 4u : port == GPIOB ? 8u : 16u;
    assert(clocks & clock);
    port->initialized |= cfg->GPIO_Pin;
    if (cfg->GPIO_Mode == GPIO_Mode_IPU) port->input |= cfg->GPIO_Pin;
}
void GPIO_SetBits(GPIO_TypeDef *port, uint16_t pins) { port->output |= pins; }
void GPIO_ResetBits(GPIO_TypeDef *port, uint16_t pins) { port->output &= ~pins; }
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef *port, uint16_t pin)
{
    assert(port->initialized & pin);
    return (port->input & pin) != 0;
}
