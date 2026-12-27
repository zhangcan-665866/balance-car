#pragma once
/* 只模拟第一课用到的高低电平。这里的变量在电脑内存中，不能用来操作硬件。 */
#include <stdint.h>
typedef struct { uint16_t input, output, initialized; } GPIO_TypeDef;
typedef struct { uint16_t GPIO_Pin; int GPIO_Mode, GPIO_Speed; } GPIO_InitTypeDef;
extern GPIO_TypeDef portA, portB, portC;
#define GPIOA (&portA)
#define GPIOB (&portB)
#define GPIOC (&portC)
#define KEY1_PIN (1u << 4)
#define KEY2_PIN (1u << 5)
#define KEY3_PIN (1u << 0)
#define KEY4_PIN (1u << 1)
#define LED_PIN (1u << 13)
enum { RCC_APB2Periph_GPIOA=4, RCC_APB2Periph_GPIOB=8, RCC_APB2Periph_GPIOC=16,
       ENABLE=1, GPIO_Mode_IPU=0x48, GPIO_Mode_Out_PP=0x10, GPIO_Speed_2MHz=2, Bit_RESET=0 };
void RCC_APB2PeriphClockCmd(unsigned mask, int enable);
void GPIO_StructInit(GPIO_InitTypeDef *cfg);
void GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *cfg);
void GPIO_SetBits(GPIO_TypeDef *port, uint16_t pins);
void GPIO_ResetBits(GPIO_TypeDef *port, uint16_t pins);
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef *port, uint16_t pin);
void KeyLED_Init(void);
uint8_t Key_Read(void);
void LED_Set(uint8_t on);
