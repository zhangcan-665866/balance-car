#pragma once
/* R4 的固定接线。右边 GPIO_Pin_n 表示第 n 位为 1 的掩码，不能直接写整数 n。
 * 例如 GPIO_Pin_4 是 0x0010。GPIOA 是指向 A 组硬件寄存器的指针。
 * 端口和定时器通道由 PCB 决定，换线时还得检查外设复用表。 */
#include "stm32f10x.h"
#define KEY1_PIN GPIO_Pin_4  // PA4，SW1 按下接地
#define KEY2_PIN GPIO_Pin_5  // PA5
#define KEY3_PIN GPIO_Pin_0  // PB0
#define KEY4_PIN GPIO_Pin_1  // PB1
#define LED_PIN  GPIO_Pin_13 // PC13，仅假设核心板有低电平点亮的用户灯
#define AIN1 GPIO_Pin_12     // PB12，左轮
#define AIN2 GPIO_Pin_13
#define BIN1 GPIO_Pin_14     // PB14，右轮
#define BIN2 GPIO_Pin_15
#define STBY GPIO_Pin_10     // PB10 经 R11、SW5 到 TB6612
#define PWMA GPIO_Pin_8      // PA8 = TIM1_CH1
#define PWMB GPIO_Pin_9      // PA9 = TIM1_CH2
#define ENC_L (GPIO_Pin_0 | GPIO_Pin_1)  // PA0/1 = TIM2_CH1/2
#define ENC_R (GPIO_Pin_6 | GPIO_Pin_7)  // PA6/7 = TIM3_CH1/2
#define SCL_PIN GPIO_Pin_6   // PB6，J10 和 J11 共用
#define SDA_PIN GPIO_Pin_7   // PB7
#define IMU_INT GPIO_Pin_11  // PB11，预留，本工程定时读取
#define UART_TX GPIO_Pin_2   // PA2，USART2_TX
#define UART_RX GPIO_Pin_3   // PA3，USART2_RX，JP3 选择来源
/* PA13、PA14 专供 SWD 调试，不重映射。 */

void KeyLED_Init(void);
uint8_t Key_Read(void);
void LED_Set(uint8_t on);
void Motor_Lock(void);
void Motor_Init(void);
void Motor_Stop(void);
void Motor_Set(int16_t left, int16_t right);
void Encoder_Init(void);
int16_t Encoder_Delta(TIM_TypeDef *timer);
void Serial_Init(void);
void Serial_Poll(void);
void Serial_Send(const char *text);
void Clock_InitTick(void);
uint32_t Millis(void);
void Delay_us(uint32_t us);
void Bus_Init(void);
uint8_t Bus_Write(uint8_t addr, uint8_t reg, const uint8_t *data, uint8_t size);
uint8_t Bus_Read(uint8_t addr, uint8_t reg, uint8_t *data, uint8_t size);
uint8_t OLED_Init(void);
void OLED_Show(void);
uint8_t OLED_Step(void);
