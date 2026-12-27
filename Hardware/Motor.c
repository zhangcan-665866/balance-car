// 电机驱动模块（TB6612/PWM/方向/停机）：初始化驱动，设置左右轮输出并提供停机接口。
#include "Board.h"
#include "Config.h"
#include "Drive.h"

/* TB6612。先确保 STBY 为低，再配置方向和 PWM，防止初始化时误转。 */
void Motor_Lock(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_ResetBits(GPIOB, STBY | AIN1 | AIN2 | BIN1 | BIN2);
    GPIO_InitTypeDef cfg;
    GPIO_StructInit(&cfg);
    cfg.GPIO_Pin = STBY | AIN1 | AIN2 | BIN1 | BIN2;
    cfg.GPIO_Mode = GPIO_Mode_Out_PP;
    cfg.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &cfg);
}

void Motor_Init(void)
{
    Motor_Lock();
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_TIM1, ENABLE);
    GPIO_InitTypeDef cfg;
    GPIO_StructInit(&cfg);
    cfg.GPIO_Pin = PWMA | PWMB;
    cfg.GPIO_Mode = GPIO_Mode_AF_PP; // 复用推挽。由 TIM1 控制这两个脚
    cfg.GPIO_Speed = GPIO_Speed_10MHz;
    GPIO_Init(GPIOA, &cfg);

    TIM_TimeBaseInitTypeDef base;
    TIM_TimeBaseStructInit(&base);
    base.TIM_Prescaler = 3;   // 72 MHz / (3+1) = 18 MHz
    base.TIM_Period = 899;    // 计数 0..899，一周期 900 拍，即 20 kHz
    TIM_TimeBaseInit(TIM1, &base);

    TIM_OCInitTypeDef pwm;    // OC = Output Compare，输出比较
    TIM_OCStructInit(&pwm);
    pwm.TIM_OCMode = TIM_OCMode_PWM1;
    pwm.TIM_OutputState = TIM_OutputState_Enable;
    pwm.TIM_Pulse = 0;        // 初始比较值为零，占空比 0%
    TIM_OC1Init(TIM1, &pwm);
    TIM_OC2Init(TIM1, &pwm);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_Cmd(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE); // 高级定时器还需要主输出开关 MOE
}

void Motor_Stop(void)
{
    // 先让 TB6612 进入待机，再把方向与占空比归零。这里是滑行停机。
    GPIO_ResetBits(GPIOB, STBY);
    TIM_SetCompare1(TIM1, 0);
    TIM_SetCompare2(TIM1, 0);
    GPIO_ResetBits(GPIOB, AIN1 | AIN2 | BIN1 | BIN2);
}

void Motor_Set(int16_t left, int16_t right)
{
    // 只在 RUNNING 且完成一次有效采样后调用。车轮镜像安装，因此方向分别配置。
    Drive a = Drive_FromPercent(left * LEFT_MOTOR_SIGN);
    Drive b = Drive_FromPercent(right * RIGHT_MOTOR_SIGN);
    GPIO_WriteBit(GPIOB, AIN1, (BitAction)a.in1);
    GPIO_WriteBit(GPIOB, AIN2, (BitAction)a.in2);
    GPIO_WriteBit(GPIOB, BIN1, (BitAction)b.in1);
    GPIO_WriteBit(GPIOB, BIN2, (BitAction)b.in2);
    TIM_SetCompare1(TIM1, a.compare); // 左 PA8
    TIM_SetCompare2(TIM1, b.compare); // 右 PA9
    GPIO_SetBits(GPIOB, STBY);        // PB10 经过 SW5，最后一步才允许驱动
}
