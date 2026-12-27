#pragma once
#include "Balance.h"

/* 枚举把运行状态写成名字。在调试器中观察 car.state 即可知道程序在哪一步。 */
typedef enum {
    IMU_LOST, CALIBRATING, CONFIG_REQUIRED, READY, RUNNING,
    STOPPED, FALLEN, TIMING_FAULT,
    STALL_LEFT, STALL_RIGHT, HIGH_OUTPUT, TRIAL_END, TRIAL_TILT
} CarState;

typedef struct {
    CarState state;
    uint8_t calibrated, verified, page, plot;
    uint16_t samples;               // 静止校准已累积的样本数
    float ratio, gyroBias;
    int16_t leftDelta, rightDelta;  // 最近 50 ms 左右轮的原始脉冲增量
    int32_t leftTotal, rightTotal;  // 低速手转测减速比用，可取两次读数之差
    float leftSpeed, rightSpeed;    // 轮轴转/秒，按实测符号修正
    int16_t leftPWM, rightPWM;      // 送到驱动的有符号占空比
    uint32_t lastStick;
} Car;

extern Car car;
void Car_Init(float ratio, uint8_t verified);
void Car_Stop(CarState reason);
void Car_Key(uint8_t key, uint32_t now);
void Car_Sample(const Sample *s, uint32_t now, uint32_t dtMs);
void Car_Wheels(int16_t dl, int16_t dr, uint32_t dtMs);
const char *Car_Status(void);
