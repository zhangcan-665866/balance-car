#pragma once
#include "Balance.h"

/* 枚举把运行状态写成名字。在调试器中观察 car.state 即可知道程序在哪一步。 */
typedef enum {
    IMU_LOST, CALIBRATING, CONFIG_REQUIRED, READY, RUNNING,
    STOPPED, FALLEN, TIMING_FAULT,
} CarState;

typedef struct {
    CarState state;
    uint8_t calibrated, verified, plot;
    uint16_t samples;               // 静止校准已累积的样本数
    float ratio, gyroBias;

} Car;

extern Car car;
void Car_Init(float ratio, uint8_t verified);
void Car_Stop(CarState reason);
void Car_Sample(const Sample *s, uint32_t dtMs);
const char *Car_Status(void);
