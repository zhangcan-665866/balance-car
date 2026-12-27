#pragma once
#include <stdint.h>
#include "PID.h"

typedef struct { int16_t ax, ay, az, gx, gy, gz; } Sample;
uint8_t MPU_Init(void);
uint8_t MPU_Read(Sample *s);
extern PID_t AnglePID, SpeedPID, TurnPID;
extern float angle, angleAcc, angleGyro;
void Balance_Reset(void);
void Attitude_Update(const Sample *s, float bias, float seconds);
void Balance_Inner(int16_t *left, int16_t *right);
void Balance_Outer(float left, float right);
