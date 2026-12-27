#pragma once
#include "Car.h"

// 只供 OLED 和调试器读取。整车的 car.leftPWM、car.rightPWM 始终保持为 0。
typedef struct {
    int16_t left, right;
    uint8_t valid, fullPID, paused;
} Preview;
extern Preview sim;
void Sim_Init(void);
void Sim_Key(uint8_t key);
void Sim_Update(const Sample *s, uint32_t now, uint32_t dt);
void Sim_Screen(char lines[8][22]);
#ifdef R4_PD_TUNE
void Sim_Plot(void);
#endif
