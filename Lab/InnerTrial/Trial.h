#pragma once
#include "Car.h"

// 双轮悬空单次纠偏。独立实验入口，不能用于落地平衡。
enum { CHECK, LOCKED, RELEASE, READY_ONCE, ACTIVE, FINISHED };
enum { K1=1, K3=4, K4=8, PULSE_MS=150 };
typedef struct {
    unsigned phase, lastKey;
    uint32_t change, motion, armed, start, edgeL, edgeR;
    int left, right, sign, pwm;
    const char *message;
} Trial;
extern Trial t;
void Trial_Init(void);
void Trial_Stop(const char *why);
void Trial_Step(const Sample *s, uint32_t now, uint32_t dt, unsigned keys,
                int debug, int16_t dl, int16_t dr);
