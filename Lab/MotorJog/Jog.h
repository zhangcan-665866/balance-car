#pragma once
#include <stdint.h>

// 独立试车程序，不进入整车 PID。时间单位 ms，占空比单位 %。
enum { SW_LEFT = 1, SW_RIGHT = 2, SW_SELECT = 4, SW_STOP = 8 };
enum { J_LOCK, J_RELEASE, J_READY, J_LEFT, J_RIGHT, J_FAULT };
enum { FIRST, USER_STOP, IDLE, RELEASED, DONE, DEBUG_STOP, MOVING,
       NO_TICKS, WRONG_WHEEL, WRONG_DIR, TIMING, TOO_FAST };
enum { JOG_MAX = 15, JOG_MS = 180, START_MS = 90, GAP_MS = 45 };

typedef struct {
    uint8_t mode, reason, lastKey, canPress, reverse, checked, wheel;
    int16_t leftPWM, rightPWM;
    // 电机方向由 Motor_Set 处理。这里的计数已乘各自的编码器符号。
    int32_t left, right;
    uint32_t changed, lastMotion, start, lastEdge, stopped;
} Jog;

// 左右增量是本次距上次采样的原始计数，dt 是两次调用间隔。
void Jog_Step(Jog *j, uint32_t now, uint32_t dt, unsigned keys,
              int debug, int16_t dl, int16_t dr);
