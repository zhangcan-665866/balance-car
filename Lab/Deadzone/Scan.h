#pragma once
#include <stdint.h>
enum { LEFT_KEY=1, RIGHT_KEY=2, DIR_KEY=4, STOP_KEY=8 };
enum { WAIT_KEYS, READY_SCAN, PULSE, REST, FAULT };
enum { MAX_DUTY=15, PULSE_MS=90, REST_MS=500 };
typedef struct {
    unsigned phase, checked, lastKey, wheel, reverse, duty;
    uint32_t changed, since, motion;
    int l,r,pwm;
    const char *status;
    // 下标分别对应左正、右正、左反、右反。只在 RAM 中保留最近三次。
    uint8_t samples[4][3];
} Scan;
void Scan_Step(Scan *s,uint32_t now,uint32_t dt,unsigned keys,int debug,int16_t dl,int16_t dr);
unsigned Scan_Median(const uint8_t a[3]);
