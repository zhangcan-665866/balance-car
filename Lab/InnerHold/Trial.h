#pragma once
#include "Car.h"
enum { CHECK, LOCKED, RELEASE, READY_ONCE, ACTIVE, COOL, FINISHED };
enum { K1=1, K2=2, K3=4, K4=8 };
typedef struct {
    unsigned phase,lastKey,preset,selected;
    uint32_t change,motion,armed,start,high,window,quietL,quietR;
    int left,right,pwm,sumL,sumR;
    const char *message;
} Trial;
extern Trial t;
void Trial_Init(void);
void Trial_Stop(const char *why);
void Trial_End(const char *why,uint32_t now);
void Trial_Step(const Sample *s,uint32_t now,uint32_t dt,unsigned keys,
                int debug,int16_t dl,int16_t dr);
