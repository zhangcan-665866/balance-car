#pragma once
#include "Car.h"
#ifdef R4_GROUND_TUNE
enum { HOLD_PEAK_PWM=50, START_PEAK_PWM=18, PEAK_TICKS=5 };
#else
#define HOLD_PEAK_PWM TRIAL_PWM_MAX
#endif
enum { CHECK, LOCKED, HOLDING, ARMED, SETTLE, ACTIVE, COOL, FINISHED };
enum { K1=1, K2=2, K3=4, K4=8 };
typedef struct {
    unsigned phase,lastKey,released;
    uint32_t change,motion,start,high,window,quietL,quietR;
    int left,right,pwm,sumL,sumR;

#ifdef R4_GROUND_TUNE
    uint32_t idleL,idleR,stableSince;
    int travelL,travelR;
    unsigned peakTicks, movingTicks;
    int lastPWM,peakPWM;
#endif
#ifdef R4_RUN10
    unsigned inDeadband;
    uint32_t zeroMs, driveL, driveR;
    unsigned warnMask;
    // 50 ms 速度环窗口：修正后计数、经过时间、左右轮速（轮轴转/秒）和角度补偿。
    int speedCountL, speedCountR;
    uint32_t speedMs;
    float speedL, speedR, speedOut;
    float stopAngle;
    int stopLeft,stopRight,stopPWM;
    const char *stopReason;
#endif
    const char *message;
} Trial;
extern Trial t;
#ifdef R4_RUN3
#ifdef R4_RUN10
enum { RUN_LIMIT_MS=70000 };  //时间
#else
enum { RUN_LIMIT_MS=3000 };
#endif
enum { STALL_BUDGET=1200 };
void Trial_CheckStop(unsigned keys,uint32_t now);
#endif
void Trial_Init(void);
void Trial_Stop(const char *why);
void Trial_End(const char *why,uint32_t now);
void Trial_Step(const Sample *s,uint32_t now,uint32_t dt,unsigned keys,
                int debug,int16_t dl,int16_t dr);







