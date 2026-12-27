#pragma once
#include "Car.h"
enum { CHECK, LOCKED, HOLDING, ARMED, SETTLE, ACTIVE, COOL, FINISHED };
enum { K1=1, K2=2, K3=4, K4=8 };
typedef struct {
    unsigned phase,lastKey,released;
    uint32_t change,motion,start,high;
    int left,right,pwmL,pwmR,sumL,sumR;

    uint32_t idleL,idleR,stableSince;
    int travelL,travelR;
    int peakPWM;
    unsigned inDeadband;
    uint32_t zeroMs, driveL, driveR;
    unsigned warnMask;
    // 50 ms 速度环窗口：修正后计数、经过时间、左右轮速（轮轴转/秒）和角度补偿。
    int speedCountL, speedCountR;
    uint32_t speedMs;
    uint32_t driveUpdated;
    int8_t direction, speedLevel;
    float speedL, speedR, speedOut;
    float stopAngle;
    int stopLeft,stopRight,stopPWM;
    const char *stopReason;
    const char *message;
} Trial;
extern Trial t;
int Trial_PeakCommand(void);
void Trial_CheckStop(unsigned keys,uint32_t now);
void Trial_Init(void);
int Trial_Drive(int direction,uint32_t now);
void Trial_Stop(const char *why);
void Trial_End(const char *why,uint32_t now);
void Trial_Step(const Sample *s,uint32_t now,uint32_t dt,unsigned keys,
                int debug,int16_t dl,int16_t dr);
