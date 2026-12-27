#include "Trial.h"
#include "Config.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
static uint32_t now;
static Sample s;
static void step(unsigned key,int l,int r)
{
    now+=10;
    Trial_Step(&s,now,10,key,0,l,r);
    assert(!car.verified && car.state!=RUNNING && abs(t.pwm)<=HOLD_PEAK_PWM);
    if(t.pwm) assert(t.phase==ACTIVE && key==K1);
}
static void hold(unsigned key,int n) { while(n--) step(key,0,0); }
static void arm(int x)
{
    Trial_Init();
    s=(Sample){.ax=x,.az=2048};
    hold(K1,180);
    assert(t.phase==CHECK);
#ifndef R4_GROUND_TUNE
    step(0,12,12);
#endif
    hold(0,60);
    assert(t.phase==LOCKED);
#ifdef R4_GROUND_TUNE
    hold(K1,50);
#else
    hold(K1,120);
#endif
    assert(t.phase==HOLDING && !t.pwm);
    hold(K1,1);
    assert(t.phase==ACTIVE);
}
static void fault(const char *msg)
{
    assert(t.phase==FINISHED && !t.pwm && !strcmp(t.message,msg));
    hold(0,350); hold(K3,150); hold(0,20); hold(K1,100);
    assert(t.phase==FINISHED && !t.pwm);
}
#include "Remote.h"
static const char *reply;
void Serial_Send(const char *s1) { reply=s1; }
static void send(const char *p,const char *expected) {
    reply=NULL;
    while(*p) Remote_Byte(*p++,now);
    assert(reply && !strcmp(reply,expected));
}
int main(void)
{
#ifdef R4_GROUND_TUNE
    // 前后两侧均检查真实输出，不能只检查是否接受按键。
    for(int dir=-1;dir<=1;dir+=2) {
        Trial_Init();
        s=(Sample){.ax=dir>0?689:-421,.az=2048};
        hold(0,180); hold(K1,60); assert(t.phase==LOCKED && !t.pwm);
        arm(dir>0?681:-413);
        assert(dir*angle>14.8f && dir*angle<=15 && t.pwm==dir*3);
        for(int i=0;i<9;i++) step(K1,-dir,-dir);
        assert(t.phase==ACTIVE && t.pwm==dir*30);
        s.gy=-dir*6000;
        hold(K1,1); fault("TILT");
        arm(dir>0?681:-413);
        hold(K1,20); fault("STALL L");
    }
    puts("PASS real control requests at +/-14.9, blocked +/-15.1, tilt cutoff and stall");
    for(int dir=-1;dir<=1;dir+=2) {
        arm(dir>0?302:-50);
        s.gy=-dir*8500;
        step(K1,-dir,-dir);
        s.gy=0;
        s.ax=dir>0?470:-210;
        AnglePID.Kp=5;
        int previous=t.pwm;
        for(int i=0;i<16;i++) {
            step(K1,-dir,-dir);
            assert(t.phase==ACTIVE);
            assert(abs(t.pwm)<=abs(previous)+3);
            previous=t.pwm;
        }
        assert(t.pwm==dir*50);
        step(K1,0,-dir);
        assert(t.pwm==dir*15 && t.peakPWM==50);
        step(K1,-dir,-dir); step(K1,-dir,-dir);
        assert(t.pwm==dir*15);
        hold(0,1);
    }
    arm(302); s.gy=-7000; hold(K1,1); s.gy=0; s.ax=470;
    int peaks=0;
    for(int i=0;i<20;i++) { hold(K1,1); if(t.pwm==18) peaks++; }
    assert(peaks==5); fault("STALL L");
    assert(t.lastPWM==15 && t.peakPWM==18 && t.left==0 && t.right==0);
    puts("PASS both directions moving 50%, missing feedback drops to 15%, startup 18% for five cycles then 15%, stall latch and PWM snapshot");
    arm(160); hold(K1,32); fault("STALL L");
    arm(220); for(int i=0;i<600;i++) step(K1,-1,-1);
    assert(t.phase==ACTIVE && t.pwm==8);
    hold(0,1); assert(t.phase==COOL && !t.pwm);
    puts("PASS continuous 6s with encoder feedback, low-output stall, no hand turn, release");
#else
    arm(125); hold(K1,100); assert(t.phase==COOL && !t.pwm);
#endif
    hold(K1,350); assert(t.phase==COOL);
    hold(0,40); assert(t.phase==LOCKED);
    send("[slider,AngleKp,2.5]","[OK]");
    send("[slider,AngleKd,5]","[OK]");
    send("[slider,AngleKi,1]","[ERR]");
    send("[slider,AngleKp,5.1]","[ERR]");
    send("[slider,AngleKd,21]","[ERR]");
    assert(AnglePID.Kp==2.5f && AnglePID.Kd==5 && !AnglePID.Ki);
    hold(K1,30); send("[slider,AngleKp,1]","[ERR]");
#ifdef R4_GROUND_TUNE
    for(int i=0;i<180;i++) step(K1,1,0);
    assert(t.phase==LOCKED && !t.pwm);
    hold(K1,60); assert(t.phase==LOCKED && !t.pwm);
    hold(0,40); step(K1,1,0); hold(K1,45);
    step(K1,0,-1); hold(K1,14); assert(t.phase==HOLDING && !t.pwm);
    hold(K1,1); assert(t.phase==ACTIVE);
    puts("PASS 500ms start, settling after press, rolling timeout and no delayed restart");
#else
    step(K1,1,0); hold(K1,150); assert(t.phase==LOCKED && !t.pwm);
    hold(0,30); hold(K1,121); assert(t.phase==ACTIVE);
#endif
    send("[slider,AngleKd,1]","[ERR]"); assert(AnglePID.Kd==5);
    send("[stop]","[OK]"); assert(car.state==STOPPED);
    hold(K1,1); fault("STOP");
    arm(220); assert(t.pwm==3); hold(K1,2); assert(t.pwm==8);
    hold(0,1); assert(t.phase==COOL && !t.pwm);
    arm(30); assert(t.pwm==-3); hold(K1,2);
    s.gy=-9500; hold(K1,1); assert(!t.pwm);
    s.gy=0; hold(K1,1); assert(t.pwm==3);
    arm(220); for(int i=0;i<20;i++) step(K1,0,-1); fault("STALL L");
    arm(220); for(int i=0;i<20;i++) step(K1,-1,0); fault("STALL R");
    arm(220); hold(K1,2); step(K1,3,-3); fault("WRONG DIR");
#ifdef R4_GROUND_TUNE
    // 注入上一拍实际 PWM，模拟两轮均有正确反馈，检查绝对值、计时和中断重计。
    for(int dir=-1;dir<=1;dir+=2) {
        arm(125);
        for(int i=0;i<60;i++) {
            t.pwm=dir*(i<30?28:49);
            step(K1,-dir,-dir);
            assert(t.phase==ACTIVE && !t.high);
        }
        for(int i=0;i<19;i++) { t.pwm=dir*50; step(K1,-dir,-dir); }
        assert(t.phase==ACTIVE && t.high==190);
        t.pwm=dir*49; step(K1,-dir,-dir);
        assert(t.phase==ACTIVE && !t.high);
        for(int i=0;i<20;i++) { t.pwm=dir*50; step(K1,-dir,-dir); }
        fault("HIGH PWM");
        assert(t.lastPWM==dir*50 && t.peakPWM==50);
    }
    puts("PASS +/-28 and 49, +/-50 for 190ms, reset at 49, stop at 200ms");
#else
    arm(220); s.gy=-7000; hold(K1,1); s.gy=0; s.ax=380;
    for(int i=0;i<30;i++) step(K1,-1,-1);
    fault("HIGH PWM");
#endif
    arm(125); hold(K4|K1,1); fault("STOP");
    arm(125); s.gy=-32000; hold(K1,1); fault("TILT");
    arm(125); Trial_Step(NULL,now+10,10,K1,0,0,0); fault("IMU LOST");
    arm(125); Trial_Step(&s,now+14,14,K1,0,0,0); fault("TIMING");
    arm(125); Trial_Step(&s,now+10,10,K1,1,0,0); fault("DEBUG STOP");
    puts("PASS hold, time, release, rearm, BT gains, reversal, feedback, tilt, IMU, timing, debug and stop");
}










