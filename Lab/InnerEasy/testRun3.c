#include "Trial.h"
#include "Config.h"
#include "Remote.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static uint32_t now;
static Sample s;
static const char *reply;
void Serial_Send(const char *p) { reply=p; }
static void step(unsigned key,int l,int r)
{
    now+=10;
    Trial_Step(&s,now,10,key,0,l,r);
    assert(!car.verified && car.state!=RUNNING && abs(t.pwm)<=50);
    if(t.pwm) assert(t.phase==ACTIVE && !key && now-t.start<RUN_LIMIT_MS);
}
static void hold(unsigned key,int n) { while(n--) step(key,0,0); }
static void prepare(int x)
{
    Trial_Init();
#ifdef R4_RUN10
    // 原测试中 125 对应 0°，343 对应实测平衡点 +6°。
    if(x==125) x=343;
    if(x==220) x=442;
#endif
    s=(Sample){.ax=x,.az=2048};
    hold(K1,220);
    assert(t.phase==CHECK && !t.pwm);
    hold(0,60);
    assert(t.phase==LOCKED);
}
static void arm(int x)
{
    prepare(x);
    hold(K1,50); assert(t.phase==HOLDING && !t.pwm);
    hold(K1,10); assert(t.phase==ARMED && !t.pwm);
    hold(0,15); assert(t.phase==SETTLE && !t.pwm);
    hold(0,1); assert(t.phase==ACTIVE);
}
static void fault(const char *why)
{
    assert(t.phase==FINISHED && !t.pwm && !strcmp(t.message,why));
    hold(0,350); hold(K1,70); hold(0,30);
    assert(t.phase==FINISHED && !t.pwm);
}
int main(void)
{
#ifdef R4_RUN10
    for(int dir=-1;dir<=1;dir+=2) {
        arm(dir>0?354:331);
        AnglePID.Kp=3;
        assert((angle-6.0f)*dir>0.30f && (angle-6.0f)*dir<0.33f);
        hold(0,100);
        assert(t.phase==ACTIVE && t.inDeadband && !t.pwm && !t.idleL && !t.idleR);
        s.gy=-dir*550; hold(0,1);
        assert((angle-6.0f)*dir>0.5f && (angle-6.0f)*dir<0.8f && t.inDeadband && !t.pwm);
        s.gy=-dir*400; hold(0,1);
        assert((angle-6.0f)*dir>0.8f && !t.inDeadband && t.pwm==dir*3);
        s.gy=dir*400; hold(0,1);
        assert((angle-6.0f)*dir>0.5f && !t.inDeadband && t.pwm*dir>0);
        s.gy=dir*550; hold(0,1);
        assert(t.inDeadband && !t.pwm);
        unsigned prior=t.idleL;
        s.gy=0; hold(0,80);
        assert(prior==0 && t.idleL==prior && t.phase==ACTIVE);
    }
    arm(343); assert(AnglePID.Target==6.0f && !t.pwm);
    arm(126); assert(t.pwm==-3);
    arm(-160); AnglePID.Kp=5;
    for(int i=2;i<=17;i++) {
        step(0,0,0);
        assert(t.phase==ACTIVE && t.pwm==-(i*3>50?50:i*3));
    }
    for(int i=0;i<12 && t.phase==ACTIVE;i++) step(0,0,0);
    fault("STALL L");
    puts("PASS +6 target, zero feedback startup ramp to 50 and stall stop");
    arm(125); AnglePID.Kd=20; s.gy=-650; hold(0,1);
    assert(angle-6.0f<0.5f && !t.inDeadband && t.pwm==3);
    puts("PASS near +/-0.31 zero, 0.5/0.8 hysteresis, ramp, frozen stall timer, D override");
#endif
    prepare(125); hold(K1,40); hold(0,60); assert(t.phase==LOCKED);
    prepare(125); hold(K1,220); hold(0,60); assert(t.phase==LOCKED);
    prepare(125); hold(K1,60); hold(0,4); hold(K1,1); hold(0,60); assert(t.phase==LOCKED);
    prepare(125); hold(K1,60); for(int i=0;i<60;i++) step(0,1,0);
    assert(t.phase==LOCKED);
    prepare(689); hold(K1,60); hold(0,30); assert(t.phase==LOCKED);
    arm(681); assert(t.pwm==3); hold(K1,1); assert(t.phase==COOL && !t.pwm);
    hold(K1,350); hold(0,60); assert(t.phase==LOCKED);
    arm(-413); assert(t.pwm==-3); hold(K4,1); fault("STOP");
    arm(220); for(int i=0;i<RUN_LIMIT_MS/10-1;i++) step(0,-1,-1);
    assert(t.phase==ACTIVE && t.pwm==8);
    step(0,-1,-1); assert(t.phase==COOL && !t.pwm);
#ifdef R4_RUN10
    assert(now-t.start==0 && RUN_LIMIT_MS==10000);
    assert(t.stopReason && !strcmp(t.stopReason,"TIME LIMIT") && t.stopPWM==8);
    assert(t.stopLeft==999 && t.stopRight==999 && t.stopAngle>8);
    s.ax=343;
#endif
    hold(0,350); assert(t.phase==LOCKED && !t.pwm);
#ifdef R4_RUN10
    assert(t.stopLeft==999 && t.stopRight==999 && t.stopAngle>8 && angle>5.9f && angle<6.2f);
    hold(K1,60); hold(0,16); assert(t.phase==ACTIVE && !t.stopReason);
    hold(K1,1); assert(!strcmp(t.stopReason,"SW1 STOP"));
    puts("PASS 10s cutoff, snapshot persists through cooldown and resets on new start");
#endif
    puts("PASS short/stuck press, cancel, release settle, SW1, SW4, timed stop and no restart");
#ifdef R4_RUN10
    // 低速前后纠偏，每个方向只走一格，中间经过零输出。
    arm(125);
    for(int i=0;i<40;i++) {
        t.pwm=6; step(0,-1,-1);
        t.pwm=0; step(0,0,0);
        t.pwm=-6; step(0,1,1);
        t.pwm=0; step(0,0,0);
        if(t.phase!=ACTIVE) { printf("reversal stopped at pair %d: %s\n",i+1,t.message); return 1; }
    }
    puts("PASS repeated small corrections with zero net travel");
    for(int dir=-1;dir<=1;dir+=2) {
        arm(125);
        for(int i=0;i<200;i++) { t.pwm=dir*7; step(0,0,0); }
        assert(t.phase==ACTIVE && !t.idleL && !t.idleR);
        for(int i=0;i<100;i++) { t.pwm=dir*9; step(0,i%10==0?-dir:0,-dir); }
        assert(t.phase==ACTIVE);
        for(int i=0;i<100;i++) { t.pwm=dir*15; step(0,-dir,i%5==0?-dir:0); }
        assert(t.phase==ACTIVE);
    }
    arm(125);
    for(int i=0;i<24;i++) {t.pwm=9; step(0,i%2?-1:1,-1);}
    assert(t.phase==ACTIVE && t.warnMask==1 && !t.driveL);
    for(int i=0;i<23;i++) {t.pwm=15; step(0,0,-1);}
    assert(t.phase==ACTIVE);
    t.pwm=15; step(0,0,-1); fault("STALL L");
    puts("PASS 7% stationary, 9% and 15% sparse feedback both directions, noise rejected");
    for(int dir=-1;dir<=1;dir+=2) {
        arm(125);
        for(int i=0;i<950;i++) {t.pwm=dir*(8+i%7); step(0,0,0);}
        assert(t.phase==ACTIVE && t.warnMask==3 && !t.driveL && !t.driveR);
        step(K4,0,0); assert(t.phase==FINISHED && !t.pwm);
    }
    puts("PASS 9.5s low PWM warning only, separate high timer, emergency stop");
    arm(125);
    for(int i=0;i<12;i++){t.pwm=-15; step(0,0,1);}
    assert(t.phase==ACTIVE);
    for(int i=0;i<5;i++){t.pwm=-50; step(0,0,1);}
    assert(t.phase==ACTIVE);
    t.pwm=-50; step(0,0,1); fault("STALL L");
    puts("PASS -15% for 120 ms remains active, mixed -15/-50 budget");
    const int power[]={15,18,30,49,50};
    const int ticks[]={24,23,17,13,12};
#else
    const int power[]={1,7,8,14,15,18};
    const int ticks[]={60,60,24,24,12,12};
#endif
    for(unsigned k=0;k<sizeof power/sizeof power[0];k++) {
        for(int dir=-1;dir<=1;dir+=2) for(int right=0;right<2;right++) {
            arm(125);
            for(int n=1;n<=ticks[k];n++) {
                t.pwm=dir*power[k];
                step(0,right?-dir:0,right?0:-dir);
                if(n<ticks[k]) assert(t.phase==ACTIVE);
            }
            fault(right?"STALL R":"STALL L");
        }
    }
    arm(125);
#ifdef R4_RUN10
    for(int i=0;i<12;i++) { t.pwm=9; step(0,0,-1); }
    for(int i=0;i<100;i++) { t.pwm=7; step(0,0,-1); }
    assert(t.idleL==600 && !t.idleR);
    for(int i=0;i<9;i++) { t.pwm=0; step(0,0,0); }
    assert(t.idleL==600);
    t.pwm=0; step(0,0,0);
    assert(!t.idleL && !t.idleR && !t.travelL && !t.travelR);
    for(int i=0;i<12;i++) { t.pwm=9; step(0,0,-1); }
    assert(t.phase==ACTIVE && t.idleL==600);
    puts("PASS reset after 100 ms off, preserve through 90 ms and low nonzero PWM");
#else
    for(int i=0;i<30;i++) { t.pwm=6; step(0,0,-1); }
#endif
    for(int i=0;i<9;i++) { t.pwm=0; step(0,0,0); }
    for(int i=0;i<11;i++) { t.pwm=-9; step(0,0,1); }
    assert(t.phase==ACTIVE);
    t.pwm=-9; step(0,0,1);
#ifdef R4_RUN10
    assert(t.phase==ACTIVE && t.warnMask==1);
#else
    fault("STALL L");
#endif
    arm(125);
    for(int i=0;i<40;i++) { t.pwm=i%2?6:-6; step(0,i%2?-1:1,i%2?-1:1); }
    assert(t.phase==ACTIVE);
    for(int i=0;i<40;i++) { t.pwm=9; step(0,-1,-1); }
    assert(t.phase==ACTIVE);
    puts("PASS stall thresholds both signs and wheels, mixed PWM, pause, reversal, feedback recovery");
    arm(30); hold(0,2); step(0,-3,3); fault("WRONG DIR");
    arm(125); s.gy=-32000; hold(0,1); fault("TILT");
    arm(125); Trial_Step(NULL,now+10,10,0,0,0,0); fault("IMU LOST");
    arm(125); Trial_Step(&s,now+14,14,0,0,0,0); fault("TIMING");
    arm(125); Trial_Step(&s,now+10,10,0,1,0,0); fault("DEBUG STOP");
    arm(125); for(int i=0;i<20;i++) {t.pwm=50; step(0,-1,-1);} fault("HIGH PWM");
    arm(220);
    for(const char *p="[slider,AngleKp,4]";*p;p++) Remote_Byte(*p,now);
    assert(!strcmp(reply,"[ERR]") && AnglePID.Kp==2);
    for(const char *p="[stop]";*p;p++) Remote_Byte(*p,now);
    assert(car.state==STOPPED); hold(0,1); fault("STOP");
    puts("PASS reverse stall both sides, direction, tilt, IMU, timing, debug, PWM and Bluetooth");
}









