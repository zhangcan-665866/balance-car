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
    assert(!car.verified && car.state!=RUNNING && abs(t.pwm)<=15);
    if(t.pwm) assert(t.phase==ACTIVE && key==K1 && now-t.start<1000);
}
static void hold(unsigned key,int n) { while(n--) step(key,0,0); }
static void arm(int x)
{
    Trial_Init();
    s=(Sample){.ax=x,.az=2048};
    hold(K1,180);
    assert(t.phase==CHECK);
    step(0,12,12);
    hold(0,60);
    assert(t.phase==LOCKED);
    hold(K3,130);
    assert(t.phase==RELEASE);
    hold(0,15);
    assert(t.phase==READY_ONCE);
    hold(K1,7);
    assert(t.phase==ACTIVE);
}
static void fault(const char *msg)
{
    assert(t.phase==FINISHED && !t.pwm && !strcmp(t.message,msg));
    hold(0,350); hold(K3,150); hold(0,20); hold(K1,100);
    assert(t.phase==FINISHED && !t.pwm);
}
int main(void)
{
    arm(125); hold(K1,100); assert(t.phase==COOL && !t.pwm);
    hold(K1,350); assert(t.phase==COOL);
    hold(0,40); assert(t.phase==LOCKED);
    hold(K2,25); assert(AnglePID.Kp==2.5f);
    hold(0,10); hold(K2,15); hold(0,10); hold(K2,15);
    assert(AnglePID.Kp==3 && AnglePID.Kd==5);
    arm(220); assert(t.pwm==3); hold(K1,2); assert(t.pwm==8);
    hold(0,1); assert(t.phase==COOL && !t.pwm);
    arm(30); assert(t.pwm==-3); hold(K1,2);
    s.gy=-9500; hold(K1,1); assert(!t.pwm);
    s.gy=0; hold(K1,1); assert(t.pwm==3);
    arm(220); for(int i=0;i<20;i++) step(K1,0,-1); fault("STALL L");
    arm(220); for(int i=0;i<20;i++) step(K1,-1,0); fault("STALL R");
    arm(220); hold(K1,2); step(K1,3,-3); fault("WRONG DIR");
    arm(220); s.gy=-7000; hold(K1,1); s.gy=0; s.ax=380;
    for(int i=0;i<30;i++) step(K1,-1,-1);
    fault("HIGH PWM");
    arm(125); hold(K4|K1,1); fault("STOP");
    arm(125); s.gy=-32000; hold(K1,1); fault("TILT");
    arm(125); Trial_Step(NULL,now+10,10,K1,0,0,0); fault("IMU LOST");
    arm(125); Trial_Step(&s,now+14,14,K1,0,0,0); fault("TIMING");
    arm(125); Trial_Step(&s,now+10,10,K1,1,0,0); fault("DEBUG STOP");
    puts("PASS hold, time, release, rearm, presets, reversal, feedback, tilt, IMU, timing, debug and stop");
}
