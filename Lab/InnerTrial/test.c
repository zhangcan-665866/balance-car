#include "Trial.h"
#include "Config.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
static Sample s;
static uint32_t now;
static void step(unsigned k,int l,int r,int debug)
{
    now+=10;
    Trial_Step(&s,now,10,k,debug,l,r);
    assert(car.state!=RUNNING && !car.verified && !car.leftPWM && !car.rightPWM);
    assert(abs(t.pwm)<=15);
    if(t.pwm) assert(t.phase==ACTIVE && !debug && k==K1 && now-t.start<150);
}
static void hold(unsigned k,int n)
{
    while (n--) step(k,0,0,0);
}
static void arm(int dir)
{
    Trial_Init();
    s=(Sample){.ax=dir>0?303:-54,.az=2026};
    hold(K1,300);
    assert(t.phase==CHECK);
    step(0,-12,-10,0);
    hold(0,60);
    assert(t.phase==LOCKED);
    hold(K3,130);
    assert(t.phase==RELEASE);
    hold(0,15);
    assert(t.phase==READY_ONCE);
    hold(K1,5);
    assert(t.phase==ACTIVE && t.pwm==dir*3);
}
static void done(const char *why)
{
    assert(t.phase==FINISHED && !t.pwm && !strcmp(t.message,why));
    hold(0,100); hold(K3,150); hold(0,20); hold(K1,100);
    assert(t.phase==FINISHED && !t.pwm);
}
int main(void)
{
    for(int dir=-1;dir<=1;dir+=2){
        arm(dir);
        for(int i=0;i<15;++i) step(K1,-dir,-dir,0);
        done("PULSE DONE");
    }
    arm(1); hold(K1,9); done("NO TICKS");
    arm(1); step(K1,3,-3,0); done("WRONG DIR");
    arm(1); step(K1,-5,-5,0); hold(K1,5); done("NO TICKS");
    arm(1); step(K1,0,0,1); done("DEBUG STOP");
    arm(1); hold(K4|K1,1); done("STOP");
    arm(1); hold(0,1); done("RELEASED");
    arm(1); s.gy=-32000; hold(K1,1); done("TILT");
    arm(1); Trial_Step(NULL,now+10,10,K1,0,0,0); done("IMU LOST");
    arm(1); Trial_Step(&s,now+14,14,K1,0,0,0); done("TIMING");
    puts("PASS 150ms both directions, cap, wheel checks, hold/release, fault lock, no restart");
}
