#include "Scan.h"
#include "Config.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static Scan s;
static uint32_t now;
static void tick(unsigned k,int l,int r)
{
    Scan_Step(&s,++now,1,k,0,l*LEFT_ENC_SIGN,r*RIGHT_ENC_SIGN);
    assert(abs(s.pwm)<=15);
    if(s.pwm) assert(k==s.wheel && s.checked==3 && s.phase==PULSE);
}
static void wait_ms(unsigned k,int n) { while(n--) tick(k,0,0); }
static void init(void)
{
    s=(Scan){0};
    wait_ms(LEFT_KEY,600);
    tick(LEFT_KEY,8,0);
    tick(LEFT_KEY,0,8);
    wait_ms(LEFT_KEY,600);
    assert(!s.pwm && s.phase==WAIT_KEYS);
    wait_ms(0,510);
    assert(s.phase==READY_SCAN);
}
static void start(unsigned k)
{
    wait_ms(k,41);
    assert(abs(s.pwm)==1);
}
static void measure(int key,int threshold)
{
    start(key);
    int sign=s.reverse?-1:1;
    for(int i=1;i<threshold;i++) {
        wait_ms(key,89);
        assert(s.pwm==sign*i);
        wait_ms(key,500);
        assert(!s.pwm);
        tick(key,0,0);
        assert(s.pwm==sign*(i+1));
    }
    for(int n=0;n<3;n++) tick(key,key==1?sign:0,key==2?sign:0);
    assert(!s.pwm && !strcmp(s.status,"FOUND"));
    wait_ms(key,700);
    assert(s.phase==WAIT_KEYS);
    wait_ms(0,510);
}
int main(void)
{
    now=UINT32_MAX-2000;
    init();
    for(int i=0;i<4;i++) {
        if(i==2) { wait_ms(DIR_KEY,80); wait_ms(0,510); assert(s.reverse); }
        int k=1+(i%2);
        measure(k,15); measure(k,1);
        assert(!Scan_Median(s.samples[i]));
        measure(k,6+i);
        assert(Scan_Median(s.samples[i])==6u+i);
    }
    puts("PASS hand check, held key, wrap, timing, both wheels/directions and median");
    init(); start(1); tick(0,0,0); assert(!s.pwm && s.phase==WAIT_KEYS);
    init(); start(2); tick(2,3,0); assert(!strcmp(s.status,"WRONG WHEEL"));
    init(); start(1); tick(1,-3,0); assert(!strcmp(s.status,"WRONG DIR"));
    init(); start(1); tick(1,13,0); assert(!strcmp(s.status,"FAST / NOISE"));
    init(); start(1); wait_ms(1,9500); assert(s.phase==FAULT && !strcmp(s.status,"NO START <=15%"));
    init(); start(1); wait_ms(1,100); tick(0,0,0); wait_ms(0,550); assert(s.phase==READY_SCAN);
    init(); start(1); tick(9,0,0); wait_ms(0,900); assert(s.phase==FAULT);
    init(); start(1); Scan_Step(&s,now+4,4,1,0,0,0); assert(!s.pwm && s.phase==FAULT);
    init(); start(1); Scan_Step(&s,now+1,1,1,1,0,0); assert(!s.pwm && s.phase==FAULT);
    puts("PASS release, wrong wheel/direction, noise, no motion, stop, timing and debug");
}
