#include "Scan.h"
#include "Config.h"
#include <stdlib.h>

unsigned Scan_Median(const uint8_t a[3])
{
    if(!a[2]) return 0;
    unsigned x=a[0],y=a[1],z=a[2];
    if(x>y) { unsigned tmp=x; x=y; y=tmp; }
    return z<x ? x : z>y ? y : z;
}

static void End(Scan *s,uint32_t now,unsigned phase,const char *status)
{
    s->pwm=0;
    s->phase=phase;
    s->status=status;
    s->since=now;
    s->changed=now;
}

static void BeginPulse(Scan *s,uint32_t now)
{
    s->l=s->r=0;
    s->phase=PULSE;
    s->since=now;
    ++s->duty;
    s->pwm=s->reverse ? -(int)s->duty : (int)s->duty;
}

void Scan_Step(Scan *s,uint32_t now,uint32_t dt,unsigned keys,int debug,int16_t dl,int16_t dr)
{
    s->pwm=0;
    if(s->phase==FAULT) return;
    if(debug || (keys&STOP_KEY) || (keys&(keys-1u))) {
        End(s,now,FAULT,debug?"DEBUG LOCK":"STOP LOCK");
        return;
    }
    if(keys!=s->lastKey) { s->lastKey=keys; s->changed=now; }
    int l=dl*LEFT_ENC_SIGN,r=dr*RIGHT_ENC_SIGN;
    if(l || r) s->motion=now;
    // 先手转两轮确认编码器有反馈，不能由按住上电直接启动。
    if(s->checked!=3) {
        if(!(s->checked&1) && abs(s->l+=l)>=8) s->checked|=1;
        if(!(s->checked&2) && abs(s->r+=r)>=8) s->checked|=2;
        s->changed=now;
        return;
    }
    if(s->phase==WAIT_KEYS) {
        if(!keys && now-s->changed>=100 && now-s->since>=REST_MS &&
           now-s->motion>=REST_MS) s->phase=READY_SCAN;
        return;
    }
    if(s->phase==READY_SCAN) {
        if(!keys || now-s->changed<40) return;
        if(keys==DIR_KEY) {
            s->reverse^=1;
            End(s,now,WAIT_KEYS,"DIR CHANGED");
        } else if(now-s->motion<REST_MS) End(s,now,WAIT_KEYS,"NOT STILL");
        else {
            s->wheel=keys;
            s->duty=0;
            BeginPulse(s,now);
        }
        return;
    }
    if(keys!=s->wheel) { End(s,now,WAIT_KEYS,"CANCELLED"); return; }
    if(s->phase==REST) {
        if(now-s->since>=1500) End(s,now,FAULT,"NOT STILL");
        else if(now-s->since>=REST_MS && now-s->motion>=REST_MS) BeginPulse(s,now);
        return;
    }
    // 只认本档通电期间的净位移，禁止把休息时的惯性滑行计入下一档。
    if(dt>3) { End(s,now,FAULT,"TIMING"); return; }
    s->l+=l;
    s->r+=r;
    int left=s->wheel==LEFT_KEY;
    int ticks=(left?s->l:s->r)*(s->reverse?-1:1);
    if(abs(l)>12 || abs(r)>12) End(s,now,FAULT,"FAST / NOISE");
    else if(abs(left?s->r:s->l)>=3) End(s,now,FAULT,"WRONG WHEEL");
    else if(ticks<=-3) End(s,now,FAULT,"WRONG DIR");
    else if(ticks>=3) {
        uint8_t *a=s->samples[2*s->reverse+!left];
        a[2]=a[1]; a[1]=a[0]; a[0]=s->duty;
        End(s,now,WAIT_KEYS,"FOUND");
    } else if(now-s->since>=PULSE_MS) {
        if(s->duty>=MAX_DUTY) End(s,now,FAULT,"NO START <=15%");
        else { s->phase=REST; s->since=now; }
    } else s->pwm=s->reverse ? -(int)s->duty : (int)s->duty;
}
