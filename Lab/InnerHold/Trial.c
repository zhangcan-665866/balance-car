#include "Trial.h"
#include "Config.h"
#include <stdlib.h>
#include <math.h>
Trial t;
_Static_assert(TRIAL_PWM_MAX<=15 && TRIAL_PWM_STEP<=3 && TRIAL_RUN_MS<=1000,"hold limits");
// 每次只变一个增益。复位恢复第一档，运行期间不接受调参。
static const float gains[][2]={{2,0},{2.5f,0},{3,0},{3,5},{3,10}};
static void Select(unsigned i)
{
    t.preset=i%(sizeof gains/sizeof gains[0]);
    AnglePID.Kp=gains[t.preset][0];
    AnglePID.Ki=0;
    AnglePID.Kd=gains[t.preset][1];
}
void Trial_Init(void)
{
    t=(Trial){.message="KEEP STILL"};
    Car_Init(GEAR_RATIO,0);
    Select(0);
}
void Trial_Stop(const char *why)
{
    if(t.phase==FINISHED) return;
    t.pwm=0;
    t.phase=FINISHED;
    t.message=why;
}
void Trial_End(const char *why,uint32_t now)
{
    if(t.phase!=ACTIVE) return;
    t.pwm=0;
    t.phase=COOL;
    t.message=why;
    t.start=now;
}
// 上一拍输出对应本次编码器增量。两轮分别判断，低于启动阈值不判堵转。
static void Feedback(uint32_t dt,int l,int r)
{
    int power=abs(t.pwm);
    t.high=power>=HIGH_PWM_MIN ? t.high+dt : 0;
    if(t.high>=HIGH_PWM_MS) { Trial_Stop("HIGH PWM"); return; }
    if(power<STALL_PWM_MIN) {
        t.window=t.quietL=t.quietR=0;
        t.sumL=t.sumR=0;
        return;
    }
    int sign=t.pwm>0?1:-1;
    t.sumL+=sign*l;
    t.sumR+=sign*r;
    t.window+=dt;
    t.quietL+=dt;
    t.quietR+=dt;
    if(t.sumL<=-3 || t.sumR<=-3) { Trial_Stop("WRONG DIR"); return; }
    if(t.window>=50) {
        if(t.sumL>=STALL_TICKS_MIN) t.quietL=0;
        if(t.sumR>=STALL_TICKS_MIN) t.quietR=0;
        t.window=0;
        t.sumL=t.sumR=0;
    }
    if(t.quietL>=STALL_MS) Trial_Stop("STALL L");
    if(t.quietR>=STALL_MS) Trial_Stop("STALL R");
}
void Trial_Step(const Sample *s,uint32_t now,uint32_t dt,unsigned keys,
                int debug,int16_t dl,int16_t dr)
{
    if(t.phase==FINISHED) return;
    if(keys&K4) { Trial_Stop("STOP"); return; }
    if(keys!=t.lastKey) { t.change=now; t.lastKey=keys; t.selected=0; }
    uint32_t held=now-t.change;
    Car_Sample(s,now,dt);
    if(!car.calibrated || car.state!=CONFIG_REQUIRED) {
        if(car.state==CALIBRATING && t.phase==CHECK) return;
        Trial_Stop(Car_Status());
        return;
    }
    if(debug) {
        if(t.phase>=RELEASE) { Trial_Stop("DEBUG STOP"); return; }
        t.message="DEBUG LOCK";
        t.change=now;
        return;
    }
    if(dl || dr) t.motion=now;
    int l=dl*LEFT_ENC_SIGN,r=dr*RIGHT_ENC_SIGN;
    if(t.phase==CHECK) {
        if(abs(t.left)<8) t.left+=l;
        if(abs(t.right)<8) t.right+=r;
        t.message=abs(t.left)<8?"HAND TURN L":"HAND TURN R";
        if(abs(t.left)>=8 && abs(t.right)>=8 && !keys && held>=100 && now-t.motion>=500)
            { t.phase=LOCKED; t.message="HOLD SW3"; }
        return;
    }
    if(t.phase==COOL) {
        if(now-t.start>=3000 && !keys && held>=300 && now-t.motion>=500)
            { t.phase=LOCKED; t.message="HOLD SW3"; }
        return;
    }
    int upright=isfinite(angle) && fabsf(angle)<=3 && fabsf(angleAcc)<=5 &&
                fabsf(angle-angleAcc)<=3 && fabsf(s->gy-car.gyroBias)<100;
    if(t.phase==LOCKED) {
        if(keys==K2 && held>=60 && !t.selected) { Select(t.preset+1); t.selected=1; }
        t.message=upright?"HOLD SW3":"SET UPRIGHT";
        if(!upright || now-t.motion<300) t.change=now;
        else if(keys==K3 && held>=ARM_HOLD_MS) {
            t.phase=RELEASE;
            t.message="RELEASE SW3";
            t.armed=now;
        }
        return;
    }
    if(!isfinite(angle) || fabsf(angle)>=12) { Trial_Stop("TILT"); return; }
    if(t.phase!=ACTIVE) {
        if(now-t.armed>=10000 || !upright || dl || dr) {
            t.phase=LOCKED;
            t.change=now;
            t.message="REARM SW3";
            return;
        }
        if(t.phase==RELEASE) {
            if(!keys && held>=100) { t.phase=READY_ONCE; t.message="READY HOLD SW1"; }
            return;
        }
        if(keys!=K1 || held<60) return;
        PID_Init(&AnglePID);
        AnglePID.Actual1=angle;
        t.left=t.right=0;
        t.start=now;
        t.phase=ACTIVE;
    }
    if(keys!=K1) { Trial_End("RELEASED",now); return; }
    if(dt>12) { Trial_Stop("TIMING"); return; }
    if(now-t.start>=TRIAL_RUN_MS) { Trial_End("TIME LIMIT",now); return; }
    if(abs(l)>24 || abs(r)>24) { Trial_Stop("FAST / NOISE"); return; }
    t.left+=l;
    t.right+=r;
    Feedback(dt,l,r);
    if(t.phase!=ACTIVE) return;
    int16_t a,b;
    Balance_Inner(&a,&b);
    if(a!=b) { Trial_Stop("DIFFERENTIAL"); return; }
    // 换向必须先关驱动一拍。小角度静止时消除输出补偿带来的抖动。
    if(a*t.pwm<0 || (fabsf(angle)<0.3f && abs(a)<=4)) { t.pwm=0; return; }
    int limit=abs(t.pwm)+TRIAL_PWM_STEP;
    if(limit>TRIAL_PWM_MAX) limit=TRIAL_PWM_MAX;
    t.pwm=a>limit?limit:a< -limit?-limit:a;
}
