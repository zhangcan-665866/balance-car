#include "Trial.h"
#include "Config.h"
#include <stdlib.h>
#include <math.h>
Trial t;
_Static_assert(TRIAL_PWM_MAX<=15 && TRIAL_PWM_STEP<=3 && TRIAL_RUN_MS<=1000,"hold limits");
void Trial_Init(void)
{
    t=(Trial){.message="KEEP STILL"};
    Car_Init(GEAR_RATIO,0);
    AnglePID.Kp=2;
    AnglePID.Ki=AnglePID.Kd=0;
}
#ifdef R4_RUN10
// 记录进入停机前的角度、两轮净计数、PWM 指令。冷却结束后仍保留。
static void Snapshot(const char *why)
{
    t.stopAngle=angle;
    t.stopLeft=t.left;
    t.stopRight=t.right;
    t.stopPWM=t.pwm;
    t.stopReason=why;
}
#endif
void Trial_Stop(const char *why)
{
    if(t.phase==FINISHED) return;
#ifdef R4_RUN10
    Snapshot(why);
#endif
    t.pwm=0;
    t.phase=FINISHED;
    t.message=why;
}
void Trial_End(const char *why,uint32_t now)
{
    if(t.phase!=ACTIVE) return;
#ifdef R4_RUN10
    Snapshot(why);
#endif
    t.pwm=0;
    t.phase=COOL;
    t.message=why;
    t.start=now;
}
// 上一拍输出对应本次编码器增量。左右轮分别判断。
#ifdef R4_RUN3
// 松键启动调参版。按时间加权，避免反复跨越占空比边界时重置全部保护。
// 每毫秒低档累计 2，中档 5，高档 10。累计 1200 对应 600、240、120 ms。
enum { DRIVE_CHECK_PWM=15 };
#ifdef R4_RUN10
// 15% 每毫秒记 35，50% 记 70。混合输出按实际占空比累计，跨档不刷新。
enum { FAST_CHECK_PWM=HOLD_PEAK_PWM, DRIVE_SCALE=2*(FAST_CHECK_PWM-DRIVE_CHECK_PWM),
       DRIVE_LIMIT=STALL_MS*DRIVE_SCALE };
static uint32_t DriveCost(int power,uint32_t dt)
{
    if(power<DRIVE_CHECK_PWM) return 0;
    if(power>=FAST_CHECK_PWM) return dt*DRIVE_SCALE;
    return dt*(DRIVE_SCALE/2 + power-DRIVE_CHECK_PWM);
}
#endif
static uint32_t StallCost(int power,uint32_t dt)
{
    if(power>=DRIVE_CHECK_PWM) return dt*10u;
    if(power>=STALL_PWM_MIN) return dt*5u;
#ifdef R4_RUN10
    return 0; // 10 秒版低于 8% 暂停累计，不能抹掉此前的无反馈记录。
#else
    return power ? dt*2u : 0;
#endif
}
#endif
static void Feedback(uint32_t dt,int l,int r)
{
    int power=abs(t.pwm);

#ifdef R4_GROUND_TUNE
    // 记录上一拍实际下发的指令，故障清零后仍能查看。
    t.lastPWM=t.pwm;
    if(power>t.peakPWM) t.peakPWM=power;
#ifdef R4_RUN10
    // 连续撤销驱动 100 ms 后结束本次纠偏。单拍换向和非零小输出不能清除记录。
    if(power) t.zeroMs=0;
    else if(t.zeroMs<100u) {
        t.zeroMs+=dt;
        if(t.zeroMs>=100u) {
            t.idleL=t.idleR=0;
            t.travelL=t.travelR=0;
            t.driveL=t.driveR=0;
        }
    }
#endif
#ifdef R4_RUN3
    const uint32_t cost=StallCost(power,dt);
    const uint32_t idleLimit=STALL_BUDGET;
#else
    const uint32_t cost=dt, idleLimit=300;
#endif
    if(cost) {
        t.idleL+=cost; t.idleR+=cost;
#ifdef R4_RUN10
        // 按上一拍电机指令对齐方向。前进一格、后退一格都跟随指令时算两格。
        // 同一指令下正负跳动仍互相抵消。反向累计不产生有效进度。
        int direction=t.pwm>0?1:-1;
        t.travelL+=direction*l; t.travelR+=direction*r;
        if(t.travelL>=2) { t.idleL=0; t.travelL=0; }
        if(t.travelR>=2) { t.idleR=0; t.travelR=0; }
#else
        t.travelL+=l; t.travelR+=r;
        if(abs(t.travelL)>=2) { t.idleL=0; t.travelL=0; }
        if(abs(t.travelR)>=2) { t.idleR=0; t.travelR=0; }
#endif
#ifdef R4_RUN10
        // 低档缺反馈仅记录。高档单独计时，不能把低档的时间带入高档。
        const uint32_t driveCost=DriveCost(power,dt);
        t.driveL+=driveCost;
        t.driveR+=driveCost;
        if(!t.idleL) t.driveL=0;
        if(!t.idleR) t.driveR=0;
        if(t.idleL>=idleLimit) t.warnMask|=1u;
        if(t.idleR>=idleLimit) t.warnMask|=2u;
        if(t.driveL>=DRIVE_LIMIT) { Trial_Stop("STALL L"); return; }
        if(t.driveR>=DRIVE_LIMIT) { Trial_Stop("STALL R"); return; }
#else
        if(t.idleL>=idleLimit) { Trial_Stop("STALL L"); return; }
        if(t.idleR>=idleLimit) { Trial_Stop("STALL R"); return; }
#endif
    }
#endif
#ifdef R4_GROUND_TUNE
    // 连续调参版仅在实际指令达到运行上限时计时。普通版沿用原阈值。
    const int highThreshold=HOLD_PEAK_PWM;
#else
    const int highThreshold=HIGH_PWM_MIN;
#endif
    t.high=power>=highThreshold ? t.high+dt : 0;
    if(t.high>=HIGH_PWM_MS) { Trial_Stop("HIGH PWM"); return; }
    if(power<STALL_PWM_MIN) {
        t.window=t.quietL=t.quietR=0;
        t.sumL=t.sumR=0;
        return;
    }
    int sign=t.pwm>0?1:-1;
#ifdef R4_RUN10
    // 不再用固定时间窗判断低速堵转。反向净计数独立检测，正向进度不抵扣未来反转。
    t.sumL+=sign*l;
    t.sumR+=sign*r;
    if(t.sumL>0) t.sumL=0;
    if(t.sumR>0) t.sumR=0;
    if(t.sumL<=-3 || t.sumR<=-3) Trial_Stop("WRONG DIR");
#else
    t.sumL+=sign*l;
    t.sumR+=sign*r;
    const uint32_t windowLimit=50;
    t.window+=dt;
#ifdef R4_RUN3
    const uint32_t quietLimit=STALL_BUDGET;
    t.quietL+=cost;
    t.quietR+=cost;
#else
    const uint32_t quietLimit=STALL_MS;
    t.quietL+=dt;
    t.quietR+=dt;
#endif
    if(t.sumL<=-3 || t.sumR<=-3) { Trial_Stop("WRONG DIR"); return; }
    if(t.window>=windowLimit) {
        if(t.sumL>=STALL_TICKS_MIN) t.quietL=0;
        if(t.sumR>=STALL_TICKS_MIN) t.quietR=0;
        t.window=0;
        t.sumL=t.sumR=0;
    }
    if(t.quietL>=quietLimit) Trial_Stop("STALL L");
    if(t.quietR>=quietLimit) Trial_Stop("STALL R");
#endif
}
#ifdef R4_RUN3
// 外层轮询和提交 PWM 前也检查按键，不必等下一次姿态采样。
void Trial_CheckStop(unsigned keys,uint32_t now)
{
    if(t.phase!=ACTIVE) return;
    if(keys & ~K1) Trial_Stop("STOP");
    else if(keys==K1) Trial_End("SW1 STOP",now);
    else if(now-t.start>=RUN_LIMIT_MS) Trial_End("TIME LIMIT",now);
}
#endif
void Trial_Step(const Sample *s,uint32_t now,uint32_t dt,unsigned keys,
                int debug,int16_t dl,int16_t dr)
{
    if(t.phase==FINISHED) return;
    if(keys&K4) { Trial_Stop("STOP"); return; }
    if(keys!=t.lastKey) { t.change=now; t.lastKey=keys;  }
    uint32_t held=now-t.change;
    Car_Sample(s,now,dt);
    if(!car.calibrated || car.state!=CONFIG_REQUIRED) {
        if(car.state==CALIBRATING && t.phase==CHECK) return;
        Trial_Stop(Car_Status());
        return;
    }
    if(debug) {
        if(t.phase>=HOLDING) { Trial_Stop("DEBUG STOP"); return; }
        t.released=0;
        t.message="DEBUG LOCK";
        t.change=now;
        return;
    }
    if(dl || dr) t.motion=now;
    int l=dl*LEFT_ENC_SIGN,r=dr*RIGHT_ENC_SIGN;
    if(t.phase==CHECK) {

#ifdef R4_GROUND_TUNE
        t.message=keys?"RELEASE KEYS":"KEEP STILL";
        if(!keys && held>=100)
#else
        if(abs(t.left)<8) t.left+=l;
        if(abs(t.right)<8) t.right+=r;
        t.message=abs(t.left)<8?"HAND TURN L":"HAND TURN R";
        if(abs(t.left)>=8 && abs(t.right)>=8 && !keys && held>=100 && now-t.motion>=500)
#endif
            { t.phase=LOCKED; t.released=1; t.message="HOLD SW1"; }
        return;
    }
    if(t.phase==COOL) {
        if(now-t.start>=3000 && !keys && held>=300 && now-t.motion>=500)
            { t.phase=LOCKED; t.released=1; t.message="HOLD SW1"; }
        return;
    }
#ifdef R4_GROUND_TUNE
    // 允许从静止倾斜姿态直接纠偏；启动和运行保护留出 3° 余量。
    const float startAngle=15.0f, accLimit=15.0f, cutoff=18.0f;
#else
    const float startAngle=3.0f, accLimit=5.0f, cutoff=12.0f;
#endif
    int upright=isfinite(angle) && fabsf(angle)<=startAngle && fabsf(angleAcc)<=accLimit &&
                fabsf(angle-angleAcc)<=3 && fabsf(s->gy-car.gyroBias)<100;
    // 必须从松键待机开始。按住上电、持续压键或姿态失效均不能自动起转。
    if(t.phase==LOCKED) {
        if(!keys && held>=100) t.released=1;
        int ready=upright && now-t.motion>=300;
        if(!t.released) t.message="RELEASE KEYS";
        else if(!isfinite(angle) || fabsf(angle)>startAngle || fabsf(angleAcc)>accLimit) t.message="SET UPRIGHT";
        else if(!upright) t.message="KEEP STILL";
        else if(!ready) t.message="STOP WHEELS";
        else t.message="HOLD SW1";
        if(keys) {
#ifdef R4_GROUND_TUNE
            // 按下瞬间可能推动车轮或晃动车身。接近直立才接受新按键，出力前再判稳。
            if(t.released && keys==K1 && isfinite(angle) && fabsf(angle)<=startAngle) {
                t.stableSince=now;
#else
            if(t.released && keys==K1 && ready) {
#endif
                t.phase=HOLDING;
                t.change=now;
                t.message=upright?"KEEP HOLDING":"SET UPRIGHT";
            }
            t.released=0;
        }
        return;
    }
    if(t.phase==HOLDING) {
#ifdef R4_GROUND_TUNE
        // 按键有效期有限，避免一直按住、很久以后才突然启动。
        if(keys!=K1 || held>=2000 || dt>12 || !isfinite(angle) || fabsf(angle)>startAngle) {
            t.phase=LOCKED;
            t.message="RELEASE KEYS";
            return;
        }
        if(!upright || dl || dr) {
            t.stableSince=now;
            if(fabsf(angle)>startAngle || fabsf(angleAcc)>accLimit) t.message="SET UPRIGHT";
            else t.message=(dl || dr)?"STOP WHEELS":"KEEP STILL";
            return;
        }
        t.message="KEEP HOLDING";
        if(held<500 || now-t.stableSince<150) return;
#ifdef R4_RUN3
        t.phase=ARMED;
        t.message="RELEASE TO RUN";
        return;
    }
    if(t.phase==ARMED) {
        if((keys & ~K1) || held>=2000 || dt>12 || !isfinite(angle) || fabsf(angle)>startAngle) {
            t.phase=LOCKED; t.message="RELEASE KEYS"; return;
        }
        if(keys==K1) return;
        t.phase=SETTLE;
        t.stableSince=now;
        t.message="SW1 STOP";
        return;
    }
    if(t.phase==SETTLE) {
        // 松键时先消抖并等车身稳定。重新按键、姿态异常或超过窗口就取消。
        if(keys || held>=500 || dt>12 || !isfinite(angle) || fabsf(angle)>startAngle) {
            t.phase=LOCKED; t.message="CANCELLED"; return;
        }
        if(!upright || dl || dr) t.stableSince=now;
        if(now-t.stableSince<150) return;
#endif
        l=r=0;
#else
        if(keys!=K1 || !upright || dl || dr || dt>12) {
            t.phase=LOCKED;
            t.message="RELEASE KEYS";
            return;
        }
        if(held<ARM_HOLD_MS) return;
#endif
        PID_Init(&AnglePID);
        AnglePID.Actual1=angle;
#ifdef R4_RUN10
        // PID_Init 会清零目标。仅调参版使用实测机械平衡点，保留原始角度显示与倾倒保护。
        AnglePID.Target=6.0f;
        t.stopReason=NULL;
        t.inDeadband=0;
        t.zeroMs=t.driveL=t.driveR=t.warnMask=0;
#endif
        t.left=t.right=0;

#ifdef R4_GROUND_TUNE
        t.peakTicks=t.movingTicks=0;
        t.lastPWM=t.peakPWM=0;
        t.idleL=t.idleR=0;
        t.travelL=t.travelR=0;
#endif
        t.start=now;
        t.phase=ACTIVE;
    }
    if(!isfinite(angle) || fabsf(angle)>=cutoff) { Trial_Stop("TILT"); return; }
#ifdef R4_RUN3
    Trial_CheckStop(keys,now);
    if(t.phase!=ACTIVE) return;
#else
    if(keys!=K1) { Trial_End("RELEASED",now); return; }
#endif
    if(dt>12) { Trial_Stop("TIMING"); return; }
#ifndef R4_GROUND_TUNE
    if(now-t.start>=TRIAL_RUN_MS) { Trial_End("TIME LIMIT",now); return; }
#endif
    if(abs(l)>24 || abs(r)>24) { Trial_Stop("FAST / NOISE"); return; }
    if(abs(t.left)>1000000 || abs(t.right)>1000000) { Trial_Stop("TRAVEL"); return; }
    t.left+=l;
    t.right+=r;
    Feedback(dt,l,r);
    if(t.phase!=ACTIVE) return;
    int16_t a,b;
    Balance_Inner(&a,&b);
    if(a!=b) { Trial_Stop("DIFFERENTIAL"); return; }
#if defined(R4_GROUND_TUNE) && !defined(R4_RUN10)
    // 只有连续三拍双轮都沿上拍指令方向运动，才允许使用运行上限。
    // 任一轮丢反馈立即撤销，重新起步或换向时重新判断。
    if(a*t.pwm>0 && l*t.pwm>0 && r*t.pwm>0) {
        if(t.movingTicks<3) t.movingTicks++;
    } else t.movingTicks=0;
#endif
    // 换向必须先关驱动一拍。小角度静止时消除输出补偿带来的抖动。
#ifdef R4_RUN10
    // 只抑制接近直立的小指令。继续更新 PID 历史和上拍反馈，不重置堵转计时。
    // 两个不同的角度阈值避免压在边界时反复开关；较大的微分纠偏可提前退出。
    float tilt=fabsf(angle-AnglePID.Target);
    if(tilt>=0.8f || abs(a)>6) t.inDeadband=0;
    else if(tilt<0.5f && abs(a)<=5) t.inDeadband=1;
    if(t.inDeadband) { t.pwm=0; t.movingTicks=0; return; }
#else
    if(fabsf(angle)<0.3f && abs(a)<=4) { t.pwm=0; return; }
#endif
    if(a*t.pwm<0) { t.pwm=0; return; }
    int limit=abs(t.pwm)+TRIAL_PWM_STEP;
#ifdef R4_RUN10
    // 从启动首拍起允许最高 50%，仍按 PID 需求逐拍上升，换向先归零。
    const int cap=HOLD_PEAK_PWM;
#else
    int cap=TRIAL_PWM_MAX;
#ifdef R4_GROUND_TUNE
    // 仅允许短时放宽限幅，不强制提高小输出。换向和短暂停转不刷新额度。
    if(t.movingTicks>=3) cap=HOLD_PEAK_PWM;
    else if(t.peakTicks<PEAK_TICKS) cap=START_PEAK_PWM;
#endif
#endif
    if(limit>cap) limit=cap;
    t.pwm=a>limit?limit:a< -limit?-limit:a;
#if defined(R4_GROUND_TUNE) && !defined(R4_RUN10)
    if(abs(t.pwm)>TRIAL_PWM_MAX && t.peakTicks<PEAK_TICKS) t.peakTicks++;
#endif
}


















