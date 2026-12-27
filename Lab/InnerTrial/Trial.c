#include "Trial.h"
#include "Config.h"
#include <stdlib.h>
#include <math.h>

Trial t;
_Static_assert(TRIAL_PWM_MAX <= 15 && TRIAL_PWM_STEP <= 3, "Check pulse limits");
_Static_assert(PULSE_MS < TRIAL_RUN_MS && PULSE_MS < HIGH_PWM_MS, "Check trial duration");

void Trial_Init(void)
{
    t = (Trial){.message="KEEP STILL"};
    Car_Init(GEAR_RATIO, 0); // 只用整车的校准、姿态和异常检测，不进入整车 RUNNING
    AnglePID.Kp = 2;
    AnglePID.Ki = AnglePID.Kd = 0; // 只验证比例纠偏，不启动速度和转向环
}

void Trial_Stop(const char *why)
{
    if (t.phase == FINISHED) return;
    t.pwm = 0;
    t.phase = FINISHED;
    t.message = why;
}

void Trial_Step(const Sample *s, uint32_t now, uint32_t dt, unsigned keys,
                int debug, int16_t dl, int16_t dr)
{
    if (t.phase == FINISHED) return;
    if (keys & K4) { Trial_Stop("STOP"); return; }
    if (keys != t.lastKey) { t.change = now; t.lastKey = keys; }
    uint32_t held = now - t.change;
    Car_Sample(s, now, dt);
    if (!car.calibrated || car.state != CONFIG_REQUIRED) {
        if (car.state == CALIBRATING && t.phase == CHECK) return;
        Trial_Stop(Car_Status());
        return;
    }
    if (debug) {
        if (t.phase >= RELEASE) { Trial_Stop("DEBUG STOP"); return; }
        t.message = "DEBUG LOCK";
        t.change = now;
        return;
    }
    if (dl || dr) t.motion = now;
    if (t.phase == CHECK) {
        if (abs(t.left)<8) t.left += dl * LEFT_ENC_SIGN;
        if (abs(t.right)<8) t.right += dr * RIGHT_ENC_SIGN;
        t.message = abs(t.left)<8 ? "HAND TURN L" : "HAND TURN R";
        if (abs(t.left)>=8 && abs(t.right)>=8 && !keys && held>=100 && now-t.motion>=500) {
            t.phase = LOCKED;
            t.message = "HOLD SW3";
        }
        return;
    }
    if (t.phase == LOCKED) {
        t.message = "HOLD SW3";
        if (keys == K3 && held>=ARM_HOLD_MS && now-t.motion>=500 && fabsf(angle)<8) {
            t.phase = RELEASE;
            t.message = "RELEASE SW3";
            t.armed = now;
        }
        return;
    }
    if (fabsf(angle)>=12 || !isfinite(angle)) { Trial_Stop("TILT"); return; }
    if (t.phase != ACTIVE) {
        if (dl || dr) { Trial_Stop("WHEEL MOVED"); return; }
        if (now-t.armed>=10000) { Trial_Stop("ARM TIMEOUT"); return; }
        if (t.phase == RELEASE) {
            if (!keys && held>=100) { t.phase=READY_ONCE; t.message="READY HOLD SW1"; }
            return;
        }
        if (keys != K1 || held<40) return;
        // 不允许按住等待车身倾斜。首次按下时必须已固定在约 5 度。
        if (fabsf(angle)<3 || fabsf(angle)>7 || fabsf(angle-angleAcc)>3 ||
            fabsf(s->gy-car.gyroBias)>150) { Trial_Stop("CHECK ANGLE"); return; }
        t.left = t.right = 0;
        t.start = t.edgeL = t.edgeR = now;
        t.sign = angle>0 ? 1 : -1;
        t.phase = ACTIVE;
    }
    uint32_t elapsed = now-t.start;
    if (keys != K1) { Trial_Stop("RELEASED"); return; }
    if (dt>12) { Trial_Stop("TIMING"); return; }
    t.left += dl * LEFT_ENC_SIGN;
    t.right += dr * RIGHT_ENC_SIGN;
    if (dl) t.edgeL = now;
    if (dr) t.edgeR = now;
    if (abs(dl)>24 || abs(dr)>24 || abs(t.left)>160 || abs(t.right)>160)
        { Trial_Stop("FAST / NOISE"); return; }
    if (t.sign*t.left<=-3 || t.sign*t.right<=-3) { Trial_Stop("WRONG DIR"); return; }
    if ((elapsed>=90 && (t.sign*t.left<3 || t.sign*t.right<3)) ||
        (abs(t.left)>=3 && now-t.edgeL>=45) || (abs(t.right)>=3 && now-t.edgeR>=45))
        { Trial_Stop("NO TICKS"); return; }
    if (elapsed>=PULSE_MS) { Trial_Stop("PULSE DONE"); return; }
    int16_t l,r;
    Balance_Inner(&l,&r);
    if (l!=r || t.sign*l<=0) { Trial_Stop("CENTER / REVERSE"); return; }
    int limit = abs(t.pwm)+TRIAL_PWM_STEP;
    if (limit>TRIAL_PWM_MAX) limit=TRIAL_PWM_MAX;
    t.pwm = abs(l)>limit ? t.sign*limit : l;
}
