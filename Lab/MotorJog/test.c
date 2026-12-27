// 用合成按键和编码器计数跑与实板相同的点动控制逻辑。
#include "Jog.h"
#include "Config.h"
#include "Drive.h"
#include <assert.h>
#include <stdlib.h>
#include <stdio.h>

static Jog j;
static uint32_t t;

static void Step(unsigned k, int l, int r)
{
    Jog_Step(&j, ++t, 1, k, 0, l, r);
    assert(!j.leftPWM || !j.rightPWM);
    assert(abs(j.leftPWM) <= 15 && abs(j.rightPWM) <= 15);
    if (j.leftPWM) assert(k == SW_LEFT && j.mode == J_LEFT && j.checked == 3);
    if (j.rightPWM) assert(k == SW_RIGHT && j.mode == J_RIGHT && j.checked == 3);
    if (j.mode == J_LEFT || j.mode == J_RIGHT) assert(t - j.start < 180);
}

static void Hold(unsigned k, int ms)
{
    while (ms-- > 0) Step(k, 0, 0);
}

static void Arm(void)
{
    Hold(0, 800);
    Hold(SW_SELECT, 1250);
    assert(j.mode == J_RELEASE);
    Hold(0, 150);
    assert(j.mode == J_READY && !j.reverse);
}

static void Start(unsigned key, int reverse)
{
    j = (Jog){.stopped=t};
    Step(0,-10,0);
    Step(0,0,10);
    Arm();
    if (reverse) {
        Hold(SW_SELECT, 90);
        Hold(0, 150);
    }
    Hold(key, 36);
    assert((key == SW_LEFT ? j.leftPWM : j.rightPWM) == (reverse ? -1 : 1));
}

int main(void)
{
    Hold(SW_SELECT, 3000);
    Hold(0, 200);
    Step(0, 20, 0);
    Hold(SW_SELECT, 1500);
    Hold(0, 200);
    Hold(SW_LEFT, 300);
    assert(j.mode == J_LOCK && j.checked == 1);
    Step(0,0,15);
    Hold(0, 200);
    Hold(SW_LEFT, 2500);
    assert(j.mode == J_LOCK);
    for (unsigned key=1; key<=2; ++key) {
        for (int reverse=0; reverse<=1; ++reverse) {
            Start(key, reverse);
            int sign = reverse ? -1 : 1;
            for (int i=1; i<=180; ++i) {
                int d = i%3 ? 0 : -sign;
                Step(key, key == SW_LEFT ? d : 0, key == SW_RIGHT ? d : 0);
                if (i < 180) {
                    int pwm = key == SW_LEFT ? j.leftPWM : j.rightPWM;
                    assert(pwm == sign * (i >= 56 ? 15 : 1 + i/4));
                    Drive channel = Drive_FromPercent(pwm * (key == SW_LEFT ? LEFT_MOTOR_SIGN : RIGHT_MOTOR_SIGN));
                    assert(channel.compare <= 135 && channel.in1 != channel.in2);
                }
            }
            assert(j.mode == J_LOCK && j.reason == DONE);
            assert((key == SW_LEFT ? j.left : j.right) == sign * 60);
            Hold(key, 4000);
            assert(j.mode == J_LOCK);
        }
    }
    puts("PASS encoder precheck, both wheels +/- ramp, PWM bound, one-shot 180ms, no auto-repeat");
    Start(SW_LEFT,0);
    Hold(SW_LEFT,89);
    assert(j.mode == J_LEFT);
    Step(SW_LEFT,0,0);
    assert(j.mode == J_FAULT && j.reason == NO_TICKS);
    Hold(SW_STOP,100);
    Hold(0,1000);
    Hold(SW_SELECT,2000);
    assert(j.mode == J_FAULT);
    Start(SW_RIGHT,0);
    Step(SW_RIGHT,0,-4);
    Hold(SW_RIGHT,45);
    assert(j.reason == NO_TICKS);
    Start(SW_RIGHT,1);
    Step(SW_RIGHT,0,-3);
    assert(j.reason == WRONG_DIR);
    Start(SW_LEFT,0);
    Step(SW_LEFT,0,-3);
    assert(j.reason == WRONG_WHEEL);
    Start(SW_RIGHT,0);
    Step(SW_RIGHT,0,42);
    assert(j.reason == TOO_FAST);
    Start(SW_RIGHT,0);
    Jog_Step(&j,t+5,5,SW_RIGHT,0,0,0);
    assert(j.reason == TIMING && !j.rightPWM);
    puts("PASS missing ticks, latched fault, stalled feedback, polarity, channel, noise, timing");
    Start(SW_LEFT,0);
    Step(0,0,0);
    assert(j.reason == RELEASED);
    Arm();
    Step(0,1,0);
    assert(j.reason == MOVING);
    Arm();
    Hold(0,10000);
    assert(j.reason == IDLE);
    Start(SW_LEFT,0);
    Step(SW_LEFT|SW_STOP,0,0);
    assert(j.reason == USER_STOP && !j.leftPWM);
    Start(SW_RIGHT,0);
    Step(SW_LEFT|SW_RIGHT,0,0);
    assert(j.mode == J_LOCK);
    Start(SW_LEFT,0);
    Jog_Step(&j,t+1,1,SW_LEFT,1,0,0);
    assert(j.reason == DEBUG_STOP && !j.leftPWM);
    t=UINT32_MAX-2300u;
    Start(SW_LEFT,0);
    Hold(SW_LEFT,90);
    assert(t < 100 && j.reason == NO_TICKS);
    puts("PASS release, movement lock, idle expiry, SW4, multiple keys, debugger lock, tick wrap");
}
