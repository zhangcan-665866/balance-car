/* 电脑上的整车逻辑测试，无需 ST-LINK。实板入口在 App/main.c。
 * 用构造的加速度、按键、编码器、串口数据调用实板共用的函数，不能模拟机械稳定性。
 * 在 Car_Sample 或 PID_Update 上打断点，即可观察三环的数据流。 */
#include "CarTest.h"
#include "Car.h"
#include "Config.h"
#include "Remote.h"
#include "Drive.h"
#include "Text.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

static uint32_t now;
// 将车身竖直时的安装角转换为 MPU 的原始计数，每 g 约 2048 个计数。
static Sample upright = {.gy = 16};
static char response[96];

void Serial_Send(const char *s)
{
    assert(strlen(s) < sizeof response);
    strcpy(response, s);
}

static void Packet(const char *s)
{
    while (*s) Remote_Byte((uint8_t)*s++, now);
}

static void Step(const Sample *s, uint8_t key)
{
    now += 10;
    Car_Key(key, now);
    Car_Sample(s, now, 10);
}

static void Start(void)
{
    Car_Init(10.0f, 1);  // 10 仅为测试用例的减速比，未用作实际电机参数
    for (int i = 0; i < 140; i++) Step(&upright, 0);
    assert(car.state == READY && car.gyroBias == 16);
    for (int i = 0; i < 130; i++) Step(&upright, 1);
    assert(car.state == RUNNING);
    Step(&upright, 0);
}

static void CheckLock(CarState reason)
{
    assert(car.state == reason && !car.leftPWM && !car.rightPWM);
    Packet("[stop]");
    Step(&upright, 2);
    for (int i = 0; i < 40; ++i) Step(&upright, 0);
    for (int i = 0; i < 150; ++i) Step(&upright, 1);
    assert(car.state == reason && !car.leftPWM && !car.rightPWM);
}

static void CheckTrial(void)
{
    Start();
    // 纯软件注入大请求，确认即使 PID 饱和，实际指令也受斜率和上限约束。
    AnglePID.Target = -30;
    for (int i=0; i<8; ++i) {
        int old = car.leftPWM;
        Step(&upright, 0);
        assert(car.leftPWM == car.rightPWM && car.leftPWM <= TRIAL_PWM_MAX);
        assert(car.leftPWM <= old + TRIAL_PWM_STEP);
    }
    assert(car.leftPWM == TRIAL_PWM_MAX);
    AnglePID.Target = 30;
    Step(&upright, 0);
    assert(!car.leftPWM && !car.rightPWM);
    Step(&upright, 0);
    assert(car.leftPWM == -TRIAL_PWM_STEP && car.rightPWM == -TRIAL_PWM_STEP);
    Step(&upright, 4);
    assert(car.state == STOPPED && !car.leftPWM && !car.rightPWM);

    for (int side=0; side<3; ++side) {
        Start();
        uint32_t since = 0;
        for (int i=1; i<=40 && car.state==RUNNING; ++i) {
            AnglePID.Target = -30;
            Step(&upright, 0);
            if (car.leftPWM >= (side==2 ? HIGH_PWM_MIN : STALL_PWM_MIN) && !since)
                since = now;
            // 单轮仅有噪声脉冲，另一轮正常。第三组两轮都转但输出持续过高。
            if (i%5 == 0) Car_Wheels(side==0 ? 1 : -5, side==1 ? -1 : -5, 50);
        }
        assert(since && now-since == (side==2 ? HIGH_PWM_MS : STALL_MS));
        CheckLock(side==0 ? STALL_LEFT : side==1 ? STALL_RIGHT : HIGH_OUTPUT);
    }
    now = UINT32_MAX - 2900u; // 运行期间毫秒时钟回绕
    Start();
    uint32_t start = car.lastStick;
    while (car.state==RUNNING && now-start <= TRIAL_RUN_MS) Step(&upright,0);
    assert(now-start == TRIAL_RUN_MS);
    CheckLock(TRIAL_END);
    puts("PASS ramp, cap, reversal, SW4, left/right stall, high PWM, trial timeout, latch, wrap");
}

int main(void)
{
    const float tilt = -PITCH_SIGN * PITCH_ZERO_DEG / 57.29578f;
    upright.ax = (int16_t)lroundf(2048 * sinf(tilt));
    upright.az = (int16_t)lroundf(2048 * cosf(tilt));
    // 验证默认值、按键卡住、静止校准和未完成配置时的禁止启动。
    Car_Init(0, 0);
    Sample moving = {.gy = 500, .az = 2048};
    Step(&moving, 0);
    assert(car.samples == 0);
    for (int i = 0; i < 300; i++) Step(&upright, 1);
    assert(car.state == CONFIG_REQUIRED);
    Step(&upright, 0);
    for (int i = 0; i < 150; i++) Step(&upright, 1);
    assert(car.state != RUNNING && car.leftPWM == 0);
    Car_Init(10.0f, 1);
    for (int i = 0; i < 300; i++) Step(&upright, 1);
    assert(car.state == READY);
    Packet("[slider,AngleKp,5.25]");
    assert(AnglePID.Kp == 5.25f);
    Packet("[slider,AngleKp,nan][slider,AngleKp,3.2x][slider,AngleKp,,5]");
    assert(AnglePID.Kp == 5.25f);
    Packet("[slider,AngleKp,");
    now += 200;
    Packet("2]");
    assert(AnglePID.Kp == 5.25f);
    Packet("[");
    for (int i = 0; i < 200; i++) Packet("A");
    Packet("][slider,AngleKp,5]");
    assert(AnglePID.Kp == 5);
    puts("PASS calibration, startup interlock, serial framing and PID tuning");

    Start();
    // 模拟传感器只能取整数。先检查竖直角，再用实测角作目标，验证零误差时无输出。
    assert(fabsf(angle) < 0.03f);
    assert(car.leftPWM == car.rightPWM && fabsf((float)car.leftPWM) <= AnglePID.OutOffset);
    PID_Init(&AnglePID);
    AnglePID.Target = AnglePID.Actual1 = angle;
    Step(&upright, 0);
    assert(car.leftPWM == 0 && car.rightPWM == 0);
    Sample turning = upright;
    turning.gy += PITCH_SIGN * 1638;  // 模拟向前转动约 100 度/秒
    Step(&turning, 0);
    assert(angle > 0.98f && angle < 1.0f && car.leftPWM > 0);
    printf("Pitch=%.3f deg, virtual PWM=%d/%d\n", angle, car.leftPWM, car.rightPWM);
    Packet("[slider,AngleKp,90]");
    assert(AnglePID.Kp == 5); // 运行时禁止写增益
    Packet("[joystick,0,25,-50,0]");
    assert(SpeedPID.Target == 1 && TurnPID.Target == -2);
    Car_Wheels(22 * LEFT_ENC_SIGN, 22 * RIGHT_ENC_SIGN, 50);
    assert(car.leftTotal == 22 * LEFT_ENC_SIGN && car.rightTotal == 22 * RIGHT_ENC_SIGN);
    assert(fabsf(SpeedPID.Actual - 1.0f) < 0.0001f);
    Step(&upright, 0);
    assert(car.leftPWM < car.rightPWM);
    Packet("[key,Plot,1]");
    Remote_SendPlot();
    assert(!strncmp(response, "[plot,", 6));
    // 单独验证摇杆超时。左 0、右 2 转/秒，平均 1、差值 -2，正好跟随目标。
    Start();
    Packet("[joystick,0,25,-50,0]");
    assert(SpeedPID.Target == 1 && TurnPID.Target == -2);
    for (int i = 1; i <= 36; i++) {
        Step(&upright, 0);
        if (i%5 == 0) Car_Wheels(0, 44 * RIGHT_ENC_SIGN, 50);
    }
    assert(car.state == RUNNING);
    assert(SpeedPID.Target == 0 && TurnPID.Target == 0);
    Car_Wheels(22 * LEFT_ENC_SIGN, 22 * RIGHT_ENC_SIGN, 50);
    assert(AnglePID.Target < 0);
    Packet("[stop]");
    assert(car.state == STOPPED && car.leftPWM == 0 && car.rightPWM == 0);
    puts("PASS filter, cascaded PID, steering, telemetry, remote timeout and stop");

    Start();
    Step(NULL, 0);
    assert(car.state == IMU_LOST && !car.calibrated && !car.leftPWM);
    for (int i = 0; i < 300; i++) Step(&upright, 1);
    assert(car.state == READY);
    Start();
    Sample tipped = {.ax = 2048, .gy = 32000};
    for (int i = 0; i < 5; i++) Step(&tipped, 0);
    CheckLock(TRIAL_TILT);
    Step(&upright, 0);
    assert(car.state != RUNNING);
    Start();
    Car_Sample(&upright, now+22, 22);
    assert(car.state == TIMING_FAULT && car.rightPWM == 0);
    Start();
    Step(&upright, 4);
    assert(car.state == STOPPED);
    Start();
    Step(&upright, 1);
    assert(car.state == STOPPED);
    now = UINT32_MAX - 2000u;
    Start(); // 验证软件时钟跨过 32 位无符号整数的最大值
    Drive d = Drive_FromPercent(-25);
    assert(!d.in1 && d.in2 && d.compare == 225);
    d = Drive_FromPercent(130);
    assert(d.in1 && !d.in2 && d.compare == 900);
    CheckKeys();
    CheckTrial();
    puts("PASS IMU loss, fall, loop timeout, key stop, clock wrap and PWM mapping");
    return 0;
}
