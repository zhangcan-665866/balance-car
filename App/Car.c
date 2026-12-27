/* 整车状态控制。这个文件只做决策，真正读引脚、发 PWM 的地方在 Hardware。
 * 这样的分工允许同一份控制程序在电脑上用虚拟输入测试。 */
#include "Car.h"
#include "Config.h"
#include <math.h>
#include <stdlib.h>

Car car;
static int32_t sumGy;
static uint32_t pressTime;
static uint8_t previousKey, released, holding;
static uint16_t uprightCount;

// 记录上一个控制周期的实际指令持续了多久。每次重新启动都从零开始。
static struct {
    uint32_t start, last, quietL, quietR, high;
    uint8_t locked;
} trial;

static uint8_t ConfigOK(void)
{
    return car.verified && car.ratio > 0.0f && isfinite(car.ratio);
}

void Car_Stop(CarState reason)
{
    // 保护触发后保留第一条故障信息，直到重新上电或复位。SW1、蓝牙不能解锁。
    if (trial.locked) return;
    if (reason == STALL_LEFT || reason == STALL_RIGHT || reason == HIGH_OUTPUT ||
        reason == TRIAL_TILT || reason == TRIAL_END) trial.locked = 1;
    car.state = reason;
    car.leftPWM = car.rightPWM = 0;
    Balance_Reset();        // 清掉积分、旧目标和上次的误差，保留调过的增益
    holding = released = 0; // 要先松开按键，防止倒地扶正后重新启动
    uprightCount = 0;
    if (reason == IMU_LOST || reason == CALIBRATING) {
        car.calibrated = 0;
        car.samples = 0;
        sumGy = 0;
    }
}

void Car_Init(float ratio, uint8_t verified)
{
    trial.locked = 0;
    car = (Car){.ratio = ratio, .verified = verified};
    previousKey = 0;
    Car_Stop(CALIBRATING);
}

const char *Car_Status(void)
{
    static const char *const text[] = {
        "IMU LOST", "KEEP STILL", "SET CONFIG", "READY", "RUN",
        "STOP", "TILT", "TIMEOUT",
        "STALL L", "STALL R", "HIGH PWM", "TRIAL END", "TRIAL TILT"
    };
    return text[car.state];
}

void Car_Key(uint8_t key, uint32_t now)
{
    if (trial.locked) return;
    // key 是消抖之后的键号。last 与 key 不同表示发生了一次变化。
    uint8_t last = previousKey;
    previousKey = key;
    if (key == 0) {
        released = 1;
        holding = 0;
        return;
    }
    if (key == 4) { Car_Stop(STOPPED); return; }
    if (key == 3 && key != last) car.page ^= 1u;
    if (key == 2 && key != last && car.state != RUNNING)
        Car_Stop(CALIBRATING);
    if (key != 1) { holding = 0; released = 0; return; }

    // 刚启动时 SW1 仍被按住。必须先松开，然后再按，才是一次新的停机命令。
    if (car.state == RUNNING) {
        if (last != 1) Car_Stop(STOPPED);
        return;
    }
    if (!released || !ConfigOK() || !car.calibrated || uprightCount < 30 ||
        car.state == IMU_LOST || car.state == CALIBRATING) {
        holding = 0;
        released = 0;
        return;
    }
    if (!holding) {
        holding = 1;
        pressTime = now;
    }
    if (now - pressTime >= ARM_HOLD_MS) {
        Balance_Reset();
        AnglePID.Actual1 = angle; // 刚启动时避免微分项从零跳变
        car.lastStick = now;
        trial.start = trial.last = now;
        trial.quietL = trial.quietR = trial.high = 0;
        car.state = RUNNING;
        holding = released = 0;
    }
}

// 加速限制幅度，减小请求立即生效。换向至少有一次零输出，不带着旧 PWM 反接。
static int16_t TrialPWM(int16_t previous, int16_t request)
{
    if ((int32_t)previous * request < 0) return 0;
    int limit = abs(previous) + TRIAL_PWM_STEP;
    if (limit > TRIAL_PWM_MAX) limit = TRIAL_PWM_MAX;
    if (request > limit) return (int16_t)limit;
    if (request < -limit) return (int16_t)-limit;
    return request;
}

static void TrialOutput(uint32_t now)
{
    uint32_t elapsed = now - trial.last; // 无符号差值允许系统毫秒计数回绕
    trial.last = now;
    int l = abs(car.leftPWM), r = abs(car.rightPWM);
    trial.quietL = l >= STALL_PWM_MIN ? trial.quietL + elapsed : 0;
    trial.quietR = r >= STALL_PWM_MIN ? trial.quietR + elapsed : 0;
    trial.high = (l >= HIGH_PWM_MIN || r >= HIGH_PWM_MIN) ? trial.high + elapsed : 0;
    if (trial.quietL >= STALL_MS) { Car_Stop(STALL_LEFT); return; }
    if (trial.quietR >= STALL_MS) { Car_Stop(STALL_RIGHT); return; }
    if (trial.high >= HIGH_PWM_MS) { Car_Stop(HIGH_OUTPUT); return; }
    if (now - trial.start >= TRIAL_RUN_MS) { Car_Stop(TRIAL_END); return; }

    int16_t left, right;
    Balance_Inner(&left, &right);
    car.leftPWM = TrialPWM(car.leftPWM, left);
    car.rightPWM = TrialPWM(car.rightPWM, right);
}

static uint8_t Still(const Sample *s)
{
    // ±16 g 对应静止约 2048 个计数。用平方比较，避免开平方。
    float x = s->ax, y = s->ay, z = s->az;
    float g2 = x*x + y*y + z*z;
    return g2 > 1800.0f*1800.0f && g2 < 2300.0f*2300.0f &&
           s->gx > -100 && s->gx < 100 && s->gy > -100 && s->gy < 100 &&
           s->gz > -100 && s->gz < 100;
}

void Car_Sample(const Sample *s, uint32_t now, uint32_t dtMs)
{
    if (trial.locked) return;
    // s 是样本地址，s->gy 等价于 (*s).gy。传空指针表示本次读取失败。
    if (!s || (s->ax == 0 && s->az == 0)) { Car_Stop(IMU_LOST); return; }
    if (dtMs == 0 || dtMs > 20) {
        Car_Stop(TIMING_FAULT);
        if (!car.calibrated) { sumGy = 0; car.samples = 0; }
        return;
    }
    if (!car.calibrated) {
        car.state = CALIBRATING;
        if (!Still(s)) { sumGy = 0; car.samples = 0; return; }
        sumGy += s->gy;
        if (++car.samples < 100) return;
        car.gyroBias = sumGy / 100.0f; // 100 次 × 10 ms，静止约一秒求平均
        car.calibrated = 1;
        car.state = ConfigOK() ? READY : CONFIG_REQUIRED;
    }
    Attitude_Update(s, car.gyroBias, dtMs / 1000.0f);
    if (car.state == RUNNING && (!isfinite(angle) || fabsf(angle) >= TRIAL_TILT_DEG)) {
        Car_Stop(TRIAL_TILT);
        return;
    }
    if (!isfinite(angle) || fabsf(angle) > TILT_LIMIT_DEG) {
        Car_Stop(FALLEN);
        return;
    }
    if (fabsf(angle) < ARM_LIMIT_DEG && fabsf(angleAcc) < ARM_LIMIT_DEG && Still(s)) {
        if (uprightCount < 30) uprightCount++;
    } else {
        uprightCount = 0;
        if (holding) { holding = 0; released = 0; }
    }
    if (car.state != RUNNING) return;
    // 摇杆数据过期时把目标速度、转向归零，保持直立控制，消除旧的积分。
    if (now - car.lastStick > REMOTE_TIMEOUT_MS &&
        (SpeedPID.Target != 0 || TurnPID.Target != 0)) {
        PID_Init(&SpeedPID);
        PID_Init(&TurnPID);
        AnglePID.Target = 0;
    }
    TrialOutput(now);
}

void Car_Wheels(int16_t dl, int16_t dr, uint32_t dtMs)
{
    car.leftDelta = dl;
    car.rightDelta = dr;
    // 限制累计范围以免有符号整数溢出，控制本身只使用本次增量。
    if (car.leftTotal > 2000000000 || car.leftTotal < -2000000000) car.leftTotal = 0;
    if (car.rightTotal > 2000000000 || car.rightTotal < -2000000000) car.rightTotal = 0;
    car.leftTotal += dl;
    car.rightTotal += dr;
    if (dtMs == 0 || dtMs > 80) {
        if (car.state == RUNNING) Car_Stop(TIMING_FAULT);
        return;
    }
    if (car.ratio <= 0) return; // 未填减速比也能看脉冲，避免除以零
    float counts = COUNTS_PER_REV * car.ratio * (dtMs / 1000.0f);
    car.leftSpeed = dl * LEFT_ENC_SIGN / counts;
    car.rightSpeed = dr * RIGHT_ENC_SIGN / counts;
    if (car.state == RUNNING) {
        // 左右分别检查，不能让正常轮的脉冲掩盖另一轮堵转或断线。
        if (abs(dl) >= STALL_TICKS_MIN) trial.quietL = 0;
        if (abs(dr) >= STALL_TICKS_MIN) trial.quietR = 0;
        Balance_Outer(car.leftSpeed, car.rightSpeed);
    }
}
