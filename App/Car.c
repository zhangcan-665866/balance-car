// 整车状态机模块（校准/状态/停机保护）：维护车辆运行状态并协调平衡控制。
/* 整车状态控制。这个文件只做决策，真正读引脚、发 PWM 的地方在 Hardware。
 * 这样的分工允许同一份控制程序在电脑上用虚拟输入测试。 */
#include "Car.h"
#include "Config.h"
#include <math.h>
#include <stdlib.h>

Car car;
static int32_t sumGy;
static uint8_t ConfigOK(void)
{
    return car.verified && car.ratio > 0.0f && isfinite(car.ratio);
}

void Car_Stop(CarState reason)
{
    car.state = reason;
    Balance_Reset();        // 清掉积分、旧目标和上次的误差，保留调过的增益
    if (reason == IMU_LOST || reason == CALIBRATING) {
        car.calibrated = 0;
        car.samples = 0;
        sumGy = 0;
    }
}

void Car_Init(float ratio, uint8_t verified)
{
    car = (Car){.ratio = ratio, .verified = verified};
    Car_Stop(CALIBRATING);
}

const char *Car_Status(void)
{
    static const char *const text[] = {
        "IMU LOST", "KEEP STILL", "SET CONFIG", "READY", "RUN",
        "STOP", "TILT", "TIMEOUT"
    };
    return text[car.state];
}

static uint8_t Still(const Sample *s)
{
    // ±16 g 对应静止约 2048 个计数。用平方比较，避免开平方。
    float x = s->ax, y = s->ay, z = s->az;
    float g2 = x*x + y*y + z*z;
    return g2 > IMU_STILL_ACC_MIN*IMU_STILL_ACC_MIN && g2 < IMU_STILL_ACC_MAX*IMU_STILL_ACC_MAX &&
           s->gx > -IMU_STILL_GYRO_MAX && s->gx < IMU_STILL_GYRO_MAX &&
           s->gy > -IMU_STILL_GYRO_MAX && s->gy < IMU_STILL_GYRO_MAX &&
           s->gz > -IMU_STILL_GYRO_MAX && s->gz < IMU_STILL_GYRO_MAX;
}

void Car_Sample(const Sample *s, uint32_t dtMs)
{
    // s 是样本地址，s->gy 等价于 (*s).gy。传空指针表示本次读取失败。
    if (!s || (s->ax == 0 && s->az == 0)) { Car_Stop(IMU_LOST); return; }
    if (dtMs == 0 || dtMs > IMU_SAMPLE_MAX_DT_MS) {
        Car_Stop(TIMING_FAULT);
        if (!car.calibrated) { sumGy = 0; car.samples = 0; }
        return;
    }
    if (!car.calibrated) {
        car.state = CALIBRATING;
        if (!Still(s)) { sumGy = 0; car.samples = 0; return; }
        sumGy += s->gy;
        if (++car.samples < IMU_CALIB_SAMPLES) return;
        car.gyroBias = sumGy / (float)IMU_CALIB_SAMPLES; // 样本数和周期见 Config.h
        car.calibrated = 1;
        car.state = ConfigOK() ? READY : CONFIG_REQUIRED;
    }
    Attitude_Update(s, car.gyroBias, dtMs / 1000.0f);
    if (!isfinite(angle) || fabsf(angle) > TILT_LIMIT_DEG) {
        Car_Stop(FALLEN);
        return;
    }
}
