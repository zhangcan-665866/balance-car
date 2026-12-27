/* 移植自江协第 06 课 main.c。所有增益、限幅、滤波权重统一在本文件包含的 Config.h
 * 中调整，这里只把宏写进 PID 结构体并执行算法，不再保存第二份可调数值。 */
#include "Balance.h"
#include "Config.h"
#include <math.h>

float angle, angleAcc, angleGyro;
static uint8_t first = 1;

PID_t AnglePID = {					//角度环PID结构体变量，定义的时候同时给部分成员赋初值
	.Kp = ANGLE_KP_DEFAULT,			//比例项权重，见 Config.h 第 3 节
	.Ki = ANGLE_KI_DEFAULT,			//积分项权重
	.Kd = ANGLE_KD_DEFAULT,			//微分项权重（对每拍角度变化）
	
	.OutMax = ANGLE_OUT_MAX,		//输出限幅的最大值
	.OutMin = ANGLE_OUT_MIN,		//输出限幅的最小值
	
	.OutOffset = ANGLE_OUT_OFFSET,	//非零输出静摩擦补偿
	
	.ErrorIntMax = ANGLE_INT_MAX,	//误差积分的最大值
	.ErrorIntMin = ANGLE_INT_MIN,	//误差积分的最小值
};

PID_t SpeedPID = {					//速度环PID结构体变量，定义的时候同时给部分成员赋初值
	.Kp = SPEED_KP_DEFAULT,			//比例项权重
	.Ki = SPEED_KI_DEFAULT,			//积分项权重
	.Kd = SPEED_KD_DEFAULT,			//微分项权重
	
	.OutMax = SPEED_OUT_MAX,		//传统速度 PID 输出上限
	.OutMin = SPEED_OUT_MIN,		//传统速度 PID 输出下限
	
	.ErrorIntMax = SPEED_INT_MAX,	//误差积分的最大值
	.ErrorIntMin = SPEED_INT_MIN,	//误差积分的最小值
};

PID_t TurnPID = {					//转向环PID结构体变量，定义的时候同时给部分成员赋初值
	.Kp = TURN_KP_DEFAULT,			//比例项权重
	.Ki = TURN_KI_DEFAULT,			//积分项权重
	.Kd = TURN_KD_DEFAULT,			//微分项权重
	
	.OutMax = TURN_OUT_MAX,			//输出限幅的最大值
	.OutMin = TURN_OUT_MIN,			//输出限幅的最小值
	
	.ErrorIntMax = TURN_INT_MAX,	//误差积分的最大值
	.ErrorIntMin = TURN_INT_MIN,	//误差积分的最小值
};

void Balance_Reset(void)
{
    // PID_Init 清历史值，保留增益。不要在每次循环里清零，否则积分无法累积。
    PID_Init(&AnglePID);
    PID_Init(&SpeedPID);
    PID_Init(&TurnPID);
    first = 1;
}

// 姿态解算模块（互补滤波/MPU6050）：融合加速度倾角与陀螺角速度，得到俯仰角。
void Attitude_Update(const Sample *s, float bias, float seconds)
{
    // 教程第 02 课。加速度给出重力方向，陀螺仪给出转动快慢。
    // atan2f 返回弧度，乘 180/π 转为度。若换了安装轴，两种传感器需一起换轴。
    angleAcc = -PITCH_SIGN * atan2f(s->ax, s->az) * 57.29578f - PITCH_ZERO_DEG;
    if (first) {
        angle = angleAcc; // 首次用实测姿态，避免从 0 度慢慢追赶
        first = 0;
    }
    float rate = PITCH_SIGN * (s->gy - bias) * (GYRO_FULL_SCALE_DPS / GYRO_ADC_HALF_COUNTS);
    angleGyro = angle + rate * seconds;
    angle = ATTITUDE_ACC_WEIGHT * angleAcc + ATTITUDE_GYRO_WEIGHT * angleGyro; // 权重见 Config.h
}

static int16_t Limit(float pwm)
{
    if (pwm > PWM_LIMIT) return PWM_LIMIT;
    if (pwm < -PWM_LIMIT) return -PWM_LIMIT;
    return (int16_t)pwm;
}

// 角度环模块（直立控制/PID）：以融合角为反馈，计算并分配左右电机 PWM。
void Balance_Inner(int16_t *left, int16_t *right)
{
    // 第 03 课角度环，每 10 ms 一次。左、右两个结果由指针写回调用者。
    AnglePID.Actual = angle;
    PID_Update(&AnglePID);
    float average = -AnglePID.Out;
    float half = TurnPID.Out / 2.0f;  // 第 05 课差速转向，左加多少，右就减多少
    *left  = Limit(average + half);
    *right = Limit(average - half);
}
