/* 移植自江协第 06 课 main.c。保留三环示例参数，请在实车上重新整定。 */
#include "Balance.h"
#include "Config.h"
#include <math.h>

float angle, angleAcc, angleGyro;
static uint8_t first = 1;

PID_t AnglePID = {					//角度环PID结构体变量，定义的时候同时给部分成员赋初值
	.Kp = 5,						//比例项权重
	.Ki = 0.1,						//积分项权重
	.Kd = 5,						//微分项权重
	
	.OutMax = 100,					//输出限幅的最大值
	.OutMin = -100,					//输出限幅的最小值
	
	.OutOffset = 3,					//输出偏移
	
	.ErrorIntMax = 600,				//误差积分的最大值
	.ErrorIntMin = -600,			//误差积分的最小值
};

PID_t SpeedPID = {					//速度环PID结构体变量，定义的时候同时给部分成员赋初值
	.Kp = 2,						//比例项权重
	.Ki = 0.05,						//积分项权重
	.Kd = 0,						//微分项权重
	
	.OutMax = 20,					//输出限幅的最大值
	.OutMin = -20,					//输出限幅的最小值
	
	.ErrorIntMax = 150,				//误差积分的最大值
	.ErrorIntMin = -150,			//误差积分的最小值
};

PID_t TurnPID = {					//转向环PID结构体变量，定义的时候同时给部分成员赋初值
	.Kp = 4,						//比例项权重
	.Ki = 3,						//积分项权重
	.Kd = 0,						//微分项权重
	
	.OutMax = 50,					//输出限幅的最大值
	.OutMin = -50,					//输出限幅的最小值
	
	.ErrorIntMax = 20,				//误差积分的最大值
	.ErrorIntMin = -20,				//误差积分的最小值
};

void Balance_Reset(void)
{
    // PID_Init 清历史值，保留增益。不要在每次循环里清零，否则积分无法累积。
    PID_Init(&AnglePID);
    PID_Init(&SpeedPID);
    PID_Init(&TurnPID);
    first = 1;
}

void Attitude_Update(const Sample *s, float bias, float seconds)
{
    // 教程第 02 课。加速度给出重力方向，陀螺仪给出转动快慢。
    // atan2f 返回弧度，乘 180/π 转为度。若换了安装轴，两种传感器需一起换轴。
    angleAcc = -PITCH_SIGN * atan2f(s->ax, s->az) * 57.29578f - PITCH_ZERO_DEG;
    if (first) {
        angle = angleAcc; // 首次用实测姿态，避免从 0 度慢慢追赶
        first = 0;
    }
    float rate = PITCH_SIGN * (s->gy - bias) * (2000.0f / 32768.0f);
    angleGyro = angle + rate * seconds;
    angle = 0.01f * angleAcc + 0.99f * angleGyro; // 教程的互补滤波，约每 10 ms 更新
}

static int16_t Limit(float pwm)
{
    if (pwm > PWM_LIMIT) return PWM_LIMIT;
    if (pwm < -PWM_LIMIT) return -PWM_LIMIT;
    return (int16_t)pwm;
}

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

void Balance_Outer(float left, float right)
{
    // 第 04、05 课外环，每 50 ms 一次。单位都是轮轴转/秒。
    SpeedPID.Actual = (left + right) / 2.0f;
    TurnPID.Actual = left - right;
    PID_Update(&SpeedPID);
    PID_Update(&TurnPID);
    AnglePID.Target = SpeedPID.Out; // 串级控制，速度环的输出成为角度环的目标
}
