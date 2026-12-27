#include "Sim.h"
#include "Config.h"
#include "Text.h"
#include <string.h>

Preview sim;
#ifdef R4_PD_TUNE
#include "Remote.h"

// 手机接收 [plot,角度,左模拟PWM,右模拟PWM]，失去有效姿态后不发旧数据。
void Sim_Plot(void)
{
    if (!car.plot || !sim.valid) return;
    char line[64] = "[plot,";
    Text_Add(line, sizeof line, angle);
    strcat(line, ",");
    Text_Add(line, sizeof line, sim.left);
    strcat(line, ",");
    Text_Add(line, sizeof line, sim.right);
    strcat(line, "]");
    Serial_Send(line);
}
#else
static float originalKi;
#endif

static void ClearOutput(void)
{
    sim.valid = 0;
    sim.left = sim.right = 0;
    PID_Init(&AnglePID);
}

void Sim_Init(void)
{
    Car_Init(GEAR_RATIO, 0);   // 无论整车是否已整定，此实验都不允许进入 RUNNING
#ifdef R4_PD_TUNE
    AnglePID.Kp = 2.0f;
    AnglePID.Kd = 0;
#else
    originalKi = AnglePID.Ki;
#endif
    AnglePID.Ki = 0;           // 手扶时没有车轮纠偏，默认关闭积分，方便判断方向
    sim = (Preview){0};
}

void Sim_Key(uint8_t key)
{
    // 不调用 Car_Key，SW1 无法启动。SW4 停止计算后，只有 SW2 可以恢复。
    if (key == 4) {
        sim.paused = 1;
        Car_Stop(STOPPED);
    } else if (key == 2) {
        sim.paused = 0;
        Car_Stop(CALIBRATING);
    } else if (key == 3 && !sim.paused) {
#ifdef R4_PD_TUNE
        car.plot ^= 1u;
        return;
#else
        sim.fullPID ^= 1u;
        AnglePID.Ki = sim.fullPID ? originalKi : 0;
#endif
    } else return;
    ClearOutput();
}

void Sim_Update(const Sample *s, uint32_t now, uint32_t dt)
{
    if (sim.paused) return;
    // 复用实车 100 次校准、互补滤波、倾倒和超时检测。未解锁时只更新姿态。
    Car_Sample(s, now, dt);
    if (!car.calibrated || car.state != CONFIG_REQUIRED) {
        ClearOutput();
        return;
    }
    // 不调用速度环或转向环。每次恢复计算时先消除微分突跳。
    if (!sim.valid) AnglePID.Actual1 = angle;
    AnglePID.Target = 0;
    Balance_Inner(&sim.left, &sim.right);
    sim.valid = 1;
}

static void Value(char *line, const char *name, float x)
{
    strcpy(line, name);
    if (x > 0) strcat(line, "+");
    Text_Add(line, 22, x);
}

void Sim_Screen(char lines[8][22])
{
    memset(lines, 0, 8 * 22);
#ifdef R4_PD_TUNE
    strcpy(lines[0], car.plot ? "R4 PD TUNE   PLOT ON" : "R4 PD TUNE  PLOT OFF");
#else
    strcpy(lines[0], sim.fullPID ? "R4 PID TEST   PID" : "R4 PID TEST   PD");
#endif
    strcpy(lines[7], "MOTOR LOCKED");
    if (!sim.valid) {
        strcpy(lines[2], Car_Status());
        if (car.state == CALIBRATING) Value(lines[3], "Cal %    ", car.samples);
        else strcpy(lines[4], "SW2  RECALIBRATE");
        return;
    }
    Value(lines[1], "Angle    ", angle);
#ifdef R4_PD_TUNE
    strcpy(lines[2], "Kp ");
    Text_Add(lines[2], 22, AnglePID.Kp);
    strcat(lines[2], " Kd ");
    Text_Add(lines[2], 22, AnglePID.Kd);
#else
    Value(lines[2], "Target   ", AnglePID.Target);
#endif
    Value(lines[3], "SIM PWM L ", sim.left);
    Value(lines[4], "SIM PWM R ", sim.right);
    strcpy(lines[5], sim.left > 0 ? "FORWARD" : sim.left < 0 ? "BACKWARD" : "STOP");
#ifdef R4_PD_TUNE
    strcpy(lines[6], "SW3 PLOT    SW4 STOP");
#else
    strcpy(lines[6], "SW3 PD/PID  SW4 STOP");
#endif
}
