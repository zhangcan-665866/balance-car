/* 第 06 课蓝牙文本协议。中断只收字节，拆包、校验和修改参数在主循环执行。
 * 例如 [slider,AngleKp,5.2]、[joystick,0,25,-10,0]。 */
#include "Remote.h"
#ifdef R4_EASY
#include "Trial.h"
#endif
#include "Car.h"
#include "Text.h"
#include <string.h>

static char packet[96];
static uint8_t count, receiving;
static uint32_t lastByte;

void Remote_Clear(void) { receiving = count = 0; }

// 小数转浮点数。只接受完整十进制字串，不让空字段、NaN、无穷大或额外字符进入 PID。
static uint8_t Number(const char *s, float *out)
{
    int sign = 1;
    if (*s == '-' || *s == '+') {
        if (*s == '-') sign = -1;
        ++s;
    }
    if (*s < '0' || *s > '9') return 0;
    float v = 0;
    while (*s >= '0' && *s <= '9') {
        v = v * 10 + (*s++ - '0');
        if (v > 1000) return 0;
    }
    if (*s == '.') {
        float unit = 0.1f;
        ++s;
        if (*s < '0' || *s > '9') return 0;
        while (*s >= '0' && *s <= '9') {
            v += (*s++ - '0') * unit;
            unit *= 0.1f;
        }
    }
    if (*s) return 0;
    *out = v * sign;
    return 1;
}

static uint8_t Slider(const char *name, const char *value)
{
#if defined(R4_PD_TUNE) || defined(R4_EASY)
    // 独立 PD 实验和按住运行版使用此白名单。整车蓝牙命令不变。
    if (strcmp(name, "AngleKp") && strcmp(name, "AngleKd")) return 0;
#endif
    // 每项保存变量的地址。找到名称后，*item[i].field = v 就改到了原结构体。
    static const struct { const char *name; float *field; } item[] = {
        {"AngleKp",&AnglePID.Kp}, {"AngleKi",&AnglePID.Ki}, {"AngleKd",&AnglePID.Kd},
        {"SpeedKp",&SpeedPID.Kp}, {"SpeedKi",&SpeedPID.Ki}, {"SpeedKd",&SpeedPID.Kd},
        {"TurnKp",&TurnPID.Kp},   {"TurnKi",&TurnPID.Ki},   {"TurnKd",&TurnPID.Kd},
        {"Offset",&AnglePID.OutOffset}
    };
    float v;
    if (car.state == RUNNING || !Number(value, &v) || v < 0 || v > 100) return 0;
#ifdef R4_EASY
    // 只在待机且没有按键时调参。长按过程中和输出期间冻结增益。
    if (t.phase!=LOCKED || t.lastKey || car.state!=CONFIG_REQUIRED) return 0;
    if (v > (!strcmp(name,"AngleKp") ? 5.0f : 20.0f)) return 0;
#endif
    for (unsigned i = 0; i < sizeof item / sizeof item[0]; ++i) {
        if (strcmp(name, item[i].name) == 0) {
            *item[i].field = v;
            return 1;
        }
    }
    return 0;
}

static void Parse(uint32_t now)
{
    // 将逗号替换为字符串结束符，field 数组保存每段文本的起始地址。
    char *field[5] = {packet};
    unsigned n = 1;
    for (char *s = packet; *s; ++s) {
        if (*s == ',') {
            if (n == 5) return;
            *s = 0;
            field[n++] = s + 1;
        }
    }
    if (!strcmp(packet, "stop") && n == 1) {
        Car_Stop(STOPPED);
    } else if (!strcmp(packet, "key") && n == 3) {
        if (!strcmp(field[1],"Stop")) Car_Stop(STOPPED);
        else if (!strcmp(field[1],"Plot") && !strcmp(field[2],"1")) car.plot = 1;
        else if (!strcmp(field[1],"Plot") && !strcmp(field[2],"0")) car.plot = 0;
        else return;
    } else if (!strcmp(packet, "slider") && n == 3) {
        if (!Slider(field[1], field[2])) { Serial_Send("[ERR]"); return; }
    } else if (!strcmp(packet, "joystick") && n == 5) {
        if (car.state != RUNNING) return;
        float stick[4];
        for (int i = 0; i < 4; i++) {
            if (!Number(field[i+1], &stick[i]) || stick[i] < -100 || stick[i] > 100) return;
        }
        // 顺序 LH、LV、RH、RV。沿用教程的缩放，目标范围 -4 到 +4 转/秒。
        SpeedPID.Target = stick[1] / 25.0f;
        TurnPID.Target = stick[2] / 25.0f;
        car.lastStick = now;
        return; // 连续摇杆帧不逐个回信
    } else return;
    Serial_Send("[OK]");
}

void Remote_Byte(uint8_t byte, uint32_t now)
{
    if (now - lastByte > 100u) Remote_Clear();
    lastByte = now;
    if (byte == '[') { receiving = 1; count = 0; return; }
    if (!receiving) return;
    if (byte == ']') {
        packet[count] = 0;
        Parse(now);
        Remote_Clear();
    } else if (byte < 32 || byte > 126 || count >= sizeof packet - 1) {
        Remote_Clear(); // 丢弃整帧，保留一个位置给字符串末尾的零
    } else packet[count++] = (char)byte;
}

void Remote_SendPlot(void)
{
    // 角度、平均轮速、轮速差。只发文本，不阻塞等待整帧发完。
    if (!car.plot) return;
    char line[64] = "[plot,";
    Text_Add(line, sizeof line, angle);
    strcat(line, ",");
    Text_Add(line, sizeof line, (car.leftSpeed + car.rightSpeed) / 2);
    strcat(line, ",");
    Text_Add(line, sizeof line, car.leftSpeed - car.rightSpeed);
    strcat(line, "]");
    Serial_Send(line);
}
