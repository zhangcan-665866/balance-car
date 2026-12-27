// 遥控通信模块（串口协议/参数调整/状态上报）：解析收到的命令并报告运行数据。
/* 第 06 课蓝牙文本协议。中断只收字节，拆包、校验和修改参数在主循环执行。
 * 例如 [slider,AngleKp,5]、[stop]。 */
#include "Remote.h"
#include "Config.h"
#include "Text.h"
#include "Settings.h"
#include "Trial.h"
#include "Car.h"

#include <string.h>

static char packet[96];
static uint8_t count, receiving;
static uint32_t lastByte;

// 单独发目标、左轮实测、右轮实测（转/秒），保持原 pd 帧字段不变。
void Remote_ReportDrive(uint32_t now)
{
    static uint32_t sent;
    static int moving;
    if(t.phase!=ACTIVE) { moving=0; return; }
    int requested=t.speedLevel!=0;
    if(!requested && !moving) return;
    if(requested && moving && now-sent<DRIVE_REPORT_PERIOD_MS) return;
    moving=requested;
    sent=now;
    char buf[40]="[v,";
    Text_Add(buf,sizeof buf,SpeedPID.Target);
    strcat(buf,",");
    Text_Add(buf,sizeof buf,t.speedL);
    strcat(buf,",");
    Text_Add(buf,sizeof buf,t.speedR);
    strcat(buf,"]");
    Serial_Send(buf);
}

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
        float value;
        if (!Number(field[2], &value) || !Settings_Set(field[1], value)) {
            Serial_Send("[ERR]"); return;
        }
    } else if (!strcmp(packet, "save")) {
        if (n!=1 || !Settings_Save()) { Serial_Send("[ERR]"); return; }
    } else if (n == 1) {
        int direction;
        if (!strcmp(packet,"forward")) direction=1;
        else if (!strcmp(packet,"backward")) direction=-1;
        else if (!strcmp(packet,"brake")) direction=0;
        else return;
        if (!Trial_Drive(direction,now)) { Serial_Send("[ERR]"); return; }
    } else return;
    Serial_Send("[OK]");
}

void Remote_Byte(uint8_t byte, uint32_t now)
{
    if (now - lastByte > REMOTE_FRAME_TIMEOUT_MS) Remote_Clear();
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
