// 主程序调度模块（初始化/控制周期/安全停机/OLED）：初始化硬件，周期采样并执行控制与显示。
/* R4 双环平衡控制。按住 SW1 等待提示，松开后启动。 */
#include "Board.h"
#include "Config.h"
#include "Trial.h"
#include "Remote.h"
#include "Text.h"
#include <string.h>
#include <stdlib.h>
static void Screen(void);
extern const uint8_t OLED_F6x8[][6];
static char lines[8][22];
static uint8_t block;
uint8_t imuOK, oledOK;

// 每帧 8 行，每行 21 个字符。分批发送，避免 OLED 长时间占用 MPU 共用的 I2C。
static uint8_t Draw(void)
{
    if (!block) Screen();
    unsigned row = block / 7, col = (block % 7) * 3;
    unsigned x = col * 6;
    uint8_t pos[] = {0xB0 | row, 0x10 | (x >> 4), x & 15};
    uint8_t pixels[18] = {0};
    for (unsigned i = 0; i < 3; ++i) {
        unsigned c = (uint8_t)lines[row][col + i];
        if (c >= 32 && c < 127)
            for (unsigned k = 0; k < 6; ++k)
                pixels[6 * i + k] = OLED_F6x8[c - 32][k];
    }
    if (!Bus_Write(OLED_ADDR, 0, pos, sizeof pos) ||
        !Bus_Write(OLED_ADDR, 0x40, pixels, sizeof pixels)) return 0;
    block = (block + 1) % 56;
    return 1;
}

// 每行最多显示 21 个字符，行末预留字符串结束符。
static void Number(unsigned row,const char *label,float value)
{
    strcpy(lines[row],label);
    Text_Add(lines[row],sizeof lines[row],value);
}
static void Append(unsigned row,const char *label,float value)
{
    strncat(lines[row],label,sizeof lines[row]-strlen(lines[row])-1);
    Text_Add(lines[row],sizeof lines[row],value);
}

static void Screen(void)
{
    memset(lines,0,sizeof lines);
    strcpy(lines[0],OLED_TITLE);
    Number(1,"P ",AnglePID.Kp);
    Append(1," D ",AnglePID.Kd);
    Number(2,"Angle ",angle);
    Number(3,"L ",t.left);
    Number(4,"R ",t.right);
    strcpy(lines[5],t.message);
    if(t.stopReason) {
        // 停机快照保留到下次启动，Angle 仍显示当前角度。
        Number(3,"L ",t.stopLeft);
        Append(3," R ",t.stopRight);
        Number(4,"STOP ANG ",t.stopAngle);
        Number(6,"PWM ",t.stopPWM);
        Append(6," PK ",t.peakPWM);
        if(t.phase==LOCKED) strcpy(lines[0],t.stopReason);
        // 运行时不依赖刷屏，结束后回看低速缺反馈记录。
        if(t.warnMask && (t.phase==COOL || t.phase==LOCKED))
            strncat(lines[0],t.warnMask==3?" WARN LR":t.warnMask==1?" WARN L":" WARN R",sizeof lines[0]-1-strlen(lines[0]));
        if(t.phase==FINISHED && !strncmp(t.stopReason,"STALL ",6)) {
            strcpy(lines[0],"STALL TOTAL S50");
        }
    } else {
        Number(6,"Vk ",SpeedPID.Kp);
        Append(6," Vi ",SpeedPID.Ki);
    }
    strcpy(lines[7],t.phase==FINISHED ? "POWER OFF" :
           t.phase==ARMED || t.phase==SETTLE ? "SW1 OR SW4 STOP" : "MOTOR LOCKED");
}

static unsigned Keys(void)
{
    uint16_t a=GPIOA->IDR,b=GPIOB->IDR;
    return ((a&KEY1_PIN)?0:K1) | ((a&KEY2_PIN)?0:K2) |
           ((b&KEY3_PIN)?0:K3) | ((b&KEY4_PIN)?0:K4);
}
static int Debugging(void)
{
    return (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk)!=0;
}

// 蓝牙每 100 ms 上报一次。字段顺序与手机端协议一致，轮速单位为转/秒。
static void Report(uint32_t now)
{
    static uint32_t sent;
    if(t.phase!=ACTIVE || now-sent<TELEMETRY_PERIOD_MS) return;
    sent=now;
    const float values[]={angle,Trial_PeakCommand(),t.left,t.right,
        AnglePID.Target,t.speedL,t.speedR,
    };
    char buf[112]="[pd";
    for(unsigned i=0;i<sizeof values/sizeof values[0];i++) {
        strcat(buf,",");
        Text_Add(buf,sizeof buf,values[i]);
    }
    strcat(buf,"]");
    Serial_Send(buf);
}

int main(void)
{
    Motor_Lock();
    Clock_InitTick();
    KeyLED_Init();
    Motor_Init();
    Motor_Stop();
    Encoder_Init();
    Bus_Init();
    Trial_Init();
    Serial_Init();
    while (Millis()<OLED_STARTUP_DELAY_MS) {}
    oledOK=OLED_Init();
    if (!oledOK) for (;;) {}
    imuOK=MPU_Init();
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_32);
    IWDG_SetReload(99);
    IWDG_ReloadCounter();
    IWDG_Enable();
    uint32_t last=Millis(), drawAt=last;
    while (1) {
        Serial_Poll();
        if (car.state==STOPPED) { Motor_Stop(); Trial_Stop("BT STOP"); }
        uint32_t now=Millis();
        if (t.phase==ACTIVE) {
            unsigned key=Keys();
            if (Debugging()) Trial_Stop("STOP");
            else Trial_CheckStop(key,now);
            if(t.phase==ACTIVE && now-last>CONTROL_LATE_MS) Trial_Stop("TIMING");
        }
        if (t.phase!=FINISHED && now-last>=CONTROL_PERIOD_MS) {
            Sample raw;
            if (imuOK) imuOK=MPU_Read(&raw);
            Trial_Step(imuOK ? &raw : NULL,now,now-last,Keys(),Debugging(),
                       Encoder_Delta(TIM2),Encoder_Delta(TIM3));
            last=now;
            // 提交前再次核对，读传感器期间松键也要撤销输出。
            if (t.phase==ACTIVE) {
                unsigned key=Keys();
                if (Debugging() || (key & ~K1) || !oledOK || !imuOK ||
                    Millis()-now>=CONTROL_PERIOD_MS ||
                    abs(t.pwmL)>HOLD_PEAK_PWM || abs(t.pwmR)>HOLD_PEAK_PWM ||
                    ((t.pwmL || t.pwmR) && t.pwmL*t.pwmR<=0)) Trial_Stop("INTERLOCK");
                else Trial_CheckStop(key,Millis());
                if(t.phase!=ACTIVE) Motor_Stop();
                else if (t.pwmL || t.pwmR) { Motor_Set(t.pwmL,t.pwmR); LED_Set(1); }
                else {
                    Motor_Stop();
                    LED_Set(1); // 运行指示，直立时即使 PWM 为零也能看出已启动
                }
            }
        }

        Report(now);
        Remote_ReportDrive(now);
        if (t.phase!=ACTIVE) {
            Motor_Stop();
            LED_Set(0);
            if (oledOK && now-drawAt>=OLED_REFRESH_MS && (t.phase==FINISHED || Millis()-last<OLED_IDLE_DRAW_WINDOW_MS)) {
                drawAt=now;
                oledOK=Draw();
                if (!oledOK) Trial_Stop("OLED LOST");
            }
        }
        IWDG_ReloadCounter();
    }
}
