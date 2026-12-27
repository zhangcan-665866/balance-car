/* 扶车直立环，按住才运行。 */
#include "Board.h"
#include "Config.h"
#include "Trial.h"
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

static void Screen(void)
{
    memset(lines,0,sizeof lines);
#ifdef R4_RUN10
    strcpy(lines[0],"R4 PD 10s S50 T+6");
#elif defined(R4_RUN3)
    strcpy(lines[0],"R4 SW1 RUN 3s");
#elif defined(R4_GROUND_TUNE)
    strcpy(lines[0],"R4 PD START15");
#else
    strcpy(lines[0],"R4 SW1 PD 1s");
#endif
    strcpy(lines[1],"P ");
    Text_Add(lines[1],22,AnglePID.Kp);
    strcat(lines[1]," D ");
    Text_Add(lines[1],22,AnglePID.Kd);
    strcpy(lines[2],"Angle ");
    Text_Add(lines[2],22,angle);
    strcpy(lines[3],"L ");
    Text_Add(lines[3],22,t.left);
    strcpy(lines[4],"R ");
    Text_Add(lines[4],22,t.right);
#ifdef R4_GROUND_TUNE
    // 闭环时暂停刷屏，因此预先给出松键停机提示。
    strcpy(lines[5],t.message);
#else
    strcpy(lines[5],t.message);
#endif
    strcpy(lines[6],"SW4 STOP");
#ifdef R4_GROUND_TUNE
    if(t.phase==FINISHED || t.phase==COOL) {
        strcpy(lines[6],"PWM ");
        Text_Add(lines[6],22,t.lastPWM);
        strcat(lines[6]," PK ");
        Text_Add(lines[6],22,t.peakPWM);
    }
#endif
#ifdef R4_RUN10
    if(t.stopReason) {
        // 第 3 行仍然显示当前角度，便于再启动时扶正。
        strcpy(lines[3],"L ");
        Text_Add(lines[3],22,t.stopLeft);
        strcat(lines[3]," R ");
        Text_Add(lines[3],22,t.stopRight);
        strcpy(lines[4],"STOP ANG ");
        Text_Add(lines[4],22,t.stopAngle);
        strcpy(lines[6],"PWM ");
        Text_Add(lines[6],22,t.stopPWM);
        strcat(lines[6]," PK ");
        Text_Add(lines[6],22,t.peakPWM);
        if(t.phase==LOCKED) strcpy(lines[0],t.stopReason);
        // 运行时不依赖刷屏，结束后回看低速缺反馈记录。
        if(t.warnMask && (t.phase==COOL || t.phase==LOCKED))
            strncat(lines[0],t.warnMask==3?" WARN LR":t.warnMask==1?" WARN L":" WARN R",sizeof lines[0]-1-strlen(lines[0]));
        if(t.phase==FINISHED && !strncmp(t.stopReason,"STALL ",6)) {
            strcpy(lines[0],"STALL TOTAL S50");
        }
    }
#endif
    strcpy(lines[7],t.phase==FINISHED ? "POWER OFF" :
#ifdef R4_RUN3
           t.phase==ARMED || t.phase==SETTLE ? "SW1 OR SW4 STOP" : "MOTOR LOCKED");
#elif defined(R4_GROUND_TUNE)
           t.phase==HOLDING ? "RELEASE TO STOP" : "MOTOR LOCKED");
#else
           t.phase==HOLDING ? "HOLDING SW1" : "MOTOR LOCKED");
#endif
}

static unsigned Keys(void)
{
    uint16_t a=GPIOA->IDR,b=GPIOB->IDR;
    return ((a&KEY1_PIN)?0:K1) | ((a&KEY2_PIN)?0:2) |
           ((b&KEY3_PIN)?0:K3) | ((b&KEY4_PIN)?0:K4);
}
static int Debugging(void)
{
    return (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk)!=0;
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
    while (Millis()<150u) {}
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
            if (Debugging() || (key & ~K1)) Trial_Stop("STOP");
#ifdef R4_RUN3
            else Trial_CheckStop(key,now);
            if(t.phase==ACTIVE && now-last>12) Trial_Stop("TIMING");
#else
            else if (!key) Trial_End("RELEASED",now);
#ifndef R4_GROUND_TUNE
            else if (now-t.start>=TRIAL_RUN_MS) Trial_End("TIME LIMIT",now);
#endif
            else if (now-last>12) Trial_Stop("TIMING");
#endif
        }
        if (t.phase!=FINISHED && now-last>=10u) {
            Sample raw;
            if (imuOK) imuOK=MPU_Read(&raw);
            Trial_Step(imuOK ? &raw : NULL,now,now-last,Keys(),Debugging(),
                       Encoder_Delta(TIM2),Encoder_Delta(TIM3));
            last=now;
            // 提交前再次核对，读传感器期间松键也要撤销输出。
            if (t.phase==ACTIVE) {
                unsigned key=Keys();
                if (Debugging() || (key & ~K1) || !oledOK || !imuOK ||
                    Millis()-now>=10 ||
                    abs(t.pwm)>HOLD_PEAK_PWM) Trial_Stop("INTERLOCK");
#ifdef R4_RUN3
                else Trial_CheckStop(key,Millis());
                if(t.phase!=ACTIVE) Motor_Stop();
#else
                else if (!key) Trial_End("RELEASED",Millis());
#ifndef R4_GROUND_TUNE
                else if (Millis()-t.start>=TRIAL_RUN_MS) Trial_End("TIME LIMIT",Millis());
#endif
#endif
                else if (t.pwm) { Motor_Set(t.pwm,t.pwm); LED_Set(1); }
                else {
                    Motor_Stop();
#ifdef R4_GROUND_TUNE
                    LED_Set(1); // 运行指示，直立时即使 PWM 为零也能看出已启动
#else
                    LED_Set(0);
#endif
                }
            }
        }

#ifdef R4_GROUND_TUNE
        // 避免在闭环期间整屏刷新。蓝牙每 100 ms 报告角度、实际指令和左右编码器累计值。
        static uint32_t sent;
        if(t.phase==ACTIVE && now-sent>=100) {
            sent=now;
            char buf[72]="[pd,";
            Text_Add(buf,sizeof buf,angle);
            strcat(buf,","); Text_Add(buf,sizeof buf,t.pwm);
            strcat(buf,","); Text_Add(buf,sizeof buf,t.left);
            strcat(buf,","); Text_Add(buf,sizeof buf,t.right);
            strcat(buf,"]"); Serial_Send(buf);
        }
#endif
        if (t.phase!=ACTIVE) {
            Motor_Stop();
            LED_Set(0);
            if (oledOK && now-drawAt>=3 && (t.phase==FINISHED || Millis()-last<6)) {
                drawAt=now;
                oledOK=Draw();
                if (!oledOK) Trial_Stop("OLED LOST");
            }
        }
        IWDG_ReloadCounter();
    }
}















