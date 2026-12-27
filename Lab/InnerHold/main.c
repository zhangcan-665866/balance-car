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
    strcpy(lines[0],"R4 HOLD 1s");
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
    strcpy(lines[5],t.message);
    strcpy(lines[6],"SW4 STOP");
    strcpy(lines[7],t.phase==FINISHED ? "POWER OFF" :
           (t.phase==READY_ONCE || t.phase==RELEASE) ? "ARMED" : "MOTOR LOCKED");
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
        uint32_t now=Millis();
        if (t.phase==ACTIVE) {
            unsigned key=Keys();
            if (Debugging() || (key & ~K1)) Trial_Stop("STOP");
            else if (!key) Trial_End("RELEASED",now);
            else if (now-t.start>=TRIAL_RUN_MS) Trial_End("TIME LIMIT",now);
            else if (now-last>12) Trial_Stop("TIMING");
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
                    abs(t.pwm)>TRIAL_PWM_MAX) Trial_Stop("INTERLOCK");
                else if (!key) Trial_End("RELEASED",Millis());
                else if (Millis()-t.start>=TRIAL_RUN_MS) Trial_End("TIME LIMIT",Millis());
                else if (t.pwm) { Motor_Set(t.pwm,t.pwm); LED_Set(1); }
                else { Motor_Stop(); LED_Set(0); }
            }
        }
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


