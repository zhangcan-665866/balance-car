/* 仅用于悬空单次双轮方向检查。严禁落地使用。 */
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
    strcpy(lines[0],"R4 DUAL 150ms");
    strcpy(lines[1],"LIFT BOTH WHEELS");
    strcpy(lines[2],"Angle ");
    Text_Add(lines[2],22,angle);
    strcpy(lines[3],"L ");
    Text_Add(lines[3],22,t.left);
    strcpy(lines[4],"R ");
    Text_Add(lines[4],22,t.right);
    strcpy(lines[5],t.message);
    strcpy(lines[6],"SW4 STOP");
    strcpy(lines[7],t.phase==FINISHED ? "POWER OFF" :
           t.phase>=RELEASE ? "LIVE TEST" : "MOTOR LOCKED");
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
            if (Keys()!=K1 || Debugging()) Trial_Stop("RELEASE / STOP");
            else if (now-t.start>=PULSE_MS) Trial_Stop("PULSE DONE");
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
                if (Keys()!=K1 || Debugging() || !oledOK || !imuOK ||
                    Millis()-now>=10 || Millis()-t.start>=PULSE_MS ||
                    abs(t.pwm)>TRIAL_PWM_MAX) Trial_Stop("INTERLOCK");
                else {Motor_Set(t.pwm,t.pwm); LED_Set(1);}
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
