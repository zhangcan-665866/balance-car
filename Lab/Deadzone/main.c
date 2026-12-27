/* R4 双轮悬空点动。保留整车引脚；不包含平衡控制、串口遥控或自动试转。
 * 本程序没有电流和电池电压输入，不能替代供电及过流保护。 */
#include "Board.h"
#include "Config.h"
#include "Scan.h"

extern const uint8_t OLED_F6x8[][6];
static Scan scan;

static unsigned Keys(void)
{
    uint16_t a = GPIOA->IDR, b = GPIOB->IDR;
    // 逐键采样，SW4 同时按下时也能停。
    return ((a & KEY1_PIN) ? 0 : LEFT_KEY) | ((a & KEY2_PIN) ? 0 : RIGHT_KEY) |
           ((b & KEY3_PIN) ? 0 : DIR_KEY) | ((b & KEY4_PIN) ? 0 : STOP_KEY);
}

static int Debugging(void)
{
    return (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0;
}

static int Row(uint8_t page, const char *s)
{
    uint8_t pos[] = { (uint8_t)(0xB0 | page), 0x10, 0 };
    uint8_t pixels[126] = {0};
    for (int i = 0; i < 21 && s[i]; ++i)
        for (int k = 0; k < 6; ++k)
            pixels[i * 6 + k] = OLED_F6x8[(unsigned char)s[i] - ' '][k];
    return Bus_Write(OLED_ADDR, 0, pos, sizeof pos) &&
           Bus_Write(OLED_ADDR, 0x40, pixels, sizeof pixels);
}

static void Two(char *p,unsigned n)
{
    if(n) { p[0]='0'+n/10; p[1]='0'+n%10; }
}

// 屏幕通信只在电机关闭后执行。每次点动结束后更新结果。
static int Show(void)
{
    for(int i=0;i<4;i++) {
        char line[]="L+  -- -- -- MED --%";
        line[0]=(i&1)?'R':'L';
        line[1]=i>=2?'-':'+';
        for(int k=0;k<3;k++) Two(line+4+k*3,scan.samples[i][k]);
        Two(line+17,Scan_Median(scan.samples[i]));
        if(!Row(i+2,line)) return 0;
        IWDG_ReloadCounter();
    }
    const char *msg=scan.status ? scan.status : "WHEELS OFF GROUND";
    const char *action="RELEASE / WAIT";
    if(scan.phase==FAULT) action="POWER OFF";
    else if(scan.checked!=3)
        action=!scan.checked?"HAND TURN L AND R":scan.checked==1?"HAND TURN R":"HAND TURN L";
    else if(scan.phase==READY_SCAN) action=scan.reverse?"READY - HOLD 1/2":"READY + HOLD 1/2";
    return Row(6,msg) && Row(7,action);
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
    while(Millis()<150u) {}
    if(!OLED_Init() || !Row(0,"R4 DEADZONE LIFT BOTH") || !Row(1,"1:L 2:R 3:+/- 4:STOP")) for(;;) {}
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_32);
    IWDG_SetReload(99);
    IWDG_ReloadCounter();
    IWDG_Enable();
    if(!Show()) for(;;) {}
    Encoder_Delta(TIM2);
    Encoder_Delta(TIM3);
    uint32_t prev=Millis();
    for(;;) {
        uint32_t now=Millis();
        if(now==prev) continue;
        unsigned phase=scan.phase, checked=scan.checked;
        Scan_Step(&scan,now,now-prev,Keys(),Debugging(),Encoder_Delta(TIM2),Encoder_Delta(TIM3));
        prev=now;
        if(scan.pwm && (Keys()!=scan.wheel || Debugging() || Millis()-now>1)) {
            Motor_Stop();
            Scan_Step(&scan,now,0,STOP_KEY,0,0,0);
        }
        if(scan.pwm) {
            int left=scan.wheel==LEFT_KEY;
            Motor_Set(left?scan.pwm:0,left?0:scan.pwm);
            LED_Set(1);
        } else {
            Motor_Stop();
            LED_Set(0);
            if(phase!=scan.phase || checked!=scan.checked) {
                if(scan.phase==REST) {
                    char progress[]="L+ --%  HOLD KEY";
                    progress[0]=scan.wheel==LEFT_KEY?'L':'R';
                    progress[1]=scan.reverse?'-':'+';
                    Two(progress+3,scan.duty);
                    if(!Row(7,progress)) for(;;) {}
                } else if(!Show()) for(;;) {}
            }
        }
        IWDG_ReloadCounter();
    }
}
