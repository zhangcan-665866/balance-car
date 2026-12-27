/* 只给断开两台电机的 R4 测输出电压。独立入口，不参与整车构建。
 * 复用工程的 TIM1、方向脚、按键、时基和 OLED 初始化。没有 PID 或遥控入口。 */
#include "Board.h"
#include "Config.h"
#include "Bench.h"

extern const uint8_t OLED_F6x8[][6];

static int Row(uint8_t page, const char *s)
{
    uint8_t pos[] = { (uint8_t)(0xB0 | page), 0x10, 0 };
    uint8_t pixels[126] = {0};
    for (int i = 0; i < 21 && s[i]; i++)
        for (int k = 0; k < 6; k++)
            pixels[i * 6 + k] = OLED_F6x8[(unsigned char)s[i] - ' '][k];
    return Bus_Write(OLED_ADDR, 0, pos, sizeof pos) &&
           Bus_Write(OLED_ADDR, 0x40, pixels, sizeof pixels);
}

static uint8_t Keys(void)
{
    uint16_t a = GPIOA->IDR, b = GPIOB->IDR;
    return ((a & KEY1_PIN) ? 0 : LEFT_KEY) | ((a & KEY2_PIN) ? 0 : RIGHT_KEY) |
           ((b & KEY3_PIN) ? 0 : SELECT_KEY) | ((b & KEY4_PIN) ? 0 : STOP_KEY);
}

static int Debugging(void)
{
    return (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0;
}

int main(void)
{
    Motor_Lock();
    Clock_InitTick();
    KeyLED_Init();
    Motor_Init();
    Motor_Stop();
    Bus_Init();
    while (Millis() < 150u) {}
    // 屏幕不可用就保持待机。实际输出期间不做屏幕通信。
    if (!OLED_Init() || !Row(0, "TB6612 VOLT TEST") ||
        !Row(1, "UNPLUG BOTH MOTORS!") || !Row(3, "SW1 J20   SW2 J21") ||
        !Row(4, "HOLD: 25% MAX 3s") || !Row(5, "SW3 +/-   SW4 LOCK"))
        for (;;) {}

    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_32);
    IWDG_SetReload(249);
    IWDG_ReloadCounter();
    IWDG_Enable();
    Bench b = {.changed = Millis()};
    int shown = -1;
    uint32_t previous = Millis();
    for (;;) {
        uint32_t now = Millis();
        if (now == previous) continue; // 时基停转时不喂狗
        previous = now;
        int debug = Debugging();
        Bench_Step(&b, now, Keys(), debug);
        int left = b.state == TEST_LEFT, right = b.state == TEST_RIGHT;
        if (left || right) {
            // 抵消整车轮向配置，让两对端子均按 1 脚相对 2 脚的电压标正负。
            int sign = b.reversed ? -25 : 25;
            Motor_Set(left ? sign * LEFT_MOTOR_SIGN : 0,
                      right ? sign * RIGHT_MOTOR_SIGN : 0);
            LED_Set(1);
        } else {
            Motor_Stop();
            LED_Set(0);
            int view = debug ? 0 : b.state == LOCKED ? 1 : b.state == WAIT_RELEASE ? 2 :
                       b.reversed ? 4 : 3;
            static const char *const status[] = {
                "LOCKED: DEBUG", "LOCKED: HOLD SW3 1s", "RELEASE SW3",
                "READY +   HOLD 1/2", "READY -   HOLD 1/2"
            };
            if (shown != view) {
                if (!Row(7, status[view])) for (;;) {} // 待机，等看门狗复位
                shown = view;
            }
        }
        IWDG_ReloadCounter();
    }
}
