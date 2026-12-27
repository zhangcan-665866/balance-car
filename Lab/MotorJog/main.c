/* R4 双轮悬空点动。保留整车引脚；不包含平衡控制、串口遥控或自动试转。
 * 本程序没有电流和电池电压输入，不能替代供电及过流保护。 */
#include "Board.h"
#include "Config.h"
#include "Jog.h"

extern const uint8_t OLED_F6x8[][6];
static Jog jog;

static unsigned Keys(void)
{
    uint16_t a = GPIOA->IDR, b = GPIOB->IDR;
    // 逐键采样，SW4 同时按下时也能停。
    return ((a & KEY1_PIN) ? 0 : SW_LEFT) | ((a & KEY2_PIN) ? 0 : SW_RIGHT) |
           ((b & KEY3_PIN) ? 0 : SW_SELECT) | ((b & KEY4_PIN) ? 0 : SW_STOP);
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

static void CountText(char *out, int32_t n)
{
    unsigned value = n < 0 ? (unsigned)-n : (unsigned)n;
    out[0] = n < 0 ? '-' : '+';
    for (int i = 5; i >= 1; --i) {
        out[i] = '0' + value % 10;
        value /= 10;
    }
}

// 仅在 STBY 为低时刷新。冻结上次点动在停机瞬间的方向修正计数。
static int Show(void)
{
    static const char *const reasonText[] = {
        [FIRST] = "WHEELS OFF GROUND", [USER_STOP] = "STOP", [IDLE] = "ARM TIMEOUT",
        [RELEASED] = "RELEASED", [DONE] = "PULSE DONE", [DEBUG_STOP] = "DEBUG LOCK",
        [MOVING] = "NOT STILL", [NO_TICKS] = "NO TICKS", [WRONG_WHEEL] = "WRONG WHEEL",
        [WRONG_DIR] = "WRONG DIR", [TIMING] = "TIMING", [TOO_FAST] = "FAST / NOISE"
    };
    const char *status = "LOCKED: HOLD SW3";
    if (jog.mode == J_FAULT) status = "FAULT: POWER OFF";
    else if (Debugging()) status = "LOCKED: DEBUG";
    else if (!jog.checked) status = "HAND TURN L AND R";
    else if (jog.checked == 1) status = "HAND TURN R";
    else if (jog.checked == 2) status = "HAND TURN L";
    else if (jog.mode == J_RELEASE) status = "RELEASE SW3";
    else if (jog.mode == J_READY) status = jog.reverse ? "READY -   HOLD 1/2" : "READY +   HOLD 1/2";
    char counts[] = "L+00000    R+00000";
    CountText(counts + 1, jog.left);
    CountText(counts + 12, jog.right);
    if (!Row(4, counts)) return 0;
    IWDG_ReloadCounter();
    if (!Row(5, reasonText[jog.reason])) return 0;
    IWDG_ReloadCounter();
    return Row(7, status);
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
    while (Millis() < 150u) {}
    if (!OLED_Init() || !Row(0, "R4 MOTOR JOG") || !Row(1, "LIFT BOTH WHEELS") ||
        !Row(2, "SW1 LEFT  SW2 RIGHT") || !Row(3, "SW3 +/-   SW4 STOP"))
        for (;;) {}  // 无可用屏幕则保持待机

    // LSI 按 40 kHz 估计约 80 ms。主循环卡住或时基停转时，复位后再次锁定。
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_32);
    IWDG_SetReload(99);
    IWDG_ReloadCounter();
    IWDG_Enable();
    if (!Show()) for (;;) {}
    Encoder_Delta(TIM2);
    Encoder_Delta(TIM3);
    uint32_t prev = Millis();
    jog.changed = jog.stopped = jog.lastMotion = prev;
    for (;;) {
        uint32_t now = Millis();
        if (now == prev) continue;
        uint8_t mode = jog.mode, checked = jog.checked, reverse = jog.reverse, reason = jog.reason;
        unsigned keys = Keys();
        Jog_Step(&jog, now, now - prev, keys, Debugging(), Encoder_Delta(TIM2), Encoder_Delta(TIM3));
        prev = now;
        if (jog.leftPWM || jog.rightPWM) {
            // 输出前复查按键，点动中不做 OLED 通信和延时。
            if (Keys() != jog.wheel || Debugging()) {
                Motor_Stop();
                Jog_Step(&jog, now, 0, SW_STOP, 0, 0, 0);
            } else {
                Motor_Set(jog.leftPWM, jog.rightPWM);
                LED_Set(1);
            }
        }
        if (!jog.leftPWM && !jog.rightPWM) {
            Motor_Stop();
            LED_Set(0);
            if (mode != jog.mode || checked != jog.checked || reverse != jog.reverse || reason != jog.reason) {
                IWDG_ReloadCounter();
                if (!Show()) for (;;) {}
            }
        }
        IWDG_ReloadCounter();
    }
}
