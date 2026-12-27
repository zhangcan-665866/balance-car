/* 江协平衡车第 06 课 → R4 扩展板 / STM32F103C8T6 标准库版
 *
 * 从 main 开始读。初始化只运行一次，while 循环反复执行。
 *   1 ms 看按键，10 ms 读姿态并控制电机，50 ms 读轮速，100 ms 刷新显示内容。
 *   SysTick 中断只计时，串口中断只收字节，运算和 I²C 通信全部在主循环。
 * 默认上电待机。适配自己的机械参数见 Config.h，接线和函数声明见 Board.h。
 */
#include "Board.h"
#include "Config.h"
#include "Car.h"
#include "Remote.h"
#include <stddef.h>

Sample raw;                    // 调试器可展开 raw，看 ax、ay、az、gx、gy、gz
uint8_t imuOK, oledOK, key;
uint32_t sampleMs, maxCycleMs;
static uint32_t lastAngle, lastWheel, lastKey, lastUI, lastDraw, lastRetry;
static uint8_t watchdogStarted;

// 键号连续相同 20 次才接受，免得机械触点弹跳造成一次操作触发多次。
static void ReadKeys(uint32_t now)
{
    static uint8_t candidate, same;
    uint8_t value = Key_Read();
    if (value != candidate) { candidate = value; same = 0; }
    if (same < 20) ++same;
    if (same == 20) key = candidate;
    Car_Key(key, now);
}

static void Control(uint32_t now)
{
    sampleMs = now - lastAngle; // 无符号减法也适用于毫秒计数从最大值回到零
    lastAngle = now;
    uint32_t started = now;
    // &raw 给出地址，让 MPU_Read 把六个结果写到同一份结构体。失败时不用旧样本。
    if (imuOK) imuOK = MPU_Read(&raw);
    Car_Sample(imuOK ? &raw : NULL, now, sampleMs);

    if (now - lastWheel >= 50u) {
        int16_t dl = Encoder_Delta(TIM2); // 左轮 J6
        int16_t dr = Encoder_Delta(TIM3); // 右轮 J7
        Car_Wheels(dl, dr, now - lastWheel);
        lastWheel = now;
    }

    uint32_t used = Millis() - started;
    if (used > maxCycleMs) maxCycleMs = used;
    if (used >= 10u) Car_Stop(TIMING_FAULT);
    // I²C 采样期间也可能按下 SW4。即将写入驱动前再查一次硬件和输出范围。
    if (car.state == RUNNING &&
        (!DRIVE_VERIFIED || !GPIO_ReadInputDataBit(GPIOB, KEY4_PIN) ||
         (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) ||
         car.leftPWM > TRIAL_PWM_MAX || car.leftPWM < -TRIAL_PWM_MAX ||
         car.rightPWM > TRIAL_PWM_MAX || car.rightPWM < -TRIAL_PWM_MAX))
        Car_Stop(STOPPED);
    if (car.state == RUNNING) {
        // 仅首次真正运行时开启独立看门狗。主循环卡死时硬件复位，复位后要重新按键。
        if (!watchdogStarted) {
            IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
            IWDG_SetPrescaler(IWDG_Prescaler_32);
            IWDG_SetReload(124); // 按 40 kHz 典型 LSI 约 100 ms，实际有偏差
            IWDG_ReloadCounter();
            IWDG_Enable();
            watchdogStarted = 1;
        }
        Motor_Set(car.leftPWM, car.rightPWM);
    } else {
        Motor_Stop();
    }
    if (watchdogStarted) IWDG_ReloadCounter();
}

int main(void)
{
    /* 第一部分，初始化。先关驱动，随后才打开各个外设。 */
    Motor_Lock();
    Clock_InitTick();                // 8 MHz 外部晶振，经 PLL 到 72 MHz
    KeyLED_Init();                   // SW1~SW4 上拉输入，PC13 指示灯
    Serial_Init();                   // USART2 蓝牙或 USB 转 TTL
    Encoder_Init();                  // TIM2 和 TIM3 编码器接口
    Motor_Init();                    // TIM1 两路 20 kHz PWM，初始占空比为零
    Bus_Init();                      // J10、J11 共用 PB6 / PB7
    Car_Init(GEAR_RATIO, DRIVE_VERIFIED);
    while (Millis() < 100u) { }      // 等传感器和屏幕上电，运行时不再长延时
    oledOK = OLED_Init();
    imuOK = MPU_Init();
    OLED_Show();
    lastAngle = lastWheel = lastKey = lastRetry = lastUI = lastDraw = Millis();

    /* 第二部分，循环调度。先处理停机，再处理控制，最后利用剩余时间刷新屏幕。 */
    while (1) {
        uint32_t now = Millis();
        // 独立读取 SW4，哪怕与别的键同时按下也优先停机。调试器连接时禁止驱动。
        if (!GPIO_ReadInputDataBit(GPIOB, KEY4_PIN) ||
            (car.state == RUNNING && (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk)))
            Car_Stop(STOPPED);
        Serial_Poll();               // 取串口接收队列里的字节，处理完整的 [命令]
        if (now != lastKey) {
            lastKey = now;
            ReadKeys(now);
        }
        if (car.state != RUNNING && GPIO_ReadOutputDataBit(GPIOB, STBY))
            Motor_Stop();            // 收到停止命令后，不用等下一次 10 ms 控制
        if (now - lastAngle >= 10u) Control(now);
        LED_Set(car.state == RUNNING);
        if (now - lastRetry >= 1000u && !imuOK) {
            lastRetry = now;
            imuOK = MPU_Init();      // 传感器恢复后重新校准，仍需手动启动
        }
        if (now - lastUI >= 100u) {
            lastUI = now;
            OLED_Show();             // 更新内存里的字符串
            Remote_SendPlot();       // 如果开启回传，每秒发送 10 组数据
        }
        if (oledOK && now - lastDraw >= 2u && Millis() - lastAngle < 7u) {
            lastDraw = now;
            oledOK = OLED_Step();    // 总线一次只发一个字符，避免长时间占用
        }
    }
}
