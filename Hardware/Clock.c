// 时基模块（SysTick/毫秒计时/微秒延时）：为控制周期和总线时序提供时间基准。
#include "Board.h"

/* SysTick 是内核的递减计数器。每 1 ms 到零一次，触发下面的中断。
 * volatile 告诉编译器，中断可能随时改变 tick，每次读取都要重新访问。 */
static volatile uint32_t tick;
void SysTick_Handler(void) { tick++; }
uint32_t Millis(void) { return tick; }

void Clock_InitTick(void)
{
    SystemCoreClockUpdate();  // 根据时钟寄存器更新变量。实际晶振仍须是 8 MHz
    if (SystemCoreClock != 72000000u || SysTick_Config(SystemCoreClock / 1000u)) {
        Motor_Lock();
        for (;;) { }          // 断点：检查晶振和 SystemCoreClock
    }
}

void Delay_us(uint32_t us)
{
    // 总线小延时使用 SysTick 当前计数值。只传入小于 1000 us 的数。
    uint32_t before = SysTick->VAL;
    uint32_t cycles = us * 72u;
    for (;;) {
        uint32_t now = SysTick->VAL;
        uint32_t passed = before >= now ? before - now : before + SysTick->LOAD + 1u - now;
        if (passed >= cycles) break;
    }
}
