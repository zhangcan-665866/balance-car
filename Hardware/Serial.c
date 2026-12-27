// 串口模块（USART2/接收中断/缓冲队列）：收发字节，供遥控协议和运行数据传输使用。
#include "Board.h"
#include "Config.h"
#include "Remote.h"
#include <string.h>

/* USART2 RXNE 中断接收，每次只存一个字节。一个写指针和一个读指针构成环形队列。
 * 使用 uint8_t 作为下标，255 后自动回到 0。留一个空位区分队满和队空。 */
static volatile uint8_t rx[256], in, out, lost;
static uint8_t tx[256], head, tail;
volatile uint32_t rxCount, dropped;
volatile uint8_t lastRx;

void Serial_Init(void)
{
    // PA2 同时发往 J12、J13；PA3 的来源由 JP3 决定。两者共用一个波特率。
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    GPIO_InitTypeDef io;
    GPIO_StructInit(&io);
    io.GPIO_Pin = UART_TX;
    io.GPIO_Mode = GPIO_Mode_AF_PP;
    io.GPIO_Speed = GPIO_Speed_10MHz;
    GPIO_Init(GPIOA, &io);
    io.GPIO_Pin = UART_RX;
    io.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &io);
    USART_InitTypeDef cfg;
    USART_StructInit(&cfg); // 默认 8N1，全双工
    cfg.USART_BaudRate = UART_BAUD;
    USART_Init(USART2, &cfg);
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    NVIC_SetPriority(USART2_IRQn, 5); // 允许中断控制器把接收事件交给下面的函数
    NVIC_EnableIRQ(USART2_IRQn);
    USART_Cmd(USART2, ENABLE);
}

void USART2_IRQHandler(void)
{
    // STM32F1 先读 SR 再读 DR，清除 RXNE 以及可能的溢出、帧错误标志。
    uint32_t flags = USART2->SR;
    uint8_t byte = (uint8_t)USART_ReceiveData(USART2);
    uint8_t next = (uint8_t)(in + 1u);
    if ((flags & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) || next == out) {
        lost = 1;
        dropped++;
    } else if (flags & USART_SR_RXNE) {
        rx[in] = byte;
        in = next;
        lastRx = byte;
        rxCount++;
    }
}

void Serial_Send(const char *text)
{
    // 只由主循环调用。空间不足则丢整帧，避免产生不完整的回传文本。
    if (strlen(text) > (uint8_t)(tail - head - 1)) { dropped++; return; }
    while (*text) tx[head++] = (uint8_t)*text++;
}

void Serial_Poll(void)
{
    for (unsigned i = 0; i < 16; i++) { // 每轮限量处理，给控制任务留时间
        if (lost) {
            lost = 0;
            out = in;
            Remote_Clear();
            break;
        }
        if (out == in) break;
        uint8_t b = rx[out];
        out++;
        Remote_Byte(b, Millis());
    }
    if (tail != head && USART_GetFlagStatus(USART2, USART_FLAG_TXE) == SET)
        USART_SendData(USART2, tx[tail++]);
}
