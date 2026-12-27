// I2C总线模块（软件模拟/读写）：产生总线时序并提供寄存器读写接口，供MPU和OLED使用。
#include "Board.h"

/* 江协软件 I2C 思路，R4 只初始化一条总线。只在主循环操作，避免被另一次通信打断。
 * 开漏 OD：写 0 主动拉低，写 1 释放引脚，由外部电阻上拉至 3.3 V。
 * 两根线空闲时都应该是高电平。没有模块时，超时返回 0，不一直卡住。 */
void Bus_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitTypeDef cfg;
    GPIO_StructInit(&cfg);
    GPIO_SetBits(GPIOB, SCL_PIN | SDA_PIN);
    cfg.GPIO_Pin = SCL_PIN | SDA_PIN;
    cfg.GPIO_Mode = GPIO_Mode_Out_OD;
    cfg.GPIO_Speed = GPIO_Speed_10MHz;
    GPIO_Init(GPIOB, &cfg);
    cfg.GPIO_Pin = IMU_INT;
    cfg.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &cfg);
}

static void SDA(uint8_t bit)
{
    GPIO_WriteBit(GPIOB, SDA_PIN, bit ? Bit_SET : Bit_RESET);
    Delay_us(3);
}
static void Low(void)
{
    GPIO_ResetBits(GPIOB, SCL_PIN);
    Delay_us(2);
}
static uint8_t High(void)
{
    GPIO_SetBits(GPIOB, SCL_PIN);
    for (int i = 0; i < 30; ++i) {
        if (GPIO_ReadInputDataBit(GPIOB, SCL_PIN)) {
            Delay_us(4);
            return 1;
        }
        Delay_us(1);
    }
    return 0;
}
static uint8_t Start(void)
{
    SDA(1);
    if (!High() || !GPIO_ReadInputDataBit(GPIOB, SDA_PIN)) return 0;
    SDA(0); // SCL 为高时，SDA 下降沿代表开始
    Low();
    return 1;
}
static void Stop(void)
{
    Low();
    SDA(0);
    (void)High();
    SDA(1);
}
static uint8_t Send(uint8_t byte)
{
    for (uint8_t mask = 0x80; mask; mask >>= 1) {
        SDA(byte & mask); // 用 & 做按位与，逐个取出最高位到最低位
        if (!High()) return 0;
        Low();
    }
    SDA(1);               // 第 9 拍交给从机，应答 ACK 时它会拉低 SDA
    if (!High()) return 0;
    uint8_t ack = !GPIO_ReadInputDataBit(GPIOB, SDA_PIN);
    Low();
    return ack;
}
static uint8_t Receive(uint8_t *out, uint8_t last)
{
    SDA(1);
    uint8_t v = 0;
    for (int i = 0; i < 8; i++) {
        if (!High()) return 0;
        v = (v << 1) | GPIO_ReadInputDataBit(GPIOB, SDA_PIN);
        Low();
    }
    SDA(last);           // 最后一个字节发 NACK，告诉从机不用再发
    if (!High()) return 0;
    Low();
    SDA(1);
    *out = v;            // 通过指针把接收结果写回，函数返回值另表成功或失败
    return 1;
}
uint8_t Bus_Write(uint8_t addr, uint8_t reg, const uint8_t *data, uint8_t size)
{
    // 这里 addr 是 7 位从机地址。左移一位，最低位 0 表示写，1 表示读。
    uint8_t ok = Start() && Send(addr << 1) && Send(reg);
    for (uint8_t i = 0; ok && i < size; i++) ok = Send(data[i]);
    Stop();
    return ok;
}
uint8_t Bus_Read(uint8_t addr, uint8_t reg, uint8_t *data, uint8_t size)
{
    uint8_t ok = Start() && Send(addr << 1) && Send(reg)
              && Start() && Send((addr << 1) | 1u);
    for (uint8_t i = 0; ok && i < size; i++)
        ok = Receive(&data[i], i + 1 == size);
    Stop();
    return ok;
}
