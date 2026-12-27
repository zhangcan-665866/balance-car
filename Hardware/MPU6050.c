// 传感器模块（MPU6050/加速度/陀螺仪）：配置器件并读取原始采样，供姿态解算使用。
#include "Board.h"
#include "Balance.h"
#include "Config.h"
#include "MPU6050_Reg.h"

volatile uint8_t imuId;

uint8_t MPU_Init(void)
{
    // 先查身份，再按第 06 课依次唤醒、选时钟、设采样率、滤波和量程。
    // 0x68 是器件地址，0x75 是 WHO_AM_I 寄存器地址，&id 是 RAM 中变量的地址。
    uint8_t id = 0;
    uint8_t ok = Bus_Read(IMU_ADDR, MPU6050_WHO_AM_I, &id, 1);
    imuId = id;
    if (!ok || id != 0x68) return 0;
    const uint8_t regs[][2] = {
        {MPU6050_PWR_MGMT_1, 0x01}, {MPU6050_PWR_MGMT_2, 0x00},
        {MPU6050_SMPLRT_DIV, 0x07}, {MPU6050_CONFIG, 0x00},
        {MPU6050_GYRO_CONFIG, 0x18}, {MPU6050_ACCEL_CONFIG, 0x18},
        {0x38, 0x01} // INT_ENABLE：开启新数据标志，PB11 无需进入中断
    };
    for (unsigned i = 0; i < sizeof regs / sizeof regs[0]; i++)
        if (!Bus_Write(IMU_ADDR, regs[i][0], &regs[i][1], 1)) return 0;
    return 1;
}

static int16_t Pair(const uint8_t *b)
{
    // 两个字节拼成一个有符号的 16 位数。例：0x01、0x02 → 258。
    return (int16_t)(((uint16_t)b[0] << 8) | b[1]);
}

uint8_t MPU_Read(Sample *s)
{
    // 从 INT_STATUS 起连续读取。DATA_RDY 为 0 时没有新数据，不能继续拿旧值闭环。
    uint8_t frame[15];
    if (!Bus_Read(IMU_ADDR, 0x3A, frame, sizeof frame) || !(frame[0] & 1u)) return 0;
    if (frame[0] == 0xFF) return 0;
    const uint8_t *b = &frame[1];
    // 调用 MPU_Read(&raw) 后，s->ax 和 main 中的 raw.ax 是同一个位置。
    s->ax = Pair(&b[0]);
    s->ay = Pair(&b[2]);
    s->az = Pair(&b[4]);
    // b[6]、b[7] 是温度，跳过
    s->gx = Pair(&b[8]);
    s->gy = Pair(&b[10]);
    s->gz = Pair(&b[12]);
    return s->ax != 0 || s->az != 0; // 俯仰角参考平面没有投影时不更新
}
