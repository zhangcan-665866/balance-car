/* R4 直立环实验。只显示计算结果，不初始化 TIM1，不向 TB6612 发送驱动命令。 */
#include "Board.h"
#include "Config.h"
#include "Sim.h"

extern const uint8_t OLED_F6x8[][6];
static char lines[8][22];
static uint8_t block;
uint8_t imuOK, oledOK;

// 每帧 8 行，每行 21 个字符。分批发送，避免 OLED 长时间占用 MPU 共用的 I2C。
static uint8_t Draw(void)
{
    if (!block) Sim_Screen(lines);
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

static void ReadKeys(void)
{
    static uint8_t previous, candidate, count;
    uint8_t key = Key_Read();
    if (!GPIO_ReadInputDataBit(GPIOB, KEY4_PIN)) key = 4;
    if (key != candidate) { candidate = key; count = 0; }
    if (count < 3) ++count;
    if ((key == 4 || count == 3) && key != previous) {
        Sim_Key(key);
        previous = key;
    }
}

int main(void)
{
    Motor_Lock();              // PB10、PB12～PB15 全部拉低，整个程序不解除
    Clock_InitTick();
    KeyLED_Init();
    Bus_Init();
    Sim_Init();
#ifdef R4_PD_TUNE
    Serial_Init();
    uint32_t plotAt = 0;
#endif
    while (Millis() < 150u) {}
    oledOK = OLED_Init();
    imuOK = MPU_Init();
    uint32_t sampleAt = Millis(), drawAt = sampleAt, retryAt = sampleAt;
    while (1) {
        uint32_t now = Millis();
#ifdef R4_PD_TUNE
        Serial_Poll();
        if (car.state == STOPPED && !sim.paused) Sim_Key(4);
        if (now - plotAt >= 100u) {
            plotAt = now;
            Sim_Plot();
        }
#endif
        if (now - sampleAt >= 10u) {
            Sample raw;
            ReadKeys();
            if (imuOK) imuOK = MPU_Read(&raw);
            Sim_Update(imuOK ? &raw : 0, now, now - sampleAt);
            sampleAt = now;
        }
        if (now - retryAt >= 1000u) {
            retryAt = now;
            if (!oledOK) {
                block = 0;
                oledOK = OLED_Init();
                sampleAt = Millis();  // 重建屏幕会占用总线，恢复后重新校准
                if (!sim.paused) Sim_Key(2);
                continue;
            }
            if (!imuOK) imuOK = MPU_Init();
        }
        if (oledOK && now - drawAt >= 3u && Millis() - sampleAt < 6u) {
            drawAt = now;
            oledOK = Draw();
        }
    }
}
