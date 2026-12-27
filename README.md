# R4 平衡小车 · STM32F103C8T6 标准库完整工程

直接从 [App/main.c 的 main 函数](App/main.c#L69) 开始。初始化部分从上往下执行一次，while 循环按时间调用各模块。按 F12 进入定义，Alt+左箭头返回。注释写在各个调用和实现旁边。

## 从主程序读到车轮

| 文件 | 主要内容 |
|---|---|
| [App/Board.h](App/Board.h) · [App/Config.h](App/Config.h) | R4 物理引脚、串口速率、方向、减速比、启动条件 |
| [Hardware/Clock.c](Hardware/Clock.c) · [KeyLED.c](Hardware/KeyLED.c) | 系统节拍、上拉按键、LED |
| [Hardware/MyI2C.c](Hardware/MyI2C.c) · [MPU6050.c](Hardware/MPU6050.c) | 开漏通信、读 WHO_AM_I、量程和连续采样 |
| [App/Car.c](App/Car.c) | 校准、按键、状态切换、轮速、异常停机 |
| [App/Balance.c](App/Balance.c) · [PID.c](App/PID.c) | 互补滤波、直立内环、速度与转向外环 |
| [Hardware/Encoder.c](Hardware/Encoder.c) · [Motor.c](Hardware/Motor.c) · [App/Drive.h](App/Drive.h) | AB 计数、双路 PWM、方向与待机 |
| [Hardware/Serial.c](Hardware/Serial.c) · [App/Remote.c](App/Remote.c) | USART2 接收中断、拆包校验、蓝牙遥控和调参 |
| [Hardware/OLED.c](Hardware/OLED.c) · [App/Text.c](App/Text.c) | 运行信息、三环参数、数值格式化 |

[代码阅读笔记](Docs/学习路线.md) 解释指针、结构体、标准库函数和程序调用顺序。[原始焊盘网络表](Docs/R4-pads.csv) 来自 R4 的 `06-R4-TB6612-L1-checked.epro2`。

## 编译与调试

打开整个 `D:\xiaoche\BalanceCar_R4_SPL`。Ctrl+Shift+B 编译实板，build/R4.elf 带调试符号，同时生成 hex、bin 和 map。F5 有两个配置。

- **01 整车控制仿真** 在电脑运行 [Lab/CarTest.c](Lab/CarTest.c)。它把模拟传感器和串口数据送入实板共用的控制代码。在第 81 行停下，可看到示例角度约 0.99°，左右 PWM 请求均为 12。这是算法测试，不能判断车能否站稳。
- **02 实板 ST-LINK** 会写入芯片并覆盖原固件，然后停在 main。接线前断电，先断开电机和电池，按下载器丝印接 SWDIO→PA13、SWCLK→PA14、GND→GND。确认目标板电压参考、供电和 BOOT0 位置。若用核心板 USB 单独供电，先摘掉 JP1，避免与板上 5 V 并联。调试器连接时程序禁止运行电机。

在 PowerShell 运行 `powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\build.ps1 check` 会执行电脑测试并编译实板，无需下载器。工程内 .tools 存放 Arm GNU 13.3 和 OpenOCD。电脑测试使用本机 C:/mingw64/bin 的 GCC 和 GDB。所有自写源码均为 UTF-8，C11，-O0。

## R4 接口

| 接口 | 引脚 | 说明 |
|---|---|---|
| SW1~SW4 | PA4、PA5、PB0、PB1 | 按下为低，PC13 假定为低有效的板载灯 |
| J4/J5 左 A | PA8、PB12、PB13 | TIM1_CH1、AIN1、AIN2 |
| J4/J5 右 B | PA9、PB14、PB15 | TIM1_CH2、BIN1、BIN2 |
| TB6612 待机 | PB10 | 经 R11 和 SW5 到 STBY，复位后默认低 |
| J6、J7 | PA0/PA1、PA6/PA7 | 左 TIM2，右 TIM3。JP2 连接编码器 3.3 V |
| J10、J11 | PB6、PB7 | SCL、SDA，共用 3.3 V 上拉。OLED 按 SSD1306 128×64、0x3C；MPU6050 为 0x68。PB11 预留 |
| J12、J13 | PA2、PA3 | USART2，9600 8N1。JP3 1–2 选 TTL、2–3 选蓝牙。PA2 同时发给两边，串口信号用 3.3 V 逻辑 |

## 上电与按键

**默认不带动电机。** 先确认核心板外部晶振是 8 MHz，PLL 后主频为 72 MHz。上电静止约一秒，程序估计陀螺仪零偏。显示 KEEP STILL 时保持静止，IMU LOST 时检查传感器，SET CONFIG 表示实车参数仍未确认。

1. 断开动力线，保留编码器供电与共地。手转轮轴 10 圈，读取 car.leftTotal 或 car.rightTotal 的前后差。减速比约等于差值绝对值除以 440，前提为 11 PPR、四倍计数。不要照抄教程的 9.27666。
2. 实测电机方向和编码器符号。向前转动时修正后的两轮速度应同为正。先核对 IMU 安装轴和角度正负，竖直读数用 PITCH_ZERO_DEG 修正。若轴不同，应同时修改 Attitude_Update 的加速度轴和角速度轴。
3. 确认电机额定电压、堵转电流、驱动能力和供电。R4 的 VM 接电池，2S 满电约 8.4 V。若电机额定 6 V，先解决供电适配问题，PWM 限幅不能证明兼容。SW5 不保证电池母线断电。
4. 只有实车核验后才在 Config.h 填 GEAR_RATIO 并将 DRIVE_VERIFIED 设为 1，重新编译。先用限流电源和固定支架验证方向。程序采用教程示例增益，实车需重新整定，不能保证首次启动就站稳。

| 按键 | 行为 |
|---|---|
| SW1 | 非调试状态，校准并配置完成，车身近竖直且静止至少 0.3 秒，先松开再长按约 1.2 秒启动。运行中松开后再按停机 |
| SW2 | 停机时重做陀螺仪静止校准 |
| SW3 | 切换 OLED 数据页与 PID 页 |
| SW4 | 优先停止驱动。软件停机不能替代切断动力电源 |

读传感器失败、控制周期超时或接收停止命令都会退出运行。独立看门狗首次运行时启用，之后直到复位持续工作。摇杆断联超过 350 ms 会把运动目标归零，维持直立控制。

### TB6612 整车试车保护

整车仍保持 `DRIVE_VERIFIED=0`。下列试验初值集中在 [Config.h](App/Config.h)，仅在整车进入 RUNNING 后生效。独立的 InnerSim 保留完整模拟数值，MotorJog 仍使用自己的点动保护。每轮实际请求最多 15%，每个 10 ms 控制周期最多增加 3 个百分点，减小立即生效，反向先归零一拍。

| OLED 提示 | 停机条件 |
|---|---|
| STALL L / STALL R | 对应轮输出至少 8%，连续 120 ms 缺少有效反馈。每次 50 ms 采样的净计数绝对值至少为 2 才算有效 |
| HIGH PWM | 连续 200 ms 至少一轮输出达到 13% |
| TRIAL TILT | 运行中倾角绝对值达到 20°。非运行状态仍保留原 50° 检查 |
| TRIAL END | 每次启动满 1 秒 |

上述任一条件触发后两轮停机，保留原因至复位。先断电排查，不能用按键或蓝牙清除。编码器停滞可能来自堵转、断线或起动力矩不足，禁止用手阻挡车轮测试。软件没有电流采样，不能检测瞬时过流，也不能证明 2S 供电与 6 V 电机兼容。仅供悬空短时验证，不用于落地平衡。

## 江协蓝牙文本协议

方括号也是报文的一部分。串口和蓝牙共用协议。遥控端不能直接启动电机。

| 示例 | 行为 |
|---|---|
| `[slider,AngleKp,5.2]` | 仅停机时可改增益，范围 0~100，复位恢复源码初值 |
| `[joystick,0,25,-10,0]` | 运行中接收 LH、LV、RH、RV，速度目标 LV/25，转向目标 RH/25。每项 -100~100 |
| `[key,Plot,1]` 或 `[key,Plot,0]` | 开关 10 Hz 回传，格式为 [plot,角度,平均轮速,轮速差] |
| `[stop]` 或 `[key,Stop,1]` | 停机 |

滑杆名支持 AngleKp/Ki/Kd、SpeedKp/Ki/Kd、TurnKp/Ki/Kd 和 Offset。每项都使用完整名称，如 SpeedKi。成功修改会返回 [OK]，滑杆值无效或运行时调参返回 [ERR]。其他畸形帧会丢弃。

## 移植依据

源码来自你提供的 `程序源码-有注释版/平衡车程序/06-平衡车程序优化`。复用了中文注释版 PID、三环初值、字模、寄存器定义、标准外设库和时钟代码。沿用第 06 课的算法顺序和蓝牙协议，按 R4 改成 USART2 单串口、TIM1 PWM、TIM2/TIM3 编码器和共享软件 I²C。没有引入遥控器专用的 NRF24L01 或备用 DRV8701 硬件。GCC 启动汇编和 CMSIS 内核头来自本机 STM32Cube_FW_F1_V1.8.7，外设由标准库配置。

[ST 引脚表](https://www.st.com/resource/en/datasheet/stm32f103c8.pdf) 可查定时器与串口复用。[RM0008](https://www.st.com/resource/en/reference_manual/rm0008-.pdf) 可查定时器及独立看门狗。[东芝 TB6612FNG 数据手册](https://toshiba.semicon-storage.com/info/datasheet_en_20141001.pdf?did=10660) 可查 STBY、方向和 PWM 的对应关系。
