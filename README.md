# R4 双轮平衡车

STM32F103C8T6 · SPL · S50 T+6。打开此目录即可编译当前 70 秒双环固件。

## 阅读顺序

| 文件 | 从哪里看起 |
|---|---|
| [App/main.c](App/main.c) | 在 main 里看初始化和主循环。每 10 ms 读取传感器、调用 Trial_Step，检查联锁后才向电机输出 |
| [App/Config.h](App/Config.h) | **全部可调参数总表**：PID、目标角、死区、运行时限、速度环、蓝牙行驶、保护阈值和滤波系数，均带中文说明和单位 |
| [App/Trial.c](App/Trial.c) | Trial_Step 管启动和直立控制，SpeedStep 每 50 ms 调整目标角并处理蓝牙目标速度，Feedback 检查上一拍轮子反馈。数值均引用 Config.h |
| [App/Car.c](App/Car.c) | 静止校准与传感器故障判断。调参模式校准后 car.state 为 CONFIG_REQUIRED，实际启动状态看 t.phase |
| [App/Balance.c](App/Balance.c)、[App/PID.c](App/PID.c) | 互补滤波、直立环和 PID 运算。结构体初值也来自 Config.h，不再另存一份增益 |
| [App/Remote.c](App/Remote.c) | 蓝牙命令解析和参数范围 |
| [App/Board.h](App/Board.h)、[App/Config.h](App/Config.h) | 引脚、方向和编码器倍率。对应 [PCB 焊盘表](Docs/R4-pads.csv) 和 Hardware 驱动 |

## 编译与调试

- Ctrl+Shift+B 运行电脑测试并编译固件，输出 build/R4.elf、R4.hex、R4.bin。命令行也可执行下方命令。
- Ctrl+Alt+F 调用本机已绑定的“编译并烧录”任务。先退出调试，关 SW5、拔电池、摘 JP1，接好核心板 USB 和 ST-LINK。保存修改后按快捷键，测试和编译通过后自动写入、校验、复位运行，不启动 GDB。若显示 DEBUG LOCK，断电拔掉 ST-LINK 再上电。换电脑可从“终端 → 运行任务”选择“编译并烧录”。
- F5 会通过 ST-LINK **覆盖板上固件** 并暂停在 main。烧录前关 SW5、断开电池、摘下 JP1。调试器连接时电机锁定。
- 依赖 C:/mingw64/bin/gcc.exe、.tools/gcc 和 .tools/ocd。VS Code 默认隐藏工具、编译产物和 Tests/ControlTest.c。需要查看测试时可在 .vscode/settings.json 的 files.exclude 中取消隐藏。

~~~powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File build.ps1 board
~~~

## 当前实车参数

直立环 Kp 5、Kd 1.5，速度环 Kp 1、Ki 0.01。基准角 +6°，速度环补偿最多 ±4°。PWM 上限 50%，每拍最多增加 3 个百分点。启动角限 ±15°，运行倾倒保护 40°。板上没有直接电流测量。

**以后只改 [App/Config.h](App/Config.h)，不要再去 `.c` 文件里找魔法数字。** 该文件按机械/方向、PWM 与左右轮补偿、上电默认 PID、平衡目标与蓝牙行驶、直立死区、启动/冷却/运行时限、保护阈值、IMU 校准与滤波、通信显示与滑杆范围分节，每项都有中文说明和单位。例如 `ANGLE_KP_DEFAULT`/`ANGLE_KD_DEFAULT` 是直立 P/D，`SPEED_KP_DEFAULT`/`SPEED_KI_DEFAULT` 是速度 P/I，`RUN_LIMIT_MS` 是运行时限，`DEADBAND_ENTER_DEG`/`DEADBAND_EXIT_DEG` 与对应 `_PWM` 是死区，`TILT_RUN_LIMIT_DEG` 是运行倾角保护。改完必须重新编译并烧录；主机测试中的具体数值断言也会检查重构前后行为。

蓝牙 `[save]` 的记录优先级高于 `Config.h`：如果 Flash 中已有有效保存记录，上电会先读 Config.h 默认值，再用保存的 `AngleKp、AngleKd、SpeedKp、SpeedKi` 覆盖这四项。因此改了 Config.h 的四项默认增益却没看到变化时，先检查是否存有旧记录（可重新 `[save]`，或让调试器整片擦除后再烧录）。其余参数不走 `[save]`，直接以 Config.h 为准。

待机松开按键后可发 [slider,AngleKp,5]、[slider,AngleKd,1.5]、[slider,SpeedKp,1]、[slider,SpeedKi,0.01]。运行期间约每 100 ms 回传 [pd,角度,PWM,左计数,右计数,目标角,左轮速,右轮速]。

### 左右轮死区补偿

[App/Config.h](App/Config.h) 中的四个 OFFSET 按车轮实际行驶方向配置，左前 8、左后 9、右前 6、右后 5，单位为 PWM 百分点。它们是根据空载启动测试选择的初始补偿值，带载效果待验证。整车保留 PID 原有 3 点偏移，在未加偏移的输出幅值从 0 到 3 之间逐步补齐差值。静止消抖或零指令时两轮关闭，换向前先归零。每轮独立限制增幅、峰值并检查堵转。

蓝牙 pd 帧和 OLED 停机快照中的 PWM 取两轮中绝对值较大的有符号指令。四个补偿值随固件编译，蓝牙 [save] 仍只保存原有四项 PID 增益。独立测试见 [死区检测说明](Lab/Deadzone/README.md)。

### 蓝牙按住行驶，松开保持平衡

先用 SW1 启动平衡，再用 HC-05 串口助手发送 ASCII 文本，保留方括号。两个按钮都设置为按下立即发送、按住每 100 ms 重发、松开停止重发并发送一次松开指令。

| 按钮 | 按住 | 松开 |
|---|---|---|
| 前进 | `[forward]` | `[brake]` |
| 后退 | `[backward]` | `[brake]` |

目标轮速为 ±0.6 转/秒，每 50 ms 改变 0.2 转/秒。若 300 ms 没有收到新的方向指令，自动按松键处理。目标回零后继续平衡，实际停车距离取决于路面和调参。请勿设置松键后仍持续发送的定时任务。

行驶期间约每 200 ms 回传一次 `[v,目标轮速,左轮实测,右轮实测]`，目标回零时再发一次。单位为轮轴转/秒，正值向前。原 `[pd,...]` 格式保持不变。

未启动平衡或 SpeedKp 和 SpeedKi 同时为零时，行驶指令返回 `[ERR]`。方向不会保存。原有 `[stop]` 会关闭电机，单独设为急停键。运行时限和保护仍然有效。

### 蓝牙保存参数

1. 等屏幕显示 HOLD SW1，松开所有按键。逐条发送调参命令，每条等到 [OK]。
2. 单独发送小写 `[save]`。收到 [OK] 后再断电。收到 [ERR] 时检查待机状态和按键，未确认成功前不要依赖本次保存。
3. 重新上电后在 OLED 查看 P、D、Vk、Vi。未保存的调整会丢失。保存只涉及上述四项，机械平衡点仍为 +6°。恢复默认值时按上面的四条命令重新设置，再发 [save]。

链接脚本预留最后两页 0x0800F800、0x0800FC00，固件区 62 KiB。交替保存并校验，数值相同不重复写入。启动时选择最新有效记录，两页均无效时使用默认值。整片擦除会清空参数。

按住 SW1 等 RELEASE TO RUN，松开并保持稳定后启动。再次按 SW1 提前结束。SW4 或 [stop] 急停。单次运行上限 70 秒。停机后的 PK 是本次实际 PWM 峰值。

## 移植依据

源码来自你提供的 `程序源码-有注释版/平衡车程序/06-平衡车程序优化`。复用了中文注释版 PID、三环初值、字模、寄存器定义、标准外设库和时钟代码。沿用第 06 课的算法顺序和蓝牙协议，按 R4 改成 USART2 单串口、TIM1 PWM、TIM2/TIM3 编码器和共享软件 I²C。没有引入遥控器专用的 NRF24L01 或备用 DRV8701 硬件。GCC 启动汇编和 CMSIS 内核头来自本机 STM32Cube_FW_F1_V1.8.7，外设由标准库配置。

[ST 引脚表](https://www.st.com/resource/en/datasheet/stm32f103c8.pdf) 可查定时器与串口复用。[RM0008](https://www.st.com/resource/en/reference_manual/rm0008-.pdf) 可查定时器及独立看门狗。[东芝 TB6612FNG 数据手册](https://toshiba.semicon-storage.com/info/datasheet_en_20141001.pdf?did=10660) 可查 STBY、方向和 PWM 的对应关系。
