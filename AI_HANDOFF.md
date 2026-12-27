# 当前源码 R4 PD 10s S50 T+6（已编译，未烧录）
实车已回读 W50，用户实测车头略向下 Angle 约 +6° 时最省力。Run10 新版将目标和死区中心改为 +6°，保持原角度显示、启动 ±15° 和倾倒 ±18°。从首拍起上限 50%，取消双轮连续三拍反馈门槛和 15/18% 限幅。每 10 ms 增幅最多 3 个百分点，换向先归零，W50 反馈保护保留。Kp=2，Ki=Kd=0。Run10、Run3 主机测试通过，未验证实车。以下是历史记录。

# 历史版本 W50
车上 WARN 已烧录回读，实测后倾 -6.25°，PWM -15%，峰值 15%，STALL L。W50 的 Run10 将 MAX 改标 PK（实际峰值），运行上限仍为 50%。低于 15% 不因缺反馈停机。15～50% 缺反馈按每毫秒 35～70 线性加权，累计 8400 停机，恒定 15% 约 240 ms，50% 约 120 ms。两轮独立，沿指令净走够两格清对应计时，连续零输出 100 ms 清两侧累计。Run3 与 Run10 测试通过，尚未实车验证。下文仅为旧版历史。

# 历史版本 WARN
NET 实车回正仍停。Run10 新版 8～14% 缺反馈只记 WARN，低于 8% 不计。达到 15% 单独累计无反馈时间，单轮达到 120 ms 时仍停机。沿指令走够两格清对应计时，连续零输出 100 ms 清两侧累计。警告停机后查看，重新启动清除。保留其他联锁。下文为 NET 旧版交接及其回读，不能当作 WARN 烧录记录。

# R4 平衡车交接 | 2026-12-27 | R4 PD 10s NET

给接手的 AI：请先看本文，再读 Lab/InnerEasy/Trial.c 和 main.c。目标是解决落地回正时频繁 STALL L，继续直立环 Kp、Kd 整定。用户掌握 C 基础，SPL 不熟，解释时结合实际函数、引脚与屏幕读数。沿用现有结构和接线，保留中文注释。不要自行烧录或更换引脚。

## 先分清固件

- 工作目录 D:\xiaoche\BalanceCar_R4_SPL。STM32F103C8T6，SPL，C11。Docs/代码交接清单.md 是 12 月 19 日旧记录，适合查硬件背景。本文和当前源码优先。
- 实车运行 Lab/InnerEasy/main.c，使用 -Run10，同时定义 R4_EASY、R4_GROUND_TUNE、R4_RUN3、R4_RUN10。根目录 build.ps1 board、App/main.c 和默认整车调试配置走另一套入口，不能用来复现本次调参。
- App/Config.h 的 DRIVE_VERIFIED=0 保留。Run10 有自己的电机控制路径，能驱动双轮。仅直立环，未启用速度环、转向环。不要靠改 DRIVE_VERIFIED 解决 STALL。
- 已烧录并从 0x08000000 回读 15012 字节，与 ELF 导出二进制的 SHA256 一致，04DEFD019E606B50AAD2709BDD6E3EF8C596180F2B2192E0AABA845CBBDCD6D4。调试连接时读到 DEBUG LOCK、oledOK=imuOK=1、两路 PWM 比较值为 0。新 NET 版尚无落地结果，不能宣称已站稳。

## 实测与接线

OLED、MPU6050、HC-05 收发、编码器、左右点动和悬空双轮已分别测过。旧版落地能回正，回正附近常报 STALL L，有时 R。早期照片是 STALL WINDOW，原因可能包括负载、静摩擦、机械干涉、接线或反馈判定。尚未排除单轮真的停转。

| 部件 | 依据与现值 |
|---|---|
| 左 J6 / 右 J7 | PA0/PA1 TIM2 及 PA6/PA7 TIM3。手推前进两路原始值为负，软件符号均 -1。十圈 4070、4098，44 × 9.28 ≈ 408.3 计数/轮圈 |
| TB6612 | PA8/PA9 TIM1 PWM，PB10 经 SW5 控制 STBY。左驱动符号 -1，右 +1。右轮修改后用户已反馈正常。其余引脚看 App/Board.h 和 Docs/R4-pads.csv |
| 姿态与通信 | J10 OLED 0x3C、J11 MPU6050 0x68 共用 PB6/PB7。前倾为正，PITCH_SIGN=-1，PITCH_ZERO_DEG=3.50。USART2 9600 8N1 |
| 供电 | JGA25-370 6 V，电池标称 7.4 V，曾测约 8 V。无电流采样，编码器判断和 PWM 限幅都不能保证不过流 |

## 从哪个文件开始改

1. Lab/InnerEasy/main.c 每约 10 ms 采样，调用 Trial_Step，检查联锁后提交 Motor_Set 或 Motor_Stop。Screen 生成 OLED 文本。硬件在 Hardware/Encoder.c、Motor.c、MPU6050.c。
2. Lab/InnerEasy/Trial.h 和 Trial.c 管启动、保护、死区、限幅和停机快照。App/Balance.c 的 Balance_Inner 和 App/PID.c 管控制量。App/Remote.c 管调参。改动前看条件编译分支。
3. 本次 NET 去掉 Run10 固定窗口停机。按上一拍实际 PWM 的方向修正各轮增量。绝对 PWM 低于 8% 暂停累计并保留旧进度，此时不检测堵转。8～14% 每毫秒加 5，15% 起加 10，各轮独立累计，沿指令净走够 2 格清该轮累计。到 1200 就停，恒定档位约 240 或 120 ms。STALL TOTAL 是显示标题，STALL L/R 指具体一侧。反向累计到 -3 触发 WRONG DIR。
4. 倾角绝对值小于 0.5° 且指令绝对值不超过 5% 进入死区，达到 0.8° 或指令超过 6% 退出。反向先归零，每拍最多增 3 个百分点。基础上限 15%，启动额度 18% 共 5 拍超过基础上限时消耗，双轮连续 3 拍跟随时上限 50%。50% 连续 200 ms 停机。启动角上限 15°，运行到 18° 停机。另有采样、调试和按键联锁。
5. Run10 和 Run3 主机测试通过，覆盖低输出、稀疏反馈、缺失反馈、反向、停止和超时。测试入口 Lab/InnerEasy/testRun3.c。电脑测试不能证明落地行为。

## 操作和下一步

- 调试器断开后断电重启，先双轮架空确认。扶稳，按住 SW1 约半秒，出现 RELEASE TO RUN 后松开，最多运行 10 秒。再按 SW1 提前停，SW4 急停。单轮不动立即停机断电。不要带电插拔模块。
- 上电 Kp=2、Ki=0、Kd=0。待机 LOCKED、无按键且 car.state 为 CONFIG_REQUIRED 时发纯文本 [slider,AngleKp,2] 或 [slider,AngleKd,0]。范围分别 0～5、0～20，逐次改一个值，看 [OK] 和屏幕，重启后恢复默认。
- 先复测 NET，记录实际转动、停机原因、STOP ANG、L/R、PWM、MAX。屏幕净计数可能因换向相抵，不能单凭零值断言轮子没动。若仍报错，建议在 RAM 环形缓冲记最后 300 ms 的 dt、角度、上一拍 PWM、左右增量、travelL/R 和 idleL/R，停机后导出。不要在带电运行中打断点。对比左右转动阻力和 J6 焊点，再决定修改判据或增益。

## 在工程根目录复现

~~~powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File Lab/InnerEasy/build.ps1 -Run10
~~~

脚本先执行电脑测试，再生成 build/Run10/InnerEasy.elf、.hex、.map 和 symbols.txt，不会烧录。-Run3 可单独回归。源码包不含 .tools、.git 或 build。原电脑已有 C:/mingw64/bin/gcc.exe 和 .tools/gcc/bin/arm-none-eabi-gcc.exe，另机需补齐或修改脚本路径。烧录还需 .tools/ocd 下 OpenOCD。本机使用 ST-LINK HLA SWD 400 kHz、target/stm32f1x.cfg。每次烧录前确认 SW5 关、电池拔掉、JP1 摘下、核心板 USB 和 ST-LINK 已接。每次重新编译后从新 symbols.txt 查地址。
