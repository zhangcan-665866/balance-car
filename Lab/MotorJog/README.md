# R4 单轮点动测试（电机插头保留）

仅测试方向和编码器反馈。适用于这台 J6 左轮、J7 右轮的 R4。先把车身固定在稳固的绝缘支架上，两轮都能自由旋转，电线远离轮胎。不要在地面试车。

本目录是独立入口。整车的 DRIVE_VERIFIED 只保护整车程序，点动程序另有自己的锁定逻辑。点动不运行 PID，也不接收蓝牙命令。**不要烧录 Lab/TB6612 对应的 NoMotor 固件。**

## 第一次只用 USB，验证显示和编码器

1. SW5 拨 OFF，物理拔掉 J17 电池，断开 USB 和 ST-LINK。JP1 摘掉，JP2 短接，保留屏幕和两台电机的六针线。VM 直连电池母线，仅关 SW5 不能使 VM 断电。
2. ST-LINK 连接 SWDIO、SWCLK、GND，由核心板 USB 单独供电，下载器不供电。结束其他调试会话。
3. 在 PowerShell 进入工程根目录。下面只编译、运行电脑测试，不写板子。

```powershell
Set-Location -LiteralPath 'D:\xiaoche\BalanceCar_R4_SPL'
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\Lab\MotorJog\build.ps1
```

4. 确认上一步成功、已拔电池且允许覆盖板上旧固件后，单独执行下面的命令。原来的 F5 仍然用于整车程序。

```powershell
& .\.tools\ocd\bin\openocd.exe -s .tools/ocd/openocd/scripts -f debug.cfg -c 'program build/MotorJog/MotorJog.elf verify reset exit'
```

5. 校验成功后给核心板断电，拔下下载器，再接 USB。OLED 应显示 R4 MOTOR JOG。若出现 TB6612 VOLT TEST、R4 SET CONFIG、DEBUG LOCK 或黑屏，先停下排查。
6. 不按任何键，轻转左轮约 1/8 圈。HAND TURN L AND R 应变为 HAND TURN R。再轻转右轮，看到 LOCKED: HOLD SW3 就完成本步。若先提示 HAND TURN L，说明先检测到的是右轮通道。USB 单独供电不能试转，此时不要解锁。

## 核实电源条件后再点动

电机标称 6 V。商家给的 1.8 A 是极限负载电流，不能据此确定堵转电流。R4 没有逐路电流测量或限流，保险丝不能代替驱动限流。请先核实电机允许的 PWM 峰值、电流和驱动能力。未经确认，不要用 7.4 V 电池直接带这两台电机试转。优先用与电机和整板兼容、有限流保护的供电方案。25% 或 15% PWM 都不能把脉冲峰值降到 6 V。

确认电源适配、降压输出正常后，断开全部电源和 ST-LINK，使用已验证的 J17 独立供电方案时短接 JP1、JP2。不要同时接核心板 USB。支架固定，轮子悬空。SW5 在 OFF 时接入电源，再拨 RUN。确认显示 R4 MOTOR JOG。

1. 每次冷启动都要按屏幕提示手转两轮（各至少 8 个计数）。看到 LOCKED 后松手，等轮子停稳，手和线离开轮子。
2. 长按 SW3 至 RELEASE SW3 后松开，等 READY +。如需反向，短按一次 SW3 切为 READY -。每次解锁默认正向。
3. 单独按住 SW1 测左轮或 SW2 测右轮约 0.2 秒。每次只允许一次输出。PC13 指示请求，松手立即撤销驱动，SW4 或组合键锁定。车轮仍可能靠惯性转动。不要捏住车轮测堵转。
4. 屏幕保留点动结束时的 L、R 计数，已经按实测前进方向修正。正向应为正，反向应为负。例：左轮正向看到 L+00018、R+00000。PULSE DONE 表示到达时间上限。记录结果，轮子停稳后再重新解锁。10 秒未启动会锁定。
5. 异常、发热、异味、复位或方向不符，先 SW4 停机，SW5 拨 OFF，再拔电源。不要提高占空比反复尝试。

## 故障提示

| OLED | 含义 |
|---|---|
| NO TICKS | 90 ms 时净计数少于 3，或已有反馈后连续 45 ms 没有新脉冲。检查 JP2、供电、接线、机械阻力。低占空比可能不足以起转 |
| WRONG DIR | 指令相反方向达到 3 个计数。记录哪一轮和实际运动方向，单独核对电机方向参数 |
| WRONG WHEEL | 另一轮净计数达到 3，检查通道、线束和支架 |
| FAST / NOISE | 单次计数跳变过大或累计超过保护阈值 |
| TIMING | 点动期间主循环间隔超过 3 ms |
| NOT STILL | 解锁过程中车轮有动作，等待完全停稳再操作 |

FAULT 会保持到复位。排查后重新上电，需要重新手转检查。测试完成后，断电、摘 JP1，恢复 USB 单独供电和 ST-LINK 接法，原工程 02 实板配置可重新烧录整车固件。

参考：[TB6612FNG 手册第 3、4 页](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG)；[电机电流与电源选择](https://www.pololu.com/docs/0J73/4.1)。
