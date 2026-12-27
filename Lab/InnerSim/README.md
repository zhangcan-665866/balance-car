# R4 直立环模拟输出

## 蓝牙 PD 调参版（屏幕显示 R4 PD TUNE）

在工程根目录执行 `powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\Lab\InnerSim\build.ps1 -Tune`，生成 `build/InnerTune/InnerSim.elf`。调参版保持电机锁定，不运行速度环和转向环。拔掉电池、摘下 JP1，用 USB 供电。HC-05 使用原来的 JP3 蓝牙接法。

用手机按文本发送 `[slider,AngleKp,2.5]` 或 `[slider,AngleKd,0.5]`，收到 `[OK]` 后核对 OLED。两项可设 0～100，Ki 固定为 0。试验值仅保存在 RAM，复位恢复 Kp=2、Kd=0。SW3 切换波形回传，也可发送 `[key,Plot,1]` 或 `[key,Plot,0]`。每 100 ms 一帧，格式为 `[plot,角度,左模拟PWM,右模拟PWM]`。SW4 或 `[stop]` 暂停，SW2 重新校准。手扶车身只能观察算法响应，无法据此确定实车能站稳的参数。

## 原模拟版（屏幕显示 R4 PID TEST）

这是独立实验固件。保持 J17 电池拔下、SW5 关、JP1 摘下，用核心板 USB 供电。上电后静止约 1 秒，等待 `KEEP STILL` 消失。无需按键启动。

## 观察方向

默认 PD。缓慢向 J6、J7 一侧前倾 3～5°，保持约一秒。再回正、后倾，分别看 `Angle` 和两行 `SIM PWM`。要在姿态稳定后比较，移动时微分项也会影响结果。

| 姿态 | 左右模拟指令 | OLED |
|---|---|---|
| 前倾 | 均为正 | FORWARD |
| 后倾 | 均为负 | BACKWARD |
| 误差和变化都为零 | 均为零 | STOP |

零点附近微小误差也可能因整车的 `OutOffset = 3` 出现小幅正负跳动。底行应一直显示 `MOTOR LOCKED`。模拟指令只保存在 `sim.left`、`sim.right`，实际驱动保持锁定。

## 按键

- SW1 无启动功能。
- SW2 清除暂停或故障，重新静止校准。若出现 `IMU LOST`，先检查传感器连接。
- SW3 切换 PD 和完整 PID，切换时清空历史误差。PD 只在实验运行时把 Ki 设为 0。PID 恢复整车初始 Ki，手扶固定角度时误差会累积，回正后输出可能暂时不为零。
- SW4 暂停模拟，按 SW2 重新校准并恢复。

## 源码与编译

`main.c` 每 10 ms 采样 MPU6050。`Sim.c` 复用 `Car_Sample` 做校准和姿态计算，用 `Balance_Inner` 计算目标 0° 的直立环。速度环、转向环、蓝牙和实体驱动不参与。PB10 保持低电平，不初始化 TIM1。这个实验只能检查算法输出方向，不能验证实车稳定性。

在工程根目录运行以下命令，仅测试、编译和检查符号。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\Lab\InnerSim\build.ps1
```

固件路径为 `build/InnerSim/InnerSim.elf`。原工程 F5 的 02 实板配置仍下载整车 `build/R4.elf`，会覆盖本实验。
