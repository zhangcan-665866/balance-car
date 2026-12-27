#pragma once
/* R4 的实车参数集中在这里。固定接线见 Board.h。
 * 先在电机断开时观察数据。默认配置可以完成采样、校准、无线调参和显示。
 * 只有填好实测减速比、核对方向和供电，再把 DRIVE_VERIFIED 改为 1，
 * 才能通过本机长按 SW1 进入闭环。复位、串口消息都不会自行启动。 */
#define DRIVE_VERIFIED   0
#define GEAR_RATIO       9.28f  // 左右轮各转 10 圈，计数 4070、4098，取平均减速比
#define COUNTS_PER_REV   44.0f  // 11 PPR × 四倍频，指电机轴，尚未乘减速比
#define LEFT_ENC_SIGN   (-1)    // 整车前推，左轮原始计数减少，修正后速度为正
#define RIGHT_ENC_SIGN  (-1)    // 整车前推，右轮原始计数也减少
#define LEFT_MOTOR_SIGN  (-1)   // J6 左轮正向点动复测通过，L 计数为正
#define RIGHT_MOTOR_SIGN   1    // J7 右轮正向点动反馈反向，已反转驱动方向，待实车复测
#define PITCH_SIGN       (-1)   // 按实车安装方向修正，前倾为正，后倾为负
#define PITCH_ZERO_DEG    3.50f // 反转方向后，扶正时的参考角为 +3.50 度
#define PWM_LIMIT         100   // 控制量限幅，不代替电源或电流保护
// TB6612 首轮悬空试验。只限制整车实际输出，不裁剪 InnerSim 显示的 PID 请求。
// 未测电流，以下均为试验初值。即使轮子正常转动，每次运行也有时间上限。
#define TRIAL_PWM_MAX      15    // 占空比上限，单位 %
#define TRIAL_PWM_STEP      3    // 每 10 ms 最多增加 3 个百分点，反向先归零
#define STALL_PWM_MIN       8    // 达到此占空比才检查编码器停滞
#define STALL_TICKS_MIN     2    // 每 50 ms 至少 2 个净计数，过滤单个脉冲抖动
#define STALL_MS          120u   // 单轮持续缺少反馈时，两轮一起停
#define HIGH_PWM_MIN       13
#define HIGH_PWM_MS       200u   // 任一轮连续高输出的上限
#define TRIAL_RUN_MS     1000u
#define TRIAL_TILT_DEG     20.0f // 仅在整车运行时收紧倾倒保护
#define TILT_LIMIT_DEG    50.0f
#define ARM_LIMIT_DEG     8.0f
#define ARM_HOLD_MS       1200u
#define REMOTE_TIMEOUT_MS 350u
#define UART_BAUD         9600u // USART2，8 数据位，无校验，1 停止位
#define OLED_ADDR         0x3C  // SSD1306 128×64，7 位地址
#define IMU_ADDR          0x68  // J11 的 AD0 接地
#if PWM_LIMIT < 1 || PWM_LIMIT > 100 || (DRIVE_VERIFIED != 0 && DRIVE_VERIFIED != 1)
#error "Check PWM_LIMIT or DRIVE_VERIFIED"
#endif
#if TRIAL_PWM_MAX > PWM_LIMIT || TRIAL_PWM_STEP < 1 || TRIAL_PWM_STEP > TRIAL_PWM_MAX || STALL_PWM_MIN < 1 || STALL_PWM_MIN > HIGH_PWM_MIN || HIGH_PWM_MIN > TRIAL_PWM_MAX
#error "Check trial PWM thresholds"
#endif
#if STALL_TICKS_MIN < 1 || STALL_MS < 50 || HIGH_PWM_MS < 1 || TRIAL_RUN_MS < 1
#error "Check trial feedback and time limits"
#endif
#if (LEFT_ENC_SIGN * LEFT_ENC_SIGN != 1) || (RIGHT_ENC_SIGN * RIGHT_ENC_SIGN != 1) || (LEFT_MOTOR_SIGN * LEFT_MOTOR_SIGN != 1) || (RIGHT_MOTOR_SIGN * RIGHT_MOTOR_SIGN != 1) || (PITCH_SIGN * PITCH_SIGN != 1)
#error "Direction signs must be +1 or -1"
#endif
