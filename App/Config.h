// 配置参数模块（机械/方向/PWM/PID/安全限制）：集中定义小车的编译期默认参数。
#pragma once
/* ============================================================================
 * R4 平衡车参数总表（只改这个文件即可调参数，改完必须重新编译并烧录）
 * ----------------------------------------------------------------------------
 * 单位约定：
 *   %       —— PWM 占空比百分点，例如 50 表示 50%；
 *   °       —— 机械/互补滤波后的角度，前倾为正；
 *   °/s     —— 陀螺仪角速度；
 *   转/秒   —— 轮轴转速（不是电机轴），前进为正；
 *   拍      —— 一次控制计算；当前每拍约 10 ms。
 * 注意：PID 的微分项用“本拍角度减上一拍角度”，所以角度 Kd 的单位是
 *       “PWM 百分点 / 每拍角度变化（°）”，不是直接对 °/s 微分。
 * 蓝牙 [save] 只保存四项增益；其余参数改动后要重新编译烧录。
 * ========================================================================== */

/* ======================== 1. 机械、编码器与安装方向 ======================== */
#define GEAR_RATIO       9.28f  // 减速比（倍）：实测轮轴 10 圈计数 4070、4098，平均约 9.28
#define COUNTS_PER_REV   44.0f  // 电机轴 44 计数/转（11 PPR × 四倍频），再乘减速比才是轮轴计数
#define LEFT_ENC_SIGN   (-1)    // 左轮编码器方向（无量纲）：前推原始计数减少，取 -1 后前进为正
#define RIGHT_ENC_SIGN  (-1)    // 右轮编码器方向（无量纲）：前推原始计数减少，取 -1 后前进为正
#define LEFT_MOTOR_SIGN  (-1)   // 左电机安装方向（无量纲）：J6 正向点动实测，L 计数为正
#define RIGHT_MOTOR_SIGN   1    // 右电机安装方向（无量纲）：J7 镜像安装，已反转驱动方向
#define PITCH_SIGN       (-1)   // 俯仰安装方向（无量纲）：取 -1 后前倾为正、后倾为负
#define PITCH_ZERO_DEG    3.50f // 扶正时的角度零点修正（°），用于补偿传感器安装零偏
/* ========================= 2. PWM 限幅与左右轮补偿 ======================== */
#define PWM_LIMIT         100   // 内环输出绝对值上限（% 占空比）；仅限幅，不是电流保护
#define TRIAL_PWM_STEP      3   // 每拍每个轮允许增加的 PWM（%/拍，约 10 ms）；反向必须先经过零
#define HOLD_PEAK_PWM      50   // 运行允许的最高 PWM（%）和 HIGH PWM 的判定门槛
#define WHEEL_COMP_RAMP_PWM 3   // 补偿渐入拐点（%）：PID 净输出 0→3% 时线性补齐方向补偿差值
// 左右轮正、反转死区/摩擦补偿（%，最终占空比）。由空载启动测试初定，带载需验证。
#define LEFT_FWD_OFFSET   8     // 左轮前进方向补偿（%）
#define LEFT_REV_OFFSET   9     // 左轮后退方向补偿（%）
#define RIGHT_FWD_OFFSET  6     // 右轮前进方向补偿（%）
#define RIGHT_REV_OFFSET  5     // 右轮后退方向补偿（%）

/* ========================= 3. 上电默认 PID 参数 ========================== */
/* 角度环（直立内环）：每拍约 10 ms，根据角度误差和角度变化算共同 PWM。
 * 蓝牙可改 AngleKp、AngleKd；角度 Ki 当前固定为 0。 [save] 保存的是实际运行值。
 * 注意：若 Flash 里已有有效的 [save] 记录，Trial_Init 先写入这里的默认值，随后
 * Settings_Load 会用保存的 AngleKp、AngleKd、SpeedKp、SpeedKi 覆盖这四项。 */
#define ANGLE_KP_DEFAULT     5.0f     // 角度比例（PWM %/°误差），实车整定值
#define ANGLE_KI_DEFAULT     0.0f     // 角度积分（PWM %/(°·拍)），直立环只跑 PD
#define ANGLE_KD_DEFAULT     1.5f     // 角度微分（PWM %/每拍角度变化°），实测阻尼值
#define ANGLE_OUT_MAX        100.0f   // 角度 PID 正向输出限幅（%）
#define ANGLE_OUT_MIN       (-100.0f) // 角度 PID 负向输出限幅（%）
#define ANGLE_OUT_OFFSET     3.0f     // 非零输出时的静摩擦补偿（%）：正向 +3，负向 -3
#define ANGLE_INT_MAX        600.0f   // 角度误差积分上限（°·拍），仅角度 Ki 非零时使用
#define ANGLE_INT_MIN       (-600.0f) // 角度误差积分下限（°·拍）

/* 速度环（速度外环）：每 50 ms 算一次平均轮轴速度并修正目标角。
 * 蓝牙可改 SpeedKp、SpeedKi；SpeedKd 当前固定 0。[save] 保存实际运行值。 */
#define SPEED_KP_DEFAULT     1.0f     // 速度比例（目标角补偿 ° / (转/秒误差)），实车稳定值
#define SPEED_KI_DEFAULT     0.01f    // 速度积分（°/((转/秒)·外环拍)），用于消掉残余慢漂
#define SPEED_KD_DEFAULT     0.0f     // 速度微分（°/每拍速度变化），当前不用
#define SPEED_OUT_MAX        20.0f    // 原整车速度 PID 的 OutMax（°）；Run10 实际用下面的 SPEED_ANGLE_LIMIT
#define SPEED_OUT_MIN       (-20.0f)  // 原整车速度 PID 的 OutMin（°），保留初值不改功能
#define SPEED_INT_MAX        150.0f   // 速度误差积分上限（(转/秒)·外环拍）
#define SPEED_INT_MIN       (-150.0f) // 速度误差积分下限（(转/秒)·外环拍）

/* 转向环：当前 Run10 不启用、输出为 0；保留原三环结构体的参数不改。 */
#define TURN_KP_DEFAULT      4.0f     // 转向比例
#define TURN_KI_DEFAULT      3.0f     // 转向积分
#define TURN_KD_DEFAULT      0.0f     // 转向微分
#define TURN_OUT_MAX         50.0f    // 转向正向输出限幅
#define TURN_OUT_MIN        (-50.0f)  // 转向负向输出限幅
#define TURN_INT_MAX         20.0f    // 转向积分上限
#define TURN_INT_MIN        (-20.0f)  // 转向积分下限

/* ==================== 4. 平衡目标、速度外环与蓝牙行驶 ==================== */
#define BALANCE_ANGLE_DEG    6.0f    // 机械平衡目标角（°）；实车车头略向下 +6° 最省力
#define SPEED_ANGLE_LIMIT    4.0f    // 速度环对目标角的最大修正（°），目标角实际范围 +2°～+10°
#define SPEED_WINDOW_MS      50u     // 轮速计算窗口（ms）：累计计数/经过时间，不是每 10 ms 都调外环
#define DRIVE_TIMEOUT_MS    300u     // 蓝牙方向指令超时（ms）：超时未重发就自动把目标轮速减回 0
#define DRIVE_LEVELS          3      // 蓝牙行驶最大档位（档）：每档 0.2 转/秒，3 档即 ±0.6 转/秒
#define DRIVE_STEP_RPS      0.2f     // 每个 50 ms 外环拍增加的轮轴目标速度（转/秒/拍）
#define RUN_LIMIT_MS      70000      // 自动运行时间上限（ms）：70 秒到 TIME LIMIT 自动停，SW1/SW4 可提前停

/* ============================ 5. 直立静止死区 ============================ */
/* 死区按 |angle - AnglePID.Target| 和直立环原始输出 |a| 判断，带 0.5/0.8° 回差防抖。
 * 进入后本拍两轮 PWM 清 0，但 PID 历史、轮速计数和堵转累计继续更新。 */
#define DEADBAND_ENTER_DEG   0.5f   // 进入阈值（°）：倾角误差小于此值且输出不超过 5% 才进入
#define DEADBAND_EXIT_DEG    0.8f   // 退出阈值（°）：误差达到此值立即恢复输出
#define DEADBAND_ENTER_PWM   5      // 进入阈值（%）：PID 原始输出绝对值不超过此值
#define DEADBAND_EXIT_PWM    6      // 退出阈值（%）：PID 原始输出绝对值大于此值立即退出

/* ======================= 6. 启动、冷却与循环时序 ======================== */
#define START_ANGLE_DEG      15.0f  // 允许启动/按住时最大倾角（°），启动前扶在 ±15° 内
#define START_ACC_DEG        15.0f  // 允许启动的加速度计角度上限（°），防止滤波与原始姿态差太多
#define START_AGREE_DEG       3.0f  // 启动时融合角与加速度计角允许差（°）
#define START_RELEASE_MS     100u   // 必须松开所有按键的时间（ms）：CHECK→待机、待机释放判据
#define START_STILL_MS       300u   // 待机时车身和轮子至少静止多久（ms）才允许按 SW1
#define START_HOLD_MS        500u   // 扶稳按住 SW1 的最短时间（ms），屏幕才提示 RELEASE TO RUN
#define START_STABLE_MS      150u   // 按住/松开后必须连续稳定的时间（ms）
#define START_HOLD_TIMEOUT_MS 2000u // 单次按住的最长时间（ms）；超时松手重试，防止延迟意外启动
#define RELEASE_CANCEL_MS    500u   // 松开后等待稳定的窗口（ms）；期间重新按键或超时则取消启动
#define COOLDOWN_MS          3000u  // 正常停机后的冷却时间（ms）
#define COOLDOWN_RELEASE_MS   300u  // 冷却后须松键多久（ms）才回到待机
#define COOLDOWN_STILL_MS     500u  // 冷却后须轮子不动多久（ms）才回到待机
#define CONTROL_PERIOD_MS      10u  // 正常控制周期（ms）；采样加密只保证≥此值，实际约 10 ms
#define CONTROL_LATE_MS        12u  // 允许的最大采样间隔（ms），超过判 TIMING；电机提交超时也用此限制

/* ========================= 7. 运行保护与反馈判据 ======================== */
#define STALL_PWM_MIN         8     // 低于此 PWM（%）不计堵转，暂停累计但不清零
#define STALL_TICKS_MIN       2     // 单轮沿有效方向净走够此编码器计数（格）才清堵转累计
#define STALL_MS            120u    // 高速档无反馈基准时间（ms），用于 DRIVE_LIMIT 权重换算
#define STALL_BUDGET       1200     // WARN 低速无反馈预算：8～14% 每 ms 5，≥15% 每 ms 10
#define STALL_COST_LOW        5u    // 8%≤PWM<15% 的警告累计权重（预算单位/ms）
#define STALL_COST_HIGH      10u    // PWM≥15% 的警告累计权重（预算单位/ms）
#define FEEDBACK_CLEAR_MS   100u    // 两轮连续零输出此时间（ms）后清空堵转/行驶累计
#define WRONG_DIR_TICKS       3     // 未开速度环时，单轮反向净计数达到 3 格即判 WRONG DIR
#define HIGH_PWM_MS         200u    // PWM 绝对值持续达到 HOLD_PEAK_PWM 的上限（ms）
#define DRIVE_CHECK_PWM      15     // 真正高速保护起始 PWM（%）；低于此值缺反馈只记 WARN
#define FAST_CHECK_PWM       HOLD_PEAK_PWM                  // 最高档 PWM（%）
#define DRIVE_SCALE          (2 * (FAST_CHECK_PWM - DRIVE_CHECK_PWM)) // ≥50% 时每 ms 权重，70
#define DRIVE_COST_START     (DRIVE_SCALE / 2)              // 15% 时每 ms 权重，35
#define DRIVE_LIMIT          (STALL_MS * DRIVE_SCALE)       // 高速缺反馈累计上限；50% 约 120 ms，15% 约 240 ms
#define SAMPLE_MAX_COUNTS     24    // 单拍每轮最大合理编码器增量（计数/拍），超过判 FAST / NOISE
#define TRAVEL_LIMIT_TICKS 1000000L // 单次运行单轮净计数/累计计数溢出保护（计数）
#define TILT_RUN_LIMIT_DEG    40.0f // 运行倾倒保护线（°）：|angle|≥此值报 TILT；40° 是测试放宽值
#define TILT_LIMIT_DEG        50.0f // 未启动/校准阶段的绝对倾倒上限（°），Car 传感器保护使用

/* ======================= 8. 姿态滤波与 IMU 静止校准 ====================== */
#define GYRO_FULL_SCALE_DPS 2000.0f // MPU6050 陀螺仪满量程（°/s），对应寄存器 ±2000 dps
#define GYRO_ADC_HALF_COUNTS 32768.0f // 陀螺仪 16 位有符号满量程计数（LSB），用于转成 °/s
#define ATTITUDE_ACC_WEIGHT  0.01f  // 互补滤波加速度计权重（无量纲/拍）：每拍拉向加速度计 1%
#define ATTITUDE_GYRO_WEIGHT 0.99f  // 互补滤波陀螺仪积分权重（无量纲/拍）：与上一项和为 1
#define IMU_CALIB_SAMPLES     100u  // 上电静止校准样本数（拍）；10 ms/拍约 1 秒，求 gyroBias 平均
#define IMU_STILL_ACC_MIN   1800.0f // 校准静止时加速度模长下限（原始 LSB），代码用平方比较
#define IMU_STILL_ACC_MAX   2300.0f // 校准静止时加速度模长上限（原始 LSB），静止约 2048
#define IMU_STILL_GYRO_MAX   100.0f // 校准/启动静止判据的三轴陀螺原始值上限（LSB），约 6.1°/s
#define IMU_SAMPLE_MAX_DT_MS  20u   // 传感器采样允许的最大间隔（ms），超过判 TIMING FAULT

/* ========================= 9. 通信、显示与可调范围 ====================== */
#define UART_BAUD           9600u   // USART2/蓝牙波特率（bit/s），8 数据位、无校验、1 停止位
#define OLED_ADDR           0x3C    // SSD1306 OLED 的 7 位 I²C 地址
#define IMU_ADDR            0x68    // MPU6050 AD0 接地时的 7 位 I²C 地址
#define OLED_STARTUP_DELAY_MS 150u  // 上电后等待 OLED 电源/复位稳定的时间（ms）
#define OLED_REFRESH_MS        3u   // 非运行状态分批刷新 OLED 的最小间隔（ms）
#define OLED_IDLE_DRAW_WINDOW_MS 6u // 非运行刷新前，距上次采样小于约半个周期的空闲窗口（ms）
#define TELEMETRY_PERIOD_MS  100u   // 运行中 [pd,...] 遥测周期（ms）
#define DRIVE_REPORT_PERIOD_MS 200u // 蓝牙行驶时 [v,...] 遥测周期（ms）
#define REMOTE_FRAME_TIMEOUT_MS 100u // 蓝牙文本帧相邻字节超时（ms），超过丢弃半帧
#define OLED_TITLE "R4 PD 70s S50 T+6" // 待机标题；改运行时限/峰值/目标角时同步改这里

/* 蓝牙滑杆及 [save] 的允许范围（与源码默认值、Settings.c 共用，超范围回 [ERR]）。 */
#define SETTING_ANGLE_KP_MAX  5.0f  // AngleKp 最大值（PWM %/°）
#define SETTING_ANGLE_KD_MAX 20.0f  // AngleKd 最大值（PWM %/每拍°变化）
#define SETTING_SPEED_KP_MAX 10.0f  // SpeedKp 最大值（°/ (转/秒误差)）
#define SETTING_SPEED_KI_MAX  2.0f  // SpeedKi 最大值（°/ ((转/秒)·外环拍)）

/* ============================ 10. 编译期检查 ============================= */
#if PWM_LIMIT < 1 || PWM_LIMIT > 100 || TRIAL_PWM_STEP < 1 || STALL_PWM_MIN < 1
#error "Check PWM limits"
#endif
#if STALL_TICKS_MIN < 1 || STALL_MS < 50 || HIGH_PWM_MS < 1
#error "Check feedback and time limits"
#endif
#if (LEFT_ENC_SIGN * LEFT_ENC_SIGN != 1) || (RIGHT_ENC_SIGN * RIGHT_ENC_SIGN != 1) || (LEFT_MOTOR_SIGN * LEFT_MOTOR_SIGN != 1) || (RIGHT_MOTOR_SIGN * RIGHT_MOTOR_SIGN != 1) || (PITCH_SIGN * PITCH_SIGN != 1)
#error "Direction signs must be +1 or -1"
#endif
#if HOLD_PEAK_PWM < 1 || HOLD_PEAK_PWM > PWM_LIMIT || DRIVE_CHECK_PWM < STALL_PWM_MIN || DRIVE_CHECK_PWM > HOLD_PEAK_PWM
#error "Check peak/check PWM ordering"
#endif
#if SPEED_WINDOW_MS < CONTROL_PERIOD_MS || START_HOLD_MS > START_HOLD_TIMEOUT_MS
#error "Check speed window and startup timing"
#endif
