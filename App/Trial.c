// 试运行控制模块（状态机/速度环/安全保护）：管理启动、运行和停止，并按周期计算控制输出。
#include "Trial.h"
#include "Settings.h"
#include "Config.h"
#include <stdlib.h>
#include <math.h>
Trial t;
_Static_assert(HOLD_PEAK_PWM<=PWM_LIMIT && TRIAL_PWM_STEP<=3 && RUN_LIMIT_MS>0,"hold limits");
/* 所有可调数值都在 Config.h；本文件只实现逻辑，不再定义第二份参数。 */
// 初始化模块：初始化小车与角度环、速度环的默认参数，并加载保存的参数。
void Trial_Init(void)
{
    t=(Trial){.message="KEEP STILL"};
    Car_Init(GEAR_RATIO,0);
    AnglePID.Kp=ANGLE_KP_DEFAULT;
    AnglePID.Ki=ANGLE_KI_DEFAULT;
    AnglePID.Kd=ANGLE_KD_DEFAULT;
    // 先设置默认值，再尝试恢复上次手动保存的四项增益。
    SpeedPID.Kp=SPEED_KP_DEFAULT;
    SpeedPID.Ki=SPEED_KI_DEFAULT;
    SpeedPID.Kd=SPEED_KD_DEFAULT;
    Settings_Load();
}
static int SpeedEnabled(void)
{
    return SpeedPID.Kp!=0.0f || SpeedPID.Ki!=0.0f;
}
// 只允许改变已在平衡的车的目标速度，方向键不能解锁或启动电机。
// 运动控制模块（前进/后退）：校验状态并记录方向与指令时间，不直接启动电机。
int Trial_Drive(int direction,uint32_t now)
{
    if(direction < -1 || direction > 1) return 0;
    if(direction && (t.phase!=ACTIVE || car.state!=CONFIG_REQUIRED ||
                     !car.calibrated || !SpeedEnabled())) return 0;
    t.direction=direction;
    t.driveUpdated=now;
    return 1;
}
static void DriveReset(void)
{
    t.direction=t.speedLevel=0;
    SpeedPID.Target=0.0f;
}
static void SpeedReset(void)
{
    // 仅清历史，保留蓝牙调过的外环增益。每次启动都从零补偿开始。
    PID_Init(&SpeedPID);
    DriveReset();
    t.speedCountL=t.speedCountR=0;
    t.speedMs=0;
    t.speedL=t.speedR=t.speedOut=0.0f;
    AnglePID.Target=BALANCE_ANGLE_DEG;
}
// 每 50 ms 计算轮轴转速，并把速度 PI 输出叠加到直立环目标角。
// 编码器修正后前进为正。向前溜车时降低目标角（要求向后倾），向后溜时抬高目标角。
// 速度环模块（速度外环/编码器）：计算左右轮平均速度，PI 输出直立目标角补偿。
static void SpeedStep(int l,int r,uint32_t dt,uint32_t now)
{
    // 按住期间手机每 100 ms 重发。即使松键帧丢失，也会自动回零。
    if(now-t.driveUpdated>=DRIVE_TIMEOUT_MS) t.direction=0;
    t.speedCountL+=l;
    t.speedCountR+=r;
    t.speedMs+=dt;
    if(t.speedMs<SPEED_WINDOW_MS) return;
    float seconds=(float)t.speedMs*0.001f;
    float countsPerWheelRev=COUNTS_PER_REV*GEAR_RATIO;
    t.speedL=(float)t.speedCountL/(countsPerWheelRev*seconds);
    t.speedR=(float)t.speedCountR/(countsPerWheelRev*seconds);
    t.speedCountL=t.speedCountR=0;
    t.speedMs=0;
    float speed=0.5f*(t.speedL+t.speedR);
    // 按 Config.h 的档位步长逐档改变目标轮速，反向经过零，松键保留平衡补偿。
    int goal=t.direction*DRIVE_LEVELS;
    if(t.speedLevel<goal) ++t.speedLevel;
    else if(t.speedLevel>goal) --t.speedLevel;
    SpeedPID.Target=t.speedLevel*DRIVE_STEP_RPS;
    float error=SpeedPID.Target-speed;
    SpeedPID.Actual=speed;
    SpeedPID.Error0=error;
    if(SpeedPID.Ki!=0.0f) {
        float integ=SpeedPID.ErrorInt+error;
        if(integ>SpeedPID.ErrorIntMax) integ=SpeedPID.ErrorIntMax;
        if(integ<SpeedPID.ErrorIntMin) integ=SpeedPID.ErrorIntMin;
        float candidate=SpeedPID.Kp*error+SpeedPID.Ki*integ;
        // 输出已顶到限幅且误差仍让它继续增大时不再累积积分。
        if((candidate<=SPEED_ANGLE_LIMIT || error<0.0f) &&
           (candidate>=-SPEED_ANGLE_LIMIT || error>0.0f)) SpeedPID.ErrorInt=integ;
    } else SpeedPID.ErrorInt=0.0f;
    float out=SpeedPID.Kp*error+SpeedPID.Ki*SpeedPID.ErrorInt;
    if(out>SPEED_ANGLE_LIMIT) out=SPEED_ANGLE_LIMIT;
    if(out<-SPEED_ANGLE_LIMIT) out=-SPEED_ANGLE_LIMIT;
    SpeedPID.Out=t.speedOut=out;
    AnglePID.Target=BALANCE_ANGLE_DEG+out;
}
// 原遥测和快照只有一个 PWM 字段，保留绝对值更大的一轮的符号。
int Trial_PeakCommand(void)
{
    return abs(t.pwmL)>=abs(t.pwmR)?t.pwmL:t.pwmR;
}

// PID 已加过 OutOffset，保留原消抖判据，只渐进补齐差值。
// 未加偏移的幅度达到 WHEEL_COMP_RAMP_PWM 时用足补偿，每轮独立限斜率和峰值。
static int WheelPWM(int command,int previous,int offset)
{
    int base=(int)AnglePID.OutOffset;
    int magnitude=abs(command);
    int raw=magnitude-base;
    if(raw>0) {
        int ramp=raw<WHEEL_COMP_RAMP_PWM?raw:WHEEL_COMP_RAMP_PWM;
        magnitude+=((offset-base)*ramp+1)/WHEEL_COMP_RAMP_PWM;
    }
    int limit=abs(previous)+TRIAL_PWM_STEP;
    if(limit>HOLD_PEAK_PWM) limit=HOLD_PEAK_PWM;
    if(magnitude>limit) magnitude=limit;
    return command>0?magnitude:-magnitude;
}
// 无论故障锁定还是正常冷却，都先保存停机前的输出。
static void StopOutput(const char *why,unsigned phase)
{
    DriveReset();
    t.stopAngle=angle;
    t.stopLeft=t.left;
    t.stopRight=t.right;
    t.stopPWM=Trial_PeakCommand();
    t.stopReason=why;
    t.pwmL=t.pwmR=0;
    t.phase=phase;
    t.message=why;
}
void Trial_Stop(const char *why)
{
    if(t.phase!=FINISHED) StopOutput(why,FINISHED);
}
void Trial_End(const char *why,uint32_t now)
{
    if(t.phase!=ACTIVE) return;
    StopOutput(why,COOL);
    t.start=now;
}
// 上一拍输出对应本次编码器增量。左右轮分别判断。
// 松键启动调参版。按时间加权，避免反复跨越占空比边界时重置全部保护。
// 低速提示与无反馈停机分别计时，权重和门槛都来自 Config.h。
static uint32_t DriveCost(int power,uint32_t dt)
{
    if(power<DRIVE_CHECK_PWM) return 0;
    if(power>=FAST_CHECK_PWM) return dt*DRIVE_SCALE;
    return dt*(DRIVE_COST_START + power-DRIVE_CHECK_PWM);
}
static uint32_t StallCost(int power,uint32_t dt)
{
    if(power>=DRIVE_CHECK_PWM) return dt*STALL_COST_HIGH;
    if(power>=STALL_PWM_MIN) return dt*STALL_COST_LOW;
    return 0; // 低于 8% 暂停累计，不能抹掉此前的无反馈记录。
}
// 只按该轮上一拍实际 PWM 计时，避免左轮的额外补偿误触发右轮堵转。
static void WheelFeedback(int pwm,int delta,uint32_t dt,uint32_t *idle,
                          uint32_t *drive,int *travel,int *sum,unsigned mask)
{
    int power=abs(pwm);
    uint32_t cost=StallCost(power,dt);
    if(!cost) { *sum=0; return; }
    int progress=pwm>0?delta:-delta;
    *idle+=cost;
    *drive+=DriveCost(power,dt);
    // 速度环主动制动时编码器方向可以和驱动力相反。
    if(SpeedEnabled()) *travel+=abs(delta);
    else {
        *travel+=progress;
        *sum+=progress;
        if(*sum>0) *sum=0;
    }
    if(*travel>=STALL_TICKS_MIN) {
        *travel=0;
        *idle=*drive=0;
    }
    if(*idle>=STALL_BUDGET) t.warnMask|=mask;
}
// 反馈保护模块（堵转/高PWM/方向异常）：检查左右轮反馈和输出，达到条件时停机。
static void Feedback(uint32_t dt,int l,int r)
{
    int power=abs(Trial_PeakCommand());

    // 记录上一拍实际下发的指令，故障清零后仍能查看。
    if(power>t.peakPWM) t.peakPWM=power;
    // 连续撤销驱动 FEEDBACK_CLEAR_MS 后结束本次纠偏。单拍换向和非零小输出不能清除记录。
    if(power) t.zeroMs=0;
    else if(t.zeroMs<FEEDBACK_CLEAR_MS) {
        t.zeroMs+=dt;
        if(t.zeroMs>=FEEDBACK_CLEAR_MS) {
            t.idleL=t.idleR=0;
            t.travelL=t.travelR=0;
            t.driveL=t.driveR=0;
        }
    }
    WheelFeedback(t.pwmL,l,dt,&t.idleL,&t.driveL,&t.travelL,&t.sumL,1);
    WheelFeedback(t.pwmR,r,dt,&t.idleR,&t.driveR,&t.travelR,&t.sumR,2);
    if(t.driveL>=DRIVE_LIMIT) { Trial_Stop("STALL L"); return; }
    if(t.driveR>=DRIVE_LIMIT) { Trial_Stop("STALL R"); return; }
    t.high=power>=HOLD_PEAK_PWM ? t.high+dt : 0;
    if(t.high>=HIGH_PWM_MS) { Trial_Stop("HIGH PWM"); return; }
    if(!SpeedEnabled() && (t.sumL<=-WRONG_DIR_TICKS || t.sumR<=-WRONG_DIR_TICKS)) Trial_Stop("WRONG DIR");
}
// 外层轮询和提交 PWM 前也检查按键，不必等下一次姿态采样。
// 停机保护模块（按键/运行时限）：运行中检查停机按键和超时，决定停止或结束试运行。
void Trial_CheckStop(unsigned keys,uint32_t now)
{
    if(t.phase!=ACTIVE) return;
    if(keys & ~K1) Trial_Stop("STOP");
    else if(keys==K1) Trial_End("SW1 STOP",now);
    else if(now-t.start>=RUN_LIMIT_MS) Trial_End("TIME LIMIT",now);
}
void Trial_Step(const Sample *s,uint32_t now,uint32_t dt,unsigned keys,
                int debug,int16_t dl,int16_t dr)
{
    if(t.phase==FINISHED) return;
    if(keys&K4) { Trial_Stop("STOP"); return; }
    if(keys!=t.lastKey) { t.change=now; t.lastKey=keys;  }
    uint32_t held=now-t.change;
    Car_Sample(s,dt);
    if(!car.calibrated || car.state!=CONFIG_REQUIRED) {
        if(car.state==CALIBRATING && t.phase==CHECK) return;
        Trial_Stop(Car_Status());
        return;
    }
    if(debug) {
        if(t.phase>=HOLDING) { Trial_Stop("DEBUG STOP"); return; }
        t.released=0;
        t.message="DEBUG LOCK";
        t.change=now;
        return;
    }
    if(dl || dr) t.motion=now;
    int l=dl*LEFT_ENC_SIGN,r=dr*RIGHT_ENC_SIGN;
    if(t.phase==CHECK) {
        t.message=keys?"RELEASE KEYS":"KEEP STILL";
        if(!keys && held>=START_RELEASE_MS)
            { t.phase=LOCKED; t.released=1; t.message="HOLD SW1"; }
        return;
    }
    if(t.phase==COOL) {
        if(now-t.start>=COOLDOWN_MS && !keys && held>=COOLDOWN_RELEASE_MS && now-t.motion>=COOLDOWN_STILL_MS)
            { t.phase=LOCKED; t.released=1; t.message="HOLD SW1"; }
        return;
    }
    // 启动角与运行时倾倒阈值分别判断。
    const float startAngle=START_ANGLE_DEG, accLimit=START_ACC_DEG, cutoff=TILT_RUN_LIMIT_DEG;
    const int angleOK=isfinite(angle) && fabsf(angle)<=startAngle;
    int upright=angleOK && fabsf(angleAcc)<=accLimit &&
                fabsf(angle-angleAcc)<=START_AGREE_DEG && fabsf(s->gy-car.gyroBias)<IMU_STILL_GYRO_MAX;
    // 必须从松键待机开始。按住上电、持续压键或姿态失效均不能自动起转。
    if(t.phase==LOCKED) {
        if(!keys && held>=START_RELEASE_MS) t.released=1;
        int ready=upright && now-t.motion>=START_STILL_MS;
        if(!t.released) t.message="RELEASE KEYS";
        else if(!angleOK || fabsf(angleAcc)>accLimit) t.message="SET UPRIGHT";
        else if(!upright) t.message="KEEP STILL";
        else if(!ready) t.message="STOP WHEELS";
        else t.message="HOLD SW1";
        if(keys) {
            // 按下瞬间可能推动车轮或晃动车身。接近直立才接受新按键，出力前再判稳。
            if(t.released && keys==K1 && angleOK) {
                t.stableSince=now;
                t.phase=HOLDING;
                t.change=now;
                t.message=upright?"KEEP HOLDING":"SET UPRIGHT";
            }
            t.released=0;
        }
        return;
    }
    if(t.phase==HOLDING) {
        // 按键有效期有限，避免一直按住、很久以后才突然启动。
        if(keys!=K1 || held>=START_HOLD_TIMEOUT_MS || dt>CONTROL_LATE_MS || !angleOK) {
            t.phase=LOCKED;
            t.message="RELEASE KEYS";
            return;
        }
        if(!upright || dl || dr) {
            t.stableSince=now;
            if(fabsf(angle)>startAngle || fabsf(angleAcc)>accLimit) t.message="SET UPRIGHT";
            else t.message=(dl || dr)?"STOP WHEELS":"KEEP STILL";
            return;
        }
        t.message="KEEP HOLDING";
        if(held<START_HOLD_MS || now-t.stableSince<START_STABLE_MS) return;
        t.phase=ARMED;
        t.message="RELEASE TO RUN";
        return;
    }
    if(t.phase==ARMED) {
        if((keys & ~K1) || held>=START_HOLD_TIMEOUT_MS || dt>CONTROL_LATE_MS || !angleOK) {
            t.phase=LOCKED; t.message="RELEASE KEYS"; return;
        }
        if(keys==K1) return;
        t.phase=SETTLE;
        t.stableSince=now;
        t.message="SW1 STOP";
        return;
    }
    if(t.phase==SETTLE) {
        // 松键时先消抖并等车身稳定。重新按键、姿态异常或超过窗口就取消。
        if(keys || held>=RELEASE_CANCEL_MS || dt>CONTROL_LATE_MS || !angleOK) {
            t.phase=LOCKED; t.message="CANCELLED"; return;
        }
        if(!upright || dl || dr) t.stableSince=now;
        if(now-t.stableSince<START_STABLE_MS) return;
        l=r=0;
        PID_Init(&AnglePID);
        AnglePID.Actual1=angle;
        // PID_Init 会清零目标。使用实测机械平衡点，保留原始角度显示与倾倒保护。
        SpeedReset();
        t.stopReason=NULL;
        t.inDeadband=0;
        t.zeroMs=t.driveL=t.driveR=t.warnMask=0;
        t.left=t.right=0;

        t.peakPWM=0;
        t.idleL=t.idleR=0;
        t.travelL=t.travelR=0;
        t.start=now;
        t.phase=ACTIVE;
    }
    if(!isfinite(angle) || fabsf(angle)>=cutoff) { Trial_Stop("TILT"); return; }
    Trial_CheckStop(keys,now);
    if(t.phase!=ACTIVE) return;
    if(dt>CONTROL_LATE_MS) { Trial_Stop("TIMING"); return; }
    if(abs(l)>SAMPLE_MAX_COUNTS || abs(r)>SAMPLE_MAX_COUNTS) { Trial_Stop("FAST / NOISE"); return; }
    if(abs(t.left)>TRAVEL_LIMIT_TICKS || abs(t.right)>TRAVEL_LIMIT_TICKS) { Trial_Stop("TRAVEL"); return; }
    t.left+=l;
    t.right+=r;
    Feedback(dt,l,r);
    if(t.phase!=ACTIVE) return;
    // 先更新 50 ms 外环目标，再由直立环生成本拍的共同 PWM。
    SpeedStep(l,r,dt,now);
    int16_t a,b;
    Balance_Inner(&a,&b);
    if(a!=b) { Trial_Stop("DIFFERENTIAL"); return; }
    // 换向必须先关驱动一拍。小角度静止时消除输出补偿带来的抖动。
    // 只抑制接近直立的小指令。继续更新 PID 历史和上拍反馈，不重置堵转计时。
    // 两个不同的角度阈值避免压在边界时反复开关；较大的微分纠偏可提前退出。
    float tilt=fabsf(angle-AnglePID.Target);
    // 行驶时保留速度环的小幅纠偏，目标回零后恢复静止消抖。
    if(t.speedLevel || tilt>=DEADBAND_EXIT_DEG || abs(a)>DEADBAND_EXIT_PWM) t.inDeadband=0;
    else if(tilt<DEADBAND_ENTER_DEG && abs(a)<=DEADBAND_ENTER_PWM) t.inDeadband=1;
    if(t.inDeadband || !a || a*t.pwmL<0 || a*t.pwmR<0) {
        t.pwmL=t.pwmR=0;
        return;
    }
    t.pwmL=WheelPWM(a,t.pwmL,a>0?LEFT_FWD_OFFSET:LEFT_REV_OFFSET);
    t.pwmR=WheelPWM(a,t.pwmR,a>0?RIGHT_FWD_OFFSET:RIGHT_REV_OFFSET);
}
