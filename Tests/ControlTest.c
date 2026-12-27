#include "Trial.h"
#include "Config.h"
#include "Remote.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static uint32_t now;
static Sample s;
static char frame[128];
static const char *reply;
void Serial_Send(const char *p) { assert(strlen(p)<sizeof frame); reply=strcpy(frame,p); }
static void step(unsigned key,int l,int r)
{
    int prevL=t.pwmL,prevR=t.pwmR;
    now+=10;
    Trial_Step(&s,now,10,key,0,l,r);
    assert(abs(t.pwmL)<=abs(prevL)+3 && abs(t.pwmR)<=abs(prevR)+3);
    assert(t.pwmL*prevL>=0 && t.pwmR*prevR>=0);
    assert((!t.pwmL && !t.pwmR) || t.pwmL*t.pwmR>0);
    assert(!car.verified && car.state!=RUNNING && abs(Trial_PeakCommand())<=50);
    if(Trial_PeakCommand()) assert(t.phase==ACTIVE && !key && now-t.start<RUN_LIMIT_MS);
}
static void hold(unsigned key,int n) { while(n--) step(key,0,0); }
static void prepare_mode(int x,int powerOnSpeed)
{
    Trial_Init();
    // 多数旧用例只隔离直立环/原保护；新默认启用测试则保留上电增益。
    if(!powerOnSpeed) SpeedPID.Kp=SpeedPID.Ki=SpeedPID.Kd=0.0f;
    // 原测试中 125 对应 0°，343 对应实测平衡点 +6°。
    if(x==125) x=343;
    if(x==220) x=442;
    s=(Sample){.ax=x,.az=2048};
    hold(K1,220);
    assert(t.phase==CHECK && !Trial_PeakCommand());
    hold(0,60);
    assert(t.phase==LOCKED);
}
static void prepare(int x)
{
    prepare_mode(x,0);
}
static void launch(void)
{
    hold(K1,50); assert(t.phase==HOLDING && !Trial_PeakCommand());
    hold(K1,10); assert(t.phase==ARMED && !Trial_PeakCommand());
    hold(0,15); assert(t.phase==SETTLE && !Trial_PeakCommand());
    hold(0,1); assert(t.phase==ACTIVE);
}
static void arm(int x)
{
    prepare(x);
    launch();
}
static void send(const char *text)
{
    for(;*text;text++) Remote_Byte((uint8_t)*text,now);
}
static void fault(const char *why)
{
    assert(t.phase==FINISHED && !Trial_PeakCommand() && !strcmp(t.message,why));
    hold(0,350); hold(K1,70); hold(0,30);
    assert(t.phase==FINISHED && !Trial_PeakCommand());
}
static void drive_test(void)
{
    prepare_mode(343,1);
    send("[forward]");
    assert(!strcmp(reply,"[ERR]") && !t.direction);
    launch();
    hold(0,5);
    assert(!SpeedPID.Target && !Trial_PeakCommand());
    for(int i=0;i<5;i++) {
        send("[forward]");
        assert(!strcmp(reply,"[OK]"));
        hold(0,10);
        if(!i) assert(fabsf(SpeedPID.Target-0.4f)<0.001f);
    }
    assert(fabsf(SpeedPID.Target-0.6f)<0.001f && AnglePID.Target>6 && Trial_PeakCommand());
    Remote_ReportDrive(now);
    assert(!strcmp(reply,"[v,0.60,0.00,0.00]"));
    send("[brake]");
    hold(0,15);
    assert(t.phase==ACTIVE && !SpeedPID.Target && !Trial_PeakCommand());
    Remote_ReportDrive(now);
    assert(!strcmp(reply,"[v,0.00,0.00,0.00]"));
    send("[backward]");
    hold(0,15);
    assert(fabsf(SpeedPID.Target+0.6f)<0.001f && AnglePID.Target<6 && Trial_PeakCommand());
    Remote_ReportDrive(now);
    assert(!strcmp(reply,"[v,-0.60,0.00,0.00]"));
    send("[forward]");
    hold(0,15);
    assert(!SpeedPID.Target);
    send("[forward]");
    hold(0,20);
    send("[key,Plot,1][backward,1]");
    hold(0,9);
    assert(t.direction==1 && SpeedPID.Target>0);
    hold(0,1);
    assert(!t.direction);
    hold(0,15);
    assert(t.phase==ACTIVE && !SpeedPID.Target && car.plot);
    send("[backward]");
    hold(0,15);
    send("[stop][forward]");
    assert(car.state==STOPPED && !strcmp(reply,"[ERR]"));
    Trial_Stop("BT STOP");
    assert(!t.direction && !t.speedLevel && !SpeedPID.Target && !Trial_PeakCommand());
    arm(343);
    send("[forward]");
    assert(!strcmp(reply,"[ERR]") && !t.direction);
    puts("PASS Bluetooth hold, ramp, brake, reverse, timeout, emergency stop and disabled speed loop");
}
int main(void)
{
    Trial_Init();
    assert(AnglePID.Kp==5.0f && AnglePID.Kd==1.5f && AnglePID.Ki==0.0f);
    assert(SpeedPID.Kp==1.0f && fabsf(SpeedPID.Ki-0.01f)<0.0001f && SpeedPID.Kd==0.0f);
    for(int dir=-1;dir<=1;dir+=2) {
        arm(dir>0?354:331);
        AnglePID.Kp=3;
        assert((angle-6.0f)*dir>0.30f && (angle-6.0f)*dir<0.33f);
        hold(0,100);
        assert(t.phase==ACTIVE && t.inDeadband && !Trial_PeakCommand() && !t.idleL && !t.idleR);
        s.gy=-dir*550; hold(0,1);
        assert((angle-6.0f)*dir>0.5f && (angle-6.0f)*dir<0.8f && t.inDeadband && !Trial_PeakCommand());
        s.gy=-dir*400; hold(0,1);
        assert((angle-6.0f)*dir>0.8f && !t.inDeadband && Trial_PeakCommand()==dir*3);
        s.gy=dir*400; hold(0,1);
        assert((angle-6.0f)*dir>0.5f && !t.inDeadband && Trial_PeakCommand()*dir>0);
        s.gy=dir*550; hold(0,1);
        assert(t.inDeadband && !Trial_PeakCommand());
        unsigned prior=t.idleL;
        s.gy=0; hold(0,80);
        assert(prior==0 && t.idleL==prior && t.phase==ACTIVE);
    }
    arm(343); assert(AnglePID.Target==6.0f && !Trial_PeakCommand());
    arm(126); assert(Trial_PeakCommand()==-3);
    arm(-160); AnglePID.Kp=5;
    for(int i=2;i<=17;i++) {
        step(0,0,0);
        assert(t.phase==ACTIVE && Trial_PeakCommand()==-(i*3>50?50:i*3));
    }
    for(int i=0;i<12 && t.phase==ACTIVE;i++) step(0,0,0);
    fault("STALL L");
    puts("PASS +6 target, zero feedback startup ramp to 50 and stall stop");
    arm(125); AnglePID.Kd=20; s.gy=-650; hold(0,1);
    assert(angle-6.0f<0.5f && !t.inDeadband && Trial_PeakCommand()==3);
    puts("PASS near +/-0.31 zero, 0.5/0.8 hysteresis, ramp, frozen stall timer, D override");
    prepare(125); hold(K1,40); hold(0,60); assert(t.phase==LOCKED);
    prepare(125); hold(K1,220); hold(0,60); assert(t.phase==LOCKED);
    prepare(125); hold(K1,60); hold(0,4); hold(K1,1); hold(0,60); assert(t.phase==LOCKED);
    prepare(125); hold(K1,60); for(int i=0;i<60;i++) step(0,1,0);
    assert(t.phase==LOCKED);
    prepare(689); hold(K1,60); hold(0,30); assert(t.phase==LOCKED);
    arm(681); assert(Trial_PeakCommand()==3); hold(K1,1); assert(t.phase==COOL && !Trial_PeakCommand());
    hold(K1,350); hold(0,60); assert(t.phase==LOCKED);
    arm(-413); assert(Trial_PeakCommand()==-3); hold(K4,1); fault("STOP");
    arm(220);
    // 此段只核对定时停机与快照，固定增益使未补偿输出为 5，正转两轮应为 13 和 11。
    AnglePID.Kp=2; AnglePID.Kd=0;
    for(int i=0;i<RUN_LIMIT_MS/10-1;i++) step(0,-1,-1);
    assert(t.phase==ACTIVE && t.pwmL==13 && t.pwmR==11);
    step(0,-1,-1); assert(t.phase==COOL && !Trial_PeakCommand());
    assert(now-t.start==0 && RUN_LIMIT_MS==70000);
    assert(t.stopReason && !strcmp(t.stopReason,"TIME LIMIT") && t.stopPWM==13);
    assert(t.stopLeft==6999 && t.stopRight==6999 && t.stopAngle>8);
    s.ax=343;
    hold(0,350); assert(t.phase==LOCKED && !Trial_PeakCommand());
    assert(t.stopLeft==6999 && t.stopRight==6999 && t.stopAngle>8 && angle>5.9f && angle<6.2f);
    hold(K1,60); hold(0,16); assert(t.phase==ACTIVE && !t.stopReason);
    hold(K1,1); assert(!strcmp(t.stopReason,"SW1 STOP"));
    puts("PASS 70s cutoff, snapshot persists through cooldown and resets on new start");
    puts("PASS short/stuck press, cancel, release settle, SW1, SW4, timed stop and no restart");
    // 低速前后纠偏，每个方向只走一格，中间经过零输出。
    arm(125);
    for(int i=0;i<40;i++) {
        t.pwmL=t.pwmR=6; step(0,-1,-1);
        t.pwmL=t.pwmR=0; step(0,0,0);
        t.pwmL=t.pwmR=-6; step(0,1,1);
        t.pwmL=t.pwmR=0; step(0,0,0);
        if(t.phase!=ACTIVE) { printf("reversal stopped at pair %d: %s\n",i+1,t.message); return 1; }
    }
    puts("PASS repeated small corrections with zero net travel");
    for(int dir=-1;dir<=1;dir+=2) {
        arm(125);
        for(int i=0;i<200;i++) { t.pwmL=t.pwmR=dir*7; step(0,0,0); }
        assert(t.phase==ACTIVE && !t.idleL && !t.idleR);
        for(int i=0;i<100;i++) { t.pwmL=t.pwmR=dir*9; step(0,i%10==0?-dir:0,-dir); }
        assert(t.phase==ACTIVE);
        for(int i=0;i<100;i++) { t.pwmL=t.pwmR=dir*15; step(0,-dir,i%5==0?-dir:0); }
        assert(t.phase==ACTIVE);
    }
    arm(125);
    for(int i=0;i<24;i++) {t.pwmL=t.pwmR=9; step(0,i%2?-1:1,-1);}
    assert(t.phase==ACTIVE && t.warnMask==1 && !t.driveL);
    for(int i=0;i<23;i++) {t.pwmL=t.pwmR=15; step(0,0,-1);}
    assert(t.phase==ACTIVE);
    t.pwmL=t.pwmR=15; step(0,0,-1); fault("STALL L");
    puts("PASS 7% stationary, 9% and 15% sparse feedback both directions, noise rejected");
    for(int dir=-1;dir<=1;dir+=2) {
        arm(125);
        for(int i=0;i<950;i++) {t.pwmL=t.pwmR=dir*(8+i%7); step(0,0,0);}
        assert(t.phase==ACTIVE && t.warnMask==3 && !t.driveL && !t.driveR);
        step(K4,0,0); assert(t.phase==FINISHED && !Trial_PeakCommand());
    }
    puts("PASS 9.5s low PWM warning only, separate high timer, emergency stop");
    arm(125);
    for(int i=0;i<12;i++){t.pwmL=t.pwmR=-15; step(0,0,1);}
    assert(t.phase==ACTIVE);
    for(int i=0;i<5;i++){t.pwmL=t.pwmR=-50; step(0,0,1);}
    assert(t.phase==ACTIVE);
    t.pwmL=t.pwmR=-50; step(0,0,1); fault("STALL L");
    puts("PASS -15% for 120 ms remains active, mixed -15/-50 budget");
    const int power[]={15,18,30,49,50};
    const int ticks[]={24,23,17,13,12};
    for(unsigned k=0;k<sizeof power/sizeof power[0];k++) {
        for(int dir=-1;dir<=1;dir+=2) for(int right=0;right<2;right++) {
            arm(125);
            for(int n=1;n<=ticks[k];n++) {
                t.pwmL=t.pwmR=dir*power[k];
                step(0,right?-dir:0,right?0:-dir);
                if(n<ticks[k]) assert(t.phase==ACTIVE);
            }
            fault(right?"STALL R":"STALL L");
        }
    }
    arm(125);
    for(int i=0;i<12;i++) { t.pwmL=t.pwmR=9; step(0,0,-1); }
    for(int i=0;i<100;i++) { t.pwmL=t.pwmR=7; step(0,0,-1); }
    assert(t.idleL==600 && !t.idleR);
    for(int i=0;i<9;i++) { t.pwmL=t.pwmR=0; step(0,0,0); }
    assert(t.idleL==600);
    t.pwmL=t.pwmR=0; step(0,0,0);
    assert(!t.idleL && !t.idleR && !t.travelL && !t.travelR);
    for(int i=0;i<12;i++) { t.pwmL=t.pwmR=9; step(0,0,-1); }
    assert(t.phase==ACTIVE && t.idleL==600);
    puts("PASS reset after 100 ms off, preserve through 90 ms and low nonzero PWM");
    for(int i=0;i<9;i++) { t.pwmL=t.pwmR=0; step(0,0,0); }
    for(int i=0;i<11;i++) { t.pwmL=t.pwmR=-9; step(0,0,1); }
    assert(t.phase==ACTIVE);
    t.pwmL=t.pwmR=-9; step(0,0,1);
    assert(t.phase==ACTIVE && t.warnMask==1);
    arm(125);
    for(int i=0;i<40;i++) { t.pwmL=t.pwmR=i%2?6:-6; step(0,i%2?-1:1,i%2?-1:1); }
    assert(t.phase==ACTIVE);
    for(int i=0;i<40;i++) { t.pwmL=t.pwmR=9; step(0,-1,-1); }
    assert(t.phase==ACTIVE);
    puts("PASS stall thresholds both signs and wheels, mixed PWM, pause, reversal, feedback recovery");
    arm(30); hold(0,2); step(0,-3,3); fault("WRONG DIR");
    // 新运行倾倒线为 ±40°。39° 必须继续运行，越过 40° 才停。
    arm(125); angle=39.0f; hold(0,1); assert(t.phase==ACTIVE);
    angle=40.5f; hold(0,1); fault("TILT");
    puts("PASS Run10 40 deg tilt limit: 39 deg stays active, above 40 deg stops");
    arm(125); Trial_Step(NULL,now+10,10,0,0,0,0); fault("IMU LOST");
    arm(125); Trial_Step(&s,now+14,14,0,0,0,0); fault("TIMING");
    arm(125); Trial_Step(&s,now+10,10,0,1,0,0); fault("DEBUG STOP");
    arm(125); for(int i=0;i<20;i++) {t.pwmL=t.pwmR=50; step(0,-1,-1);} fault("HIGH PWM");
    arm(220);
    for(const char *p="[slider,AngleKp,4]";*p;p++) Remote_Byte(*p,now);
    assert(!strcmp(reply,"[ERR]") && AnglePID.Kp==5);
    for(const char *p="[slider,SpeedKp,9]";*p;p++) Remote_Byte(*p,now);
    assert(!strcmp(reply,"[ERR]") && !SpeedPID.Kp);
    for(const char *p="[stop]";*p;p++) Remote_Byte(*p,now);
    assert(car.state==STOPPED); hold(0,1); fault("STOP");
    puts("PASS reverse stall both sides, direction, tilt, IMU, timing, debug, PWM and Bluetooth");

    // 速度增益只在松开按键的待机状态生效；超上限、负值及未开放字段均拒绝。
    prepare(343);
    assert(t.phase==LOCKED && AnglePID.Kp==5.0f && AnglePID.Kd==1.5f);
    send("[slider,SpeedKp,2]"); assert(!strcmp(reply,"[OK]") && SpeedPID.Kp==2.0f);
    send("[slider,SpeedKi,0.05]"); assert(!strcmp(reply,"[OK]") && fabsf(SpeedPID.Ki-0.05f)<0.0001f);
    send("[slider,SpeedKp,10]"); assert(!strcmp(reply,"[OK]") && SpeedPID.Kp==10.0f);
    send("[slider,SpeedKp,10.01]"); assert(!strcmp(reply,"[ERR]") && SpeedPID.Kp==10.0f);
    send("[slider,SpeedKi,2]"); assert(!strcmp(reply,"[OK]") && SpeedPID.Ki==2.0f);
    send("[slider,SpeedKi,2.01]"); assert(!strcmp(reply,"[ERR]") && SpeedPID.Ki==2.0f);
    send("[slider,SpeedKd,1]"); assert(!strcmp(reply,"[ERR]") && !SpeedPID.Kd);
    send("[slider,AngleKp,5.01]"); assert(!strcmp(reply,"[ERR]") && AnglePID.Kp==5.0f);
    // 恢复为速度 PI 的起始候选值，不重新初始化，直接走正常松键启动流程。
    send("[slider,SpeedKp,2]"); assert(!strcmp(reply,"[OK]"));
    send("[slider,SpeedKi,0.05]"); assert(!strcmp(reply,"[OK]"));
    launch();
    assert(t.phase==ACTIVE && !SpeedPID.ErrorInt && AnglePID.Target==6.0f);
    // 启动首拍按设计不接纳编码器计数；稳态窗口两轮各前进 10 个修正后计数/50 ms。
    for(int i=0;i<9;i++) step(0,-2,-2);
    assert(fabsf(t.speedL-10.0f/(44.0f*9.28f*0.05f))<0.001f);
    assert(fabsf(t.speedR-t.speedL)<0.001f);
    assert(t.speedOut<-1.0f && t.speedOut>-1.05f);
    assert(fabsf(AnglePID.Target-5.0f)<0.05f && Trial_PeakCommand()>0);
    send("[slider,SpeedKp,3]"); assert(!strcmp(reply,"[ERR]") && SpeedPID.Kp==2.0f);
    puts("PASS persisted 5/1.5 defaults, speed slider limits/freeze and forward-speed damping sign");

    // 不发送任何蓝牙命令，上电默认的 P=1、I=0.01 必须直接产生负反馈。
    prepare_mode(343,1);
    launch();
    assert(t.phase==ACTIVE && SpeedPID.Kp==1.0f && fabsf(SpeedPID.Ki-0.01f)<0.0001f);
    for(int i=0;i<9;i++) step(0,-2,-2);
    assert(t.speedL>0.489f && t.speedL<0.491f);
    assert(t.speedOut<-0.49f && t.speedOut>-0.51f);
    // 小轮速只把目标降到约 5.50°，允许被原有直立死区暂时压住而输出 0。
    assert(AnglePID.Target>5.49f && AnglePID.Target<5.51f && Trial_PeakCommand()>=0);
    puts("PASS power-on speed defaults 1.0/0.01 lower target angle without Bluetooth setup");

    // 速度环以实测编码器计数为准，并保持累计计数方向的符号。
    arm(343);
    for(int i=0;i<5;i++) step(0,-20,-20);
    // 首个窗口只有启动后的 4 拍计数，共 80 个修正后计数。
    assert(fabsf(t.speedL-80.0f/(44.0f*9.28f*0.05f))<0.001f);
    assert(t.speedL>0 && AnglePID.Target==6.0f && !t.speedOut && !SpeedPID.Out);
    puts("PASS wheel speed conversion with outer loop disabled");

    // 向前溜车应压低目标角，向后溜车应抬高目标角，且制动过程中不误报方向或堵转。
    arm(343);
    SpeedPID.Kp=2.0f;
    for(int i=0;i<35;i++) step(0,-20,-20);
    assert(t.phase==ACTIVE && t.speedL>4.89f && t.speedL<4.91f);
    assert(AnglePID.Target==2.0f && t.speedOut==-4.0f && Trial_PeakCommand()>0);
    arm(343);
    SpeedPID.Kp=2.0f;
    for(int i=0;i<35;i++) step(0,2,2);
    assert(t.phase==ACTIVE && t.speedL<-0.48f && t.speedL>-0.50f);
    assert(AnglePID.Target>6.95f && AnglePID.Target<7.0f && Trial_PeakCommand()<0);
    puts("PASS speed-loop damping sign both directions survives braking-feedback protection");

    // 仅靠积分建立补偿，正误差饱和后停止累积；轮子停转时仍由堵转保护停机。
    arm(343);
    SpeedPID.Kp=0.0f; SpeedPID.Ki=0.5f;
    for(int i=0;i<20;i++) step(0,-10,-10);
    // 首窗只含 4 拍计数，之后每窗误差 4.898 转/秒；第三次若继续积分会超过 +4°。
    assert(t.phase==ACTIVE && t.speedOut<-3.4f && t.speedOut>-3.45f);
    assert(t.speedOut>-4.0f && SpeedPID.ErrorInt<-6.7f && SpeedPID.ErrorInt>-7.0f);
    for(int i=0;i<40 && t.phase==ACTIVE;i++) step(0,0,0);
    fault("STALL L");
    puts("PASS integral-only speed trim, anti-windup at -4 deg, and stall stop while outer loop active");
    arm(244);
    AnglePID.Kp=2; AnglePID.Kd=0;
    hold(0,8);
    assert(t.pwmL==-14 && t.pwmR==-10);
    assert(Trial_PeakCommand()==-14);
    t.pwmL=12; t.pwmR=10;
    step(0,0,0);
    assert(!t.pwmL && !t.pwmR);
    step(0,0,0);
    assert(t.pwmL==-3 && t.pwmR==-3);
    arm(343);
    t.pwmL=16; t.pwmR=12;
    step(0,0,0);
    assert(t.driveL && !t.driveR && t.idleL==100 && t.idleR==50);
    puts("PASS four directional offsets, reversal and separate wheel protection");
    drive_test();
    extern void FlashTest(void (*send)(const char *),const char **reply);
    FlashTest(send,&reply);
}
