#include "Sim.h"
#include "Config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t now;
static char screen[8][22];
#ifdef R4_PD_TUNE
#include "Remote.h"
static char reply[96];
void Serial_Send(const char *s)
{
    assert(strlen(s)<sizeof reply);
    strcpy(reply,s);
}
static void Send(const char *msg, const char *expected)
{
    reply[0]=0;
    while (*msg) Remote_Byte((uint8_t)*msg++, now);
    assert(!strcmp(reply,expected));
}
#endif

static void Step(const Sample *s, uint32_t dt)
{
    now += dt;
    Sim_Update(s, now, dt);
    assert(!car.verified && car.state != RUNNING && !car.leftPWM && !car.rightPWM);
    assert(sim.left == sim.right && abs(sim.left) <= PWM_LIMIT);
    Sim_Screen(screen);
    assert(!strcmp(screen[7], "MOTOR LOCKED"));
    if (!sim.valid) assert(!sim.left && !sim.right && !screen[1][0]);
}

static void Calibrate(float degrees)
{
    float rad = -PITCH_SIGN * (degrees + PITCH_ZERO_DEG) / 57.29578f;
    Sample s = {.ax = lroundf(2048*sinf(rad)), .az = lroundf(2048*cosf(rad)), .gy = 16};
    Sim_Key(2);
    for (int i=0; i<99; ++i) { Step(&s,10); assert(!sim.valid); }
    Step(&s,10);
    assert(sim.valid && fabsf(angle-degrees)<0.03f);
}

int main(void)
{
#ifndef R4_PD_TUNE
    float ki = AnglePID.Ki;
#endif
    Sim_Init();
    assert(!AnglePID.Ki);
    Calibrate(3);
    assert(sim.left > 0 && !strcmp(screen[5],"FORWARD"));
    printf("Forward %.2f -> %d/%d\n", angle, sim.left, sim.right);
    Calibrate(-3);
    assert(sim.left < 0 && !strcmp(screen[5],"BACKWARD"));
    printf("Backward %.2f -> %d/%d\n", angle, sim.left, sim.right);
    Calibrate(0);
    assert(abs(sim.left) <= AnglePID.OutOffset);
    Sample level = {.ax=125, .az=2044, .gy=16};
    for (int i=0;i<200;i++) { Sim_Key(1); Step(&level,10); }
    assert(AnglePID.ErrorInt == 0);
    Sample moving = level;
    moving.gy -= 1638;
    Step(&moving,10);
    assert(sim.left > 0);
#ifdef R4_PD_TUNE
    assert(AnglePID.Kp==2 && !AnglePID.Kd);
    Send("[slider,AngleKp,2.5]","[OK]");
    Send("[slider,AngleKd,0.75]","[OK]");
    Send("[slider,AngleKi,1]","[ERR]");
    Send("[slider,AngleKp,nan]","[ERR]");
    Send("[slider,AngleKd,-2]","[ERR]");
    Send("[slider,SpeedKp,9]","[ERR]");
    assert(AnglePID.Kp==2.5f && AnglePID.Kd==0.75f && !AnglePID.Ki);
    Calibrate(3);
    assert(strstr(screen[2],"Kp 2.50 Kd 0.75") && sim.left==10);
    Send("[key,Plot,1]","[OK]");
    Sim_Plot();
    assert(!strncmp(reply,"[plot,",6) && strstr(reply,",10.00,10.00]"));
    Sim_Key(3);
    assert(!car.plot && !AnglePID.Ki);
    Send("[stop]","[OK]");
    assert(car.state==STOPPED);
    puts("PASS Bluetooth PD tuning, OLED, plot, stop, invalid commands");
#else
    Sim_Key(3);
    Step(&level,10);
    assert(sim.fullPID && AnglePID.Ki == ki && AnglePID.ErrorInt < 0);
    Sim_Key(3);
    Step(&level,10);
    assert(!sim.fullPID && !AnglePID.Ki && AnglePID.ErrorInt == 0);
#endif
    Sim_Key(4);
    Sim_Key(1);
    Sim_Key(3);
    Step(&level,10);
    assert(!sim.valid && sim.paused && !strcmp(screen[2],"STOP"));
    Calibrate(4);
    Step(NULL,10);
    assert(!sim.valid && !strcmp(screen[2],"IMU LOST"));
    for (int i=0;i<100;i++) Step(&level,10);
    assert(sim.valid);
    Step(&level,21);
    assert(!sim.valid && car.state == TIMING_FAULT);
    Calibrate(0);
    moving.gy = 32000;
    for (int i=0;i<5;++i) Step(&moving,10);
    assert(!sim.valid && car.state == FALLEN);
    puts("PASS calibration, direction, return, PD/PID, stop, IMU loss, timeout, tilt, real PWM zero");
}
