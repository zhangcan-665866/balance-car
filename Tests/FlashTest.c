#include "Settings.h"
#include "Trial.h"
#include "Remote.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

// 模拟 Flash 独立于 RAM，Trial_Init 代表重新上电。
static unsigned char pages[2][RECORD_BYTES];
static unsigned writes, bytesToWrite=RECORD_BYTES;
static int badReadback;
void SettingsFlash_Read(unsigned page,void *record)
{
    assert(page<2);
    memcpy(record,pages[page],RECORD_BYTES);
}
int SettingsFlash_Write(unsigned page,const void *record)
{
    assert(page<2 && t.phase==LOCKED && !t.pwmL && !t.pwmR);
    writes++;
    memset(pages[page],0xFF,RECORD_BYTES);
    memcpy(pages[page],record,bytesToWrite);
    if(badReadback) pages[page][8]^=1;
    return bytesToWrite==RECORD_BYTES;
}

static void Boot(void)
{
    Trial_Init();
    assert(t.phase==CHECK && !t.pwmL && !t.pwmR);
    const Sample s={.ax=343,.az=2048};
    for(unsigned i=1;i<=160;i++) Trial_Step(&s,i*10,10,0,0,0,0);
    assert(t.phase==LOCKED && !t.pwmL && !t.pwmR);
}
void FlashTest(void (*send)(const char *),const char **reply)
{
    memset(pages,0xFF,sizeof pages);
    Boot();
    send("[slider,AngleKp,4]");
    Boot();
    assert(AnglePID.Kp==5 && !writes);
    send("[slider,AngleKp,4][slider,AngleKd,2][slider,SpeedKp,0.5][slider,SpeedKi,0.125]");
    send("[save,1]"); assert(!strcmp(*reply,"[ERR]") && !writes);
    send("[save]"); assert(!strcmp(*reply,"[OK]") && writes==1);
    Boot();
    assert(AnglePID.Kp==4 && AnglePID.Kd==2 && SpeedPID.Kp==0.5f && SpeedPID.Ki==0.125f);
    send("[save]"); assert(!strcmp(*reply,"[OK]") && writes==1);
    send("[slider,AngleKp,3]");
    t.lastKey=K1; send("[save]"); assert(!strcmp(*reply,"[ERR]") && writes==1);
    t.lastKey=0;
    for(unsigned phase=CHECK;phase<=FINISHED;phase++) {
        if(phase==LOCKED) continue;
        t.phase=phase;
        send("[save]"); assert(!strcmp(*reply,"[ERR]") && writes==1);
    }
    t.phase=LOCKED;
    for(bytesToWrite=0;bytesToWrite<RECORD_BYTES;bytesToWrite+=2) {
        send("[slider,AngleKp,3][save]"); assert(!strcmp(*reply,"[ERR]"));
        Boot(); assert(AnglePID.Kp==4);
    }
    badReadback=1;
    send("[slider,AngleKp,3][save]"); assert(!strcmp(*reply,"[ERR]"));
    badReadback=0;
    Boot(); assert(AnglePID.Kp==4);
    send("[slider,AngleKp,3][save]"); assert(!strcmp(*reply,"[OK]"));
    Boot(); assert(AnglePID.Kp==3);
    send("[slider,AngleKp,2][save]");
    Boot(); assert(AnglePID.Kp==2);
    pages[0][8]^=1;
    Boot(); assert(AnglePID.Kp==3);
    pages[1][8]^=1;
    Boot(); assert(AnglePID.Kp==5 && AnglePID.Kd==1.5f && SpeedPID.Kp==1 && SpeedPID.Ki==0.01f);
    puts("PASS [save] reboot, no-op, interlocks, interrupted writes, readback and CRC fallback");
}
