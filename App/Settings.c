// 参数配置模块（PID参数/范围检查/Flash存储/CRC校验）：管理参数设置、保存与加载。
#include "Settings.h"
#include "Trial.h"
#include "Config.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

// 蓝牙和开机校验共用同一张表。修改存储顺序或含义时升级格式标识。
static const struct { const char *name; float *field; float max; } item[] = {
    {"AngleKp",&AnglePID.Kp,SETTING_ANGLE_KP_MAX}, {"AngleKd",&AnglePID.Kd,SETTING_ANGLE_KD_MAX},
    {"SpeedKp",&SpeedPID.Kp,SETTING_SPEED_KP_MAX}, {"SpeedKi",&SpeedPID.Ki,SETTING_SPEED_KI_MAX}
};
enum { COUNT=sizeof item/sizeof item[0], FORMAT=0x52345001u };
typedef struct {
    uint32_t format, sequence;
    float gain[COUNT];
    uint32_t crc, commit;
} Record;
_Static_assert(sizeof(Record)==RECORD_BYTES, "Check PID storage format");

static int Editable(void)
{
    return t.phase==LOCKED && !t.lastKey && !t.pwmL && !t.pwmR &&
           car.calibrated && car.state==CONFIG_REQUIRED;
}
static int InRange(unsigned i, float v)
{
    return isfinite(v) && v>=0 && v<=item[i].max;
}
int Settings_Set(const char *name, float value)
{
    if(!Editable()) return 0;
    for(unsigned i=0;i<COUNT;i++) {
        if(strcmp(name,item[i].name)) continue;
        if(!InRange(i,value)) return 0;
        *item[i].field=value;
        return 1;
    }
    return 0;
}

// CRC32 用于发现存储错误，覆盖格式、序号和四个增益。
static uint32_t Checksum(const Record *r)
{
    const unsigned char *bytes=(const unsigned char *)r;
    uint32_t crc=UINT32_MAX;
    for(unsigned i=0;i<offsetof(Record,crc);i++) {
        crc^=bytes[i];
        for(int bit=0;bit<8;bit++)
            crc=(crc>>1)^((crc&1u)?0xEDB88320u:0u);
    }
    return ~crc;
}
static int Valid(const Record *r)
{
    if(r->format!=FORMAT || r->commit!=0xA55A3CC3u || r->crc!=Checksum(r)) return 0;
    for(unsigned i=0;i<COUNT;i++) if(!InRange(i,r->gain[i])) return 0;
    return 1;
}
static int Latest(Record *latest)
{
    int slot=-1;
    for(int page=0;page<2;page++) {
        Record r;
        SettingsFlash_Read(page,&r);
        if(!Valid(&r)) continue;
        // 无符号差值允许序号从 UINT32_MAX 回到 0。
        if(slot<0 || r.sequence-latest->sequence<0x80000000u) {
            *latest=r;
            slot=page;
        }
    }
    return slot;
}
void Settings_Load(void)
{
    Record saved;
    if(Latest(&saved)<0) return; // 两页都无效，保留 Trial_Init 设置的默认值。
    for(unsigned i=0;i<COUNT;i++) *item[i].field=saved.gain[i];
}
int Settings_Save(void)
{
    if(!Editable()) return 0;
    Record old, next={.format=FORMAT,.commit=0xA55A3CC3u};
    for(unsigned i=0;i<COUNT;i++) {
        next.gain[i]=*item[i].field;
        if(!InRange(i,next.gain[i])) return 0;
    }
    int page=Latest(&old);
    if(page>=0) {
        if(!memcmp(old.gain,next.gain,sizeof next.gain)) return 1;
        next.sequence=old.sequence+1u;
    }
    next.crc=Checksum(&next);
    unsigned dest=page==0?1:0;
    if(!SettingsFlash_Write(dest,&next)) return 0;
    SettingsFlash_Read(dest,&old);
    return Valid(&old) && !memcmp(&old,&next,sizeof next);
}
