#pragma once
#include <stdint.h>

void Settings_Load(void);
int Settings_Save(void);
int Settings_Set(const char *name, float value);

// 两页各放一条记录。实板和电脑测试分别实现这两个接口。
enum { RECORD_BYTES=32 };
void SettingsFlash_Read(unsigned page, void *record);
int SettingsFlash_Write(unsigned page, const void *record);
