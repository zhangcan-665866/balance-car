#pragma once
#include <stdint.h>
void Remote_Byte(uint8_t byte, uint32_t now);
void Remote_Clear(void);
void Remote_SendPlot(void);
void Serial_Send(const char *text);
