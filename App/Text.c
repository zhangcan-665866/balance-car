// 文本格式化模块（浮点数/显示/串口）：将数值转成两位小数并追加到文本缓冲区。
/* 末尾追加两位小数。OLED 和蓝牙都调用它，避免把完整浮点 printf 链接进固件。 */
#include "Text.h"
#include <string.h>
#include <math.h>

void Text_Add(char *line, size_t capacity, float value)
{
    size_t n = strlen(line);
    if (!isfinite(value) || value < -99999 || value > 99999) {
        if (n + 1 < capacity) strcpy(line + n, "?");
        return;
    }
    unsigned scaled = (unsigned)(fabsf(value) * 100 + 0.5f);
    unsigned whole = scaled / 100;
    char rev[6]; // 取余得到的数字顺序是从个位到最高位
    unsigned digits = 0;
    do {
        rev[digits++] = '0' + whole % 10;
        whole /= 10;
    } while (whole);
    if (n + digits + 3 + (value < 0) >= capacity) return;
    if (value < 0) line[n++] = '-';
    while (digits) line[n++] = rev[--digits];
    line[n++] = '.';
    line[n++] = '0' + (scaled / 10) % 10;
    line[n++] = '0' + scaled % 10;
    line[n] = 0;
}
