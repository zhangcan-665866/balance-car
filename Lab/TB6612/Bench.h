#pragma once
#include <stdint.h>

/* 独立的空载电压测试。两台电机的六针插头必须拔掉。
 * 按键用位掩码表示，能识别同时按下的任意组合。 */
enum { LEFT_KEY = 1, RIGHT_KEY = 2, SELECT_KEY = 4, STOP_KEY = 8 };
enum { LOCKED, WAIT_RELEASE, READY_TO_TEST, TEST_LEFT, TEST_RIGHT };
typedef struct {
    uint8_t state, reversed, lastKeys, released;
    uint32_t changed, started, armed;
} Bench;

static inline void Bench_Step(Bench *b, uint32_t now, uint8_t keys, int blocked)
{
    if (blocked || (keys & STOP_KEY) || (keys & (keys - 1))) {
        *b = (Bench){.changed = now};
        return;
    }
    if (b->lastKeys != keys) {
        b->lastKeys = keys;
        b->changed = now;
    }
    uint32_t held = now - b->changed;
    if (b->state == TEST_LEFT || b->state == TEST_RIGHT) {
        uint8_t expected = b->state == TEST_LEFT ? LEFT_KEY : RIGHT_KEY;
        // 释放时立即停，不等待消抖。超时后必须松手才能再触发。
        if (keys != expected || now - b->started >= 3000u) {
            b->state = READY_TO_TEST;
            b->armed = now;
            b->released = 0;
        }
        return;
    }
    if (b->state == READY_TO_TEST && now - b->armed >= 30000u) {
        *b = (Bench){.changed = now};
        return;
    }
    if (!keys) {
        if (held >= 80u) {
            b->released = 1;
            if (b->state == WAIT_RELEASE) {
                b->state = READY_TO_TEST;
                b->armed = now;
            }
        }
        return;
    }
    if (!b->released || held < 30u) return;
    if (b->state == LOCKED && keys == SELECT_KEY && held >= 1000u) {
        b->state = WAIT_RELEASE;
        b->released = 0;
    } else if (b->state == READY_TO_TEST) {
        b->released = 0;
        b->armed = now;
        if (keys == SELECT_KEY) b->reversed ^= 1;
        else {
            b->state = keys == LEFT_KEY ? TEST_LEFT : TEST_RIGHT;
            b->started = now;
        }
    }
}
