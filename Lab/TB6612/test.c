#include <assert.h>
#include <stdio.h>
#include "Bench.h"

static Bench b;
static uint32_t t;
static void Hold(int key, unsigned ms)
{
    for (unsigned i = 0; i < ms; i++) Bench_Step(&b, ++t, key, 0);
}
static void Unlock(void)
{
    Hold(0, 120);
    Hold(SELECT_KEY, 1100);
    assert(b.state == WAIT_RELEASE);
    Hold(0, 100);
    assert(b.state == READY_TO_TEST && !b.reversed);
}
int main(void)
{
    Hold(SELECT_KEY, 1500);
    assert(b.state == LOCKED);
    Hold(0, 100);
    Hold(LEFT_KEY, 1500);
    assert(b.state == LOCKED);
    Unlock();
    Hold(LEFT_KEY, 100);
    assert(b.state == TEST_LEFT);
    Hold(0, 1);
    assert(b.state == READY_TO_TEST);
    Hold(LEFT_KEY, 200);
    assert(b.state == READY_TO_TEST);
    Hold(0, 100);
    Hold(SELECT_KEY, 200);
    Hold(0, 100);
    assert(b.reversed);
    Hold(RIGHT_KEY, 3030);
    assert(b.state == TEST_RIGHT && b.reversed);
    Hold(RIGHT_KEY, 1);
    assert(b.state == READY_TO_TEST);
    Hold(RIGHT_KEY, 3500);
    assert(b.state == READY_TO_TEST);
    Hold(0, 100);
    Hold(LEFT_KEY, 100);
    Hold(LEFT_KEY | STOP_KEY, 1);
    assert(b.state == LOCKED);
    Unlock();
    Hold(LEFT_KEY | RIGHT_KEY, 1);
    assert(b.state == LOCKED);
    Unlock();
    Hold(0, 30100);
    assert(b.state == LOCKED);
    t = UINT32_MAX - 1600u;
    Unlock();
    Hold(LEFT_KEY, 1000);
    assert(b.state == TEST_LEFT);
    Bench_Step(&b, ++t, LEFT_KEY, 1);
    assert(b.state == LOCKED);
    puts("PASS lock, release, polarity, timeout, anti-repeat, stop, multi-key, idle, tick wrap, debug");
}
