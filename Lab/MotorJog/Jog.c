#include "Jog.h"
#include "Config.h"
#include <stdlib.h>

// 普通停机后也要重新解锁。反馈故障锁存至断电检查并重启。
static void Stop(Jog *j, uint32_t now, int reason)
{
    j->leftPWM = j->rightPWM = 0;
    j->mode = reason >= NO_TICKS ? J_FAULT : J_LOCK;
    j->reason = reason;
    j->canPress = 0;
    j->stopped = now;
}

static void Pulse(Jog *j, uint32_t now, unsigned keys, int32_t dl, int32_t dr)
{
    int left = j->mode == J_LEFT;
    uint32_t elapsed = now - j->start;
    j->left += dl;
    j->right += dr;
    int32_t count = left ? j->left : j->right;
    int32_t other = left ? j->right : j->left;
    if (left ? dl : dr) j->lastEdge = now;
    int why = FIRST;
    if (abs(dl) > 12 || abs(dr) > 12 || abs(count) > 180) why = TOO_FAST;
    else if (abs(other) >= 3) why = WRONG_WHEEL;
    else if ((j->reverse ? -count : count) <= -3) why = WRONG_DIR;
    else if ((elapsed >= START_MS && abs(count) < 3) ||
             (abs(count) >= 3 && now - j->lastEdge >= GAP_MS)) why = NO_TICKS;
    else if (keys != (left ? SW_LEFT : SW_RIGHT)) why = RELEASED;
    else if (elapsed >= JOG_MS) why = DONE;
    if (why != FIRST) {
        Stop(j, now, why);
        return;
    }

    // 从 1% 起，每 4 ms 加 1%，没有反馈时不再加力、也不会重试。
    int duty = 1 + (int)(elapsed / 4u);
    if (duty > JOG_MAX) duty = JOG_MAX;
    if (j->reverse) duty = -duty;
    j->leftPWM = left ? duty : 0;
    j->rightPWM = left ? 0 : duty;
}

void Jog_Step(Jog *j, uint32_t now, uint32_t dt, unsigned keys,
              int debug, int16_t dl, int16_t dr)
{
    j->leftPWM = j->rightPWM = 0;
    if (j->mode == J_FAULT) return;
    if (debug || (keys & SW_STOP) || (keys & (keys - 1u))) {
        Stop(j, now, debug ? DEBUG_STOP : USER_STOP);
        return;
    }
    if (keys != j->lastKey) {
        j->changed = now;
        j->lastKey = keys;
    }
    int32_t l = dl * LEFT_ENC_SIGN, r = dr * RIGHT_ENC_SIGN;
    if (dl || dr) j->lastMotion = now;
    if (j->mode == J_LEFT || j->mode == J_RIGHT) {
        if (dt > 3) Stop(j, now, TIMING);
        else Pulse(j, now, keys, l, r);
        return;
    }
    if (j->checked != 3) {
        // 每次开机都要在电机未通电时，手动转动左右轮各至少 8 个计数。
        if (!(j->checked & 1)) {
            j->left += l;
            if (abs(j->left) >= 8) j->checked |= 1;
        }
        if (!(j->checked & 2)) {
            j->right += r;
            if (abs(j->right) >= 8) j->checked |= 2;
        }
        j->canPress = 0;
        j->changed = now;
        if (j->checked == 3) j->left = j->right = 0;
        return;
    }
    if (j->mode != J_LOCK && ((dl || dr) || now - j->start >= 10000u)) {
        Stop(j, now, (dl || dr) ? MOVING : IDLE);
        return;
    }
    uint32_t held = now - j->changed;
    if (!keys) {
        if (held >= 100u) {
            j->canPress = 1;
            if (j->mode == J_RELEASE) j->mode = J_READY;
        }
        return;
    }
    if (!j->canPress || held < 35u) return;
    if (j->mode == J_LOCK) {
        if (keys != SW_SELECT || now - j->lastMotion < 500u) {
            j->canPress = 0;
        } else if (held >= 1200u && now - j->stopped >= 2000u) {
            j->mode = J_RELEASE;
            j->start = now;
            j->canPress = j->reverse = 0;
        }
        return;
    }
    if (j->mode != J_READY) return;
    j->canPress = 0;
    if (keys == SW_SELECT) {
        j->reverse ^= 1;
        return;
    }
    if (keys != SW_LEFT && keys != SW_RIGHT) {
        Stop(j, now, USER_STOP);
        return;
    }
    j->wheel = keys;
    j->mode = keys == SW_LEFT ? J_LEFT : J_RIGHT;
    j->start = j->lastEdge = now;
    j->left = j->right = 0;
    Pulse(j, now, keys, 0, 0);
}
