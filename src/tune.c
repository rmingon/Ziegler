#include <math.h>
#include "ziegler.h"

#define PI      3.14159265f
#define WARMUP  2
#define CYCLES  4

// kp/ku, ti/tu, td/tu
static const float rules[][3] = {
    [ZG_ZN]            = { 0.6f,  0.5f,  0.125f },
    [ZG_ZN_PI]         = { 0.45f, 0.83f, 0.0f },
    [ZG_TYREUS_LUYBEN] = { 0.45f, 2.2f,  0.159f },
    [ZG_NO_OVERSHOOT]  = { 0.2f,  0.5f,  0.33f },
};

void zg_tune_start(zg_tune *t, float sp, float center, float step, float hyst)
{
    *t = (zg_tune){ .sp = sp, .center = center, .step = step, .hyst = hyst, .last_switch = -1 };
}

int zg_tune_update(zg_tune *t, float pv, float dt, float *out)
{
    if (t->time == 0)
        t->high = pv < t->sp;
    t->time += dt;

    if (pv > t->max)
        t->max = pv;
    if (pv < t->min)
        t->min = pv;

    if (t->high && pv > t->sp + t->hyst) {
        t->high = false;
    } else if (!t->high && pv < t->sp - t->hyst) {
        t->high = true;
        if (t->last_switch >= 0 && ++t->cycles > WARMUP) {
            t->sum_amp += (t->max - t->min) / 2;
            t->sum_period += t->time - t->last_switch;
        }
        t->last_switch = t->time;
        t->min = t->max = pv;
    }

    *out = t->center + (t->high ? t->step : -t->step);

    if (t->cycles >= WARMUP + CYCLES) {
        float a = t->sum_amp / CYCLES;
        if (a <= t->hyst)
            return ZG_FAILED;
        t->ku = 4 * t->step / (PI * sqrtf(a * a - t->hyst * t->hyst));
        t->tu = t->sum_period / CYCLES;
        return ZG_DONE;
    }
    if (t->timeout > 0 && t->time > t->timeout)
        return ZG_FAILED;

    return ZG_RUNNING;
}

void zg_tune_apply(const zg_tune *t, zg_rule rule, zg_pid *pid)
{
    float kp = rules[rule][0] * t->ku;

    float td = rules[rule][2] * t->tu;

    pid->kp = kp;
    pid->ki = kp / (rules[rule][1] * t->tu);
    pid->kd = kp * td;
    pid->d_filter = td / 10;

    zg_pid_reset(pid);
    pid->integral = t->center;
}
