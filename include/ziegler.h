#ifndef ZIEGLER_H
#define ZIEGLER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp, ki, kd;
    float out_min, out_max;
    float d_filter;

    float integral;
    float last_pv;
    float d;
    bool started;
} zg_pid;

void zg_pid_init(zg_pid *pid, float kp, float ki, float kd, float out_min, float out_max);
void zg_pid_reset(zg_pid *pid);
float zg_pid_update(zg_pid *pid, float sp, float pv, float dt);

enum { ZG_RUNNING, ZG_DONE, ZG_FAILED };

typedef enum {
    ZG_ZN,
    ZG_ZN_PI,
    ZG_TYREUS_LUYBEN,
    ZG_NO_OVERSHOOT,
} zg_rule;

typedef struct {
    float sp, center, step, hyst;
    float timeout;
    float ku, tu;

    uint32_t ticks, last_switch;
    uint32_t sum_period, shortest, longest;
    float min, max;
    float sum_amp;
    int cycles, state;
    bool high;
} zg_tune;

void zg_tune_start(zg_tune *t, float sp, float center, float step, float hyst, float timeout);
int zg_tune_update(zg_tune *t, float pv, float dt, float *out);
bool zg_tune_apply(const zg_tune *t, zg_rule rule, zg_pid *pid);

#ifdef __cplusplus
}
#endif

#endif
