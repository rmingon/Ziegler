#include "ziegler.h"

static float clamp(float x, float lo, float hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}

void zg_pid_init(zg_pid *pid, float kp, float ki, float kd, float out_min, float out_max)
{
    *pid = (zg_pid){ .kp = kp, .ki = ki, .kd = kd, .out_min = out_min, .out_max = out_max };
}

void zg_pid_reset(zg_pid *pid)
{
    pid->integral = 0;
    pid->d = 0;
    pid->started = false;
}

float zg_pid_update(zg_pid *pid, float sp, float pv, float dt)
{
    float err = sp - pv;

    if (!pid->started) {
        pid->last_pv = pv;
        pid->started = true;
    }

    // derivative on measurement, no kick on setpoint change
    float d = (pid->last_pv - pv) / dt;
    pid->last_pv = pv;
    pid->d += (d - pid->d) * dt / (pid->d_filter + dt);

    float i = pid->integral + pid->ki * err * dt;
    float out = pid->kp * err + i + pid->kd * pid->d;

    if (out > pid->out_max) {
        out = pid->out_max;
        if (err < 0)
            pid->integral = i;
    } else if (out < pid->out_min) {
        out = pid->out_min;
        if (err > 0)
            pid->integral = i;
    } else {
        pid->integral = i;
    }
    pid->integral = clamp(pid->integral, pid->out_min, pid->out_max);

    return out;
}
