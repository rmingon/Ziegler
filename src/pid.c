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
    if (dt > 0) {
        float d = (pid->last_pv - pv) / dt;
        pid->last_pv = pv;
        pid->d += (d - pid->d) * dt / (pid->d_filter + dt);
    }

    float di = pid->ki * err * dt;
    float out = pid->kp * err + pid->integral + di + pid->kd * pid->d;

    // no integration further into saturation
    if ((out > pid->out_max && di > 0) || (out < pid->out_min && di < 0))
        di = 0;
    pid->integral = clamp(pid->integral + di, pid->out_min, pid->out_max);

    return clamp(out, pid->out_min, pid->out_max);
}
