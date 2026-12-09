#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "ziegler.h"

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)

// first order + dead time: K=2, tau=10s, theta=2s
#define DT     0.01f
#define DELAY  200

typedef struct {
    float y;
    float buf[DELAY];
    int i;
} plant;

static float plant_step(plant *p, float u)
{
    float u_late = p->buf[p->i];
    p->buf[p->i] = u;
    p->i = (p->i + 1) % DELAY;
    p->y += (2 * u_late - p->y) * DT / 10;
    return p->y;
}

static void test_tune(void)
{
    plant p = {0};
    zg_tune t;
    float u = 0;
    int r;

    zg_tune_start(&t, 10, 5, 5, 0.1f, 600);
    while ((r = zg_tune_update(&t, plant_step(&p, u), DT, &u)) == ZG_RUNNING)
        ;

    // theory: ku = 4.25, tu = 7.44
    // the describing function underestimates ku on a first order plant
    printf("ku %.2f  tu %.2f\n", (double)t.ku, (double)t.tu);
    CHECK(r == ZG_DONE);
    CHECK(fabsf(t.ku - 4.25f) / 4.25f < 0.25f);
    CHECK(fabsf(t.tu - 7.44f) / 7.44f < 0.10f);

    // calling again changes nothing
    float ku = t.ku;
    for (int k = 0; k < 2000; k++)
        CHECK(zg_tune_update(&t, plant_step(&p, u), DT, &u) == ZG_DONE);
    CHECK(t.ku == ku);
}

static void test_tune_fail(void)
{
    zg_tune t;
    zg_pid pid;
    float u = 0;
    int r;

    // nothing moves
    zg_tune_start(&t, 10, 5, 5, 0.1f, 1);
    while ((r = zg_tune_update(&t, 0, DT, &u)) == ZG_RUNNING)
        ;
    CHECK(r == ZG_FAILED);
    CHECK(u == 5);

    zg_pid_init(&pid, 1, 2, 3, 0, 10);
    CHECK(!zg_tune_apply(&t, ZG_ZN, &pid));
    CHECK(pid.kp == 1 && pid.ki == 2);

    // dead plant sitting on the setpoint, the relay only sees noise
    unsigned seed = 1;
    zg_tune_start(&t, 10, 5, 5, 0.1f, 600);
    do {
        seed = seed * 1103515245 + 12345;
        float noise = (float)(seed >> 16 & 1023) / 1023 - 0.5f;
        r = zg_tune_update(&t, 10 + noise, DT, &u);
    } while (r == ZG_RUNNING);
    CHECK(r == ZG_FAILED);
}

static void test_closed_loop(void)
{
    plant p = {0};
    zg_tune t;
    zg_pid pid;
    float u = 0, y = 0, peak = 0;

    zg_tune_start(&t, 10, 5, 5, 0.1f, 600);
    while (zg_tune_update(&t, plant_step(&p, u), DT, &u) == ZG_RUNNING)
        ;

    zg_pid_init(&pid, 0, 0, 0, 0, 10);
    CHECK(zg_tune_apply(&t, ZG_TYREUS_LUYBEN, &pid));

    for (int k = 0; k < 20000; k++) {
        y = plant_step(&p, u);
        u = zg_pid_update(&pid, 15, y, DT);
        if (y > peak)
            peak = y;
    }
    printf("final %.3f  peak %.2f\n", (double)y, (double)peak);
    CHECK(fabsf(y - 15) < 0.05f);
    CHECK(peak < 17);
}

// sign -1 is a reverse acting loop, negative gains
static void test_windup(float sign)
{
    plant p = {0};
    zg_pid pid;
    float u = 0, y = 0;

    // 30 is out of reach (max is 20)
    zg_pid_init(&pid, sign, sign * 0.15f, 0, 0, 10);
    for (int k = 0; k < 10000; k++)
        u = zg_pid_update(&pid, sign * 30, sign * plant_step(&p, u), DT);
    CHECK(pid.integral < 1);

    u = zg_pid_update(&pid, sign * 15, sign * p.y, DT);
    CHECK(u < 10);

    for (int k = 0; k < 20000; k++) {
        y = plant_step(&p, u);
        u = zg_pid_update(&pid, sign * 15, sign * y, DT);
    }
    printf("windup final %.3f\n", (double)y);
    CHECK(fabsf(y - 15) < 0.05f);
}

static void test_zero_dt(void)
{
    zg_pid pid;

    zg_pid_init(&pid, 1, 0.1f, 1, 0, 10);
    CHECK(zg_pid_update(&pid, 5, 1, 0) == 4);
    CHECK(zg_pid_update(&pid, 5, 1, DT) < 4.1f);
}

int main(void)
{
    test_tune();
    test_tune_fail();
    test_closed_loop();
    test_windup(1);
    test_windup(-1);
    test_zero_dt();
    puts("ok");
    return 0;
}
