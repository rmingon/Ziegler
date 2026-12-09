# Ziegler

![ci](https://github.com/rmingon/Ziegler/actions/workflows/ci.yml/badge.svg)

PID auto-tuning for microcontrollers, in plain C. No malloc, single precision, two source files.

The controller runs a short relay experiment on the real plant, measures its ultimate gain and period, and derives the PID gains from them.

![drone](docs/drone.gif)

## Method

Relay feedback (Åström & Hägglund, 1984). The PID is replaced by an on/off relay of amplitude $d$ around the setpoint. Any plant whose phase reaches −180° settles into a limit cycle of amplitude $a$ and period $T_u$.

From the describing function of the relay, $N(a) = \frac{4d}{\pi a}$, the oscillation sits where $G(j\omega_u) = -1/N(a)$, hence:

$$K_u = \frac{4d}{\pi\sqrt{a^2-\varepsilon^2}} \qquad T_u = \frac{2\pi}{\omega_u}$$

where $\varepsilon$ is the relay hysteresis, needed so that sensor noise does not make it chatter. Two cycles are dropped, four are averaged. If their periods differ by more than 20 %, the relay is chattering on noise and the tune fails.

The gains then come from classic tables ($k_i = k_p/T_i$, $k_d = k_p T_d$):

| rule | $k_p / K_u$ | $T_i / T_u$ | $T_d / T_u$ |
|---|---|---|---|
| `ZG_ZN` Ziegler-Nichols | 0.6 | 0.5 | 0.125 |
| `ZG_ZN_PI` | 0.45 | 0.83 | – |
| `ZG_TYREUS_LUYBEN` | 0.45 | 2.2 | 0.159 |
| `ZG_NO_OVERSHOOT` | 0.2 | 0.5 | 0.33 |

The PID itself uses derivative on measurement with a first order filter ($T_d/10$), and conditional integration as anti-windup.

## Heater

A heating element on an aluminium block, read by a thermistor with 2 s of transport delay. Starts with a badly tuned PID, learns, then handles a setpoint step and a +60 % heat loss.

![heater](docs/heater.gif)

![heater](docs/heater.png)

## How good is the estimate

Both plants are linear, so the exact ultimate point can be computed from their transfer function and compared to what the relay measured.

| plant | $K_u$ relay | $K_u$ exact | $T_u$ relay | $T_u$ exact |
|---|---|---|---|---|
| heater | 14.5 | 17.1 | 63.8 s | 55.3 s |
| drone roll rate | 1.22 | 1.77 | 212 ms | 178 ms |

The relay underestimates $K_u$: the describing function only keeps the first harmonic, and the hysteresis adds phase lag. The error goes toward softer gains, which is the safe side.

![relay](docs/relay.png)

Left, the experiment on the heater. Right, the hysteresis trade-off: below the noise level the relay chatters, above it the bias grows. Just above the noise, around 1.5 to 2 σ, is a good spot.

## Choosing a rule

Same experiment, four rules, setpoint step from 80 to 120 °C.

![rules](docs/rules.png)

## Usage

```c
#include "ziegler.h"

zg_pid pid;
zg_tune tune;
bool tuning = true;

void setup(void)
{
    zg_pid_init(&pid, 0, 0, 0, 0, 100);
    // setpoint, relay center, amplitude, hysteresis, timeout (s)
    zg_tune_start(&tune, 80, 50, 50, 0.3f, 1800);
}

void loop(float dt)
{
    float temp = read_temp(), out;

    if (tuning) {
        int r = zg_tune_update(&tune, temp, dt, &out);
        if (r == ZG_DONE)
            zg_tune_apply(&tune, ZG_ZN, &pid);
        tuning = r == ZG_RUNNING;
    } else {
        out = zg_pid_update(&pid, 80, temp, dt);
    }
    set_heater(out);
}
```

`zg_tune_update` returns `ZG_FAILED` on timeout or noise chatter, with the output back at the relay center. Here the PID keeps its zero gains and the heater stays off.

Works as is with CMake, and as an ESP-IDF component (drop the repo in `components/`).

## Build and reproduce

```sh
cmake -B build && cmake --build build && ctest --test-dir build

pip install matplotlib numpy
python3 sim/heater.py
python3 sim/drone.py
python3 sim/science.py
```

The simulations load the C library through ctypes, so every curve comes from the same code that runs on the MCU.

| model | dynamics |
|---|---|
| heater | $\dot T_h = (1.8u - T_h + T_b)/15$, $\dot T_b = (T_h - T_b - (T_b - T_a))/120$, sensor lag 4 s, delay 2 s |
| drone | $\dot\omega = 60\,\tau - 0.5\,\omega$, motor lag 80 ms, delay 10 ms, angle loop $\omega_{sp} = 6(\varphi_{sp} - \varphi)$ |

## References

- J. G. Ziegler, N. B. Nichols, *Optimum settings for automatic controllers*, Trans. ASME, 1942
- K. J. Åström, T. Hägglund, *Automatic tuning of simple regulators with specifications on phase and amplitude margins*, Automatica, 1984
- B. D. Tyreus, W. L. Luyben, *Tuning PI controllers for integrator/dead time processes*, Ind. Eng. Chem. Res., 1992

## License

MIT
