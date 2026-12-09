# Ziegler

![ci](https://github.com/rmingon/Ziegler/actions/workflows/ci.yml/badge.svg)

PID auto-tuning for microcontrollers, in plain C. Two source files, no malloc, single precision floats.

The PID is swapped for a relay during a few oscillations. Their amplitude and period give the ultimate gain and period of the plant, and the PID gains follow.

![drone](docs/drone.gif)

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

Works as is with CMake, as an ESP-IDF component (drop the repo in `components/`) and as an Arduino library (search for Ziegler in the Library Manager, then File > Examples > Ziegler > Heater). On an Uno the example takes 7 kB of flash and 336 bytes of RAM.

## How it works

Relay feedback (Åström & Hägglund, 1984). An on/off relay of amplitude $d$ drives the plant around the setpoint. Any plant whose phase reaches −180° settles into a limit cycle of amplitude $a$ and period $T_u$.

From the describing function of the relay, $N(a) = \frac{4d}{\pi a}$, the oscillation sits where $G(j\omega_u) = -1/N(a)$, hence:

$$K_u = \frac{4d}{\pi\sqrt{a^2-\varepsilon^2}} \qquad T_u = \frac{2\pi}{\omega_u}$$

where $\varepsilon$ is the relay hysteresis, needed so that sensor noise does not make it chatter. Two cycles are dropped, four are averaged. If their periods differ by more than 20 %, the relay is chattering on noise and the tune fails.

The gains then come from classic tables ($k_i = k_p/T_i$, $k_d = k_p T_d$):

| rule | $k_p / K_u$ | $T_i / T_u$ | $T_d / T_u$ |
|---|---|---|---|
| `ZG_ZN` Ziegler-Nichols | 0.6 | 0.5 | 0.125 |
| `ZG_ZN_PI` | 0.45 | 0.83 | 0 |
| `ZG_TYREUS_LUYBEN` | 0.45 | 2.2 | 0.159 |
| `ZG_NO_OVERSHOOT` | 0.2 | 0.5 | 0.33 |

The PID itself uses derivative on measurement with a first order filter ($T_d/10$), and conditional integration as anti-windup.

## Heater

A 10 W resistor bolted on the end of a stainless steel bar, with a thermistor 12 mm further. The bar is simulated cell by cell, so the lag the controller fights is the heat travelling through the steel.

![heater](docs/heater.gif)

The first PID is badly tuned and hunts between 95 and 108 °C around a 100 °C setpoint. The relay then takes under six minutes to measure the bar. With the new gains, the step to 140 °C overshoots by 1 °C, and a fan that multiplies the air losses by 2.5 costs 2 °C before it is absorbed.

| | $k_p$ | $k_i$ | $k_d$ |
|---|---|---|---|
| before | 3.0 | 0.40 | 0 |
| after (Ziegler-Nichols) | 20.6 | 0.84 | 126 |

![heater](docs/heater.png)

The fuzz on the power is the derivative term amplifying 0.03 °C of sensor noise. It is harmless on a heater. Use `ZG_ZN_PI` where it is not.

## Drone

Roll axis of a quadcopter. The relay runs on the inner rate loop while the drone hovers, and the same 25° roll sequence is played before and after. The tuned loop then takes a gust.

![drone](docs/drone.png)

## How good is the estimate

Both plants are linear, so the exact ultimate point can be computed from their transfer function and compared to what the relay measured.

| plant | $K_u$ relay | $K_u$ exact | $T_u$ relay | $T_u$ exact |
|---|---|---|---|---|
| heater | 34.4 | 40.3 | 48.9 s | 42.0 s |
| drone roll rate | 1.22 | 1.77 | 212 ms | 178 ms |

The relay underestimates $K_u$: the describing function only keeps the first harmonic, and the hysteresis adds phase lag. The error goes toward softer gains, which is the safe side.

![relay](docs/relay.png)

Left, the experiment on the heater. Right, the hysteresis trade-off: below the noise level the relay chatters and most tunes are rejected, above it the bias grows. Around twice the noise is a good spot.

## Choosing a rule

Same experiment, four rules, setpoint step from 100 to 140 °C.

![rules](docs/rules.png)

The heater is saturated for most of the climb, so the rules only differ at the end. The so-called no overshoot rule overshoots the most here: its low $k_p$ lets go of full power 13 °C short of the target, and the integral fills up over the rest of the climb.

## Things to know

- The plant must have enough lag or dead time to oscillate. A pure first order plant just follows the hysteresis and the result means nothing.
- Both relay levels must be able to cross the setpoint, `center + step` above it and `center - step` below. Otherwise the tune ends on the timeout.
- The oscillation is real. On the heater it is about 4 °C peak to peak, so pick `step` for what the plant tolerates.
- `dt` must stay constant during the tune.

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
| heater | 10 × 10 × 120 mm stainless bar in 24 cells (2 J/K each, 0.32 W/K between cells, 3 mW/K to the air), resistor of 3 J/K behind a 1 W/K pad, thermistor lag 2 s |
| drone | $\dot\omega = 60\,\tau - 0.5\,\omega$, motor lag 80 ms, delay 10 ms, angle loop $\omega_{sp} = 6(\varphi_{sp} - \varphi)$ |

## References

- J. G. Ziegler, N. B. Nichols, *Optimum settings for automatic controllers*, Trans. ASME, 1942
- K. J. Åström, T. Hägglund, *Automatic tuning of simple regulators with specifications on phase and amplitude margins*, Automatica, 1984
- B. D. Tyreus, W. L. Luyben, *Tuning PI controllers for integrator/dead time processes*, Ind. Eng. Chem. Res., 1992

## License

MIT
