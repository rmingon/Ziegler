import cmath
import math

import numpy as np

import heater


def ultimate(g, lo=1e-4, hi=1e3):
    # find the -180 deg crossing of g(jw), return ku, tu
    def unwrapped(w):
        n, last, total = 400, None, 0.0
        for k in range(n + 1):
            x = lo * (w / lo) ** (k / n)
            p = cmath.phase(g(1j * x))
            if last is not None:
                d = p - last
                d -= 2 * math.pi * round(d / (2 * math.pi))
                total += d
            else:
                total = p
            last = p
        return total

    a, b = lo, hi
    for _ in range(80):
        m = math.sqrt(a * b)
        if unwrapped(m) > -math.pi:
            a = m
        else:
            b = m
    w = math.sqrt(a * b)
    return 1 / abs(g(1j * w)), 2 * math.pi / w


def bar_matrix():
    # resistor then the cells of heater.py, x' = a x
    n = heater.N + 1
    g = [heater.G_RES] + [heater.G] * (heater.N - 1)
    c = [heater.C_RES] + [heater.C] * heater.N
    a = np.zeros((n, n))
    for i in range(n - 1):
        a[i, i] -= g[i] / c[i]
        a[i, i + 1] += g[i] / c[i]
        a[i + 1, i + 1] -= g[i] / c[i + 1]
        a[i + 1, i] += g[i] / c[i + 1]
    for i in range(1, n):
        a[i, i] -= heater.LOSS / heater.C
    return a


BAR = bar_matrix()


def heater_tf(s):
    b = np.zeros(len(BAR))
    b[0] = heater.POWER / 100 / heater.C_RES
    x = np.linalg.solve(s * np.eye(len(BAR)) - BAR, b)
    return x[1 + heater.SENSOR] / (heater.LAG * s + 1)


def drone_tf(s):
    return 60 / (s + 0.5) / (0.08 * s + 1) * cmath.exp(-0.010 * s)


if __name__ == "__main__":
    print("heater", ultimate(heater_tf))
    print("drone", ultimate(drone_tf))
