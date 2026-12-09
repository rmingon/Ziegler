import cmath
import math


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


def heater_tf(s, loss=1.0):
    # th' = (1.8u - th + tb)/15 ; tb' = (th - tb - loss*tb)/120 ; ts = tb e^-2s / (4s+1)
    a11, a12 = -1 / 15, 1 / 15
    a21, a22 = 1 / 120, -(1 + loss) / 120
    b1 = 1.8 / 15
    det = (s - a11) * (s - a22) - a12 * a21
    tb = a21 * b1 / det
    return tb * cmath.exp(-2 * s) / (4 * s + 1)


def drone_tf(s):
    return 60 / (s + 0.5) / (0.08 * s + 1) * cmath.exp(-0.010 * s)


if __name__ == "__main__":
    print("heater", ultimate(heater_tf))
    print("drone", ultimate(drone_tf))
