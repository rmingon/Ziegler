import random

import numpy as np

import ziegler as zg

DT = 0.1
AMBIENT = 20.0

# 10 W resistor bolted on the end of a 10 x 10 x 120 mm stainless bar, cut in 5 mm cells
N = 24
C = 2.0                    # J/K per cell
G = 0.32                   # W/K between two cells
LOSS = 0.003               # W/K from a cell to still air
C_RES, G_RES = 3.0, 1.0    # resistor body, thermal pad
POWER = 10.0               # W at 100 %
SENSOR = 2                 # thermistor 12 mm from the resistor
LAG = 2.0                  # s

SP, SP2 = 100.0, 140.0
DETUNED = (3.0, 0.4, 0.0)
LEARN_AT = 600             # s
STEP_AT, FAN_AT, END = 300, 650, 1000   # s after the tune


class Bar:
    def __init__(self):
        self.res = self.ts = AMBIENT
        self.T = np.full(N, AMBIENT)
        self.fan = 1.0

    def step(self, power):
        T = self.T
        q = G_RES * (self.res - T[0])
        self.res += (POWER * power / 100 - q) / C_RES * DT
        dT = -LOSS * self.fan * (T - AMBIENT)
        flow = G * np.diff(T)
        dT[:-1] += flow
        dT[1:] -= flow
        dT[0] += q
        T += dT / C * DT
        self.ts += (T[SENSOR] - self.ts) / LAG * DT
        return self.ts + random.gauss(0, 0.03)


def run(rule=zg.ZN, seed=1):
    random.seed(seed)
    bar = Bar()
    pid = zg.Pid(*DETUNED, 0, 100)
    tune = None
    phase = "detuned"
    sp, u, t = SP, 0.0, 0.0
    log = {k: [] for k in ("t", "temp", "sp", "power", "phase", "bar")}
    marks = {}

    while phase != "tuned" or t < marks["tuned"] + END:
        temp = bar.step(u)

        if phase == "detuned" and t >= LEARN_AT:
            phase = "learning"
            tune = zg.Tune(sp, 50, 50, 0.1, 1800)
            marks["learn"] = t
        if phase == "learning":
            r, u = tune.update(temp, DT)
            if r == zg.FAILED:
                raise RuntimeError("tune failed")
            if r == zg.DONE:
                tune.apply(rule, pid)
                phase = "tuned"
                marks["tuned"] = t
        if phase == "tuned":
            if t - marks["tuned"] > STEP_AT:
                sp = SP2
            if t - marks["tuned"] > FAN_AT:
                bar.fan = 2.5
            u = pid.update(sp, temp, DT)
        if phase == "detuned":
            u = pid.update(sp, temp, DT)

        for k, v in zip(log, (t, temp, sp, u, phase, np.append(bar.res, bar.T))):
            log[k].append(v)
        t += DT

    return log, marks, tune, pid


def plot(log, marks):
    import style as st
    import matplotlib.pyplot as plt

    fig, (a, b) = plt.subplots(2, 1, figsize=(11, 5.2), sharex=True, height_ratios=[2.2, 1])
    t = [x / 60 for x in log["t"]]
    m = dict(log, t=t)
    for ax in (a, b):
        st.shade(ax, m, labels=ax is a)
    a.plot(t, log["sp"], "--", color=st.MUTED, lw=1.2, label="setpoint")
    a.plot(t, log["temp"], color=st.ORANGE, lw=1.6, label="thermistor")
    a.set_ylabel("°C")
    a.set_ylim(15, 155)
    a.legend(loc="lower right")
    fan = (marks["tuned"] + FAN_AT) / 60
    a.annotate("fan on", (fan + 0.3, SP2 - 3), (fan + 1.5, SP2 - 22), color=st.MUTED,
               arrowprops=dict(arrowstyle="->", color=st.MUTED))
    b.plot(t, log["power"], color=st.BLUE, lw=0.8)
    b.set_ylabel("power %")
    b.set_xlabel("time (min)")
    b.set_xlim(0, t[-1])
    st.save(fig, "heater.png")


def animate(log):
    import style as st
    import matplotlib.pyplot as plt
    from PIL import Image

    frames = list(range(0, len(log["t"]), int(6 / DT)))
    frames += [frames[-1]] * 30

    fig = plt.figure(figsize=(9, 3.7), dpi=80)
    strip = fig.add_axes([0.08, 0.76, 0.82, 0.13])
    cax = fig.add_axes([0.915, 0.76, 0.012, 0.13])
    ax = fig.add_axes([0.08, 0.15, 0.82, 0.44])

    # resistor on the left, then the bar, both on the same colour scale
    heat = dict(aspect="auto", cmap="inferno", vmin=AMBIENT, vmax=200)
    res = strip.imshow([[AMBIENT]], extent=(-14, -2, 0, 1), **heat)
    bar = strip.imshow([[AMBIENT] * N], extent=(0, 120, 0, 1), **heat)
    strip.set_xlim(-14, 120)
    strip.set_yticks([])
    strip.set_xticks([0, 40, 80, 120], ["0", "40", "80", "120 mm"])
    strip.grid(False)
    strip.set_facecolor(st.BG)
    for side in strip.spines.values():
        side.set_visible(False)
    strip.text(-8, 1.25, "resistor", ha="center", color=st.MUTED)
    strip.plot([12.5], [1.25], "v", color=st.TEXT, ms=6, clip_on=False)
    strip.text(16, 1.25, "thermistor", va="center", color=st.MUTED)
    fig.colorbar(bar, cax=cax, ticks=[20, 200]).set_label("°C", labelpad=-8)

    t = [x / 60 for x in log["t"]]
    m = dict(log, t=t)
    ax.set_xlim(0, t[-1])
    ax.set_ylim(15, 155)
    ax.set_xlabel("time (min)")
    ax.set_ylabel("thermistor °C")
    ax.plot(t, log["sp"], "--", color=st.MUTED, lw=1)
    line, = ax.plot([], [], color=st.ORANGE, lw=1.8)
    dot, = ax.plot([], [], "o", color=st.ORANGE, ms=5)

    def draw(k):
        for old in ax.patches[:] + ax.texts[:]:
            old.remove()
        st.shade(ax, m, until=t[k], labels=True)
        line.set_data(t[:k + 1], log["temp"][:k + 1])
        dot.set_data([t[k]], [log["temp"][k]])
        res.set_data([log["bar"][k][:1]])
        bar.set_data([log["bar"][k][1:]])
        fig.canvas.draw()
        return Image.fromarray(np.asarray(fig.canvas.buffer_rgba())).convert("RGB")

    # RGB frames, pillow picks a much better palette than from RGBA
    imgs = [draw(k) for k in frames]
    path = st.os.path.join(st.DOCS, "heater.gif")
    imgs[0].save(path, save_all=True, append_images=imgs[1:], duration=66, loop=0)
    print(path, len(frames))


if __name__ == "__main__":
    log, marks, tune, pid = run()
    print(marks, tune.ku, tune.tu, pid.kp, pid.ki, pid.kd)
    plot(log, marks)
    animate(log)
