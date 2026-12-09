import random
from collections import deque

import ziegler as zg

DT = 0.1
AMBIENT = 20.0
DETUNED = (12.0, 0.5, 0.0)


class Heater:
    # heating element -> aluminium block -> thermistor, plus 2 s transport delay
    def __init__(self):
        self.th = self.tb = self.ts = AMBIENT
        self.loss = 1.0
        self.delay = deque([AMBIENT] * int(2 / DT))

    def step(self, power):
        self.th += (1.8 * power - (self.th - self.tb)) / 15 * DT
        self.tb += ((self.th - self.tb) - (self.tb - AMBIENT) * self.loss) / 120 * DT
        self.delay.append(self.tb)
        self.ts += (self.delay.popleft() - self.ts) / 4 * DT
        return self.ts + random.gauss(0, 0.03)


def run(rule=zg.TYREUS_LUYBEN, seed=1):
    random.seed(seed)
    h = Heater()
    pid = zg.Pid(*DETUNED, 0, 100)
    tune = None
    phase = "detuned"
    sp, u, t = 80.0, 0.0, 0.0
    log = {k: [] for k in ("t", "temp", "sp", "power", "phase")}
    marks = {}

    while t < 3600:
        temp = h.step(u)

        if phase == "detuned" and t >= 900:
            phase = "learning"
            tune = zg.Tune(sp, 50, 50, 0.3, 1800)
            marks["learn"] = t
        if phase == "learning":
            r, u = tune.update(temp, DT)
            if r == zg.DONE:
                tune.apply(rule, pid)
                phase = "tuned"
                marks["tuned"] = t
        if phase == "tuned":
            if t - marks["tuned"] > 900:
                sp = 120.0
            if t - marks["tuned"] > 1500:
                h.loss = 1.6
            u = pid.update(sp, temp, DT)
        if phase == "detuned":
            u = pid.update(sp, temp, DT)

        for k, v in zip(log, (t, temp, sp, u, phase)):
            log[k].append(v)
        t += DT

    return log, marks, tune, pid


def plot(log, marks, tune, pid):
    import style as st
    import matplotlib.pyplot as plt

    fig, (a, b) = plt.subplots(2, 1, figsize=(11, 5.6), sharex=True, height_ratios=[2.2, 1])
    t = [x / 60 for x in log["t"]]
    m = dict(log, t=t)
    for ax in (a, b):
        st.shade(ax, m, labels=ax is a)
    a.plot(t, log["sp"], "--", color=st.MUTED, lw=1.2, label="setpoint")
    a.plot(t, log["temp"], color=st.ORANGE, lw=1.6, label="temperature")
    a.set_ylabel("°C")
    a.legend(loc="lower right")
    a.annotate("setpoint 80 → 120 °C", (marks["tuned"] / 60 + 15, 120), (marks["tuned"] / 60 + 5, 140),
               color=st.MUTED, arrowprops=dict(arrowstyle="->", color=st.MUTED))
    a.annotate("+60 % heat loss", (marks["tuned"] / 60 + 25, 116), (marks["tuned"] / 60 + 29, 95),
               color=st.MUTED, arrowprops=dict(arrowstyle="->", color=st.MUTED))
    a.set_ylim(15, 150)
    b.plot(t, log["power"], color=st.BLUE, lw=0.8)
    b.set_ylabel("heater %")
    b.set_xlabel("time (min)")
    b.set_xlim(0, t[-1])
    kp, ki, kd = DETUNED
    txt = (f"before   kp {kp:.1f}   ki {ki:.2f}   kd {kd:.0f}\n"
           f"after    kp {pid.kp:.1f}    ki {pid.ki:.3f}  kd {pid.kd:.0f}\n"
           f"Ku {tune.ku:.1f}   Tu {tune.tu:.0f} s   ({zg.NAMES[tune.rule]})")
    a.text(0.012, 0.96, txt, transform=a.transAxes, va="top", family="monospace", fontsize=9,
           bbox=dict(fc=st.BG, ec=st.GRID, boxstyle="round,pad=0.5"))
    fig.suptitle("Heater: detuned PID, relay experiment, retuned PID", x=0.01, ha="left", fontweight="bold")
    st.save(fig, "heater.png")


def animate(log, marks, pid):
    import style as st
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.patches import FancyBboxPatch

    frames = []
    k = 0
    while k < len(log["t"]):
        frames.append(k)
        k += int((4 if log["phase"][k] == "learning" else 16) / DT)

    fig = plt.figure(figsize=(9, 3.6))
    hot = fig.add_axes([0.02, 0.08, 0.27, 0.8])
    ax = fig.add_axes([0.36, 0.16, 0.61, 0.7])
    hot.set_xlim(0, 1)
    hot.set_ylim(0, 1)
    hot.axis("off")
    hot.set_facecolor(st.BG)

    glow = [FancyBboxPatch((0.2 - g, 0.42 - g), 0.6 + 2 * g, 0.22 + 2 * g, boxstyle="round,pad=0.03",
                           lw=0, alpha=0.0) for g in (0.15, 0.12, 0.09, 0.06, 0.03)]
    for p in glow:
        hot.add_patch(p)
    body = FancyBboxPatch((0.2, 0.42), 0.6, 0.22, boxstyle="round,pad=0.03", lw=1.5, ec=st.GRID)
    hot.add_patch(body)
    hot.plot([0.02, 0.17], [0.53, 0.53], color=st.MUTED, lw=3)
    hot.plot([0.83, 0.98], [0.53, 0.53], color=st.MUTED, lw=3)
    for x in (0.3, 0.42, 0.54, 0.66):
        hot.plot([x, x + 0.04], [0.44, 0.62], color="black", alpha=0.25, lw=2)
    temp_txt = hot.text(0.5, 0.86, "", ha="center", fontsize=20, fontweight="bold", family="monospace")
    phase_txt = hot.text(0.5, 0.22, "", ha="center", fontsize=11, fontweight="bold")
    bar_bg = hot.add_patch(FancyBboxPatch((0.2, 0.08), 0.6, 0.05, boxstyle="round,pad=0.005", fc=st.PANEL, ec=st.GRID))
    bar = hot.add_patch(FancyBboxPatch((0.2, 0.08), 0.0, 0.05, boxstyle="round,pad=0.005", fc=st.BLUE, lw=0))
    hot.text(0.5, 0.0, "heater power", ha="center", color=st.MUTED, fontsize=8)

    t = [x / 60 for x in log["t"]]
    ax.set_xlim(0, t[-1])
    ax.set_ylim(15, 140)
    ax.set_xlabel("time (min)")
    ax.set_ylabel("°C")
    ax.plot(t, log["sp"], "--", color=st.MUTED, lw=1)
    line, = ax.plot([], [], color=st.ORANGE, lw=1.8)
    dot, = ax.plot([], [], "o", color=st.ORANGE, ms=6)
    m = dict(log, t=t)
    cmap = plt.get_cmap("inferno")

    def draw(k):
        for p in ax.patches[:]:
            p.remove()
        for txt in ax.texts[:]:
            txt.remove()
        st.shade(ax, m, until=t[k])
        line.set_data(t[:k + 1], log["temp"][:k + 1])
        dot.set_data([t[k]], [log["temp"][k]])
        temp = log["temp"][k]
        c = cmap(min(1.0, max(0.0, (temp - 20) / 130)) * 0.85 + 0.1)
        body.set_facecolor(c)
        for i, p in enumerate(glow):
            p.set_facecolor(c)
            p.set_alpha(max(0.0, (temp - 30) / 120) * 0.12)
        temp_txt.set_text(f"{temp:5.1f} °C")
        temp_txt.set_color(c if temp > 45 else st.TEXT)
        ph = log["phase"][k]
        phase_txt.set_text(st.LABELS[ph] + ("   x4 slower" if ph == "learning" else ""))
        phase_txt.set_color(st.PHASES[ph])
        bar.set_width(0.6 * log["power"][k] / 100)
        return []

    anim = FuncAnimation(fig, draw, frames=frames, blit=False)
    path = st.os.path.join(st.DOCS, "heater.gif")
    anim.save(path, writer=PillowWriter(fps=15), dpi=80)
    print(path, len(frames))


if __name__ == "__main__":
    log, marks, tune, pid = run(zg.ZN)
    plot(log, marks, tune, pid)
    animate(log, marks, pid)
