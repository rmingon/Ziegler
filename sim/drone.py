import math
import random
from collections import deque

import ziegler as zg

DT = 0.002


class Quad:
    # roll axis: motor lag + 10 ms of esc/filter delay, torque normalised to [-1, 1]
    def __init__(self):
        self.angle = 0.0
        self.rate = 0.0
        self.torque = 0.0
        self.gust = 0.0
        self.delay = deque([0.0] * int(0.010 / DT))

    def step(self, u):
        self.delay.append(u)
        self.torque += (self.delay.popleft() - self.torque) / 0.08 * DT
        self.rate += (60 * (self.torque + self.gust) - 0.5 * self.rate) * DT
        self.angle += self.rate * DT
        return self.rate + random.gauss(0, 0.01)


def angle_setpoint(t):
    if 1 < t < 2.5:
        return math.radians(25)
    if 2.5 < t < 4:
        return math.radians(-25)
    return 0.0


def run(rule=zg.TYREUS_LUYBEN, seed=2):
    random.seed(seed)
    q = Quad()
    rate_pid = zg.Pid(0.2, 0.6, 0.0, -1, 1)
    tune = None
    phase = "detuned"
    t, u = 0.0, 0.0
    log = {k: [] for k in ("t", "angle", "angle_sp", "rate", "u", "phase")}
    marks = {}
    gains = {"detuned": (rate_pid.kp, rate_pid.ki, rate_pid.kd)}
    t_sp = 0.0

    while t < 13:
        gyro = q.step(u)
        q.gust = 0.25 if t_sp and 5 < t - t_sp < 5.15 else 0.0

        if phase == "detuned" and t > 5 and abs(gyro) < 0.5:
            phase = "learning"
            tune = zg.Tune(0, 0, 0.3, 0.03, 5)
            marks["learn"] = t
        if phase == "learning":
            r, u = tune.update(gyro, DT)
            sp = q.angle
            if r == zg.DONE:
                tune.apply(rule, rate_pid)
                gains["tuned"] = (rate_pid.kp, rate_pid.ki, rate_pid.kd)
                phase = "tuned"
                marks["tuned"] = t
                t_sp = t
        else:
            sp = angle_setpoint(t - t_sp)
            rate_sp = max(-6, min(6, 6 * (sp - q.angle)))
            u = rate_pid.update(rate_sp, gyro, DT)

        for k, v in zip(log, (t, q.angle, sp, gyro, u, phase)):
            log[k].append(v)
        t += DT

    return log, marks, tune, gains


def plot(log, marks, tune, gains):
    import style as st
    import matplotlib.pyplot as plt

    fig, (a, b) = plt.subplots(2, 1, figsize=(11, 5.4), sharex=True, height_ratios=[2, 1])
    for ax in (a, b):
        st.shade(ax, log, labels=ax is a)
    a.plot(log["t"], [math.degrees(x) for x in log["angle_sp"]], "--", color=st.MUTED, lw=1.2, label="setpoint")
    a.plot(log["t"], [math.degrees(x) for x in log["angle"]], color=st.TEXT, lw=1.6, label="roll")
    a.set_ylabel("roll (deg)")
    a.set_ylim(-52, 78)
    a.legend(loc="lower right")
    b.plot(log["t"], log["rate"], color=st.BLUE, lw=0.9)
    b.set_ylabel("gyro (rad/s)")
    b.set_xlabel("time (s)")
    b.set_xlim(0, log["t"][-1])
    kp0, ki0, kd0 = gains["detuned"]
    kp1, ki1, kd1 = gains["tuned"]
    txt = (f"rate loop\nbefore  kp {kp0:.2f}  ki {ki0:.2f}  kd {kd0:.3f}\n"
           f"after   kp {kp1:.2f}  ki {ki1:.2f}  kd {kd1:.3f}\n"
           f"Ku {tune.ku:.2f}  Tu {tune.tu * 1000:.0f} ms  ({zg.NAMES[tune.rule]})")
    a.text(0.985, 0.96, txt, transform=a.transAxes, va="top", ha="right", family="monospace", fontsize=9,
           bbox=dict(fc=st.BG, ec=st.GRID, boxstyle="round,pad=0.5"))
    a.annotate("gust", (marks["tuned"] + 5.1, 2), (marks["tuned"] + 5.3, -30),
               color=st.MUTED, arrowprops=dict(arrowstyle="->", color=st.MUTED))
    fig.suptitle("Quadcopter roll: wobbly rate loop, relay experiment, retuned", x=0.01, ha="left", fontweight="bold")
    st.save(fig, "drone.png")


def animate(log, marks, gains):
    import numpy as np
    import style as st
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    frames = []
    k = 0
    while k < len(log["t"]):
        frames.append(k)
        k += int((0.015 if log["phase"][k] == "learning" else 0.06) / DT)

    fig = plt.figure(figsize=(10, 4.6))
    ax3 = fig.add_axes([-0.06, -0.06, 0.58, 1.1], projection="3d")
    ax = fig.add_axes([0.54, 0.2, 0.43, 0.62])
    ax3.set_facecolor(st.BG)
    ax3.set_axis_off()
    ax3.view_init(elev=14, azim=-90)
    ax3.set_box_aspect((1, 1, 0.6))
    lim = 0.8
    ax3.set_xlim(-lim, lim)
    ax3.set_ylim(-lim, lim)
    ax3.set_zlim(-0.5, 0.45)

    for g in np.linspace(-lim, lim, 9):
        ax3.plot([g, g], [-lim, lim], [-0.45, -0.45], color=st.GRID, lw=0.6)
        ax3.plot([-lim, lim], [g, g], [-0.45, -0.45], color=st.GRID, lw=0.6)

    arm = 0.7
    motors = np.array([[1, 1, 0], [-1, -1, 0], [1, -1, 0], [-1, 1, 0]]) * arm / math.sqrt(2)
    ring = np.linspace(0, 2 * math.pi, 40)

    def rot(p, phi):
        c, s = math.cos(phi), math.sin(phi)
        return np.stack([p[..., 0] * c + p[..., 2] * s, p[..., 1], -p[..., 0] * s + p[..., 2] * c], axis=-1)

    art = []

    def draw(k):
        nonlocal art
        for a in art:
            a.remove()
        art = []
        phi, sp = log["angle"][k], log["angle_sp"][k]
        ph = log["phase"][k]
        color = st.PHASES[ph]

        ghost = rot(np.array([[-arm, 0, 0], [arm, 0, 0]]), sp)
        art += ax3.plot(*ghost.T, "--", color=st.MUTED, lw=1)

        m = rot(motors, phi)
        art += ax3.plot(*m[:2].T, color=st.TEXT, lw=4, solid_capstyle="round")
        art += ax3.plot(*m[2:].T, color=st.TEXT, lw=4, solid_capstyle="round")
        spin = k * 0.9
        for i, c in enumerate(motors):
            disc = np.stack([c[0] + 0.22 * np.cos(ring), c[1] + 0.22 * np.sin(ring), np.full_like(ring, 0.06)], axis=-1)
            art += ax3.plot(*rot(disc, phi).T, color=color, lw=1.4, alpha=0.9)
            a0 = spin * (1 if i < 2 else -1)
            blade = np.array([[c[0] + 0.2 * math.cos(a0), c[1] + 0.2 * math.sin(a0), 0.06],
                              [c[0] - 0.2 * math.cos(a0), c[1] - 0.2 * math.sin(a0), 0.06]])
            art += ax3.plot(*rot(blade, phi).T, color=st.MUTED, lw=2)
            mast = np.array([[c[0], c[1], 0], [c[0], c[1], 0.06]])
            art += ax3.plot(*rot(mast, phi).T, color=st.TEXT, lw=2)
        body = np.stack([0.16 * np.cos(ring), 0.16 * np.sin(ring), np.zeros_like(ring)], axis=-1)
        art += ax3.plot(*rot(body, phi).T, color=st.TEXT, lw=2)

        shadow_w = 0.7 * abs(math.cos(phi)) + 0.08
        art += ax3.plot([-shadow_w, shadow_w], [0, 0], [-0.45, -0.45], color="black", lw=14, alpha=0.35,
                        solid_capstyle="round")

        art.append(ax3.text2D(0.5, 0.93, st.LABELS[ph].upper() + ("   x4 slower" if ph == "learning" else ""),
                              transform=ax3.transAxes, ha="center", color=color, fontsize=13, fontweight="bold"))
        art.append(ax3.text2D(0.5, 0.06, f"roll {math.degrees(phi):+6.1f}°", transform=ax3.transAxes,
                              ha="center", family="monospace", fontsize=12))

        for p in ax.patches[:]:
            p.remove()
        st.shade(ax, log, until=log["t"][k])
        line.set_data(log["t"][:k + 1], deg[:k + 1])
        dot.set_data([log["t"][k]], [deg[k]])
        g = gains["tuned"] if ph == "tuned" else gains["detuned"]
        gains_txt.set_text(f"kp {g[0]:.2f}  ki {g[1]:.2f}  kd {g[2]:.3f}")
        gains_txt.set_color(color)
        return []

    deg = [math.degrees(x) for x in log["angle"]]
    ax.set_xlim(0, log["t"][-1])
    ax.set_ylim(-50, 50)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("roll (deg)")
    ax.plot(log["t"], [math.degrees(x) for x in log["angle_sp"]], "--", color=st.MUTED, lw=1)
    line, = ax.plot([], [], color=st.TEXT, lw=1.5)
    dot, = ax.plot([], [], "o", color=st.TEXT, ms=5)
    gains_txt = ax.text(0.5, 1.06, "", transform=ax.transAxes, ha="center", family="monospace", fontsize=11)

    anim = FuncAnimation(fig, draw, frames=frames, blit=False)
    path = st.os.path.join(st.DOCS, "drone.gif")
    anim.save(path, writer=PillowWriter(fps=16), dpi=80)
    print(path, len(frames))


if __name__ == "__main__":
    log, marks, tune, gains = run()
    print(marks, tune.ku, tune.tu, gains)
    plot(log, marks, tune, gains)
    animate(log, marks, gains)
