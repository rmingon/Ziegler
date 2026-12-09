import math
import random

import drone
import heater
import style as st
import theory
import ziegler as zg
import matplotlib.pyplot as plt


def relay_figure():
    log, marks, tune, _ = heater.run(zg.ZN)
    i0 = int(marks["learn"] / heater.DT)
    i1 = int(marks["tuned"] / heater.DT) + 200
    t = [x - marks["learn"] for x in log["t"][i0:i1]]
    y = log["temp"][i0:i1]
    u = log["power"][i0:i1]
    learning = log["phase"][i0:i1]

    ups = [t[i] for i in range(1, len(u)) if u[i] > u[i - 1] and learning[i] == "learning"]
    c0, c1 = ups[-2], ups[-1]
    seg = [v for tt, v in zip(t, y) if c0 <= tt <= c1]
    hi, lo = max(seg), min(seg)
    ph = st.PHASES["learning"]

    fig, (a, b) = plt.subplots(1, 2, figsize=(12.5, 4.4), width_ratios=[1.5, 1])
    fig.subplots_adjust(wspace=0.38)

    a.axhspan(80 - tune.hyst, 80 + tune.hyst, color=ph, alpha=0.25, lw=0)
    a.plot(t, y, color=st.ORANGE, lw=1.6)
    a.axhline(80, color=st.MUTED, ls="--", lw=1)
    a2 = a.twinx()
    a2.plot(t, u, color=st.BLUE, lw=1, alpha=0.6)
    a2.set_ylim(-150, 110)
    a2.set_yticks([0, 100])
    a2.set_ylabel("relay output %", color=st.BLUE)
    a2.grid(False)

    a.annotate("", (c1 + 4, hi), (c1 + 4, lo), arrowprops=dict(arrowstyle="<->", color=st.TEXT))
    a.text(c1 + 8, (hi + lo) / 2, "2a", va="center", fontsize=12, fontweight="bold")
    a.annotate("", (c0, lo - 0.7), (c1, lo - 0.7), arrowprops=dict(arrowstyle="<->", color=st.TEXT))
    a.text((c0 + c1) / 2, lo - 1.0, "Tu", ha="center", va="top", fontsize=12, fontweight="bold")
    a.text(t[-1], 80 + tune.hyst + 0.3, "±ε", ha="right", color=ph, fontweight="bold")
    a.set_ylim(lo - 3, hi + 4.5)
    a.set_xlim(0, t[-1])
    a.set_xlabel("time since relay start (s)")
    a.set_ylabel("°C")
    a.set_title("Relay experiment on the heater", loc="left", fontweight="bold")
    a.text(0.015, 0.96, r"$K_u = \dfrac{4d}{\pi\sqrt{a^2-\varepsilon^2}}$", transform=a.transAxes,
           va="top", fontsize=13, bbox=dict(fc=st.BG, ec=st.GRID, boxstyle="round,pad=0.4"))

    # hysteresis vs gyro noise on the drone rate loop
    ku_th, tu_th = theory.ultimate(theory.drone_tf)
    sigma = 0.01
    ratios = [0.5, 0.75, 1, 1.5, 2, 3, 4, 6, 8, 10, 14, 20]
    ku_err, tu_err = [], []
    for r in ratios:
        ks, ts = [], []
        for seed in range(5):
            random.seed(seed)
            q = drone.Quad()
            tn = zg.Tune(0, 0, 0.3, r * sigma)
            tn.timeout = 5
            u = 0.0
            while True:
                res, u = tn.update(q.rate + random.gauss(0, sigma), drone.DT)
                q.step(u)
                if res != zg.RUNNING:
                    break
            ks.append(tn.ku if res == zg.DONE else float("nan"))
            ts.append(tn.tu if res == zg.DONE else float("nan"))
        ku_err.append(100 * (sum(ks) / len(ks) - ku_th) / ku_th)
        tu_err.append(100 * (sum(ts) / len(ts) - tu_th) / tu_th)

    b.axvspan(0.4, 1.0, color=st.PHASES["detuned"], alpha=0.12, lw=0)
    b.text(0.63, 0.8, "noise\nchatter", transform=b.get_xaxis_transform(), color=st.PHASES["detuned"],
           ha="center", fontweight="bold")
    b.axhline(0, color=st.MUTED, lw=1)
    b.plot(ratios, ku_err, "o-", color=st.ORANGE, label="Ku error")
    b.plot(ratios, tu_err, "o-", color=st.BLUE, label="Tu error")
    b.set_xscale("log")
    b.set_xlim(0.4, 25)
    b.set_ylim(-60, 60)
    b.set_xlabel("hysteresis ε / gyro noise σ")
    b.set_ylabel("error vs exact model (%)")
    b.set_title("Hysteresis trade-off (drone rate loop)", loc="left", fontweight="bold")
    b.legend(loc="upper right")
    st.save(fig, "relay.png")


def rules_figure():
    names = {zg.ZN: "Ziegler-Nichols", zg.ZN_PI: "Z-N PI", zg.TYREUS_LUYBEN: "Tyreus-Luyben",
             zg.NO_OVERSHOOT: "Z-N no overshoot"}
    colors = {zg.ZN: st.ORANGE, zg.ZN_PI: st.BLUE, zg.TYREUS_LUYBEN: st.PHASES["tuned"],
              zg.NO_OVERSHOOT: st.PHASES["learning"]}
    fig, (a, tb) = plt.subplots(1, 2, figsize=(12, 4.2), width_ratios=[1.6, 1])
    rows = []
    for rule in names:
        log, marks, tune, pid = heater.run(rule)
        t0 = marks["tuned"] + 900
        i0, i1 = int(t0 / heater.DT), int((t0 + 590) / heater.DT)
        t = [x - t0 for x in log["t"][i0:i1]]
        y = log["temp"][i0:i1]
        a.plot(t, y, color=colors[rule], lw=1.6, label=names[rule])
        over = max(0.0, (max(y) - 120) / 40 * 100)
        settle = next((t[i] for i in range(len(y) - 1, -1, -1) if abs(y[i] - 120) > 1), 0.0)
        iae = sum(abs(120 - v) for v in y) * heater.DT / 60
        rows.append([names[rule], f"{pid.kp:.1f}", f"{pid.ki:.3f}", f"{pid.kd:.0f}",
                     f"{over:.0f} %", f"{settle:.0f} s", f"{iae:.0f}"])
    a.axhline(120, color=st.MUTED, ls="--", lw=1)
    a.set_xlim(-10, 590)
    a.set_xlabel("time after setpoint step 80 → 120 °C (s)")
    a.set_ylabel("°C")
    a.legend(loc="lower right")
    a.set_title("Same relay experiment, four tuning rules", loc="left", fontweight="bold")

    tb.axis("off")
    table = tb.table(cellText=rows, colLabels=["rule", "kp", "ki", "kd", "overshoot", "settling ±1°C", "IAE °C·min"],
                     loc="center", cellLoc="center")
    table.auto_set_font_size(False)
    table.set_fontsize(9)
    table.scale(1, 1.8)
    for (r, c), cell in table.get_celld().items():
        cell.set_edgecolor(st.GRID)
        cell.set_facecolor(st.PANEL if r else st.BG)
        cell.get_text().set_color(st.TEXT if r else st.MUTED)
    table.auto_set_column_width(list(range(7)))
    st.save(fig, "rules.png")
    return rows


if __name__ == "__main__":
    relay_figure()
    for r in rules_figure():
        print(r)
    _, _, ht, _ = heater.run(zg.ZN)
    _, _, dt, _ = drone.run()
    print("heater measured", ht.ku, ht.tu, "theory", theory.ultimate(theory.heater_tf))
    print("drone measured", dt.ku, dt.tu, "theory", theory.ultimate(theory.drone_tf))
