import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

DOCS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "docs")
os.makedirs(DOCS, exist_ok=True)

BG = "#0d1117"
PANEL = "#161b22"
GRID = "#30363d"
TEXT = "#e6edf3"
MUTED = "#8b949e"
BLUE = "#58a6ff"
ORANGE = "#ffa657"
PHASES = {"detuned": "#f85149", "learning": "#a371f7", "tuned": "#3fb950"}
LABELS = {"detuned": "detuned PID", "learning": "relay autotune", "tuned": "tuned PID"}

plt.rcParams.update({
    "figure.facecolor": BG,
    "axes.facecolor": PANEL,
    "axes.edgecolor": GRID,
    "axes.labelcolor": TEXT,
    "axes.titlecolor": TEXT,
    "axes.grid": True,
    "grid.color": GRID,
    "grid.linewidth": 0.6,
    "xtick.color": MUTED,
    "ytick.color": MUTED,
    "text.color": TEXT,
    "legend.facecolor": PANEL,
    "legend.edgecolor": GRID,
    "font.family": "DejaVu Sans",
    "font.size": 10,
    "savefig.facecolor": BG,
})


def shade(ax, log, until=None, labels=False):
    t, ph = log["t"], log["phase"]
    start = 0
    for i in range(1, len(t) + 1):
        if i == len(t) or ph[i] != ph[start]:
            a, b = t[start], t[i - 1]
            if until is not None:
                if a > until:
                    break
                b = min(b, until)
            ax.axvspan(a, b, color=PHASES[ph[start]], alpha=0.12, lw=0)
            if labels:
                ax.text((a + b) / 2, 1.02, LABELS[ph[start]], transform=ax.get_xaxis_transform(),
                        ha="center", va="bottom", color=PHASES[ph[start]], fontweight="bold")
            start = i


def save(fig, name):
    path = os.path.join(DOCS, name)
    fig.savefig(path, dpi=110, bbox_inches="tight")
    print(path)


def gif(fig, draw, frames, name, ms):
    # RGB frames, pillow picks a much better palette than from RGBA
    imgs = []
    for k in frames:
        draw(k)
        fig.canvas.draw()
        imgs.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())).convert("RGB"))
    path = os.path.join(DOCS, name)
    imgs[0].save(path, save_all=True, append_images=imgs[1:], duration=ms, loop=0)
    print(path, len(frames))
