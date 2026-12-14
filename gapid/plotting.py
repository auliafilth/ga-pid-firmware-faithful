"""
plotting.py - English, journal-ready figures (IJCAS: one column = 80 mm, two columns = 168 mm).

Plain matplotlib, so it runs on any PC.  Every figure is saved as a 600-dpi PNG
(IJCAS asks for >= 300 dpi colour / 600 dpi line art) and a vector PDF.
Colours are colour-blind safe (Okabe-Ito); series are also told apart by line
style and marker so they survive black-and-white printing.
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

COL_W = 80 / 25.4      # 3.15 in
FULL_W = 168 / 25.4    # 6.61 in
OKABE = {"blue": "#0072B2", "orange": "#E69F00", "green": "#009E73", "vermillion": "#D55E00",
         "purple": "#CC79A7", "sky": "#56B4E9", "grey": "#6B6B6B", "black": "#000000"}


def style():
    plt.rcParams.update({
        "font.family": "serif", "font.serif": ["Times New Roman", "Times", "DejaVu Serif"],
        "mathtext.fontset": "stix", "font.size": 8, "axes.labelsize": 8, "axes.titlesize": 8,
        "legend.fontsize": 7, "xtick.labelsize": 7, "ytick.labelsize": 7, "axes.spines.top": False,
        "axes.spines.right": False, "xtick.direction": "out", "ytick.direction": "out",
        "legend.frameon": False, "lines.linewidth": 1.2, "savefig.dpi": 600, "savefig.bbox": "tight",
        "pdf.fonttype": 42, "ps.fonttype": 42, "axes.titlelocation": "left"})


def save(fig, path):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    fig.savefig(path)
    fig.savefig(os.path.splitext(path)[0] + ".pdf")
    plt.close(fig)
    print("figure:", path)


def plot_identification(t, y, yhat, u, name, path, m):
    style()
    nrow = 2 if u is not None else 1
    fig, axs = plt.subplots(nrow, 1, figsize=(COL_W, 1.6 * nrow + 0.3), sharex=True, squeeze=False)
    ax = axs[0, 0]
    ax.plot(t, y, color=OKABE["grey"], lw=0.9, label="Measured (filtered)")
    ax.plot(t, yhat, color=OKABE["blue"], ls="--", lw=1.2, label=f"Model, fit {m['fit_percent']:.1f}%")
    ax.set_ylabel("Speed (RPM)")
    ax.legend(loc="lower right")
    ax.set_title(f"{name.replace('_', ' ')}: K={m['K']:.2f} RPM/PWM, $\\tau$={m['tau']*1e3:.0f} ms")
    if u is not None:
        axs[1, 0].step(t, u, where="post", color=OKABE["black"], lw=0.9)
        axs[1, 0].set_ylabel("PWM (0-255)")
    axs[-1, 0].set_xlabel("Time (s)")
    save(fig, path)


def plot_step_compare(runs, sp, path, title=None, xlim=None, inset=None):
    """runs: list of dicts {t, y, label, color, ls} (optionally 'band': (t, lo, hi))."""
    style()
    fig, ax = plt.subplots(figsize=(COL_W, 2.3))
    ax.axhline(sp, color=OKABE["black"], lw=0.8, ls=":", label="Setpoint")
    for r in runs:
        if "band" in r:
            bt, lo, hi = r["band"]
            ax.fill_between(bt, lo, hi, color=r["color"], alpha=0.18, lw=0)
        ax.plot(r["t"], r["y"], color=r["color"], ls=r.get("ls", "-"), marker=r.get("marker"),
                ms=2.5, lw=1.1, label=r["label"])
    ax.set_xlabel("Time (s)"); ax.set_ylabel("Speed (RPM)")
    if xlim: ax.set_xlim(*xlim)
    ax.set_ylim(0, sp * 1.3)
    ax.legend(loc="lower right")
    if title: ax.set_title(title)
    save(fig, path)


def plot_convergence(curves, labels, colors, path, ylabel="Best cost  J (RPM s$^2$)"):
    """curves: list of 2-D arrays (generations x seeds) of best COST per generation."""
    style()
    fig, ax = plt.subplots(figsize=(COL_W, 2.2))
    for c, lab, col in zip(curves, labels, colors):
        g = np.arange(1, c.shape[0] + 1)
        med = np.median(c, axis=1); q1, q3 = np.percentile(c, [25, 75], axis=1)
        ax.fill_between(g, q1, q3, color=col, alpha=0.2, lw=0)
        ax.plot(g, med, color=col, label=f"{lab} (median, IQR)")
    ax.set_xlabel("Generation"); ax.set_ylabel(ylabel)
    ax.legend(loc="upper right")
    save(fig, path)
