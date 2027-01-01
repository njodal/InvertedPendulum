"""Compare the controllers while a random force keeps unbalancing the pendulum.

Prints the metrics and renders images/disturbance-comparison.png. Every controller
receives the same random forces. Requires numpy and matplotlib.
Run: python3 scripts/compare_disturbance.py
"""

import os
from multiprocessing import Pool

# The matrices are tiny: one thread per process is faster. Set before numpy loads.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from cart_pendulum import DT, random_force
from compare_controllers import (
    AXIS, CONTROLLERS, GRID, INK, MUTED, OUT, simulate_forces,
)

RUNS = 40  # each with its own random seed
DURATION = 30.0  # [s]


def trial(args):
    """Returns the pendulum angle [deg], cart position [m], and control force [N]."""
    controller, seed = args
    force = random_force(DURATION, seed)
    states, F = simulate_forces(CONTROLLERS[controller][0](), DURATION, disturbance=force)
    return np.degrees(states[:, 2]), states[:, 0], F


def measure():
    """Per controller, an array of (run, quantity, step)."""
    keys = [(c, seed) for c in CONTROLLERS for seed in range(RUNS)]
    with Pool(max(1, (os.cpu_count() or 2) - 2)) as pool:
        trials = np.array(pool.map(trial, keys))
    return dict(zip(CONTROLLERS, trials.reshape(len(CONTROLLERS), RUNS, 3, -1)))


def rms(y, axis=None):
    return np.sqrt(np.mean(y**2, axis=axis))


def print_metrics(results):
    for name, runs in results.items():
        angle, x, F = runs.transpose(1, 0, 2)
        up = np.mean(np.all(abs(angle) < 90, axis=1))
        print(f"{name:25} up in {100 * up:.0f}% of runs, RMS angle {rms(angle):.1f} deg, "
              f"max angle {abs(angle).max():.1f} deg, RMS force {rms(F):.2f} N, "
              f"RMS cart position at 10 s {rms(x[:, round(10 / DT)]):.2f} m, "
              f"at 30 s {rms(x[:, -1]):.2f} m, farthest {abs(x).max():.2f} m")


def plot(path, results):
    plt.rcParams.update({
        "font.size": 10, "text.color": INK, "axes.edgecolor": AXIS,
        "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
    })
    fig, axes = plt.subplots(1, 2, figsize=(9, 4))
    for name, runs in results.items():
        if name.startswith("PID (angle"):
            continue  # its cart moves away many meters and would hide the others
        x, color = runs[:, 1], CONTROLLERS[name][1]
        t = np.arange(x.shape[1]) * DT
        axes[0].plot(t, x[0], color=color, lw=2, label=name)
        axes[1].plot(t, rms(x, axis=0), color=color, lw=2)
    titles = "Cart position in one run (m)", f"RMS cart position over {RUNS} runs (m)"
    for ax, title in zip(axes, titles):
        ax.set_title(title, loc="left", fontsize=11, color=INK)
        ax.set_xlabel("Time (s)")
        ax.grid(axis="y", color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.tick_params(length=0)
        ax.set_xlim(0, DURATION)
    axes[1].set_ylim(bottom=0)
    fig.legend(*axes[0].get_legend_handles_labels(), loc="upper left",
               bbox_to_anchor=(0.04, 1.0), ncols=4, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.92), w_pad=2.5)
    fig.savefig(path, dpi=150, facecolor="white")


if __name__ == "__main__":
    results = measure()
    print_metrics(results)
    plot(OUT / "disturbance-comparison.png", results)
