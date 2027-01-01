"""Compare how controllers and velocity estimators tolerate sensor noise.

Balances from upright at increasing noise levels, with and without pushes. Prints
the metrics and renders images/noise-comparison.png, which shows the runs without
pushes. Takes one to two minutes. Requires numpy and matplotlib.
Run: python3 scripts/compare_noise.py
"""

import os
from multiprocessing import Pool

# The matrices are tiny: one thread per process is faster. Set before numpy loads.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.ticker import NullLocator

from cart_pendulum import difference_estimator, kalman_estimator, l, with_sensors
from compare_controllers import (
    AXIS, CONTROLLERS, GRID, INK, MUTED, OUT, PUSHES, simulate_forces,
)

ANGLE_NOISE = [0.1, 0.2, 0.5, 0.7, 1.0, 1.5, 2.0, 3.0, 5.0, 7.0, 10.0]  # std [deg]
RUNS = 20  # per case and noise level, each with its own random seed
DURATION = 10.0  # [s]
WARM_UP = 2.0  # excluded from the RMS values [s]
ESTIMATORS = {  # name: (function of the angle and position noise, line style)
    "difference": (lambda *noise: difference_estimator(), (0, (3, 1.5))),
    "Kalman filter": (kalman_estimator, "-"),
}
CASES = [(c, e) for c in CONTROLLERS for e in ESTIMATORS]
PUSH_TIMES = {"cart": 1.0, "pendulum": 5.0}  # [s]


def trial(args):
    """Returns whether the pendulum stayed up, RMS angle [deg], and RMS force [N]."""
    (controller, estimator), pushed, degrees, seed = args
    # Position noise equal to the rod-tip displacement that the angle noise implies.
    noise = np.radians(degrees), 2 * l * np.radians(degrees)
    control = with_sensors(
        CONTROLLERS[controller][0](), ESTIMATORS[estimator][0](*noise), *noise,
        np.random.default_rng(seed),
    )
    pushes = [
        (PUSH_TIMES[where], length, where, force)
        for where, (length, force) in PUSHES.items()
    ] if pushed else []
    with np.errstate(all="ignore"):  # a fallen pendulum may diverge
        states, force = simulate_forces(control, DURATION, pushes)
        angle = states[:, 2]
        up = bool(np.all(abs(angle) < np.pi / 2))
        start = round(len(states) * WARM_UP / DURATION)
        rms = [np.sqrt(np.mean(y[start:] ** 2)) for y in (np.degrees(angle), force)]
    return up, *rms


def measure(pushed):
    """Per case, a row per noise level: runs still up [%], RMS angle, RMS force."""
    keys = [(c, pushed, a, k) for c in CASES for a in ANGLE_NOISE for k in range(RUNS)]
    with Pool(max(1, (os.cpu_count() or 2) - 2)) as pool:
        trials = np.array(pool.map(trial, keys, chunksize=4))
    trials = trials.reshape(len(CASES), len(ANGLE_NOISE), RUNS, 3)
    results = {}
    for case, levels in zip(CASES, trials):
        rows = []
        for runs in levels:
            up = runs[:, 0].mean()
            # RMS values only make sense while every run stays up.
            rms = runs[:, 1:].mean(axis=0) if up == 1 else [np.nan, np.nan]
            rows.append([100 * up, *rms])
        results[case] = np.array(rows)
    return results


def print_metrics(results):
    for (controller, estimator), rows in results.items():
        print(f"\n  {controller}, {estimator}")
        for degrees, (up, angle, force) in zip(ANGLE_NOISE, rows):
            rms = "" if np.isnan(angle) else (
                f", RMS angle {angle:4.2f} deg, RMS force {force:4.1f} N")
            print(f"    noise {degrees:4.1f} deg, {2000 * l * np.radians(degrees):5.1f} mm:"
                  f" up in {up:3.0f}% of runs{rms}")


def plot(path, results):
    plt.rcParams.update({
        "font.size": 10, "text.color": INK, "axes.edgecolor": AXIS,
        "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
    })
    fig, axes = plt.subplots(1, 3, figsize=(11, 4.5))
    titles = ("Runs still upright after 10 s (%)", "RMS pendulum angle (°)",
              "RMS control force (N)")
    for i, (ax, title) in enumerate(zip(axes, titles)):
        for (controller, estimator), rows in results.items():
            ax.plot(ANGLE_NOISE, rows[:, i], color=CONTROLLERS[controller][1], lw=2,
                    ls=ESTIMATORS[estimator][1], marker="o", ms=5, clip_on=False,
                    label=f"{controller.split(' (')[0]}, {estimator}")
        ax.set_title(title, loc="left", fontsize=11, color=INK)
        ax.set_xscale("log")
        ax.set_xticks([0.1, 0.2, 0.5, 1, 2, 5, 10], ["0.1", "0.2", "0.5", "1", "2", "5", "10"])
        ax.xaxis.set_minor_locator(NullLocator())
        ax.set_xlabel("Angle noise, standard deviation (°)")
        ax.set_ylim(bottom=0)
        ax.grid(axis="y", color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.tick_params(length=0, pad=7)
        ax.set_xlim(0.09, 11)
    fig.legend(*axes[0].get_legend_handles_labels(), loc="upper left",
               bbox_to_anchor=(0.02, 1.0), ncols=5, frameon=False,
               fontsize=9, columnspacing=1.2, handlelength=2.2)
    fig.tight_layout(rect=(0, 0, 1, 0.87), w_pad=2.5)
    fig.savefig(path, dpi=150, facecolor="white")


if __name__ == "__main__":
    without_pushes = measure(pushed=False)
    print("Without pushes")
    print_metrics(without_pushes)
    print("\nWith a push on the cart and another on the pendulum")
    print_metrics(measure(pushed=True))
    plot(OUT / "noise-comparison.png", without_pushes)
