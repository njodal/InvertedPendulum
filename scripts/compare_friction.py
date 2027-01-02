"""Compare how the controllers cope with dry friction they know nothing about.

Each controller runs with a plain Kalman filter and with one that also estimates
the unknown force on the cart, which is then canceled. Prints the metrics and
renders images/friction-comparison.png. Requires numpy and matplotlib.
Run: python3 scripts/compare_friction.py
"""

import os
from multiprocessing import Pool

# The matrices are tiny: one thread per process is faster. Set before numpy loads.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import cart_pendulum as cp
from compare_controllers import (
    AXIS, CONTROLLERS, GRID, INK, MUTED, OUT, PUSHES, simulate_forces,
)

NAMES = ["LQR (angle and position)", "PID + position", "PCT (Johnson 2020)"]
FRICTION = [0.0, 0.01, 0.05, 0.1, 0.15, 0.2]  # coefficient, mu
SHOWN = 0.1  # coefficient of the time plots
NOISE = np.radians(0.1), 2 * cp.l * np.radians(0.1)  # angle [rad], position [m]
RUNS = 8  # per case, each with its own random seed
DURATION = 16.0  # [s]
PUSH_TIMES = {"cart": 1.0, "pendulum": 5.0}  # [s]
SETTLED = 11.0  # the swing is measured from here on [s]


def trial(args):
    name, rejection, friction, seed = args
    cp.mu = friction
    control = CONTROLLERS[name][0]()
    if rejection:
        control, estimate = cp.with_force_rejection(control), cp.force_estimator(*NOISE)
    else:
        estimate = cp.kalman_estimator(*NOISE)
    sensed = cp.with_sensors(control, estimate, *NOISE, np.random.default_rng(seed))
    pushes = [(PUSH_TIMES[where], length, where, force)
              for where, (length, force) in PUSHES.items()]
    states, force = simulate_forces(sensed, DURATION, pushes)
    x = states[:, 0]
    after_cart = slice(round(PUSH_TIMES["cart"] / cp.DT), round(PUSH_TIMES["pendulum"] / cp.DT))
    late = slice(round(SETTLED / cp.DT), None)
    metrics = (
        abs(x[late]).max(), np.degrees(abs(states[late, 2])).max(),
        abs(x[after_cart]).max(), np.sqrt(np.mean(force[late] ** 2)),
    )
    return metrics, x


def measure():
    """Mean metrics, and the cart position of the first run, per case."""
    cases = [(n, r, f) for n in NAMES for r in (False, True) for f in FRICTION]
    keys = [(*case, seed) for case in cases for seed in range(RUNS)]
    with Pool(max(1, (os.cpu_count() or 2) - 2)) as pool:
        trials = pool.map(trial, keys, chunksize=2)
    return {
        case: (np.mean([t[0] for t in trials[i * RUNS:(i + 1) * RUNS]], axis=0),
               trials[i * RUNS][1])
        for i, case in enumerate(cases)
    }


def print_metrics(results):
    for name in NAMES:
        for rejection in (False, True):
            print(f"\n{name}, {'with' if rejection else 'without'} force rejection")
            for friction in FRICTION:
                swing, angle, cart, force = results[name, rejection, friction][0]
                print(f"  mu {friction:4.2f}: cart swings +-{100 * swing:5.1f} cm, pendulum"
                      f" +-{angle:4.1f} deg, RMS force {force:4.1f} N; max displacement"
                      f" after the push on the cart {100 * cart:4.1f} cm")


def plot(path, results):
    plt.rcParams.update({
        "font.size": 10, "text.color": INK, "axes.edgecolor": AXIS,
        "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
    })
    fig, axes = plt.subplots(2, 2, figsize=(10, 6.6))
    styles = {False: (0, (3, 1.5)), True: "-"}
    for ax, name in zip(axes.flat, NAMES):
        for rejection, style in styles.items():
            x = 100 * results[name, rejection, SHOWN][1]
            ax.plot(np.arange(len(x)) * cp.DT, x, color=CONTROLLERS[name][1],
                    ls=style, lw=2 if rejection else 1.5)
        ax.set_title(f"{name.split(' (')[0]}: cart position (cm), μ = {SHOWN:g}",
                     loc="left", fontsize=11, color=INK)
        ax.set_xlabel("Time (s)")
        ax.set_xlim(0, DURATION)
        ax.set_ylim(-16, 34)
    last = axes[1, 1]
    for name in NAMES:
        for rejection, style in styles.items():
            last.plot(FRICTION, [100 * results[name, rejection, f][0][0] for f in FRICTION],
                      color=CONTROLLERS[name][1], ls=style, lw=2, marker="o", ms=5,
                      clip_on=False, label=name.split(" (")[0] + (
                          ", with force rejection" if rejection else ", without"))
    last.set_title("How far the cart keeps swinging (± cm)", loc="left",
                   fontsize=11, color=INK)
    last.set_xlabel("Dry friction coefficient, μ")
    last.set_ylim(bottom=0)
    last.set_xlim(left=0)
    last.set_xticks([0, 0.05, 0.1, 0.15, 0.2], ["0", "0.05", "0.1", "0.15", "0.2"])
    for ax in axes.flat:
        ax.grid(axis="y", color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.tick_params(length=0, pad=6)
    fig.legend(*last.get_legend_handles_labels(), loc="upper left",
               bbox_to_anchor=(0.03, 1.0), ncols=3, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.91), h_pad=2, w_pad=2.5)
    fig.savefig(path, dpi=150, facecolor="white")


if __name__ == "__main__":
    results = measure()
    print_metrics(results)
    plot(OUT / "friction-comparison.png", results)
