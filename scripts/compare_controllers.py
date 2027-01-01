"""Compare how the controllers reject the same pushes and move the cart.

Prints the metrics and renders images/controller-comparison.png (pushes only). Requires numpy
and matplotlib. Run: python3 scripts/compare_controllers.py
"""

import os
from multiprocessing import Pool
from pathlib import Path

# The matrices are tiny: one thread per process is faster. Set before numpy loads.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from cart_pendulum import (
    DT, F_MAX, go_to, pct_hierarchy, pid_angle, pid_position, pid_velocity, simulate,
)

OUT = Path(__file__).resolve().parent.parent / "images"
CONTROLLERS = {
    "PID (angle only)": (pid_angle, "#257de0"),
    "LQR (angle and position)": (lambda: go_to(0, 0, 0), "#f47230"),
    "PID + velocity": (pid_velocity, "#e0368c"),
    "PID + position": (pid_position, "#00b894"),
    "PCT (Johnson 2020)": (pct_hierarchy, "#8e44ad"),
}
T_PUSH = 0.5  # start of the push [s]
PUSHES = {  # where: (duration [s], force [N])
    "cart": (0.15, 10.0),
    "pendulum": (0.1, 1.0),
}
MOVE = -1.2  # Problem II: target cart position, starting from 0 [m]
MOVERS = {  # controllers that can move the cart to a target
    "LQR": lambda: go_to(0, MOVE, 0),
    "PID + position": lambda: pid_position(target=MOVE),
    "PCT": lambda: pct_hierarchy(target=MOVE),
}
INK, MUTED, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"


def simulate_forces(control, duration, pushes=(), disturbance=None):
    """Start at rest upright. Returns the states and the applied control force."""
    forces = []

    def recorded(t, s):
        forces.append(np.clip(control(t, s), -F_MAX, F_MAX))
        return forces[-1]

    states = simulate([0, 0, 0, 0], recorded, duration, pushes, disturbance)
    return states, np.repeat(forces, len(states) // len(forces))


def run(make_control, where, force, duration):
    """Push the system at rest. Returns the states and the applied control force."""
    push = (T_PUSH, PUSHES[where][0], where, force)
    return simulate_forces(make_control(), duration, [push])


def survives(make_control, where, force):
    with np.errstate(all="ignore"):  # a fallen pendulum may diverge
        angle = run(make_control, where, force, 4.0)[0][:, 2]
    return bool(np.all(abs(angle) < np.pi / 2))


def largest_push(make_control, where, tolerance=0.05):
    """Largest push force [N] such that it and all the weaker ones are survived.

    The force increases in steps until the pendulum falls, and only then is the
    limit refined by bisection. Bisection alone is not enough: a controller may
    fall after a push and survive a stronger one.
    """
    step = PUSHES[where][1] / 20  # 20 steps up to the push of the comparison
    low = 0.0
    while survives(make_control, where, low + step):
        low += step
        if low > 100:
            return np.inf
    high = low + step
    while high - low > tolerance:
        mid = (low + high) / 2
        low, high = (mid, high) if survives(make_control, where, mid) else (low, mid)
    return low


def largest_push_of(args):
    name, where = args
    return largest_push(CONTROLLERS[name][0], where)


def print_metrics():
    keys = [(name, where) for where in PUSHES for name in CONTROLLERS]
    with Pool(max(1, (os.cpu_count() or 2) - 2)) as pool:
        largest = dict(zip(keys, pool.map(largest_push_of, keys, chunksize=1)))
    for where, (duration, force) in PUSHES.items():
        print(f"\n{force:g} N push on the {where} for {duration:g} s")
        for name, (make, _) in CONTROLLERS.items():
            s, F = run(make, where, force, 8.0)
            angle = np.degrees(abs(s[:, 2]))
            settled = np.nonzero(angle > 0.5)[0][-1] * DT - T_PUSH
            print(f"  {name:25} max angle {angle.max():4.1f} deg, "
                  f"within 0.5 deg after {settled:.1f} s, "
                  f"max |x| in 8 s {abs(s[:, 0]).max():.2f} m, "
                  f"final x {s[-1, 0]:.2f} m at {s[-1, 1]:.3f} m/s, max |F| {abs(F).max():.1f} N, "
                  f"largest push {largest[name, where]:.1f} N")


def print_move_metrics():
    print(f"\nMove the cart to {MOVE:g} m")
    for name, make in MOVERS.items():
        s, F = simulate_forces(make(), 10.0)
        x = s[:, 0] * np.sign(MOVE)  # positive toward the target
        settled = (np.nonzero(abs(x - abs(MOVE)) > 0.02)[0][-1] + 1) * DT
        print(f"  {name:25} initial motion away {-x.min():.2f} m, "
              f"overshoot {x.max() - abs(MOVE):.3f} m, "
              f"max angle {np.degrees(abs(s[:, 2])).max():.1f} deg, "
              f"within 2 cm after {settled:.1f} s, max |F| {abs(F).max():.1f} N")


def plot(path, duration=5.0):
    plt.rcParams.update({
        "font.size": 10, "text.color": INK, "axes.edgecolor": AXIS,
        "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
    })
    fig, axes = plt.subplots(3, 2, figsize=(9, 7), sharex=True, sharey="row")
    for col, (where, (length, force)) in enumerate(PUSHES.items()):
        for name, (make, color) in CONTROLLERS.items():
            s, F = run(make, where, force, duration)
            t = np.arange(len(s)) * DT
            for ax, y in zip(axes[:, col], (np.degrees(s[:, 2]), s[:, 0], F)):
                ax.plot(t, y, color=color, lw=2, label=name)
        axes[0, col].set_title(
            f"{force:g} N push on the {where} for {length:g} s",
            loc="left", fontsize=11, color=INK,
        )
        axes[2, col].set_xlabel("Time (s)")
        for ax in axes[:, col]:
            ax.axvspan(T_PUSH, T_PUSH + length, color=GRID, lw=0)
            ax.grid(axis="y", color=GRID, lw=0.8)
            ax.set_axisbelow(True)
            ax.spines[["top", "right", "left"]].set_visible(False)
            ax.tick_params(length=0)
            ax.set_xlim(0, duration)
    for ax, label in zip(axes[:, 0], (
        "Pendulum angle (°)", "Cart position (m)", "Control force (N)",
    )):
        ax.set_ylabel(label)
    axes[0, 0].annotate(
        "push", (T_PUSH, 1), (-4, -4), xycoords=("data", "axes fraction"),
        textcoords="offset points", ha="right", va="top", color=MUTED, fontsize=9,
    )
    fig.legend(*axes[0, 0].get_legend_handles_labels(), loc="upper left",
               bbox_to_anchor=(0.06, 1.0), ncols=3, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.align_ylabels()
    fig.savefig(path, dpi=150, facecolor="white")


if __name__ == "__main__":
    print_metrics()
    print_move_metrics()
    plot(OUT / "controller-comparison.png")
