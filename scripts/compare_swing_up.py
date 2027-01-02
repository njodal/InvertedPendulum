"""Compare the ways to swing the pendulum up and then balance it.

Prints the metrics without disturbances, and over many runs with a random force on
the pendulum. Every combination receives the same random forces. Requires numpy.
Run: python3 scripts/compare_swing_up.py
"""

import os
from multiprocessing import Pool

# The matrices are tiny: one thread per process is faster. Set before numpy loads.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np

from cart_pendulum import (
    DT, F_MAX, pct_hierarchy, pct_swing_up, pid_position, pid_velocity,
    random_force, simulate, swing_up,
)
from liquid_network import liquid_network
from sensory_network import trained_network

COMBINATIONS = {
    "Energy, LQR": swing_up,
    "Energy, PID + velocity": lambda: swing_up(pid_velocity()),
    "Energy, PID + position": lambda: swing_up(pid_position()),
    "Energy, PCT": lambda: swing_up(pct_hierarchy()),
    "PCT, PCT": pct_swing_up,
    "Energy, sensory network": lambda: swing_up(trained_network()),
    "Energy, liquid network": lambda: swing_up(liquid_network(problem="II")),
}
SEEDS = range(200, 300)  # the PCT gains were tuned with other seeds
DURATION = 12.0  # [s]
UPRIGHT = 0.1  # [rad]


def trial(args):
    """Returns whether it stays up, the arrival time [s], the largest tilt from then
    on [deg], the cart range [m], and the peak force [N]. No random force if seed
    is None."""
    name, seed = args
    control, forces = COMBINATIONS[name](), []

    def recorded(t, s):
        forces.append(np.clip(control(t, s), -F_MAX, F_MAX))
        return forces[-1]

    force = None if seed is None else random_force(DURATION, seed)
    states = simulate([0, 0, np.pi, 0], recorded, DURATION, disturbance=force)
    x, tilt = states[:, 0], abs((states[:, 2] + np.pi) % (2 * np.pi) - np.pi)
    arrived = np.nonzero(tilt < UPRIGHT)[0]
    first = arrived[0] if len(arrived) else len(tilt) - 1
    largest = np.degrees(tilt[first:].max())
    return largest < 90, first * DT, largest, x.min(), x.max(), np.abs(forces).max()


def main():
    keys = [(name, seed) for name in COMBINATIONS for seed in (None, *SEEDS)]
    with Pool(max(1, (os.cpu_count() or 2) - 2)) as pool:
        trials = np.array(pool.map(trial, keys, chunksize=4), dtype=float)
    trials = trials.reshape(len(COMBINATIONS), 1 + len(SEEDS), -1)
    print("Without random force:")
    for name, (up, time, tilt, left, right, peak) in zip(COMBINATIONS, trials[:, 0]):
        print(f"{name:23} {'stays up' if up else 'falls'}, arrives at {time:.1f} s, "
              f"then max tilt {tilt:.1f} deg, cart {left:.2f} to {right:.2f} m, "
              f"peak force {peak:.1f} N")
    print(f"With random force, {len(SEEDS)} runs:")
    for name, runs in zip(COMBINATIONS, trials[:, 1:]):
        up, time, tilt, left, right, peak = runs.T
        print(f"{name:23} stays up in {100 * up.mean():.0f}%, arrives at "
              f"{np.median(time):.1f} s (median), {time.max():.1f} s (slowest), then max "
              f"tilt {tilt.max():.1f} deg, cart farthest "
              f"{max(-left.min(), right.max()):.2f} m, peak force {np.median(peak):.1f} N "
              "(median)")


if __name__ == "__main__":
    main()
