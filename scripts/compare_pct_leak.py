"""Show what the leaky integrator in level 2 of the PCT hierarchy is for.

Prints the response to two pushes for several leaks, and compares the leaky
integrator with a level that only multiplies the error. Requires numpy and
matplotlib. Run: python3 scripts/compare_pct_leak.py
"""

import os
from multiprocessing import Pool

# The matrices are tiny: one thread per process is faster. Set before numpy loads.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np

from cart_pendulum import (
    CONTROL_DT, DT, F_MAX, J, difference_estimator, kalman_estimator, l, m,
    pct_hierarchy, pct_swing_up, random_force, simulate, with_sensors,
)
from compare_controllers import MOVE, PUSHES, T_PUSH, largest_push

LEAK = 19.0  # the default of pct_hierarchy


def proportional(**kwargs):
    """With this leak, the integrator forgets everything at each sample: its output
    is the current error / LEAK, as the leaky one settles to, without any memory."""
    return pct_hierarchy(ki=1 / (LEAK * CONTROL_DT), leak=1 / CONTROL_DT, **kwargs)


LEVELS = {"leaky": pct_hierarchy, "proportional": proportional}
NOISE = np.radians(0.2), 0.002  # standard deviations of the sensors [rad, m]
ESTIMATORS = {
    "kalman": lambda: kalman_estimator(*NOISE),
    "differences": difference_estimator,
}
RUNS = {"random force": 20, "swing-up": 100, "kalman": 20, "differences": 20}


def run(control, duration, start=(0, 0, 0, 0), **kwargs):
    """Returns the cart position [m], the tilt [deg], and the control force [N]."""
    forces = []

    def recorded(t, s):
        forces.append(np.clip(control(t, s), -F_MAX, F_MAX))
        return forces[-1]

    with np.errstate(all="ignore"):  # a fallen pendulum may diverge
        s = simulate(start, recorded, duration, **kwargs)
    tilt = abs((s[:, 2] + np.pi) % (2 * np.pi) - np.pi)
    return s[:, 0], np.degrees(tilt), np.array(forces)


def trial(args):
    """Returns whether it stays up, the RMS tilt [deg], and the RMS force [N]."""
    test, level, seed = args
    make = LEVELS[level]
    if test == "random force":
        _, tilt, F = run(make(), 30.0, disturbance=random_force(30.0, seed))
    elif test == "swing-up":
        _, tilt, F = run(pct_swing_up(balance=make()), 12.0, (0, 0, np.pi, 0),
                         disturbance=random_force(12.0, seed))
        arrived = np.nonzero(tilt < np.degrees(0.1))[0]
        tilt = tilt[arrived[0]:] if len(arrived) else tilt
    else:
        rng = np.random.default_rng(seed)
        control = with_sensors(make(), ESTIMATORS[test](), *NOISE, rng)
        _, tilt, F = run(control, 10.0)
    return tilt.max() < 90, np.sqrt(np.mean(tilt**2)), np.sqrt(np.mean(F**2))


def print_leaks():
    for leak in (0.0, 1.0, 5.0, 10.0, LEAK):
        for where, (duration, force) in PUSHES.items():
            x, tilt, _ = run(pct_hierarchy(leak=leak), 20.0,
                             pushes=[(T_PUSH, duration, where, force)])
            fallen = np.nonzero(~(tilt < 90))[0]
            result = (f"falls {fallen[0] * DT - T_PUSH:.1f} s after the push" if len(fallen)
                      else f"max tilt {tilt.max():.1f} deg, in the last 5 s "
                      f"{tilt[-round(5 / DT):].max():.1f} deg, cart farthest {abs(x).max():.2f} m")
            print(f"leak {leak:4g}, push on the {where:8}: {result}")


def largest_push_of(args):
    level, where = args
    return largest_push(LEVELS[level], where)


def print_levels():
    pushes = [(name, where) for name in LEVELS for where in PUSHES]
    with Pool(max(1, (os.cpu_count() or 2) - 2)) as pool:
        largest = dict(zip(pushes, pool.map(largest_push_of, pushes, chunksize=1)))
    for name, make in LEVELS.items():
        x, tilt, _ = run(make(target=MOVE), 10.0)
        settled = (np.nonzero(abs(x - MOVE) > 0.02)[0][-1] + 1) * DT
        print(f"{name:12} move: within 2 cm after {settled:.1f} s, max tilt "
              f"{tilt.max():.1f} deg; largest push withstood: "
              + ", ".join(f"{w} {largest[name, w]:.1f} N" for w in PUSHES))
    keys = [(t, name, 300 + k) for t, n in RUNS.items() for name in LEVELS for k in range(n)]
    with Pool(max(1, (os.cpu_count() or 2) - 2)) as pool:
        results = list(zip(keys, pool.map(trial, keys, chunksize=4)))
    for test in RUNS:
        for name in LEVELS:
            up, tilt, F = np.array([r for k, r in results if k[:2] == (test, name)], float).T
            print(f"{test:12} {name:12} stays up in {up.sum():.0f} of {len(up)} runs, median "
                  f"RMS tilt {np.median(tilt):.2f} deg, median RMS force {np.median(F):.1f} N")


def print_equivalent_gains(k1=0.55, k2=2.4, k3=32.0, k4=21.0):
    """Gains of the cart position and velocity, and of the angle and its rate."""
    length, inner = J / (m * l), k4 * k3
    outer = inner * k2 / LEAK
    gains = outer * k1, outer - k4, length * (inner + outer * k1), length * outer
    print("equivalent gains with the proportional level:", np.round(gains, 1))


if __name__ == "__main__":
    print_leaks()
    print_levels()
    print_equivalent_gains()
