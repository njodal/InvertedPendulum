"""Compare the controllers after tuning all of them in the same way.

Every controller gets the same search, number of trials, score, and training cases,
and is then scored on new cases. Prints the metrics behind docs/tuning.md and does
not change the gains of the project. Takes about one minute. Requires numpy.
Run: python3 scripts/compare_tuning.py [--noise DEGREES]
"""

import argparse
import os
from multiprocessing import Pool

# The matrices are tiny: one thread per process is faster. Set before numpy loads.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np

from cart_pendulum import (
    CONTROL_DT, DT, F_MAX, J, M, V_DRY, b, difference_estimator, g, kalman_estimator, l,
    lqr_gain, m, mu, pct_hierarchy, pid_angle, pid_position, random_force,
)

TRAINING_CASES, TEST_CASES, STRONG_CASES = 32, 300, 60
CANDIDATES, GENERATIONS, ELITE = 100, 20, 12  # cross-entropy search
DURATION = 5.0  # of each case [s]
T_PUSH = 0.5  # start of the push [s]
FALL = 1000.0  # score of a case in which the pendulum falls
# Score: the integral of the sum of (value / scale)^2. The values are the tilt [deg],
# the cart velocity [m/s] (I) or its distance to the target [m] (II), and the force [N].
SCALES = {
    "balanced": {"I": (5.0, 0.2, 5.0), "II": (10.0, 0.3, 10.0)},
    "less force": {"I": (5.0, 0.2, 2.0), "II": (10.0, 0.3, 4.0)},
}
ESTIMATORS = {
    "differences": lambda *noise: difference_estimator(),
    "Kalman filter": kalman_estimator,
}


def lqr(*weights):
    """LQR with a diagonal Q and R = 1. Each weight may be an array of candidates."""
    diagonals, which = np.unique(np.transpose(weights), axis=0, return_inverse=True)
    gains = np.array([lqr_gain(np.diag(q), 1.0) for q in np.atleast_2d(diagonals)])
    K = gains[np.ravel(which)].T
    return lambda t, s: -np.sum(K * s, axis=0)


CONTROLLERS = {  # name: (controller from its gains, current gains, factor to search)
    "PID": (pid_angle, (40, 100, 3), 30),
    "PID + velocity": (
        lambda kp, ki, kd, kv: pid_position(kp, ki, kd, 0.0, kv), (90, 1, 13, 0.19), 30),
    "PID + position": (pid_position, (90, 1, 13, 0.17, 0.19), 30),
    "LQR": (lqr, (500, 5, 50, 5), 900),  # the weights Q / R, not the gains
    "PCT": (
        lambda k1, k2, k3, k4, leak: pct_hierarchy(k1, k2, k3, k4, leak=leak),
        (0.55, 2.4, 32, 21, 19), 30),
}
MAX_LEAK = 1 / CONTROL_DT  # above it, the sampled integrator of PCT overshoots
PROBLEMS = {"I": list(CONTROLLERS), "II": ["PID + position", "LQR", "PCT"]}


def dynamics(s, F, push_cart, push_pend):
    """The model of cart_pendulum.py, for many simulations at once."""
    _, v, th, w = s
    c, sn = np.cos(th), np.sin(th)
    dry = mu * np.tanh(v / V_DRY)
    cart = (F + push_cart + push_pend - b * v + m * l * w**2 * sn
            - dry * ((M + m) * g - m * l * w**2 * c))
    pend = m * g * l * sn + push_pend * l * c
    a = m * l * c
    a_dry = a - dry * m * l * sn  # the normal force depends on the angular acceleration
    det = (M + m) * J - a * a_dry
    return np.array([
        v, (J * cart - a_dry * pend) / det, w, ((M + m) * pend - a * cart) / det])


def make_cases(problem, count, seed, strong=False):
    """Random pushes (I) or moves (II), always with the random force."""
    rng = np.random.default_rng(seed)
    sign = rng.choice([-1, 1], count)
    on_cart = np.zeros(count, bool) if strong else np.arange(count) % 2 == 0
    length = np.where(on_cart, 0.15, 0.1)
    push, start = np.zeros(count), np.zeros(count)
    if strong:  # on the pendulum: impulses of 0.25 to 0.5 N s
        length = rng.uniform(0.05, 0.2, count)
        push = sign * rng.uniform(0.25, 0.5, count) / length
    elif problem == "I":
        push = sign * np.where(on_cart, rng.uniform(3, 15, count), rng.uniform(0.3, 2, count))
    else:  # the target is at 0
        start = sign * rng.uniform(0.4, 1.5, count)
    seeds = rng.integers(2**31, size=count)
    wind = np.array([random_force(DURATION, int(k)) for k in seeds]).T
    return {"start": start, "push": push, "length": length, "on_cart": on_cart, "wind": wind}


def simulate(name, candidates, cases, problem, scales, estimator, noise, seed):
    """Returns (score, stayed up, maximum tilt [deg]), of shape (candidates, cases)."""
    shape = len(candidates), len(cases["push"])
    gains = np.repeat(np.transpose(candidates).astype(float), shape[1], axis=1)
    control, estimate = CONTROLLERS[name][0](*gains), ESTIMATORS[estimator](*noise)
    start, push, length, on_cart = (
        np.tile(cases[k], shape[0]) for k in ("start", "push", "length", "on_cart"))
    wind = np.tile(cases["wind"], shape[0])
    tilt_scale, cart_scale, force_scale = scales
    rng = np.random.default_rng(seed)
    hold = round(CONTROL_DT / DT)
    s = np.zeros((4, start.size))
    s[0] = start
    F, score, tilt = np.zeros((3, start.size))
    up = np.ones(start.size, bool)
    with np.errstate(all="ignore"):  # bad candidates may diverge
        for k in range(round(DURATION / DT)):
            if k % hold == 0:
                # The same noise for every candidate, so that they compete equally.
                errors = np.tile(rng.standard_normal((2, shape[1])), shape[0])
                z = s[[0, 2]] + np.array([[noise[1]], [noise[0]]]) * errors
                F = np.clip(np.nan_to_num(control(k * DT, estimate(z, F))), -F_MAX, F_MAX)
                cart = s[1] if problem == "I" else s[0]
                score += CONTROL_DT * (
                    (np.degrees(s[2]) / tilt_scale) ** 2 + (cart / cart_scale) ** 2
                    + (F / force_scale) ** 2)
            p = push * ((k * DT >= T_PUSH) & (k * DT < T_PUSH + length))
            d = F, p * on_cart, p * ~on_cart + wind[k]
            k1 = dynamics(s, *d)
            k2 = dynamics(s + DT / 2 * k1, *d)
            k3 = dynamics(s + DT / 2 * k2, *d)
            k4 = dynamics(s + DT * k3, *d)
            s = s + DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            up &= abs(s[2]) < np.pi / 2
            s = np.where(up, s, 0.0)  # stop simulating the ones that fell
            tilt = np.maximum(tilt, np.degrees(abs(s[2])))
    return tuple(y.reshape(shape) for y in (np.where(up, score, FALL), up, tilt))


def tune(key, noise):
    """Cross-entropy search: sample around the best candidates, again and again."""
    estimator, weighting, problem, name = key
    _, current, factor = CONTROLLERS[name]
    low, high = np.log(np.array(current) / factor), np.log(np.array(current) * factor)
    if name == "PCT":
        high[4] = np.log(MAX_LEAK)
    cases = make_cases(problem, TRAINING_CASES, seed=1)
    rng = np.random.default_rng(0)
    x = rng.uniform(low, high, (CANDIDATES, len(low)))
    best, best_score = None, np.inf
    for _ in range(GENERATIONS):
        score = simulate(name, np.exp(x), cases, problem, SCALES[weighting][problem],
                         estimator, noise, seed=2)[0].mean(axis=1)
        order = np.argsort(score)
        if score[order[0]] < best_score:
            best, best_score = np.exp(x[order[0]]), score[order[0]]
        elite = x[order[:ELITE]]
        spread = 1.15 * elite.std(axis=0) + 0.02  # wider, not to settle too early
        x = np.clip(rng.normal(elite.mean(axis=0), spread, x.shape), low, high)
    return best


def evaluate(args):
    """Tune, then score the current and the tuned gains on the test cases."""
    key, noise = args
    estimator, weighting, problem, name = key
    tuned = tune(key, noise)
    candidates = np.array([CONTROLLERS[name][1], tuned], float)
    scales = SCALES[weighting][problem]
    score, up, _ = simulate(name, candidates, make_cases(problem, TEST_CASES, seed=3),
                            problem, scales, estimator, noise, seed=4)
    strong = simulate(name, candidates, make_cases("I", STRONG_CASES, 5, strong=True),
                      "I", scales, estimator, noise, seed=6)[1]
    return tuned, score, (~up).sum(axis=1), strong.sum(axis=1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--noise", type=float, default=0.1, help="angle noise, std [deg]")
    degrees = parser.parse_args().noise
    # Position noise equal to the rod-tip displacement that the angle noise implies.
    noise = np.radians(degrees), 2 * l * np.radians(degrees)
    keys = [(e, w, p, n) for e in ESTIMATORS for w in SCALES for p in PROBLEMS
            for n in PROBLEMS[p]]
    with Pool(max(1, (os.cpu_count() or 2) - 2)) as pool:
        results = dict(zip(keys, pool.map(evaluate, [(k, noise) for k in keys], chunksize=1)))
    print(f"Sensor noise: {degrees} deg, {1000 * noise[1]:.1f} mm")
    print("For the current and the tuned gains: mean score and difference with PCT, "
          f"falls in {TEST_CASES} new cases, strong pushes withstood of {STRONG_CASES}")
    for e in ESTIMATORS:
        for w in SCALES:
            for p, names in PROBLEMS.items():
                print(f"\n{e}, {w}, Problem {p}")
                pct = results[e, w, p, "PCT"][1].mean(axis=1)
                for n in names:
                    tuned, score, falls, strong = results[e, w, p, n]
                    mean = score.mean(axis=1)
                    print(f"  {n:15}" + " |".join(
                        f" {label} {mean[i]:6.2f} ({100 * (mean[i] / pct[i] - 1):+4.0f}%), "
                        f"{falls[i]} falls, {strong[i]} strong"
                        for i, label in enumerate(("current", "tuned")))
                        + f" | improves {100 * (1 - mean[1] / mean[0]):3.0f}%"
                        + " | " + " ".join(f"{x:.3g}" for x in tuned))


if __name__ == "__main__":
    main()
