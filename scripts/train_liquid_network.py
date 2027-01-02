"""Train the network of liquid_network.py and compare it.

Trains several networks for each problem with an evolution strategy (CMA-ES), on new
random cases in every generation, and as many with time constants that do not depend
on the input. They are then scored as in compare_tuning.py, on cases not used for
training. Prints the metrics behind docs/controllers/liquid-network.md and saves the
best network of each problem, chosen on other cases, in liquid_network.json.
Takes about ten minutes. Requires numpy and numba.
Run: python3 scripts/train_liquid_network.py
"""

import json
import os
from multiprocessing import Pool

# The matrices are small: one thread per process is faster. Set before numpy loads.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np
from numba import njit

import compare_tuning as ct
from cart_pendulum import CONTROL_DT, F_MAX, J, M, V_DRY, b, g, l, m, mu
from liquid_network import (
    NEURONS, PARAMETERS, SENSOR_SCALES, SIZES, WEIGHTS, liquid_network, split)


def change_target(make):
    """Make a controller that holds the cart where it starts until HOLD, then at 0."""
    def changing(*parameters):
        control, start = make(*parameters), None

        def changed(t, s):
            nonlocal start
            start = s[0] if start is None else start
            return control(t, np.array([s[0] - (start if t < HOLD - 1e-9 else 0), *s[1:]]))

        return changed

    return changing


for liquid, label in ((True, "Liquid"), (False, "Fixed")):
    ct.CONTROLLERS[label] = (
        lambda *p, liquid=liquid: liquid_network(*p, liquid=liquid), None, None)
for name in ("Liquid", "Fixed", *ct.PROBLEMS["II"]):
    ct.CONTROLLERS[name + ", change"] = change_target(ct.CONTROLLERS[name][0]), None, None
NOISE = np.radians(0.1), 2 * l * np.radians(0.1)  # as in compare_tuning.py
SCALES = ct.SCALES["balanced"]
NETWORKS = 8  # trained for each problem and type
GENERATIONS, CANDIDATES = 1500, 24
CASES, OTHER_CASES = 12, 4  # of the problem and of the other one, new every generation
OTHER_WEIGHT = 0.1  # of the score on the other problem
STEP0 = 0.3  # initial step size of the search
DT = 0.005  # simulation step while training [s]; the scores use the one of the project
LONG, LONG_CASES = 60.0, 100  # duration of the long test [s] and its cases
HOLD = 1.0  # in the cases in which the target changes, time before the change [s]
TILT_LIMIT = 1.0  # while training, the case ends beyond this tilt [rad]


@njit(cache=True)
def accelerations(v, th, w, F, push_cart, push_pend):
    """The model of cart_pendulum.py."""
    c, sn = np.cos(th), np.sin(th)
    dry = mu * np.tanh(v / V_DRY)
    cart = (F + push_cart + push_pend - b * v + m * l * w**2 * sn
            - dry * ((M + m) * g - m * l * w**2 * c))
    pend = m * g * l * sn + push_pend * l * c
    a = m * l * c
    a_dry = a - dry * m * l * sn  # the normal force depends on the angular acceleration
    det = (M + m) * J - a * a_dry
    return (J * cart - a_dry * pend) / det, ((M + m) * pend - a * cart) / det


@njit(cache=True)
def episode(W, Wx, Wth, bias, leak, rate, goal, out, out_bias, liquid, problem, scales, seed):
    """Score of one network in one random case, as the cases of compare_tuning.py.

    In half of those of Problem II, the network first balances at the start, and the
    target changes after HOLD. This part is not scored.

    If the pendulum falls, the score is larger the sooner it falls, which guides the
    search while no network balances yet.
    """
    np.random.seed(seed)
    sign = 1.0 if np.random.random() < 0.5 else -1.0
    on_cart = seed % 2 == 0
    length = 0.15 if on_cart else 0.1
    x = push = v = th = w = F = score = 0.0
    if problem == 1:
        push = sign * (np.random.uniform(3, 15) if on_cart else np.random.uniform(0.3, 2))
    else:
        x = sign * np.random.uniform(0.4, 1.5)
    target = x
    change = HOLD if problem == 2 and seed % 2 == 1 else 0.0
    keep = np.exp(-DT / 0.3)  # random force, as in cart_pendulum.random_force
    wind = 0.05 * np.random.normal()
    h, new = np.zeros(NEURONS), np.zeros(NEURONS)
    for k in range(round((change + ct.DURATION) / DT)):
        if k * DT >= change - 1e-9:
            target = 0.0
        if k % round(CONTROL_DT / DT) == 0:
            zx = (x - target + NOISE[1] * np.random.normal()) / SENSOR_SCALES[0]
            zth = (th + NOISE[0] * np.random.normal()) / SENSOR_SCALES[1]
            F = out_bias
            for i in range(NEURONS):
                drive = bias[i] + Wx[i] * zx + Wth[i] * zth
                for j in range(NEURONS):
                    drive += W[i, j] * h[j]
                f = rate[i] / (1 + np.exp(-drive))
                decay = leak[i] + f if liquid else leak[i]
                new[i] = (h[i] + CONTROL_DT * f * goal[i]) / (1 + CONTROL_DT * decay)
                F += out[i] * new[i]
            h[:] = new
            F = min(F_MAX, max(-F_MAX, F_MAX * F))
            cart = v if problem == 1 else x
            if k * DT >= change - 1e-9:
                score += CONTROL_DT * ((np.degrees(th) / scales[0]) ** 2
                                       + (cart / scales[1]) ** 2 + (F / scales[2]) ** 2)
        t = k * DT + 1e-9
        p = push if ct.T_PUSH <= t < ct.T_PUSH + length else 0.0
        d = F, p * on_cart, p * (not on_cart) + wind
        v1, w1 = v, w
        a1, e1 = accelerations(v1, th, w1, *d)
        v2, w2 = v + DT / 2 * a1, w + DT / 2 * e1
        a2, e2 = accelerations(v2, th + DT / 2 * w1, w2, *d)
        v3, w3 = v + DT / 2 * a2, w + DT / 2 * e2
        a3, e3 = accelerations(v3, th + DT / 2 * w2, w3, *d)
        v4, w4 = v + DT * a3, w + DT * e3
        a4, e4 = accelerations(v4, th + DT * w3, w4, *d)
        x += DT / 6 * (v1 + 2 * v2 + 2 * v3 + v4)
        th += DT / 6 * (w1 + 2 * w2 + 2 * w3 + w4)
        v += DT / 6 * (a1 + 2 * a2 + 2 * a3 + a4)
        w += DT / 6 * (e1 + 2 * e2 + 2 * e3 + e4)
        wind = keep * wind + 0.05 * np.sqrt(1 - keep**2) * np.random.normal()
        if abs(th) > TILT_LIMIT:
            return ct.FALL * (1.5 - k * DT / (change + ct.DURATION))
    return min(score, ct.FALL / 2)


def rate_candidates(candidates, liquid, problem, seeds):
    """Mean score of each candidate over the cases given by seeds."""
    result = []
    for x in candidates:
        p = split(x)
        parts = (p["recurrent"].reshape(NEURONS, NEURONS), p["position"], p["angle"], p["bias"],
                 np.exp(-p["log_tau"]), np.exp(p["log_rate"]), p["goal"], p["output"],
                 p["output_bias"][0])
        result.append(np.mean([episode(*parts, liquid, 1 if problem == "I" else 2,
                                       SCALES[problem], seed) for seed in seeds]))
    return np.array(result)


def first_guess(rng):
    """Random weights, with time constants from 0.02 s to 0.5 s."""
    p = split(0.5 * rng.normal(size=PARAMETERS))
    p["log_tau"] = np.log(rng.uniform(0.02, 0.5, NEURONS))
    p["log_rate"] = np.log(rng.uniform(2, 50, NEURONS))
    p["output"] = 0.5 * p["output"]
    p["output_bias"] = np.zeros(1)
    return np.concatenate([p[k] for k in SIZES])


def cma_es(x, objective, rng):
    """Evolution strategy with covariance adaptation (Hansen, arXiv 1604.00772).

    Every generation samples candidates around x and moves x toward the best ones,
    while it learns in which directions to sample, and how far.
    """
    n, half = len(x), CANDIDATES // 2
    share = np.log(half + 0.5) - np.log(np.arange(1, half + 1))
    share /= share.sum()
    mass = 1 / np.sum(share**2)
    c_path = (4 + mass / n) / (n + 4 + 2 * mass / n)
    c_step = (mass + 2) / (n + mass + 5)
    c_one = 2 / ((n + 1.3) ** 2 + mass)
    c_half = min(1 - c_one, 2 * (mass - 2 + 1 / mass) / ((n + 2) ** 2 + mass))
    damping = 1 + 2 * max(0, np.sqrt((mass - 1) / (n + 1)) - 1) + c_step
    typical = np.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n**2))  # length of a random vector
    path, step_path, step = np.zeros(n), np.zeros(n), STEP0
    C, axes, sizes = np.eye(n), np.eye(n), np.ones(n)
    for k in range(1, GENERATIONS + 1):
        y = (rng.standard_normal((CANDIDATES, n)) * sizes) @ axes.T
        y = y[np.argsort(objective(x + step * y))[:half]]
        move = share @ y
        x = x + step * move
        step_path = (1 - c_step) * step_path + np.sqrt(c_step * (2 - c_step) * mass) * (
            axes @ (axes.T @ move / sizes))
        length = np.linalg.norm(step_path)
        steady = length / np.sqrt(1 - (1 - c_step) ** (2 * k)) < (1.4 + 2 / (n + 1)) * typical
        path = (1 - c_path) * path + steady * np.sqrt(c_path * (2 - c_path) * mass) * move
        C = (1 - c_one - c_half) * C + c_one * np.outer(path, path) + c_half * (y.T * share) @ y
        step *= np.exp(c_step / damping * (length / typical - 1))
        if k % 10 == 0:
            values, axes = np.linalg.eigh((C + C.T) / 2)
            sizes = np.sqrt(np.maximum(values, 1e-14))
    return x


def train(args):
    liquid, problem, seed = args
    rng = np.random.default_rng(seed)

    def part(candidates, problem, count):
        # Even seeds push the cart and odd seeds the pendulum: half of each.
        seeds = 2 * rng.integers(2**30, size=count // 2)
        return rate_candidates(candidates, liquid, problem, np.concatenate([seeds, seeds + 1]))

    def objective(candidates):
        # A few cases of the other problem. Without them, the networks for Problem I
        # never see the cart far from the center, and fall once it wanders there.
        other = "II" if problem == "I" else "I"
        return (part(candidates, problem, CASES)
                + OTHER_WEIGHT * part(candidates, other, OTHER_CASES))

    return cma_es(first_guess(rng), objective, rng)


def score(name, candidates, problem, cases, seed=4, noise=NOISE, estimator="differences"):
    """Mean score and cases withstood by each candidate. The networks get raw signals."""
    points, up, _ = ct.simulate(name, candidates, cases, problem, SCALES[problem],
                                estimator, noise, seed)
    return points.mean(axis=1), up.sum(axis=1)


def minute(name, candidates, seed, estimator="differences"):
    """The score of Problem I in cases of a minute instead of 5 s."""
    short, ct.DURATION = ct.DURATION, LONG
    try:
        return score(name, candidates, "I", ct.make_cases("I", LONG_CASES, seed), seed + 1,
                     estimator=estimator)
    finally:
        ct.DURATION = short


def measure(args):
    """On new cases: the problem, the other one, strong pushes, 5 times the noise, a
    minute on Problem I, much longer than the cases used for training, and Problem II
    when the target changes after balancing for a while."""
    name, candidates, problem, estimator = args
    other = "II" if problem == "I" else "I"
    new = {p: ct.make_cases(p, ct.TEST_CASES, 3) for p in ct.PROBLEMS}
    strong = ct.make_cases("I", ct.STRONG_CASES, 5, strong=True)
    loud = tuple(5 * n for n in NOISE)
    return [score(name, candidates, problem, new[problem], estimator=estimator),
            score(name, candidates, other, new[other], estimator=estimator),
            score(name, candidates, "I", strong, seed=6, estimator=estimator),
            score(name, candidates, problem, new[problem], noise=loud, estimator=estimator),
            minute(name, candidates, 11, estimator),
            score(name + ", change", candidates, "II", new["II"], estimator=estimator)]


def validate(args):
    """Scores to choose the best network. It must also stay up for a minute
    and, for Problem II, when the target changes."""
    name, candidates, problem = args
    cases = ct.make_cases(problem, ct.TEST_CASES, 7)
    points, _ = score(name, candidates, problem, cases, 8)
    points = points + ct.FALL * (minute(name, candidates, 9)[1] < LONG_CASES)
    if problem == "II":
        up = score(name + ", change", candidates, problem, cases, 8)[1]
        points = points + ct.FALL * (up < ct.TEST_CASES)
    return points


def tune(key):
    return ct.tune(key, NOISE)


def report(label, results):
    parts = []
    for title, (points, up) in zip(("score", "other problem", "strong", "noise x5", "minute",
                                     "change"), results):
        if title in ("strong", "minute", "change"):
            count = {"strong": ct.STRONG_CASES, "minute": LONG_CASES}.get(title, ct.TEST_CASES)
            parts.append(f"{title} {np.median(up):.0f} of {count} (worst {up.min()})")
        else:
            parts.append(f"{title} {np.median(points):.2f} ({points.min():.2f} to "
                         f"{points.max():.2f}), never fall {(up == ct.TEST_CASES).sum()}"
                         f"/{len(up)}")
    print(f"  {label:28}" + "; ".join(parts), flush=True)


def main():
    kinds = [(liquid, p) for p in ct.PROBLEMS for liquid in (True, False)]
    jobs = [(*kind, 100 + i) for kind in kinds for i in range(NETWORKS)]
    others = [(e, "balanced", p, n) for p in ct.PROBLEMS for e in ct.ESTIMATORS
              for n in ct.PROBLEMS["II"]]
    rate_candidates([np.zeros(PARAMETERS)], True, "I", [0])  # compile once, before the processes
    with Pool(min(8, max(1, (os.cpu_count() or 2) - 2))) as pool:
        trained = pool.map_async(train, jobs, chunksize=1)
        gains = pool.map_async(tune, others, chunksize=1)
        trained = np.array(trained.get()).reshape(len(kinds), NETWORKS, PARAMETERS)
        gains = dict(zip(others, gains.get()))
        names = ["Liquid" if liquid else "Fixed" for liquid, _ in kinds]
        problems = [p for _, p in kinds]
        valid = pool.map(validate, zip(names, trained, problems), chunksize=1)
        tests = [(n, x, p, "differences") for n, x, p in zip(names, trained, problems)]
        tests += [(n, [gains[k]], k[2], k[0]) for k in others for n in [k[3]]]
        measured = pool.map(measure, tests, chunksize=1)
    saved = {}
    for problem in ct.PROBLEMS:
        print(f"\nTrained or tuned for Problem {problem}")
        for i, (liquid, p) in enumerate(kinds):
            if p == problem:
                report("Liquid" if liquid else "Fixed time constants", measured[i])
                print("    each:", measured[i][0][0].round(2), "| minute:", measured[i][4][1],
                      "| change:", measured[i][5][1])
                best = np.argmin(valid[i])
                report("  the best in validation",
                       [(a[best:best + 1], u[best:best + 1]) for a, u in measured[i]])
                if liquid:
                    saved[p] = [float(f"{x:.5g}") for x in trained[i, best]]
        for k, result in zip(others, measured[len(kinds):]):
            if k[2] == problem:
                report(f"{k[3]}, {k[0]}", result)
    WEIGHTS.write_text(json.dumps(saved) + "\n")


if __name__ == "__main__":
    main()
