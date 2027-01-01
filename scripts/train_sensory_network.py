"""Train the network of sensory_network.py on Problem I and compare it.

Each network starts with random connections and learns while it controls, from noisy
sensors. It is then frozen and scored as in compare_tuning.py, on new cases. Prints
the metrics behind docs/controllers/sensory-network.md and saves one network in
sensory_network.json. Takes about two minutes. With --search, it first searches the
settings again, which takes two more. Requires numpy.
Run: python3 scripts/train_sensory_network.py [--search]
"""

import argparse
import json
import os
from multiprocessing import Pool

# The matrices are tiny: one thread per process is faster. Set before numpy loads.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np

import compare_tuning as ct
from cart_pendulum import CONTROL_DT, DT, F_MAX, l
from sensory_network import WEIGHTS, SensoryNetwork, trained_network

ct.CONTROLLERS["Network"] = (trained_network, None, None)
NOISE = np.radians(0.1), 2 * l * np.radians(0.1)  # as in compare_tuning.py
SCALES = ct.SCALES["balanced"]
NETWORKS, GROUPS = 104, 4  # trained to measure the results, and in how many processes
LIMIT = 600.0  # time to learn [s]
LEARNED = 60.0  # a network has learned once it stays up for this long [s]
FALLEN, TRACK = np.pi / 4, 2.4  # limits of the tilt [rad] and the cart position [m]
HOLD = 0.5  # after a fall, the pendulum is held near upright, without control [s]
START = 0.05  # largest tilt at the start [rad]
# Settings: scale of the sensors of x, v, theta and w, force for a difference of 1
# between the motor neurons, and learning rate.
CENTER = np.array([0.7, 0.7, 0.12, 0.7, 90.0, 5e-5])
FACTOR = np.array([3.0, 3.0, 3.0, 3.0, 5.0, 10.0])
CANDIDATES, LEARNERS, GENERATIONS, ELITE = 24, 8, 10, 5
SEARCH_LIMIT = 200.0  # as LIMIT, during the search [s]


def train(settings, estimator, seed, limit=LIMIT, rule=True, then="learning"):
    """Train one network for each column of settings, all at once.

    Returns a dict with arrays: gains when each network learned, time it took, falls
    before that and in the rest of the time, and whether it learned. Without the rule,
    every fall reconnects all the synapses at random, with random weights. then: what a
    network that has learned does next: learning, weights only, or frozen.
    """
    count = settings.shape[1]
    rng = np.random.default_rng(seed)
    network = SensoryNetwork(settings[:4], settings[4], settings[5], rng, (count,))
    network.learning = rule

    def reconnect(which):
        size = network.weights[..., which].shape
        network.weights[..., which] = rng.random(size)
        network.to_right[..., which] = rng.integers(2, size=size)

    if not rule:
        reconnect(np.ones(count, bool))
    estimate = ct.ESTIMATORS[estimator](*NOISE)
    noise = np.array([[NOISE[1]], [NOISE[0]]])
    keep = np.exp(-CONTROL_DT / 0.3)  # random force, as in random_force
    wind, F = np.zeros(count), np.zeros(count)
    s = np.zeros((4, count))
    s[2] = rng.uniform(-START, START, count)
    held = np.full(count, round(HOLD / CONTROL_DT))  # samples left
    up, falls, falls_after = np.zeros((3, count), int)
    learned, time, gains = np.zeros(count, bool), np.full(count, np.nan), np.zeros((8, count))
    for k in range(round(limit / CONTROL_DT)):
        estimated = estimate(s[[0, 2]] + noise * rng.standard_normal((2, count)), F)
        holding = held > 0
        # A held network sees nothing, so it does not learn either.
        F = np.clip(network.control(k * CONTROL_DT, np.where(holding, 0, estimated)),
                    -F_MAX, F_MAX)
        wind = keep * wind + np.sqrt(1 - keep**2) * 0.05 * rng.standard_normal(count)
        moved = s
        for _ in range(round(CONTROL_DT / DT)):
            k1 = ct.dynamics(moved, F, 0, wind)
            k2 = ct.dynamics(moved + DT / 2 * k1, F, 0, wind)
            k3 = ct.dynamics(moved + DT / 2 * k2, F, 0, wind)
            k4 = ct.dynamics(moved + DT * k3, F, 0, wind)
            moved = moved + DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        s = np.where(holding, s, moved)
        held, up = held - holding, up + ~holding
        fell = (abs(s[2]) > FALLEN) | (abs(s[0]) > TRACK)
        if fell.any():
            falls, falls_after = falls + (fell & ~learned), falls_after + (fell & learned)
            s[:, fell], up[fell], held[fell] = 0, 0, round(HOLD / CONTROL_DT)
            s[2, fell] = rng.uniform(-START, START, fell.sum())
            if not rule:
                reconnect(fell & ~learned)
        new = ~learned & (up >= round(LEARNED / CONTROL_DT))
        if new.any():
            learned |= new
            time[new] = (k + 1) * CONTROL_DT - LEARNED
            gains[:, new] = network.gains()[:, new]
            if then == "frozen":
                network.learning = ~learned
            elif then == "weights only":
                network.reconnecting = ~learned
            if learned.all() and limit < LIMIT:
                break  # the search does not need the falls after learning
    return {"gains": gains,  "time": time, "falls": falls, "falls_after": falls_after,
            "learned": learned}


def score(gains, estimator, cases, problem="I", seed=2):
    """Mean score of each network (columns of gains), and how often it stays up."""
    points, up, _ = ct.simulate("Network", gains.T, cases, problem, SCALES[problem],
                                estimator, NOISE, seed)
    return points.mean(axis=1), up.sum(axis=1)


def rate(args):
    """Mean score of settings (rows) after learning, over several random networks."""
    settings, estimator, seed = args
    result = train(np.repeat(settings.T, LEARNERS, axis=1), estimator, seed, SEARCH_LIMIT)
    points = score(result["gains"], estimator, ct.make_cases("I", ct.TRAINING_CASES, 1))[0]
    points[~result["learned"]] = ct.FALL
    return points.reshape(-1, LEARNERS).mean(axis=1)


def search(estimator, pool):
    """The cross-entropy search of compare_tuning.py, over the settings."""
    low, high = np.log(CENTER / FACTOR), np.log(CENTER * FACTOR)
    rng = np.random.default_rng(0)
    x = rng.uniform(low, high, (CANDIDATES, len(low)))
    seen, points = [], []
    for generation in range(GENERATIONS):
        groups = np.array_split(np.exp(x), 8)
        new = np.concatenate(pool.map(
            rate, [(g, estimator, 1000 + 8 * generation + i) for i, g in enumerate(groups)]))
        seen.append(x)
        points.append(new)
        elite = x[np.argsort(new)[:ELITE]]
        print(f"  {estimator}, generation {generation}: best {new.min():.1f}, "
              f"median {np.median(new):.1f}", flush=True)
        x = np.clip(rng.normal(elite.mean(axis=0), 1.15 * elite.std(axis=0) + 0.02, x.shape),
                    low, high)
    # The best score may be luck. Use the center of the last elite instead.
    return np.exp(elite.mean(axis=0))


def train_group(args):
    settings, estimator, seed, count, rule, then = args
    return train(np.repeat(np.array(settings)[:, None], count, axis=1), estimator, seed,
                 rule=rule, then=then)


def tuned(args):
    """Gains of another controller, tuned as in compare_tuning.py."""
    estimator, problem, name = args
    return ct.tune((estimator, "balanced", problem, name), NOISE)


def measure(name, candidates, estimator):
    """Scores on new cases of Problems I and II, and strong pushes withstood."""
    result = []
    for problem, cases, seed in (("I", ct.make_cases("I", ct.TEST_CASES, 3), 4),
                                 ("II", ct.make_cases("II", ct.TEST_CASES, 3), 4),
                                 ("I", ct.make_cases("I", ct.STRONG_CASES, 5, strong=True), 6)):
        points, up, _ = ct.simulate(name, candidates, cases, problem, SCALES[problem],
                                    estimator, NOISE, seed)
        result.append((points.mean(axis=1), up.sum(axis=1)))
    return result


def measure_group(args):
    return measure(*args)


def report(label, results):
    parts = []
    for (points, up), title in zip(results, ("I", "II", "strong")):
        if title == "strong":
            parts.append(f"strong pushes {np.median(up):.0f} of {ct.STRONG_CASES} "
                         f"(worst {up.min()})")
        else:
            parts.append(f"{title}: {np.median(points):.2f} ({np.percentile(points, 10):.2f} to "
                         f"{np.percentile(points, 90):.2f}), networks that never fall "
                         f"{(up == ct.TEST_CASES).sum()} of {len(up)}")
    print(f"  {label:30}" + "; ".join(parts))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--search", action="store_true", help="search the settings again")
    arguments = parser.parse_args()
    saved = json.loads(WEIGHTS.read_text()) if WEIGHTS.exists() else {}
    with Pool(min(8, max(1, (os.cpu_count() or 2) - 2))) as pool:
        if arguments.search:
            for e in ct.ESTIMATORS:
                saved[e] = {"settings": [float(f"{x:.3g}") for x in search(e, pool)]}
                WEIGHTS.write_text(json.dumps(saved, indent=1) + "\n")
        kinds = [(True, "learning"), (False, "learning"), (True, "weights only"), (True, "frozen")]
        jobs = [(saved[e]["settings"], e, 10 + i, NETWORKS // GROUPS, *kind)
                for e in ct.ESTIMATORS for kind in kinds for i in range(GROUPS)]
        trained = pool.map_async(train_group, jobs, chunksize=1)
        others = [(e, p, n) for e in ct.ESTIMATORS for p in ct.PROBLEMS
                  for n in ct.PROBLEMS["II"]]
        gains = pool.map_async(tuned, others, chunksize=1)
        trained, gains = trained.get(), dict(zip(others, gains.get()))
        for i, e in enumerate(ct.ESTIMATORS):
            print(f"\n{e}: settings {saved[e]['settings']}")
            for j, label in enumerate(("Network", "Random connections", "Weights only once learned",
                                       "Frozen once learned")):
                start = GROUPS * (len(kinds) * i + j)
                group = trained[start:start + GROUPS]
                r = {k: np.concatenate([g[k] for g in group], axis=-1) for k in group[0]}
                ok = r["learned"]
                print(f"  {label}: {ok.sum()} of {NETWORKS} learned, in "
                      f"{np.median(r['time'][ok]):.0f} s (90%: {np.percentile(r['time'][ok], 90):.0f} s) "
                      f"and {np.median(r['falls'][ok]):.0f} falls "
                      f"(90%: {np.percentile(r['falls'][ok], 90):.0f}); {(r['falls_after'][ok] > 0).sum()}"
                      f" fell again later, {np.median(r['falls_after'][ok]):.0f} times")
                if j > 1:
                    continue  # they only differ in the falls after learning
                parts = np.array_split(r["gains"][:, ok].T, 8)
                done = pool.map(measure_group, [("Network", p, e) for p in parts], chunksize=1)
                report(label, [tuple(np.concatenate([d[k][m] for d in done]) for m in (0, 1))
                               for k in range(3)])
                if label == "Network":
                    first = np.nonzero(ok)[0][0]  # not the best one
                    saved[e]["gains"] = [float(f"{x:.4g}") for x in r["gains"][:, first]]
                    report("  the saved one", measure("Network", [saved[e]["gains"]], e))
                    size = np.median(abs(r["gains"][:, ok]), axis=1).reshape(2, 4).mean(axis=0)
                    even = np.concatenate([size, -size])
                    print("  median size of the gains:", size.round(1),
                          "| networks with every sign as expected:",
                          (r["gains"][:, ok] * np.sign(even)[:, None] > 0).all(axis=0).sum())
                    report("  the same gains, symmetric", measure("Network", [even], e))
            for n in ct.PROBLEMS["II"]:  # each problem with the gains tuned for it
                first, second = (measure(n, [gains[e, p, n]], e) for p in ct.PROBLEMS)
                report(f"{n}, equal tuning", [first[0], second[1], first[2]])
    WEIGHTS.write_text(json.dumps(saved, indent=1) + "\n")


if __name__ == "__main__":
    main()
