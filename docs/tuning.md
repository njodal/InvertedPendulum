# Comparison with equal tuning

[← Back to the README](../README.md)

The gains of this project were chosen in different ways, so the comparisons of [Problem I](problems/1-balance.md#controller-comparison) and [Problem II](problems/2-move.md#controller-comparison) mix two things: how good each control policy is, and how well it was tuned. Here, all of them are tuned in the same way, to separate the two.

**With equal tuning and a Kalman filter, the four policies that stop the cart perform almost the same.** In this model, tuning and velocity estimation matter more than the choice between them. Without the filter, PCT is the best, because it tolerates sensor noise better.

These gains are only used on this page. The rest of the project keeps its own.

## Method

Each policy is tuned separately for each problem, with:

- **The same score:** lower is better. It adds up over 5 s how far three values are from zero, each squared and divided by a scale:

  | Problem | Tilt | Cart | Force |
  | --- | --- | --- | --- |
  | I: Balance | 5° | Velocity, 0.2 m/s | 5 N |
  | II: Move | 10° | Distance to the target, 0.3 m | 10 N |

- **The same effort:** a [cross-entropy search](https://en.wikipedia.org/wiki/Cross-entropy_method) with 2000 trials. It searches the gains of PID and PCT, and the weights $Q$ of [LQR](controllers/lqr.md), with $R = 1$.
- **The same cases:** 32 random pushes (Problem I) or moves of 0.4 m to 1.5 m (Problem II), all with the [random force](model.md#random-force). The sensors have 0.1° and 1 mm of noise, and the velocities are estimated with differences or with a [Kalman filter](problems/1-balance.md#sensor-noise).
- **New cases for the results:** 300 that were not used for tuning. The pendulum did not fall in any of them.

## Results

How much worse each policy scores than PCT. Negative values are better than PCT:

| Problem | Policy | Differences, project gains | Differences, equal tuning | Kalman filter, project gains | Kalman filter, equal tuning |
| --- | --- | --- | --- | --- | --- |
| I: Balance | [PID](controllers/pid.md) | +474% | +416% | +563% | +480% |
| | [PID + velocity](controllers/pid.md#pid--velocity) | +23% | +29% | −4% | 0% |
| | [PID + position](controllers/pid.md#pid--position) | +37% | +28% | +14% | 0% |
| | [LQR](controllers/lqr.md) | +70% | +34% | +52% | +2% |
| II: Move | [PID + position](controllers/pid.md#pid--position) | −4% | +4% | −9% | −1% |
| | [LQR](controllers/lqr.md) | −10% | +8% | −16% | −1% |

- **PID alone is far behind** however it is tuned, because it does not stop the cart.
- **Tuning changes the order.** In Problem II, LQR beats PCT with the project gains, but not with equal tuning and differences. In Problem I, more than half of the gap between LQR and PCT comes from the tuning.
- **The advantage of PCT is its tolerance to noise.** Differences amplify the noise, and the [leaky integrator](controllers/pct.md#why-a-leaky-integrator) of PCT smooths it. The Kalman filter cleans the signal for all, and the advantage disappears.

How much the score of each policy improves with equal tuning:

| Policy | Problem I, differences | Problem I, Kalman filter | Problem II, differences | Problem II, Kalman filter |
| --- | --- | --- | --- | --- |
| PID | 24% | 29% | – | – |
| PID + velocity | 11% | 16% | – | – |
| PID + position | 21% | 30% | 13% | 11% |
| LQR | 34% | 46% | 3% | 4% |
| PCT | 15% | 19% | 19% | 19% |

### Without the Kalman filter

How much worse the score of each policy gets without the filter, with equal tuning in both cases:

| Policy | Problem I | Problem II |
| --- | --- | --- |
| PID + velocity | 48% | – |
| PID + position | 47% | 7% |
| LQR | 50% | 11% |
| PCT | 15% | 2% |

**PCT does not need the filter.** It still improves a little with it, but it is the policy that loses the least without it. This is an advantage in practice, because the filter needs a model of the system and the level of noise. It only holds near upright: these tests do not include the [swing-up](problems/3-swing-up.md).

### If force matters more

The scales are a choice, so the tuning was repeated with a smaller force scale: 2 N in Problem I and 4 N in Problem II. Again, this is how much worse than PCT each policy scores with equal tuning:

| Problem | Policy | Differences | Kalman filter |
| --- | --- | --- | --- |
| I: Balance | PID + velocity | +14% | −5% |
| | PID + position | +13% | −5% |
| | LQR | +23% | −5% |
| II: Move | PID + position | +5% | −1% |
| | LQR | +15% | −1% |

The conclusion holds: PCT is the best with differences, and there is little difference with the Kalman filter. With five times more noise (0.5°), PCT leads by more with differences, and the four policies stay within 5% with the filter.

## Strong pushes

The tuning only used moderate pushes. This is how many of 60 stronger pushes on the pendulum each policy withstands, with the Kalman filter:

| Policy | Project gains | Tuned for Problem I | Tuned for Problem II |
| --- | --- | --- | --- |
| PID | 58 | 57 | – |
| PID + velocity | 49 | 57 | – |
| PID + position | 35 | 57 | 19 |
| LQR | 29 | 60 | 26 |
| PCT | 60 | 60 | 60 |

- **A good score does not guarantee robustness:** PID + position and LQR score well on Problem II with gains that fall after many strong pushes.
- **PCT withstands the most here, but not always:** when force matters more, PCT tuned for Problem I withstands 58 of 60, and the others all 60. With 0.5° of noise as well, it withstands only 26.

## Limitations

- **The Kalman filter is optimistic:** it knows the exact parameters of the model and the level of noise.
- **The [tilt limit](controllers/pct.md#implemented-hierarchy) of PCT was not part of the search:** it was chosen before, to withstand strong pushes.
- **Each problem has its own gains.** A single set for both would be a compromise.
- **The results depend on the illustrative parameters** and on the scales of the score.

Some gains ended at the edge of the search range. Before [dry friction](friction.md) was added to the model, repeating the tuning with a range at least ten times wider changed the differences by 2 percentage points at most.

The results are generated by [`scripts/compare_tuning.py`](../scripts/compare_tuning.py). With `--noise 0.5`, it uses the higher noise level.
