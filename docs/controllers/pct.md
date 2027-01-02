# PCT

[← Back to the README](../../README.md)

In Perceptual Control Theory, a system acts to keep its *perceptions* at their reference values, rather than to produce a given output. Controllers are arranged in a hierarchy: the output of each level sets the reference of the level below, and only the lowest level acts on the world.

## Implemented hierarchy

The controller is the four-level hierarchy of [Johnson et al. (2020)](https://doi.org/10.1007/s10846-020-01158-4), from top to bottom:

![PCT hierarchy: each of the four levels compares its perception with its reference, and its output sets the reference of the level below; the lowest level sets the force on the cart](../../images/pct-hierarchy.svg)

| Level | Perception | Output |
| --- | --- | --- |
| 1 | Bob position | Reference for the bob velocity |
| 2 | Bob velocity | Reference for the bob − cart offset (leaky integrator with saturation) |
| 3 | Bob − cart offset | Reference for the cart velocity |
| 4 | Cart velocity | Force on the cart |

Only the top reference, the bob position, is set from outside. The paper assumes a point mass, so the bob here is that of the equivalent point-mass pendulum, at $(I + m l^2) / (m l)$ from the pivot.

Gains: $k_1 = 0.55$, $k_2 = 2.4$, $k_3 = 32$, $k_4 = 21$, $k_i = 1$, leak $= 19$ (`pct_hierarchy` in [`scripts/cart_pendulum.py`](../../scripts/cart_pendulum.py)).

It differs from the paper in three ways:

- **Gains:** the ones in its Table 2 do not balance this [model](../model.md), so they were retuned. The paper uses a 0.1 kg cart and a 0.5 kg bob.
- **Sign of level 3:** with the signs as printed in Eq. 5, the cart moves away from the bob and the pendulum falls, also with the parameters and gains of the paper. With the sign of level 2's output reversed, it balances.
- **Leak and saturation limit:** the paper does not give them. The leak was tuned, and the limit is the offset at an 18° lean. This limit only acts after strong pushes or long moves, when it keeps the cart from braking too hard. With 30°, the pendulum overshoots to more than 40° and the 20 N of the actuator are not enough to recover it: it falls after pushes on the pendulum of 2.7 N, instead of withstanding 6.5 N.

## Why a leaky integrator

Level 2 accumulates the error $e$ of the bob velocity, but forgets what it accumulated at a rate set by the leak $\lambda$:

$$
\dot{z} = k_i e - \lambda z, \qquad offset_{ref} = k_2 z
$$

**Without the leak, the pendulum never settles.** The physics already integrates: while the pendulum is tilted, the bob keeps gaining speed. A pure integrator on top of that always corrects too late. When the bob reaches the desired velocity, the error is zero, but the accumulated value keeps asking for tilt, so the bob overshoots, first to one side and then to the other. With $\lambda = 19$, the integrator forgets in about 0.05 s, so its output follows the current error.

This is the response to the two pushes of [Problem I](../problems/1-balance.md#controller-comparison), changing only the leak. Only the limit on the lean keeps the pendulum up with the two smallest leaks:

| Leak | Push on the pendulum | Push on the cart |
| --- | --- | --- |
| 0 (pure integrator) | Keeps swinging, up to 26° | Keeps swinging, up to 25° |
| 1 | Keeps swinging, up to 24° | Keeps swinging, up to 23° |
| 5 | Settles, tilts up to 21.1° | Settles, tilts up to 2.9° |
| 10 | Settles, tilts up to 15.3° | Settles, tilts up to 2.8° |
| **19 (used here)** | Settles, tilts up to 8.7° | Settles, tilts up to 2.8° |

**The short memory filters the noise of the sensors.** Without noise, a level that only multiplies the error by the same overall gain, $k_i k_2 / \lambda = 0.126$, works as well. With noise, it needs much more force, because each measurement error goes straight to the actuator:

| Test | Leaky integrator | Proportional |
| --- | --- | --- |
| Move the cart 1.2 m: time to stay within 2 cm | 3.7 s | 3.5 s |
| Move the cart 1.2 m: maximum tilt | 13.9° | 16.2° |
| Largest push withstood by the pendulum | 6.5 N | 6.8 N |
| Largest push withstood by the cart | 28.7 N | 28.7 N |
| [Random force](../model.md#random-force): RMS tilt | 1.2° | 1.1° |
| [Swing-up](#swing-up): runs that stay up | 100 of 100 | 100 of 100 |
| Sensor noise, with a Kalman filter: RMS force | 1.9 N | 3.3 N |
| Sensor noise, without the filter: RMS force | 5.8 N | 15.9 N |
| Sensor noise, without the filter: RMS tilt | 0.3° | 1.3° |

The RMS values are medians over 20 runs. The sensor noise has a standard deviation of 0.2° and 2 mm. Without the Kalman filter, the velocities are the differences between consecutive measurements.

**With four proportional levels, the hierarchy has the same form as [LQR](lqr.md)** near upright. With the target at zero, it reduces to a single gain for each part of the state:

| | $x$ | $\dot{x}$ | $\theta$ | $\dot{\theta}$ |
| --- | --- | --- | --- | --- |
| PCT, proportional | 46.7 | 63.9 | 287.5 | 34.0 |
| LQR, Problems I and II | 22.4 | 16.8 | 72.1 | 14.4 |

What differs is where the gains come from: LQR computes them from a model, and PCT builds them level by level. The leaky integrator adds something that LQR does not have: a short memory.

The results are generated by [`scripts/compare_pct_leak.py`](../../scripts/compare_pct_leak.py).

## Swing-up

The hierarchy above cannot swing the pendulum up: it only works near upright. For [Problem III](../problems/3-swing-up.md), another hierarchy, which is not in the paper, brings the pendulum up:

![PCT hierarchy for the swing-up: the energy error scales the bob − cart offset into the reference for the cart velocity, a second term centers the cart, and the lowest level sets the force](../../images/pct-swing-up.svg)

| Level | Perception | Output |
| --- | --- | --- |
| 1 | Energy of the pendulum | Gain from the bob − cart offset to the cart velocity |
| 2 | Bob − cart offset and cart position | Reference for the cart velocity |
| 3 | Cart velocity | Force on the cart |

With the energy $E$ as a fraction of what it takes to go from hanging to upright, zero when upright, and $d$ the bob − cart offset, the reference for the cart velocity is:

$$
v_{ref} = -k_E (E_{ref} - E) d - k_c x
$$

While energy is missing, the cart accelerates against the horizontal motion of the bob relative to it, which adds energy. The last term keeps the cart near the center.

As in the [energy swing-up](energy-swing-up.md), a short kick starts the motion, and the balancing hierarchy takes over when the pendulum is within 0.35 rad of upright and slower than 3 rad/s.

Gains: $k_E = 7$, $k_c = 3$, $k_4 = 21$, $E_{ref} = 0.05$ (`pct_swing_up`). They are sensitive: with $k_E = 10$, $k_c = 2$ and $E_{ref} = 0$, 2 of 40 runs with the [random force](../model.md#random-force) failed.

## Alternative hierarchy

Another possible hierarchy, not implemented, from top to bottom:

1. Cart position
2. Cart velocity
3. Pendulum angle
4. Pendulum angular velocity, whose output is the force on the cart

[PID + position](pid.md#pid--position) already has a similar structure, since its outer loop sets the angle target of the inner one. The comparison should show what the full hierarchy adds.

## Used in

- [Problem I: Keep the pendulum upright](../problems/1-balance.md)
- [Problem II: Move the cart to a given position](../problems/2-move.md)
- [Problem III: Swing the pendulum up](../problems/3-swing-up.md)
