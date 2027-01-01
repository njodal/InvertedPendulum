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
- **Leak and saturation limit:** the paper does not give them. The leak was tuned, and the limit is the offset at a 30° lean.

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

Gains: $k_E = 7$, $k_c = 3$, $k_4 = 21$, $E_{ref} = 0.05$ (`pct_swing_up`). They are sensitive: with $k_E = 10$, $k_c = 2$ and $E_{ref} = 0$, 4 of 40 runs with the [random force](../model.md#random-force) failed.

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
