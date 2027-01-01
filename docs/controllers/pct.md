# PCT

[← Back to the README](../../README.md)

In Perceptual Control Theory, a system acts to keep its *perceptions* at their reference values, rather than to produce a given output. Controllers are arranged in a hierarchy: the output of each level sets the reference of the level below, and only the lowest level acts on the world.

## Implemented hierarchy

The controller is the four-level hierarchy of [Johnson et al. (2020)](https://doi.org/10.1007/s10846-020-01158-4), from top to bottom:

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
