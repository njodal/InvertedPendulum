# LQR

[← Back to the README](../../README.md)

The linear quadratic regulator uses the full state $s = [x,\ \dot{x},\ \theta,\ \dot{\theta}]^T$:

![Block diagram: a single gain K, computed once from the linear model, Q and R, turns the difference between the full state and the target state into the force on the cart](../../images/lqr.svg)

$$
F = -K(s - s_{target})
$$

The gain $K$ minimizes a cost that weighs the state error against the control effort, for the [model](../model.md) linearized about upright:

$$
\int \left( (s - s_{target})^T Q (s - s_{target}) + R F^2 \right) dt
$$

- **Controls the angle and the cart together**, with a single gain vector.
- **Is tuned through $Q$ and $R$** instead of the gains themselves.
- **Needs a model** and all four states, so the velocities must be measured or estimated.
- **Is only optimal near upright**, where the linearized model is valid.

| Use | $Q$ | $R$ | Function |
| --- | --- | --- | --- |
| Problems I and II | $\mathrm{diag}(100, 1, 10, 1)$ | 0.2 | `go_to` |
| Balance after the swing-up | $\mathrm{diag}(10, 1, 10, 1)$ | 0.5 | `swing_up` |

The code is in [`scripts/cart_pendulum.py`](../../scripts/cart_pendulum.py).

## Used in

- [Problem I: Keep the pendulum upright](../problems/1-balance.md)
- [Problem II: Move the cart to a given position](../problems/2-move.md)
- [Problem III: Swing the pendulum up](../problems/3-swing-up.md), to balance at the top
