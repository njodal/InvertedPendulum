# Energy swing-up

[← Back to the README](../../README.md)

This strategy adds energy to the pendulum until it has just enough to reach upright. The energy is measured relative to standing still upright, where it is zero:

$$
E = \tfrac{1}{2}(I + m l^2)\dot{\theta}^2 + m g l(\cos\theta - 1)
$$

The cart acceleration changes it at the rate:

$$
\dot{E} = -m l \ddot{x} \dot{\theta}\cos\theta
$$

While $E < 0$, accelerating the cart with the sign opposite to $\dot{\theta}\cos\theta$ therefore adds energy.

In the implementation:

![Block diagram: an energy pump and a centering term give the desired cart acceleration, the model gives the force for it, and a balancing controller takes over near upright](../../images/energy-swing-up.svg)

1. A short kick starts the motion, because a pendulum at rest has no swing to amplify.
2. The cart accelerates to add energy, with extra terms that keep it near the center of the track.
3. When the pendulum is within 0.35 rad of upright and slower than 3 rad/s, [LQR](lqr.md) takes over, or another balancing controller.

The code is `swing_up` in [`scripts/cart_pendulum.py`](../../scripts/cart_pendulum.py).

## Used in

- [Problem III: Swing the pendulum up](../problems/3-swing-up.md)
