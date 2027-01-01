# PID

[← Back to the README](../../README.md)

## PID on the angle

The controller sees only the pendulum angle, and pushes the cart toward the side the pendulum is falling to:

![Block diagram: a PID turns the difference between the pendulum angle and upright into the force on the cart](../../images/pid-angle.svg)

$$
F = k_p \theta + k_i \int \theta dt + k_d \dot{\theta}
$$

- **Does not need a model**, only tuning.
- **Does not control the cart**, which may drift.

Gains: $k_p = 40$, $k_i = 100$, $k_d = 3$ (`pid_angle`).

## PID + velocity

An outer loop on the cart velocity asks the PID for a small tilt against the motion, which brakes the cart:

![Block diagram: the cart velocity sets a target tilt, and a PID on the angle follows it with the force on the cart](../../images/pid-velocity.svg)

$$
\theta_{target} = -k_v \dot{x}, \qquad
F = k_p(\theta - \theta_{target}) + k_i \int (\theta - \theta_{target}) dt + k_d \dot{\theta}
$$

- **Stops the cart wherever it is**, without returning it to where it was.
- **Does not need the cart position**, only its velocity.

Gains: $k_p = 90$, $k_i = 1$, $k_d = 13$, $k_v = 0.19$ (`pid_velocity`).

## PID + position

This adds the cart position to the outer loop, which asks for a small tilt toward the desired position $x_{target}$:

![Block diagram: the cart position error and the cart velocity set a target tilt, and a PID on the angle follows it with the force on the cart](../../images/pid-position.svg)

$$
\theta_{target} = -\left(k_x (x - x_{target}) + k_v \dot{x}\right), \qquad
F = k_p(\theta - \theta_{target}) + k_i \int (\theta - \theta_{target}) dt + k_d \dot{\theta}
$$

- **Returns the cart** to the desired position, instead of only stopping it.
- **Has more gains to tune**: five instead of the three of the PID on the angle.

Gains: $k_p = 90$, $k_i = 1$, $k_d = 13$, $k_x = 0.17$, $k_v = 0.19$ (`pid_position`).

All three are in [`scripts/cart_pendulum.py`](../../scripts/cart_pendulum.py).

## Used in

- [Problem I: Keep the pendulum upright](../problems/1-balance.md)
- [Problem II: Move the cart to a given position](../problems/2-move.md), only PID + position
- [Problem III: Swing the pendulum up](../problems/3-swing-up.md), to balance at the top
