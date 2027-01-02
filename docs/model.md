# Model

[← Back to the README](../README.md)

The pendulum on a cart, as used by every problem and controller in this project.

![Diagram of the inverted pendulum on a cart with the symbols used below](../images/pendulum-on-cart.svg)

## Equations

| Symbol | Description | Unit |
| --- | --- | --- |
| $x$ | Cart position | m |
| $\theta$ | Pendulum angle from upright, positive toward $+x$ | rad |
| $F$ | Force applied to the cart (control input) | N |
| $M$ | Cart mass | kg |
| $m$ | Pendulum mass | kg |
| $l$ | Distance from pivot to pendulum center of mass | m |
| $I$ | Pendulum moment of inertia about its center of mass | kg·m² |
| $b$ | Cart viscous friction coefficient | N·s/m |
| $\mu$ | Dry friction coefficient between cart and track | – |
| $N$ | Force of the cart on the track | N |
| $g$ | Gravitational acceleration | m/s² |

Neglecting friction at the pivot, the equations of motion are:

$$
(M + m)\ddot{x} + b\dot{x} + \mu N \mathrm{sgn}(\dot{x}) + m l \ddot{\theta}\cos\theta - m l \dot{\theta}^2 \sin\theta = F
$$

$$
(I + m l^2)\ddot{\theta} + m l \ddot{x}\cos\theta = m g l \sin\theta
$$

The force $N$ on the track changes as the pendulum moves, following the correction by [Florian (2007)](https://coneural.org/florian/papers/05_cart_pole.pdf). See [Dry friction](friction.md).

Near the upright equilibrium ($\theta \approx 0$, $\dot{\theta} \approx 0$), and without the dry friction, which cannot be linearized, they become:

$$
(M + m)\ddot{x} + b\dot{x} + m l \ddot{\theta} = F
$$

$$
(I + m l^2)\ddot{\theta} + m l \ddot{x} = m g l \theta
$$

The state vector is $[x,\ \dot{x},\ \theta,\ \dot{\theta}]^T$.

## Parameters

These values are illustrative, not measurements of a real system. The pendulum is a uniform rod of length $2l$.

| $M$ | $m$ | $l$ | $I$ | $b$ | $\mu$ | $g$ | Force limit |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 kg | 0.2 kg | 0.3 m | 0.006 kg·m² | 0.1 N·s/m | 0.01 | 9.81 m/s² | ±20 N |

## Simulator

The simulator is in [`scripts/cart_pendulum.py`](../scripts/cart_pendulum.py). The controllers run every 10 ms, as in a digital controller, and the force is held constant between samples. The model is integrated with a 2 ms step.

## Random force

Without disturbances, a pendulum that starts exactly upright would stay there forever. To avoid this, the simulator can apply a small random horizontal force to the center of mass of the pendulum, like an irregular breeze. It is Gaussian with zero mean, has a standard deviation of 0.05 N (about 2.5% of the weight of the pendulum), and varies smoothly, over about 0.3 s.

All the animations, the [random force comparison](problems/1-balance.md#random-force), and part of the [swing-up comparison](problems/3-swing-up.md#controller-comparison) include it. The other comparisons do not, so that the response to each push or movement is clear.

## Tests

[`scripts/test_physics.py`](../scripts/test_physics.py) checks the simulator: the nonlinear model must satisfy the energy and momentum balances, and the integrator must conserve energy and agree with SciPy. It also checks the controller sampling, the sensor model, the random force, the Kalman filter, that the position loop and the PCT controller return the cart, that the swing-ups end balanced, the learning rule of the sensory network, the neurons of the liquid network, and the [dry friction and force rejection](friction.md). It requires `numpy` and `scipy`.
