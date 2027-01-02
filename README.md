# Inverted Pendulum

Modeling and control of an inverted pendulum: a rod that is unstable in its upright position and must be actively balanced.

The aim is to compare different cases of the inverted pendulum (pendulum on a cart, pendulum on wheels, double pendulum, etc.) under different control policies (PID, LQR, PCT, etc.).

The inverted pendulum is a classic control benchmark because it is:

- **Unstable:** without control, any small deviation from upright grows.
- **Nonlinear:** linear models are only valid near the equilibrium.
- **Underactuated:** it has fewer inputs than degrees of freedom. On a cart, one force controls both the cart and the pendulum.

The equations, parameters, and simulator for the pendulum on a cart are described in [Model](docs/model.md).

> **Status:** early stage. All results come from simulations with [illustrative parameters](docs/model.md#parameters).

## Control policies

Control policies can be broadly divided into traditional and AI-based.

Traditional policies are based on [Control Theory](https://en.wikipedia.org/wiki/Control_theory):

- **[PID](docs/controllers/pid.md):** the simplest and most widely used. It needs no model, only tuning, but each loop controls a single variable, so controlling both the pendulum and the cart takes nested loops.
- **[LQR](docs/controllers/lqr.md):** unlike PID, it controls the pendulum and the cart together, with a single set of gains. The gains are not tuned by hand: they are computed from a model of the system, as the best trade-off between error and effort.
- **[PCT](docs/controllers/pct.md):** similar to PID, but based on [Perceptual Control Theory](https://en.wikipedia.org/wiki/Perceptual_control_theory): a hierarchy of simple loops, where each one sets the reference of the one below.

AI-based policies use techniques such as [reinforcement learning](https://en.wikipedia.org/wiki/Reinforcement_learning) or [neural networks](https://en.wikipedia.org/wiki/Neural_network_(machine_learning)). Two have been implemented:

- **[Sensory learning network](docs/controllers/sensory-network.md):** a small neural network that learns while it controls, with a local rule and no model. It is a reconstruction of a network by the founders of IntuiCell.
- **[Liquid neural network](docs/controllers/liquid-network.md):** a small network of [liquid time-constant neurons](https://arxiv.org/abs/2006.04439), introduced by a team that included the founders of Liquid AI. Each neuron has a memory, and its response speed changes with the situation. It reads only the measured position and angle, without estimating the velocities separately, and is trained beforehand in the simulator.

## Case I: Inverted pendulum on cart

A pendulum is attached to a cart that moves along a horizontal track. The only input is the horizontal force on the cart. The goal depends on the [problem](#problems): keeping the pendulum upright, moving the cart while the pendulum stays upright, or swinging the pendulum up from its hanging position.

![Inverted pendulum on a cart: force F pushes the cart, and the pendulum tilts by angle θ from the vertical](images/pendulum-on-cart.svg)

## Problems

In all the animations, a small [random force](docs/model.md#random-force) keeps unbalancing the pendulum, as would happen in reality. The orange arrow is the force that the controller applies to the cart: it points in its direction, and its length is proportional to its size. The red arrows are pushes from outside.

### [Problem I: Keep the pendulum upright](docs/problems/1-balance.md)

The pendulum must stay upright when someone pushes the cart or the pendulum. The cart should also come to a stop once the pendulum is stable. It does not have to return to where it was. The animation shows [PID + velocity](docs/controllers/pid.md#pid--velocity).

![Animation: the cart and then the pendulum are pushed; the pendulum stays upright and the cart slows down](images/problem-1-balance.gif)

### [Problem II: Move the cart to a given position](docs/problems/2-move.md)

The pendulum must stay upright while the cart moves. To move left, the cart must first move right. The animation shows [LQR](docs/controllers/lqr.md).

![Animation: the cart first moves right, then left to the target, with the pendulum balanced](images/problem-2-move.gif)

### [Problem III: Swing the pendulum up](docs/problems/3-swing-up.md)

The pendulum starts hanging straight down, and the cart must move to bring it upright. The animation shows an [energy swing-up](docs/controllers/energy-swing-up.md) followed by [LQR](docs/controllers/lqr.md).

![Animation: the cart swings the hanging pendulum up and then balances it](images/problem-3-swing-up.gif)

## Comparison

How each control policy does on each problem:

| Policy | [I: Balance](docs/problems/1-balance.md) | [II: Move](docs/problems/2-move.md) | [III: Swing-up](docs/problems/3-swing-up.md) |
| --- | --- | --- | --- |
| [PID + velocity](docs/controllers/pid.md#pid--velocity) | Stays up, cart stops but [wanders over time](docs/problems/1-balance.md#random-force) | Cannot: stops the cart, but not at a target | Works after an [energy swing-up](docs/controllers/energy-swing-up.md), but the cart wanders |
| [PID + position](docs/controllers/pid.md#pid--position) | Stays up, cart returns | Reaches the target | Works after an [energy swing-up](docs/controllers/energy-swing-up.md) |
| [LQR](docs/controllers/lqr.md) | Stays up, cart returns | Reaches the target, fastest | Works after an [energy swing-up](docs/controllers/energy-swing-up.md) |
| [PCT](docs/controllers/pct.md) | Stays up, cart returns | Reaches the target, with the least overshoot | Works, with an added [energy level](docs/controllers/pct.md#swing-up) |
| [Sensory learning network](docs/controllers/sensory-network.md) | Stays up, cart returns, but the random force moves it more | Reaches the target, but the random force moves it more | Works after an [energy swing-up](docs/controllers/energy-swing-up.md) |
| [Liquid neural network](docs/controllers/liquid-network.md) | Stays up, but the cart wanders | Reaches the target almost as fast as LQR, but overshoots the most | Works after an [energy swing-up](docs/controllers/energy-swing-up.md), but tilts the most |

> **Note:** a [PID on the angle alone](docs/controllers/pid.md#pid-on-the-angle) is not enough, because it does not stop the cart once the pendulum is stable. That is why the table only includes the PID variants that also control the cart.

The gains were not tuned in the same way for every policy. This is the score of each one with [equal tuning](docs/tuning.md) and noisy sensors, with and without a Kalman filter to estimate the velocities. Lower is better:

| Policy | I, with filter | I, without filter | II, with filter | II, without filter |
| --- | --- | --- | --- | --- |
| PID + position | 5.9 | 8.7 | 9.0 | 9.6 |
| LQR | 6.1 | 9.1 | 9.0 | 10.0 |
| PCT | 5.9 | 6.8 | 9.0 | 9.2 |
| Sensory learning network | 14.0 | 64.3 | 17.8 | 38.5 |
| Liquid neural network | – | 6.8 | – | 11.1 |

The networks are not tuned in the same way, but trained, with more simulations. Their scores are the median of several networks.

- **With the filter, PID, LQR, and PCT perform almost the same.** So does PID + velocity on Problem I.
- **PCT stands out because it does not need the filter:** it works well with velocities estimated directly from noisy sensors, so it needs no model of the system to clean the signal.
- **The liquid neural network does not need it either:** it reads only the measured position and angle. It matches PCT without the filter on Problem I, but is about 20% worse on Problem II.
- **The sensory learning network controls the worst,** but it is the only one that learns while it controls, in less than a minute with the filter.

### Details on Problem I

All the policies receive the same two pushes, first on the cart and then on the pendulum, and the same random force:

| [PID + velocity](docs/controllers/pid.md#pid--velocity) | [PID + position](docs/controllers/pid.md#pid--position) |
| --- | --- |
| <img src="images/problem-1-balance.gif" width="260" alt="PID + velocity: the pendulum stays upright and the cart slows down away from the start"> | <img src="images/problem-1-pid-position.gif" width="260" alt="PID + position: the pendulum stays upright and the cart returns"> |

| [LQR](docs/controllers/lqr.md) | [PCT](docs/controllers/pct.md) |
| --- | --- |
| <img src="images/problem-1-lqr.gif" width="260" alt="LQR: the pendulum stays upright and the cart returns"> | <img src="images/problem-1-pct.gif" width="260" alt="PCT: the pendulum stays upright and the cart returns"> |

| [Sensory learning network](docs/controllers/sensory-network.md) | [Liquid neural network](docs/controllers/liquid-network.md) |
| --- | --- |
| <img src="images/problem-1-network.gif" width="260" alt="Sensory learning network: the pendulum stays upright and the cart keeps moving around the start"> | <img src="images/problem-1-liquid.gif" width="260" alt="Liquid neural network: the pendulum stays upright and the cart wanders"> |

PID + velocity stops the cart wherever it is. The liquid network lets it wander, within a limited distance. The others bring it back near the start, the sensory network less steadily. See the [full comparison](docs/problems/1-balance.md#controller-comparison).

**Conclusion:** PCT seems the best choice. It withstands the strongest pushes and does not need a Kalman filter: without one, PID and LQR score [28% to 34% worse](docs/tuning.md#results) with equal tuning. With the filter, the four traditional policies are practically tied, and PID + velocity is enough if the cart only has to stop.

### Details on Problem II

The cart must move 1.2 m to the left. The animations run at half speed:

| [PID + position](docs/controllers/pid.md#pid--position) | [LQR](docs/controllers/lqr.md) |
| --- | --- |
| <img src="images/problem-2-pid-position.gif" width="260" alt="PID + position: the cart first moves right, then left to the target"> | <img src="images/problem-2-move.gif" width="260" alt="LQR: the cart first moves right, then left to the target, faster than the others"> |

| [PCT](docs/controllers/pct.md) | [Sensory learning network](docs/controllers/sensory-network.md) |
| --- | --- |
| <img src="images/problem-2-pct.gif" width="260" alt="PCT: the cart first moves right, then left to the target, slower than LQR"> | <img src="images/problem-2-network.gif" width="260" alt="Sensory learning network: the cart first moves right, then left, and keeps moving around the target"> |

| [Liquid neural network](docs/controllers/liquid-network.md) |
| --- |
| <img src="images/problem-2-liquid.gif" width="260" alt="Liquid neural network: the cart first moves right, then left to the target, and passes it slightly"> |

Of the traditional policies, LQR arrives first, but tilts the pendulum the most. The liquid network is almost as fast, but overshoots the target by 11 cm. The sensory network tilts the pendulum the least, but the random force moves the cart more. [PID + velocity](docs/controllers/pid.md#pid--velocity) is not shown because it cannot move the cart to a target. Near the target, the random force keeps moving the cart slightly. See the [full comparison](docs/problems/2-move.md#controller-comparison).

**Conclusion:** LQR is the fastest with the current gains, but with [equal tuning](docs/tuning.md#results) PID + position, LQR, and PCT perform almost the same, and better than the networks. Again, PCT does not need a Kalman filter: without one, it is slightly better than PID + position (4%) and LQR (8%).

### Details on Problem III

PID, LQR, and the networks balance the pendulum after an [energy swing-up](docs/controllers/energy-swing-up.md), so their animations start the same way. PCT also does the swing-up:

| [PID + velocity](docs/controllers/pid.md#pid--velocity) | [PID + position](docs/controllers/pid.md#pid--position) |
| --- | --- |
| <img src="images/problem-3-pid-velocity.gif" width="260" alt="Energy swing-up, then PID + velocity balances the pendulum"> | <img src="images/problem-3-pid-position.gif" width="260" alt="Energy swing-up, then PID + position balances the pendulum"> |

| [LQR](docs/controllers/lqr.md) | [PCT](docs/controllers/pct.md#swing-up) |
| --- | --- |
| <img src="images/problem-3-swing-up.gif" width="260" alt="Energy swing-up, then LQR balances the pendulum"> | <img src="images/problem-3-pct.gif" width="260" alt="PCT swings the pendulum up and balances it"> |

| [Sensory learning network](docs/controllers/sensory-network.md) | [Liquid neural network](docs/controllers/liquid-network.md) |
| --- | --- |
| <img src="images/problem-3-network.gif" width="260" alt="Energy swing-up, then the sensory learning network balances the pendulum"> | <img src="images/problem-3-liquid.gif" width="260" alt="Energy swing-up, then the liquid neural network balances the pendulum"> |

All of them keep the pendulum up. The liquid network catches it the least gently. See the [full comparison](docs/problems/3-swing-up.md#controller-comparison).

**Conclusion:** the energy swing-up followed by LQR or PID + position seems the best choice: it arrives sooner, catches the pendulum more gently, and needs a lower peak force, especially with LQR. PCT is slower, but solves the whole problem with the same hierarchy.

## Running the code

```bash
python3 -m pip install numpy scipy matplotlib pillow
```

| Script | What it does |
| --- | --- |
| [`make_gifs.py`](scripts/make_gifs.py) | Generates the animations, one per problem and control policy |
| [`compare_controllers.py`](scripts/compare_controllers.py) | Compares how the controllers reject pushes and move the cart |
| [`compare_disturbance.py`](scripts/compare_disturbance.py) | Compares how they balance under the random force |
| [`compare_noise.py`](scripts/compare_noise.py) | Compares how they tolerate sensor noise |
| [`compare_friction.py`](scripts/compare_friction.py) | Compares how they cope with [dry friction](docs/friction.md) they know nothing about |
| [`compare_swing_up.py`](scripts/compare_swing_up.py) | Compares the ways to swing the pendulum up and balance it |
| [`compare_pct_leak.py`](scripts/compare_pct_leak.py) | Shows what the leaky integrator of PCT is for |
| [`compare_tuning.py`](scripts/compare_tuning.py) | Compares the controllers after tuning all of them in the same way |
| [`train_sensory_network.py`](scripts/train_sensory_network.py) | Trains the sensory learning network and compares it |
| [`train_liquid_network.py`](scripts/train_liquid_network.py) | Trains the liquid neural network and compares it. It also requires `numba` |
| [`test_physics.py`](scripts/test_physics.py) | Checks the simulator |

Run them from the project folder, for example `python3 scripts/make_gifs.py`.

## Next steps

- Define the physical parameters
- Test robustness to actuator limits
- Test how the controllers do when the real parameters differ from the model
- Try the liquid neural network on Problem III
- Add Case II: Inverted pendulum on wheels
- Add Case III: Double inverted pendulum
