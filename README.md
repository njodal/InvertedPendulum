# Inverted Pendulum

Modeling and control of an inverted pendulum: a rod that is unstable in its upright position and must be actively balanced.

The aim is to compare different cases of the inverted pendulum (pendulum on a cart, pendulum on wheels, double pendulum, etc.) under different control policies (PID, LQR, PCT, etc.).

> **Status:** early stage. All results come from simulations with [illustrative parameters](docs/model.md#parameters).

## Control policies

Control policies can be broadly divided into traditional and AI-based.

Traditional policies are based on [Control Theory](https://en.wikipedia.org/wiki/Control_theory):

- **[PID](docs/controllers/pid.md):** the simplest and most widely used. It needs no model, only tuning, but each loop controls a single variable, so controlling both the pendulum and the cart takes nested loops.
- **[LQR](docs/controllers/lqr.md):** unlike PID, it controls the pendulum and the cart together, with a single set of gains. The gains are not tuned by hand: they are computed from a model of the system, as the best trade-off between error and effort.
- **[PCT](docs/controllers/pct.md):** similar to PID, but based on [Perceptual Control Theory](https://en.wikipedia.org/wiki/Perceptual_control_theory): a hierarchy of simple loops, where each one sets the reference of the one below.

AI-based policies use techniques such as [reinforcement learning](https://en.wikipedia.org/wiki/Reinforcement_learning) or [neural networks](https://en.wikipedia.org/wiki/Neural_network_(machine_learning)). One has been implemented and another is planned:

- **[Sensory learning network](docs/controllers/sensory-network.md):** a small neural network that learns while it controls, with a local rule and no model. It is a reconstruction of a network by the founders of IntuiCell.
- **Liquid neural network (planned):** a small network of [liquid time-constant neurons](https://arxiv.org/abs/2006.04439), introduced by a team that included the founders of Liquid AI. Each neuron has a memory, and its response speed changes with the situation. The aim is to control the pendulum from the measured position and angle alone, without estimating the velocities separately.

## Case I: Inverted pendulum on cart

A pendulum is attached to a cart that moves along a horizontal track. The only input is the horizontal force on the cart. The goal depends on the [problem](#problems): keeping the pendulum upright, moving the cart while the pendulum stays upright, or swinging the pendulum up from its hanging position.

![Inverted pendulum on a cart: force F pushes the cart, and the pendulum tilts by angle θ from the vertical](images/pendulum-on-cart.svg)

The system is a classic control benchmark because it is:

- **Unstable:** without control, any small deviation from upright grows.
- **Nonlinear:** linear models are only valid near the equilibrium.
- **Underactuated:** one input controls two degrees of freedom.

The equations, parameters, and simulator are described in [Model](docs/model.md).

The model includes a small [dry friction](docs/friction.md) between the cart and the track. It follows the correction by [Florian (2007)](https://coneural.org/florian/papers/05_cart_pole.pdf), who showed that the classic cart-pole equations, copied in many later papers, get this friction wrong: it depends on how hard the cart presses on the track, which changes as the pendulum moves. With dry friction, the cart can keep swinging forever, unless the controller [estimates the unknown force and cancels it](docs/friction.md#force-rejection).

## Problems

In all the animations, a small [random force](docs/model.md#random-force) keeps unbalancing the pendulum, as would happen in reality.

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

| Problem | [PID + velocity](docs/controllers/pid.md#pid--velocity) | [PID + position](docs/controllers/pid.md#pid--position) | [LQR](docs/controllers/lqr.md) | [PCT](docs/controllers/pct.md) |
| --- | --- | --- | --- | --- |
| [I: Balance](docs/problems/1-balance.md) | Stays up, cart stops but [wanders over time](docs/problems/1-balance.md#random-force) | Stays up, cart returns | Stays up, cart returns | Stays up, cart returns |
| [II: Move](docs/problems/2-move.md) | Cannot: stops the cart, but not at a target | Reaches the target | Reaches the target, fastest | Reaches the target, with the least overshoot |
| [III: Swing-up](docs/problems/3-swing-up.md) | Works after an [energy swing-up](docs/controllers/energy-swing-up.md), but the cart wanders | Works after an [energy swing-up](docs/controllers/energy-swing-up.md) | Works after an [energy swing-up](docs/controllers/energy-swing-up.md) | Works, with an added [energy level](docs/controllers/pct.md#swing-up) |

> **Note:** a [PID on the angle alone](docs/controllers/pid.md#pid-on-the-angle) is not enough, because it does not stop the cart once the pendulum is stable. That is why the table only includes the PID variants that also control the cart.

The gains were not tuned in the same way for every policy. With [equal tuning](docs/tuning.md) and a Kalman filter for the sensor noise, all the policies in the table perform almost the same on Problems I and II, except that PID + velocity cannot solve Problem II.

The [sensory learning network](docs/controllers/sensory-network.md) is not in the table. With the Kalman filter, it learns to balance in less than a minute, but scores 2.4 times worse than PCT on Problem I and twice as badly on Problem II. It does not solve Problem III.

**PCT stands out because it does not need the Kalman filter:** it works well with velocities estimated directly from noisy sensors, so it needs no model of the system to clean the signal. Without the filter, it is the best on both problems.

### Details on Problem I

All the policies receive the same two pushes, first on the cart and then on the pendulum, and the same random force:

| [PID + velocity](docs/controllers/pid.md#pid--velocity) | [PID + position](docs/controllers/pid.md#pid--position) |
| --- | --- |
| <img src="images/problem-1-balance.gif" width="260" alt="PID + velocity: the pendulum stays upright and the cart slows down away from the start"> | <img src="images/problem-1-pid-position.gif" width="260" alt="PID + position: the pendulum stays upright and the cart returns"> |

| [LQR](docs/controllers/lqr.md) | [PCT](docs/controllers/pct.md) |
| --- | --- |
| <img src="images/problem-1-lqr.gif" width="260" alt="LQR: the pendulum stays upright and the cart returns"> | <img src="images/problem-1-pct.gif" width="260" alt="PCT: the pendulum stays upright and the cart returns"> |

PID + velocity stops the cart wherever it is. The other three bring it back near the start. See the [full comparison](docs/problems/1-balance.md#controller-comparison).

**Conclusion:** PCT seems the best choice. It withstands the strongest pushes and does not need a Kalman filter: without one, the other three score [28% to 34% worse](docs/tuning.md#results) with equal tuning. With the filter, the four are practically tied, and PID + velocity is enough if the cart only has to stop.

### Details on Problem II

The cart must move 1.2 m to the left. The animations run at half speed:

| [PID + position](docs/controllers/pid.md#pid--position) | [LQR](docs/controllers/lqr.md) |
| --- | --- |
| <img src="images/problem-2-pid-position.gif" width="260" alt="PID + position: the cart first moves right, then left to the target"> | <img src="images/problem-2-move.gif" width="260" alt="LQR: the cart first moves right, then left to the target, faster than the others"> |

| [PCT](docs/controllers/pct.md) |
| --- |
| <img src="images/problem-2-pct.gif" width="260" alt="PCT: the cart first moves right, then left to the target, slower than the others"> |

LQR arrives first, but tilts the pendulum the most. [PID + velocity](docs/controllers/pid.md#pid--velocity) is not shown because it cannot move the cart to a target. Near the target, the random force keeps moving the cart slightly. See the [full comparison](docs/problems/2-move.md#controller-comparison).

**Conclusion:** LQR is the fastest with the current gains, but with [equal tuning](docs/tuning.md#results) the three perform almost the same. Again, PCT does not need a Kalman filter: without one, it is slightly better than PID + position (4%) and LQR (8%).

### Details on Problem III

PID and LQR balance the pendulum after an [energy swing-up](docs/controllers/energy-swing-up.md), so their animations start the same way. PCT also does the swing-up:

| [PID + velocity](docs/controllers/pid.md#pid--velocity) | [PID + position](docs/controllers/pid.md#pid--position) |
| --- | --- |
| <img src="images/problem-3-pid-velocity.gif" width="260" alt="Energy swing-up, then PID + velocity balances the pendulum"> | <img src="images/problem-3-pid-position.gif" width="260" alt="Energy swing-up, then PID + position balances the pendulum"> |

| [LQR](docs/controllers/lqr.md) | [PCT](docs/controllers/pct.md#swing-up) |
| --- | --- |
| <img src="images/problem-3-swing-up.gif" width="260" alt="Energy swing-up, then LQR balances the pendulum"> | <img src="images/problem-3-pct.gif" width="260" alt="PCT swings the pendulum up and balances it"> |

All of them keep the pendulum up. See the [full comparison](docs/problems/3-swing-up.md#controller-comparison).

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
| [`test_physics.py`](scripts/test_physics.py) | Checks the simulator |

Run them from the project folder, for example `python3 scripts/make_gifs.py`.

## Next steps

- [ ] Define the physical parameters
- [x] Implement PCT and compare it on Problems I and II
- [x] Test PCT on Problem III
- [x] Test PID + position on Problem II
- [ ] Test robustness to actuator limits
- [ ] Add Case II: Inverted pendulum on wheels
- [ ] Add Case III: Double inverted pendulum
