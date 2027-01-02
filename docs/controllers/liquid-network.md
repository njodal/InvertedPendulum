# Liquid neural network

[← Back to the README](../../README.md)

A small neural network whose neurons have memory. They are the *liquid time-constant* neurons of [Hasani et al. (2021)](https://arxiv.org/abs/2006.04439), whose authors include founders of Liquid AI. It reads **only the measured cart position and angle**: the other policies also need the velocities, which must be estimated from noisy sensors.

**It controls about as well as the other policies, and needs neither velocities nor a Kalman filter.** In [Problem I](../problems/1-balance.md) it usually scores slightly better than [PCT](pct.md) without the filter, and slightly worse than PCT with it. In [Problem II](../problems/2-move.md) it is slightly worse than both. **Being liquid made no clear difference:** the same network with fixed time constants does the same. What helps is the memory.

![Diagram: two sensors, the cart position and the angle, feed eight neurons connected to each other, and the sum of their states is the force on the cart](../../images/liquid-network.svg)

## How it works

Each neuron keeps a state $h$ that changes over time:

$$\frac{dh}{dt} = -\left(\frac{1}{\tau} + f\right) h + f A$$

- $f$ is the input: it grows from 0 to a maximum with the sensors and with the states of the other neurons.
- $A$ is the state toward which the input drives the neuron.
- $\tau$ is the time constant without input: how long the neuron takes to forget.

The input appears twice. It drives the neuron, and it also makes it faster, because the time constant becomes $1 / (1/\tau + f)$. This is why it is called liquid.

The network has 8 neurons, all connected to each other, and the force is a weighted sum of their states. It has 121 parameters, all found by training. Every 10 ms it reads the sensors and updates the states once.

**The memory replaces the velocity estimator.** A velocity cannot be read from a single measurement, but it can be obtained by comparing the present with the past.

## Training

Unlike the [sensory learning network](sensory-network.md), it does not learn while it controls. It is trained beforehand in the simulator, and then it does not change:

- **Method:** [CMA-ES](https://arxiv.org/abs/1604.00772), an evolution strategy. Each of its 1500 generations tries 24 variants of the network and moves toward the best ones.
- **Goal:** the score of the [comparison with equal tuning](../tuning.md#method), with the same sensor noise and random force.
- **Cases:** new random ones in every generation. 12 are of the problem that it is trained for. The other 4 are of the other problem, with a weight of 0.1.
- **Networks:** 8 for each problem, from different random starts. The saved one is the best of them on separate cases, among those that stay up for a minute in all of them.

**A good score was not enough.** At first, the networks for Problem I were trained only on that problem. The best one scored 5.7, better than every other policy, but fell in 90 of 100 tests of one minute: in the 5 s of training, the cart never got far from the center, so the network did not learn what to do there. The 4 cases of the other problem were added to fix this.

## Comparison

The method is that of the [comparison with equal tuning](../tuning.md): 300 new cases, and each policy tuned or trained for each problem. Lower scores are better. For the networks, it is the median of the 8, with the best and the worst in parentheses:

| Policy | Velocities | Problem I | Problem II |
| --- | --- | --- | --- |
| **Liquid network** | Not used | 6.3 (6.1 to 8.8) | 9.8 (9.5 to 10.2) |
| Same network, fixed time constants | Not used | 6.3 (5.7 to 14.6) | 9.4 (9.3 to 10.1) |
| [PCT](pct.md) | Differences | 6.8 | 9.2 |
| [PID + position](pid.md#pid--position) | Differences | 8.6 | 9.5 |
| [LQR](lqr.md) | Differences | 9.0 | 9.9 |
| [PCT](pct.md) | Kalman filter | 5.9 | 9.0 |
| [PID + position](pid.md#pid--position) | Kalman filter | 5.9 | 9.0 |
| [LQR](lqr.md) | Kalman filter | 6.1 | 9.0 |

- **Without the filter, it is among the best in Problem I:** 5 of the 8 networks beat PCT, 7 beat PID + position, and all beat LQR. In Problem II, none of them beats PCT.
- **The Kalman filter is still better,** although it knows the exact model and the noise level.
- **Liquid or fixed, no clear difference.** With time constants that do not depend on the input, the median is the same in Problem I and slightly better in Problem II. In Problem I, the worst networks are the fixed ones, but 8 networks are too few to draw a conclusion.
- **It never falls in the 300 cases** of its problem, with any of the 8 networks.

### Beyond the training

| Policy | Strong pushes, of 60 | Five times more noise, Problem I | Five times more noise, Problem II |
| --- | --- | --- | --- |
| **Liquid network** | 56 | 19.9 | 11.7 |
| Same network, fixed time constants | 54 | 20.2 | 11.5 |
| PCT, differences | 60 | 31.9 | 13.0 |
| PCT, Kalman filter | 60 | 11.6 | 9.4 |

The strong pushes are for the networks trained for Problem I. The noise goes up to 0.5° without training or tuning again, but the Kalman filter is told the new level.

- **It tolerates more noise than PCT with differences,** but much less than with the Kalman filter.
- **It withstands strong pushes worse than PCT,** which never falls in this test.
- **One minute instead of 5 s:** 7 of the 8 liquid networks for Problem I stay up in the 100 tests, but the other one falls in all of them, in spite of its good score (6.4). With fixed time constants, 6 of the 8 always stay up. All the networks for Problem II do.
- **Problem III was not tried.** The network was only trained near upright.

### Where the cart stops

The saved network for Problem I keeps the pendulum up, but does not bring the cart back to the start. Under the random force it wanders, as with [PID + velocity](pid.md#pid--velocity), although not without limit: in 24 runs of 10 minutes it never fell, and the cart never went beyond 1.3 m. The one for Problem II stays within 0.32 m of the target.

| Problem I | Problem II |
| --- | --- |
| <img src="../../images/problem-1-liquid.gif" width="260" alt="Liquid network: the cart and then the pendulum are pushed, and the pendulum stays upright"> | <img src="../../images/problem-2-liquid.gif" width="260" alt="Liquid network: the cart first moves right, then left to the target"> |

## Limitations

- **The effort is not the same as for the other policies.** Each network was trained on 576,000 simulations of 5 s. Each of the others was tuned on 64,000, although they have at most 5 gains.
- **Training needs a simulator,** so it does depend on a model, even if the network does not contain one. How it behaves with other parameters was not tested.
- **It cannot be explained like the others.** PID and PCT have a few gains with a meaning. Here there are 121 numbers, and the falls after a minute show that a good score can hide a problem.
- **The result depends on luck:** some starts end in worse networks, so several must be trained and compared.
- **These choices are ours:** 8 neurons, all connected, and one update of the states per sample. The paper uses six.

The network is in [`scripts/liquid_network.py`](../../scripts/liquid_network.py), and the saved parameters in [`scripts/liquid_network.json`](../../scripts/liquid_network.json). The results are generated by [`scripts/train_liquid_network.py`](../../scripts/train_liquid_network.py), with fixed seeds, except for those of 10 minutes.

## Used in

- [Problem I: Keep the pendulum upright](../problems/1-balance.md)
- [Problem II: Move the cart to a given position](../problems/2-move.md)
