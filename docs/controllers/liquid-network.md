# Liquid neural network

[← Back to the README](../../README.md)

A small neural network whose neurons have memory. They are the *liquid time-constant* neurons of [Hasani et al. (2021)](https://arxiv.org/abs/2006.04439), whose authors include founders of Liquid AI. It reads **only the measured cart position and angle**: the other policies also need the velocities, which must be estimated from noisy sensors.

**It solves Problems I and II with neither velocities nor a Kalman filter.** In [Problem I](../problems/1-balance.md) it scores about the same as [PCT](pct.md) without the filter, and slightly worse than PCT with it. In [Problem II](../problems/2-move.md) it is clearly worse than both, by about 20%. **Being liquid gave no advantage:** the same network with fixed time constants does at least as well. What helps is the memory.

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
- **Cases:** new random ones in every generation. 12 are of the problem that it is trained for. The other 4 are of the other problem, with a weight of 0.1. In half of those of Problem II, the network first balances for 1 s at the start, and only then the target changes.
- **Networks:** 8 for each problem, from different random starts. The saved one is the best of them on separate cases, among those that also stay up for a minute and, for Problem II, when the target changes.

**A good score was not enough.** Two earlier versions scored well but failed in situations that they had not been trained for:

- **The cart far from the center.** Trained only on Problem I, the best network scored 5.7, better than every other policy, but fell in 90 of 100 tests of one minute. In the 5 s of training, the cart never got far from the center. The 4 cases of the other problem were added to fix this.
- **A target that changes while it balances.** In the cases of Problem II, the target is set from the beginning. With a target that changed later, one of the saved networks always fell. This is why half of the cases now include the change. The cost is a worse score.

## Comparison

The method is that of the [comparison with equal tuning](../tuning.md): 300 new cases, and each policy tuned or trained for each problem. Lower scores are better. For the networks, it is the median of the 8, with the best and the worst in parentheses:

| Policy | Velocities | Problem I | Problem II |
| --- | --- | --- | --- |
| **Liquid network** | Not used | 6.8 (6.4 to 9.0) | 11.1 (9.6 to 18.7) |
| Same network, fixed time constants | Not used | 6.4 (6.0 to 12.0) | 10.1 (9.9 to 13.3) |
| [PCT](pct.md) | Differences | 6.8 | 9.2 |
| [PID + position](pid.md#pid--position) | Differences | 8.7 | 9.6 |
| [LQR](lqr.md) | Differences | 9.1 | 10.0 |
| [PCT](pct.md) | Kalman filter | 5.9 | 9.0 |
| [PID + position](pid.md#pid--position) | Kalman filter | 5.9 | 9.0 |
| [LQR](lqr.md) | Kalman filter | 6.1 | 9.0 |

The saved networks are the best ones: 6.4 in Problem I and 9.6 in Problem II.

- **In Problem I, it matches PCT without the filter:** 4 of the 8 networks beat it, 7 beat PID + position, and all beat LQR.
- **In Problem II, it is behind:** only 3 of the 8 networks beat LQR without the filter, and none beats PCT or PID + position. Part of the gap may come from training also for changes of target, which this score does not include.
- **The Kalman filter is still better,** although it knows the exact model, except for the dry friction, and the noise level.
- **Liquid or fixed:** the networks with fixed time constants have a better median in both problems, but 8 networks are too few to say that they are better.
- **It never falls in the 300 cases** of its problem, with any of the 8 networks.

### Beyond the training

| Policy | Strong pushes, of 60 | Five times more noise, Problem I | Five times more noise, Problem II |
| --- | --- | --- | --- |
| **Liquid network** | 58 | 18.2 | 14.0 |
| Same network, fixed time constants | 58 | 19.1 | 13.7 |
| PCT, differences | 60 | 31.7 | 12.7 |
| PCT, Kalman filter | 60 | 11.7 | 9.4 |

The strong pushes are for the networks trained for Problem I. The noise goes up to 0.5° without training or tuning again, but the Kalman filter is told the new level.

- **In Problem I, it tolerates more noise than PCT with differences,** but less than with the Kalman filter.
- **It withstands strong pushes almost as well as PCT:** the median network falls in 2 of 60, and the worst one in 26.
- **One minute instead of 5 s:** 6 of the 8 networks for Problem I stay up in the 100 tests. Another one falls in 16, and the last one in all of them, in spite of its normal score (7.1). With fixed time constants, 6 of the 8 always stay up too. All the networks for Problem II do.
- **A target that changes after balancing for 1 s:** the 8 networks for Problem II stay up in the 300 cases, like the other policies.
- **Problem III:** it was only trained near upright, so it cannot swing the pendulum up. After an [energy swing-up](energy-swing-up.md), the network saved for Problem II catches it in 100 of 100 runs, but less gently than the other policies. See the [comparison](../problems/3-swing-up.md#controller-comparison).

### Where the cart stops

The saved network for Problem I keeps the pendulum up, but does not bring the cart back to the start. Under the random force it wanders, as with [PID + velocity](pid.md#pid--velocity), although not without limit: in 24 runs of 10 minutes it never fell, and the cart never went beyond 0.91 m. The one for Problem II stays within 0.39 m of the target.

| Problem I | Problem II |
| --- | --- |
| <img src="../../images/problem-1-liquid.gif" width="260" alt="Liquid network: the cart and then the pendulum are pushed, and the pendulum stays upright"> | <img src="../../images/problem-2-liquid.gif" width="260" alt="Liquid network: the cart first moves right, then left to the target"> |

## Limitations

- **The effort is not the same as for the other policies.** Each network was trained on 576,000 simulations of 5 s. Each of the others was tuned on 64,000, although they have at most 5 gains.
- **Training needs a simulator,** so it does depend on a model, even if the network does not contain one. How it behaves with other parameters was not tested.
- **It cannot be explained like the others.** PID and PCT have a few gains with a meaning. Here there are 121 numbers, and the two failures during training show that a good score can hide a problem. There may be others.
- **The result depends on luck:** some starts end in worse networks, so several must be trained and compared.
- **These choices are ours:** 8 neurons, all connected, and one update of the states per sample. The paper uses six.

The network is in [`scripts/liquid_network.py`](../../scripts/liquid_network.py), and the saved parameters in [`scripts/liquid_network.json`](../../scripts/liquid_network.json). The results are generated by [`scripts/train_liquid_network.py`](../../scripts/train_liquid_network.py), with fixed seeds, except for those of 10 minutes.

## Used in

- [Problem I: Keep the pendulum upright](../problems/1-balance.md)
- [Problem II: Move the cart to a given position](../problems/2-move.md)
- [Problem III: Swing the pendulum up](../problems/3-swing-up.md), after the energy swing-up
