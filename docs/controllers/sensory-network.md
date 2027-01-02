# Sensory learning network

[← Back to the README](../../README.md)

A small neural network that **learns while it controls**. It is not given a model, a score or examples: each neuron changes its own connections to reduce the activity of the sensors that reach it. It is a reconstruction of the simpler network of [Mårtensson et al. (2025)](https://arxiv.org/abs/2503.15130), from the founders of IntuiCell, who also use it to balance a pendulum on a cart.

**It learns to balance in less than a minute, after about 16 falls, but controls worse than the other policies.** With a Kalman filter, its score in [Problem I](../problems/1-balance.md) is 2.4 times that of [PCT](pct.md) (lower is better). It must also stop learning once it balances, or it usually falls again.

![Diagram: eight sensors connect through synapses that learn to two motor neurons, right and left, and the difference between them is the force on the cart](../../images/sensory-network.svg)

## How it works

- **Eight sensors:** the cart position, its velocity, the angle and the angular velocity, each with one sensor for errors to the right and another for errors to the left. A sensor is at 0 when there is no error, and at 1 when the error equals its scale.
- **Two motor neurons**, which push right and left. The activity $A$ of each one is the sum of its inputs $a_i$ times their weights $w_i$, and the force is proportional to the difference between both.
- **25 synapses for each sensor**, connected at random to the two neurons, with weights between 0 and 1.

Every 10 ms, each synapse follows three rules:

| Condition | Change | Meaning |
| --- | --- | --- |
| $a_i > 2A$ | The weight increases | The neuron is ignoring this sensor |
| $A > 1$ | The weight decreases | The neuron is too active |
| $a_i > 1$ and $A > 1$ | The synapse is reconnected at random, with weight 0 | The neuron reacts, but the error is not corrected |

If a sensor is connected to the wrong neuron, the force makes the error larger, and the third rule ends up moving the synapse. Once the connections are right, the errors stay small and the connections hardly change.

**Once it stops learning, it is almost [LQR](lqr.md):** one gain for each part of the state, except that the gains to the right and to the left may differ. What is new is how it finds them.

## What the paper does not state

The paper has no code, no success rate and no comparison with other controllers, and it leaves out several values. This is why this is a reconstruction. These choices are ours:

- **Scales, force and learning rate:** found with a search, described below.
- **Force:** proportional to the difference between the neurons. The paper only says that it depends on their relative activity.
- **Initial weights:** zero.
- **Falls:** beyond 45°, or 2.4 m from the center, the pendulum is put back near upright and held for 0.5 s.
- **Success:** staying up for 60 s. The paper says "several tens of seconds".

| Estimator | $x$ | $\dot{x}$ | $\theta$ | $\dot{\theta}$ | Force | Learning rate |
| --- | --- | --- | --- | --- | --- | --- |
| Kalman filter | 0.61 m | 0.68 m/s | 6.1° | 0.65 rad/s | 195 N | 4.4 × 10⁻⁵ |
| Differences | 0.93 m | 0.71 m/s | 4.3° | 0.84 rad/s | 412 N | 9.4 × 10⁻⁶ |

The first four are the scales of the sensors. The force is for a difference of 1 between the neurons, before the 20 N limit.

## Learning

104 networks, each with different random connections, learn for up to 10 minutes from noisy sensors and with the [random force](../model.md#random-force). They are compared with networks that do not follow the rules: after every fall, all their synapses are reconnected at random, with random weights.

| Estimator | Network | Learned | Time (median) | Falls (median) |
| --- | --- | --- | --- | --- |
| Kalman filter | With the rules | 104 of 104 | 43 s | 16 |
| | At random | 94 of 104 | 162 s | 122 |
| Differences | With the rules | 85 of 104 | 151 s | 61 |
| | At random | 94 of 104 | 132 s | 99 |

- **With the Kalman filter, the rules help:** the network learns with eight times fewer falls than at random, and then controls much better.
- **With differences, they help less:** fewer networks learn than at random, probably because the noise also activates the velocity sensors. Those that learn do control better.
- **Finding connections that balance is not hard:** chance alone does it most of the time. Finding good ones is.
- **The settings matter:** in an early exploration with a wide range of settings, the rules succeeded less often than chance.

### It must stop learning

This is how many networks with the Kalman filter fell again in the rest of the 10 minutes, depending on what they did after staying up for 60 s:

| After learning | Networks that fell again |
| --- | --- |
| Keep learning | 86 of 104 |
| Keep changing the weights, without reconnecting | 76 of 104 |
| Stop learning | 5 of 104 |

The rules do not recognize a good solution: they keep changing it until it stops working. The paper does describe solutions that are lost and found again, but says that a stable one is reached in the end. That did not happen here, perhaps because of the choices above, the random force or the sensor noise.

## Comparison

Networks that have stopped learning, with the method of the [comparison with equal tuning](../tuning.md): the same score, sensor noise, and 300 cases not used for learning. The score is the median of the networks that learned; the other policies use the gains tuned for each problem.

| Policy | Problem I, Kalman filter | Problem I, differences | Problem II, Kalman filter | Problem II, differences |
| --- | --- | --- | --- | --- |
| **Network** | 14.0 | 64.3 | 17.8 | 38.5 |
| Random connections | 102.1 | 99.5 | 126.8 | 98.2 |
| [PID + position](pid.md#pid--position) | 5.9 | 8.7 | 9.0 | 9.6 |
| [LQR](lqr.md) | 6.1 | 9.1 | 9.0 | 10.0 |
| [PCT](pct.md) | 5.9 | 6.8 | 9.0 | 9.2 |

- **Problem I, solved with the Kalman filter, but not always well:** 95 of the 104 networks stay up in all 300 cases. The scores go from 8.7 to 34.1 between the best and the worst 10%.
- **Problem II, without learning it:** moving the set point of the position is enough to move the cart. 92 of the 104 networks never fall. Their score is about twice that of the others.
- **Without the filter, it is not competitive:** it scores nine times worse than PCT in Problem I. It has no memory to smooth the noise.
- **Strong pushes:** with the filter, the median network withstands 58 of 60, and the worst one none. PCT and LQR withstand 60.
- **Part of the gap is asymmetry:** each side learns separately. With the same median gains on both sides, the score in Problem I would drop from 14.0 to 9.2.
- **Problem III:** like LQR, it only works near upright. After an [energy swing-up](energy-swing-up.md), the saved network catches the pendulum in 100 of 100 runs. See the [comparison](../problems/3-swing-up.md#controller-comparison).

![Animation: the cart and then the pendulum are pushed; the network keeps the pendulum upright while the cart moves around the start](../../images/problem-1-network.gif)

The animation shows the saved network, which is the first one trained and not the best: it scores 23.6 in Problem I. It learned before [dry friction](../friction.md) was added to the model, but still works with it. The first network trained with friction does worse: after a push on the cart, it lets the cart drift away, because one of its gains has the wrong sign. Running the training script replaces the saved network with that one.

## Limitations

- **The settings were searched without dry friction**, which was added to the model later. All the other results on this page include it.
- **The search of the settings is not free.** It trained 1920 networks for each estimator, and used the score and the simulator. The rules themselves use neither, but the scales already say how large each error may be.
- **The effort is not the same as for the other policies,** which had 2000 trials of 5 s each. Here, each trial is a whole learning process.
- **The Kalman filter needs a model,** so only the version with differences learns without one.
- **Only the simpler network of the paper was tested,** not the one with a middle layer.

The network is in [`scripts/sensory_network.py`](../../scripts/sensory_network.py), and the saved gains in [`scripts/sensory_network.json`](../../scripts/sensory_network.json). The results are generated by [`scripts/train_sensory_network.py`](../../scripts/train_sensory_network.py), with fixed seeds. With `--search`, it also repeats the search of the settings.

## Used in

- [Problem I: Keep the pendulum upright](../problems/1-balance.md)
- [Problem II: Move the cart to a given position](../problems/2-move.md)
- [Problem III: Swing the pendulum up](../problems/3-swing-up.md), after the energy swing-up
