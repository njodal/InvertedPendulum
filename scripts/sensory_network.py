"""Neural network that learns to balance while it controls, with a local rule.

Reconstruction of the simpler network of Mårtensson et al. (2025), from the founders
of IntuiCell: https://arxiv.org/abs/2503.15130. See docs/controllers/sensory-network.md
for what the paper does not state and was chosen here. Requires numpy.
"""

import json
from pathlib import Path

import numpy as np

WEIGHTS = Path(__file__).resolve().parent / "sensory_network.json"
SYNAPSES = 25  # of each sensor


def sensor_activity(s, scales=(1.0, 1.0, 1.0, 1.0)):
    """Eight sensors, never negative: each part of the state, to the right and left.

    A sensor is at 0 at its set point, and at 1 when the error equals its scale.
    """
    error = (np.asarray(s).T / np.asarray(scales).T).T
    return np.concatenate([np.maximum(error, 0), np.maximum(-error, 0)])


class SensoryNetwork:
    """Eight sensors connected to two motor neurons, which push right and left.

    control(t, state) returns the force and, while learning is True, also changes the
    weights of the synapses; while reconnecting is True, it also reconnects them. With a shape, it runs that many independent networks at once; the
    settings and these switches may then be arrays, with one value for each network.
    """

    def __init__(self, scales, force, rate, rng, shape=()):
        self.scales, self.force, self.rate, self.rng = scales, force, rate, rng
        self.learning = self.reconnecting = True
        size = (8, SYNAPSES, *shape)
        self.to_right = rng.integers(2, size=size).astype(bool)  # the target neuron
        self.weights = np.zeros(size)

    def control(self, t, s):
        sensors = sensor_activity(s, self.scales)[:, None]
        inputs = sensors * self.weights
        right = (inputs * self.to_right).sum(axis=(0, 1))
        left = inputs.sum(axis=(0, 1)) - right
        if np.any(self.learning):
            self.learn(sensors, np.where(self.to_right, right, left))
        return self.force * (right - left)

    def learn(self, sensors, neuron):
        """Algorithm 1 of the paper. neuron: activity of the target of each synapse."""
        change = self.learning * self.rate * ((sensors > 2 * neuron).astype(float) - (neuron > 1))
        self.weights = np.clip(self.weights + change, 0, 1)
        # Both too active: the synapse did not help. Reconnect it at random.
        moved = (sensors > 1) & (neuron > 1) & self.learning & self.reconnecting
        if moved.any():
            self.weights[moved] = 0
            self.to_right[moved] = self.rng.integers(2, size=moved.sum())

    def gains(self):
        """Force per unit of each sensor, all that is left once learning stops."""
        net = (self.weights * np.where(self.to_right, 1, -1)).sum(axis=1)
        return self.force * net / np.concatenate([self.scales, self.scales])


def trained_network(*gains, target=0.0):
    """Controller (t, state) -> force of a network that no longer learns.

    gains: the eight of SensoryNetwork.gains, or nothing to load the saved ones.
    """
    if not gains:
        gains = json.loads(WEIGHTS.read_text())["Kalman filter"]["gains"]
    gains = np.array(gains)

    def control(t, s):
        x, v, th, w = s
        return np.sum(gains * sensor_activity(np.array([x - target, v, th, w])), axis=0)

    return control
