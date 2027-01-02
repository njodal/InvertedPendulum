"""Recurrent network of liquid time-constant neurons that balances the pendulum.

The neurons are those of Hasani et al. (2021): https://arxiv.org/abs/2006.04439.
The network reads only the cart position and the angle, not the velocities. It is
trained by train_liquid_network.py. See docs/controllers/liquid-network.md.
Requires numpy.
"""

import json
from pathlib import Path

import numpy as np

from cart_pendulum import CONTROL_DT, F_MAX

WEIGHTS = Path(__file__).resolve().parent / "liquid_network.json"
NEURONS = 8
SENSOR_SCALES = 0.3, 0.1  # cart position [m] and angle [rad] that count as 1
# Groups of parameters and how many of each, in the order of the flat vector.
SIZES = {
    "recurrent": NEURONS**2,  # weights between neurons, one row for each target
    "position": NEURONS, "angle": NEURONS,  # weights of the sensors
    "bias": NEURONS,
    "log_tau": NEURONS,  # logarithm of the time constant without input [s]
    "log_rate": NEURONS,  # logarithm of the largest rate that the input adds [1/s]
    "goal": NEURONS,  # state toward which the input drives the neuron (A in the paper)
    "output": NEURONS, "output_bias": 1,  # from the states to the force / F_MAX
}
PARAMETERS = sum(SIZES.values())


def split(parameters):
    """The groups of SIZES, from the flat vector (first axis)."""
    ends = np.cumsum(list(SIZES.values()))[:-1]
    return dict(zip(SIZES, np.split(np.asarray(parameters), ends)))


def liquid_network(*parameters, problem="I", liquid=True, target=0.0):
    """Controller (t, state) -> force. It ignores the velocities in the state.

    parameters: the flat vector, or nothing to load the saved one for problem. Each
    may be an array, to run many networks at once. With liquid=False, the input does
    not change the time constants: an ordinary recurrent network, for comparison.
    """
    if not parameters:
        parameters = json.loads(WEIGHTS.read_text())[problem]
    p = split(np.array(parameters, float))
    weights = p["recurrent"].reshape(NEURONS, NEURONS, *p["bias"].shape[1:])
    leak, rate = np.exp(-p["log_tau"]), np.exp(p["log_rate"])
    h = np.zeros_like(p["bias"])

    def control(t, s):
        nonlocal h
        drive = (
            p["bias"] + p["position"] * ((s[0] - target) / SENSOR_SCALES[0])
            + p["angle"] * (s[2] / SENSOR_SCALES[1]) + (weights * h).sum(axis=1))
        f = rate / (1 + np.exp(-drive))
        # dh/dt = -(leak + f) h + f goal, by the semi-implicit Euler method.
        decay = leak + f if liquid else leak
        h = (h + CONTROL_DT * f * p["goal"]) / (1 + CONTROL_DT * decay)
        return F_MAX * ((p["output"] * h).sum(axis=0) + p["output_bias"][0])

    return control
