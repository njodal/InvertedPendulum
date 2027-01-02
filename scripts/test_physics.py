"""Check the model and the integrator in cart_pendulum.py against physics.

Requires numpy and scipy. Run: python3 scripts/test_physics.py
"""

import unittest
from unittest import mock

import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import expm, solve_discrete_are

import cart_pendulum as cp
import compare_tuning as ct
from cart_pendulum import I, M, b, g, l, m
from liquid_network import SIZES, liquid_network
from sensory_network import SensoryNetwork, sensor_activity, trained_network


def com_velocity(s):
    """Velocity (horizontal, vertical) of the pendulum's center of mass."""
    _, v, th, w = s
    return v + l * w * np.cos(th), -l * w * np.sin(th)


def energy(s):
    """Total energy from the velocities of the bodies, not from the model."""
    _, v, th, w = s
    ux, uy = com_velocity(s)
    kinetic = 0.5 * M * v**2 + 0.5 * m * (ux**2 + uy**2) + 0.5 * I * w**2
    return kinetic + m * g * l * np.cos(th)


def momentum(s):
    """Total horizontal momentum."""
    return M * s[1] + m * com_velocity(s)[0]


def rate(quantity, s, s_dot, h=1e-6):
    """Time derivative of quantity along s_dot, by central differences."""
    return (quantity(s + h * s_dot) - quantity(s - h * s_dot)) / (2 * h)


def without_dry_friction(test):
    """Turn off dry friction during a test. DryFrictionTest covers it."""
    patch = mock.patch.object(cp, "mu", 0.0)
    patch.start()
    test.addCleanup(patch.stop)


class ModelTest(unittest.TestCase):
    """Together, both balances determine the two equations of motion (w != 0)."""

    def setUp(self):
        rng = np.random.default_rng(0)
        states = rng.uniform([-1, -3, -np.pi, -10], [1, 3, np.pi, 10], (200, 4))
        self.cases = list(zip(states, rng.uniform(-20, 20, (200, 3))))
        without_dry_friction(self)

    def test_power_balance(self):
        for s, (F, cart, pend) in self.cases:
            power = (F + cart) * s[1] - b * s[1] ** 2 + pend * com_velocity(s)[0]
            s_dot = cp.dynamics(s, F, cart, pend)
            self.assertAlmostEqual(rate(energy, s, s_dot), power, delta=1e-5)

    def test_horizontal_momentum_balance(self):
        for s, (F, cart, pend) in self.cases:
            force = F + cart + pend - b * s[1]
            s_dot = cp.dynamics(s, F, cart, pend)
            self.assertAlmostEqual(rate(momentum, s, s_dot), force, delta=1e-5)


    def test_balances_with_dry_friction(self):
        def vertical_velocity(s):
            return com_velocity(s)[1]

        with mock.patch.object(cp, "mu", 0.3):
            for s, (F, cart, pend) in self.cases:
                s_dot = cp.dynamics(s, F, cart, pend)
                # The track supports the weight plus the vertical acceleration.
                normal = (M + m) * g + m * rate(vertical_velocity, s, s_dot)
                friction = -b * s[1] - 0.3 * normal * np.tanh(s[1] / cp.V_DRY)
                force = F + cart + pend + friction
                power = (F + cart + friction) * s[1] + pend * com_velocity(s)[0]
                self.assertAlmostEqual(rate(momentum, s, s_dot), force, delta=1e-4)
                self.assertAlmostEqual(rate(energy, s, s_dot), power, delta=1e-4)


class SimulationTest(unittest.TestCase):
    START = [0.0, 0.0, 0.5, 0.0]  # released off balance: swings through full arcs

    def test_energy_is_conserved_without_friction_or_force(self):
        with mock.patch.object(cp, "b", 0.0), mock.patch.object(cp, "mu", 0.0):
            states = cp.simulate(self.START, lambda t, s: 0.0, 10.0)
        e = np.array([energy(s) for s in states])
        drift = abs(e - e[0]).max() / (m * g * l)
        print(f"\nmax energy drift in 10 s: {drift:.1e} of m*g*l")
        self.assertLess(drift, 1e-6)

    def test_matches_scipy(self):
        for F in (0.0, 1.0):  # constant forces, so both solve the same problem
            with self.subTest(F=F):
                states = cp.simulate(self.START, lambda t, s: F, 10.0)
                t = np.arange(len(states)) * cp.DT
                ref = solve_ivp(
                    lambda t, s: cp.dynamics(s, F), (0, t[-1]), self.START,
                    method="DOP853", t_eval=t, rtol=1e-12, atol=1e-12,
                )
                self.assertTrue(ref.success)
                error = abs(states - ref.y.T).max()
                print(f"\nmax difference from SciPy in 10 s, F = {F} N: {error:.1e}")
                # Dry friction changes quickly when the cart reverses.
                self.assertLess(error, 1e-5)

    def test_force_is_held_between_controller_samples(self):
        calls, forces = [], []
        dynamics = cp.dynamics

        def control(t, s):
            calls.append(t)
            return float(len(calls))

        def record(s, F, *pushes):
            forces.append(F)
            return dynamics(s, F, *pushes)

        with mock.patch.object(cp, "dynamics", record):
            cp.simulate(self.START, control, 5 * cp.CONTROL_DT)
        np.testing.assert_allclose(calls, np.arange(5) * cp.CONTROL_DT)
        per_sample = 4 * round(cp.CONTROL_DT / cp.DT)  # RK4: 4 evaluations a step
        np.testing.assert_array_equal(forces, np.repeat(np.arange(1, 6), per_sample))

    def test_sensors(self):
        received = []

        def control(t, s):
            received.append(s)
            return 0.0

        # Constant velocities: without noise, the estimates must be exact.
        sensed = cp.with_sensors(
            control, cp.difference_estimator(), 0.0, 0.0, np.random.default_rng(0))
        for k in range(3):
            t = k * cp.CONTROL_DT
            sensed(t, np.array([2 * t, 2.0, 0.1 - 3 * t, -3.0]))
        np.testing.assert_allclose(received[-1], [2 * t, 2.0, 0.1 - 3 * t, -3.0])

        received.clear()
        sensed = cp.with_sensors(
            control, cp.difference_estimator(), 0.02, 0.01, np.random.default_rng(0))
        for k in range(20000):
            sensed(k * cp.CONTROL_DT, np.zeros(4))
        amplified = np.sqrt(2) / cp.CONTROL_DT
        expected = [0.01, 0.01 * amplified, 0.02, 0.02 * amplified]
        np.testing.assert_allclose(np.std(received, axis=0), expected, rtol=0.05)

    def test_kalman_gain_and_prediction_match_scipy(self):
        noise, pushes = (0.02, 0.01), (5.0, 0.5)
        A, B = cp.linear_model()
        full = expm(np.block([[A, B], [np.zeros((2, 6))]]) * cp.CONTROL_DT)
        Ad, Bd, C = full[:4, :4], full[:4, 4:], np.eye(4)[[0, 2]]
        Q, R = Bd @ np.diag(np.square(pushes)) @ Bd.T, np.diag([0.01**2, 0.02**2])
        P = solve_discrete_are(Ad.T, C.T, Q, R)
        K = P @ C.T @ np.linalg.inv(C @ P @ C.T + R)
        for z, F in (([1, 0], 0.0), ([0, 1], 0.0), ([0, 0], 3.0)):
            estimate = cp.kalman_estimator(*noise, *pushes)
            estimate(np.zeros(2), 0.0)
            predicted = Bd[:, 0] * F
            expected = predicted + K @ (z - C @ predicted)
            np.testing.assert_allclose(
                estimate(np.array(z, float), F), expected, rtol=1e-6, atol=1e-12)

    def test_kalman_estimates_velocities_better_than_differences(self):
        noise = np.radians(0.5), 0.005
        errors = {}
        for name, estimator in (
            ("difference", cp.difference_estimator()),
            ("kalman", cp.kalman_estimator(*noise)),
        ):
            estimates = []

            def recorded(z, F):
                estimates.append(estimator(z, F))
                return estimates[-1]

            control = cp.with_sensors(
                cp.pid_angle(), recorded, *noise, np.random.default_rng(0))
            states = cp.simulate([0, 0, 0, 0], control, 10.0)
            true = states[:: round(cp.CONTROL_DT / cp.DT)]
            errors[name] = np.sqrt(np.mean((estimates - true) ** 2, axis=0))
        print(f"\nRMS errors [m, m/s, rad, rad/s]: {errors}")
        np.testing.assert_array_less(5 * errors["kalman"][[1, 3]], errors["difference"][[1, 3]])


class TuningTest(unittest.TestCase):
    def test_batch_simulator_matches_the_single_one(self):
        make = {
            "PID": cp.pid_angle, "PID + velocity": cp.pid_velocity,
            "PID + position": cp.pid_position, "LQR": lambda: cp.go_to(0, 0, 0),
            "PCT": cp.pct_hierarchy,
        }
        noise = np.radians(0.1), 0.001
        for problem, strong in (("I", False), ("II", False), ("I", True)):
            cases = ct.make_cases(problem, 1, seed=0, strong=strong)
            push = [(ct.T_PUSH, cases["length"][0],
                     "cart" if cases["on_cart"][0] else "pendulum", cases["push"][0])]
            for name in ct.CONTROLLERS:
                for estimator, make_estimator in ct.ESTIMATORS.items():
                    with self.subTest(problem, strong=strong, name=name, estimator=estimator):
                        control = cp.with_sensors(
                            make[name](), make_estimator(*noise), *noise,
                            np.random.default_rng(1))
                        states = cp.simulate([cases["start"][0], 0, 0, 0], control,
                                             ct.DURATION, push, cases["wind"][:, 0])
                        # Two equal candidates: neither may affect the other.
                        _, up, tilt = ct.simulate(
                            name, [ct.CONTROLLERS[name][1]] * 2, cases, problem,
                            ct.SCALES["balanced"][problem], estimator, noise, seed=1)
                        stayed_up = bool(np.all(abs(states[:, 2]) < np.pi / 2))
                        np.testing.assert_array_equal(up[:, 0], stayed_up)
                        if stayed_up:
                            np.testing.assert_allclose(
                                tilt[:, 0], np.degrees(abs(states[:, 2]).max()), rtol=1e-6)


class DisturbanceTest(unittest.TestCase):
    def test_random_force_has_the_requested_statistics(self):
        force = cp.random_force(2000.0, seed=0, std=0.05, correlation_time=0.3)
        lag = round(0.3 / cp.DT)
        correlation = np.corrcoef(force[:-lag], force[lag:])[0, 1]
        self.assertLess(abs(force.mean()), 0.005)
        self.assertAlmostEqual(force.std(), 0.05, delta=0.005)
        self.assertAlmostEqual(correlation, np.exp(-1), delta=0.05)

    def test_constant_disturbance_equals_a_push_on_the_pendulum(self):
        push = cp.simulate([0, 0, 0, 0], cp.pid_position(), 1.0,
                           [(0.0, 1.0, "pendulum", 0.2)])
        force = cp.simulate([0, 0, 0, 0], cp.pid_position(), 1.0,
                            disturbance=np.full(round(1.0 / cp.DT), 0.2))
        np.testing.assert_array_equal(push, force)


class ControllerTest(unittest.TestCase):
    def setUp(self):
        without_dry_friction(self)  # with it, the cart never stops completely

    def test_position_loop_returns_the_cart_after_a_push(self):
        for push in ((0.5, 0.15, "cart", 10.0), (0.5, 0.1, "pendulum", 1.0)):
            with self.subTest(push=push[2]):
                states = cp.simulate([0, 0, 0, 0], cp.pid_position(), 8.0, [push])
                x, v, th, w = states.T
                self.assertLess(abs(x).max(), 0.25)
                self.assertLess(abs(x[-1]), 0.005)
                self.assertLess(abs(v[-1]), 0.005)
                self.assertLess(abs(th[-1]), 0.005)

    def test_position_loop_moves_the_cart_to_its_target(self):
        states = cp.simulate([0, 0, 0, 0], cp.pid_position(target=-1.2), 10.0)
        self.assertGreater(states[:, 0].max(), 0.01)  # first, away from the target
        np.testing.assert_allclose(states[-1], [-1.2, 0, 0, 0], atol=0.005)

    def test_velocity_loop_stops_the_cart_after_a_push(self):
        for push in ((0.5, 0.15, "cart", 10.0), (0.5, 0.1, "pendulum", 1.0)):
            with self.subTest(push=push[2]):
                states = cp.simulate([0, 0, 0, 0], cp.pid_velocity(), 8.0, [push])
                x, v, th, w = states.T
                self.assertLess(abs(x).max(), 0.5)
                self.assertGreater(abs(x[-1]), 0.05)  # it does not return
                self.assertLess(abs(v[-1]), 0.005)
                self.assertLess(abs(th[-1]), 0.005)

    def test_pct_returns_the_cart_after_a_push(self):
        for push in ((0.5, 0.15, "cart", 10.0), (0.5, 0.1, "pendulum", 1.0)):
            with self.subTest(push=push[2]):
                states = cp.simulate([0, 0, 0, 0], cp.pct_hierarchy(), 8.0, [push])
                self.assertLess(abs(states[:, 0]).max(), 0.25)
                np.testing.assert_array_less(abs(states[-1]), 0.005)

    def test_pct_survives_every_push_up_to_a_strong_one(self):
        for force in np.arange(1.0, 6.1, 0.5):  # it may fall only in part of the range
            with self.subTest(force=force):
                push = (0.5, 0.1, "pendulum", force)
                states = cp.simulate([0, 0, 0, 0], cp.pct_hierarchy(), 4.0, [push])
                self.assertLess(abs(states[:, 2]).max(), np.pi / 2)

    def test_pct_moves_the_bob_to_its_reference(self):
        states = cp.simulate([0, 0, 0, 0], cp.pct_hierarchy(target=0.5), 15.0)
        self.assertLess(states[:, 0].min(), -0.005)  # first, away from the target
        np.testing.assert_allclose(states[-1], [0.5, 0, 0, 0], atol=0.005)

    def test_pct_gains_of_the_paper_do_not_balance_this_model(self):
        control = cp.pct_hierarchy(k1=1.0, k2=20.0, k3=20000.0, k4=0.56, ki=0.51)
        with np.errstate(all="ignore"):  # a fallen pendulum may diverge
            angle = cp.simulate([0, 0, 0.05, 0], control, 4.0)[:, 2]
        self.assertGreater(abs(angle).max(), np.pi / 2)

    def test_swing_up_ends_balanced_at_the_start(self):
        for name, control in (
            ("energy + LQR", cp.swing_up()),
            ("energy + PID", cp.swing_up(cp.pid_position())),
            ("PCT", cp.pct_swing_up()),
        ):
            with self.subTest(control=name):
                states = cp.simulate([0, 0, np.pi, 0], control, 10.0)
                x, v, th, w = states.T
                tilt = (th + np.pi) % (2 * np.pi) - np.pi
                self.assertLess(abs(tilt[round(4.0 / cp.DT):]).max(), 0.1)
                self.assertLess(abs(x).max(), 0.5)
                np.testing.assert_allclose([x[-1], v[-1], tilt[-1], w[-1]], 0, atol=0.005)

    def test_pct_without_the_energy_level_does_not_swing_up(self):
        states = cp.simulate([0, 0, np.pi, 0], cp.pct_hierarchy(), 10.0)
        self.assertLess(np.cos(states[:, 2]).max(), 0)  # never above the pivot


class DryFrictionTest(unittest.TestCase):
    NOISE = np.radians(0.02), 0.0002

    def test_default_friction_only_leaves_a_small_swing(self):
        self.assertGreater(cp.mu, 0)
        push = [(0.5, 0.1, "pendulum", 1.0)]
        for name, start, control, pushes in (
            ("LQR", 0, cp.go_to(0, 0, 0), push),
            ("PID + position", 0, cp.pid_position(), push),
            ("PCT", 0, cp.pct_hierarchy(), push),
            ("energy + PID", np.pi, cp.swing_up(cp.pid_position()), ()),
            ("PCT swing-up", np.pi, cp.pct_swing_up(), ()),
        ):
            with self.subTest(control=name):
                states = cp.simulate([0, 0, start, 0], control, 14.0, pushes)
                x, _, th, _ = states[round(9.0 / cp.DT):].T
                tilt = (th + np.pi) % (2 * np.pi) - np.pi
                self.assertLess(abs(x).max(), 0.02)
                self.assertLess(abs(tilt).max(), np.radians(0.5))

    def test_force_rejection_stops_the_cart_despite_dry_friction(self):
        for make in (lambda: cp.go_to(0, 0, 0), cp.pid_position):
            swing = []
            for control, estimate in (
                (make(), cp.kalman_estimator(*self.NOISE)),
                (cp.with_force_rejection(make()), cp.force_estimator(*self.NOISE)),
            ):
                sensed = cp.with_sensors(
                    control, estimate, *self.NOISE, np.random.default_rng(0))
                with mock.patch.object(cp, "mu", 0.1):
                    states = cp.simulate([0.1, 0, 0, 0], sensed, 12.0)
                swing.append(abs(states[len(states) // 2:, 0]).max())
            self.assertGreater(swing[0], 0.03)  # friction alone keeps it moving
            self.assertLess(swing[1], 0.01)

    def test_estimates_an_unknown_constant_force(self):
        estimates = []
        control = cp.with_force_rejection(cp.pid_position())

        def recorded(t, s):
            estimates.append(s[4])
            return control(t, s)

        sensed = cp.with_sensors(
            recorded, cp.force_estimator(*self.NOISE), *self.NOISE,
            np.random.default_rng(0))
        states = cp.simulate([0, 0, 0, 0], sensed, 8.0, [(1.0, 7.0, "cart", 2.0)])
        self.assertAlmostEqual(np.mean(estimates[-200:]), 2.0, delta=0.1)
        self.assertLess(abs(states[-1, 0]), 0.01)


class SensoryNetworkTest(unittest.TestCase):
    def network(self, weight, to_right):
        """A network in which every synapse has the same weight and target."""
        network = SensoryNetwork(np.ones(4), 10.0, 0.01, np.random.default_rng(0))
        network.weights[:] = weight
        network.to_right[:] = to_right
        return network

    def test_each_error_activates_only_the_sensor_of_its_side(self):
        np.testing.assert_allclose(
            sensor_activity([2.0, -3.0, 0.0, 1.0], [2.0, 1.0, 1.0, 0.5]),
            [1, 0, 0, 2, 0, 3, 0, 0])

    def test_learning_rule(self):
        # 25 synapses of weight 0.01 from a sensor at 0.5: neuron at 0.125, potentiation.
        network = self.network(0.01, True)
        force = network.control(0.0, np.array([0.5, 0, 0, 0]))
        self.assertAlmostEqual(force, 10 * 0.125)
        np.testing.assert_allclose(network.weights[0], 0.02)
        # A silent sensor does not change while the neuron is not too active.
        np.testing.assert_allclose(network.weights[1], 0.01)
        # Weight 0.1 and a sensor at 0.8: neuron at 2, depression of all its synapses.
        network = self.network(0.1, True)
        network.control(0.0, np.array([0.8, 0, 0, 0]))
        np.testing.assert_allclose(network.weights, 0.09)
        self.assertTrue(network.to_right.all())
        # Sensor and neuron above 1: only those synapses start again, some elsewhere.
        network = self.network(0.1, True)
        network.control(0.0, np.array([1.5, 0, 0, 0]))
        np.testing.assert_array_equal(network.weights[0], 0)
        self.assertTrue(0 < network.to_right[0].sum() < len(network.to_right[0]))
        self.assertTrue(network.to_right[1:].all())

    def test_gains_reproduce_the_network_once_it_stops_learning(self):
        rng = np.random.default_rng(0)
        network = SensoryNetwork(np.array([0.5, 0.6, 0.1, 0.7]), 80.0, 0.01, rng)
        network.weights = rng.random(network.weights.shape)
        network.learning = False
        control = trained_network(*network.gains())
        for s in rng.normal(size=(20, 4)):
            self.assertAlmostEqual(control(0.0, s), network.control(0.0, s))

    def test_saved_network_returns_the_cart_after_a_push(self):
        for push in ((0.5, 0.15, "cart", 10.0), (0.5, 0.1, "pendulum", 1.0)):
            with self.subTest(push=push[2]):
                states = cp.simulate([0, 0, 0, 0], trained_network(), 15.0, [push])
                self.assertLess(abs(states[:, 2]).max(), np.radians(20))
                np.testing.assert_array_less(abs(states[-1]), 0.02)


class LiquidNetworkTest(unittest.TestCase):
    def one_neuron(self, tau, rate, goal, angle):
        """Parameters of a network in which only the first neuron does something."""
        p = {k: np.zeros(n) for k, n in SIZES.items()}
        p["log_rate"][:] = -50.0
        p["log_tau"][0], p["log_rate"][0] = np.log(tau), np.log(rate)
        p["goal"][0], p["angle"][0], p["output"][0] = goal, angle, 1.0
        return np.concatenate(list(p.values()))

    def respond(self, parameters, angle, duration, **options):
        """State of the first neuron over time, with a constant angle."""
        control = liquid_network(*parameters, **options)
        steps = round(duration / cp.CONTROL_DT)
        return np.array([control(0.0, np.array([0, 0, angle, 0])) for _ in range(steps)]) / cp.F_MAX

    def test_input_changes_the_time_constant_only_if_liquid(self):
        tau, rate, goal = 2.0, 3.0, 0.5
        for liquid in (True, False):
            for angle in (0.0, 0.1):  # the second one is at 1 for the sensor
                with self.subTest(liquid=liquid, angle=angle):
                    f = rate / (1 + np.exp(-2.0 * angle / 0.1))
                    speed = 1 / tau + f if liquid else 1 / tau
                    h = self.respond(self.one_neuron(tau, rate, goal, 2.0), angle, 40.0,
                                     liquid=liquid)
                    self.assertAlmostEqual(h[-1], f * goal / speed, places=6)
                    # After one time constant it has covered 1 - 1/e of the way.
                    reached = np.argmax(h > (1 - np.exp(-1)) * h[-1]) * cp.CONTROL_DT
                    self.assertAlmostEqual(reached, 1 / speed, delta=0.02)

    def test_many_networks_at_once_match_one_by_one(self):
        rng = np.random.default_rng(0)
        many = rng.normal(size=(sum(SIZES.values()), 3))
        together = liquid_network(*many)
        alone = [liquid_network(*many[:, i]) for i in range(3)]
        for s in rng.normal(scale=0.1, size=(20, 4, 3)):
            np.testing.assert_allclose(
                together(0.0, s), [c(0.0, s[:, i]) for i, c in enumerate(alone)])

    def test_ignores_the_velocities(self):
        a, b_ = liquid_network(), liquid_network()
        for s in np.random.default_rng(0).normal(scale=0.1, size=(20, 4)):
            self.assertEqual(a(0.0, s), b_(0.0, s * [1, 0, 1, 0]))

    def test_saved_networks_work(self):
        for push in ((0.5, 0.15, "cart", 10.0), (0.5, 0.1, "pendulum", 1.0)):
            with self.subTest(push=push[2]):
                states = cp.simulate([0, 0, 0, 0], liquid_network(), 15.0, [push])
                self.assertLess(abs(states[:, 2]).max(), np.radians(20))
                self.assertLess(abs(states[-500:, 1]).max(), 0.05)  # the cart stops
        states = cp.simulate([0, 0, 0, 0], liquid_network(problem="II", target=1.0), 10.0)
        self.assertLess(abs(states[:, 2]).max(), np.radians(30))
        self.assertLess(abs(states[-500:, 0] - 1.0).max(), 0.1)

    def test_saved_network_follows_a_target_that_changes_while_it_balances(self):
        for move in (-1.5, -0.8, 0.8, 1.5):
            with self.subTest(move=move):
                network = liquid_network(problem="II")
                states = cp.simulate(
                    [0, 0, 0, 0],
                    lambda t, s: network(t, s - [move if t >= 2.0 else 0.0, 0, 0, 0]), 10.0)
                self.assertLess(abs(states[:, 2]).max(), np.radians(45))
                self.assertLess(abs(states[-500:, 0] - move).max(), 0.1)


if __name__ == "__main__":
    unittest.main()
