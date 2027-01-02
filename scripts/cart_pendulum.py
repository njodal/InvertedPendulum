"""Nonlinear cart-pendulum model, controllers, and fixed-step simulator.

Implements the model from docs/model.md. State: [x, x_dot, theta, theta_dot], with
theta measured from upright. A controller is a function (t, state) -> force,
called every CONTROL_DT; the force is held constant between calls.
Requires numpy.
"""

import numpy as np

# Illustrative parameters (SI units), not measurements of a real system.
M, m, l, b, g = 1.0, 0.2, 0.3, 0.1, 9.81
I = m * (2 * l) ** 2 / 12  # uniform rod of length 2l
J = I + m * l**2
mu = 0.01  # dry (Coulomb) friction coefficient between cart and track
V_DRY = 0.003  # cart speed over which dry friction changes sign smoothly [m/s]

DT = 0.002  # simulation step [s]
CONTROL_DT = 0.01  # controller sampling period [s], a multiple of DT
F_MAX = 20.0  # actuator limit [N]


def dynamics(s, F, push_cart=0.0, push_pend=0.0):
    """Nonlinear model. push_pend is a horizontal force at the center of mass.

    Dry friction is mu times the normal force on the track, which changes as the
    pendulum moves: N = (M + m) g - m l (alpha sin(theta) + w^2 cos(theta)), assumed
    positive. The term with alpha goes to the mass matrix.
    """
    _, v, th, w = s
    c, sn = np.cos(th), np.sin(th)
    dry = mu * np.tanh(v / V_DRY)
    mass = [[M + m, m * l * c - dry * m * l * sn], [m * l * c, J]]
    rhs = [
        F + push_cart + push_pend - b * v + m * l * w**2 * sn
        - dry * ((M + m) * g - m * l * w**2 * c),
        m * g * l * sn + push_pend * l * c,
    ]
    a, alpha = np.linalg.solve(mass, rhs)
    return np.array([v, a, w, alpha])


def linear_model():
    """Model linearized about upright: s_dot = A s + B [cart force, pendulum push]."""
    inv = np.linalg.inv([[M + m, m * l], [m * l, J]])
    A = np.zeros((4, 4))
    A[0, 1] = A[2, 3] = 1
    A[[1, 3], 1] = inv @ [-b, 0]
    A[[1, 3], 2] = inv @ [0, m * g * l]
    B = np.zeros((4, 2))
    B[[1, 3], 0] = inv @ [1, 0]
    B[[1, 3], 1] = inv @ [1, l]
    return A, B


def lqr_gain(Q, R):
    """Continuous-time LQR gain for the model linearized about upright."""
    A, B = linear_model()
    B = B[:, :1]
    # Solve the Riccati equation from the stable subspace of the Hamiltonian.
    H = np.block([[A, -B @ B.T / R], [-Q, -A.T]])
    vals, vecs = np.linalg.eig(H)
    stable = vecs[:, vals.real < 0]
    P = np.real(stable[4:] @ np.linalg.inv(stable[:4]))
    return (B.T @ P / R).ravel()


def pid_angle(kp=40.0, ki=100.0, kd=3.0):
    integral = 0.0

    def control(t, s):
        nonlocal integral
        integral += s[2] * CONTROL_DT
        return kp * s[2] + ki * integral + kd * s[3]

    return control


def pid_position(kp=90.0, ki=1.0, kd=13.0, kx=0.17, kv=0.19, target=0.0):
    """PID on the angle, with an outer loop that moves the cart to target.

    The outer loop asks for a small tilt toward the target instead of an upright
    pendulum. To hold that tilt, the cart must accelerate toward it.
    """
    integral = 0.0

    def control(t, s):
        nonlocal integral
        x, v, th, w = s
        angle_ref = -(kx * (x - target) + kv * v)
        error = th - angle_ref
        integral += error * CONTROL_DT
        return kp * error + ki * integral + kd * w

    return control


def pct_hierarchy(k1=0.55, k2=2.4, k3=32.0, k4=21.0, ki=1.0, leak=19.0,
                  max_lean=np.radians(18), target=0.0):
    """Four-level perceptual controller of Johnson et al. (2020), Eq. 5.

    Each level controls one perception by setting the reference of the level
    below; only the top reference, the bob position, is set from outside.
    https://doi.org/10.1007/s10846-020-01158-4

    Differences from the paper:
    - The gains are retuned: those in its Table 2 do not balance this model.
    - Level 3 perceives bob - cart, and its output moves the cart toward the
      bob. With the signs printed in Eq. 5, the cart moves away and it falls.
    - The paper does not give the leak or the saturation limit. Here the leak is
      tuned, and the limit is the offset between bob and cart at max_lean. With
      a large max_lean (26 deg or more), the cart brakes so hard after a strong
      push that the pendulum overshoots, and F_MAX is not enough to recover it.
    """
    # Bob of the equivalent point-mass pendulum, which the paper assumes.
    length = J / (m * l)
    limit = length * np.sin(max_lean) / k2
    integral = 0.0

    def control(t, s):
        nonlocal integral
        x, v, th, w = s
        offset = length * np.sin(th)  # bob - cart
        bob_position = x + offset
        bob_velocity = v + length * w * np.cos(th)

        bob_velocity_ref = k1 * (target - bob_position)  # level 1
        error = bob_velocity_ref - bob_velocity  # level 2, leaky integrator
        integral += (ki * error - leak * integral) * CONTROL_DT
        integral = np.clip(integral, -limit, limit)
        offset_ref = k2 * integral
        cart_velocity_ref = -k3 * (offset_ref - offset)  # level 3
        return k4 * (cart_velocity_ref - v)  # level 4

    return control


def pid_velocity():
    """PID on the angle, with an outer loop that stops the cart wherever it is."""
    return pid_position(kx=0.0)


def go_to(start, target, t_start):
    """Hold the cart at start until t_start, then move it to target."""
    K = lqr_gain(np.diag([100.0, 1.0, 10.0, 1.0]), 0.2)

    def control(t, s):
        ref = target if t >= t_start else start
        return -K @ (s - [ref, 0, 0, 0])

    return control


def pendulum_energy(th, w):
    """Energy of the pendulum, zero when it stands still upright."""
    return 0.5 * J * w**2 + m * g * l * (np.cos(th) - 1)


def swing_then_balance(swing, balance):
    """Use swing until the pendulum is slow and close to upright, then balance."""
    balancing = False

    def control(t, s):
        nonlocal balancing
        x, v, th, w = s
        err = (th + np.pi) % (2 * np.pi) - np.pi  # tilt from the nearest upright
        if abs(err) < 0.35 and abs(w) < 3.0:
            balancing = True
        if balancing:
            return balance(t, np.array([x, v, err, w]))
        return swing(t, s)

    return control


def swing_up(balance=None):
    """Swing up by pumping energy, then balance: with LQR unless given another."""
    if balance is None:
        K = lqr_gain(np.diag([10.0, 1.0, 10.0, 1.0]), 0.5)

        def balance(t, s):
            return -K @ s

    def pump(t, s):
        x, v, th, w = s
        if t < 0.5:
            return 0.0
        # Pump energy through the cart acceleration.
        energy = pendulum_energy(th, w)
        acc = 4.0 * np.sign(energy * w * np.cos(th)) * min(1, abs(energy) / 0.15)
        if t < 0.7:
            acc = 3.0  # kick: at rest there is no motion to amplify
        acc -= 6.0 * x + 1.5 * v
        alpha = (m * g * l * np.sin(th) - m * l * acc * np.cos(th)) / J
        return (
            (M + m) * acc + b * v
            + m * l * (alpha * np.cos(th) - w**2 * np.sin(th))
        )

    return swing_then_balance(pump, balance)


def pct_swing_up(k_energy=7.0, k_center=3.0, k4=21.0, energy_ref=0.05, balance=None):
    """Swing up with an energy level on top of a PCT hierarchy, then balance.

    The energy error scales how the offset between bob and cart sets the reference
    of the cart velocity. The cart then accelerates against the horizontal motion
    of the bob relative to it, which adds energy. The energy is measured as a
    fraction of what it takes to go from hanging to upright; its reference is
    slightly above zero, to arrive in spite of the random force. Near upright,
    balance takes over: pct_hierarchy unless given another.
    """
    length = J / (m * l)  # of the equivalent point-mass pendulum

    def swing(t, s):
        x, v, th, w = s
        if t < 0.5:
            return 0.0
        energy = pendulum_energy(th, w) / (2 * m * g * l)
        offset = length * np.sin(th)  # bob - cart
        cart_velocity_ref = -k_energy * (energy_ref - energy) * offset - k_center * x
        if t < 0.7:
            cart_velocity_ref = 3.0 * (t - 0.5)  # the same kick as in swing_up
        return k4 * (cart_velocity_ref - v)

    return swing_then_balance(swing, balance or pct_hierarchy())


def difference_estimator():
    """Estimate the velocities from the difference between measurements."""
    previous = None

    def estimate(z, F):
        nonlocal previous
        rate = np.zeros_like(z) if previous is None else (z - previous) / CONTROL_DT
        previous = z
        return np.array([z[0], rate[0], z[1], rate[1]])

    return estimate


def kalman_estimator(
    angle_noise, position_noise, cart_push=5.0, pendulum_push=0.5, force_drift=None
):
    """Steady-state Kalman filter for the model linearized about upright.

    The noises are the sensors' standard deviations [rad, m]. The pushes are the
    standard deviations [N] of the unknown forces that the filter expects: larger
    values trust the measurements more and the model less.

    With force_drift [N/sqrt(s)], the filter also estimates a persistent unknown force
    on the cart, such as friction, and returns it as a fifth element. The drift is how
    fast that force is expected to change.
    """
    A, B = linear_model()
    if force_drift is not None:
        A = np.block([[A, B[:, :1]], [np.zeros((1, 5))]])
        B = np.vstack([B, np.zeros((1, 2))])
    n = len(A)
    # Discretize with the forces held constant: exponential of [[A, B], [0, 0]].
    step = np.zeros((n + 2, n + 2))
    step[:n] = np.hstack([A, B]) * CONTROL_DT
    term = total = np.eye(n + 2)
    for k in range(1, 15):
        term = term @ step / k
        total = total + term
    Ad, Bd = total[:n, :n], total[:n, n:]
    C = np.eye(n)[[0, 2]]
    Q = Bd @ np.diag([cart_push**2, pendulum_push**2]) @ Bd.T
    if force_drift is not None:
        Q[4, 4] += force_drift**2 * CONTROL_DT
    R = np.diag([position_noise**2, angle_noise**2])
    P = np.eye(n)
    for _ in range(5000):  # iterate the Riccati equation to its steady state
        K = P @ C.T @ np.linalg.inv(C @ P @ C.T + R)
        P_next = Ad @ (np.eye(n) - K @ C) @ P @ Ad.T + Q
        P_next = (P_next + P_next.T) / 2
        converged = np.allclose(P_next, P, rtol=1e-10, atol=1e-16)
        P = P_next
        if converged:
            break
    estimated = None

    def estimate(z, F):
        nonlocal estimated
        if estimated is None:
            estimated = np.zeros((n, *np.shape(z)[1:]))
            estimated[[0, 2]] = z
        else:
            predicted = Ad @ estimated + np.multiply.outer(Bd[:, 0], F)
            estimated = predicted + K @ (z - C @ predicted)
        return estimated

    return estimate


def force_estimator(angle_noise, position_noise):
    """Kalman filter that also estimates the unknown force on the cart."""
    return kalman_estimator(
        angle_noise, position_noise, cart_push=0.5, pendulum_push=0.5, force_drift=10.0
    )


def with_force_rejection(control):
    """Cancel the unknown force that force_estimator finds, whatever its cause."""
    return lambda t, s: control(t, s[:4]) - s[4]


def with_sensors(control, estimate, angle_noise, position_noise, rng):
    """Feed control from noisy sensors instead of the true state.

    Only the cart position and the angle are measured, with Gaussian noise of the
    given standard deviations [rad, m]. estimate is a function (measurement, force
    applied since the previous one) -> state.
    """
    F = 0.0

    def sensed(t, s):
        nonlocal F
        noise = [position_noise, angle_noise] * rng.standard_normal(2)
        F = np.clip(control(t, estimate(s[[0, 2]] + noise, F)), -F_MAX, F_MAX)
        return F

    return sensed


def random_force(duration, seed, std=0.05, correlation_time=0.3):
    """Smoothly varying random force [N], one value per simulation step.

    An Ornstein-Uhlenbeck process: Gaussian with zero mean and the given standard
    deviation, and forgets its past over correlation_time [s].
    """
    noise = np.random.default_rng(seed).standard_normal(round(duration / DT))
    keep = np.exp(-DT / correlation_time)
    force = std * noise
    for k in range(1, len(force)):
        force[k] = keep * force[k - 1] + np.sqrt(1 - keep**2) * force[k]
    return force


def simulate(s0, control, duration, pushes=(), disturbance=None):
    """pushes: (start, duration, "cart" or "pendulum", force).

    disturbance: force on the pendulum at each step [N], as from random_force.
    """
    hold = round(CONTROL_DT / DT)  # simulation steps per controller sample
    if hold < 1 or not np.isclose(hold * DT, CONTROL_DT):
        raise ValueError("CONTROL_DT must be a multiple of DT")
    s, states = np.array(s0, float), []
    for k in range(round(duration / DT)):
        t = k * DT
        states.append(s)
        if k % hold == 0:
            F = np.clip(control(t, s), -F_MAX, F_MAX)
        p = {"cart": 0.0, "pendulum": 0.0 if disturbance is None else disturbance[k]}
        for start, length, where, force in pushes:
            if start <= t < start + length:
                p[where] += force
        d = (F, p["cart"], p["pendulum"])
        k1 = dynamics(s, *d)
        k2 = dynamics(s + DT / 2 * k1, *d)
        k3 = dynamics(s + DT / 2 * k2, *d)
        k4 = dynamics(s + DT * k3, *d)
        s = s + DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return np.array(states)
