"""Simulate the three cart-pendulum problems and render a GIF per control policy.

A small random force keeps unbalancing the pendulum in all of them. An arrow from the
center of the cart shows the force of the controller, to scale. Uses the
simulator in cart_pendulum.py. Requires numpy, pillow, and matplotlib
(only for its bundled font). Run: python3 scripts/make_gifs.py
"""

import os
from multiprocessing import Pool
from pathlib import Path

# The matrices are tiny: one thread per process is faster. Set before numpy loads.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np
from matplotlib import font_manager
from PIL import Image, ImageDraw, ImageFont

from cart_pendulum import (
    CONTROL_DT, DT, F_MAX, go_to, l, pct_hierarchy, pct_swing_up, pid_position, pid_velocity,
    random_force, simulate, swing_up,
)
from liquid_network import liquid_network
from sensory_network import trained_network

FPS = 25
OUT = Path(__file__).resolve().parent.parent / "images"


# --- Rendering ---

W, H, SS = 640, 330, 2  # output size and supersampling factor
PX = 200  # pixels per meter
TRACK_Y, PIVOT_Y = 270, 205
INK, GRAY, BLUE, RED, GREEN = "#333333", "#888888", "#2f6fa8", "#c0392b", "#2e8b57"
ORANGE = "#e67e00"  # force of the controller
PX_FORCE = 6  # length of its arrow [pixels per newton]
FONT = font_manager.findfont("DejaVu Sans")


class Canvas:
    def __init__(self):
        self.img = Image.new("RGB", (W * SS, H * SS), "white")
        self.d = ImageDraw.Draw(self.img)

    def line(self, p, q, color, width):
        self.d.line([(v[0] * SS, v[1] * SS) for v in (p, q)], color, round(width * SS))

    def circle(self, c, r, fill, outline=None):
        box = [(c[0] - r) * SS, (c[1] - r) * SS, (c[0] + r) * SS, (c[1] + r) * SS]
        self.d.ellipse(box, fill, outline, 2 * SS)

    def text(self, p, s, color=INK, size=14, anchor="mm"):
        font = ImageFont.truetype(FONT, size * SS)
        self.d.text((p[0] * SS, p[1] * SS), s, color, font, anchor)

    def push(self, tip, direction, label):
        """Horizontal arrow ending at tip."""
        x, y = tip
        self.line((x - 55 * direction, y), (x - 10 * direction, y), RED, 4)
        head = [(x, y), (x - 14 * direction, y - 8), (x - 14 * direction, y + 8)]
        self.d.polygon([(a * SS, c * SS) for a, c in head], RED)
        self.text((x - 34 * direction, y - 18), label, RED)

    def force(self, origin, newtons):
        """Horizontal arrow from origin, with a length proportional to the force."""
        x, y = origin
        length, direction = PX_FORCE * abs(newtons), np.sign(newtons)
        head = min(12, length)  # short arrows are only a head
        tip, base = x + direction * length, x + direction * (length - head)
        self.line((x, y), (base, y), ORANGE, 5)
        points = [(tip, y), (base, y - 0.6 * head), (base, y + 0.6 * head)]
        self.d.polygon([(a * SS, c * SS) for a, c in points], ORANGE)
        self.circle(origin, 3, ORANGE)

    def done(self):
        return self.img.resize((W, H), Image.LANCZOS)


def px(x):
    return W / 2 + PX * x


def draw(state, force, t, caption, marks=(), push=None):
    c = Canvas()
    x, th = px(state[0]), state[2]
    c.line((0, TRACK_Y), (W, TRACK_Y), INK, 2)
    for tick in np.arange(-1.5, 1.6, 0.5):
        c.line((px(tick), TRACK_Y), (px(tick), TRACK_Y + 6), GRAY, 1.5)
    for pos, label, color in marks:
        c.line((px(pos), TRACK_Y - 90), (px(pos), TRACK_Y + 14), color, 2)
        c.text((px(pos), TRACK_Y + 26), label, color)
    c.d.rounded_rectangle(
        [(x - 45) * SS, (PIVOT_Y + 8) * SS, (x + 45) * SS, (TRACK_Y - 14) * SS],
        4 * SS, "#d5dee6", INK, 2 * SS,
    )
    for dx in (-26, 26):
        c.circle((x + dx, TRACK_Y - 8), 7, "white", INK)
    c.line((x, PIVOT_Y), (x, PIVOT_Y + 10), INK, 6)
    direction = np.array([np.sin(th), -np.cos(th)])
    pivot = np.array([x, PIVOT_Y])
    tip = pivot + 2 * l * PX * direction
    c.line(pivot, tip, BLUE, 8)
    c.circle(tip, 4, BLUE)
    c.circle(pivot, 5, "white", INK)
    if push:
        where, size = push
        sign = np.sign(size)
        if where == "cart":
            c.push((x - 47 * sign, PIVOT_Y + 13), sign, "push")  # above the other arrow
        else:
            com = pivot + l * PX * direction
            c.push((com[0] - 6 * sign, com[1]), sign, "push")
    c.force((x, PIVOT_Y + 32), force)
    c.text((16, 20), caption, anchor="lm", size=15)
    c.force((20, 46), 10)
    c.text((30 + 10 * PX_FORCE, 46), "force on the cart (10 N)", GRAY, anchor="lm")
    c.text((W - 16, 20), f"t = {t:.1f} s", GRAY, anchor="rm")
    return c.done()


def render(name, states, forces, caption, marks=(), pushes=(), speed=1.0):
    """caption: function of (time, state). Arrows linger so pushes are visible."""
    frames = []
    step = round(speed / FPS / DT)
    for k in range(0, len(states), step):
        t = k * DT
        push = next((p[2:] for p in pushes if p[0] <= t < p[0] + 0.5), None)
        frames.append(draw(states[k], forces[k:k + step].mean(), t, caption(t, states[k]), marks, push))
    # One shared palette avoids color flicker between frames.
    sample = Image.new("RGB", (W, 3 * H))
    for i, f in enumerate((frames[0], frames[len(frames) // 4], frames[-1])):
        sample.paste(f, (0, i * H))
    if pushes:
        sample.paste(frames[round((pushes[0][0] + 0.2) * FPS)], (0, H))
    # Reserve palette space for the small arrows and the thin line of the target.
    used = [ORANGE] + [RED] * bool(pushes) + [GREEN] * bool(marks)
    for i, color in enumerate(used):
        ImageDraw.Draw(sample).rectangle([0, 2 * H + 40 * (i + 1), W, 2 * H + 40 * (i + 2)], color)
    palette = sample.quantize(64)
    frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    path = OUT / name
    frames[0].save(
        path, save_all=True, append_images=frames[1:],
        duration=1000 // FPS, loop=0, optimize=True,
    )
    print(f"{path.name}: {len(frames)} frames, {path.stat().st_size / 1024:.0f} KiB")


SEED = 0  # of the random force
START_I = 0.2
PUSHES_I = [(1.0, 0.15, "cart", 10.0), (3.5, 0.1, "pendulum", -1.0)]
START_II, TARGET_II, MOVE_AT = 0.6, -0.6, 0.5


def lqr():
    return go_to(0, 0, 0)


# File: controller. Those of Problems I and II hold the cart at 0; reach() moves it.
BALANCE = {
    "problem-1-balance.gif": pid_velocity,
    "problem-1-pid-position.gif": pid_position,
    "problem-1-lqr.gif": lqr,
    "problem-1-pct.gif": pct_hierarchy,
    "problem-1-network.gif": trained_network,
    "problem-1-liquid.gif": liquid_network,
}
MOVE = {
    "problem-2-move.gif": lqr,
    "problem-2-pid-position.gif": pid_position,
    "problem-2-pct.gif": pct_hierarchy,
    "problem-2-network.gif": trained_network,
    "problem-2-liquid.gif": lambda: liquid_network(problem="II"),
}
SWING_UP = {
    "problem-3-swing-up.gif": swing_up,
    "problem-3-pid-velocity.gif": lambda: swing_up(pid_velocity()),
    "problem-3-pid-position.gif": lambda: swing_up(pid_position()),
    "problem-3-pct.gif": pct_swing_up,
    "problem-3-network.gif": lambda: swing_up(trained_network()),
    "problem-3-liquid.gif": lambda: swing_up(liquid_network(problem="II")),
}


def reach(control, position):
    """Make a controller that holds the cart at 0 hold it at position(t) instead."""
    return lambda t, s: control(t, s - [position(t), 0, 0, 0])


def record(s0, control, duration, *args, **options):
    """simulate, but it also returns the force of the controller at each step [N]."""
    forces = []

    def recorded(t, s):
        forces.append(np.clip(control(t, s), -F_MAX, F_MAX))
        return forces[-1]

    states = simulate(s0, recorded, duration, *args, **options)
    return states, np.repeat(forces, round(CONTROL_DT / DT))[:len(states)]


def balance(name):
    control = reach(BALANCE[name](), lambda t: START_I)
    states, forces = record([START_I, 0, 0, 0], control, 9.0, PUSHES_I, random_force(9.0, SEED))
    x, tilt = states[:, 0], np.degrees(abs(states[:, 2]))
    print(f"{name}: max tilt {tilt.max():.1f} deg, cart {x.min():.2f} to {x.max():.2f} m, "
          f"ends at {x[-1]:.2f} m")
    assert tilt.max() < 20 and abs(x).max() < 1.3

    def caption(t, s):
        if 1.0 <= t < 2.0:
            return "The cart is pushed"
        return "The pendulum is pushed" if 3.5 <= t < 4.5 else "Balancing"

    render(name, states, forces, caption, pushes=PUSHES_I)


def move(name):
    control = reach(MOVE[name](), lambda t: TARGET_II if t >= MOVE_AT else START_II)
    states, forces = record([START_II, 0, 0, 0], control, 6.0, disturbance=random_force(6.0, SEED))
    t, x = np.arange(len(states)) * DT, states[:, 0]
    left = t[(t > MOVE_AT + 0.1) & (x < START_II)][0]  # passes the start again
    arrived = t[x < TARGET_II + 0.03][0]
    print(f"{name}: arrives after {arrived - MOVE_AT:.2f} s, cart {x.min():.2f} to "
          f"{x.max():.2f} m, ends at {x[-1]:.2f} m, "
          f"max tilt {np.degrees(abs(states[:, 2]).max()):.1f} deg")
    assert x.max() > START_II + 0.01 and abs(x[-1] - TARGET_II) < 0.25

    def caption(t, s):
        if t < MOVE_AT:
            return "Balancing at the start (half speed)"
        if t < left:
            return "First, the cart moves right (half speed)"
        if t < arrived:
            return "Then it moves left to the target (half speed)"
        return "Balancing at the target (half speed)"

    marks = [(START_II, "start", GRAY), (TARGET_II, "target", GREEN)]
    render(name, states, forces, caption, marks, speed=0.5)


def swing(name):
    states, forces = record([0, 0, np.pi, 0], SWING_UP[name](), 9.0,
                      disturbance=random_force(9.0, SEED))
    x, tilt = states[:, 0], abs((states[:, 2] + np.pi) % (2 * np.pi) - np.pi)
    first = np.nonzero(tilt < 0.1)[0][0]
    print(f"{name}: upright after {first * DT:.2f} s, cart {x.min():.2f} to {x.max():.2f} m, "
          f"max tilt from then on {np.degrees(tilt[first:].max()):.1f} deg")
    assert tilt[first:].max() < 0.5 and abs(x).max() < 1.3
    render(name, states, forces, lambda t, s: "Swinging up" if t < first * DT else "Balancing")


def make(job):
    job[0](job[1])


def main():
    jobs = [(f, name) for f, names in ((balance, BALANCE), (move, MOVE), (swing, SWING_UP))
            for name in names]
    with Pool(max(1, (os.cpu_count() or 2) - 2)) as pool:
        pool.map(make, jobs, chunksize=1)


if __name__ == "__main__":
    main()
