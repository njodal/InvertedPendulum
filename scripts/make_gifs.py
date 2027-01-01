"""Simulate the three cart-pendulum control problems and render one GIF each.

A small random force keeps unbalancing the pendulum in all of them. Uses the
simulator in cart_pendulum.py. Requires numpy, pillow, and matplotlib
(only for its bundled font). Run: python3 scripts/make_gifs.py
"""

from pathlib import Path

import numpy as np
from matplotlib import font_manager
from PIL import Image, ImageDraw, ImageFont

from cart_pendulum import DT, go_to, l, pid_velocity, random_force, simulate, swing_up

FPS = 25
OUT = Path(__file__).resolve().parent.parent / "images"


# --- Rendering ---

W, H, SS = 640, 330, 2  # output size and supersampling factor
PX = 200  # pixels per meter
TRACK_Y, PIVOT_Y = 270, 205
INK, GRAY, BLUE, RED, GREEN = "#333333", "#888888", "#2f6fa8", "#c0392b", "#2e8b57"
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

    def done(self):
        return self.img.resize((W, H), Image.LANCZOS)


def px(x):
    return W / 2 + PX * x


def draw(state, t, caption, marks=(), push=None):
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
        where, force = push
        sign = np.sign(force)
        if where == "cart":
            c.push((x - 47 * sign, (PIVOT_Y + TRACK_Y - 6) / 2), sign, "push")
        else:
            com = pivot + l * PX * direction
            c.push((com[0] - 6 * sign, com[1]), sign, "push")
    c.text((16, 20), caption, anchor="lm", size=15)
    c.text((W - 16, 20), f"t = {t:.1f} s", GRAY, anchor="rm")
    return c.done()


def render(name, states, caption, marks=(), pushes=(), speed=1.0):
    """caption: function of (time, state). Arrows linger so pushes are visible."""
    frames = []
    for k in range(0, len(states), round(speed / FPS / DT)):
        t = k * DT
        push = next((p[2:] for p in pushes if p[0] <= t < p[0] + 0.5), None)
        frames.append(draw(states[k], t, caption(t, states[k]), marks, push))
    # One shared palette avoids color flicker between frames.
    sample = Image.new("RGB", (W, 3 * H))
    for i, f in enumerate((frames[0], frames[len(frames) // 4], frames[-1])):
        sample.paste(f, (0, i * H))
    if pushes:
        sample.paste(frames[round((pushes[0][0] + 0.2) * FPS)], (0, H))
    if pushes:  # reserve palette space for the small red arrows
        ImageDraw.Draw(sample).rectangle([0, 2 * H + 40, W, 2 * H + 80], RED)
    palette = sample.quantize(64)
    frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    path = OUT / name
    frames[0].save(
        path, save_all=True, append_images=frames[1:],
        duration=1000 // FPS, loop=0, optimize=True,
    )
    print(f"{path.name}: {len(frames)} frames, {path.stat().st_size / 1024:.0f} KiB")


START_II, TARGET_II = 0.6, -0.6
SEED = 0  # of the random force


def main():
    pushes = [(1.0, 0.15, "cart", 10.0), (3.5, 0.1, "pendulum", -1.0)]
    s1 = simulate([0.2, 0, 0, 0], pid_velocity(), 9.0, pushes, random_force(9.0, SEED))
    print("I:   max |theta| [deg]", np.degrees(abs(s1[:, 2]).max()).round(1),
          "x range", s1[:, 0].min().round(2), s1[:, 0].max().round(2))
    assert abs(s1[:, 2]).max() < 0.35 and abs(s1[:, 0]).max() < 1.3

    s2 = simulate([START_II, 0, 0, 0], go_to(START_II, TARGET_II, 0.5), 4.5,
                  disturbance=random_force(4.5, SEED))
    t = np.arange(len(s2)) * DT
    left = t[(t > 0.6) & (s2[:, 0] < START_II)][0]  # passes the start again
    arrived = t[s2[:, 0] < TARGET_II + 0.03][0]
    print("II:  x range", s2[:, 0].min().round(3), s2[:, 0].max().round(3),
          "final", s2[-1, 0].round(3), "arrived after [s]", (arrived - 0.5).round(2),
          "max |theta| [deg]", np.degrees(abs(s2[:, 2]).max()).round(1))
    assert s2[:, 0].max() > START_II + 0.01 and abs(s2[-1, 0] - TARGET_II) < 0.15

    s3 = simulate([0, 0, np.pi, 0], swing_up(), 9.0, disturbance=random_force(9.0, SEED))
    err = abs((s3[:, 2] + np.pi) % (2 * np.pi) - np.pi)
    up = np.nonzero(err < 0.1)[0][0] * DT
    print("III: upright after [s]", round(up, 2), "x range",
          s3[:, 0].min().round(2), s3[:, 0].max().round(2),
          "max |theta| after [deg]", np.degrees(err[round(up / DT):].max()).round(1))
    assert err[round(up / DT):].max() < 0.5 and abs(s3[:, 0]).max() < 1.3

    def caption_1(t, s):
        if t < 1.0:
            return "Balancing"
        if t < 2.0:
            return "The cart is pushed"
        if t < 3.5:
            return "Balancing"
        return "The pendulum is pushed" if t < 4.5 else "Balancing"

    def caption_2(t, s):
        if t < 0.5:
            return "Balancing at the start (half speed)"
        if t < left:
            return "First, the cart moves right (half speed)"
        if t < arrived:
            return "Then it moves left to the target (half speed)"
        return "Balancing at the target (half speed)"

    def caption_3(t, s):
        return "Swinging up" if t < up else "Balancing"

    render("problem-1-balance.gif", s1, caption_1, pushes=pushes)
    render("problem-2-move.gif", s2, caption_2,
           [(START_II, "start", GRAY), (TARGET_II, "target", GREEN)], speed=0.5)
    render("problem-3-swing-up.gif", s3, caption_3)


if __name__ == "__main__":
    main()
