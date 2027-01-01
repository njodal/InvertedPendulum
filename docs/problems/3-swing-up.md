# Problem III: Swing the pendulum up

[← Back to the README](../../README.md)

In this case the pendulum starts hanging straight down, and the cart must move to bring it upright.

![Animation: the cart swings the hanging pendulum up and then balances it](../../images/problem-3-swing-up.gif)

The animation includes a small [random force](../model.md#random-force), so the controller keeps correcting after the swing-up.

The linearized model is only valid near upright, so the controllers designed from it cannot do the whole motion. The task is split in two: one strategy swings the pendulum up, and another catches and balances it.

## Controller comparison

Only one combination has been simulated so far. These results do not include the random force:

| Swing-up | Balance | Time to stay within 0.1 rad of upright | Cart travel |
| --- | --- | --- | --- |
| [Energy](../controllers/energy-swing-up.md) | [LQR](../controllers/lqr.md) | 2.8 s, including 0.5 s at rest | −0.28 m to 0.41 m |
| [PCT](../controllers/pct.md) | | Planned | |

None of the [PID](../controllers/pid.md) variants can swing the pendulum up: they push the cart to correct a small tilt, which only works near upright. Like LQR, they would need another strategy to bring the pendulum up first. Balancing with them after the energy swing-up has not been tested.
