"""Evaluate dirtlathe conditions against a live site context.

All quantities are compared in SI units. A `Context` supplies the measured
world: residual grids per zone, probe ages, proximity, weather and task state.
"""
from __future__ import annotations

import math

import numpy as np

from . import ast as A


def percentile(a: np.ndarray, q: float) -> float:
    """The `q`th percentile of a 1-D array of finite numbers, exactly as `np.percentile(a, q)` gives it (numpy's
    default "linear" method, its interpolation step included), at a fraction of the cost.

    The controller asks for these every planning step, for every zone, so numpy's general machinery (any axis, any
    method, NaN checks) costs more than the arithmetic. Here: the two values either side of the percentile's
    position are found with one partial sort (`np.partition`, linear time), and the answer lies between them.
    """
    n = a.size
    h = (n - 1) * (q / 100.0)                 # the percentile's position among the sorted values
    lo = int(h)
    if lo >= n - 1:                           # the top (q = 100, or a single value)
        return float(a.max())
    p = np.partition(a, (lo, lo + 1))         # p[lo] and p[lo + 1] are now the values a full sort would put there
    x0, x1 = float(p[lo]), float(p[lo + 1])
    t, d = h - lo, x1 - x0
    # numpy interpolates from the nearer end, which keeps the last bit of the result the same; so must we.
    return x1 - d * (1 - t) if t >= 0.5 else x0 + d * t


class Stat:
    """Residual statistics for one zone, built from signed residuals in metres.

    residual(Z) on its own means residual(Z).p95.
      .p95  95th percentile of |residual|
      .high 95th percentile of residual (how far above grade the high spots are)
      .low  5th percentile of residual (how far below grade the low spots are)
      .max / .min / .mean  signed extremes and mean
    """

    def __init__(self, r: np.ndarray):
        """`r` is the residual of every cell in the zone: measured height minus design height, in metres. Cells with no
        measurement (NaN) are left out; a zone with none at all counts as on grade.
        """
        r = r[np.isfinite(r)]
        self.r = r if r.size else np.zeros(1)

    def get(self, attr: str = "p95") -> float:
        """One statistic by name (see the class description), in metres."""
        r = self.r
        if attr == "p95":
            return percentile(np.abs(r), 95)
        if attr == "high":
            return percentile(r, 95)
        if attr == "low":
            return percentile(r, 5)
        if attr in ("max", "min", "mean"):
            return float(getattr(r, attr)())
        raise KeyError(attr)


class Context:
    """Interface the evaluator calls. Override in a simulator or a live runtime."""

    # Every answer is in SI units.
    def residual(self, zone: str) -> np.ndarray:
        """Measured minus design height of every cell in the zone, metres (+ is high)."""
        raise NotImplementedError

    def tolerance(self, zone: str) -> float:
        """The zone's ± finish tolerance, metres."""
        raise NotImplementedError

    def volume_remaining(self, zone: str) -> float:
        """Material still to move to bring the zone to design, cubic metres."""
        raise NotImplementedError

    def compaction(self, zone: str) -> float:
        """How compacted the zone's fill is, 0-1 (1 = fully compacted)."""
        raise NotImplementedError

    def age(self, probe: str) -> float:
        """Seconds since that probe's last survey."""
        raise NotImplementedError

    def proximity(self, a: str, b: str) -> float:
        """Smallest distance between any `a` and any `b` (people, machines), metres."""
        raise NotImplementedError

    def weather(self, kind: str) -> float:
        """The weather reading named, in SI units (rain is a rate, metres per second)."""
        raise NotImplementedError

    def progress(self, task: str) -> float:
        """Share of the task's work done, 0-1."""
        raise NotImplementedError

    def done(self, task: str) -> bool:
        """Whether the task's `until` condition has held."""
        raise NotImplementedError

    def deviation(self) -> float:
        """How far the measured ground is from what the plan predicted, metres."""
        raise NotImplementedError

    def elapsed(self) -> float:
        """Seconds since the job started."""
        raise NotImplementedError

    def reached(self, task: str) -> bool:
        """Whether an implied strip or pipe task's own cells are at its target height (see stages.py)."""
        raise NotImplementedError


def in_tolerance(ctx: Context, zone: str) -> bool:
    """A zone is in tolerance when 95% of its cells are within its ± tolerance."""
    return Stat(ctx.residual(zone)).get("p95") <= ctx.tolerance(zone) + 1e-12


def evaluate(node, ctx: Context, unknown: bool = False):
    """The value of a condition or expression right now.

    Numbers and quantities evaluate to floats in SI units; function calls ask the `Context`; comparisons and `and` /
    `or` / `not` give booleans. A `residual(zone)` that is compared directly stands for its `.p95`.

    A condition that cannot be told gives `unknown`. That is one with a comparison against not-a-number (0 / 0, an
    infinity less an infinity, a reading that is not a number) whose answer the rest of the condition does not
    settle: `not` of it cannot be told either, `x and false` is false and `x or true` is true whatever x is. The
    caller says which way it must fall: a rule that stops or holds work takes it as holding (`unknown=True`),
    because a rule that cannot be worked out protects nobody by keeping quiet; a task's `until` takes it as not
    yet met (the default). Before this, such a comparison was simply false, and `not` made it true.
    """
    v = _value(node, ctx)
    return unknown if v is None else v


def _value(node, ctx: Context):
    """As `evaluate`, with None for a condition that cannot be told."""
    if isinstance(node, A.Num):
        return node.value
    if isinstance(node, A.Qty):
        return node.q.si
    if isinstance(node, A.Call):
        f, args = node.fn, node.args
        # Function arguments are names (of zones, probes, tasks), already validated by the checker.
        name = lambda i: args[i].name  # noqa: E731
        if f == "residual":
            # Not a number yet: a Stat, so that `.high`, `.low`, `.max` ... can pick which number. Only the one asked
            # for is computed (see `Stat.get`); compared directly, it is the .p95 (see `scalar`).
            return Stat(ctx.residual(name(0)))
        if f == "in_tolerance":
            return in_tolerance(ctx, name(0))
        if f == "volume_remaining":
            return ctx.volume_remaining(name(0))
        if f == "compaction":
            return ctx.compaction(name(0))
        if f == "age":
            return ctx.age(name(0))
        if f == "proximity":
            return ctx.proximity(name(0), name(1))
        if f == "weather":
            return ctx.weather(name(0))
        if f == "progress":
            return ctx.progress(name(0))
        if f == "done":
            return ctx.done(name(0))
        if f == "deviation":
            return ctx.deviation()
        if f == "elapsed":
            return ctx.elapsed()
        if f == "reached":                      # only in tasks dirtlathe adds (stages.py): not in the language
            return ctx.reached(name(0))
        raise ValueError(f"unknown function {f}")
    if isinstance(node, A.Attr):
        return _value(node.obj, ctx).get(node.name)
    if isinstance(node, A.Not):
        v = truth(_value(node.expr, ctx))
        return None if v is None else not v
    if isinstance(node, A.BinOp):
        # `and`/`or` stop early: in `done(a) and residual(Z) < x`, the residual of a big zone is not computed at all
        # while `a` is not done. Conditions are evaluated every planning step, so this matters. A side that cannot
        # be told does not stop it: the other side may still settle the answer.
        if node.op in ("and", "or"):
            settles = node.op == "or"           # the value of one side that settles the whole
            left = truth(_value(node.left, ctx))
            if left is settles:
                return settles
            right = truth(_value(node.right, ctx))
            if right is settles:
                return settles
            return None if left is None or right is None else not settles
        a = scalar(_value(node.left, ctx))
        b = scalar(_value(node.right, ctx))
        if node.op in ("+", "-", "*", "/"):
            return {"+": lambda: a + b, "-": lambda: a - b, "*": lambda: a * b, "/": lambda: divide(a, b)}[node.op]()
        if a is None or b is None or a != a or b != b:
            return None                         # not-a-number is neither less, nor more, nor equal: it cannot be told;
            #                                     nor can `(0 / 0 > 1) == done(a)`, where one side is such a condition
        if a == b and node.op in ("==", "!="):
            return node.op == "=="              # also for two equal infinities, whose difference is not a number
        # unit conversion leaves rounding noise (95 % -> 0.9500000000000001); compare with a tiny epsilon. An infinity
        # (a division by zero) has none: an epsilon in proportion to it made `inf <= 50` true and `inf > 50` false.
        eps = 0.0 if math.isinf(a) or math.isinf(b) else 1e-9 * max(1.0, abs(a), abs(b))
        # All six are asked of the one difference. They used to be `a < b - eps`, `a >= b - eps` and so on, each with
        # a sum of its own, and a sum is rounded: with a = 7.7e-136 and b = -1e-9, `a <= b` was false and `b >= a` true,
        # which say the same thing. The difference of b and a is exactly minus that of a and b, so now they cannot part.
        d = 0.0 if a == b else a - b            # two equal infinities: their difference is no number
        return {
            "<": lambda: d < -eps, "<=": lambda: d <= eps, ">": lambda: d > eps,
            ">=": lambda: d >= -eps, "==": lambda: abs(d) <= eps, "!=": lambda: abs(d) > eps,
        }[node.op]()
    raise ValueError(f"cannot evaluate {node!r}")


def divide(a: float, b: float) -> float:
    """`a / b`, with a zero divisor answered as measurements are everywhere else: an infinity of the right sign,
    and not-a-number for 0 / 0. A reading of zero is an ordinary moment (`elapsed()` when the job starts, the
    volume left in a finished zone), and Python's ZeroDivisionError there ended the controller. A comparison with
    an infinity is true or false as it should be; one with not-a-number cannot be told (see `evaluate`).
    """
    if b != 0:
        return a / b
    if a == 0 or a != a:
        return math.nan
    return math.copysign(math.inf, a) * math.copysign(1.0, b)


def scalar(v):
    """A plain number from a value: a zone's residual statistics stand for their 95th percentile."""
    return v.get("p95") if isinstance(v, Stat) else v


def truth(v) -> bool | None:
    """A value as a yes or no; None for one that cannot be told (None itself, or not-a-number)."""
    return None if v is None or v != v else bool(v)
