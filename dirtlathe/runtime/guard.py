"""What a bridge checks for itself before a real machine moves, and while it moves.

The controller plans, the vehicle drives, and this trusts neither. It sits in the bridge (`bridge.run_bridge`), next
to the machine, and answers three questions from the order and from the positions the vehicle reports:

* **May this order be driven at all?** Its numbers must be numbers, its speed positive, it must not be an old one
  that sat in a queue, and every point of its path must lie in the work area and out of the exclusion zones.
* **Is the machine where it may be?** Inside the work area, outside the exclusion zones, and not suddenly somewhere
  else: a position that moves faster than the machine can is a bad position.
* **Does the machine do what it is told?** Told to go, it moves, no faster than it may, and keeps to its path. Told to
  stop, it stands still within `STOP_PROOF_S`. A drive lever held over by a stuck actuator looks exactly like this
  from outside, whatever the actuator itself reports, so this is the check that catches it.

Every answer but the last is a reason to hold the machine. One that does not stop when told (`NOT_STOPPING`) needs the
hardest stop there is, and the bridge gives it that.

Only a position that has been reported counts, at the time it was reported. The last one is looked at again up to
fifty times a second until the next comes, and that says nothing about the machine.

Nothing here keeps a history that grows: a few seconds of positions, and a few numbers.
"""
from __future__ import annotations

import math
import time
from collections import deque
from itertools import pairwise
from typing import Any

import numpy as np

from .. import line, wire
from ..checker import Model
from ..geo import convex_hull, offset_polygon
from ..grid import points_in_polygon
from ..units import Quantity, length_unit_si

Point = tuple[float, float]
# The operations an order may name. One with any other is refused before it reaches the vehicle (`check_order`).
OPS = frozenset({"cut", "fill", "spread", "compact", "trench", "haul", "finish", "load", "place"})
MAX_POINTS = 5000             # the most points an order's path or window may have
ORDER_STALE_S = 5.0           # an order stamped this far from the controller's latest heartbeat is not a new one
JUMP_M = 0.75                 # a position may be off by this much from one report to the next, besides real movement
STOP_PROOF_S = 1.5            # told to stop, a machine still moving after this long is stopped the hard way
# Slower than this is standing still. Told to stop, a machine is still for half a second before it counts as
# standing, and after `STOP_PROOF_S` anything at or above this is a machine that has not stopped. There is no speed
# between "standing" and "moving": a second, higher threshold once left a band (0.10 to 0.15 m/s) in which a machine
# creeping on a lever that had not come back to neutral was judged neither, for ever.
STILL_M_S = 0.10
CREEP_M = 0.5                 # a held machine that has drifted this far is not being held
# A machine on tracks with one lever stuck does not drive off: it turns on the spot, about the track that stands. An
# antenna over that track then moves slower than `STILL_M_S` and never leaves a circle smaller than `CREEP_M`, so by
# its position alone such a machine stood, for ever, with its engine running. So the heading is looked at too: told to
# stand, a machine that turns the same way through each third of `TURN_S`, at `TURN_RAD_S` or more over the whole of
# it, and still does so `TURN_AGAIN_S` later, has not stopped. Asked twice, of reports that do not overlap, because
# an autopilot's heading can step once (it is set anew when a receiver's heading arrives) and a machine can swing on as
# it brakes out of a turn: both are over before the second look. A turn slower than 5 degrees a second is not found
# out by this.
TURN_RAD_S, TURN_S, TURN_AGAIN_S = math.radians(5.0), 1.2, 1.2
# The speed above is measured over 0.6 s, so for that long it still shows the braking of a machine that has already come
# to rest. Before the engine is cut the machine must also have moved in the last 0.2 s. Half of `STILL_M_S` is asked
# there: one late position report (they come every 0.1 s) must not hide a machine that never stopped.
NOW_S, NOW_M_S = 0.2, STILL_M_S / 2
# From one position report to the next no machine goes farther than this and half as much again as its `max_speed`
# gives: it is the position that has leapt, and not the machine.
LEAP_M = 0.25
# But a position leaps once; a machine goes on. Told to stand, one that moves on the same way with every report, at
# `ASTRAY_M_S` or more, over at least `RUN_STEPS` steps from one report to the next (one report more than that) and
# `RUN_S`, drives, however far it goes from one report to the next. (A runaway may be much faster than the program's
# `max_speed`: every report of it then looks like a leap.) Reports older than `RUN_LONGEST_S` are not looked at.
RUN_STEPS, RUN_S, RUN_LONGEST_S = 3, 0.5, 4.0
# A fix that comes back takes a moment to bring the position with it. Only this long after the position is good again is
# a standing machine held against the place where it stood.
SETTLE_S = 0.5
# An autopilot is asked for ten positions a second. With fewer than this many a second, over `SELDOM_S`, the machine is
# held: the checks here need them to find out in time that it does not stop.
SELDOM_HZ, SELDOM_S = 3.0, 3.0
# On a fix too poor to judge a standing machine by a hand's width: one that goes on moving at `ASTRAY_M_S` or more,
# without a pause, for `STOP_PROOF_S` and `ASTRAY_M` is not standing. (A poor position wanders and leaps, but not so far
# and so steadily: a judgement, not measured on a receiver.)
ASTRAY_M_S, ASTRAY_M = 0.3, 2.0
# Whether a machine stands is also asked of the reports themselves, whichever way they go: it stirs while its two latest
# positions lie farther than `STIR_M` from where it was within the last `STIR_S`. More than a hand's width and all the
# noise of a good position, so that a nudge is not taken for driving; and two reports, so that one bad one is not.
# Once it stirs it does so for as long as the newest position lies farther than half of `STIR_M` from two of the
# others. It is judged on `STIR_REPORTS` positions or more.
STIR_S, STIR_M, STIR_REPORTS = 1.2, 0.15, 5
NOT_MOVING_S, NOT_MOVING_M = 20.0, 0.3  # told to go, it must cover the distance within the time
OFF_PATH_M = 4.0              # farthest from its path (ArduPilot turns up to 2 m early at a corner)
FAST, FAST_M_S, FAST_S = 1.3, 0.3, 1.0    # faster than 1.3 times its max_speed and 0.3 m/s, for a second: too fast
NOT_STOPPING = "vehicleNotStopping"              # told to stop and still moving: the bridge gives its hardest stop
EMERGENCY_STOPPED = "vehicleEmergencyStopped"    # after its hardest stop, until its bridge is started again


def site_limits(model: Model, margin_m: float) -> tuple[list[Point] | None, list[list[Point]]]:
    """Where machines may be, in site coordinates: (the work area, the exclusion zones).

    The work area is the convex hull of the site boundary, every zone and every stockpile, grown by `margin_m` metres
    for turning room; None for a program that names no areas. Each exclusion zone is grown by its buffer.
    """
    unit = model.site.get("units", "ft")
    areas = [(model.site.get("boundary") or {}).get("polygon")]
    areas += [(z.get("area") or {}).get("polygon") for z in [*model.zones.values(), *model.stockpiles.values()]]
    corners = [p for poly in areas if poly for p in poly]
    inside = offset_polygon(convex_hull(corners), margin_m / length_unit_si(unit)) if len(corners) >= 3 else None
    out = []
    for z in model.zones.values():
        if z.get("role") == "exclusion" and "polygon" in (z.get("area") or {}):
            buffer = z["buffer"].to(unit) if z.get("buffer") is not None else 0.0
            out.append(offset_polygon(z["area"]["polygon"], buffer))
    return inside, out


def _within(poly: list[Point], pts: list[Point]) -> np.ndarray:
    """Which of the points lie inside the polygon."""
    a = np.asarray(pts, float).reshape(-1, 2)
    return points_in_polygon(poly, a[:, 0], a[:, 1])


def _points(value: Any, what: str) -> None:
    """Raise ValueError unless `value` is a list of [x, y] pairs of finite numbers, and not absurdly long."""
    if not isinstance(value, (list, tuple)) or len(value) > MAX_POINTS:
        raise ValueError(f"its {what} is not a list of at most {MAX_POINTS} points")
    for p in value:
        if not isinstance(p, (list, tuple)) or len(p) != 2 or not all(_number(v) for v in p):
            raise ValueError(f"its {what} has a point that is not two finite numbers")


def _number(v: Any) -> bool:
    """A finite number (and not true or false, which Python counts as numbers)."""
    try:
        return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
    except OverflowError:                                  # a whole number of over 308 digits
        return False


class Guard:
    """The checks for one machine. `look` is called every cycle; the rest when an order arrives."""

    def __init__(self, model: Model, name: str, margin_m: float = 10.0, strict: bool = False):
        """`margin_m`: turning room around the work area. `strict`: the vehicle reports its position many times a
        second, so its movement can be judged (an ArduPilot does; a VDA 5050 robot may report every 30 s)."""
        self.u = length_unit_si(model.site.get("units", "ft"))
        self.max_speed = float((model.machines[name].get("max_speed") or Quantity(3, "mph")).si)
        self.inside, self.out = site_limits(model, margin_m)
        self.strict = strict
        self.path: list[Point] = []          # the path being driven, if the machine is expected to keep to it
        self.forget()

    def forget(self) -> None:
        """Start afresh: no position seen yet, nothing asked of the machine."""
        self.last: tuple[float, float, float] | None = None       # when, x, y of the last new position
        self.reported: float | None = None   # when the last position was reported
        self.track: deque[tuple[float, float, float]] = deque(maxlen=256)    # the last moments' reports: when, x, y
        self.raw: deque[tuple[float, float, float]] = deque(maxlen=256)      # the same, longer, and no leap taken out
        self.near: deque[tuple[float, float, float]] = deque(maxlen=64)      # as `track`, over `STIR_S`, good ones only
        self.stirs = False                   # its latest good positions show it moving, though nothing was asked of it
        self.heard: deque[float] = deque(maxlen=round(SELDOM_HZ * SELDOM_S))     # when the latest reports came
        self.leapt = -math.inf               # when its position last leapt while it was to stand still
        self.going = False
        self.turn: deque[tuple[float, float]] = deque(maxlen=256)   # when, heading (unwrapped) since it was to stand
        self.turn_since: float | None = None                         # since when it has been told to stand
        self.turn_seen: float | None = None                          # since when it has been seen to turn
        self.turning = False                                         # what its latest judged reports showed
        self.fast_since: float | None = None # since when it has been driving too fast
        self.moved: tuple[float, float, float] | None = None      # where it was when it was last seen to progress
        self.stop_at: float | None = None    # when it was told to stop, until it is seen to stand still
        self.blind_at: float | None = None   # since when its position has not been a measurement
        self.anchor: Point | None = None     # where it came to rest
        self.crept: Point = (0.0, 0.0)       # how far it was from there when its position was last good
        self.sure_at: float | None = None    # since when its position has been good and known
        self.unsettled = False               # it has not been, since `crept` was last brought up to date
        self.astray: tuple[float, float, float] | None = None     # when, x, y: moving since then, on a poor fix

    @property
    def standing(self) -> bool:
        """Whether nothing is owed: the machine was not told to drive, and if it was told to stop it has since been
        seen to stand still. False while it drives, after a stop until it is seen standing, while its positions
        show it moving again by itself, and while its heading shows it turning: a machine that is not heard from any
        more keeps its engine only if this is true, so it must not be true of one that was last seen under way."""
        return not self.going and self.stop_at is None and not self.stirs and not self.turning

    # -- an order, before it is driven --------------------------------------------------------------
    def check_order(self, order: dict, beat_stamp: float | None) -> str | None:
        """Why an order must be refused on its own terms, or None. `beat_stamp` is the time on the controller's
        latest heartbeat: an order much older than it was held up on the way, and the site has moved on."""
        try:
            if order.get("op") not in OPS:
                raise ValueError(f"unknown op {str(order.get('op'))[:40]!r}")
            for what in ("window", "path"):
                if order.get(what) is not None:
                    _points(order[what], what)
            dep = order.get("deposit") or {}
            if dep.get("window") is not None:
                _points(dep["window"], "deposit window")
            limits = order.get("limits") or {}
            speed = limits.get("maxSpeed")
            if speed is not None and not (_number(speed) and speed > 0):
                raise ValueError(f"maxSpeed {speed!r} is not a speed")
            if not _number(limits.get("passes", 1)) or not 0 < limits.get("passes", 1) <= 100:
                raise ValueError("its number of passes is out of range")
            stamp = wire.parse_ts(order["timestamp"]) if order.get("timestamp") else 0.0
            if stamp <= wire.UNSTAMPED:
                # Whether an order is too old to drive is asked below, of its time: one that states none was not asked.
                raise ValueError("it does not say when it was given")
        except (ValueError, TypeError, AttributeError) as e:
            return f"orderInvalid: {e}"
        # Before the first heartbeat there is only this computer's own clock to go by, which may be off a little more.
        now, late = (beat_stamp, ORDER_STALE_S) if beat_stamp is not None else (time.time(), 2 * ORDER_STALE_S)
        if now - stamp > late:
            return f"orderStale: sent {now - stamp:.0f} s ago"
        if stamp - now > late:
            # From before the controller's clock was set back, perhaps hours ago: how old it is cannot be known.
            return f"orderStale: its time is {stamp - now:.0f} s ahead of the controller's"
        return None

    def speed(self, order: dict) -> float:
        """The speed limit to give the vehicle, m/s: the order's, and never above the machine's own `max_speed`."""
        return min(float((order.get("limits") or {}).get("maxSpeed") or self.max_speed), self.max_speed)

    def check_path(self, path: list[Point], plans_around: bool) -> str | None:
        """Why a path (the machine's position, then the points to drive to) must not be driven, or None.

        `plans_around`: the vehicle has the site's fences and finds its own way round an exclusion zone, so the
        straight line between two points may cross one; the points themselves never may."""
        self.path = []
        if not np.isfinite(np.asarray(path, float)).all():
            return "orderInvalid: its path has a point that is not two finite numbers"
        if self.inside is not None and len(path) > 1 and not _within(self.inside, path[1:]).all():
            return "orderOutsideWorkArea"
        if any(_within(z, path[1:]).any() for z in self.out if len(path) > 1):
            return "orderInExclusionZone"
        if self._crosses(path):
            if not plans_around:
                return "orderCrossesExclusionZone"
        elif len({(round(x, 6), round(y, 6)) for x, y in path}) > 1:
            self.path = list(path)                   # nothing in the way: the machine is expected to keep to it
        return None

    def _crosses(self, path: list[Point]) -> bool:
        """Whether a straight piece of the path runs through an exclusion zone (looked at every quarter metre)."""
        for (x0, y0), (x1, y1) in pairwise(path) if self.out else ():
            n = min(math.ceil(math.hypot(x1 - x0, y1 - y0) * self.u / 0.25) + 1, 100_000)
            f = np.linspace(0.0, 1.0, n)
            x, y = x0 + (x1 - x0) * f, y0 + (y1 - y0) * f
            if any(points_in_polygon(z, x, y).any() for z in self.out):
                return True
        return False

    # -- the machine, every cycle -------------------------------------------------------------------
    def look(self, pose: tuple[float, float, float] | None, go: bool, hands_off: bool = False, powered: bool = True,
             trusted: bool = True, known: bool = True, now: float | None = None, at: float | None = None) -> str | None:
        """What is wrong with where the machine is or how it moves, or None.

        `go`: the machine has been told to drive (False: to stand still). `hands_off`: a person is driving it, so
        nothing is expected of it. `powered`: it can still drive (armed, or its engine may be running); one that cannot
        may be pushed or towed. `trusted`: its position is good (a held machine's drift is judged only then; on a poor
        one, only movement that no poor position makes). `known`: its position is a
        measurement at all. Without a receiver the autopilot goes on guessing, and its guess drifts away from a
        machine that stands still: nothing can be said about movement then. `at`: when this position was reported
        (monotonic); without it, now.
        """
        now = time.monotonic() if now is None else now
        if pose is None or hands_off:
            self.forget()
            return None
        x, y = float(pose[0]), float(pose[1])
        if not (math.isfinite(x) and math.isfinite(y)):
            return "vehiclePositionInvalid"
        jumped = False
        at = now if at is None else at
        gap = 0.0 if self.reported is None else max(at - self.reported, 0.0)      # since the report before this one
        fresh = self.reported is None or at > self.reported       # a new report, not the last one looked at again
        self.reported = at if fresh else self.reported
        leap: Point | None = None            # how far the position leapt, if it went farther than a machine can
        if self.last is None:
            self.last = (now, x, y)
        elif (x, y) != self.last[1:]:
            # A vehicle that reports many times a second has had at most a second to move, however long it stood.
            dt = min(now - self.last[0], 1.0 if self.strict else 30.0)
            far = math.hypot(x - self.last[1], y - self.last[2]) * self.u
            jumped = far > JUMP_M + max(2 * self.max_speed, 3.0) * dt
            if far > LEAP_M + 1.5 * self.max_speed * gap:
                leap = (x - self.last[1], y - self.last[2])
            self.last = (now, x, y)
        # The checks that keep a count of their own run every time and not only until one of them answers, with one
        # exception: a machine that does not stop is told of at once, and how often its position comes is not counted
        # in that cycle. Of the others the worst answer is the one given.
        moving = self._motion(now, at, fresh, x, y, go, powered, trusted, known, leap) if self.strict else None
        if moving == NOT_STOPPING:
            return moving
        if self.strict and self._turns(now, at, fresh, pose, go, powered, known):
            return NOT_STOPPING
        if self.strict and self._seldom(now, at, fresh):
            return "vehiclePositionSeldom"
        if jumped:
            return "vehiclePositionJump"
        if self.inside is not None and not _within(self.inside, [(x, y)])[0]:
            return "vehicleOutsideWorkArea"
        if any(_within(z, [(x, y)])[0] for z in self.out):
            return "vehicleInExclusionZone"
        return moving

    def _turns(self, now: float, at: float, fresh: bool, pose: tuple, go: bool, powered: bool, known: bool) -> bool:
        """Whether a machine that was told to stand turns on the spot (see `TURN_RAD_S`). Its heading is followed
        from the moment it is to stand; it has `STOP_PROOF_S` to come to rest, as it has for its position.

        `turning` is what the latest reports that could be judged showed, whenever that was: `standing` goes by it, so
        that a machine last seen turning is not taken to stand when it is heard from no more."""
        h = float(pose[2]) if len(pose) > 2 and pose[2] is not None else math.nan
        if go or not powered:
            self.turn.clear()
            self.turn_since = self.turn_seen = None
            self.turning = False
            return False
        if self.turn_since is None:
            self.turn_since = now
        if not known or not fresh or not math.isfinite(h):
            # Nothing new to judge it by: the same report looked at again, or none that is a measurement. What was
            # last seen stands, a turn too, and the time it has had to stop is not given again (a position that drops
            # out every second or two would otherwise hide a turn for ever, as it once hid a machine that drove on).
            return False
        if self.turn and at - self.turn[-1][0] > TURN_S:
            # Longer without a report than the time looked at: the first sight of a turn confirms nothing now.
            self.turn.clear()
            self.turn_seen = None
        # Unwrapped: 359 degrees and then 1 is a turn of 2, not of 358 the other way.
        was = self.turn[-1][1] if self.turn else h
        self.turn.append((at, was + (h - was + math.pi) % (2 * math.pi) - math.pi))
        while at - self.turn[0][0] > TURN_S:
            self.turn.popleft()
        # The mean heading in each third of the time looked at: one report off by a degree makes no turn. Each mean
        # is held against the mean time of its own reports, not against the third's nominal place: with few reports
        # the means lie closer together than two thirds of the time looked at, and a turn of just 5 degrees a second
        # at 3.3 reports a second then fell short of what was asked, for ever.
        thirds: tuple[list[tuple[float, float]], ...] = ([], [], [])
        for t, a in self.turn:
            thirds[min(int((TURN_S - (at - t)) / (TURN_S / 3)), 2)].append((t, a))
        if at - self.turn[0][0] < TURN_S * 0.75 or not all(thirds):
            return False                     # too few reports to tell yet: what was last seen stands
        (t0, a0), (t1, a1), (t2, a2) = ((sum(t for t, _ in v) / len(v), sum(a for _, a in v) / len(v)) for v in thirds)
        self.turning = (a1 - a0) * (a2 - a1) > 0 \
            and abs(a1 - a0) >= TURN_RAD_S * (t1 - t0) / 2 and abs(a2 - a1) >= TURN_RAD_S * (t2 - t1) / 2 \
            and abs(a2 - a0) >= TURN_RAD_S * (t2 - t0) - 1e-9
        if not self.turning or now - self.turn_since <= STOP_PROOF_S:
            self.turn_seen = None            # it stands, or still has its time to come to rest
            return False
        # Counted by the reports' own times: a turn is confirmed by reports that still show it once none of those
        # that first showed it is looked at any more, never by the clock running on while no report comes.
        if self.turn_seen is None:
            self.turn_seen = at
        return at - self.turn_seen >= TURN_AGAIN_S

    def _seldom(self, now: float, at: float, fresh: bool) -> bool:
        """Whether positions come too seldom to judge the machine by: fewer than `SELDOM_HZ` a second, over the last
        `SELDOM_S`. (None at all for a second is the vehicle interface's to say: `vehiclePositionStale`.)"""
        if fresh:
            self.heard.append(at)
        return now - self.heard[0] > SELDOM_S              # the oldest of the nine that should have come in that time

    def _motion(self, now: float, at: float, fresh: bool, x: float, y: float, go: bool, powered: bool, trusted: bool,
                known: bool, leap: Point | None) -> str | None:
        """Whether the machine does what it was told, by the positions reported over the last half second. `fresh`: this
        one, of the moment `at`, is new. `leap`: how far the position went with it, if that is farther than the machine
        can have gone."""
        if not (trusted and known):
            self.sure_at, self.unsettled = None, True
        elif self.sure_at is None:
            self.sure_at = now
        settled = self.sure_at is not None and now - self.sure_at >= SETTLE_S - 1e-6
        if not known:
            # Nothing can be said about its movement now, and its speed is measured afresh once it is known again.
            # But the time it has to stop is not given again: see below.
            self.track.clear()
            self.raw.clear()
            self.near.clear()
            self.fast_since = self.astray = None
            if self.going and not go:
                self.going, self.stop_at = False, now
            if self.blind_at is None:
                self.blind_at = now
            return None
        if self.blind_at is not None:
            # Known again. The time without a position does not count toward `STOP_PROOF_S`, since the machine could
            # not be judged in it, but the time before it does. Starting the 1.5 s anew here, as was once done, let a
            # position that dropped out for a moment every second keep a machine that never stopped from ever being
            # found out: each dropout gave it its whole time again.
            if self.stop_at is not None:
                self.stop_at += now - max(self.blind_at, self.stop_at)
            self.blind_at = None
        if leap is not None and not go:
            # The position leapt; the machine did not. What it moved itself, before the leap and after it, still counts
            # in full: everything it is measured from is moved along with the position. One report 0.6 m off, with an
            # RTK fix, used to cut the engine of a machine that stood. (`raw` is left as it was: `_runs` looks there for
            # a machine that "leaps" with every report.)
            dx, dy = leap
            self.leapt = at
            self.track = deque(((t, a + dx, b + dy) for t, a, b in self.track), maxlen=self.track.maxlen)
            # Whether it stirs is asked afresh of the reports from here on. Moved along like the rest, the positions
            # before a leap would show a machine driving whenever a bad report was taken for a leap on its way back
            # only, as one is that came out after a longer gap.
            self.near.clear()
            if self.anchor is not None and settled:                # else `_settle` sees to it
                self.anchor = (self.anchor[0] + dx, self.anchor[1] + dy)
            if self.astray is not None:
                self.astray = (self.astray[0], self.astray[1] + dx, self.astray[2] + dy)
        if fresh or not self.track:
            # Each report once, at its own time. The last one used to be put in again at every look, with the time of
            # the look: when the reports stopped, a machine that drove on was seen to stand after half a second, and
            # its engine was left running when nothing more was heard from the vehicle at all.
            self.track.append((at, x, y))
            self.raw.append((at, x, y))
        # Over 0.6 s; longer only where the reports come so far apart that less than 0.4 s would be left.
        while at - self.track[0][0] > 0.6 and at - self.track[1][0] >= 0.4 - 1e-6:
            self.track.popleft()
        while at - self.raw[0][0] > RUN_LONGEST_S:
            self.raw.popleft()
        # For `stirs`: good positions only. A poor one wanders farther than a machine has to go to be seen driving, and
        # one that has only just become good again is still coming back from where it wandered.
        if not settled:
            self.near.clear()
        elif fresh:
            self.near.append((at, x, y))
        # Over `STIR_S`; longer only where the reports come so seldom that fewer than it takes would be left.
        while self.near and (at - self.near[0][0] > 2 * STIR_S
                             or (at - self.near[0][0] > STIR_S and len(self.near) > STIR_REPORTS)):
            self.near.popleft()
        t0, x0, y0 = self.track[0]
        speed = math.hypot(x - x0, y - y0) * self.u / (at - t0) if at - t0 >= 0.4 - 1e-6 else None
        if not go or speed is None or speed <= FAST * self.max_speed + FAST_M_S:
            self.fast_since = None
        elif self.fast_since is None:
            self.fast_since = now
        elif now - self.fast_since > FAST_S:
            return "vehicleTooFast"
        if go:
            if not self.going or self.moved is None:
                self.going, self.stop_at, self.anchor, self.moved = True, None, None, (now, x, y)
                self.astray, self.stirs = None, False
            elif math.hypot(x - self.moved[1], y - self.moved[2]) * self.u > NOT_MOVING_M:
                self.moved = (now, x, y)
            elif now - self.moved[0] > NOT_MOVING_S:
                return "vehicleNotMoving"
            if self.path and abs(float(line.project(self.path, np.array([x]), np.array([y]))[1][0])) * self.u \
                    > OFF_PATH_M:
                return "vehicleOffPath"
            return None
        if self.going:
            self.going, self.stop_at = False, now
        # Whether it moves, by the reports alone. This changes what `standing` says and nothing else: no engine is cut
        # for it here, and the proof asked after a stop is as it was. Told to stop, a machine that reversed at once went
        # through "no distance covered" and was said to stand while it drove; and one that had stood and set off by
        # itself was said to stand until it had crept half a metre. A machine that cannot drive is being moved by
        # someone. With too few good positions nothing new can be said, and what was said last stays.
        if not powered:
            self.stirs = False
        elif fresh and len(self.near) >= STIR_REPORTS:
            self.stirs = self._stirs()
        if settled and self.anchor is not None:
            self._settle(x, y, self.anchor)
        if powered and (self.stop_at is None or now - self.stop_at > STOP_PROOF_S) and fresh and self._runs(settled):
            return NOT_STOPPING
        if self.stop_at is not None:
            # Told to stop and not yet seen to stand. Every speed has exactly one answer here, so the machine
            # leaves this state one way or the other: it is seen standing (and its resting place is taken, for the
            # creep check below), or `STOP_PROOF_S` after the stop it is still at or above `STILL_M_S` and gets the
            # hardest stop. Only a speed that cannot be told yet (under 0.4 s of positions) is waited for, and one that
            # is left over from the braking of a machine now at rest: the next 0.6 s show it standing, or moving.
            if speed is None:
                pass
            elif speed < STILL_M_S:
                # Only reports from after the stop show it standing, and none across a leap: a runaway may be nothing
                # but leaps.
                if at - self.stop_at > 0.5 and t0 >= self.leapt:
                    self.stop_at, self.anchor, self.crept = None, (x, y), (0.0, 0.0)       # it stands
            elif now - self.stop_at > STOP_PROOF_S and self._moves_now(now, x, y):
                return NOT_STOPPING                                # slowly counts too: it was told to stand
        elif not powered:
            self.anchor = self.astray = None                       # taken again once it can be judged
        elif not trusted:
            # Not judged by a hand's width, but not left to drive away either: with the receiver at less than RTK fixed,
            # a machine set off by a jammed lever used to go as far as it liked with the engine running.
            if speed is None or speed < ASTRAY_M_S:
                self.astray = None
            elif self.astray is None:
                self.astray = (now, x, y)
            elif now - self.astray[0] > STOP_PROOF_S \
                    and math.hypot(x - self.astray[1], y - self.astray[2]) * self.u > ASTRAY_M:
                return NOT_STOPPING
        elif leap is not None:
            self.anchor = self.anchor or (x, y)
            return "vehiclePositionJump"                           # it stands, and is held until a person has looked
        elif not settled:
            pass                                                   # the fix has only just come back
        elif self.anchor is None:
            self.anchor = (x, y)
        elif math.hypot(x - self.anchor[0], y - self.anchor[1]) * self.u > CREEP_M:
            return NOT_STOPPING
        return None

    def _settle(self, x: float, y: float, anchor: Point) -> None:
        """Keep the place where the machine stood through a spell without a good position, so that what it had crept
        until then still counts. The place used to be forgotten: with a fix that flickered every second or two, a
        machine that crept away was never found out, however far it went.

        What the position does during the spell is not held against the machine: a poor position wanders, and a fix may
        come back a little beside where it was. So once the position has settled again the machine is taken to be as far
        from its place as it was before, or as far as it is seen to be, if that is less. (So the few centimetres that a
        good position moves about do not add up over an hour of flickering.)"""
        off = (x - anchor[0], y - anchor[1])
        if self.unsettled and math.hypot(*off) > math.hypot(*self.crept):
            self.anchor, off = (x - self.crept[0], y - self.crept[1]), self.crept
        self.unsettled, self.crept = False, off

    def _stirs(self) -> bool:
        """Whether the last good positions show the machine moving: the newest lies farther than `STIR_M` from at least
        two of the others, and the one before it from at least one. So no single report makes a machine move, wherever
        it lies and whenever it came. Once it moves, half that distance says that it still does: one that turns round
        slowly is, for a moment, nowhere far from where it has just been."""
        *older, (_, xb, yb), (_, xa, ya) = self.near
        far = STIR_M / self.u / (2 if self.stirs else 1)
        if not self.stirs and not any(math.hypot(xb - x, yb - y) > far for _, x, y in older):
            return False
        return sum(math.hypot(xa - x, ya - y) > far for _, x, y in [*older, (0.0, xb, yb)]) >= 2

    def _runs(self, settled: bool) -> bool:
        """Whether the machine has gone on the same way with each of the last reports. On a position that is not good,
        or has only just become so again, it must have done so for longer and farther, as for `ASTRAY_M_S`."""
        least_s, least_m = (RUN_S, CREEP_M) if settled else (STOP_PROOF_S, ASTRAY_M)
        t1, x1, y1 = self.raw[-1]
        steps = 0
        for (t0, x0, y0), (ta, xa, ya) in pairwise(reversed(self.raw)):         # newest first
            far = math.hypot(x0 - xa, y0 - ya) * self.u
            if far < ASTRAY_M_S * (t0 - ta):
                return False                                       # it paused: what was before does not matter
            steps += 1
            dx, dy = x1 - xa, y1 - ya
            net = math.hypot(dx, dy)
            if steps < RUN_STEPS or t1 - ta < least_s - 1e-6 or net * self.u <= least_m:
                continue
            # Every step has to go that way, each at that speed: a position thrown to and fro does not.
            last = list(self.raw)[-steps - 1:]
            return all(((xb - xc) * dx + (yb - yc) * dy) / net * self.u >= ASTRAY_M_S * (tb - tc)
                       for (tc, xc, yc), (tb, xb, yb) in pairwise(last))
        return False

    def _moves_now(self, now: float, x: float, y: float) -> bool:
        """Whether the machine has moved within the last `NOW_S`."""
        t0, x0, y0 = next((p for p in reversed(self.track) if now - p[0] >= NOW_S - 1e-6), self.track[0])
        return math.hypot(x - x0, y - y0) * self.u >= NOW_M_S * (now - t0)


class Beat:
    """Whether the controller's heartbeats arrive promptly.

    A heartbeat that was held up on the way (a radio link that stalls and then delivers everything at once) says the
    controller was alive some time ago, not now. The two clocks need not agree: what counts is how much longer this
    one took than the quickest did. The quickest is let drift by one part in a thousand, more than two clocks do.
    """

    def __init__(self) -> None:
        """No heartbeat yet."""
        self.best: tuple[float, float] | None = None       # (the least delay, when it was last brought up to date)
        self.stamp: float | None = None                    # the time on the latest heartbeat

    def prompt(self, stamp: float, now: float, late: float = 0.5) -> bool:
        """Take in a heartbeat stamped `stamp`: did it take no more than `late` seconds longer than the quickest?
        One with no time on it (a simple sender) is taken as prompt."""
        if stamp <= wire.UNSTAMPED:
            return True
        self.stamp = stamp
        delay = now - stamp
        best = delay if self.best is None else min(delay, self.best[0] + (now - self.best[1]) * 1e-3)
        self.best = (best, now)
        return delay - best <= late
