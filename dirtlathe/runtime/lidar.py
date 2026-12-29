"""A lidar (or a depth camera) fitted on a machine: an added stop, and a finer hand on the speed.

A machine that carries one says so in the program:

    machine dz1 { class ctl; max_speed 3 mph; lidar_stop 12 ft; lidar_slow 30 ft }

* **`lidar_stop`**: anything nearer than this, in any direction the sensor looks, stops the machine (`lidarObstacle`).
  As after every stop of a real machine, it stays stopped until a person's `resume`, also once the thing has gone.
* **`lidar_slow`** (twice `lidar_stop` unless given): from here in, the machine is slowed, the nearer the slower. This
  only ever lowers the speed an order allows, and delays no stop.
* **A lidar that is declared is relied on.** One that is missing, has failed or is not heard from (`lidarSilent`) stops
  the machine as well: a sensor that says nothing has not said "nobody there".

It is one more reason to stop, on top of all the others, and takes the place of none: the people rules, the cameras of
`dirtlathe sense`, the fences, the person with the RC kill and the button on the machine all stay as they are. It is
supervision and not a certified safety function: a lidar is blind in dust, rain and fog, below and above the plane it
looks in, behind whatever masks part of its view, and nearer than its own shortest range.

**Where the distances come from.** The sensor is wired to the autopilot, which knows several kinds (ArduPilot's
`PRX1_TYPE`), and takes a depth camera's from a companion computer (type 2, MAVLink). ArduPilot reduces what it sees to
the nearest thing in each of eight directions, 45 degrees apart, and sends those as DISTANCE_SENSOR. **When it sees
nothing at all it sends nothing**, so silence there does not mean that the sensor has failed: whether it works is in
SYS_STATUS. Both are read here.

**A distance is measured from the sensor**, not from the machine's edge or its blade.

Nothing here grows: one distance is kept for each of the eight directions.
"""
from __future__ import annotations

import math
from typing import Any

SECTORS = 8                   # directions, clockwise from straight ahead, 45 degrees apart (MAV_SENSOR_ORIENTATION 0-7)
# The autopilot says five times a second whether the lidar works, and by itself takes one that has been silent for half
# a second for failed. Not heard to be working for this long, it is not relied on: four messages may be lost.
SILENT_S = 1.0
FRESH_S = 1.0                 # a distance not repeated for this long is gone (ArduPilot stops sending a clear view)
FLOOR_M_S = 0.3               # slowed, but never below this: it goes on, or it stops. (Still told from standing.)
CLEAR_S = 1.0                 # the way has to be freer for this long before the speed goes up again
SLOW_TIMES = 2.0              # `lidar_slow` where the program gives none: this many times `lidar_stop`
REACT_S, BRAKE_M_S2 = 0.8, 1.0   # see `stopping_m`
STOPPING, SILENT, SHORT = "lidarObstacle", "lidarSilent", "lidarRangeShort"


def distances(machine: dict[str, Any]) -> tuple[float, float] | None:
    """A declared machine's (`lidar_stop`, `lidar_slow`) in metres, or None if it declares no lidar."""
    stop, slow = machine.get("lidar_stop"), machine.get("lidar_slow")
    if stop is None:
        return None
    return float(stop.si), float(slow.si) if slow is not None else SLOW_TIMES * float(stop.si)


def stopping_m(speed: float) -> float:
    """How far a machine may go, in metres, between a thing coming within `lidar_stop` and standing still, at `speed`
    m/s: `REACT_S` at full speed until the stop takes hold, then braking at `BRAKE_M_S2`. About twice the longest
    measured on ArduPilot Rover's simulator (docs/SAFETY.md); **not measured on a machine**, whose levers and hydraulics
    may take longer."""
    return speed * REACT_S + speed * speed / (2 * BRAKE_M_S2)


class Lidar:
    """What a machine's lidar shows now, and what follows from it. All times are on `time.monotonic()`."""

    def __init__(self, stop_m: float | None = None, slow_m: float | None = None):
        """`stop_m` and `slow_m`: the program's distances (see `distances`). Without them no lidar was declared: one
        that shows itself all the same is reported (`seen`), and neither stops nor slows anything."""
        self.stop_m, self.slow_m = stop_m, max(slow_m or 0.0, stop_m or 0.0)
        self.near: dict[int, tuple[float, float]] = {}   # direction: (metres, when); at most `SECTORS` of them
        self.well_at = -math.inf                         # when it was last said to be working
        self.farthest = math.inf                         # how far it can see, once it has said so
        self.seen = False                                # whether any distance has ever come
        self.cap: float | None = None                    # the speed it allows now, m/s, if that is less than asked for
        self.freer_at: float | None = None               # since when it would allow more

    @property
    def declared(self) -> bool:
        """Whether the program says that the machine has one, so that it is relied on."""
        return self.stop_m is not None

    def health(self, works: bool, now: float) -> None:
        """The autopilot says whether the lidar works. One that has failed is not trusted from this moment on."""
        self.well_at = now if works else -math.inf

    def distance(self, direction: int, metres: float, farthest: float, now: float) -> None:
        """The nearest thing in one of the eight directions. At the sensor's farthest or beyond is "nothing there" (a
        farthest of 0 says nothing: then every distance counts)."""
        if not 0 <= direction < SECTORS:
            return                                       # up, down or something else's
        self.seen = True
        self.farthest = farthest if farthest > 0 else math.inf
        if math.isfinite(metres) and metres < self.farthest:
            self.near[direction] = (max(metres, 0.0), now)
        else:
            self.near.pop(direction, None)

    def working(self, now: float) -> bool:
        """Whether it has been said to work within the last `SILENT_S`."""
        return now - self.well_at <= SILENT_S

    def nearest(self, now: float) -> tuple[float, int] | None:
        """The nearest thing it shows: (metres, degrees clockwise from straight ahead), or None."""
        fresh = [(d, k * 360 // SECTORS) for k, (d, at) in self.near.items() if now - at <= FRESH_S]
        return min(fresh, default=None)

    def fault(self, now: float) -> str | None:
        """Why the machine must stand, or None. Always None where no lidar was declared."""
        if self.stop_m is None:
            return None
        got = self.nearest(now)
        if got is not None and got[0] < self.stop_m:
            return STOPPING                              # first: it says more than a lidar that has failed since
        if self.farthest < self.stop_m:
            return SHORT                                 # it cannot see as far as it is to stop the machine for
        return None if self.working(now) else SILENT

    def allow(self, speed: float, now: float) -> float:
        """The speed to drive at, m/s, where the order allows `speed`: never more than that.

        Between `slow_m` and `stop_m` it falls in proportion to the distance left, down to `FLOOR_M_S`. Less is taken at
        once. More is given only when it has been freer for `CLEAR_S`, so that a thing seen on and off (dust, a
        post's edge) does not make the machine surge."""
        got = self.nearest(now) if self.stop_m is not None else None
        want = speed
        if got is not None and self.stop_m is not None and got[0] < self.slow_m:
            room = self.slow_m - self.stop_m
            left = max(got[0] - self.stop_m, 0.0) / room if room > 0 else 0.0
            want = min(speed, max(FLOOR_M_S, speed * left))
        had = min(self.cap, speed) if self.cap is not None else speed
        if want < had:
            self.freer_at = None
        elif want > had:
            if self.freer_at is None:
                self.freer_at = now
            if now - self.freer_at < CLEAR_S:
                want = had
            else:
                self.freer_at = None
        else:
            self.freer_at = None
        self.cap = want if want < speed else None
        return want

    def report(self, now: float) -> dict[str, Any] | None:
        """What the machine's state message says of it, or None for a machine that neither declares nor shows one."""
        if not (self.declared or self.seen):
            return None
        got = self.nearest(now)
        out: dict[str, Any] = {"declared": self.declared, "working": self.working(now),
                               "nearestM": round(got[0], 2) if got else None}
        if got:
            out["direction"] = got[1]
        if self.cap is not None:
            out["slowedTo"] = round(self.cap, 2)
        return out


# -- what the controller does with it ---------------------------------------------------------------------------------
KEEP_S = 60.0                 # a thing a lidar saw is reckoned with for this long after it was last seen
MAX_THINGS = 64               # the most kept; past that the oldest goes
SAME_M = 2.0                  # seen again within this distance of where it was, it is the same thing
MACHINE_M = 4.0               # a thing this near to where another machine says it is, is that machine
PASS_M_S = 0.45               # the speed of a pass by such a place: 1 mph


class Things:
    """What the machines' lidars have seen on the site lately, so that the orders to every machine reckon with it, also
    to one that has no lidar. This only ever slows a pass down. Places are in site units, sizes in metres."""

    def __init__(self, u: float):
        """`u` is metres per site unit."""
        self.u = u
        self.seen: list[tuple[float, float, float, float, str]] = []    # x, y, how well known (m), when, by whom

    def report(self, name: str, pose: dict[str, Any], lidar: Any, slow_m: float,
               others: list[tuple[float, float]], now: float) -> None:
        """Take in the `lidar` part of a machine's state. `others` are the places of the other machines: what is there
        is a machine, which is known already. Raises TypeError, KeyError or ValueError for what cannot be read."""
        if not isinstance(lidar, dict) or lidar.get("working") is not True or lidar.get("nearestM") is None:
            return
        d, a = float(lidar["nearestM"]), float(pose["heading"]) - math.radians(float(lidar["direction"]))
        x, y = float(pose["x"]) + d / self.u * math.cos(a), float(pose["y"]) + d / self.u * math.sin(a)
        if not (math.isfinite(x) and math.isfinite(y)) or d > slow_m:
            return
        size = 0.5 + d * math.sin(math.radians(180 / SECTORS))          # anywhere across a direction 45 degrees wide
        if any(math.hypot(x - ox, y - oy) * self.u < MACHINE_M + size for ox, oy in others):
            return
        self.seen = [s for s in self.seen
                     if now - s[3] <= KEEP_S and math.hypot(x - s[0], y - s[1]) * self.u > SAME_M]
        self.seen.append((x, y, size, now, name))
        del self.seen[:-MAX_THINGS]

    def beside(self, points: list[tuple[float, float]], reach_m: float, now: float) -> str | None:
        """Whose lidar saw something lately within `reach_m` metres of this line (or of the area it goes round), or
        None."""
        self.seen = [s for s in self.seen if now - s[3] <= KEEP_S]
        for x, y, size, _, name in self.seen:
            if _away(points, x, y) * self.u <= reach_m + size:
                return name
        return None


def _away(points: list[tuple[float, float]], x: float, y: float) -> float:
    """How far (x, y) lies from the line through `points`; 0 inside the area, if the line comes back to its start."""
    best, inside = math.inf, False
    for (ax, ay), (bx, by) in zip(points, points[1:] or points, strict=False):
        dx, dy = bx - ax, by - ay
        f = min(max(((x - ax) * dx + (y - ay) * dy) / ((dx * dx + dy * dy) or 1.0), 0.0), 1.0)
        best = min(best, math.hypot(x - ax - f * dx, y - ay - f * dy))
        if (ay > y) != (by > y) and x < ax + (y - ay) / (by - ay) * dx:
            inside = not inside
    return 0.0 if inside and points[0] == points[-1] else best
