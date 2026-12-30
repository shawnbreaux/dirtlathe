"""`dirtlathe drive`: one machine, one straight line, nothing dug. For the first movement of a real machine.

The field checklist has every stop tried on a machine that drives ten metres over open ground. A whole site
(`dirtlathe run`) needs a survey, a plan and ground to cut for that. This plays the controller for one machine: it sends
the heartbeat a machine needs, one order to drive to a point (`haul`: no blade or bucket is moved by it), and says
what the machine reports.

* **The machine really drives.** It is stopped first, so it sets off only on a person's `dirtlathe resume`, given when
  everybody is clear, and then **at once**.
* It is the bridge that keeps the machine safe, as ever: the work area, the exclusion zones, a good position, a fresh
  heartbeat. An order outside the fence is refused, which is a line of the checklist too.
* When the order ends early (a stop, a lost link), nothing is sent again. The heartbeat goes on until Ctrl-C, so that
  everything is well again and it can be seen that the machine does not set off by itself.
* On the way out the machine is told to stop.

It will not start while another controller is on the broker.
"""
from __future__ import annotations

import math
import time
from collections.abc import Callable

from . import wire
from .checker import Model
from .conform import _Site
from .runtime.bus import Bus
from .units import length_unit_si

FIRST_SPEED_M_S = 0.44704               # 1 mph
FARTHEST_M = 60.0                       # further than this is a typing mistake, or not a first movement
SILENT_S = 3.0                          # no state for this long: the machine is not there


def controller_there(broker: str, site: str, seconds: float = 1.5) -> bool:
    """Is a controller sending its heartbeat already?"""
    bus = Bus(broker, f"dirtlathe-drive-look-{time.monotonic_ns()}").start([wire.topic(site, None, "safety")])
    try:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if any(m.get("command") == "heartbeat" for _, m in bus.drain(0.1)):
                return True
        return False
    finally:
        bus.stop()


def drive(model: Model, machine: str, broker: str, to: tuple[float, float], speed: float | None = None,
          max_s: float | None = None, say: Callable[[str], None] = print) -> bool:
    """Drive `machine` to the point `to` (site coordinates) at `speed` m/s at most (default 1 mph, and never above its
    `max_speed`). True when it got there. After an order that ended early, goes on sending the heartbeat until
    interrupted (or for `max_s` seconds in all), and returns False."""
    if machine not in model.machines:
        raise ValueError(f"no machine named {machine!r}")
    if not all(math.isfinite(c) for c in to):
        raise ValueError("--to is two numbers")
    if speed is not None and not (math.isfinite(speed) and speed > 0):
        raise ValueError("the speed must be above zero")
    if controller_there(broker, model.site["name"]):
        raise ValueError("a controller is running on this broker (`dirtlathe run`?): stop it first")
    unit = length_unit_si(model.site.get("units", "ft"))
    top = model.machines[machine].get("max_speed")
    limit = min(speed or FIRST_SPEED_M_S, float(top.si) if top is not None else math.inf)
    s = _Site(model, machine, broker)
    end = math.inf if max_s is None else time.monotonic() + max_s
    started, said = time.monotonic(), ""

    def report(st: dict) -> None:
        """Say what the machine reports, when it changes."""
        nonlocal said
        codes = ", ".join(str(e.get("code")) for e in st["errors"])
        now = f"{machine}: {st['safetyState']}" + (f" ({codes})" if codes else "") + (", driving" if st["driving"]
                                                                                       else "")
        if now != said:
            said = now
            say(now)

    def wait(until: Callable[[dict], bool], what: str) -> dict | None:
        """Take in states until one satisfies `until`; None when the time is up. A machine that falls silent is
        said."""
        silent = False
        while time.monotonic() < end:
            k = len(s.states)
            hit = s.pump(min(0.5, max(end - time.monotonic(), 0.0)), until=until)
            if len(s.states) > k:
                silent = False
                report(s.states[-1][1])
            elif not silent and time.monotonic() - (s.states[-1][0] if s.states else started) > SILENT_S:
                silent = True
                say(f"{machine}: NOTHING HEARD FROM IT ({what})")
            del s.states[:-1]                            # only the newest is needed: nothing grows
            if hit is not None:
                return hit
        return None

    try:
        s.action("stop")                                 # whatever it was allowed before: it waits for a person now
        st = wait(lambda st: st["safetyState"] == "stopped" and not st["driving"], "is its bridge running?")
        if st is None:
            return False

        def distance(st: dict) -> float:
            """How far it is from where a state puts the machine, metres; too far is an error."""
            far = math.hypot(to[0] - st["pose"]["x"], to[1] - st["pose"]["y"]) * unit
            if far > FARTHEST_M:
                raise ValueError(f"that is {far:.0f} m away; {FARTHEST_M:g} m at most")
            return far
        # A bridge that has no position yet says so, and gives (0, 0) meanwhile, which is not where the machine is.
        lost = any(e.get("code") == "vehicleNoPose" for e in st["errors"])
        far = "its position is not known yet; the line is" if lost else f"{distance(st):.1f} m"
        say(f"{far} to ({to[0]:g}, {to[1]:g}) at {limit:.2f} m/s ({limit / 0.44704:.1f} mph). When everybody is clear: "
            "`dirtlathe resume`. IT THEN DRIVES AT ONCE")
        ready = wait(lambda st: st["safetyState"] == "ok", "waiting for a resume")
        if ready is None:
            return False
        distance(ready)                                  # it is "ok", so this position is a real one
        a, b = [ready["pose"]["x"], ready["pose"]["y"]], [float(to[0]), float(to[1])]
        oid = f"drive-{int(time.time())}"
        window = [[min(a[0], b[0]) - 1, min(a[1], b[1]) - 1], [max(a[0], b[0]) + 1, min(a[1], b[1]) - 1],
                  [max(a[0], b[0]) + 1, max(a[1], b[1]) + 1], [min(a[0], b[0]) - 1, max(a[1], b[1]) + 1]]
        s.send("order", wire.order(s.site, machine, s.n(), oid, 0, "drive", "haul", window, {"offset": 0.0},
                                   {"maxSpeed": round(limit, 3)}, ts=time.time(), path=[a, b]))
        taken = wait(lambda st: st.get("orderId") == oid, "the order was sent")
        # Over when it is done, or when the machine has let go of it: refused, failed, or lost with a link or a bridge.
        last = taken if taken is None or taken["progress"] >= 1.0 or _failed(taken) else wait(
            lambda st: st.get("orderId") != oid or st["progress"] >= 1.0 or _failed(st), "it was driving")
        if last is not None and last.get("orderId") == oid and last["progress"] >= 1.0:
            say("there")
            return True
        if last is not None:
            say("THE ORDER IS OVER, and nothing will be sent again. The heartbeat goes on: put right what was wrong, "
                "and see that it stays where it is. Ctrl-C ends this")
        wait(lambda st: False, "the order is over")
        return False
    finally:
        try:
            s.action("stop")
            time.sleep(0.2)
        finally:
            s.bus.stop()


def _failed(st: dict) -> bool:
    """Does the state say the order cannot be carried out?"""
    return any(e.get("code") == "orderFailed" for e in st["errors"])
