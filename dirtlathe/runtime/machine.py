"""A simulated machine: one process per machine, speaking only dirtlathe Wire to the controller.

It behaves like a machine with a dirtlathe Wire adapter and grade control:

* takes one order at a time, drives the work window (and the haul to the
  deposit or from the source), reports state four times a second (wall);
* `stop` / site e-stop freeze it at once; `hold` lets the current pass finish;
* it stops on its own when it hears no safety heartbeat for 2 s (spec), or when
  its GNSS solution is not RTK fixed (grade control cannot work), and says so
  in `safetyState`;
* its connection status is retained, with `connectionBroken` as the last will.

When a pass completes it asks the world to move the earth (`sim/...`, the
physics stand-in) and only then reports progress 1.0.
"""
from __future__ import annotations

import math
import os
import sys
import time
from collections import deque

import numpy as np

from .. import wire
from ..checker import Model
from ..units import Quantity
from .bus import Bus, Clock, Kept, tolerant, wait_clock
from .guard import Beat

# A machine stops by itself after this long without the controller's safety heartbeat (the dirtlathe Wire rule).
# The controller beats five times a second, so a lost heartbeat never stops a machine, and a dead controller stops
# every one. This is the simulated machine's limit; a real one uses the shorter limit below.
HEARTBEAT_TIMEOUT_S = 2.0
# A real machine starts stopping sooner, because it must have *stopped* within the 2 s, and coming to rest from 3 mph
# takes about a second (measured on ArduPilot's simulator). The controller beats five times a second, so three lost
# heartbeats do not stop it (the longest gap measured with nothing lost is 0.22 s).
REAL_HEARTBEAT_TIMEOUT_S = 0.8
RESUME_MAX_AGE_S = 3.0        # a person's resume older than this was given for a site that has changed since
# On a site of real machines the controller sends a rule's stop again every second for as long as the rule holds
# (`controller.STOP_REPEAT_S`). A rule's stop heard within this long is therefore one that still holds, and a person's
# resume does not lift it; one not heard again for this long has cleared (the controller does not say so itself: a
# real machine is not restarted by a rule), and is forgotten.
RULE_STOP_FRESH_S = 3.0
# The most rules that are not the program's own whose stops and holds are kept by name. The name is the reason a
# message gives, so without a limit whoever may publish could have a machine remember names for ever. The program's
# own rules are always kept by name, however many it has. One strange name too many still stops the machine: it is
# kept under one name for all such (`OTHER_RULES`), which a person's resume lifts, and on a real machine also the
# silence of whoever sent it (`_forget_cleared_rules`).
MAX_RULES = 64
OTHER_RULES = "(more rules)"
STATE_EVERY_S = 0.25          # a machine reports its state this often; the wire asks for at least once a second


def _centre(poly: list) -> tuple[float, float]:
    """The mean of a polygon's corners: where a machine heads for when told to go to an area."""
    p = np.asarray(poly, float)
    return float(p[:, 0].mean()), float(p[:, 1].mean())


def check_resume(msg: dict) -> None:
    """Raise a ValueError for a resume that does not count on a real site, for a machine and the controller alike.

    "All clear" holds for the moment it is said. A resume the broker had kept, one that says no time, and one that took
    longer than `RESUME_MAX_AGE_S` to arrive are each somebody having looked at the site as it was, not as it is:
    refused, and to be given again. (One without a time used to pass unlooked at.)"""
    if isinstance(msg, Kept):
        raise ValueError("resume refused: the broker had kept it from earlier; give it again")
    stamp = wire.parse_ts(msg["timestamp"]) if msg.get("timestamp") else 0.0
    if stamp <= wire.UNSTAMPED:
        raise ValueError("resume refused: it does not say when it was given")
    if abs(time.time() - stamp) > RESUME_MAX_AGE_S:
        raise ValueError(f"resume refused: stamped {time.time() - stamp:+.0f} s from this computer's clock")


class MachineSim:
    """One machine's side of dirtlathe Wire: its order, its safety state and its position.

    `run_machine` drives it as a simulated machine. The vehicle bridges reuse it for everything that is the same on
    a real machine: reading orders, stop / hold / e-stop handling, the heartbeat watchdog and the state report.
    """
    def __init__(self, model: Model, name: str, broker: str, park: tuple[float, float],
                 human_restart: bool = False):
        """`park` is where the machine starts, in site coordinates. Speeds are kept in site units per site minute.

        `human_restart` is for a real machine: whatever stopped it (a fault, a lost link, a rule, this program
        starting), it stays stopped after the cause has gone, until a person sends a resume. Simulated machines
        carry on by themselves, so that a simulated job can run to its end unattended.
        """
        self.m, self.name = model, name
        self.site = model.site["name"]
        self.broker = broker
        md = model.machines[name]
        self.u = Quantity(1, model.site.get("units", "ft")).si
        self.speed = (md.get("max_speed") or Quantity(3, "mph")).si * 60 / self.u   # site units / min
        self.x, self.y, self.heading = park[0], park[1], 0.0
        self.stock_xy = {n: _centre(sp["area"]["polygon"]) for n, sp in model.stockpiles.items()
                         if "polygon" in sp.get("area", {})}
        self.order: dict | None = None
        self.path: list[tuple[float, float]] = []
        self.legs: list[float] = []
        self.duration = 0.0
        self.progress = 0.0
        self.waiting = False
        self.stopped = self.held = self.estop = False
        self.latched = False                 # e-stop released but not yet resumed (ISO 13850: no auto-restart)
        # Monotonic, not the time of day: a clock set back (a companion computer getting its first network time)
        # must not make an old heartbeat look fresh and keep a machine running with no controller.
        self.last_hb = time.monotonic()
        self.human_restart = human_restart
        self.hb_timeout = REAL_HEARTBEAT_TIMEOUT_S if human_restart else HEARTBEAT_TIMEOUT_S
        self.trip: str | None = "startup" if human_restart else None     # what stopped it last, until a resume
        self.beat = Beat()
        # Whose heartbeat it goes by (the `sender` on it; "" for one that does not say), when that one was last heard,
        # and when another was heard beside it.
        self.beat_from: str | None = None
        self.beat_heard = self.rival_at = -math.inf
        self.order_held = False             # the current order arrived during a hold: it waits for the resume
        self.rule_stops: set[str] = set()   # rules of the program holding this machine stopped, by name
        self.rule_heard: dict[str, float] = {}   # when each of those stops was last sent (monotonic)
        self.rule_holds: set[str] = set()   # and those only keeping it from new orders
        self.gnss_bad = False
        self.seq = 0
        self.stop_latency_s: float | None = None   # the worst e-stop latency seen (simulated sites stamp presses)
        # The ids of the orders this machine has taken. An order is never run twice: a message delivered again
        # (MQTT delivers "at least once") or a controller repeating itself must not send the machine over the
        # same ground a second time.
        self.taken: deque[str] = deque(maxlen=512)
        self.unlike: str | None = None            # how the controller's software or program differs, once said
        self.max_tilt: float | None = None
        self.rolled = False
        self.stuck = 0

    # -- connection ----------------------------------------------------------
    def topic(self, kind: str) -> str:
        """This machine's topic for one kind of message."""
        return wire.topic(self.site, self.name, kind)

    def connect(self, also: tuple[str, ...] = ()) -> Bus:
        """Connect to the broker, subscribe to everything a machine listens to (and the topics in `also`), and
        announce the machine online.

        Its last will says `connectionBroken`, so the controller learns of a dropped link from the broker. `online`
        is announced again after every reconnect: otherwise a machine whose radio dropped for a few seconds would
        stay written off for the rest of the job.
        """
        will = (self.topic("connection"), wire.connection(self.site, self.name, 0, "connectionBroken"))

        def online() -> tuple[str, dict]:
            """The machine's `online` message, numbered and stamped when it is sent."""
            self.seq += 1
            return self.topic("connection"), wire.connection(self.site, self.name, self.seq, "online")

        bus = Bus(self.broker, f"dirtlathe-machine-{self.site}-{self.name}-{os.getpid()}-{time.time():.3f}", will,
                  birth=online)
        bus.start([self.topic("order"), self.topic("instantAction"), wire.topic(self.site, None, "safety"),
                   wire.topic(self.site, None, "estop"), f"sim/{self.site}/clock", f"sim/{self.site}/faults",
                   f"sim/{self.site}/world/applied/{self.name}", f"sim/{self.site}/end", *also])
        self.last_hb = time.monotonic()
        return bus

    # -- orders ----------------------------------------------------------------
    def is_new(self, order: dict) -> bool:
        """Whether this order is one to take: not the one being worked, and not one taken before."""
        return order.get("orderId") not in self.taken

    def take(self, order: dict) -> None:
        """Accept an order and work out the path to drive, as a list of site points in `self.path`.

        The work pass follows the order's `path` if it has one. Otherwise it runs down the middle of the order's
        window along its longer side (back and forth for a roller). A cut then hauls to where the spoil goes and
        returns. A fill or a spread drives neither: it runs from the source stockpile to the placement and back, and
        that takes the place of any path or window line.
        """
        self.taken.append(order["orderId"])
        self.order_held = self.held or bool(self.rule_holds)
        win, dep = order.get("window"), order.get("deposit") or {}
        op = order["op"]
        pts: list[tuple[float, float]] = [(float(p[0]), float(p[1])) for p in order.get("path") or []]
        if win and not pts:
            p = np.asarray(win, float)
            (x0, y0), (x1, y1) = p.min(0), p.max(0)
            if x1 - x0 >= y1 - y0:
                a, b = (x0, (y0 + y1) / 2), (x1, (y0 + y1) / 2)
            else:
                a, b = ((x0 + x1) / 2, y0), ((x0 + x1) / 2, y1)
            pts = [a, b]
            if op == "compact":
                pts = [a, b] * max(1, int((order.get("limits") or {}).get("passes", 4)) // 2)
        if op == "cut":
            dest = (_centre(dep["window"]) if dep.get("window") else None) or self.stock_xy.get(
                dep.get("stockpile") or dep.get("overflow") or "")
            if dest:
                pts += [dest, pts[-1] if pts else dest]
        elif op in ("fill", "spread"):
            src = self.stock_xy.get(dep.get("source") or "")
            dest = _centre(dep["window"]) if dep.get("window") else None
            pts = [p for p in (src, dest, src) if p is not None]
        if not pts:
            pts = [(self.x, self.y)]
        self.path = [(self.x, self.y), *pts]
        self.legs = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(self.path, self.path[1:], strict=False)]
        speed = min(self.speed, (order.get("limits") or {}).get("maxSpeed", 1e9) * 60 / self.u)
        self.duration = sum(self.legs) / max(speed, 1e-9) + 0.3
        self.order, self.progress, self.waiting = order, 0.0, False

    def pose_at(self, f: float) -> None:
        """Move the machine to fraction `f` (0 to 1) of the way along its path, facing the way it is travelling."""
        total = sum(self.legs)
        if total <= 0:
            return
        d = min(f, 1.0) * total
        last = len(self.legs) - 1
        for i, (a, b, leg) in enumerate(zip(self.path[:-1], self.path[1:], self.legs, strict=True)):
            # The last leg takes whatever is left, which rounding can make a hair longer than the leg. It is known by
            # its place, not its length: the haul out and the way back are equally long.
            if d <= leg or i == last:
                k = min(d / leg, 1.0) if leg > 0 else 1.0
                nx, ny = a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k
                if math.hypot(nx - self.x, ny - self.y) > 1e-6:
                    self.heading = math.atan2(ny - self.y, nx - self.x)
                self.x, self.y = nx, ny
                return
            d -= leg

    def control(self, kind: str, msg: dict, on_estop=None) -> None:
        """Apply an instantAction, safety or e-stop message. `on_estop()` runs as soon as an e-stop is
        pressed (the vehicle's hardest stop), before the stop latency is measured.

        Releasing the e-stop does not restart the machine: it stays stopped (estopReset) until a
        deliberate `resume`, site-wide on the safety topic or for this machine as an instant action.

        What cannot be understood on these topics stops the machine: an e-stop message that does not say
        `pressed: false` is a press, and an unknown command is a stop (and is then reported as malformed)."""
        if kind == "instantAction":
            a = msg.get("action")
            if msg.get("auto") and a in ("stop", "hold", "resume"):
                # From a rule, not a person. Its resume ends its own stop and nothing else: people walking away from
                # a machine must not undo an e-stop, or a stop someone ordered.
                rule = str(msg.get("reason"))[:100]
                if a == "resume":
                    self.rule_stops.discard(rule)
                    self.rule_holds.discard(rule)
                    self.rule_heard.pop(rule, None)       # nothing is left to be heard again
                else:
                    if rule not in self.m.rules and rule not in self.rule_stops and rule not in self.rule_holds \
                            and len(self.rule_stops | self.rule_holds) >= MAX_RULES:
                        rule = OTHER_RULES                # it stops or holds the machine all the same
                    (self.rule_stops if a == "stop" else self.rule_holds).add(rule)
                    if a == "stop":
                        self.rule_heard[rule] = time.monotonic()
            elif a == "resume":
                self._resume(msg)
            elif a == "hold":
                self.held = True
            elif a != "slow":                             # `slow` is the planner's business: it shapes new orders
                self.stopped = True
                if a != "stop":
                    raise ValueError(f"unknown action {a!r}, taken as a stop")
        elif kind == "safety":
            c = msg.get("command")
            if c == "heartbeat":
                now = time.monotonic()
                # Whose it is comes first: a second controller stops the machine whatever it runs. Only then is the
                # one this machine goes by asked for its version and program.
                if self.human_restart and not self._ours(str(msg.get("sender") or "")[:64], now):
                    return
                if self.human_restart and not self._same_software(str(msg.get("sender") or "")[:64]):
                    return
                stamp = wire.parse_ts(msg["timestamp"]) if msg.get("timestamp") else 0.0
                if not self.human_restart or self.beat.prompt(stamp, now):
                    self.last_hb = now
            elif c == "resume":
                self._resume(msg)
            elif c == "hold":
                self.held = True
            else:
                self.stopped = True
                if c != "stop":
                    raise ValueError(f"unknown command {c!r}, taken as a stop")
        elif kind == "estop":
            pressed, was = msg.get("pressed") is not False, self.estop
            self.estop = pressed
            if was and not pressed:
                self.latched = True
            if pressed and not was:
                if on_estop is not None:
                    on_estop()
                if "wall" in msg:                         # simulated sites stamp the press for latency
                    late = time.time() - float(msg["wall"])
                    self.stop_latency_s = max(late, self.stop_latency_s or 0.0)

    def _same_software(self, sender: str) -> bool:
        """Whether a heartbeat's sender runs the dirtlathe this bridge runs, on the program this bridge was given.

        The machine's computer and the site's are set up apart, each with its own installation and its own copy of
        the program. A controller of another version may mean something else by an order, and one with another
        program has other fences and another speed: its heartbeat does not count, so the machine stays stopped for
        want of one, and the reason is printed once. A sender that names neither (from before 0.0.19) is let pass."""
        from .. import __version__
        version, program = wire.sender_says(sender)
        wrong = (f"runs dirtlathe {version}, and this bridge {__version__}: install the same on both"
                 if version is not None and version != __version__ else
                 f"has another copy of the program (its text differs, {program} against {self.m.digest}): copy the "
                 "same file to both" if program is not None and self.m.digest and program != self.m.digest else None)
        if wrong is None:
            return True
        if wrong != self.unlike:
            self.unlike = wrong
            print(f"dirtlathe: {self.name}: the controller {wrong}. Its heartbeat does not count",
                  file=sys.stderr, flush=True)
        return False

    def _ours(self, sender: str, now: float) -> bool:
        """Whether a heartbeat comes from the controller this machine goes by. A second one beside it stops the machine
        (`twoControllers`) and never counts as the first: a `dirtlathe drive` left open in another window used to keep
        a machine driving after the controller that had sent it off was dead.

        Another controller is gone by only once the first has been silent for twice the heartbeat's limit. By then the
        machine has stopped for want of a heartbeat, so nothing goes on under the new one until a person resumes."""
        if self.beat_from not in (None, sender) and now - self.beat_heard <= 2 * self.hb_timeout:
            self.rival_at = now
            return False
        if sender != self.beat_from:
            self.beat_from, self.rival_at = sender, -math.inf
            self.beat.best = None                         # another program, and maybe another clock
        self.beat_heard = now
        return True

    def _resume(self, msg: dict) -> None:
        """A person says go on. Every stop and latch is lifted; whatever is still wrong stops the machine again at
        the next `watch`. On a real machine a resume that was held up on the way is refused: whoever sent it looked
        at the site as it was then. And on a real machine a rule's stop that still holds is not lifted: the resume
        once cleared it, and the machine could drive toward the person the rule had seen until the controller sent
        the stop again, up to a second later. It stays stopped, and needs a resume once the rule has cleared."""
        if self.human_restart:
            check_resume(msg)
            self.beat.best = None                         # the controller's clock may have been set since
        self.stopped = self.held = self.latched = self.order_held = False
        if self.human_restart:
            self._forget_cleared_rules()                  # those that still hold stay
        else:
            self.rule_stops.clear()
            self.rule_heard.clear()
        self.rule_holds.clear()
        self.trip = None

    def _forget_cleared_rules(self) -> None:
        """On a real machine, drop the stops of rules the controller has stopped repeating: they have cleared."""
        now = time.monotonic()
        gone = {r for r in self.rule_stops if now - self.rule_heard.get(r, -1.0e9) > RULE_STOP_FRESH_S}
        self.rule_stops -= gone
        for r in list(self.rule_heard):
            if r not in self.rule_stops:
                del self.rule_heard[r]

    def stop_reason(self) -> str | None:
        """What is stopping the machine right now, by its code, or None. In order: an e-stop is pressed; one was
        released and nobody has resumed; a stop was ordered; a hold was in force when this order came; a second
        controller is there; the controller's heartbeat has not been heard for too long."""
        if self.estop or self.latched:
            return "estop" if self.estop else "estopReset"
        if self.human_restart and self.rule_stops:
            self._forget_cleared_rules()
        if self.stopped or self.rule_stops:
            return "stop"
        if self.order_held and self.order is not None:
            return "hold"
        if time.monotonic() - self.rival_at <= 2 * self.hb_timeout:
            return "twoControllers"
        return "heartbeatLost" if time.monotonic() - self.last_hb > self.hb_timeout else None

    def watch(self, fault: str | None) -> bool:
        """Called every cycle on a real machine: remember whatever stops it, so that it stays stopped once the cause
        has gone. `fault` is what the vehicle or the guard reports. Returns whether this is a new cause."""
        now = fault or self.stop_reason() or ("gnssQuality" if self.gnss_bad else None)
        if not self.human_restart or now is None or now == self.trip:
            return False
        self.trip = now
        return True

    def safety_state(self) -> tuple[str, list]:
        """The machine's safety state and the reasons for it: ("ok" | "degraded" | "stopped", errors).

        In this order: it has tipped over, or something stops it now (see `stop_reason`): stopped. The GNSS position
        is not good enough to grade by: degraded. With none of these, a real machine that was stopped is still
        stopped, as `restartNeeded` with what stopped it, until a person resumes it. So what stops it now beats
        degraded, and degraded is told before a stop that is only remembered. It drives in none of the three: only
        "ok" lets it go.
        """
        if self.rolled:
            return "stopped", [wire.error("rollover", f"tilt {math.degrees(self.max_tilt or 0):.0f} deg")]
        reason = self.stop_reason()
        if reason is not None:
            # Something worse may have happened since (still moving after the stop, say): that is never hidden.
            more = [wire.error("restartNeeded", self.trip)] if self.trip not in (None, reason, "startup") else []
            return "stopped", [wire.error(reason), *more]
        if self.gnss_bad:
            return "degraded", [wire.error("gnssQuality", "rtk-float", "warning")]
        if self.trip is not None:
            return "stopped", [wire.error("restartNeeded", self.trip)]
        return "ok", []


def run_machine(model: Model, name: str, broker: str, park: tuple[float, float],
                physics_ground: tuple | None = None) -> None:
    """Run one simulated machine until the site ends: take orders, drive them, obey stops and report its state.

    `park` is where it stands at the start, in site coordinates. `physics_ground`, a tuple (z, x0, y0, cell), drives
    it as a PyBullet body over that ground; without it the machine moves along its path at its ordered speed.
    """
    ms = MachineSim(model, name, broker, park)
    body = None
    travelled = 0.0
    stall_xy, stall_t = (park[0], park[1]), 0.0
    if physics_ground is not None:
        from .physics import Body
        gz, gx0, gy0, gcell = physics_ground
        body = Body(gz, gx0, gy0, gcell, ms.u, model.machines[name]["class"], park)
        ms.x, ms.y, ms.heading = body.pose()[:3]
    site = ms.site
    bus = ms.connect()
    clock: Clock = wait_clock(bus, site)
    while clock.minutes() < 0:
        time.sleep(0.01)
    faults: dict = {}
    fired: set[int] = set()                       # link-loss entries already played (survives reconnects)
    last_state, last_t = 0.0, clock.minutes()
    lost_until: float | None = None
    while True:
        t = clock.minutes()
        # -- scripted faults -------------------------------------------------------------
        ms.gnss_bad = any(f["machine"] == name and f["from"] <= t < f["to"] for f in faults.get("gnss_float", []))
        for f in faults.get("crash", []):
            if f["machine"] == name and t >= f["at"]:
                bus.sever()
                # A scripted crash: die at once, with no goodbye, as a machine computer losing power would. The broker
                # then publishes its last will.
                os._exit(3)
        for k, f in enumerate(faults.get("link_loss", [])):
            if f["machine"] == name and f["at"] <= t and k not in fired:
                fired.add(k)
                bus.sever()                       # radio drops: no messages either way
                lost_until = time.time() + f.get("wall_s", 4.0)
        if lost_until is not None:
            if time.time() < lost_until:
                time.sleep(0.05)
                last_t = clock.minutes()           # a machine without its radio does not work either:
                continue                           # the heartbeat watchdog has stopped it
            lost_until = None
            bus = ms.connect()
            ms.order, ms.waiting = None, False    # never resume a pass without the controller re-issuing it
        # -- messages ------------------------------------------------------------------
        for topic, msg in bus.drain(0.02):
            with tolerant(topic):
                kind = topic.rsplit("/", 1)[-1]
                if topic == f"sim/{site}/end":
                    bus.pub(ms.topic("connection"), wire.connection(site, name, ms.seq + 1, "offline"),
                            retain=True, qos=1)
                    time.sleep(0.1)
                    bus.stop()
                    return
                if topic == f"sim/{site}/faults":
                    faults = msg
                elif kind == "order" and ms.is_new(msg):
                    ms.take(msg)
                    travelled, stall_xy, stall_t = 0.0, (ms.x, ms.y), clock.minutes()
                elif kind in ("instantAction", "safety", "estop"):
                    ms.control(kind, msg)
                elif topic.startswith(f"sim/{site}/world/applied/") and ms.waiting and ms.order \
                        and msg["orderId"] == ms.order["orderId"]:
                    ms.progress, ms.waiting = 1.0, False
                    ms.seq += 1
                    bus.pub(ms.topic("state"), _state(ms, clock, msg.get("t", t)), qos=1)
                    ms.order = None
        # -- motion --------------------------------------------------------------------
        safety, _ = ms.safety_state()
        moving = ms.order is not None and not ms.waiting and safety == "ok"
        if moving and ms.order is not None and body is not None:
            from .physics import follow
            total = sum(ms.legs)
            speed = min(ms.speed, (ms.order.get("limits") or {}).get("maxSpeed", 1e9) * 60 / ms.u) * ms.u / 60
            body.drive(follow(body, ms.path, travelled, 0.0), speed, max(0.0, (t - last_t) * 60.0), step=1 / 30)
            x, y, h, _, _ = body.pose()
            ms.max_tilt, ms.rolled = body.max_tilt, body.rolled
            travelled += math.hypot(x - ms.x, y - ms.y)
            ms.x, ms.y, ms.heading = x, y, h
            end = ms.path[-1]
            # A physical body never lands exactly on the last point, so the pass also counts as driven when the
            # machine is within 1.5 m of the end and most of the way along.
            near_end = math.hypot(end[0] - x, end[1] - y) * ms.u < 1.5
            ms.progress = min(1.0, travelled / total) if total > 0 else 1.0
            wedged = False
            if math.hypot(x - stall_xy[0], y - stall_xy[1]) * ms.u > 0.5:
                stall_xy, stall_t = (x, y), t
            elif t - stall_t > 10.0:                  # wedged for 10 site minutes: give up on the path
                ms.stuck += 1
                wedged = True
            if ms.progress >= 0.98 or (near_end and ms.progress > 0.6) or total == 0 or wedged:
                ms.progress = 1.0
        elif moving and ms.order is not None:
            ms.progress = min(1.0, ms.progress + (t - last_t) / max(ms.duration, 1e-9))
            ms.pose_at(ms.progress)
        if moving and ms.order is not None and ms.progress >= 1.0:
            ms.progress = 0.999                # 1.0 is reported only once the work is really done
            ms.waiting = True
            bus.pub(f"sim/{site}/world/apply", {"machine": name, "order": ms.order}, qos=1)
        last_t = t
        if time.time() - last_state >= STATE_EVERY_S:
            last_state = time.time()
            ms.seq += 1
            st = _state(ms, clock, t)
            st["driving"] = moving
            bus.pub(ms.topic("state"), st)
        time.sleep(0.02)


def _state(ms: MachineSim, clock: Clock, t: float) -> dict:
    """A simulated machine's state message, with its worst e-stop reaction time and, under physics, its largest tilt."""
    safety, errors = ms.safety_state()
    st = wire.state(ms.site, ms.name, ms.seq, ms.order["orderId"] if ms.order else None, round(ms.x, 3),
                    round(ms.y, 3), round(ms.heading, 4), False, round(ms.progress, 4), safety, errors, ts=clock.ts(t))
    if ms.stop_latency_s is not None:
        st["stopLatencyS"] = round(ms.stop_latency_s, 4)
    if ms.max_tilt is not None:
        st["maxTiltDeg"] = round(math.degrees(ms.max_tilt), 2)
        st["stuckEvents"] = ms.stuck
    return st
