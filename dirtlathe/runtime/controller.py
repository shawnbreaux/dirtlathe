"""`dirtlathe run`: the site controller. Plans passes, sends dirtlathe Wire orders, watches state and terrain.

It is the reference simulator's planner with the world taken away: the same
task, rule, replan and safety logic (see `Sim.step`), but

* the measured surface comes from `terrain` messages, not a simulated scan;
* a pass lands in the plan when its machine reports progress 1.0, not on a timer;
* people, weather and e-stops come from site sensors;
* a machine that is offline, has lost its link, or reports a degraded or
  stopped safety state gets no new orders, and a pass it never finished is
  abandoned (its expected effect is withdrawn and the next survey shows what
  really happened).

The controller never sees the `sim/...` physics topics, so it runs unchanged
against real machines.

It also keeps the record project managers need: when each task started and
finished, how far along it is, and every stoppage with its cause (a `delay`
message from `dirtlathe delay`, the site e-stop, or a rule). With a status
folder it writes them as schedule files (see `dirtlathe.schedule`).
"""
from __future__ import annotations

import contextlib
import json
import math
import os
import subprocess
import sys
import threading
import time
from collections import deque
from dataclasses import replace
from typing import Any

import numpy as np

from .. import ast as A
from .. import wire
from ..checker import Model
from ..density import Tests
from ..schedule import CAUSES, Stoppage
from ..sim import UNROLLED, Events, Sim
from ..takeoff import steep, steep_text, work_area
from .bus import Bus, Clock, tolerant
from .guard import Beat
from .lidar import PASS_M_S, Things, distances
from .machine import check_resume

# A machine not heard from for this long gets no new orders.
STATE_TIMEOUT_S = 3.0
ORDER_RETRY_MIN = 1.0     # after a machine reports it cannot run an order, before it is given another
ORDER_GONE_S = 10.0       # a machine that says for this long that it does not have its order has lost or dropped it
HELD_PASS_MIN = 30.0      # a pass whose machine has not been in a safe, working state for this long is withdrawn
# How far a machine's or probe's clock may differ from the controller's. Surveys and finished passes are put in
# order by their timestamps, so a clock that is off makes the plan count a pass twice or not at all.
MAX_CLOCK_SKEW_S = 2.0
# The longest the controller sleeps between looks. One planning step (`dt`, 15 s of real time) is far too long on a
# real site: heartbeats, the people rules and the stops all wait for it.
MAX_SLEEP_S = 0.1
HEARTBEAT_EVERY_S = 0.2    # machines stop after 2 s without it, real ones after 0.8 s: three may be lost before
# A people sensor is taken to repeat what it sees at least every 5 s. One silent for three repeats may be hung
# while its broker connection lives on (so its last will never fires): its last "clear" is not trusted, and it is
# taken to see a person everywhere until it speaks again.
SENSOR_SILENT_S = 15.0
# With real machines that is too long: at 3 mph a machine covers 20 m in it. `dirtlathe sense` repeats everything every
# second, so here one that misses three repeats is not trusted.
LIVE_SENSOR_SILENT_S = 4.0
STOP_REPEAT_S = 1.0        # a rule's stop is sent again this often while the rule holds (real sites)
# A detection that took this much longer on its way than the quickest from that sensor was held up (a radio link
# that stalls, then delivers everything at once): it says what the sensor saw then, and does not count as hearing
# from it now.
SENSOR_LATE_S = 1.0
# The most people sensors kept track of by name. `dirtlathe sense` reports under one name for each camera zone, each
# person who carries a tag and each sighting, so a busy site has a few hundred. Something is kept for every name heard,
# for good, and a name is whatever a message says it is: a sensor that restarts under a new name each time, or anybody
# who may publish, could fill the memory with them. What comes under one name too many is not listened to as a sensor
# of its own, and is not ignored either: see `Controller.detection`.
MAX_SENSORS = 1024
MORE_SENSORS = "(more sensors)"
NO_NAME = "(no name)"            # what stands in `people` for messages that do not say which sensor they come from
REPORT_LOG_LINES = 1000    # log lines the final report repeats (all of them were printed as they happened)
CHILD_EXIT_S = 5.0         # how long the baseline's child process gets to end when asked, before it is killed


# The words of `proximity(a, b)` that ask the people sensors. Nothing reports a vehicle that is not one of the program's
# machines, so `vehicle` counts whatever the sensors report, as `person` does (the checker says so).
PEOPLE = frozenset({"person", "vehicle"})


def _r3(t: float | None) -> float | None:
    """A site time in minutes rounded to a thousandth of a minute (0.06 s), or None."""
    return None if t is None else round(t, 3)


def _uses_proximity(node: Any) -> bool:
    """Whether a condition calls `proximity(...)` with people on one side (the only way a rule reads people sensors).
    A rule that keeps machines apart, `proximity(machine, machine)`, looks at no person and does not count."""
    if isinstance(node, A.Call):
        return (node.fn == "proximity" and bool(PEOPLE & {getattr(a, "name", "") for a in node.args})) \
            or any(_uses_proximity(a) for a in node.args)
    if isinstance(node, A.Attr):
        return _uses_proximity(node.obj)
    if isinstance(node, A.Not):
        return _uses_proximity(node.expr)
    if isinstance(node, A.BinOp):
        return _uses_proximity(node.left) or _uses_proximity(node.right)
    return False


def _keeps_apart(node: Any) -> bool:
    """Whether a condition measures the distance between machines."""
    if isinstance(node, A.Call):
        return node.fn == "proximity" and not PEOPLE & {getattr(a, "name", "") for a in node.args}
    if isinstance(node, A.Not):
        return _keeps_apart(node.expr)
    return isinstance(node, A.BinOp) and (_keeps_apart(node.left) or _keeps_apart(node.right))


def _has_people_rule(model: Model) -> bool:
    """Whether the program has any rule whose `when` condition asks how near people are."""
    return any(_uses_proximity(r.get("when")) for r in model.rules.values())


def _finite(v: Any) -> bool:
    """Whether a value from a message is a finite number (true and false, which Python counts as numbers, are not)."""
    try:
        return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
    except OverflowError:                                  # a whole number of over 308 digits
        return False


def _amount(v: Any) -> bool:
    """Whether it is a size or a mass: a finite number, and not below 0."""
    return _finite(v) and v >= 0


class Controller(Sim):
    """The planner connected to a live site.

    It inherits tasks, rules, replanning and the pass planner from the simulator (`Sim`) and replaces the
    simulator's make-believe with messages: orders go out over dirtlathe Wire, and surveys, machine states and sensor
    readings come back.

    `mstate` holds what is known of each machine:

        conn          "online", "offline", "connectionBroken" or "unknown"
        safety        the machine's last reported safetyState
        errors        the error codes in its last state message
        seen          wall-clock time of its last state message
        x, y          last reported position, site coordinates
        order         the order it says it is running
        progress      how far through it, 0 to 1
        ts            site time of its newest state message, minutes
        finished      site time at which it reported its pass complete
        without       since when (monotonic) it has reported not having the order it was sent
        unsafe_since  site time since which it has not been "ok"
        retry_at      no new order before this site time
        skew          seconds its clock differs from the controller's (real sites only)
    """
    def __init__(self, model: Model, base_dir: str, bus: Bus, clock: Clock, record: str | None = None,
                 log=print, max_minutes: float = 48 * 60, dt: float = 0.25, live: bool = False,
                 expect_sensors: tuple[str, ...] = ()):
        """`bus` and `clock` are already connected. `record`, if given, is a file that receives every order and
        every action sent to a machine (what goes out through `emit`), one JSON object per line; heartbeats, status
        and site-wide stops are published directly and are not in it.

        `live` is for a site of real machines: a rule that clears does not restart them (a person does, with
        `dirtlathe resume`), a rule's stop is repeated while it holds, and a rule about people stops the site until
        some people sensor has reported. `expect_sensors` names people sensors the site relies on (`dirtlathe
        sense`'s `--name`): until each of them has reported, it counts as seeing a person everywhere. Without it
        only sensors that have reported once are missed when they fall silent. If `expect_sensors` is given and the
        program has no rule about people (`proximity(...)`), a warning is logged at startup, because the option
        then stops nothing.
        """
        super().__init__(model, base_dir, events=Events.none(), log=log, max_minutes=max_minutes, dt=dt,
                         start_epoch=clock.epoch)
        self.bus, self.clock, self.live = bus, clock, live
        self.sensor_silent_s = LIVE_SENSOR_SILENT_S if live else SENSOR_SILENT_S
        self.stops_sent = -1.0e9                  # when a live site's rule stops were last sent (monotonic)
        self.blind = False                        # it has been said that no people sensor reports
        self.record = open(record, "w", encoding="utf-8") if record else None  # noqa: SIM115
        self.mstate: dict[str, dict[str, Any]] = {n: {"conn": "unknown", "safety": "unknown", "seen": 0.0,
                                                      "x": None, "y": None, "order": None, "progress": 0.0,
                                                      "ts": -1e9, "finished": None}
                                                  for n in self.machines}
        self.terrain_since = 0.0
        # Passes landed recently: (finish time, cells, what the pass added to each of the planner's four
        # per-cell books, which of the three "touched" flags it set). A survey taken before a pass finished
        # must not see that pass in the plan, or the pass counts twice.
        self.recent: list[tuple[float, np.ndarray, list[np.ndarray], list[np.ndarray]]] = []
        self.order_of: dict[str, str] = {}
        self.terrain: dict | None = None
        self.people: dict[str, tuple[float, float, float]] = {}   # per sensor: x, y and how well they are known
        self.sensor_seen: dict[str, float] = {}   # per people sensor: when it last reported (wall clock)
        self.silent: set[str] = set()             # sensors already logged as silent
        self.expected = set(expect_sensors)       # sensors that must report before the site may count as watched
        self.awaited: set[str] = set()            # those of them already logged as not reporting
        self.garbled: set[str] = set()            # sensors whose last message could not be read (logged once)
        self.sensor_beat: dict[str, Beat] = {}    # per people sensor: whether its messages arrive promptly
        self.things = Things(self.u)              # what the machines' lidars have seen on the site lately
        self.rain = 0.0
        self.estop = False
        self.last_delivery: tuple | None = None                    # the delivery message booked last
        # The density tests reported for each zone (see `density.py`), and the last such message booked.
        self.density = {n: Tests(self.density_target(n), int(z.get("density_tests") or 0), self.u)
                        for n, z in model.zones.items()}
        self.last_test: tuple | None = None
        # Order ids must not repeat when the controller is restarted in the middle of a job: a machine (or the
        # simulated world) that has already done "strip_A-5" would take a new order of that name for the old one
        # and report it finished without working. So every run of the controller tags its ids with its start time.
        self.order_tag = np.base_repr(int(time.time()), 36).lower() + "-"
        self.abandoned = 0
        self.status_seq = 0
        self.t = clock.minutes()
        # The record for the schedule: every stoppage, the one each source has open, and how much work each task
        # had left when it was first measured after it started (its progress is measured against that).
        self.stoppages: list[Stoppage] = []
        self.open_stop: dict[str, Stoppage] = {}            # "delay", "estop", or "rule:<name>"
        self.work_at_start: dict[str, float] = {}
        self.events = 0                                      # counts what the schedule files must show at once
        self.finds: list[dict[str, Any]] = []                # things found in the ground, and what was done
        if self.expected and not _has_people_rule(model):
            names = ", ".join(sorted(self.expected))
            what = "sensor" if len(self.expected) == 1 else "sensors"
            self.log(f"WARNING: expected people {what} {names} will not stop anything: the program has no rule "
                     "about people (add a rule with proximity(person, machine))")
        if live and len(model.machines) > 1 and not any(_keeps_apart(r.get("when")) for r in model.rules.values()):
            # Two machines in one zone each keep to their own window, and nothing else keeps them apart.
            self.log(f"NOTE: {len(model.machines)} machines and no rule to keep them apart. One is, for example: "
                     "when proximity(machine, machine) < 40 ft do stop all")
        if live and (st := steep(model, self.z_start, self.stages.subgrade, work_area(self), self.cell, self.u)):
            self.log(steep_text(st))

    # -- outgoing -------------------------------------------------------------------------
    def emit(self, topic: str, msg: dict) -> None:
        """Send one message, and then write it to the record file, if there is one.

        Sent first: a rule's stop goes out through here, and the record is only a copy for people to read afterwards.
        Nothing reads it back, and each run starts it anew, so a line missing from it is forgotten by nobody. It used to
        be written first, and a write that failed (a full disk) ended the controller with the stop unsent: the machines
        then stopped only when its heartbeat ran out. A record that cannot be written is closed and said so, once, and
        the controller goes on."""
        self.bus.pub(topic, msg, qos=1)
        if self.record is not None:
            try:
                self.record.write(json.dumps({"topic": topic, "payload": msg}) + "\n")
            except (OSError, ValueError) as e:        # the disk is full or gone; ValueError: the file is closed
                record, self.record = self.record, None
                with contextlib.suppress(OSError, ValueError):
                    record.close()                    # what it still held cannot be written either
                self.log(f"THE RECORD FILE CANNOT BE WRITTEN ({e}): it ends here. Orders and stops are still sent")

    def _issue(self, m, name, op, w, parts, speed, dist, limits, deposit_msg, target=None, path=None) -> None:
        """Send an order as the simulator would, but leave its finish time open: the pass is done when the machine
        says so.
        """
        # One machine's lidar serves them all: a pass by a place where one of them has just seen something is driven
        # slowly, also by a machine that has no lidar. The speed is only ever lowered. (The way to a stockpile and back
        # is not looked at.)
        slow = PASS_M_S / self.u * 60                                  # site units a minute, as `speed` is
        line = list(path) if path else [(p[0], p[1]) for p in self._window_poly(w)] if w is not None else []
        if line and not path:
            line.append(line[0])                                       # the window, all the way round
        who = self.things.beside(line, m.width * self.u / 2, time.monotonic()) if line and speed > slow else None
        if who is not None:
            self.log(f"{m.name}: this pass at {PASS_M_S / 0.44704:.0f} mph: {who}'s lidar has seen something beside it")
            speed = slow
        super()._issue(m, name, op, w, parts, speed, dist, limits, deposit_msg, target, path)
        m.busy_until = math.inf                     # lands when the machine says so
        self.order_of[m.name] = self.order_id(name)
        self.mstate[m.name]["without"] = None

    # -- incoming -------------------------------------------------------------------------
    def handle(self, topic: str, msg: dict) -> None:
        """Take in one dirtlathe Wire message.

        Terrain is kept for `probe`. A machine's state updates what is known of it, completes its pass at progress
        1.0, or abandons the pass if the machine reports `orderFailed`. A lost connection abandons the pass at
        once. Detections, weather and the e-stop feed the program's rules.
        """
        kind = topic.rsplit("/", 1)[-1]
        if kind == "terrain":
            self.terrain, self.terrain_since = msg, time.monotonic()
        elif kind == "state" and msg.get("machine") in self.mstate:
            n = msg["machine"]
            s = self.mstate[n]
            ts = self._minutes(msg["timestamp"])
            if msg["safetyState"] != "ok" and s.get("unsafe_since") is None:
                s["unsafe_since"] = ts
            elif msg["safetyState"] == "ok":
                s["unsafe_since"] = None
            if msg["safetyState"] != s["safety"] and s["safety"] != "unknown":
                why = ", ".join(e["code"] for e in msg.get("errors", []))
                self.log(f"{n}: safety {msg['safetyState']}" + (f" ({why})" if why else ""))
            # On a real site (real time), a state stamped far from now means that machine's clock is wrong.
            skew = time.time() - wire.parse_ts(msg["timestamp"]) if self.clock.speed == 1.0 else 0.0
            if (abs(skew) > MAX_CLOCK_SKEW_S) != (abs(s.get("skew", 0.0)) > MAX_CLOCK_SKEW_S):
                self.log(f"{n}: clock is {skew:+.1f} s from the controller's; no orders until it is synchronised"
                         if abs(skew) > MAX_CLOCK_SKEW_S else f"{n}: clock synchronised")
            s["skew"] = skew
            s["errors"] = [e.get("code") for e in msg.get("errors", [])]
            s.update(seen=time.monotonic(), safety=msg["safetyState"], x=msg["pose"]["x"], y=msg["pose"]["y"],
                     order=msg.get("orderId"), progress=msg.get("progress", 0.0), ts=max(s["ts"], ts))
            if s["conn"] == "unknown":
                s["conn"] = "online"
            if (lidar := distances(self.m.machines[n])) is not None:
                # What cannot be read is left out, and must not cost the rest of the message (a finished pass, say).
                with contextlib.suppress(KeyError, TypeError, ValueError):
                    self.things.report(n, msg["pose"], msg.get("lidar"), lidar[1],
                                       [(o["x"], o["y"]) for k, o in self.mstate.items() if k != n
                                        and o["x"] is not None], time.monotonic())
            # Only a report about the order this controller is waiting for counts; a state left over from an earlier
            # order must not complete or fail the current one.
            mine = n in self.inflight and msg.get("orderId") == self.order_of.get(n)
            failed = next((e for e in msg.get("errors", []) if e.get("code") == "orderFailed"), None)
            if mine and failed is not None:               # the machine cannot run it: do not wait for it
                self.abandon(n, f"machine could not run it: {failed.get('text') or 'no reason given'}",
                             cooldown=ORDER_RETRY_MIN)
            elif mine and msg.get("progress", 0) >= 1:
                self.machines[n].busy_until = self.t
                s["finished"] = ts
            elif mine or n not in self.inflight or self.machines[n].busy_until <= self.t:
                s["without"] = None
            elif s.get("without") is None:
                s["without"] = time.monotonic()
            elif time.monotonic() - s["without"] > ORDER_GONE_S:
                # The order never reached it, or it dropped the order and the message that said so was lost (the broker
                # was down, say). Without this the pass would be waited for for ever.
                self.abandon(n, "the machine does not have it")
        elif kind == "connection" and msg.get("machine") in self.mstate:
            n = msg["machine"]
            self.mstate[n]["conn"] = msg["connectionState"]
            if msg["connectionState"] != "online":
                self.log(f"{n}: {msg['connectionState']}")
                self.abandon(n, msg["connectionState"])
            else:
                self.log(f"{n}: online")
        elif kind == "detection":
            self.detection(msg)
        elif kind == "weather":
            self.rain = float(msg.get("rain", 0.0))
        elif kind == "delay":
            # Work stopped for a cause (`dirtlathe delay`): the site is stopped until a resume.
            if msg.get("active", True):
                cause = str(msg.get("cause") or "other")
                self.log(f"WORK STOPPED: {CAUSES.get(cause, cause)}" + (f" ({msg['note']})" if msg.get("note") else ""))
                self._open("delay", cause, str(msg.get("note") or ""), "delay")
            else:
                self._close("delay")
        elif kind == "obstacle":
            self.obstacle(msg)
        elif kind == "safety" and msg.get("command") == "resume":
            if self.live:
                check_resume(msg)                     # no machine takes an old one: here it lifted alarms unlooked at
            self.sensor_beat.clear()                      # a sensor's clock may have been set since: measured afresh
            self.people.pop(MORE_SENSORS, None)           # one sensor too many: a person has looked, and says go on
            self.people.pop(NO_NAME, None)                # and so for a message without a name
            if "delay" in self.open_stop:
                self.log("work resumed")
            self._close("delay")
        elif kind == "stockpile":
            # Fill tipped at a stockpile. A message the broker delivers twice must not be booked twice.
            key = (msg.get("headerId"), msg.get("timestamp"), msg.get("stockpile"))
            if key != self.last_delivery:
                self.last_delivery = key
                total = "holds" in msg
                name = str(msg.get("stockpile"))
                if not self.deliver(name, float(msg["holds" if total else "delivered"]), total,
                                    msg.get("measure") == "loose", msg.get("measure") == "mass"):
                    self.log(f"delivery ignored: no stockpile '{name}' in the program" if name not in self.stock
                             else f"delivery to '{name}' ignored: its amount could not be counted")
        elif kind == "density":
            self.density_test(msg)
        elif kind == "estop":
            pressed = msg.get("pressed") is not False       # as on the machines: only a clear release is one
            if pressed != self.estop:
                self.log("SITE E-STOP pressed" if pressed else "site e-stop released")
                if pressed:
                    self._open("estop", "e-stop", str(msg.get("reason") or ""), "estop")
                else:
                    self._close("estop")
            self.estop = pressed

    def density_test(self, msg: dict) -> None:
        """Book a density test (`dirtlathe density`), or take back a zone's last one. A message the broker delivers
        twice is booked once. One that cannot be read is said and books nothing."""
        key = (msg.get("headerId"), msg.get("timestamp"), msg.get("zone"))
        if key == self.last_test:
            return
        self.last_test = key
        name = str(msg.get("zone"))
        tests = self.density.get(name)
        if tests is None:
            self.log(f"density test ignored: no zone '{name}' in the program")
            return
        if msg.get("strike") is True:
            gone = tests.strike()
            self.log(f"zone {name}: " + (f"density test of {gone.share * 100:g} % taken back" if gone else
                                         "no density test to take back"))
            self.events += 1
            return
        x, y = msg.get("x"), msg.get("y")
        try:
            at = (float(x), float(y)) if x is not None and y is not None else None
            share = float(msg["percent"]) / 100
            good = tests.add(share, at)
        except (KeyError, TypeError, ValueError) as e:
            self.log(f"density test for zone '{name}' ignored: {e}")
            return
        where = f" at ({at[0]:g}, {at[1]:g})" if at else ""
        self.log(f"zone {name}: density test {share * 100:g} %{where}, " + ("passed" if good else
                 f"FAILED (the zone asks for {tests.target * 100:g} %): rework that ground and test it again there"))
        late = [n for n, t in self.m.tasks.items()
                if t.get("zone") == name and t["op"] == "compact" and self.done_at[n] is not None]
        if not good and late:
            # The planner does not reopen a task: what was built on the strength of it may already lie on top.
            self.log(f"zone {name}: {', '.join(late)} was already done when this test failed: nothing goes back to it "
                     "by itself. Stop the site (`dirtlathe delay`) if work above it must wait")
        self.events += 1

    def compaction(self, zone: str) -> float:
        """As the simulator's (where the roller has been), held down by the density tests that say otherwise."""
        rolled = super().compaction(zone)
        tests = self.density.get(zone)
        return rolled if tests is None else min(rolled, tests.cap())

    def detection(self, msg: dict) -> None:
        """Take in what a people sensor says: somebody at a place, nobody, or that it cannot tell.

        Only a message that can be read, and (on a real site) that came promptly, counts as hearing from the sensor.
        One that cannot be read is no reason to trust the sensor's last "nobody": it is taken as "cannot tell", a
        person everywhere, until a message that can be read comes. One that was held up on the way says what the
        sensor saw then: a person in it is still believed, a "nobody" is not, and neither makes the sensor heard
        from now. Its silence is then noticed as any other (`proximity`).
        """
        sensor = str(msg.get("sensor") or "")[:100]
        if not sensor:
            # Nobody knows whose word this is, so no later "clear" can take it back: a person everywhere until a
            # person's resume, as below. It was thrown away, and the last "nobody" went on being believed.
            if NO_NAME not in self.people:
                self.log("a people sensor's message without the sensor's name: treated as seeing a person everywhere, "
                         "until a resume")
            self.people[NO_NAME] = (0.0, 0.0, math.inf)
            return
        if sensor in (MORE_SENSORS, NO_NAME) or (
                sensor not in self.sensor_seen and sensor not in self.people and sensor not in self.expected
                and len(self.sensor_seen.keys() | self.people.keys()) >= MAX_SENSORS):
            # One name too many (`MAX_SENSORS`). Nothing is kept for it, so the memory stays as it is; and since what
            # it says cannot be kept either, it is taken as "cannot tell": a person everywhere, under one name for all
            # such sensors, until a person's resume. Too many sensors stop the site; they never go unheard. While
            # such a sensor goes on reporting, the site is stopped again after each resume: the sensors have to be
            # put right, or the controller started again, before work goes on. (A sensor that gives that one name as
            # its own is treated the same: its "clear" must not lift what the others said.)
            if MORE_SENSORS not in self.people:
                self.log(f"people sensor {sensor}: more than {MAX_SENSORS} sensors have reported, so this one is not "
                         "kept track of and is treated as seeing a person everywhere, until a resume")
            self.people[MORE_SENSORS] = (0.0, 0.0, math.inf)
            return
        try:
            what = msg["kind"]
            if what not in ("clear", "person", "unknown"):    # unknown: a sensor that cannot tell, or has failed
                raise ValueError(f"kind {str(what)[:40]!r}")
            where = None if what == "clear" else (float(msg["x"]), float(msg["y"]), float(msg.get("radius") or 0.0))
            if where is not None and not all(math.isfinite(v) for v in where):
                raise ValueError("a position that is not a number")
            if where is not None and where[2] < 0:
                # The radius is taken off the distance: one of -50 put a person beside the machine 50 ft away.
                raise ValueError("a radius below 0")
            # The time is read here too: with one that cannot be read the whole message was dropped, a person in it
            # included, and the sensor's last "nobody" went on being believed.
            stamp = wire.parse_ts(msg["timestamp"]) if msg.get("timestamp") else 0.0
        except (AttributeError, KeyError, OverflowError, TypeError, ValueError) as e:    # any of them: not to be read
            self.people[sensor] = (0.0, 0.0, math.inf)
            if sensor not in self.garbled:
                self.garbled.add(sensor)
                self.log(f"people sensor {sensor}: a message that cannot be read ({e}), treated as seeing a person "
                         "everywhere")
            return
        now = time.monotonic()
        if self.live and not self.sensor_beat.setdefault(sensor, Beat()).prompt(stamp, now, SENSOR_LATE_S):
            if where is not None and sensor not in self.garbled:
                # After one that cannot be read, "everywhere" stands until a prompt one comes: a person who was far
                # away some time ago took its place.
                # And with somebody seen already, which of the two places is right is not known: everywhere. The old one
                # took the place of a person beside the machine.
                self.people[sensor] = where if self.people.get(sensor, where) == where else (0.0, 0.0, math.inf)
            return
        self.garbled.discard(sensor)
        self.sensor_seen[sensor] = now
        if sensor in self.silent:
            self.silent.discard(sensor)
            self.log(f"people sensor {sensor}: reporting again")
        if where is None:
            self.people.pop(sensor, None)
        else:
            self.people[sensor] = where

    def step(self) -> bool:
        """One planning step. First withdraw any pass whose machine has been stopped or degraded for too long (not
        during a site e-stop, which holds every machine on purpose).
        """
        stopped_on_purpose = self.estop or "delay" in self.open_stop
        for n in list(self.inflight):
            since = self.mstate[n].get("unsafe_since")
            if since is not None and self.t - since > HELD_PASS_MIN and not stopped_on_purpose:
                self.abandon(n, f"machine not working safely for {HELD_PASS_MIN:.0f} min")
        before = (sum(v is not None for v in self.started.values()), sum(v is not None for v in self.done_at.values()))
        done = super().step()
        self._rule_stoppages()
        if before != (sum(v is not None for v in self.started.values()),
                      sum(v is not None for v in self.done_at.values())):
            self.events += 1                                 # a task started or finished
        return done

    def obstacle(self, msg: dict) -> None:
        """Something found in the ground. Work goes on if a machine here can move it; otherwise every machine is
        stopped (a site stop, as `dirtlathe delay`) and the stoppage is recorded, until a resume. See
        `dirtlathe.obstacle` for the rule. A size, a mass or a "can it be moved" that cannot be read is taken as one
        that no machine can move, and a place that cannot be read is left out. The stop is sent before anything is
        written down: a place given as text raised an error here first, and no stop went out at all."""
        from ..obstacle import Verdict, judge
        kind = str(msg.get("kind") or "other")[:40]
        size, mass, movable = msg.get("sizeM"), msg.get("massKg"), msg.get("movable")
        bad = [k for k, v in (("size", size), ("mass", mass)) if v is not None and not _amount(v)]
        if movable is not None and not isinstance(movable, bool):    # 0 is not "no": it was taken for one, and went on
            bad.append("whether it can be moved")
        v = Verdict(True, f"{kind}: the report cannot be read ({', '.join(bad)}), so it is taken as one that cannot be "
                          "moved", []) if bad else \
            judge(self.m.machines, kind, size, mass, movable, msg.get("machine"), self.working())
        x, y = (c if _finite(c) else None for c in (msg.get("x"), msg.get("y")))
        where = f" at ({x:.0f}, {y:.0f})" if x is not None and y is not None else ""
        note = v.why + where + (f"; {str(msg['note'])[:500]}" if msg.get("note") else "")
        if v.stop:
            self.bus.pub(wire.topic(self.m.site["name"], None, "safety"),
                         wire.safety(self.m.site["name"], int(time.time()), "stop", note[:200], ts=self.ts()), qos=1)
        self.finds.append({"time": self.ts(), "kind": kind, "stopped": v.stop, "note": note, "x": x, "y": y,
                           "sizeM": size if size is not None and _amount(size) else None})
        del self.finds[:-500]
        self.events += 1
        if not v.stop:
            self.log(f"found {note}")
            return
        self.log(f"WORK STOPPED: {note}")
        cause = "rock" if kind in ("rock", "geode", "boulder") else "material" if kind in ("material", "debris") \
            else "other"
        self._open("delay", cause, note, "obstacle")

    # -- the record of stoppages -------------------------------------------------------------------
    def _open(self, key: str, cause: str, note: str, source: str) -> None:
        """Begin a stoppage for one source, unless that source already has one open."""
        if key not in self.open_stop:
            s = Stoppage(cause, self.ts(), note=note, source=source)
            self.open_stop[key] = s
            self.stoppages.append(s)
            del self.stoppages[:-2000]                       # bounded: a flickering rule must not grow it for ever
            self.events += 1

    def _close(self, key: str) -> None:
        """End the open stoppage of one source, if it has one."""
        s = self.open_stop.pop(key, None)
        if s is not None:
            s.end = self.ts()
            self.events += 1

    def _rule_stoppages(self) -> None:
        """Rules that stop, hold or pause work, and the built-in hold on stale surveys, are stoppages while on."""
        on = {f"rule:{n}" for n, a in self.active_rules.items()
              if a and self.m.rules[n]["do"]["verb"] in ("stop", "hold", "pause")}
        if self.builtin_stale:
            on.add("rule:no recent survey")
        for key in on - set(self.open_stop):
            self._open(key, key, "", "rule")
        for key in [k for k in self.open_stop if k.startswith("rule:") and k not in on]:
            self._close(key)

    def task_progress(self) -> dict[str, float]:
        """How far along each task is, 0 to 1, from the latest survey.

        Cut and fill: the share of the earth to move, as first measured after the task started, that has been moved.
        Finish: the share of the zone within tolerance. Compaction: the share of the loose fill that is rolled. A task
        with no zone (a haul) counts as half done while under way.
        """
        out: dict[str, float] = {}
        for n, t in self.m.tasks.items():
            if self.done_at[n] is not None:
                out[n] = 1.0
                continue
            if self.started[n] is None or not self.has_survey:
                out[n] = 0.0
                continue
            zone = t.get("zone")
            if not zone:
                out[n] = 0.5
                continue
            r = self.residual(zone)
            tol = self.tolerance(zone)
            if t["op"] == "finish":
                out[n] = float((np.abs(r) <= tol).mean()) if r.size else 0.0
            elif t["op"] == "compact":
                out[n] = float(np.clip(1 - (self.density_target(zone) - self.compaction(zone)) / UNROLLED, 0, 1))
            else:
                # Earth still to move: how far each cell is beyond the tolerance (above it for a cut, below it for
                # a fill), summed. Progress is that against the same sum at the first survey after the task began,
                # so it starts at 0 and reaches 1 when no cell is out of tolerance.
                left = float(np.clip(r - tol if t["op"] == "cut" else -r - tol, 0, None).sum())
                first = self.work_at_start.setdefault(n, left)
                out[n] = float(np.clip(1 - left / first, 0, 1)) if first > 0 else 1.0
        return out

    def abandon(self, n: str, why: str, cooldown: float = 0.0) -> None:
        """Withdraw a pass that will not complete: its predicted effect never reaches the plan.
        The machine gets no new order for `cooldown` site minutes."""
        ps = self.inflight.pop(n, None)
        if ps is None:
            return
        # Take the pass's expected change back out of the plan.
        np.add.at(self.plan_dz.ravel(), ps.idx, -ps.dz_pred)
        np.add.at(self.plan_dloose.ravel(), ps.idx, -ps.dloose_pred)
        self.machines[n].busy_until = self.t
        self.mstate[n]["retry_at"] = self.t + cooldown
        self.abandoned += 1
        self.log(f"{n}: pass {self.order_of.get(n)} abandoned ({why}); the next survey shows what was done")

    def _books(self) -> list[np.ndarray]:
        """The planner's four per-cell books as flat views: predicted height, predicted loose fill, and the fill
        and the rolling expected since the last survey (what the soil factors are learned from).
        """
        return [a.ravel() for a in (self.pred, self.p_loose, self.dep_pred, self.loose_rolled_pred)]

    def _flags(self) -> list[np.ndarray]:
        """Flat views of the three flags that say what kind of work touched each cell since the last survey."""
        return [a.ravel() for a in (self.touched_dep, self.touched_comp, self.touched_other)]

    def _minutes(self, stamp: str) -> float:
        """A wire timestamp as site minutes since the start of the job."""
        return (wire.parse_ts(stamp) - self.clock.epoch) / 60.0

    def land(self, ps) -> None:
        """Book a finished pass into the plan, and remember what it changed, in case a survey taken before it finished
        arrives afterwards.
        """
        u = np.unique(ps.idx)
        books, flags = self._books(), self._flags()
        before = [b[u].copy() for b in books]
        was = [f[u].copy() for f in flags]
        for f in flags:                                   # cleared for a moment, to see which ones this pass sets
            f[u] = False
        landed = self.last_land
        super().land(ps)
        own = [f[u].copy() for f in flags]
        for f, w in zip(flags, was, strict=True):
            f[u] |= w
        fin = self.mstate[ps.machine]["finished"]
        if fin is not None:
            self.last_land = max(landed, fin)             # when the machine says it finished, not when we heard
        self.recent.append((self.t if fin is None else fin, u, [b[u] - b0 for b, b0 in zip(books, before, strict=True)],
                            own))
        # Bounded memory: an hour of passes, and never more than 256.
        self.recent = [r for r in self.recent if r[0] > self.t - 60.0][-256:]

    # -- the Context the program's conditions see --------------------------------------------
    def probe(self) -> None:
        """Take in the newest survey, if one is waiting.

        A scan shows the ground as it was when the scan was taken. Passes that finished after that moment are
        already in the plan but not in the scan, so they are lifted out of the plan while the survey is compared
        with it, and put back afterwards. Otherwise each would be counted twice, or read as an error in the soil
        model.
        """
        msg = self.terrain
        if msg is None:
            return
        if tuple(msg["shape"]) != (self.ny, self.nx) or not msg.get("data"):
            self.terrain = None
            self.log(f"terrain from {msg.get('probe')} ignored: shape {msg['shape']} is not the site grid")
            return
        scan_t = self._minutes(msg["timestamp"])
        if self.clock.speed == 1.0 and scan_t > self.t + MAX_CLOCK_SKEW_S / 60.0:
            # A scan cannot come from the future: the probe's clock is ahead. Using it would hide the passes
            # that finish between now and its timestamp.
            self.terrain = None
            self.log(f"terrain from {msg.get('probe')} ignored: stamped {(scan_t - self.t) * 60:.0f} s in the "
                     "future; synchronise the probe's clock")
            return
        # Wait until every machine with a pass in flight has reported a state at or after the scan,
        # so we know which passes the scan saw. A silent machine is not waited for long.
        waiting = [n for n in self.inflight if self.mstate[n]["ts"] < scan_t]
        if waiting and time.monotonic() - self.terrain_since < 2.0:
            return
        self.terrain = None
        late = [r for r in self.recent if r[0] > scan_t]          # in the plan, not yet in the scan
        books, flags = self._books(), self._flags()
        for _, u, deltas, _ in late:
            for b, d in zip(books, deltas, strict=True):
                b[u] -= d
            for f in flags:                               # their cells are left out of this comparison
                f[u] = False
        self.ingest_survey(wire.decode_heights(msg["data"], (self.ny, self.nx)).astype(float), msg["probe"],
                           taken=scan_t)
        # The survey closed the books on everything it saw. The late passes are still to be seen: put back what
        # each predicted, the expected fill and rolling included, or the next survey would find their effect on
        # the ground with nothing expected there and blame the soil factors.
        for _, u, deltas, own in late:
            for b, d in zip(books[:2], deltas[:2], strict=True):
                b[u] += d
            for b, d in zip(books[2:], deltas[2:], strict=True):
                b[u] = np.maximum(b[u] + d, 0.0)          # the survey zeroed these two; never leave one negative
            for f, v in zip(flags, own, strict=True):
                f[u] |= v

    def proximity(self, a: str, b: str) -> float:
        """The smallest distance in metres between any `a` and any `b`: `person` (`vehicle` counts the same), `machine`
        (every machine) or one machine by name. Infinite when there is nothing to measure between.

        Between machines it is the distance between their reported positions, not between their nearest edges, so a
        limit has to allow for their size. A machine that has fallen silent counts where it was last seen.

        A detection with a radius means "somewhere within this circle", so the distance counts from the edge of
        the circle nearest the machine: the cautious reading.

        A people sensor silent for 15 s (4 s on a site of real machines) counts as seeing a person everywhere
        (distance 0) until it reports again.
        """
        if not PEOPLE & {a, b}:
            return self._between(self._named(a), self._named(b))
        # The side that is not people. (`proximity(person, vehicle)`: the vehicles are the machines.)
        near = self._named(b if a in PEOPLE else a)
        now = time.monotonic()
        if self.live and not self.sensor_seen:
            # The program has a rule about people and nothing on this site looks for them. Going on would look like
            # protection and be none.
            if not self.blind:
                self.blind = True
                self.log("NO PEOPLE SENSOR has reported, and the program has a rule about people: the site is stopped. "
                         "Start `dirtlathe sense`, or take the rule out of the program if people are kept away "
                         "otherwise")
            return 0.0
        missing = self.expected - set(self.sensor_seen)
        for sensor in sorted(missing - self.awaited):
            self.log(f"people sensor {sensor}: expected and not reporting, treated as seeing a person everywhere")
        self.awaited = (self.awaited | missing) & self.expected
        if missing:
            return 0.0
        silent = {n for n, seen in self.sensor_seen.items() if now - seen > self.sensor_silent_s}
        for sensor in silent - self.silent:
            self.log(f"people sensor {sensor}: silent for {self.sensor_silent_s:.0f} s, treated as seeing a person "
                     "everywhere")
        self.silent |= silent
        if silent or any(r == math.inf for _, _, r in self.people.values()):
            return 0.0                               # a person who may be anywhere is near, wherever the machines are
        d = [max(0.0, math.hypot(px - s["x"], py - s["y"]) - r) for px, py, r in self.people.values()
             for n, s in self.mstate.items() if n in near and s["x"] is not None]
        return min(d) * self.u if d else math.inf

    def _named(self, subject: str) -> set[str]:
        """The machines a word of `proximity(a, b)` stands for: the one of that name, or all of them."""
        return {subject} if subject in self.mstate else set(self.mstate)

    def _between(self, one: set[str], other: set[str]) -> float:
        """The smallest distance between a machine of `one` and a different one of `other`, in metres."""
        at = {n: (s["x"], s["y"]) for n, s in self.mstate.items() if s["x"] is not None}
        d = [math.hypot(at[m][0] - at[n][0], at[m][1] - at[n][1])
             for m in one & at.keys() for n in other & at.keys() if m != n]
        return min(d) * self.u if d else math.inf

    def weather(self, kind: str) -> float:
        """The rain gauge's reading, in metres per second; other kinds of weather are not measured and read 0."""
        return self.rain if kind == "rain" else 0.0

    def apply_rules(self) -> dict[str, Any]:
        """The program's rules, plus the site e-stop, which stops everything whatever the program says."""
        eff = super().apply_rules()
        if self.live and time.monotonic() - self.stops_sent >= STOP_REPEAT_S:
            # A machine whose link was down when the rule came on never got its stop, and one that was resumed while
            # the rule still holds has to stop again.
            self.stops_sent = time.monotonic()
            for name, r in self.m.rules.items():
                if self.active_rules[name] and r["do"]["verb"] == "stop":
                    for mn in self.targets(r["do"].get("target")):
                        self.rule_action(mn, "stop", name)
        if self.estop or "delay" in self.open_stop:
            eff["stop"] = True
        return eff

    def rule_action(self, machine: str, verb: str, rule: str) -> None:
        """As the simulator's, except that on a live site a stop rule that clears restarts nothing. (A hold lets
        the pass in hand finish and only keeps new orders back, so its end stops and starts nothing by itself.)"""
        if self.live and verb == "resume" and self.m.rules[rule]["do"]["verb"] == "stop":
            self.log(f"{machine}: rule {rule} has cleared; it stays stopped until a person sends `dirtlathe resume`")
            return
        super().rule_action(machine, verb, rule)

    def working(self) -> set[str]:
        """The machines on site that could move something now: online, heard from within 3 s, and either "ok" or
        stopped only by the site (a stop, an e-stop, the heartbeat, a second controller). One stopped for its own reason
        (rolled over, a fault) or degraded (no RTK fix: it is given no orders) is not counted."""
        now = time.monotonic()
        site_stop = {"stop", "estop", "estopReset", "heartbeatLost", "twoControllers", "restartNeeded"}
        return {n for n, s in self.mstate.items()
                if s["conn"] == "online" and now - s["seen"] < STATE_TIMEOUT_S
                and (s["safety"] == "ok" or (s["safety"] == "stopped" and set(s.get("errors", [])) <= site_stop))}

    def machine_ready(self, name: str) -> bool:
        """May this machine be given an order? It must be online, heard from within 3 s, reporting "ok", not held by
        an e-stop, past any retry delay, and its clock must agree with the controller's.
        """
        s = self.mstate[name]
        fresh = time.monotonic() - s["seen"] < STATE_TIMEOUT_S
        return s["conn"] == "online" and fresh and s["safety"] == "ok" and not self.estop \
            and self.t >= s.get("retry_at", 0.0) and abs(s.get("skew", 0.0)) <= MAX_CLOCK_SKEW_S

    # -- reporting ---------------------------------------------------------------------------
    def status(self) -> dict:
        """The site status message: tasks, machines, active rules, survey age, what each stockpile holds, which
        fill tasks are short of earth, and the measured score. The dashboard and `dirtlathe status` show this.
        """
        return {
            "t": round(self.t, 3),
            "tasks": {n: {"started": _r3(self.started[n]), "done": _r3(self.done_at[n]), "passes": self.task_passes[n]}
                      for n in self.m.tasks},
            "machines": {n: {"conn": s["conn"], "safety": s["safety"], "ready": self.machine_ready(n),
                             "clock_skew_s": round(s.get("skew", 0.0), 2),
                             "order": self.order_of.get(n) if n in self.inflight else None}
                         for n, s in self.mstate.items()},
            "rules": [n for n, on in self.active_rules.items() if on]
            + (["stale-data hold"] if self.builtin_stale else []),
            "estop": self.estop, "replans": self.replan_count, "surveys": self.probe_count,
            "probe_age_min": round(self.t - self.last_probe, 2) if self.has_survey else None,
            "abandoned": self.abandoned,
            "soil": {"swell": round(self.est_swell, 3), "keep": round(self.est_keep, 3)},
            "stockpiles": {n: round(v * self.u ** 3, 2) for n, v in self.stock.items()},
            "fill": self.fill_short(),
            "measured": self._measured(),
            # Only the zones where a density is asked for or was tested. `tests` 0: rolled, and no density known.
            "density": {n: t.summary() for n, t in self.density.items()
                        if t.taken or t.need or self.m.zones[n].get("compaction")},
            "stopped": [{"cause": s.cause, "label": s.label, "note": s.note, "since": s.start}
                        for s in self.open_stop.values()],
            "finds": self.finds[-40:], "by_hand": self.by_hand,
            "done": all(v is not None for v in self.done_at.values()),
        }

    def _measured(self) -> dict:
        """Per finish zone, the percentage of cells within tolerance according to the latest survey."""
        out = {}
        for n, z in self.m.zones.items():
            if z.get("role") == "finish" and self.grid.masks.get(n) is not None and self.has_survey:
                mk = self.mask(n)                    # without the cells of an exclusion in it, which no work may touch
                if not mk.any():
                    continue
                tol = float(z["tolerance"].to(self.unit)) if z.get("tolerance") else 0.1
                out[n] = round(100 * float((np.abs(self.meas - self.design)[mk] <= tol).mean()), 2)
        return out

    def report(self) -> dict[str, Any]:
        """The final report, as the simulator's but without the things only a simulated world can know."""
        r = super().report()
        r.pop("true_ground", None)           # the controller cannot know the truth; the world reports it
        r.pop("ledger_error", None)
        r["abandoned_passes"] = self.abandoned
        r["density"] = self.status()["density"]
        return r


class StatusFiles:
    """The schedule files a run keeps current in a folder (see `dirtlathe.schedule`).

    They are written at once when a task starts or finishes or a stoppage begins or ends, and every `every_s`
    seconds otherwise, so progress and forecasts stay fresh. The baseline (the planned dates) comes from the program
    run in the simulator: it is computed in a child process, so planning is never slowed, and kept in the folder for
    the next run of the same program. A run that restarts keeps what the files already say: the actual starts and
    finishes and the stoppages of the run before.

    With `background` the files are built and written by a thread of their own. With thousands of stoppages on record
    one save takes a tenth of a second and more, on a slow disk much more, and it used to be made in the controller's
    loop, between two heartbeats, which the machines allow 0.8 s for. The loop now only copies what a save needs
    (`snapshot`) and hands it over. Every save is the whole schedule, so of two that wait only the newer is made: none
    is written out of order, and the newest is never lost. A save that fails (a full disk) is reported by `failure`
    and ends nothing.
    """
    def __init__(self, folder: str, program: str, model: Model, every_s: float = 60.0, background: bool = False):
        """`program` is the path of the site program (for the baseline's child process and cache key)."""
        from ..schedule import program_key
        self.background = background
        self.failed: str | None = None                # why the last save failed, until `failure` has told of it
        self.taken = self.saved = 0                   # snapshots numbered as they are taken; the newest one written
        self.waiting: dict[str, Any] | None = None    # the snapshot the saving thread has still to write
        self.wake = threading.Condition()             # guards `waiting`, `ending`, `failed` and `saver`
        self.saving = threading.Lock()                # held while files are written: one save at a time
        self.ending = False                           # the saving thread is to end
        self.saver: threading.Thread | None = None
        self.folder, self.program, self.every_s = folder, program, every_s
        os.makedirs(folder, exist_ok=True)
        self.site = model.site["name"]
        self.key = program_key(program, model)
        self.cache = os.path.join(folder, f".baseline-{self.key}.json")
        self.baseline: dict[str, tuple[float, float]] | None = None
        self.child: subprocess.Popen | None = None
        self.last_write, self.last_events = 0.0, -1
        self.prior = self._prior()
        if not self._load():
            self.child = subprocess.Popen([sys.executable, "-m", "dirtlathe.cli", "schedule", program, "-o", folder,
                                           "--baseline-only"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                          stdin=subprocess.DEVNULL)

    def _load(self) -> bool:
        """Read the cached baseline, if there is one for this program."""
        try:
            with open(self.cache, encoding="utf-8") as f:
                self.baseline = {k: (float(v[0]), float(v[1])) for k, v in json.load(f).items()}
            return True
        except (OSError, ValueError, TypeError, IndexError):
            return False

    def _prior(self) -> dict[str, Any]:
        """What the files of an earlier run of this program said, for a controller that restarted mid-job."""
        try:
            with open(os.path.join(self.folder, f"{self.site}.json"), encoding="utf-8") as f:
                doc = json.load(f)
            return doc if doc.get("key") == self.key else {}
        except (OSError, ValueError):
            return {}

    def update(self, ctl: Controller, force: bool = False) -> bool:
        """Write the files if something happened or it is time, or with `background` hand them to the saving thread.
        Returns whether they were written or handed over. A save that fails does not raise here: a schedule that
        cannot be written must not end the program that stops the machines (see `failure`)."""
        if self.child is not None and self.child.poll() is not None:
            self.child.wait()
            self.child = None
            self._load()
            force = True
        now = time.time()
        if not (force or ctl.events != self.last_events or now - self.last_write >= self.every_s):
            return False
        self.last_write, self.last_events = now, ctl.events
        snap = self.snapshot(ctl)
        if self.background:
            self._hand(snap)
            return True
        try:
            self._save(snap)
        except (OSError, ValueError) as e:
            with self.wake:
                self.failed = repr(e)
        return True

    def _hand(self, snap: dict[str, Any]) -> None:
        """Give the saving thread a snapshot to write, starting the thread if there is none yet."""
        with self.wake:
            self.waiting = snap                       # one that still waited is older, and is given up for this one
            if self.saver is None:
                self.saver = threading.Thread(target=self._saves, name="dirtlathe-schedule-files", daemon=True)
                self.saver.start()
            self.wake.notify()

    def last(self, ctl: Controller, timeout: float = CHILD_EXIT_S) -> bool:
        """The last word, as the run ends: how it ended. Returns whether it was written.

        With `background` it goes through the saving thread as every other save does, and is waited for no longer
        than `timeout`. Written from here it would wait without limit for a save that is stuck on a dead disk (and then
        be stuck on it too), and the controller would never get as far as closing its broker connection."""
        if not self.background:
            try:
                self.write(ctl)
            except (OSError, ValueError):
                return False
            return True
        snap = self.snapshot(ctl)
        self._hand(snap)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.wake:
                if self.failed is not None:
                    return False
            if self.saved >= snap["number"]:
                return True
            time.sleep(0.01)
        return False

    def failure(self) -> str | None:
        """Why the last save failed, once: None if none has since it was last asked. The saving thread prints nothing
        itself, so that every line of the log comes from the controller's own thread."""
        with self.wake:
            failed, self.failed = self.failed, None
        return failed

    def _saves(self) -> None:
        """The saving thread: write the snapshot that waits, then wait for the next, until told to end. Nothing here
        may end the thread but `close`: a save that fails, for whatever reason, is kept for `failure`."""
        while True:
            with self.wake:
                while self.waiting is None and not self.ending:
                    self.wake.wait()
                if self.ending:
                    return                            # one that still waits is left: `write` has the last word
                snap, self.waiting = self.waiting, None
            try:
                if snap is not None:
                    self._save(snap)
            except Exception as e:                    # anything at all: see above, the thread goes on
                with self.wake:
                    self.failed = repr(e)

    def snapshot(self, ctl: Controller) -> dict[str, Any]:
        """Everything a save needs from the controller, copied, so that the files can be written while the controller
        goes on. The stoppages are copied one by one: the one that is open is changed when it ends."""
        with self.wake:
            self.taken += 1
            number = self.taken
        state = "finished" if all(v is not None for v in ctl.done_at.values()) else \
            "stopped" if ctl.open_stop and any(k in ("delay", "estop") for k in ctl.open_stop) else "working"
        return {"number": number, "model": ctl.m, "epoch": ctl.start_epoch, "now": ctl.ts(),
                "started": dict(ctl.started), "done": dict(ctl.done_at), "progress": ctl.task_progress(),
                "stoppages": [replace(s) for s in ctl.stoppages], "state": state,
                "finds": [dict(f) for f in ctl.finds], "baseline": self.baseline}

    def write(self, ctl: Controller) -> None:
        """Build the schedule from the controller (merged with an earlier run's record) and write every file, now and
        on the caller's thread. Raises OSError if they cannot be written."""
        self._save(self.snapshot(ctl))

    def _save(self, snap: dict[str, Any]) -> None:
        """Write every file from one snapshot. One save at a time, and never an older one after a newer one: the last
        word at the end of a run (`write`) may come while the saving thread still holds the one before it."""
        from .. import schedule as sch
        with self.saving:
            if snap["number"] < self.saved:
                return
            e0 = snap["epoch"]
            started, done = snap["started"], snap["done"]
            stops = snap["stoppages"]
            for t in self.prior.get("tasks", []):          # an earlier run of this program: keep what it recorded
                n = t["name"]
                if n in started and t.get("actual_start") is not None:
                    was = (t["actual_start"] - e0) / 60
                    before = started[n]                    # read once, so that its type is narrowed
                    started[n] = was if before is None else min(before, was)
                if n in done and done[n] is None and t.get("actual_finish") is not None:
                    done[n] = (t["actual_finish"] - e0) / 60
            known = {(s.cause, s.start) for s in stops}
            stops = [sch.Stoppage(s["cause"], s["start"], s["end"] if s["end"] is not None else snap["now"], s["note"],
                                  s["source"]) for s in self.prior.get("stoppages", [])
                     if (s["cause"], s["start"]) not in known] + stops
            s = sch.build(snap["model"], e0, snap["now"], started, done, snap["progress"], snap["baseline"], stops,
                          snap["state"])
            sch.write_all(s, self.folder)
            # The JSON also carries the program key, so a restarted controller knows the record is its own.
            path = os.path.join(self.folder, f"{self.site}.json")
            with open(path, encoding="utf-8") as f:
                doc = json.load(f)
            doc["key"] = self.key
            doc["finds"] = self.prior.get("finds", [])[-500:] + [f for f in snap["finds"]
                                                                 if f not in self.prior.get("finds", [])]
            with open(path + ".part", "w", encoding="utf-8") as f:
                json.dump(doc, f, indent=1)
            os.replace(path + ".part", path)
            self.saved = snap["number"]

    def close(self) -> None:
        """Stop the baseline's child process if it is still running, and do not leave before it is gone.

        It is asked to end (SIGTERM) and given `CHILD_EXIT_S` seconds. The command line turns that signal into an
        ordinary exit, which a child deep in a long calculation may not get round to; waiting for it without a limit
        would hang the controller on its way out, with its broker connection (and so its last word to the
        machines) never closed. So after that it is killed, which nothing can ignore, and waited for again: the
        process is always reaped, never left behind as a zombie."""
        # The saving thread first, if there is one: it is told to end and given as long. It is a daemon thread, so one
        # stuck in a write to a dead disk does not keep the program from ending. (Looked up with `getattr`: this is
        # also called on an object that was never set up.)
        saver = getattr(self, "saver", None)
        if saver is not None:
            with self.wake:
                self.ending = True
                self.wake.notify()
            saver.join(CHILD_EXIT_S)
            self.saver = None
        child, self.child = self.child, None
        if child is None:
            return
        child.terminate()
        try:
            child.wait(CHILD_EXIT_S)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()                             # a killed process is gone at once; this only collects it


def run_controller(model: Model, base_dir: str, broker: str, record: str | None = None,
                   max_minutes: float = 48 * 60, wait_for_clock: bool = True, status_dir: str | None = None,
                   program: str | None = None, expect_sensors: tuple[str, ...] = ()) -> dict:
    """Run a site from its dirtlathe program until every task is done or `max_minutes` pass, and return the report.

    Each loop: take in the messages that have arrived, do one planning step, send the safety heartbeat that
    machines must keep hearing (every 0.2 s), and publish the site status. `wait_for_clock=False` is for a real
    site, where site time is simply the time of day. With `status_dir` (and the `program` path) the schedule files
    are kept current there (see `StatusFiles`). `expect_sensors`: people sensors that must report (see `Controller`).
    """
    site = model.site["name"]
    bus = Bus(broker, f"dirtlathe-controller-{site}").start([f"dirtlathe/v0/{site}/#", f"sim/{site}/clock"])
    logs: deque[str] = deque(maxlen=REPORT_LOG_LINES)
    printed = 0

    def log(s: str) -> None:
        """Print a log line at once, and keep the latest for the report."""
        nonlocal printed
        # Output sent to a file on a full disk, or to a pipe whose reader has gone, cannot be printed. That must not
        # end the controller: the line is still kept for the report, and the next one is tried again.
        with contextlib.suppress(OSError, ValueError):
            print(s, flush=True)
        logs.append(s)
        printed += 1
    ctl: Controller | None = None
    files: StatusFiles | None = None
    last_hb = last_status = -1.0e9
    hb_seq, me = 0, wire.new_sender(model.digest)    # who the heartbeat is from: this run, and no other
    try:                                             # from here on, whatever goes wrong, all that is open is closed
        clock = Clock()
        if wait_for_clock:                               # a simulated site publishes its clock; a real one does not
            from .bus import wait_clock
            clock = wait_clock(bus, site, timeout=5.0)
        ctl = Controller(model, base_dir, bus, clock, record, log, max_minutes, live=not wait_for_clock,
                         expect_sensors=expect_sensors)
        files = StatusFiles(status_dir, program or "", model, background=True) if status_dir and program else None
        files_failed: str | None = None              # the failure of the schedule files last told of
        while True:
            msgs = bus.drain(0.002)
            ctl.t = clock.minutes()                  # messages are handled, and logged, at the current time
            for topic, msg in msgs:
                with tolerant(topic):
                    if topic.startswith(f"dirtlathe/v0/{site}/"):
                        ctl.handle(topic, msg)
            ctl.t = clock.minutes()
            done = ctl.step()
            now = time.monotonic()                   # not the time of day, which can be set back
            if now - last_hb >= HEARTBEAT_EVERY_S:   # five a second; the spec asks for at least two
                last_hb, hb_seq = now, hb_seq + 1
                bus.pub(wire.topic(site, None, "safety"), wire.safety(site, hb_seq, ts=ctl.ts(), sender=me))
            if now - last_status >= 1.0 or done:
                last_status, ctl.status_seq = now, ctl.status_seq + 1
                bus.pub(wire.topic(site, None, "status"), wire.status(site, ctl.status_seq, ctl.status(), ctl.ts()),
                        retain=True)
                if files is not None:
                    files.update(ctl, force=done)
                    why = files.failure()
                    if why is not None and why != files_failed:      # said once, not every second it goes on
                        ctl.log(f"THE SCHEDULE FILES CANNOT BE WRITTEN ({why}): the site goes on without them")
                    files_failed = why if why is not None else files_failed
            if done or ctl.t >= max_minutes:
                ctl.log("all tasks done" if done else "time limit reached")
                break
            # Sleep for what is left of one planning step (`dt` site minutes of wall time), but never for long.
            time.sleep(max(0.002, min(clock.wall(ctl.dt), MAX_SLEEP_S) - (time.monotonic() - now)))
        rep = ctl.report()
        rep["log"] = list(logs)
        rep["log_lines"] = printed                   # how many were printed; the report has the last 1000
        return rep
    finally:
        if files is not None and ctl is not None:
            files.last(ctl)                          # the last word: how the run ended
            files.close()
        if ctl is not None and ctl.record is not None:
            with contextlib.suppress(OSError, ValueError):     # what it still held may not fit on a full disk
                ctl.record.close()
        time.sleep(0.2)
        bus.stop()
