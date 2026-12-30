"""The part every vehicle bridge shares: dirtlathe Wire in, a vehicle protocol out.

A bridge makes a real (or protocol-simulated) vehicle a dirtlathe machine. This
loop owns the Wire side and the safety rules, so they are the same for every
protocol and the same as the simulated machines:

* an order becomes the same path the simulated machine drives (`MachineSim.take`);
* `stop`, site stop, no safety heartbeat for 0.8 s on a real machine (2 s on a
  simulated site), or a bad GNSS fix pause the vehicle; `resume` lets it go on;
  e-stop calls the adapter's hardest stop;
* on a real machine (not `sim_world`), whatever stopped it keeps it stopped until a person's `resume`: a fault
  that has gone, a link that is back or this program starting again never moves it. After losing the controller
  it also drops its order;
* an order is refused, and a moving machine stopped, by the checks in `guard.py`: work area, exclusion zones, sane
  numbers, a position that jumps, a machine that does not do what it is told;
* with no order to run, the vehicle is told to hold every cycle, so one left running is caught;
* a vehicle a person drives by hand during an order stays stopped after they hand it back, until `resume`;
* a pass is reported done (1.0) only when the vehicle has finished it and, on a
  simulated site, the world has applied it;
* a vehicle that cannot work (link lost, its own e-stop, manual mode, a fatal
  error) reports a `fault` code; the bridge holds it and reports `stopped`;
* a vehicle that cannot carry out *this order* (it refused it, navigation
  aborted, the target is out of reach) reports an `order_error`. The bridge
  holds the vehicle, reports `orderFailed` once and drops the order, so the
  controller withdraws the pass and the machine is free for the next one.

An adapter supplies the protocol: `poll()`, `pose` (site x, y, heading),
`fix_ok`, `fix_name`, `fault`, `order_error`, `blocked`, `start(path, order, max_speed_ms)`,
`pause(on)`, `estop()`, `fraction()`, `done()`, `close()`.

A vehicle with a blade and nobody aboard can also be given the blade to hold (`blade`, see `blade.py`): the
bridge then listens to the site's surveys and moves the blade's actuator every cycle.
"""
from __future__ import annotations

import sys
import time
from collections import deque
from typing import Any, Protocol

from .. import wire
from ..checker import Model
from .blade import Blade, Grader
from .bus import Bus, Clock, Kept, tolerant, wait_clock
from .guard import EMERGENCY_STOPPED, NOT_STOPPING, Guard
from .machine import STATE_EVERY_S, MachineSim

# The most messages kept for later while the adapter is busy with its vehicle (a mission upload takes up to 10 s, and
# a flood on the broker can deliver thousands in that time). Stops are never among them: they are acted on at once.
# What is kept is orders, surveys and the simulated world's answers, of which only the newest matter, so past the
# limit the oldest go.
MAX_LATER = 1000
# How long a real machine's bridge listens, once its subscriptions are confirmed, to what the broker has kept (a pressed
# e-stop above all) before it touches the vehicle.
RETAINED_S = 0.3
# A bridge reports its machine's state four times a second. Before a real machine's vehicle is connected to, this long
# is listened for one that is already doing so (`other_bridge`): two bridges on one autopilot both send it the
# heartbeat its engine's watchdog waits for, so that when one of them crashes the other keeps the engine running, and
# each undoes the other's commands.
OTHER_BRIDGE_S = 1.0
# Told to stop and not seen to stand, with no position to see it by, for this long: the engine is cut. Two seconds is
# what a stop is given altogether (docs/SAFETY.md). A machine that cannot be seen is not known to have stopped.
# For judging its watchdog's silence, the vehicle counts as heard for this long after its last heartbeat (one a second).
WATCHDOG_LINK_S = 1.5
BLIND_S = 2.0


class Adapter(Protocol):
    """What a vehicle protocol must provide to be driven by `run_bridge`.

    The MAVLink, VDA 5050 and OPERA modules each implement it.
    """
    pose: tuple[float, float, float] | None
    """(x, y, heading) in site coordinates and radians, or None until the vehicle has reported one."""

    @property
    def fix_ok(self) -> bool:
        """Whether its position is good enough to work by (RTK fixed, localized, ...)."""
        ...

    @property
    def fix_name(self) -> str:
        """The position quality in words, for the error text."""
        ...

    @property
    def fault(self) -> str | None:
        """Why the vehicle cannot work at all right now (link lost, its own e-stop, ...), or None."""
        ...

    @property
    def order_error(self) -> str | None:
        """Why it cannot carry out the current order (refused, navigation failed, ...), or None."""
        ...

    @property
    def blocked(self) -> str | None:
        """Why the vehicle's own protection is holding it for now (an obstacle ahead), or None.

        The bridge reports it and leaves the vehicle alone, since it carries on by itself.
        """
        ...

    def poll(self) -> None:
        """Read whatever the vehicle has sent; called every cycle."""
        ...

    def start(self, path: list[tuple[float, float]], order: dict, max_speed_ms: float | None) -> None:
        """Take a new order; the vehicle must not move until `pause(False)`."""
        ...

    def pause(self, on: bool) -> None:
        """Hold the vehicle (True) or let it work (False); called every cycle, so it must be cheap."""
        ...

    def estop(self) -> None:
        """The hardest stop the protocol offers."""
        ...

    def fraction(self) -> float:
        """Share of the current order done, 0-1."""
        ...

    def done(self) -> bool:
        """Whether the vehicle has finished the current order."""
        ...

    def close(self) -> None:
        """Release the vehicle connection."""
        ...


def other_bridge(site: str, name: str, broker: str, listen_s: float = OTHER_BRIDGE_S) -> None:
    """Raise ValueError if a bridge already reports for machine `name` of `site` on this broker.

    Called before the vehicle is connected to, because connecting is not harmless: it puts the vehicle in HOLD and
    switches the engine's relay off, which would stop the machine of the bridge that is already running. It listens
    on a connection of its own, which says nothing and leaves no last will: the machine's own connection would, on
    its way out, tell the site that the machine had gone offline. A report the broker had kept is nobody's now.
    The secured broker lets a machine read its own state from 0.0.19 on (`broker.MACHINE_ACL`); one set up by an
    older version delivers nothing here, and the second bridge is then not found: set the broker up again."""
    mine = wire.topic(site, name, "state")
    bus = Bus(broker, f"dirtlathe-{name}-first-{int(time.time() * 1000) % 100_000_000}").start([mine])
    try:
        end = time.monotonic() + listen_s
        while (left := end - time.monotonic()) > 0:
            if any(topic == mine and not isinstance(msg, Kept) for topic, msg in bus.drain(left)):
                raise ValueError(f"another bridge already reports for machine {name!r} on this broker: two on one "
                                 "vehicle would each keep its engine running when the other crashed. Stop it first. "
                                 "The vehicle has not been touched")
    finally:
        bus.stop()


def run_bridge(model: Model, name: str, broker: str, adapter: Adapter, sim_world: bool = False,
               max_wall_s: float | None = None, blade: tuple[Blade, Grader] | None = None,
               margin_m: float = 10.0) -> MachineSim:
    """Run until the simulated site ends, `max_wall_s` passes, or the process is stopped.

    `blade` is a blade to hold to the next-pass surface and the vehicle interface that moves it (normally the
    adapter itself). `margin_m` is the turning room around the work area, metres.

    An adapter may also have: `urgent`, a function it calls while it waits for its vehicle, which handles stops that
    arrive meanwhile and returns True when it should give up waiting; `measured_motion` (its position comes many
    times a second, so the machine's movement is judged); `plans_around` (the vehicle finds its own way round
    exclusion zones); `can_drive` (it is armed or its engine may be running); `pose_at` (when `pose` was reported, on
    the monotonic clock); `position_known` (its position is measured, not guessed); `in_auto` (the vehicle has been
    seen driving the mission it was given: one that does not move, and never was, is reported as refusing to start);
    `lidar` (a `lidar.Lidar`: what a lidar on the machine shows; the adapter's `fault` and its speed go by it).
    """
    if name not in model.machines:
        adapter.close()
        raise ValueError(f"no machine named {name!r}")
    real = not sim_world
    ms = MachineSim(model, name, broker, (0.0, 0.0), human_restart=real)
    guard = Guard(model, name, margin_m, strict=getattr(adapter, "measured_motion", False)) if real else None
    if guard is not None and guard.inside is None:
        adapter.close()
        raise ValueError("the program names no area (site boundary, zone or stockpile), so nothing would keep the "
                         "machine on the site: give the site a boundary")
    if real and model.machines[name].get("lidar_stop") is not None and getattr(adapter, "lidar", None) is None:
        adapter.close()
        raise ValueError(f"the program says machine {name!r} has a lidar (lidar_stop), and this bridge cannot read "
                         "one, so nothing would stop the machine for what it sees. Only `dirtlathe mavlink` reads it; "
                         "without it, take lidar_stop out of the program")
    bus: Bus | None = None
    try:                                     # the vehicle is held and closed on every way out
        bus = ms.connect((wire.topic(ms.site, None, "terrain"),) if blade else ())
        clock = wait_clock(bus, ms.site) if sim_world else Clock(time.time())
        started, last_state = time.monotonic(), -1.0e9
        # Messages that arrived while the adapter was busy with its vehicle, oldest first. Bounded: a deque of at
        # most `MAX_LATER` drops its oldest by itself, and the loop below empties it on every pass.
        later: deque[tuple[str, Any]] = deque(maxlen=MAX_LATER)
        later_lost = 0                           # how many it has dropped, to say so once per busy spell
        go = False                               # the vehicle was told to drive
        escalated = False                        # it did not stop when told, and has been given the hardest stop

        def check(driving: bool) -> None:
            """Look at the machine, and remember anything that must stop it."""
            nonlocal escalated
            if guard is None:
                return
            fault = adapter.fault
            seen = guard.look(adapter.pose, driving, fault == "vehicleManualMode", getattr(adapter, "can_drive", True),
                              adapter.fix_ok, getattr(adapter, "position_known", True),
                              at=getattr(adapter, "pose_at", None))
            if seen == "vehicleNotMoving" and not getattr(adapter, "in_auto", True):
                seen = "vehicleRefusesToStart"       # it was never under way: the autopilot's own words say why
            if seen == NOT_STOPPING and not escalated:
                escalated = True
                print(f"dirtlathe: {name}: STILL MOVING after it was told to stop: emergency stop", file=sys.stderr,
                      flush=True)
                adapter.estop()
            if fault == "vehicleRolledOver" and not escalated:
                # On its side: levers in neutral are not enough. The engine is cut, for fire and for whoever comes to
                # help; without a kill relay the vehicle is at least disarmed.
                escalated = True
                print(f"dirtlathe: {name}: ROLLED OVER: emergency stop", file=sys.stderr, flush=True)
                adapter.estop()
            if fault == "killWatchdogLost" and not escalated and getattr(adapter, "relay_on", False) \
                    and time.monotonic() - getattr(adapter, "last_hb", time.monotonic()) < WATCHDOG_LINK_S:
                # The script on the autopilot that cuts the engine when this bridge dies has not been heard for
                # seconds. One that fails in its own protected calls drops the relay itself; one that ArduPilot has
                # taken away (out of memory, an error outside those calls) drops nothing, and the engine then ran
                # on, held, with nothing left to stop it if this bridge crashed next. Without its watchdog the
                # engine does not run: the hardest stop. Only where there is something to cut: with the relay not yet
                # on (the bridge has just started and waits to hear the script) an e-stop would only keep it from
                # ever going on. And only while the vehicle itself is heard: when the whole link has gone quiet the
                # script's word is missed half a second before the vehicle's is, and that case has its own rule
                # below, which leaves a machine that stands its engine.
                escalated = True
                print(f"dirtlathe: {name}: THE ENGINE'S WATCHDOG IS NOT HEARD: emergency stop", file=sys.stderr,
                      flush=True)
                adapter.estop()
            if fault == "vehicleLinkLost" and guard.strict and not guard.standing and not escalated:
                # Nothing has been heard from the vehicle for seconds, and when it was last seen it was driving, or
                # had been told to stop and was not yet standing. Whether it has stopped cannot be known, and this
                # bridge's own heartbeat keeps the engine's relay on all the while: so the hardest stop, which the
                # vehicle may still hear. One that was seen standing before it fell silent is left as it is.
                escalated = True
                print(f"dirtlathe: {name}: NOT HEARD FROM, and not seen to stand: emergency stop", file=sys.stderr,
                      flush=True)
                adapter.estop()
            if guard.strict and not escalated and not guard.standing and guard.blind_at is not None \
                    and getattr(adapter, "can_drive", True) and time.monotonic() - guard.blind_at > BLIND_S:
                # It was told to stop (or lost its position while it drove, which stops it), and for `BLIND_S` there
                # has been no position to see it stand by. The vehicle is still heard from, so the case above does
                # not arise; but a lever that is stuck would go unseen for as long as the position stayed away, with
                # the engine running. The cost is known: a receiver that drops out while the machine drives cuts the
                # engine, and bridge and engine are started again.
                escalated = True
                print(f"dirtlathe: {name}: NO POSITION for {BLIND_S:g} s, and not seen to stand: emergency stop",
                      file=sys.stderr, flush=True)
                adapter.estop()
            ms.gnss_bad = not adapter.fix_ok
            if fault == EMERGENCY_STOPPED and (ms.trip is not None or ms.stop_reason() is not None):
                fault = None                         # what led to the e-stop is the cause to tell of, while it is known
            if ms.watch(fault or seen or (blade[0].fault if blade is not None else None)):
                print(f"dirtlathe: {name}: stopped ({ms.trip}); it needs `dirtlathe resume`", file=sys.stderr,
                      flush=True)

        def command(topic: str, msg: dict) -> bool:
            """Act on a stop, resume, heartbeat or e-stop message; False if it is something else."""
            kind = topic.rsplit("/", 1)[-1]
            if kind not in ("instantAction", "safety", "estop"):
                return False
            with tolerant(topic):
                ms.control(kind, msg, adapter.estop)
            return True

        def urgent() -> bool:
            """For an adapter that is waiting for its vehicle (a mission upload takes seconds): act on stops at once,
            keep everything else for later, and say whether the wait should end."""
            nonlocal later_lost
            assert bus is not None
            for m in bus.drain():
                if not command(*m):              # a stop, resume, heartbeat or e-stop has been acted on already
                    later_lost += len(later) == later.maxlen       # full: appending drops the oldest
                    later.append(m)
            check(False)
            # Also when the look just now gave the hardest stop: the wait has to end, so that the e-stop is sent again
            # until the vehicle confirms it and the machine's state says so. It went on for up to ten seconds, with a
            # relay-off that was lost on the way not sent again.
            return ms.stop_reason() is not None or escalated

        if hasattr(adapter, "urgent"):
            adapter.urgent = urgent
        if real:
            # What the broker has kept comes first, before the vehicle is touched: a site e-stop that is pressed
            # (it is retained) must be in force before the first `poll`, which switches the engine's relay on. `connect`
            # has waited until the broker confirmed the subscriptions, so what it kept is on its way. The whole time is
            # listened out: `drain` returns with the first message, and the e-stop need not be the first.
            end = time.monotonic() + RETAINED_S
            while (left := end - time.monotonic()) > 0:
                for m in bus.drain(left):
                    if not command(*m):
                        later.append(m)
        while max_wall_s is None or time.monotonic() - started < max_wall_s:
            adapter.poll()
            ms.gnss_bad = not adapter.fix_ok
            t = clock.minutes()
            dropped: str | None = None               # why the current order is given up, apart from the vehicle
            if later_lost:
                print(f"dirtlathe: {name}: {later_lost} message(s) dropped while the vehicle was being given an order "
                      f"(more than {MAX_LATER} arrived meanwhile); stops were all acted on", file=sys.stderr,
                      flush=True)
                later_lost = 0
            batch = [*later, *bus.drain(0.0 if later else 0.02)]
            later.clear()                            # emptied in place: `urgent` holds this same deque
            # Stops first: an order takes time to pass to the vehicle, and a stop behind it must not wait for that.
            batch = [m for m in batch if not command(*m)]
            for topic, msg in batch:
                with tolerant(topic):
                    kind = topic.rsplit("/", 1)[-1]
                    if topic == f"sim/{ms.site}/end":
                        return ms
                    if kind == "order" and real and isinstance(msg, Kept):
                        # No program of dirtlathe has the broker keep an order. One that was kept comes from an
                        # earlier day or from somewhere else, and would wait here for the next resume.
                        print(f"dirtlathe: {name}: an order the broker had kept is not taken "
                              f"({str(msg.get('orderId'))[:60]})", file=sys.stderr, flush=True)
                    elif kind == "order" and ms.is_new(msg):
                        go = False                   # nothing has been told to drive on this order yet
                        if adapter.pose is not None:
                            # Its path starts from here. Until the first state message the machine was taken to be at
                            # the site's origin, and an order in that first quarter second started from there.
                            ms.x, ms.y, ms.heading = adapter.pose
                        dropped = _take(ms, guard, adapter, msg)
                    elif kind == "terrain" and blade is not None:
                        blade[0].survey(msg)
                    elif topic.startswith(f"sim/{ms.site}/world/applied/") and ms.waiting and ms.order \
                            and msg["orderId"] == ms.order["orderId"]:
                        _finish(ms, adapter, bus, clock, t)
            check(go)
            reason = ms.stop_reason() if real else None
            if reason in ("heartbeatLost", "twoControllers"):
                # What the controller wants now is not known any more, or which of the two is to be believed.
                dropped = dropped or ("controllerLinkLost" if reason == "heartbeatLost" else "twoControllers")
            # An order the vehicle cannot run is reported once, as `orderFailed`, and dropped, so the controller can
            # re-plan and this machine is free for its next order.
            failed = (dropped or adapter.order_error) if ms.order is not None and not ms.waiting else None
            if failed is not None and ms.order is not None:
                adapter.pause(True)
                ms.seq += 1
                st = bridge_state(ms, adapter, clock, t)
                st.update(safetyState="stopped", driving=False,
                          errors=[*st["errors"], wire.error("orderFailed", failed)])
                bus.pub(ms.topic("state"), st, qos=1)
                print(f"dirtlathe: {name}: order {ms.order['orderId']} failed: {failed}", file=sys.stderr, flush=True)
                ms.order = None
            # A person took the machine (drove it by hand) during an order: once they hand it back it stays stopped
            # until a deliberate resume, as after an e-stop, so it never drives off by itself.
            if adapter.fault == "vehicleManualMode" and ms.order is not None and not ms.stopped:
                ms.stopped = True
                print(f"dirtlathe: {name}: driven by hand, stopped until resumed", file=sys.stderr, flush=True)
            go = False
            if ms.order is None or ms.waiting:
                adapter.pause(True)              # no order of ours: keep it held, whatever it was left doing
            else:
                # The vehicle may move only while everything is in order: no stop, hold or e-stop, a fresh safety
                # heartbeat, a good position, and no fault of its own.
                go = ms.safety_state()[0] == "ok" and adapter.fault is None and adapter.pose is not None
                adapter.pause(not go)
                ms.progress = min(0.999, max(ms.progress, adapter.fraction()))
                if go and adapter.done():
                    adapter.pause(True)
                    # On a simulated site the ground only changes when the world applies the pass, so wait for that;
                    # on a real site the ground has changed already and the next survey will show it.
                    if sim_world:
                        ms.waiting = True
                        bus.pub(f"sim/{ms.site}/world/apply", {"machine": name, "order": ms.order}, qos=1)
                    else:
                        _finish(ms, adapter, bus, clock, t)
            if blade is not None and real and ms.safety_state()[0] != "ok":
                # Stopped means everything stands still: a blade that rises by itself is a moving machine too.
                blade[0].freeze()
            elif blade is not None:
                # The blade is in the ground only while the machine may move on an order; otherwise it is carried.
                pulse = blade[0].command(adapter.pose, blade[1].altitude, ms.order if go else None, time.monotonic())
                if pulse is not None:
                    blade[1].implement(pulse)
            if time.monotonic() - last_state >= STATE_EVERY_S:
                last_state = time.monotonic()
                ms.seq += 1
                bus.pub(ms.topic("state"), bridge_state(ms, adapter, clock, t))
            time.sleep(0.02)
        return ms
    finally:
        try:
            adapter.pause(True)
        finally:                                 # even if the vehicle link is already dead
            try:
                if bus is not None:
                    bus.pub(ms.topic("connection"), wire.connection(ms.site, name, ms.seq + 1, "offline"),
                            retain=True, qos=1)
                    time.sleep(0.1)
                    bus.stop()
            finally:
                adapter.close()


def _take(ms: MachineSim, guard: Guard | None, adapter: Adapter, order: dict) -> str | None:
    """Take a new order and pass it to the vehicle, or say why it is refused. A refused order replaces the current one
    all the same: whatever the controller wants now, it is not what the machine was doing. So does one that cannot be
    worked with at all (a list for a stockpile's name): it was thrown away, and the machine went on with the old one."""
    try:
        return _pass_on(ms, guard, adapter, order)
    except (KeyError, TypeError, ValueError, AttributeError, IndexError, ArithmeticError, RecursionError) as e:
        ms.order, ms.progress, ms.waiting = {"orderId": str(order.get("orderId"))[:100]}, 0.0, False
        return f"orderInvalid: {type(e).__name__}: {str(e)[:100]}"


def _pass_on(ms: MachineSim, guard: Guard | None, adapter: Adapter, order: dict) -> str | None:
    """The work of `_take`. Raises whatever an order that makes no sense leads to."""
    why = guard.check_order(order, ms.beat.stamp) if guard is not None else None
    if why is None:
        ms.take(order)
        around = bool(getattr(adapter, "plans_around", False))
        why = guard.check_path(ms.path, around) if guard is not None else None
    else:
        ms.taken.append(str(order["orderId"]))
        ms.order, ms.progress, ms.waiting = {"orderId": str(order["orderId"])}, 0.0, False
    if why is None:
        limit = (order.get("limits") or {}).get("maxSpeed")
        adapter.start(ms.path, order, guard.speed(order) if guard is not None else limit)
    return why


def _finish(ms: MachineSim, adapter: Adapter, bus: Bus, clock: Clock, t: float) -> None:
    """Report the current order complete (progress 1.0, delivered at least once) and forget it."""
    ms.progress, ms.waiting = 1.0, False
    ms.seq += 1
    bus.pub(ms.topic("state"), bridge_state(ms, adapter, clock, t), qos=1)
    ms.order = None


def bridge_state(ms: MachineSim, adapter: Adapter, clock: Clock, t: float) -> dict:
    """The machine's state message, built from the bridge's safety state and the vehicle's own condition.

    The vehicle's position is read exactly once here, and both the position published and the decision "has a
    position" come from that one reading.
    """
    pose = adapter.pose                      # read once: with ROS it is set from another thread, and the
    if pose is not None:                     # position published must be the one "ok" was decided on
        ms.x, ms.y, ms.heading = pose
    safety, errors = ms.safety_state()
    fault = adapter.fault or (None if pose is not None else "vehicleNoPose")
    if fault is not None:
        safety, errors = "stopped", [*errors, wire.error(fault)]
    blocked = adapter.blocked
    if blocked is not None and safety == "ok":
        # Held by its own protective device. A warning, not a fault: it clears without anyone's help.
        safety, errors = "stopped", [*errors, wire.error(blocked, level="warning")]
    errors = [e for e in errors if e["code"] != "gnssQuality"]
    if ms.gnss_bad:
        errors.append(wire.error("gnssQuality", adapter.fix_name, "warning"))
    st = wire.state(ms.site, ms.name, ms.seq, ms.order["orderId"] if ms.order else None, round(ms.x, 3),
                    round(ms.y, 3), round(ms.heading, 4), False, round(ms.progress, 4), safety, errors,
                    ts=clock.ts(t))
    st["driving"] = bool(ms.order is not None and not ms.waiting and safety == "ok")
    if ms.stop_latency_s is not None:
        st["stopLatencyS"] = round(ms.stop_latency_s, 4)
    lidar = getattr(adapter, "lidar", None)
    seen = lidar.report(time.monotonic()) if lidar is not None else None
    if seen is not None:
        st["lidar"] = seen
    return st
