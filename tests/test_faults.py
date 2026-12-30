"""Simulated faults found by the safety review: each test fails on the code as it was before the review."""
import gc
import itertools
import threading
import time
import tracemalloc
import types

import pytest
from conftest import EXAMPLE, EXAMPLES, free_port

from dirtlathe import wire
from dirtlathe.checker import check, has_errors
from dirtlathe.cli import load, main
from dirtlathe.geo import Frame
from dirtlathe.parser import parse

pytest.importorskip("paho.mqtt")
pytest.importorskip("pymavlink")
from test_blade import order, yard
from test_bridges import Controller
from test_safety import FakeRover, _done, _vehicle, until

from dirtlathe.runtime import bridge as rb
from dirtlathe.runtime import controller as rc
from dirtlathe.runtime import machine as rm
from dirtlathe.runtime.blade import Blade
from dirtlathe.runtime.bus import Bus
from dirtlathe.runtime.guard import CREEP_M, STILL_M_S, STOP_PROOF_S, Beat, Guard


def machine() -> rm.MachineSim:
    """The example's first machine, with no broker: only its safety logic is used."""
    m = load(EXAMPLE)
    return rm.MachineSim(m, next(iter(m.machines)), "localhost:1", (0.0, 0.0))


def act(action: str, rule: str | None = None) -> dict:
    """An instant action from a person, or from a rule of the program."""
    return wire.instant_action("s", "dz1", 1, action, rule or "operator", ts=time.time(), auto=rule is not None)


def test_a_rule_that_clears_never_undoes_a_persons_stop():
    """People walk away, the rule clears and sends its resume: an e-stop's latch, a stop someone ordered and
    another rule's stop all stay. Only a person's resume ends them."""
    ms = machine()
    ms.control("instantAction", act("stop", "people"))
    ms.control("instantAction", act("stop", "rain"))
    ms.control("instantAction", act("resume", "people"))
    assert ms.safety_state()[0] == "stopped"                       # the other rule still holds it
    ms.control("instantAction", act("resume", "rain"))
    assert ms.safety_state()[0] == "ok"
    ms.control("estop", {"pressed": True})
    ms.control("estop", {"pressed": False})
    ms.control("instantAction", act("resume", "people"))
    assert ms.safety_state()[1][0]["code"] == "estopReset"
    ms.control("instantAction", act("resume"))
    assert ms.safety_state()[0] == "ok"
    ms.control("instantAction", act("stop"))
    ms.control("instantAction", act("resume", "people"))
    assert ms.safety_state()[0] == "stopped"


def test_a_persons_resume_does_not_lift_a_rule_that_still_holds(monkeypatch):
    """On a real machine a person sends a resume while the rule about people still holds (the controller repeats its
    stop every second). The machine stays stopped: the resume used to clear the rule's stop, and the machine was free
    to drive toward the person until the stop came again, up to a second later. Once the rule has cleared (its stop
    is no longer repeated) the machine is still stopped, and the next resume from a person lets it go."""
    m = load(EXAMPLE)
    ms = rm.MachineSim(m, next(iter(m.machines)), "localhost:1", (0.0, 0.0), human_restart=True)
    clock = [1000.0]
    monkeypatch.setattr(rm.time, "monotonic", lambda: clock[0])
    beat = {"command": "heartbeat"}
    ms.control("safety", beat)
    ms.control("instantAction", act("resume"))                     # a person lets it go after the start
    assert ms.safety_state()[0] == "ok"
    ms.control("instantAction", act("stop", "people"))
    ms.watch(None)
    for _ in range(5):                                             # the rule holds: its stop comes every second
        clock[0] += 1.0
        ms.control("safety", beat)
        ms.control("instantAction", act("stop", "people"))
        ms.control("instantAction", act("resume"))                 # and a person's resume changes nothing
        ms.watch(None)
        assert ms.stop_reason() == "stop" and ms.safety_state()[0] == "stopped"
    clock[0] += rm.RULE_STOP_FRESH_S + 0.1                         # the rule has cleared: no more repeats
    ms.control("safety", beat)
    assert ms.stop_reason() is None
    assert ms.safety_state() == ("stopped", [wire.error("restartNeeded", "stop")])     # never by itself
    ms.control("instantAction", act("resume"))
    assert ms.safety_state()[0] == "ok"
    # A simulated machine is as before: there the rule's own resume restarts it, and a person's resume lifts all.
    sim = machine()
    sim.control("instantAction", act("stop", "people"))
    sim.control("instantAction", act("resume"))
    assert sim.safety_state()[0] == "ok"


def test_a_clock_set_back_does_not_hide_a_lost_controller(monkeypatch):
    """The computer's clock is set back an hour while the controller is silent: the machine still stops."""
    ms = machine()
    now = time.time()
    monkeypatch.setattr(rm.time, "time", lambda: now - 3600)
    ms.last_hb -= rm.HEARTBEAT_TIMEOUT_S + 0.1
    assert ms.safety_state()[1][0]["code"] == "heartbeatLost"


def test_the_real_time_controller_beats_twice_a_second(monkeypatch):
    """On a real site (no simulated clock) the controller used to sleep 15 s between heartbeats and rule checks."""
    beats = []

    class Wire:
        """A bus that notes when heartbeats go out and delivers nothing."""
        def start(self, *a):
            """Connect."""
            return self

        def drain(self, *a):
            """No messages."""
            return []

        def pub(self, topic, msg, **k):
            """Note the heartbeats."""
            if msg.get("command") == "heartbeat":
                beats.append(time.monotonic())

        def stop(self):
            """Disconnect."""
    monkeypatch.setattr(rc, "Bus", lambda *a, **k: Wire())
    rc.run_controller(load(EXAMPLE), EXAMPLES, "x", max_minutes=3 / 60, wait_for_clock=False)
    assert len(beats) >= 4 and max(b - a for a, b in itertools.pairwise(beats)) < 1.0


# -- a whole bridge against a fake ArduPilot, with faults ---------------------------------------------------------
SITE = """dirtlathe 0.0.2
site yard { crs "LOCAL:ft"; units ft; design "d.xml"; boundary rect (0, 0) (200, 100); grid 2 ft }
probe p { kind static; sensor lidar; rate 5 min; accuracy 0.05 ft }
machine dz1 { class dozer; blade 10 ft; max_speed 4 mph }
zone pad { role cut; area rect (20, 20) (120, 80); tolerance ±0.1 ft }
zone well { role exclusion; area rect (140, 40) (160, 60); buffer 5 ft }
task cut { op cut; zone pad; by class dozer; spoil -> pad; until residual(pad).high < 0.1 ft }
"""
LAT, LON = 34.4459, -85.7197
LONG = [[20, -5], [190, -5], [190, 5], [20, 5]]       # a pass of 170 ft along y = 0: 17 s at 3 m/s


def program() -> rc.Model:
    """The site above, checked."""
    model, diags = check(parse(SITE))
    assert not has_errors(diags), [d.msg for d in diags]
    return model


class Rig:
    """A bridge driving a fake rover on an order, as it is in the middle of a pass."""

    def __init__(self, broker, kill_relay: int | None = 0, **rover):
        """Start the rover (with these attributes set), the controller's side of the wire and the bridge."""
        from dirtlathe.runtime.mavlink import run_mavlink
        port = free_port()
        self.rover = FakeRover(port, LAT, LON)
        self.rover.origin = True
        self.rover.params["DLK_RELAY"] = -1.0
        for k, v in rover.items():
            setattr(self.rover, k, v)
        self.rover.start()
        self.ctl = Controller(broker, "yard", "dz1")
        self.n = 0
        self.bridge = threading.Thread(target=run_mavlink, daemon=True, args=(
            program(), "dz1", broker, f"udpin:127.0.0.1:{port}", Frame(0.3048, 0.0, LAT, LON), 6, False, 120),
            kwargs={"kill_relay": kill_relay})
        self.bridge.start()

    def order(self, window=LONG, wait: bool = True, **limits) -> str:
        """Send an order; by default wait until the rover is driving it."""
        self.n += 1
        oid = f"o{self.n}"
        self.ctl.send("order", wire.order("yard", "dz1", self.n, oid, 0, "cut", "cut", window, {}, limits,
                                          ts=time.time()))
        if wait:
            self.ctl.wait(lambda s: s["orderId"] == oid and s["driving"], timeout=10)
            assert until(lambda: self.rover.mode == 10 and self.rover.armed, timeout=10)
            time.sleep(0.5)
        return oid

    def stopped(self, code: str, timeout: float = 5.0) -> dict:
        """Wait for the machine to say it is stopped by `code` (or stopped by it and waiting for a person)."""
        return self.ctl.wait(lambda s: s["safetyState"] != "ok" and any(code in (e["code"], e["text"])
                                                                        for e in s["errors"]), timeout=timeout)

    def stays_stopped(self, seconds: float = 1.5) -> None:
        """Nothing sends the rover off again by itself: it does not move, and is never put back in AUTO."""
        n, at = len(self.rover.modes), (self.rover.lat, self.rover.lon)
        time.sleep(seconds)
        assert 10 not in self.rover.modes[n:] and (self.rover.lat, self.rover.lon) == at
        assert self.ctl.latest()["safetyState"] == "stopped"

    def close(self) -> None:
        """End the bridge, then the rover."""
        self.ctl.close(self.bridge)
        self.rover.running = False
        self.rover.join(5)


@pytest.fixture
def rig(mqtt_broker):
    """Makes rigs, and ends them."""
    made: list[Rig] = []

    def make(**kw) -> Rig:
        """One more rig."""
        made.append(Rig(mqtt_broker, **kw))
        return made[-1]
    yield make
    for r in made:
        r.close()


def test_nothing_moves_until_a_person_says_so(rig):
    """A bridge that starts (or is started again after a crash) holds its vehicle, whatever the controller orders,
    until a person's resume. A vehicle still driving when the bridge comes back is held first of all."""
    r = rig(mode=10, armed=True)                          # as a crashed bridge left it
    r.stopped("restartNeeded")
    assert r.rover.modes[0] == 4 and r.rover.gcs_beats    # HOLD was the first thing it was told
    r.order(wait=False)
    r.stays_stopped(2.0)
    r.ctl.ready()
    assert until(lambda: r.rover.mode == 10, timeout=5)


@pytest.mark.parametrize("fault, code", [("gps_on", "gnssQuality"), ("pos_on", "vehiclePositionStale"),
                                         ("h_acc", "gnssQuality"), ("shift", "vehiclePosition"),
                                         ("ekf", "vehiclePositionUncertain")])
def test_bad_positions_stop_the_machine(rig, fault, code):
    """The fix stops coming; the position stops coming; the receiver's own error grows to a metre; the autopilot's
    position jumps ten metres; the autopilot says the receiver is glitching. Each stops the machine within two
    seconds, and it stays stopped once all is well."""
    r = rig()
    r.ctl.ready()
    r.order()
    bad = {"gps_on": False, "pos_on": False, "h_acc": 1000, "shift": (10 / 110_900, 0.0), "ekf": 831 | 32768}[fault]
    good = getattr(r.rover, fault)
    t0 = time.time()
    setattr(r.rover, fault, bad)
    assert until(lambda: r.rover.mode == 4, timeout=4)
    assert time.time() - t0 < 2.0
    if fault == "shift":
        assert r.ctl.wait(lambda s: any(code in e["code"] + e["text"] for e in s["errors"]), timeout=5)
    else:
        r.stopped(code)
    setattr(r.rover, fault, good)
    time.sleep(1.5)
    r.stays_stopped()
    r.ctl.ready()
    r.order()


def test_a_silent_controller_stops_the_machine_within_two_seconds(rig):
    """The controller's heartbeat ends: the machine is in HOLD within 2 s of the last one, drops its order, and
    does not go on when the heartbeat comes back."""
    r = rig()
    r.ctl.ready()
    r.order()
    r.ctl.stop_hb.set()
    t0 = time.time()
    assert until(lambda: r.rover.mode == 4, timeout=4)
    assert time.time() - t0 < 2.0
    failed = r.ctl.wait(lambda s: any(e["code"] == "orderFailed" for e in s["errors"]), timeout=5)
    assert wire.error("orderFailed", "controllerLinkLost") in failed["errors"]
    r.ctl.stop_hb.clear()
    threading.Thread(target=r.ctl._hb, daemon=True).start()
    time.sleep(1.0)
    r.stays_stopped()


def test_heartbeats_held_up_on_the_way_do_not_count():
    """A radio link that stalls for five seconds and then delivers everything: the heartbeats that arrive late do
    not say the controller is alive now. The next prompt one does. The clocks need not agree."""
    b = Beat()
    for k in range(20):
        assert b.prompt(5.0e9 + k * 0.5, 100.0 + k * 0.5 + 0.02)          # clocks decades apart, 20 ms on the way
    assert not b.prompt(5.0e9 + 10.0, 115.0)                                # five seconds late
    assert b.prompt(5.0e9 + 15.0, 115.03)
    # Two clocks that drift apart by 50 parts in a million for a day are not a stalled link.
    b = Beat()
    assert all(b.prompt(5.0e9 + t, 100.0 + t * 1.00005) for t in range(0, 86_400, 30))


def test_a_stop_is_heard_during_a_mission_upload(rig):
    """The e-stop is pressed while an order is being uploaded to a vehicle that answers nothing: it is acted on at
    once. It used to wait for the upload to time out, ten seconds."""
    r = rig()
    r.ctl.ready()
    r.rover.mute_missions = True
    r.order(wait=False)
    time.sleep(0.7)                                      # the upload is waiting for its first answer
    t0 = time.time()
    r.ctl.bus.pub(wire.topic("yard", None, "estop"), {"pressed": True}, qos=1)
    assert until(lambda: (400, 0.0, 21196.0) in r.rover.commands and r.rover.relays == {0: False}, timeout=5)
    assert time.time() - t0 < 1.0
    r.stopped("estop")


def test_lost_hold_commands_are_sent_again_quickly(rig):
    """The first three HOLDs are lost on the radio: the machine is still in HOLD well within the two seconds."""
    r = rig()
    r.ctl.ready()
    r.order()
    r.rover.deaf = 3
    t0 = time.time()
    r.ctl.send("instantAction", wire.instant_action("yard", "dz1", 9, "stop", "test", ts=time.time()))
    assert until(lambda: r.rover.mode == 4, timeout=5)
    assert time.time() - t0 < 1.5


def test_a_stuck_drive_lever_kills_the_engine(rig):
    """An actuator sticks with its lever pushed: the autopilot is in HOLD and the machine drives on. The bridge sees
    it still moving 1.5 s after the stop and drops the engine's relay. Nothing restarts it from here."""
    r = rig(speed=1.5)
    r.ctl.ready()
    r.order()
    r.rover.stuck = True
    r.ctl.send("instantAction", wire.instant_action("yard", "dz1", 9, "stop", "test", ts=time.time()))
    t0 = time.time()
    assert until(lambda: r.rover.relays == {0: False}, timeout=5)
    assert time.time() - t0 < 2.5 and (400, 0.0, 21196.0) in r.rover.commands
    r.stopped("vehicleNotStopping")
    r.ctl.resume()
    r.stays_stopped()


def test_a_lever_that_does_not_quite_return_kills_the_engine(rig, capfd):
    """The same actuator comes back almost to neutral: told to stop, the machine creeps on at 0.13 m/s (5 in a
    second) with the autopilot in HOLD. That is under the speed that used to count as moving, so the engine ran on.
    Now the bridge sees it has not stopped 1.5 s after the stop and drops the engine's relay."""
    r = rig(speed=1.5)
    r.ctl.ready()
    r.order()
    r.rover.speed, r.rover.stuck = 0.13, True
    r.ctl.send("instantAction", wire.instant_action("yard", "dz1", 9, "stop", "test", ts=time.time()))
    t0 = time.time()
    assert until(lambda: r.rover.relays == {0: False}, timeout=6)
    # Either way out of the guard is right: the hard stop 1.5 s after the stop, or, when position noise makes the
    # crawl read under 0.10 m/s for half a second, the creep limit of 0.5 m (about 4 s at this speed). Seen both on
    # slow CI runners. The bound is the second, with room for a busy computer.
    assert time.time() - t0 < 1.5 + CREEP_M / 0.13 + 2.0 and (400, 0.0, 21196.0) in r.rover.commands
    # The bridge says why. (Its state message names the newest cause, which once the machine stands is the stop
    # itself, so on a slow runner the moment it named vehicleNotStopping can be missed: the bridge's own word is
    # read instead.)
    assert "STILL MOVING after it was told to stop" in capfd.readouterr().err
    r.ctl.resume()
    r.stays_stopped()


class Busy:
    """A vehicle that takes its time over every order, as a MAVLink mission upload does: `start` does not return until
    it is let go (`go`) or the bridge says the wait must end, and calls the bridge's `urgent` all the while."""
    pose = (60.0, 20.0, 0.0)
    fix_ok, fix_name, fault, order_error, blocked = True, "rtk-fixed", None, None, None

    def __init__(self):
        """Nothing started, nothing held."""
        self.urgent = lambda: False                          # the bridge puts its own here
        self.go, self.busy = threading.Event(), threading.Event()
        self.started, self.ended_by_stop, self.closed = 0, 0, False

    def poll(self):
        """Nothing to read."""

    def start(self, path, order, max_speed_ms):
        """Take up to 10 s over the order, acting on stops meanwhile."""
        self.started += 1
        self.busy.set()
        end = time.monotonic() + 10.0
        while not self.go.is_set() and time.monotonic() < end:
            if self.urgent():
                self.ended_by_stop += 1
                return
            time.sleep(0.01)

    def pause(self, on):
        """Held or let go: nothing to do."""

    def estop(self):
        """Nothing to stop."""

    def fraction(self):
        """No progress."""
        return 0.0

    def done(self):
        """Never."""
        return False

    def close(self):
        """Note that the bridge let go of it."""
        self.closed = True


def test_a_flood_during_an_upload_is_kept_within_bounds_and_a_stop_still_gets_through(mqtt_broker, monkeypatch, capfd):
    """While the bridge is handing its vehicle an order it keeps what arrives for later. Someone floods the broker
    meanwhile: no more than `MAX_LATER` messages are kept (it used to keep every one, for as long as the upload
    took), the bridge says how many it dropped, the stop that came behind the flood is acted on at once, and the
    bridge works on afterwards."""
    monkeypatch.setattr(rb, "MAX_LATER", 50)
    busy = Busy()
    ctl = Controller(mqtt_broker, "yard", "dz1")
    bridge = threading.Thread(target=rb.run_bridge, daemon=True, args=(program(), "dz1", mqtt_broker, busy),
                              kwargs={"max_wall_s": 60})
    bridge.start()
    try:
        ctl.ready()
        ctl.send("order", wire.order("yard", "dz1", 1, "o1", 0, "cut", "cut", LONG, {}, {}, ts=time.time()))
        assert busy.busy.wait(10)                                     # the vehicle is being given the order
        for k in range(300):                                          # a topic the bridge hears and does not use
            ctl.bus.pub("sim/yard/faults", {"n": k}, qos=1)
        # Sent behind the flood on the same connection, so it arrives behind it.
        ctl.send("instantAction", wire.instant_action("yard", "dz1", 9, "stop", "test", ts=time.time()))
        assert until(lambda: busy.ended_by_stop == 1, timeout=8)      # the stop ended the wait: it was not queued
        ctl.wait(lambda s: s["safetyState"] == "stopped" and any(e["code"] == "stop" for e in s["errors"]), timeout=5)
        said = []                                                     # what the bridge has printed so far

        def dropped() -> bool:
            """Whether the bridge has said that it dropped 250: 300 came, and 50 were kept."""
            said.append(capfd.readouterr().err)
            return "250 message(s) dropped" in "".join(said)
        assert until(dropped, timeout=5), "".join(said)
        busy.go.set()                                                 # the next order is taken as usual
        ctl.ready()
        ctl.send("order", wire.order("yard", "dz1", 2, "o2", 0, "cut", "cut", LONG, {}, {}, ts=time.time()))
        assert until(lambda: busy.started == 2, timeout=8)
        ctl.wait(lambda s: s["orderId"] == "o2" and s["driving"], timeout=8)
    finally:
        ctl.close(bridge)
    assert busy.closed


@pytest.mark.parametrize("how", ["disarmed", "held"])
def test_a_machine_stopped_by_hand_or_by_itself_is_not_sent_off_again(rig, how):
    """Someone disarms it on the transmitter, or the autopilot's own failsafe puts it in HOLD. From HOLD the bridge
    used to set AUTO again a second later. Now either needs a person's resume."""
    r = rig()
    r.ctl.ready()
    r.order()
    n = len(r.rover.commands)
    if how == "disarmed":
        r.rover.armed = False
    else:
        r.rover.mode = 4
    r.stopped("vehicleStoppedItself")
    r.stays_stopped(2.5)
    assert (400, 1.0, 0.0) not in r.rover.commands[n:]
    r.ctl.ready()
    assert until(lambda: r.rover.mode == 10 and r.rover.armed, timeout=5)


def test_orders_that_must_not_be_driven_are_refused(rig):
    """Out of the work area, into the exclusion zone, not a number, a senseless speed, an old one from a queue: each
    is refused with its reason, the rover is not moved, and a good order still works. The speed sent to the vehicle
    is never above the machine's own."""
    r = rig()
    r.ctl.ready()
    off = [[300, 0], [400, 0], [400, 10], [300, 10]]
    well = [[145, 45], [155, 45], [155, 55], [145, 55]]
    n = len(r.rover.modes)
    for k, (window, limits, why) in enumerate([
            (off, {}, "orderOutsideWorkArea"), (well, {}, "orderInExclusionZone"),
            ([[0, 0], [1e999, 0], [1, 1]], {}, "orderInvalid"), ([[0, 0], ["a", 0], [1, 1]], {}, "orderInvalid"),
            (LONG, {"maxSpeed": -1}, "orderInvalid"), (LONG, {"maxSpeed": "fast"}, "orderInvalid")]):
        oid = f"bad{k}"
        r.ctl.send("order", wire.order("yard", "dz1", k, oid, 0, "cut", "cut", window, {}, limits, ts=time.time()))
        s = r.ctl.wait(lambda s, oid=oid: s["orderId"] == oid and s["errors"], timeout=5)
        assert any(e["code"] == "orderFailed" and e["text"].startswith(why) for e in s["errors"]), (why, s)
    r.ctl.send("order", wire.order("yard", "dz1", 8, "old", 0, "cut", "cut", LONG, {}, {}, ts=time.time() - 60))
    s = r.ctl.wait(lambda s: s["orderId"] == "old" and s["errors"], timeout=5)
    assert any(e["text"].startswith("orderStale") for e in s["errors"])
    assert 10 not in r.rover.modes[n:]
    r.order(maxSpeed=50)                                  # m/s; the machine's own limit is 4 mph
    assert r.rover.items[1].param2 == pytest.approx(4 * 0.44704, abs=1e-3)


def test_a_rule_about_people_stops_a_real_machine_until_a_person_resumes(rig):
    """A rule's stop holds a real machine after the rule has cleared, too."""
    r = rig()
    r.ctl.ready()
    r.order()
    r.ctl.send("instantAction", act("stop", "people"))
    assert until(lambda: r.rover.mode == 4, timeout=3)
    r.ctl.send("instantAction", act("resume", "people"))
    time.sleep(0.5)
    r.stays_stopped()


def test_a_relay_on_answer_does_not_confirm_an_e_stop():
    """The relay-on command was sent twice, so two answers come. The second arrives after the e-stop has sent the
    relay off, and that command was lost: it must be sent again, not taken as confirmed by the wrong answer."""
    rover, v = _vehicle(watchdog=True, kill_relay=0)
    try:
        v.poll()
        v.ons += 1                                        # one more "on" went out, and its answer is on its way
        rover.drop_relay_off = 1
        v.estop()
        rover.m.mav.command_ack_send(181, 0)
        assert until(lambda: rover.relays == {0: False}, poll=v.poll, timeout=3)
        assert until(lambda: not v.relay_unconfirmed, poll=v.poll, timeout=3)
    finally:
        _done(rover, v)


def test_after_an_e_stop_the_bridge_falls_silent_so_the_watchdog_cuts_the_engine():
    """Every relay-off command is lost on the way. The bridge went on sending its heartbeat, which is what the
    autopilot's watchdog waits for, so the relay stayed on for as long as the commands were lost. With an engine relay
    the heartbeat now ends with the e-stop, and the watchdog cuts the engine 0.8 s later whatever is lost. Without a
    relay there is no watchdog to wait for it, and the heartbeat goes on."""
    rover, v = _vehicle(watchdog=True, kill_relay=0)
    try:
        v.poll()
        assert until(lambda: any(s == 254 for s, _ in rover.gcs_beats), poll=v.poll, timeout=3)
        rover.drop_relay_off = 10**6
        v.estop()
        until(lambda: False, poll=v.poll, timeout=0.3)    # what was on its way has arrived
        rover.gcs_beats.clear()
        until(lambda: False, poll=v.poll, timeout=1.5)
        assert v.relay_unconfirmed and [s for s, _ in rover.gcs_beats if s == 254] == []
    finally:
        _done(rover, v)
    rover, v = _vehicle()
    try:
        v.poll()
        v.estop()
        until(lambda: False, poll=v.poll, timeout=0.3)
        rover.gcs_beats.clear()
        assert until(lambda: any(s == 254 for s, _ in rover.gcs_beats), poll=v.poll, timeout=3)
    finally:
        _done(rover, v)


def test_without_its_watchdog_the_engine_does_not_run(rig, capfd):
    """The script on the autopilot that cuts the engine when the bridge dies falls silent while the machine drives
    (ArduPilot takes away a script that runs out of memory, and that one drops nothing). The machine was held and its
    engine ran on, with nothing left to stop it had the bridge crashed next. It gets the hardest stop."""
    r = rig()
    r.ctl.ready()
    r.order()
    r.rover.dog = None
    assert until(lambda: r.rover.relays.get(0) is False and r.rover.mode == 4 and not r.rover.armed, timeout=8)
    assert "WATCHDOG IS NOT HEARD" in capfd.readouterr().err
    r.stopped("killWatchdogLost")


def test_an_e_stop_given_while_an_order_is_being_sent_to_the_vehicle_is_sent_again(rig):
    """The vehicle does not answer a mission upload, which the bridge waits ten seconds for, and meanwhile the
    watchdog script falls silent: the bridge gives the e-stop, and its first relay-off is lost on the way. The wait
    did not end, so nothing was sent again and nothing reported until the ten seconds were over."""
    r = rig()
    r.ctl.ready()
    assert until(lambda: r.rover.relays.get(0) is True, timeout=10)
    r.rover.mute_missions = True
    r.order(wait=False)
    time.sleep(1.0)
    r.rover.drop_relay_off, r.rover.dog = 1, None
    t0 = time.time()
    assert until(lambda: r.rover.relays.get(0) is False, timeout=8)
    assert time.time() - t0 < 6.0                         # 3 s until the script is missed, then sent until confirmed


def test_a_standing_machine_keeps_its_engine_when_the_whole_link_goes_quiet(rig):
    """The vehicle's link drops while the machine stands: its heartbeat and its watchdog's word end together. The
    watchdog's silence is noticed half a second before the vehicle's, and must not be taken for a watchdog that has
    failed: a machine that was seen to stand keeps its engine when it is not heard from."""
    r = rig()
    assert until(lambda: r.rover.relays.get(0) is True, timeout=10)
    time.sleep(1.5)                                       # it stands, and is seen to
    r.rover.beating, r.rover.dog = False, None
    time.sleep(5.0)
    assert r.rover.relays.get(0) is True


def test_another_vehicle_on_the_link_is_ignored():
    """Positions and fixes from another MAVLink system on the same radio are not this vehicle's."""
    rover, v = _vehicle()
    try:
        rover.origin = True
        assert until(lambda: v.pose is not None and v.fix_ok, poll=v.poll)
        rover.m.mav.srcSystem = 7
        assert until(lambda: v.fault == "vehiclePositionStale" or not v.fix_ok, poll=v.poll, timeout=4)
    finally:
        _done(rover, v)


# -- the guard's judgement of movement, without a vehicle ---------------------------------------------------------
def drive(g: Guard, t0: float, seconds: float, speed: float, go: bool, at: float = 60.0, y: float = 20.0):
    """Report a machine moving along +x at `speed` m/s, ten times a second; the first fault, and where and when."""
    for k in range(round(seconds * 10)):
        x = at + speed * k / 10 / 0.3048
        if why := g.look((x, y, 0.0), go, now=t0 + k / 10):
            return why, t0 + k / 10, x
    return None, t0 + seconds, at + speed * seconds / 0.3048


def test_the_guard_judges_movement():
    """Standing still when told to go, creeping when told to stand, leaving the work area or the path, and entering
    an exclusion zone are all faults. Ordinary driving, stopping within a second, and a machine being towed are not."""
    def guard() -> Guard:
        """A fresh guard with the usual margin."""
        return Guard(program(), "dz1", strict=True)
    g = guard()
    assert drive(g, 0.0, 8.0, 1.5, True)[0] is None                       # driving
    assert drive(g, 8.0, 0.6, 0.7, False, at=99.4)[0] is None                 # slowing
    assert drive(g, 8.6, 5.0, 0.0, False, at=100.8)[0] is None                # and standing
    assert drive(g, 13.6, 30.0, 0.05, False, at=100.8)[0] == "vehicleNotStopping"      # creeping away, 5 cm/s
    why, t, _ = drive(guard(), 0.0, 40.0, 0.0, True)
    assert why == "vehicleNotMoving" and t < 21
    assert drive(guard(), 0.0, 60.0, 1.5, True, y=50.0)[0] == "vehicleInExclusionZone"
    assert drive(guard(), 0.0, 90.0, 1.5, True)[0] == "vehicleOutsideWorkArea"
    g = guard()
    assert g.check_path([(60.0, 20.0), (120.0, 20.0)], True) is None
    assert drive(g, 0.0, 5.0, 1.0, True, y=40.0)[0] == "vehicleOffPath"            # 20 ft to the side
    g = guard()
    for k in range(50):                                                           # towed away, engine off
        assert g.look((60.0 + k / 10, 20.0, 0.0), False, powered=False, now=k / 10) is None
    g = guard()                                                                   # its receiver dies as it stops:
    drive(g, 0.0, 3.0, 1.5, True)                                                 # the autopilot's guess drifts on
    assert all(g.look((75.0 + k / 5, 20.0, 0.0), False, known=False, now=3 + k / 10) is None for k in range(60))
    assert guard().look((float("nan"), 0.0, 0.0), True, now=0.0) == "vehiclePositionInvalid"


@pytest.mark.parametrize("creep", [0.02, 0.05, 0.09, 0.105, 0.12, 0.149, 0.15, 0.2, 0.5])
def test_a_machine_creeping_after_a_stop_is_not_stopping(creep):
    """Told to stop, a machine slows and then creeps on, as one whose drive lever has not come quite back to neutral.
    Whatever the speed, it is found out before it has gone far. Between 0.10 and 0.15 m/s it used to be neither
    standing nor moving, and crept on for ever with the engine running: the time since the stop was never looked at
    again, and its resting place never taken."""
    g = Guard(program(), "dz1", strict=True)
    assert drive(g, 0.0, 3.0, 1.5, True)[0] is None                           # driving at 1.5 m/s for 3 s
    at = 60.0 + 1.5 * 3.0 / 0.3048                                            # where it is when the stop comes
    why, t, x = drive(g, 3.0, 120.0, creep, False, at=at)
    assert why == "vehicleNotStopping"
    if creep >= STILL_M_S:                                                    # never seen to stand: the hard stop
        assert t <= 3.0 + STOP_PROOF_S + 0.2                                  # comes as soon as its time is up
    # Slower than that it is taken to stand, and found out once it has drifted from where it stood. Either way
    # it has not gone much farther than a machine that stops properly may drift.
    assert (x - at) * 0.3048 <= max(CREEP_M + 0.2, creep * (STOP_PROOF_S + 0.2))


@pytest.mark.parametrize("every, gap", [(1.0, 0.1), (1.4, 0.1), (0.7, 0.1), (1.0, 0.3)])
def test_a_position_that_drops_out_does_not_give_a_moving_machine_its_time_again(every, gap):
    """Told to stop, a machine drives on at 1 m/s (a stuck lever) while its position stops being a measurement for a
    moment every second or so. Each dropout used to start the 1.5 s anew, so the machine was never found out, however
    far it went. The time without a position does not count, but the time before it does: it is stopped the hard way
    once it has been seen for 1.5 s in all."""
    g = Guard(program(), "dz1", strict=True)
    assert drive(g, 0.0, 3.0, 1.0, True)[0] is None
    at, why, t, blind = 60.0 + 3.0 / 0.3048, None, 3.0, 0.0
    for k in range(1, 600):                                                   # 12 s, fifty looks a second
        t = 3.0 + k / 50
        known = (t - 3.0) % every < every - gap - 1e-9
        blind += 0.0 if known else 1 / 50
        why = g.look((at + (t - 3.0) / 0.3048, 20.0, 0.0), False, known=known, now=t)
        if why:
            break
    assert why == "vehicleNotStopping"
    # Besides the time it could not be seen: 1.5 s, and up to 0.4 s once more for a speed after the last dropout.
    assert t - 3.0 - blind <= STOP_PROOF_S + 0.45


def test_a_machine_that_stops_in_time_is_not_stopped_the_hard_way():
    """The other side of the same rule: a machine that is down to a crawl 1.4 s after the stop and stands from
    then on has stopped in time, and one that stands and is then nudged a hand's width stays as it is."""
    g = Guard(program(), "dz1", strict=True)
    assert drive(g, 0.0, 3.0, 1.5, True)[0] is None
    at = 60.0 + 1.5 * 3.0 / 0.3048
    assert drive(g, 3.0, 0.9, 0.6, False, at=at)[0] is None                   # still slowing after 0.9 s
    at += 0.6 * 0.9 / 0.3048
    assert drive(g, 3.9, 30.0, 0.0, False, at=at)[0] is None                  # at rest from then on
    assert drive(g, 33.9, 5.0, 0.0, False, at=at + 0.3)[0] is None            # 9 cm off: under the creep limit


def test_a_straight_line_through_an_exclusion_zone():
    """Refused for a vehicle that drives straight at its points; allowed for one that has the fences on board and
    plans its way round them."""
    g = Guard(program(), "dz1", strict=True)
    path = [(100.0, 50.0), (190.0, 50.0)]
    assert g.check_path(path, plans_around=False) == "orderCrossesExclusionZone"
    assert g.check_path(path, plans_around=True) is None and g.path == []


def test_an_autopilot_that_will_not_arm_is_asked_once_a_second(rig):
    """Sent off on an order, an autopilot that refuses to arm (a pre-arm check fails) is asked again once a second.
    It used to be asked every cycle, fifty times a second."""
    r = rig(no_arm=True)
    r.ctl.ready()
    r.order(wait=False)
    assert until(lambda: (400, 1.0, 0.0) in r.rover.commands, timeout=10)
    n = r.rover.commands.count((400, 1.0, 0.0))
    time.sleep(2.5)
    assert 1 <= r.rover.commands.count((400, 1.0, 0.0)) - n <= 4


def test_a_vehicle_disarmed_before_it_was_under_way_is_not_armed_again(rig):
    """The bridge arms the vehicle and asks for AUTO; before it is seen in AUTO somebody disarms it. It is not armed
    again: it stays stopped until a person's resume, as one that left AUTO by itself. It used to be armed again a
    second later, because only a vehicle already seen in AUTO counted as having stopped itself."""
    r = rig(deaf=10_000)                                          # the mode change never arrives: armed, in HOLD
    r.ctl.ready()
    r.order(wait=False)
    assert until(lambda: r.rover.armed, timeout=10)
    time.sleep(0.5)                                               # AUTO has been asked for by now
    r.rover.armed = False                                         # somebody at the machine disarms it
    r.stopped("vehicleStoppedItself")
    n = r.rover.commands.count((400, 1.0, 0.0))
    time.sleep(2.5)
    assert not r.rover.armed and r.rover.commands.count((400, 1.0, 0.0)) == n


def test_a_vehicle_that_falls_silent_while_driving_has_its_engine_cut(rig):
    """Nothing more is heard from the vehicle while it drives (its radio's sending side dies; it still hears). The
    bridge cannot know whether it stopped, and its own heartbeat keeps the engine's relay on: 3 s after the last
    heartbeat it gives the hardest stop, which the vehicle still hears. The relay used to stay on for as long as
    the bridge ran."""
    r = rig(speed=1.5)
    r.ctl.ready()
    r.order()
    r.rover.beating = r.rover.pos_on = r.rover.gps_on = False
    t0 = time.time()
    assert until(lambda: r.rover.relays == {0: False}, timeout=8)
    assert 2.5 < time.time() - t0 < 5.0 and (400, 0.0, 21196.0) in r.rover.commands
    r.stopped("vehicleLinkLost")


def test_a_vehicle_that_falls_silent_as_it_is_told_to_stop_has_its_engine_cut(rig):
    """The same, but the silence begins just when the machine is told to stop, and a lever is jammed: it drives on. The
    last position, looked at again and again, passed for a machine that stood, and the engine was left running."""
    r = rig(speed=1.5)
    r.ctl.ready()
    r.order()
    r.rover.stuck = True
    r.ctl.send("instantAction", wire.instant_action("yard", "dz1", 9, "stop", "test", ts=time.time()))
    r.rover.beating = r.rover.pos_on = r.rover.gps_on = False
    t0 = time.time()
    assert until(lambda: r.rover.relays == {0: False}, timeout=8)
    assert 2.5 < time.time() - t0 < 5.0 and (400, 0.0, 21196.0) in r.rover.commands


def test_a_second_controller_stops_a_machine_that_drives(rig, mqtt_broker):
    """A second controller's heartbeat on the broker (a `dirtlathe drive` left open) stops the machine, and drops its
    order. It used to count as the first one's, and kept the machine driving after the first had died."""
    r = rig(speed=1.5)
    r.ctl.ready()
    r.order()
    other = Bus(mqtt_broker, "left-open").start([])
    try:
        assert until(lambda: r.rover.mode == 4, timeout=5, poll=lambda: other.pub(
            wire.topic("yard", None, "safety"), wire.safety("yard", 1, ts=time.time(), sender="other")))
    finally:
        other.stop()
    r.stopped("twoControllers")
    time.sleep(2.0)
    r.stays_stopped()


def test_a_vehicle_that_falls_silent_while_standing_keeps_its_engine(rig):
    """The other side: a vehicle that was standing, nothing asked of it, when it fell silent is stopped (it needs a
    resume once it is heard again), and its engine is left running."""
    r = rig()
    r.ctl.ready()
    assert until(lambda: r.rover.relays == {0: True}, timeout=5)
    r.rover.beating = r.rover.pos_on = r.rover.gps_on = False
    r.stopped("vehicleLinkLost", timeout=8)
    time.sleep(1.5)
    assert r.rover.relays == {0: True} and (400, 0.0, 21196.0) not in r.rover.commands


def test_a_pressed_estop_is_in_force_before_the_engines_relay_goes_on(mqtt_broker, rig):
    """The site e-stop is pressed (the broker keeps it) and the bridge is started. The relay is never switched on.
    It used to be switched on by the bridge's first look at its vehicle, and off a moment later when the e-stop
    was read."""
    bus = Bus(mqtt_broker, "estop-first").start([])
    topic = wire.topic("yard", None, "estop")
    try:
        assert bus.pub(topic, wire.estop("yard", 1, True, "test", ts=time.time()), qos=1, retain=True, wait=5.0)
        r = rig()
        r.stopped("estop", timeout=15)
        time.sleep(1.0)
        assert (181, 0.0, 1.0) not in r.rover.commands and r.rover.relays.get(0) is not True
    finally:
        bus.clear(topic)
        time.sleep(0.2)
        bus.stop()


def test_an_estop_already_waiting_keeps_the_relay_from_being_switched_on():
    """The e-stop has arrived and lies unread when the first `poll` is about to switch the engine's relay on. It is
    looked at before the command is sent: the relay is never switched on, and no answer to an "on" is waited for. One
    relay-on used to go out first, and the e-stop's relay-off after it."""
    rover, v = _vehicle(watchdog=True, kill_relay=0)
    waiting = [True]

    def urgent() -> bool:
        """The bridge's look at its messages: the e-stop is the first one."""
        if waiting:
            waiting.clear()
            v.estop()
        return v.stopped_hard
    v.urgent = urgent
    try:
        v.poll()
        assert until(lambda: not v.relay_unconfirmed, poll=v.poll)       # its relay-off is confirmed, at the first try
        assert (181, 0.0, 1.0) not in rover.commands and rover.relays == {0: False} and v.ons == 0
    finally:
        _done(rover, v)


def test_what_the_broker_kept_is_read_to_the_end_before_the_vehicle_is_touched(monkeypatch):
    """At the start the broker hands over what it has kept: here a survey first, and the pressed e-stop 0.15 s behind it
    (a slow radio link). The bridge used to go on with the first message, and its first `poll` switches the relay on."""
    bus = Bus("127.0.0.1:1", "never-connected")                         # its inbox is all that is used
    monkeypatch.setattr(rm.MachineSim, "connect", lambda self, also=(): bus)

    class Parked:
        """A vehicle that stands there, and notes whether it had been stopped at each poll."""
        pose, fix_ok, fix_name, fault, order_error, blocked = (50.0, 50.0, 0.0), True, "rtk", None, None, None
        stopped, polls = False, ()

        def poll(self):
            """Note it."""
            self.polls = (*self.polls, self.stopped)

        def estop(self):
            """The hardest stop."""
            self.stopped = True

        def pause(self, on):
            """It stands anyway."""

        def close(self):
            """Nothing to close."""
    v = Parked()
    bus.inbox.put((wire.topic("yard", None, "terrain"), {}))
    late = threading.Timer(0.15, bus.inbox.put, [(wire.topic("yard", None, "estop"),
                                                  wire.estop("yard", 1, True, "test", ts=time.time()))])
    late.start()
    try:
        rb.run_bridge(program(), "dz1", "x", v, max_wall_s=0.6)
    finally:
        late.join(5)
    assert v.polls and all(v.polls)


# -- the blade ------------------------------------------------------------------------------------------------------
def test_a_blade_that_does_not_follow_stops_the_machine(tmp_path):
    """Its actuator is stuck, so the edge stays a foot too low whatever is sent: a fault after five seconds. A
    height that jumps half a metre is a fault at once. While the machine is stopped the blade is left where it is."""
    _, g = yard(tmp_path)
    pose, b = (40.0, 50.0, 0.0), Blade(g, height=3.0)
    for k in range(0, 40):
        b.command(pose, 102.5, order(), k / 10)                          # the edge at 99.5, wanted at 100.5
    assert b.fault is None
    for k in range(40, 80):
        b.command(pose, 102.5, order(), k / 10)
    assert b.fault == "bladeNotFollowing"
    b.freeze()
    assert b.fault is None
    b = Blade(g, height=3.0)
    b.command(pose, 103.5, order(), 0.0)
    b.command(pose, 103.5 + 0.5 / 0.3048, order(), 0.1)
    assert b.fault == "bladeHeightJump"
    with pytest.raises(ValueError, match="pulse widths"):
        Blade(g, 3.0, pwm=(1100, 19000))


# -- the controller on a real site ------------------------------------------------------------------------------------
class Out:
    """A bus that keeps what is published."""
    def __init__(self):
        """Nothing yet."""
        self.out = []

    def pub(self, topic, msg, **k):
        """Keep it."""
        self.out.append((topic, msg))

    def actions(self) -> list[str]:
        """The instant actions published since last asked."""
        got, self.out = [m["action"] for t, m in self.out if t.endswith("/instantAction")], []
        return got


def test_people_rules_on_a_real_site():
    """With no people sensor at all, a program with a rule about people does not run unguarded: the site is
    stopped and the log says why. A rule's stop is repeated while it holds, and its end resumes nobody."""
    logs: list[str] = []
    c = rc.Controller(load(EXAMPLE), EXAMPLES, Out(), rc.Clock(), log=logs.append, live=True)
    assert c.proximity("person", "machine") == 0.0 and c.apply_rules()["stop"]
    assert any("NO PEOPLE SENSOR" in line for line in logs) and "stop" in c.bus.actions()
    c.stops_sent -= 2.0
    c.apply_rules()
    assert "stop" in c.bus.actions()                                           # again, a second later
    c.handle("dirtlathe/v0/s/detection", wire.detection("s", "cam", 1, "clear", 0, 0))
    assert not c.apply_rules()["stop"] and "resume" not in c.bus.actions()
    assert any("until a person sends `dirtlathe resume`" in line for line in logs)


def test_a_people_sensors_late_or_garbled_word_does_not_count_as_hearing_from_it():
    """On a real site: detections held up on the way and delivered together (a radio link that stalls) say what the
    sensor saw then. A late "nobody" is not believed and does not make the sensor heard from, so its silence is
    still noticed; a late "person" is believed. A message that cannot be read is taken as "cannot tell": it used to
    count as hearing from the sensor, with its last "nobody" left standing. One whose time alone could not be read was
    dropped, the person in it included."""
    logs: list[str] = []
    c = rc.Controller(load(EXAMPLE), EXAMPLES, Out(), rc.Clock(), log=logs.append, live=True)
    topic, now = "dirtlathe/v0/s/detection", time.time()
    c.handle(topic, wire.detection("s", "cam", 1, "clear", 0, 0, ts=now))
    assert not c.apply_rules()["stop"]
    seen = c.sensor_seen["cam"]
    for k in range(2, 6):                                          # sent 3 s ago and after, arriving only now
        c.handle(topic, wire.detection("s", "cam", k, "clear", 0, 0, ts=now - 5 + k / 2))
    assert c.sensor_seen["cam"] == seen                            # not heard from since
    c.sensor_seen["cam"] -= rc.LIVE_SENSOR_SILENT_S + 0.5
    assert c.proximity("person", "machine") == 0.0 and c.apply_rules()["stop"]
    c.handle(topic, wire.detection("s", "cam", 6, "clear", 0, 0, ts=time.time()))      # prompt again
    assert c.proximity("person", "machine") > 0
    c.mstate["dz1"]["x"], c.mstate["dz1"]["y"] = 10.0, 10.0
    c.handle(topic, wire.detection("s", "cam", 7, "person", 10, 10, ts=time.time() - 30))   # late, but a person
    assert c.proximity("person", "machine") == 0.0
    c.handle(topic, wire.detection("s", "cam", 8, "clear", 0, 0, ts=time.time()))
    assert c.proximity("person", "machine") > 0
    good = wire.detection("s", "cam", 9, "person", 10, 10, ts=time.time())
    for bad in ({**good, "kind": "nobody"}, {**good, "x": "here"}, {k: v for k, v in good.items() if k != "y"},
                {**good, "x": float("nan")}, {**good, "timestamp": "yesterday"}, {**good, "timestamp": 12}):
        seen = c.sensor_seen["cam"]
        c.mstate["dz1"]["x"], c.mstate["dz1"]["y"] = 500.0, 500.0  # far from (10, 10): only "everywhere" reaches it
        c.handle(topic, bad)
        assert c.proximity("person", "machine") == 0.0 and c.sensor_seen["cam"] == seen, bad
        c.handle(topic, wire.detection("s", "cam", 10, "clear", 0, 0, ts=time.time()))
        assert c.proximity("person", "machine") > 0
    assert sum("cannot be read" in line for line in logs) == 6


def test_a_people_sensor_that_never_starts_is_missed_when_it_is_expected():
    """Two sensors watch the site and one never starts. Named with `--expect-sensor`, it counts as seeing a person
    everywhere until it reports; unnamed, only the one that reports is watched, as before."""
    logs: list[str] = []
    c = rc.Controller(load(EXAMPLE), EXAMPLES, Out(), rc.Clock(), log=logs.append, live=True,
                      expect_sensors=("sense", "gate"))
    topic = "dirtlathe/v0/s/detection"
    c.handle(topic, wire.detection("s", "sense", 1, "clear", 0, 0))
    assert c.proximity("person", "machine") == 0.0 and c.apply_rules()["stop"]
    assert sum("gate: expected and not reporting" in line for line in logs) == 1
    c.proximity("person", "machine")
    assert sum("expected and not reporting" in line for line in logs) == 1          # said once
    c.handle(topic, wire.detection("s", "gate", 1, "clear", 0, 0))
    assert c.proximity("person", "machine") > 0 and not c.apply_rules()["stop"]
    plain = rc.Controller(load(EXAMPLE), EXAMPLES, Out(), rc.Clock(), log=lambda x: None, live=True)
    plain.handle(topic, wire.detection("s", "sense", 1, "clear", 0, 0))
    assert plain.proximity("person", "machine") > 0


def test_expect_sensor_warns_when_program_has_no_people_rule(mqtt_broker, tmp_path, capsys):
    """`--expect-sensor NAME` acts only through a rule that calls `proximity(...)`. Without one it stops nothing, so
    startup must warn clearly naming the sensor(s) and saying why — without changing stop/hold behavior. With a
    people rule (simple or nested), no warning is printed."""
    # Program with a people rule: no startup warning.
    logs: list[str] = []
    rc.Controller(load(EXAMPLE), EXAMPLES, Out(), rc.Clock(), log=logs.append, live=True,
                  expect_sensors=("sense", "gate"))
    assert not any("will not stop" in line for line in logs)

    # Nested people rule (`or`, `not`): still a people rule, no warning.
    with open(EXAMPLE, encoding="utf-8") as f:
        src = f.read()
    for cond in ("weather(rain) > 0.25 in/h or proximity(person, machine) < 50 ft",
                 "not (proximity(person, machine) >= 50 ft)"):
        m, diags = check(parse(src.replace("proximity(person, machine) < 50 ft", cond)))
        assert not has_errors(diags)
        nested_logs: list[str] = []
        rc.Controller(m, EXAMPLES, Out(), rc.Clock(), log=nested_logs.append, live=True, expect_sensors=("gate",))
        assert not any("will not stop" in line for line in nested_logs)

    # Program with other rules (rain, stale probe) but no people rule: warns and names the sensor(s).
    no_people = load(EXAMPLE)
    no_people.rules.pop("people_near_machines")
    logs_one: list[str] = []
    c = rc.Controller(no_people, EXAMPLES, Out(), rc.Clock(), log=logs_one.append, live=True,
                      expect_sensors=("gate",))
    warns = [line for line in logs_one if "WARNING:" in line]
    assert len(warns) == 1
    assert "gate" in warns[0] and "will not stop" in warns[0] and "no rule about people" in warns[0]
    plain = rc.Controller(no_people, EXAMPLES, Out(), rc.Clock(), log=lambda _: None, live=True)
    assert c.apply_rules() == plain.apply_rules()
    assert not c.apply_rules()["stop"]

    # Multiple expected sensors, and a program with no rules at all.
    no_rules = load(EXAMPLE)
    no_rules.rules.clear()
    logs_two: list[str] = []
    rc.Controller(no_rules, EXAMPLES, Out(), rc.Clock(), log=logs_two.append, live=False,
                  expect_sensors=("sense", "gate"))
    warns_two = [line for line in logs_two if "WARNING:" in line]
    assert len(warns_two) == 1
    assert "gate" in warns_two[0] and "sense" in warns_two[0] and "will not stop" in warns_two[0]

    # No --expect-sensor on a program without a people rule: no warning.
    logs_none: list[str] = []
    rc.Controller(no_rules, EXAMPLES, Out(), rc.Clock(), log=logs_none.append, live=True)
    assert not any("WARNING:" in line for line in logs_none)

    # End-to-end CLI `dirtlathe run --expect-sensor` prints the warning at startup for a program without a people rule,
    # and does not for one with a people rule.
    no_people_file = tmp_path / "no_people.dirt"
    no_people_src = src.replace(
        "rule people_near_machines {\n  when proximity(person, machine) < 50 ft\n  do   stop all\n}\n", ""
    ).replace(
        '"pad_north_design.xml"', f'"{EXAMPLES}/pad_north_design.xml"'
    ).replace(
        '"pad_north_existing.xml"', f'"{EXAMPLES}/pad_north_existing.xml"'
    )
    no_people_file.write_text(no_people_src, encoding="utf-8")
    capsys.readouterr()
    main(["run", str(no_people_file), "--broker", mqtt_broker, "--real-time",
          "--expect-sensor", "gate", "--max-minutes", "0"])
    out_no_people = capsys.readouterr().out
    assert "WARNING:" in out_no_people and "gate" in out_no_people and "will not stop" in out_no_people

    main(["run", EXAMPLE, "--broker", mqtt_broker, "--real-time",
          "--expect-sensor", "gate", "--max-minutes", "0"])
    out_with_people = capsys.readouterr().out
    assert "will not stop" not in out_with_people


# -- the commands and the broker link ----------------------------------------------------------------------------------
def test_the_e_stop_works_when_the_program_no_longer_checks(mqtt_broker, tmp_path, capsys):
    """Someone edits the program during the run and leaves it broken: `dirtlathe estop` still presses."""
    bad = tmp_path / "s.dirt"
    bad.write_text(SITE.replace("machine dz1 {", "machine dz1 {{{"))
    sub = Bus(mqtt_broker, "estop-watch").start(["dirtlathe/v0/yard/estop"])
    try:
        main(["estop", str(bad), "--broker", mqtt_broker])
        assert [m["pressed"] for _, m in sub.drain(2.0)] == [True]
        assert "all the same" in capsys.readouterr().err
        with pytest.raises(SystemExit):
            main(["resume", str(bad), "--broker", mqtt_broker])                 # nothing else runs on it
        (tmp_path / "none.dirt").write_text("nothing")
        with pytest.raises(SystemExit):
            main(["estop", str(tmp_path / "none.dirt"), "--broker", mqtt_broker])
    finally:
        sub.stop()


def test_an_undelivered_e_stop_says_so(mqtt_broker, monkeypatch):
    """The broker never confirms the message: the command fails, loudly. It used to print `pressed`."""
    monkeypatch.setattr(Bus, "pub", lambda self, *a, **k: False)
    for cmd in ("estop", "resume"):
        with pytest.raises(SystemExit, match="NOT DELIVERED"):
            main([cmd, EXAMPLE, "--broker", mqtt_broker])


def test_an_old_order_is_refused_whenever_it_comes():
    """Before the first heartbeat, after it, and right after a resume (which starts the heartbeat's delay afresh, and
    used to leave half a second in which a minute-old order was taken)."""
    g, ms = Guard(program(), "dz1"), rm.MachineSim(program(), "dz1", "x", (0.0, 0.0), human_restart=True)

    def check(age: float) -> str | None:
        """What the guard says to an order this many seconds old."""
        o = wire.order("yard", "dz1", 1, "a", 0, "cut", "cut", LONG, {}, {}, ts=time.time() - age)
        return g.check_order(o, ms.beat.stamp)
    for step in (lambda: None, lambda: ms.control("safety", wire.safety("yard", 1, ts=time.time())),
                 lambda: ms.control("instantAction", act("resume"))):
        step()
        assert check(0.0) is None and (check(60.0) or "").startswith("orderStale")


def test_a_resume_from_long_ago_is_refused():
    """A resume that sat in a queue for a minute was given for a site that has changed since."""
    ms = rm.MachineSim(program(), "dz1", "x", (0.0, 0.0), human_restart=True)
    with pytest.raises(ValueError, match="resume refused"):
        ms.control("instantAction", {**act("resume"), "timestamp": wire.header(1, time.time() - 60)["timestamp"]})
    assert ms.safety_state() == ("stopped", [wire.error("restartNeeded", "startup")])
    ms.control("instantAction", {**act("resume"), "timestamp": wire.header(1, time.time())["timestamp"]})
    assert ms.safety_state()[0] == "ok"


def test_a_hold_keeps_new_orders_back():
    """After a hold, site-wide or from a rule, the pass in hand finishes and a new order waits: for a person's
    resume, or for the rule that gave it to clear."""
    ms = rm.MachineSim(program(), "dz1", "x", (0.0, 0.0))
    go = wire.order("yard", "dz1", 1, "a", 0, "cut", "cut", LONG, {}, {})
    ms.take(go)
    ms.control("safety", wire.safety("yard", 1, "hold"))
    assert ms.safety_state()[0] == "ok"
    ms.take({**go, "orderId": "b"})
    assert ms.safety_state()[1][0]["code"] == "hold"
    ms.control("safety", wire.safety("yard", 1, "resume"))
    assert ms.safety_state()[0] == "ok"
    ms.control("instantAction", act("hold", "stale"))
    ms.control("instantAction", act("resume", "stale"))
    ms.take({**go, "orderId": "c"})
    assert ms.safety_state()[0] == "ok"


def test_hostile_traffic_cannot_deafen_or_fill_a_machine(mqtt_broker, monkeypatch):
    """JSON nested fifty thousand deep does not end the network thread, and a flood does not fill the memory of a
    program that is busy: past the limit messages are dropped, but never a stop."""
    from dirtlathe.runtime import bus as rb
    monkeypatch.setattr(rb, "MAX_INBOX", 50)
    a, b = Bus(mqtt_broker, "deaf-a").start(["t/#"]), Bus(mqtt_broker, "deaf-b").start([])
    try:
        b.c.publish("t/x", b"[" * 50_000, qos=1)
        for k in range(200):
            b.pub("t/state", {"n": k}, qos=1)
        b.pub("t/estop", {"pressed": True}, qos=1)
        assert until(lambda: a.lost >= 150)
        time.sleep(0.3)
        got = a.drain(1.0)
        assert len(got) == 51 and got[-1] == ("t/estop", {"pressed": True})
    finally:
        a.stop()
        b.stop()


def test_a_heartbeat_flood_does_not_fill_the_inbox_and_stops_still_arrive(mqtt_broker, monkeypatch):
    """Heartbeats arrive on /safety five times a second: in a frozen program they must not grow the inbox past
    `MAX_INBOX`, while every stop, e-stop, instantAction and malformed /safety payload sent during the flood still
    arrives, in order."""
    from dirtlathe.runtime import bus as rbus
    monkeypatch.setattr(rbus, "MAX_INBOX", 20)
    a, b = Bus(mqtt_broker, "hb-a").start(["t/#"]), Bus(mqtt_broker, "hb-b").start([])
    try:
        for k in range(60):
            b.pub("t/safety", wire.safety("s", k, ts=time.time()), qos=1)
        assert until(lambda: a.lost == 40) and a.inbox.qsize() == 20
        stop = wire.safety("s", 1000, "stop", "test")
        estop = wire.estop("s", 1001, True, "test")
        action = wire.instant_action("s", "dz1", 1002, "stop", "test")
        seq = 60
        for send in (lambda: b.pub("t/safety", stop, qos=1), lambda: b.pub("t/estop", estop, qos=1),
                     lambda: b.pub("t/dz1/instantAction", action, qos=1),
                     lambda: b.c.publish("t/safety", b"not json", qos=1)):
            send()
            for _ in range(30):
                b.pub("t/safety", wire.safety("s", seq, ts=time.time()), qos=1)
                seq += 1
        assert until(lambda: a.lost == 160 and a.inbox.qsize() == 24)
        got = a.drain(1.0)
        assert len(got) == 24 and all(m["command"] == "heartbeat" for _, m in got[:20])
        assert got[20:] == [("t/safety", stop), ("t/estop", estop), ("t/dz1/instantAction", action),
                            ("t/safety", {"malformed": "not json"})]
    finally:
        a.stop()
        b.stop()


def test_full_inbox_drops_only_plain_heartbeats_including_in_raw_mode(monkeypatch):
    """Once the inbox is full, only a JSON object on /safety whose command is exactly "heartbeat" is dropped: holds,
    resumes, oddly shaped or unreadable /safety payloads and anything on /estop are kept in order, in raw mode too."""
    from dirtlathe.runtime import bus as rbus
    monkeypatch.setattr(rbus, "MAX_INBOX", 4)

    def deliver(bus: Bus, topic: str, payload: bytes) -> None:
        """Hand raw bytes to the bus as paho's network thread would."""
        bus._on_message(None, None, types.SimpleNamespace(topic=topic, payload=payload))

    bus = Bus("127.0.0.1:1", "hb-unit")
    raw_bus = Bus("127.0.0.1:1", "hb-unit-raw", raw=True)
    try:
        for _ in range(10):
            deliver(bus, "t/safety", b'{"command":"heartbeat"}')
        assert bus.inbox.qsize() == 4 and bus.lost == 6
        kept = [
            ("t/safety", b'{"command":"hold"}', {"command": "hold"}),
            ("t/safety", b'{"command":"resume"}', {"command": "resume"}),
            ("t/safety", b"{}", {}),
            ("t/safety", b'{"command":1}', {"command": 1}),
            ("t/safety", b'{"command":"HEARTBEAT"}', {"command": "HEARTBEAT"}),
            ("t/safety", b'"heartbeat"', {"malformed": '"heartbeat"'}),
            ("t/safety", b"[1]", {"malformed": "[1]"}),
            ("t/safety", b"", {"malformed": ""}),
            ("t/safety", b"\xff\xfe", {"malformed": "\ufffd\ufffd"}),
            ("t/safety", b"[" * 50_000, {"malformed": "[" * 40}),
            ("t/estop", b'{"command":"heartbeat"}', {"command": "heartbeat"}),
        ]
        for topic, data, _ in kept:
            deliver(bus, topic, data)
        assert bus.lost == 6
        assert bus.drain()[4:] == [(topic, expect) for topic, _, expect in kept]

        for _ in range(10):
            deliver(raw_bus, "t/safety", b'{"command":"heartbeat"}')
        assert raw_bus.inbox.qsize() == 4 and raw_bus.lost == 6
        raw_kept = [
            ("t/safety", b'{"command":"stop"}', {"command": "stop"}),
            ("t/safety", b"heartbeat", "heartbeat"),
            ("t/estop", b'{"pressed":true}', {"pressed": True}),
        ]
        for topic, data, _ in raw_kept:
            deliver(raw_bus, topic, data)
        assert raw_bus.lost == 6
        assert raw_bus.drain()[4:] == [(topic, expect) for topic, _, expect in raw_kept]
    finally:
        bus._close_wakeup()
        raw_bus._close_wakeup()


@pytest.mark.parametrize("line", ["max_speed -3 mph", "max_speed 0 mph", "max_speed 300 mph", "max_speed 1e999 mph",
                                  "blade -10 ft", "max_cut -1 ft per pass", "max_cut 50 ft per pass", "buffer -5 ft",
                                  "lift 8 yd", "grid 0 ft"])
def test_numbers_no_machine_could_mean_do_not_check(line):
    """A wrong sign or a badly wrong unit is an error when the program is checked, before anything moves."""
    key = line.split()[0]
    src = {"max_speed": SITE.replace("max_speed 4 mph", line), "blade": SITE.replace("blade 10 ft", line),
           "grid": SITE.replace("grid 2 ft", line), "buffer": SITE.replace("buffer 5 ft", line)}.get(
        key, SITE.replace("op cut; zone pad;", f"op cut; zone pad; {line};"))
    assert src != SITE
    _, diags = check(parse(src))
    assert any(d.level == "error" and "cannot be" in d.msg for d in diags), [d.msg for d in diags]


def test_a_long_run_does_not_grow():
    """Sixty thousand looks by the guard and heartbeats by the thousand leave no more memory in use than the first
    ones did."""
    g, ms = Guard(program(), "dz1", strict=True), rm.MachineSim(program(), "dz1", "x", (0.0, 0.0), human_restart=True)

    def work(n: int, t0: float) -> None:
        """What the bridge's loop asks of them."""
        for k in range(n):
            g.look((60.0 + (k % 7) / 100, 20.0, 0.0), False, now=t0 + k / 20)
            if k % 10 == 0:
                ms.control("safety", wire.safety("yard", k, ts=time.time()))
                ms.control("instantAction", act("stop", f"r{k % 5}"))
                ms.watch("vehicleLinkLost" if k % 20 else "gnssQuality")
                ms.safety_state()
    work(2000, 0.0)
    gc.collect()
    tracemalloc.start()
    try:
        work(2000, 200.0)
        first = tracemalloc.get_traced_memory()[0]
        work(60_000, 400.0)
        gc.collect()
        assert tracemalloc.get_traced_memory()[0] - first < 20_000
    finally:
        tracemalloc.stop()


def test_the_speed_limit_survives_a_stop(rig):
    """ArduPilot forgets a mission's speed limit when it goes back to AUTO after a hold and drives at its default. So
    the default is the machine's own limit, and the order's is given again while it drives."""
    r = rig()
    r.ctl.ready()
    r.order(maxSpeed=0.9)
    assert r.rover.params["WP_SPEED"] == pytest.approx(4 * 0.44704, abs=0.01)
    r.ctl.send("instantAction", act("stop"))
    assert until(lambda: r.rover.mode == 4)
    n = len(r.rover.commands)
    r.ctl.ready()
    assert until(lambda: any(c[0] == 178 and c[2] == pytest.approx(0.9) for c in r.rover.commands[n:]), timeout=5)


def test_a_machine_that_drives_too_fast_is_stopped():
    """Whatever the reason: a third faster than its max_speed (and a little) is a fault. At its limit it is not."""
    top = 4 * 0.44704
    assert drive(Guard(program(), "dz1", strict=True), 0.0, 8.0, top, True)[0] is None
    assert drive(Guard(program(), "dz1", strict=True), 0.0, 8.0, 2 * top, True)[0] == "vehicleTooFast"


def test_an_order_the_machine_does_not_have_is_not_waited_for(monkeypatch):
    """The machine dropped its order while the broker was down, and the message that said so was lost. It reports
    itself idle; after ten seconds the controller gives the pass up, and can order it again."""
    c = rc.Controller(load(EXAMPLE), EXAMPLES, Out(), rc.Clock(0, 60, 1796108400.0), log=lambda x: None)

    def report(n: str, oid: str | None = None) -> None:
        """A state message from a machine."""
        c.handle(f"dirtlathe/v0/s/{n}/state", wire.state("s", n, 1, oid, 0, 0, 0, False, 0, ts=1796108400.0))
    for n in c.machines:
        c.handle(f"dirtlathe/v0/s/{n}/connection", {"machine": n, "connectionState": "online"})
        report(n)
    c.handle("dirtlathe/v0/s/terrain", wire.terrain("s", "p", 1, (c.x0, c.y0), c.cell, (c.ny, c.nx),
                                               data=wire.encode_heights(c.z), ts=1796108400.0))
    c.t = 0.1
    c.step()
    n = next(iter(c.inflight))
    now = time.monotonic()
    report(n)                                                     # it has not got the order yet: that is normal
    monkeypatch.setattr(rc.time, "monotonic", lambda: now + 5)
    report(n, c.order_of[n])                                      # it has
    report(n)                                                     # and has dropped it
    monkeypatch.setattr(rc.time, "monotonic", lambda: now + 14)
    report(n)
    assert n in c.inflight                                        # not yet
    monkeypatch.setattr(rc.time, "monotonic", lambda: now + 16)
    report(n)
    assert n not in c.inflight and c.abandoned == 1


def test_a_frozen_people_sensor_is_noticed_in_seconds_on_a_real_site():
    """A sensor that hangs with its connection still up says nothing, and its last word was "nobody". With real
    machines that word stands for four seconds; `dirtlathe sense` says it again every second."""
    from dirtlathe.sensors import REPEAT_S
    c = rc.Controller(load(EXAMPLE), EXAMPLES, Out(), rc.Clock(), log=lambda x: None, live=True)
    c.handle("dirtlathe/v0/s/detection", wire.detection("s", "cam", 1, "clear", 0, 0))
    c.sensor_seen["cam"] -= 3 * REPEAT_S
    assert not c.apply_rules()["stop"]                            # two repeats lost are no reason to stop
    c.sensor_seen["cam"] -= 1.5
    assert c.proximity("person", "machine") == 0.0 and c.apply_rules()["stop"]


# -- what the outside audit of December 2026 found (the rest of it is in tests/test_audit.py) ------------------------
def test_a_lever_that_jams_while_the_vehicle_is_disarmed_kills_the_engine(rig):
    """The engine runs and nobody has sent the machine off yet: the autopilot is disarmed. A lever jams and the machine
    drives. A disarmed vehicle used to be taken for one that is towed, and was not judged at all: the engine ran on. It
    can drive for as long as its engine may run."""
    r = rig(speed=1.0)
    assert until(lambda: r.rover.relays == {0: True}, timeout=10)
    r.stopped("restartNeeded")
    time.sleep(0.5)
    assert not r.rover.armed
    r.rover.stuck = True
    t0 = time.time()
    assert until(lambda: r.rover.relays == {0: False}, timeout=5)
    assert time.time() - t0 < 2.0
    r.stopped("vehicleNotStopping")


def test_after_an_e_stop_the_machine_never_says_it_is_ready(rig):
    """The e-stop is pressed, released, and a person resumes. The vehicle cannot be armed again and its engine's relay
    stays off until the bridge is started again. It used to report "ok" all the same, was given orders, and its blade
    was free to move."""
    r = rig()
    r.ctl.ready()
    r.order()
    topic = wire.topic("yard", None, "estop")
    r.ctl.bus.pub(topic, {"pressed": True}, qos=1)
    r.stopped("estop")
    assert until(lambda: not r.rover.armed and r.rover.relays == {0: False}, timeout=5)
    r.ctl.bus.pub(topic, {"pressed": False}, qos=1)
    r.stopped("estopReset")
    r.ctl.resume()
    r.stopped("vehicleEmergencyStopped")
    n = len(r.ctl.states)
    r.stays_stopped()
    assert all(s["safetyState"] == "stopped" and not s["driving"] for s in r.ctl.states[n:])


def test_a_new_simulated_site_does_not_press_the_e_stop(mqtt_broker):
    """Before it starts, a simulated site removes what an earlier run left with the broker. An empty message on the
    e-stop's topic counts as a press, so an e-stop that was left pressed is released in words, and where there is none
    nothing is sent."""
    from dirtlathe.runtime.site import tidy
    model, topic = program(), wire.topic("yard", None, "estop")
    watch = Bus(mqtt_broker, "tidy-watch").start([topic])
    try:
        tidy(mqtt_broker, model)
        assert watch.drain(0.5) == []
        watch.pub(topic, wire.estop("yard", 1, True, "left pressed", ts=time.time()), qos=1, retain=True, wait=5.0)
        assert [m["pressed"] for _, m in watch.drain(5.0)] == [True]
        tidy(mqtt_broker, model)
        assert [m.get("pressed") for _, m in watch.drain(5.0)] == [False]
        late = Bus(mqtt_broker, "tidy-late").start([topic])                # and that is what the broker keeps
        try:
            assert [m.get("pressed") for _, m in late.drain(5.0)] == [False]
        finally:
            late.stop()
    finally:
        watch.clear(topic)
        watch.stop()


def test_another_component_of_the_vehicle_is_not_its_autopilot(monkeypatch):
    """A gimbal on the same vehicle (the same system id, a component id of its own) sends heartbeats, which are never
    "armed". Heard first, it is not taken for the vehicle. Its heartbeats used to end an e-stop's repeated disarm while
    the vehicle was still armed, and to hide that the autopilot had fallen silent."""
    monkeypatch.setattr(FakeRover, "gimbal", True)
    rover, v = _vehicle(watchdog=True, kill_relay=0)
    try:
        assert v.m.target_component == 1
        rover.armed = True
        assert until(lambda: v.armed, poll=v.poll)
        rover.drop_disarm = 3                                     # three are lost on the way
        v.estop()
        assert until(lambda: not rover.armed, poll=v.poll, timeout=5)
        rover.beating = False
        assert until(lambda: v.fault == "vehicleLinkLost", poll=v.poll, timeout=5)
        # Nor does another component speak for the engine kill watchdog.
        v.dog_at = 0.0
        v._take(types.SimpleNamespace(name="DLK_WDOG", value=300.0, time_boot_ms=1_000_000_000,
                                      get_type=lambda: "NAMED_VALUE_FLOAT",
                                      get_srcSystem=lambda: v.m.target_system, get_srcComponent=lambda: 154))
        assert v.dog_at == 0.0
    finally:
        _done(rover, v)


def test_a_late_heartbeat_about_the_last_order_does_not_stop_the_next():
    """One order replaces another while the vehicle drives. It is held for the upload and sent off again, and then a
    heartbeat arrives that still tells of the hold. That was taken for a vehicle that had stopped itself, and it waited
    for a person."""
    rover, v = _vehicle()
    try:
        v.upload = lambda *a, **k: None                            # the upload itself is not what is tried here
        v.armed, v.mode, v.in_auto, v.paused = True, 10, True, False
        v.start([(0.0, 0.0), (10.0, 0.0)], {"orderId": "o2"}, 1.0)
        v.pause(False)
        assert not v.paused
        v._take(types.SimpleNamespace(type=10, base_mode=128, custom_mode=4, get_type=lambda: "HEARTBEAT",
                                      get_srcSystem=lambda: v.m.target_system, get_srcComponent=lambda: 1))
        assert not v.left_auto
    finally:
        _done(rover, v)


def test_a_blade_is_not_measured_on_a_poor_fix():
    """`--blade-zero` took any height: without RTK it can be metres off and as steady as a good one."""
    from dirtlathe.runtime.mavlink import blade_zero
    port = free_port()
    rover = FakeRover(port, LAT, LON)
    rover.alt_mm, rover.origin, rover.fix = 100_000, True, 3
    rover.start()
    try:
        with pytest.raises(ValueError, match="fix good enough"):
            blade_zero(f"udpin:127.0.0.1:{port}", Frame(0.3048, 0.0, LAT, LON), 9, 1100, 99.0, seconds=1.0)
    finally:
        rover.running = False
        rover.join(5)


def test_the_firmware_tests_time_a_stop_by_the_simulators_clock():
    """The real-firmware tests time each stop. They used to take the moment a message was read, so a reader that was
    held up (a busy runner) wrote a stop down later than it was. A message read on time keeps its time; one read late
    gets the time the simulator sent it; and none is ever moved later, or earlier than it was sent."""
    from test_sitl_faults import SimClock
    c = SimClock()
    assert c.when(100.0) == 100.0                                              # nothing heard yet
    c.heard(50.00, 1050.02)                                                    # 20 ms on the way: the quickest so far
    c.heard(50.05, 1050.30)                                                    # this one was read a quarter second late
    assert c.lead == pytest.approx(1000.02)
    assert c.when(1050.30) == pytest.approx(1050.07 + SimClock.SLACK_S)        # held up: when sent, and the slack
    c.heard(50.10, 1050.125)
    assert c.when(1050.13) == pytest.approx(1050.13)                           # on time: as it was read
    assert c.when(1050.11) == pytest.approx(1050.11)                           # never later than it was read
    c.heard(50.20, 1050.21)                                                    # a quicker one: the clocks stand closer
    assert c.lead == pytest.approx(1000.01) and c.when(1052.0) == pytest.approx(1050.21 + SimClock.SLACK_S)

# -- what must not grow in a run of days -------------------------------------------------------------------------
def test_people_sensors_are_kept_track_of_only_up_to_a_number():
    """Something is kept for every people sensor heard from, by the name its message gives, for good. Under a new name
    every time that was memory without limit. Past the limit a new name is not kept: it counts as a sensor that cannot
    tell, a person everywhere, so the site stops, and a person's resume lifts that. The sensors known before go on
    being listened to, and one the program was told to expect is never one too many."""
    logs: list[str] = []
    c = rc.Controller(load(EXAMPLE), EXAMPLES, Out(), rc.Clock(), log=logs.append, live=True,
                      expect_sensors=("gate",))
    for k in range(rc.MAX_SENSORS):
        c.handle("dirtlathe/v0/s/detection", wire.detection("s", f"cam{k}", k, "clear", 0, 0))
    assert len(c.sensor_seen) == rc.MAX_SENSORS and rc.MORE_SENSORS not in c.people
    c.handle("dirtlathe/v0/s/detection", wire.detection("s", rc.MORE_SENSORS, 1, "clear", 0, 0))
    assert c.people.pop(rc.MORE_SENSORS)[2] == float("inf")                    # that name is nobody's to clear
    logs.clear()
    for k in range(5000):
        c.handle("dirtlathe/v0/s/detection", wire.detection("s", f"new{k}", k, "clear", 0, 0))
    kept = c.sensor_seen.keys() | c.people.keys() | c.sensor_beat.keys() | c.garbled | c.silent
    assert len(kept) == rc.MAX_SENSORS + 1 and c.people[rc.MORE_SENSORS][2] == float("inf")
    assert c.proximity("person", "machine") == 0.0                             # a person everywhere: the site stops
    assert sum("more than" in line for line in logs) == 1                      # said once, not five thousand times
    c.handle("dirtlathe/v0/s/detection", wire.detection("s", "gate", 1, "clear", 0, 0))   # expected: always kept
    assert "gate" in c.sensor_seen
    c.handle("dirtlathe/v0/s/detection", wire.detection("s", "cam3", 2, "person", 40.0, 40.0))
    assert c.people["cam3"][:2] == (40.0, 40.0)                                # the known ones are still heard
    c.handle("dirtlathe/v0/s/safety", wire.safety("s", 1, "resume", "looked", ts=time.time()))
    assert rc.MORE_SENSORS not in c.people


def test_rule_stops_are_kept_by_name_only_up_to_a_number():
    """A machine keeps the name of every rule that stops or holds it, as the message gives it. Past the limit a name
    that is not one of the program's rules still stops the machine, under one name for all such, and nothing more is
    kept; one of the program's own is kept by name whatever the count. A rule's resume also drops what was kept to
    hear its stop again."""
    ms = machine()
    ms.human_restart = True
    own = next(iter(ms.m.rules))
    for k in range(5000):
        ms.control("instantAction", act("stop", f"rule{k}"))
    assert len(ms.rule_stops) == rm.MAX_RULES + 1 and rm.OTHER_RULES in ms.rule_stops
    assert len(ms.rule_heard) == rm.MAX_RULES + 1 and ms.stop_reason() == "stop"
    ms.control("instantAction", act("resume", "rule3"))
    assert "rule3" not in ms.rule_stops and "rule3" not in ms.rule_heard
    ms.control("instantAction", act("hold", "yet another"))                    # past the limit a hold holds, too
    assert ms.rule_holds == {rm.OTHER_RULES}
    ms.control("instantAction", act("stop", own))                              # the program's own rule: by its name
    assert own in ms.rule_stops
    ms.control("instantAction", act("resume", own))
    assert own not in ms.rule_stops and rm.OTHER_RULES in ms.rule_stops        # and its end lifts only its own stop


def test_replans_are_counted_and_only_the_latest_kept(monkeypatch):
    """A time was kept for every replan, for ever, and only their number was ever used. The number is counted; the
    times kept are the latest."""
    from dirtlathe import sim as dsim
    monkeypatch.setattr(dsim, "REPLANS_MAX", 5)
    s = dsim.Sim(load(EXAMPLE), EXAMPLES, events=dsim.Events.none(), log=lambda x: None)
    for _ in range(12):
        s.replan(reason="test")
    assert s.replan_count == 12 and len(s.replans) == 5 and s.report()["replans"] == 12


def test_a_machine_does_not_go_by_a_controller_of_another_version_or_program(capsys):
    """The machine's computer and the site's are installed apart and each has its own copy of the program. A
    heartbeat from another version of dirtlathe, or from a controller with another program, does not count: the machine
    stays stopped for want of one, and says why once. The same version and program count, and so does a sender that
    names neither."""
    from dirtlathe import __version__

    def beats(sender: str) -> bool:
        """Whether a real machine counts three heartbeats from `sender`."""
        ms = machine()
        ms.human_restart, ms.m.digest = True, "11111111"
        ms.last_hb = -1.0e9
        for k in range(3):
            ms.control("safety", wire.safety("s", k, ts=time.time(), sender=sender))
        return ms.last_hb > 0
    assert beats(f"aaaaaaaa@{__version__}+11111111") and beats(f"aaaaaaaa@{__version__}") and beats("aaaaaaaa")
    capsys.readouterr()
    assert not beats("aaaaaaaa@0.0.1+11111111")
    err = capsys.readouterr().err
    assert err.count("runs dirtlathe 0.0.1") == 1 and "install the same on both" in err       # said once, not thrice
    assert not beats(f"aaaaaaaa@{__version__}+22222222")
    assert "another copy of the program" in capsys.readouterr().err
    # A second controller stops the machine whatever it runs: one of another version beside the first used to be
    # passed over before it was counted, and could then send its orders unnoticed.
    ms = machine()
    ms.human_restart, ms.m.digest = True, "11111111"
    for k in range(3):
        ms.control("safety", wire.safety("s", k, ts=time.time(), sender=f"aaaaaaaa@{__version__}+11111111"))
        ms.control("safety", wire.safety("s", k, ts=time.time(), sender="bbbbbbbb@0.0.1+11111111"))
    assert ms.stop_reason() == "twoControllers"


# -- for a first drive: what sets a machine going, and what cuts its engine -------------------------------------------
def test_all_clear_holds_only_for_the_moment_it_is_given():
    """A person's resume sets a real machine going. One the broker had kept from earlier, one that says no time, and one
    more than 3 s old (it was 10) are each somebody having looked at the site as it was: refused, and the machine
    stays stopped. One given now is taken. A simulated machine takes them all, as before."""
    from dirtlathe.runtime.bus import Kept

    def real() -> rm.MachineSim:
        """A real machine that a person has stopped."""
        ms = machine()
        ms.human_restart = True
        ms.control("instantAction", act("stop"))
        return ms
    fresh = wire.safety("yard", 1, "resume", ts=time.time())
    for what, msg in (("kept", Kept(fresh)), ("does not say when", wire.safety("yard", 1, "resume")),
                      ("stamped", wire.safety("yard", 1, "resume", ts=time.time() - rm.RESUME_MAX_AGE_S - 1))):
        ms = real()
        with pytest.raises(ValueError, match=f"resume refused.*{what}"):
            ms.control("safety", msg)
        with pytest.raises(ValueError, match="resume refused"):
            ms.control("instantAction", Kept(act("resume")) if what == "kept" else {**act("resume"),
                                                                                   "timestamp": msg["timestamp"]})
        assert ms.stopped, what
    ms = real()
    ms.control("safety", fresh)
    assert not ms.stopped and rm.RESUME_MAX_AGE_S == 3.0
    sim = machine()
    sim.control("instantAction", act("stop"))
    sim.control("safety", wire.safety("yard", 1, "resume"))
    assert not sim.stopped


def test_what_the_broker_had_kept_is_told_from_what_is_sent_now():
    """The bus marks a message the broker had kept: it is the same message, and can be told from one sent now."""
    from dirtlathe.runtime.bus import Kept
    bus = Bus("127.0.0.1:1", "never-connected")
    try:
        for retain in (True, False):
            bus._on_message(None, None, types.SimpleNamespace(topic="t/estop", payload=b'{"pressed":true}',
                                                              retain=retain))
        (_, kept), (_, now) = bus.drain()
        assert kept == now == {"pressed": True} and isinstance(kept, Kept) and not isinstance(now, Kept)
    finally:
        bus._close_wakeup()


def test_an_order_that_states_no_time_is_refused():
    """Whether an order is too old to drive is asked of its time. One that stated none was not asked."""
    g = Guard(program(), "dz1", 10.0, strict=True)
    window = [[40, 45], [100, 45], [100, 55], [40, 55]]
    assert "does not say when" in (g.check_order(wire.order("yard", "dz1", 1, "o1", 0, "cut", "cut", window, {}, {}),
                                                 None) or "")
    assert g.check_order(wire.order("yard", "dz1", 1, "o1", 0, "cut", "cut", window, {}, {}, ts=time.time()),
                         None) is None


def test_a_second_bridge_for_one_machine_does_not_start(rig, mqtt_broker):
    """Two bridges on one autopilot each send it the heartbeat its engine's watchdog waits for: when one crashes, the
    other keeps the engine running. A bridge that is started while one already reports for the machine ends there,
    before it has connected to the vehicle: connecting holds the vehicle and switches its relay off, and that would
    stop the first one's machine. The first is left as it was, and is not said to be offline."""
    from dirtlathe.runtime.mavlink import run_mavlink
    r = rig(speed=1.5)
    r.ctl.ready()
    r.order()
    n_modes, n_cmds, relays = len(r.rover.modes), len(r.rover.commands), dict(r.rover.relays)
    with pytest.raises(ValueError, match="another bridge already reports for machine 'dz1'"):
        run_mavlink(program(), "dz1", mqtt_broker, f"udpin:127.0.0.1:{free_port()}", Frame(0.3048, 0.0, LAT, LON),
                    max_wall_s=5, kill_relay=0)
    time.sleep(0.5)
    # The first bridge goes on giving its speed limit; nothing holds, disarms or touches the relay.
    assert r.rover.modes[n_modes:] == [] and r.rover.relays == relays == {0: True}
    assert not [c for c in r.rover.commands[n_cmds:] if c[0] in (181, 400)]
    assert r.rover.mode == 10 and r.ctl.states[-1]["driving"]
    assert not [s for s in r.ctl.states[-8:] if s.get("connectionState") == "offline"]


def test_an_order_the_broker_had_kept_is_not_taken(monkeypatch):
    """No program of dirtlathe has the broker keep an order. One that was kept is from another day, and would wait in
    a real machine's bridge for the next resume."""
    from dirtlathe.runtime.bus import Kept
    bus = Bus("127.0.0.1:1", "never-connected")
    monkeypatch.setattr(rm.MachineSim, "connect", lambda self, also=(): bus)

    class Parked:
        """A vehicle that stands there, and notes what it is given."""
        pose, fix_ok, fix_name, fault, order_error, blocked = (50.0, 50.0, 0.0), True, "rtk", None, None, None
        started, closed = 0, False

        def poll(self):
            """Nothing comes."""

        def estop(self):
            """The hardest stop."""

        def pause(self, on):
            """It stands anyway."""

        def start(self, path, order, speed):
            """An order to drive."""
            self.started += 1

        def fraction(self):
            """Nothing done."""
            return 0.0

        def done(self):
            """Not yet."""
            return False

        def close(self):
            """Let go of the vehicle."""
            self.closed = True
    v = Parked()
    window = [[40, 45], [100, 45], [100, 55], [40, 55]]
    bus.inbox.put((wire.topic("yard", "dz1", "order"),
                   Kept(wire.order("yard", "dz1", 1, "old", 0, "cut", "cut", window, {}, {}, ts=time.time()))))
    rb.run_bridge(program(), "dz1", "x", v, max_wall_s=0.6)
    assert v.started == 0 and v.closed


def test_a_machine_told_to_stop_that_cannot_be_seen_has_its_engine_cut(rig):
    """A lever is jammed, the machine is told to stop, and its position stops coming (the receiver's cable): the
    autopilot is still heard, so the machine was held, and the engine ran on for as long as the position stayed away.
    Two seconds without a position, and not seen to stand: the hardest stop."""
    r = rig(speed=1.5)
    r.ctl.ready()
    r.order()
    r.rover.stuck = True
    r.ctl.send("instantAction", wire.instant_action("yard", "dz1", 9, "stop", "test", ts=time.time()))
    r.rover.pos_on = r.rover.gps_on = False                  # its heartbeat goes on
    t0 = time.time()
    assert until(lambda: r.rover.relays == {0: False}, timeout=8)
    assert 1.5 < time.time() - t0 < 5.0 and (400, 0.0, 21196.0) in r.rover.commands


def test_a_standing_machine_that_cannot_be_seen_keeps_its_engine(rig):
    """The other side: a machine that stood, nothing asked of it, when its position stopped coming owes nothing. It is
    held, and its engine is left running."""
    standing = rig()
    standing.ctl.ready()
    assert until(lambda: standing.rover.relays == {0: True}, timeout=5)
    standing.rover.pos_on = standing.rover.gps_on = False
    time.sleep(rb.BLIND_S + 2.0)
    assert standing.rover.relays == {0: True} and (400, 0.0, 21196.0) not in standing.rover.commands
