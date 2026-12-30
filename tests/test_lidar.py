"""A lidar on the machine: what it stops, what it slows, and what the controller makes of it for the others.

The stand-in vehicle plays the autopilot here. The same through ArduPilot Rover's own firmware, with the times and
distances of the stops, is `test_a_lidar_on_the_machine` in `test_sitl_faults.py`. No real lidar has been tried."""
import math
import threading
import time
import types

import pytest
from conftest import EXAMPLE, EXAMPLES, errors, free_port, wire_valid

from dirtlathe import wire
from dirtlathe.checker import check, has_errors
from dirtlathe.cli import load
from dirtlathe.geo import Frame
from dirtlathe.parser import parse
from dirtlathe.runtime.lidar import (
    CLEAR_S,
    FLOOR_M_S,
    KEEP_S,
    MAX_THINGS,
    PASS_M_S,
    SILENT_S,
    Lidar,
    Things,
    distances,
    stopping_m,
)

LAT, LON, FT = 34.4459, -85.7197, 0.3048
SITE = """dirtlathe 0.0.2
site yard { crs "LOCAL:ft"; units ft; design "d.xml"; boundary rect (-50, -50) (400, 50); grid 2 ft }
probe p { kind static; sensor lidar; rate 5 s; accuracy 0.05 ft; stale_after 30 s }
machine dz1 { class dozer; blade 10 ft; blade_height 4 ft; weight 20000 lb; max_speed 3 mph%s }
zone pad { role cut; area rect (0, -20) (300, 20); tolerance ±0.1 ft }
task cut { op cut; zone pad; by dz1; max_cut 0.5 ft per pass; until residual(pad).high < 0.1 ft }
"""
WITH = "; lidar_stop 12 ft; lidar_slow 30 ft"


def program(lidar: str = WITH):
    """The site, its machine declared with these lidar settings."""
    model, diags = check(parse(SITE % lidar))
    assert not has_errors(diags), [d.msg for d in diags]
    return model


# -- the program ----------------------------------------------------------------------------------------------------
def test_a_lidar_is_declared_by_its_distances():
    """`lidar_stop` declares it; `lidar_slow` is twice that unless given. What makes no sense is an error, and a stop
    too close for the machine's speed is warned about."""
    m = program().machines["dz1"]
    assert distances(m) == pytest.approx((12 * FT, 30 * FT))
    assert distances(program("; lidar_stop 12 ft").machines["dz1"]) == pytest.approx((12 * FT, 24 * FT))
    assert distances(program("").machines["dz1"]) is None
    assert any("needs lidar_stop" in e for e in errors(SITE % "; lidar_slow 30 ft"))
    assert any("farther out" in e for e in errors(SITE % "; lidar_stop 12 ft; lidar_slow 12 ft"))
    assert errors(SITE % "; lidar_stop -1 ft") and errors(SITE % "; lidar_stop 12 lb")
    short = [d.msg for d in check(parse(SITE % "; lidar_stop 4 ft"))[1] if d.level == "warning"]
    assert any("lidar_stop is 4.0 ft" in w for w in short)
    assert not any("lidar_stop" in d.msg for d in check(parse(SITE % WITH))[1])
    assert stopping_m(1.34) > 1.3                         # the longest stop measured on the simulator was shorter


# -- what follows from what it shows --------------------------------------------------------------------------------
def test_near_silent_and_short_sighted_each_stop():
    """Something nearer than `lidar_stop` in any direction; a lidar that has failed, or is not heard to be working; one
    that cannot see as far as `lidar_stop`. An undeclared one stops nothing."""
    eye, now = Lidar(4.0, 10.0), 100.0
    assert eye.fault(now) == "lidarSilent"                # never heard from
    eye.health(True, now)
    assert eye.fault(now) is None                         # it works, and shows nothing: ArduPilot sends no distances
    for k in range(8):
        eye.distance(k, 3.9, 20.0, now)
        assert eye.fault(now) == "lidarObstacle" and eye.nearest(now) == (3.9, 45 * k)
        eye.distance(k, 20.0, 20.0, now)                  # the farthest it can see: nothing there
        assert eye.fault(now) is None and eye.nearest(now) is None
    eye.distance(25, 0.5, 20.0, now)                      # it looks down: the ground is no obstacle
    assert eye.fault(now) is None
    assert eye.fault(now + SILENT_S + 0.01) == "lidarSilent"
    eye.health(False, now)
    assert eye.fault(now) == "lidarSilent"                # said to have failed: at once
    eye.health(True, now)
    eye.distance(0, 2.9, 3.0, now)
    eye.distance(0, 3.0, 3.0, now)
    assert eye.fault(now) == "lidarRangeShort"
    other = Lidar()
    other.distance(0, 0.1, 20.0, now)
    assert other.fault(now) is None and other.allow(1.3, now) == 1.3
    assert other.report(now) == {"declared": False, "working": False, "nearestM": 0.1, "direction": 0}
    assert Lidar().report(now) is None


def test_the_speed_only_ever_goes_down():
    """From `lidar_slow` in, the nearer the slower, never under the floor and never over what the order allows; slower
    at once, faster only after a second of a freer way."""
    eye, t = Lidar(4.0, 10.0), 0.0
    for full in (0.2, 0.5, 1.34, 3.0):
        for d in (0.0, 3.0, 4.0, 5.0, 7.0, 9.99, 10.0, 15.0):
            t += 10.0
            eye.distance(0, d, 20.0, t)
            eye.allow(full, t)
            got = eye.allow(full, t + CLEAR_S)
            assert min(full, FLOOR_M_S) <= got <= full
            assert (got < full) == (d < 10.0 and full > FLOOR_M_S)
    t += 10.0
    eye.distance(0, 7.0, 20.0, t)
    assert eye.allow(1.0, t) == pytest.approx(0.5)        # half way between the two distances
    eye.distance(0, 20.0, 20.0, t + 0.1)
    assert eye.allow(1.0, t + 0.1) == pytest.approx(0.5)  # gone for a moment: dust
    eye.distance(0, 6.4, 20.0, t + 0.5)
    assert eye.allow(1.0, t + 0.5) == pytest.approx(0.4)
    eye.distance(0, 20.0, 20.0, t + 0.6)
    assert eye.allow(1.0, t + 0.6) == pytest.approx(0.4)
    assert eye.allow(1.0, t + 0.6 + CLEAR_S) == 1.0 and eye.cap is None
    # With no room between the two distances (the checker refuses that; another caller may not) it must not divide.
    tight = Lidar(4.0)
    tight.distance(0, 3.0, 20.0, t)
    assert tight.allow(1.0, t) == FLOOR_M_S and tight.fault(t) == "lidarObstacle"


# -- the bridge -----------------------------------------------------------------------------------------------------
def seeing_rover(port: int, **params):
    """A stand-in vehicle with a lidar: `near` maps directions to metres, `lidar_ok` is whether it works."""
    from test_safety import FakeRover

    class Seeing(FakeRover):
        """As the stand-in, and its autopilot reports a proximity sensor the way ArduPilot does."""

        near, lidar_ok = types.MappingProxyType({}), True

        def send_state(self):
            """Whether it works, and what it sees: nothing at all where it sees nothing."""
            super().send_state()
            self.m.mav.sys_status_send(256, 256, 256 if self.lidar_ok else 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
            for k, d in dict(self.near).items() if self.lidar_ok else ():
                self.m.mav.distance_sensor_send(0, 20, 2000, round(d * 100), 0, 10 + k, k, 0)

    rover = Seeing(port, LAT, LON)
    rover.origin = True
    rover.params.update(PRX1_TYPE=5.0, PRX2_TYPE=0.0, RNGFND1_TYPE=0.0, **params)
    return rover


def test_the_bridge_slows_stops_and_waits_for_a_person(mqtt_broker, capfd):
    """The bridge from end to end. Something comes nearer: the speed goes down. Too near: held. It goes away: held until
    a resume. It is there again: a resume does nothing. The lidar fails: held. Every state fits the wire's schema."""
    pytest.importorskip("pymavlink")
    from test_bridges import Controller
    from test_safety import until

    from dirtlathe.runtime.mavlink import run_mavlink
    port = free_port()
    rover = seeing_rover(port)
    rover.speed = 1.0
    rover.start()
    ctl = Controller(mqtt_broker, "yard", "dz1")
    bridge = threading.Thread(target=run_mavlink, daemon=True, args=(
        program(), "dz1", mqtt_broker, f"udpin:127.0.0.1:{port}", Frame(FT, 0.0, LAT, LON), 6, False, 90))
    bridge.start()

    def speeds(n: int) -> list[float]:
        """The speeds it was told since its nth command."""
        return [c[2] for c in rover.commands[n:] if c[0] == 178]

    def stopped(code: str) -> None:
        """It is stopped for that, held, and stays so."""
        ctl.wait(lambda s: s["safetyState"] == "stopped" and any(code in (e["code"], e.get("text"))
                                                                 for e in s["errors"]), timeout=5)
        assert until(lambda: rover.mode == 4, timeout=2)
        n = len(rover.modes)
        time.sleep(1.2)
        assert 10 not in rover.modes[n:]

    def goes() -> None:
        """After a person's resume it drives."""
        ctl.ready()
        assert until(lambda: rover.mode == 10 and rover.armed, timeout=5)
    try:
        ctl.ready(timeout=20)
        ctl.send("order", wire.order("yard", "dz1", 1, "o1", 0, "cut", "cut", [[0, -5], [290, -5], [290, 5], [0, 5]],
                                     {}, {"maxSpeed": 1.2}, ts=time.time()))
        ctl.wait(lambda s: s["orderId"] == "o1" and s["driving"], timeout=10)
        n = len(rover.commands)
        rover.near = {1: 6.4}                             # half way from 30 ft to 12 ft
        assert until(lambda: any(v == pytest.approx(0.6, abs=0.02) for v in speeds(n)), timeout=2), speeds(n)
        got = ctl.wait(lambda s: "slowedTo" in s.get("lidar", {}), timeout=3)
        assert got["lidar"]["direction"] == 45 and got["driving"]
        time.sleep(1.5)                                   # and the order's own limit is not given in between
        assert max(speeds(n + 1)[1:]) < 0.7
        rover.near = {}
        assert until(lambda: speeds(n)[-1] == pytest.approx(1.2), timeout=5)
        rover.near = {4: 3.0}                             # behind it: a machine on tracks turns on the spot
        stopped("lidarObstacle")
        rover.near = {}
        stopped("lidarObstacle")                          # gone, and remembered
        goes()
        rover.near = {0: 3.0}
        stopped("lidarObstacle")
        ctl.send("instantAction", wire.instant_action("yard", "dz1", 9, "resume", "test", ts=time.time()))
        stopped("lidarObstacle")                          # somebody resumes with the thing still there
        rover.near = {}
        time.sleep(1.2)
        goes()
        rover.lidar_ok = False
        stopped("lidarSilent")
        rover.lidar_ok = True
        stopped("lidarSilent")
        goes()
        for s in ctl.states[::5]:
            wire_valid("state", s)
    finally:
        ctl.close(bridge)
        rover.running = False
        rover.join(5)


@pytest.mark.parametrize("params, says", [({"PRX1_TYPE": 0.0}, "none set"), ({"RNGFND1_TYPE": 10.0}, "rangefinder")])
def test_a_declared_lidar_has_to_be_there(params, says):
    """The program declares a lidar the autopilot does not have, or one not seen to fail: the bridge does not start."""
    pytest.importorskip("pymavlink")
    from dirtlathe.runtime.mavlink import Vehicle
    port = free_port()
    rover = seeing_rover(port)
    rover.params.update(params)
    rover.start()
    try:
        with pytest.raises(ValueError, match=says):
            Vehicle(f"udpin:127.0.0.1:{port}", Frame(FT, 0.0, LAT, LON), lidar=Lidar(4.0, 10.0))
    finally:
        rover.running = False
        rover.join(5)


def test_a_lidar_nobody_declared_is_told_of(capfd):
    """The machine has one and the program does not say so: said once, reported, and nothing is stopped or slowed."""
    pytest.importorskip("pymavlink")
    from test_safety import until

    from dirtlathe.runtime.mavlink import Vehicle
    port = free_port()
    rover = seeing_rover(port)
    rover.near = {0: 0.5}
    rover.start()
    v = None
    try:
        v = Vehicle(f"udpin:127.0.0.1:{port}", Frame(FT, 0.0, LAT, LON))
        assert until(lambda: v.lidar.nearest(time.monotonic()) is not None and v.pose is not None, poll=v.poll)
        assert v.fault is None and capfd.readouterr().err.count("IT STOPS NOTHING") == 1
        assert v.lidar.report(time.monotonic())["declared"] is False
    finally:
        if v is not None:
            v.close()
        rover.running = False
        rover.join(5)


def test_a_bridge_that_cannot_read_a_lidar_does_not_start(mqtt_broker):
    """VDA 5050, OPERA: with a lidar declared they would drive as if it stopped the machine, and it would not."""
    from dirtlathe.runtime.bridge import run_bridge
    closed = []
    with pytest.raises(ValueError, match="cannot read"):
        run_bridge(program(), "dz1", mqtt_broker, types.SimpleNamespace(close=lambda: closed.append(1)))
    assert closed == [1]


def test_preflight_looks_at_the_lidar():
    """`dirtlathe preflight`: declared and there, declared and missing or dead, there and not declared."""
    pytest.importorskip("pymavlink")
    from dirtlathe.runtime.preflight import lidar_check
    has = {"PRX1_TYPE": 5.0, "PRX2_TYPE": 0.0, "RNGFND1_TYPE": 0.0}
    works = types.SimpleNamespace(onboard_control_sensors_present=256, onboard_control_sensors_health=256)
    dead = types.SimpleNamespace(onboard_control_sensors_present=256, onboard_control_sensors_health=0)
    reach = types.SimpleNamespace(max_distance=300)

    def ok(*a):
        """The one check's verdict."""
        (c,) = lidar_check(*a)
        return c.ok
    want = (4.0, 8.0)
    assert ok(want, has, works, types.SimpleNamespace(max_distance=2500)) is True
    assert ok(want, has, works, None) is None                       # no distance came: open ground, or a covered window
    assert ok(want, has, dead, None) is False and ok(want, has, None, None) is False
    assert ok(want, has, works, reach) is False                     # sees 3 m, is to stop at 4
    assert ok(want, {**has, "PRX1_TYPE": 0.0}, works, None) is False and ok(want, {}, works, None) is False
    assert ok(want, {**has, "RNGFND1_TYPE": 1.0}, works, None) is False
    assert ok(want, {**has, "PRX2_TYPE": 5.0}, works, None) is None
    assert ok(None, has, works, None) is None and lidar_check(None, {"PRX1_TYPE": 0.0}, None, None) == []


# -- the controller: one machine's lidar for them all ---------------------------------------------------------------
def test_places_seen_are_kept_forgotten_and_never_many():
    """A thing is put on the site from the machine's place and heading; another machine is none; it is forgotten after a
    minute; and however many come, no more than `MAX_THINGS` are kept."""
    t = Things(FT)
    pose = {"x": 100.0, "y": 100.0, "heading": 0.0}                  # facing +x
    see = {"declared": True, "working": True, "nearestM": 20 * FT, "direction": 90}      # to its right: -y
    t.report("a", pose, see, 9.0, [], 0.0)
    assert t.seen[0][:2] == pytest.approx((100.0, 80.0))
    t.report("a", pose, see, 9.0, [], 1.0)
    assert len(t.seen) == 1                                          # the same thing
    square = [(90.0, 70.0), (110.0, 70.0), (110.0, 90.0), (90.0, 90.0), (90.0, 70.0)]
    assert t.beside(square, 0.0, 2.0) == "a"                         # in the middle of it
    assert t.beside([(0.0, 80.0), (200.0, 80.0)], 0.0, 2.0) == "a"
    assert t.beside([(0.0, 140.0), (200.0, 140.0)], 1.5, 2.0) is None
    assert t.beside(square, 0.0, KEEP_S + 1.1) is None and not t.seen
    t.report("a", pose, see, 9.0, [(100.0, 78.0)], 0.0)              # that is another machine
    t.report("a", pose, {**see, "working": False}, 9.0, [], 0.0)
    t.report("a", pose, {**see, "nearestM": 9.1}, 9.0, [], 0.0)      # farther than it is asked to look
    assert not t.seen
    for k in range(3 * MAX_THINGS):
        t.report("a", {**pose, "x": 50.0 * k}, see, 9.0, [], 1.0)
    assert len(t.seen) == MAX_THINGS


def test_a_pass_beside_something_seen_is_driven_slowly():
    """The controller plans the example site twice, once with something a machine's lidar has just seen on it. Passes
    there are ordered at 1 mph at most, no other speed goes up, and rubbish in a state costs nothing."""
    pytest.importorskip("paho.mqtt")
    from dirtlathe.runtime import controller as rc
    model = load(EXAMPLE)
    name = next(iter(model.machines))
    model.machines[name].update(distances_of(program()))

    class Out:
        """A bus that keeps what is published."""
        def pub(self, *a, **k):
            """Nothing."""
    c = rc.Controller(model, EXAMPLES, Out(), rc.Clock(), log=lambda s: None, live=True)
    sent = []
    c.emit = lambda topic, msg: sent.append(msg)

    def state(**lidar) -> dict:
        """The machine at (100, 60), facing +x, with this from its lidar."""
        s = wire.state(model.site["name"], name, 1, None, 100.0, 60.0, 0.0, False, 0.0, "ok", [], ts=time.time())
        s["lidar"] = {"declared": True, "working": True, "nearestM": None, **lidar}
        return s
    topic = wire.topic(model.site["name"], name, "state")
    for bad in ({"nearestM": "near"}, {"nearestM": 2.0}, {"nearestM": 2.0, "direction": None}):
        c.handle(topic, state(**bad))
        assert c.mstate[name]["x"] == 100.0 and not c.things.seen
    m = c.machines[name]
    task = next(iter(model.tasks))

    def order(x: float, speed_m_s: float) -> float:
        """The speed of a pass ordered along y = 60 from x."""
        c._issue(m, task, "cut", None, [([0], [0.0], [0.0], [0.0], [0.0])], speed_m_s / c.u * 60, 0.0, {}, None,
                 path=[(x, 60.0), (x + 20.0, 60.0)])
        c.inflight.pop(m.name)
        return sent[-1]["limits"]["maxSpeed"]
    assert order(100.0, 1.3) == pytest.approx(1.3, abs=0.01)
    c.handle(topic, state(nearestM=3.0, direction=0))
    assert len(c.things.seen) == 1
    assert order(100.0, 1.3) == pytest.approx(PASS_M_S, abs=0.01)
    assert order(100.0, 0.2) == pytest.approx(0.2, abs=0.01)         # slower already: never raised
    assert order(400.0, 1.3) == pytest.approx(1.3, abs=0.01)         # somewhere else
    assert math.isfinite(c.things.seen[0][0])


def distances_of(model) -> dict:
    """The two lidar settings of that program's machine."""
    return {k: model.machines["dz1"][k] for k in ("lidar_stop", "lidar_slow")}
