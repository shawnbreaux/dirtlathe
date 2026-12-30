"""Faults that could miss a person or a stop, found in a review of 29 December 2026 and each made to happen here first.

The ones that need a broker's command, a lidar or an autopilot stand with their own: `test_obstacle.py` (the report's
answer), `test_sicklidar.py`, `test_stoptime.py`, `lua/drive_controls_harness.lua` and `test_sitl_controls.py`.
"""
from __future__ import annotations

import json
import math
import socket
import threading
import time
import types

import pytest
from conftest import EXAMPLE, EXAMPLES
from test_faults import Out, program
from test_opera_logic import Client, _action, carrier, excavator, finish, ros_stubs  # noqa: F401  (a fixture)
from test_ui import page  # noqa: F401  (a fixture)

import dirtlathe.runtime.controller as rc
from dirtlathe import wire
from dirtlathe.checker import check
from dirtlathe.cli import load
from dirtlathe.parser import parse
from dirtlathe.runtime.bus import Kept
from dirtlathe.runtime.guard import Guard

FT = 0.3048
SAFETY = "dirtlathe/v0/pad_north/safety"


# -- the controller ---------------------------------------------------------------------------------------------------
def controller():
    """The example site's controller, live, with one people sensor that sees nobody and machine rl1 at (100, 40)."""
    c = rc.Controller(load(EXAMPLE), EXAMPLES, Out(), rc.Clock(), log=lambda text: None, live=True)
    c.mstate["rl1"].update(x=100.0, y=40.0)
    hear(c, wire.detection("s", "cam", 1, "clear", 0, 0, ts=time.time()))
    assert c.proximity("person", "machine") == math.inf
    return c


def hear(c, msg):
    """One message from a people sensor."""
    c.handle("dirtlathe/v0/s/detection", msg)


def test_a_person_with_a_radius_below_nothing_is_near():
    """The radius is taken off the distance, so one of -50 moved a person beside the machine 50 ft away."""
    c = controller()
    hear(c, wire.detection("s", "cam", 2, "person", 100, 40, radius=-50.0, ts=time.time()))
    assert c.proximity("person", "machine") == 0.0
    hear(c, wire.detection("s", "cam", 3, "clear", 0, 0, ts=time.time()))
    assert c.proximity("person", "machine") == math.inf


@pytest.mark.parametrize("name", [None, "", "missing"])
def test_a_people_message_without_a_name_is_a_person_everywhere(name):
    """It was thrown away, and the last "nobody" stood. No other sensor's word takes it back: a person's resume does."""
    c = controller()
    msg = wire.detection("s", "cam", 2, "person", 100, 40, ts=time.time())
    msg["sensor"] = name
    if name == "missing":
        del msg["sensor"]
    hear(c, msg)
    hear(c, wire.detection("s", "cam", 3, "clear", 0, 0, ts=time.time()))
    assert c.proximity("person", "machine") == 0.0
    for old in (wire.safety("pad_north", 1, "resume"), wire.safety("pad_north", 1, "resume", ts=time.time() - 60),
                Kept(wire.safety("pad_north", 1, "resume", ts=time.time()))):
        with pytest.raises(ValueError, match="resume refused"):       # as the machines do
            c.handle(SAFETY, old)
    hear(c, wire.detection("s", "cam", 4, "clear", 0, 0, ts=time.time()))
    assert c.proximity("person", "machine") == 0.0
    c.handle(SAFETY, wire.safety("pad_north", 1, "resume", ts=time.time()))
    hear(c, wire.detection("s", "cam", 4, "clear", 0, 0, ts=time.time()))
    assert c.proximity("person", "machine") == math.inf


def test_a_late_person_far_away_does_not_end_a_person_everywhere():
    """A message that cannot be read means a person everywhere, until a prompt one comes. One that was held up on the
    way, with somebody far away in it, took its place."""
    c = controller()
    hear(c, {**wire.detection("s", "cam", 2, "person", 100, 40, ts=time.time()), "x": "?"})
    assert c.proximity("person", "machine") == 0.0
    hear(c, wire.detection("s", "cam", 3, "person", 100, 4000, ts=time.time() - 30))
    assert c.proximity("person", "machine") == 0.0
    hear(c, wire.detection("s", "cam", 4, "person", 100, 4000, ts=time.time()))
    assert c.proximity("person", "machine") > 1000


def test_a_late_person_far_away_does_not_replace_one_who_is_near():
    """Which of the two is right cannot be known: a person everywhere, until a prompt message. The old one was taken."""
    c = controller()
    hear(c, wire.detection("s", "cam", 2, "person", 100, 40, ts=time.time()))
    near = c.proximity("person", "machine")
    hear(c, wire.detection("s", "cam", 3, "person", 100, 4000, ts=time.time() - 30))
    assert c.proximity("person", "machine") <= near < 20
    hear(c, wire.detection("s", "cam", 4, "clear", 0, 0, ts=time.time()))
    assert c.proximity("person", "machine") == math.inf


@pytest.mark.parametrize("wrong", [{"sizeM": "2 ft"}, {"massKg": "heavy"}, {"sizeM": math.nan}, {"sizeM": [1]},
                                   {"sizeM": 10 ** 400}, {"massKg": 10 ** 400}, {"movable": 0},
                                   {"sizeM": -1.0}, {"massKg": True}, {"movable": "no"}])
def test_a_find_that_cannot_be_read_stops_the_work(wrong):
    """Taken as one that cannot be moved. It raised an error, and no stop was sent."""
    c = controller()
    c.bus.out.clear()
    c.handle("dirtlathe/v0/pad_north/obstacle", {**wire.obstacle("pad_north", 1, "rock", 0.1, ts=time.time()), **wrong})
    assert [m["command"] for t, m in c.bus.out if t == SAFETY] == ["stop"] and c.finds[-1]["stopped"]
    assert c.finds[-1]["sizeM"] in (None, 0.1)


def test_a_find_whose_place_cannot_be_read_still_stops_the_work(monkeypatch):
    """A place given as text raised an error between the verdict and the stop. And the stop is the first thing done."""
    c = controller()
    c.bus.out.clear()
    big = {**wire.obstacle("pad_north", 1, "boulder", 2.0, ts=time.time()), "x": "by the gate", "y": 3}
    c.handle("dirtlathe/v0/pad_north/obstacle", big)
    assert [m["command"] for t, m in c.bus.out if t == SAFETY] == ["stop"] and c.finds[-1]["x"] is None
    c.bus.out.clear()
    monkeypatch.setattr(c, "log", lambda text: 1 / 0)
    with pytest.raises(ZeroDivisionError):
        c.obstacle(big)
    assert [m["command"] for t, m in c.bus.out if t == SAFETY] == ["stop"]


# -- an order's time --------------------------------------------------------------------------------------------------
def test_an_order_from_the_future_is_not_taken():
    """One queued before the controller's clock was set back an hour is stamped an hour ahead: how old it is, nobody
    can say."""
    g, now = Guard(program(), "dz1", 10.0, strict=True), time.time()

    def says(ts, beat):
        """Why an order of that time is refused."""
        window = [[40, 45], [100, 45], [100, 55]]
        return g.check_order(wire.order("yard", "dz1", 1, "o", 0, "cut", "cut", window, {}, {}, ts=ts), beat)
    assert says(now, now) is None and says(now + 1, now) is None
    for beat in (now, None):
        assert "orderStale" in (says(now + 3600, beat) or "") and "orderStale" in (says(now - 3600, beat) or "")


@pytest.mark.parametrize("wrong", [{"deposit": {"stockpile": ["a"]}}, {"limits": {"maxSpeed": 10 ** 400}},
                                   {"window": [[10 ** 400, 0], [1, 1], [2, 2]]}, {"op": ["cut"]}, {"deposit": 5}])
def test_an_order_that_makes_no_sense_ends_the_one_before(wrong):
    """It was thrown away, and the machine went on with the old one, which the controller no longer wants."""
    from dirtlathe.runtime.bridge import _take
    from dirtlathe.runtime.machine import MachineSim
    m = program()
    ms, g, started = MachineSim(m, "dz1", "unused", (50.0, 50.0)), Guard(m, "dz1", 10.0, strict=True), []
    adapter = types.SimpleNamespace(start=lambda *a: started.append(a))
    good = wire.order("yard", "dz1", 1, "o1", 0, "cut", "cut", [[40, 45], [100, 45], [100, 55]], {}, {}, ts=time.time())
    assert _take(ms, g, adapter, good) is None and ms.order["orderId"] == "o1" and len(started) == 1
    assert "orderInvalid" in _take(ms, g, adapter, {**good, "orderId": "o2", **wrong})
    assert ms.order == {"orderId": "o2"} and not ms.waiting and len(started) == 1


# -- a VDA 5050 robot -------------------------------------------------------------------------------------------------
def robot():
    """A robot that is at work on an order, as the bridge has it: (the adapter, what it sent, what it will hear)."""
    from dirtlathe.runtime import vda5050
    sent, inbox = [], []
    v = vda5050.Robot.__new__(vda5050.Robot)
    v.__dict__.update(base="r", header=0, manufacturer="m", serial="s", map_id="yard", u=1.0, order_id="o1", last_seq=2,
                      paused_sent=False, paused_at=-math.inf, ordered_at=time.monotonic(), pose=None, state={},
                      state_at=-math.inf, connection="ONLINE", other_map=False)

    def pub(topic, msg, qos=0):
        """Keep the names of the actions."""
        sent.extend(a["actionType"] for a in msg["actions"])

    def drain(timeout):
        """Hand over what has come."""
        out, inbox[:] = list(inbox), []
        return out
    v.bus = types.SimpleNamespace(pub=pub, drain=drain)
    return v, sent, inbox


def state(**more):
    """A state message of a robot in order."""
    return ("r/state", {"operatingMode": "AUTOMATIC", "orderId": "o1", "driving": False, "mobileRobotPosition": {
        "x": 1.0, "y": 2.0, "theta": 0.0, "mapId": "yard", "localized": True}, **more})


def test_a_pause_lost_with_the_link_is_sent_again(monkeypatch):
    """Sent into a lost link it is gone, and it was never sent again: the robot came back and drove on."""
    from dirtlathe.runtime import vda5050
    v, sent, inbox = robot()
    inbox += [state(), ("r/connection", {"connectionState": "CONNECTION_BROKEN"})]
    v.poll()
    v.pause(True)
    v.pause(True)
    assert sent == ["startPause"]                                        # once a change, not every cycle
    inbox += [("r/connection", {"connectionState": "ONLINE"})]
    v.poll()
    v.pause(True)
    assert sent == ["startPause"] * 2
    # Silent for longer than a robot may be, while its connection was never said to be broken.
    v.state_at -= vda5050.STATE_STALE_S + 1
    inbox += [state()]
    v.poll()
    v.pause(True)
    assert sent == ["startPause"] * 3
    # One that says itself that it drives on, or is not paused, is told again, though not in every cycle.
    for word in ({"driving": True}, {"paused": False}):
        sent.clear()
        v.paused_at -= vda5050.PAUSE_AGAIN_S + 1
        inbox += [state(**word)]
        v.poll()
        v.pause(True)
        v.pause(True)
        assert sent == ["startPause"], word
    inbox += [state(paused=True)]
    v.poll()
    v.paused_at -= 10
    v.pause(True)
    assert sent == ["startPause"]
    v.pause(False)
    inbox += [("r/connection", {"connectionState": "ONLINE"})]
    v.poll()
    v.pause(False)
    assert sent == ["startPause", "stopPause"]                           # a release is not repeated


def test_a_robot_on_another_map_is_nowhere_on_this_one():
    """It kept the last place it had here, and no fault was told."""
    v, _, inbox = robot()
    inbox += [state()]
    v.poll()
    assert v.pose == (1.0, 2.0, 0.0) and v.fault is None
    there = {"x": 1.0, "y": 2.0, "theta": 0.0, "mapId": "hall 2", "localized": True}
    inbox += [state(mobileRobotPosition=there)]
    v.poll()
    assert v.pose is None and v.fault == "vehicleOtherMap"
    inbox += [state()]
    v.poll()
    assert v.pose == (1.0, 2.0, 0.0) and v.fault is None
    inbox += [state(mobileRobotPosition={**there, "mapId": "yard", "x": "one"})]
    v.poll()
    assert v.pose is None                                                # a place that cannot be read is none


# -- OPERA machines ---------------------------------------------------------------------------------------------------
def test_a_stop_while_the_dump_controller_is_awaited_keeps_the_vessel_down(ros_stubs):  # noqa: F811
    """The machine stands, the vessel's controller is not there yet, and an e-stop comes. When the controller came, the
    vessel went up."""
    dumper = Client(ready=False)

    def wait_for_server(timeout_sec=0.0):
        """As the real one: until it is there."""
        end = time.monotonic() + timeout_sec
        while not dumper.ready and time.monotonic() < end:
            time.sleep(0.01)
        return dumper.ready
    dumper.wait_for_server = wait_for_server
    c = carrier(dumper=dumper, SetDumpAngle=_action("Dump"))
    c.start([(0, 30), (65, 65)], {"deposit": {"window": [[60, 60], [70, 60], [70, 70], [60, 70]]}}, None)
    c.pause(False)
    c.odom.pose = (65.0, 65.0, 0.0)
    finish(c.nav.accept())
    try:
        time.sleep(0.8)
        assert c.state == "dumping" and dumper.sent == []
        c.estop()
        dumper.ready = True
        time.sleep(0.8)
        assert dumper.sent == []
        c.pause(False)                                                   # a person's resume
        end = time.monotonic() + 5
        while not dumper.sent and time.monotonic() < end:
            time.sleep(0.01)
        assert [g.target_angle for g, *_ in dumper.sent] == [1.0]
    finally:
        c.state = "idle"
        if dumper.sent:
            finish(dumper.accept(0), success=False)


def test_only_the_arms_own_joints_count_as_hearing_from_it(ros_stubs):  # noqa: F811
    """A lamp's or a track's joint kept the arm "heard from", and the angles that never came were taken as 0."""
    e = excavator([], [])
    e.q, e.q_at = {}, {}
    names = list(e.ik.names)
    e._joints(types.SimpleNamespace(name=["track_left"], position=[1.0]))
    assert e.fault == "vehicleLinkLost"
    e._joints(types.SimpleNamespace(name=names[:-1], position=[0.1] * (len(names) - 1)))
    assert e.fault == "vehicleLinkLost"
    e._joints(types.SimpleNamespace(name=names[-1:], position=[math.nan]))
    assert e.fault == "vehicleLinkLost"
    e.target_surface = lambda order: (None, None)
    with pytest.raises(ValueError, match="noJointAngles"):
        e.plan({})
    e._joints(types.SimpleNamespace(name=names[-1:], position=[0.2]))      # in two messages is as good as in one
    assert e.fault is None
    e.q_at[names[0]] -= 60
    assert e.fault == "vehicleLinkLost"


# -- a program's own rules --------------------------------------------------------------------------------------------
@pytest.mark.parametrize("rule, good", [
    ("when proximity(person, machine) < -20 ft; do stop all", False),
    ("when proximity(person, machine) < 0 ft; do stop all", False),
    ("when -(20 ft) > proximity(person, machine); do stop all", False),
    ("when proximity(person, machine) < 2 * 10 ft; do stop all", True),
    ("when age(sky) > -5 min; do stop all", False),
    ("when weather(rain) > -1 in/h; do stop all", False),
    ("when compaction(PAD) < 950 %; do alert \"x\"", False),
    ("when residual(PAD) > -1 ft; do alert \"x\"", True),
    ("when proximity(person, machine) < 20 ft; do slow -3 mph all", False),
    ("when proximity(person, machine) < 20 ft; do slow 0 mph all", False),
    ("when proximity(person, machine) < 20 ft; do slow 1000000 mph all", False),
    ("when proximity(person, machine) < 20 ft; do slow 3 mph all", True)])
def test_a_rule_that_cannot_work_is_refused(rule, good):
    """A stop at less than -20 ft never comes, and looked like protection."""
    m = load(EXAMPLE)
    rule = rule.replace("PAD", next(n for n, z in m.zones.items() if z["role"] != "exclusion")).replace(
        "sky", next(iter(m.probes)))
    with open(EXAMPLE, encoding="utf-8") as f:
        src = f.read()
    errors = [d.msg for d in check(parse(src + f"\nrule extra {{ {rule} }}\n"))[1] if d.level == "error"]
    assert (errors == []) is good, errors


@pytest.mark.parametrize("machine", ["machine x { class excavator; lift -1000 ton }",
                                     "machine x { class loader; bucket -50 yd3; lift 2 ton; bucket_width 6 ft }",
                                     "machine x { class dozer; blade_height -4 ft; weight 20 ton }",
                                     "machine x { class dozer; blade_height 4 ft; weight 0 ton }",
                                     "machine x { class dozer; max_object -1 ft }",
                                     "machine all { class roller }", "machine person { class roller }"])
def test_a_machine_that_cannot_be_is_refused(machine):
    """A weight below nothing, or a name that a rule already uses for something else (`do stop all`)."""
    with open(EXAMPLE, encoding="utf-8") as f:
        src = f.read()
    assert [d for d in check(parse(src + f"\n{machine}\n"))[1] if d.level == "error"]
    fine = "\nmachine x { class dozer; blade_height 4 ft; weight 20 ton; max_object 0 ft }\n"
    assert not [d for d in check(parse(src + fine))[1] if d.level == "error"]


# -- the pages --------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("length", ["-1", "-300000000", "many", "1e9", "+5"])
@pytest.mark.parametrize("path", ["/api/estop", "/api/pair", "/api/upload"])
def test_a_request_without_an_end_is_refused_before_it_is_read(page, path, length):  # noqa: F811
    """A length of -1 was read until the sender hung up, before anybody was asked who they are."""
    port = int(page[0].url.rsplit(":", 1)[1].strip("/"))
    with socket.create_connection(("127.0.0.1", port), timeout=5) as s:
        s.sendall(f"POST {path} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nContent-Length: {length}\r\n\r\n".encode())
        assert b" 400 " in s.recv(4096).split(b"\r\n", 1)[0]             # at once: nothing more was sent


def test_the_map_shows_the_last_change():
    """An e-stop within 0.2 s of the message before it, and then silence: the map went on showing the site at work."""
    import queue

    from dirtlathe.monitor import Frames, _relay
    fr, shown = Frames(load(EXAMPLE), EXAMPLES), queue.Queue()
    site = "pad_north"
    batches = [[(f"dirtlathe/v0/{site}/estop", {"pressed": p})] for p in (False, True)]
    end = time.monotonic() + 1.0

    def drain(timeout):
        """The two messages one after the other, and then nothing until the site ends."""
        if batches:
            return batches.pop(0)
        time.sleep(0.02)
        return [(f"sim/{site}/end", {})] if time.monotonic() > end else []
    _relay(fr, types.SimpleNamespace(drain=drain), site, None, [shown], threading.Lock())
    frames = list(shown.queue)
    assert len(frames) == 2 and json.dumps(frames[0]) != json.dumps(frames[1])


def test_a_damaged_entry_does_not_keep_the_console_from_starting(tmp_path, monkeypatch):
    """One phone's entry without its hash ended the start with an error. And a phone unused for a year is let go while
    the console runs, not only when it starts."""
    from dirtlathe import remote
    path = tmp_path / "devices.json"
    d = remote.Devices(str(path))
    secret = d.redeem(d.new_code(), "phone")
    kept = json.loads(path.read_text())
    bad = {"a": {}, "b": 7, "c": {"hash": 5, "name": "x", "paired": 1}, "d": {"hash": "h", "name": "x", "paired": "m"}}
    path.write_text(json.dumps({"devices": {**kept["devices"], **bad}}))
    d = remote.Devices(str(path))
    cookie = f"{remote.COOKIE}={secret}"
    assert len(d.listing()) == 1 and d.who(cookie)
    now = time.time()
    monkeypatch.setattr(remote.time, "time", lambda: now + remote.SESSION_S + 60)
    assert d.who(cookie) is None
    for junk in ("[]", '{"devices": 5}', "7"):
        path.write_text(junk)
        assert remote.Devices(str(path)).listing() == []


# -- heights ----------------------------------------------------------------------------------------------------------
def test_a_receivers_height_on_a_site_surveyed_in_feet():
    """A receiver speaks metres whatever the survey file is in: 450 m is 1,476.4 ft, and not 450 ft."""
    from test_field import _gga

    from dirtlathe.geo import Frame
    from dirtlathe.survey import nmea_states, parse_gga
    for world in (1.0, FT):
        f = Frame(FT, 0.0, 34.4, -85.7, world_m=world)
        line = _gga(34.4, -85.7)
        (got,) = nmea_states([line], f, "s", "dz1")
        assert got["pose"]["z"] == pytest.approx(parse_gga(line)["alt"] / FT, abs=1e-3)


def test_the_blade_over_ground_nobody_measured(tmp_path):
    """Half the edge over ground without a height ended `dirtlathe blade` with an error."""
    from test_gradebox import FRAME, HEIGHT, yard

    from dirtlathe.aog import Fix
    from dirtlathe.runtime.blade import Surface
    from dirtlathe.runtime.gradebox import GradeBox
    _, g = yard(tmp_path)
    for tilt in (False, True):
        s = Surface(g, 10.0)
        s.ground[:] = 251.0
        s.target[:] = 250.0
        half = g.ys > 52
        s.target[half, :] = math.nan
        s.ground[half, :] = math.nan
        lat, lon = (float(v) for v in FRAME.local_to_wgs84(50.0, 50.0))
        roll = 0.0 if tilt else None
        got = GradeBox(s, FRAME, HEIGHT, tilt=tilt).step(Fix(lat, lon, 254.3, 4, heading=90.0, roll=roll), 0.0, 0.0)
        assert got.state == "grade" and math.isfinite(got.high)


def test_a_lean_that_is_no_number_is_too_far():
    """`math.cos` raises for infinity, and the message with it was dropped."""
    from dirtlathe.runtime.mavlink import lean
    for bad in (math.inf, -math.inf, math.nan):
        assert lean(bad, 0.0) == lean(0.0, bad) == math.inf


def test_controls_are_found_in_any_letter_case():
    """As its help says."""
    from dirtlathe.controls import machines
    assert machines("Dozer") == machines("dozer") != []
