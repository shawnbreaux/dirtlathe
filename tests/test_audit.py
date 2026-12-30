"""What the outside audit of December 2026 found, as far as it can be tried without a vehicle or a broker.

Each of these fails on the code as it was before, but for the two that say what must not have changed. The rest, which
needs the stand-in vehicle, is at the end of tests/test_faults.py."""
import contextlib
import json
import time
import types

import pytest
from conftest import EXAMPLE, EXAMPLES

from dirtlathe.checker import check, has_errors
from dirtlathe.cli import load
from dirtlathe.parser import parse

pytest.importorskip("paho.mqtt")
from dirtlathe import wire
from dirtlathe.runtime import machine as rm
from dirtlathe.runtime.bus import Bus
from dirtlathe.runtime.guard import CREEP_M, STOP_PROOF_S, Guard

SITE = """dirtlathe 0.0.2
site yard { crs "LOCAL:ft"; units ft; design "d.xml"; boundary rect (0, 0) (400, 100); grid 2 ft }
probe p { kind static; sensor lidar; rate 5 min; accuracy 0.05 ft }
machine dz1 { class dozer; blade 10 ft; max_speed 3 mph }
zone pad { role cut; area rect (20, 20) (120, 80); tolerance ±0.1 ft }
task cut { op cut; zone pad; by class dozer; spoil -> pad; until residual(pad).high < 0.1 ft }
"""
FT = 0.3048
MPH3 = 1.34                                          # m/s


def program():
    """The site above, checked."""
    model, diags = check(parse(SITE))
    assert not has_errors(diags), [d.msg for d in diags]
    return model


def drive(g: Guard, t0: float, seconds: float, speed: float, go: bool, at: float = 60.0, **how):
    """Fifty looks a second at a machine that moves along +x at `speed` m/s: the first fault and how long it took, or
    None. `how` goes to `Guard.look`."""
    for k in range(round(seconds * 50)):
        if why := g.look((at + speed * k / 50 / FT, 50.0, 0.0), go, now=t0 + k / 50, **how):
            return why, k / 50
    return None


def test_a_machine_that_drives_off_on_a_poor_fix_is_found_out():
    """Standing in HOLD with the receiver below RTK fixed, a lever jams and the machine drives off. Nothing was judged
    on a poor fix, so it went as far as it liked with the engine running. Now it is found out after some 2 to 3 m, at
    3 mph and at the 1 mph of a first test. A poor position that only wanders is still not taken for a machine."""
    for speed, limit in ((MPH3, 2.6), (0.447, 5.0)):
        g = Guard(program(), "dz1", strict=True)
        assert drive(g, 0.0, 5.0, 0.0, False, trusted=False) is None
        why, t = drive(g, 5.0, 8.0, speed, False, trusted=False)
        assert why == "vehicleNotStopping" and t < limit
    g = Guard(program(), "dz1", strict=True)
    assert drive(g, 0.0, 20.0, 0.15, False, trusted=False) is None             # 3 m in 20 s: wandering
    x = 60.0
    for k in range(20):                                                       # and it leaps a metre every other second
        assert drive(g, 20.0 + 2 * k, 2.0, 0.0, False, at=x, trusted=False) != "vehicleNotStopping"
        x += (-1) ** k / FT


@pytest.mark.parametrize("leap", [0.6, 0.7, 3.0])
def test_one_position_that_leaps_does_not_cut_the_engine(leap):
    """Standing in HOLD with an RTK fix, one position report is 0.6 m off. That used to cut the engine, as a machine
    that had crept half a metre. No machine moves so far between two reports: it is a position that jumped, which holds
    the machine until a person resumes it. What it moves by itself still counts, before the leap and after it."""
    g = Guard(program(), "dz1", strict=True)
    assert drive(g, 0.0, 3.0, 0.0, False) is None
    assert g.look((60.0 + leap / FT, 50.0, 0.0), False, now=3.02) == "vehiclePositionJump"
    assert g.look((60.0, 50.0, 0.0), False, now=3.04) == "vehiclePositionJump"          # and back
    assert drive(g, 3.06, 5.0, 0.0, False) is None
    # Creeping 0.3 m, then a leap, then creeping on: found out when it has crept half a metre in all.
    g = Guard(program(), "dz1", strict=True)
    drive(g, 0.0, 1.0, 0.0, False)
    assert drive(g, 1.0, 6.0, 0.05, False) is None                                       # 0.3 m
    at = 60.0 + 0.3 / FT + leap / FT
    assert g.look((at, 50.0, 0.0), False, now=7.0) == "vehiclePositionJump"
    why, t = drive(g, 7.02, 30.0, 0.05, False, at=at)
    assert why == "vehicleNotStopping" and 0.3 + 0.05 * t < CREEP_M + 0.05


def test_a_report_that_comes_late_is_not_a_leap():
    """A machine set off by a jammed lever is seen 0.9 m farther on after 0.7 s without a position. It could have driven
    that far, so it is no leap of the position, and it is found out at that report."""
    g = Guard(program(), "dz1", strict=True)
    for k in range(150):
        assert g.look((60.0, 50.0, 0.0), False, now=k / 50, at=k // 5 / 10) is None
    for k in range(150, 185):                                                 # looks go on, no new report comes
        assert g.look((60.0, 50.0, 0.0), False, now=k / 50, at=2.9) is None
    assert g.look((60.0 + 0.9 / FT, 50.0, 0.0), False, now=3.7, at=3.7) == "vehicleNotStopping"


@pytest.mark.parametrize("lag, rest", [(0.0, 1.2), (0.0, 1.3), (0.0, 1.4), (0.5, 1.2), (0.7, 1.3), (0.7, 1.4)])
def test_a_machine_at_rest_within_its_time_keeps_its_engine(lag, rest):
    """From 3 mph a machine brakes evenly, after a lag, and is at rest before its 1.5 s are up. The speed is measured
    over 0.6 s, so at 1.52 s it still showed the braking, and the engine of a machine that stood was cut."""
    g = Guard(program(), "dz1", strict=True)
    assert drive(g, 0.0, 4.0, MPH3, True) is None
    x0, braking = 60.0 + MPH3 * 4.0 / FT, rest - lag
    for k in range(500):
        t = k / 50
        s = min(max(t - lag, 0.0), braking)
        gone = MPH3 * (min(t, lag) + s - s * s / (2 * braking))
        assert g.look((x0 + gone / FT, 50.0, 0.0), False, now=4.0 + t) is None, t
    assert g.standing


@pytest.mark.parametrize("speed", [0.12, 0.15, 0.2, 0.3, 1.0, MPH3])
def test_a_machine_that_never_stops_is_caught_as_soon_as_before(speed):
    """The other side of the two tests above: told to stop, a machine goes on at 0.12 m/s or more. Its engine is cut at
    the first look after 1.5 s, with positions that come ten times a second, and at 0.15 m/s or more also when one of
    them comes late just then. (Slower, a late one reads as standing, and the creep limit finds it: as before.)"""
    g = Guard(program(), "dz1", strict=True)
    assert drive(g, 0.0, 4.0, MPH3, True) is None
    x0, why, t = 60.0 + MPH3 * 4.0 / FT, None, 0.0
    for k in range(100):
        t = k / 50
        at = min(k // 5 / 10, 1.4) if speed >= 0.15 and t < 1.58 else k // 5 / 10      # the one due at 1.5 s is late
        why = g.look((x0 + speed * at / FT, 50.0, 0.0), False, now=4.0 + t, at=4.0 + at)
        if why:
            break
    assert why == "vehicleNotStopping" and t <= STOP_PROOF_S + 0.021


# -- messages ------------------------------------------------------------------------------------------------------
def say(bus: Bus, topic: str, payload: bytes) -> list:
    """Deliver bytes to a bus as the broker would, and return what its owner gets to read."""
    bus._on_message(None, None, types.SimpleNamespace(topic=topic, payload=payload))
    got = []
    while not bus.inbox.empty():
        got.append(bus.inbox.get())
    return got


@pytest.mark.parametrize("payload", [b"garbage", b"", None, b"true", b"[1]", b"\xff\xfe", b"[" * 50_000],
                         ids=["words", "nothing", "none", "true", "list", "bytes", "nested"])
def test_an_e_stop_that_cannot_be_read_is_an_e_stop(payload):
    """docs/SAFETY.md promised that a garbled stop is a stop. One that was no JSON object never reached the machine."""
    bus = Bus("127.0.0.1:1", "never-connected")
    for kind, code in (("estop", "estop"), ("safety", "stop"), ("instantAction", "stop")):
        ms = rm.MachineSim(program(), "dz1", "localhost:1", (0.0, 0.0))
        for topic, msg in say(bus, wire.topic("yard", None, kind), payload):
            with contextlib.suppress(ValueError):             # reported as malformed, once it has stopped the machine
                ms.control(topic.rsplit("/", 1)[-1], msg)
        assert ms.stop_reason() == code
    assert say(bus, wire.topic("yard", None, "terrain"), payload) == []                  # elsewhere it is still nothing
    assert say(bus, "t/estop", b'{"pressed": false}') == [("t/estop", {"pressed": False})]


def test_the_controller_and_the_dashboard_take_a_garbled_e_stop_as_the_machines_do():
    """They used to pass over it, and would have shown a site at work whose machines stood still."""
    from dirtlathe.runtime import controller as rc

    class Out:
        """A bus that sends nothing."""
        def pub(self, *a, **k):
            """Nothing."""
            return True
    c = rc.Controller(load(EXAMPLE), EXAMPLES, Out(), rc.Clock(), log=lambda x: None)
    c.handle("dirtlathe/v0/yard/estop", {"malformed": "garbage"})
    assert c.estop
    c.handle("dirtlathe/v0/yard/estop", {"pressed": False})
    assert not c.estop


def test_a_robot_is_paused_before_it_is_given_an_order():
    """A VDA 5050 robot sets off on an order as soon as it has it. The pause used to be sent behind the order."""
    from dirtlathe.runtime.vda5050 import Robot
    sent = []
    v = Robot.__new__(Robot)
    v.__dict__.update(base="r", header=0, manufacturer="m", serial="s", map_id="yard", u=FT, order_id=None,
                      last_seq=0, paused_sent=False, ordered_at=0.0,
                      bus=types.SimpleNamespace(pub=lambda topic, msg, qos=0: sent.append((topic, json.dumps(msg)))))
    v.start([(0.0, 0.0), (10.0, 0.0)], {"orderId": "o1", "op": "cut"}, 1.0)
    assert [t for t, _ in sent] == ["r/instantActions", "r/order"] and "startPause" in sent[0][1]


def test_a_silent_robot_is_missed_whatever_the_clock_does(monkeypatch):
    """How long a VDA 5050 robot had been silent was taken by the time of day: with the computer's clock put back an
    hour, one that had fallen silent counted as heard from for that hour."""
    from dirtlathe.runtime import vda5050
    v = vda5050.Robot.__new__(vda5050.Robot)
    state = {"operatingMode": "AUTOMATIC", "safetyState": {"activeEmergencyStop": "NONE"}}
    v.__dict__.update(connection="ONLINE", map_id="yard", state={}, state_at=0.0, paused_sent=None, other_map=False,
                      bus=types.SimpleNamespace(drain=lambda t: [("r/state", state)]))
    v.poll()
    assert v.fault is None
    now, mono = time.time(), time.monotonic()
    monkeypatch.setattr(vda5050, "time", types.SimpleNamespace(
        time=lambda: now - 3600, monotonic=lambda: mono + vda5050.STATE_STALE_S + 1))
    assert v.fault == "vehicleLinkLost"


def test_an_order_starts_from_where_the_machine_is(monkeypatch):
    """An order that waits on the broker when the bridge starts is taken before the first state message. Its path
    used to begin at the site's origin and not at the machine."""
    from dirtlathe.runtime import bridge as rb
    bus = Bus("127.0.0.1:1", "never-connected")
    monkeypatch.setattr(rm.MachineSim, "connect", lambda self, also=(): bus)
    paths = []
    v = types.SimpleNamespace(
        pose=(70.0, 50.0, 0.0), fix_ok=True, fix_name="rtk", fault=None, order_error=None, blocked=None,
        poll=lambda: None, start=lambda path, order, speed: paths.append(path), pause=lambda on: None,
        estop=lambda: None, fraction=lambda: 0.0, done=lambda: False, close=lambda: None)
    window = [[40, 45], [100, 45], [100, 55], [40, 55]]
    bus.inbox.put((wire.topic("yard", "dz1", "order"),
                   wire.order("yard", "dz1", 1, "o1", 0, "cut", "cut", window, {}, {}, ts=time.time())))
    rb.run_bridge(program(), "dz1", "x", v, max_wall_s=0.5)
    assert paths and paths[0][0] == (70.0, 50.0)


def test_a_controller_that_cannot_start_leaves_nothing_open(monkeypatch, tmp_path):
    """The clock that does not come, a record that cannot be written, a schedule folder that cannot be made: the
    controller ended there with its broker connection, its network thread and the record file still open."""
    from dirtlathe.runtime import controller as rc
    stopped, made = [], []
    wire_ = types.SimpleNamespace(stop=lambda: stopped.append(1), pub=lambda *a, **k: None, drain=lambda *a: [],
                                  pushback=[])
    wire_.start = lambda *a: wire_
    monkeypatch.setattr(rc, "Bus", lambda *a, **k: wire_)
    init = rc.Controller.__init__
    monkeypatch.setattr(rc.Controller, "__init__", lambda self, *a, **k: made.append(self) or init(self, *a, **k))
    (tmp_path / "file").write_text("in the way")
    record = str(tmp_path / "record.jsonl")
    with pytest.raises(OSError):                                    # the record's folder is not there
        rc.run_controller(load(EXAMPLE), EXAMPLES, "x", record=str(tmp_path / "no" / "r"), wait_for_clock=False)
    assert len(stopped) == 1
    with pytest.raises(OSError):                                    # the schedule's folder is a file
        rc.run_controller(load(EXAMPLE), EXAMPLES, "x", record=record, wait_for_clock=False, program=EXAMPLE,
                          status_dir=str(tmp_path / "file"))
    assert len(stopped) == 2 and made[-1].record.closed
    from dirtlathe.runtime import bus as rbus
    monkeypatch.setattr(rbus, "wait_clock", lambda *a, **k: (_ for _ in ()).throw(SystemExit("no clock")))
    with pytest.raises(SystemExit):                                 # the simulated site is not running
        rc.run_controller(load(EXAMPLE), EXAMPLES, "x")
    assert len(stopped) == 3


class Quiet:
    """A bus that sends nothing."""
    def pub(self, *a, **k):
        """Nobody listens."""


def test_a_person_who_may_be_anywhere_is_near_before_any_machine_is_heard():
    """A people report that cannot be read means a person everywhere. Until the first machine had said where it is that
    came out as "nobody near". No machine is given work before that, so it did no harm."""
    from dirtlathe.runtime import controller as rc
    c = rc.Controller(load(EXAMPLE), EXAMPLES, Quiet(), rc.Clock(), log=lambda s: None, live=True)
    topic = "dirtlathe/v0/s/detection"
    c.handle(topic, wire.detection("s", "cam", 1, "clear", 0, 0, ts=time.time()))
    assert c.proximity("person", "machine") > 1e9
    c.handle(topic, {**wire.detection("s", "cam", 2, "person", 10, 10, ts=time.time()), "timestamp": "yesterday"})
    assert c.proximity("person", "machine") == 0.0


def test_the_measured_score_leaves_out_what_no_machine_may_work():
    """The status message's share of each finish zone within tolerance: without the cells of an exclusion, and without
    the zone itself if it has no others."""
    from dirtlathe.runtime import controller as rc
    with open(EXAMPLE, encoding="utf-8") as f:
        src = f.read()
    for area, want in (("(0, 0) (80, 100)", {"pad": 100.0}), ("(0, 0) (160, 100)", {})):
        model, diags = check(parse(src.replace(
            "stockpile sp1", f"zone keep {{ role exclusion; area rect {area} }}\nstockpile sp1", 1)))
        assert not has_errors(diags)
        c = rc.Controller(model, EXAMPLES, Quiet(), rc.Clock(), log=lambda s: None)
        c.has_survey = True
        c.meas = c.design + 5.0 * c.excl                             # on grade, but for the ground nobody may touch
        assert c.status()["measured"] == want
