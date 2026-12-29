"""A machine that leans too far is stopped, and one that lies on its side has its engine cut (runtime/mavlink.py)."""
import math
import time
import types

import pytest
from conftest import free_port

pytest.importorskip("paho.mqtt")
pytest.importorskip("pymavlink")
from test_faults import LAT, LON, rig  # noqa: F401 (a fixture)
from test_safety import FakeRover, until

from dirtlathe.checker import DEFAULT_MAX_SLOPE
from dirtlathe.geo import Frame
from dirtlathe.runtime.mavlink import Vehicle, lean
from dirtlathe.runtime.preflight import lean_check


def test_the_lean_is_the_slope_of_the_ground_it_stands_on():
    """Roll and pitch together, whichever way; on its side, upside down or unreadable is beyond any limit."""
    assert lean(0.0, 0.0) == 0.0
    for a in (0.1, -0.3):
        assert lean(a, 0.0) == pytest.approx(abs(math.tan(a))) and lean(0.0, a) == pytest.approx(abs(math.tan(a)))
    assert lean(0.2, 0.2) > lean(0.2, 0.0)
    # A plane that rises 0.1 one way and 0.2 the other is as steep as its fall line, not as either.
    pitch = math.atan(0.1)
    roll = math.atan(0.2 * math.cos(pitch))
    assert lean(roll, pitch) == pytest.approx(math.hypot(0.1, 0.2))
    for roll, pitch in ((math.pi / 2, 0.0), (math.pi, 0.0), (math.nan, 0.0), (0.0, math.inf - math.inf)):
        assert lean(roll, pitch) == math.inf


def test_a_machine_that_leans_too_far_stops_and_waits_for_a_person(rig):  # noqa: F811
    """Over the limit it is held within a second; back on level ground it stays held until a resume."""
    r = rig()
    r.ctl.ready()
    r.order()
    r.rover.roll = math.atan(DEFAULT_MAX_SLOPE) * 0.9                  # steep, and allowed
    time.sleep(1.0)
    assert r.rover.mode == 10 and r.ctl.latest()["safetyState"] == "ok"
    t0 = time.monotonic()
    r.rover.pitch = math.atan(DEFAULT_MAX_SLOPE) * 0.9                 # with this as well it is over
    assert until(lambda: r.rover.mode == 4, timeout=3)
    assert time.monotonic() - t0 < 1.0
    r.stopped("vehicleTilted")
    assert r.rover.relays.get(0) is not False                          # held, and its engine left running
    r.rover.roll = r.rover.pitch = 0.0
    r.stays_stopped()
    r.ctl.ready()
    assert until(lambda: r.rover.mode == 10, timeout=5)


def test_a_bump_does_not_stop_it(rig):  # noqa: F811
    """One reading over the limit, as when a track drops off a clod, is no slope."""
    r = rig()
    r.ctl.ready()
    r.order()
    for _ in range(4):
        r.rover.roll = 0.5
        time.sleep(0.12)
        r.rover.roll = 0.0
        time.sleep(0.4)
    assert r.rover.mode == 10 and r.ctl.latest()["safetyState"] == "ok"


def test_a_machine_that_rolls_over_has_its_engine_cut(rig):  # noqa: F811
    """Past 45 degrees neutral levers are not enough: the relay goes off and the vehicle is disarmed."""
    r = rig()
    r.ctl.ready()
    r.order()
    assert until(lambda: r.rover.relays.get(0) is True, timeout=3)
    r.rover.roll = 1.4
    assert until(lambda: r.rover.relays.get(0) is False and not r.rover.armed, timeout=3)
    r.stopped("vehicleRolledOver")
    r.rover.roll = 0.0
    r.stays_stopped()


@pytest.mark.parametrize("held_by", ["fence", "ekf"])
def test_a_rollover_cuts_the_engine_of_a_machine_already_held(rig, held_by):  # noqa: F811
    """A machine on its side soon loses its position, and may have been held for that first. The hold keeps the engine
    running, and it used to hide the rollover for as long as it lasted."""
    r = rig()
    r.ctl.ready()
    r.order()
    if held_by == "fence":
        r.rover.breach = True
    else:
        r.rover.ekf = 0
    assert until(lambda: r.rover.mode == 4, timeout=3)
    time.sleep(1.0)
    assert r.rover.relays.get(0) is True
    r.rover.roll = 1.4
    assert until(lambda: r.rover.relays.get(0) is False and not r.rover.armed, timeout=3)


def test_a_lean_that_is_not_reported_stops_it(rig):  # noqa: F811
    """No ATTITUDE for a second: how it stands is not known, so it stands still."""
    r = rig()
    r.ctl.ready()
    r.order()
    r.rover.roll = None
    r.stopped("vehicleTiltUnknown")
    assert until(lambda: r.rover.mode == 4, timeout=2)
    r.rover.roll = 0.0
    r.stays_stopped()


def test_the_limit_is_the_machine_s_own():
    """`max_slope` of the program reaches the vehicle: at 40 % a 30 % slope is no fault, at 20 % it is."""
    port = free_port()
    rover = FakeRover(port, LAT, LON)
    rover.origin, rover.roll = True, math.atan(0.30)
    rover.start()
    try:
        for limit, fault in ((0.40, None), (0.20, "vehicleTilted")):
            v = Vehicle(f"udpin:127.0.0.1:{port}", Frame(0.3048, 0.0, LAT, LON), max_slope=limit)
            try:
                def tilt(v=v) -> bool:
                    """Read what came, and say whether the lean is known to be what it is."""
                    v.poll()
                    return v.slope == pytest.approx(0.30, abs=1e-3)
                assert until(tilt, timeout=3)
                end = time.monotonic() + 0.6
                while time.monotonic() < end:
                    v.poll()
                    time.sleep(0.05)
                assert v.fault == fault
            finally:
                v.close()
    finally:
        rover.running = False
        rover.join(5)


def test_preflight_looks_at_the_lean():
    """Nothing reported, or more than the limit while it is parked, is wrong; a small lean is for a level to judge."""
    at = lambda r: types.SimpleNamespace(roll=r, pitch=0.0)  # noqa: E731
    assert lean_check(None, 0.25).ok is False
    assert lean_check(at(math.pi / 2), 0.25).ok is False and lean_check(at(0.4), 0.25).ok is False
    assert lean_check(at(0.02), 0.25).ok is None and "2 %" in lean_check(at(0.02), 0.25).detail
