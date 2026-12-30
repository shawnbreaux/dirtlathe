"""`dirtlathe preflight`: what each value means, and the whole command against the stand-in vehicle and a broker.

Its parameter names are tried on the real firmware in `test_sitl_faults.py`."""
import json
import time
from types import SimpleNamespace

import pytest

pytest.importorskip("paho.mqtt")
from dirtlathe import wire
from dirtlathe.checker import check
from dirtlathe.cli import main
from dirtlathe.geo import Frame
from dirtlathe.parser import parse
from dirtlathe.runtime.bus import Bus
from dirtlathe.runtime.mavlink import VEHICLE_SETUP
from dirtlathe.runtime.preflight import (
    broker_checks,
    mark_check,
    param_checks,
    position_checks,
    program_checks,
    run_preflight,
    version_check,
    yaw_check,
)

# Settings with nothing wrong: relay 0 on output 11 of the autopilot on the buy list, levers on outputs 1 and 3.
RIGHT = {"SCR_ENABLE": 1, "DLK_RELAY": -1, "RELAY1_FUNCTION": 1, "RELAY1_PIN": 60, "RELAY1_DEFAULT": 0,
         "RELAY1_INVERTED": 0, "SERVO1_FUNCTION": 73, "SERVO3_FUNCTION": 74, "SERVO11_FUNCTION": -1,
         "ARMING_SKIPCHK": 0, "EK3_SRC1_YAW": 1, "COMPASS_ENABLE": 1, "COMPASS_DEV_ID": 97539,
         "MAV_GCS_SYSID_HI": 0,
         **{names[0]: want for names, want, _ in VEHICLE_SETUP}}
SITE = """dirtlathe 0.0.2
site yard { crs "LOCAL:ft"; units ft; design "d.xml"; boundary rect (0, 0) (200, 100); grid 2 ft }
probe p { kind static; sensor lidar; rate 5 s; accuracy 0.05 ft }
machine dz1 { class dozer; blade 4 ft; max_speed 1 mph }
zone pad { role cut; area rect (0, 0) (200, 100); tolerance ±0.1 ft }
task t { op cut; zone pad; by dz1; until in_tolerance(pad) }
"""


def of(checks) -> dict:
    """The checks by name: whether each is ok."""
    return {c.name: c.ok for c in checks}


def test_the_right_settings_pass():
    """With everything as it should be, nothing is wrong and nothing is left to look at."""
    assert set(of(param_checks(RIGHT, 0)).values()) == {True}


@pytest.mark.parametrize("name, value, what", [
    ("RELAY1_DEFAULT", 1, "kill relay"),              # on at power-up: the engine runs with nobody watching
    ("RELAY1_INVERTED", 1, "kill relay"),             # off is on
    ("RELAY1_FUNCTION", 0, "kill relay"),
    ("RELAY1_PIN", -1, "kill relay"),
    ("RELAY1_PIN", None, "kill relay"),
    ("SCR_ENABLE", 0, "engine kill watchdog"),
    ("DLK_RELAY", None, "engine kill watchdog"),      # the script is not on board
    ("SERVO3_FUNCTION", 73, "drive outputs"),         # both levers on one side
    ("SERVO1_FUNCTION", 26, "drive outputs"),         # set up as a car that steers
    ("ARMING_SKIPCHK", 8, "arming checks"),
    ("COMPASS_DEV_ID", 0, "heading"),                 # set to a compass that is not there
])
def test_one_wrong_setting_is_found(name, value, what):
    """Each mistake that can be typed in is named, and only its own line changes."""
    p = {**RIGHT, name: value}
    if value is None:
        del p[name]
    got = of(param_checks(p, 0))
    assert got.pop(what) is False and set(got.values()) == {True}


def test_what_the_bridge_sets_is_no_mistake():
    """A new autopilot: the bridge will set these, and it has to be restarted for one. No kill relay is wrong."""
    c = next(c for c in param_checks({**RIGHT, "OA_TYPE": 0, "FS_GCS_TIMEOUT": 5}, 0) if c.name == "bridge's settings")
    assert c.ok is None and "OA_TYPE" in c.detail and "RESTART" in c.detail
    assert of(param_checks(RIGHT, None))["engine kill"] is False
    # A range of ground stations that takes in an operator's laptop: the bridge takes it away. One that does not is
    # nothing to say.
    c = next(c for c in param_checks({**RIGHT, "MAV_GCS_SYSID_HI": 255}, 0) if c.name == "bridge's settings")
    assert c.ok is None and "MAV_GCS_SYSID_HI" in c.detail
    assert of(param_checks({**RIGHT, "MAV_GCS_SYSID_HI": 254}, 0))["bridge's settings"] is True
    unread = {k: v for k, v in RIGHT.items() if k != "MAV_GCS_SYSID_HI"}                 # not read is not "no range"
    assert of(param_checks(unread, 0))["bridge's settings"] is None
    older = {("SYSID_MYGCS" if k == "MAV_GCS_SYSID" else k): v for k, v in unread.items()}   # Rover 4.6: neither name
    assert of(param_checks(older, 0))["bridge's settings"] is True
    old = {k: v for k, v in RIGHT.items() if k != "ARMING_SKIPCHK"}
    assert of(param_checks({**old, "ARMING_CHECK": 1}, 0))["arming checks"] is True      # Rover 4.6 and older
    assert of(param_checks({**old, "ARMING_CHECK": 0}, 0))["arming checks"] is False
    assert of(param_checks(old, 0))["arming checks"] is None


def test_where_the_heading_comes_from():
    """A heading worked out from movement is for a person to judge. Set to the receiver's, it is good only with a
    receiver that has two antennas: the setting alone used to pass, also with the one-antenna Unicore of the buy list
    (GPS1_TYPE 24), which gives none. A receiver of another kind, or one that could not be read, is to be looked at."""
    def heading(**p):
        return next(c for c in param_checks({**RIGHT, "COMPASS_DEV_ID": 0, **p}, 0) if c.name == "heading")
    for source, ok in ((8, None), (6, None)):
        assert heading(EK3_SRC1_YAW=source).ok is ok
    for source in (2, 3):
        assert heading(EK3_SRC1_YAW=source, GPS1_TYPE=25).ok is True                  # a UM982 set up as one
        assert heading(EK3_SRC1_YAW=source, GPS1_TYPE=17, GPS2_TYPE=18).ok is True    # two u-blox receivers
        assert heading(EK3_SRC1_YAW=source, GPS_TYPE=17, GPS_TYPE2=18).ok is True     # Rover 4.5's names
        assert heading(EK3_SRC1_YAW=source, GPS1_TYPE=22, GPS2_TYPE=23).ok is True    # a pair on DroneCAN
        # Half a pair gives no heading: alone it is wrong, beside a receiver of another kind it is to be looked at.
        assert heading(EK3_SRC1_YAW=source, GPS1_TYPE=17, GPS2_TYPE=0).ok is False
        assert heading(EK3_SRC1_YAW=source, GPS1_TYPE=22).ok is False
        assert heading(EK3_SRC1_YAW=source, GPS_TYPE=1, GPS_TYPE2=18).ok is None
        assert heading(EK3_SRC1_YAW=source, GPS1_TYPE=17, GPS2_TYPE=23).ok is None    # halves of different pairs
        wrong = heading(EK3_SRC1_YAW=source, GPS1_TYPE=24, GPS2_TYPE=0)
        assert wrong.ok is False and "GPS1_TYPE is 24" in wrong.detail and "GPS2" not in wrong.detail
        assert heading(EK3_SRC1_YAW=source, GPS1_TYPE=1).ok is None                   # "find out": which is it?
        unread = heading(EK3_SRC1_YAW=source)
        assert unread.ok is None and "could not be read" in unread.detail


def test_a_heading_has_to_be_coming():
    """With the autopilot set to the receiver's heading: one is there, the receiver cannot give one just now, it is not
    set up to, or it did not report at all. North is 36000, never 0."""
    def gps(yaw):
        return SimpleNamespace(yaw=yaw)
    assert yaw_check(gps(9050)).ok is True and "90.5 degrees" in yaw_check(gps(9050)).detail
    assert yaw_check(gps(36000)).ok is True and "0.0 degrees" in yaw_check(gps(36000)).detail
    assert yaw_check(gps(65535)).ok is False and "both antennas" in yaw_check(gps(65535)).detail
    assert yaw_check(gps(0)).ok is False and "not set up" in yaw_check(gps(0)).detail
    assert yaw_check(gps(0), gps(18000)).ok is True                                   # it comes from the second one
    # Two receivers, and the second one's report did not come: the first one's 0 settles nothing.
    assert yaw_check(gps(0), None, second=True).ok is None
    assert yaw_check(gps(0), gps(0), second=True).ok is False
    assert yaw_check(None).ok is None
    assert yaw_check(SimpleNamespace()).ok is None                                    # MAVLink 1: no such field


def test_the_program():
    """1 mph and a boundary, or it is said."""
    model, _ = check(parse(SITE))
    assert of(program_checks(model, "dz1")) == {"work area": True, "speed": True}
    fast, _ = check(parse(SITE.replace("1 mph", "3 mph").replace("; boundary rect (0, 0) (200, 100)", "")))
    assert of(program_checks(fast, "dz1")) == {"work area": False, "speed": None}


def test_the_position():
    """RTK fixed with a small error, trusted, standing, on the site; and each of them gone wrong."""
    gps = SimpleNamespace(fix_type=6, h_acc=14, satellites_visible=20)
    calm = {"ok": True, "fastest_m_s": 0.02, "limit_m_s": 0.1, "spread_m": 0.02, "seconds": 10.0}
    yard = [(0, 0), (10, 0), (10, 10), (0, 10)]
    assert set(of(position_checks(gps, True, calm, (5, 5), yard, 6)).values()) == {True}
    assert of(position_checks(gps, True, calm, (50, 5), yard, 6))["on the site"] is False
    assert of(position_checks(gps, False, calm, (5, 5), yard, 6))["autopilot's position"] is False
    for bad in ({"fix_type": 5}, {"h_acc": 400}):
        assert of(position_checks(SimpleNamespace(**{**vars(gps), **bad}), True, calm, (5, 5), yard, 6))["fix"] is False
    assert of(position_checks(None, None, None, None, yard, 6)) == {
        "fix": False, "autopilot's position": None, "standing still": False, "on the site": False}   # nothing came


def test_a_mark_needs_two_good_readings_ten_minutes_apart():
    """One good reading is not enough; a second too soon, or one from yesterday, is not a second one. Either being off
    is a failure: a base that was moved, a wrong origin."""
    mark, now, ft = (30.0, 40.0), 1.0e9, 0.3048
    first, row = mark_check((30.05, 40.0), mark, ft, 6, [], now - 700)
    assert first.ok is None and row["off_m"] == pytest.approx(0.015, abs=0.001)
    again = mark_check((30.0, 40.1), mark, ft, 6, [row], now)[0]
    assert again.ok is True and "12 minutes ago" in again.detail
    assert mark_check((30.0, 40.1), mark, ft, 6, [row], now - 400)[0].ok is None            # five minutes: too soon
    assert mark_check((30.0, 40.1), mark, ft, 6, [row], now + 86_400)[0].ok is None         # yesterday's
    assert mark_check((30.3, 40.0), mark, ft, 6, [row], now)[0].ok is False                 # 9 cm off now
    bad = mark_check((31.0, 40.0), mark, ft, 6, [], now - 700)[1]
    assert mark_check((30.0, 40.0), mark, ft, 6, [bad], now)[0].ok is False                 # it was off then


def test_a_mark_read_badly_is_no_reading():
    """Without the fix that is needed, or jumping about: wrong now, and no first reading for a later one."""
    mark, now, ft = (30.0, 40.0), 1.0e9, 0.3048
    for bad in ({"fix": 5}, {"spread_m": 0.2}):
        kw = {"fix": 6, "spread_m": 0.0, **bad}
        got, row = mark_check(mark, mark, ft, kw["fix"], [], now - 700, kw["spread_m"])
        assert got.ok is False
        assert mark_check(mark, mark, ft, 6, [row], now)[0].ok is None


def test_the_firmware():
    """The version the failsafes were measured on, another one, and something that is not a rover."""
    assert version_check(SimpleNamespace(flight_sw_version=0x040703FF), 10).ok is True
    assert version_check(SimpleNamespace(flight_sw_version=0x040800FF), 10).ok is None
    assert version_check(None, 10).ok is None and version_check(None, 2).ok is False


def test_the_broker(mqtt_broker, monkeypatch):
    """An open broker is wrong. A pressed e-stop and a clock that is off are seen; with no controller the clocks cannot
    be compared."""
    monkeypatch.delenv("DIRTLATHE_BROKER_USER", raising=False)
    assert of(broker_checks("yard", mqtt_broker, 0.5)) == {"broker": False, "site e-stop": True, "clocks": None}
    b = Bus(mqtt_broker, "site").start([])
    try:
        press = wire.estop("yard", 1, True, "test", ts=time.time())
        b.pub(wire.topic("yard", None, "estop"), press, retain=True, qos=1)
        b.pub(wire.topic("yard", None, "safety"), wire.safety("yard", 1, ts=time.time() - 30), retain=True, qos=1)
        time.sleep(0.3)
        assert of(broker_checks("yard", mqtt_broker, 0.5)) == {"broker": False, "site e-stop": False, "clocks": False}
    finally:
        b.stop()


def test_against_the_stand_in_vehicle(tmp_path, capsys):
    """The whole command on a vehicle with nothing wrong, on its mark; then with its levers not set up. It writes no
    parameter and sends no heartbeat, command or mode."""
    pytest.importorskip("pymavlink")
    from conftest import free_port
    from test_safety import FakeRover

    from dirtlathe.landxml import write_grid_tin
    import numpy as np  # isort: skip
    lat, lon = 34.4459, -85.7197
    frame = Frame(0.3048, 0.0, lat, lon)
    at = frame.local_to_wgs84(50.0, 50.0)
    xs, ys = np.arange(-4.0, 209.0, 8.0), np.arange(-4.0, 109.0, 8.0)
    write_grid_tin(str(tmp_path / "d.xml"), "FG", xs, ys, np.full((len(ys), len(xs)), 100.0), "ft")
    (tmp_path / "yard.dirt").write_text(SITE)
    model, _ = check(parse(SITE))
    port = free_port()
    url = f"udpin:127.0.0.1:{port}"
    rover = FakeRover(port, float(at[0]), float(at[1]))
    rover.origin, rover.h_acc = True, 14
    rover.params = {k: float(v) for k, v in RIGHT.items()}
    rover.start()
    marks = tmp_path / "marks.jsonl"
    try:
        got = of(run_preflight(model, "dz1", url, frame, 0, mark=(50.0, 50.0), marks=str(marks), seconds=3.0))
        assert {k for k, ok in got.items() if ok is None} == {"firmware", "lean", "known mark"}, got   # one reading
        assert False not in got.values() and got["on the site"] and got["standing still"]
        assert json.loads(marks.read_text())["off_m"] < 0.02
        rover.pos_on = rover.gps_on = False                            # nothing comes any more: nothing passes
        gone = of(run_preflight(model, "dz1", url, frame, 0, mark=(50.0, 50.0), seconds=1.5))
        assert gone["fix"] is False and gone["known mark"] is False
        assert gone["on the site"] is False and gone["standing still"] is False
        rover.pos_on = rover.gps_on = True
        # Set to the receiver's heading, with a receiver that has two antennas: one of them has no sky, then both have.
        assert "receiver's heading" not in got
        rover.params.update(EK3_SRC1_YAW=2.0, GPS1_TYPE=25.0)
        rover.yaw = 65535
        blind = of(run_preflight(model, "dz1", url, frame, 0, seconds=1.5))
        assert blind["heading"] is True and blind["receiver's heading"] is False
        rover.yaw = 9000
        assert of(run_preflight(model, "dz1", url, frame, 0, seconds=1.5))["receiver's heading"] is True
        rover.params["SERVO1_FUNCTION"] = 0.0
        with pytest.raises(SystemExit) as e:
            main(["preflight", str(tmp_path / "yard.dirt"), "--machine", "dz1", "--vehicle", url, "--origin",
                  f"{lat},{lon}", "--kill-relay", "0"])
        assert e.value.code == 1
        out = capsys.readouterr().out
        assert "NOT OK  drive outputs" in out and "ok      kill relay" in out
        assert not rover.sets and not rover.gcs_beats and not rover.modes
        assert {c[0] for c in rover.commands} == {511, 512}            # "send me this message", nothing else
    finally:
        rover.running = False
        rover.join(5)
