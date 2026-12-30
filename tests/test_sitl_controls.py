"""Each kind of drive control, on the real ArduPilot Rover firmware in its simulator: the kit's settings for it, the
script that works it, and a simulated machine that has those controls (`machine_model.py`) and no others.

Run like `test_sitl_faults.py`, which says how to build the simulator. What it shows is that the settings, the script
and the bridge drive and stop such a machine. It is not any real machine, and its figures are nobody's.
"""
import math
import socket
import struct
import threading
import time
from pathlib import Path

import pytest

pytest.importorskip("paho.mqtt")
pytest.importorskip("pymavlink")
from machine_model import Machine
from test_bridges import ARDUROVER, Controller
from test_safety import until
from test_sitl_faults import FT, INSTANCES, Field, drive, show, stays

from dirtlathe import wire
from dirtlathe.runtime.preflight import run_preflight, text

pytestmark = [pytest.mark.slow, pytest.mark.skipif(ARDUROVER is None, reason="needs ArduPilot Rover SITL (ARDUROVER)")]

KIT = Path(__file__).parent.parent / "examples" / "field"
# Of the real board, its receiver and its wiring: the simulator has its own.
BOARD = ("RELAY1_PIN", "SERIAL3_", "SERIAL7_", "GPS1_", "EK3_SRC1_YAW", "COMPASS_ENABLE", "BRD_SAFETY_DEFLT")
# Tuned to the simulated machines, as a person tunes a real one: the kit leaves that to them (docs/FIELD_SETUP.md).
TUNED = {"one": "", "wheel": "CRUISE_SPEED 1.3\nCRUISE_THROTTLE 33\nATC_STR_RAT_FF 0.75\nTURN_RADIUS 5\n",
         "pedals": "CRUISE_SPEED 1.3\nCRUISE_THROTTLE 35\nATC_STR_RAT_FF 0.75\nATC_SPEED_P 0.3\nTURN_RADIUS 5\n",
         "dozer": "CRUISE_SPEED 1.3\nCRUISE_THROTTLE 35\nATC_SPEED_P 0.3\n"}


def settings(kind: str) -> str:
    """The Pixhawk's file and then the file for the controls, as a person loads them, without the board's own lines."""
    lines = [ln for name in ("loader_pixhawk6c.param", f"controls_{kind}.param")
             for ln in (KIT / name).read_text().splitlines() if ln and not ln.startswith(("#", *BOARD))]
    return "\n".join(lines) + "\nSIM_RC_FAIL 1\n" + TUNED[kind]


@pytest.fixture(params=["one", "wheel", "pedals", "dozer"])
def made(request, tmp_path, mqtt_broker):
    """A machine of each kind driving a long pass: (its kind, the machine, the field, the controller's side)."""
    m = Machine(request.param)
    if request.param in ("wheel", "pedals"):
        m.yaw = math.pi / 2                                        # along the pass: it cannot turn on the spot
    f = Field(tmp_path, mqtt_broker, next(INSTANCES), settings(request.param), m)
    ctl = Controller(mqtt_broker, "yard", "dz1")
    try:
        f.bridge()
        try:
            ctl.ready(timeout=120)
            drive(f, ctl, "o1")
        except AssertionError as e:
            raise AssertionError(f"{e}\n{f.text('bridge')}\n{f.rover.said[-20:]}\n{m.pwm} {m.at[:5]} {m.v}") from e
        yield request.param, m, f, ctl
    finally:
        ctl.close()
        f.end()


def test_each_kind_drives_and_stops(made):
    """It keeps to its line at its speed; `preflight` knows it for what it is; a stop, scripts that die, an e-stop and a
    bridge that is killed each bring it to rest, and it stays there."""
    kind, m, f, ctl = made
    time.sleep(8.0)
    got = {c.name: c for c in run_preflight(f_model(f), "dz1", f"tcp:127.0.0.1:{f.rover.port + 1}", f.rover.frame, 0, 3,
                                            controls=kind)}
    assert got["drive outputs"].ok is True, text(list(got.values()))
    time.sleep(2.0)
    now = time.time()
    line = [abs(y - 100.0) * FT for t, x, y in f.rover.track if now - t < 8.0]
    speeds = f.rover.speeds(6.0)
    print(f"\nSITL  {kind}: at most {max(line):.2f} m off its line, {min(speeds):.2f} to {max(speeds):.2f} m/s",
          flush=True)
    assert max(line) < 1.0 and min(speeds) > 0.9 and max(speeds) < 1.7, (max(line), speeds)

    def stopped(what: str, t0: float, within: float = 2.0) -> None:
        """At rest in time, and it stays there."""
        hold, rest, far = f.rover.stops(t0, timeout=12.0)
        off = next((t for t, on in f.rover.relays if not on and t >= t0), math.nan) - t0
        show(f"{kind}: {what}", hold, rest, far, f"relay off {off:.2f} s")
        assert rest < within, (what, rest, m.at[:5])
        stays(f, 5.0)

    t0 = time.time()
    ctl.send("instantAction", wire.instant_action("yard", "dz1", 2, "stop", "test", ts=t0))
    stopped("stop ordered", t0)
    if kind in ("pedals", "dozer"):
        assert m.at[2] == m.at[4] == -1.0 and m.at[3] == 0.0       # pedal up, brake on, neutral
    ctl.ready()
    assert until(lambda: f.rover.speed() > 1.0, timeout=30), (m.pwm, m.v)
    t0 = f.kill("bridge")
    stopped("bridge killed", t0)
    f.bridge()
    ctl.wait(lambda s: any(e["code"] == "restartNeeded" for e in s["errors"]), timeout=40)
    ctl.ready(timeout=30)
    drive(f, ctl, "o2")
    t0 = time.time()
    f.rover.m.mav.command_long_send(f.rover.m.target_system, 1, 42701, 0, 2, 0, 0, 0, 0, 0, 0)   # SCRIPTING: stop
    if kind == "wheel":                                            # no script drives it: the watchdog's silence is seen
        stopped("scripts stopped", t0, 6.0)
    else:                                                          # its controls go to neutral by themselves
        stopped("scripts stopped", t0)
    assert m.shifted_moving < 0.2                                  # no gear was engaged while the machine moved


class Stick(threading.Thread):
    """A person's transmitter: `throttle` and `turn` from -1 to 1, sent to the simulator's receiver port."""

    def __init__(self, port: int):
        """Both in the middle."""
        super().__init__(daemon=True)
        self.port, self.throttle, self.turn, self.running = port, 0.0, 0.0, True
        self.start()

    def run(self):
        """Fifty packets a second: sixteen channels, 1500 the middle."""
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            while self.running:
                ch = [1500] * 16
                ch[0], ch[2] = round(1500 + 400 * self.turn), round(1500 + 400 * self.throttle)
                s.sendto(struct.pack("<16H", *ch), ("127.0.0.1", self.port))
                time.sleep(0.02)


@pytest.mark.parametrize("kind", ["pedals", "dozer"])
def test_a_slope(tmp_path, mqtt_broker, kind):
    """Downhill on 12 %, where these machines roll by themselves: AUTO keeps the speed, a stop holds, and so does a
    bridge that is killed. In MANUAL the stick let go of stops the machine, and a touch of the turn does not let it
    roll: version 1 of the script let it run away (AUTO was right in that one too)."""
    m = Machine(kind, slope=0.12)
    m.yaw = math.pi / 2                                            # to the east: down
    n = next(INSTANCES)
    f = Field(tmp_path, mqtt_broker, n, settings(kind).replace("SIM_RC_FAIL 1", "SIM_RC_FAIL 0"), m)
    stick, ctl = Stick(5501 + 10 * n), Controller(mqtt_broker, "yard", "dz1")

    def stopped(what: str, t0: float) -> None:
        """At rest in time, and it stays there."""
        hold, rest, far = f.rover.stops(t0, timeout=12.0)
        show(f"{kind}, 12 % down: {what}", hold, rest, far)
        assert rest < 2.0, (what, rest, m.at[:5])
        stays(f, 4.0)

    def by_hand(throttle: float, speed: float) -> None:
        """A person drives it down the slope until it has this speed."""
        stick.throttle, stick.turn = throttle, 0.0
        assert until(lambda: abs(m.v) > speed, timeout=20), (m.v, m.pwm, f.rover.mode)
    try:
        f.bridge()
        ctl.ready(timeout=120)
        drive(f, ctl, "o1")
        time.sleep(20.0)                                           # it sets off too fast, brakes and settles
        speeds = f.rover.speeds(20.0)
        print(f"\nSITL  {kind}, 12 % down: at most {max(speeds):.2f} m/s as it sets off, then {min(speeds[-6:]):.2f} "
              f"to {max(speeds[-6:]):.2f} m/s", flush=True)
        assert min(speeds[-6:]) > 0.9 and max(speeds[-6:]) < 1.7 and max(speeds) < 1.8, speeds
        t0 = time.time()
        ctl.send("instantAction", wire.instant_action("yard", "dz1", 2, "stop", "test", ts=t0))
        stopped("stop ordered", t0)
        ctl.ready()
        assert until(lambda: f.rover.speed() > 1.0, timeout=30), (m.pwm, m.v)
        stopped("bridge killed", f.kill("bridge"))
        f.bridge()                                                 # armed again, and then a person drives
        ctl.wait(lambda s: any(e["code"] == "restartNeeded" for e in s["errors"]), timeout=40)
        ctl.ready(timeout=30)
        f.rover.m.mav.command_long_send(f.rover.m.target_system, 1, 176, 0, 1, 0, 0, 0, 0, 0, 0)       # MANUAL
        assert until(lambda: f.rover.mode == 0, timeout=5), f.rover.mode
        stays(f, 3.0)
        by_hand(0.3, 1.0)
        t0, stick.throttle = time.time(), 0.0
        stopped("stick let go of", t0)
        if kind == "dozer":
            by_hand(0.3, 1.0)
            t0, stick.throttle, stick.turn = time.time(), 0.0, 0.15
            assert until(lambda: abs(m.v) < 0.1, timeout=4.0), (m.v, m.pwm)
            t0, fastest = time.time(), 0.0
            while time.time() - t0 < 6.0:
                fastest = max(fastest, abs(m.v))
                time.sleep(0.01)
            print(f"SITL  dozer, 12 % down: rolls at {fastest:.2f} m/s at most as it turns on the spot", flush=True)
            assert fastest < 1.3
            stick.turn = 0.0
            stopped("turn let go of", time.time())
    finally:
        stick.running = False
        ctl.close()
        f.end()


def f_model(f: Field):
    """The site's program, checked."""
    from dirtlathe.checker import check
    from dirtlathe.parser import parse
    return check(parse(f.program.read_text()))[0]


@pytest.mark.parametrize("kind", ["one", "dozer"])
def test_tracks_turn_on_the_spot(tmp_path, mqtt_broker, kind):
    """Sent back the way it came, a machine on tracks turns where it stands, to either side, and does not swing out: the
    control is turned and hardly pushed, and a dozer's selector is in neutral meanwhile."""
    m = Machine(kind)
    f = Field(tmp_path, mqtt_broker, next(INSTANCES), settings(kind), m)
    ctl = Controller(mqtt_broker, "yard", "dz1")
    try:
        f.bridge()
        ctl.ready(timeout=120)
        for n, x in enumerate((120.0, 60.0, 120.0)):
            a = tuple(f.rover.xy)
            box = [[50, 90], [130, 90], [130, 110], [50, 110]]
            ctl.send("order", wire.order("yard", "dz1", 5 + n, f"t{n}", 0, "cut", "haul", box, {}, {}, ts=time.time(),
                                         path=[list(a), [x, 100.0]]))
            t0 = time.time()
            ctl.wait(lambda s, n=n: s["orderId"] == f"t{n}" and s["progress"] >= 1.0, timeout=90)
            out = max(abs(y - 100.0) * FT for t, _, y in f.rover.track if t >= t0)
            print(f"\nSITL  {kind}: turned round, at most {out:.2f} m off the line", flush=True)
            assert out < 2.0                                        # the bridge stops it at 4 m
        assert m.shifted_moving < 0.2
    finally:
        ctl.close()
        f.end()
