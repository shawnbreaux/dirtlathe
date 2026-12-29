"""Faults on the real ArduPilot Rover firmware, in its own simulator (SITL), with the engine kill watchdog on it.

`test_faults.py` asks what the bridge does about a fault; this asks whether the autopilot does what the bridge counts
on. The last test runs everything as on a site, one process each (a Mosquitto broker, the controller with
`--real-time`, the bridge, the autopilot), and kills them one at a time.

Skipped without ArduPilot's simulator; CI builds it and runs these in its `sitl` job (.github/workflows/ci.yml). To
build it yourself (about 2 GB; Python packages empy 3.3.4, pexpect, future):

    git clone --depth 1 --branch Rover-4.7.3 --recurse-submodules --shallow-submodules \\
        https://github.com/ArduPilot/ardupilot.git && cd ardupilot && ./waf configure --board sitl && ./waf rover
    ARDUROVER=$PWD/build/sitl/bin/ardurover python -m pytest tests/test_sitl_faults.py -s
"""
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from itertools import pairwise
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("paho.mqtt")
pytest.importorskip("pymavlink")
from conftest import MOSQUITTO, free_port
from test_bridges import ARDUROVER, Controller
from test_safety import until
from tim571 import Tim571

from dirtlathe import wire
from dirtlathe.checker import check
from dirtlathe.drive import drive as drive_command
from dirtlathe.geo import Frame
from dirtlathe.landxml import write_grid_tin
from dirtlathe.parser import parse
from dirtlathe.runtime.bus import Bus
from dirtlathe.runtime.mavlink import watchdog_script
from dirtlathe.runtime.preflight import run_preflight, text
from dirtlathe.runtime.stoptime import run_stoptime

pytestmark = [pytest.mark.slow, pytest.mark.skipif(ARDUROVER is None, reason="needs ArduPilot Rover SITL (ARDUROVER)")]

LAT, LON, FT = 34.4459, -85.7197, 0.3048
SITE = """dirtlathe 0.0.2
site yard { crs "LOCAL:ft"; units ft; design "d.xml"; existing "e.xml"; boundary rect (0, 0) (400, 200); grid 4 ft }
probe p { kind static; sensor lidar; rate 5 s; accuracy 0.05 ft; stale_after 30 s }
machine dz1 { class dozer; blade 10 ft; max_speed 3 mph; max_slope 15 % }
zone pad { role cut; area rect (40, 40) (360, 160); tolerance ±0.1 ft }
stockpile sp { area rect (370, 80) (395, 120); available 0 yd3 }
task cut { op cut; zone pad; by dz1; max_cut 0.5 ft per pass; spoil -> sp; until residual(pad).high < 0.1 ft }
rule people { when proximity(person, machine) < 30 ft; do stop all }
"""
LONG = [[60, 95], [350, 95], [350, 105], [60, 105]]             # 290 ft along y = 100: over a minute at 3 mph


class SimClock:
    """When the simulator sent a message, on this computer's clock, whenever this program got round to reading it.

    The times of the stops below used to be the moments the messages were read. On a runner with two cores and five
    programs at work, the observer is sometimes read late, and a rover that stood after 1.7 s was written down at
    2.0 s: about one run in twenty failed the 2 s limit by a few hundredths. Some of the simulator's messages carry its
    own time (`time_boot_ms`). The quickest one seen says how the two clocks stand to each other, and from then on
    a message is taken to have been sent when the simulator's clock says, and read no later than `SLACK_S` after.
    A message read on time keeps the time it was read at; one read late gets the time it was sent. A message can only
    come out earlier by this, never later, and by no more than it was held up."""

    SLACK_S = 0.06                                # messages without a time of their own come within one 20 Hz period

    def __init__(self) -> None:
        """Nothing heard yet: until then a message was sent when it was read."""
        self.lead: float | None = None            # this clock minus the simulator's, by the quickest message so far
        self.boot: float | None = None            # the simulator's time on the newest message that carried one

    def heard(self, boot_s: float, now: float) -> None:
        """A message that carries the simulator's time, read at `now`."""
        self.lead = now - boot_s if self.lead is None else min(self.lead, now - boot_s)
        self.boot = boot_s if self.boot is None else max(self.boot, boot_s)

    def when(self, now: float) -> float:
        """When a message read at `now` was sent: `now`, unless the simulator's clock shows it was read late."""
        if self.lead is None or self.boot is None:
            return now
        sent = self.boot + self.lead              # when the newest timed message was sent
        return min(now, sent + self.SLACK_S)


class Rover(threading.Thread):
    """ArduPilot Rover in its simulator, and an observer on a telemetry port of its own that sees what it really does.

    The observer is not the ground station the failsafe watches. It also works the simulator's faults."""

    def __init__(self, folder, instance: int, more: str = "", machine=None):
        """Start the firmware at (40, 100) on the site, with the kill relay set up and the watchdog script on board.
        The script for other controls than two levers is there too, as the kit has it: here it has to do nothing.
        `more`: further parameters, as in a parameter file. `machine`: one of `machine_model.py` in place of
        ArduPilot's own simulated rover, for that script to drive."""
        super().__init__(daemon=True)
        os.environ.setdefault("MAVLINK20", "1")
        from pymavlink import mavutil
        root = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(ARDUROVER)))), "Tools",
                            "autotest", "default_params")
        (folder / "scripts").mkdir()
        for script in (watchdog_script(), Path(watchdog_script()).with_name("drive_controls.lua")):
            shutil.copy(script, folder / "scripts")
        self.machine = machine
        model = ["--model", "rover-skid"]
        if machine is not None:
            model = ["--model", "JSON:127.0.0.1", "--sim-port-out", str(machine.port),
                     "--sim-port-in", str(free_port())]
            machine.start()
        (folder / "kill.parm").write_text("SCR_ENABLE 1\nRELAY1_FUNCTION 1\nRELAY1_PIN 1\nRELAY1_DEFAULT 0\n"
                                          "OA_TYPE 2\n"        # as after the first start, which sets it
                                          + more)
        self.frame = Frame(FT, 0.0, LAT, LON)
        lat, lon = self.frame.local_to_wgs84(40.0, 100.0)
        self.log = open(folder / "rover.log", "w")  # noqa: SIM115 (closed in `end`)
        self.proc = subprocess.Popen(
            [ARDUROVER, *model, "--home", f"{lat:.7f},{lon:.7f},200,0", "--speedup", "1",
             "-I", str(instance), "--defaults", ",".join([os.path.join(root, "rover.parm"),
                                                          os.path.join(root, "rover-skid.parm"),
                                                          str(folder / "kill.parm")])],
            cwd=folder, stdout=self.log, stderr=self.log)
        self.port = 5762 + 10 * instance                       # the bridge's; the observer has the first port
        self.mode, self.armed, self.xy, self.relay, self.running = -1, False, (0.0, 0.0), None, True
        self.modes: list[tuple[float, int]] = []                # (when, mode) at each change
        self.relays: list[tuple[float, bool]] = []
        self.track: list[tuple[float, float, float]] = []       # the simulator's own truth, not the GPS
        self.said: list[str] = []
        self.values: dict[str, float] = {}
        self.clock = SimClock()                                 # the times below are the simulator's, not the reader's
        time.sleep(1.0)
        self.m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{5760 + 10 * instance}", source_system=200)
        self.m.wait_heartbeat(timeout=60)
        # HEARTBEAT, SYSTEM_TIME, RELAY_STATUS, SIMSTATE. The second and third carry the simulator's own time.
        for msg, hz in ((0, 5), (2, 20), (376, 20), (164, 20)):
            self.m.mav.command_long_send(self.m.target_system, 1, 511, 0, msg, 1e6 / hz, 0, 0, 0, 0, 0)
        self.start()

    def run(self):
        """Take in what the vehicle says."""
        while self.running:
            msg = self.m.recv_match(blocking=True, timeout=0.1)
            if msg is None or msg.get_srcSystem() != self.m.target_system:
                continue
            now, t = time.time(), msg.get_type()
            if t in ("SYSTEM_TIME", "RELAY_STATUS"):
                self.clock.heard(msg.time_boot_ms / 1000.0, now)
            now = self.clock.when(now)                             # when it was sent, if it was read late
            if t == "HEARTBEAT" and msg.get_srcComponent() == 1:
                if msg.custom_mode != self.mode:
                    self.modes.append((now, msg.custom_mode))
                self.mode, self.armed = msg.custom_mode, bool(msg.base_mode & 128)
            elif t == "RELAY_STATUS":
                on = bool(msg.on & 1)
                if on != self.relay:
                    self.relays.append((now, on))
                self.relay = on
            elif t == "SIMSTATE":
                x, y = self.frame.wgs84_to_local(msg.lat / 1e7, msg.lng / 1e7)
                self.xy = (float(x), float(y))
                self.track.append((now, *self.xy))
            elif t == "STATUSTEXT":
                self.said.append(msg.text)
            elif t == "PARAM_VALUE":
                self.values[str(msg.param_id).rstrip("\x00")] = msg.param_value

    def set(self, **params):
        """Set parameters and see that they took."""
        for name, v in params.items():
            def there(name=name, v=v) -> bool:
                """Ask again, and look."""
                self.m.mav.param_set_send(self.m.target_system, 1, name.encode(), float(v), 9)
                return abs(self.values.get(name, math.inf) - v) < 1e-5
            assert until(there, timeout=5), f"{name} = {v}: {self.values.get(name)}"

    def speed(self, seconds: float = 0.5) -> float:
        """How fast it has really been going, m/s, over the last moments."""
        now = time.time()
        got = [p for p in self.track if now - p[0] <= seconds]
        return math.hypot(got[-1][1] - got[0][1], got[-1][2] - got[0][2]) * FT / max(got[-1][0] - got[0][0], 0.05) \
            if len(got) > 3 else math.nan

    def speeds(self, seconds: float) -> list[float]:
        """How fast it has really been going, m/s, second by second, up to now."""
        end = time.time()
        at = [min(self.track, key=lambda p: abs(p[0] - (end - s))) for s in np.arange(seconds, -0.1, -1.0)]
        return [math.hypot(b[1] - a[1], b[2] - a[2]) * FT / max(b[0] - a[0], 0.05)
                for a, b in pairwise(at)]

    def stops(self, t0: float, timeout: float = 8.0) -> tuple[float, float, float]:
        """Wait until it stands still: seconds from `t0` until HOLD was seen and until it stood, and metres covered."""
        assert until(lambda: self.speed() < 0.05, timeout=timeout), f"still moving at {self.speed():.2f} m/s"
        start = next(p for p in self.track if p[0] >= t0)
        end = self.track[-1]
        rest = next(p for p in self.track if p[0] >= t0 and math.hypot(p[1] - end[1], p[2] - end[2]) * FT < 0.03)
        hold = next((t for t, m in self.modes if m == 4 and t >= t0), math.nan)
        return hold - t0, rest[0] - t0, math.hypot(end[1] - start[1], end[2] - start[2]) * FT

    def end(self):
        """Stop watching and stop the firmware."""
        self.running = False
        self.join(5)
        self.m.close()
        self.proc.terminate()
        self.proc.wait(10)
        if self.machine is not None:
            self.machine.end()
        self.log.close()


class Field:
    """The site in a folder, the rover on it, and the bridge as a process of its own."""

    def __init__(self, folder, broker: str, instance: int, more: str = "", machine=None):
        """Write the program and its two surfaces (the ground a foot above design) and start the rover (`more`: with
        these further parameters; `machine`: with these controls)."""
        self.folder, self.broker = folder, broker
        xs, ys = np.arange(-4.0, 409.0, 8.0), np.arange(-4.0, 209.0, 8.0)
        flat = np.ones((len(ys), len(xs)))
        write_grid_tin(str(folder / "d.xml"), "FG", xs, ys, 100.0 * flat, "ft")
        write_grid_tin(str(folder / "e.xml"), "EG", xs, ys, 101.0 * flat, "ft")
        self.program = folder / "yard.dirt"
        self.program.write_text(SITE)
        self.procs: dict[str, subprocess.Popen] = {}
        self.logs = []
        self.rover = Rover(folder, instance, more, machine)

    def run(self, name: str, *argv: str) -> None:
        """Start a program of the site; what it prints goes to NAME.log."""
        log = open(self.folder / f"{name}.log", "a")  # noqa: SIM115 (closed in `end`)
        self.logs.append(log)
        self.procs[name] = subprocess.Popen(argv, cwd=self.folder, stdout=log, stderr=log)

    def bridge(self) -> None:
        """Start the bridge. SITL's receiver says 3D fix at best, so that is what is asked for."""
        self.run("bridge", sys.executable, "-m", "dirtlathe.cli", "mavlink", str(self.program), "--machine", "dz1",
                 "--vehicle", f"tcp:127.0.0.1:{self.rover.port}", "--origin", f"{LAT},{LON}", "--min-fix", "3",
                 "--kill-relay", "0", "--broker", self.broker)

    def kill(self, name: str) -> float:
        """`kill -9`, as a crash is; returns when."""
        t = time.time()
        self.procs[name].send_signal(signal.SIGKILL)
        self.procs.pop(name).wait(5)
        return t

    def text(self, name: str) -> str:
        """What a program has printed."""
        return (self.folder / f"{name}.log").read_text()

    def end(self) -> None:
        """Stop everything."""
        for p in self.procs.values():
            p.terminate()
        for p in self.procs.values():
            try:
                p.wait(10)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        self.rover.end()
        for log in self.logs:
            log.close()


# SITL_FIRST: another first number, for a second run beside the first one on the same computer.
INSTANCES = iter(range(int(os.environ.get("SITL_FIRST", "10")), 200))


@pytest.fixture
def field(tmp_path, mqtt_broker):
    """A rover driving a long pass, ordered by a stand-in controller: (the field, the controller's side of the wire)."""
    f = Field(tmp_path, mqtt_broker, next(INSTANCES))
    ctl = Controller(mqtt_broker, "yard", "dz1")
    try:
        f.bridge()
        try:
            ctl.ready(timeout=120)
            drive(f, ctl, "o1")
        except AssertionError as e:
            raise AssertionError(f"{e}\n{f.text('bridge')}\n{f.rover.said[-20:]}") from e
        yield f, ctl
    finally:
        ctl.close()
        f.end()


def drive(f: Field, ctl: Controller, oid: str) -> None:
    """Order the long pass and wait until the rover is at speed on it."""
    ctl.send("order", wire.order("yard", "dz1", 1, oid, 0, "cut", "cut", LONG, {}, {}, ts=time.time()))
    ctl.wait(lambda s: s["orderId"] == oid and s["driving"], timeout=30)
    assert until(lambda: f.rover.speed() > 1.0, timeout=40), (f.rover.speed(), f.rover.mode, f.rover.said[-10:])


def stays(f: Field, seconds: float = 8.0) -> None:
    """It does not set off again by itself."""
    at = f.rover.xy
    time.sleep(seconds)
    assert math.hypot(f.rover.xy[0] - at[0], f.rover.xy[1] - at[1]) * FT < 0.3, f.rover.modes[-4:]


def show(what: str, hold: float, rest: float, far: float, more: str = "") -> None:
    """One line of the result, for `-s`."""
    print(f"\nSITL  {what:34} HOLD {hold:5.2f} s   at rest {rest:5.2f} s   {far:5.2f} m  {more}", flush=True)


def test_parameters_are_taken_and_the_script_runs(field):
    """The firmware takes failsafe times below its documented range, and runs the watchdog script."""
    f, _ = field
    for name in ("FS_GCS_TIMEOUT", "FS_TIMEOUT", "FS_GCS_ENABLE", "FS_ACTION", "DLK_RELAY", "MOT_SAFE_DISARM"):
        f.rover.m.mav.param_request_read_send(f.rover.m.target_system, 1, name.encode(), -1)
    assert until(lambda: f.rover.values.get("MOT_SAFE_DISARM") is not None, timeout=5)
    want = {"FS_GCS_TIMEOUT": 0.5, "FS_TIMEOUT": 0.3, "FS_GCS_ENABLE": 1.0, "FS_ACTION": 2.0, "DLK_RELAY": 0.0}
    assert {k: f.rover.values.get(k) for k in want} == pytest.approx(want, abs=1e-5)
    assert f.rover.relay is True                                   # the engine may run while the bridge does


def test_a_stop_and_an_e_stop(field):
    """A stop that is sent holds at once and a resume goes on; an e-stop disarms and drops the engine's relay."""
    f, ctl = field
    t0 = time.time()
    ctl.send("instantAction", wire.instant_action("yard", "dz1", 2, "stop", "test", ts=t0))
    show("stop ordered", *f.rover.stops(t0))
    stays(f, 4.0)
    ctl.ready()
    assert until(lambda: f.rover.speed() > 1.0, timeout=30)
    t0 = time.time()
    ctl.bus.pub(wire.topic("yard", None, "estop"), {"pressed": True}, qos=1)
    hold, rest, far = f.rover.stops(t0)
    off = next(t for t, on in f.rover.relays if not on and t >= t0) - t0
    show("e-stop", hold, rest, far, f"relay off {off:.2f} s")
    assert off < 0.5 and rest < 2.0 and not f.rover.armed


def test_the_bridge_crashes(field):
    """`kill -9`: the autopilot alone holds the rover and the script alone drops the engine's relay, within 2 s. A new
    bridge does not set it off, and a person's resume does."""
    f, ctl = field
    t0 = f.kill("bridge")
    hold, rest, far = f.rover.stops(t0)
    off = next((t for t, on in f.rover.relays if not on and t >= t0), math.nan) - t0
    show("bridge killed", hold, rest, far, f"relay off {off:.2f} s")
    assert rest < 2.0 and off < 1.2
    assert any("bridge silent" in s for s in f.rover.said), f.rover.said[-8:]
    f.bridge()
    ctl.wait(lambda s: any(e["code"] == "restartNeeded" for e in s["errors"]), timeout=40)
    stays(f)
    ctl.ready(timeout=30)
    drive(f, ctl, "o2")


def test_the_stop_timer_agrees_with_the_simulator(field):
    """`dirtlathe stoptime`, listening on a third port, times the bridge's death as the simulator itself saw it, and
    finds a standing rover standing. Nothing it sends keeps the failsafe or the watchdog from acting."""
    f, _ = field
    # The command writes down the moment itself. Working it back from when each side saw HOLD made the simulator's own
    # figure up to 0.1 s long or 0.2 s short: the one looks at the mode ten times a second, the other five.
    at = f.folder / "killed_at"
    r = run_stoptime(f"tcp:127.0.0.1:{f.rover.port + 1}", "kill -9",
                     f"sh -c 'date +%s.%N > {at}; kill -9 {f.procs['bridge'].pid}'", watch_s=5.0)
    hold, rest, far = f.rover.stops(float(at.read_text()))
    show("stop timer: the simulator", hold, rest, far)
    show("stop timer: what it said", r["hold_s"], r["rest_s"] or math.nan, r["distance_m"] or math.nan, r["why"])
    # The stop itself has to be within the limit. The timer may read up to 0.4 s long, so a stop just within it can be
    # called too slow (1.96 s, read as 2.02 s, on 29 December): what it calls it has to follow from what it read.
    assert rest < 2.0 and r["do_status"] == 0 and r["moved_again_m"] < 0.3, (r, rest)
    assert (r["ok"], r["why"]) == ((True, "") if r["rest_s"] <= 2.0 else (False, "over the limit of 2 s")), r
    assert abs(r["hold_s"] - hold) < 0.4, (r, hold)
    # Never short: 0.06 s is how well the simulator's own time is known here (`SimClock`). It was let be 0.15 s short,
    # and was 0.16 to 0.20 s short in one stop of 27, while it went by the autopilot's position alone.
    assert rest - 0.06 < r["rest_s"] < rest + 0.4, (r, rest)
    assert abs(r["distance_m"] - far) < 0.4, (r, far)
    assert r["relay_off_s"] < 1.2                                  # it is not taken for the bridge
    still = run_stoptime(f"tcp:127.0.0.1:{f.rover.port + 1}", "", standing_s=15.0)
    print(f"      standing: {still}", flush=True)
    assert still["ok"] is True


def test_preflight_reads_the_real_firmware(field):
    """`dirtlathe preflight` on the third port: the firmware has every parameter it asks for, under that name, and one
    the bridge has set up passes. (The arming checks are the simulator's own: any answer but "not there" will do.)"""
    f, ctl = field
    t0 = time.time()
    ctl.send("instantAction", wire.instant_action("yard", "dz1", 2, "stop", "test", ts=t0))
    f.rover.stops(t0)
    model, _ = check(parse(SITE))
    got = {c.name: c for c in run_preflight(model, "dz1", f"tcp:127.0.0.1:{f.rover.port + 1}", f.rover.frame, 0, 3)}
    print("\n" + text(list(got.values())), flush=True)
    for name in ("firmware", "kill relay", "engine kill watchdog", "drive outputs", "bridge's settings",
                 "autopilot's position", "fix", "standing still", "on the site"):
        assert got[name].ok is True, got[name]
    assert got["arming checks"].ok is not None
    assert f.rover.relay is True and f.rover.mode == 4             # and it has changed nothing


def test_the_loader_kit_drives(tmp_path, mqtt_broker):
    """The field kit, end to end: the firmware with `examples/field/loader.param` on board and no radio receiver, as on
    the loader; `dirtlathe preflight` finds nothing wrong; `dirtlathe drive` waits for a person, drives a line at 1 mph,
    and `dirtlathe stoptime` times the stop that ends it. The board's own pin and ports are the simulator's."""
    kit = (Path(__file__).parent.parent / "examples" / "field" / "loader.param").read_text()
    for name in ("RELAY1_PIN", "SERIAL3_PROTOCOL", "GPS1_TYPE"):              # of the real board
        assert f"\n{name}," in kit
        kit = "\n".join(ln for ln in kit.splitlines() if not ln.startswith(name + ","))
    f = Field(tmp_path, mqtt_broker, next(INSTANCES), kit + "\nSIM_RC_FAIL 1\n")
    f.program.write_text(SITE.replace("3 mph", "1 mph"))
    model, _ = check(parse(f.program.read_text()))
    port, said, out = f"tcp:127.0.0.1:{f.rover.port + 1}", [], []
    person = Bus(mqtt_broker, "person").start([])
    hand = threading.Thread(target=lambda: out.append(drive_command(model, "dz1", mqtt_broker, (180.0, 100.0),
                                                                    max_s=150.0, say=said.append)), daemon=True)

    def tell(action: str) -> None:
        """What a person sends."""
        person.pub(wire.topic("yard", "dz1", "instantAction"),
                   wire.instant_action("yard", "dz1", 1, action, "test", ts=time.time()), qos=1)
    try:
        f.bridge()
        assert until(lambda: f.rover.relay is True, timeout=60), f.text("bridge")
        time.sleep(35.0)                                           # the autopilot settles on its position
        got = run_preflight(model, "dz1", port, f.rover.frame, 0, 3)
        print("\n" + text(got), flush=True)
        assert not [c for c in got if c.ok is False], text(got)
        hand.start()
        assert until(lambda: any("AT ONCE" in s for s in said), timeout=20), said
        stays(f, 4.0)                                              # nobody has said go
        end = time.time() + 60
        while f.rover.speed() < 0.3 and time.time() < end:
            tell("resume")
            time.sleep(2.0)
        assert f.rover.speed() > 0.3, (said, f.text("bridge")[-900:], f.rover.said[-12:])
        time.sleep(8.0)
        assert f.rover.speed(2.0) < 0.6, f.rover.speed(2.0)        # 1 mph is 0.45 m/s
        flag = [sys.executable, "-m", "dirtlathe.cli", "delay", str(f.program), "safety", "--broker", mqtt_broker]
        r = run_stoptime(port, "delay", " ".join(flag), watch_s=5.0)
        print(f"      {r}", flush=True)
        assert r["ok"] is True, r
    finally:
        hand.join(200)
        person.stop()
        f.end()


def test_the_controller_falls_silent(field):
    """No more heartbeats: at rest, and it stays there when they come back."""
    f, ctl = field
    ctl.stop_hb.set()
    t0 = time.time()
    hold, rest, far = f.rover.stops(t0)
    show("controller silent", hold, rest, far)
    assert rest < 2.0
    ctl.stop_hb.clear()
    threading.Thread(target=ctl._hb, daemon=True).start()
    stays(f)


def test_a_lean_beyond_its_limit(field):
    """The firmware reports how the machine leans, and past the limit it is at rest within 2 s and stays there. The
    simulated ground is flat, so the autopilot is told that it sits askew (AHRS_TRIM, 10 degrees at most each way):
    that is 25 % together, over the 15 % of this site's machine. In every other test here the same limit is in force,
    and driving, turning and braking on the flat must not once look like a slope."""
    f, _ = field
    assert "vehicleTilt" not in f.text("bridge")
    t0 = time.time()
    f.rover.set(AHRS_TRIM_X=0.1745, AHRS_TRIM_Y=0.1745)
    hold, rest, far = f.rover.stops(t0)
    show("leans 25 %, limit 15 %", hold, rest, far)
    assert rest < 2.0 and "vehicleTilted" in f.text("bridge"), f.text("bridge")[-500:]
    assert f.rover.relay is True                                   # held; the engine is not cut
    f.rover.set(AHRS_TRIM_X=0, AHRS_TRIM_Y=0)
    stays(f)


@pytest.mark.parametrize("what, bad, good", [("GPS lost", {"SIM_GPS1_ENABLE": 0}, {"SIM_GPS1_ENABLE": 1}),
                                             ("GPS jumps 11 m", {"SIM_GPS1_GLTCH_X": 1e-4}, {"SIM_GPS1_GLTCH_X": 0})])
def test_gps_faults(field, what, bad, good):
    """The receiver goes dead, or jumps: at rest, and it stays there once the receiver is well again."""
    f, _ = field
    f.rover.set(**bad)
    t0 = time.time()
    hold, rest, far = f.rover.stops(t0)
    show(what, hold, rest, far, f.text("bridge").strip().rsplit("\n", 1)[-1][-70:])
    assert rest < 2.0 and "vehicleNotStopping" not in f.text("bridge")
    f.rover.set(**good)
    stays(f, 12.0)


def test_levers_that_do_not_return(field):
    """Neutral is not neutral any more: in HOLD the outputs go on pushing both levers forward. The bridge sees the
    rover still moving and drops the engine's relay. (The simulator has no engine to stop, so it drives on.)"""
    f, ctl = field
    f.rover.set(SERVO1_TRIM=1750, SERVO3_TRIM=1750)
    t0 = time.time()
    ctl.send("instantAction", wire.instant_action("yard", "dz1", 2, "stop", "test", ts=t0))
    assert until(lambda: f.rover.relay is False, timeout=6), (f.rover.speed(), f.text("bridge"))
    off = next(t for t, on in f.rover.relays if not on and t >= t0) - t0
    show("levers stuck, stop ordered", math.nan, math.nan, math.nan,
         f"relay off {off:.2f} s at {f.rover.speed():.1f} m/s")
    assert off < 2.5 and "STILL MOVING" in f.text("bridge")


def test_the_watchdog_script_stops_running(field):
    """The autopilot's scripting is stopped while the rover drives: nothing would cut the engine if the bridge crashed
    now. The bridge hears that the script is silent, holds the rover, and leaves it held."""
    f, _ = field
    f.rover.m.mav.command_long_send(f.rover.m.target_system, 1, 42701, 0, 2, 0, 0, 0, 0, 0, 0)   # SCRIPTING: stop
    t0 = time.time()
    hold, rest, far = f.rover.stops(t0, timeout=12.0)
    show("watchdog script stopped", hold, rest, far)
    assert hold < 5.0 and "killWatchdogLost" in f.text("bridge")
    stays(f)


def test_the_autopilot_or_a_person_stops_it(field):
    """Another ground station puts it in HOLD: the bridge leaves it there until a person's resume."""
    f, ctl = field
    t0 = time.time()
    f.rover.m.mav.set_mode_send(f.rover.m.target_system, 1, 4)
    show("held from another station", *f.rover.stops(t0))
    stays(f)
    ctl.ready()
    assert until(lambda: f.rover.speed() > 1.0, timeout=30)


class Scanner(threading.Thread):
    """A lidar on the rover: tells the autopilot ten times a second how far things are, all round, as a companion
    computer does for a depth camera or a scanner (OBSTACLE_DISTANCE; the firmware's proximity sensor of type 2). It
    works from where the simulator says the rover really is. What becomes of it from there on is the real firmware's
    doing."""

    def __init__(self, rover: Rover):
        """Start looking: nothing is near. `things` are places on the site."""
        super().__init__(daemon=True)
        self.rover, self.things, self.works, self.running, self.away = rover, [], True, True, 0.0
        self.start()

    def nearest(self) -> float:
        """Metres to the nearest thing, really."""
        x, y = self.rover.xy
        return min((math.hypot(a - x, b - y) * FT for a, b in self.things), default=math.inf)

    def seen(self) -> list[tuple[float, float]]:
        """Each thing: degrees clockwise from straight ahead, and metres. The rover's heading is the way it last went
        by."""
        x, y = self.rover.xy
        was = next((p for p in reversed(list(self.rover.track)) if math.hypot(p[1] - x, p[2] - y) * FT > 0.3), None)
        if was is not None:
            self.away = math.atan2(y - was[2], x - was[1])
        return [(math.degrees(self.away - math.atan2(b - y, a - x)) % 360.0, math.hypot(a - x, b - y) * FT)
                for a, b in self.things]

    def run(self):
        """Look, and tell."""
        while self.running:
            time.sleep(0.1)
            seen = [2001] * 72                                      # cm, every 5 degrees; beyond the farthest: nothing
            for way, metres in self.seen():
                turn = round(way / 5) % 72
                seen[turn] = min(seen[turn], round(metres * 100))
            if self.works:
                self.rover.m.mav.obstacle_distance_send(0, 0, seen, 5, 20, 2000)

    def end(self):
        """Stop looking."""
        self.running = False
        self.join(5)


def test_a_lidar_on_the_machine(tmp_path, mqtt_broker):
    """The rover carries a lidar, through the real firmware. Something ahead: it slows, and stops short of it. Somebody
    steps out close in front of it at full speed: it stops. The lidar fails: it stops. Each time it stays stopped when
    all is well again and goes on after a person's resume, and never while the thing is still there."""
    f = Field(tmp_path, mqtt_broker, next(INSTANCES), "PRX1_TYPE 2\n")
    f.program.write_text(SITE.replace("max_speed 3 mph", "max_speed 3 mph; lidar_stop 12 ft; lidar_slow 30 ft"))
    stop_m = 12 * FT
    ctl, eye = Controller(mqtt_broker, "yard", "dz1"), Scanner(f.rover)

    def lidar() -> dict:
        """What the machine's latest state says of it."""
        return ctl.latest().get("lidar") or {}

    def why() -> set[str]:
        """What it is stopped for, now or as far as it remembers."""
        return {str(v) for e in ctl.latest()["errors"] for v in (e["code"], e.get("text"))}

    def goes() -> None:
        """A person's resume, and it is at speed again."""
        ctl.ready(timeout=30)
        assert until(lambda: f.rover.speed() > 1.2, timeout=30), (f.rover.speed(), why(), f.rover.said[-6:])
    try:
        f.bridge()
        ctl.ready(timeout=120)
        drive(f, ctl, "o1")
        assert lidar() == {"declared": True, "working": True, "nearestM": None}

        # 1. A thing in its way, seen from afar. It slows down on the way there.
        x = f.rover.xy[0]
        eye.things = [(x + 70.0, 100.0)]
        assert until(lambda: lidar().get("slowedTo", 9.0) < 0.9, timeout=30), lidar()
        assert until(lambda: f.rover.speed() < 0.05, timeout=30), f.rover.speed()
        left, speeds = eye.nearest(), [round(v, 2) for v in f.rover.speeds(12.0)]
        print(f"\nSITL  lidar: a thing in the way         stood {left:.2f} m from it, told to stop at {stop_m:.2f} m; "
              f"speed on the way {speeds}", flush=True)
        assert "lidarObstacle" in why() and stop_m - 1.0 < left < stop_m, (left, why())
        ctl.send("instantAction", wire.instant_action("yard", "dz1", 9, "resume", "test", ts=time.time()))
        stays(f, 4.0)                                               # it is still there: a resume does nothing
        eye.things = []
        stays(f, 6.0)                                               # it has gone: nor does it go on by itself
        goes()

        # 2. Somebody steps out 3 m ahead of it at full speed.
        assert until(lambda: f.rover.speed() > 1.25, timeout=20)
        for k in range(3):
            v, t0 = f.rover.speed(), time.time()
            eye.things = [(f.rover.xy[0] + 3.0 / FT, 100.0)]
            hold, rest, far = f.rover.stops(t0)
            show(f"lidar: somebody 3 m ahead ({k + 1})", hold, rest, far,
                 f"from {v:.2f} m/s, {eye.nearest():.2f} m left")
            assert rest < 2.0 and "lidarObstacle" in why() and eye.nearest() > 0.5
            eye.things = []
            goes()

        # 3. The lidar fails.
        eye.works, t0 = False, time.time()
        hold, rest, far = f.rover.stops(t0)
        show("lidar fails", hold, rest, far)
        assert rest < 4.0 and "lidarSilent" in why()
        eye.works = True
        stays(f, 5.0)
        goes()
    except AssertionError as e:
        raise AssertionError(f"{e}\n{f.text('bridge')[-1500:]}\n{f.rover.said[-20:]}") from e
    finally:
        eye.end()
        ctl.close()
        f.end()


class Sick(Scanner):
    """The same eyes, in a stand-in for a SICK TiM571: only `dirtlathe sicklidar` can read them. A thing is half a metre
    wide."""

    def __init__(self, rover: Rover):
        """Start serving scans."""
        self.tim = Tim571(lambda: [(way, metres, 0.5) for way, metres in self.seen()])
        super().__init__(rover)

    def run(self):
        """The scanner has a thread of its own."""

    def end(self):
        """Stop it."""
        super().end()
        self.tim.end()


def test_a_sick_lidar_on_the_machine(tmp_path, mqtt_broker):
    """The same with a SICK TiM571 (a stand-in) and `dirtlathe sicklidar` between it and the real firmware, on a port of
    its own. Somebody steps out: it stops. The lidar's plug is pulled, the program is killed, the lidar sends the same
    scan for ever: it stops each time, and stays stopped until a person's resume."""
    f = Field(tmp_path, mqtt_broker, next(INSTANCES), "PRX1_TYPE 2\n")
    f.program.write_text(SITE.replace("max_speed 3 mph", "max_speed 3 mph; lidar_stop 12 ft; lidar_slow 30 ft"))
    ctl, eye = Controller(mqtt_broker, "yard", "dz1"), Sick(f.rover)

    def reader() -> None:
        """Start the program."""
        f.run("sick", sys.executable, "-m", "dirtlathe.cli", "sicklidar", "--host", "127.0.0.1", "--port",
              str(eye.tim.port), "--vehicle", f"tcp:127.0.0.1:{f.rover.port + 1}")

    def why() -> set[str]:
        """What it is stopped for, now or as far as it remembers."""
        return {str(v) for e in ctl.latest()["errors"] for v in (e["code"], e.get("text"))}

    def goes() -> None:
        """A person's resume, and it is at speed again."""
        ctl.ready(timeout=30)
        assert until(lambda: f.rover.speed() > 1.25, timeout=30), (f.rover.speed(), why(), f.rover.said[-6:])
    try:
        reader()
        f.bridge()
        ctl.ready(timeout=120)
        drive(f, ctl, "o1")
        assert (ctl.latest().get("lidar") or {}).get("working") is True, ctl.latest()

        goes()
        for k in range(3):
            v, t0 = f.rover.speed(), time.time()
            eye.things = [(f.rover.xy[0] + 3.0 / FT, 100.0)]
            hold, rest, far = f.rover.stops(t0)
            show(f"SICK: somebody 3 m ahead ({k + 1})", hold, rest, far,
                 f"from {v:.2f} m/s, {eye.nearest():.2f} m left")
            assert rest < 2.0 and "lidarObstacle" in why() and eye.nearest() > 0.5
            eye.things = []
            stays(f, 2.0)
            goes()

        for name, breaks, mends in (
                ("silent", lambda: setattr(eye.tim, "mode", "silent"), lambda: setattr(eye.tim, "mode", "")),
                ("same scan for ever", lambda: setattr(eye.tim, "mode", "stuck"), lambda: setattr(eye.tim, "mode", "")),
                ("its program killed", lambda: f.kill("sick"), reader)):
            t0 = time.time()
            breaks()
            hold, rest, far = f.rover.stops(t0)
            show(f"SICK: {name}", hold, rest, far)
            assert rest < 4.0 and "lidarSilent" in why()
            mends()
            stays(f, 5.0)
            goes()
    except AssertionError as e:
        raise AssertionError(f"{e}\n{f.text('sick')[-1500:]}\n{f.text('bridge')[-1500:]}\n{f.rover.said[-20:]}") from e
    finally:
        eye.end()
        ctl.close()
        f.end()


class Senses(threading.Thread):
    """The site's scanner and its people sensor: the same ground every five seconds, and nobody, or a person."""

    def __init__(self, broker: str, shape: tuple[int, int]):
        """Start reporting."""
        super().__init__(daemon=True)
        self.bus = Bus(broker, f"senses-{time.time()}").start([])
        self.shape, self.person, self.scan, self.running, self.quiet = shape, None, True, True, False
        self.start()

    def run(self):
        """Twice a second who is there; every five seconds the ground."""
        k = 0
        while self.running:
            if not self.quiet:
                x, y = self.person or (0.0, 0.0)
                self.bus.pub(wire.topic("yard", None, "detection"), wire.detection(
                    "yard", "cam", k, "person" if self.person else "clear", x, y, ts=time.time()), qos=1)
            if k % 10 == 0:
                self.bus.pub(wire.topic("yard", None, "terrain"), wire.terrain(
                    "yard", "p", k, (0, 0), 4.0, self.shape, data=wire.encode_heights(np.full(self.shape, 101.0)),
                    ts=time.time()), qos=1)
            k += 1
            time.sleep(0.5)

    def end(self):
        """Stop reporting."""
        self.running = False
        self.join(5)
        self.bus.stop()


@pytest.mark.skipif(MOSQUITTO is None, reason="needs the mosquitto broker")
def test_the_whole_site_with_each_part_killed(tmp_path):
    """Broker, `dirtlathe run --real-time`, `dirtlathe mavlink` and the autopilot, as on a site. The controller plans
    its own passes and the rover drives them. Then, one at a time: a person comes near, the controller is killed, the
    broker is killed, the bridge is killed, the people sensor goes quiet, the e-stop is pressed. Each time the rover
    comes to rest, stays there when all is well again, and goes on only after `dirtlathe resume`."""
    port = free_port()
    broker = f"127.0.0.1:{port}"
    f = Field(tmp_path, broker, next(INSTANCES))
    cli = [sys.executable, "-m", "dirtlathe.cli"]
    senses = None

    def start_broker():
        """Mosquitto, on the site's port."""
        f.run("broker", MOSQUITTO, "-p", str(port))
        time.sleep(1.0)

    def start_controller():
        """The real controller, on the wall clock."""
        f.run("controller", *cli, "run", str(f.program), "--broker", broker, "--real-time")

    def command(*argv):
        """A command a person gives."""
        subprocess.run([*cli, argv[0], str(f.program), *argv[1:], "--broker", broker], check=True, timeout=20,
                       capture_output=True)

    def goes(timeout: float = 90.0):
        """Resume, as often as a person would, until it drives."""
        end = time.time() + timeout
        while time.time() < end:
            command("resume")
            if until(lambda: f.rover.speed() > 0.8, timeout=8):
                return
        raise AssertionError(f"does not go on: {f.text('bridge')[-900:]}\n{f.text('controller')[-1500:]}")

    try:
        start_broker()
        senses = Senses(broker, (50, 100))
        f.bridge()
        start_controller()
        assert until(lambda: "first survey" in f.text("controller"), timeout=60), f.text("controller")
        stays(f, 40.0)                                              # ready or not, nothing moves unasked
        goes(150.0)

        def case(what: str, fault, repair, within: float):
            """Do something to the site, see the rover come to rest, put it right, and see that it waits."""
            assert until(lambda: f.rover.speed() > 0.8, timeout=60), what
            t0 = time.time()
            fault()
            hold, rest, far = f.rover.stops(t0, timeout=within + 4)
            show(f"site: {what}", hold, rest, far)
            repair()
            stays(f, 10.0)
            assert (rest if within <= 2.0 else hold) < within, (what, hold, rest)
            goes()

        def person():
            """Somebody walks up to the machine."""
            senses.person = (f.rover.xy[0] + 10, f.rover.xy[1])
        case("person near", person, lambda: setattr(senses, "person", None), 2.0)
        case("controller killed", lambda: f.kill("controller"), start_controller, 2.0)
        case("broker killed", lambda: f.kill("broker"), start_broker, 2.0)
        case("bridge killed", lambda: f.kill("bridge"), f.bridge, 2.0)
        case("people sensor quiet", lambda: setattr(senses, "quiet", True),
             lambda: setattr(senses, "quiet", False), 6.0)
        assert until(lambda: f.rover.speed() > 0.8, timeout=60)
        t0 = time.time()
        command("estop")
        hold, rest, far = f.rover.stops(t0)
        show("site: dirtlathe estop", hold, rest, far, f"relay {'on' if f.rover.relay else 'off'}")
        assert f.rover.relay is False and not f.rover.armed
        command("estop", "--release")
        command("resume")
        stays(f, 10.0)                                              # after an e-stop the bridge has to be restarted
    finally:
        if senses is not None:
            senses.end()
        f.end()
