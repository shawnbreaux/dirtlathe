"""Safety and robustness of the runtime, with no external systems (these run in CI).

* e-stop: a release never restarts a machine (ISO 13850); only a deliberate resume does
* malformed traffic on the broker is skipped, never fatal
* message order survives waiting for the clock; a failed broker connection leaves nothing behind
* MAVLink: the whole protocol path against a fake ArduPilot written with pymavlink
* OPERA: kinematics, frames, carrier step planning and excavator planning without ROS
* the monitor shuts down with live connections open; `dirtlathe resume`
"""
import itertools
import json
import math
import os
import socket
import threading
import time
import types
import urllib.request

import numpy as np
import pytest
from conftest import EXAMPLE, EXAMPLES
from minibroker import CONNECT, PUBLISH, SUBACK, SUBSCRIBE, MiniBroker, packet, text

from dirtlathe import wire
from dirtlathe.checker import check, has_errors
from dirtlathe.cli import load, main
from dirtlathe.geo import Frame
from dirtlathe.parser import parse

pytest.importorskip("paho.mqtt")
from dirtlathe.runtime.bus import Bus, tolerant, wait_clock
from dirtlathe.runtime.machine import MachineSim

_ports = itertools.count(20_000 + os.getpid() % 8_000)


def free_port() -> int:
    """A port that is free for TCP and for UDP, and stays free until it is used.

    The ones the system hands out by itself (from 32768 up on Linux) are no good for that: the next socket opened
    without a number, the stand-in vehicle's own for one, can be given the same one. So these are taken from below, and
    none twice."""
    for port in _ports:
        with socket.socket() as tcp, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            try:
                tcp.bind(("127.0.0.1", port))
                udp.bind(("127.0.0.1", port))
            except OSError:
                continue
        return port
    raise AssertionError("no free port")


# -- e-stop latch ---------------------------------------------------------------------------------------
def until(cond, timeout: float = 5.0, poll=None) -> bool:
    """Wait for `cond()` to hold, calling `poll()` (a vehicle's) between looks; True if it did in time."""
    end = time.time() + timeout
    while not cond():
        if time.time() > end:
            return False
        if poll is not None:
            poll()
        time.sleep(0.02)
    return True


def machine() -> MachineSim:
    """The example's first machine, not connected to any broker: only its safety logic is used."""
    m = load(EXAMPLE)
    return MachineSim(m, next(iter(m.machines)), "localhost:1", (0.0, 0.0))


def test_estop_release_does_not_restart():
    """The e-stop latch, step by step.

    Pressing stops the machine. Releasing does not start it: it stays stopped as `estopReset` until someone sends a
    resume. Heartbeats do not count as a resume. The same holds for per-machine hold and stop commands.
    """
    ms = machine()
    assert ms.safety_state()[0] == "ok"
    hits = []
    ms.control("estop", {"pressed": True}, lambda: hits.append(ms.stop_latency_s))  # a real radio: no `wall`
    assert hits == [None] and ms.stop_latency_s is None          # the stop runs first; no latency without a stamp
    assert ms.safety_state() == ("stopped", [wire.error("estop")])
    ms.control("estop", {"pressed": True}, lambda: hits.append(1))
    assert len(hits) == 1                                    # a repeated press is one press
    ms.control("estop", {"pressed": False})
    assert ms.safety_state() == ("stopped", [wire.error("estopReset")])
    ms.control("safety", {"command": "heartbeat"})
    assert ms.safety_state()[1][0]["code"] == "estopReset"   # heartbeats do not resume
    ms.control("safety", {"command": "resume"})
    assert ms.safety_state()[0] == "ok"
    # the same through a per-machine instant action, with the simulated site's latency stamp
    ms.control("estop", {"pressed": True, "wall": time.time() - 0.01})
    assert 0.0 < ms.stop_latency_s < 1.0
    ms.control("estop", {"pressed": False})
    ms.control("instantAction", {"action": "hold"})
    assert ms.held and ms.safety_state()[0] == "stopped"
    ms.control("instantAction", {"action": "resume"})
    assert not ms.held and ms.safety_state()[0] == "ok"
    ms.control("instantAction", {"action": "stop"})
    assert ms.safety_state()[1][0]["code"] == "stop"
    ms.control("safety", {"command": "stop"})
    ms.control("safety", {"command": "resume"})
    assert ms.safety_state()[0] == "ok"


def test_malformed_messages_are_skipped(capsys):
    """A message with missing or wrong fields is reported and skipped, and crashes nothing. On the topics that stop
    machines, though, what cannot be understood is a stop. Errors that are not about a message are not hidden.
    """
    for kind, msg in (("estop", {}), ("instantAction", {"act": "stop"}), ("safety", {"command": None})):
        ms = machine()
        with tolerant(f"dirtlathe/v0/s/{kind}"):
            ms.control(kind, msg)
        assert ms.safety_state()[0] == "stopped"
    with tolerant("dirtlathe/v0/s/estop"):
        raise ValueError("bad")
    with tolerant("dirtlathe/v0/s/x"):
        {}["orderId"]
    err = capsys.readouterr().err
    assert err.count("ignored a malformed message") == 4 and "dirtlathe/v0/s/estop" in err
    with pytest.raises(RuntimeError), tolerant("t"):        # only message errors are swallowed
        raise RuntimeError("not a message error")


# -- the bus ------------------------------------------------------------------------------------------------
def test_bus_order_and_failed_connection(mqtt_broker):
    """Messages that arrive while waiting for the site clock are handed back in order, non-JSON traffic is dropped,
    and a failed connection exits with a clear message.
    """
    a = Bus(mqtt_broker, "order-a").start(["t/#", "sim/s/clock"])
    b = Bus(mqtt_broker, "order-b").start([])
    try:
        b.pub("t/1", {"n": 1}, qos=1)
        b.c.publish("t/raw", b"[1, 2]", qos=1)                # not a JSON object: dropped
        b.c.publish("t/bad", b"{oops", qos=1)                 # not JSON: dropped
        b.pub("t/2", {"n": 2}, qos=1)
        time.sleep(0.3)
        b.pub("sim/s/clock", {"t0": time.time(), "speed": 1.0, "epoch": 0.0}, retain=True, qos=1)
        time.sleep(0.3)
        b.pub("t/3", {"n": 3}, qos=1)
        time.sleep(0.3)
        wait_clock(a, "s")
        got = [m["n"] for _, m in a.drain(0.5)]
        assert got == [1, 2, 3]                               # handed back ahead of anything newer
        b.clear("sim/s/clock")
    finally:
        a.stop()
        b.stop()
    with pytest.raises(SystemExit, match="cannot reach"):
        Bus(f"127.0.0.1:{free_port()}", "nobody").start([], timeout=0.5)
    # the leak check (conftest) fails this test if the failed connection left a thread or socket behind


class SlowBroker(MiniBroker):
    """The stand-in broker, with a say in how subscriptions are answered: after `delay` seconds each, and those in
    `answers` with that code (0x80: refused; None: not at all) instead of granted. It notes what it is sent."""

    def __init__(self, delay: float = 0.0, answers: dict[str, int | None] | None = None):
        """Listen on a free port of this computer."""
        self.delay, self.answers = delay, answers or {}
        self.published: list[tuple[str, float]] = []        # what clients published: (topic, when)
        self.confirmed: list[float] = []                    # when each subscription was granted
        self.connections = 0
        super().__init__()                                  # last: it starts to listen here

    def _packet(self, c, kind, flags, b):
        """Act on one packet. False when the client says goodbye."""
        if kind == CONNECT:
            self.connections += 1
        elif kind == PUBLISH:
            self.published.append((text(b, 0)[0].decode(), time.monotonic()))
        elif kind == SUBSCRIBE:
            time.sleep(self.delay)
            code = self.answers.get(text(b, 2)[0].decode(), 1)
            if code != 1:
                if code is not None:
                    c.send(packet(SUBACK, 0, b[:2] + bytes([code])))
                return True
            self.confirmed.append(time.monotonic())
        return super()._packet(c, kind, flags, b)

    def kick(self) -> None:
        """Drop every connection, as a radio link does."""
        with self.lock:
            for c in self.clients:
                c.sock.shutdown(socket.SHUT_RDWR)


def test_the_bus_has_started_only_when_its_subscriptions_are_confirmed():
    """A broker that takes 0.4 s over each subscription. `start` used to return as soon as the connection stood, so
    the bridge could switch the engine's relay on before the broker had even taken its subscription to the e-stop.
    Now it returns when every subscription is confirmed, a retained e-stop is there at once, and only then is the
    client announced online: a machine that cannot hear a stop yet is not."""
    with SlowBroker(delay=0.4) as b:
        b.retained["t/estop"] = b'{"pressed": true}'
        a = Bus(b.address, "waits", birth=lambda: ("t/online", {"up": True})).start(["t/order", "t/estop"])
        try:
            assert len(b.confirmed) == 2
            assert a.drain(1.0) == [("t/estop", {"pressed": True})]
            assert until(lambda: b.published, timeout=5)
            assert b.published[0][0] == "t/online" and b.published[0][1] >= b.confirmed[-1]
        finally:
            a.stop()


def test_a_client_with_nothing_to_hear_waits_for_no_confirmation():
    """`dirtlathe estop` and the other commands that only publish subscribe to nothing: they start as soon as they are
    connected."""
    with SlowBroker(delay=5.0) as b:
        t0 = time.monotonic()
        a = Bus(b.address, "talks", birth=lambda: ("t/online", {"up": True})).start([])
        try:
            assert time.monotonic() - t0 < 2.0 and a.pub("t/estop", {"pressed": True}, qos=1, wait=5.0)
            assert [t for t, _ in b.published] == ["t/online", "t/estop"]
        finally:
            a.stop()


@pytest.mark.parametrize("code, says", [(0x80, "refused the subscription to t/estop"),
                                        (None, "did not confirm the subscription to t/estop")])
def test_a_program_that_cannot_hear_the_e_stop_does_not_start(code, says):
    """The broker refuses the subscription to the e-stop, or never answers it: the program exits and says which topic,
    and has not announced itself online. It used to run on, deaf to that topic, with no word about it."""
    with SlowBroker(answers={"t/estop": code}) as b:
        with pytest.raises(SystemExit, match=says):
            a = Bus(b.address, "deaf", birth=lambda: ("t/online", {"up": True}))
            a.start(["t/order", "t/estop"], timeout=1.0)
            a.stop()                                        # it did start: leave no thread behind on the way to failing
        assert b.published == []


def test_a_subscription_refused_after_a_reconnect_ends_the_connection(capsys):
    """The link drops, and the broker, with new access rules by then, refuses the e-stop's topic. The client leaves the
    broker and says why, and does not announce itself online: a machine then hears no heartbeat and stops. It used
    to go on with everything but the e-stop."""
    with SlowBroker() as b:
        a = Bus(b.address, "deaf-later", birth=lambda: ("t/online", {"up": True})).start(["t/order", "t/estop"])
        try:
            assert until(lambda: len(b.published) == 1, timeout=5)
            b.answers["t/estop"] = 0x80
            b.kick()
            assert until(lambda: b.connections == 2 and not a.connected.is_set(), timeout=10)
            time.sleep(2.5)                                     # longer than it waits between two attempts to connect
            assert b.connections == 2 and len(b.published) == 1
            assert "refused the subscription to t/estop" in capsys.readouterr().err
        finally:
            a.stop()


# -- MAVLink against a fake ArduPilot -----------------------------------------------------------------------
class FakeRover(threading.Thread):
    """Enough of ArduPilot Rover's MAVLink behaviour: heartbeats, positions (zeros until its EKF has an
    origin), GPS, the mission and fence handshakes, parameters, modes, arming; in AUTO it drives to each waypoint
    in turn."""

    gimbal = False                                # another component aboard sends heartbeats too, before each of ours

    def __init__(self, port: int, lat0: float, lon0: float):
        """Connect out to the bridge's UDP port, as a vehicle at (lat0, lon0) in HOLD (mode 4), disarmed."""
        super().__init__(daemon=True)
        from pymavlink import mavutil
        self.m = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port}", source_system=1, source_component=1)
        self.lat, self.lon, self.origin = lat0, lon0, False
        self.started = time.time()                # its clock counts from here
        self.armed, self.mode, self.items, self.reached = False, 4, [], 0
        self.commands, self.modes, self.running, self.beating = [], [], True, True
        self.reject = False                       # refuse the next mission upload (MAV_MISSION_ERROR)
        # Rover 4.8's defaults for the parameters the bridge sets up, and what has been uploaded as fences.
        # MOT_SAFE_DISARM is set to 1 here (Rover's default is 0), so that the bridge has to write it.
        self.params = {"FENCE_ENABLE": 0.0, "FENCE_TYPE": 6.0, "FENCE_ACTION": 1.0, "OA_TYPE": 0.0,
                       "FS_GCS_ENABLE": 0.0, "FS_ACTION": 2.0, "FS_GCS_TIMEOUT": 5.0, "MAV_GCS_SYSID": 255.0,
                       "MAV_GCS_SYSID_HI": 0.0, "MOT_SAFE_DISARM": 1.0,
                       "RELAY1_DEFAULT": 0.0, "RELAY1_INVERTED": 0.0}      # the kill relay: off at start, not inverted
        self.fence, self.incoming, self.sets = [], {}, []
        self.gcs_beats, self.breach = [], False   # times of heartbeats from the bridge; "outside the fence"
        self.alt_mm = 0                           # the altitude it reports, millimetres
        self.gps2 = None                          # its second GPS, if it has one: (altitude mm, fix type)
        self.dwell, self.arrived = 0.0, 0.0       # seconds it stays at each waypoint; when it reached the last one
        self.gps_on = True                        # stream GPS_RAW_INT (False: the GPS is unplugged)
        self.drop_disarm = 0                      # forced disarms to lose on the way, as a radio link can
        self.drop_relay_off = 0                   # relay-off commands to lose on the way
        self.dropped = 0                          # how many it lost (disarms and relay-offs)
        self.relays, self.relay_result = {}, 0    # relay number -> on; the MAV_RESULT it answers relay commands with
        self.params.update(FS_TIMEOUT=1.5, FS_EKF_ACTION=1.0, WP_SPEED=5.0)
        self.speed = 2.0                          # m/s: it drives from waypoint to waypoint
        self.stuck = False                        # a drive lever held over: it moves whatever mode it is in
        self.mute_missions = False                # answer no mission upload
        self.deaf = 0                             # mode changes to lose on the way
        self.shift = (0.0, 0.0)                   # degrees its autopilot's estimate is off by; the receiver's is not
        self.ekf = 831                            # EKF_STATUS_REPORT flags: all is well
        self.pos_on = True                        # stream GLOBAL_POSITION_INT
        self.h_acc = 0                            # the receiver's own error estimate, mm
        self.fix = 6                              # its fix type (6: RTK fixed)
        self.yaw = 0                              # its receiver's heading, 0.01 degrees (0: gives none, 65535: not now)
        self.no_arm = False                       # refuse to arm (a pre-arm check fails)
        self.dog = 3                              # the version of the watchdog script on board, where there is one

    def send_state(self):
        """Send what a vehicle streams: heartbeat, position and GPS status."""
        mav = self.m.mav
        if self.gimbal:
            mav.srcComponent = 154                # MAV_COMP_ID_GIMBAL: type 26, no autopilot (8), never armed
            mav.heartbeat_send(26, 8, 0, 0, 4)
            mav.srcComponent = 1
        if self.beating:
            mav.heartbeat_send(10, 3, (128 if self.armed else 0) | 1, self.mode, 4)
        lat, lon = (self.lat, self.lon) if self.origin else (0.0, 0.0)
        if self.pos_on:
            at = (lat + self.shift[0], lon + self.shift[1]) if self.origin else (0.0, 0.0)
            mav.global_position_int_send(0, round(at[0] * 1e7), round(at[1] * 1e7), self.alt_mm, 0, 0, 0, 0, 9000)
        if self.gps_on:
            mav.gps_raw_int_send(0, self.fix, round(self.lat * 1e7), round(self.lon * 1e7), 0, 50, 50, 0, 0, 20,
                                 h_acc=self.h_acc, yaw=self.yaw)
        if "DLK_RELAY" in self.params and self.dog is not None:       # the script is on board and says it is alive
            r = self.params["DLK_RELAY"]
            boot_ms = round((time.time() - self.started) * 1000)
            mav.named_value_float_send(boot_ms, b"DLK_WDOG", self.dog * 100 + r if r >= 0 else 0.0)
        mav.ekf_status_report_send(self.ekf, 0.1, 0.1, 0.1, 0.1, 0.0)
        mav.fence_status_send(int(self.breach), int(self.breach), 0, 0)
        if self.gps2 is not None:
            mav.gps2_raw_send(0, self.gps2[1], round(self.lat * 1e7), round(self.lon * 1e7), self.gps2[0], 50, 50,
                              0, 0, 20, 0, 0)

    def run(self):
        """The vehicle's loop: stream state ten times a second, answer messages, and in AUTO (mode 10) and armed, drive
        to each waypoint in turn. With `stuck` it goes on driving east whatever it is told, until its engine stops.
        """
        last = moved = 0.0
        while self.running:
            if time.time() - last > 0.1:
                self.send_state()
                last = time.time()
            msg = self.m.recv_match(blocking=True, timeout=0.05)
            if msg is not None:
                self.handle(msg)
            dt, moved = min(time.time() - moved, 0.2), time.time()
            if self.stuck and self.relays.get(0) is not False:
                self.lon += self.speed * dt / 91_800               # metres to degrees at this latitude
            elif self.mode == 10 and self.armed and self.items:
                wps = [i for i in self.items if i.command == 16 and i.seq > 0]
                if self.reached < len(wps) and time.time() - self.arrived >= self.dwell:
                    w = wps[self.reached]
                    n, e = (w.x / 1e7 - self.lat) * 110_900, (w.y / 1e7 - self.lon) * 91_800
                    part = min(1.0, self.speed * dt / max(math.hypot(n, e), 1e-9))
                    self.lat += (w.x / 1e7 - self.lat) * part
                    self.lon += (w.y / 1e7 - self.lon) * part
                    if part < 1.0:
                        continue
                    self.reached += 1
                    self.arrived = time.time()
                    self.send_state()                       # a vehicle is at the waypoint before it says so
                    self.m.mav.mission_item_reached_send(w.seq)
        self.m.close()

    def handle(self, msg):
        """Answer one message from the bridge: the mission upload handshake, commands (arm and disarm are obeyed), and
        mode changes.
        """
        t = msg.get_type()
        kind = getattr(msg, "mission_type", 0)                        # 0: mission, 1: fence
        if t == "MISSION_COUNT" and self.mute_missions and kind == 0:
            return                                                    # it has hung, as far as missions go
        if t == "MISSION_COUNT" and self.reject:
            self.m.mav.mission_ack_send(255, 0, 1, kind)              # the old mission stays on board
        elif t == "MISSION_COUNT":
            self.incoming[kind] = [None] * msg.count
            self.m.mav.mission_request_int_send(255, 0, 0, kind)
        elif t == "MISSION_ITEM_INT":
            got = self.incoming[kind]
            got[msg.seq] = msg
            if msg.seq + 1 < len(got):
                self.m.mav.mission_request_int_send(255, 0, msg.seq + 1, kind)
            else:
                if kind == 1:
                    self.fence = got
                else:
                    self.items, self.reached = got, 0
                self.m.mav.mission_ack_send(255, 0, 0, kind)
        elif t in ("PARAM_REQUEST_READ", "PARAM_SET"):
            name = str(msg.param_id).rstrip("\x00")
            if name in self.params:                                   # an unknown parameter gets no answer
                if t == "PARAM_SET":
                    self.params[name] = float(msg.param_value)
                    self.sets.append(name)
                self.m.mav.param_value_send(name.encode(), self.params[name], 9, len(self.params), 0)
        elif t == "PARAM_REQUEST_LIST":                               # all of them, as a ground station asks
            for i, (name, value) in enumerate(list(self.params.items())):
                self.m.mav.param_value_send(name.encode(), value, 9, len(self.params), i)
        elif t == "HEARTBEAT" and msg.type == 6:
            self.gcs_beats.append((msg.get_srcSystem(), time.time()))
        elif t == "COMMAND_LONG":
            if msg.command == 400 and msg.param2 == 21196 and self.drop_disarm > 0:
                self.drop_disarm -= 1                                 # lost on the radio link: never arrives
                self.dropped += 1
                return
            if msg.command == 181 and msg.param2 == 0 and self.drop_relay_off > 0:
                self.drop_relay_off -= 1                              # lost too: no acknowledgement either
                self.dropped += 1
                return
            self.commands.append((msg.command, msg.param1, msg.param2))
            if msg.command == 400 and not (self.no_arm and msg.param1 == 1):
                self.armed = msg.param1 == 1
            elif msg.command == 181:                                  # MAV_CMD_DO_SET_RELAY, acknowledged
                if self.relay_result == 0:
                    self.relays[int(msg.param1)] = msg.param2 == 1
                self.m.mav.command_ack_send(181, self.relay_result)
        elif t == "SET_MODE" and self.deaf > 0:
            self.deaf -= 1                                            # lost on the radio link
        elif t == "SET_MODE":
            self.mode = msg.custom_mode
            self.modes.append(msg.custom_mode)


def test_mavlink_bridge_against_fake_ardupilot(mqtt_broker):
    """The MAVLink bridge from end to end against the fake vehicle.

    In order: no position until the autopilot has one; an order becomes a mission with its speed limit, is driven
    and reported done; a refused mission fails the order without the old mission being re-run; the next order
    works; the e-stop force-disarms; release leaves it stopped; losing the vehicle's heartbeat is reported.
    """
    pytest.importorskip("pymavlink")
    from test_bridges import SRC, Controller

    from dirtlathe.checker import check
    from dirtlathe.parser import parse
    from dirtlathe.runtime.mavlink import run_mavlink
    model, _ = check(parse(SRC))
    lat0, lon0 = 34.4459, -85.7197
    frame = Frame(0.3048, 0.0, lat0, lon0)
    port = free_port()
    rover = FakeRover(port, lat0, lon0)
    rover.start()
    ctl = Controller(mqtt_broker, "yard", "dz1")
    bridge = threading.Thread(target=run_mavlink, args=(model, "dz1", mqtt_broker, f"udpin:127.0.0.1:{port}",
                                                       frame, 6, False, 60), daemon=True)
    try:
        bridge.start()
        first = ctl.wait(lambda s: True, timeout=15)
        assert any(e["code"] == "vehicleNoPose" for e in first["errors"])   # zeros are not a position
        time.sleep(0.5)
        assert ctl.latest()["safetyState"] == "stopped"                     # still none while it sends zeros
        rover.origin = True                                                  # the autopilot's EKF has an origin
        held = ctl.wait(lambda s: "restartNeeded" in [e["code"] for e in s["errors"]], timeout=15)
        assert held["safetyState"] == "stopped"                              # started: waits for a person
        ok = ctl.ready()
        assert math.hypot(ok["pose"]["x"], ok["pose"]["y"]) < 0.5
        assert ok["pose"]["heading"] == pytest.approx(0.0, abs=1e-6)        # bearing 90 deg = site +x
        ctl.send("order", wire.order("yard", "dz1", 1, "m1", 0, "cut", "cut", [[20, -5], [60, -5], [60, 5], [20, 5]],
                                     {}, {"maxSpeed": 1.5}))
        done = ctl.wait(lambda s: s["orderId"] == "m1" and s["progress"] == 1.0, timeout=20)
        assert math.hypot(done["pose"]["x"] - 60, done["pose"]["y"]) < 0.1
        cmds = [i.command for i in rover.items]
        assert cmds[0] == 16 and cmds[1] == 178 and rover.items[1].param2 == pytest.approx(1.5)
        assert (400, 1.0, 0.0) in rover.commands and 10 in rover.modes          # armed, AUTO
        time.sleep(0.3)
        assert rover.mode == 4                                                   # HOLD when done
        rover.mode = 10                                  # left in AUTO with no order of ours: held again at once
        time.sleep(1.5)
        assert rover.mode == 4
        # a refused mission upload: the order is never reported done on the back of the last mission,
        # the vehicle is never put in AUTO to re-run it, and the next order works again
        rover.reject, n_modes = True, len(rover.modes)
        far = [[60, -5], [160, -5], [160, 5], [60, 5]]
        ctl.send("order", wire.order("yard", "dz1", 2, "bad", 0, "cut", "cut", far, {}, {}))
        refused = ctl.wait(lambda s: s["orderId"] == "bad" and s["errors"], timeout=10)
        assert refused["safetyState"] == "stopped"
        assert wire.error("orderFailed", "vehicleMissionRejected") in refused["errors"]
        free = ctl.wait(lambda s: s["orderId"] is None, timeout=5)         # the order is dropped: free again
        assert free["safetyState"] == "ok" and free["errors"] == []
        time.sleep(1.0)
        assert all(s["progress"] < 1.0 for s in ctl.states if s["orderId"] == "bad")
        assert 10 not in rover.modes[n_modes:]
        assert math.hypot(ctl.latest()["pose"]["x"] - 60, ctl.latest()["pose"]["y"]) < 0.1    # has not moved
        rover.reject = False
        ctl.send("order", wire.order("yard", "dz1", 3, "m2", 0, "cut", "cut", far, {}, {}))
        again = ctl.wait(lambda s: s["orderId"] == "m2" and s["progress"] == 1.0, timeout=20)
        assert again["safetyState"] == "ok" and abs(again["pose"]["x"] - 160) < 0.1
        ctl.send("order", wire.order("yard", "dz1", 4, "m3", 0, "cut", "cut", [[160, -5], [60, -5], [60, 5], [160, 5]],
                                     {}, {}))
        rover.dwell = 5.0                                                        # slow enough to take over
        ctl.wait(lambda s: s["orderId"] == "m3" and s["driving"], timeout=10)
        # a person takes the machine on the RC transmitter: reported, and the bridge sends it nothing
        n_modes, n_cmds = len(rover.modes), len(rover.commands)
        rover.mode = 0                                                           # MANUAL, armed
        manual = ctl.wait(lambda s: any(e["code"] == "vehicleManualMode" for e in s["errors"]), timeout=10)
        assert manual["safetyState"] == "stopped" and not manual["driving"]
        # A reminder of the speed limit may have crossed the takeover on the way (MANUAL takes no notice of it). No
        # mode and no arming command may, and once the bridge knows, nothing at all.
        assert [c for c in rover.commands[n_cmds:] if c[0] != 178] == []
        n_cmds = len(rover.commands)
        time.sleep(1.5)
        assert rover.mode == 0 and rover.modes[n_modes:] == [] and rover.commands[n_cmds:] == []
        rover.mode = 4                                       # handed back in HOLD: it stays stopped, not in AUTO
        held = ctl.wait(lambda s: not any(e["code"] == "vehicleManualMode" for e in s["errors"]), timeout=10)
        assert held["safetyState"] == "stopped" and wire.error("stop") in held["errors"]
        time.sleep(1.5)
        assert 10 not in rover.modes[n_modes:]
        ctl.resume()
        ctl.wait(lambda s: s["orderId"] == "m3" and s["driving"], timeout=10)       # a deliberate resume
        assert until(lambda: rover.mode == 10)
        ctl.bus.pub(wire.topic("yard", None, "estop"), {"pressed": True}, qos=1)
        ctl.wait(lambda s: s["safetyState"] == "stopped", timeout=10)
        time.sleep(0.5)
        assert (400, 0.0, 21196.0) in rover.commands                            # forced disarm
        ctl.bus.pub(wire.topic("yard", None, "estop"), {"pressed": False}, qos=1)
        reset = ctl.wait(lambda s: any(e["code"] == "estopReset" for e in s["errors"]), timeout=10)
        assert reset["safetyState"] == "stopped"
        rover.beating = False
        lost = ctl.wait(lambda s: any(e["code"] == "vehicleLinkLost" for e in s["errors"]), timeout=10)
        assert lost["safetyState"] == "stopped"
    finally:
        ctl.close(bridge)
        rover.running = False
        rover.join(5)


FENCED = """dirtlathe 0.0.2
site yard { crs "LOCAL:ft"; units ft; design "d.xml"; boundary rect (0, 0) (200, 100); grid 2 ft }
probe p { kind tethered_uav; rate 5 min; accuracy 0.05 ft; coverage site; stale_after 15 min }
machine dz1 { class dozer; blade 10 ft; max_speed 3 mph }
zone pad { role cut; area rect (0, 0) (200, 100); tolerance ±0.1 ft }
zone well { role exclusion; area rect (90, 40) (110, 60); buffer 5 ft }
stockpile sp { area rect (210, 0) (240, 30); available 0 yd3 }
task cut_pad { op cut; zone pad; by dz1; spoil -> sp; until in_tolerance(pad) }
"""


def test_offset_polygon():
    """A polygon grows by the same distance on every side, whichever way its corners are listed, including at an
    inside corner; a negative distance shrinks it.
    """
    from dirtlathe.geo import offset_polygon
    square = [(0, 0), (10, 0), (10, 10), (0, 10)]
    grown = [(-2, -2), (12, -2), (12, 12), (-2, 12)]
    close = np.testing.assert_allclose
    close(offset_polygon(square, 2.0), grown, atol=1e-9)
    close(offset_polygon(square[::-1], 2.0), grown[::-1], atol=1e-9)                     # clockwise
    close(offset_polygon(square, -2.0), [(2, 2), (8, 2), (8, 8), (2, 8)], atol=1e-9)
    ell = [(0, 0), (10, 0), (10, 4), (4, 4), (4, 10), (0, 10)]                           # L-shaped
    close(offset_polygon(ell, 1.0), [(-1, -1), (11, -1), (11, 5), (5, 5), (5, 11), (-1, 11)], atol=1e-9)


def test_site_limits_become_vehicle_fences():
    """The vehicle's inclusion fence is the hull of everything the program names (here the boundary and a stockpile
    outside it), grown by a margin; each exclusion zone, grown by its buffer, is an exclusion fence. Converted
    back from latitude and longitude the corners are where the program put them. No areas, no fence.
    """
    from dirtlathe.geo import convex_hull
    from dirtlathe.runtime.mavlink import CMD_FENCE_INSIDE, CMD_FENCE_OUTSIDE, fence_items
    model, diags = check(parse(FENCED))
    assert not has_errors(diags)
    frame = Frame(0.3048, 30.0, 34.4459, -85.7197)                                        # a site turned 30 degrees

    def corners(items):
        """The fence corners back in site coordinates, with each item's command and polygon size."""
        x, y = frame.wgs84_to_local([i[7] / 1e7 for i in items], [i[8] / 1e7 for i in items])
        return [(i[2], i[3]) for i in items], np.column_stack([x, y])

    kinds, xy = corners(fence_items(model, frame, margin_m=0.0))
    assert kinds == [(CMD_FENCE_INSIDE, 5)] * 5 + [(CMD_FENCE_OUTSIDE, 4)] * 4
    want = [(0, 0), (240, 0), (240, 30), (200, 100), (0, 100), (85, 35), (115, 35), (115, 65), (85, 65)]
    assert xy == pytest.approx(np.array(want, float), abs=0.05)                           # 1e-7 degrees is 1 cm
    only_pad, _ = check(parse(FENCED.replace("stockpile sp { area rect (210, 0) (240, 30); available 0 yd3 }\n", "")
                              .replace("spoil -> sp; ", "")))
    kinds, xy = corners(fence_items(only_pad, frame))                                     # the default 10 m margin
    m = 10 / 0.3048
    assert xy[:4] == pytest.approx(np.array([(-m, -m), (200 + m, -m), (200 + m, 100 + m), (-m, 100 + m)]), abs=0.05)
    assert [i[0] for i in fence_items(model, frame)] == list(range(9))                    # items are numbered in order
    assert convex_hull([(0, 0), (4, 0), (4, 4), (0, 4), (2, 2), (2, 0), (4, 0)]) == [(0, 0), (4, 0), (4, 4), (0, 4)]
    assert convex_hull([(0, 0), (1, 1)]) == [(0, 0), (1, 1)]


def test_mavlink_setup_makes_the_vehicle_protect_itself(capsys):
    """Connecting sets the vehicle up: its failsafe watches the bridge's heartbeat, the fences are on board and
    switched on, and only parameters that differ are written (a second connection writes none). The bridge then
    sends a heartbeat five times a second, and reports a fence breach as a fault. An older parameter name is found; a
    vehicle that will not be set up is refused, with the link closed.
    """
    pytest.importorskip("pymavlink")
    from dirtlathe.runtime.mavlink import VEHICLE_SETUP, Vehicle, fence_items
    model, _ = check(parse(FENCED))
    lat0, lon0 = 34.4459, -85.7197
    frame = Frame(0.3048, 0.0, lat0, lon0)
    fences = fence_items(model, frame)
    port = free_port()
    rover = FakeRover(port, lat0, lon0)
    rover.start()
    try:
        v = Vehicle(f"udpin:127.0.0.1:{port}", frame, fences=fences)
        try:
            want = {names[0]: value for names, value, _ in VEHICLE_SETUP}
            already = ("FS_ACTION", "FS_EKF_ACTION")
            # No speed limit was given here, and the autopilot has no range of ground stations to take away.
            assert rover.params == pytest.approx({**want, "WP_SPEED": 5.0, "MAV_GCS_SYSID_HI": 0.0,
                                                  "RELAY1_DEFAULT": 0.0, "RELAY1_INVERTED": 0.0})
            assert sorted(rover.sets) == sorted(n for n in want if n not in already)
            assert [(f.command, f.param1, f.x, f.y, f.mission_type) for f in rover.fence] == \
                [(i[2], i[3], i[7], i[8], 1) for i in fences]
            err = capsys.readouterr().err
            assert "OA_TYPE: 0 -> 2" in err and "RESTART THE AUTOPILOT" in err         # it will not arm before
            assert "FS_GCS_ENABLE: 0 -> 1" in err and "uploaded 2 fence polygon(s), 9 corners" in err
            end = time.time() + 3.2
            while time.time() < end:
                v.poll()
                time.sleep(0.05)
            beats = [t for sysid, t in rover.gcs_beats if sysid == 254]
            assert len(beats) >= 10 and np.diff(beats).max() < 0.5        # the failsafe allows 0.8 s of silence
            assert v.fault is None
            rover.breach = True
            end = time.time() + 2
            while v.fault is None and time.time() < end:
                v.poll()
                time.sleep(0.05)
            assert v.fault == "vehicleFenceBreach"
        finally:
            v.close()
        rover.sets.clear()
        Vehicle(f"udpin:127.0.0.1:{port}", frame, fences=fences).close()                  # nothing left to change
        assert rover.sets == []
        Vehicle(f"udpin:127.0.0.1:{port}", frame, fences=[]).close()                      # a site without limits:
        assert rover.sets == []                                                           # failsafe only, no upload
        rover.params["SYSID_MYGCS"] = rover.params.pop("MAV_GCS_SYSID") + 1
        Vehicle(f"udpin:127.0.0.1:{port}", frame, fences=fences).close()
        assert rover.params["SYSID_MYGCS"] == 254
        del rover.params["FENCE_ACTION"]                                                  # not a Rover at all
        with pytest.raises(ValueError, match="FENCE_ACTION"):
            Vehicle(f"udpin:127.0.0.1:{port}", frame, fences=fences)
    finally:
        rover.running = False
        rover.join(5)


def _vehicle(watchdog: bool = False, **kw):
    """A fake rover and a Vehicle connected to it (no fences, no parameters written). The caller stops both.

    With `watchdog` the rover runs the engine kill watchdog script: it answers for DLK_RELAY, watching nothing yet.
    """
    from dirtlathe.runtime.mavlink import Vehicle
    lat0, lon0 = 34.4459, -85.7197
    port = free_port()
    rover = FakeRover(port, lat0, lon0)
    if watchdog:
        rover.params["DLK_RELAY"] = -1.0
        rover.params["MAV_GCS_SYSID"] = 254.0     # set up before: its failsafe and watchdog watch this bridge
    rover.start()
    try:
        return rover, Vehicle(f"udpin:127.0.0.1:{port}", Frame(0.3048, 0.0, lat0, lon0), **kw)
    except BaseException:
        rover.running = False
        rover.join(5)
        raise


def _done(rover, v) -> None:
    """Close the vehicle link and stop the fake rover."""
    v.close()
    rover.running = False
    rover.join(5)


def test_mavlink_estop_is_repeated_until_the_vehicle_disarms():
    """An e-stop's forced disarm lost on the link is sent again until the vehicle's heartbeat shows it disarmed, and
    its kill relay-off until the vehicle acknowledges it, and no more after that. The relay is answered for (and
    off) at connection, on from the first poll, and never back on after an e-stop.
    """
    pytest.importorskip("pymavlink")
    rover, v = _vehicle(watchdog=True, kill_relay=0)
    try:
        assert rover.relays == {0: False} and rover.params["DLK_RELAY"] == 0   # the watchdog watches relay 0
        v.poll()
        assert rover.relays == {0: True}                                 # the bridge runs: the engine may run
        rover.armed = True
        assert until(lambda: v.armed, poll=v.poll)
        rover.drop_disarm, rover.drop_relay_off = 2, 3                   # the first ones are lost
        v.estop()
        assert until(lambda: not rover.armed and not v.disarming and not v.relay_unconfirmed, timeout=5,
                     poll=v.poll)
        assert rover.dropped == 5 and rover.relays == {0: False}
        disarms = [c for c in rover.commands if c == (400, 0.0, 21196.0)]
        assert len(disarms) == 1                                         # the third got through
        assert [c for c in rover.commands if c[0] == 181] == [(181, 0.0, 0.0), (181, 0.0, 1.0), (181, 0.0, 0.0)]
        n = len(rover.commands)
        until(lambda: False, timeout=1.5, poll=v.poll)
        assert len(rover.commands) == n                                  # confirmed: nothing more is sent
        v.n_wp = 3                                                       # as if a mission of ours were on board
        until(lambda: False, timeout=1.5, poll=lambda: (v.poll(), v.pause(False)))
        assert not rover.armed and rover.relays == {0: False}            # never re-armed or restarted from here
    finally:
        _done(rover, v)


def test_mavlink_kill_relay_must_be_acknowledged():
    """A vehicle that refuses the kill relay is not driven: the bridge will not start with a run circuit it cannot
    open.
    """
    pytest.importorskip("pymavlink")
    from dirtlathe.runtime.mavlink import Vehicle
    lat0, lon0 = 34.4459, -85.7197
    port = free_port()
    rover = FakeRover(port, lat0, lon0)
    rover.params["DLK_RELAY"] = 2.0
    rover.params["MAV_GCS_SYSID"] = 254.0
    rover.params.update(RELAY3_DEFAULT=0.0, RELAY3_INVERTED=0.0)         # set up, as far as its settings go
    rover.relay_result = 4                                               # MAV_RESULT_FAILED
    rover.start()
    try:
        with pytest.raises(ValueError, match="refused relay 2"):
            Vehicle(f"udpin:127.0.0.1:{port}", Frame(0.3048, 0.0, lat0, lon0), kill_relay=2)
    finally:
        rover.running = False
        rover.join(5)


def test_mavlink_kill_relay_needs_the_autopilots_watchdog():
    """Without the engine kill watchdog script on the autopilot, a crashed bridge would leave the engine running: the
    bridge will not start, says where the script is, and switches nothing on. The script ships with the package.
    """
    pytest.importorskip("pymavlink")

    from dirtlathe.runtime.mavlink import Vehicle, watchdog_script
    assert os.path.isfile(watchdog_script()) and watchdog_script().endswith("kill_watchdog.lua")
    lat0, lon0 = 34.4459, -85.7197
    port = free_port()
    rover = FakeRover(port, lat0, lon0)                                  # no DLK_RELAY: no script running
    rover.start()
    try:
        with pytest.raises(ValueError, match="not running the engine kill watchdog") as e:
            Vehicle(f"udpin:127.0.0.1:{port}", Frame(0.3048, 0.0, lat0, lon0), kill_relay=0)
        assert watchdog_script() in str(e.value) and "SCR_ENABLE" in str(e.value)
        assert rover.relays.get(0) is not True                           # never switched on
    finally:
        rover.running = False
        rover.join(5)


def test_mavlink_takes_no_range_of_ground_stations(capsys):
    """ArduPilot 4.7 takes every system id from MAV_GCS_SYSID to MAV_GCS_SYSID_HI for its ground station. Left at 255
    with the bridge at 254, an operator's laptop counts too: its heartbeat keeps the failsafe from holding and the
    watchdog script from cutting the engine after the bridge has crashed. Setting the vehicle up, the bridge takes the
    range away and says so. It used to leave it. A range that ends at the bridge, or below it, takes in nothing else and
    is left alone; so is firmware from before 4.7, which has no such parameter and is not written one."""
    pytest.importorskip("pymavlink")
    from dirtlathe.runtime.mavlink import Vehicle
    lat0, lon0 = 34.4459, -85.7197
    frame = Frame(0.3048, 0.0, lat0, lon0)
    port = free_port()
    rover = FakeRover(port, lat0, lon0)
    rover.params["MAV_GCS_SYSID_HI"] = 255.0
    rover.start()
    try:
        Vehicle(f"udpin:127.0.0.1:{port}", frame, fences=[]).close()
        assert rover.params["MAV_GCS_SYSID"] == 254 and rover.params["MAV_GCS_SYSID_HI"] == 0
        assert "MAV_GCS_SYSID_HI: 255 -> 0" in capsys.readouterr().err
        for harmless in (254.0, 100.0):
            rover.params["MAV_GCS_SYSID_HI"] = harmless
            rover.sets.clear()
            Vehicle(f"udpin:127.0.0.1:{port}", frame, fences=[]).close()
            assert rover.sets == [] and rover.params["MAV_GCS_SYSID_HI"] == harmless
        # The new name, and no answer for the second parameter: the answer was lost, and that is not "no range".
        del rover.params["MAV_GCS_SYSID_HI"]
        with pytest.raises(ValueError, match="does not answer for parameter MAV_GCS_SYSID_HI"):
            Vehicle(f"udpin:127.0.0.1:{port}", frame, fences=[])
        # Rover 4.6: one id, under its older name, and no second parameter to ask for.
        rover.params["SYSID_MYGCS"] = rover.params.pop("MAV_GCS_SYSID")
        rover.sets.clear()
        t0 = time.time()
        Vehicle(f"udpin:127.0.0.1:{port}", frame, fences=[]).close()
        assert rover.sets == [] and "MAV_GCS_SYSID_HI" not in rover.params
        # Nor is it asked for: finding the older name takes 2 s, and two requests nobody answers would take 4 more.
        assert time.time() - t0 < 4.5
    finally:
        rover.running = False
        rover.join(5)


def test_mavlink_kill_relay_refuses_a_range_of_ground_stations():
    """With the vehicle's set-up left alone (`--no-vehicle-setup`) and a kill relay: MAV_GCS_SYSID is the bridge's, but
    MAV_GCS_SYSID_HI takes in the operator's laptop as well. The bridge will not start, writes nothing and switches
    nothing on. It used to start, and a laptop left connected then kept the engine running after a crash."""
    pytest.importorskip("pymavlink")
    from dirtlathe.runtime.mavlink import Vehicle
    lat0, lon0 = 34.4459, -85.7197
    port = free_port()
    rover = FakeRover(port, lat0, lon0)
    rover.params.update(DLK_RELAY=-1.0, MAV_GCS_SYSID=254.0, MAV_GCS_SYSID_HI=255.0)
    rover.start()
    try:
        with pytest.raises(ValueError, match="MAV_GCS_SYSID_HI is 255: it takes every ground station from 254 to 255"):
            Vehicle(f"udpin:127.0.0.1:{port}", Frame(0.3048, 0.0, lat0, lon0), kill_relay=0)
        assert rover.relays.get(0) is not True and rover.sets == ["DLK_RELAY"]     # the watchdog's relay, as before
        assert rover.params["MAV_GCS_SYSID_HI"] == 255
    finally:
        rover.running = False
        rover.join(5)


def test_mavlink_kill_relay_needs_the_watchdog_to_watch_this_bridge():
    """With the vehicle's set-up left alone (`--no-vehicle-setup`) and a kill relay, the bridge reads which ground
    station the autopilot's failsafe and watchdog watch. Left at an operator's laptop (255), a crashed bridge would
    leave the engine running while the laptop is connected: the bridge will not start, writes nothing and switches
    nothing on. It used to start. Pointed at the bridge (254), it starts."""
    pytest.importorskip("pymavlink")
    from dirtlathe.runtime.mavlink import Vehicle
    lat0, lon0 = 34.4459, -85.7197
    port = free_port()
    rover = FakeRover(port, lat0, lon0)
    rover.params["DLK_RELAY"] = -1.0                                     # the script runs; MAV_GCS_SYSID is 255
    rover.start()
    try:
        with pytest.raises(ValueError, match="MAV_GCS_SYSID is 255, not 254"):
            Vehicle(f"udpin:127.0.0.1:{port}", Frame(0.3048, 0.0, lat0, lon0), kill_relay=0)
        assert rover.relays.get(0) is not True and "MAV_GCS_SYSID" not in rover.sets
    finally:
        rover.running = False
        rover.join(5)
    rover, v = _vehicle(watchdog=True, kill_relay=0)                     # as one set up before: 254
    try:
        assert v.kill_relay == 0
    finally:
        v.close()
        rover.running = False
        rover.join(5)


def test_mavlink_kill_relay_drops_when_the_bridge_stops(mqtt_broker):
    """Stopping the bridge stops the engine: the relay is on while the bridge runs, and off once it has stopped,
    whichever way it stops. It is not switched on until the bridge is running, so a slow broker connection does not
    leave it on with no heartbeat going to the autopilot.
    """
    pytest.importorskip("pymavlink")
    from test_bridges import SRC

    from dirtlathe.runtime.mavlink import run_mavlink
    model, _ = check(parse(SRC))
    lat0, lon0 = 34.4459, -85.7197
    port = free_port()
    rover = FakeRover(port, lat0, lon0)
    rover.params["DLK_RELAY"] = -1.0
    rover.params["MAV_GCS_SYSID"] = 254.0                                # set up before: it watches this bridge
    rover.start()
    bridge = threading.Thread(target=run_mavlink, args=(model, "dz1", mqtt_broker, f"udpin:127.0.0.1:{port}",
                                                       Frame(0.3048, 0.0, lat0, lon0), 6, False, 4.0),
                              kwargs={"setup": False, "kill_relay": 0}, daemon=True)
    try:
        bridge.start()
        assert until(lambda: rover.relays.get(0) is True, timeout=10)     # on once the bridge is running
        assert rover.params["DLK_RELAY"] == 0
        bridge.join(15)
        assert not bridge.is_alive() and rover.relays == {0: False}     # the bridge stopped: off
    finally:
        rover.running = False
        rover.join(5)
        bridge.join(5)


def test_an_older_watchdog_script_is_refused():
    """The bridge starts only with this version's copy of the script, watching its relay: one that does not say what it
    is, another version, and one that falls silent once the machine is at work are each no watchdog."""
    pytest.importorskip("pymavlink")
    from dirtlathe.runtime.mavlink import WATCHDOG_VERSION, Vehicle
    lat0, lon0 = 34.4459, -85.7197
    port = free_port()
    rover = FakeRover(port, lat0, lon0)
    rover.origin, rover.params["DLK_RELAY"] = True, -1.0
    assert rover.dog == WATCHDOG_VERSION                                  # raise the stand-in's with the script's
    rover.start()
    try:
        for dog, says in ((None, "older copy"), (WATCHDOG_VERSION - 1, f"version {WATCHDOG_VERSION - 1}")):
            rover.dog = dog
            with pytest.raises(ValueError, match=says):
                Vehicle(f"udpin:127.0.0.1:{port}", Frame(0.3048, 0.0, lat0, lon0), kill_relay=0, fences=[])
            assert not rover.relays.get(0)                                # the engine was never let run
        rover.dog = WATCHDOG_VERSION
        v = Vehicle(f"udpin:127.0.0.1:{port}", Frame(0.3048, 0.0, lat0, lon0), kill_relay=0, fences=[])
        try:
            def fault_within(seconds: float, want) -> bool:
                """Whether its fault becomes `want` within so long."""
                end = time.time() + seconds
                while time.time() < end:
                    v.poll()
                    if v.fault == want:
                        return True
                    time.sleep(0.02)
                return False
            assert fault_within(3.0, None)
            rover.dog = None                                              # the script has failed, or was stopped
            assert not fault_within(2.0, "killWatchdogLost")              # a few lost messages are not a fault
            assert fault_within(2.0, "killWatchdogLost")
            rover.dog = WATCHDOG_VERSION
            assert fault_within(1.0, None)
            rover.params["DLK_RELAY"] = 1.0                               # somebody pointed it at another relay
            assert fault_within(4.0, "killWatchdogLost")
        finally:
            v.close()
    finally:
        rover.running = False
        rover.join(5)


def test_the_relay_stays_off_while_the_watchdog_is_not_heard():
    """The script fails between the start check and the bridge's first look. The engine's relay used to go on all
    the same, with nothing on the autopilot to drop it if the bridge crashed. It goes on once the script is heard."""
    pytest.importorskip("pymavlink")
    rover, v = _vehicle(watchdog=True, kill_relay=0)
    try:
        version, rover.dog = rover.dog, None
        time.sleep(0.3)
        while v.m.recv_match(blocking=False) is not None:                # what it still said is read
            pass
        v.dog_at = -1.0e9                                                # and is long past
        assert not until(lambda: rover.relays.get(0) is True, poll=v.poll, timeout=1.0)
        assert v.fault == "killWatchdogLost" and (181, 0.0, 1.0) not in rover.commands
        rover.dog = version
        assert until(lambda: rover.relays.get(0) is True, poll=v.poll, timeout=3.0) and not v.watchdog_lost
    finally:
        _done(rover, v)


def _named(v, value: float, boot_ms: int, system: int | None = None, component: int = 1):
    """What the watchdog script says, as a message from this vehicle's autopilot unless told otherwise."""
    import types
    return types.SimpleNamespace(name="DLK_WDOG", value=value, time_boot_ms=boot_ms,
                                 get_type=lambda: "NAMED_VALUE_FLOAT", get_srcComponent=lambda: component,
                                 get_srcSystem=lambda: system or v.m.target_system)


def test_what_the_watchdog_said_some_time_ago_is_no_sign_of_life():
    """Its messages count from when they were sent. Held up on the way and delivered together, or delivered twice, they
    used to count from when they came: the script could be dead for as long as they went on coming."""
    pytest.importorskip("pymavlink")
    from dirtlathe.runtime.mavlink import WATCHDOG_VERSION, Vehicle
    v = Vehicle.__new__(Vehicle)                                         # no link: only its reckoning is tried
    v.kill_relay, v.dog, v.dog_at, v.dog_boot, v.dog_lead = 0, None, -1.0e9, -1.0, None
    good = WATCHDOG_VERSION * 100
    for k in range(10):
        v._heard_watchdog(good, 50.0 + k / 2, 1000.0 + k / 2)
    assert v.dog_at == pytest.approx(1004.5, abs=0.02)
    for k in range(10, 13):                                              # 6 s late, all at once
        v._heard_watchdog(good, 50.0 + k / 2, 1012.0)
    assert v.dog_at == pytest.approx(1006.0, abs=0.02)
    v._heard_watchdog(good, 56.0, 1013.0)                                # the last one again
    v._heard_watchdog(good, 55.0, 1013.5)                                # and an older one
    assert v.dog_at == pytest.approx(1006.0, abs=0.02)
    v._heard_watchdog(good, 64.0, 1014.0)                                # it does run
    assert v.dog_at == pytest.approx(1014.0, abs=0.02)


def test_a_watchdog_that_says_something_else_is_lost_at_once():
    """That it watches nothing, or another relay, or is another copy: the bridge went by what it had said before for
    up to 3 s more. And what another component or another vehicle says is not the script's word."""
    pytest.importorskip("pymavlink")
    rover, v = _vehicle(watchdog=True, kill_relay=0)
    try:
        good = rover.dog * 100
        v.poll()
        ms = round(v.dog_boot * 1000)
        assert not v.watchdog_lost
        for k, value in enumerate((0.0, good - 100, good + 1), start=1):
            v._take(_named(v, value, ms + 200_000 * k))
            assert v.fault == "killWatchdogLost", value
            v._take(_named(v, good, ms + 200_000 * k + 1, component=154))
            v._take(_named(v, good, ms + 200_000 * k + 1, system=7))
            assert v.fault == "killWatchdogLost"
            v.dog_lead = None
            v._take(_named(v, good, ms + 200_000 * k + 100_000))
            assert not v.watchdog_lost
    finally:
        _done(rover, v)


def test_old_messages_and_other_vehicles_do_not_pass_the_start_check():
    """The start check read what had been lying in the buffer: one old message from a script that had since failed was
    enough. And another vehicle's answer to a parameter was taken for this one's."""
    pytest.importorskip("pymavlink")
    import types
    rover, v = _vehicle(watchdog=True, kill_relay=0)
    real, ask = v.m.recv_match, v.param
    try:
        ms, good = round(v.dog_boot * 1000), rover.dog * 100
        old = [[_named(v, good, ms + 500 * k) for k in range(1, 5)]]     # what comes at the first wait, and no more

        def recv(*a, blocking=False, **k):
            """Nothing in the buffer at first; then four old messages at once; then nothing."""
            if blocking and old and old[0]:
                return old[0].pop(0)
            time.sleep(0.02 if blocking else 0.0)
            return None
        v.m.recv_match, v.param = recv, lambda names, value=None, timeout=2.0: (names[0], 0.0)
        with pytest.raises(ValueError, match="engine kill watchdog"):
            v.watchdog(0)
        v.param = ask
        other = types.SimpleNamespace(param_id="MAV_GCS_SYSID", param_value=254.0, get_srcSystem=lambda: 7,
                                      get_srcComponent=lambda: 1)
        v.m.recv_match = lambda *a, **k: other
        with pytest.raises(ValueError, match="does not answer"):
            v.param(("MAV_GCS_SYSID",), timeout=0.2)
    finally:
        v.m.recv_match, v.param = real, ask
        _done(rover, v)


def test_kill_watchdog_script_on_the_autopilot():
    """The autopilot's watchdog script, run by a real Lua 5.4 against stand-ins for ArduPilot's bindings: it switches
    the watched relay off once the bridge has been silent for FS_GCS_TIMEOUT, never switches it on, survives the
    clock wrapping, warns once about a relay that is not set up, and on an error of its own lets go of the relay.
    The cases are in tests/lua/kill_watchdog_harness.lua.
    """
    import shutil
    import subprocess

    from dirtlathe.runtime.mavlink import WATCHDOG_VERSION, watchdog_script
    lua = shutil.which("lua5.4") or shutil.which("lua")
    harness = os.path.join(os.path.dirname(__file__), "lua", "kill_watchdog_harness.lua")
    if lua is None:                                    # no Lua program here: the same interpreter as a Python package
        lua54 = pytest.importorskip("lupa.lua54", reason="needs Lua 5.4 (or: pip install lupa)")
        vm = lua54.LuaRuntime()
        vm.globals().arg = vm.table(watchdog_script(), WATCHDOG_VERSION)
        with open(harness, encoding="utf-8") as f:
            vm.execute(f.read())                       # an assert that fails raises here
        return
    run = subprocess.run([lua, harness, watchdog_script(), str(WATCHDOG_VERSION)], capture_output=True, text=True,
                         timeout=30)
    assert run.returncode == 0, run.stderr
    assert run.stdout.strip() == "all ok"


def test_mavlink_fix_goes_stale_and_streams_come_back():
    """A fix type that stops being reported is no fix ("no-report"), however good it was. When the vehicle's
    heartbeat comes back after a gap (it restarted), its message rates are asked for again.
    """
    pytest.importorskip("pymavlink")
    rover, v = _vehicle()
    try:
        assert until(lambda: v.fix_ok, poll=v.poll) and v.fix_name == "rtk-fixed"
        rover.gps_on = False                                             # the GPS stops talking
        assert until(lambda: not v.fix_ok, timeout=4, poll=v.poll)
        assert v.fix_name == "no-report"
        rover.gps_on = True
        assert until(lambda: v.fix_ok, poll=v.poll)
        asked = sum(1 for c in rover.commands if c[0] == 511)
        rover.beating = False                                            # the autopilot restarts
        assert until(lambda: v.fault == "vehicleLinkLost", timeout=5, poll=v.poll)
        rover.beating = True
        assert until(lambda: v.fault is None, poll=v.poll)
        assert until(lambda: sum(1 for c in rover.commands if c[0] == 511) > asked, poll=v.poll)
    finally:
        _done(rover, v)


def test_mavlink_keeps_its_hands_off_a_person_driving():
    """Armed in MANUAL, a person is driving: the vehicle reports it as a fault and the bridge sends no mode or arming
    command, whatever it is told. Disarmed in MANUAL (as ArduPilot starts up) it is not pestered with holds, and to
    run a mission it is put in HOLD before it is armed, so that it never reads as someone driving it.
    """
    pytest.importorskip("pymavlink")
    rover, v = _vehicle()
    try:
        rover.mode = 0                                                   # MANUAL, disarmed: as it starts up
        assert until(lambda: v.mode == 0, poll=v.poll)
        n = len(rover.modes)
        v.pause(True)
        until(lambda: False, timeout=1.5, poll=lambda: (v.poll(), v.pause(True)))
        assert rover.modes[n:] == [] and v.fault is None
        rover.armed = True                                               # someone arms it on the transmitter
        assert until(lambda: v.fault == "vehicleManualMode", poll=v.poll)
        n_modes, n_cmds = len(rover.modes), len(rover.commands)
        v.n_wp = 3                                                       # as if a mission of ours were on board
        until(lambda: False, timeout=1.5, poll=lambda: (v.poll(), v.pause(False)))
        until(lambda: False, timeout=0.5, poll=lambda: (v.poll(), v.pause(True)))
        assert rover.modes[n_modes:] == [] and rover.commands[n_cmds:] == [] and rover.mode == 0
        rover.armed = False                                              # handed back, disarmed in MANUAL
        assert until(lambda: not v.armed, poll=v.poll)
        v.paused = True
        assert until(lambda: rover.armed and rover.mode == 10, timeout=5, poll=lambda: (v.poll(), v.pause(False)))
        assert rover.modes[n_modes] == 4                                 # HOLD first, then armed, then AUTO
    finally:
        _done(rover, v)


def test_mavlink_no_vehicle_closes_the_link():
    """If no vehicle answers, the bridge says so and leaves no socket open."""
    pytest.importorskip("pymavlink")
    from dirtlathe.runtime.mavlink import Vehicle
    with pytest.raises(ValueError, match="no MAVLink heartbeat"):
        Vehicle(f"udpin:127.0.0.1:{free_port()}", Frame(1.0), timeout=0.5)
    # the leak check (conftest) fails this test if the UDP socket was left open


# -- OPERA without ROS ------------------------------------------------------------------------------------------
# A small excavator arm as a URDF: swing, boom (5 m), arm (2.8 m), bucket (1.2 m).
ARM = """<robot name="arm">
 <link name="base_link"/><link name="body"/><link name="boom"/><link name="arm"/><link name="bucket"/>
 <link name="tip"/>
 <joint name="swing_joint" type="continuous"><parent link="base_link"/><child link="body"/>
  <origin xyz="0 0 1" rpy="0 0 0"/><axis xyz="0 0 1"/></joint>
 <joint name="boom_joint" type="revolute"><parent link="body"/><child link="boom"/>
  <origin xyz="0.5 0 0.5" rpy="0 0.6 0"/><axis xyz="0 1 0"/><limit lower="-1.2" upper="0.8" velocity="1"/></joint>
 <joint name="arm_joint" type="revolute"><parent link="boom"/><child link="arm"/>
  <origin xyz="5 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/><limit lower="0.3" upper="2.6" velocity="1"/></joint>
 <joint name="bucket_joint" type="revolute"><parent link="arm"/><child link="bucket"/>
  <origin xyz="2.8 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/><limit lower="-1.0" upper="2.0" velocity="1"/></joint>
 <joint name="tip_joint" type="fixed"><parent link="bucket"/><child link="tip"/>
  <origin xyz="1.2 0 0" rpy="0 0 0"/></joint>
</robot>"""


def test_urdf_kinematics_and_ik():
    """The arm's geometry is read from a URDF; the solver puts the bucket tip on reachable targets within the joint
    limits and returns None for one out of reach.
    """
    from dirtlathe.runtime.opera import Chain, ExcavatorIK
    c = Chain(ARM, tip="tip")
    assert c.moving == ["swing_joint", "boom_joint", "arm_joint", "bucket_joint"]
    np.testing.assert_allclose(c.tip({"boom_joint": -0.6}), [0.5 + 9.0, 0, 1.5], atol=1e-9)   # arm level
    ik = ExcavatorIK(c, pivot="bucket_joint")
    seed = {"swing_joint": 0.0, "boom_joint": 0.0, "arm_joint": 1.2, "bucket_joint": 0.5}
    for target in ([6.0, 1.0, -0.5], [4.5, -2.0, 0.0], [7.5, 0.0, -1.5]):
        q = ik.solve_any(np.array(target), seed, -1.2)
        assert q is not None and np.linalg.norm(c.tip(q) - target) < 1e-4
        for n in ("boom_joint", "arm_joint", "bucket_joint"):
            lo, hi = c.limits(n)
            assert lo - 1e-9 <= q[n] <= hi + 1e-9
    assert ik.solve_any(np.array([30.0, 0, 0]), seed, -1.2) is None                       # out of reach
    with pytest.raises(ValueError, match="no chain"):
        Chain(ARM, tip="nowhere")


def test_map_frame_round_trip():
    """Site to map and back gives the same point, and distances scale by the unit (feet to metres)."""
    from dirtlathe.runtime.opera import MapFrame
    f = MapFrame(0.3048, (100.0, -50.0, 12.0), 30.0)
    p = f.to_map(10.0, 20.0, 5.0)
    np.testing.assert_allclose(f.to_site(p), [10.0, 20.0, 5.0], atol=1e-12)
    np.testing.assert_allclose(np.hypot(*(p[:2] - [100, -50])), math.hypot(10, 20) * 0.3048)


def bare(cls, **attrs):
    """An adapter object without its ROS connections, for its planning logic."""
    o = cls.__new__(cls)
    o.__dict__.update(attrs)
    return o


def test_carrier_splits_work_lines_travel_and_dump():
    """A carrier's order becomes travel, a work line inside the window, a haul that ends with a dump, and the return.
    Back-and-forth roller passes are all work lines.
    """
    from dirtlathe.runtime.opera import Carrier, MapFrame
    f = MapFrame(1.0)
    c = bare(Carrier, frame=f, dumper=object(), goal=None, lock=threading.Lock(), state="idle")
    win = [[60, 25], [100, 25], [100, 35], [60, 35]]
    order = {"window": win, "deposit": {"window": [[60, 60], [70, 60], [70, 70], [60, 70]]}}
    c.start([(0, 0), (60, 30), (100, 30), (65, 65), (100, 30)], order, 0.8)
    modes = [(s["mode"], len(s["poses"]), s["dump"]) for s in c.steps]
    assert modes == [("nav", 1, False), ("line", 1, False), ("nav", 1, True), ("nav", 1, False)]
    np.testing.assert_allclose(c.steps[1]["start"], [60, 30, 0])                    # the line's own start
    assert c.total == 5 and c.state == "paused" and c.max_speed == 0.8
    assert c.fraction() == 0.0
    c.k, c.left = 2, []                              # two steps done and the third's pose reached
    assert c.fraction() == pytest.approx(3 / 5)
    c.state = "done"
    assert c.fraction() == 1.0 and c.done()
    c2 = bare(Carrier, frame=f, dumper=None, goal=None, lock=threading.Lock(), state="idle")
    c2.start([(70, 30), (90, 30), (70, 30), (90, 30)], {"window": win}, None)       # compaction passes
    assert [s["mode"] for s in c2.steps] == ["line", "line", "line"]


def test_excavator_plan_follows_the_target_and_never_goes_below_design(tmp_path):
    """The planned bucket-tip points lie on the target surface (checked by forward kinematics, to a millimetre), the
    target is never below design, and a relative target without a survey is refused.
    """
    from dirtlathe.grid import SiteGrid
    from dirtlathe.runtime.opera import Chain, Excavator, ExcavatorIK, MapFrame
    m = load(EXAMPLE)
    g = SiteGrid(m, EXAMPLES)
    design = g.surface(m.site["design"], allow_gaps=True)
    j, i = np.argwhere(np.isfinite(design))[len(np.argwhere(np.isfinite(design))) // 2]
    x0, y0 = float(g.xs[i]), float(g.ys[j])
    u = 0.3048 if m.site.get("units", "ft") in ("ft", "usft") else 1.0
    f = MapFrame(u)
    odom = types.SimpleNamespace(pose=(x0, y0, 0.0), z=float(design[j, i]))
    ex = bare(Excavator, frame=f, g=g, design=design, ground=design + 1.0, odom=odom, step=0.1 / u, lift=0.6,
              scale=0.5, vmax={}, q={}, ik=ExcavatorIK(Chain(ARM, tip="tip")), urdf=ARM)
    win = [[x0 + 16, y0 - 3], [x0 + 22, y0 - 3], [x0 + 22, y0 + 3], [x0 + 16, y0 + 3]]
    surf, mk = ex.target_surface({"window": win, "target": {"offset": -0.5}})
    assert mk.sum() > 10
    assert (surf[mk] >= design[mk] - 1e-12).all()                         # 1 ft above design - 0.5 m: clipped
    pts, times, targets = ex.plan({"window": win, "target": {"surface": "design"}})
    assert len(pts) == len(times) == len(targets) and np.all(np.diff(times) > 0)
    on = [(q, t) for q, t in zip(pts, targets, strict=True) if t is not None]
    assert len(on) > 20
    for q, (sx, sy, h) in on:
        tip = ex.ik.c.tip(q)
        np.testing.assert_allclose([x0 + tip[0] / u, y0 + tip[1] / u, odom.z + tip[2] / u], [sx, sy, h], atol=1e-3)
    with pytest.raises(ValueError, match="noTerrain"):
        bare(Excavator, frame=f, g=g, design=design, ground=None).target_surface(
            {"window": win, "target": {"pattern": "x", "shape": [1, 1]}})


# -- monitor and resume ----------------------------------------------------------------------------------------
def test_monitor_serves_and_shuts_down_with_a_live_connection(mqtt_broker):
    """The dashboard serves metrics and a live stream, and still shuts down cleanly while a browser is connected."""
    from dirtlathe import monitor
    m = load(EXAMPLE)
    port = free_port()
    t = threading.Thread(target=monitor.serve, args=(m, EXAMPLES, mqtt_broker, port, None, "127.0.0.1"))
    t.start()
    pub = Bus(mqtt_broker, "monitor-test").start([])
    try:
        for _ in range(50):
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}/metrics", timeout=2) as r:
                    assert "dirtlathe_messages_total" in r.read().decode()
                break
            except OSError:
                time.sleep(0.1)
        live = urllib.request.urlopen(f"http://127.0.0.1:{port}/events", timeout=5)
        first = live.readline()
        assert first.startswith(b"data: ") and json.loads(first[6:])
        pub.pub("sim/pad_north/end", {}, qos=1)
        t.join(10)
        assert not t.is_alive()
        rest = live.read()                                                      # the stream ends: not a hang
        assert rest is not None
        live.close()
    finally:
        pub.stop()


def test_resume_command(mqtt_broker, capsys):
    """`dirtlathe resume` sends the site-wide resume, or one machine's, with the reason given; an unknown machine is an
    error.
    """
    m = load(EXAMPLE)
    site, name = m.site["name"], next(iter(m.machines))
    sub = Bus(mqtt_broker, "resume-test").start([f"dirtlathe/v0/{site}/#"])
    try:
        main(["resume", EXAMPLE, "--broker", mqtt_broker, "--json"])
        main(["resume", EXAMPLE, "--broker", mqtt_broker, "--machine", name, "--reason", "checked", "--json"])
        got = sub.drain(1.0)
        assert (f"dirtlathe/v0/{site}/safety", "resume") in [(t, x.get("command")) for t, x in got]
        act = [x for t, x in got if t.endswith("/instantAction")]
        assert act and act[0]["action"] == "resume" and act[0]["reason"] == "checked"
        first, _ = json.JSONDecoder().raw_decode(capsys.readouterr().out)
        assert first["resumed"] == "site"
        with pytest.raises(SystemExit):
            main(["resume", EXAMPLE, "--broker", mqtt_broker, "--machine", "nobody"])
    finally:
        sub.stop()


def test_sigterm_still_holds_the_vehicle(mqtt_broker, tmp_path):
    """A service manager stops a bridge with SIGTERM: it must still hold the vehicle and say it is offline."""
    pytest.importorskip("pymavlink")
    import signal
    import subprocess
    import sys

    from test_bridges import SRC, Controller
    (tmp_path / "s.dirt").write_text(SRC)
    lat0, lon0 = 34.4459, -85.7197
    port = free_port()
    rover = FakeRover(port, lat0, lon0)
    rover.origin = True
    rover.start()
    ctl = Controller(mqtt_broker, "yard", "dz1")
    conn = Bus(mqtt_broker, "conn-watch").start(["dirtlathe/v0/yard/dz1/connection"])
    proc = subprocess.Popen([sys.executable, "-m", "dirtlathe.cli", "mavlink", str(tmp_path / "s.dirt"),
                             "--machine", "dz1", "--vehicle", f"udpin:127.0.0.1:{port}", "--broker", mqtt_broker,
                             "--min-fix", "3", "--origin", f"{lat0},{lon0}"], stderr=subprocess.PIPE, text=True)
    try:
        ctl.ready(timeout=20)
        rover.items = []
        ctl.send("order", wire.order("yard", "dz1", 1, "t1", 0, "cut", "cut",
                                     [[20, -5], [190, -5], [190, 5], [20, 5]], {}, {}))
        deadline = time.time() + 10
        while rover.mode != 10 and time.time() < deadline:      # driving in AUTO
            time.sleep(0.05)
        assert rover.mode == 10
        rover.items = []                                          # stop reaching waypoints: it is mid-pass
        proc.send_signal(signal.SIGTERM)
        _, err = proc.communicate(timeout=10)
        assert proc.returncode == 128 + signal.SIGTERM, err
        assert "Traceback" not in err
        time.sleep(0.3)
        assert rover.mode == 4                                    # HOLD: not left driving
        states = [m.get("connectionState") for _, m in conn.drain(1.0)]
        assert "offline" in states
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        conn.stop()
        ctl.close()
        rover.running = False
        rover.join(5)


def test_bridge_state_position_and_ok_come_from_one_reading():
    """With ROS the position arrives on another thread. The state must never say "ok" while still carrying
    the placeholder position from before the first reading."""
    from types import SimpleNamespace

    from dirtlathe.runtime.bridge import bridge_state
    from dirtlathe.runtime.bus import Clock
    ms = machine()
    ms.last_hb = time.time()
    vehicle = SimpleNamespace(pose=None, fault=None, order_error=None, blocked=None, fix_ok=True, fix_name="rtk-fixed")
    none = bridge_state(ms, vehicle, Clock(), 0.0)
    assert none["safetyState"] == "stopped" and wire.error("vehicleNoPose") in none["errors"]
    vehicle.pose = (12.5, 7.25, 1.0)                 # arrives after the loop's last look at it
    st = bridge_state(ms, vehicle, Clock(), 0.0)
    assert st["safetyState"] == "ok" and st["pose"] == {"x": 12.5, "y": 7.25, "heading": 1.0}


def test_mavlink_kill_relay_must_come_up_off():
    """It is the autopilot starting again (a brown-out, a crash) that cuts the engine then, by its relay coming up off.
    Set to come up on, or inverted, the engine would run with nothing watching. `preflight` said so; the bridge
    started. It does not, and switches nothing on."""
    pytest.importorskip("pymavlink")
    from dirtlathe.runtime.mavlink import Vehicle
    lat0, lon0 = 34.4459, -85.7197
    for name, value in (("RELAY1_DEFAULT", 1.0), ("RELAY1_INVERTED", 1.0)):
        port = free_port()
        rover = FakeRover(port, lat0, lon0)
        rover.params.update(DLK_RELAY=-1.0, MAV_GCS_SYSID=254.0, **{name: value})
        rover.start()
        try:
            with pytest.raises(ValueError, match=f"{name} is 1, not 0"):
                Vehicle(f"udpin:127.0.0.1:{port}", Frame(0.3048, 0.0, lat0, lon0), kill_relay=0)
            assert rover.relays.get(0) is not True
        finally:
            rover.running = False
            rover.join(5)


def test_mavlink_bridge_falls_silent_as_it_lets_the_relay_go():
    """On the way out the bridge switches the relay off and waits for the answer. Its heartbeat went on meanwhile, so
    with the command lost on the way the autopilot's watchdog had no silence to act on, for up to two seconds. No
    heartbeat is sent from the moment it lets go, and the command is repeated five times a second."""
    pytest.importorskip("pymavlink")
    rover, v = _vehicle(watchdog=True, kill_relay=0)
    try:
        v.poll()
        assert until(lambda: rover.relays == {0: True}, poll=v.poll)
        rover.drop_relay_off = 2                                         # two are lost on the way
        rover.gcs_beats.clear()
        t0 = time.time()
    finally:
        v.close()
    took = time.time() - t0
    rover.running = False
    rover.join(5)
    assert rover.relays == {0: False} and took < 1.5, took               # the third, 0.4 s on, arrives
    assert [t for sysid, t in rover.gcs_beats if sysid == 254 and t > t0 + 0.05] == []
