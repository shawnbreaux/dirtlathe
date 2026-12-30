"""`dirtlathe stoptime`: the arithmetic on positions made up here, and the whole command against the stand-in vehicle.

On the real firmware, against the simulator's own truth: `test_the_stop_timer_agrees_with_the_simulator` in
`test_sitl_faults.py`."""
import json
import math
import random
import sys
import threading
import time
from collections import deque

import pytest

from dirtlathe.cli import main
from dirtlathe.runtime import stoptime
from dirtlathe.runtime.stoptime import Listener, measure, receiver_rest, show, speeds, standing

GOOD = [(-9.0, "fix", 6), (-9.0, "ekf", True), (-9.0, "mode", 10), (-9.0, "armed", True), (-9.0, "relay", True)]


def drive(speed=1.0, react=0.5, brake=1.0, until=5.0, creep=0.0, noise=0.0):
    """Positions ten times a second: at `speed` until `react` seconds after the stop (t = 0), then slowing evenly to
    `creep` over `brake` seconds. `noise` metres are added to every other position."""
    track, x, t = [], 0.0, -3.0
    while t <= until + 1e-9:
        track.append((round(t, 3), x + (noise if len(track) % 2 else 0.0), 0.0))
        v = speed if t < react else max(speed * (1 - (t - react) / brake), creep)
        x, t = x + v * 0.1, t + 0.1
    return track


def late(track, lag=0.1, every=2):
    """The same way as the receiver reports it: half as often, and `lag` seconds after the machine was there."""
    return [(t + lag, x, y) for t, x, y in track[::every]]


def timed(track, changes, t0, t1, fixes=None):
    """`measure`, with the receiver's own positions made from the track unless given."""
    return measure(track, changes, t0, t1, fixes=late(track) if fixes is None else fixes)


def test_a_stop_is_timed_and_measured():
    """Half a second to react and a second to slow from 1 m/s: at rest 1.5 s after, a little over a metre on. The time
    given may be a few tenths too long, never too short."""
    changes = [*GOOD, (0.4, "mode", 4), (0.6, "armed", False), (0.7, "relay", False)]
    r = timed(drive(), changes, 0.0, 5.0)
    assert (r["hold_s"], r["disarm_s"], r["relay_off_s"]) == (0.4, 0.6, 0.7)
    assert r["speed_m_s"] == pytest.approx(1.0, abs=0.01) and r["lowest_fix"] == 6
    assert 1.5 <= r["rest_s"] <= 1.9 and r["distance_m"] == pytest.approx(1.05, abs=0.1) and r["ok"] is True
    assert timed(drive(brake=2.5), changes, 0.0, 5.0)["ok"] is False                      # stopped, but too late


def test_a_stop_that_dies_away_is_not_called_over_too_soon():
    """The last centimetres of a stop go slowly, and a position is a centimetre out for a while at a time. Held against
    when it really was within 3 cm of its end, over many such stops, the time given may be a tenth of a second short
    once in fifty times at most."""
    rng, off = random.Random(4), []
    for _ in range(300):
        v0, react, tau, wander = rng.uniform(1.0, 1.8), rng.uniform(0.4, 0.9), rng.uniform(0.25, 0.45), 0.0
        track, phase = [], rng.uniform(0.0, 0.1)
        for k in range(-30, 35):
            t = phase + k / 10
            wander = 0.9 * wander + rng.gauss(0.0, 0.0044)                     # 1 cm, slowly changing
            gone = v0 * min(t, react) + v0 * tau * (1 - math.exp(-max(t - react, 0.0) / tau))
            track.append((t, gone + wander, 0.0))
        r = timed(track, GOOD, 0.0, track[-1][0])
        off.append(r["rest_s"] - (react + tau * math.log(v0 * tau / 0.03)))
    off.sort()
    assert sum(d < -0.1 for d in off) <= 6 and off[150] < 0.3, (off[:10], off[150])


def rolling_out(lead_s, lag=0.1, phase=0.0, v0=1.3, react=0.8, tau=0.25):
    """A stop from `v0` that dies away: the autopilot's position, `lead_s` ahead of the machine, the receiver's, late by
    `lag`, and when the machine really was within 3 cm of its end."""
    def way(t):
        """How far it has gone."""
        return v0 * min(t, react) + (v0 * tau * (1 - math.exp(-(t - react) / tau)) if t > react else 0.0)
    ts = [phase + k / 10 for k in range(-30, 45)]
    return ([(t, way(t + lead_s), 0.0) for t in ts], [(t + lag, way(t), 0.0) for t in ts[::2]],
            react + tau * math.log(v0 * tau / 0.03))


def test_an_autopilot_that_runs_ahead_does_not_shorten_the_time(monkeypatch):
    """The autopilot's position is 0.2 s ahead of the machine: it is at the end while the machine still rolls. By it
    alone the time is too short; the receiver's own reports make that good."""
    stops = [rolling_out(0.2, phase=k / 50) for k in range(5)]
    for track, fixes, true in stops:
        r = timed(track, GOOD, 0.0, track[-1][0], fixes)
        assert true <= r["rest_s"] <= true + 0.3 and r["ok"] is True, (r, true)
    monkeypatch.setattr(stoptime, "receiver_rest", lambda *_: 0.0)
    assert min(timed(track, GOOD, 0.0, track[-1][0])["rest_s"] - true for track, _, true in stops) < -0.05


def test_without_the_receivers_own_positions_there_is_no_time():
    """None, a gap in them, or a receiver that still moves at the end: no time is given rather than one that may be
    short."""
    track, fixes, _ = rolling_out(0.0)
    end = track[-1][0]
    moving = [(t, 0.3 * t, 0.0) for t, _, _ in fixes]
    for bad in ([], [p for p in fixes if not 0.5 < p[0] < 2.0], [p for p in fixes if p[0] < 2.0], moving):
        assert receiver_rest(bad, 0.0, end) is None
        r = timed(track, GOOD, 0.0, end, bad)
        assert r["ok"] is None and r["rest_s"] is None and "by hand" in r["why"]


def test_a_position_that_wanders_long_after_the_stop_does_not_lengthen_it():
    """A receiver that drifts by 4 cm for a moment a few seconds later is not a machine that stopped later."""
    _, fixes, true = rolling_out(0.0)
    fixes = [(t, x + (0.04 if 3.95 < t < 4.15 else 0.0), y) for t, x, y in fixes]
    assert true <= receiver_rest(fixes, 0.0, 4.5) <= true + 0.3


def test_a_fix_counts_from_when_the_autopilot_got_it(monkeypatch):
    """The autopilot says by its own clock when a fix came. It is put on this computer's clock by the newest position
    reports; one sent twice counts once; and a time that makes no sense is not used."""
    from types import SimpleNamespace as Msg
    now = [1000.0]
    monkeypatch.setattr(stoptime.time, "monotonic", lambda: now[0])
    v = Listener.__new__(Listener)
    v.system, v.component, v.origin, v.fix_stamp = 1, 1, None, 0
    v.now, v.newest = {}, {}
    v.track, v.fixes, v.changes, v.leads = deque(), deque(), deque(), deque(maxlen=50)

    def hear(kind, at, lat=344459000, lon=-857197000, part=1, **more):
        """One message, read at `at`."""
        now[0] = at
        v.take(Msg(get_srcSystem=lambda: 1, get_srcComponent=lambda: part, get_type=lambda: kind, lat=lat, lon=lon,
                   **more))
    hear("GPS_RAW_INT", 999.9, lat=0, lon=0, fix_type=3, time_usec=49_800_000)      # a fix without a place: not one
    assert v.origin is None and not v.fixes
    hear("GLOBAL_POSITION_INT", 999.95, part=191, time_boot_ms=1)      # another part
    assert v.origin is None and not v.track and not v.newest.get("GLOBAL_POSITION_INT")
    hear("GPS_RAW_INT", 1000.0, fix_type=6, time_usec=49_900_000)          # no position report yet: when it was read
    hear("GLOBAL_POSITION_INT", 1000.01, time_boot_ms=50_000)              # its clock is 950.01 s behind this one
    hear("GLOBAL_POSITION_INT", 1000.25, time_boot_ms=50_100)              # read late: does not count
    hear("GPS_RAW_INT", 1000.30, fix_type=6, time_usec=50_200_000)
    hear("GPS_RAW_INT", 1000.40, fix_type=6, time_usec=50_200_000)         # the same one again
    hear("GPS_RAW_INT", 1000.50, fix_type=1, time_usec=50_400_000)         # no fix
    hear("GPS_RAW_INT", 1000.60, fix_type=6, time_usec=1_798_000_000_000_000)     # the time of day
    hear("GPS_RAW_INT", 1000.70, fix_type=6, time_usec=3_000)
    hear("GPS_RAW_INT", 1000.80, fix_type=6, time_usec=0)                  # says no time: each one counts
    hear("GPS_RAW_INT", 1000.90, fix_type=6, time_usec=0)
    assert [t for t, _, _ in v.fixes] == pytest.approx([1000.0, 1000.21, 1000.6, 1000.7, 1000.8, 1000.9])


def test_a_machine_that_creeps_on_has_not_stopped():
    """0.13 m/s for ever is not standing still, however slow it looks."""
    r = timed(drive(creep=0.13, until=15.0), GOOD, 0.0, 15.0)
    assert r["ok"] is False and "STILL MOVING" in r["why"] and r["rest_s"] is None


@pytest.mark.parametrize("change", [(1.0, "fix", 1), (1.0, "ekf", False)])
def test_no_position_no_measurement(change):
    """With the fix or the autopilot's trust in it gone during the stop, no time and no distance are given: a guess
    would read like a measurement."""
    r = timed(drive(), [*GOOD, change], 0.0, 5.0)
    assert r["ok"] is None and r["rest_s"] is None and r["distance_m"] is None and "by hand" in r["why"]


def test_a_link_that_falls_silent_is_no_measurement():
    """The last position heard is not where the machine stopped: neither while it moved, nor after it slowed down."""
    for heard in (0.6, 2.0):
        r = timed([p for p in drive() if p[0] <= heard], GOOD, 0.0, 15.0)
        assert r["ok"] is None and r["rest_s"] is None, heard
    assert timed(drive(), [c for c in GOOD if c[1] != "fix"], 0.0, 5.0)["ok"] is None    # a fix never reported
    assert timed([], GOOD, 0.0, 5.0)["ok"] is None


def test_a_machine_that_stood_already_proves_nothing():
    """On stands the machine does not move: the times count, the stop is not called good."""
    still = [(t / 10, 0.0, 0.0) for t in range(-30, 50)]
    r = timed(still, [*GOOD, (0.3, "mode", 4)], 0.0, 4.9)
    assert r["ok"] is None and r["hold_s"] == 0.3 and "standing" in r["why"]


def test_standing_and_the_guard_agree():
    """A position that wanders as an RTK one does is taken for standing; one that wanders steadily at 0.15 m/s is
    not, by this and by the bridge's own guard alike."""
    calm = [(t / 10, 0.01 * (t % 2), 0.0) for t in range(600)]
    assert standing(calm)["ok"] is True
    loose = [(t / 10, 0.4 * math.sin(t / 10 * 0.5), 0.0) for t in range(600)]              # up to 0.2 m/s
    r = standing(loose)
    assert r["ok"] is False and r["fast_run_s"] > 1.0 and r["spread_m"] == pytest.approx(0.8, abs=0.01)
    with pytest.raises(ValueError, match="too few positions"):
        standing(calm[:3])


def test_a_gap_in_the_positions_gives_no_speed_across_it():
    """Two places five seconds apart are not a speed."""
    track = [(t / 10, 0.0, 0.0) for t in range(10)] + [(5 + t / 10, 9.0, 0.0) for t in range(10)]
    assert max(s for _, s in speeds(track)) == 0.0


def test_the_table(tmp_path, capsys):
    """A record is printed as the checklist's table, with five times the longest distance; one bad stop fails it."""
    good = {"stop": "RC kill", **timed(drive(), GOOD, 0.0, 5.0)}
    f = tmp_path / "stops.jsonl"
    f.write_text(json.dumps(good) + "\n")
    with pytest.raises(SystemExit) as e:
        main(["stoptime", "--show", str(f)])
    assert e.value.code == 0
    out = capsys.readouterr().out
    assert "RC kill" in out and f"at least {5 * good['distance_m']:.1f} m" in out
    f.write_text(json.dumps(good) + "\n" + json.dumps({**good, "ok": False, "why": "over"}) + "\n")
    assert show(str(f), say=lambda s: None) is False


def test_the_same_numbers_as_the_bridge():
    """The mode, flags and fix names written down again in `stoptime.py` are the bridge's."""
    pytest.importorskip("paho.mqtt")
    from dirtlathe.runtime import mavlink
    for name in ("MODE_HOLD", "EKF_POSITION", "EKF_GUESSING", "EKF_GPS_GLITCH", "FIX_NAMES"):
        assert getattr(stoptime, name) == getattr(mavlink, name), name


def test_against_the_stand_in_vehicle(tmp_path):
    """The whole command. The vehicle drives; the stop is a command that makes it stand in HOLD. It is timed and
    recorded; the vehicle hears no heartbeat and no command that could move or stop it. A second time it sets off
    again by itself two seconds later, and is caught."""
    pytest.importorskip("pymavlink")
    pytest.importorskip("paho.mqtt")
    from conftest import free_port
    from test_safety import FakeRover
    port = free_port()
    url = f"udpin:127.0.0.1:{port}"
    rover = FakeRover(port, 34.4459, -85.7197)
    rover.origin, rover.speed, rover.stuck, rover.mode = True, 1.0, True, 10   # `stuck`: it drives, whatever its mode
    flag, rec = tmp_path / "stop", tmp_path / "stops.jsonl"
    do = f"{sys.executable} -c \"open({str(flag)!r}, 'w').close()\""

    def obey(again_after: float | None) -> None:
        """The part of the vehicle that obeys the stop: when the file appears, it stands."""
        while not flag.exists() and rover.running:
            time.sleep(0.01)
        rover.stuck, rover.mode = False, 4
        if again_after is not None:
            time.sleep(again_after)
            rover.stuck = True

    def stop(again_after: float | None, watch_s: float) -> dict:
        """One stop, timed."""
        hand = threading.Thread(target=obey, args=(again_after,), daemon=True)
        hand.start()
        try:
            return stoptime.run_stoptime(url, "test", do, record=str(rec), watch_s=watch_s)
        finally:
            flag.touch()
            hand.join(10)
    rover.start()
    try:
        r = stop(None, 1.0)
        assert r["ok"] is True and r["do_status"] == 0 and r["speed_m_s"] == pytest.approx(1.0, abs=0.25), r
        assert 0 < r["hold_s"] < 1.0 and r["rest_s"] < 1.5 and r["distance_m"] < 1.5, r
        assert json.loads(rec.read_text()) == r
        assert stoptime.run_stoptime(url, "", standing_s=5.0)["ok"] is True
        flag.unlink()
        rover.stuck, rover.mode = True, 10
        r = stop(4.0, 10.0)
        assert r["ok"] is False and "SET OFF AGAIN" in r["why"], r
        assert rover.gcs_beats == [] and {c[0] for c in rover.commands} == {511} and not rover.sets and not rover.modes
    finally:
        rover.running = False
        rover.join(5)


def test_stoptime_by_itself_speaks_mavlink_2():
    """`dirtlathe stoptime` loads this module and not the bridge's. pymavlink takes MAVLink 1 unless it is told
    otherwise before its first import, and the bridge's module did the telling: by itself the timer could not read the
    relay's report (message 376 is not in MAVLink 1) or hear a port set to MAVLink 2. The other tests here import the
    bridge first, so this one asks in a process of its own."""
    import os
    import subprocess
    code = ("from dirtlathe.runtime import stoptime\n"
            "from pymavlink import mavutil\n"
            "print(mavutil.mavlink.WIRE_PROTOCOL_VERSION, hasattr(mavutil.mavlink, 'MAVLINK_MSG_ID_RELAY_STATUS'))")
    env = {k: v for k, v in os.environ.items() if k != "MAVLINK20"}
    done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, env=env, timeout=60)
    assert done.stdout.split() == ["2.0", "True"], done.stderr


def test_a_connection_that_stays_mute_is_made_again(monkeypatch, capsys):
    """Taken, and then not a word: seen once from ArduPilot's simulator. The second connection is answered."""
    pytest.importorskip("pymavlink")
    import socket
    import threading

    from pymavlink.dialects.v20 import ardupilotmega

    from dirtlathe.runtime import stoptime
    monkeypatch.setattr(stoptime, "MUTE_S", 0.6)
    beat = ardupilotmega.MAVLink(None, srcSystem=1, srcComponent=1).heartbeat_encode(10, 3, 0, 0, 4)
    beat = beat.pack(ardupilotmega.MAVLink(None, srcSystem=1, srcComponent=1))
    with socket.create_server(("127.0.0.1", 0)) as server:
        def answer():
            """Nothing to the first, a heartbeat to the second."""
            first, _ = server.accept()
            second, _ = server.accept()
            second.sendall(beat)
            first.close()
            while second.recv(1000):
                pass
            second.close()
        t = threading.Thread(target=answer, daemon=True)
        t.start()
        stoptime.Listener(f"tcp:127.0.0.1:{server.getsockname()[1]}", timeout=8.0).close()
        t.join(5)
    assert not t.is_alive() and "connecting again" in capsys.readouterr().out
