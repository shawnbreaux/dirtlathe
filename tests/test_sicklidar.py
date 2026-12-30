"""`dirtlathe sicklidar`: a SICK TiM571's scans to the autopilot, and its bench test, against a stand-in scanner
(`tim571.py`). The same through ArduPilot Rover's own firmware, with the times and distances of the stops, is
`test_a_sick_lidar_on_the_machine` in `test_sitl_faults.py`. No real SICK has been tried."""
import contextlib
import math
import threading
import time

import pytest
from conftest import free_port
from test_safety import until
from tim571 import BEAMS, Tim571, telegram

from dirtlathe.cli import main
from dirtlathe.runtime import sicklidar
from dirtlathe.runtime.sicklidar import (
    NOTHING,
    UNSEEN,
    Autopilot,
    Sick,
    bench,
    nearest,
    read_scan,
    run_sicklidar,
    sectors,
    why_not,
)


def scan(mm=None, **kw):
    """A scan as the program reads it."""
    return read_scan(telegram(mm or [0] * BEAMS, **kw)[1:-1])


@pytest.fixture
def tim():
    """A scanner in a room, 5 m to every wall."""
    t = Tim571()
    t.back = 5000
    yield t
    t.end()


# -- reading ----------------------------------------------------------------------------------------------------------
def test_a_published_telegram_is_read():
    """The start of an LMS111's scan somebody published (forums.ni.com, LabVIEW, "scan string for tokens"), here with as
    many distances as were quoted: made by a real SICK, of another model, not by us."""
    text = ("sRA LMDscandata 1 1 8A3EFE 0 0 A11F A124 B33C1 B4289 0 0 7 0 0 9C4 168 0 2 DIST1 3F800000 00000000 "
            "FFF92230 9C4 13 3C8 3C4 3B8 3BC 3CA 3D0 3D5 3D4 3DC 3EE 3F0 3E7 3FB 3FF 3F6 404 40B 408 415")
    s = read_scan(text.encode())
    assert (s.start, s.step, s.hz, s.status, s.counter) == (-45.0, 0.25, 25.0, 0, 0xA124)
    assert s.mm[:3] == [968, 964, 952] and len(s.mm) == 19


def test_directions():
    """SICK counts counter-clockwise with 90 ahead, the autopilot clockwise from ahead: right stays right."""
    s = scan()
    assert [round(s.bearing(i)) for i in (0, 135, 405, 675, 810)] == [135, 90, 0, 270, 225]
    for beam, k in ((405, 0), (135, 18), (675, 54)):                       # ahead, right, left
        mm = [0] * BEAMS
        mm[beam] = 3009
        cm = sectors(scan(mm))
        assert cm[k] == 300 and sum(c < NOTHING for c in cm) == 1, (beam, cm)
        assert nearest(scan(mm))[0] == 3.009
    assert all(c == UNSEEN for c in sectors(s)[28:45]) and sectors(s)[0] == NOTHING   # blind behind, clear ahead


def test_what_a_beam_says():
    """Below 16 it is no distance; nearer than the shortest range is still near; farther than it can see is nothing."""
    mm = [0] * BEAMS
    mm[395:416] = [1] * 21
    assert sectors(scan(mm))[0] in (UNSEEN, NOTHING) and nearest(scan(mm)) is None
    assert sectors(scan([1] * BEAMS)) == [UNSEEN] * 72
    assert set(sectors(scan([16] * BEAMS))) == {5, UNSEEN}
    assert set(sectors(scan([60000] * BEAMS))) == {NOTHING, UNSEEN}
    assert scan([500] * BEAMS, scale="40000000").mm[0] == 1000 and scan([1] * BEAMS, scale="40000000").mm[0] == 1
    assert scan([500] * BEAMS, rssi=True).mm == [500] * BEAMS


def test_what_is_not_relied_on():
    """A fault, a window too dirty, too many beams dazzled. A window that is getting dirty still sees."""
    assert why_not(scan()) is None and why_not(scan(status="0 2")) is None
    for bad in ("0 1", "0 4", "0 5", "1 0", "0 8"):
        assert why_not(scan(status=bad)), bad
    far_apart = ([1] * 8 + [0] * 150) * 5                       # 40 of them, never more than 2.7 degrees side by side
    assert why_not(scan(far_apart + [0] * 21)) is None and "cannot measure" in why_not(scan([*far_apart, 1] + [0] * 20))


def test_no_gap_a_person_fits_into():
    """Forty beams side by side that could not measure are 13 degrees, straight ahead too: 0.7 m wide at 3 m. They were
    let through as "nothing there" while they were under a twentieth of the view."""
    for wide, ok in ((9, True), (10, False), (40, False)):
        for at in (0, 400, BEAMS - wide):
            mm = [0] * BEAMS
            mm[at:at + wide] = [1] * wide
            assert scan(mm).gap == pytest.approx(wide / 3, abs=0.01)
            assert (why_not(scan(mm)) is None) is ok, (wide, at)
    assert "side by side" in why_not(scan([0] * 400 + [1] * 40 + [0] * 371))


@pytest.mark.parametrize("garbled", [
    b"", b"sSN", b"sFA 3", b"\xff\xfe sSN LMDscandata", telegram([5000] * BEAMS)[1:-1][:2000],
    telegram([5000] * BEAMS, encoder="1")[1:-1], telegram([5000] * BEAMS, scale="7FC00000")[1:-1],
    telegram([5000] * BEAMS, scale="00000000")[1:-1], telegram([5000] * BEAMS, step="0")[1:-1],
    telegram([5000] * BEAMS, step="FFFF")[1:-1], telegram([], step="D05")[1:-1],
    telegram([5000] * BEAMS)[1:-1].replace(b" 1388", b" -5", 1),
    telegram([5000] * BEAMS).replace(b"1388", b"13G8")[1:-1],
    telegram([5000] * BEAMS)[1:-1].replace(b" 32B ", b" 64 ", 1)])                         # says 100, sends 811
def test_a_garbled_scan_is_no_scan(garbled):
    """Nothing half understood is used, and nothing but ValueError comes out."""
    with pytest.raises(ValueError):
        read_scan(garbled)


# -- the connection ---------------------------------------------------------------------------------------------------
def got(lidar, seconds=1.0):
    """The scans of so long."""
    out, end = [], time.monotonic() + seconds
    while time.monotonic() < end:
        s = lidar.scan()
        if s is not None:
            out.append(s)
    return out


def test_scans_come_and_doubtful_ones_do_not(tim):
    """Every scan once. Not one that repeats itself, not one that was held up, and no silence taken for a scan."""
    lidar = Sick("127.0.0.1", tim.port)
    try:
        assert "TiM571" in lidar.name and len(got(lidar)) >= 8
        for mode, why in (("stuck", "again and again"), ("fault", "fault"), ("dazzled", "cannot measure")):
            tim.mode = mode
            got(lidar, 0.3)
            assert not got(lidar, 0.4) and why in lidar.dropped, (mode, lidar.dropped)
            tim.mode = ""
            assert got(lidar, 0.5)
        tim.held = 1.0
        got(lidar, 0.3)
        assert not got(lidar, 0.4) and "late" in lidar.dropped
        tim.held = 0.0
        assert got(lidar, 0.5)
        for mode, why in (("silent", "no scan"), ("stuck", "again and again")):   # neither is a lidar that works
            tim.mode = mode
            with pytest.raises(ConnectionError, match=why):
                got(lidar, 4.0)
    finally:
        lidar.close()
    assert until(lambda: tim.heard[-1] == "sEN LMDscandata 0")
    assert {h.split()[0] for h in tim.heard} == {"sRI0", "sEN"}               # it changes no setting


def test_the_lidars_clock_starts_over(monkeypatch):
    """After 71 minutes its clock goes through zero: that is no delay. A scan from before the newest one
    is never used, however often it comes: two old ones in turn passed for new, as if the lidar had been restarted."""
    s = Sick.__new__(Sick)
    s.clock, s.ran, s.lead = None, 0.0, math.inf
    assert s._late(scan(clock_us=2**32 - 50_000), 100.0) == 0.0
    assert s._late(scan(clock_us=16_000), 100.066) == pytest.approx(0.0, abs=1e-3)
    assert s._late(scan(clock_us=82_000), 101.066) == pytest.approx(0.934, abs=1e-3)
    for clock in (16_000, 5, 16_000, 5):
        assert s._late(scan(clock_us=clock), 102.0) == math.inf
    assert s._late(scan(clock_us=1_082_000), 102.066) == pytest.approx(0.934, abs=2e-3)       # the next new one


def test_old_scans_in_turn_are_not_used_and_it_connects_anew(monkeypatch):
    """A lidar that sends the same two scans again and again: nothing is made of them, and after 2 s it is given up."""
    s, now = Sick.__new__(Sick), [100.0]
    s.__dict__.update(clock=None, ran=0.0, lead=math.inf, counter=None, at=100.0, dropped="", waiting=[])
    old = [telegram([5000] * BEAMS, counter=n, clock_us=n * 66_000)[1:-1] for n in (7, 8)]
    monkeypatch.setattr(s, "_receive", lambda wait: s.waiting.append(old[len(seen) % 2]))
    monkeypatch.setattr("dirtlathe.runtime.sicklidar.time.monotonic", lambda: now[0])
    seen = []
    with pytest.raises(ConnectionError, match="old ones"):
        for _ in range(60):
            seen.append(s.scan())
            now[0] += 0.066
    assert sum(x is not None for x in seen) <= 1 and "older scan" in s.dropped


@pytest.mark.parametrize("says, why", [(b"\x02\x02\x02\x02\x00\x00\x00\x05sRA 0", "CoLa B"), (b"x" * 70_000, "no end"),
                                       (b"\x02sFA 3\x03", "CoLa A")])
def test_something_else_answers(says, why):
    """Another device, or a lidar set otherwise, is told of in words."""
    import socket
    with socket.create_server(("127.0.0.1", 0)) as server:
        def answer():
            """Say it, and wait to be hung up on."""
            c, _ = server.accept()
            with c, contextlib.suppress(OSError):
                c.sendall(says)
                while c.recv(1000):
                    pass
        t = threading.Thread(target=answer, daemon=True)
        t.start()
        with pytest.raises(ValueError, match=why):
            Sick("127.0.0.1", server.getsockname()[1], timeout=0.5)
        t.join(5)


# -- to the autopilot -------------------------------------------------------------------------------------------------
class Pilot(threading.Thread):
    """As much of an autopilot as this needs: a heartbeat, one parameter, and an ear for the distances."""

    def __init__(self, prx=2.0):
        """Speak to a UDP port that the program listens on."""
        super().__init__(daemon=True)
        from pymavlink import mavutil
        self.port, self.prx, self.told, self.alive, self.running = free_port(), prx, [], True, True
        self.beats = 0
        self.m = mavutil.mavlink_connection(f"udpout:127.0.0.1:{self.port}", source_system=1, source_component=1)
        self.start()

    def run(self):
        """Five heartbeats a second."""
        beat = 0.0
        while self.running:
            if self.alive and time.monotonic() - beat > 0.2:
                beat = time.monotonic()
                self.m.mav.heartbeat_send(10, 3, 0, 0, 4)
            with contextlib.suppress(OSError):
                msg = self.m.recv_match(blocking=False)
                if msg is not None and msg.get_type() == "PARAM_REQUEST_READ":
                    self.m.mav.param_value_send(b"PRX1_TYPE", self.prx, 9, 1, 0)
                elif msg is not None and msg.get_type() == "OBSTACLE_DISTANCE":
                    self.told.append((time.monotonic(), msg))
                self.beats += msg is not None and msg.get_type() == "HEARTBEAT"
            time.sleep(0.005)

    def end(self):
        """Stop."""
        self.running = False
        self.join(5)
        self.m.close()


def test_the_autopilot_is_told_and_then_not(tim, monkeypatch):
    """What stands 3 m to the right is told as that, some 15 times a second. When the lidar falls silent, or is
    unplugged, nothing more is told; when it is back, it goes on by itself. An autopilot that is gone ends it."""
    pytest.importorskip("pymavlink")
    monkeypatch.setattr(sicklidar, "VEHICLE_S", 3.5)
    pilot, said, ended = Pilot(), [], []

    def go():
        """The program."""
        try:
            run_sicklidar("127.0.0.1", tim.port, f"udpin:127.0.0.1:{pilot.port}", said.append)
        except ConnectionError as e:
            ended.append(str(e))
    tim.back, tim.things = 0, [(90.0, 3.0, 0.5)]
    t = threading.Thread(target=go, daemon=True)
    t.start()
    try:
        assert until(lambda: len(pilot.told) > 10, timeout=10), said
        m = pilot.told[-1][1]
        assert m.distances[18] == 300 and m.distances[0] == NOTHING and m.distances[36] == UNSEEN
        assert (m.increment, m.min_distance, m.max_distance, m.frame) == (5, 5, 2500, 12) and m.get_srcSystem() == 201
        assert any("BLIND" in s for s in said) and any("3.00 m, " in s and "right" in s for s in said), said
        tim.mode = "stuck"
        assert until(lambda: any("NOT USED" in s for s in said))
        n = len(pilot.told)
        time.sleep(0.5)
        assert len(pilot.told) == n
        tim.mode = "silent"
        assert until(lambda: any("NO LIDAR" in s for s in said), timeout=6), said
        assert len(pilot.told) == n
        tim.mode = ""
        assert until(lambda: any("working again" in s for s in said), timeout=8), said
        assert pilot.beats == 0                                              # it never passes for the bridge
        tim.mode = "narrower"
        assert until(lambda: any("its view has changed" in s for s in said)), said    # not only on the bench
        n = len(pilot.told)
        time.sleep(0.5)
        assert len(pilot.told) == n
        pilot.alive = False
        assert until(lambda: bool(ended), timeout=8) and "autopilot" in ended[0]
    finally:
        pilot.alive = False
        t.join(10)
        pilot.end()
    assert not t.is_alive()


def test_an_autopilot_that_would_not_listen():
    """Set up for no lidar, or another: said, rather than told distances that it lets drop."""
    pytest.importorskip("pymavlink")
    pilot = Pilot(prx=0.0)
    try:
        with pytest.raises(ValueError, match="PRX1_TYPE to 2"):
            Autopilot(f"udpin:127.0.0.1:{pilot.port}")
    finally:
        pilot.end()


# -- on the bench -----------------------------------------------------------------------------------------------------
def boxes(tim, places):
    """A person at the keyboard: nothing at first, then a box in each of these places, Enter after each."""
    steps = iter([[], *([(way, metres, 0.3)] for way, metres in places)])

    def pressed() -> bool:
        """Put the next one there, and press Enter."""
        tim.things = next(steps)
        return True
    return pressed


def test_the_bench_test_passes_a_sound_lidar(tim):
    """All its checks, the box in all three places."""
    lidar, said = Sick("127.0.0.1", tim.port), []
    try:
        r = bench(lidar, 2.0, boxes(tim, [(0.0, 1.0), (90.0, 1.05), (270.0, 0.95)]), said.append)
    finally:
        lidar.close()
    # The stand-in is no clock: how many scans a second it manages is this computer's doing.
    assert all(ok for name, ok in r["checks"].items() if name not in ("rate", "longest wait")), said
    assert {"box straight ahead of it", "box to its right", "box to its left"} <= set(r["checks"])


def test_the_bench_test_fails_others(tim):
    """Mounted or read mirrored, a box not seen, another model, a fault: not passed. Nor is it without the box."""
    lidar, said = Sick("127.0.0.1", tim.port), []
    try:
        r = bench(lidar, 2.0, boxes(tim, [(0.0, 1.0), (270.0, 1.0), (180.0, 1.0)]), said.append)
        assert not r["ok"] and r["checks"]["box straight ahead of it"], said
        assert not r["checks"]["box to its right"] and not r["checks"]["box to its left"]
        r = bench(lidar, 2.0, None, said.append)
        assert not r["ok"] and any("NOT TRIED" in s for s in said)
        tim.mode = "fault"
        assert bench(lidar, 2.0, None, said.append)["checks"]["scans"] is False
    finally:
        lidar.close()


def test_the_command(tim, capsys):
    """`--bench` ends with status 1 unless passed; without it a vehicle is needed; a lidar that is not there is said."""
    with pytest.raises(SystemExit) as e:
        main(["sicklidar", "--bench", "--no-box", "--seconds", "2", "--host", "127.0.0.1", "--port", str(tim.port)])
    assert e.value.code == 1 and "NOT PASSED" in capsys.readouterr().out
    for argv in ([], ["--bench", "--seconds", "1"], ["--bench", "--host", "127.0.0.1", "--port", str(free_port())]):
        with pytest.raises(SystemExit) as e:
            main(["sicklidar", *argv])
        assert e.value.code == 1 and "dirtlathe sicklidar:" in capsys.readouterr().err
