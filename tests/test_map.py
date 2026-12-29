"""The live map: an aerial photo under it, machine trails, finds in the ground and work stoppages, as the dashboard
server and its page show them.
"""
from __future__ import annotations

import base64
import json
import os
import shutil
import struct
import threading
import time
import urllib.error
import urllib.request

import numpy as np
import pytest
from conftest import EXAMPLES, free_port

from dirtlathe import photo, wire
from dirtlathe.cli import load
from dirtlathe.monitor import TRAIL, Frames, page, replay_html

EXAMPLE = os.path.join(EXAMPLES, "pad_north.dirt")


def write_photo(folder, name="ortho.png", world=".pgw", cell=0.5, x0=-20.0, y1=120.0, w=480, h=280):
    """A small green-and-brown PNG with a world file placing its top-left pixel centre at (x0 + cell/2, y1 - cell/2).
    Returns its path."""
    img = np.zeros((h, w, 3), np.uint8)
    img[..., 1] = 140
    img[h // 4: 3 * h // 4, w // 4: 3 * w // 4] = (150, 118, 84)
    path = os.path.join(folder, name)
    with open(path, "wb") as f:
        f.write(photo.png(img))
    if world:
        with open(os.path.splitext(path)[0] + world, "w") as f:
            f.write(f"{cell}\n0\n0\n{-cell}\n{x0 + cell / 2}\n{y1 - cell / 2}\n")
    return path


def test_a_photo_is_placed_by_its_world_file(tmp_path):
    """PNG and JPEG sizes come from their headers and the world file places them; a rotated photo, one with no world
    file and another kind of file are refused; `find` picks the photo out of a site folder."""
    p = photo.load(write_photo(str(tmp_path)))
    assert p["mime"] == "image/png" and p["bounds"] == [-20.0, -20.0, 220.0, 120.0]
    # A JPEG header: SOI, an APP0 segment, then a baseline start-of-frame giving 300 x 200.
    jpg = b"\xff\xd8" + b"\xff\xe0" + struct.pack(">H", 16) + b"JFIF\x00" + b"\x00" * 9 + \
        b"\xff\xc0" + struct.pack(">HBHH", 17, 8, 200, 300) + b"\x00" * 10 + b"\xff\xd9"
    (tmp_path / "d.jpg").write_bytes(jpg)
    (tmp_path / "d.jgw").write_text("0.1\n0\n0\n-0.1\n10.05\n29.95\n")
    j = photo.load(str(tmp_path / "d.jpg"))
    assert j["mime"] == "image/jpeg" and j["bounds"] == pytest.approx([10, 10, 40, 30])
    (tmp_path / "r.jgw").write_text("0.1\n0.02\n0\n-0.1\n10\n30\n")
    shutil.copy(tmp_path / "d.jpg", tmp_path / "r.jpg")
    with pytest.raises(ValueError, match="rotates"):
        photo.load(str(tmp_path / "r.jpg"))
    write_photo(str(tmp_path), "lost.png", world=None)
    with pytest.raises(ValueError, match="no world file"):
        photo.load(str(tmp_path / "lost.png"))
    with pytest.raises(ValueError, match="PNG, a JPEG or a GeoTIFF"):
        photo.load(str(tmp_path / "d.jgw"))
    assert photo.find(str(tmp_path)) == str(tmp_path / "d.jpg")        # the first image with a world file


def test_a_geotiff_photo_is_served_as_png(tmp_path):
    """An orthophoto GeoTIFF (as OpenDroneMap writes) is read with rasterio and served as PNG with its bounds."""
    rasterio = pytest.importorskip("rasterio")
    from rasterio.transform import from_origin
    a = np.random.default_rng(0).integers(0, 255, (3, 60, 90), dtype=np.uint8)
    path = tmp_path / "site_orthophoto.tif"
    with rasterio.open(path, "w", driver="GTiff", width=90, height=60, count=3, dtype="uint8",
                       transform=from_origin(100.0, 50.0, 0.5, 0.5)) as dst:
        dst.write(a)
    p = photo.load(str(path))
    assert p["mime"] == "image/png" and p["data"][:8] == b"\x89PNG\r\n\x1a\n"
    assert p["bounds"] == [100.0, 20.0, 145.0, 50.0] and photo.find(str(tmp_path)) == str(path)


def test_frames_carry_trails_finds_and_stoppages(tmp_path):
    """The dashboard keeps each machine's trail (a point per half cell moved, at most TRAIL) and sends it with a full
    frame; finds and stoppages from the controller's status become events once each, a stopping find not twice."""
    fr = Frames(load(EXAMPLE), EXAMPLES, write_photo(str(tmp_path)))
    assert fr.site_info["photo"] == {"url": "photo", "bounds": [-20.0, -20.0, 220.0, 120.0]}
    for i in range(TRAIL + 50):
        fr.feed("dirtlathe/v0/pad_north/dz1/state",
                wire.state("pad_north", "dz1", i, None, float(i), 10.0, 0.0, False, 0.0, ts=1796108400 + i))
        fr.feed("dirtlathe/v0/pad_north/dz2/state",           # standing still: one point
                wire.state("pad_north", "dz2", i, None, 50.0, 50.0, 0.0, False, 0.0, ts=1796108400 + i))
    full = fr.frame(full=True)
    assert len(full["trails"]["dz1"]) == TRAIL and full["trails"]["dz1"][-1] == [float(TRAIL + 49), 10.0]
    assert full["trails"]["dz2"] == [[50.0, 50.0]] and "trails" not in fr.frame()
    rock = {"time": 1796108500, "kind": "rock", "stopped": False, "note": "rock 2.0 ft: dz1, dz2 can move it",
            "x": 60, "y": 40, "sizeM": 0.61}
    boulder = {"time": 1796108600, "kind": "boulder", "stopped": True, "note": "boulder 6.0 ft: the size of a person",
               "x": 120, "y": 70, "sizeM": 1.83}
    stop = {"cause": "rock", "label": "Rock, boulder or geode", "note": boulder["note"], "since": 1796108600}
    for k, extra in enumerate(({"finds": [rock]}, {"finds": [rock, boulder], "stopped": [stop]},
                               {"finds": [rock, boulder], "stopped": [stop]})):
        msg = wire.status("pad_north", k, {"tasks": {}, "rules": [], "replans": 0, **extra}, 1796108700 + k)
        fr.feed("dirtlathe/v0/pad_north/status", msg)
    texts = [e["text"] for e in fr.state["events"]]
    assert texts == ["WORK STOPPED: " + boulder["note"], "found " + rock["note"]]
    assert fr.frame()["status"]["finds"][-1]["x"] == 120 and fr.frame()["status"]["stopped"] == [stop]
    # A failed density test is said once, and again only when another fails.
    for k, failing in enumerate((0, 1, 1, 2)):
        fr.feed("dirtlathe/v0/pad_north/status", wire.status("pad_north", 10 + k, {
            "tasks": {}, "rules": [], "replans": 0,
            "density": {"C": {"target": 95.0, "tests": k, "passed": 0, "failing": failing, "need": 0}}},
            1796108800 + k))
    assert sum("density test failed" in e["text"] for e in fr.state["events"]) == 2


def test_the_dashboard_serves_its_photo(tmp_path, mqtt_broker):
    """`/photo` answers the photo's bytes with its type; the page names it."""

    from dirtlathe import monitor
    port = free_port()
    path = write_photo(str(tmp_path))
    t = threading.Thread(target=monitor.serve, args=(load(EXAMPLE), EXAMPLES, mqtt_broker, port, None, "127.0.0.1",
                                                    None, path), daemon=True)
    t.start()
    try:
        for _ in range(100):
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}/photo", timeout=2) as r:
                    assert r.headers["Content-Type"] == "image/png"
                    with open(path, "rb") as f:
                        assert r.read() == f.read()
                break
            except OSError:
                time.sleep(0.1)
        else:
            pytest.fail("the dashboard never answered")
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=5) as r:
            assert b'"photo":{"url":"photo"' in r.read()
    finally:
        from dirtlathe.runtime.bus import Bus
        b = Bus(mqtt_broker, "test-map-end").start([])
        b.pub("sim/pad_north/end", {}, qos=1, wait=3.0)
        b.stop()
        t.join(15)


def replay_page(tmp_path) -> str:
    """A replay page of a short run: a photo, a machine driving, a moved rock and a boulder that stopped the work."""
    fr = Frames(load(EXAMPLE), EXAMPLES)
    rec = tmp_path / "run.jsonl"
    rock = {"time": 1796108500, "kind": "rock", "stopped": False, "note": "rock 2.0 ft: dz1, dz2 can move it",
            "x": 60, "y": 40, "sizeM": 0.61}
    boulder = {"time": 1796108600, "kind": "boulder", "stopped": True, "note": "boulder 6.0 ft: the size of a person",
               "x": 120, "y": 70, "sizeM": 1.83}
    with open(rec, "w") as f:
        f.write(json.dumps({"site": fr.site_info}) + "\n")
        for i in range(40):
            fr.feed("dirtlathe/v0/pad_north/dz1/state",
                    wire.state("pad_north", "dz1", i, None, 10.0 + 3 * i, 30.0, 0.0, False, 0.0, ts=1796108400 + i))
            if i == 30:
                fr.feed("dirtlathe/v0/pad_north/status", wire.status("pad_north", 1, {
                    "tasks": {}, "rules": [], "replans": 0, "finds": [rock, boulder], "stockpiles": {"sp1": 459.0},
                    "stopped": [{"cause": "rock", "label": "Rock, boulder or geode", "note": boulder["note"],
                                 "since": 1796108600}]}, 1796108430))
            f.write(json.dumps(fr.frame(full=i == 0)) + "\n")
    out = tmp_path / "replay.html"
    replay_html(str(rec), str(out), photo=write_photo(str(tmp_path)))
    return str(out)


def test_the_replay_page_carries_its_photo(tmp_path):
    """A replay page is one file: its photo is written into it."""
    with open(replay_page(tmp_path), encoding="utf-8") as f:
        html = f.read()
    m = html.split('"photo":{"url":"', 1)[1].split('"', 1)[0]
    assert m.startswith("data:image/png;base64,") and base64.b64decode(m.split(",", 1)[1])[:4] == b"\x89PNG"
    assert '"photo"' not in page(Frames(load(EXAMPLE), EXAMPLES).site_info).split("/*")[0]


def test_the_page_draws_it_all_without_errors(tmp_path):
    """In a real browser: no script errors; the banner names the stoppage; the photo is drawn where the survey is
    clear; the find under the pointer shows its verdict; labels stay inside the map."""
    sync = pytest.importorskip("playwright.sync_api")
    path = replay_page(tmp_path)
    with sync.sync_playwright() as p:
        try:
            b = p.chromium.launch()
        except Exception as e:                       # no browser installed for Playwright
            pytest.skip(f"no browser: {e}")
        try:
            pg = b.new_page(viewport={"width": 1400, "height": 900})
            errors: list[str] = []
            pg.on("pageerror", lambda e: errors.append(str(e)))
            pg.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
            pg.goto("file://" + path)
            pg.wait_for_timeout(1200)
            assert not errors, errors
            bar = pg.inner_text("#stopbar")
            assert "Work stopped since" in bar and "Resume to restart" in bar
            assert pg.is_visible("#mapopts")
            # The photo's green shows outside the site grid (east of x = 160, under the stockpile).
            green = pg.evaluate("""() => { const c = document.getElementById('map'), d = c.getContext('2d');
                const r = c.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
                const px = d.getImageData(Math.round((r.width - 30) * dpr), Math.round(r.height / 2 * dpr), 1, 1).data;
                return [px[0], px[1], px[2]]; }""")
            assert green[1] > green[0] + 40 and green[1] > green[2] + 40, green
            # Hover the boulder: its verdict.
            box = pg.eval_on_selector("#map", "c => c.getBoundingClientRect().toJSON()")
            xy = pg.evaluate("() => [dirtlatheMap.px(120), dirtlatheMap.py(70)]")
            pg.mouse.move(box["x"] + xy[0], box["y"] + xy[1])
            assert "Work stopped" in pg.inner_text("#tip") and "size of a person" in pg.inner_text("#tip")
            # Every label inside the canvas.
            labels = pg.evaluate("() => dirtlatheMap.labels()")
            w, h = pg.evaluate("() => [document.getElementById('map').clientWidth, "
                               "document.getElementById('map').clientHeight]")
            assert len(labels) >= 6 and all(x >= 0 and x + lw <= w and 0 < y <= h for x, y, lw in labels)
            pg.uncheck("#optPhoto")
            assert not errors
        finally:
            b.close()


def test_the_operators_guide(tmp_path, mqtt_broker):
    """`/guide` is the phone page for a person driving a machine dirtlathe cannot drive (a rented Cat from its remote
    console). Fed only a survey and a position, with no controller: it says CUT over ground that is too high, raises
    a full-width alarm for a person and one for a position that stops coming, and names the nearest ground to cut."""

    from dirtlathe import monitor
    from dirtlathe.runtime.bus import Bus
    m = load(EXAMPLE)
    site, name = m.site["name"], next(iter(m.machines))
    fr = Frames(m, EXAMPLES)
    g = fr.g
    port = free_port()
    t = threading.Thread(target=monitor.serve, args=(m, EXAMPLES, mqtt_broker, port, None, "127.0.0.1"), daemon=True)
    t.start()
    pub = Bus(mqtt_broker, "test-guide").start([])
    feeding = threading.Event()
    feeding.set()
    # The machine in the middle of the grid, facing +x, reporting four times a second while `feeding` is set.
    mx, my = g.x0 + g.nx * g.cell / 2, g.y0 + g.ny * g.cell / 2

    def report() -> None:
        """Publish the machine's state, as `dirtlathe nmea` would, until told to stop."""
        seq = 0
        while feeding.is_set():
            seq += 1
            msg = wire.state(site, name, seq, None, mx, my, 0.0, False, 0.0)
            msg["gnss"] = {"fix": "rtk-fixed", "sats": 20, "age": 1.0, "hdop": 0.6}
            pub.pub(wire.topic(site, name, "state"), msg)
            time.sleep(0.25)
    feeder = threading.Thread(target=report, daemon=True)
    try:
        for _ in range(100):
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}/guide?machine={name}", timeout=2) as r:
                    html = r.read().decode()
                break
            except OSError:
                time.sleep(0.1)
        else:
            pytest.fail("the monitor never answered")
        assert "operator guide" in html and f'"site":"{site}"' in html and "/*DIRTLATHE_DATA*/null" not in html
        # The whole surveyed ground two tolerances above the design: cut everywhere.
        z = np.where(np.isfinite(fr.design), fr.design + 2 * fr.tol, np.nan)
        pub.pub(wire.topic(site, None, "terrain"), wire.terrain(site, "mast", 1, (g.x0, g.y0), g.cell, z.shape,
                                                                   data=wire.encode_heights(z)), qos=1)
        feeder.start()
        sync = pytest.importorskip("playwright.sync_api")
        with sync.sync_playwright() as p:
            try:
                b = p.chromium.launch()
            except Exception as e:                   # no browser installed for Playwright
                pytest.skip(f"no browser: {e}")
            try:
                pg = b.new_page(viewport={"width": 390, "height": 800})
                errors: list[str] = []
                pg.on("pageerror", lambda e: errors.append(str(e)))
                pg.goto(f"http://127.0.0.1:{port}/guide?machine={name}")
                pg.wait_for_function("document.getElementById('word').textContent === 'CUT'", timeout=10000)
                assert pg.inner_text("#cut") == "here"                 # all of the ground is high
                assert pg.inner_text("#fill") == "none"
                assert pg.inner_text("#alarms") == ""
                pub.pub(wire.topic(site, None, "detection"),
                        wire.detection(site, "cam1", 1, "person", mx + 10, my, ts=time.time()))
                pg.wait_for_function("document.getElementById('alarms').textContent.includes('PERSON')",
                                     timeout=5000)
                assert "ahead" in pg.inner_text("#alarms")          # +x of a machine facing +x
                feeding.clear()                                     # the receiver falls silent
                pg.wait_for_function("document.getElementById('alarms').textContent.includes('POSITION')",
                                     timeout=8000)
                assert pg.inner_text("#word") == "–"
                assert not errors, errors
            finally:
                b.close()
    finally:
        feeding.clear()
        if feeder.is_alive():
            feeder.join(2)
        pub.pub("sim/pad_north/end", {}, qos=1, wait=3.0)
        pub.stop()
        t.join(15)


def _live_map(mqtt_broker, monkeypatch, limit=None, stalled=None, keepalive=None):
    """A running `dirtlathe monitor` for the example site, with its limits made small. Returns its port, its thread and
    a bus to end it with (publish `sim/pad_north/end`)."""

    from dirtlathe import httpcap, monitor
    from dirtlathe.runtime.bus import Bus
    if limit is not None:
        monkeypatch.setattr(httpcap.CappedServer, "limit", limit)
    if stalled is not None:
        monkeypatch.setattr(monitor, "STALLED_S", stalled)
    if keepalive is not None:
        monkeypatch.setattr(monitor, "KEEPALIVE_S", keepalive)
    port = free_port()
    t = threading.Thread(target=monitor.serve, args=(load(EXAMPLE), EXAMPLES, mqtt_broker, port, None, "127.0.0.1"),
                         daemon=True)
    t.start()
    end = time.time() + 10
    while time.time() < end:
        try:
            urllib.request.urlopen(f"http://127.0.0.1:{port}/metrics", timeout=2).close()
            break
        except OSError:
            time.sleep(0.05)
    return port, t, Bus(mqtt_broker, f"map-end-{port}").start([])


def _threads() -> int:
    """How many threads are answering connections."""
    return sum(t.name.startswith("Thread-") and "process_request_thread" in t.name for t in threading.enumerate())


def test_the_live_map_takes_only_so_many_connections(mqtt_broker, monkeypatch):
    """Connections that are opened and say nothing each held a thread for as long as they stayed, without limit: 200
    of them, 200 threads. Past the limit a connection is now told 503 at once and closed, the threads do not grow, and
    when a place is free again the map is served as before."""
    import socket
    port, t, bus = _live_map(mqtt_broker, monkeypatch, limit=4, stalled=30.0)
    held: list[socket.socket] = []
    try:
        for _ in range(4):
            held.append(socket.create_connection(("127.0.0.1", port), timeout=5))
        time.sleep(0.3)
        before = _threads()
        assert before >= 4
        for _ in range(20):                                    # twenty more: each is refused, and holds nothing
            with socket.create_connection(("127.0.0.1", port), timeout=5) as s:
                assert s.recv(200).startswith(b"HTTP/1.1 503 ")
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(f"http://127.0.0.1:{port}/metrics", timeout=5)
        assert e.value.code == 503
        assert _threads() == before
        for s in held[:2]:
            s.close()
        held = held[2:]
        end = time.time() + 5
        while time.time() < end:                               # a place is free once the server has seen it close
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}/metrics", timeout=5) as r:
                    assert b"dirtlathe_messages_total" in r.read()
                break
            except urllib.error.HTTPError:
                time.sleep(0.05)
        else:
            raise AssertionError("no place came free")
    finally:
        for s in held:
            s.close()
        bus.pub("sim/pad_north/end", {}, qos=1)
        t.join(10)
        bus.stop()
    assert not t.is_alive()


def test_a_silent_or_stalled_viewer_of_the_live_map_is_dropped(mqtt_broker, monkeypatch):
    """A connection that sends no request, and a viewer of the live stream that stops reading, are each dropped after
    the time allowed, and their threads end: they used to stay for as long as the other side kept the connection open.
    A viewer that reads is not dropped: it goes on getting the keep-alive."""
    import socket

    from dirtlathe import monitor
    frame = monitor.Frames.frame
    # Every frame made heavy, as with a large site's map in it, so that a viewer who reads nothing is soon owed more
    # than the sockets will hold for it.
    monkeypatch.setattr(monitor.Frames, "frame",
                        lambda self, full=False: {**frame(self, full), "ballast": "x" * 300_000})
    port, t, bus = _live_map(mqtt_broker, monkeypatch, stalled=1.0, keepalive=0.2)
    silent = socket.create_connection(("127.0.0.1", port), timeout=10)
    stalled = socket.create_connection(("127.0.0.1", port), timeout=10)
    stalled.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2048)      # little room, so that it soon takes no more
    honest = urllib.request.urlopen(f"http://127.0.0.1:{port}/events", timeout=10)
    try:
        assert honest.readline().startswith(b"data: ")
        stalled.sendall(b"GET /events HTTP/1.0\r\n\r\n")       # and then it reads nothing
        time.sleep(0.5)
        during = _threads()
        assert during >= 3
        # Something for the stream to carry: a machine that moves, so five frames a second.
        feed = wire.state("pad_north", "dz1", 1, None, 10.0, 10.0, 0.0, False, 0.0, ts=time.time())
        end, keepalives = time.time() + 15, 0
        while _threads() > during - 2 and time.time() < end:
            bus.pub(wire.topic("pad_north", "dz1", "state"), {**feed, "x": time.time() % 50}, qos=0)
            line = honest.readline()
            keepalives += line.startswith(b": keep-alive")
            assert line                                        # the viewer that reads is still being served
        assert _threads() == during - 2, "the silent and the stalled connection still hold their threads"
        assert silent.recv(100) == b""                         # closed by the server, with nothing said
        assert honest.readline()
    finally:
        for s in (silent, stalled):
            s.close()
        honest.close()
        bus.pub("sim/pad_north/end", {}, qos=1)
        t.join(10)
        bus.stop()
    assert not t.is_alive()


def test_a_recording_that_cannot_be_written_does_not_end_the_live_map(capsys, monkeypatch):
    """`dirtlathe monitor --record` on a full disk: the write failed and the live map ended with it. The recording
    ends, that is said once, and the viewers go on getting frames."""
    import queue
    import sys
    import types

    from dirtlathe import monitor

    class Full:
        """A file with no room left."""
        closed = False

        def write(self, s):
            """No room."""
            raise OSError(28, "No space left on device")

        def close(self):
            """What it still held does not fit either."""
            self.closed = True
            raise OSError(28, "No space left on device")

    fr = Frames(load(EXAMPLE), EXAMPLES)
    state = wire.state("pad_north", "dz1", 1, None, 10.0, 10.0, 0.0, False, 0.0, ts=time.time())
    batches = [[(wire.topic("pad_north", "dz1", "state"), {**state, "x": 10.0 + k})] for k in range(3)]
    batches.append([("sim/pad_north/end", {})])

    def drain(timeout=0.0):
        """One message at a time, a quarter second apart, so that each makes a frame of its own."""
        time.sleep(0.25)
        return batches.pop(0)
    viewer: queue.Queue = queue.Queue()
    full = Full()
    monitor._relay(fr, types.SimpleNamespace(drain=drain), "pad_north", full, [viewer], threading.Lock())
    assert viewer.qsize() == 3 and full.closed
    assert capsys.readouterr().err.count("the recording cannot be written") == 1
    # And with the warning itself going to that full disk: the map still goes on.
    batches.extend([[(wire.topic("pad_north", "dz1", "state"), {**state, "x": 20.0})], [("sim/pad_north/end", {})]])
    monkeypatch.setattr(sys, "stderr", Full())
    monitor._relay(fr, types.SimpleNamespace(drain=drain), "pad_north", Full(), [viewer], threading.Lock())
    assert viewer.qsize() == 4


def test_the_live_map_keeps_only_the_programs_machines_and_so_many_people():
    """The map kept a place, a trail and an order for every machine name it heard, and a dot for every people sensor
    that never said "clear": under names nobody declared, memory without limit, sent to every browser. A machine the
    program does not have is not drawn; of people sensors only so many are."""
    from dirtlathe import monitor
    fr = Frames(load(EXAMPLE), EXAMPLES)
    state = wire.state("pad_north", "dz1", 1, None, 10.0, 10.0, 0.0, False, 0.0, ts=time.time())
    assert fr.feed(wire.topic("pad_north", "dz1", "state"), state) == "machines"
    for k in range(2000):
        ghost = {**state, "machine": f"ghost{k}"}
        assert fr.feed(wire.topic("pad_north", f"ghost{k}", "state"), ghost) is None
        fr.feed(wire.topic("pad_north", f"ghost{k}", "order"),
                {"machine": f"ghost{k}", "task": "t", "op": "cut", "orderId": f"o{k}"})
        fr.feed(wire.topic("pad_north", None, "detection"),
                wire.detection("pad_north", f"cam{k}", k, "person", 1.0, 1.0))
    assert set(fr.state["machines"]) == {"dz1"} and set(fr.trails) == {"dz1"} and not fr.state["orders"]
    assert len(fr.state["people"]) == monitor.MAX_PEOPLE
    fr.feed(wire.topic("pad_north", None, "detection"), wire.detection("pad_north", "cam0", 1, "clear", 0, 0))
    assert len(fr.state["people"]) == monitor.MAX_PEOPLE - 1               # and a place comes free again
