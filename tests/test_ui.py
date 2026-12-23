"""`dirtlathe ui`: the one-page site console. Importing files (and refusing unsafe ones), checking what is missing,
simulating, running a simulated site with the live map, the e-stop and deliveries, and the page's own protection
against other web sites.
"""
from __future__ import annotations

import io
import json
import os
import re
import shutil
import socket
import stat
import time
import urllib.error
import urllib.request
import zipfile

import pytest
from conftest import EXAMPLES

from dirtlathe import ui

FILES = ("pad_north.dirt", "pad_north_design.xml", "pad_north_existing.xml")


def read(name: str) -> bytes:
    """An example file's bytes."""
    with open(os.path.join(EXAMPLES, name), "rb") as f:
        return f.read()


def zipped(members: dict[str, bytes], links: tuple[str, ...] = ()) -> bytes:
    """A zip of the given files; the names in `links` are stored as symbolic links."""
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as z:
        for name, data in members.items():
            info = zipfile.ZipInfo(name)
            if name in links:
                info.external_attr = (stat.S_IFLNK | 0o777) << 16
            z.writestr(info, data)
    return buf.getvalue()


def free_port() -> int:
    """A TCP port nothing listens on just now."""
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Page:
    """The page's API, used as the page uses it: the token read from the page, sent with every change."""
    def __init__(self, url: str):
        """Load the page and read its token."""
        self.url = url
        with urllib.request.urlopen(url) as r:
            self.html = r.read().decode()
        self.token = re.search(r'TOKEN = "([^"]+)"', self.html).group(1)

    def post(self, path: str, body: dict | bytes | None = None, token: str | None = None,
             host: str | None = None) -> tuple[int, dict]:
        """POST to the page's server: (status, JSON answer, or {} for a plain one)."""
        data = body if isinstance(body, bytes) else json.dumps(body or {}).encode()
        headers = {"X-dirtlathe-Token": self.token if token is None else token}
        if host:
            headers["Host"] = host
        req = urllib.request.Request(self.url.rstrip("/") + path, data=data, headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=60) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            with e:
                raw = e.read()
            return e.code, (json.loads(raw) if raw.startswith(b"{") else {})

    def upload(self, name: str, data: bytes, site: str | None = None) -> tuple[int, dict]:
        """Send one file, as a drop on the page does."""
        q = f"/api/upload?name={urllib.request.quote(name)}" + (f"&site={site}" if site else "")
        return self.post(q, data)

    def state(self) -> dict:
        """What the page shows."""
        with urllib.request.urlopen(self.url + "api/state", timeout=30) as r:
            return json.loads(r.read())


@pytest.fixture
def page(tmp_path):
    """The page served from a fresh work folder, with no broker; yields (Page, Workspace)."""
    with ui.serving(str(tmp_path / "sites"), f"localhost:{free_port()}", 0, free_port()) as (url, ws):
        yield Page(url), ws


def test_names_are_reduced_to_plain_file_names():
    """A path, a hidden name or a control character never reaches the disk as given; a site name is a plain slug."""
    assert ui.safe_name("../../etc/passwd") == "passwd"
    assert ui.safe_name("C:\\jobs\\pad design.xml") == "pad design.xml"
    assert ui.safe_name(".bashrc") == "bashrc"
    for bad in ("", "..", "/", "a\x00b", "x\ny"):
        with pytest.raises(ValueError):
            ui.safe_name(bad)
    assert ui.site_slug("North pad (rev 2)") == "North_pad_rev_2"
    with pytest.raises(ValueError):
        ui.site_slug("../..")


def test_a_zip_unpacks_into_its_site_and_nowhere_else(tmp_path):
    """A zip of one folder unpacks without that folder. A member that climbs out, or a link, is refused."""
    dest = tmp_path / "site"
    dest.mkdir()
    got = ui.unzip(zipped({"job/a.dirt": b"x", "job/surf/fg.xml": b"y"}), str(dest))
    assert sorted(got) == ["a.dirt", os.path.join("surf", "fg.xml")]
    assert (dest / "surf" / "fg.xml").read_bytes() == b"y"
    with pytest.raises(ValueError, match="link"):
        ui.unzip(zipped({"evil": b"/etc/passwd"}, links=("evil",)), str(dest))
    for bad in ("../../outside.txt", "/etc/cron.d/x"):
        with pytest.raises(ValueError, match="outside its folder"):
            ui.unzip(zipped({bad: b"z", "a.txt": b""}), str(dest))
    assert not (tmp_path / "outside.txt").exists()


def test_the_page_refuses_other_sites(page):
    """A change without the page's token, or any request naming another host (DNS rebinding), is refused. The page
    may not be framed by another site, and loads nothing from anywhere but this computer.
    """
    p, _ = page
    assert p.post("/api/select", token="")[0] == 403
    assert p.post("/api/select", token="guess")[0] == 403
    assert p.post("/api/select", host="evil.example")[0] == 403
    req = urllib.request.Request(p.url + "api/state", headers={"Host": "rebind.example"})
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(req)
    e.value.close()
    assert e.value.code == 403
    assert p.token not in json.dumps(p.state())
    assert not re.findall(r"""(?:src|href)=["']?https?://(?!127\.0\.0\.1)""", p.html)
    with urllib.request.urlopen(p.url) as r:
        assert r.headers["X-Frame-Options"] == "DENY" and r.headers["Cache-Control"] == "no-store"


def test_importing_a_program_then_the_files_it_names(page):
    """The program alone makes a site that lists the surface files still needed and cannot be simulated. Dropping
    them into that site makes it ready, with the program explained and its stockpile offered for deliveries.
    """
    p, _ = page
    code, r = p.upload("pad_north.dirt", read("pad_north.dirt"))
    assert code == 200 and r["site"] == "pad_north"
    s = p.state()["site"]
    assert s["program"] == "pad_north.dirt" and not s["ok"]
    assert s["missing"] == ["pad_north_design.xml", "pad_north_existing.xml"]
    code, r = p.post("/api/simulate")
    assert code == 400 and "every file it names" in r["error"]
    for f in FILES[1:]:
        assert p.upload(f, read(f), site="pad_north")[1]["site"] == "pad_north"
    s = p.state()["site"]
    assert s["ok"] and not s["missing"] and "strip_A" in s["explain"] and s["stockpiles"] == ["sp1"]
    # A second import of the same program is a new site, not an overwrite.
    assert p.upload("pad_north.dirt", read("pad_north.dirt"))[1]["site"] == "pad_north-2"
    assert p.state()["sites"][0]["name"] == "pad_north-2"          # newest first
    assert p.post("/api/select", {"site": "pad_north"})[0] == 200 and p.state()["site"]["name"] == "pad_north"
    assert p.post("/api/select", {"site": "../.."})[0] == 400


def test_a_broken_program_shows_its_errors(page):
    """A program with a mistake is imported and shown with the error and its line, not refused."""
    p, _ = page
    p.upload("bad.dirt", b"dirtlathe 0.0.1\nsite s { units ft }\n")
    s = p.state()["site"]
    assert not s["ok"] and any(d["level"] == "error" and "line 2" in d["text"] for d in s["diagnostics"])
    p.upload("worse.dirt", b"dirtlathe 0.0.1\nsite {{{")
    assert p.state()["site"]["diagnostics"][0]["level"] == "error"


def test_a_grading_landxml_alone_is_planned_into_a_program(page):
    """Only a LandXML with both surfaces: the site has no program until the page asks for one to be planned."""
    p, _ = page
    xml = read("pad_north_design.xml").replace(b"</Surfaces>", read("pad_north_existing.xml").split(
        b"<Surfaces>")[1].split(b"</Surfaces>")[0] + b"</Surfaces>")
    site = p.upload("grading.xml", xml)[1]["site"]
    s = p.state()["site"]
    assert s["program"] is None and s["designs"] == ["grading.xml"]
    code, r = p.post("/api/plan", {"site": site, "design": "grading.xml"})
    assert code == 200, r
    s = p.state()["site"]
    assert s["program"] == "grading.dirt" and not [d for d in s["diagnostics"] if d["level"] == "error"]


def test_simulating_from_the_page(page):
    """Simulate runs the reference simulator here and shows its report and picture; the log follows it."""
    pytest.importorskip("matplotlib")
    p, _ = page
    p.upload("job.zip", zipped({f"job/{f}": read(f) for f in FILES}))
    assert p.state()["site"]["ok"]
    assert p.post("/api/simulate")[0] == 200
    assert p.post("/api/simulate")[1]["error"] == "a simulation is already running"
    t_end = time.time() + 120
    while p.state()["sim"]["state"] == "running" and time.time() < t_end:
        time.sleep(0.5)
    st = p.state()
    assert st["sim"]["state"] == "done" and st["sim"]["report"]["finished"]
    assert st["sim"]["report"]["true_ground"]["within_tolerance_pct"] > 95
    assert any("DONE" in line for _, line in st["log"])
    with urllib.request.urlopen(p.url + "simulation.png") as r:
        assert r.headers["Content-Type"] == "image/png" and r.read(8) == b"\x89PNG\r\n\x1a\n"
    last = st["log"][-1][0]
    with urllib.request.urlopen(p.url + f"api/state?after={last}") as r:
        assert json.loads(r.read())["log"] == []                   # only new lines are sent again


def test_nothing_runs_without_a_broker_for_real_machines(page):
    """Real machines need the site's own broker: with none answering the run is refused and nothing is started."""
    p, ws = page
    p.upload("job.zip", zipped({f: read(f) for f in FILES}))
    code, r = p.post("/api/start", {"mode": "real"})
    assert code == 400 and "no MQTT broker" in r["error"] and ws.kids.running() == []
    assert p.post("/api/start", {"mode": "fast"})[1]["error"] == "mode is simulated or real"


def test_a_simulated_site_runs_on_the_page_with_its_own_broker(tmp_path, mqtt_broker):
    """With no broker answering, a simulated site starts a private Mosquitto. The live map comes up, an e-stop and a
    delivery reach the broker, a second run is refused, and stopping ends every child process.
    """
    from dirtlathe.runtime.bus import Bus
    if not (shutil.which("mosquitto") or os.path.exists("/usr/sbin/mosquitto")):
        pytest.skip("needs the mosquitto broker")
    broker, mport = f"localhost:{free_port()}", free_port()
    with ui.serving(str(tmp_path / "sites"), broker, 0, mport) as (url, ws):
        p = Page(url)
        p.upload("job.zip", zipped({f: read(f) for f in FILES}))
        assert p.post("/api/start", {"mode": "simulated"}) == (200, {"ok": True})
        st = p.state()
        assert st["broker_up"] and st["mode"] == "simulated"
        assert set(st["running"]) == {"broker", "monitor", "site", "controller"}
        assert p.post("/api/start", {"mode": "simulated"})[1]["error"] == "a run is already going: stop it first"
        t_end = time.time() + 30
        while time.time() < t_end:
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{mport}/", timeout=2) as r:
                    assert b"dirtlathe" in r.read()
                break
            except OSError:
                time.sleep(0.5)
        else:
            pytest.fail("the live map never came up")
        bus = Bus(broker, "test-ui-watch").start(["dirtlathe/v0/pad_north/estop", "dirtlathe/v0/pad_north/stockpile"])
        try:
            time.sleep(0.5)
            assert p.post("/api/deliver", {"stockpile": "sp1", "volume": 4, "unit": "m3"})[0] == 200
            assert p.post("/api/estop")[0] == 200
            assert "no stockpile" in p.post("/api/deliver", {"stockpile": "nope", "volume": 1})[1]["error"]
            got: dict = {}
            t_end = time.time() + 10
            while len(got) < 2 and time.time() < t_end:
                got.update((t.rsplit("/", 1)[1], m) for t, m in bus.drain(0.2) if not (t.endswith("estop") and
                                                                                       not m["pressed"]))
            assert got["estop"]["pressed"] and got["stockpile"]["delivered"] == pytest.approx(4.0)
        finally:
            bus.stop()
        assert p.post("/api/estop", {"release": True})[0] == 200
        assert p.post("/api/stop")[0] == 200
        assert ws.kids.running() == [] and not p.state()["running"]
        assert any(f.startswith("orders-") for f in os.listdir(ws.folder("job")))   # the run was recorded
    del mqtt_broker


def test_stopping_kills_a_child_that_ignores_sigterm(tmp_path):
    """A child that does not end on SIGTERM is killed after the wait, and its log reader ends with it."""
    import sys
    kids = ui.Children()
    kids.start("stubborn", [sys.executable, "-c", "import signal, time; signal.signal(signal.SIGTERM, signal.SIG_IGN);"
                            " print('up', flush=True); time.sleep(60)"], str(tmp_path))
    t_end = time.time() + 10
    while not any("up" in ln for _, ln in kids.lines(0)) and time.time() < t_end:
        time.sleep(0.1)
    t0 = time.time()
    kids.stop(timeout=1.0)
    assert time.time() - t0 < 6 and kids.running() == []
    assert any("killed" in ln for _, ln in kids.lines(0))
    for i in range(ui.LOG_LINES + 50):
        kids.say("x", str(i))
    assert len(kids.lines(0)) == ui.LOG_LINES                       # the log never grows past its bound
    kids.say("x", "y" * 10 * ui.LINE_CHARS)
    assert len(kids.lines(0)[-1][1]) < ui.LINE_CHARS + 80 and "more characters" in kids.lines(0)[-1][1]


def test_schedule_files_and_stopping_work_from_the_page(page, mqtt_broker):
    """The page writes the planned schedule and offers each file for download (and only those files); Stop work
    sends the delay with its cause."""
    from dirtlathe.runtime.bus import Bus
    p, ws = page
    ws.broker = mqtt_broker
    p.upload("job.zip", zipped({f: read(f) for f in FILES}))
    assert p.post("/api/schedule")[0] == 200
    # Pressed again while the first is still being planned: refused. It used to start a second process, which took the
    # first one's place among the children, so the first ran on unseen and was not stopped with the rest.
    assert p.post("/api/schedule")[0] == 400
    t_end = time.time() + 120
    while not p.state()["site"]["schedule"] and time.time() < t_end:
        time.sleep(0.5)
    files = p.state()["site"]["schedule"]
    assert sorted(f.rsplit(".", 1)[1] for f in files) == ["csv", "ics", "json", "pdf", "xer", "xml"]
    assert all(f.startswith("plan/pad_north.") for f in files)
    with urllib.request.urlopen(p.url + "files/plan/pad_north.xer") as r:
        assert r.read().startswith(b"ERMHDR") and "attachment" in r.headers["Content-Disposition"]
    for bad in ("files/plan/../job.zip", "files/pad_north.dirt", "files/plan/.baseline-x.json"):
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(p.url + bad)
        e.value.close()
        assert e.value.code == 404
    bus = Bus(mqtt_broker, "test-ui-delay").start(["dirtlathe/v0/pad_north/delay", "dirtlathe/v0/pad_north/obstacle"])
    try:
        assert p.post("/api/delay", {"cause": "water", "note": "spring at 4 ft"})[0] == 200
        got = bus.drain(5.0)
        assert got and got[0][1]["cause"] == "water" and got[0][1]["note"] == "spring at 4 ft"
        assert "the cause is one of" in p.post("/api/delay", {"cause": "aliens"})[1]["error"]
        assert "dirtlathe obstacle" in p.post("/api/delay", {"cause": "rock"})[1]["error"]
        # A rock is reported, and the page says whether the work stops.
        code, r = p.post("/api/obstacle", {"kind": "rock", "size": "2 ft", "note": "geode"})
        assert code == 200 and "work: goes on" in r["verdict"]
        code, r = p.post("/api/obstacle", {"kind": "material", "cannotMove": True, "note": "dozer bogged"})
        assert code == 200 and "work: stops" in r["verdict"]
        got = bus.drain(3.0)
        assert [m["kind"] for _, m in got] == ["rock", "material"] and got[1][1]["movable"] is False
    finally:
        bus.stop()
    ws.kids.stop()
