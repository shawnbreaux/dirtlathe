"""Schedule files for project managers: what they hold, that the tools' own readers take them, and that a run keeps
them current through task starts and finishes and through every stoppage (`dirtlathe delay`, the e-stop, rules).
"""
from __future__ import annotations

import csv
import io
import json
import os
import shutil
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from conftest import EXAMPLES, wire_valid

from dirtlathe import schedule as sch
from dirtlathe import wire
from dirtlathe.broker import ACL
from dirtlathe.cli import load, main

T0 = 1796108400.0                     # 2026-12-01 07:00 UTC
NS = {"p": "http://schemas.microsoft.com/project"}


class FakeModel:
    """Just what `schedule.build` reads of a checked program."""
    def __init__(self):
        """Three tasks: cut, then fill after the cut is done, and rolling from when the cut starts."""
        self.site = {"name": "pad"}
        self.order = ["cut", "fill", "roll"]
        self.tasks = {"cut": {"op": "cut", "zone": "A", "after": []},
                      "fill": {"op": "fill", "zone": "C", "after": [{"task": "cut", "when": "done"}], "implied": True},
                      "roll": {"op": "compact", "zone": "C", "after": [{"task": "cut", "when": "start"}]}}


def sample() -> sch.Schedule:
    """A job two hours in: the cut done, the fill half done after a 30-minute cave-in stop, rolling under way, a rain
    rule on now."""
    stops = [sch.Stoppage("cave-in", T0 + 70 * 60, T0 + 100 * 60, "east wall sloughed, 3 yd"),
             sch.Stoppage("rule:rain", T0 + 115 * 60, None, "", "rule")]
    base = {"cut": (0.0, 60.0), "fill": (60.0, 120.0), "roll": (1.0, 125.0)}
    return sch.build(FakeModel(), T0, T0 + 120 * 60, {"cut": 0.0, "fill": 60.0, "roll": 1.0},
                     {"cut": 55.0, "fill": None, "roll": None}, {"fill": 0.5, "roll": 0.3}, base, stops, "stopped")


def test_tasks_keep_their_ids_and_forecasts_follow_the_measured_pace():
    """IDs come from names and never change; a clash moves on by one. The fill, half done after 60 minutes of which
    30 were stopped, is forecast 30 more minutes from now. A stoppage during a task is its Stop and Resume."""
    s = sample()
    t = {x.name: x for x in s.tasks}
    assert [x.uid for x in s.tasks] == [x.uid for x in sample().tasks]
    taken: set[int] = set()
    a = sch.task_uid("same", taken)
    assert sch.task_uid("same", taken) == a % (sch.STOPPAGE_UID0 - 1) + 1
    assert t["cut"].status == "Complete" and t["cut"].percent == 100
    assert t["fill"].preds == [(t["cut"].uid, "FS")] and t["roll"].preds == [(t["cut"].uid, "SS")]
    assert t["fill"].finish == pytest.approx(T0 + 150 * 60)            # 30 min worked for half: 30 min to go
    assert t["fill"].stop == T0 + 115 * 60 and t["fill"].resume is None and t["fill"].status == "Stopped"
    assert "cave-in" not in t["fill"].notes.lower() or "sloughed" in t["fill"].notes
    assert "Added by dirtlathe" in t["fill"].notes
    assert sch._stopped(s.stoppages, T0, T0 + 120 * 60) == 35 * 60
    assert sch._stopped([sch.Stoppage("a", 0, 10), sch.Stoppage("b", 5, 20)], 0, 30) == 20   # overlaps once


def test_ms_project_xml_holds_tasks_links_progress_and_stoppages():
    """MSPDI: a 24-hour calendar, the tasks with their baseline, actual dates, percent complete and links, and the
    stoppages under their own summary task."""
    root = ET.fromstring(sch.mspdi(sample()))
    tasks = root.findall("p:Tasks/p:Task", NS)
    names = [t.findtext("p:Name", namespaces=NS) for t in tasks]
    assert names[:4] == ["pad", "cut", "fill", "roll"] and names[4] == "Work stoppages"
    assert names[5].startswith("Stopped: Cave-in") and "sloughed" in names[5] and names[6] == "Stopped: Rule rain"
    fill = tasks[2]
    assert fill.findtext("p:PercentComplete", namespaces=NS) == "50"
    assert fill.findtext("p:ActualStart", namespaces=NS) is not None and fill.find("p:ActualFinish", NS) is None
    assert fill.findtext("p:Baseline/p:Finish", namespaces=NS) is not None
    assert fill.findtext("p:PredecessorLink/p:Type", namespaces=NS) == "1"                # finish to start
    assert tasks[3].findtext("p:PredecessorLink/p:Type", namespaces=NS) == "3"            # start to start
    assert tasks[5].findtext("p:OutlineLevel", namespaces=NS) == "2"
    assert root.findtext("p:MinutesPerDay", namespaces=NS) == "1440"


def test_p6_xer_csv_calendar_and_pdf(tmp_path):
    """XER has its tables and one row per activity; the CSV opens in Excel with a row per activity; the calendar
    file is valid iCalendar with every line folded under 76 bytes; the PDF is one a PDF reader opens."""
    s = sample()
    text = sch.xer(s)
    assert text.startswith("ERMHDR\t") and text.rstrip().endswith("%E")
    tables = [ln.split("\t")[1] for ln in text.splitlines() if ln.startswith("%T")]
    assert tables == ["CURRTYPE", "PREFER", "CALENDAR", "PROJECT", "PROJWBS", "TASK", "TASKPRED"]
    task_rows = [ln for ln in text.split("%T\tTASK\r\n")[1].split("%T")[0].splitlines() if ln.startswith("%R")]
    assert len(task_rows) == 5 and all(len(r.split("\t")) == 22 for r in task_rows)
    rows = list(csv.DictReader(io.StringIO(sch.to_csv(s).lstrip("﻿"))))
    assert [r["Type"] for r in rows] == ["Task"] * 3 + ["Stoppage"] * 2
    assert rows[3]["Cause"] == "cave-in" and rows[4]["Status"] == "In progress"
    cal = sch.ics(s)
    assert all(len(ln.encode()) <= 75 for ln in cal.split("\r\n"))
    unfolded = cal.replace("\r\n ", "")
    assert unfolded.count("BEGIN:VEVENT") == 5 and "CATEGORIES:STOPPAGE" in unfolded
    data = sch.pdf(s)
    assert data.startswith(b"%PDF-1.4") and data.rstrip().endswith(b"%%EOF")
    pypdf = pytest.importorskip("pypdf")
    page = pypdf.PdfReader(io.BytesIO(data)).pages[0].extract_text()
    assert "WORK STOPPED" in page and "Rule rain" in page and "fill" in page
    if shutil.which("qpdf"):                                          # the structure, checked by qpdf
        (tmp_path / "s.pdf").write_bytes(data)
        r = subprocess.run(["qpdf", "--check", str(tmp_path / "s.pdf")], capture_output=True, text=True)
        assert r.returncode == 0 and "No syntax or stream encoding errors" in r.stdout, r.stdout + r.stderr


def test_the_tools_readers_take_the_files(tmp_path):
    """MPXJ, the open-source reader of Microsoft Project and Primavera files (and the one several of the tools are
    built on), reads both files to the same tasks, dates, links and progress."""
    pytest.importorskip("mpxj")
    jpype = pytest.importorskip("jpype")
    if not shutil.which("java"):
        pytest.skip("needs Java")
    paths = sch.write_all(sample(), str(tmp_path), ("xml", "xer"))
    script = """
import json, sys, jpype, mpxj
jpype.startJVM()
from org.mpxj.reader import UniversalProjectReader
out = {}
for path in sys.argv[1:]:
    p = UniversalProjectReader().read(path)
    out[path[-3:]] = {str(t.getName()): {"pct": float(t.getPercentageComplete() or 0),
                       "astart": str(t.getActualStart()), "afinish": str(t.getActualFinish()),
                       "preds": sorted(str(r.getPredecessorTask().getName()) for r in t.getPredecessors())}
                      for t in p.getTasks()}
print(json.dumps(out))
"""
    r = subprocess.run(["python3", "-c", script, *paths], capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, r.stderr[-2000:]
    got = json.loads(r.stdout.strip().splitlines()[-1])
    del jpype
    for fmt in ("xml", "xer"):
        t = got[fmt]
        assert t["fill"]["pct"] == pytest.approx(50, abs=0.5) and t["fill"]["preds"] == ["cut"]
        assert t["cut"]["afinish"].startswith(time.strftime("%Y-%m-%dT%H:%M", time.localtime(T0 + 55 * 60)))
        assert t["roll"]["afinish"] == "None"
        assert any(n.startswith("Stopped: Cave-in") for n in t)


class _Bus:
    """A bus that keeps what is published."""
    def __init__(self):
        """Nothing yet."""
        self.out = []

    def pub(self, topic, msg, **k):
        """Keep it."""
        self.out.append((topic, msg))


def run_site(tmp_path, events: dict[float, list[tuple[str, dict]]], max_min=900.0, files=None,
             program: str = "pad_north.dirt", world=None):
    """The example site (or `program` in the same folder) run by the real controller against the simulated world,
    stepping time by hand (as test_runtime's loopback), with messages sent to the controller at the site minutes
    in `events`. Returns the controller, the orders sent, by minute, and whether it finished. `world`, a list,
    receives the simulated world."""
    from dirtlathe.runtime.bus import Clock
    from dirtlathe.runtime.controller import Controller
    from dirtlathe.runtime.world import World
    m = load(str(tmp_path / program))
    bus, clock = _Bus(), Clock(0, 60, T0)
    c = Controller(m, str(tmp_path), bus, clock, log=lambda s: None)
    w = World(m, str(tmp_path))
    if world is not None:
        world.append(w)
    p = next(iter(m.probes.values()))
    rate, sigma = p["rate"].to("min"), p["accuracy"].to(c.unit) / 2
    rng = np.random.default_rng(1)
    work: dict = {}
    orders: list[float] = []
    c.t, seq, last_scan, done = 0.0, 0, -1e9, False
    for n in c.machines:
        c.handle(f"dirtlathe/v0/s/{n}/connection", {"machine": n, "connectionState": "online"})
    pending = sorted(events.items())
    while c.t < max_min and not done:
        while pending and c.t >= pending[0][0]:
            for topic, msg in pending.pop(0)[1]:
                c.handle(topic, msg)
        for topic, msg in bus.out:
            if topic.endswith("/order"):
                wire_valid("order", msg)
                work[msg["machine"]] = (msg, c.t + 3.0)
                orders.append(c.t)
        bus.out.clear()
        for n in c.machines:
            seq += 1
            if n in work and c.t >= work[n][1]:
                o, ft = work.pop(n)
                w.apply(o)
                c.handle(f"dirtlathe/v0/s/{n}/state", wire.state("s", n, seq, o["orderId"], 0, 0, 0, False, 1.0,
                                                                 ts=clock.ts(ft)))
            else:
                oid = work[n][0]["orderId"] if n in work else None
                c.handle(f"dirtlathe/v0/s/{n}/state", wire.state("s", n, seq, oid, 0, 0, 0, False, 0.5,
                                                                 ts=clock.ts(c.t)))
            c.mstate[n]["seen"] = time.time()
        if c.t - last_scan >= rate:
            last_scan = c.t
            z = w.z + rng.normal(0, sigma, w.z.shape)
            c.handle("dirtlathe/v0/s/terrain", wire.terrain("s", "p", seq, (c.x0, c.y0), c.cell, (c.ny, c.nx),
                                                            data=wire.encode_heights(z), ts=clock.ts(c.t)))
        done = c.step()
        if files is not None:
            files.update(c)
        c.t += 0.25
    return c, orders, done


@pytest.fixture
def site(tmp_path):
    """A copy of the example site in a temporary folder."""
    for f in ("pad_north.dirt", "pad_north_design.xml", "pad_north_existing.xml"):
        shutil.copy(os.path.join(EXAMPLES, f), tmp_path)
    return tmp_path


def test_a_cave_in_stops_the_work_is_recorded_and_the_files_follow(site):
    """A `delay` message at minute 30 stops the planning: no order is sent until the resume at minute 60. The
    stoppage, with its cause and note, is in the status message while it lasts and in every file after. The run
    finishes; the files then show every task complete with its actual dates, against the baseline."""
    from dirtlathe.runtime.controller import StatusFiles
    out = site / "status"
    main(["schedule", str(site / "pad_north.dirt"), "-o", str(out), "--baseline-only"])    # cached: no child
    delay = wire.delay("pad_north", 1, "cave-in", "east wall sloughed", ts=T0 + 1800)
    wire_valid("delay", delay)
    events = {30.0: [("dirtlathe/v0/pad_north/delay", delay)],
              45.0: [("dirtlathe/v0/pad_north/safety", wire.safety("pad_north", 2, "heartbeat"))],
              60.0: [("dirtlathe/v0/pad_north/safety", wire.safety("pad_north", 3, "resume", "cleared"))]}
    seen: dict = {}

    class Watch(StatusFiles):
        """Status files that also note the controller's status at minute 40, during the stoppage."""
        def update(self, ctl, force=False):
            """As StatusFiles.update, and keep the status once."""
            if 40 <= ctl.t < 40.3:
                seen.update(ctl.status(), progress=ctl.task_progress())
            return super().update(ctl, force)

    files = Watch(str(out), str(site / "pad_north.dirt"), load(str(site / "pad_north.dirt")))
    assert files.child is None and files.baseline
    c, orders, done = run_site(site, events, files=files)
    files.write(c)
    files.close()
    assert done
    assert not [t for t in orders if 30.25 <= t < 60]                     # nothing ordered while stopped
    assert seen["stopped"] == [{"cause": "cave-in", "label": "Cave-in or slope failure",
                                "note": "east wall sloughed", "since": T0 + 30 * 60}]
    assert 0.05 < seen["progress"]["strip_A"] < 1 and seen["progress"]["finish_pad"] == 0     # measured, mid-job
    stops = [s for s in c.stoppages if s.source == "delay"]
    assert len(stops) == 1 and stops[0].end == T0 + 60 * 60
    doc = json.loads((out / "pad_north.json").read_text())
    assert doc["state"] == "finished" and doc["key"] == files.key
    assert all(t["status"] == "Complete" and t["baseline_finish"] for t in doc["tasks"])
    first = min(doc["tasks"], key=lambda t: t["actual_start"])
    assert first["stop"] == T0 + 1800 and first["resume"] == T0 + 3600 and "east wall" in first["notes"]
    rows = list(csv.DictReader(io.StringIO((out / "pad_north.csv").read_text(encoding="utf-8-sig"))))
    assert any(r["Cause"] == "cave-in" and r["Status"] == "Complete" for r in rows)
    for f in ("xml", "xer", "ics", "pdf"):
        assert (out / f"pad_north.{f}").stat().st_size > 500
    assert not list(out.glob("*.part"))


def test_the_e_stop_and_rules_are_stoppages_and_a_restart_keeps_the_record(site):
    """A site e-stop is a stoppage from press to release. A controller that restarts mid-job and writes the same
    folder keeps the earlier run's actual starts and stoppages."""
    from dirtlathe.runtime.controller import StatusFiles
    out = site / "status"
    main(["schedule", str(site / "pad_north.dirt"), "-o", str(out), "--baseline-only"])
    m = load(str(site / "pad_north.dirt"))
    events = {20.0: [("dirtlathe/v0/pad_north/estop", wire.estop("pad_north", 1, True, "radio"))],
              25.0: [("dirtlathe/v0/pad_north/estop", wire.estop("pad_north", 2, False))]}
    files = StatusFiles(str(out), str(site / "pad_north.dirt"), m)
    c, _, _ = run_site(site, events, max_min=40.0, files=files)
    files.write(c)
    first = json.loads((out / "pad_north.json").read_text())
    assert [(s["cause"], s["note"]) for s in first["stoppages"]] == [("e-stop", "radio")]
    started = {t["name"]: t["actual_start"] for t in first["tasks"] if t["actual_start"]}
    assert started
    # A new controller, whose clock starts later: the record of the first run is kept.
    files2 = StatusFiles(str(out), str(site / "pad_north.dirt"), load(str(site / "pad_north.dirt")))
    c2, _, _ = run_site(site, {}, max_min=5.0, files=None)
    c2.start_epoch = T0 + 3600
    files2.write(c2)
    again = json.loads((out / "pad_north.json").read_text())
    assert [s["cause"] for s in again["stoppages"]] == ["e-stop"]
    assert {t["name"]: t["actual_start"] for t in again["tasks"] if t["name"] in started} == started


def test_a_missing_baseline_is_made_in_a_child_process(site):
    """With no cached baseline, the status files start a child process for it, and use it once it is done."""
    from dirtlathe.runtime.controller import StatusFiles
    out = site / "status"
    files = StatusFiles(str(out), str(site / "pad_north.dirt"), load(str(site / "pad_north.dirt")))
    try:
        assert files.child is not None and files.baseline is None
        files.child.wait(120)
        c, _, _ = run_site(site, {}, max_min=2.0)
        assert files.update(c)
        assert files.child is None and files.baseline and "strip_A" in files.baseline
    finally:
        files.close()


def test_a_baseline_child_that_will_not_end_is_killed(monkeypatch):
    """The baseline's child process is asked to end when the controller stops. One that takes no notice (deep in a
    long calculation, or hung) used to be waited for without limit, so the controller never finished stopping.
    Now it is killed after a few seconds and collected: nothing is left running, and nothing is left as a zombie."""
    import signal
    import subprocess
    import sys
    import time

    from dirtlathe.runtime import controller as rc
    monkeypatch.setattr(rc, "CHILD_EXIT_S", 0.5)
    deaf = ("import signal, time; signal.signal(signal.SIGTERM, signal.SIG_IGN); print('deaf', flush=True); "
            "time.sleep(120)")
    child = subprocess.Popen([sys.executable, "-c", deaf], stdout=subprocess.PIPE, stdin=subprocess.DEVNULL)
    try:
        with child.stdout as out:                            # closed here: the test must leave no file open
            assert out.readline().strip() == b"deaf"         # from now on it ignores being asked
        files = rc.StatusFiles.__new__(rc.StatusFiles)       # only its child matters here, not its folder
        files.child = child
        t0 = time.monotonic()
        files.close()
        assert time.monotonic() - t0 < 5.0
        assert files.child is None and child.poll() == -signal.SIGKILL       # killed, and collected
        files.close()                                        # closing again does nothing
    finally:
        if child.poll() is None:                             # the test failed before the child was dealt with
            child.kill()
            child.wait()


def test_the_planned_schedule_and_the_run_share_ids(site, capsys):
    """`dirtlathe schedule` writes the plan before the job, with the IDs a run will use, so a tool that imported
    the plan updates the same activities."""
    out = site / "plan"
    main(["schedule", str(site / "pad_north.dirt"), "-o", str(out), "--start", "2026-12-07 07:00", "--json"])
    r = json.loads(capsys.readouterr().out)
    assert r["tasks"] == 4 and r["start"] == "2026-12-07T07:00:00" and len(r["files"]) == 6
    plan = json.loads((out / "pad_north.json").read_text())
    taken: set[int] = set()
    want = {n: sch.task_uid(n, taken) for n in load(str(site / "pad_north.dirt")).order}
    assert {t["name"]: t["uid"] for t in plan["tasks"]} == want
    assert all(t["status"] == "Not started" and t["baseline_start"] is not None for t in plan["tasks"])


def test_dirtlathe_delay_stops_the_site_and_resume_clears_it(site, mqtt_broker, capsys):
    """`dirtlathe delay` sends a site stop and a retained delay record; a bad cause sends nothing. A site-wide
    `dirtlathe resume` sends the resume and clears the record. Only the supervisor may send a delay."""
    from dirtlathe.runtime.bus import Bus
    prog = str(site / "pad_north.dirt")
    with pytest.raises(SystemExit, match="the cause is one of"):
        main(["delay", prog, "earthquake", "--broker", mqtt_broker])
    main(["delay", prog, "utility", "--note", "gas line at 3 ft", "--broker", mqtt_broker, "--json"])
    assert json.loads(capsys.readouterr().out)["stopped"] == "Utility found or struck"
    bus = Bus(mqtt_broker, "test-delay").start(["dirtlathe/v0/pad_north/delay"])
    try:
        got = bus.drain(3.0)
        assert got and got[0][1]["cause"] == "utility" and got[0][1]["note"] == "gas line at 3 ft"
        wire_valid("delay", got[0][1])
    finally:
        bus.stop()
    main(["resume", prog, "--broker", mqtt_broker])
    late = Bus(mqtt_broker, "test-delay-late").start(["dirtlathe/v0/pad_north/delay"])
    try:
        assert not late.drain(0.8)                                     # the record was cleared
    finally:
        late.stop()
    users = ACL.split("\nuser ")
    assert [u.split("\n", 1)[0] for u in users if "topic write dirtlathe/v0/+/delay" in u] == ["supervisor"]


class _FullDisk:
    """A file on a full disk: nothing can be written to it."""
    closed = False

    def write(self, s):
        """No room."""
        raise OSError(28, "No space left on device")

    def flush(self):
        """Nothing was kept, so nothing is flushed."""

    def close(self):
        """What it still held does not fit either."""
        self.closed = True
        raise OSError(28, "No space left on device")


def test_a_record_that_cannot_be_written_does_not_keep_a_stop_from_being_sent(site):
    """The controller's record file is on a full disk. A rule's stop goes out all the same, and so does the next
    message; the record is closed and that is said once. It used to be written first: the write failed, the stop was
    never sent and the controller ended, so the machines stopped only when its heartbeat ran out."""
    from dirtlathe.runtime.bus import Clock
    from dirtlathe.runtime.controller import Controller
    said: list[str] = []
    bus = _Bus()
    c = Controller(load(str(site / "pad_north.dirt")), str(site), bus, Clock(0, 60, T0), log=said.append)
    full = c.record = _FullDisk()
    stop = wire.instant_action("pad_north", "dz1", 1, "stop", "a person is near", ts=T0)
    c.emit(wire.topic("pad_north", "dz1", "instantAction"), stop)
    assert bus.out == [(wire.topic("pad_north", "dz1", "instantAction"), stop)]
    assert c.record is None and full.closed
    assert len(said) == 1 and "RECORD FILE CANNOT BE WRITTEN" in said[0] and "still sent" in said[0]
    c.emit(wire.topic("pad_north", "dz1", "instantAction"), stop)                 # and it goes on, without a record
    assert len(bus.out) == 2 and len(said) == 1


def test_a_log_that_cannot_be_printed_does_not_end_the_controller(monkeypatch):
    """The controller's output goes to a file on a full disk, or to a pipe nobody reads any more. Every line it logs
    used to raise there and end it. It runs to its end, and the report still has the lines."""
    import sys
    import types

    from dirtlathe.runtime import controller as rc
    example = os.path.join(EXAMPLES, "pad_north.dirt")
    wire_ = types.SimpleNamespace(stop=lambda: None, pub=lambda *a, **k: None, drain=lambda *a: [], pushback=[])
    wire_.start = lambda *a: wire_
    monkeypatch.setattr(rc, "Bus", lambda *a, **k: wire_)
    monkeypatch.setattr(sys, "stdout", _FullDisk())
    rep = rc.run_controller(load(example), EXAMPLES, "x", wait_for_clock=False, max_minutes=0.0)
    assert rep["log_lines"] >= 1 and any("time limit reached" in ln for ln in rep["log"])


def test_schedule_files_that_cannot_be_written_end_nothing(site, monkeypatch):
    """A save of the schedule files fails (the disk is full). `update` does not raise, as it used to, into the loop
    that sends the heartbeat: the failure is kept, told of once, and the next save is tried again."""
    from dirtlathe.runtime.controller import StatusFiles
    out = site / "status"
    main(["schedule", str(site / "pad_north.dirt"), "-o", str(out), "--baseline-only"])    # cached: no child
    c, _, _ = run_site(site, {}, max_min=2.0)
    files = StatusFiles(str(out), str(site / "pad_north.dirt"), load(str(site / "pad_north.dirt")))
    try:
        real = sch.write_all
        monkeypatch.setattr(sch, "write_all", lambda *a, **k: (_ for _ in ()).throw(OSError(28, "No space left")))
        assert files.update(c, force=True)
        assert "No space left" in (files.failure() or "") and files.failure() is None
        with pytest.raises(OSError):
            files.write(c)                                   # asked for outright, it still says so
        monkeypatch.setattr(sch, "write_all", real)
        assert files.update(c, force=True) and files.failure() is None
        assert json.loads((out / "pad_north.json").read_text())["key"] == files.key
    finally:
        files.close()


def test_schedule_files_are_saved_in_the_background_in_order(site, monkeypatch):
    """With `background` a save is made by a thread of its own: `update` returns at once while a save takes its time
    (it used to hold the heartbeat loop for as long). Of the saves asked for meanwhile only the newest is made, after
    the one under way, and the last word at the end of the run is never followed by an older one. A save that fails
    there is told of and the thread goes on. `close` ends the thread."""
    import threading

    from dirtlathe.runtime.controller import StatusFiles
    out = site / "status"
    main(["schedule", str(site / "pad_north.dirt"), "-o", str(out), "--baseline-only"])
    c, _, _ = run_site(site, {}, max_min=2.0)
    files = StatusFiles(str(out), str(site / "pad_north.dirt"), load(str(site / "pad_north.dirt")), background=True)
    real, under_way, go, written = sch.write_all, threading.Event(), threading.Event(), []

    def slow(s, folder, *a, **k):
        """A save that waits to be let go, and notes the data date of what it writes."""
        under_way.set()
        assert go.wait(20)
        written.append(s.data_date)
        return real(s, folder, *a, **k)
    monkeypatch.setattr(sch, "write_all", slow)
    try:
        nows = []
        for k in range(4):                                   # four saves asked for, a second of site time apart
            c.t = 2.0 + k / 60
            nows.append(c.ts())
            t0 = time.monotonic()
            assert files.update(c, force=True)
            assert time.monotonic() - t0 < 0.5               # none of them waits for the disk
            if k == 0:
                assert under_way.wait(20)                    # the first is being written while the others come
        go.set()
        end = time.monotonic() + 20
        while len(written) < 2 and time.monotonic() < end:
            time.sleep(0.01)
        time.sleep(0.2)
        assert written == [nows[0], nows[3]]                 # the one under way, then only the newest
        assert json.loads((out / "pad_north.json").read_text())["data_date"] == pytest.approx(nows[3])
        # The last word, on the caller's thread, while the thread has an older one in hand: the older one is dropped.
        go.clear()
        under_way.clear()
        c.t = 3.0
        older = files.snapshot(c)
        c.t = 4.0
        monkeypatch.setattr(sch, "write_all", real)
        files.write(c)
        files._save(older)
        assert json.loads((out / "pad_north.json").read_text())["data_date"] == pytest.approx(c.ts())
        monkeypatch.setattr(sch, "write_all", lambda *a, **k: (_ for _ in ()).throw(OSError(28, "No space left")))
        c.t = 5.0
        assert files.update(c, force=True)
        end, why = time.monotonic() + 20, None
        while why is None and time.monotonic() < end:
            why = files.failure()
            time.sleep(0.01)
        assert why is not None and "No space left" in why and files.saver.is_alive()
        # The last word of a run goes the same way and is waited for, but not for ever: with a save stuck on a dead
        # disk it gives up, where it used to wait without limit and keep the controller from closing its connection.
        monkeypatch.setattr(sch, "write_all", real)
        c.t = 6.0
        assert files.last(c) is True
        assert json.loads((out / "pad_north.json").read_text())["data_date"] == pytest.approx(c.ts())
        go.clear()
        monkeypatch.setattr(sch, "write_all", slow)
        c.t = 7.0
        t0 = time.monotonic()
        assert files.last(c, timeout=0.5) is False and time.monotonic() - t0 < 3
    finally:
        go.set()
        saver = files.saver
        files.close()
    assert saver is not None and not saver.is_alive() and files.saver is None


def test_a_malformed_message_is_survived_when_saying_so_cannot_be_printed(monkeypatch):
    """A malformed message is reported and skipped. With the output on a full disk the report itself failed, and
    ended the program after all."""
    import sys

    from dirtlathe.runtime.bus import tolerant
    monkeypatch.setattr(sys, "stderr", _FullDisk())
    with tolerant("t/x"):
        raise KeyError("missing")
