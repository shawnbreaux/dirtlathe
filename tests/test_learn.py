"""The record of every session, which may never hold up the program it copies, and what `dirtlathe learn` makes of
it."""
from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import threading
import time

import pytest
from conftest import EXAMPLES, MINI

from dirtlathe import __version__, session
from dirtlathe.cli import main
from dirtlathe.learn import learn, masked, masked_data

DRIVE = os.path.join(EXAMPLES, "field", "first_drive.dirt")


@pytest.fixture
def kept(tmp_path, monkeypatch):
    """A folder of this test's own for the records."""
    folder = tmp_path / "sessions"
    monkeypatch.setenv("DIRTLATHE_SESSIONS", str(folder))
    return folder


def rows(folder) -> list[dict]:
    """The rows of the only record in `folder`."""
    (path,) = folder.iterdir()
    return [json.loads(x) for x in path.read_text().splitlines()]


# -- the record ------------------------------------------------------------------------------------------------
def test_a_command_leaves_a_record_and_prints_as_before(kept, capsys):
    """What was asked, with which version and program, what was printed, and how it ended."""
    main(["check", DRIVE])
    said = capsys.readouterr()
    first, *lines, last = rows(kept)
    assert said.err == "" and [x["out"] for x in lines] == said.out.splitlines()
    assert (first["cmd"], first["argv"], first["version"]) == ("check", ["check", DRIVE], __version__)
    assert first["program"].startswith("dirtlathe 0.0.2")
    assert last["session"] == "end" and last["status"] == 0 and last["dropped"] == 0
    assert all(session.NAME.fullmatch(p.name) for p in kept.iterdir())
    if os.name == "posix":
        assert kept.stat().st_mode & 0o077 == 0 and next(kept.iterdir()).stat().st_mode & 0o077 == 0


def test_it_can_be_switched_off(tmp_path, monkeypatch, capsys):
    """`DIRTLATHE_SESSIONS=off` keeps nothing, and starts no thread."""
    monkeypatch.setenv("DIRTLATHE_SESSIONS", "off")
    monkeypatch.setattr(session, "Session", None)          # would fail if it were used
    main(["check", DRIVE])
    assert "ok" in capsys.readouterr().out


def test_every_way_of_ending_is_recorded_and_goes_on(kept):
    """An error, a crash, Ctrl-C and an exit code end the command as they did, and the record says which it was."""
    for ending, status in ((SystemExit("no such port"), 1), (SystemExit(143), 143),
                           (KeyboardInterrupt(), "interrupted"),
                           (ZeroDivisionError("x"), "crashed")):
        with pytest.raises(type(ending)), session.recording("drive", ["drive", "mqtts://me:secret@site"]):
            raise ending
        text = next(kept.iterdir()).read_text()
        last = rows(kept)[-1]
        assert last["status"] == status and "secret" not in text
        assert ("ZeroDivisionError" in last.get("trace", "")) == (status == "crashed")
        next(kept.iterdir()).unlink()


def test_a_disk_that_hangs_holds_up_nothing(kept, monkeypatch, capsys):
    """The bridge prints from the loop that stops the machine. With a disk that never answers, printing costs nothing
    more, memory stays limited, and the command's end is delayed by `CLOSE_S` at most."""
    hung = threading.Event()
    monkeypatch.setattr(session.Session, "_open", lambda self: hung.wait(30))
    try:
        began = time.monotonic()
        slowest = 0.0
        with session.recording("mavlink", ["mavlink"]):
            s = session._current
            for _ in range(session.MAX_QUEUED * 2):
                t = time.monotonic()
                print("x")
                slowest = max(slowest, time.monotonic() - t)
            assert s._queue.qsize() == session.MAX_QUEUED and s.dropped > 0
            printed = time.monotonic() - began
        closing = time.monotonic() - began - printed
        assert slowest < 0.25 and session.CLOSE_S <= closing < session.CLOSE_S + 0.5
        assert "not complete" in capsys.readouterr().err
    finally:
        hung.set()
        s._thread.join(5)


def test_a_disk_that_refuses_ends_the_record_and_not_the_command(tmp_path, monkeypatch, capsys):
    """A folder that cannot be made (a full disk, no rights) costs the record, and is said once at the end."""
    (tmp_path / "file").write_text("")
    monkeypatch.setenv("DIRTLATHE_SESSIONS", str(tmp_path / "file" / "sessions"))
    main(["check", DRIVE])
    said = capsys.readouterr()
    assert "ok" in said.out and said.err.count("not complete") == 1


@pytest.mark.skipif(not os.path.exists("/dev/full"), reason="needs /dev/full")
def test_a_full_disk_ends_the_record_and_not_the_command(kept, monkeypatch, capsys):
    """Every write refused with "no space left", as a full disk does."""
    really = os.open
    monkeypatch.setattr(session.os, "open", lambda *_a, **_k: really("/dev/full", os.O_WRONLY))
    main(["check", DRIVE])
    monkeypatch.undo()
    said = capsys.readouterr()
    assert "ok" in said.out and "No space left" in said.err


@pytest.mark.parametrize("limit", [5_000, 4_464, 3_968])
def test_a_long_session_keeps_its_newest_part_and_the_folder_its_newest_records(kept, monkeypatch, limit):
    """Neither a session of days nor a thousand of them fills the disk; what is no record is never removed."""
    monkeypatch.setattr(session, "MAX_FILE", limit)
    monkeypatch.setattr(session, "MAX_FOLDER", 20_000)
    kept.mkdir()
    (kept / "notes.txt").write_text("y" * 50_000)
    old = kept / "20200101T000000Z_drive_1.session.jsonl"
    old.write_text("x" * 30_000)
    os.utime(old, (1, 1))
    with session.recording("run", ["run"]):
        for i in range(1000):
            print(f"line {i}")
    names = sorted(p.name for p in kept.iterdir())
    assert "notes.txt" in names and old.name not in names and len(names) == 3
    assert all(p.stat().st_size < 6_000 for p in kept.iterdir() if p.name != "notes.txt")
    older, newer = (next(p.read_text() for p in kept.iterdir() if p != old and p.name.startswith("2")
                         and (".old." in p.name) == half) for half in (True, False))
    # Each half says what the session is. The last lines are in the newer half, unless it was begun for the very end.
    assert all('"session":"start"' in text for text in (older, newer))
    assert '"line 999"' in older + newer and '"line 0"' not in older + newer and '"status":0' in newer


def test_a_killed_program_leaves_what_it_said(kept, tmp_path):
    """`kill -9` is a line of the checklist: the lines before it are there, the end is not, and `learn` says so."""
    p = subprocess.Popen([sys.executable, "-c", "import time\nfrom dirtlathe.session import recording\n"
                          "with recording('mavlink', ['mavlink']):\n    print('kill relay 0 on', flush=True)\n"
                          "    time.sleep(60)"], stdout=subprocess.PIPE, text=True)
    try:
        assert p.stdout.readline() == "kill relay 0 on\n"
        end = time.time() + 10
        while time.time() < end and not any("kill relay" in f.read_text() for f in kept.glob("*")):
            time.sleep(0.05)
    finally:
        p.send_signal(signal.SIGKILL)
        p.wait(5)
        p.stdout.close()
    assert rows(kept)[-1]["out"] == "kill relay 0 on"
    day = learn(str(tmp_path / "runs"), [])
    assert [r["key"] for r in findings(day)] == ["no-end: mavlink"]


# -- what is learned from it -----------------------------------------------------------------------------------
def findings(day: str) -> list[dict]:
    """The findings of a run's folder."""
    with open(os.path.join(day, "findings.json"), encoding="utf-8") as f:
        return json.load(f)["findings"]


def state(at: float, status: str = "ok", fix: str = "rtk-fixed", code: str | None = None) -> dict:
    """One report of a machine, as `dirtlathe record` writes it."""
    return {"at": at, "topic": "dirtlathe/v0/yard/loader/state",
            "payload": {"safetyState": status, "gnss": {"fix": fix}, "errors": [{"code": code}] if code else []}}


def beat(at: float, command: str = "heartbeat", **more) -> dict:
    """One message of the controller's safety topic."""
    return {"at": at, "topic": "dirtlathe/v0/yard/safety", "payload": {"command": command, **more}}


def test_a_run_is_gathered_and_reported(kept, tmp_path, capsys):
    """Silences, stops, lost fixes, slow and unmeasured stops and errors are found, each with its file and line; the
    same stop in two files counts once; and a video is kept but not read."""
    wire = [beat(100.0), state(100.0), beat(100.5), state(100.9), beat(102.0), state(103.0, fix="rtk-float"),
            state(103.2, "stopped", "rtk-float", "gnssDegraded"), state(103.4, "stopped", "rtk-float", "gnssDegraded"),
            beat(102.4, "stop", reason="safety"),
            {"at": 104.0, "topic": "dirtlathe/v0/yard/estop", "payload": {"pressed": True, "reason": "test"}}]
    (tmp_path / "wire.jsonl").write_text("".join(json.dumps(r) + "\n" for r in wire) + '{"at": 105, "top')
    slow = {"stop": "RC kill", "when": "2026-12-24T10:00:00", "ok": False, "rest_s": 2.6, "distance_m": 1.4,
            "why": "over the limit of 2 s"}
    lost = {"stop": "estop", "when": "2026-12-24T10:05:00", "ok": None, "why": "measure by hand"}
    (tmp_path / "stops.jsonl").write_text(json.dumps(slow) + "\n" + json.dumps(lost) + "\n")
    (tmp_path / "run.mp4").write_bytes(b"\0\1\2\xff" * 2000)
    with session.recording("stoptime", ["stoptime"]):
        session.note("stop", slow)
    bad = tmp_path / "bad.dirt"
    bad.write_text(MINI.replace("rate 10 min", "rate 10 ft"))
    with pytest.raises(SystemExit):
        main(["check", str(bad)])
    main(["learn", str(tmp_path / "runs"), *(str(tmp_path / n) for n in ("wire.jsonl", "stops.jsonl", "run.mp4", "no")),
          "--label", "run 3: RC kill"])
    said = capsys.readouterr().out
    (day,) = (tmp_path / "runs").iterdir()
    assert day.name.endswith("-run-3-RC-kill") and "NOT THERE" in said
    got = {r["key"]: r for r in findings(str(day))}
    assert set(got) == {"stop-not-ok: RC kill", "stop-unmeasured: estop", "error: check", "beat-gap: controller",
                        "state-gap: loader", "fix-lost: loader", "machine-stopped: loader: gnssDegraded",
                        "stop-command: safety", "estop: test", "unreadable: wire.jsonl"}
    assert all(r["count"] == 1 for r in got.values())
    assert got["state-gap: loader"]["where"] == "wire.jsonl line 6" and "2.1 s" in got["state-gap: loader"]["what"]
    assert next(iter(got)) == "stop-not-ok: RC kill"        # the gravest first
    assert (day / "raw" / "run.mp4").stat().st_size == 8000
    assert sorted(p.name for p in (day / "share").iterdir()) == ["report.md", "sessions.jsonl", "stops.jsonl",
                                                                 "wire.jsonl"]
    assert f'"where":"{got["error: check"]["where"]}"' in (day / "share" / "sessions.jsonl").read_text()
    text = (day / "share" / "report.md").read_text()
    assert "run.mp4" in text and "over the limit of 2 s" in text and "Whether the engine died" in text


def test_the_next_run_says_what_was_seen_before(kept, tmp_path):
    """That is how runs add up: a finding says how many earlier runs had it."""
    stops = tmp_path / "stops.jsonl"
    stops.write_text(json.dumps({"stop": "estop", "when": "1", "ok": False, "why": "slow"}) + "\n")
    runs = str(tmp_path / "runs")
    first = learn(runs, [str(stops)], "one")
    second = learn(runs, [str(stops)], "two")
    texts = [open(os.path.join(d, "share", "report.md"), encoding="utf-8").read() for d in (first, second)]  # noqa: SIM115
    assert "earlier" not in texts[0] and f"in 1 earlier (last {__version__})" in texts[1]


def test_the_other_computers_folder_is_taken_in_once(kept, tmp_path):
    """The Pi's folder is given to `learn` on the laptop: its raw files are used, its report is not read as a log, and
    a session that both have is one session."""
    main(["check", DRIVE])
    (tmp_path / "bridge.log").write_text("from the Pi\n")
    pi = learn(str(tmp_path / "pi"), [str(tmp_path / "bridge.log")])
    (tmp_path / "bridge.log").write_text("from here\n")
    day = learn(str(tmp_path / "runs"), [pi, str(tmp_path / "bridge.log")])
    raw = os.listdir(os.path.join(day, "raw"))
    assert {"bridge.log", "2-bridge.log", "versions.txt", "versions-here.txt"} <= set(raw) and "report.md" not in raw
    assert sum(n.endswith(".session.jsonl") for n in raw) == 1


def test_what_is_shared_does_not_say_where_the_site_is(kept, tmp_path, capsys):
    """Coordinates, home folders and passwords are out of `share/` and still in `raw/`; site numbers stay."""
    with session.recording("mavlink", ["mavlink", "/Users/pat/a.dirt", "--origin", "34.4459,-85.7197"]):
        print("position 34.4459123 -85.7197456, error 0.0123456, at 12.3,45.6")
    day = learn(str(tmp_path / "runs"), [])
    capsys.readouterr()

    def everything(part: str) -> str:
        """All the text of one half of the folder."""
        at = os.path.join(day, part)
        return "".join(open(os.path.join(at, n), encoding="utf-8").read() for n in os.listdir(at))
    shared, raw = everything("share"), everything("raw")
    assert "34.4459" in raw and "pat" in raw
    assert not any(x in shared for x in ("34.4459", "85.7197", "/Users/pat"))
    assert "0.0123456" in shared and "12.3,45.6" in shared
    assert masked("--origin 34.4,-85.7 mqtts://u:pw@h") == "--origin [place] mqtts://u:***@h"
    assert masked_data({"lat": 34, "x": 12.345, "deep": [34.4459123]}) == {"lat": "[place]", "x": 12.345,
                                                                           "deep": ["[place]"]}


def test_learning_changes_nothing_but_its_own_folder(kept, tmp_path):
    """No program, setting or record is altered by it."""
    main(["check", DRIVE])
    before = {p: p.read_bytes() for p in kept.iterdir()}
    program = open(DRIVE, "rb").read()                  # noqa: SIM115
    learn(str(tmp_path / "runs"), [DRIVE])
    assert {p: p.read_bytes() for p in kept.iterdir()} == before and open(DRIVE, "rb").read() == program  # noqa: SIM115
    assert sorted(os.listdir(tmp_path)) == ["runs", "sessions"]


def test_a_damaged_record_is_no_reason_to_give_up(kept, tmp_path):
    """Files from a machine that lost its power can hold anything. The report is still made, of what can be read."""
    kept.mkdir()
    (kept / "20261224T100000Z_run_1.session.jsonl").write_text('{"session":"start","cmd":"run","at":"noon"}\n')
    (kept / "20261224T100001Z_run_2.session.jsonl").write_text(
        '{"session":"start","cmd":"run","at":1e300}\n{"note":"stop","data":{"stop":["x"],"when":{},"ok":false}}\n')
    odd = [state(100.0), state(1e300), {**state(1e301), "payload": {"errors": 5, "gnss": 3, "safetyState": "stopped"}},
           beat(float("nan")), {**beat(1.0), "topic": 7}]
    (tmp_path / "wire.jsonl").write_text("".join(json.dumps(r) + "\n" for r in odd))
    day = learn(str(tmp_path / "runs"), [str(tmp_path / "wire.jsonl")])
    assert "machine-stopped: loader: no reason" in {r["key"] for r in findings(day)}


def test_a_folder_named_like_a_record_is_left_as_it_is(tmp_path, monkeypatch):
    """Only the end of the path is changed when a long record is halved."""
    where = tmp_path / "a.session.jsonl"
    monkeypatch.setenv("DIRTLATHE_SESSIONS", str(where))
    monkeypatch.setattr(session, "MAX_FILE", 2_000)
    with session.recording("run", ["run"]):
        for i in range(200):
            print(f"line {i}")
    assert sorted(".old." in p.name for p in where.iterdir()) == [False, True]
