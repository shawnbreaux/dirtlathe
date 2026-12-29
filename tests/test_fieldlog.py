"""What a day in the field leaves behind: lines with the time on them, the messages, and one folder of it all."""
from __future__ import annotations

import io
import json
import os
import pathlib
import re
import threading
import time

import pytest

from dirtlathe import __version__, fieldlog, wire
from dirtlathe.cli import main
from dirtlathe.runtime.bus import Bus


def test_every_line_gets_the_time_of_day():
    """Each line a bridge prints starts with the time, to the millisecond; a line written in pieces gets it once."""
    out = io.StringIO()
    s = fieldlog.Stamped(out)
    s.write("one\ntwo ")
    s.write("halves\n")
    lines = out.getvalue().splitlines()
    assert [re.sub(r"^\d\d:\d\d:\d\d\.\d{3} ", "", x) for x in lines] == ["one", "two halves"]
    assert all(re.match(r"\d\d:\d\d:\d\d\.\d{3} ", x) for x in lines)


def test_the_messages_of_a_site_are_written_as_they_arrive(mqtt_broker, tmp_path):
    """`record` writes each Wire message of the site with when it arrived, and nothing of another site. It needs no
    ground surfaces: `monitor --record` refused the program of a first drive, which has none."""
    out = tmp_path / "wire.jsonl"
    got: list[int] = []
    t = threading.Thread(target=lambda: got.append(fieldlog.record("yard", mqtt_broker, str(out), max_s=2.5)))
    t.start()
    pub = Bus(mqtt_broker, "sender").start([])
    try:
        end = time.time() + 2.0
        while time.time() < end:
            pub.pub(wire.topic("yard", None, "safety"), wire.safety("yard", 1, ts=time.time()))
            pub.pub(wire.topic("other", None, "safety"), wire.safety("other", 1, ts=time.time()))
            time.sleep(0.1)
    finally:
        pub.stop()
        t.join(10)
    rows = [json.loads(x) for x in out.read_text().splitlines()]
    assert rows and got == [len(rows)]
    assert {r["topic"] for r in rows} == {wire.topic("yard", None, "safety")}
    assert all(abs(r["at"] - time.time()) < 30 and r["payload"]["site"] == "yard" for r in rows)


def test_the_day_is_gathered_into_one_dated_folder(tmp_path, capsys):
    """`dirtlathe fieldlog` copies what it is given into a folder named for the date, says what was not there, and
    writes which dirtlathe, Python and packages made it."""
    (tmp_path / "bridge.log").write_text("12:00:00.000 dirtlathe: loader: connected\n")
    main(["fieldlog", str(tmp_path / "days"), str(tmp_path / "bridge.log"), str(tmp_path / "drive.log")])
    said = capsys.readouterr().out
    (day,) = os.listdir(tmp_path / "days")
    assert re.fullmatch(r"\d{4}-\d\d-\d\d_\d{6}", day) and "NOT THERE" in said and "drive.log" in said
    folder = tmp_path / "days" / day
    assert sorted(os.listdir(folder)) == ["bridge.log", "versions.txt"]
    versions = (folder / "versions.txt").read_text()
    assert versions.startswith(f"dirtlathe {__version__}\npython ") and "numpy==" in versions


def test_two_logs_of_one_name_are_both_kept(tmp_path):
    """The second machine's bridge.log used to replace the first's without a word."""
    for who in ("dz1", "dz2"):
        (tmp_path / who).mkdir()
        (tmp_path / who / "bridge.log").write_text(who)
    day = fieldlog.bundle(str(tmp_path / "days"), [str(tmp_path / w / "bridge.log") for w in ("dz1", "dz2")],
                          say=lambda s: None)
    assert sorted(p.read_text() for p in pathlib.Path(day).glob("*bridge.log")) == ["dz1", "dz2"]


def test_the_autopilots_settings_are_written_in_full(tmp_path, monkeypatch):
    """A sensor's number has seven digits. Written with six it named another sensor when it was loaded back."""
    have = {"COMPASS_DEV_ID": 3997954.0, "ATC_STR_RAT_P": 0.20000000298023224, "CRUISE_SPEED": 1.0}
    monkeypatch.setattr(fieldlog, "all_params", lambda url: have)
    path = tmp_path / "autopilot.param"
    assert fieldlog.write_params("x", str(path)) == 3
    assert path.read_text().splitlines()[1:] == ["COMPASS_DEV_ID,3997954", "ATC_STR_RAT_P,0.2", "CRUISE_SPEED,1"]


def test_the_autopilots_settings_are_read_whole():
    """With a port, every parameter the autopilot has is kept as it stands. It is asked for the list; nothing is set,
    and no heartbeat is sent that its watchdog could take for the bridge's."""
    pytest.importorskip("pymavlink")
    from conftest import free_port
    from test_safety import FakeRover

    import dirtlathe.runtime.mavlink  # noqa: F401  (it asks pymavlink for MAVLink 2 before the stand-in loads it)
    port = free_port()
    rover = FakeRover(port, 34.4459, -85.7197)
    rover.params.update(RELAY1_DEFAULT=0.0, FS_GCS_TIMEOUT=0.5)
    rover.start()
    try:
        before = dict(rover.params)
        got = fieldlog.all_params(f"udpin:127.0.0.1:{port}")
        assert got == pytest.approx(before) and rover.sets == [] and rover.params == before
        assert all(sysid != 254 for sysid, _ in rover.gcs_beats)
    finally:
        rover.running = False
        rover.join(5)
