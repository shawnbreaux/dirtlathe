"""Compaction: the zone's own target can be reached, and a density test holds the work to what was measured."""
import contextlib
import json

import pytest
from conftest import EXAMPLE, EXAMPLES, wire_valid

from dirtlathe import wire
from dirtlathe.broker import ACL
from dirtlathe.checker import check, has_errors
from dirtlathe.cli import load, main
from dirtlathe.density import MAX_TESTS, Tests
from dirtlathe.parser import parse
from dirtlathe.sim import Events, Sim


def example(change=("", "")):
    """The pad example with one piece of its text changed."""
    with open(EXAMPLE, encoding="utf-8") as f:
        src = f.read()
    assert change[0] in src
    model, diags = check(parse(src.replace(*change)))
    assert not has_errors(diags), [d.msg for d in diags]
    return model


@pytest.mark.parametrize("percent", ["90 %", "98 %", "100 %"])
def test_a_job_with_another_compaction_than_95_percent_is_finished(percent):
    """The rolled zone used to read 95 % at most: a job at 98 % rolled to the end of the simulation and never ended."""
    s = Sim(example(("95 %", percent)), EXAMPLES, log=lambda _: None, events=Events.none())
    assert s.run()["finished"]


def test_tests_hold_the_zone_back_and_never_push_it():
    """A failed test counts until one at the same spot passes; a passed one never makes it more than it is."""
    t = Tests(0.95, unit_m=0.3048)
    assert t.cap() == float("inf") and t.failing == []
    assert t.add(0.97) and t.cap() == float("inf")
    assert not t.add(0.91, (100.0, 50.0)) and t.cap() == 0.91
    assert not t.add(0.93, (20.0, 20.0)) and t.cap() == 0.91
    assert t.add(0.96) and t.cap() == 0.91                              # somewhere, not said where: clears nothing
    assert t.add(0.96, (140.0, 50.0)) and t.cap() == 0.91               # 40 ft away
    assert t.add(0.95, (104.0, 53.0)) and t.cap() == 0.93               # 5 ft away
    assert t.add(0.99, (20.0, 20.0)) and t.cap() == float("inf")
    assert not t.add(0.80) and t.cap() == 0.80
    gone = t.strike()                                                   # it was the wrong zone
    assert gone is not None and gone.share == 0.80 and t.cap() == float("inf")
    assert t.summary() == {"target": 95.0, "tests": 7, "passed": 5, "failing": 0, "need": 0, "lowest": 91.0}
    for bad in (0.0, 95.0, float("nan"), float("inf")):
        with pytest.raises(ValueError, match="not a share"):
            t.add(bad)
    t.taken = [t.taken[0]] * MAX_TESTS
    with pytest.raises(ValueError, match="more than"):
        t.add(0.95)
    assert Tests(0.95).strike() is None


def test_a_zone_that_asks_for_tests_waits_for_them():
    """`density_tests 2`: under the target until two have passed."""
    t = Tests(0.98, need=2)
    assert t.cap() == pytest.approx(0.97)
    t.add(0.99)
    assert t.cap() == pytest.approx(0.97)
    t.add(0.98)
    assert t.cap() == float("inf")


class _Bus:
    """A bus that keeps what is sent and brings nothing."""

    def pub(self, *a, **k):
        """Sent."""


def test_the_controller_holds_a_zone_to_its_tests():
    """A failed test keeps `compaction(C)` down, a repeat of the message books nothing, a test it cannot read or for a
    zone the program lacks is said; the status message carries the count and fits the schema."""
    pytest.importorskip("paho.mqtt")
    from dirtlathe.runtime.controller import Clock, Controller
    logs: list[str] = []
    c = Controller(example(("compaction 95 % proctor", "compaction 95 % proctor; density_tests 1")), EXAMPLES, _Bus(),
                   Clock(0, 60, 1796108400.0), log=logs.append)
    topic = wire.topic("pad_north", None, "density")
    assert topic == "dirtlathe/v0/pad_north/density"
    assert c.compaction("C") == pytest.approx(0.94)                     # rolled (nothing loose lies there), not tested
    bad = wire.density("pad_north", 1, "C", 91.5, 100.0, 50.0, "T-1", ts=1796108460.0)
    wire_valid("density", bad)
    c.handle(topic, bad)
    c.handle(topic, bad)
    assert c.compaction("C") == pytest.approx(0.915) and len(c.density["C"].taken) == 1
    assert any("FAILED" in ln and "95 %" in ln for ln in logs)
    st = c.status()
    assert st["density"] == {"C": {"target": 95.0, "tests": 1, "passed": 0, "failing": 1, "need": 1, "lowest": 91.5}}
    wire_valid("status", wire.status("pad_north", 1, st, 1796108490.0))
    c.handle(topic, wire.density("pad_north", 2, "C", 96.0, 101.0, 50.0, ts=1796108470.0))
    assert c.compaction("C") == pytest.approx(0.95)
    for msg in ({"zone": "nope", "percent": 95}, {"zone": "C", "percent": "wet"}, {"zone": "C"},
                {"zone": "C", "percent": 0.95}):
        before = len(logs)
        c.handle(topic, {"headerId": 3, "timestamp": str(msg), **msg})
        assert "ignored" in logs[before] and len(c.density["C"].taken) == 2
    strike = wire.density("pad_north", 4, "C", None, ts=1796108480.0)
    wire_valid("density", strike)
    c.handle(topic, strike)
    assert "taken back" in logs[-1] and c.compaction("C") == pytest.approx(0.915)
    c.done_at["compact_C"] = 60.0                                       # what was built on it may already lie on top
    c.handle(topic, wire.density("pad_north", 5, "C", 80.0, ts=1796108500.0))
    assert any("compact_C was already done" in ln for ln in logs)
    assert c.report()["density"]["C"]["failing"] == 2
    with pytest.raises(Exception, match="valid"):
        wire_valid("density", {**strike, "percent": 95})


def test_only_the_supervisor_may_report_a_test():
    """And the controller, which may write everything: no machine or sensor."""
    rules = "\n".join(ln for ln in ACL.splitlines() if not ln.startswith("#"))
    users = {part.split()[0]: part for part in rules.split("user ")[1:]}
    assert "topic write dirtlathe/v0/+/density" in users["supervisor"]
    assert not any("density" in allowed for name, allowed in users.items() if name != "supervisor")


def test_the_density_command(mqtt_broker, capsys):
    """It sends one test, says how it came out, and refuses a wrong zone, place or number."""
    pytest.importorskip("paho.mqtt")
    from dirtlathe.runtime.bus import Bus
    bus = Bus(mqtt_broker, "test-density").start(["dirtlathe/v0/pad_north/density"])
    try:
        for bad in (["nope", "95"], ["C"], ["C", "95", "--strike"], ["C", "0.95"], ["C", "95", "--at", "10,50"]):
            with pytest.raises(SystemExit):
                main(["density", EXAMPLE, *bad, "--broker", mqtt_broker])
        capsys.readouterr()
        main(["density", EXAMPLE, "C", "93.1", "--at", "100,50", "--note", "lift 2", "--broker", mqtt_broker, "--json"])
        said = json.loads(capsys.readouterr().out)
        assert said["asked for"] == "95 %" and said["result"].startswith("FAILED")
        main(["density", EXAMPLE, "C", "--strike", "--broker", mqtt_broker])
        got = []
        for _ in range(20):
            got += [m for _, m in bus.drain(0.1)]
            if len(got) == 2:
                break
        assert got[0]["percent"] == 93.1 and got[0]["x"] == 100 and got[0]["note"] == "lift 2" and got[1]["strike"]
        for m in got:
            wire_valid("density", m)
    finally:
        with contextlib.suppress(Exception):
            bus.stop()


def test_load_still_reads_the_example():
    """The zones that ask for compaction are the ones the status speaks of."""
    assert [n for n, z in load(EXAMPLE).zones.items() if z.get("compaction")] == ["C"]
