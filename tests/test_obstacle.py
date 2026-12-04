"""Finds in the ground: a rock, a geode, a boulder, a material. The work stops only for one that is the size of a
person, beyond every machine on the site, or that a machine could not move; everything smaller is moved and logged.
"""
from __future__ import annotations

import json
import re
import time

import pytest
from conftest import EXAMPLE, wire_valid
from test_schedule import T0, run_site, site  # noqa: F401  (site is a fixture)

from dirtlathe import wire
from dirtlathe.broker import ACL
from dirtlathe.checker import check, has_errors
from dirtlathe.cli import load, main
from dirtlathe.obstacle import HUMAN_M, judge, limits
from dirtlathe.parser import parse

FT = 0.3048


def fleet(*decls: str) -> dict:
    """The machines of the example program with its own machines replaced by the given declarations, checked."""
    with open(EXAMPLE, encoding="utf-8") as f:
        src = "\n".join(ln for ln in f.read().splitlines() if not ln.startswith("machine "))
    src = re.sub(r"by\s+class\s+\w+", "by cap push", src)
    m, diags = check(parse(src + "\n" + "\n".join(decls)))
    assert not has_errors(diags), [d.msg for d in diags]
    return m.machines


def test_small_finds_are_moved_and_big_ones_stop_the_work():
    """With two dozers (3 ft, 1500 kg each by class) and a roller (moves nothing): an 8-inch geode and a 2 ft rock
    are moved; a 4 ft rock, a rock too heavy, a person-sized boulder and a material a machine could not handle stop
    the work. A material with no size is not judged too big."""
    m = load(EXAMPLE).machines
    cases = [("geode", 8 / 12 * FT, None, None, False), ("rock", 2 * FT, None, None, False),
             ("rock", 3 * FT, None, None, False), ("rock", 4 * FT, None, None, True),
             ("rock", 2 * FT, 3000.0, None, True), ("boulder", HUMAN_M, None, None, True),
             ("material", None, None, None, False), ("material", None, None, False, True),
             ("rock", 0.2, None, False, True)]
    for kind, size, mass, movable, stop in cases:
        v = judge(m, kind, size, mass, movable, "dz1")
        assert v.stop == stop, (kind, size, mass, movable, v.why)
        assert (v.movers == ["dz1", "dz2"]) == (not stop)
    assert "rl1" not in judge(m, "rock", 0.1).movers                 # a roller moves nothing


def test_declared_limits_count_but_never_past_the_size_of_a_person():
    """A machine's own `max_object` and `max_object_mass` replace its class's; a limit declared above a person's
    size is held to it. Mass units: kg, lb, tonne, short ton."""
    m = fleet("machine big { class excavator; max_object 8 ft; max_object_mass 5 tonne }",
              "machine ctl { class ctl }", "machine rl { class roller }")
    assert limits(m["big"]) == (HUMAN_M, 5000.0)
    assert limits(m["ctl"]) == (pytest.approx(1.5 * FT), 300.0)
    assert not judge(m, "rock", 5 * FT, 4000.0).stop and judge(m, "rock", 5 * FT, 4000.0).movers == ["big"]
    assert judge(m, "rock", 5 * FT, 6000.0).stop
    assert judge(m, "boulder", 6 * FT).stop                               # past a person: stop, whatever the machine
    assert fleet("machine a { class dozer; max_object_mass 3000 lb }")["a"]["max_object_mass"].si == \
        pytest.approx(1360.78, abs=0.01)
    assert fleet("machine a { class dozer; max_object_mass 2 ton }")["a"]["max_object_mass"].si == \
        pytest.approx(1814.37, abs=0.01)
    with pytest.raises(AssertionError, match="length"):
        fleet("machine a { class dozer; max_object 3 kg }")
    assert judge({"t": {"class": "truck", "caps": ["haul"]}}, "rock", 0.1).stop     # nothing here moves a pebble


def test_the_controller_moves_on_past_small_finds_and_stops_for_big_ones(site):  # noqa: F811
    """A 2 ft rock at minute 20 is logged and the work goes on; a 6 ft boulder at minute 40 stops every machine (the
    controller sends the site stop itself) and nothing is ordered until the resume at minute 70. Both finds are kept
    for the schedule; the stoppage is a rock stoppage with the reason."""
    small = wire.obstacle("pad_north", 1, "rock", 2 * FT, x=80, y=50, machine="dz1", ts=T0 + 1200)
    big = wire.obstacle("pad_north", 2, "boulder", 6 * FT, x=40, y=30, note="seen by the rover crew", ts=T0 + 2400)
    for msg in (small, big):
        wire_valid("obstacle", msg)
    events = {20.0: [("dirtlathe/v0/pad_north/dz1/obstacle", small)],
              40.0: [("dirtlathe/v0/pad_north/obstacle", big)],
              70.0: [("dirtlathe/v0/pad_north/safety", wire.safety("pad_north", 3, "resume"))]}
    sent: list = []
    from dirtlathe.runtime import controller as ctl_mod
    real = ctl_mod.Controller.obstacle

    def watch(self, msg):
        """The real handler, noting what it published."""
        before = len(self.bus.out)
        real(self, msg)
        sent.extend(self.bus.out[before:])

    ctl_mod.Controller.obstacle = watch
    try:
        c, orders, done = run_site(site, events)
    finally:
        ctl_mod.Controller.obstacle = real
    assert done
    assert any(20 <= t < 40 for t in orders)                           # the small rock stopped nothing
    assert not [t for t in orders if 40.25 <= t < 70]                  # the boulder stopped everything
    assert [(f["kind"], f["stopped"]) for f in c.finds] == [("rock", False), ("boulder", True)]
    assert "dz1, dz2 can move it" in c.finds[0]["note"] and "at (80, 50)" in c.finds[0]["note"]
    stop = [s for s in c.stoppages if s.source == "obstacle"]
    assert len(stop) == 1 and stop[0].cause == "rock" and stop[0].end == T0 + 70 * 60
    assert "size of a person" in stop[0].note and "rover crew" in stop[0].note
    assert [(t.rsplit("/", 1)[1], m["command"]) for t, m in sent] == [("safety", "stop")]


def test_dirtlathe_obstacle_reports_and_says_the_verdict(tmp_path, mqtt_broker, capsys):
    """`dirtlathe obstacle` gives the verdict and sends the report; sizes and masses take units; a wrong kind, unit
    or place is refused. A rock or material is not a `dirtlathe delay` cause: it is judged, not chosen."""
    from dirtlathe.runtime.bus import Bus
    bus = Bus(mqtt_broker, "test-obstacle").start(["dirtlathe/v0/pad_north/obstacle"])
    try:
        main(["obstacle", EXAMPLE, "geode", "--size", "8 in", "--at", "12,34", "--broker", mqtt_broker, "--json"])
        assert json.loads(capsys.readouterr().out)["work"] == "goes on"
        main(["obstacle", EXAMPLE, "rock", "--size", "120cm", "--mass", "2 tonne", "--broker", mqtt_broker, "--json"])
        r = json.loads(capsys.readouterr().out)
        assert r["work"] == "stops" and r["resume with"].startswith("dirtlathe resume")
        got: list = []
        t_end = time.time() + 5
        while len(got) < 2 and time.time() < t_end:
            got += [m for _, m in bus.drain(0.2)]
        for m in got:
            wire_valid("obstacle", m)
        assert got[0]["sizeM"] == pytest.approx(8 * 0.0254) and (got[0]["x"], got[0]["y"]) == (12, 34)
        assert got[1]["massKg"] == 2000 and "movable" not in got[1]
    finally:
        bus.stop()
    for bad, why in ((["lava"], "kind is one of"), (["rock", "--size", "2 kg"], "not a length"),
                     (["rock", "--mass", "lots"], "not a mass"), (["rock", "--at", "north"], "--at is")):
        with pytest.raises(SystemExit, match=why):
            main(["obstacle", EXAMPLE, *bad, "--broker", mqtt_broker])
    for cause in ("rock", "material"):
        with pytest.raises(SystemExit, match="dirtlathe obstacle"):
            main(["delay", EXAMPLE, cause, "--broker", mqtt_broker])


def test_who_may_report_a_find():
    """The supervisor, the site sensors, and each machine for itself."""
    users = {u.split("\n", 1)[0]: u for u in ACL.split("\nuser ")}
    assert "topic write dirtlathe/v0/+/obstacle" in users["supervisor"]
    assert "topic write dirtlathe/v0/+/obstacle" in users["sensors"]
    from dirtlathe.broker import MACHINE_ACL
    assert "topic write dirtlathe/v0/+/dz1/obstacle" in MACHINE_ACL.format(name="dz1")
