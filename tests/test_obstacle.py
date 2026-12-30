"""Finds in the ground: a rock, a geode, a boulder, a material. The work stops only for one that is the size of a
person, beyond every machine on the site, or that a machine could not move; everything smaller is moved and logged.
"""
from __future__ import annotations

import json
import re
import threading
import time

import pytest
from conftest import EXAMPLE, wire_valid
from test_schedule import T0, run_site, site  # noqa: F401  (site is a fixture)

from dirtlathe import wire
from dirtlathe.broker import ACL
from dirtlathe.checker import check, has_errors
from dirtlathe.cli import load, main
from dirtlathe.obstacle import HUMAN_M, estimated_mass, judge, missing
from dirtlathe.obstacle import limit as limits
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


def test_what_each_machine_moves_comes_from_its_own_specification():
    """A dozer: its blade height, and half its weight (traction 0.6 against rock friction 0.6, half kept back). An
    excavator: its rated lift, else a fifth of its weight, up to a person's size. A loader: half its bucket width and
    its rated capacity. A grader: half its moldboard and a tenth of its weight. A roller or truck: nothing. A
    declared max_object or max_object_mass wins, but never past a person's size. Units of mass: kg, lb, tonne, ton."""
    m = fleet("machine dz { class dozer; blade 12 ft; blade_height 4 ft; weight 20 tonne }",
              "machine ex { class excavator; weight 30000 lb }",
              "machine ex2 { class excavator; lift 4 ton }",
              "machine ld { class loader; bucket_width 8 ft; lift 5000 kg }",
              "machine gr { class grader; blade_height 2 ft; weight 15 tonne }",
              "machine big { class dozer; max_object 9 ft; max_object_mass 30 tonne }",
              "machine rl { class roller }")
    assert (limits(m["dz"]).size, limits(m["dz"]).mass) == (pytest.approx(4 * FT), pytest.approx(10000))
    assert limits(m["ex"]).size == HUMAN_M and limits(m["ex"]).mass == pytest.approx(30000 * 0.45359237 / 5)
    assert limits(m["ex2"]).mass == pytest.approx(4 * 907.18474)
    assert (limits(m["ld"]).size, limits(m["ld"]).mass) == (pytest.approx(4 * FT), 5000)
    assert (limits(m["gr"]).size, limits(m["gr"]).mass) == (pytest.approx(1 * FT), pytest.approx(1500))
    assert (limits(m["big"]).size, limits(m["big"]).mass) == (HUMAN_M, 30000)
    assert (limits(m["rl"]).size, limits(m["rl"]).mass) == (0, 0)
    assert estimated_mass("rock", 1.0) == pytest.approx(2700 * 3.14159265 / 6) and estimated_mass("material", 1) is None
    with pytest.raises(AssertionError, match="length"):
        fleet("machine a { class dozer; blade_height 3 kg }")


def test_a_machine_without_its_specification_is_named_and_not_counted():
    """The checker names what a machine that moves things should declare; until then it moves nothing found."""
    with open(EXAMPLE, encoding="utf-8") as f:
        src = f.read().replace("blade_height 4.3 ft; weight 44000 lb;", "")
    m, diags = check(parse(src))
    warns = [d.msg for d in diags if "declares no" in d.msg]
    assert warns == ["machine 'dz1' declares no blade_height or weight: what it can move out of the way is unknown, "
                     "so a rock reported with a size stops the work unless another machine can move it"]
    assert missing(m.machines["dz2"]) == [] and missing(m.machines["rl1"]) == []
    assert judge(m.machines, "rock", 2 * FT).movers == ["dz2"]                # dz1 not counted


def test_finds_against_the_example_fleet_and_the_machines_at_work():
    """The example's dozers move 4.3 ft / 10 t and 3.6 ft / 6.6 t. Geodes and rocks they can push go on; a rock
    only the bigger dozer can push goes on while it is working, and stops the work when it is not; a rock too heavy
    for either, a person-sized boulder, a material a machine could not handle, and anything with no machine at work
    stop the work. A material with no size is not judged too big."""
    m = load(EXAMPLE).machines
    both = {"dz1", "dz2", "rl1"}
    cases = [("geode", 8 / 12 * FT, None, None, both, False), ("rock", 3.5 * FT, None, None, both, False),
             ("rock", 4 * FT, None, None, both, False), ("rock", 4 * FT, None, None, {"dz2", "rl1"}, True),
             ("rock", 2 * FT, 12000.0, None, both, True), ("boulder", HUMAN_M, None, None, both, True),
             ("material", None, None, None, both, False), ("material", None, None, False, both, True),
             ("rock", 0.1, None, None, set(), True)]
    for kind, size, mass, movable, working, stop in cases:
        v = judge(m, kind, size, mass, movable, "dz1", working)
        assert v.stop == stop, (kind, size, mass, movable, working, v.why)
    assert judge(m, "rock", 4 * FT, working=both).movers == ["dz1"]
    assert "up to 2,562 kg as solid rock" in judge(m, "rock", 4 * FT, working={"dz2"}).why
    assert "rl1" not in judge(m, "rock", 0.1).movers                     # a roller moves nothing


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


def test_dirtlathe_obstacle_reports_and_says_the_verdict(mqtt_broker, capsys, monkeypatch):
    """`dirtlathe obstacle` sends the report and gives the controller's verdict: "stops" only once its stop is heard,
    and an error if that should come and does not. Sizes and masses take units; a wrong kind, unit or place is refused.
    A rock or material is not a `dirtlathe delay` cause: it is judged, not chosen."""
    from dirtlathe.runtime.bus import Bus
    monkeypatch.setattr("dirtlathe.cli.VERDICT_S", 2.0)
    bus = Bus(mqtt_broker, "test-obstacle").start(["dirtlathe/v0/pad_north/obstacle"])
    ear = Bus(mqtt_broker, "test-controller").start(["dirtlathe/v0/pad_north/obstacle"])

    def controller():
        """A controller that stops the site for the next find, whatever it is."""
        while not ear.drain(0.2):
            pass
        ear.pub("dirtlathe/v0/pad_north/safety", wire.safety("pad_north", 1, "stop", "no machine is working"), qos=1)

    def say(*what) -> dict:
        """The command, and what it printed."""
        main(["obstacle", EXAMPLE, *what, "--broker", mqtt_broker, "--json"])
        return json.loads(capsys.readouterr().out)
    big = ("rock", "--size", "150cm", "--mass", "2 tonne")
    try:
        assert say("geode", "--size", "8 in", "--at", "12,34")["work"] == "goes on"
        with pytest.raises(SystemExit, match="NO STOP WAS HEARD"):                # nobody stops the site
            say(*big)
        ear.drain(0.5)
        for what in (big, ("geode", "--size", "8 in")):          # also for a find that the machines here could move
            t = threading.Thread(target=controller)
            t.start()
            r = say(*what)
            t.join(5)
            assert r["work"] == "stops" and r["why"] == "no machine is working"
            assert r["resume with"].startswith("dirtlathe resume")
        # A broker that takes the report and passes it on to nobody, as its access rules may.
        with monkeypatch.context() as m, pytest.raises(SystemExit, match="WAS NOT DELIVERED"):
            m.setattr(Bus, "pub", lambda *a, **k: True)
            say("geode", "--size", "8 in")
        got: list = []
        t_end = time.time() + 5
        while len(got) < 4 and time.time() < t_end:
            got += [m for _, m in bus.drain(0.2)]
        for m in got:
            wire_valid("obstacle", m)
        assert got[0]["sizeM"] == pytest.approx(8 * 0.0254) and (got[0]["x"], got[0]["y"]) == (12, 34)
        assert got[1]["massKg"] == 2000 and "movable" not in got[1]
    finally:
        bus.stop()
        ear.stop()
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


# ---------------------------------------------------------------------------
# Edge-case tests for judge / estimated_mass / limit
# ---------------------------------------------------------------------------

def test_judge_requires_both_size_and_mass():
    """A machine is able only when BOTH size AND mass pass. One passing dimension is not enough."""
    # A loader with known size (3 ft) but unknown mass (no lift/weight).
    m = fleet(
        "machine ld { class loader; bucket_width 6 ft }",       # size=3 ft, mass=None
        "machine ex { class excavator; lift 5000 kg }",         # size=HUMAN_M, mass=5000 kg
    )
    # ld has size known but mass None. A rock of 4000 kg cannot be judged able.
    v = judge(m, "rock", 2 * FT, 4000.0, working={"ld"})
    assert v.stop is True           # loader with no lift cannot be judged able
    assert "mass unknown" in v.why

    # ex has both size (HUMAN_M) and mass (5000 kg). A 4000 kg rock within size passes → able.
    v2 = judge(m, "rock", 2 * FT, 4000.0, working={"ex"})
    assert v2.stop is False         # excavator with known lift → can move it

    # Size-only find (no explicit mass_kg). For loader: size passes but mass=None → skip.
    # For excavator: estimated_mass(rock, 0.61m) ≈ 321 kg < lift 5000 → both pass → able.
    v3 = judge(m, "rock", 2 * FT, working={"ex"})
    assert v3.stop is False         # small rock; excavator handles it


def test_empty_or_disconnected_machines():
    """With no machines at all, or none connected, the work stops — but the reason must say 'no machine'.
    An empty fleet should never silently pass."""
    m = {"dz": {"class": "dozer", "blade_height": 4, "weight": 20000}}
    # All disconnected: empty working set → no machine to move it.
    v = judge(m, "rock", 2 * FT, working=set())
    assert v.stop is True
    assert "no machine" in v.why.lower() and "work" in v.why

    # Empty machines dict: no machines at all.
    v2 = judge({}, "rock", 2 * FT)
    assert v2.stop is True
    assert "no machine" in v2.why.lower()


def test_unknown_machine_class():
    """An unknown class returns limits(0, 0) and does not move objects.
    A stone beyond zero cannot be moved by it."""
    # Bypass parsing; directly construct an unknown-class machine.
    m = {"u": {"class": "unknown_hybrid"}}
    lim = limits(m["u"])
    assert lim.size == 0.0 and lim.mass == 0.0 and lim.basis == "it does not move objects"

    # A rock beyond zero → stop; the unknown class cannot be counted as able.
    v = judge(m, "rock", 0.5 * FT)
    assert v.stop is True             # no machine at all (only one, and it's unknown)


def test_human_m_boundary_precision():
    """The HUMAN_M threshold must be exact: size == HUMAN_M stops; just below does not."""
    # Blade tall enough that a boulder at HUMAN_M - 0.001 passes the size check.
    m = fleet("machine dz { class dozer; blade 12 ft; blade_height 6 ft; weight 30 tonne }")

    # Exactly at the threshold → stop (rule 2 of the module).
    v = judge(m, "boulder", HUMAN_M, working={"dz"})
    assert v.stop is True
    assert "size of a person" in v.why

    # One millimetre below HUMAN_M → does not trigger rule 2; dozer can move it.
    v2 = judge(m, "boulder", HUMAN_M - 0.001, working={"dz"})
    assert v2.stop is False           # just under the threshold; work goes on


def test_mass_only_find_with_partial_specs():
    """A find with size=None but mass_kg given: only machines that have a known mass limit can be judged."""
    m = fleet(
        "machine ex { class excavator; lift 3000 kg }",     # has both size (HUMAN_M) and mass (lift)
        "machine ld { class loader; bucket_width 5 ft; lift 2000 kg }",
        "machine gr { class grader; blade_height 2 ft; weight 20 tonne }",   # has mass via weight/10
    )

    # A small-ish mass that any of them could handle.
    v = judge(m, "material", None, 500.0, working={"ex", "ld", "gr"})
    assert v.stop is False        # all have known mass limits; 500 kg fits in each

    # A mass beyond every one: size=None → estimated_mass returns None → only lift-based or weight/10 can judge.
    v2 = judge(m, "material", None, 50000.0, working={"ex", "ld", "gr"})
    assert v2.stop is True        # too heavy for any machine


def test_mass_only_find_all_unknown():
    """All machines have insufficient mass; a mass-only find
    cannot be judged and the work stops."""
    m = fleet(
        "machine ex { class excavator; weight 3000 lb }",     # has mass (~1358 kg) but small
        "machine ld { class loader; bucket_width 6 ft }",     # lift missing → mass=None
    )
    # A 2000 kg material. ex: mass ~1358 < 2000 → fail. ld: mass=None → fail.
    v = judge(m, "material", None, 2000.0, working={"ex", "ld"})
    assert v.stop is True         # both machines insufficient or unknown


def test_empty_working_set_with_size_only():
    """A size-only find (no mass) with all machines disconnected: no estimated_mass possible, no work → stop."""
    m = fleet("machine dz { class dozer; blade 12 ft; blade_height 4 ft; weight 20 tonne }")
    v = judge(m, "rock", 3 * FT, working=set())
    assert v.stop is True
    assert "no machine" in v.why


def test_size_and_mass_both_none():
    """No size and no mass given, not reported as immovable: work goes on; cannot be judged beyond machines."""
    m = fleet("machine dz { class dozer; blade 12 ft; blade_height 4 ft; weight 20 tonne }")
    v = judge(m, "debris", None, None, working={"dz"})
    assert v.stop is False
    # No size or mass given → cannot be judged too big
