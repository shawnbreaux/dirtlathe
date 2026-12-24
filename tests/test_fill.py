"""Fill from stockpiles: earth the design needs and the program does not ask for, which stockpile it is taken from,
and what happens when the stockpiles run out and a truck brings more.
"""
from __future__ import annotations

import json
import os
import time

import numpy as np
import pytest
from conftest import EXAMPLE, wire_valid

from dirtlathe import fill, wire
from dirtlathe.broker import ACL
from dirtlathe.checker import check, has_errors
from dirtlathe.cli import load, main
from dirtlathe.landxml import write_grid_tin
from dirtlathe.parser import parse
from dirtlathe.sim import Events, Sim

YD3 = 0.9144 ** 3    # cubic metres in a cubic yard
FT3 = 0.3048 ** 3    # cubic metres in a cubic foot

# An 80 x 60 ft pad that slopes from 0.4 ft above design in the west to 1.2 ft below it in the east. The program
# only finishes it: nothing in it says to bring earth. `{fleet}`, `{piles}` and `{tasks}` are filled in per test.
SRC = """dirtlathe 0.0.1
site s {{ crs "LOCAL:ft"; units ft; design "fg.xml" format landxml surface "FG"
         existing "eg.xml" format landxml surface "EG"; boundary rect (0, 0) (80, 60); grid 2 ft }}
probe p {{ kind tethered_uav; sensor lidar; rate 5 min; accuracy 0.03 ft; coverage site }}
machine dz1 {{ class dozer; blade 10 ft; max_speed 3 mph }}
{fleet}
zone pad {{ role finish; area rect (0, 0) (80, 60); tolerance ±0.1 ft }}
{piles}
task trim {{ op finish; zone pad; by class dozer; until in_tolerance(pad) }}
{tasks}
"""
ROLLER = "machine rl1 { class roller; drum 7 ft; max_speed 4 mph }"
TWO_PILES = ("stockpile far  { area rect (300, 0) (330, 30); available 80 yd3 }\n"
             "stockpile near { area rect (90, 0) (120, 30); available 60 yd3 }")


def low_pad(tmp_path, fleet=ROLLER, piles=TWO_PILES, tasks=""):
    """Write the low pad's surfaces and program into `tmp_path` and return the checked model."""
    xs, ys = np.arange(0.0, 81.0, 2), np.arange(0.0, 61.0, 2)
    gx, _ = np.meshgrid(xs, ys)
    write_grid_tin(str(tmp_path / "fg.xml"), "FG", xs, ys, np.full(gx.shape, 100.0), "ft")
    write_grid_tin(str(tmp_path / "eg.xml"), "EG", xs, ys, 100.4 - 0.02 * gx, "ft")
    src = SRC.format(fleet=fleet, piles=piles, tasks=tasks)
    (tmp_path / "s.dirt").write_text(src, encoding="utf-8")
    model, diags = check(parse(src))
    assert not has_errors(diags), [d.msg for d in diags]
    return model


def sim(model, tmp_path, **kw):
    """A simulated site with nothing scripted to go wrong, and the lines it logged."""
    logs: list[str] = []
    return Sim(model, str(tmp_path), log=logs.append, events=Events.none(), **kw), logs


def test_low_ground_the_program_does_not_fill_is_filled_and_rolled(tmp_path):
    """A program that only finishes a pad lying under design gets a fill task and a rolling task added, placed
    before the finishing. The job then ends in tolerance, and the earth comes from the nearer stockpile until it
    is empty and only then from the farther one.
    """
    m = low_pad(tmp_path)
    s, logs = sim(m, tmp_path, max_minutes=600)
    assert set(m.tasks) == {"trim", "fill_pad", "roll_pad"}
    assert m.tasks["fill_pad"]["implied"] and m.tasks["fill_pad"]["by"] == {"cap": "spread"}
    assert m.order.index("fill_pad") < m.order.index("trim") and m.order.index("roll_pad") < m.order.index("trim")
    assert {d["task"] for d in m.tasks["trim"]["after"]} == {"fill_pad", "roll_pad"}
    assert any("added task 'fill_pad'" in ln for ln in logs) and any("added task 'roll_pad'" in ln for ln in logs)
    assert s.sources("fill_pad") == ["near", "far"]
    r = s.run(str(tmp_path / "wire.jsonl"))
    assert r["finished"] and r["true_ground"]["within_tolerance_pct"] == 100.0
    assert r["tasks"]["fill_pad"]["done_min"] <= r["tasks"]["trim"]["started_min"]
    with open(tmp_path / "wire.jsonl", encoding="utf-8") as f:
        orders = [json.loads(ln)["payload"] for ln in f if "/order" in ln]
    loads = [o["deposit"] for o in orders if o["task"] == "fill_pad"]
    assert loads and all(d["bank"] > 0 for d in loads)          # every order says where to load and how much
    taken = [d["source"] for d in loads]
    assert taken == sorted(taken, key=["near", "far"].index) and set(taken) == {"near", "far"}
    # The stockpiles' books balance: what left them is what the orders took.
    out = {n: sum(d["bank"] for d in loads if d["source"] == n) for n in ("near", "far")}
    assert s.stock["near"] == pytest.approx(0.0, abs=1e-6)
    assert out["near"] == pytest.approx(60 * YD3, rel=1e-3)
    assert s.stock["far"] * FT3 == pytest.approx(80 * YD3 - out["far"], rel=1e-3)


def test_setting_up_a_site_twice_adds_the_tasks_once(tmp_path):
    """Two sites built from one checked program (as a study that runs it open and closed loop does) share the added
    tasks: the second finds the fill already asked for and adds nothing.
    """
    m = low_pad(tmp_path)
    sim(m, tmp_path)
    before = (list(m.tasks), [dict(d) for d in m.tasks["trim"]["after"]])
    _, logs = sim(m, tmp_path)
    assert (list(m.tasks), m.tasks["trim"]["after"]) == before and not logs


def test_a_program_that_fills_its_own_low_ground_gets_nothing_added(tmp_path):
    """The example site says where its fill goes; no task is added to it. Nor is one added to the low pad when its
    program has a fill task for the zone.
    """
    m = load(EXAMPLE)
    names = list(m.tasks)
    _, logs = sim(m, os.path.dirname(EXAMPLE))
    assert list(m.tasks) == names and not logs
    own = "task bring { op fill; zone pad; by class dozer; source [far]; until residual(pad).low > -0.15 ft }"
    m = low_pad(tmp_path, tasks=own)
    s, logs = sim(m, tmp_path)
    assert set(m.tasks) == {"trim", "bring"} and not logs
    assert s.sources("bring") == ["far"]                         # a named source is used as written


@pytest.mark.parametrize("fleet,piles,why", [
    (ROLLER, "", "declare a stockpile"),
    ("", TWO_PILES, "can compact"),
])
def test_what_cannot_be_added_is_said(tmp_path, fleet, piles, why):
    """With no stockpile there is nowhere to load: no task is added and the log says what to declare. With no
    roller the fill is still added, and the log says it will lie loose.
    """
    m = low_pad(tmp_path, fleet=fleet, piles=piles)
    _, logs = sim(m, tmp_path)
    assert any(why in ln for ln in logs), logs
    assert set(m.tasks) == ({"trim"} if not piles else {"trim", "fill_pad"})


def test_added_fill_waits_for_the_cut_that_feeds_the_same_ground(tmp_path):
    """Where a cut places its spoil in the low zone, the added fill tops up only after that cut is done, and the
    program's own rolling of the zone is not finished before the added fill is.
    """
    extra = ("zone west { role cut; area rect (0, 0) (20, 60) }\n"
             "task strip { op cut; zone west; by class dozer; spoil -> pad; until residual(west).high < 0.15 ft }\n"
             "task roll { op compact; zone pad; by class roller; passes 4; until compaction(pad) >= 95 % }")
    m = low_pad(tmp_path, tasks=extra)
    s, _ = sim(m, tmp_path, max_minutes=900)
    assert set(m.tasks) == {"trim", "strip", "roll", "fill_pad"}             # the program rolls: no roll_pad
    assert m.tasks["fill_pad"]["after"] == [{"task": "strip", "when": "done"}]
    r = s.run()
    assert r["finished"] and r["true_ground"]["within_tolerance_pct"] == 100.0
    t = r["tasks"]
    assert t["strip"]["done_min"] <= t["fill_pad"]["started_min"]
    assert t["fill_pad"]["done_min"] <= t["roll"]["done_min"]
    assert t["fill_pad"]["done_min"] <= t["trim"]["started_min"]
    assert m.tasks["trim"]["source"] == ["near", "far"]         # finishing tops up the shallow lows from the stockpiles


def test_sources_are_the_named_ones_in_order_or_all_nearest_first():
    """`source [b, a]` is kept as written, a stockpile the site lacks is dropped, and with no `source` every
    stockpile is taken, the nearest to the zone first (by name where two are as near).
    """
    xy = {"a": (0.0, 0.0), "b": (10.0, 0.0), "c": (-10.0, 0.0)}
    assert fill.sources({"source": ["b", "a"]}, xy, (0.0, 0.0)) == ["b", "a"]
    assert fill.sources({"source": ["gone"]}, xy, (0.0, 0.0)) == []
    assert fill.sources({}, xy, (9.0, 0.0)) == ["b", "a", "c"]
    assert fill.sources({}, xy, (0.0, 0.0)) == ["a", "b", "c"]


def test_a_fill_short_of_earth_waits_says_so_once_and_goes_on_after_a_delivery(tmp_path):
    """With 10 yd3 on a site that needs about 80, the fill places what there is and then waits. The log says how much
    is missing once, not at every survey, and the wait is not counted as a replan each time. A delivery starts the
    work again and the job ends in tolerance.
    """
    m = low_pad(tmp_path, piles="stockpile near { area rect (90, 0) (120, 30); available 10 yd3 }")
    s, logs = sim(m, tmp_path, max_minutes=240)
    r = s.run()
    assert not r["finished"] and s.stock["near"] == pytest.approx(0.0, abs=1e-6)
    waits = [ln for ln in logs if "waiting for fill" in ln]
    assert len(waits) == 1 and "fill_pad" in waits[0] and "dirtlathe deliver" in waits[0]
    assert r["replans"] <= 2
    short = s.fill_short()["fill_pad"]
    assert short["hold"] == 0 and short["need"] == pytest.approx(short["short"]) and 40 < short["short"] < 70
    assert not s.deliver("nowhere", 50.0) and not s.deliver("near", -1.0) and not s.deliver("near", float("nan"))
    assert s.deliver("near", 100 * YD3)
    assert s.stock["near"] * FT3 == pytest.approx(100 * YD3) and not s.fill_short()
    s.max_minutes = 900
    s._loop()
    r = s.report()
    assert r["finished"] and r["true_ground"]["within_tolerance_pct"] == 100.0


def test_a_delivery_can_be_loose_or_a_new_total(tmp_path):
    """A loose volume is booked as bank volume with the swell estimated so far; `total` replaces the count."""
    m = low_pad(tmp_path)
    s, logs = sim(m, tmp_path)
    assert s.deliver("far", 12.5, loose=True)
    assert s.stock["far"] * FT3 == pytest.approx(80 * YD3 + 12.5 / s.est_swell)
    assert s.deliver("far", 30.0, total=True)
    assert s.stock["far"] * FT3 == pytest.approx(30.0)
    assert "delivered" in logs[-2] and "now holds" in logs[-1]


class _Bus:
    """A bus that keeps what is published."""
    def __init__(self):
        """Start with nothing published."""
        self.out = []

    def pub(self, topic, msg, **k):
        """Keep the message."""
        self.out.append((topic, msg))


def test_the_controller_books_a_delivery_message_once_and_reports_its_stockpiles(tmp_path):
    """A `stockpile` message adds to the controller's count; the same message delivered twice by the broker is
    booked once; one for a stockpile the program lacks is logged and ignored. The status message carries what each
    stockpile holds and which fill is short, and fits the published schema, as the delivery message does.
    """
    pytest.importorskip("paho.mqtt")
    from dirtlathe.runtime.bus import Clock
    from dirtlathe.runtime.controller import Controller
    from dirtlathe.runtime.world import World
    m = low_pad(tmp_path, piles="stockpile near { area rect (90, 0) (120, 30); available 10 yd3 }")
    logs: list[str] = []
    c = Controller(m, str(tmp_path), _Bus(), Clock(0, 60, 1796108400.0), log=logs.append)
    topic = wire.topic("s", None, "stockpile")
    assert topic == "dirtlathe/v0/s/stockpile"
    msg = wire.stockpile("s", 7, "near", 20.0, ts=1796108460.0)
    wire_valid("stockpile", msg)
    wire_valid("stockpile", wire.stockpile("s", 8, "near", 5.0, total=True, loose=True, ts=1796108460.0))
    with pytest.raises(Exception, match="valid"):
        wire_valid("stockpile", {**msg, "holds": 1.0})                       # more, or a total: not both
    c.handle(topic, msg)
    c.handle(topic, msg)
    assert c.stock["near"] * FT3 == pytest.approx(10 * YD3 + 20.0)
    c.handle(topic, wire.stockpile("s", 9, "elsewhere", 20.0, ts=1796108470.0))
    assert "no stockpile 'elsewhere'" in logs[-1]
    c.handle(topic, wire.stockpile("s", 10, "near", 3.0, total=True, ts=1796108480.0))
    st = c.status()
    assert st["stockpiles"] == {"near": 3.0}
    assert st["fill"]["fill_pad"]["short"] > 40
    wire_valid("status", wire.status("s", 1, st, 1796108490.0))
    # The simulated world books the same messages, a loose volume with the soil's true swell.
    w = World(m, str(tmp_path))
    w.deliver(msg)
    w.deliver(wire.stockpile("s", 11, "near", 13.0, loose=True))
    w.deliver(wire.stockpile("s", 12, "elsewhere", 13.0))
    assert w.stock["near"] * FT3 == pytest.approx(10 * YD3 + 20.0 + 13.0 / w.soil.swell)
    assert set(w.stock) == {"near"}


def test_only_the_supervisor_may_report_a_delivery():
    """The broker's access rules let the supervisor, and no machine or sensor, publish a delivery."""
    users = ACL.split("\nuser ")
    allowed = [u.split("\n", 1)[0] for u in users if "topic write dirtlathe/v0/+/stockpile" in u]
    assert allowed == ["supervisor"]


def test_dirtlathe_deliver_tells_the_controller(tmp_path, mqtt_broker, capsys):
    """`dirtlathe deliver` publishes one delivery in cubic metres, not retained; a wrong stockpile or unit is
    refused before anything is sent.
    """
    from dirtlathe.runtime.bus import Bus
    low_pad(tmp_path)
    prog = str(tmp_path / "s.dirt")
    bus = Bus(mqtt_broker, "test-deliver").start(["dirtlathe/v0/s/stockpile"])
    try:
        for bad in (["elsewhere", "12"], ["near", "12", "--unit", "ft"], ["near", "-1"]):
            with pytest.raises(SystemExit) as e:
                main(["deliver", prog, *bad, "--broker", mqtt_broker])
            assert "dirtlathe:" in str(e.value)
        main(["deliver", prog, "near", "12", "--loose", "--broker", mqtt_broker, "--json"])
        assert json.loads(capsys.readouterr().out) == {"stockpile": "near", "delivered": "12 yd3", "measure": "loose"}
        main(["deliver", prog, "far", "40", "--unit", "m3", "--total", "--broker", mqtt_broker])
        got: list = []
        t_end = time.time() + 5
        while len(got) < 2 and time.time() < t_end:
            got += [msg for _, msg in bus.drain(0.1)]
        assert len(got) == 2
        for msg in got:
            wire_valid("stockpile", msg)
        assert got[0]["stockpile"] == "near" and got[0]["delivered"] == pytest.approx(12 * YD3)
        assert got[0]["measure"] == "loose"
        assert got[1]["stockpile"] == "far" and got[1]["holds"] == pytest.approx(40.0) and got[1]["measure"] == "bank"
    finally:
        bus.stop()
    late = Bus(mqtt_broker, "test-deliver-late").start(["dirtlathe/v0/s/stockpile"])
    try:
        assert not late.drain(0.5)                                # nothing was retained
    finally:
        late.stop()


def test_a_stockpile_starts_with_what_is_available_and_takes_no_more_than_its_capacity(tmp_path):
    """A stockpile that states a `capacity` and nothing `available` began full of it: a place made for spoil was a
    pile of fill. It begins empty. And the capacity, read and never kept to, is the most the pile is given: what a
    cut cannot tip there goes to the next place it names, or stays on the cut."""
    xs, ys = np.arange(0.0, 81.0, 2), np.arange(0.0, 61.0, 2)
    gx, _ = np.meshgrid(xs, ys)
    write_grid_tin(str(tmp_path / "fg.xml"), "FG", xs, ys, np.full(gx.shape, 100.0), "ft")
    write_grid_tin(str(tmp_path / "eg.xml"), "EG", xs, ys, np.full(gx.shape, 101.0), "ft")      # a foot to cut
    src = """dirtlathe 0.0.2
site s { crs "LOCAL:ft"; units ft; design "fg.xml"; existing "eg.xml"; grid 2 ft }
probe p { kind uav; rate 5 min; accuracy 0.02 ft }
machine d1 { class dozer; blade 10 ft }
zone pad { role cut; area rect (0, 0) (80, 60) }
stockpile small { area rect (90, 0) (100, 10); capacity 20 yd3 }
stockpile big { area rect (90, 20) (100, 30) }
task cut { op cut; zone pad; by class dozer; max_cut 0.5 ft per pass; spoil -> [small, big];
           until residual(pad).high < 0.15 ft }
"""
    model, diags = check(parse(src))
    assert not has_errors(diags), [d.msg for d in diags]
    assert fill.holds(model, "small") == 0.0 and fill.room(model, "big") == float("inf")
    logs: list[str] = []
    s = Sim(model, str(tmp_path), log=logs.append, events=Events.none(), max_minutes=600)
    assert s.stock["small"] == 0.0
    s.run()
    most = fill.room(model, "small") / s.u ** 3
    assert 0.9 * most < s.stock["small"] <= most + 1e-6 and s.stock["big"] > most      # filled, and the rest went on
    assert sum("stockpile small is full" in ln for ln in logs) == 1
