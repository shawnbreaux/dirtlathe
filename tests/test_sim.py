"""Simulator invariants and behaviour. These are properties of the model, not tuned outputs."""
import gc
import os
import shutil
import tracemalloc

import numpy as np
import pytest
from conftest import EXAMPLE, EXAMPLES

from dirtlathe.checker import check, has_errors
from dirtlathe.evaluate import evaluate
from dirtlathe.parser import parse
from dirtlathe.sim import Beliefs, Events, Sim, Soil, _overlap, _room


def quiet(model, **kw):
    """A simulator for `model` that prints nothing."""
    return Sim(model, base_dir=EXAMPLES, log=lambda *a: None, **kw)


@pytest.mark.parametrize("open_loop", [False, True])
def test_volume_ledger_balances(example_model, open_loop):
    """Soil is neither created nor lost: every change to the ground is accounted for, to a millionth of a cubic foot."""
    r = quiet(example_model, open_loop=open_loop).run()
    assert abs(r["ledger_error"]) < 1e-6


def test_deterministic_for_a_seed(example_model):
    """The same seed gives exactly the same run; another seed gives another."""
    a, b = quiet(example_model, seed=3).run(), quiet(example_model, seed=3).run()
    assert a == b
    assert quiet(example_model, seed=4).run()["true_ground"] != a["true_ground"]


def test_model_is_not_mutated(example_model):
    """Running a site does not change the checked program it was given."""
    import copy
    before = copy.deepcopy(example_model)
    quiet(example_model).run()
    assert repr(before) == repr(example_model)


def test_inflight_windows_never_overlap(example_model):
    """No two machines are ever given overlapping work areas at the same time."""
    class Checked(Sim):
        """A simulator that checks, each time a pass is planned, that no two windows in progress overlap."""
        def plan_pass(self, m, name, speed_cap):
            """Plan as usual, then compare every pair of windows in progress."""
            ok = super().plan_pass(m, name, speed_cap)
            ws = [p.window for p in self.inflight.values() if p.window is not None]
            for i, a in enumerate(ws):
                for b in ws[i + 1:]:
                    assert not (a[0].start < b[0].stop and b[0].start < a[0].stop
                                and a[1].start < b[1].stop and b[1].start < a[1].stop)
            return ok
    assert Checked(example_model, base_dir=EXAMPLES, log=lambda *a: None).run()["finished"]


def test_ground_is_frozen_during_a_stop(example_model):
    """While a rule says stop, the true ground does not change at all: no machine keeps working."""
    class Watch(Sim):
        """A simulator that keeps a copy of the ground at every step during which a stop is in force."""
        def _loop(self):
            """Wrap the rule evaluation to take the copies, then run as usual."""
            self.frozen = []
            orig = self.apply_rules

            def rules():
                """The rules' effects, with a copy of the ground kept whenever they say stop."""
                eff = orig()
                if eff["stop"]:
                    self.frozen.append(self.z.copy())
                return eff
            self.apply_rules = rules
            super()._loop()
    s = Watch(example_model, base_dir=EXAMPLES, log=lambda *a: None)
    s.run()
    assert len(s.frozen) > 4
    for z in s.frozen[1:]:
        np.testing.assert_array_equal(z, s.frozen[0])


def test_exclusion_zone_is_never_touched(example_src):
    """An exclusion zone and its buffer (here a 4 ft well with 6 ft around it, 16 x 16 cells) end the job exactly as
    they started.
    """
    src = example_src.replace(
        "stockpile sp1", "zone well { role exclusion; area rect (20, 40) (24, 44); buffer 6 ft }\nstockpile sp1")
    model, diags = check(parse(src))
    assert not has_errors(diags)
    s = quiet(model)
    s.run()
    assert s.excl.sum() == (4 + 12) ** 2
    np.testing.assert_array_equal(s.z[s.excl], s.z_start[s.excl])


def test_control_nothing_unknown_means_open_loop_is_unbiased(example_model):
    """Falsification check: with correct soil beliefs and noiseless blades there is nothing for feedback to
    correct. Open loop must then be unbiased and meet the program's own completion rule on the true ground,
    so any open-loop failure elsewhere is caused by the belief error, not by the simulator."""
    soil = Soil(cut_error=0.0, finish_error_m=0.0)
    s = quiet(example_model, open_loop=True, soil=soil, beliefs=Beliefs(soil.swell, soil.keep),
              events=Events.none())
    r = s.run()
    belief = s.pred - s.p_loose * (1 - s.est_keep)
    assert abs(float((s.z - belief).mean())) < 0.005                 # site units (ft)
    assert r["true_ground"]["within_tolerance_pct"] >= 95.0          # in_tolerance(pad) holds on true ground


def test_feedback_corrects_execution_noise_alone(example_model):
    """With the soil known exactly, so that only blade error is left, measuring and correcting still beats working
    blind.
    """
    soil = Soil()
    right = Beliefs(swell=soil.swell, keep=soil.keep)
    o, c = (quiet(example_model, open_loop=ol, soil=soil, beliefs=right, events=Events.none()).run()
            for ol in (True, False))
    assert c["true_ground"]["within_tolerance_pct"] > o["true_ground"]["within_tolerance_pct"]


def test_closed_loop_recovers_soil_factors(example_model):
    """The planner starts with wrong swell and compaction factors and learns the true ones from surveys."""
    r = quiet(example_model).run()
    me = r["material_estimates"]
    assert r["finished"] and r["true_ground"]["within_tolerance_pct"] > 95
    assert abs(me["keep"] - me["true_keep"]) < 0.03 and abs(me["swell"] - me["true_swell"]) < 0.05


def test_no_memory_or_file_handles_retained(example_model, tmp_path):
    """Eight runs in a row leave under 200 kB behind and no extra open files."""
    fd_dir = f"/proc/{os.getpid()}/fd"
    gc.collect()                                     # earlier tests' garbage is not this test's business
    fds = len(os.listdir(fd_dir)) if os.path.isdir(fd_dir) else None
    quiet(example_model).run()                       # warm numpy's internal caches
    gc.collect()
    tracemalloc.start()
    base = tracemalloc.get_traced_memory()[0]
    for seed in range(8):
        quiet(example_model, seed=seed).run(wire_path=str(tmp_path / "w.jsonl"))
    gc.collect()
    grown = tracemalloc.get_traced_memory()[0] - base
    tracemalloc.stop()
    assert grown < 200_000, f"{grown} bytes retained after 8 runs"
    if fds is not None:
        assert len(os.listdir(fd_dir)) == fds


def test_wire_file_closed_on_error(example_model, tmp_path):
    """If the run crashes, the message log file is still closed."""
    class Boom(Sim):
        """A simulator whose planner always fails."""
        def plan_pass(self, *a):
            """Fail."""
            raise RuntimeError("boom")
    s = Boom(example_model, base_dir=EXAMPLES, log=lambda *a: None)
    with pytest.raises(RuntimeError):
        s.run(wire_path=str(tmp_path / "w.jsonl"))
    assert s.wire_out is None


# The first three outputs of the specified random generator for seed 7.
REFERENCE_U64 = [14232521865600346940, 9648886400068060533, 13633754720362554755]


def test_rng_reference_values():
    """Pinned values: any implementation of the spec'd generator must reproduce these exactly."""
    from dirtlathe.rng import CounterRNG
    r = CounterRNG(7)
    assert [int(v) for v in r._u64(3)] == REFERENCE_U64
    n = CounterRNG(1).normal(0.0, 1.0, 100_000)
    assert abs(n.mean()) < 0.01 and abs(n.std() - 1) < 0.01 and np.abs(n).max() <= 6


def test_of_several_speed_limits_in_force_the_lowest_holds(tmp_path):
    """Three `slow` rules active at once: machines are held to the lowest of their limits (2 mph), whatever order
    the rules are written in. (The last one read used to win.)"""
    for f in ("pad_north_design.xml", "pad_north_existing.xml"):
        shutil.copy(os.path.join(EXAMPLES, f), tmp_path)
    with open(EXAMPLE, encoding="utf-8") as f:
        src = f.read()
    src += "".join(f"rule slow_{n} {{ when age(overhead) >= 0 min; do slow all {v} mph }}\n"
                   for n, v in (("a", 3), ("b", 2), ("c", 4)))
    m, diags = check(parse(src))
    assert not has_errors(diags)
    s = Sim(m, str(tmp_path), events=Events.none(), log=lambda x: None)
    assert str(s.apply_rules()["slow"]) == "2 mph"


def test_a_rule_that_cannot_be_worked_out_holds(tmp_path):
    """A rule whose condition comes to 0 / 0 (not-a-number) cannot be told true or false. One that stops, holds or
    pauses work is then taken as holding, wherever the not-a-number sits, under `not` too: it used to count as
    false, so the rule kept quiet, and under `not` as true. A rule that lets work go on (`resume`) does not act on
    it, a task is not finished by it, and a rule that can be worked out is as before."""
    from dirtlathe.evaluate import evaluate
    for f in ("pad_north_design.xml", "pad_north_existing.xml"):
        shutil.copy(os.path.join(EXAMPLES, f), tmp_path)
    with open(EXAMPLE, encoding="utf-8") as f:
        src = f.read()
    nan = "(elapsed() - elapsed()) / 0"                       # 0 s / 0
    src += (f"rule plain {{ when {nan} > 1 min; do stop all }}\n"
            f"rule negated {{ when not ({nan} > 1 min); do hold all }}\n"
            f"rule joined {{ when {nan} > 1 min and elapsed() >= 0 min; do pause all }}\n"
            f"rule settled {{ when {nan} > 1 min and elapsed() < 0 min; do stop all }}\n"
            f"rule go_on {{ when {nan} > 1 min; do resume all }}\n"
            f"rule known {{ when elapsed() / 0 < 1 min; do stop all }}\n")   # 0 / 0 again, at the start of the job
    m, diags = check(parse(src))
    assert not has_errors(diags), [d.msg for d in diags]
    s = Sim(m, str(tmp_path), events=Events.none(), log=lambda x: None)
    eff = s.apply_rules()
    assert {n for n, on in s.active_rules.items() if on} >= {"plain", "negated", "joined", "known"}
    assert not s.active_rules["settled"] and not s.active_rules["go_on"]     # `and false` is false whatever x is
    assert eff["stop"] and eff["hold"]
    s.t = 5.0                                                 # five minutes in, `elapsed() / 0` is an infinity:
    s.apply_rules()                                           # that can be told, and it is not under 1
    assert not s.active_rules["known"] and s.active_rules["plain"]
    cond = parse(f"dirtlathe 0.0.1\ntask t {{ until {nan} > 1 min }}\n").decls[0].get("until").args[0]
    assert evaluate(cond, s) is False                         # an `until` is not met by it



def test_a_second_site_built_from_the_same_program_runs_as_the_first():
    """A site adds tasks to the program it is built from: the strips, the pipe's steps, the layers. Built again
    from the same loaded program, it must replace the first site's tasks with its own, not add a
    second set beside them. It did, and the run ended in `KeyError: 'strip_pad'` at its first cycle."""
    with open(os.path.join(EXAMPLES, "pad_north_full.dirt"), encoding="utf-8") as f:
        model, diags = check(parse(f.read()))
    assert not has_errors(diags)
    written = list(model.tasks)
    first = quiet(model, events=Events.none())
    tasks, order = list(model.tasks), list(model.order)
    waits = {n: list(t.get("after", [])) for n, t in model.tasks.items()}
    assert len(tasks) > len(written)                         # the site added its own
    report = first.run()
    second = quiet(model, events=Events.none())
    assert (list(model.tasks), list(model.order)) == (tasks, order)
    assert second.run() == report
    # A task of the program's own waits for the same tasks as after the first: nothing is added twice.
    assert {n: t.get("after", []) for n, t in model.tasks.items()} == waits


@pytest.mark.parametrize("well", ["(20, 40) (24, 44)", "(100, 40) (120, 60)", "(150, 60) (154, 64)"])
def test_a_job_with_an_exclusion_inside_its_zones_ends(example_src, well):
    """A strip that any exclusion touched was not used at all, and a roller's strip is as long as the zone: beside a
    4 ft well the whole width of the fill stayed loose, and a cut kept a rim. The job ran until its time was up. Now
    everything the tool has room for is worked, and the exclusion is still not touched."""
    src = example_src.replace(
        "stockpile sp1", f"zone well {{ role exclusion; area rect {well}; buffer 6 ft }}\nstockpile sp1")
    model, diags = check(parse(src))
    assert not has_errors(diags)
    s = quiet(model)
    s.run()
    assert all(t is not None for t in s.done_at.values()), s.done_at
    assert not ((s.loose > 1e-9) & ~s.excl).any()
    np.testing.assert_array_equal(s.z[s.excl], s.z_start[s.excl])


def test_a_strip_beside_an_exclusion_has_room_for_the_tool(example_model):
    """A strip fitted in beside an exclusion is as wide as the tool, no shorter than that, and clear of the exclusion
    and of passes under way. A gap that is narrower than the tool is left alone."""
    s = quiet(example_model)
    mk = np.zeros_like(s.excl)
    mk[20:60, 20:60] = True
    s.excl[:] = False
    s.excl[35:41, 35:41] = True
    left, taken = mk & ~s.excl, []
    while (w := s._beside(left.astype(float), mk, 7.0, 1e9, taken[-1:])) is not None:
        assert w[0].stop - w[0].start == 7 and w[1].stop - w[1].start >= 7
        assert not s.excl[w].any() and not any(_overlap(w, b) for b in taken[-1:])
        left[w] = False
        taken.append(w)
        assert len(taken) < 60
    assert not left.any()
    s.excl[:] = True
    s.excl[30:36, 20:60] = False                                 # six cells of room for a tool of seven
    assert s._beside((mk & ~s.excl).astype(float), mk, 7.0, 1e9, []) is None


def test_a_hole_in_a_survey_does_not_spoil_the_soil_factors(example_model):
    """Cells a scan has no height for are not-a-number. One of them where fill was placed or rolled made the sum over
    all of them not-a-number, then the soil factor, and then every plan after it."""
    s = quiet(example_model)
    s.ingest_survey(s.z.copy(), "overhead")
    cells, start = np.zeros_like(s.excl), s.meas.copy()
    cells[10:40, 10:40] = True
    for touched, book, rose, name in ((s.touched_dep, s.dep_pred, 1.1, "est_swell"),
                                      (s.touched_comp, s.loose_rolled_pred, -0.2, "est_keep")):
        for a in (s.touched_dep, s.touched_comp, s.touched_other):
            a[:] = False
        touched[cells], book[cells] = True, 1.0
        before = getattr(s, name)
        s.prev_meas, s.meas = start.copy(), start + np.where(cells, rose, 0.0)
        s.meas[12, 12] = s.prev_meas[20, 20] = np.nan             # one hole in each survey
        s.replan()
        assert getattr(s, name) == pytest.approx(min(before * rose, 1.8) if rose > 0 else 1 + rose), name


def test_a_comparison_with_an_infinity_is_as_it_should_be(example_src):
    """A reading divided by zero is an infinity. The small allowance for rounding grew with it, so `inf <= 50` was
    true and `inf > 50` false: a rule that should stop the work did not."""
    model, _ = check(parse(example_src))
    s = quiet(model)
    for text, want in (("1 / 0 > 50", True), ("1 / 0 >= 50", True), ("1 / 0 <= 50", False), ("1 / 0 < 50", False),
                       ("50 < 1 / 0", True), ("50 >= 1 / 0", False), ("1 / 0 == 50", False), ("1 / 0 != 50", True),
                       ("1 / 0 == 1 / 0", True), ("1 / 0 != 1 / 0", False), ("1 / 0 <= 1 / 0", True),
                       ("(0 - 1) / 0 < 50", True), ("(0 - 1) / 0 >= 50", False)):
        rule, diags = check(parse(example_src + f"\nrule r {{ when {text}; do stop all }}\n"))
        assert not has_errors(diags), diags
        assert evaluate(rule.rules["r"]["when"], s) is want, text
    # Two conditions compared, one of which cannot be told: that ended the controller with a TypeError.
    rule, diags = check(parse(example_src + "\nrule r { when (0 / 0 > 1) == done(strip_A); do stop all }\n"))
    assert not has_errors(diags), diags
    assert evaluate(rule.rules["r"]["when"], s, unknown=True) is True
    assert evaluate(rule.rules["r"]["when"], s) is False


def two_exclusions(src: str, gap: float) -> str:
    """The example with two exclusions in its fill zone, `gap` feet apart."""
    zones = [f"zone w{x} {{ role exclusion; area rect ({x:g}, 40) ({x + 15:g}, 60) }}\n" for x in (110, 125 + gap)]
    return src.replace("stockpile sp1", "".join(zones) + "stockpile sp1", 1)


@pytest.mark.parametrize("gap", [4, 6])
def test_a_gap_too_narrow_for_the_tool_is_left_to_a_person(example_src, gap):
    """Fill was placed between two exclusions where the 7 ft roller has no room. It stayed loose, the zone never came to
    95 %, and the job ran until its time was up. Now no machine works there, and a person is told where it is: ground
    that was not rolled must not pass for ground that was."""
    model, diags = check(parse(two_exclusions(example_src, gap)))
    assert not has_errors(diags)
    said: list[str] = []
    s = Sim(model, base_dir=EXAMPLES, log=said.append, events=Events.none())
    r = s.run()
    assert r["finished"] and not (s.loose[~s.excl] > 1e-9).any()
    found = next(p for p in r["by_hand"] if p["zone"] == "C")
    assert (found["from"], found["to"], found["area"]) == ([125.0, 40.0], [125.0 + gap, 60.0], gap * 20.0)
    assert found["task"] == "compact_C" and found["tool"] == 7.0
    assert any("BY HAND" in line and "zone C" in line and f"{gap * 20} ft2" in line for line in said)
    between = np.zeros_like(s.excl)
    between[40:60, 125:125 + gap] = True
    assert between.sum() == gap * 20 and not s.excl[between].any()
    np.testing.assert_array_equal(s.z[between], s.z_start[between])              # nothing was put there or taken away


def test_a_gap_wide_enough_for_the_tool_is_worked(example_src):
    """Nine feet between the exclusions: the 7 ft roller goes in, the 10 ft dozer that finishes the pad does not. A site
    without an exclusion has nothing to do by hand."""
    model, _ = check(parse(two_exclusions(example_src, 9)))
    s = quiet(model, events=Events.none())
    r = s.run()
    assert r["finished"] and {p["zone"] for p in r["by_hand"]} == {"pad"}
    assert (s.z[45:55, 126:133] != s.z_start[45:55, 126:133]).any()              # filled and rolled
    assert quiet(check(parse(example_src))[0]).by_hand == []


def test_room_for_a_tool_is_what_a_square_can_cover():
    """`_room` against the plain way of finding it: put the square everywhere and mark what it covers."""
    rng = np.random.default_rng(1)
    for _ in range(200):
        shut = rng.random((rng.integers(1, 18), rng.integers(1, 18))) < rng.choice([0, 0.02, 0.1])
        wide = int(rng.integers(1, 8))
        h, w = min(wide, shut.shape[0]), min(wide, shut.shape[1])
        want = np.zeros_like(shut)
        for j in range(shut.shape[0] - h + 1):
            for i in range(shut.shape[1] - w + 1):
                if not shut[j:j + h, i:i + w].any():
                    want[j:j + h, i:i + w] = True
        np.testing.assert_array_equal(_room(shut, wide), want)


def test_a_finish_zone_wholly_inside_an_exclusion_still_has_a_report(example_src):
    """Nothing in it may be worked, so the report says how the ground there is and does not fail for want of cells."""
    src = example_src.replace(
        "stockpile sp1", "zone keep { role exclusion; area rect (0, 0) (160, 100) }\nstockpile sp1", 1)
    s = quiet(check(parse(src))[0], max_minutes=30)
    r = s.run()
    assert r["zone"] == "pad" and r["true_ground"]["within_tolerance_pct"] < 50
    np.testing.assert_array_equal(s.z, s.z_start)


def test_a_condition_is_not_a_number(example_src):
    """`(0 / 0 > 1) + 1` passed the checker and ended the run with a TypeError."""
    for text in ("(0 / 0 > 1) + 1", "1 - done(strip_A)", "2 * (elapsed() > 1 min) > 1", "(elapsed() > 1 min) / 2 > 0"):
        _, diags = check(parse(example_src + f"\nrule r {{ when {text}; do stop all }}\n"))
        assert any("not on a true/false condition" in d.msg for d in diags if has_errors([d])), text


def test_in_tolerance_of_a_stockpile_does_not_end_the_run(example_src):
    """The conditions take a stockpile where they take a zone. `in_tolerance(sp1)` passed the check and then ended
    the run with a KeyError: a stockpile has no tolerance of its own. It gets the 0.1 ft of a zone that states none."""
    model, diags = check(parse(example_src.replace("until in_tolerance(pad)", "until in_tolerance(sp1)")))
    assert not has_errors(diags)
    s = quiet(model, events=Events.none())
    assert s.tolerance("sp1") == pytest.approx(0.1 * 0.3048) and s.tolerance("pad") == pytest.approx(0.1 * 0.3048)
    until = model.tasks["finish_pad"]["until"]
    assert evaluate(until, s) in (True, False)                 # the condition itself can be worked out


def test_area_where_compares_for_equal_and_unequal(example_src):
    """`==` and `!=` are comparisons like the other four, and passed the check; in `area where` they ended the run
    with KeyError('=='). They compare cell by cell, to within the rounding a change of units leaves."""
    from dirtlathe import ast as A
    from dirtlathe.grid import cell_eval
    actual, design = np.array([[1.0, 2.0, 3.0]]), np.array([[1.0, 2.5, 3.0]])
    tree = parse("dirtlathe 0.0.1\nzone z { role cut; area where residual == 0 ft }\n")
    where = next(s for d in tree.decls for s in d.stmts if s.key == "area").args[1]
    assert cell_eval(where, actual, design, 0.3048).tolist() == [[True, False, True]]
    unequal = A.BinOp("!=", where.left, where.right, where.pos)
    assert cell_eval(unequal, actual, design, 0.3048).tolist() == [[False, True, False]]
    # Rounding noise is not a difference, a tenth of a millimetre is, and a cell with no height is neither.
    noisy = np.array([[1.0 + 1e-13, 2.5 + 1e-4 / 0.3048, np.nan]])
    assert cell_eval(where, noisy, design, 0.3048).tolist() == [[True, False, False]]
    assert cell_eval(unequal, noisy, design, 0.3048).tolist() == [[False, True, False]]
    # Two conditions compared, and a condition of numbers alone: each ended the run in its own way.
    def cond(text):
        tree = parse(f"dirtlathe 0.0.1\nzone z {{ role cut; area where {text} }}\n")
        return next(s for d in tree.decls for s in d.stmts if s.key == "area").args[1]
    both = cell_eval(cond("(residual > -1 ft) == (design > 2.2 ft)"), actual, design, 1.0)
    assert both.tolist() == [[True, False, True]]             # (0, -0.5, 0 over -0.3 m) against (1, 2.5, 3 over 0.67 m)
    assert bool(cell_eval(cond("1 / 0 > 0"), actual, design, 1.0)) is True
    # An infinity is the same as itself and as nothing else; and what is no number is neither the same nor different.
    assert bool(cell_eval(cond("1 / 0 == 1 / 0"), actual, design, 1.0)) is True
    assert bool(cell_eval(cond("1 / 0 != 1 / 0"), actual, design, 1.0)) is False
    assert bool(cell_eval(cond("1 / 0 == 5"), actual, design, 1.0)) is False
    assert bool(cell_eval(cond("1 / 0 != 5"), actual, design, 1.0)) is True
    assert bool(cell_eval(cond("0 / 0 == 0 / 0"), actual, design, 1.0)) is False
    assert bool(cell_eval(cond("0 / 0 != 5"), actual, design, 1.0)) is False
    assert bool(cell_eval(cond("not (1 < 2)"), actual, design, 1.0)) is False


def test_a_task_no_passes_are_planned_for_is_said_at_the_start(example_src):
    """`op haul`: the planner makes no pass for it. The run used to say nothing and wait; it says so once, at the
    start, and the task is done when its `until` holds."""
    src = example_src.replace("machine dz1 {", "machine dz1 { caps [cut, push, spread, finish, haul];", 1)
    i = src.index("task finish_pad")
    src = src[:i] + src[i:].replace("op    finish", "op    haul", 1)
    model, diags = check(parse(src))
    assert not has_errors(diags), [d.msg for d in diags if d.level == "error"]
    lines: list[str] = []
    Sim(model, base_dir=EXAMPLES, log=lines.append, events=Events.none())
    assert sum("NOT PLANNED: task finish_pad" in ln for ln in lines) == 1


def test_a_bucket_is_as_wide_as_the_program_says(example_src):
    """A machine works as wide as its blade, drum or bucket. A loader's `bucket_width` was passed over, and it was
    taken to be 8 ft wide."""
    src = example_src.replace("machine dz1 {",
                              "machine ld1 { class ctl; bucket_width 3.5 ft; lift 500 lb }\nmachine dz1 {")
    model, diags = check(parse(src))
    assert not has_errors(diags), [d.msg for d in diags if d.level == "error"]
    s = quiet(model, events=Events.none())
    assert s.machines["ld1"].width == pytest.approx(3.5) and s.machines["dz1"].width == pytest.approx(12.0)
