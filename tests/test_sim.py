"""Simulator invariants and behaviour. These are properties of the model, not tuned outputs."""
import gc
import os
import shutil
import tracemalloc

import numpy as np
import pytest
from conftest import EXAMPLE, EXAMPLES

from dirtlathe.checker import check, has_errors
from dirtlathe.parser import parse
from dirtlathe.sim import Beliefs, Events, Sim, Soil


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
