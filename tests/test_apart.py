"""`proximity(a, b)` measures between what it names. It used to give the distance between a person and the nearest
machine whatever was asked, so a rule to keep two machines apart passed the check and never acted."""
import math

import pytest
from conftest import EXAMPLES

from dirtlathe import wire
from dirtlathe.checker import check, has_errors
from dirtlathe.parser import parse
from dirtlathe.sim import Events, Sim

pytest.importorskip("paho.mqtt")
from dirtlathe.runtime import controller as rc

FT = 0.3048


class _Bus:
    """A bus that keeps what is sent and brings nothing."""

    def __init__(self) -> None:
        """Nothing sent yet."""
        self.sent: list[tuple[str, dict]] = []

    def pub(self, topic, msg, **k):
        """Keep it."""
        self.sent.append((topic, msg))


def site(rule: str, live: bool = False, people: bool = False):
    """A controller for the pad example with `rule` in place of its rule about people, and what it logs."""
    with open(f"{EXAMPLES}/pad_north.dirt", encoding="utf-8") as f:
        src = f.read()
    old = src[src.index("rule people_near_machines"):src.index("rule overhead_stale")]
    model, diags = check(parse(src.replace(old, (old if people else "") + rule)))
    assert not has_errors(diags), [d.msg for d in diags]
    logs: list[str] = []
    return rc.Controller(model, EXAMPLES, _Bus(), rc.Clock(0, 1, 1796108400.0), log=logs.append, live=live), logs


def put(c, **at) -> None:
    """Say where machines are, in feet."""
    for name, (x, y) in at.items():
        c.mstate[name].update(x=float(x), y=float(y))


APART = "rule apart { when proximity(machine, machine) < 40 ft; do stop all }\n"


def test_two_machines_too_close_are_stopped():
    """Any two machines; a machine is not near itself; one that has fallen silent counts where it was last seen."""
    c, _ = site(APART)
    assert c.proximity("machine", "machine") == math.inf                # nobody has said where it is
    put(c, dz1=(0, 0))
    assert c.proximity("machine", "machine") == math.inf
    put(c, dz2=(100, 0), rl1=(100, 60))
    assert c.proximity("machine", "machine") == pytest.approx(60 * FT) and not c.apply_rules()["stop"]
    assert c.proximity("dz1", "machine") == pytest.approx(100 * FT)
    assert c.proximity("dz1", "rl1") == pytest.approx(math.hypot(100, 60) * FT)
    put(c, rl1=(100, 39))
    c.mstate["rl1"]["conn"] = "connectionBroken"
    assert c.apply_rules()["stop"]
    assert any(m.get("command") == "stop" or m.get("action") == "stop" or "stop" in str(m) for _, m in c.bus.sent)


def test_a_person_near_one_named_machine():
    """`proximity(person, rl1)` looks at rl1 alone; `vehicle` counts whatever the people sensors report."""
    c, _ = site("rule r { when proximity(person, rl1) < 40 ft; do stop rl1 }\n")
    put(c, dz1=(0, 0), rl1=(200, 0))
    c.handle("dirtlathe/v0/pad_north/detection", wire.detection("pad_north", "cam", 1, "person", 10.0, 0.0))
    assert c.proximity("person", "rl1") == pytest.approx(190 * FT) == c.proximity("rl1", "person")
    assert c.proximity("person", "machine") == pytest.approx(10 * FT) == c.proximity("vehicle", "machine")
    assert c.proximity("person", "vehicle") == pytest.approx(10 * FT)
    c.handle("dirtlathe/v0/pad_north/detection", wire.detection("pad_north", "door", 1, "unknown", 0.0, 0.0,
                                                               radius=1e6))
    assert c.proximity("person", "rl1") == 0.0                          # somebody may be anywhere
    assert c.proximity("dz1", "rl1") == pytest.approx(200 * FT)         # which says nothing of the machines


def test_a_rule_between_machines_is_no_rule_about_people():
    """It does not make a site watched: an expected sensor still gets its warning, and a live site with no people sensor
    is not stopped by a rule that asks nothing of one."""
    c, _ = site(APART, live=True)
    assert not rc._has_people_rule(c.m) and not c.apply_rules()["stop"]
    c, _ = site(APART, live=True, people=True)
    assert rc._has_people_rule(c.m) and c.apply_rules()["stop"]         # nobody watches for people: stopped


def test_a_live_fleet_with_nothing_to_keep_it_apart_is_told():
    """Several machines and no such rule: said once at the start, on a real site only."""
    assert any("no rule to keep them apart" in ln for ln in site("", live=True)[1])
    assert not any("apart" in ln for ln in site(APART, live=True)[1] + site("")[1])
    assert rc._keeps_apart(parse("dirtlathe 0.0.2\nrule r { when not (proximity(a, b) >= 9 ft) and done(t); "
                                 "do stop all }\n").decls[0].get("when").args[0])


def test_the_simulator_brings_no_two_machines_together():
    """Its passes land whole: such a rule never acts there, and the scripted visitor does not set it off."""
    c, _ = site(APART)
    s = Sim(c.m, EXAMPLES, log=lambda _: None, events=Events(person=(0.0, 1e9)))
    assert s.proximity("machine", "machine") == math.inf and s.proximity("person", "machine") < 20
