"""The kinds of drive control: the script that works them, the kit's settings, what `preflight` makes of them, and the
list of machines. `test_sitl_controls.py` has them on the real firmware."""
from __future__ import annotations

import os
import re
import shutil
import subprocess

import pytest

from dirtlathe import controls, fieldkit
from dirtlathe.checker import ENUMS
from dirtlathe.cli import main
from dirtlathe.runtime.preflight import CONTROLS, CONTROLS_VERSION, _drive, script_params

ROOT = os.path.join(os.path.dirname(__file__), "..")
SCRIPT = os.path.join(ROOT, "dirtlathe", "drive_controls.lua")
NEW = ("one", "wheel", "pedals", "dozer")


def settings(name: str) -> dict[str, float]:
    """A settings file of the kit."""
    with open(os.path.join(ROOT, "examples", "field", name), encoding="utf-8") as f:
        return {k: float(v) for k, v in (ln.strip().split(",") for ln in f if ln.strip() and not ln.startswith("#"))}


def loaded(kind: str, board: str = "loader_pixhawk6c.param") -> dict[str, float]:
    """The autopilot with the board's file and then that for the controls on it, and its scripts running."""
    return {**settings(board), **settings(f"controls_{kind}.param"), "DLC_VERSION": CONTROLS_VERSION}


def test_the_script_on_the_autopilot():
    """The cases are in tests/lua/drive_controls_harness.lua, run by a real Lua."""
    harness = os.path.join(ROOT, "tests", "lua", "drive_controls_harness.lua")
    lua = next(filter(None, map(shutil.which, ("lua5.4", "lua5.3", "lua"))), None)
    if lua is None:                                    # no Lua program here: the same interpreter as a Python package
        lua54 = pytest.importorskip("lupa.lua54", reason="needs Lua 5.4 (or: pip install lupa)")
        vm = lua54.LuaRuntime()
        vm.globals().arg = vm.table(SCRIPT, CONTROLS_VERSION)
        with open(harness, encoding="utf-8") as f:
            vm.execute(f.read())                       # an assert that fails raises here
        return
    run = subprocess.run([lua, harness, SCRIPT, str(CONTROLS_VERSION)], capture_output=True, text=True, timeout=30)
    assert run.returncode == 0, run.stderr
    assert run.stdout.strip() == "all ok"


@pytest.mark.parametrize("board", ["loader.param", "loader_um982.param", "loader_pixhawk6c.param"])
@pytest.mark.parametrize("kind", NEW)
def test_a_file_for_the_controls_changes_nothing_else(kind, board):
    """Loaded after any of the board's files it leaves the engine's kill, the watchdog, the failsafes, the receiver and
    the log as they were, puts nothing on the relay's output, and `preflight` finds that kind and no other."""
    before, own = settings(board), settings(f"controls_{kind}.param")
    assert not [k for k in own if not re.match(r"SERVO[1-8]_|SCR_ENABLE$|TURN_RADIUS$", k)]
    assert own.get("SCR_ENABLE", 1) == 1 and before["SCR_ENABLE"] == 1
    p = loaded(kind, board)
    said = _drive(p, kind)
    assert said.ok is True, said
    assert _drive(p).ok is None                        # nobody has said what the machine has: a person has to look
    for other in CONTROLS:
        if other != kind:
            assert _drive(p, other).ok is False
    assert _drive(before).ok is True and _drive(before, kind).ok is False        # the board's file loaded again


def test_what_is_wrong_with_the_controls_is_found():
    """The script not running or another version's, an output missing or twice, an output with no travel the way it has
    to go, and leftovers of another kind."""
    for kind in ("one", "pedals", "dozer"):
        for wrong in ({"DLC_VERSION": CONTROLS_VERSION + 1}, {"SCR_ENABLE": 0}, {"SERVO7_FUNCTION": 0},
                      {"SERVO3_FUNCTION": 0}, {"SERVO6_FUNCTION": loaded(kind)["SERVO3_FUNCTION"]},
                      {"SERVO1_TRIM": 1950} if kind != "pedals" else {"SERVO4_TRIM": 1950}):
            assert _drive({**loaded(kind), **wrong}, kind).ok is False, (kind, wrong)
        assert set(script_params(loaded(kind))) >= {"DLC_VERSION", "SERVO3_TRIM", "SERVO3_REVERSED"}
        gone = loaded(kind)
        del gone["DLC_VERSION"]
        assert "drive_controls.lua is not running" in _drive(gone, kind).detail
    # A brake turned round has no travel left from its trim: it would never let go.
    assert _drive({**loaded("pedals"), "SERVO5_REVERSED": 1}, "pedals").ok is False
    turned = {"SERVO5_REVERSED": 1, "SERVO5_TRIM": 1900}
    assert _drive({**loaded("pedals"), **turned}, "pedals").ok is True
    assert _drive({**loaded("wheel"), "SERVO7_FUNCTION": 73}, "wheel").ok is False
    assert script_params(loaded("wheel")) == script_params(settings("loader.param")) == []


def test_the_script_and_preflight_are_one_version():
    """The number in the script is the one `preflight` asks for, and the outputs have the same numbers in both."""
    with open(SCRIPT, encoding="utf-8") as f:
        script = f.read()
    assert int(re.search(r"^local VERSION = (\d+)", script, re.M).group(1)) == CONTROLS_VERSION
    assert "local DRIVE, TURN = 94, 95" in script and "local PEDAL, SELECTOR, BRAKE = 96, 97, 98" in script
    # The two scripts share an autopilot: each needs a parameter table of its own.
    with open(os.path.join(ROOT, "dirtlathe", "kill_watchdog.lua"), encoding="utf-8") as f:
        other = re.search(r"^local PARAM_KEY = (\d+)", f.read(), re.M).group(1)
    assert re.search(r"^local PARAM_KEY = (\d+)", script, re.M).group(1) != other


def test_the_list_of_machines(capsys):
    """Every class a program can name has a machine in the list, every kind has its settings in the kit, every machine
    says where it was read, and no kind is said to have been tried on a machine."""
    rows = controls.machines()
    assert {r["class"] for r in rows} == ENUMS["machine.class"]
    assert set(controls.KINDS) == {*CONTROLS, "unknown"} and {r["kind"] for r in rows} <= set(controls.KINDS)
    for r in rows:
        assert all(r[k] for k in ("brand", "model", "how", "reach", "presence", "source", "where")), r
        assert r["url"].startswith("https://"), r
    for k, kind in controls.KINDS.items():
        files = re.findall(r"\w+\.(?:param|lua)", kind.settings)
        assert set(files) <= {*fieldkit.FILES, *fieldkit.SCRIPTS} and bool(files) == (k != "unknown")
        assert kind.status.startswith("simulated only") or kind.status == "not tested"
    main(["controls", "--class", "roller"])
    out = capsys.readouterr().out
    assert "Dynapac CA2500" in out and "controls_wheel.param" in out and "Toro" not in out
    assert "NONE OF THESE MACHINES HAS BEEN DRIVEN" in out
    main(["controls", "--brand", "toro", "--json"])
    assert "TX 700" in capsys.readouterr().out
    with pytest.raises(SystemExit):
        main(["controls", "--brand", "nobody"])
