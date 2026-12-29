"""Quantities before the job (`dirtlathe takeoff`), checked against figures worked out by hand."""
import json
import os

import numpy as np
import pytest
from conftest import EXAMPLE, EXAMPLES

from dirtlathe.checker import check, has_errors
from dirtlathe.cli import load, main
from dirtlathe.landxml import write_grid_tin
from dirtlathe.parser import parse
from dirtlathe.sim import Events, Sim
from dirtlathe.takeoff import YD3, slope_limit, slopes, takeoff, text, truck_size
from dirtlathe.units import Quantity

# A flat 100 x 100 m field at 10 m. The west half goes down 0.5 m, the east half up 0.5 m.
SITE = """dirtlathe 0.0.2
site f {{ crs "LOCAL:m"; units m; design "d.xml"; existing "e.xml"; boundary rect (0, 0) (100, 100); grid 1 m {site} }}
probe p {{ kind static; sensor lidar; rate 5 min; accuracy 0.02 m }}
machine d {{ class dozer; blade 3 m {mach} }}
machine x {{ class excavator; bucket_width 1 m }}
zone low {{ role cut; area rect (0, 0) (50, 100); tolerance ±0.03 m }}
zone high {{ role fill; area rect (50, 0) (100, 100); tolerance ±0.03 m; lift 20 cm {high} }}
stockpile sp {{ area rect (110, 0) (120, 10); available 0 m3 }}
{more}
task cut {{ op cut; zone low; by class dozer; spoil -> high; until residual(low).high < 0.05 m }}
"""


def field(tmp_path, up=0.5, **parts):
    """The field's program and surfaces, checked."""
    xs, ys = np.arange(-1.0, 122.0), np.arange(-1.0, 122.0)
    gx, _ = np.meshgrid(xs, ys)
    write_grid_tin(str(tmp_path / "e.xml"), "EG", xs, ys, np.full(gx.shape, 10.0), "m")
    write_grid_tin(str(tmp_path / "d.xml"), "FG", xs, ys, np.where(gx < 50, 9.5, 10.0 + up), "m")
    src = SITE.format(**{"site": "", "mach": "", "high": "", "more": "", **parts})
    model, diags = check(parse(src))
    assert not has_errors(diags), [d.msg for d in diags]
    return model


def test_cut_fill_and_what_has_to_be_brought(tmp_path):
    """2,500 m3 each way. Earth that swells to 1.3 and packs to 0.9 of its bank volume falls short of its own fill."""
    r = takeoff(field(tmp_path, site="; swell 1.3; shrink 0.9"), str(tmp_path), truck_m3=10.0)
    assert r["volume_unit"] == "m3" and r["cut_bank"] == pytest.approx(2500, rel=0.02)
    assert r["fill_compacted"] == pytest.approx(2500, rel=0.02)
    assert r["fill_needs_bank"] == pytest.approx(r["fill_compacted"] / 0.9, abs=0.2)
    assert r["import_bank"] == pytest.approx(r["fill_needs_bank"] - r["cut_bank"], abs=0.2) and r["export_bank"] == 0
    assert r["import_loose"] == pytest.approx(r["import_bank"] * 1.3, abs=0.2)
    assert r["truck_loads"] == {"import": -(-r["import_loose"] // 10), "export": 0}
    assert r["zones"]["low"]["area"] == 5000 and r["zones"]["low"]["fill"] == 0.0
    assert not any("states no soil" in n for n in r["notes"])


def test_what_is_on_hand_is_not_brought_and_what_is_left_over_is_hauled(tmp_path):
    """Earth in a stockpile counts against the shortage; a smaller fill leaves some over."""
    m = field(tmp_path, site="; swell 1.3; shrink 0.9")
    m.stockpiles["sp"]["available"] = Quantity(100.0, "m3")
    r = takeoff(m, str(tmp_path))
    assert r["on_hand_bank"] == 100
    assert r["import_bank"] == pytest.approx(r["fill_needs_bank"] - r["cut_bank"] - 100, abs=0.2)
    assert r["import_bank"] > 0
    r = takeoff(field(tmp_path, up=0.2), str(tmp_path))
    # 2,500 out and 1,000 in; and the metre next to the step is a ramp from 9.5 to 10.2 m, 0.15 m deep and not 0.5:
    # 35 less.
    assert r["import_bank"] == 0 and r["export_bank"] == pytest.approx(1465, abs=1)
    assert any("states no soil" in n for n in r["notes"])


def test_stone_topsoil_and_a_pipe(tmp_path):
    """Stone lowers the earthwork by its thickness; topsoil comes off first; a trench is its width by its depth."""
    more = ('stockpile t { area rect (110, 20) (120, 30); material topsoil }\n'
            'stockpile s { area rect (110, 40) (120, 50); material "No. 57" }\n'
            'pipe w { along [(10, 20), (10, 80)]; invert 8.0 m; diameter 300 mm; material RCP }\n')
    r = takeoff(field(tmp_path, site="; topsoil 10 cm", high='; layer "No. 57" 20 cm', more=more), str(tmp_path))
    assert r["topsoil_strip_bank"] == pytest.approx(1000, rel=0.02)
    # Bare of its topsoil the west has 0.4 m to lose; the east rises 0.5 m, less 0.2 of stone, plus 0.1 stripped.
    assert r["cut_bank"] == pytest.approx(2000, rel=0.02) and r["fill_compacted"] == pytest.approx(2000, rel=0.02)
    stone = r["materials"]["No. 57"]
    p = r["pipes"]["w"]
    assert p["length"] == 60.0 and p["dig"] == pytest.approx(p["width"] * 60 * (9.5 - 8.0 + 0.1524), rel=0.02)
    bedding = p["width"] * 60 * 0.1524
    assert 1000 + bedding < stone["in_place"] < 1000 + p["dig"]         # the layer, the bedding, and the haunching
    assert stone["weight"] == pytest.approx(stone["in_place"] * 1.75, rel=0.15)                      # tonnes
    assert p["dig"] > p["backfill"] > 0


def test_it_agrees_with_the_simulator():
    """What the job moves in the simulator is what the takeoff said, within the finish tolerance over the pad."""
    r = takeoff(load(EXAMPLE), EXAMPLES)
    done = Sim(load(EXAMPLE), EXAMPLES, log=lambda _: None, events=Events.none()).run()
    assert r["cut_bank"] == pytest.approx(done["cut_bank_yd3"], rel=0.03)


def test_steep_ground_is_named(tmp_path):
    """A 1 m step is 1 m over a machine's length, 33 %: over the default, and under a machine that may take 40 %."""
    r = takeoff(field(tmp_path), str(tmp_path))
    note = next(n for n in r["notes"] if "STEEP" in n)
    assert "33" in note and "max_slope" in note
    m = field(tmp_path, mach="; max_slope 40 %")
    assert slope_limit(m.machines["d"]) == pytest.approx(0.4)
    m.machines["x"]["max_slope"] = m.machines["d"]["max_slope"]
    assert not any("STEEP" in n for n in takeoff(m, str(tmp_path))["notes"])


def test_slopes_of_a_plane():
    """A plane has one slope everywhere, whichever way it falls, in feet as in metres."""
    gx, gy = np.meshgrid(np.arange(20.0), np.arange(15.0))
    s = slopes(0.3 * gx * 2 - 0.4 * gy * 2, 2.0, 0.3048)
    assert s.shape == gx.shape and np.allclose(s, 0.5)
    assert (slopes(np.ones((1, 5)), 1.0, 1.0) == 0).all()


def test_the_command(capsys):
    """A page for people, or JSON; a truck is a volume."""
    main(["takeoff", os.path.join(EXAMPLES, "pad_north_full.dirt"), "--truck", "14 yd3"])
    out = capsys.readouterr().out
    assert "Topsoil stripped" in out and "NCDOT Class B riprap" in out and "Truck loads" in out and "1926.651" in out
    main(["takeoff", EXAMPLE, "--json"])
    r = json.loads(capsys.readouterr().out)
    assert r["volume_unit"] == "yd3" and "truck_loads" not in r and "Cut" in text(r)
    assert truck_size("14") == pytest.approx(14 * YD3) and truck_size("10 m3") == 10
    for bad in ("big", "14 ft", "0 yd3"):
        with pytest.raises(ValueError, match="--truck"):
            truck_size(bad)
