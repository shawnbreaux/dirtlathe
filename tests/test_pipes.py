"""Pipes: trench width, bedding and embedment by national practice; the five steps of a trench in order, in the
simulator and against the simulated site; flowable fill poured by a mixer truck; pipes planned from LandXML; areas
a file marks only by material given a typical section; pipes drawn on the map."""
from __future__ import annotations

import math
import os
import shutil
from itertools import pairwise

import numpy as np
import pytest
from conftest import EXAMPLES
from test_aggregate import civil3d
from test_schedule import run_site

from dirtlathe import materials, pipes
from dirtlathe.checker import check
from dirtlathe.cli import load, main
from dirtlathe.parser import parse
from dirtlathe.sim import Sim
from dirtlathe.units import FT

IN = 0.0254


def test_trench_width_is_astm_d2321s_minimum():
    """The larger of OD + 16 in and 1.25 OD + 12 in: 16 in more for small pipe, 1.25 OD + 12 in for large."""
    assert pipes.trench_width(12 * IN) == pytest.approx(28 * IN)
    assert pipes.trench_width(48 * IN) == pytest.approx(72 * IN)


@pytest.mark.parametrize("key,d,od", [("rcp", 15, 15 + 2 * (15 / 12 + 1)), ("hdpe", 24, 24 * 1.18), ("pvc", 8, 8.6),
                                      ("cmp", 36, 37)])
def test_outside_diameters_follow_the_kind_of_pipe(key, d, od):
    """Concrete walls about D/12 + 1 in; corrugated plastic about 1.18 D outside; thin walls otherwise."""
    assert pipes.outside(materials.find_pipe(key), d * IN) / IN == pytest.approx(od)


def test_the_share_of_a_pipe_below_a_height_is_a_circular_segment():
    """Half below the springline, all below the crown, none below the invert."""
    assert pipes.below(1.0, 0.5) == pytest.approx(0.5)
    assert pipes.below(1.0, 1.2) == 1.0 and pipes.below(1.0, 0.0) == 0.0
    assert pipes.below(1.0, 0.25) == pytest.approx((math.acos(0.5) * 0.25 - 0.25 * math.sqrt(0.1875)) / (math.pi / 4))


@pytest.mark.parametrize("name,key,rigid", [("Concrete", "rcp", True), ("RCP", "rcp", True), ("N-12", "hdpe", False),
                                             ("ductile iron", "dip", True), ("SDR 35", "pvc", False),
                                             ("CMP", "cmp", False), ("clay", "vcp", True)])
def test_pipe_materials_are_found_in_a_pipes_own_words(name, key, rigid):
    """"Concrete" is RCP in a pipe's context; rigid pipe is haunched to its springline, flexible embedded over it."""
    m = materials.find_pipe(name)
    assert m.key == key and m.rigid is rigid


HEAD = """dirtlathe 0.0.2
site s { crs "LOCAL:ft"; units ft; design "d.xml" format landxml; existing "e.xml" format landxml }
probe p { kind static; rate 5 min; accuracy 0.05 ft }
machine ex { class excavator; bucket 1 yd3; bucket_width 3 ft; lift 8000 lb; weight 40000 lb }
stockpile st { area rect (50,50) (60,60); material "#57" }
stockpile sp { area rect (70,50) (80,60) }
"""


def test_a_pipe_resolves_to_national_practice():
    """15 in RCP: 6 in of No. 57 bedding, haunched to its springline, backfilled with the site's soil from its
    spoil, in a trench ASTM D2321 wide; 12 in HDPE embedded to 12 in over its crown."""
    m, d = check(parse(HEAD + 'pipe a { along [(0,0), (40,0)]; invert 95 ft 94 ft; diameter 15 in; material RCP }\n'
                              'pipe b { along [(0,10), (40,10)]; invert 96 ft; diameter 12 in; material HDPE; '
                              'backfill "flowable fill" }'))
    a, b = pipes.resolve(m, "a"), pipes.resolve(m, "b")
    assert a.bedding.label == "No. 57" and a.bed == pytest.approx(6 * IN) and a.embed == pytest.approx(a.od / 2)
    assert a.backfill.key == "site soil" and a.width == pytest.approx(pipes.trench_width(a.od))
    assert a.invert == pytest.approx((95 * FT, 94 * FT))
    assert b.embed == pytest.approx(b.od + 12 * IN) and b.invert == pytest.approx((96 * FT, 96 * FT))
    assert b.backfill.kind == "poured"
    assert any("no machine can pour" in x.msg for x in d)


@pytest.mark.parametrize("body,msg", [
    ("pipe a { along [(0,0)]; invert 95 ft; diameter 15 in; material RCP }", "at least two points"),
    ("pipe a { along [(0,0), (1,1)]; invert 95 ft; diameter 15 in; material unobtainium }", "unknown pipe"),
    ("pipe a { along [(0,0), (1,1)]; invert 95 ft; diameter 15 in; material RCP; backfill muck }", "never used as"),
    ('pipe a { along [(0,0), (1,1)]; invert 95 ft; diameter 15 in; material RCP; backfill "site soil" 2 ft }',
     "backfill takes no thickness"),
    ("pipe a { along [(0,0), (1,1)]; diameter 15 in; material RCP }", "missing required field 'invert'"),
    ('pipe a { along [(0,0), (1,1)]; invert 95 ft; diameter 15 in; material RCP; bedding "Class B riprap" }',
     "unknown material"),
])
def test_pipe_declarations_are_checked(body, msg):
    """Each mistake in a pipe gets one clear message."""
    _, d = check(parse(HEAD + body))
    assert any(msg in x.msg for x in d), [x.msg for x in d]


@pytest.fixture
def site(tmp_path):
    """The example pad with an excavator, a No. 57 pile, a spoil pile and a 15 in RCP storm pipe 120 ft long
    under it, 6 to 7 ft deep."""
    for f in ("pad_north_design.xml", "pad_north_existing.xml"):
        shutil.copy(os.path.join(EXAMPLES, f), tmp_path)
    with open(os.path.join(EXAMPLES, "pad_north.dirt"), encoding="utf-8") as f:
        s = f.read()
    s = s.replace("machine rl1", "machine ex1 { class excavator; bucket 1.5 yd3; bucket_width 4 ft; lift 9000 lb; "
                                 "weight 48000 lb }\nmachine rl1")
    s = s.replace('stockpile sp1 { area rect (170, 0) (200, 40);  available 600 yd3;  material "select fill" }',
                  'stockpile sp1 { area rect (170, 0) (200, 40);  available 600 yd3;  material "select fill" }\n'
                  'stockpile st57 { area rect (170, 50) (190, 70); available 200 ton; material "#57" }\n'
                  'stockpile dirt { area rect (-40, 0) (-10, 30); available 0 yd3 }\n'
                  "pipe p1 { along [(20, 50), (140, 50)]; invert 94.0 ft 93.0 ft; diameter 15 in; material RCP; "
                  "spoil -> dirt }")
    (tmp_path / "pipe.dirt").write_text(s)
    return tmp_path


def test_a_trench_is_dug_bedded_laid_embedded_and_backfilled_in_turn(site):
    """After the earthwork over it, the five steps run in order; the stone placed is the drawn trench's bedding and
    haunch, the pipe its own volume; the pad finishes in tolerance and the volume ledger balances; a trench this
    deep is flagged for a protective system."""
    m = load(str(site / "pipe.dirt"))
    lines: list[str] = []
    s = Sim(m, str(site), log=lines.append)
    steps = ["trench_p1", "bed_p1", "lay_p1", "embed_p1", "backfill_p1"]
    assert all(n in m.tasks for n in steps) and m.tasks["trench_p1"]["by"] == {"cap": "trench"}
    r = s.run()
    assert r["finished"], lines[-10:]
    starts = [s.started[n] for n in steps]
    assert starts == sorted(starts) and starts[0] >= s.done_at["finish_pad"]
    for a, b in pairwise(steps):
        assert s.started[b] >= s.done_at[a]
    p = pipes.resolve(m, "p1")
    drawn = float(s.own_cells["trench_p1"][0].sum()) / 120 * FT                 # the trench's width on the grid, m
    length = 120 * FT
    yd3 = 0.764554857984
    assert r["placed_yd3"]["RCP"] == pytest.approx(math.pi * p.od ** 2 / 4 * length / yd3, rel=0.05)
    stone = (drawn * (p.bed + p.od / 2) - math.pi * p.od ** 2 / 8) * length / yd3
    assert r["placed_yd3"]["No. 57"] == pytest.approx(stone, rel=0.12)
    assert (np.abs(s.z - s.final)[s.masks["pad"]] <= 0.1).mean() > 0.95
    assert abs(r["ledger_error"]) < 1e-6
    assert any("29 CFR 1926.652" in ln for ln in lines)
    assert any("task trench_p1 started (ex1)" in ln for ln in lines)


def test_flowable_fill_is_poured_by_a_mixer_truck_with_no_stockpile(site):
    """HDPE backfilled with flowable fill: the backfill is poured by the mixer, from no stockpile, and the job
    finishes."""
    p = site / "pipe.dirt"
    p.write_text(p.read_text().replace("material RCP; spoil -> dirt }",
                                       'material HDPE; backfill "flowable fill"; spoil -> dirt }')
                 .replace("machine rl1", "machine mx1 { class mixer; max_speed 10 mph }\nmachine rl1"))
    m = load(str(p))
    lines: list[str] = []
    s = Sim(m, str(site), log=lines.append)
    assert m.tasks["backfill_p1"]["by"] == {"cap": "pour"} and m.tasks["backfill_p1"]["source"] == []
    r = s.run()
    assert r["finished"] and r["placed_yd3"]["flowable fill"] > 10
    assert any("task backfill_p1 started (mx1)" in ln for ln in lines)


def test_the_live_controller_and_the_simulated_world_lay_the_pipe_too(site):
    """The real controller against the simulated site: every order valid Wire (trench orders, stage targets,
    place orders with no source for the pipe), the job finishes, and the trench is filled back to grade."""
    worlds: list = []
    c, orders, done = run_site(site, {}, max_min=900, program="pipe.dirt", world=worlds)
    assert done and orders
    mk = c.own_cells["trench_p1"][0]
    assert (np.abs(worlds[0].z - c.final)[mk] <= 0.2).mean() > 0.85


def test_plan_writes_the_files_pipes_and_orders_their_stone(tmp_path):
    """From the Civil 3D file: a pipe declaration from manhole to manhole with its inverts, diameter and material,
    an excavator added to the fleet, and the No. 57 for its bedding and haunch in the order."""
    civil3d(tmp_path / "c3d.xml")
    out = tmp_path / "job.dirt"
    main(["plan", str(tmp_path / "c3d.xml"), "-o", str(out)])
    text = out.read_text()
    for want in ("pipe pipe_p1 { along [(120, 50), (150, 50)]", "invert 94 ft 93.5 ft; diameter 15 in",
                 "material RCP; spoil -> sp1", "class excavator", 'material "No. 57"'):
        assert want in text, want
    m = load(str(out))
    assert "trench_pipe_p1" not in m.tasks and m.pipes["pipe_p1"]["material"] == "rcp"


def test_areas_marked_only_by_material_get_a_typical_section(tmp_path):
    """A LandXML 2.0 surface with an asphalt area and a grass area: a zone for each with its typical section
    (6 in of base under 2 in of asphalt; 4 in of topsoil), marked CHECK, and the base ordered; with a subgrade
    surface under them the base is made up to the thickness between the surfaces."""
    from dirtlathe.landxml import read_tin
    fp, ff, _ = read_tin(os.path.join(EXAMPLES, "pad_north_design.xml"), "FG")
    ep, ef, _ = read_tin(os.path.join(EXAMPLES, "pad_north_existing.xml"), "EG")

    def tin(name, pts, faces, extra=""):
        """A surface element in LandXML 2.0."""
        p = "".join(f'<P id="{k + 1}">{y} {x} {z}</P>' for k, (x, y, z) in enumerate(pts))
        f = "".join(f"<F>{a + 1} {b + 1} {c + 1}</F>" for a, b, c in faces)
        return f'<Surface name="{name}">{extra}<Definition surfType="TIN"><Pnts>{p}</Pnts><Faces>{f}</Faces>' \
               "</Definition></Surface>"
    bounds = ('<SourceData><Boundaries><Boundary bndType="texture" m="1"><PntList2D>10 10 10 60 60 60 60 10'
              '</PntList2D></Boundary><Boundary bndType="texture" m="2"><PntList2D>70 10 70 60 95 60 95 10'
              "</PntList2D></Boundary></Boundaries></SourceData>")
    (tmp_path / "v2.xml").write_text(
        '<?xml version="1.0"?><LandXML xmlns="http://www.landxml.org/schema/LandXML-2.0" version="2.0">'
        '<Units><Imperial linearUnit="foot"/></Units><MaterialTable><Material index="1" textureImageRef="asphalt_2"/>'
        '<Material index="2" name="Grass"/></MaterialTable><Surfaces>'
        + tin("EG", ep, ef) + tin("FG", fp, ff, bounds) + "</Surfaces></LandXML>")
    out = tmp_path / "job.dirt"
    main(["plan", str(tmp_path / "v2.xml"), "-o", str(out), "--design", "FG", "--existing", "EG"])
    text = out.read_text()
    assert "# CHECK: asphalt area in surface 'FG': layers from a typical section, not from the file." in text
    assert 'layer "dense graded aggregate" 6 in\n  layer "asphalt" 2 in' in text
    assert 'zone area_topsoil_1' in text and 'layer "topsoil" 4 in' in text
    m = load(str(out))
    assert m.zones["area_asphalt_1"]["structural"] and "structural" not in m.zones["area_topsoil_1"]
    tons = m.stockpiles["dense_graded_aggregate"]["available"].to("ton")
    assert tons == pytest.approx(50 * 50 * 0.5 * FT ** 3 * materials.find("GAB").in_place / 907.18474 * 1.1,
                                 rel=0.15)


def test_the_map_draws_pipes(site):
    """The monitor's site description carries each pipe's line, diameter and material."""
    from dirtlathe.monitor import Frames
    f = Frames(load(str(site / "pipe.dirt")), str(site))
    assert f.site_info["pipes"]["p1"] == {"along": [(20.0, 50.0), (140.0, 50.0)], "material": "rcp",
                                         "diameter": round(15 * IN, 4)}


def test_a_hole_in_the_scan_does_not_hold_a_task_back(tmp_path):
    """A trench is reached when its cells are at the trench bottom, even if the scan has no height for some of
    them (a hole in real lidar data); with no height for any of them, it is not reached yet."""
    from dirtlathe.sim import Events, Sim
    for f in ("pad_north_design.xml", "pad_north_existing.xml", "pad_north_full.dirt"):
        shutil.copy(os.path.join(EXAMPLES, f), tmp_path)
    s = Sim(load(str(tmp_path / "pad_north_full.dirt")), str(tmp_path), events=Events.none(), log=lambda x: None)
    cells, bottom = s.own_cells["trench_sd1"]
    s.meas = np.where(cells, bottom, s.meas)
    assert s.reached("trench_sd1")
    s.meas[np.argwhere(cells)[0][0], np.argwhere(cells)[0][1]] = np.nan
    assert s.reached("trench_sd1")
    s.meas[cells] = np.nan
    assert not s.reached("trench_sd1")


def test_a_rigid_pipe_takes_the_embedment_it_is_given():
    """Rigid pipe is haunched to its springline unless the program says otherwise. With `crown` it did; with a height
    over the crown the height was read and the pipe stayed at its springline, where a flexible pipe took it."""
    m, _ = check(parse(HEAD + 'pipe a { along [(0,0), (40,0)]; invert 95 ft; diameter 15 in; material RCP; '
                              'embedment "No. 57" 12 in }\n'
                              'pipe b { along [(0,10), (40,10)]; invert 95 ft; diameter 15 in; material RCP; '
                              'embedment "No. 57" crown }\n'
                              'pipe c { along [(0,20), (40,20)]; invert 95 ft; diameter 15 in; material RCP }'))
    a, b, c = (pipes.resolve(m, n) for n in "abc")
    assert a.embed == pytest.approx(a.od + 12 * IN) and b.embed == pytest.approx(b.od)
    assert c.embed == pytest.approx(c.od / 2)
