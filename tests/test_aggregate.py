"""Soils, topsoil, aggregate and riprap: the materials catalogue, where each may go, the order the ground is built
in (topsoil off, earthwork to subgrade, then each layer), stockpiles counted by the ton, and everything a LandXML
file holds, read and planned from."""
from __future__ import annotations

import json
import os
import shutil
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from conftest import EXAMPLES, errors, wire_valid
from test_schedule import run_site

from dirtlathe import fill, landxml_data, materials, wire
from dirtlathe.checker import check
from dirtlathe.cli import load, main
from dirtlathe.landxml import grid_tin, rasterize, read_tin
from dirtlathe.parser import parse
from dirtlathe.sim import Beliefs, Sim, beliefs_of, soil_of
from dirtlathe.units import FT

IN = 0.0254


# -- the catalogue -------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("name,key", [("#57", "no. 57"), ("No. 57 stone", "no. 57"), ("AASHTO 57", "no. 57"),
                                      ("57", "no. 57"), ("#467", "no. 467"), ("crusher run", "dense graded aggregate"),
                                      ("GAB", "dense graded aggregate"), ("ABC", "dense graded aggregate"),
                                      ("NCDOT Class B riprap", "ncdot class b"), ("VDOT Class II", "vdot class ii"),
                                      ("CH", "fat clay"), ("clay", "lean clay"), ("structural fill", "select fill"),
                                      ("filter fabric", "geotextile"), ("topsoil", "topsoil"), ("blacktop", "asphalt"),
                                      ("slab", "concrete")])
def test_a_material_is_found_by_the_names_a_site_uses(name, key):
    """Case, punctuation and the words AASHTO, No. and stone do not matter; the site's usual names are aliases."""
    m = materials.find(name)
    assert m is not None and m.key == key


def test_unknown_names_are_not_guessed_and_near_names_are_offered():
    """A name the catalogue does not know finds nothing; the suggestions share a word with it."""
    assert materials.find("unobtainium") is None
    assert all("riprap" in s or "class" in s for s in materials.suggest("class z riprap"))


def test_every_material_resolves_to_itself_and_the_documentation_lists_it():
    """Each catalogue entry is found by its own key and label, and docs/MATERIALS.md names every one, so the
    documentation cannot fall behind the code."""
    with open(os.path.join(EXAMPLES, "..", "docs", "MATERIALS.md"), encoding="utf-8") as f:
        doc = f.read()
    for m in materials.CATALOG:
        assert materials.find(m.key) is m and materials.find(m.label) is m
        assert f"| {m.label} |" in doc, m.label


def test_material_behaviour_follows_the_standards():
    """Riprap is at least 1.5 x D50, as thick as its largest stone and 6 in (NCDOT Class B: 12 in); open-graded
    stone barely compacts and dense-graded base does; a soil's keep is its shrink over its swell; fat clay is not
    structural; topsoil is not compacted."""
    b = materials.find("NCDOT Class B")
    assert b.min_layer == pytest.approx(12 * IN) and b.label == "NCDOT Class B riprap"
    assert materials.find("vdot class ai").min_layer == pytest.approx(16.2 * IN)
    assert materials.find("No. 57").keep == pytest.approx(0.95)
    assert materials.find("crusher run").keep == pytest.approx(0.85)
    clay = materials.find("lean clay")
    assert clay.keep == pytest.approx(0.90 / 1.43) and clay.max_lift == pytest.approx(6 * IN)
    assert not materials.find("fat clay").structural and materials.find("topsoil").max_lift == 0
    assert materials.find("No. 57").density == pytest.approx(1.40 * 907.18474 / 0.764554857984)


@pytest.mark.parametrize("swell,shrink,want", [(1.25, 0.9, (1.25, 0.9)), (25, -10, (1.25, 0.9)), (25, 10, (1.25, 0.9)),
                                               (None, None, (None, None))])
def test_landxml_swell_and_shrink_are_read_as_factors_or_percent(swell, shrink, want):
    """Design software writes 1.25 or 25 (percent); a shrink as 10 or -10. Both read as the same factors."""
    assert materials.factors_from_landxml(swell, shrink) == pytest.approx(want) if want[0] else \
        materials.factors_from_landxml(swell, shrink) == want


# -- the language --------------------------------------------------------------------------------------------------
HEAD = """dirtlathe 0.0.2
site s { crs "LOCAL:ft"; units ft; design "d.xml" format landxml; existing "e.xml" format landxml
         boundary rect (0, 0) (100, 100) %s }
probe p { kind static; rate 5 min; accuracy 0.05 ft }
machine dz { class dozer; blade 10 ft; blade_height 3 ft; weight 20000 lb }
machine ex { class excavator; bucket 1 yd3; bucket_width 4 ft; lift 8000 lb; weight 40000 lb }
"""


def diags(body: str, site: str = "") -> list[str]:
    """The checker's messages for a program made of HEAD and `body`."""
    _, d = check(parse(HEAD % site + body))
    return [f"{x.level}: {x.msg}" for x in d]


def test_a_well_formed_program_with_soil_topsoil_layers_and_stone_piles_checks_clean():
    """Soil and topsoil on the site; a structural pad of select fill under No. 57 and crusher run; a riprap apron
    on fabric; stockpiles by the ton with a density, and by the yard."""
    body = """
zone pad { role fill; area rect (0, 0) (50, 50); structural; fill_with "select fill"; lift 6 in
           layer "No. 57" 4 in; layer "crusher run" 6 in }
zone apron { role finish; area rect (60, 0) (80, 20); layer geotextile; layer "NCDOT Class B" 12 in }
stockpile sel { area rect (0, 60) (20, 80); material "select fill"; available 300 yd3 }
stockpile st { area rect (30, 60) (40, 70); material "#57"; available 120 ton }
stockpile gab { area rect (50, 60) (60, 70); material GAB; available 200 ton; density 1.45 ton/yd3 }
stockpile rr { area rect (70, 60) (80, 70); material "NCDOT Class B"; available 60 ton }
stockpile ts { area rect (85, 60) (95, 70); material topsoil }
task f { op fill; zone pad; by class dozer; source [sel]; until in_tolerance(pad) }
"""
    assert diags(body, '; soil "lean clay"; topsoil 6 in') == []
    m, _ = check(parse(HEAD % "; soil 'lean clay'".replace("'", '"') + body))
    assert m.site["soil"] == "lean clay" and m.zones["pad"]["structural"]
    assert [ly["material"] for ly in m.zones["apron"]["layers"]] == ["geotextile", "ncdot class b"]
    assert m.stockpiles["st"]["available"].dim == "mass" and m.stockpiles["gab"]["density"].dim == "density"


@pytest.mark.parametrize("body,site,msg", [
    ('zone a { role finish; area rect (0,0) (10,10); layer "NCDOT Class B" 10 in }', "",
     "NCDOT Class B riprap is at least 12 in thick"),
    ('zone a { role finish; area rect (0,0) (10,10); layer "No. 57" }', "", "needs a thickness"),
    ('zone a { role finish; area rect (0,0) (10,10); layer geotextile 2 in }', "", "fabric has no thickness"),
    ('zone a { role finish; area rect (0,0) (10,10); layer "unobtainium" 2 in }', "", "unknown material"),
    ('zone a { role finish; area rect (0,0) (10,10); layer asphalt 3 in; layer "No. 57" 4 in }', "",
     "must be its top layers"),
    ('zone a { role cut; area rect (0,0) (10,10); layer "No. 57" 4 in }', "", "not in a cut zone"),
    ('zone a { role fill; area rect (0,0) (10,10); structural }', '; soil "fat clay"',
     "is not fill under a structure"),
    ('zone a { role fill; area rect (0,0) (10,10); structural; fill_with topsoil }', "",
     "is not fill under a structure"),
    ('zone a { role fill; area rect (0,0) (10,10); lift 8 in }', '; soil clay', "compacts through about 6 in"),
    ('zone a { role fill; area rect (0,0) (10,10) }\nstockpile st { area rect (20,20) (30,30); material "#57" }\n'
     'task t { op fill; zone a; by class dozer; source [st]; until in_tolerance(a) }', "", "is not earth fill"),
    ('zone a { role fill; area rect (0,0) (10,10); structural }\nstockpile ts { area rect (20,20) (30,30); '
     'material topsoil }\ntask t { op fill; zone a; by class dozer; source [ts]; until in_tolerance(a) }', "",
     "topsoil is not fill under a structure"),
    ('zone a { role cut; area rect (0,0) (10,10) }\nstockpile st { area rect (20,20) (30,30); material "#57" }\n'
     'task t { op cut; zone a; by class dozer; spoil -> st; until in_tolerance(a) }', "", "spoil cannot go"),
    ('stockpile d { area rect (20,20) (30,30); available 40 ton }', "", "give its density too"),
    ('zone a { role finish; area rect (0,0) (10,10) }', "; topsoil 6 in", "declare a stockpile with material topsoil"),
    ('zone a { role finish; area rect (0,0) (10,10) }', '; soil "No. 57"', "is aggregate, expected soil"),
    ('zone a { role finish; area rect (0,0) (10,10) }', "; swell 3", "swell is a factor between 1 and 2"),
])
def test_materials_are_kept_where_they_belong(body, site, msg):
    """Each misuse gets one clear message naming the rule broken."""
    assert any(msg in d for d in diags(body, site)), diags(body, site)


def test_no_machine_to_set_riprap_is_a_warning():
    """Riprap is set by an excavator (`place`); a fleet without one is told so."""
    prog = (HEAD % "").replace("machine ex {", "machine ex2 { class roller; drum 7 ft }\n# ") + \
        'zone a { role finish; area rect (0,0) (10,10); layer "NCDOT Class B" 12 in }\n' \
        'stockpile rr { area rect (20,20) (30,30); material "NCDOT Class B" }'
    _, d = check(parse(prog))
    assert any("no machine can place" in x.msg for x in d)


# -- the order of the work, in the simulator ----------------------------------------------------------------------
@pytest.fixture
def site(tmp_path):
    """The example pad, stripped of 4 in of topsoil, built as a structural pad of select fill under 4 in of No. 57
    and 6 in of crusher run, with an excavator setting an 18 in riprap apron on fabric in its north-west corner."""
    for f in ("pad_north_design.xml", "pad_north_existing.xml"):
        shutil.copy(os.path.join(EXAMPLES, f), tmp_path)
    with open(os.path.join(EXAMPLES, "pad_north.dirt"), encoding="utf-8") as f:
        s = f.read()
    s = s.replace("  grid     1 ft\n}", "  grid     1 ft\n  topsoil  4 in\n}")
    s = s.replace("zone pad  { role finish;  area rect (0, 0) (160, 100);   tolerance ±0.1 ft }",
                  "zone pad  { role finish;  area rect (0, 20) (160, 100);   tolerance ±0.1 ft; structural\n"
                  '            layer "No. 57" 4 in; layer "crusher run" 6 in }\n'
                  "zone apron { role finish; area rect (0, 0) (20, 20); tolerance ±0.2 ft\n"
                  '             layer geotextile; layer "NCDOT Class B" 18 in }')
    s = s.replace("machine rl1", "machine ex1 { class excavator; bucket 1.5 yd3; bucket_width 4 ft; lift 9000 lb; "
                                 "weight 48000 lb }\nmachine rl1")
    s = s.replace('stockpile sp1 { area rect (170, 0) (200, 40);  available 600 yd3;  material "select fill" }',
                  'stockpile sp1 { area rect (170, 0) (200, 40);  available 900 yd3;  material "select fill" }\n'
                  'stockpile st57 { area rect (170, 50) (190, 70); available 400 ton; material "#57" }\n'
                  'stockpile gab  { area rect (170, 75) (190, 95); available 600 ton; material GAB }\n'
                  'stockpile rr   { area rect (-40, 60) (-10, 90); available 80 ton; material "NCDOT Class B" }\n'
                  'stockpile top  { area rect (-40, 0) (-10, 40); material topsoil }')
    s = s.replace("until in_tolerance(pad)", "until in_tolerance(pad) and in_tolerance(apron)")
    (tmp_path / "layered.dirt").write_text(s)
    return tmp_path


def test_topsoil_comes_off_first_the_earthwork_stops_at_subgrade_and_each_layer_goes_on_in_turn(site):
    """Strip tasks run before anything else; the layers wait for every task that touches their zone, and each
    for the one under it; the riprap is set by the excavator alone; the finished pad and apron are in tolerance
    of the design; the topsoil pile holds the strippings and the stone placed matches the layers' volumes; the
    volume ledger balances."""
    m = load(str(site / "layered.dirt"))
    lines: list[str] = []
    s = Sim(m, str(site), log=lines.append)
    t = m.tasks
    strips = [n for n in t if n.startswith("strip_") and t[n].get("implied")]
    layers = sorted(n for n in t if n.startswith("layer_"))
    assert strips and layers == ["layer_apron_2", "layer_pad_1", "layer_pad_2"]
    assert t["layer_apron_2"]["by"] == {"cap": "place"} and t["layer_pad_1"]["by"] == {"cap": "spread"}
    assert t["layer_apron_2"]["on"] == ["geotextile"]
    r = s.run()
    assert r["finished"], lines[-20:]
    start = {n: s.started[n] for n in t}
    done = {n: s.done_at[n] for n in t}
    earth = [n for n in ("strip_A", "top_up_C", "compact_C", "finish_pad")]
    assert all(start[n] is None or start[n] >= max(done[x] for x in strips) for n in earth)
    assert start["layer_pad_1"] >= max(done[n] for n in earth)
    assert start["layer_pad_2"] >= done["layer_pad_1"]
    for zone in ("pad", "apron"):
        mk = s.masks[zone]
        tol = m.zones[zone]["tolerance"].to("ft")
        assert (np.abs(s.z - s.final)[mk] <= tol).mean() > 0.9, zone
    area_pad = 160 * 80                         # the pad zone; the apron lies outside it
    placed = r["placed_yd3"]
    assert placed["No. 57"] == pytest.approx(area_pad * (4 / 12) / 27, rel=0.08)
    assert placed["dense graded aggregate"] == pytest.approx(area_pad * 0.5 / 27, rel=0.08)
    assert placed["NCDOT Class B riprap"] == pytest.approx(20 * 20 * 1.5 / 27, rel=0.08)
    assert s.stock["top"] * 1 == pytest.approx(160 * 100 * 4 / 12, rel=0.2)
    assert abs(r["ledger_error"]) < 1e-6
    assert any("layer_apron_2 started (ex1)" in ln for ln in lines)


def test_residual_is_measured_against_the_current_stage(site):
    """Before any work, the pad's target is the ground less the topsoil; once stripping is done, the subgrade
    (design less 10 in of stone); the residual the program sees follows it."""
    m = load(str(site / "layered.dirt"))
    s = Sim(m, str(site), log=lambda x: None)
    mk = s.masks["pad"]
    assert np.allclose(s.design[mk], (s.z_start - 4 / 12)[mk])
    for n in s.done_at:
        if n.startswith("strip_"):
            s.done_at[n] = 1.0
    s.design = s.target()
    assert np.allclose(s.design[mk], (s.final - 10 / 12)[mk])


def test_paving_by_others_lowers_the_finished_surface_by_its_thickness(site):
    """3 in of asphalt on top: the stone finishes 3 in under the design, and the run is scored against that."""
    p = site / "layered.dirt"
    p.write_text(p.read_text().replace('layer "crusher run" 6 in }', 'layer "crusher run" 6 in; layer asphalt 3 in }'))
    m = load(str(p))
    lines: list[str] = []
    s = Sim(m, str(site), log=lines.append)
    mk = s.masks["pad"]
    raw = s.grid.design_and_existing()[0]
    assert np.allclose(s.final[mk], raw[mk] - 0.25)
    assert any("work by others" in ln for ln in lines)
    assert not any(n.startswith("layer_pad_3") for n in m.tasks)


def test_the_soil_named_sets_the_planners_beliefs_and_the_simulated_truth_differs_as_usual():
    """Lean clay: swell 1.43, keep 0.90/1.43; the site's own swell and shrink win; with neither, the defaults."""
    def model(site_extra: str):
        """A checked program with `site_extra` added to its site."""
        return check(parse(HEAD % site_extra + "zone a { role finish; area rect (0,0) (10,10) }"))[0]
    b = beliefs_of(model('; soil "lean clay"'))
    assert b.swell == pytest.approx(1.43) and b.keep == pytest.approx(0.90 / 1.43)
    assert soil_of(model('; soil "lean clay"')).swell == pytest.approx(1.43 * 1.30 / 1.25)
    b = beliefs_of(model('; soil "lean clay"; swell 1.2; shrink 0.95'))
    assert b.swell == pytest.approx(1.2) and b.keep == pytest.approx(0.95 / 1.2)
    assert beliefs_of(model("")) == Beliefs()


def test_stockpiles_are_counted_by_the_ton_and_the_yard(site):
    """Stone by the ton becomes placed volume through its density (the catalogue's, or the stockpile's as
    delivered); loose stone compacts to placed; soil by the ton needs a density."""
    m = load(str(site / "layered.dirt"))
    t57 = materials.find("No. 57")
    assert fill.holds(m, "st57") == pytest.approx(400 * 907.18474 / t57.in_place)
    assert fill.counted(m, "gab", 10.0, "loose") == pytest.approx(10.0 * 0.85)
    assert fill.counted(m, "sp1", 10.0, "loose", 1.25) == pytest.approx(8.0)
    with pytest.raises(ValueError, match="density"):
        fill.counted(m, "sp1", 1000.0, "mass")
    m.stockpiles["gab"]["density"] = load(str(site / "layered.dirt")).stockpiles["gab"].get("density") or \
        check(parse(HEAD % "" + "stockpile g { area rect (0,0) (1,1); material GAB; density 1.5 ton/yd3 }"))[0] \
        .stockpiles["g"]["density"]
    d = m.stockpiles["gab"]["density"].si
    assert fill.counted(m, "gab", 1000.0, "mass") == pytest.approx(1000.0 / (d / 0.85))


def test_a_delivery_by_weight_is_a_valid_message_and_is_booked(site):
    """`dirtlathe deliver ... --unit ton` sends kilograms with measure mass; the controller books it as placed
    volume of that stone."""
    msg = wire.stockpile("s", 1, "st57", 22 * 907.18474, mass=True, ts=1.0)
    wire_valid("stockpile", msg)
    m = load(str(site / "layered.dirt"))
    s = Sim(m, str(site), log=lambda x: None)
    before = s.stock["st57"]
    assert s.deliver("st57", 22 * 907.18474, mass=True)
    added = (s.stock["st57"] - before) * FT ** 3
    assert added == pytest.approx(22 * 907.18474 / materials.find("No. 57").in_place)
    assert not s.deliver("sp1", 1000.0, mass=True)          # soil by weight with no density


def test_the_live_controller_and_the_simulated_world_build_the_layers_too(site):
    """The same program run by the real controller against the simulated site: every order is valid dirtlathe
    Wire (stage targets and place orders included), the job finishes, and the world's stone piles are drawn on."""
    worlds: list = []
    c, orders, done = run_site(site, {}, max_min=900, program="layered.dirt", world=worlds)
    assert done and orders
    w = worlds[0]
    assert w.stock["st57"] < fill.holds(c.m, "st57") / FT ** 3 * 0.6
    assert w.stock["rr"] < fill.holds(c.m, "rr") / FT ** 3
    mk = c.masks["pad"]
    assert (np.abs(w.z - c.final)[mk] <= 0.1).mean() > 0.85


# -- LandXML ---------------------------------------------------------------------------------------------------------
def _surface(parent, name, pts, faces, state=None):
    """A TIN surface element, points written northing first as LandXML does."""
    s = ET.SubElement(parent, "Surface", {"name": name, **({"state": state} if state else {})})
    d = ET.SubElement(s, "Definition", {"surfType": "TIN"})
    p, f = ET.SubElement(d, "Pnts"), ET.SubElement(d, "Faces")
    for k, (x, y, z) in enumerate(pts):
        ET.SubElement(p, "P", {"id": str(k + 1)}).text = f"{y:.3f} {x:.3f} {z:.3f}"
    for a, b, c in faces:
        ET.SubElement(f, "F").text = f"{a + 1} {b + 1} {c + 1}"
    return s


def civil3d(path, datum: bool = True, layers: bool = True) -> None:
    """A file as Civil 3D writes one: EG (existing) and FG (proposed) of the example pad, a Datum 0.75 ft under
    FG over a parking area (x 100 to 160), a corridor whose design sections give Pave1 (asphalt, 0.25 ft) and
    Base (crushed aggregate, 0.5 ft) with swell and shrink factors, a storm pipe between two manholes, a parcel,
    computed volumes and a property of the software's own."""
    fp, ff, _ = read_tin(os.path.join(EXAMPLES, "pad_north_design.xml"), "FG")
    ep, ef, _ = read_tin(os.path.join(EXAMPLES, "pad_north_existing.xml"), "EG")
    root = ET.Element("LandXML", {"xmlns": "http://www.landxml.org/schema/LandXML-1.2", "version": "1.2"})
    ET.SubElement(ET.SubElement(root, "Units"), "Imperial", {"linearUnit": "foot", "areaUnit": "squareFoot",
                                                              "volumeUnit": "cubicYard", "diameterUnit": "inch"})
    ET.SubElement(root, "Project", {"name": "North pad"})
    ET.SubElement(root, "Application", {"name": "Civil 3D", "manufacturer": "Autodesk", "version": "2025"})
    srf = ET.SubElement(root, "Surfaces")
    _surface(srf, "EG", ep, ef, "existing")
    fg = _surface(srf, "FG", fp, ff, "proposed")
    ET.SubElement(ET.SubElement(fg, "Feature", {"code": "c3d"}), "Property", {"label": "StyleName", "value": "Std"})
    if datum:
        cell = 2.0
        xs, ys = np.arange(100, 160.01, cell), np.arange(0, 100.01, cell)
        z = rasterize(fp, ff, 100 - cell / 2, -cell / 2, cell, len(xs), len(ys)) - 0.75
        _surface(srf, "Datum", *grid_tin(xs, ys, z))
    vols = ET.SubElement(srf, "SurfVolumes")
    ET.SubElement(vols, "SurfVolume", {"name": "EG-FG", "surfBase": "EG", "surfCompare": "FG", "volCut": "820",
                                       "volFill": "610"})
    al = ET.SubElement(ET.SubElement(root, "Alignments"), "Alignment", {"name": "Drive", "length": "100",
                                                                         "staStart": "0"})
    ln = ET.SubElement(ET.SubElement(al, "CoordGeom"), "Line")
    ET.SubElement(ln, "Start").text = "50 100"
    ET.SubElement(ln, "End").text = "50 160"
    sec = ET.SubElement(ET.SubElement(al, "CrossSects", {"swellFactor": "30", "shrinkFactor": "-12"}), "CrossSect",
                        {"sta": "0"})
    if layers:
        for n, mat, t in (("Pave1", "Asphalt", "0.25"), ("Base", "Crushed Aggregate Base", "0.5")):
            for side in ("left", "right"):
                ET.SubElement(sec, "DesignCrossSectSurf", {"name": n, "material": mat, "typicalThickness": t,
                                                           "side": side, "closedArea": "true"})
    net = ET.SubElement(ET.SubElement(root, "PipeNetworks"), "PipeNetwork", {"name": "Storm", "pipeNetType": "storm"})
    st = ET.SubElement(net, "Structs")
    for n, x, inv in (("MH1", 120, 94.0), ("MH2", 150, 93.5)):
        s = ET.SubElement(st, "Struct", {"name": n, "elevRim": "101"})
        ET.SubElement(s, "Center").text = f"50 {x}"
        ET.SubElement(s, "Invert", {"elev": str(inv), "refPipe": "P1"})
    p = ET.SubElement(ET.SubElement(net, "Pipes"), "Pipe", {"name": "P1", "refStart": "MH1", "refEnd": "MH2",
                                                            "length": "30", "slope": "0.0167"})
    ET.SubElement(p, "CircPipe", {"diameter": "15", "material": "RCP"})
    ET.SubElement(ET.SubElement(root, "Parcels"), "Parcel", {"name": "Building Pad", "area": "16000"})
    ET.SubElement(ET.SubElement(root, "CgPoints"), "CgPoint", {"name": "CP1"}).text = "0 0 100"
    ET.SubElement(root, "Survey", {"date": "2026-11-30"})
    ET.SubElement(root, "SomethingNew")
    ET.indent(root)
    ET.ElementTree(root).write(str(path), encoding="utf-8", xml_declaration=True)


def test_every_part_of_a_landxml_file_is_read(tmp_path):
    """Units, application, project, the three surfaces with their roles (state, and a subgrade by name), the
    software's own volumes, the corridor's layers (each once, though written per side) and soil factors, the pipe
    with its diameter, material and inverts, the parcel, points, survey records, properties, and an element
    LandXML does not define, counted by name."""
    civil3d(tmp_path / "c3d.xml")
    info = landxml_data.read(str(tmp_path / "c3d.xml"))
    assert info["version"] == "1.2" and info["units"]["length"] == "ft"
    assert info["application"]["manufacturer"] == "Autodesk" and info["project"]["name"] == "North pad"
    assert {s["name"]: s["role"] for s in info["surfaces"]} == {"EG": "existing", "FG": "design",
                                                                 "Datum": "subgrade"}
    assert info["volumes"][0]["cut"] == 820
    al = info["alignments"][0]
    assert (al["swell"], al["shrink"]) == (30, -12) and al["line"] == [(100.0, 50.0), (160.0, 50.0)]
    assert [ly["material"] for ly in landxml_data.layers(info)] == ["asphalt", "dense graded aggregate"]
    pipe = info["pipe_networks"][0]["pipes"][0]
    assert (pipe["diameter"], pipe["material"], pipe["invert_start"], pipe["invert_end"]) == (15, "RCP", 94.0, 93.5)
    assert info["parcels"][0]["name"] == "Building Pad" and info["points"] == 1 and len(info["surveys"]) == 1
    assert info["properties"] == {"StyleName": "Std"} and info["other"] == {"SomethingNew": 1}
    text = "\n".join(landxml_data.report(info))
    for want in ("'Datum'", "the subgrade under the layers", "layer 'Pave1'", "-> asphalt", "pipe network 'Storm'",
                 "parcels: 1", "SomethingNew (1)", "swell 30"):
        assert want in text, want


def test_landxml_2_material_tables_mark_areas_by_material(tmp_path):
    """A LandXML 2.0 surface whose boundaries refer to a table of materials (by name or texture): each area is
    known by its material, and the planner lists them to confirm."""
    p = tmp_path / "v2.xml"
    p.write_text("""<?xml version="1.0"?>
<LandXML xmlns="http://www.landxml.org/schema/LandXML-2.0" version="2.0">
 <Units><Imperial linearUnit="foot"/></Units>
 <MaterialTable><Material index="1" textureImageRef="ashphalt_1"/><Material index="2" name="Grass"/>
  <Material index="3" textureImageRef="bison"/></MaterialTable>
 <Surfaces><Surface name="proposed"><SourceData><Boundaries>
  <Boundary bndType="texture" m="1"><PntList2D>0 0 0 10 10 10 10 0</PntList2D></Boundary>
  <Boundary bndType="texture" m="2"><PntList2D>20 20 20 30 30 30</PntList2D></Boundary>
  <Boundary bndType="outer" m="3"><PntList2D>0 0 0 50 50 50</PntList2D></Boundary>
 </Boundaries></SourceData><Definition surfType="TIN"><Pnts/><Faces/></Definition></Surface></Surfaces>
</LandXML>""")
    info = landxml_data.read(str(p))
    assert {k: m["dirtlathe"] for k, m in info["materials"].items()} == {"1": "asphalt", "2": "topsoil", "3": None}
    b = info["surfaces"][0]["boundaries"]
    assert [x["material"] for x in b] == ["asphalt", "topsoil", None]
    assert b[0]["points"] == [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    assert "texture of asphalt (1)" in "\n".join(landxml_data.report(info))


def test_inspect_prints_the_report_and_the_data(tmp_path, capsys):
    """`dirtlathe inspect` prints the part-by-part report; with --json, all the data."""
    civil3d(tmp_path / "c3d.xml")
    main(["inspect", str(tmp_path / "c3d.xml")])
    assert "the subgrade under the layers" in capsys.readouterr().out
    main(["inspect", str(tmp_path / "c3d.xml"), "--json"])
    assert json.loads(capsys.readouterr().out)["surfaces"][2]["name"] == "Datum"


def test_plan_builds_the_layers_the_file_gives_and_runs_to_the_end(tmp_path):
    """From the Civil 3D file: design and existing by state; a structural zone over the Datum's extent with 6 in
    of dense-graded base under 3 in of asphalt by others; a stockpile of base sized for the layer; the file's
    swell and shrink (percent) as the site's; topsoil stripped to its own pile; the pipe and parcel as comments.
    The program checks and the simulated job finishes, the stone in tolerance."""
    civil3d(tmp_path / "c3d.xml")
    out = tmp_path / "job.dirt"
    main(["plan", str(tmp_path / "c3d.xml"), "-o", str(out), "--topsoil", "6 in", "--soil", "lean clay"])
    text = out.read_text()
    for want in ('layer "dense graded aggregate" 6 in', 'layer "asphalt" 3 in', "structural", "swell    1.3",
                 "shrink   0.88", "topsoil  6 in", 'material topsoil', 'material "dense graded aggregate"',
                 "pipe pipe_p1 {", "material RCP; spoil -> sp1", "Parcels in the file (1): Building Pad", "lift 6 in",
                 "volumes 'EG-FG'"):
        assert want in text, want
    m = load(str(out))
    assert m.zones["layered"]["structural"] and len(m.zones["layered"]["layers"]) == 2
    tons = m.stockpiles["dense_graded_aggregate"]["available"].to("ton")
    need = 60 * 100 * 0.5 * FT ** 3 * materials.find("GAB").in_place / 907.18474
    assert tons == pytest.approx(need * 1.10, rel=0.02)
    s = Sim(m, str(tmp_path), log=lambda x: None)
    # The 3 ft trench is drawn 4 ft wide on the 1 ft grid, so the simulator's trench takes more stone than the
    # order (which is for the real trench): a delivery covers it, as it would on site.
    s.deliver("no_57", 20 * 907.18474, mass=True)
    r = s.run()
    assert r["finished"]
    mk = s.masks["layered"]
    assert (np.abs(s.z - s.final)[mk] <= 0.1).mean() > 0.9
    assert r["placed_yd3"]["dense graded aggregate"] == pytest.approx(60 * 100 * 0.5 / 27, rel=0.08)


def test_plan_without_a_subgrade_surface_says_what_it_could_not_place(tmp_path):
    """Layers named but no surface under the design: no layer zone, and a CHECK note naming the layers."""
    civil3d(tmp_path / "c3d.xml", datum=False)
    out = tmp_path / "job.dirt"
    main(["plan", str(tmp_path / "c3d.xml"), "-o", str(out)])
    text = out.read_text()
    assert "zone layered" not in text and "names layers (asphalt, dense graded aggregate)" in text


def test_plan_with_a_subgrade_but_no_layers_places_base_to_be_checked(tmp_path):
    """A Datum but no corridor layers: the whole thickness as dense-graded base, marked CHECK."""
    civil3d(tmp_path / "c3d.xml", layers=False)
    out = tmp_path / "job.dirt"
    main(["plan", str(tmp_path / "c3d.xml"), "-o", str(out)])
    assert 'layer "dense graded aggregate" 9 in  # CHECK: material not stated in the file' in out.read_text()


def test_grade_model_zones_give_materials_and_mark_a_subgrade(tmp_path):
    """A grade model whose surface of type subgrade refers to a surface by name makes it the subgrade, whatever
    its name; its zones' materials, in LandXML's own words (riprap, turf), are the layers when no corridor gives
    any; the report lists each zone."""
    p = tmp_path / "gm.xml"
    p.write_text("""<?xml version="1.0"?>
<LandXML xmlns="http://www.landxml.org/schema/LandXML-1.2" version="1.2">
 <Units><Metric linearUnit="meter"/></Units>
 <Surfaces><Surface name="Ground" state="existing"/><Surface name="Top" state="proposed"/><Surface name="Under"/>
 </Surfaces>
 <GradeModel name="GM"><GradeSurface name="g1" surfaceType="subgrade" surfaceRefs="Under">
  <Zones side="left"><Zone name="Channel" category="channel"><ZoneMaterial material="riprap"/></Zone>
   <Zone name="Verge" category="ground"><ZoneMaterial material="turf"/></Zone></Zones></GradeSurface></GradeModel>
</LandXML>""")
    info = landxml_data.read(str(p))
    assert {s["name"]: s["role"] for s in info["surfaces"]} == {"Ground": "existing", "Top": "design",
                                                                 "Under": "subgrade"}
    assert [ly["material"] for ly in landxml_data.layers(info)] == ["riprap", "topsoil"]
    text = "\n".join(landxml_data.report(info))
    assert "grade zone 'Channel' (channel): riprap -> riprap" in text and "units: meter (m)" in text


@pytest.mark.parametrize("name,label", [
    ("ALDOT Class 2", "ALDOT Class 2 riprap"), ("aldot class 5 riprap", "ALDOT Class 5 riprap"),
    ("GDOT Type 3 rip-rap", "GDOT Type 3 riprap"), ("GSWCC R-4", "GSWCC R-4 riprap"),
    ("RAP", "reclaimed asphalt pavement"), ("millings", "reclaimed asphalt pavement"),
    ("RCA", "recycled concrete aggregate"), ("chert", "chert"), ("muck", "organic soil"), ("MH", "elastic silt"),
    ("lime stabilized subgrade", "lime stabilized subgrade"), ("soil cement", "cement stabilized subgrade"),
    ("sod", "landscaping"), ("metal grate", "structure by others"), ("curb and gutter", "concrete"),
    ("geogrid", "geogrid"), ("granular subbase", "dense graded aggregate"), ("surge stone", "surge stone"),
    ("pavers", "pavers"), ("shale", "rock")])
def test_the_southeastern_classes_recycled_base_stabilized_subgrade_and_work_by_others_are_known(name, label):
    """ALDOT, GDOT and GSWCC riprap; recycled and local bases; stabilized subgrade; unsuitable soil; landscaping,
    walls and pavers by others."""
    assert materials.find(name).label == label


@pytest.mark.parametrize("name", ["Class 1 riprap", "Type 1 riprap", "class 2 riprap"])
def test_a_riprap_class_without_its_agency_is_not_guessed(name):
    """"Class 1" is a different stone in each state: the name finds nothing, and the suggestions are riprap
    classes of the agencies that have such a class."""
    assert materials.find(name) is None
    assert all(s.endswith("riprap") for s in materials.suggest(name))
    assert any(s.startswith(("ALDOT", "GDOT")) for s in materials.suggest(name))


def test_aldot_classes_are_sized_from_the_weight_of_their_largest_stone():
    """A 200 lb stone of 165 lb/ft3 is a 15.9 in sphere; the median a quarter of the weight, 10.0 in."""
    c2 = materials.find("ALDOT Class 2")
    assert c2.dmax / IN == pytest.approx(15.9, abs=0.1) and c2.d50 / IN == pytest.approx(10.0, abs=0.1)
    assert c2.min_layer / IN == pytest.approx(15.9, abs=0.1)
    assert materials.find("GDOT Type 1").min_layer / IN == pytest.approx(24)


@pytest.mark.parametrize("body,site,msg", [
    ('zone a { role fill; area rect (0,0) (10,10); fill_with muck }', "", "never used as fill"),
    ('zone a { role fill; area rect (0,0) (10,10) }\nstockpile w { area rect (20,20) (30,30); material muck; '
     'available 10 yd3 }\ntask t { op fill; zone a; by class dozer; source [w]; until in_tolerance(a) }', "",
     "never used as fill"),
    ('zone a { role finish; area rect (0,0) (10,10); layer "No. 57" 4 in; layer "lime stabilized subgrade" 8 in }',
     "", "it is the bottom layer"),
    ('zone a { role fill; area rect (0,0) (10,10); structural }', '; soil MH', "is not fill under a structure"),
])
def test_unsuitable_soil_and_stabilized_subgrade_are_kept_in_their_place(body, site, msg):
    """Organic soil is never fill; a stabilized subgrade is the bottom layer; elastic silt is not structural."""
    assert any(msg in d for d in diags(body, site)), diags(body, site)


def test_a_stabilized_subgrade_adds_no_height_and_is_noted_on_the_stone_above(site):
    """8 in of lime under the pad: the subgrade is the design less the stone alone, and the first stone layer
    is noted as going on the treated ground."""
    p = site / "layered.dirt"
    p.write_text(p.read_text().replace('layer "No. 57" 4 in;', 'layer "lime stabilized subgrade" 8 in; '
                                                               'layer "No. 57" 4 in;'))
    m = load(str(p))
    lines: list[str] = []
    s = Sim(m, str(site), log=lines.append)
    mk = s.masks["pad"]
    assert np.allclose(s.stages.subgrade[mk], (s.final - 10 / 12)[mk])
    assert m.tasks["layer_pad_2"]["on"] == ["8 in of lime stabilized subgrade"]
    assert any("by a reclaimer, not by this fleet" in ln for ln in lines)


# LandXML 1.2's own material words (zoneMaterialType and shoulderMaterialType) and Civil 3D's standard shape codes.
ZONE_WORDS = {"pavement-high-type": "asphalt", "pavement-intermediate-type": "asphalt",
              "pavement-low-type": "asphalt", "soil": "site soil", "concrete": "concrete",
              "stone": "dense graded aggregate", "riprap": "riprap", "turf": "topsoil",
              "gravel": "dense graded aggregate", "paved": "asphalt", "metal": "structure by others",
              "metal grate": "structure by others", "composite": None, "timber": "structure by others", "other": None}
SHAPE_CODES = {"Pave1": "asphalt", "Pave2": "asphalt", "Base": "dense graded aggregate",
               "SubBase": "dense graded aggregate", "Curb": "concrete", "Sidewalk": "concrete"}


@pytest.mark.parametrize("word,key", [*ZONE_WORDS.items(), *SHAPE_CODES.items()])
def test_every_landxml_material_word_and_civil3d_shape_code_has_a_meaning(word, key):
    """Each of LandXML's fifteen material words maps to the catalogue, except "composite" and "other", which name
    no one material and are reported for a person to name; Civil 3D's six standard shape codes map too."""
    assert landxml_data.material_of(word) == key


def test_curbs_and_walks_stand_beside_the_pavement_and_material_properties_are_read(tmp_path):
    """A corridor's Curb and Sidewalk shapes are not stacked over the subgrade; the plan lists them. A property
    of the design software that names a material is mapped."""
    p = tmp_path / "c3d.xml"
    civil3d(p)
    root = ET.parse(p).getroot()
    ns = {"x": "http://www.landxml.org/schema/LandXML-1.2"}
    sec = root.find(".//x:CrossSect", ns)
    ET.SubElement(sec, "DesignCrossSectSurf", {"name": "Curb", "typicalThickness": "0.5"})
    ET.SubElement(sec, "DesignCrossSectSurf", {"name": "Pave2", "material": "Asphalt", "typicalThickness": "0.25"})
    prop = root.find(".//x:Property", ns)
    ET.SubElement(prop.getparent() if hasattr(prop, "getparent") else root.find(".//x:Feature", ns), "Property",
                  {"label": "Material", "value": "Crushed Aggregate Base"})
    ET.ElementTree(root).write(p, encoding="utf-8", xml_declaration=True)
    info = landxml_data.read(str(p))
    assert [ly["name"] for ly in landxml_data.layers(info)] == ["Pave1", "Pave2", "Base"]   # top first, by depth
    assert info["property_materials"] == {"Crushed Aggregate Base": "dense graded aggregate"}
    out = tmp_path / "job.dirt"
    main(["plan", str(p), "-o", str(out)])
    assert "The corridor also has Curb (concrete) beside the pavement" in out.read_text()


def test_the_readme_opens_with_the_full_example_and_it_checks_clean():
    """The program at the top of the README is examples/pad_north_full.dirt word for word, and it checks with no
    error or warning: soil, topsoil, typed stockpiles, a layered pad, a riprap apron and a pipe."""
    root = os.path.dirname(EXAMPLES)
    with open(os.path.join(root, "README.md"), encoding="utf-8") as f:
        block = f.read().split("```dirtlathe\n", 1)[1].split("```", 1)[0]
    with open(os.path.join(EXAMPLES, "pad_north_full.dirt"), encoding="utf-8") as f:
        assert block == f.read()
    m, ds = check(parse(block))
    assert ds == [] and set(m.pipes) == {"sd1"} and m.version == "0.0.2"


def test_the_documented_riprap_layers_are_ones_the_checker_takes():
    """docs/MATERIALS.md gives each riprap class a thinnest layer in whole inches. Four were rounded down from what the
    catalogue works out (VDOT Class AI: 16 in for 16.2), so a program written from the page did not pass the check."""
    import re
    with open(os.path.join(EXAMPLES, "..", "docs", "MATERIALS.md"), encoding="utf-8") as f:
        rows = re.findall(r"^\| ([^|]+) \| riprap \|.*layer at least (\d+) in", f.read(), re.M)
    assert len(rows) >= 20
    for label, inches in rows:
        m = materials.find(label.strip())
        assert m is not None and int(inches) * 0.0254 >= m.min_layer - 1e-9, label


FILLED = """dirtlathe 0.0.2
site s {{ crs "LOCAL:ft"; units ft; design "d.xml" }}
probe p {{ kind uav; rate 10 min; accuracy 0.1 ft }}
machine d1 {{ class dozer; blade 10 ft }}
zone pad {{ role fill; area rect (0, 0) (40, 40); structural{layers} }}
stockpile sp {{ area rect (50, 0) (60, 10); available 100 yd3; material "{soil}" }}
task t {{ op {op}; zone pad; by class dozer; source [sp]; until residual(pad) < 0.2 ft }}
"""


@pytest.mark.parametrize("soil, ok", [("fat clay", False), ("elastic silt", False), ("select fill", True),
                                      ("lean clay", True)])
def test_what_a_task_brings_under_a_structure_from_a_stockpile_is_looked_at(soil, ok):
    """A zone that carries a structure is not filled with fat clay or elastic silt. The zone's own soil was looked
    at; what a fill task brings from the stockpile it names was not."""
    got = errors(FILLED.format(soil=soil, op="fill", layers=""))
    assert (got == []) is ok, got
    assert ok or "is not fill under a structure" in got[0]


def test_a_place_task_cannot_be_written_by_hand():
    """The tasks that place a zone's layers are added by the site, each with its material and thickness. One written
    by hand has neither: it passed the check and ended the run with KeyError('material')."""
    src = FILLED.format(soil="select fill", op="place", layers='; layer "No. 57" 6 in')
    got = errors(src.replace("class dozer; blade 10 ft", "class excavator; bucket_width 3 ft")
                    .replace("by class dozer", "by class excavator"))
    assert len(got) == 1 and "cannot be written by hand" in got[0]
