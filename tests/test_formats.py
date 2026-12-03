"""Surfaces and linework from DXF, survey point files and ESRI ASCII grids, and surfaces written as DXF: the formats
every machine control office tool shares besides LandXML. Each is checked against the example site's LandXML.
"""
from __future__ import annotations

import os
import shutil

import numpy as np
import pytest
from conftest import EXAMPLES

from dirtlathe import cadfiles
from dirtlathe.checker import check, has_errors
from dirtlathe.cli import main
from dirtlathe.grid import SiteGrid
from dirtlathe.landxml import grid_tin, rasterize, read_tin
from dirtlathe.parser import parse
from dirtlathe.surfaces import line_from_file, polygon_from_file, surface_grid

DESIGN, EXISTING = (os.path.join(EXAMPLES, f) for f in ("pad_north_design.xml", "pad_north_existing.xml"))


def example_src() -> str:
    """The example site's program text."""
    with open(os.path.join(EXAMPLES, "pad_north.dirt"), encoding="utf-8") as f:
        return f.read()


def model_with(design: str, existing: str, boundary: str = "rect (0, 0) (160, 100)", extra: str = ""):
    """The example site with other surface files (and boundary), checked."""
    src = example_src()
    src = src.replace('design   "pad_north_design.xml"   format landxml  surface "FG"', f"design {design}")
    src = src.replace('existing "pad_north_existing.xml" format landxml  surface "EG"', f"existing {existing}")
    src = src.replace("boundary rect (0, 0) (160, 100)", f"boundary {boundary}{extra}")
    m, diags = check(parse(src))
    assert not has_errors(diags), [d.msg for d in diags]
    return m


def reference() -> tuple[np.ndarray, np.ndarray]:
    """Design and existing ground of the example site from its LandXML, on its grid."""
    m = check(parse(example_src()))[0]
    return SiteGrid(m, EXAMPLES).design_and_existing()


def write_asc(path, z, x0, y0, cell, corner=False, nodata=None):
    """Write an ESRI ASCII grid of z (rows from the south), its origin given as the south-west cell's centre."""
    rows = z[::-1]
    head = [f"ncols {z.shape[1]}", f"nrows {z.shape[0]}",
            f"xllcorner {x0 - cell / 2}" if corner else f"xllcenter {x0}",
            f"yllcorner {y0 - cell / 2}" if corner else f"yllcenter {y0}", f"cellsize {cell}"]
    if nodata is not None:
        head.append(f"NODATA_value {nodata}")
        rows = np.where(np.isnan(rows), nodata, rows)
    with open(path, "w") as f:
        f.write("\n".join(head) + "\n" + "\n".join(" ".join(f"{v:.4f}" for v in r) for r in rows) + "\n")


def test_dxf_3d_faces_give_the_same_surface_as_the_landxml(tmp_path):
    """The example's two surfaces written as DXF 3D faces and read back are the LandXML surfaces, cell for cell. The
    program names them without a `format`: the extension says it.
    """
    for src, dst in ((DESIGN, "fg.dxf"), (EXISTING, "eg.dxf")):
        pts, faces, _ = read_tin(src)
        assert cadfiles.write_dxf_tin(str(tmp_path / dst), pts, faces, "FG") == len(faces)
        _, bfaces, layers = cadfiles.read_dxf_tin(str(tmp_path / dst))
        assert layers == ["FG"] and len(bfaces) == len(faces)
    m = model_with('"fg.dxf"', '"eg.dxf"')
    assert m.site["design"]["format"] == "dxf"
    d, z = SiteGrid(m, str(tmp_path)).design_and_existing()
    rd, rz = reference()
    assert np.abs(d - rd).max() < 1e-3 and np.abs(z - rz).max() < 1e-3      # 4 decimals in the DXF


def test_dxf_quads_layers_polyface_meshes_and_what_is_refused(tmp_path):
    """A four-cornered face is two triangles; `surface "LAYER"` keeps one layer; a polyface mesh is read from its
    vertex and face records. A binary DXF, a DWG and a drawing with no faces are refused with what to do.
    """
    def ent(*pairs):
        """DXF text from (code, value) pairs."""
        return "".join(f"{c}\n{v}\n" for c, v in pairs)
    def face(lay, *corners):
        """A 3D face on a layer, from its corners."""
        return ent((0, "3DFACE"), (8, lay), *[(10 + 10 * j + k, c[j]) for k, c in enumerate(corners) for j in range(3)])
    quad = face("FG", (0, 0, 1), (10, 0, 1), (10, 10, 2), (0, 10, 2))
    tri = face("OLD", (0, 0, 5), (10, 0, 5), (10, 10, 5), (10, 10, 5))
    mesh = ent((0, "POLYLINE"), (8, "MESH"), (66, 1), (70, 64), (71, 4), (72, 1),
               *[pair for x, y, z in ((20, 0, 0), (30, 0, 0), (30, 10, 1), (20, 10, 1))
                 for pair in ((0, "VERTEX"), (8, "MESH"), (10, x), (20, y), (30, z), (70, 192))],
               (0, "VERTEX"), (8, "MESH"), (10, 0), (20, 0), (30, 0), (70, 128), (71, 1), (72, 2), (73, -3), (74, 4),
               (0, "SEQEND"))
    path = tmp_path / "s.dxf"
    path.write_text(ent((0, "SECTION"), (2, "ENTITIES")) + quad + tri + mesh + ent((0, "ENDSEC"), (0, "EOF")))
    pts, faces, layers = cadfiles.read_dxf_tin(str(path))
    assert len(faces) == 2 + 1 + 2 and layers == ["FG", "OLD", "MESH"]
    pts, faces, _ = cadfiles.read_dxf_tin(str(path), "FG")
    z = rasterize(pts, faces, 0, 0, 1, 10, 10)
    assert z[0, 0] == pytest.approx(1.05) and z[9, 9] == pytest.approx(1.95)
    pts, faces, _ = cadfiles.read_dxf_tin(str(path), "MESH")
    assert len(faces) == 2 and pts[:, 0].min() == 20
    with pytest.raises(ValueError, match="layer 'NONE'"):
        cadfiles.read_dxf_tin(str(path), "NONE")
    (tmp_path / "b.dxf").write_bytes(b"AutoCAD Binary DXF\r\n\x1a\x00rest")
    (tmp_path / "d.dxf").write_bytes(b"AC1032" + b"\x00" * 30)
    for name, why in (("b.dxf", "binary DXF"), ("d.dxf", "DWG")):
        with pytest.raises(ValueError, match=why):
            cadfiles.read_dxf_tin(str(tmp_path / name))


def test_dxf_boundaries_zones_and_lines(tmp_path):
    """A closed polyline (LWPOLYLINE, or an old-style POLYLINE) is a boundary or a zone; an open one is a line. The
    program can take its boundary from a DXF.
    """
    shutil.copy(DESIGN, tmp_path)
    shutil.copy(EXISTING, tmp_path)
    dxf = ("0\nSECTION\n2\nENTITIES\n"
           "0\nLINE\n8\n0\n10\n0\n20\n0\n11\n1\n21\n1\n"
           "0\nLWPOLYLINE\n8\nCL\n90\n2\n70\n0\n10\n5\n20\n50\n10\n150\n20\n50\n"
           "0\nPOLYLINE\n8\nB\n66\n1\n70\n1\n"
           + "".join(f"0\nVERTEX\n8\nB\n10\n{x}\n20\n{y}\n" for x, y in ((0, 0), (160, 0), (160, 100), (0, 100)))
           + "0\nSEQEND\n0\nENDSEC\n0\nEOF\n")
    (tmp_path / "lines.dxf").write_text(dxf)
    assert polygon_from_file(str(tmp_path / "lines.dxf")) == ([(0, 0), (160, 0), (160, 100), (0, 100)], None)
    assert line_from_file(str(tmp_path / "lines.dxf"))[0] == [(5, 50), (150, 50)]
    m = model_with('"pad_north_design.xml" surface "FG"', '"pad_north_existing.xml" surface "EG"',
                   boundary='file "lines.dxf"')
    from dirtlathe.surfaces import resolve_area_files
    resolve_area_files(m, str(tmp_path))
    assert m.site["boundary"]["polygon"] == [(0, 0), (160, 0), (160, 100), (0, 100)]
    (tmp_path / "open.dxf").write_text(dxf.replace("70\n1\n", "70\n0\n"))
    with pytest.raises(ValueError, match="no closed polyline"):
        polygon_from_file(str(tmp_path / "open.dxf"))


def test_survey_points_in_any_usual_layout(tmp_path):
    """PNEZD with a header, comma or tab separated; plain `x y z`; and a stated order. Northing comes before easting
    in PNEZD, so x is the third field."""
    (tmp_path / "a.csv").write_text("Point,Northing,Easting,Elevation,Desc\n1,200.5,100.25,99.0,EG shot\n"
                                    "2,210,110,98.5,EG\n3,220,105,97\n")
    (tmp_path / "b.txt").write_text("# x y z\n100.25 200.5 99\n110 210 98.5\n105 220 97\n")
    (tmp_path / "c.txt").write_text("200.5\t100.25\t99\n210\t110\t98.5\n220\t105\t97\n")
    want = [[100.25, 200.5, 99.0], [110, 210, 98.5], [105, 220, 97]]
    assert cadfiles.read_points(str(tmp_path / "a.csv")).tolist() == want
    assert cadfiles.read_points(str(tmp_path / "b.txt")).tolist() == want
    assert cadfiles.read_points(str(tmp_path / "c.txt"), "nez").tolist() == want
    with pytest.raises(ValueError, match="columns must be"):
        cadfiles.read_points(str(tmp_path / "a.csv"), "ZZZ")
    (tmp_path / "line.csv").write_text("0,0,1\n1,1,1\n2,2,1\n3,3,1\n")
    with pytest.raises(ValueError, match="one line"):
        cadfiles.points_tin(str(tmp_path / "line.csv"))
    (tmp_path / "two.csv").write_text("0,0,1\n1,1,1\n")
    with pytest.raises(ValueError, match="fewer than 3"):
        cadfiles.read_points(str(tmp_path / "two.csv"))


def test_the_triangulation_is_delaunay_and_covers_the_points():
    """No point lies inside any triangle's circumcircle; the triangles do not overlap and cover nearly all of the
    points' outline; duplicates are used once; survey-sized coordinates (a state-plane northing) lose nothing.
    """
    rng = np.random.default_rng(11)
    xy = rng.uniform(0, 300, (600, 2)) + np.array([2.1e6, 1.4e6])
    xy = np.vstack([xy, xy[:20]])                                   # 20 shots taken twice
    tri = cadfiles.delaunay(xy)
    assert tri.max() < 600                                           # each position used once, the first time
    a, b, c = (xy[tri[:, k]] - 2.1e6 + [0, 0.7e6] for k in range(3))
    area = 0.5 * ((b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0]))
    assert (area > 0).all()
    used = np.unique(tri)
    assert len(used) == 600
    # Empty circumcircles, tested in local coordinates.
    p = xy[:600] - xy[:600].mean(0)
    pa, pb, pc = p[tri[:, 0]], p[tri[:, 1]], p[tri[:, 2]]
    d = 2 * (pa[:, 0] * (pb[:, 1] - pc[:, 1]) + pb[:, 0] * (pc[:, 1] - pa[:, 1]) + pc[:, 0] * (pa[:, 1] - pb[:, 1]))
    sa, sb, sc = (pa ** 2).sum(1), (pb ** 2).sum(1), (pc ** 2).sum(1)
    ux = (sa * (pb[:, 1] - pc[:, 1]) + sb * (pc[:, 1] - pa[:, 1]) + sc * (pa[:, 1] - pb[:, 1])) / d
    uy = (sa * (pc[:, 0] - pb[:, 0]) + sb * (pa[:, 0] - pc[:, 0]) + sc * (pb[:, 0] - pa[:, 0])) / d
    r2 = (pa[:, 0] - ux) ** 2 + (pa[:, 1] - uy) ** 2
    inside = ((p[None, :, 0] - ux[:, None]) ** 2 + (p[None, :, 1] - uy[:, None]) ** 2) < r2[:, None] * (1 - 1e-9)
    assert not inside.any()
    # Euler: a triangulation of n points with h on the hull has 2n - h - 2 triangles; a few hull slivers may be gone.
    assert 2 * 600 - 40 - 2 <= len(tri) <= 2 * 600 - 2


def test_survey_points_give_the_existing_ground(tmp_path):
    """The example's existing ground shot at 400 random points (PNEZD) and triangulated is within a few hundredths
    of a foot of the LandXML surface inside the shots' outline: what a rover crew's topo gives the planner.
    """
    shutil.copy(DESIGN, tmp_path)
    rng = np.random.default_rng(5)
    corners = np.array([[0, 0], [160, 0], [160, 100], [0, 100]])
    xy = np.vstack([rng.uniform(0, 160, (400, 2)) * [1, 100 / 160], corners])
    pts, faces, _ = read_tin(EXISTING)
    z = np.array([rasterize(pts, faces, x - 0.05, y - 0.05, 0.1, 1, 1)[0, 0] for x, y in xy])
    with open(tmp_path / "topo.csv", "w") as f:
        f.write("P,N,E,Z,D\n" + "".join(f"{i},{y:.3f},{x:.3f},{h:.3f},TOPO\n" for i, ((x, y), h) in
                                        enumerate(zip(xy, z, strict=True), 1)))
    m = model_with('"pad_north_design.xml" surface "FG"', '"topo.csv"')
    assert m.site["existing"]["format"] == "points"
    _, got = SiteGrid(m, str(tmp_path)).design_and_existing()
    _, want = reference()
    err = np.abs(got - want)
    assert np.isfinite(got).all() and np.percentile(err, 95) < 0.1 and np.median(err) < 0.03


def test_an_esri_ascii_grid_as_ground(tmp_path):
    """An .asc grid of the existing ground at 2 ft, with its origin given by corner or by centre and a NODATA hole,
    samples to the LandXML surface; the hole stays empty and so does ground off the grid."""
    pts, faces, _ = read_tin(EXISTING)
    z = rasterize(pts, faces, -1, -1, 2, 82, 52)                  # cell centres at 0, 2, ..., 162
    xs, ys = np.arange(0.5, 160), np.arange(0.5, 100)
    _, want = reference()
    for corner in (False, True):
        write_asc(tmp_path / "eg.asc", z, 0.0, 0.0, 2.0, corner=corner)
        got = cadfiles.asc_sample(str(tmp_path / "eg.asc"), xs, ys)
        assert np.abs(got - want).max() < 0.05
    holed = z.copy()
    holed[20, 30] = np.nan
    write_asc(tmp_path / "h.asc", holed, 0.0, 0.0, 2.0, nodata=-9999)
    got = cadfiles.asc_sample(str(tmp_path / "h.asc"), np.array([60.5, 300.0]), np.array([40.5]))
    assert np.isnan(got).all()
    (tmp_path / "bad.asc").write_text("ncols 3\nnrows 2\nxllcorner 0\nyllcorner 0\ncellsize 1\n1 2 3\n")
    with pytest.raises(ValueError, match="holds"):
        cadfiles.read_asc(str(tmp_path / "bad.asc"))
    m = model_with('"pad_north_design.xml" surface "FG"', '"eg.asc"')
    assert m.site["existing"]["format"] == "asc"
    shutil.copy(DESIGN, tmp_path)
    write_asc(tmp_path / "eg.asc", z, 0.0, 0.0, 2.0)
    assert np.abs(surface_grid(m.site["existing"], str(tmp_path), 0, 0, 1, 160, 100, 0.3048) - want).max() < 0.05


def test_the_checker_reads_formats_from_extensions_and_checks_columns():
    """Without `format`, the extension decides; `columns` must be a known order and only for points."""
    for ext, fmt in ((".dxf", "dxf"), (".CSV", "points"), (".asc", "asc"), (".tif", "geotiff"), (".xml", "landxml"),
                     (".ttm", "landxml")):
        assert cadfiles.format_of("x" + ext) == fmt
    base = 'dirtlathe 0.0.1\nsite s {{ crs "LOCAL:ft"; units ft; design "fg.xml"; existing {e}; grid 1 ft }}\n'
    ok = check(parse(base.format(e='"topo.txt" columns "NEZ"')))[0]
    assert ok.site["existing"] == {"file": "topo.txt", "format": "points", "columns": "NEZ"}
    for bad, why in (('"topo.txt" columns "QQQ"', "columns is one of"), ('"eg.xml" columns "NEZ"', "applies to"),
                     ('"x.dxf" format dwg', "surface format")):
        diags = check(parse(base.format(e=bad)))[1]
        assert any(why in d.msg for d in diags), [d.msg for d in diags]


def test_export_to_dxf_round_trips(tmp_path):
    """`dirtlathe export --to dxf` writes the design as 3D faces that read back to the same surface."""
    out = tmp_path / "fg.dxf"
    main(["export", os.path.join(EXAMPLES, "pad_north.dirt"), "--to", "dxf", "--surface", "design", "-o", str(out)])
    pts, faces, layers = cadfiles.read_dxf_tin(str(out))
    assert layers == ["FG"] and len(faces) > 1000
    rd, _ = reference()
    g = SiteGrid(check(parse(example_src()))[0], EXAMPLES)
    back = rasterize(pts, faces, g.x0, g.y0, g.cell, g.nx, g.ny)
    ok = np.isfinite(back)
    assert ok.mean() > 0.95 and np.abs(back[ok] - rd[ok]).max() < 1e-3
    assert grid_tin(g.xs, g.ys, rd)[1].shape == faces.shape
