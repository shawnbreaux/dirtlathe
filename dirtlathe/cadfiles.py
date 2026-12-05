"""Surface and linework files from CAD, survey and GIS tools, read and written with numpy alone.

Machine control brands each have closed formats (Trimble TTM, SVD, SVL, DSZ, VCL; Topcon TP3, TN3, LN3; Leica DBX),
but every one of their office tools reads and writes the open files below, and design offices send them as often as
LandXML:

- **DXF** (AutoCAD's exchange format): a surface as triangular 3D faces (what Civil 3D gives when a TIN is exploded,
  and what most machine control software imports) or as a polyface mesh; a boundary or a zone as a closed polyline;
  a line as a polyline. ASCII DXF of any release. Binary DXF and DWG are refused with what to convert them with.
- **Survey points** (`.csv`, `.txt`, `.xyz`, `.pnezd`): one shot per line, as a rover or a total station exports
  them. Triangulated (Delaunay) into a surface over the points' outline (less the thinnest slivers along its edge,
  which would only stretch heights over long distances).
- **ESRI ASCII grid** (`.asc`): the plain-text elevation grid county and USGS lidar, drone software and GIS export.

All coordinates are read as they are in the file: in the site's own coordinate system and units, as for GeoJSON
areas. A file in another system must be converted first.
"""
from __future__ import annotations

import os
import re
from collections.abc import Iterator
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    # numpy is imported by the functions that use it, not here: the checker reads this module's table of file
    # formats (`format_of`, `COLUMNS`) and `dirtlathe check` should not wait for numpy to load.
    import numpy as np
    from numpy.typing import NDArray

MAX_POINTS = 50_000         # survey points triangulated here; denser data is a point cloud (`dirtlathe terrain`)

# -- DXF ----------------------------------------------------------------------------------------------------------


def _dxf_pairs(path: str) -> Iterator[tuple[int, str]]:
    """The (group code, value) pairs of an ASCII DXF file, in order."""
    with open(path, "rb") as f:
        head = f.read(22)
    if head.startswith(b"AutoCAD Binary DXF"):
        raise ValueError(f"{path}: a binary DXF; save it as ASCII DXF (DXFOUT in AutoCAD, or ODA File Converter)")
    if head[:4] in (b"AC10", b"AC1."):
        raise ValueError(f"{path}: a DWG drawing; save it as DXF first (ODA File Converter, or LibreDWG's dwg2dxf)")
    with open(path, encoding="utf-8", errors="replace") as f:
        while True:
            code, value = f.readline(), f.readline()
            if not value:
                return
            try:
                yield int(code), value.rstrip("\r\n")
            except ValueError:
                raise ValueError(f"{path}: not an ASCII DXF file (bad group code {code.strip()[:20]!r})") from None


def dxf_entities(path: str) -> Iterator[tuple[str, dict[int, list[str]]]]:
    """The entities of a DXF file's ENTITIES section: (type, {group code: [values, in order]})."""
    section: str | None = None
    kind: str | None = None
    groups: dict[int, list[str]] = {}
    for code, value in _dxf_pairs(path):
        if code == 0:
            if section == "ENTITIES" and kind is not None:
                yield kind, groups
            kind, groups = None, {}
            if value == "SECTION":
                section = "?"
            elif value == "ENDSEC":
                section = None
            elif section == "ENTITIES":
                kind = value
            continue
        if section == "?" and code == 2:
            section = value
        elif kind is not None:
            groups.setdefault(code, []).append(value.strip())


def _xyz(g: dict[int, list[str]], k: int, i: int = 0) -> tuple[float, float, float]:
    """The point in group codes 10+k, 20+k and 30+k (the i-th, when an entity repeats them)."""
    return float(g[10 + k][i]), float(g[20 + k][i]), float(g.get(30 + k, ["0"] * (i + 1))[i])


def read_dxf_tin(path: str, layer: str | None = None) -> tuple[NDArray[np.float64], NDArray[np.intp], list[str]]:
    """A surface from a DXF: its 3D faces and polyface meshes, on one layer or all. Returns (points, triangles,
    the layers that held faces).

    A 3D face with four distinct corners is two triangles. A polyface mesh (a POLYLINE with flag 64) is read from its
    vertex records and face records; a face record's negative index only hides an edge and is read as positive.
    """
    import numpy as np
    pts: list[tuple[float, float, float]] = []
    faces: list[tuple[int, int, int]] = []
    layers: list[str] = []
    mesh: list[tuple[float, float, float]] | None = None      # vertices of the polyface mesh being read
    mesh_faces: list[list[int]] = []
    mesh_layer = ""

    def add(corners: list[tuple[float, float, float]], lay: str) -> None:
        """Add a face of three or four corners as triangles."""
        if layer is not None and lay != layer:
            return
        k = len(pts)
        pts.extend(corners[:3])
        faces.append((k, k + 1, k + 2))
        if len(corners) == 4 and corners[3] != corners[2]:
            pts.append(corners[3])
            faces.append((k, k + 2, k + 3))
        if lay not in layers:
            layers.append(lay)

    def close_mesh() -> None:
        """Turn the polyface mesh just read into triangles."""
        nonlocal mesh
        if mesh is not None:
            for idx in mesh_faces:
                corners = [mesh[abs(i) - 1] for i in idx if i and abs(i) <= len(mesh)]
                if len(corners) >= 3:
                    add(corners, mesh_layer)
        mesh = None
        mesh_faces.clear()

    for kind, g in dxf_entities(path):
        lay = (g.get(8) or ["0"])[0]
        if kind == "3DFACE":
            close_mesh()
            add([_xyz(g, k) for k in range(4) if 10 + k in g], lay)
        elif kind == "POLYLINE":
            close_mesh()
            if int((g.get(70) or ["0"])[0]) & 64:
                mesh, mesh_layer = [], lay
        elif kind == "VERTEX" and mesh is not None:
            flag = int((g.get(70) or ["0"])[0])
            if flag & 64:                                   # a vertex of the mesh
                mesh.append(_xyz(g, 0))
            elif flag & 128:                                # a face record: indices into the vertices
                mesh_faces.append([int(g[c][0]) for c in (71, 72, 73, 74) if c in g])
        elif kind == "SEQEND":
            close_mesh()
    close_mesh()
    if not faces:
        where = f" on layer {layer!r}" if layer is not None else ""
        raise ValueError(f"{path}: no 3D faces or polyface mesh{where}; export the surface as 3D faces")
    return np.array(pts, float), np.array(faces, np.intp), layers


def _polylines(path: str) -> Iterator[tuple[list[tuple[float, float]], bool]]:
    """The polylines of a DXF as (points, closed): LWPOLYLINE, and 2D or 3D POLYLINE (not meshes)."""
    current: list[tuple[float, float]] | None = None
    closed = False
    for kind, g in dxf_entities(path):
        if kind == "LWPOLYLINE":
            yield [(float(x), float(y)) for x, y in zip(g.get(10, []), g.get(20, []), strict=False)], \
                bool(int((g.get(70) or ["0"])[0]) & 1)
        elif kind == "POLYLINE":
            flag = int((g.get(70) or ["0"])[0])
            current, closed = ([], bool(flag & 1)) if not flag & (16 | 64) else (None, False)
        elif kind == "VERTEX" and current is not None:
            x, y, _ = _xyz(g, 0)
            current.append((x, y))
        elif kind == "SEQEND" and current is not None:
            yield current, closed
            current = None


def polygon_from_dxf(path: str) -> list[tuple[float, float]]:
    """The first closed polyline of a DXF (a boundary or a zone). A polyline whose last point is its first counts as
    closed."""
    for pts, closed in _polylines(path):
        if len(pts) >= 3 and (closed or pts[0] == pts[-1]):
            return pts[:-1] if pts[0] == pts[-1] else pts
    raise ValueError(f"{path}: no closed polyline")


def line_from_dxf(path: str) -> list[tuple[float, float]]:
    """The first polyline of a DXF with at least two points (a swale's centreline, say)."""
    for pts, _ in _polylines(path):
        if len(pts) >= 2:
            return pts
    raise ValueError(f"{path}: no polyline")


def write_dxf_tin(path: str, pts: NDArray[np.float64], faces: NDArray[np.intp], layer: str = "DIRTLATHE",
                  digits: int = 4) -> int:
    """Write a TIN as 3D faces in an AutoCAD R12 ASCII DXF, the release every CAD and machine control office tool
    reads. Returns the number of faces written."""
    fmt = f"{{:.{digits}f}}"
    out = ["0", "SECTION", "2", "HEADER", "9", "$ACADVER", "1", "AC1009", "0", "ENDSEC",
           "0", "SECTION", "2", "ENTITIES"]
    for tri in faces:
        a, b, c = (pts[i] for i in tri)
        out += ["0", "3DFACE", "8", layer]
        for k, p in enumerate((a, b, c, c)):        # R12 3D faces have four corners: the last repeats the third
            out += [str(10 + k), fmt.format(p[0]), str(20 + k), fmt.format(p[1]), str(30 + k), fmt.format(p[2])]
    out += ["0", "ENDSEC", "0", "EOF"]
    with open(path, "w", encoding="ascii", newline="\r\n") as f:
        f.write("\n".join(out) + "\n")
    return len(faces)


# -- survey points ------------------------------------------------------------------------------------------------

COLUMNS = ("PNEZD", "PENZD", "NEZ", "ENZ", "XYZ")


def read_points(path: str, columns: str | None = None) -> NDArray[np.float64]:
    """Survey shots from a text file, as an (n, 3) array of x (easting), y (northing), z.

    `columns` is the order of the fields: `PNEZD` (point, northing, easting, elevation, description: the usual
    export of survey controllers and Civil 3D), `PENZD`, `NEZ`, `ENZ` or `XYZ`. Without it, lines of four or more
    fields are read as PNEZD and lines of three as ENZ. Fields are separated by commas, tabs, semicolons or spaces.
    Lines that do not hold numbers where numbers belong (a header, a comment) are skipped.
    """
    import numpy as np
    if columns is not None and columns.upper() not in COLUMNS:
        raise ValueError(f"columns must be one of {', '.join(COLUMNS)}")
    rows: list[tuple[float, float, float]] = []
    with open(path, encoding="utf-8-sig", errors="replace") as f:
        for line in f:
            delimited = re.search(r"[,;\t]", line)
            parts = [x.strip() for x in re.split(r"[,;\t]", line.strip())] if delimited else line.split()
            order = (columns or ("PNEZD" if len(parts) >= 4 else "ENZ")).upper()
            if len(parts) < len(order.rstrip("D")):
                continue
            try:
                v = {c: float(parts[i]) for i, c in enumerate(order) if c in "NEZXY"}
            except ValueError:
                continue
            x = v["E"] if "E" in v else v["X"]
            y = v["N"] if "N" in v else v["Y"]
            rows.append((x, y, v["Z"]))
    if len(rows) < 3:
        raise ValueError(f"{path}: fewer than 3 survey points")
    return np.array(rows, float)


def delaunay(xy: NDArray[np.float64]) -> NDArray[np.intp]:
    """The Delaunay triangulation of points in the plane (Bowyer-Watson), as an (m, 3) array of indices into `xy`,
    each triangle counter-clockwise. Points with the same position as an earlier one are left out of it.

    Each point removes the triangles whose circumcircle holds it and joins itself to the edge of the hole. The test
    for all triangles at once is vectorised, so a few thousand points take well under a second and `MAX_POINTS` a
    few minutes. Coordinates are shifted and scaled to the unit box first, so large survey coordinates (a state
    plane northing of 1,500,000 ft) lose no precision.
    """
    import numpy as np
    n = len(xy)
    if n > MAX_POINTS:
        raise ValueError(f"{n} points; above {MAX_POINTS} grid them as a point cloud (dirtlathe terrain) instead")
    lo, span = xy.min(0), max(float(np.ptp(xy, 0).max()), 1e-12)
    p = np.vstack([(xy - lo) / span, [[-50.0, -50.0], [50.0, -50.0], [0.0, 60.0]]])    # 3 corners around all
    _, first = np.unique(np.round(p[:n], 12), axis=0, return_index=True)    # one of each position
    tri = np.array([[n, n + 1, n + 2]])

    def circles(t: NDArray[np.intp]) -> NDArray[np.float64]:
        """Centre (x, y) and squared radius of each triangle's circumcircle."""
        a, b, c = p[t[:, 0]], p[t[:, 1]], p[t[:, 2]]
        d = 2 * (a[:, 0] * (b[:, 1] - c[:, 1]) + b[:, 0] * (c[:, 1] - a[:, 1]) + c[:, 0] * (a[:, 1] - b[:, 1]))
        d = np.where(np.abs(d) < 1e-300, 1e-300, d)
        sa, sb, sc = (a ** 2).sum(1), (b ** 2).sum(1), (c ** 2).sum(1)
        ux = (sa * (b[:, 1] - c[:, 1]) + sb * (c[:, 1] - a[:, 1]) + sc * (a[:, 1] - b[:, 1])) / d
        uy = (sa * (c[:, 0] - b[:, 0]) + sb * (a[:, 0] - c[:, 0]) + sc * (b[:, 0] - a[:, 0])) / d
        return np.column_stack([ux, uy, (a[:, 0] - ux) ** 2 + (a[:, 1] - uy) ** 2])

    cc = circles(tri)
    rng = np.random.default_rng(0)               # a random insertion order keeps the holes small on average
    for i in rng.permutation(first):
        bad = (cc[:, 0] - p[i, 0]) ** 2 + (cc[:, 1] - p[i, 1]) ** 2 < cc[:, 2] * (1 + 1e-12)
        if not bad.any():                         # cannot happen inside the big triangle; kept as a guard
            continue
        edges = np.concatenate([tri[bad][:, [0, 1]], tri[bad][:, [1, 2]], tri[bad][:, [2, 0]]])
        key = np.sort(edges, 1)
        _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
        rim = edges[cnt[inv.ravel()] == 1]       # the hole's edge, each edge in its triangle's direction
        new = np.column_stack([rim, np.full(len(rim), i)])
        tri = np.vstack([tri[~bad], new])
        cc = np.vstack([cc[~bad], circles(new)])
    tri = tri[(tri < n).all(1)]                  # drop what touches the three outer corners
    a, b, c = p[tri[:, 0]], p[tri[:, 1]], p[tri[:, 2]]
    area2 = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
    tri = tri[np.abs(area2) > 1e-14]             # slivers of exactly collinear points
    flip = area2[np.abs(area2) > 1e-14] < 0
    tri[flip] = tri[flip][:, [0, 2, 1]]
    return tri


def points_tin(path: str, columns: str | None = None) -> tuple[NDArray[np.float64], NDArray[np.intp]]:
    """A surface from a survey points file: the points and their Delaunay triangles."""
    pts = read_points(path, columns)
    tri = delaunay(pts[:, :2])
    if not len(tri):
        raise ValueError(f"{path}: the points lie on one line; a surface needs points spread over an area")
    return pts, tri


# -- ESRI ASCII grid ----------------------------------------------------------------------------------------------


def read_asc(path: str) -> tuple[NDArray[np.float64], float, float, float]:
    """An ESRI ASCII grid: (heights, rows from the north, NaN where no data; x and y of the centre of the south-west
    cell; cell size)."""
    import numpy as np
    head: dict[str, float] = {}
    with open(path, encoding="utf-8-sig") as f:
        while len(head) < 6:
            pos = f.tell()
            line = f.readline()
            if not line:
                break
            parts = line.split()
            if len(parts) != 2 or parts[0][0].isdigit() or parts[0][0] in "-+.":
                f.seek(pos)
                break
            head[parts[0].lower()] = float(parts[1])
        try:
            nc, nr, cell = int(head["ncols"]), int(head["nrows"]), head["cellsize"]
        except KeyError as e:
            raise ValueError(f"{path}: not an ESRI ASCII grid (no {e.args[0]})") from None
        z = np.loadtxt(f, dtype=float, ndmin=2)
    if z.shape != (nr, nc):
        raise ValueError(f"{path}: the grid says {nr} x {nc} cells but holds {z.shape[0]} x {z.shape[1]}")
    if "nodata_value" in head:
        z[z == head["nodata_value"]] = np.nan
    x0 = head["xllcenter"] if "xllcenter" in head else head["xllcorner"] + cell / 2
    y0 = head["yllcenter"] if "yllcenter" in head else head["yllcorner"] + cell / 2
    return z, x0, y0, cell


def asc_sample(path: str, xs: NDArray[np.floating], ys: NDArray[np.floating]) -> NDArray[np.float64]:
    """An ESRI ASCII grid sampled at the cell centres (xs by ys) of a site grid, by bilinear interpolation between
    the four nearest grid values. Outside the grid, or next to a missing value, the result is NaN."""
    import numpy as np
    z, x0, y0, cell = read_asc(path)
    z = z[::-1]                                  # rows from the south, as the site grid's
    if min(z.shape) < 2:
        raise ValueError(f"{path}: a grid needs at least 2 rows and 2 columns")
    gx, gy = np.meshgrid((xs - x0) / cell, (ys - y0) / cell)
    ok = (gx >= -1e-9) & (gy >= -1e-9) & (gx <= z.shape[1] - 1 + 1e-9) & (gy <= z.shape[0] - 1 + 1e-9)
    # The cell to interpolate in: the last row and column belong to the cell before them.
    i0c = np.clip(np.floor(gx).astype(int), 0, z.shape[1] - 2)
    j0c = np.clip(np.floor(gy).astype(int), 0, z.shape[0] - 2)
    fx, fy = gx - i0c, gy - j0c
    v = (z[j0c, i0c] * (1 - fx) * (1 - fy) + z[j0c, i0c + 1] * fx * (1 - fy)
         + z[j0c + 1, i0c] * (1 - fx) * fy + z[j0c + 1, i0c + 1] * fx * fy)
    return np.where(ok, v, np.nan)


# Surface formats by file extension, for a `design` or `existing` that does not say `format`.
BY_EXTENSION = {".xml": "landxml", ".ifc": "ifc", ".tif": "geotiff", ".tiff": "geotiff", ".dxf": "dxf",
                ".csv": "points", ".txt": "points", ".xyz": "points", ".pnezd": "points", ".asc": "asc"}


def format_of(path: str) -> str:
    """The surface format a file's extension stands for; LandXML for anything else."""
    return BY_EXTENSION.get(os.path.splitext(path)[1].lower(), "landxml")
