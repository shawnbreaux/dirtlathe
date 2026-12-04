"""`dirtlathe plan`: turn the grading model a project manager receives into a dirtlathe program.

Input is the engineer's LandXML (Civil 3D, OpenRoads, Land Desktop, Trimble
Business Center ...) with an existing-ground and a finished-grade surface,
in one file or two. Output is a commented, checkable `.dirt` program:

* site: units and CRS from the file, the job limits traced from the outer
  edge of the design surface, a grid sized for the job;
* zones: the job limits (finish), and derived cut and fill areas that
  re-evaluate on every survey;
* a stockpile for the earthwork balance (spoil or borrow), placed outside the
  limits and marked CHECK;
* tasks: cut to fill, top up, compact, finish, with measured `until`
  conditions; safety rules and a drift replan.

A fleet file (dirtlathe `machine` and `probe` declarations) replaces the default
fleet. Everything the file cannot say (fleet, haul, stockpile location) is
written as an assumption with a `# CHECK:` comment for the PM to confirm.
"""
from __future__ import annotations

import datetime as _dt
import math
import os
import re

import numpy as np

from . import landxml_data
from .landxml import rasterize, read_project, read_tin, tin_boundary
from .materials import INCH, factors_from_landxml, find
from .units import Quantity

# Words that designers use in surface names. They must stand alone (`EG`, `Site-FG`), so `LEGEND` does not count as
# `EG`.
DESIGN_NAMES = re.compile(r"(^|[^a-z])(fg|finish|final|proposed|prop|design|dsgn|top|grade)([^a-z]|$)", re.I)
EXISTING_NAMES = re.compile(r"(^|[^a-z])(eg|existing|exist|ex|og|original|survey|ground|topo)([^a-z]|$)", re.I)
# Round grid sizes to choose from, the default finish tolerance, and feet per site unit, each by site unit.
NICE = {"ft": [0.5, 1, 2, 2.5, 5, 10, 20], "usft": [0.5, 1, 2, 2.5, 5, 10, 20], "m": [0.1, 0.25, 0.5, 1, 2, 5]}
DEFAULT_TOL = {"ft": "0.1 ft", "usft": "0.1 usft", "m": "3 cm"}
FT_PER = {"ft": 1.0, "usft": 1200 / 3937 / 0.3048, "m": 1 / 0.3048}


def pick_surfaces(names: list[str], design: str | None, existing: str | None,
                  roles: dict[str, str | None] | None = None) -> tuple[str, str]:
    """Decide which surface in the file is the design and which the existing ground: from the role the file gives
    each (its `state`, existing or proposed; see `landxml_data`), else from their names (FG, Finish, Proposed ...
    against EG, Existing, OG ...). A surface named as a subgrade (Datum, Subgrade) is never the design. Explicit
    names win; if the file does not make it clear, say so rather than guess.
    """
    if design and existing:
        return design, existing
    roles = roles or {}
    cands = [n for n in names if roles.get(n) != "subgrade"]
    d = design or next((n for n in cands if roles.get(n) == "design"), None) or next(
        (n for n in cands if DESIGN_NAMES.search(n)), None)
    e = existing or next((n for n in cands if n != d and roles.get(n) == "existing"), None) or next(
        (n for n in cands if n != d and EXISTING_NAMES.search(n)), None)
    if d is None or e is None or d == e:
        raise ValueError(f"cannot tell the design and existing surfaces apart in {names}; "
                         "name them with --design and --existing")
    return d, e


def simplify(poly: list[tuple[float, float]], tol: float) -> list[tuple[float, float]]:
    """Douglas-Peucker on a closed ring."""
    p = np.array(poly, float)
    if len(p) <= 4:
        return poly
    # A closed ring has no ends to anchor the algorithm, so split it at the point farthest from the first one and
    # simplify the two halves.
    far = int(np.argmax(np.hypot(*(p - p[0]).T)))

    def dp(a: np.ndarray) -> list[int]:
        """Douglas-Peucker on an open run of points: keep the point farthest from the straight line between the ends
        if it is more than `tol` away, and recurse on both sides. Returns the indices kept.
        """
        if len(a) < 3:
            return list(range(len(a)))
        d = a[-1] - a[0]
        n = math.hypot(*d) or 1e-12
        dist = np.abs(d[0] * (a[:, 1] - a[0, 1]) - d[1] * (a[:, 0] - a[0, 0])) / n
        k = int(np.argmax(dist))
        if dist[k] <= tol:
            return [0, len(a) - 1]
        left, right = dp(a[:k + 1]), dp(a[k:])
        return left[:-1] + [k + i for i in right]

    ring = np.vstack([p, p[:1]])
    keep = dp(ring[:far + 1]) + [far + i for i in dp(ring[far:])][1:]
    out = [(float(ring[i, 0]), float(ring[i, 1])) for i in keep[:-1]]
    return out if len(out) >= 3 else poly


def _area(p: np.ndarray) -> float:
    """The area enclosed by a ring of points (the shoelace formula)."""
    x, y = p[:, 0], p[:, 1]
    return abs(float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))) / 2


def _fmt(v: float) -> str:
    """A number with at most two decimals and no trailing zeros, as a person would write it in a program."""
    return f"{v:.2f}".rstrip("0").rstrip(".")


def _poly(poly: list[tuple[float, float]], indent: str) -> str:
    """A polygon as dirtlathe source text, four points to a line, continuation lines indented by `indent`."""
    pts = [f"({_fmt(x)}, {_fmt(y)})" for x, y in poly]
    lines, row = [], []
    for p in pts:
        row.append(p)
        if len(row) == 4:
            lines.append(", ".join(row))
            row = []
    if row:
        lines.append(", ".join(row))
    return "[" + (",\n" + indent).join(lines) + "]"


DEFAULT_FLEET = """\
probe mast {{
  kind        static              # lidar on a mast or tower; use tethered_uav for a tethered drone
  sensor      lidar
  rate        5 min
  accuracy    {acc}
  coverage    site
  stale_after 15 min
}}

machine dz1 {{ class dozer;   blade 12 ft;  max_speed 3 mph }}
machine dz2 {{ class dozer;   blade 12 ft;  max_speed 3 mph }}
machine rl1 {{ class roller;  drum 7 ft;    max_speed 4 mph }}
"""


def _layers(project: str, info: dict, unit: str, design: str, existing: str, subgrade: str | None,
            grid: tuple[float, float, float, int, int], fg: np.ndarray, tol: float, box: tuple[float, float]) -> dict:
    """What the file says lies between the subgrade and the design, as program text: a zone with its `layer`
    statements, a stockpile for each material and comments for everything only a person can confirm.

    The layers are placed only where the file gives their thickness: a subgrade surface (Datum, Subgrade, or one
    a grade model marks as subgrade) under the design, or the typical thickness of each corridor layer. Their
    materials come from the corridor's layers or the grade model's zones, else "dense graded aggregate" (CHECK).
    Areas the file only marks with a material (LandXML 2.0 textures) are written as commented zones to complete.
    """
    x0, y0, cell, nx, ny = grid
    out: dict = {"zone": [], "tons": {}, "notes": [], "excavator": False, "layers": []}
    names = [s["name"] for s in info["surfaces"]]
    sg = subgrade or next((s["name"] for s in info["surfaces"] if s["role"] == "subgrade"
                           and s["name"] not in (design, existing)), None)
    stated = [ly for ly in landxml_data.layers(info) if find(ly["material"])]       # top to bottom
    if subgrade and subgrade not in names:
        raise ValueError(f"no surface named {subgrade!r} (found {names})")
    if sg is None:
        if stated:
            out["notes"].append("# The file names layers (" + ", ".join(find(ly["material"]).label  # type: ignore
                                                                        for ly in stated)
                                + ") but no subgrade surface: add their zone and `layer` lines by hand (CHECK).")
        return out
    sp, sfc, _ = read_tin(project, sg)
    sub = rasterize(sp, sfc, x0, y0, cell, nx, ny)
    thick = fg - sub
    where = np.isfinite(thick) & (thick > tol)
    if not where.any():
        out["notes"].append(f"# Subgrade surface '{sg}' is not under the design: no layers placed (CHECK).")
        return out
    out["sub"] = np.where(where, sub, np.nan)
    t_med = float(np.median(thick[where]))
    lo, hi = (float(v) for v in np.percentile(thick[where], [5, 95]))
    ring = simplify(tin_boundary(sp, sfc), cell / 2)
    area = _area(np.array(ring)) or float(where.sum() * cell * cell)
    known = [ly for ly in stated if ly["thickness"]]
    check = ""
    if stated and len(known) == len(stated):
        layers = [(ly["material"], float(ly["thickness"])) for ly in reversed(stated)]
        if abs(sum(t for _, t in layers) - t_med) > max(tol, 0.1 * t_med):
            check = f"  # CHECK: the layers add to {_fmt(sum(t for _, t in layers))} {unit}, the surfaces to " \
                    f"{_fmt(t_med)} {unit}"
    elif stated and len(known) == len(stated) - 1:          # one thickness missing: what the surfaces leave
        rest = t_med - sum(float(ly["thickness"]) for ly in known)
        layers = [(ly["material"], float(ly["thickness"] or rest)) for ly in reversed(stated)]
        check = "  # CHECK: the thickness of the layer the file does not give is what the surfaces leave"
    elif len(stated) == 1:
        layers = [(stated[0]["material"], t_med)]
    else:
        layers = [("dense graded aggregate", t_med)]
        check = "  # CHECK: material" + (f" (the file names {', '.join(ly['material'] for ly in stated)})"
                                         if stated else " not stated in the file")
    layers = [(m, t) for m, t in layers if t > 0]
    mpu = Quantity(1, unit).si                                   # metres per site unit
    lu, per_lu = ("cm", 100 * mpu) if unit == "m" else ("in", mpu / INCH)
    kinds = {find(k).kind for k, _ in layers}                   # type: ignore[union-attr]
    zone = ["# Under the design: the stone and paving between the subgrade surface "
            f"'{sg}' and the design, {_fmt(lo)} to {_fmt(hi)} {unit} thick (5th to 95th percentile).",
            "# The earthwork stops at the subgrade; each layer is placed after it, bottom to top.",
            f"zone layered {{ role finish; area polygon {_poly(ring, '                                 ')}",
            f"                tolerance ±{_fmt(tol)} {unit}" + ("; structural" if kinds & {"aggregate", "others"}
                                                               else "")]
    for k, (key, t) in enumerate(layers):
        m = find(key)
        assert m is not None
        out["layers"].append(m.label)
        zone.append(f'                layer "{m.label}" {_fmt(t * per_lu)} {lu}' + (check if k == len(layers) - 1
                                                                                     else ""))
        out["excavator"] |= m.kind == "riprap"
        _tons(out["tons"], m, area * t * mpu ** 3)
    zone.append("}")
    out["zone"] = zone
    return out


def _tons(acc: dict[str, float], m, placed_m3: float) -> None:
    """Add to `acc` the tons of stone to order for `placed_m3` of it laid: its placed density, and 10 % for waste
    and trimming. Soil, topsoil and work by others are not ordered here."""
    if m.kind in ("aggregate", "riprap"):
        acc[m.label] = acc.get(m.label, 0.0) + placed_m3 * m.in_place / 907.18474 * 1.10


def _stockpiles(tons: dict[str, float], box: tuple[float, float], cell: float) -> list[str]:
    """A stockpile for each stone to order, in a column west of the job (CHECK: where it is tipped)."""
    out: list[str] = []
    bx, by = box
    side = 4 * cell
    for k, (label, t) in enumerate(tons.items()):
        name = re.sub(r"[^a-z0-9]+", "_", label.lower()).strip("_")
        name = name if name[0].isalpha() else "stone_" + name
        y = by + k * (side + cell)
        poly = [(bx - side - cell, y), (bx - cell, y), (bx - cell, y + side), (bx - side - cell, y + side)]
        out += [f"# CHECK: where the {label} is tipped, and how much (the volume it lays + 10 %).",
                f"stockpile {name} {{ area polygon {_poly(poly, '                            ')};",
                f'                  material "{label}"; available {t:.0f} ton }}']
    return out


# A typical section for an area the file marks only with its surface material, bottom to top, in inches: what a
# site plan would show for a parking lot, a walk or a lawn. Written with a CHECK: the file gives no thickness.
TYPICAL = {"asphalt": (("dense graded aggregate", 6), ("asphalt", 2)),
           "concrete": (("no. 57", 4), ("concrete", 4)),
           "pavers": (("dense graded aggregate", 6), ("sand", 1), ("pavers", 3)),
           "dense graded aggregate": (("dense graded aggregate", 6),),
           "topsoil": (("topsoil", 4),), "landscaping": (("topsoil", 4),)}


def _areas(data: dict, unit: str, grid: tuple[float, float, float, int, int], fg: np.ndarray,
           sub: np.ndarray | None, tons: dict[str, float]) -> tuple[list[str], bool]:
    """A zone for each area a surface marks with a material (LandXML 2.0 textures), with its layers: the typical
    section for that material, its bottom layer made up to the thickness between the design and the subgrade
    surface when the file has one there. Returns the program lines, and whether any needs riprap (an excavator)."""
    from .grid import polygon_mask
    x0, y0, cell, nx, ny = grid
    xs = (x0 + (np.arange(nx) + 0.5) * cell).astype(np.float64)
    ys = (y0 + (np.arange(ny) + 0.5) * cell).astype(np.float64)
    mpu = Quantity(1, unit).si
    lu, per_in = ("cm", 2.54) if unit == "m" else ("in", 1.0)
    lines: list[str] = []
    counts: dict[str, int] = {}
    for s in data["surfaces"]:
        for b in s["boundaries"]:
            key = b.get("material")
            if key not in TYPICAL or len(b["points"]) < 3:
                if key and key not in TYPICAL:
                    lines.append(f"# An area of {find(key).label} in surface '{s['name']}': no typical section; "  # type: ignore
                                 "give it a zone and its layers (CHECK).")
                continue
            ring = simplify([tuple(p) for p in b["points"]], cell / 2)
            mk = polygon_mask(ring, xs, ys)
            if mk.sum() < 4:
                continue
            section = [(k, t * INCH / mpu) for k, t in TYPICAL[key]]         # site units
            how = "a typical section, not from the file"
            if sub is not None and np.isfinite(sub[mk]).any():
                total = float(np.nanmedian((fg - sub)[mk]))
                rest = total - sum(t for _, t in section[1:])
                if rest > 0:
                    section[0] = (section[0][0], rest)
                    how = f"the thickness between the design and the subgrade surface ({_fmt(total)} {unit})"
            counts[key] = counts.get(key, 0) + 1
            name = re.sub(r"[^a-z0-9]+", "_", f"area_{key}_{counts[key]}")
            kinds = {find(k).kind for k, _ in section}                      # type: ignore[union-attr]
            area = float(mk.sum() * cell * cell)
            lines += [f"# CHECK: {find(key).label} area in surface '{s['name']}': layers from {how}.",  # type: ignore
                      f"zone {name} {{ role finish; area polygon {_poly(ring, ' ' * (len(name) + 28))}"
                      + ("; structural" if kinds & {"aggregate", "others"} else "")]
            for k, t in section:
                m = find(k)
                assert m is not None
                lines.append(f'  layer "{m.label}" {_fmt(t * mpu / INCH * per_in)} {lu}')
                _tons(tons, m, area * t * mpu ** 3)
            lines += ["}", ""]
    return lines, False


def _pipes(data: dict, unit: str, tons: dict[str, float]) -> tuple[list[str], bool]:
    """A `pipe` declaration for each pipe of the file whose two ends have inverts: its line from structure to
    structure, its diameter (in the file's diameter unit) and its material; the rest by national practice (see
    `pipes.py`), and the No. 57 its bedding and embedment take added to `tons`. A pipe without inverts, or without
    a known material, is marked CHECK. Returns the lines, and whether there are any."""
    from . import pipes
    from .materials import find_pipe
    dunit = {"inch": "in", "millimeter": "mm", "centimeter": "cm", "foot": "ft", "meter": "m"}.get(
        data["units"].get("diameterUnit", ""), "in" if data["units"].get("system") == "Imperial" else "mm")
    lines: list[str] = []
    for net in data["pipe_networks"]:
        for p in net["pipes"]:
            name = re.sub(r"[^a-z0-9_]", "_", f"pipe_{p['name']}".lower())
            where = f"{net['type'] or ''} pipe {p['name']} ({p['from']} to {p['to']})".strip()
            if p["invert_start"] is None or p["invert_end"] is None or len(p["line"]) < 2 or not p["diameter"]:
                lines.append(f"# CHECK: {where}: the file gives no inverts, ends or diameter for it; declare it by "
                             "hand.")
                continue
            m = find_pipe(p["material"] or "")
            (ax, ay), (bx, by) = p["line"][0], p["line"][1]
            d = Quantity(p["diameter"], dunit).si
            od = pipes.outside(m or find_pipe("rcp"), d)                  # type: ignore[arg-type]
            w = pipes.trench_width(od)
            top = od / 2 if (m is None or m.rigid) else od + pipes.FLEX_COVER
            stone = w * (pipes.BEDDING[1] + top) - math.pi * od * od / 4 * pipes.below(od, top)
            length = float(np.hypot(bx - ax, by - ay)) * Quantity(1, unit).si
            _tons(tons, find(pipes.BEDDING[0]), stone * length)
            lines += [f"# {where}, {p['length']} {unit}" + (f"; the file's material {p['material']!r}"
                                                             if p["material"] and m is None else "") + ".",
                      f"pipe {name} {{ along [({_fmt(ax)}, {_fmt(ay)}), ({_fmt(bx)}, {_fmt(by)})]",
                      f"  invert {_fmt(p['invert_start'])} {unit} {_fmt(p['invert_end'])} {unit}; diameter "
                      f"{_fmt(p['diameter'])} {dunit}",
                      f"  material {m.label if m else 'RCP'}; spoil -> sp1"
                      + ("" if m else "   # CHECK: material not stated in the file"), "}", ""]
    return lines, any(ln.startswith("pipe ") for ln in lines)


def _site_lines(data: dict, soil: str | None, topsoil: str | None, unit: str, corner: tuple[float, float],
               cell: float, area: float) -> tuple[list[str], list[str], list[str]]:
    """The site's soil lines (the soil named, or the corridor's swell and shrink factors), the topsoil depth and
    its stockpile, and comments on what else the file holds: its own cut and fill, parcels, pipes to trench and
    areas marked with a material. Returns (site lines, header comments, stockpile lines)."""
    site: list[str] = []
    notes: list[str] = []
    pile: list[str] = []
    if soil:
        if find(soil) is None or find(soil).kind != "soil":            # type: ignore[union-attr]
            raise ValueError(f"unknown soil {soil!r}: see docs/MATERIALS.md")
        site.append(f'  soil     "{find(soil).label}"')                 # type: ignore[union-attr]
    sw = next(((a["swell"], a["shrink"]) for a in data["alignments"] if a["swell"] or a["shrink"]), (None, None))
    swell, shrink = factors_from_landxml(*sw)
    if swell and 1 <= swell <= 2:
        site.append(f"  swell    {swell:g}          # from the file's cross sections")
    if shrink and 0.5 <= shrink <= 1.5:
        site.append(f"  shrink   {shrink:g}          # from the file's cross sections")
    if topsoil:
        q = Quantity(float(topsoil.split()[0]), topsoil.split()[1]) if len(topsoil.split()) == 2 else None
        if q is None or q.dim != "length":
            raise ValueError(f"topsoil depth {topsoil!r}: give a length, e.g. '6 in'")
        site.append(f"  topsoil  {topsoil}          # stripped first and kept apart")
        x, y = corner
        side = max(4 * cell, math.sqrt(area * q.to(unit) * 1.3 / 2.0))   # piled 2 units high, swollen
        poly = [(x - side - 4 * cell, y + 4 * cell), (x - 4 * cell, y + 4 * cell), (x - 4 * cell, y + 4 * cell + side),
                (x - side - 4 * cell, y + 4 * cell + side)]
        pile = ["# CHECK: where the topsoil is kept until it is spread back.",
                f"stockpile topsoil {{ area polygon {_poly(poly, '                              ')};",
                "                    material topsoil }"]
    beside = sorted({f"{ly['name']} ({find(ly['dirtlathe']).label})" if ly["dirtlathe"] else str(ly["name"])  # type: ignore
                     for al in data["alignments"] for ly in al["layers"]
                     if landxml_data.BESIDE.search(ly["name"] or "")})
    if beside:
        notes.append("# The corridor also has " + ", ".join(beside) + " beside the pavement: give each that this "
                     "site builds a zone of its own (CHECK).")
    for v in data["volumes"]:
        notes.append(f"# The file's own volumes '{v['name']}' ({v['base']} to {v['compare']}): cut {v['cut']}, "
                     f"fill {v['fill']}.")
    if data["parcels"]:
        notes.append(f"# Parcels in the file ({data['parcel_count']}): "
                     + ", ".join(str(p["name"]) for p in data["parcels"][:12])
                     + (" ..." if data["parcel_count"] > 12 else "")
                     + ". Declare zones for any that need their own work.")
    return site, notes, pile


def _tally_materials(boundaries: list[dict]) -> dict[str, int]:
    """How many boundaries of a surface mark each known material."""
    out: dict[str, int] = {}
    for b in boundaries:
        if b.get("material"):
            label = find(b["material"]).label                    # type: ignore[union-attr]
            out[label] = out.get(label, 0) + 1
    return out


def plan(project: str, out: str, design: str | None = None, existing: str | None = None,
         existing_file: str | None = None, fleet: str | None = None, tolerance: str | None = None,
         max_cells: int = 40_000, name: str | None = None, compaction: bool = True,
         source: str | None = None, notes: tuple[str, ...] | list[str] = (),
         limits: list[tuple[float, float]] | None = None,
         along: list[tuple[float, float]] | None = None, cell: float | None = None, subgrade: str | None = None,
         soil: str | None = None, topsoil: str | None = None) -> dict:
    """Write a dirtlathe program for the grading job in `project`. Returns a summary.

    With `compaction` off the fill is spread in lifts and not rolled, as on cropland: no roller in the default
    fleet, no compaction task, and rain holds all the work. `source` replaces the header's "from <file>" (for a
    design that dirtlathe itself made) and `notes` are comment lines added under it. `limits` gives the job limits as a
    polygon (a surveyed field boundary) in place of the design surface's own edge. `along` is a line for the
    cutting and finishing passes to follow (a swale's centreline), in place of working in straight strips, and
    `cell` the site grid to use when the design was made on one, in place of choosing it from `max_cells`.

    Everything else the file holds is used where it can be (see `landxml_data`): the surfaces' roles pick the
    design and existing ground; a subgrade surface under the design, with the corridor's or grade model's layers,
    becomes a zone of stone (and paving by others) placed after the earthwork, with a stockpile for each stone
    (`subgrade` names that surface when the file does not make it clear); the corridor's swell and shrink factors
    become the site's. Parcels, pipes and areas of a known material are written as comments to confirm. `soil` is
    the site's soil and `topsoil` the depth stripped before the earthwork (with a stockpile to keep it in).

    Tasks are given to `class dozer` when the fleet has one. A fleet without dozers (a tractor-drawn scraper and a
    land plane, say) gets each task by capability instead, so any machines that can cut, spread and finish will do.
    """
    info = read_project(project)
    data = landxml_data.read(project)
    roles = {s["name"]: s["role"] for s in data["surfaces"]}
    names = [s["name"] for s in info["surfaces"]]
    if existing_file:
        ex_info = read_project(existing_file)
        existing = existing or ex_info["surfaces"][0]["name"]
        design = design or pick_surfaces([*names, "__ex__"], design, "__ex__", roles)[0]
    else:
        design, existing = pick_surfaces(names, design, existing, roles)
    unit = info["unit"] or "ft"
    if unit not in NICE:
        raise ValueError(f"unsupported length unit {unit}")
    dp, dfc, _ = read_tin(project, design)
    ep, efc, _ = read_tin(existing_file or project, existing)
    # Job limits: outer edge of the design surface, simplified to about half a grid cell.
    ring = limits or tin_boundary(dp, dfc)
    rp = np.array(ring, float)
    (x0, y0), (x1, y1) = rp.min(0), rp.max(0)
    area = _area(rp)
    # The finest round cell size that keeps the grid within `max_cells`, so large jobs stay fast and small ones stay
    # sharp.
    cell = cell or next((c for c in NICE[unit] if (x1 - x0) * (y1 - y0) / c ** 2 <= max_cells), NICE[unit][-1])
    edge = "the given boundary" if limits else "outer edge of the design surface"
    limits = simplify(ring, cell / 2)
    nx, ny = math.ceil((x1 - x0) / cell), math.ceil((y1 - y0) / cell)
    fg = rasterize(dp, dfc, x0, y0, cell, nx, ny)
    eg = rasterize(ep, efc, x0, y0, cell, nx, ny)
    if np.isnan(eg).any():
        miss = float(np.isnan(eg).mean() * 100)
        raise ValueError(f"existing surface '{existing}' leaves {miss:.1f} % of the job's grid uncovered; "
                         "the existing ground must cover the design surface's extent")
    job = np.isfinite(fg)
    a_cell = cell * cell
    tol_txt = tolerance or DEFAULT_TOL[unit]
    num, tunit = tol_txt.lstrip("±").split()
    tol_v = Quantity(float(num), tunit).to(unit)
    lay = _layers(project, data, unit, design, existing, subgrade, (x0, y0, cell, nx, ny), fg, tol_v, (x0, y0))
    # The earthwork is to the subgrade, under any stone and paving.
    work = np.where(np.isfinite(lay["sub"]), np.minimum(lay["sub"], fg), fg) if lay.get("sub") is not None else fg
    # Topsoil stripped first goes to its own pile: what is left to cut is less, and what is to fill is more.
    strip = Quantity(float(topsoil.split()[0]), topsoil.split()[1]).to(unit) if topsoil and len(
        topsoil.split()) == 2 else 0.0
    d = np.where(job, work - (eg - strip), 0.0)
    # Earthwork quantities in place: only what is outside tolerance counts as work.
    cut = float(-d[d < -tol_v].sum() * a_cell)
    fill = float(d[d > tol_v].sum() * a_cell)
    # Balance in bank volume: fill in place needs fill / shrink of bank (compacted per bank volume). The shrink is
    # the file's, else the soil's, else 1.0 (the planner's default beliefs, swell 1.25 and keep 0.80).
    file_shrink = factors_from_landxml(*next(((a["swell"], a["shrink"]) for a in data["alignments"]
                                              if a["swell"] or a["shrink"]), (None, None)))[1]
    soil_shrink = find(soil).shrink if soil and find(soil) else None             # type: ignore[union-attr]
    shrink_v = file_shrink if file_shrink and 0.5 <= file_shrink <= 1.5 else soil_shrink or 1.0
    net = cut - fill / shrink_v
    vu = "yd3" if unit != "m" else "m3"
    to_vu = FT_PER[unit] ** 3 / 27 if unit != "m" else 1.0
    cut_v, fill_v, net_v = cut * to_vu, fill * to_vu, net * to_vu
    # Stockpile: a square outside the limits' bounding box, on the side with the most room is unknown,
    # so the east side; sized for the imbalance plus 25 %.
    side = max(4 * cell, math.sqrt(max(abs(net), 1.0) * 1.25 / 2.0))   # piled 2 units high
    gap = 4 * cell
    sp = [(x1 + gap, y0), (x1 + gap + side, y0), (x1 + gap + side, y0 + side), (x1 + gap, y0 + side)]
    site_name = re.sub(r"[^a-z0-9_]", "_", (name or os.path.splitext(os.path.basename(project))[0]).lower())
    if not site_name[0].isalpha():
        site_name = "site_" + site_name
    rel = lambda p: os.path.relpath(p, os.path.dirname(os.path.abspath(out)) or ".")  # noqa: E731
    crs = f"EPSG:{info['epsg']}" if info["epsg"] else f"LOCAL:{unit}"
    soil_m = find(soil) if soil else None
    lift = "8 in" if unit != "m" else "20 cm"
    if soil_m is not None and soil_m.max_lift and soil_m.max_lift < 8 * INCH - 1e-9:   # clays and silts: thinner
        lift = f"{soil_m.max_lift / INCH:.0f} in" if unit != "m" else f"{soil_m.max_lift * 100:.0f} cm"
    max_cut = "0.5 ft" if unit != "m" else "15 cm"
    big = "0.15 ft" if unit != "m" else "5 cm"
    finish_tol = f"{_fmt(tol_v * 150)} cm" if unit == "m" else f"{_fmt(tol_v * 1.5)} {unit}"
    near = "50 ft" if unit != "m" else "15 m"
    t = tol_txt.lstrip("±")
    if fleet:
        with open(fleet, encoding="utf-8") as f:
            fleet_txt = f.read().strip() + "\n"
    else:
        fleet_txt = DEFAULT_FLEET.format(acc="0.05 ft" if unit != "m" else "1.5 cm")
        if not compaction:
            fleet_txt = "\n".join(ln for ln in fleet_txt.splitlines() if "class roller" not in ln) + "\n"
    area_lines, _ = _areas(data, unit, (x0, y0, cell, nx, ny), fg, lay.get("sub"), lay["tons"])
    pipe_lines, any_pipe = _pipes(data, unit, lay["tons"])
    if (lay["excavator"] or any_pipe) and not re.search(r"\bclass\s+excavator\b", fleet_txt):
        fleet_txt += ("machine ex1 { class excavator; bucket 1.5 yd3; bucket_width 4 ft; max_speed 2 mph }"
                      "   # digs trenches, lays pipe, sets riprap\n")
    dozers = re.search(r"\bclass\s+dozer\b", fleet_txt) is not None
    by = lambda cap: "class dozer" if dozers else f"cap {cap}"  # noqa: E731
    # A task's `along` line, for a task whose keys are padded to `pad` characters; nothing without a line.
    follow = lambda pad: [f"  {'along':<{pad}}{_poly(along, ' ' * (pad + 3))}"] if along else []  # noqa: E731
    probe = re.search(r"^probe\s+(\w+)", fleet_txt, re.M)
    if not probe:
        raise ValueError("the fleet needs a probe (the site's measurement source)")
    # The stale rule holds work when the probe's data is older than the probe itself says it may be.
    stale = re.search(r"\bstale_after\s+([\d.]+\s*[a-z]+)", fleet_txt)
    stale_txt = stale.group(1) if stale else "15 min"
    exporting, importing = net > 0, net < 0
    acres_or_ha = area / 10000 if unit == "m" else area * FT_PER[unit] ** 2 / 43560
    today = _dt.date.today().isoformat()
    site_extra, extra_notes, topsoil_pile = _site_lines(data, soil, topsoil, unit, (x0, y1), cell, area)
    lines = [
        "dirtlathe 0.0.2",
        "",
        f"# Generated by `dirtlathe plan` on {today} from {source or os.path.basename(project)}"
        + (f" ({info['application']})" if info["application"] and not source else ""),
        f"# Design surface '{design}', existing surface '{existing}'"
        + (f" from {os.path.basename(existing_file)}" if existing_file else "") + ".",
        f"# Job limits: {edge}, {acres_or_ha:.2f} {'ha' if unit == 'm' else 'acres'},"
        f" simplified to {_fmt(cell / 2)} {unit}.",
        f"# Earthwork in place: cut {cut_v:,.0f} {vu}, fill {fill_v:,.0f} {vu}, "
        f"{'surplus' if exporting else 'deficit'} {abs(net_v):,.0f} {vu} before swell and compaction.",
        *notes,
        *extra_notes,
        *lay["notes"],
        "# Lines marked CHECK are assumptions the grading file cannot tell us. Confirm them before work.",
        "",
        f"site {site_name} {{",
        f'  crs      "{crs}"' + ("" if info["epsg"] else "   # CHECK: no coordinate system in the file"),
        f"  units    {unit}",
        f'  design   "{rel(project)}" format landxml surface "{design}"',
        f'  existing "{rel(existing_file or project)}" format landxml surface "{existing}"',
        f"  boundary polygon {_poly(limits, '                   ')}",
        f"  grid     {_fmt(cell)} {unit}",
        *site_extra,
        "}",
        "",
        "# CHECK: fleet. Replace with your machines and probe (--fleet fleet.dirt).",
        fleet_txt.rstrip(),
        "",
        "# The job: everything inside the design surface's edge, finished to tolerance.",
        f"zone limits   {{ role finish; area polygon {_poly(limits, '                                 ')};"
        f" tolerance ±{t} }}",
        "# Derived zones: re-evaluated on every survey, so they shrink as the work gets done.",
        f"zone cut_area  {{ role cut;  area where residual > {t};  tolerance ±{t} }}",
        f"zone fill_area {{ role fill; area where residual < -{t}; tolerance ±{t}",
        f"                 lift {lift}" + ("; compaction 95 % proctor }" if compaction else " }"),
        "",
        "# CHECK: stockpile location and quantity. "
        + ("Surplus material goes here." if exporting else "Borrow comes from here."),
        f"stockpile sp1 {{ area polygon {_poly(sp, '                          ')};",
        f"                 available {max(0.0, -net_v * 1.25) if importing else 0:.0f} {vu}; material \"site soil\" }}",
        "",
        *([*lay["zone"], ""] if lay["zone"] else []),
        *area_lines,
        *([*_stockpiles(lay["tons"], (x0, y0), cell), ""] if lay["tons"] else []),
        *pipe_lines,
        *([*topsoil_pile, ""] if topsoil_pile else []),
        "task cut_to_fill {",
        "  op      cut",
        "  zone    cut_area",
        f"  by      {by('cut')}",
        f"  max_cut {max_cut} per pass",
        *follow(8),
        "  spoil   -> [fill_area, sp1]       # fill low ground first; surplus to the stockpile",
        f"  until   residual(limits).high < {finish_tol}",
        "}",
        "",
        "task top_up {",
        "  op     fill",
        "  zone   fill_area",
        f"  by     {by('spread')}",
        "  source [sp1]",
        f"  lift   {lift}",
        "  after  cut_to_fill done",
        f"  until  residual(limits).low > -{finish_tol}",
        "}",
        "",
        *(["task compact {",
           "  op     compact",
           "  zone   limits",
           "  by     class roller",
           "  passes 4",
           "  after  cut_to_fill start",
           "  until  done(top_up) and compaction(limits) >= 95 %",
           "}",
           ""] if compaction else []),
        "task finish_grade {",
        "  op     finish",
        "  zone   limits",
        f"  by     {by('finish')}",
        "  after  cut_to_fill done",
        "  after  top_up done",
        *follow(7),
        "  source [sp1]",
        "  until  in_tolerance(limits)",
        "}",
        "",
        "rule people_near_machines {",
        f"  when proximity(person, machine) < {near}",
        "  do   stop all",
        "}",
        "",
        f"rule {probe.group(1)}_stale {{",
        f"  when age({probe.group(1)}) > {stale_txt}",
        "  do   hold all",
        "}",
        "",
        "rule rain {",
        "  when weather(rain) > 0.25 in/h",
        "  do   pause task compact" if compaction else "  do   hold all                    # wet soil smears and ruts",
        "}",
        "",
        "replan drift {",
        f"  when deviation() > {big}",
        "}",
        "",
    ]
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    return {"out": out, "site": site_name, "units": unit, "design": design, "existing": existing,
            "layers": lay["layers"],
            "grid": f"{_fmt(cell)} {unit}", "cells": nx * ny, "limits_vertices": len(limits),
            f"cut_{vu}": round(cut_v), f"fill_{vu}": round(fill_v), "balance": "surplus" if exporting else "deficit"}
