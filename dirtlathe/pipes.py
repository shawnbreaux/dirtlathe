"""Pipes: a trench dug along the pipe's line, stone bedding, the pipe laid, stone embedment, and backfill to grade.

A `pipe` declaration gives the line, the invert (the inside bottom of the pipe) at each end, the diameter and the
material. The rest follows national practice unless the program says otherwise:

* **Trench width:** the larger of the pipe's outside diameter + 16 in and 1.25 x the outside diameter + 12 in
  (ASTM D2321, used for rigid pipe too as a working minimum).
* **Bedding:** 6 in of No. 57 under the pipe (ASTM D2321 asks for at least 4 in, 6 in in rock; ASTM C1479 for
  concrete pipe 3 to 6 in).
* **Embedment:** flexible pipe (PVC, HDPE, polypropylene, corrugated metal, steel) in stone to 12 in over its crown;
  rigid pipe (concrete, clay, ductile iron) haunched to its springline.
* **Backfill:** the site's soil (`"site soil"`), from the trench's own spoil pile, compacted in lifts; or flowable
  fill, poured.

The work goes in five tasks, each waiting for the one before: `trench_<pipe>` (an excavator digs to the bottom of
the bedding, its spoil to a stockpile, never left on the trench edge), `bed_<pipe>`, `lay_<pipe>` (the excavator
sets the pipe), `embed_<pipe>` and `backfill_<pipe>`, which brings the trench back to the ground the rest of the work
aims at there. The trench waits for every task that works its ground; the layers of a zone over it wait for its
backfill. Each task ends when its cells are at its target (`reached(task)`).

The grid has one height per cell and cannot hold a round pipe in a square trench. The pipe is counted as an equal
volume spread over the trench's width (`Pipe.equiv`): what stone and backfill go in is then right, and a survey of the
finished trench sees what the real one would.
"""
from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

import numpy as np

from . import line
from .checker import Model
from .materials import INCH, Material, find, find_pipe
from .units import Quantity

FLEX_COVER = 12 * INCH             # stone over a flexible pipe's crown
BEDDING = ("no. 57", 6 * INCH)     # under any pipe
TRENCH_CUT = 0.6096                # the most an excavator takes in one pass along the trench, m (2 ft)
OSHA_DEPTH = 5 * 0.3048            # a trench this deep or deeper needs a protective system (29 CFR 1926.652)
EGRESS_DEPTH = 4 * 0.3048          # and from here a way out within 25 ft of everyone in it (1926.651(c)(2))
ENGINEER_DEPTH = 20 * 0.3048       # deeper than this an engineer designs the protection (Subpart P, Appendix F)


def outside(m: Material, d: float) -> float:
    """A pipe's outside diameter from its inside one, in metres: concrete and clay walls are about D/12 + 1 in
    thick; corrugated plastic is about 1.18 D outside; others have thin walls."""
    if m.key in ("rcp", "vcp"):
        return d + 2 * (d / 12 + INCH)
    if m.key in ("hdpe", "pp"):
        return 1.18 * d
    if m.key == "cmp":
        return d + INCH
    return d + 0.6 * INCH


def trench_width(od: float) -> float:
    """ASTM D2321's minimum trench width, in metres, for an outside diameter `od`."""
    return max(od + 16 * INCH, 1.25 * od + 12 * INCH)


def below(od: float, h: float) -> float:
    """The share of a pipe's cross-section that lies below height `h` over its bottom (a circular segment)."""
    r = od / 2
    if h <= 0:
        return 0.0
    if h >= od:
        return 1.0
    seg = r * r * math.acos((r - h) / r) - (r - h) * math.sqrt(2 * r * h - h * h)
    return seg / (math.pi * r * r)


@dataclass
class Pipe:
    """A pipe resolved to numbers, in metres: its line (site units), inverts, inside and outside diameters, trench
    width, its material, and the materials and depths of what goes round it."""
    name: str
    along: list[tuple[float, float]]
    invert: tuple[float, float]
    diameter: float
    od: float
    width: float
    material: Material
    bedding: Material
    bed: float
    embedment: Material
    embed: float                     # height of the embedment's top over the pipe's invert
    backfill: Material
    spoil: list[str]

    @property
    def equiv(self) -> float:
        """The pipe's cross-section spread over the trench's width: its height if it were a flat layer, m."""
        return math.pi * self.od ** 2 / 4 / self.width


def resolve(model: Model, name: str) -> Pipe:
    """A program's `pipe` declaration with its defaults filled in (see the module's description)."""
    p = model.pipes[name]
    m = find_pipe(p["material"])
    assert m is not None
    d = p["diameter"].si
    od = p["outside"].si if p.get("outside") else outside(m, d)
    bed = p.get("bedding") or {}
    emb = p.get("embedment") or {}
    bedding = find(bed.get("material") or BEDDING[0])
    embedment = find(emb.get("material") or (bedding.key if bedding else BEDDING[0]))
    backfill = find((p.get("backfill") or {}).get("material") or "site soil")     # the trench's own spoil
    assert bedding is not None and embedment is not None and backfill is not None
    # Rigid pipe is haunched to its springline unless the program says otherwise: with the word `crown`, or with a
    # height over the crown, which used to be read and passed over for rigid pipe.
    to = emb.get("to") or ("springline" if m.rigid and not emb.get("thickness") else None)
    height = od / 2 if to == "springline" else od if to == "crown" else od + (
        emb["thickness"].si if emb.get("thickness") else FLEX_COVER)
    return Pipe(name, p["along"], (p["invert"][0].si, p["invert"][1].si), d, od,
                p["width"].si if p.get("width") else trench_width(od), m, bedding,
                bed["thickness"].si if bed.get("thickness") else BEDDING[1], embedment, height, backfill,
                list(p.get("spoil") or []))


def cells(p: Pipe, xs: np.ndarray, ys: np.ndarray, u: float) -> tuple[np.ndarray, np.ndarray]:
    """The trench's cells on the grid (cell centres `xs`, `ys` in site units, `u` metres per site unit), and the
    pipe's invert at each, in site units: interpolated along the line from one end to the other."""
    gx, gy = np.meshgrid(xs, ys)
    # Project every cell centre onto the pipe's line: `s` is how far along the line it falls, `off` how far to the
    # side. The trench is the cells within half its width of the line, between the line's two ends.
    s, off = line.project(p.along, gx.ravel(), gy.ravel())
    total = line.length(p.along)
    # A trench narrower than a cell takes the cells its line runs through. Whether it hit any cell's centre used to
    # depend on where the line lay between them: a 0.8 m trench along the edge of 1 m cells was not dug at all.
    cell = min(abs(float(xs[1] - xs[0])), abs(float(ys[1] - ys[0]))) if len(xs) > 1 and len(ys) > 1 else 0.0
    mk = ((np.abs(off) <= max(p.width / u, cell * (1 + 1e-9)) / 2) & (s >= 0) & (s <= total)).reshape(gx.shape)
    frac = np.clip(s / max(total, 1e-9), 0, 1).reshape(gx.shape)
    inv = (p.invert[0] + (p.invert[1] - p.invert[0]) * frac) / u
    return mk, inv


def imply(model: Model, base: np.ndarray, xs: np.ndarray, ys: np.ndarray, u: float, unit: str,
          touches: Callable[[dict, np.ndarray], bool], condition: Callable[[str], Any], free: Callable[[str], str],
          log: Callable[[str], Any] = lambda s: None) -> dict[str, list[tuple[str, np.ndarray, np.ndarray]]]:
    """Add each pipe's five tasks to `model` and return, by pipe, the tasks in order with their cells and target
    heights (site units). `base` is the ground the work aims at without the pipe (the subgrade); `touches(task,
    cells)` says whether a task works those cells; `condition` parses an `until`; `free` gives a name nothing else
    has. `log` is told what was added and of trenches deep enough to need protection.
    """
    out: dict[str, list[tuple[str, np.ndarray, np.ndarray]]] = {}
    stock_xy = {n: tuple(np.mean(sp["area"]["polygon"], axis=0)) for n, sp in model.stockpiles.items()
                if "polygon" in (sp.get("area") or {})}
    for name in model.pipes:
        p = resolve(model, name)
        mk, inv = cells(p, xs, ys, u)
        if not mk.any():
            log(f"pipe '{name}': its trench lies outside the site's grid; it is not dug")
            continue
        # The grid draws the trench in whole cells, a little wider or narrower than it is: the pipe's volume is
        # spread over the width as drawn, so that it is counted right.
        cell_area = float(abs((xs[1] - xs[0]) * (ys[1] - ys[0]))) if len(xs) > 1 and len(ys) > 1 else 1.0
        drawn = float(mk.sum() * cell_area) / max(line.length(p.along), 1e-9) * u
        equiv = p.equiv * p.width / drawn
        # A height grid cannot hold a round pipe, so the pipe is counted as a flat slab of the same volume: `equiv`
        # is how thick that slab is over the trench as drawn. Each step's target height below adds slabs this way.
        top = np.where(mk, base, np.nan)
        # Cover is ground over the pipe's crown; less than none means the pipe would stick out of the ground.
        cover = float(np.nanmin(top[mk] - (inv[mk] + p.od / u)))
        if cover < 0:
            log(f"pipe '{name}': its crown is {-cover:.2f} {unit} above the ground it is buried in; check its inverts")
        deep = float(np.nanmax(top[mk] - (inv[mk] - p.bed / u))) * u   # deepest dig, ground to trench bottom, m
        mid = np.mean(np.array(p.along), axis=0)
        # Spoil goes where the program says, or else to the nearest soil stockpile: never onto the trench edge, where
        # its weight pushes the trench wall in.
        spoil = p.spoil or sorted((n for n, sp in model.stockpiles.items()
                                   if (m := find(sp.get("material") or "site soil")) and m.kind == "soil"
                                   and not m.unsuitable and n in stock_xy),
                                  key=lambda n: math.hypot(stock_xy[n][0] - mid[0], stock_xy[n][1] - mid[1]))
        before = [n for n, t in model.tasks.items() if touches(t, mk)]
        f_emb = below(p.od, p.embed)       # the share of the pipe that is under the top of the embedment
        # The five steps and each one's target height (site units, per cell): the trench bottom (bedding depth under
        # the invert), the invert (top of the bedding), the invert plus the pipe as a slab, the embedment's top (its
        # stone plus the part of the pipe it surrounds, so the pipe is not counted twice), and finally grade.
        stages = (("trench", "trench", None, inv - p.bed / u, f"Dig the trench for pipe {name} "
                   f"({p.width / u:.1f} {unit} wide) to {p.bed / INCH:.0f} in under the invert; spoil to "
                   f"{', '.join(spoil) or 'nowhere: no soil stockpile'}, not the trench edge."),
                  ("bed", "place", p.bedding, inv, f"Bed pipe {name} on {p.bed / INCH:.0f} in of {p.bedding.label}."),
                  ("lay", "place", p.material, inv + equiv / u, f"Lay {p.diameter / INCH:.0f} in {p.material.label} "
                   f"pipe {name} on the bedding, inverts {p.invert[0] / u:.2f} to {p.invert[1] / u:.2f} {unit}."),
                  ("embed", "place", p.embedment, inv + (p.embed + equiv * (1 - f_emb)) / u,
                   f"Embed pipe {name} in {p.embedment.label} "
                   + ("to its springline." if abs(p.embed - p.od / 2) < 1e-9 else
                      f"to {(p.embed - p.od) / INCH:.0f} in over its crown.")),
                  ("backfill", "place", p.backfill, base, f"Backfill the trench of pipe {name} with "
                   f"{p.backfill.label} to grade" + ("." if p.backfill.kind == "poured" else ", in lifts.")))
        tasks: list[tuple[str, np.ndarray, np.ndarray]] = []
        prev: str | None = None
        for step, op, mat, height, note in stages:
            tn = free(f"{step}_{name}")
            if mat is None:
                by = {"cap": "trench"}
            elif mat.kind == "poured":
                by = {"cap": "pour"}
            else:
                by = {"cap": "place"}
            t: dict[str, Any] = {"name": tn, "op": op, "pipe": name, "by": by, "implied": True, "note": note,
                                 "after": [{"task": n, "when": "done"} for n in ([prev] if prev else before)],
                                 "until": condition(f"reached({tn})")}
            if op == "trench":
                # Dug along the line, in bites no deeper than an excavator takes in one pass.
                t.update(along=p.along, max_cut=Quantity(TRENCH_CUT / u, unit), spoil=spoil)
            else:
                assert mat is not None
                prior = tasks[-1][2]
                # How much this step adds: its target over the last step's, at the deepest point. A step that adds
                # nothing still gets a sliver (a thousandth of the site's unit), so the task exists and is seen to be
                # done.
                rise = float(np.nanmax(np.where(mk, height - prior, np.nan)))
                t.update(material=mat.key, thickness=Quantity(max(rise, 1e-3), unit),
                         source=[] if mat.supplied else [n for n, sp in model.stockpiles.items()
                                                         if find(sp.get("material") or "site soil") is mat])
            model.tasks[tn] = t
            tasks.append((tn, mk, np.where(mk, height, np.nan)))
            prev = tn
        out[name] = tasks
        log(f"pipe '{name}': added {', '.join(x[0] for x in tasks)} ({p.diameter / INCH:.0f} in {p.material.label}, "
            f"trench {p.width / INCH:.0f} in wide ({drawn / INCH:.0f} in on the grid), up to {deep / 0.3048:.1f} ft "
            "deep)")
        if deep >= EGRESS_DEPTH:
            log(f"pipe '{name}': the trench is {deep / 0.3048:.1f} ft deep at most: before anyone enters it, a ladder "
                "or other way out within 25 ft of them, spoil and machines kept 2 ft or more from the edge, and a "
                "competent person's inspection each day (29 CFR 1926.651)")
        if deep > ENGINEER_DEPTH:
            log(f"pipe '{name}': over 20 ft deep, its protective system must be designed by a registered professional "
                "engineer (29 CFR 1926 Subpart P)")
        if deep >= OSHA_DEPTH:
            log(f"pipe '{name}': the trench is {deep / 0.3048:.1f} ft deep at most: 5 ft or deeper needs a protective "
                "system (sloping, shoring or a trench box) before anyone enters it (29 CFR 1926.652)")
    return out
