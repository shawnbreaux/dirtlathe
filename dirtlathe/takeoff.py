"""Quantities of a program before any of it is run: how much is cut, filled, brought in and hauled off.

`dirtlathe takeoff job.dirt` answers what an estimator asks first. It lays the program out on the grid exactly as the
simulator and the controller do (topsoil stripped first, earthwork to the subgrade under the layers, trenches along
their pipes) and measures the difference between the surfaces, without planning a single pass.

Three measures of the same earth, kept apart because mixing them up is the classic mistake:

* **bank**: as it lies in the ground before it is dug. Cut is bank volume;
* **loose**: as it lies in a truck: bank times the soil's swell. Trucks are filled by it;
* **compacted**: as it lies in a finished fill: bank times the soil's shrink. Fill is compacted volume.

The factors are the program's `swell` and `shrink`, or its soil's from the catalogue. They are assumptions until the
job has measured its own, and no allowance is added for waste, spillage, over-digging or weather.
"""
from __future__ import annotations

import math
from typing import Any

import numpy as np

from . import line, pipes
from .checker import DEFAULT_MAX_SLOPE, Model
from .grid import Grid, Mask
from .materials import find
from .sim import Sim, beliefs_of
from .units import Quantity

YD3, FT2, TON = 0.9144 ** 3, 0.3048 ** 2, 907.18474
FOOTPRINT_M = 3.0          # slope is taken over about a machine's length: a ledge one cell wide tips nothing over


def slopes(z: Grid, cell: float, unit_m: float) -> Grid:
    """The steepness (rise over run) of a surface at each cell, over about a machine's length to the right and up. The
    last rows and columns, which have no ground that far on, take the value next to them."""
    k = max(1, min(round(FOOTPRINT_M / (cell * unit_m)), min(z.shape) - 1))
    if min(z.shape) < 2:
        return np.zeros_like(z)
    run = k * cell
    s = np.hypot((z[:-k, k:] - z[:-k, :-k]) / run, (z[k:, :-k] - z[:-k, :-k]) / run)
    return np.pad(s, ((0, k), (0, k)), mode="edge")


def slope_limit(machine: dict[str, Any]) -> float:
    """The steepest ground a machine is to stand on, as rise over run: its `max_slope`, or the default."""
    q = machine.get("max_slope")
    return float(q.si) if q is not None else DEFAULT_MAX_SLOPE


def steep(model: Model, ground: Grid, design: Grid, work: Mask, cell: float, unit_m: float) -> dict[str, Any] | None:
    """Where the machines would work on ground steeper than one of them may stand on: the steepest slope, the share of
    the work area over the limit, and the lowest limit in the fleet with the machine it belongs to. None if nowhere."""
    if not model.machines or not work.any():
        return None
    name, limit = min(((n, slope_limit(m)) for n, m in model.machines.items()), key=lambda x: x[1])
    s = np.maximum(slopes(ground, cell, unit_m), slopes(design, cell, unit_m))[work]
    over = s > limit + 1e-9
    if not over.any():
        return None
    return {"steepest_pct": round(100 * float(s.max()), 1), "limit_pct": round(100 * limit, 1), "machine": name,
            "share_pct": round(100 * float(over.mean()), 1)}


def work_area(sim: Sim) -> Mask:
    """Every cell some zone is to work: all zones but exclusions."""
    out = np.zeros(sim.z.shape, bool)
    for zn, z in sim.m.zones.items():
        if z.get("role") != "exclusion":
            out |= sim.mask(zn)
    return out


def takeoff(model: Model, base_dir: str = ".", truck_m3: float | None = None) -> dict[str, Any]:
    """The quantities of a checked program. Volumes are in cubic yards or cubic metres and weights in short tons or
    tonnes, as the site's units go. With `truck_m3`, the loose volume a truck carries, loads are counted too."""
    said: list[str] = []
    sim = Sim(model, base_dir, log=said.append)
    metric = sim.unit == "m"
    vol, unit_v = (1.0, "m3") if metric else (YD3, "yd3")
    per_ton, unit_t = (1000.0, "tonne") if metric else (TON, "ton")
    cell_m2, u = sim.area * sim.u ** 2, sim.u
    bel = beliefs_of(model)
    swell, shrink = bel.swell, bel.swell * bel.keep

    def v(m3: float) -> float:
        """Cubic metres in the report's unit, to a tenth."""
        return round(m3 / vol, 1) + 0.0                         # + 0.0: no "-0.0"

    work = work_area(sim)
    after_strip = sim.z_start.copy()
    strip = 0.0
    for mk, h in sim.stages.strip.values():
        cells = mk & ~sim.excl
        strip += float((after_strip - h)[cells].sum()) * cell_m2 * u
        after_strip[cells] = h[cells]
    sub = sim.stages.subgrade
    d = (after_strip - sub) * u * cell_m2                       # per cell, m3: above the subgrade is cut
    zones: dict[str, Any] = {}
    for zn, z in model.zones.items():
        if z.get("role") == "exclusion":
            continue
        mk = sim.mask(zn)
        zones[zn] = {"role": z["role"], "area": round(float(mk.sum()) * cell_m2 / (1.0 if metric else FT2)),
                     "cut": v(float(np.clip(d[mk], 0, None).sum())), "fill": v(float(-np.clip(d[mk], None, 0).sum()))}
    # The site's own totals count each cell once: zones may overlap (a pad over its cut and fill areas), so the zones'
    # figures do not add up to these.
    cut = float(np.clip(d[work], 0, None).sum())
    fill = float(-np.clip(d[work], None, 0).sum())

    stone: dict[str, float] = {}                                # material key -> m3 in place
    for layers in sim.stages.layers.values():
        for tn, mk, _ in layers:
            t = model.tasks[tn]
            cells = float((mk & ~sim.excl).sum())
            stone[t["material"]] = stone.get(t["material"], 0.0) + cells * cell_m2 * t["thickness"].si
    trenches: dict[str, Any] = {}
    dug = refill = 0.0                                          # bank m3 out of trenches; compacted m3 of soil back in
    for pn in model.pipes:
        p = pipes.resolve(model, pn)
        mk, inv = pipes.cells(p, sim.xs, sim.ys, u)
        if not mk.any():
            said.append(f"pipe '{pn}' lies outside the site's grid: it is not counted")
            continue
        length = line.length(p.along) * u
        depth = (sub - (inv - p.bed / u))[mk] * u               # from the subgrade to the trench's bottom
        round_pipe = math.pi * p.od ** 2 / 4
        out = float(np.clip(depth, 0, None).mean()) * p.width * length
        bedding = p.bed * p.width * length
        embed = (p.embed * p.width - round_pipe * pipes.below(p.od, p.embed)) * length
        back = max(0.0, out - bedding - embed - round_pipe * length)
        for m, amount in ((p.bedding, bedding), (p.embedment, embed), (p.backfill, back)):
            if m.kind == "soil":
                refill += amount
            else:
                stone[m.key] = stone.get(m.key, 0.0) + amount
        dug += out
        trenches[pn] = {"length": round(length / u, 1), "deepest": round(float(depth.max()) / u, 1),
                        "width": round(p.width / u, 2), "dig": v(out), "backfill": v(back)}

    need = (fill + refill) / shrink                             # bank earth that makes the compacted fill
    have = cut + dug
    short = need - have
    piles = sum(sim.stock[n] * u ** 3 for n in model.stockpiles
                if getattr(find(model.stockpiles[n].get("material") or "site soil"), "kind", "") == "soil")
    out_: dict[str, Any] = {
        "site": model.site["name"], "volume_unit": unit_v, "area_unit": "m2" if metric else "ft2",
        "length_unit": sim.unit, "weight_unit": unit_t,
        "soil": {"swell": round(swell, 3), "shrink": round(shrink, 3)},
        "topsoil_strip_bank": v(strip), "cut_bank": v(cut), "fill_compacted": v(fill),
        "trench_dig_bank": v(dug), "trench_backfill_compacted": v(refill),
        "fill_needs_bank": v(need), "on_hand_bank": v(piles),
        "import_bank": v(max(0.0, short - piles)), "export_bank": v(max(0.0, -short)),
        "import_loose": v(max(0.0, short - piles) * swell), "export_loose": v(max(0.0, -short) * swell),
        "zones": zones, "pipes": trenches, "materials": {}}
    for key, amount in stone.items():
        what = find(key)
        weigh = what.in_place if what is not None else 0.0
        out_["materials"][what.label if what is not None else key] = {
            "in_place": v(amount), **({"weight": round(amount * weigh / per_ton, 1)} if weigh else {})}
    if truck_m3:
        out_["truck_loads"] = {"import": math.ceil(max(0.0, short - piles) * swell / truck_m3 - 1e-9),
                               "export": math.ceil(max(0.0, -short) * swell / truck_m3 - 1e-9)}
    notes = [ln.split("] ", 1)[-1] for ln in said if "protective system" in ln or "BY HAND" in ln
             or "engineer" in ln or "way out" in ln or "above the ground it is buried in" in ln or "not counted" in ln]
    if (st := steep(model, sim.z_start, sub, work, sim.cell, u)) is not None:
        notes.append(steep_text(st))
    if model.site.get("topsoil") is not None and not sim.stages.strip:
        notes.append("the site's topsoil is not stripped (it has no topsoil stockpile): the cut and fill above "
                     "count it as earth")
    if not any(k in model.site for k in ("soil", "swell", "shrink")):
        notes.append(f"the program states no soil: swell {swell:g} and shrink {shrink:g} are defaults. Give the site a "
                     "`soil`, or its own `swell` and `shrink`, before ordering by these figures")
    out_["notes"] = notes
    return out_


def steep_text(st: dict[str, Any]) -> str:
    """What `steep` found, in a sentence."""
    return (f"STEEP GROUND: {st['share_pct']:g} % of the work area is steeper than {st['machine']} may stand on "
            f"({st['limit_pct']:g} %), up to {st['steepest_pct']:g} %: a machine stops when it leans that far. Set "
            "`max_slope` from the machine's own manual, or work that ground another way")


def text(r: dict[str, Any]) -> str:
    """The quantities as a page for people."""
    vu, w = r["volume_unit"], r["weight_unit"]
    rows = [("Topsoil stripped", r["topsoil_strip_bank"], "bank"), ("Cut", r["cut_bank"], "bank"),
            ("Fill", r["fill_compacted"], "compacted"), ("Trench dug", r["trench_dig_bank"], "bank"),
            ("Trench backfill, soil", r["trench_backfill_compacted"], "compacted"),
            ("Earth the fill takes", r["fill_needs_bank"], "bank"), ("Soil on hand", r["on_hand_bank"], "bank"),
            ("To bring in", r["import_bank"], f"bank ({r['import_loose']:,.1f} loose)"),
            ("Left over", r["export_bank"], f"bank ({r['export_loose']:,.1f} loose)")]
    out = [f"Quantities of '{r['site']}' (swell {r['soil']['swell']:g}, shrink {r['soil']['shrink']:g})", ""]
    out += [f"  {name:<24}{amount:>12,.1f} {vu}  {kind}" for name, amount, kind in rows
            if amount or name in ("Cut", "Fill", "To bring in", "Left over")]
    if (t := r.get("truck_loads")):
        out.append(f"  {'Truck loads':<24}{t['import']:>12,} in, {t['export']:,} out")
    out += ["", f"  {'Zone':<16}{'Role':<8}{'Area ' + r['area_unit']:>12}{'Cut ' + vu:>14}{'Fill ' + vu:>14}"]
    out += [f"  {n:<16}{z['role']:<8}{z['area']:>12,}{z['cut']:>14,.1f}{z['fill']:>14,.1f}"
            for n, z in r["zones"].items()]
    if len(r["zones"]) > 1:
        out.append("  (zones may overlap: the totals above count each piece of ground once)")
    if r["materials"]:
        out.append("")
        out += [f"  {n:<32}{m['in_place']:>10,.1f} {vu} in place"
                + (f"{m['weight']:>12,.1f} {w}" if "weight" in m else "") for n, m in r["materials"].items()]
    lu = r["length_unit"]
    if r["pipes"]:
        out.append("")
        out += [f"  Pipe {n}: {p['length']:,.1f} {lu} long, trench {p['width']:g} {lu} wide, {p['deepest']:g} {lu} "
                f"deep at most, {p['dig']:,.1f} {vu} dug" for n, p in r["pipes"].items()]
    out += ["", "  No allowance for waste, over-digging or weather is included."]
    out += [f"  NOTE: {n}" for n in r["notes"]]
    return "\n".join(out)


def truck_size(text_: str) -> float:
    """A truck's loose load, `14 yd3` or `10 m3`, in cubic metres."""
    value, _, unit = text_.strip().partition(" ")
    try:
        q = Quantity(float(value), unit.strip() or "yd3")
        if q.dim != "volume" or not q.si > 0:
            raise ValueError
    except ValueError:
        raise ValueError(f"--truck is a volume, e.g. '14 yd3', not {text_!r}") from None
    return float(q.si)
