"""Whether something found in the ground stops the work: a rock, a geode, a boulder, debris or a material.

Most of what a machine meets it can move: rocks, small geodes, roots, a soft spot. Stopping the site for each would
lose days for nothing. The work stops only when what was found is beyond what the machines on the site, as they are
now, can safely deal with:

1. **A machine could not handle it.** A report that says so (`movable: false`: the machine tried and stalled,
   slipped or overloaded, or the person who saw it judged so) stops the work, whatever its size.
2. **It is the size of a person or larger** (`HUMAN_M`, 1.7 m or 5 ft 7 in at its largest dimension). Nothing that
   big is pushed around by an autonomous machine, whatever the machine could do.
3. **No machine at work can move it.** Only machines that are connected and working count: a broken-down dozer
   moves nothing. What each can move comes from its own specification (below). If the find is larger, or heavier,
   than every one of them can take, the work stops.

Otherwise the work goes on and the find is logged and kept with the schedule. A report with neither a size, a mass
nor `movable: false` cannot be judged beyond the machines, so the work goes on; a person who decides otherwise
stops it with `dirtlathe delay`.

**What a machine can move** is worked out from what the program declares of it, never from a fixed figure for its
class. `max_object` (largest dimension) and `max_object_mass`, when declared (a manufacturer's or the site
engineer's figure), are used as they are. Otherwise:

| Machine | Largest object | Heaviest object |
| --- | --- | --- |
| dozer | `blade_height`: a rock taller than the blade rides over it | half the `weight` (below) |
| excavator | the size of a person: a bucket rolls what it cannot lift | `lift` (rated lift), else a fifth of `weight` |
| loader, ctl | half the `bucket_width`: the rock must sit in the bucket | `lift` (rated operating capacity) |
| grader | half the `blade_height` (the moldboard) | a tenth of `weight` |
| roller, truck, scraper | nothing: they do not move objects | nothing |

A dozer pushing a rock slides it over the ground: the force needed is the rock's weight times its friction on soil
(taken as 0.6), and a track delivers at most its machine's weight times its traction (taken as 0.6, loose or wet
ground). Half of that is kept back for the soil in front of the blade and for grades, so a dozer moves a rock of at
most half its own weight. A grader's moldboard is not built to push rock: a tenth. Where a specification a rule
needs is missing, that machine is not counted for that measure, and the checker names what to declare.

**A rock's mass** when not reported is estimated from its size as a solid sphere of granite (2,700 kg/m3) as wide as
its largest dimension: the most it could weigh. Material and debris have no such estimate.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

HUMAN_M = 1.7                       # the height of an adult: anything this big stops the work
FT = 0.3048
ROCK_DENSITY = 2700.0               # kg/m3, granite: the heaviest common rock
TRACTION = 0.6                      # usable traction of a track on loose or wet ground (share of machine weight)
ROCK_FRICTION = 0.6                 # rock sliding on soil
MARGIN = 0.5                        # share of the push kept for the rock (the rest: the soil ahead, grades)
KINDS = ("rock", "geode", "boulder", "material", "debris", "other")
STONES = ("rock", "geode", "boulder")


@dataclass
class Verdict:
    """What to do about a find: `stop` the work or not, why (in words), and which machines could move it."""
    stop: bool
    why: str
    movers: list[str]


@dataclass
class Limit:
    """What one machine can move: largest dimension (m) and mass (kg), each None where its specification does not
    say, and how they were found."""
    size: float | None
    mass: float | None
    basis: str


def _si(m: dict[str, Any], key: str) -> float | None:
    """A declared quantity in SI units, or None."""
    q = m.get(key)
    return None if q is None else float(q.si)


def limit(m: dict[str, Any]) -> Limit:
    """What a declared machine can move, from its own specification (see the module's table). Held to `HUMAN_M`."""
    cls, weight = m.get("class", ""), _si(m, "weight")
    size: float | None
    mass: float | None
    if cls == "dozer":
        size = _si(m, "blade_height")
        mass = None if weight is None else MARGIN * TRACTION * weight / ROCK_FRICTION
        basis = "its blade height, and half its weight"
    elif cls == "excavator":
        size = HUMAN_M
        lift = _si(m, "lift")
        mass = lift if lift is not None else None if weight is None else weight / 5
        basis = "its rated lift" if lift is not None else "a fifth of its weight"
    elif cls in ("loader", "ctl"):
        bw = _si(m, "bucket_width")
        size = None if bw is None else bw / 2
        mass = _si(m, "lift")
        basis = "half its bucket width, and its rated operating capacity"
    elif cls == "grader":
        bh = _si(m, "blade_height")
        size = None if bh is None else bh / 2
        mass = None if weight is None else weight / 10
        basis = "half its moldboard, and a tenth of its weight"
    else:
        size, mass, basis = 0.0, 0.0, "it does not move objects"
    if m.get("max_object") is not None:
        size, basis = _si(m, "max_object"), "declared max_object"
    if m.get("max_object_mass") is not None:
        mass, basis = _si(m, "max_object_mass"), basis + ", declared max_object_mass"
    # Whatever a machine could push, nothing person-sized counts as movable (rule 2 of the module's description).
    return Limit(None if size is None else min(size, HUMAN_M), mass, basis)


def missing(m: dict[str, Any]) -> list[str]:
    """What a machine that moves objects should declare for its limits to be known (empty when nothing is missing)."""
    if m.get("class") not in ("dozer", "excavator", "loader", "ctl", "grader"):
        return []
    lim, out = limit(m), []
    if lim.size is None:
        out.append("bucket_width" if m["class"] in ("loader", "ctl") else "blade_height")
    if lim.mass is None:
        out.append({"excavator": "lift or weight", "loader": "lift", "ctl": "lift"}.get(m["class"], "weight"))
    return out


def estimated_mass(kind: str, size_m: float | None) -> float | None:
    """The most a stone of this largest dimension could weigh: a granite sphere that wide. None for material."""
    if kind not in STONES or size_m is None:
        return None
    return ROCK_DENSITY * math.pi * size_m ** 3 / 6


def judge(machines: dict[str, dict[str, Any]], kind: str, size_m: float | None = None, mass_kg: float | None = None,
          movable: bool | None = None, by: str | None = None, working: set[str] | None = None) -> Verdict:
    """The verdict on one find. `machines` are the program's (as the checker gives them); `working` names those
    connected and working now (None: all of them); `by` is the machine that reported it, if one did."""
    what = f"{kind}" + (f" {size_m / FT:.1f} ft" if size_m is not None else "") + \
        (f", {mass_kg:,.0f} kg" if mass_kg is not None else "")
    # The checks run from the surest reason to stop to the least sure. Any one is enough, and none further down
    # can overrule it: a person-sized boulder stops the work even if some machine's figures say it could move it.
    if movable is False:
        return Verdict(True, f"{what}: {by or 'the report'} says it cannot be handled", [])
    if size_m is not None and size_m >= HUMAN_M:
        return Verdict(True, f"{what}: the size of a person or larger (stops at {HUMAN_M / FT:.1f} ft)", [])
    at_work = [n for n in machines if working is None or n in working]
    if size_m is None and mass_kg is None:
        return Verdict(False, f"{what}: no size or mass given, and not reported as impossible to move; work goes on",
                       at_work)
    mass = mass_kg if mass_kg is not None else estimated_mass(kind, size_m)
    able = []
    for n in at_work:
        lim = limit(machines[n])
        # A limit the program does not give is not guessed: that machine does not count as able. Erring this way
        # can stop work that could have gone on; the other way could send a machine at a rock it cannot handle.
        if size_m is not None and (lim.size is None or size_m > lim.size):
            continue
        if mass is not None and (lim.mass is None or mass > lim.mass):
            continue
        able.append(n)
    if able:
        return Verdict(False, f"{what}: {', '.join(able)} can move it; work goes on", able)
    est = f" (up to {mass:,.0f} kg as solid rock)" if mass_kg is None and mass is not None else ""
    if not at_work:
        return Verdict(True, f"{what}{est}: no machine is working to move it", [])
    each = []
    for n in at_work:
        lim = limit(machines[n])
        sz = "size unknown" if lim.size is None else f"{lim.size / FT:.1f} ft"
        ms = "mass unknown" if lim.mass is None else f"{lim.mass:,.0f} kg"
        each.append(f"{n} {sz}, {ms}")
    return Verdict(True, f"{what}{est}: larger than any machine at work moves ({'; '.join(each)})", [])
