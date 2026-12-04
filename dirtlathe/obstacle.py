"""Whether something found in the ground stops the work: a rock, a geode, a boulder, debris or a material.

Most of what a machine meets it can move: rocks, small geodes, roots, a soft spot. Stopping the site for each would
lose days for nothing. The work stops only when what was found is beyond what the site's machines can safely deal
with:

1. **The machine could not handle it.** A report that says so (`movable: false`: the machine tried and stalled,
   slipped or overloaded, or the person who saw it judged so) stops the work, whatever its size.
2. **It is the size of a person or larger** (`HUMAN_M`, 1.7 m or 5 ft 7 in at its largest dimension). Nothing that
   big is pushed around by an autonomous machine, whatever the machine could do.
3. **No machine on the site can move it.** Each machine moves objects up to its `max_object` (largest dimension) and
   `max_object_mass`, as declared, or its class's limit below. If the object is larger, or heavier, than every
   machine that can push, dig or load can take, the work stops.

Otherwise the work goes on and the report is logged and kept with the schedule. A report that gives neither a size,
a mass nor `movable: false` cannot be judged larger than the machines, so the work goes on; a person who decides
otherwise stops it with `dirtlathe delay`.

The class limits are deliberately small: what a machine of that class at its small end moves without strain. A site
with bigger machines declares their real limits (`machine dz1 { class dozer; max_object 4 ft; max_object_mass 3
tonne }`). A declared limit above `HUMAN_M` is held to `HUMAN_M`.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

HUMAN_M = 1.7                       # the height of an adult: anything this big stops the work
FT = 0.3048

# What a machine of each class moves, at its small end, unless declared: (largest dimension m, mass kg).
CLASS_LIMIT: dict[str, tuple[float, float]] = {
    "dozer": (3 * FT, 1500.0),      # about the height of a small dozer's blade
    "excavator": (3 * FT, 1500.0),  # a rock the bucket can roll or lift
    "loader": (2.5 * FT, 1000.0),
    "ctl": (1.5 * FT, 300.0),       # a compact track loader
    "scraper": (1 * FT, 100.0),     # a scraper's cutting edge takes small stones only
    "grader": (1 * FT, 100.0),
    "roller": (0.0, 0.0),           # a roller moves nothing: it rolls over it, or must not
    "truck": (0.0, 0.0),
}
MOVERS = {"push", "dig", "load", "cut"}             # capabilities that can move an object out of the way
KINDS = ("rock", "geode", "boulder", "material", "debris", "other")


@dataclass
class Verdict:
    """What to do about a find: `stop` the work or not, why (in words), and which machines could move it."""
    stop: bool
    why: str
    movers: list[str]


def limits(machine: dict[str, Any]) -> tuple[float, float]:
    """The largest object (m) and the heaviest (kg) a declared machine moves: its own limits, else its class's,
    held to `HUMAN_M`."""
    size, mass = CLASS_LIMIT.get(machine.get("class", ""), (0.0, 0.0))
    if machine.get("max_object") is not None:
        size = machine["max_object"].si
    if machine.get("max_object_mass") is not None:
        mass = machine["max_object_mass"].si
    return min(size, HUMAN_M), mass


def judge(machines: dict[str, dict[str, Any]], kind: str, size_m: float | None = None, mass_kg: float | None = None,
          movable: bool | None = None, by: str | None = None) -> Verdict:
    """The verdict on one find, given the site's machines (as the checker gives them). `by` is the machine that
    reported it, if one did."""
    what = f"{kind}" + (f" {size_m / FT:.1f} ft" if size_m is not None else "") + \
        (f", {mass_kg:,.0f} kg" if mass_kg is not None else "")
    movers = [n for n, m in machines.items() if MOVERS & set(m.get("caps") or [])]
    if movable is False:
        return Verdict(True, f"{what}: {by or 'the report'} says it cannot be handled", [])
    if size_m is not None and size_m >= HUMAN_M:
        return Verdict(True, f"{what}: the size of a person or larger (stops at {HUMAN_M / FT:.1f} ft)", [])
    if size_m is None and mass_kg is None:
        return Verdict(False, f"{what}: no size or mass given, and not reported as impossible to move; work goes on",
                       movers)
    able = [n for n in movers
            if (size_m is None or size_m <= limits(machines[n])[0])
            and (mass_kg is None or mass_kg <= limits(machines[n])[1])]
    if not able:
        best = max((limits(machines[n]) for n in movers), default=(0.0, 0.0))
        return Verdict(True, f"{what}: larger than any machine here moves (the most: {best[0] / FT:.1f} ft, "
                             f"{best[1]:,.0f} kg)", [])
    return Verdict(False, f"{what}: {', '.join(able)} can move it; work goes on", able)
