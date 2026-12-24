"""Fill the design needs but the program did not ask for, and which stockpile fill is taken from.

A site program says where earth is to be cut and where it is to be placed. A design surface can also stand above
the ground in a zone that no fill task covers: a low corner of a pad whose program only cuts and finishes. Nothing
would raise that ground. A finishing pass moves the surface a small step and carries no load.

`imply` finds such ground when a site is set up and adds the missing task: `fill_<zone>`, done by any machine
that can spread, loaded at the site's stockpiles, placed in lifts, and finished when the measured ground is up to
design. It sequences the task with the program's own: after the cuts and fills that place earth in the same
ground, before the finishing of it, and rolling of that ground is not finished until the added fill is. If the
program rolls none of that ground and the fleet has a roller, a `roll_<zone>` task is added with it.

Stockpiles are where fill is kept: one or more areas a truck tips into. A fill task takes from the stockpiles its
`source` names, in that order. A task with no `source` (an added task has none) takes from every stockpile of the
site, the nearest to its zone first. What a stockpile holds is counted by the controller: the program's `available`
to begin with, less each load ordered out of it, plus each delivery reported with `dirtlathe deliver`.

A stockpile of soil is counted in bank volume: the room the earth takes once it is back in the ground. That is the
measure a design's cut and fill are worked out in. A stockpile of aggregate or riprap is counted as placed volume,
the room it takes once laid and rolled (`is_stone`, `counted`).
"""
from __future__ import annotations

from collections.abc import Callable
from typing import Any

import numpy as np

from . import ast as A
from .checker import Model
from .grid import Grid, Mask
from .materials import find
from .parser import parse
from .units import Quantity

# Low ground gets a fill task of its own only where it lies deeper under design than one finishing pass raises it
# and adds up to at least this much: more than a dozer carries in a load. Less is left to the finishing passes.
MIN_FILL_M3 = 5.0
# A fill task is reported short of earth when its stockpiles hold this much less than its zone still needs.
SHORT_M3 = 1.0
FILLS = ("fill", "spread")    # the operations that place earth from a stockpile in a zone


def is_stone(model: Model, stockpile: str) -> bool:
    """Whether a stockpile holds aggregate or riprap, which is counted as placed volume, not bank volume."""
    m = find(model.stockpiles[stockpile].get("material") or "site soil")
    return m is not None and m.kind in ("aggregate", "riprap")


def counted(model: Model, stockpile: str, value_si: float, measure: str = "bank", swell: float = 1.25) -> float:
    """An amount at a stockpile, in cubic metres as the stockpile is counted: bank volume for soil (the room it
    takes back in the ground) and placed volume for aggregate and riprap (the room it takes once laid and rolled).

    `measure` says what `value_si` is: "bank" (cubic metres in the ground, or placed for stone), "loose" (cubic
    metres as it lies in a truck or a pile) or "mass" (kilograms, as weighed at the quarry). Loose soil is brought
    to bank with `swell`; loose stone to placed with its material's compaction. Mass needs a density: the
    stockpile's own `density` (bank density for soil, as delivered for stone), else, for stone, the catalogue's.
    Raises ValueError for soil by mass with no density.
    """
    sp = model.stockpiles[stockpile]
    m = find(sp.get("material") or "site soil")
    assert m is not None
    stone = m.kind in ("aggregate", "riprap")
    if measure == "loose":
        # Loose soil shrinks back by its swell (1.25 loose = 1 bank); loose stone settles by `keep` when rolled.
        return value_si * m.keep if stone else value_si / swell
    if measure != "mass":
        return value_si
    d = sp.get("density")
    if stone:
        # Tons to placed volume divides by the stone's density as placed (rolled, in the layer). The catalogue has
        # that and the density as delivered; a quarry's own delivered figure scales the placed one in proportion,
        # because the same stone compacts by the same ratio whoever weighed it.
        placed = (d.si * m.in_place / m.density) if d is not None and m.density else m.in_place
        return value_si / placed
    if d is None:
        raise ValueError(f"stockpile '{stockpile}' holds soil: weigh it in volume, or give the stockpile a density")
    return value_si / d.si


def holds(model: Model, stockpile: str, swell: float = 1.25) -> float:
    """What a stockpile holds at the start: its `available`, in cubic metres as it is counted (see `counted`), and
    nothing if it states none. A stone pile's volume is as it lies, loose. (A pile that stated only a `capacity`
    used to start full of it: a place made for spoil began as a pile of fill.)"""
    sp = model.stockpiles[stockpile]
    q = sp.get("available")
    if q is None:
        return 0.0
    if q.dim == "mass":
        return counted(model, stockpile, q.si, "mass", swell)
    return counted(model, stockpile, q.si, "loose" if is_stone(model, stockpile) else "bank", swell)


def room(model: Model, stockpile: str, swell: float = 1.25) -> float:
    """How much a stockpile may hold at most: its `capacity`, in cubic metres as the pile is counted, or no limit
    (infinity) if it states none. The capacity is the room the pile takes as it lies, loose."""
    q = model.stockpiles[stockpile].get("capacity")
    if q is None or q.dim == "mass":
        return float("inf")
    return counted(model, stockpile, q.si, "loose", swell)


def fits(model: Model, task: dict[str, Any], stockpile: str) -> bool:
    """Whether a task may load at a stockpile, by what the stockpile holds: a layer task only its own material; a
    fill into a zone with `fill_with` only that; any other fill only soil, and in a zone that carries a structure
    only soil fit to be under one. Topsoil, stone and riprap are never earth fill unless the zone asks for them.
    """
    m = find(model.stockpiles[stockpile].get("material") or "site soil")
    if m is None or m.unsuitable:            # muck, organic soil: dug out and wasted, never loaded as fill
        return False
    if task.get("op") == "place":            # a layer: exactly its own material, never a look-alike
        return m.key == task.get("material")
    z = model.zones.get(task.get("zone") or "", {})
    if z.get("fill_with"):
        return m.key == z["fill_with"]
    return m.kind == "soil" and (m.structural or not z.get("structural"))


def sources(task: dict[str, Any], stock_xy: dict[str, tuple[float, float]],
            centre: tuple[float, float], ok: Callable[[str], bool] = lambda s: True) -> list[str]:
    """The stockpiles a fill task loads at, in the order to try them: the ones its `source` names, as written,
    or every stockpile of the site that `ok` accepts (see `fits`), the nearest to `centre` (the middle of the
    task's zone) first.
    """
    named = [s for s in task.get("source") or [] if s in stock_xy]
    # A task that names its sources gets those and only those, even if none is left: the program chose them.
    if named or task.get("source"):
        return named
    return sorted((s for s in stock_xy if ok(s)),
                  key=lambda s: (float(np.hypot(stock_xy[s][0] - centre[0], stock_xy[s][1] - centre[1])), s))


def _condition(text: str) -> Any:
    """A condition, parsed as if it had been written after `until` in the program.

    Implied tasks get their conditions from text through the real parser, rather than by building tree nodes by
    hand: the parser is the one place that knows the syntax, so the two can never drift apart."""
    stmt = parse(f"dirtlathe 0.0.1\ntask t {{ until {text} }}").decls[0].get("until")
    assert stmt is not None
    return stmt.args[0]


def _free(model: Model, name: str) -> str:
    """`name`, or `name` with underscores added until nothing in the program is called that."""
    while any(name in d for d in (model.tasks, model.zones, model.stockpiles, model.machines, model.probes,
                                  model.rules, model.replans)):
        name += "_"
    return name


def _order(tasks: dict[str, dict[str, Any]]) -> list[str]:
    """The tasks, each after every task it waits to see done. Tasks that wait on each other keep their place.

    A depth-first topological sort: before placing a task, place everything it waits for. `seen` is marked on the
    way in, so a cycle (which the checker reports) ends the recursion instead of looping. Only "done" dependencies
    order tasks; "start" ones allow the two to run side by side.
    """
    out: list[str] = []
    seen: set[str] = set()

    def visit(n: str) -> None:
        """Place the tasks `n` waits for, then `n`."""
        if n in seen:
            return
        seen.add(n)
        for dep in tasks[n].get("after", []):
            if dep["when"] == "done" and dep["task"] in tasks:
                visit(dep["task"])
        out.append(n)

    for n in tasks:
        visit(n)
    return out


def _waits_for(tasks: dict[str, dict[str, Any]], a: str, b: str) -> bool:
    """Whether task `a` waits, directly or through other tasks, for task `b`.

    Callers ask this before adding "b waits for a": if `a` already waits for `b`, the new edge would close a loop
    and both tasks would wait for ever. An explicit stack, not recursion, so a long chain cannot hit Python's limit.
    """
    todo, seen = [a], set()
    while todo:
        n = todo.pop()
        if n == b:
            return True
        if n not in seen:
            seen.add(n)
            todo += [d["task"] for d in tasks[n].get("after", []) if d["task"] in tasks]
    return False


def imply(model: Model, design: Grid, ground: Grid, masks: dict[str, Mask | None], excl: Mask, cell_m2: float,
          step_m: float = 0.0914, log: Callable[[str], Any] = lambda s: None) -> list[str]:
    """Add a fill task for every fill or finish zone where the design stands above the ground and no task of the
    program places fill. Returns the names of the tasks added, and changes `model` in place.

    `design` and `ground` are heights in metres on the site grid, `masks` the cells of each zone drawn as a polygon,
    `excl` the cells no machine may enter, `cell_m2` the area of one cell and `step_m` the most a finishing pass
    raises the ground. `log` is told what was added, and what could not be: with no stockpile, or no machine that
    can spread, the ground stays low and the reason is given.

    Ground is "low" where it is under design by more than the zone's tolerance and more than a finishing pass
    raises it; a task is added for `MIN_FILL_M3` of that or more. Shallower ground is the finishing passes' work,
    and a finish task over the added fill that names no `source` is marked `top_up`, for the site to give it the
    stockpiles to draw on. A zone of a fill or spread task counts as covered, whole. Zones are taken as declared,
    fill zones before finish zones, and each added task covers its zone, so that a pad inside a larger finish zone
    is filled once.
    """
    tasks = model.tasks
    # Cells some fill task already places earth in. A zone inside another (a pad inside a finish zone) must get one
    # fill task, not two that each think the whole low ground is theirs.
    covered = np.zeros(design.shape, bool)
    for t in tasks.values():
        if t.get("op") in FILLS and masks.get(t.get("zone", "")) is not None:
            covered |= masks[t["zone"]]
    spreaders = any("spread" in (m.get("caps") or []) for m in model.machines.values())
    added: list[str] = []
    zones = sorted((n for n, z in model.zones.items() if z.get("role") in ("fill", "finish")),
                   key=lambda n: model.zones[n]["role"] != "fill")
    for zn in zones:
        mk = masks.get(zn)
        if mk is None or any(t.get("zone") == zn and t.get("op") in FILLS for t in tasks.values()):
            continue
        tol = model.zones[zn].get("tolerance") or Quantity(0.1, "ft")
        # "Low": in this zone, not already covered, not where machines may not go, and deeper under design than
        # both the tolerance and one finishing pass (shallower than that, a finishing pass raises it anyway).
        low = mk & ~covered & ~excl & (design - ground > max(tol.si, step_m))
        volume = float((design - ground)[low].sum() * cell_m2)
        if volume < MIN_FILL_M3:
            continue
        what = f"zone '{zn}' needs about {volume:.0f} m3 of fill that no task places"
        if not any(fits(model, {"op": "fill", "zone": zn}, s) for s in model.stockpiles):
            log(f"{what}: declare a stockpile of fill it may take ("
                + (f"{model.zones[zn]['fill_with']})" if model.zones[zn].get("fill_with") else "soil)"))
            continue
        if not spreaders:
            log(f"{what}: no machine of the fleet can spread")
            continue
        name = _free(model, f"fill_{zn}")
        # The program's tasks that work this ground: fills, finishing and rolling by their zone, and cuts by where
        # their spoil goes. The new fill goes after those that place earth here (`first`), and the finishing and
        # rolling of this ground go after it.
        near = [n for n, t in tasks.items() if any(
            (other := masks.get(z)) is not None and (other & mk).any()
            for z in ([t.get("zone")] if t.get("op") in (*FILLS, "finish", "compact") else t.get("spoil") or []))]
        first = [n for n in near if tasks[n]["op"] in ("cut", *FILLS)]
        tasks[name] = {"name": name, "op": "fill", "zone": zn, "by": {"cap": "spread"}, "implied": True,
                       "after": [{"task": n, "when": "done"} for n in first],
                       "until": _condition(f"residual({zn}).low > -{1.5 * tol.value:g} {tol.unit}")}
        for n in near:
            t = tasks[n]
            if t["op"] == "finish" and not _waits_for(tasks, name, n):
                t["after"] = [*t.get("after", []), {"task": name, "when": "done"}]
                t["top_up"] = not t.get("source")
            elif t["op"] == "compact":           # rolling is not done before the fill it rolls
                # Added as "done(fill) and <its own condition>" rather than as a dependency: rolling should start
                # with the first lift, not wait for the last one. Pos(0, 0) marks a node no source line wrote.
                pos = A.Pos(0, 0)
                t["until"] = A.BinOp("and", A.Call("done", [A.Ident(name, pos)], pos), t["until"], pos)
        covered |= mk
        added.append(name)
        log(f"{what}: added task '{name}' (spread from the stockpiles, nearest first"
            + (f", after {', '.join(first)}" if first else "") + ")")
        if any(tasks[n]["op"] == "compact" for n in near):
            continue
        # Fill is placed loose and has to be rolled. If the program rolls none of this ground, add that too.
        if not any("compact" in (m.get("caps") or []) for m in model.machines.values()):
            log(f"no task rolls zone '{zn}' and no machine of the fleet can compact: the added fill will lie "
                "loose and may not hold grade")
            continue
        want = model.zones[zn].get("compaction") or Quantity(95, "%")
        roll = _free(model, f"roll_{zn}")
        tasks[roll] = {"name": roll, "op": "compact", "zone": zn, "by": {"cap": "compact"}, "passes": 4,
                       "implied": True, "after": [{"task": name, "when": "start"}],
                       "until": _condition(f"done({name}) and compaction({zn}) >= {want.value:g} {want.unit}")}
        for n in near:
            if tasks[n]["op"] == "finish" and not _waits_for(tasks, roll, n):
                tasks[n]["after"].append({"task": roll, "when": "done"})
        added.append(roll)
        log(f"no task rolls zone '{zn}': added task '{roll}' (4 passes over each lift)")
    if added:
        model.order = _order(tasks)
    return added
