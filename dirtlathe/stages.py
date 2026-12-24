"""The order earth and stone go in: topsoil off first, the earthwork to subgrade, then each layer, bottom to top.

A design surface is the finished ground: on a pad, the top of its stone base; at an outfall, the top of its
riprap. Earthwork does not dig or fill to that surface but to the subgrade under the layers. So a zone with
`layer` statements has, cell by cell, a sequence of targets, and the work at each moment aims at the current one:

1. **Strip.** On a site that declares `topsoil <depth>` and has a stockpile of topsoil, every zone first loses its
   top `depth` of ground to that pile: a `strip_<zone>` task cuts to the ground as it was, less the depth, over
   the cells of the zone no earlier strip task covers, and nowhere else (it is done when `reached(task)`: 95 %
   of those cells are no more than 1.5 x the zone's tolerance above that). All other work in the zone waits for it.
2. **Earthwork** aims at the subgrade: the design less the thickness of every layer of the zone (the design itself
   where a zone has no layers). The program's own cut, fill, compact and finish tasks run in this stage.
3. **Layers.** When every task touching the zone is done, a `layer_<zone>_<n>` task places each layer from the
   stockpiles holding its material, in the order the program states them: riprap set by a machine that can
   `place` (an excavator),
   anything else spread by one that can `spread`. Each layer waits for the one under it, and each aims at the
   top of its own layer. Fabric is laid by hand and gets no task; it is noted on the layer above it. Paving and
   slabs on top are laid by others: the work finishes under them (`finished`).

`residual(zone)` and every other condition of the program are measured against the current target, so a program's
`until residual(pad).high < 0.15 ft` on a cut finishes at the subgrade, which is where the cut is meant to stop.

`imply` adds the tasks and returns a `Stages`, which gives the target grid at any moment from which tasks are done.
"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from . import pipes
from .checker import Model
from .fill import _condition, _free, _order, _waits_for
from .grid import Grid, Mask
from .materials import find
from .units import Quantity


@dataclass
class Stages:
    """Targets by stage. `subgrade` is the earthwork target over the whole grid; `strip` the target of each strip
    task (its cells and their height); `layers` the layer tasks of each zone, bottom to top, with the cells and
    the height of the top of each layer. Heights are in site units."""
    final: Grid
    subgrade: Grid
    strip: dict[str, tuple[Mask, Grid]] = field(default_factory=dict)
    layers: dict[str, list[tuple[str, Mask, Grid]]] = field(default_factory=dict)
    pipes: dict[str, list[tuple[str, Mask, Grid]]] = field(default_factory=dict)

    @property
    def cells(self) -> dict[str, tuple[Mask, Grid]]:
        """The cells and target of every task that works its own cells, not a zone's: strip and pipe tasks."""
        out = dict(self.strip)
        for tasks in self.pipes.values():
            out.update({n: (mk, h) for n, mk, h in tasks})
        return out

    def target(self, done: dict[str, Any], eligible: Callable[[str], bool]) -> Grid:
        """The surface the work aims at now: `done` maps each task to when it finished (None while it has not);
        `eligible(task)` says whether a task may start. A layer is aimed at from the moment its task may start, so
        the stone already counted against the earthwork stays put while it waits.
        """
        # Built in three overlays, each overriding the one before in its own cells. The order is the point: a cell
        # being stripped must aim at the strip depth even if a layer will go there later.
        out = self.subgrade.copy()
        # Layers, bottom up: each layer that is done or may start raises the target to its top. The first one that
        # may not start yet stops the climb, since every layer above it waits for it.
        for tasks in self.layers.values():
            for name, mk, top in tasks:
                if done.get(name) is None and not eligible(name):
                    break
                out[mk] = top[mk]
        for tasks in self.pipes.values():           # a pipe's trench, from the moment it may be dug to backfilled
            if done.get(tasks[0][0]) is None and not eligible(tasks[0][0]):
                continue
            # A pipe's five steps run in order, so its target is that of the first step not done yet (the trench
            # bottom, then the top of the bedding, ...). Once backfilled, the trench is ordinary ground again.
            step = next(((mk, h) for n, mk, h in tasks if done.get(n) is None), None)
            if step is not None:
                out[step[0]] = step[1][step[0]]
        for name, (mk, height) in self.strip.items():   # last, so it wins: nothing else happens before stripping
            if done.get(name) is None:
                out[mk] = height[mk]
        return out


def _touches(t: dict[str, Any], mk: Mask, masks: dict[str, Mask | None]) -> bool:
    """Whether task `t` works ground in `mk`: its zone, or a zone it puts spoil into, overlaps it. A task on a zone
    given by `area where ...` may work anywhere, so it counts as touching."""
    # A task's spoil goes somewhere too: a cut that tips into zone C works C's ground as much as A's.
    zones = [t.get("zone")] + [d for d in t.get("spoil") or []]
    for z in zones:
        if z is None or z not in masks:
            continue
        other = masks[z]
        if other is None or (other & mk).any():
            return True
    return False


def subgrade(model: Model, design: Grid, masks: dict[str, Mask | None], unit: str) -> Grid:
    """The earthwork target: `design` less the thickness of every layer, in the cells of each zone with layers."""
    out = design.copy()
    for zn, z in model.zones.items():
        mk = masks.get(zn)
        if mk is not None and z.get("layers"):
            # Fabric has no thickness, and a treated subgrade is the ground itself (mixed in place, not added on
            # top): neither lowers the earthwork target.
            out[mk] = design[mk] - sum(ly["thickness"].to(unit) for ly in z["layers"] if ly["thickness"] is not None
                                       and getattr(find(ly["material"]), "kind", "") != "treatment")
    return out


def finished(model: Model, design: Grid, masks: dict[str, Mask | None], unit: str) -> Grid:
    """What this site's work finishes at: `design`, less the paving and slabs that others lay on top of it."""
    out = design.copy()
    for zn, z in model.zones.items():
        mk = masks.get(zn)
        if mk is None:
            continue
        # Work by others is always the top layers: walk down from the top and stop at the first layer that is ours.
        others = 0.0
        for ly in reversed(z.get("layers") or []):
            m = find(ly["material"])
            if m is None or m.kind != "others":
                break
            others += ly["thickness"].to(unit)
        if others:
            out[mk] = design[mk] - others
    return out


def imply(model: Model, design: Grid, ground: Grid, masks: dict[str, Mask | None], unit: str,
          log: Callable[[str], Any] = lambda s: None, xs: Grid | None = None, ys: Grid | None = None,
          u: float = 1.0) -> Stages:
    """Add the tasks the program's `topsoil`, `layer` and `pipe` statements call for, sequence them with
    the program's tasks, and return the targets. `design` and `ground` are heights in site units on the site grid,
    `masks` the cells of each zone drawn as a polygon (None for `area where` zones), `unit` the site's length unit.
    `xs` and `ys` are the coordinates of the grid's cells and `u` the metres in a site unit; pipes need them.
    Changes `model` in place; `log` is told what was added and what could not be.
    """
    tasks, zones = model.tasks, model.zones
    # A site built from this model before left its strip, pipe and layer tasks in it (marked `staged` below). Taken
    # for the program's own, they got a second set added beside them (`strip_pad_` next to `strip_pad`), and the
    # first set, with no cells to work, ended the run in a KeyError at its first cycle. So they are taken out
    # here, with every wait for them, and added afresh: the targets returned must be worked out again anyway.
    # (The fill tasks of fill.py need no such care: the second site finds the fill asked for and adds nothing.)
    earlier = {n for n, t in tasks.items() if t.get("staged")}
    for n in earlier:
        del tasks[n]
    for t in tasks.values():
        if earlier and "after" in t:
            t["after"] = [d for d in t["after"] if d.get("task") not in earlier]
    before_stages = set(tasks)
    st = Stages(final=finished(model, design, masks, unit), subgrade=subgrade(model, design, masks, unit))
    layered: list[str] = []
    for zn, z in zones.items():
        if z.get("layers") and masks.get(zn) is None:
            log(f"zone '{zn}': layers need a zone drawn as a polygon; its layers are not placed")
        elif z.get("layers"):
            for other in layered:
                if (masks[zn] & masks[other]).any():        # type: ignore[operator]
                    log(f"zones '{other}' and '{zn}' both have layers and overlap: where they do, '{zn}' wins")
            layered.append(zn)
    # -- 1. strip ------------------------------------------------------------------------------------------------
    # `stripped` marks cells some strip task already covers. Zones can overlap; a cell must be stripped once, by the
    # first zone that claims it, or two tasks would each take 4 in off the same spot and remove 8.
    stripped = np.zeros(design.shape, bool)
    depth = model.site.get("topsoil")
    pile = [n for n, sp in model.stockpiles.items() if (m := find(sp.get("material") or "")) and m.kind == "topsoil"]
    program = list(tasks)                     # the program's own tasks, before any implied ones are added
    if depth is not None and depth.si > 0 and pile:
        for zn, z in zones.items():
            mk = masks.get(zn)
            if mk is None or z.get("role") == "exclusion" or not (mk & ~stripped).any():
                continue
            name = _free(model, f"strip_{zn}")
            tol = z.get("tolerance") or Quantity(0.1, "ft")
            tasks[name] = {"name": name, "op": "cut", "zone": zn, "by": {"cap": "cut"}, "implied": True,
                           "max_cut": depth, "spoil": list(pile), "after": [],
                           "note": f"Strip {depth} of topsoil from zone {zn} to {', '.join(pile)}, kept apart.",
                           "until": _condition(f"reached({name})")}
            cells = mk & ~stripped
            # The strip's target is the ground *as it was* less the depth, fixed now: if it followed the ground as it
            # is measured, every pass would lower the target with it and the task would never end.
            st.strip[name] = (cells, np.where(cells, ground - depth.to(unit), np.nan))
            # Every program task working these cells waits for the strip, unless the strip already waits for it
            # (which would make a cycle and stall the job).
            for n in program:
                if _touches(tasks[n], cells, masks) and not _waits_for(tasks, name, n):
                    tasks[n]["after"] = [*tasks[n].get("after", []), {"task": name, "when": "done"}]
            stripped |= mk
            log(f"zone '{zn}': added task '{name}' (strip {depth} of topsoil to {', '.join(pile)} first)")
    elif depth is not None and depth.si > 0:
        log("the site strips topsoil but has no topsoil stockpile: the topsoil is not stripped")
    # -- pipes (their own five-step sequence, see pipes.py) --------------------------------------------------------
    if model.pipes and xs is not None and ys is not None:
        st.pipes = pipes.imply(model, st.subgrade, xs, ys, u, unit, lambda t, mk: _touches(t, mk, masks),
                               _condition, lambda n: _free(model, n), log)
    # -- 3. layers -----------------------------------------------------------------------------------------------
    for zn, z in zones.items():
        mk = masks.get(zn)
        if mk is None or not z.get("layers"):
            continue
        # The first layer waits for everything else that works this zone's ground: the earthwork, any strip, and
        # the backfill of a pipe that runs under it (stone over an open trench would be wasted).
        before = [n for n in tasks if not n.startswith(f"layer_{zn}_") and _touches(tasks[n], mk, masks)]
        before += [ts[-1][0] for ts in st.pipes.values() if (ts[-1][1] & mk).any()]   # over a pipe: after its backfill
        top = st.subgrade.copy()             # the surface each layer builds up to, rising one layer at a time
        prev: str | None = None              # the layer below, which the next one waits for
        fabric: list[str] = []               # what lies under the next layer without a task of its own
        tol = z.get("tolerance") or Quantity(0.1, "ft")
        st.layers[zn] = []
        for i, ly in enumerate(z["layers"], 1):
            m = find(ly["material"])
            assert m is not None                       # the checker refuses a layer of a material it does not know
            # Fabric (no thickness) is rolled out by hand, and a lime or cement treatment is mixed into the ground
            # by a reclaimer: neither is work for this fleet, so each becomes a note on the next real layer.
            if ly["thickness"] is None or m.kind == "treatment":
                fabric.append(m.label if m.kind == "fabric" else f"{ly['thickness']} of {m.label}")
                if m.kind == "treatment":
                    log(f"zone '{zn}': {ly['thickness']} of {m.label} is mixed into the subgrade in place by "
                        "a reclaimer, not by this fleet; it is noted on the layer above")
                continue
            if m.kind == "others":
                # Paving or a slab: laid by others, and always on top (the checker refuses it lower down), so
                # nothing above it is ours either. `finished` lowers the target by its thickness.
                log(f"zone '{zn}': {ly['thickness']} of {m.label} is work by others; the stone finishes under it")
                break
            top = top + np.where(mk, ly["thickness"].to(unit), 0.0)
            name = _free(model, f"layer_{zn}_{i}")
            # Any stockpile holding this exact material may supply it (`is`: the catalogue has one object per
            # material, so "#57" and "No. 57 stone" are the same one).
            src = [n for n, sp in model.stockpiles.items() if find(sp.get("material") or "site soil") is m]
            deps = [prev] if prev else before
            tasks[name] = {"name": name, "op": "place", "zone": zn, "implied": True, "material": m.key,
                           "by": {"cap": "place" if m.kind == "riprap" else "spread"}, "source": src,
                           "thickness": ly["thickness"], "on": list(fabric),
                           "note": f"Lay {ly['thickness']} of {m.label} over zone {zn}"
                                   + (f" on {', '.join(fabric)} (laid by hand first)" if fabric else "")
                                   + (f", from {', '.join(src)}." if src else ": no stockpile holds it yet."),
                           "after": [{"task": n, "when": "done"} for n in deps],
                           # Done when the low spots are no more than 1.5 x the tolerance under this layer's top: a
                           # placing task can leave the surface a little high (the next pass or layer trims it) but
                           # must not leave it short.
                           "until": _condition(f"residual({zn}).low > -{1.5 * tol.value:g} {tol.unit}")}
            st.layers[zn].append((name, mk.copy(), top.copy()))
            log(f"zone '{zn}': added task '{name}' ({ly['thickness']} of {m.label}"
                + (f" on {', '.join(fabric)}" if fabric else "")
                + (f", from {', '.join(src)})" if src else ": no stockpile holds it yet)"))
            fabric, prev = [], name
    for n, t in tasks.items():
        if n not in before_stages:
            t["staged"] = True                # added here: the next site built from this model replaces it
    model.order = _order(tasks)               # implied tasks change the dependency order: recompute it
    return st
