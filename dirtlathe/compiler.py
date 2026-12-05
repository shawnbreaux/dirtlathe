"""Compile a checked dirtlathe model into an execution manifest (JSON) and a plain-English explanation.

Where this sits: `parser` turns text into an AST, `checker` turns the AST into a `Model` (plain dicts of checked,
unit-carrying values), and this module turns the `Model` into two outputs for people and other programs. Nothing
here decides anything about the job; it only presents what the checker has already accepted.
"""
from __future__ import annotations

from . import ast as A
from . import wire
from .checker import Model
from .units import Quantity


def q(v):
    """Serialize a Quantity as {value, unit, si}.

    Both forms are kept on purpose: `value`/`unit` are what the program said (so a person reading the manifest
    sees "6 in", not 0.1524), and `si` is what a machine computes with. Rounding `si` to 9 places hides float noise
    such as 0.15240000000000001 without losing anything a site could measure."""
    if isinstance(v, Quantity):
        out = {"value": v.value, "unit": v.unit, "si": round(v.si, 9), "dim": v.dim}
        if v.tol:
            out["tolerance"] = True
        return out
    return v


def ser(obj):
    """Make a checked model JSON-ready: quantities become {value, unit, si}, conditions become their source text, and
    private keys (those starting with `_`) are dropped.
    """
    if isinstance(obj, Quantity):
        return q(obj)
    if isinstance(obj, dict):
        return {k: ser(v) for k, v in obj.items() if not k.startswith("_")}
    if isinstance(obj, (list, tuple)):
        return [ser(v) for v in obj]
    if isinstance(obj, (A.BinOp, A.Call, A.Attr, A.Not, A.Num, A.Qty, A.Ident)):
        # A condition (`until`, `when`) is written as dirtlathe source text: a person can read it, and another
        # program can parse it with dirtlathe's own parser. Serialising the tree node by node would only invent a
        # second syntax for the same thing. (`render` puts back the parentheses the grouping needs.)
        return {"expr": A.render(obj)}
    return obj


def manifest(model: Model) -> dict:
    """The execution manifest: everything a controller needs to run the job, as one JSON-ready dict.

    It holds the checked site, probes, machines, zones, stockpiles, tasks (with `task_order`, the order their
    dependencies allow), rules and replans, plus the MQTT topics each party publishes and listens on.
    """
    site = model.site["name"]
    # The topics are listed so a machine integrator can wire up a vehicle without reading `wire.py`.
    return {
        "dirtlathe": model.version,
        "wire": wire.WIRE_VERSION,
        "site": ser(model.site),
        "probes": ser(model.probes),
        "machines": ser(model.machines),
        "zones": ser(model.zones),
        "stockpiles": ser(model.stockpiles),
        "tasks": ser(model.tasks),
        "task_order": model.order,
        "rules": ser(model.rules),
        "replans": ser(model.replans),
        "topics": {
            "terrain": wire.topic(site, None, "terrain"),
            "safety": wire.topic(site, None, "safety"),
            "machines": {m: {k: wire.topic(site, m, k) for k in ("order", "instantAction", "state", "connection")}
                         for m in model.machines},
        },
    }


def by_text(by: dict | None) -> str:
    """Who may do a task, in words: a named machine, any machine of a class, or any machine with a capability."""
    if not by:
        return "any suitable machine"
    if by.get("machine"):
        return by["machine"]
    if by.get("class"):
        return f"any {by['class']}"
    return f"any machine that can {by['cap']}"


def explain(model: Model) -> str:
    """The program in plain English, for the people on site who will not read dirtlathe.

    One line per probe, zone and task (in dependency order, with what each waits for and when it is finished), then
    the safety rules and replan triggers.
    """
    from .materials import find
    s = model.site
    surf = f" (surface {s['design']['surface']})" if s["design"].get("surface") else ""
    lines = [f"Site '{s['name']}' in {s.get('crs')} ({s.get('units')}), finished surface from "
             f"{s['design']['file']}{surf}."]
    # Materials are shown by their catalogue label ("No. 57"), not as the program spelled them ("#57"), so the
    # reader sees which material dirtlathe understood.

    def label(name: str) -> str:
        """The catalogue's name for a material, or the program's own words if the catalogue does not know it."""
        m = find(name)
        return m.label if m else name

    if s.get("soil") or s.get("topsoil"):
        lines.append("Ground: " + ", ".join(x for x in (
            f"{label(s['soil'])} soil" if s.get("soil") else "",
            f"{s['topsoil']} of topsoil stripped first and kept apart" if s.get("topsoil") else "") if x) + ".")
    for p in model.probes.values():
        lines.append(f"Probe '{p['name']}': {p.get('kind', '?').replace('_', ' ')} {p.get('sensor', '')} "
                     f"every {p['rate']}, ±{p['accuracy'].value:g} {p['accuracy'].unit}; "
                     f"stale after {p['stale_after']}.")
    lines.append("Machines: " + ", ".join(f"{n} ({m['class']})" for n, m in model.machines.items()) + ".")
    for z in model.zones.values():
        extra = []
        if z.get("lift"):
            extra.append(f"lifts of {z['lift']}")
        if z.get("compaction"):
            extra.append(f"compacted to {z['compaction']}")
        if z.get("layers"):                     # bottom to top, as they are built
            extra.append("built up in layers of " + ", then ".join(f"{ly['thickness']} {label(ly['material'])}"
                                                                    if ly.get("thickness") else label(ly["material"])
                                                                    for ly in z["layers"]))
        lines.append(f"Zone '{z['name']}' is a {z['role']} area, tolerance {z['tolerance']}"
                     + (f", {', '.join(extra)}" if extra else "") + ".")
    for sp in model.stockpiles.values():
        held = f", {sp['available']} on hand" if sp.get("available") else ""
        lines.append(f"Stockpile '{sp['name']}': {label(sp['material']) if sp.get('material') else 'site soil'}"
                     f"{held}.")
    for pp in model.pipes.values():
        inv = " to ".join(str(v) for v in pp["invert"]) if pp.get("invert") else "?"
        lines.append(f"Pipe '{pp['name']}': {pp['diameter']} {label(pp['material'])}, invert {inv}; trenched, "
                     f"bedded, laid, embedded and backfilled in that order.")
    lines.append("")
    lines.append("Work, in dependency order:")
    for i, n in enumerate(model.order, 1):
        t = model.tasks[n]
        parts = [f"{i}. {n}: {t['op']}"]
        if t.get("zone"):
            parts.append(f"zone {t['zone']}")
        parts.append(f"with {by_text(t.get('by'))}")
        if t.get("max_cut"):
            parts.append(f"at most {t['max_cut']} per pass")
        if t.get("spoil"):
            parts.append(f"spoil to {' then '.join(t['spoil'])}")
        if t.get("source"):
            parts.append(f"material from {', '.join(t['source'])}")
        if t.get("passes"):
            parts.append(f"{t['passes']} roller passes per lift")
        # "lift" waits only for the other task to have begun its first lift, which reads as "started" to a person.
        deps = [f"{d['task']} is {'started' if d['when'] in ('start', 'lift') else 'done'}" for d in t.get("after", [])]
        if deps:
            parts.append("once " + " and ".join(deps))
        lines.append(", ".join(parts) + f"; finished when {A.render(t['until'])}.")
    if model.rules:
        lines.append("")
        lines.append("Safety and site rules:")
        for r in model.rules.values():
            act = r["do"]
            tgt = act.get("target") or {}
            # What the rule acts on, in words: everything, one task, a class of machine, or named machines.
            tt = "everything" if tgt.get("all") else (f"task {tgt['task']}" if tgt.get("task")
                                                      else f"class {tgt.get('class')}" if tgt.get("class")
                                                      else ", ".join(tgt.get("names", [])))
            lines.append(f"- {r['name']}: when {A.render(r['when'])}, {act['verb']} {tt}".rstrip() + ".")
    for rp in model.replans.values():
        lines.append(f"Replan '{rp['name']}' when {A.render(rp['when'])}.")
    return "\n".join(lines)
