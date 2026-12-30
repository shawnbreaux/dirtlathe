"""`dirtlathe controls`: how the machines of each class are driven, by maker, and which of the field kit's settings fit.

The list (`fieldkit/controls.json`) is what the makers' manuals and brochures say, each with its source and page, read
in December 2026. It is a list of what was read, not of every machine sold, and **nothing in it has been driven by
dirtlathe**. What was not found is said to be not found.
"""
from __future__ import annotations

import json
import textwrap
from importlib import resources
from typing import NamedTuple


class Kind(NamedTuple):
    """One way in which machines are driven."""
    what: str                   # what the operator has
    settings: str               # the kit's file for it, or why there is none
    status: str                 # what has been tried


SIMULATED = "simulated only"
# Sent back the way it came, such a machine swings wide and the bridge stops it: no room for a turn is planned.
ONE_WAY = "simulated only, and one way only: a person has to turn it round"
KINDS = {
    "levers": Kind("two levers, one for each side", "loader.param, loader_um982.param or loader_pixhawk6c.param",
                   SIMULATED),
    "one": Kind("one control: pushed and pulled to drive, turned or moved aside to turn", "controls_one.param with "
                "drive_controls.lua", SIMULATED),
    "wheel": Kind("a steering wheel, and one travel lever that also stops it", "controls_wheel.param",
                  ONE_WAY),
    "pedals": Kind("a steering wheel, a pedal for speed, a selector for the direction, and a brake",
                   "controls_pedals.param with drive_controls.lua", ONE_WAY),
    "dozer": Kind("a dozer's joystick (forward, neutral, reverse, and aside to turn), a decelerator, and a brake",
                  "controls_dozer.param with drive_controls.lua", SIMULATED),
    "unknown": Kind("not established", "none until somebody has looked", "not tested"),
}


def machines(cls: str | None = None, brand: str | None = None) -> list[dict]:
    """The machines read about, of one class or one maker if given (any letter case)."""
    rows = json.loads((resources.files("dirtlathe.fieldkit") / "controls.json").read_text(encoding="utf-8"))
    return [r for r in rows if (cls is None or r["class"] == cls.strip().casefold())
            and (brand is None or brand.casefold() in r["brand"].casefold())]


def text(rows: list[dict]) -> str:
    """The machines, and then the kinds of control among them, for people to read."""
    out = []
    for r in rows:
        out.append(f"{r['class']}: {r['brand']} {r['model']}  [{r['kind']}]")
        for label, k in (("driven by", "how"), ("controls are", "reach"), ("needs a person aboard", "presence")):
            out.append(textwrap.fill(f"{label}: {r[k]}", 110, initial_indent="    ", subsequent_indent="      "))
        out.append(f"    read in: {r['source']}, {r['where']}")
        out.append(f"             {r['url']}")
    out.append("")
    for k in (k for k in KINDS if any(r["kind"] == k for r in rows)):
        kind = KINDS[k]
        out.append(textwrap.fill(f"[{k}] {kind.what}. Settings: {kind.settings}. {kind.status.capitalize()}.", 110,
                                 subsequent_indent="    "))
    out.append(textwrap.fill("NONE OF THESE MACHINES HAS BEEN DRIVEN BY DIRTLATHE: the settings are for controls of "
                             "that kind, not for the machine. Where a seat switch, a lap bar, a foot plate or another "
                             "interlock wants a person aboard, it does not run with nobody aboard, and the interlock "
                             "is not to be bypassed: ask the maker (docs/DRIVE_CONTROLS.md).", 110))
    return "\n".join(out)
