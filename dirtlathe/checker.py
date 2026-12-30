"""Semantic checks for dirtlathe programs.

`check(program)` returns a `Model` (resolved declarations, quantities kept
with their units) plus a list of diagnostics. A program is valid when no
diagnostic has level "error".
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

from . import ast as A
from .materials import KINDS, find, suggest
from .units import Quantity, UnitError

# Language versions this checker accepts in the `dirtlathe <version>` header.
SUPPORTED_VERSIONS = {"0.0.1", "0.0.2"}

# The fixed vocabularies of the language. A value outside its set is an error that lists the valid words.
ENUMS = {
    "probe.kind": {"tethered_uav", "uav", "machine", "rover", "static"},
    "probe.sensor": {"lidar", "photogrammetry", "radar", "track"},
    "machine.class": {"dozer", "excavator", "loader", "grader", "roller", "truck", "scraper", "ctl", "mixer"},
    "caps": {"cut", "push", "spread", "dig", "load", "trench", "haul", "compact", "finish", "place", "pour"},
    "zone.role": {"cut", "fill", "finish", "exclusion"},
    "task.op": {"cut", "fill", "spread", "compact", "trench", "haul", "finish", "load", "place"},
    "site.units": {"ft", "usft", "m"},
    "design.format": {"landxml", "ifc", "geotiff", "dxf", "points", "asc"},
    "action": {"stop", "hold", "pause", "resume", "slow", "alert"},
    "subject": {"person", "machine", "vehicle"},
    "weather": {"rain", "wind"},
}

# What each class of machine can do unless the program says otherwise with `caps [...]`.
DEFAULT_CAPS = {
    "dozer": ["cut", "push", "spread", "finish"],
    "excavator": ["dig", "load", "trench", "cut", "place"],
    "loader": ["load", "push", "haul"],
    "grader": ["finish", "spread"],
    "roller": ["compact"],
    "truck": ["haul"],
    "scraper": ["cut", "haul", "spread"],
    "ctl": ["cut", "push", "spread", "finish", "load"],
    "mixer": ["pour", "haul"],                  # a ready-mix truck: flowable fill
}

# which capability a task op needs
OP_CAP = {"cut": "cut", "fill": "spread", "spread": "spread", "compact": "compact",
          "trench": "trench", "haul": "haul", "finish": "finish", "load": "load", "place": "place"}

# The operations a task may name for which the planner makes no passes (the simulator and the controller share the
# planner: `sim.UNPLANNED` is the same two).
UNPLANNED = ("haul", "load")

# function name -> (argument kinds, result type)
FUNCTIONS = {
    "residual": (["zone"], "stat"),
    "in_tolerance": (["zone"], "bool"),
    "volume_remaining": (["zone"], "volume"),
    "compaction": (["zone"], "ratio"),
    "age": (["probe"], "time"),
    "proximity": (["subject", "subject"], "length"),
    "weather": (["weather"], "any_rate"),
    "progress": (["task"], "ratio"),
    "done": (["task"], "bool"),
    "deviation": ([], "length"),
    "elapsed": ([], "time"),
}
# A typical unit per dimension, for messages that show how to fix a bare number; and the statistics `residual(zone)`
# offers.
EXAMPLE_UNIT = {"length": "ft", "time": "min", "volume": "yd3", "speed": "mph", "ratio": "%", "mass": "ton",
                "density": "ton/yd3"}
STAT_ATTRS = {"p95", "high", "low", "max", "min", "mean"}
# The values that make sense, in SI units, by field and dimension: more than the first (a buffer may be 0) and no
# more than the second. They are wide, so that no real job meets them; a wrong sign or a badly wrong unit does.
SANE: dict[tuple[str, str], tuple[float, float]] = {
    ("max_speed", "speed"): (0, 20), ("speed", "speed"): (0, 20), ("max_cut", "length"): (0, 2),
    ("lidar_stop", "length"): (0, 100), ("lidar_slow", "length"): (0, 200),
    ("slow speed", "speed"): (0, 20),
    # What a machine is and can handle. The largest there are weigh some 600 t empty and carry 400 t.
    ("weight", "mass"): (0, 2e6), ("lift", "mass"): (0, 2e6), ("max_object_mass", "mass"): (0, 2e6),
    ("max_object", "length"): (0, 20), ("blade_height", "length"): (0, 10), ("bucket_width", "length"): (0, 20),
    ("bucket", "volume"): (0, 200),
    ("lift", "length"): (0, 3), ("buffer", "length"): (0, 1000), ("grid cell size", "length"): (0, 100),
    ("tolerance", "length"): (0, 2), ("blade", "length"): (0, 30), ("drum", "length"): (0, 30),
    ("width", "length"): (0, 50),
    # The fields below had no limits: a survey every -5 min, 950 % compaction and -5 yd3 on hand all passed the check.
    ("probe rate", "time"): (0, 86400), ("stale_after", "time"): (0, 7 * 86400), ("probe accuracy", "length"): (0, 2),
    ("compaction", "ratio"): (0.5, 1.1),        # of the reference density: 80 to 100 % is what is asked for
    ("max_slope", "ratio"): (0, 1),
    ("available", "volume"): (0, 1e8), ("available", "mass"): (0, 1e11), ("capacity", "volume"): (0, 1e8),
    ("density", "density"): (100, 5000),        # kg/m3: loose bark to solid rock
    ("topsoil depth", "length"): (0, 2), ("layer thickness", "length"): (0, 10),
    ("diameter", "length"): (0, 10), ("outside", "length"): (0, 12)}
# The steepest ground a machine is to stand on when its declaration does not say (`max_slope`), as rise over run: 1 in
# 4, 14 degrees. It is a cautious figure of dirtlathe's own, not a rating: the machine's manual has that.
DEFAULT_MAX_SLOPE = 0.25
# Fields that may be exactly 0: no buffer, nothing on hand yet, no topsoil to strip, a machine that is to move nothing.
ZERO_OK = {"buffer", "available", "topsoil depth", "max_object", "max_object_mass"}


# Functions whose value is never below 0, and those that have a most (compaction: as the field of that name).
NEVER_BELOW_0 = {"volume_remaining", "compaction", "age", "weather", "progress", "elapsed"}
AT_MOST = {"compaction": 1.1, "progress": 1.0}


def constant(node: Any) -> float | None:
    """The value (SI) of an expression made of numbers and quantities alone, or None for any other."""
    if isinstance(node, A.Num):
        return float(node.value)
    if isinstance(node, A.Qty):
        return float(node.q.si)
    if isinstance(node, A.BinOp) and node.op in ("+", "-", "*", "/"):
        a, b = constant(node.left), constant(node.right)
        if a is None or b is None or (node.op == "/" and b == 0):
            return None
        return a + b if node.op == "+" else a - b if node.op == "-" else a * b if node.op == "*" else a / b
    return None


# The outline check compares every side with every other one; a longer outline came from a survey file, not from a hand.
MAX_CROSS_POINTS = 1000


def twice_area(pts: list[tuple[float, float]]) -> float:
    """Twice the signed area of a polygon (the shoelace formula)."""
    return sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1], strict=True))


def crossing(pts: list[tuple[float, float]]) -> tuple[int, int] | None:
    """The first two sides of a polygon that properly cross (each has its ends on both sides of the other), by the
    index of their first points, or None. Sides that only touch, as at a shared corner, do not count."""
    def side(p: tuple[float, float], q: tuple[float, float], r: tuple[float, float]) -> float:
        """Which side of the line p-q the point r lies on: the sign says, 0 is on it."""
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    n = len(pts)
    for i in range(n):
        a, b = pts[i], pts[(i + 1) % n]
        for j in range(i + 2, n):
            c, d = pts[j], pts[(j + 1) % n]
            if side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0:
                return i, j
    return None


@dataclass
class Diagnostic:
    """One finding about a program: an error (the program is not valid) or a warning (valid, but worth a look), with
    its position in the source.
    """
    level: str  # error | warning
    msg: str
    line: int
    col: int

    def format(self, src: str) -> str:
        """The usual one-line form, `file:line:col: level: message`."""
        return f"{src}:{self.line}:{self.col}: {self.level}: {self.msg}"


@dataclass
class Model:
    """A checked program, ready to plan from.

    Each field maps a declared name to a plain dict of its settings, with quantities kept as written (value and
    unit). `site` is the single site block. `order` lists the tasks so that each comes after the tasks it waits
    for.
    """
    version: str
    digest: str = ""        # of the program's text, when it was read from a file: tells two copies apart (`cli.load`)
    site: dict = field(default_factory=dict)
    probes: dict = field(default_factory=dict)
    machines: dict = field(default_factory=dict)
    zones: dict = field(default_factory=dict)
    stockpiles: dict = field(default_factory=dict)
    pipes: dict = field(default_factory=dict)
    tasks: dict = field(default_factory=dict)
    rules: dict = field(default_factory=dict)
    replans: dict = field(default_factory=dict)
    order: list = field(default_factory=list)  # tasks in dependency order


class Checker:
    """Walks a parsed Program, resolves every name, checks every value's type and unit, and builds the Model.

    It never stops at the first problem: each one is recorded as a Diagnostic and checking goes on, so an author
    sees everything that is wrong in one pass.
    """
    def __init__(self, prog: A.Program):
        """`names` maps every declared name to its declaration, whatever its kind: names are unique across the whole
        program.
        """
        self.prog = prog
        self.diags: list[Diagnostic] = []
        self.model = Model(version=prog.version)
        self.names: dict[str, A.Decl] = {}

    # -- reporting -------------------------------------------------------
    def error(self, msg: str, pos: A.Pos) -> None:
        """Record a problem that makes the program invalid."""
        self.diags.append(Diagnostic("error", msg, pos.line, pos.col))

    def warn(self, msg: str, pos: A.Pos) -> None:
        """Record something legal but probably unintended."""
        self.diags.append(Diagnostic("warning", msg, pos.line, pos.col))

    # -- value helpers ---------------------------------------------------
    def one(self, s: A.Stmt, n: int = 1) -> bool:
        """Check that a statement has exactly `n` values; report it and return False if not."""
        if len(s.args) != n:
            self.error(f"'{s.key}' takes {n} value{'s' if n > 1 else ''}, got {len(s.args)}", s.pos)
            return False
        return True

    def qty(self, node, dim: str | tuple, what: str, allow_tol: bool = False):
        """Check that `node` is a quantity of dimension `dim` (or one of several), and return it.

        `what` names the field for the message. A bare number gets a message showing an example unit. `±` is
        refused unless `allow_tol` (it only means something on a tolerance). Returns None after reporting an error.
        """
        dims = (dim,) if isinstance(dim, str) else dim
        if isinstance(node, A.Num):
            example = EXAMPLE_UNIT.get(dims[0], "")
            self.error(f"{what} needs a unit ({' or '.join(dims)}), e.g. '{node.value:g} {example}'", node.pos)
            return None
        if not isinstance(node, A.Qty):
            self.error(f"{what} must be a quantity with a unit", node.pos)
            return None
        try:
            d = node.q.dim
        except UnitError as e:
            self.error(str(e), node.pos)
            return None
        if d not in dims:
            self.error(f"{what} must be a {' or '.join(dims)}, but '{node.q}' is a {d}", node.pos)
            return None
        if node.q.tol and not allow_tol:
            self.error("'±' is only allowed on tolerances", node.pos)
        # A number no machine could mean: a sign, a decimal point or a unit gone wrong.
        lo, hi = SANE.get((what, d), (-math.inf, math.inf))
        if not math.isfinite(node.q.si) or not (lo <= node.q.si <= hi) or (node.q.si == 0 and lo == 0
                                                                           and what not in ZERO_OK):
            most = {"length": f"{Quantity(hi, 'm')}", "ratio": f"{hi:.0%}"}.get(d)
            self.error(f"{what} cannot be {node.q}" + (f": the most that makes sense is {most}"
                       if most and node.q.si > hi else "") + " (is the unit right?)", node.pos)
            return None
        return node.q

    def enum(self, node, key: str, what: str):
        """Check that `node` is one of the fixed words listed under `key` in ENUMS (a machine class, a zone role,
        ...), and return the word.
        """
        if not isinstance(node, A.Ident):
            self.error(f"{what} must be one of: {', '.join(sorted(ENUMS[key]))}", node.pos)
            return None
        if node.name not in ENUMS[key]:
            self.error(f"unknown {what} '{node.name}'; expected one of: {', '.join(sorted(ENUMS[key]))}",
                       node.pos)
            return None
        return node.name

    def material(self, node, what: str, kinds: tuple[str, ...] = KINDS):
        """Check that `node` names a material of the catalogue (`materials.find`), quoted or not, of one of `kinds`,
        and return its catalogue key. An unknown name is an error that lists the nearest names.
        """
        if not isinstance(node, A.Str | A.Ident):
            self.error(f'{what} must name a material, e.g. "No. 57" or topsoil', node.pos)
            return None
        name = node.value if isinstance(node, A.Str) else node.name
        m = find(name)
        if m is None:
            self.error(f"{what}: unknown material {name!r}; near names: {', '.join(suggest(name))} (all are listed "
                       "in docs/MATERIALS.md)", node.pos)
            return None
        if m.kind not in kinds:
            self.error(f"{what}: {name!r} is {m.kind}, expected {' or '.join(kinds)}", node.pos)
            return None
        return m.key

    def string(self, node, what: str):
        """Check that `node` is a quoted string, and return its text."""
        if not isinstance(node, A.Str):
            self.error(f"{what} must be a quoted string", node.pos)
            return None
        return node.value

    def ref(self, node, kinds: tuple, what: str):
        """Check that `node` names a declaration of one of the given kinds (e.g. a zone or a stockpile), and return
        the name.
        """
        if not isinstance(node, A.Ident):
            self.error(f"{what} must name a {' or '.join(kinds)}", node.pos)
            return None
        d = self.names.get(node.name)
        if d is None:
            self.error(f"{what}: no {' or '.join(kinds)} named '{node.name}'", node.pos)
            return None
        if d.kind not in kinds:
            self.error(f"{what}: '{node.name}' is a {d.kind}, expected a {' or '.join(kinds)}", node.pos)
            return None
        return node.name

    def area(self, s: A.Stmt):
        """Read an area: where on the site something is.

        Four forms: `polygon [(x, y), ...]`, `rect (x1, y1) (x2, y2)` (stored as a four-point polygon), `file
        "zone.geojson"` (read when the site grid is built) and `where <condition>` (the cells where a condition on
        the ground holds, re-evaluated as the ground changes).
        """
        a = s.args
        if not a or not isinstance(a[0], A.Ident):
            self.error("area must be 'polygon [...]', 'rect (x, y) (x, y)', 'file \"...\"' "
                       "or 'where <condition>'", s.pos)
            return None
        form = a[0].name
        if form == "polygon":
            if len(a) != 2 or not isinstance(a[1], A.ListLit) or not all(isinstance(p, A.Point) for p in a[1].items):
                self.error("polygon needs a list of points: polygon [(x, y), (x, y), (x, y)]", s.pos)
                return None
            pts = [(p.x, p.y) for p in a[1].items]
            if len(pts) < 3:
                self.error("a polygon needs at least 3 points", s.pos)
                return None
            self.shape(pts, s)
            return {"polygon": pts}
        if form == "rect":
            if len(a) != 3 or not all(isinstance(p, A.Point) for p in a[1:]):
                self.error("rect needs two corner points: rect (x1, y1) (x2, y2)", s.pos)
                return None
            (x1, y1), (x2, y2) = (a[1].x, a[1].y), (a[2].x, a[2].y)
            x1, x2 = sorted((x1, x2))
            y1, y2 = sorted((y1, y2))
            if x1 == x2 or y1 == y2:
                self.error("a rect needs two opposite corners: these two enclose no area", s.pos)
                return None
            return {"polygon": [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]}
        if form == "file":
            if len(a) != 2 or not isinstance(a[1], A.Str):
                self.error('file needs a path: file "boundary.geojson"', s.pos)
                return None
            return {"file": a[1].value}
        if form == "where":
            t = self.expr_type(a[1], frozenset({"cell"}))
            if t and t != "bool":
                self.error("'area where' needs a true/false condition", s.pos)
            return {"where": a[1]}
        self.error(f"unknown area form '{form}'", a[0].pos)
        return None

    def shape(self, pts: list[tuple[float, float]], s: A.Stmt) -> None:
        """Report a polygon that encloses nothing or whose outline crosses itself. Which side of a crossed outline is
        inside depends on who asks: an exclusion drawn that way would leave open part of what it was to close.
        """
        if abs(twice_area(pts)) < 1e-9:
            self.error("this polygon encloses no area", s.pos)
        elif len(pts) <= MAX_CROSS_POINTS and (hit := crossing(pts)) is not None:
            i, j = hit
            self.error(f"this polygon's outline crosses itself: the side after point {i + 1} meets the side after "
                       f"point {j + 1}. Give the corners in order round the edge", s.pos)

    # -- expressions -----------------------------------------------------
    def expr_type(self, node: Any, scope: frozenset[str] = frozenset()) -> str | None:
        """Return the type of an expression: a dimension name, 'bool',
        'stat', 'number', or None after reporting an error."""
        if isinstance(node, A.Num):
            return "number"
        if isinstance(node, A.Qty):
            try:
                return node.q.dim
            except UnitError as e:
                self.error(str(e), node.pos)
                return None
        if isinstance(node, A.Ident):
            # Inside `area where ...` the condition is evaluated cell by cell, and these three names are that cell's
            # heights.
            if "cell" in scope and node.name in ("residual", "design", "actual"):
                return "length"
            self.error(f"'{node.name}' is not a value here; did you mean a function like residual({node.name})?",
                       node.pos)
            return None
        if isinstance(node, A.Str):
            self.error("strings cannot be used in conditions", node.pos)
            return None
        if isinstance(node, (A.Call, A.Attr)) and "cell" in scope:
            # `area where` is worked out for each cell from that cell's own heights (`grid.cell_eval`). A function
            # speaks of a whole zone, a task or the site: there is no value of it for one cell. It passed the check,
            # and the run then ended with "unsupported 'area where' expression".
            self.error("'area where' is worked out for each cell from `residual`, `design` and `actual`: a function "
                       "such as in_tolerance(...) or residual(...) cannot be used in it", node.pos)
            return None
        if isinstance(node, A.Call):
            spec = FUNCTIONS.get(node.fn)
            if spec is None:
                self.error(f"unknown function '{node.fn}'; known: {', '.join(sorted(FUNCTIONS))}", node.pos)
                return None
            kinds, result = spec
            if len(node.args) != len(kinds):
                self.error(f"{node.fn}() takes {len(kinds)} argument(s), got {len(node.args)}", node.pos)
                return None
            for arg, kind in zip(node.args, kinds, strict=True):
                if kind == "zone":
                    self.ref(arg, ("zone", "stockpile"), f"{node.fn}()")
                elif kind == "probe":
                    self.ref(arg, ("probe",), f"{node.fn}()")
                elif kind == "task":
                    self.ref(arg, ("task",), f"{node.fn}()")
                elif kind == "subject":
                    # A zone, a task or a stockpile passed here, and was then measured as if it were a machine.
                    if not (isinstance(arg, A.Ident) and (arg.name in ENUMS["subject"]
                                                          or arg.name in self.names)):
                        self.error(f"{node.fn}() arguments must be person, machine, vehicle or a declared name",
                                   arg.pos)
                    elif arg.name in self.names and self.names[arg.name].kind != "machine":
                        self.error(f"{node.fn}() measures between people and machines: '{arg.name}' is a "
                                   f"{self.names[arg.name].kind} (to keep machines out of a place, use an exclusion "
                                   "zone)", arg.pos)
                elif kind == "weather" and self.enum(arg, "weather", "weather input") == "wind":
                    self.warn("nothing measures wind yet: weather(wind) reads 0, so a rule on high wind never acts",
                              node.pos)
            if node.fn == "proximity":
                a, b = (x.name if isinstance(x, A.Ident) else "" for x in node.args)
                if "vehicle" in (a, b):
                    self.warn("no sensor tells a vehicle from a person yet: `vehicle` counts whatever the people "
                              "sensors report. A machine of the program is `machine`, or its name", node.pos)
                if a == b == "person":
                    self.error("proximity(person, person) is not measured: give a machine as the other", node.pos)
                elif a == b and a in self.names:
                    self.error(f"proximity({a}, {b}) is a machine's distance to itself, always 0", node.pos)
            return result
        if isinstance(node, A.Attr):
            t = self.expr_type(node.obj, scope)
            if t != "stat":
                if t is not None:
                    self.error(f"'.{node.name}' only applies to residual(...)", node.pos)
                return None
            if node.name not in STAT_ATTRS:
                self.error(f"unknown statistic '.{node.name}'; use one of {', '.join(sorted(STAT_ATTRS))}", node.pos)
                return None
            return "length"
        if isinstance(node, A.Not):
            t = self.expr_type(node.expr, scope)
            if t and t != "bool":
                self.error("'not' needs a true/false condition", node.pos)
            return "bool"
        if isinstance(node, A.BinOp):
            lt = self.expr_type(node.left, scope)
            rt = self.expr_type(node.right, scope)
            if lt is None or rt is None:
                return None
            # A bare `residual(zone)` in a comparison stands for its 95th percentile, a length.
            lt = "length" if lt == "stat" else lt
            rt = "length" if rt == "stat" else rt
            if node.op in ("and", "or"):
                if lt != "bool" or rt != "bool":
                    self.error(f"'{node.op}' joins true/false conditions", node.pos)
                return "bool"
            if node.op in ("<", "<=", ">", ">=", "==", "!="):
                # Weather readings are a rate (rain, in/h) or a speed (wind, mph) depending on the input, so either is
                # accepted.
                if "any_rate" in (lt, rt):
                    other = rt if lt == "any_rate" else lt
                    call = node.left if lt == "any_rate" else node.right
                    if other not in ("rate", "speed"):
                        self.error("weather() compares against a rate (in/h) or a speed (mph)", node.pos)
                    elif isinstance(call, A.Call) and call.args and isinstance(call.args[0], A.Ident) \
                            and (call.args[0].name, other) in (("rain", "speed"), ("wind", "rate")):
                        # Both are metres per second inside, so `rain > 30 mph` was compared, and never true.
                        self.error(f"weather({call.args[0].name}) is a "
                                   f"{'rate, e.g. 0.25 in/h' if other == 'speed' else 'speed, e.g. 25 mph'}", node.pos)
                    else:
                        self.reachable(node)
                    return "bool"
                if (lt == "number") != (rt == "number"):
                    dim = rt if lt == "number" else lt
                    self.error(f"comparing a {dim} to a bare number: add a unit", node.pos)
                    return "bool"
                if lt != rt:
                    self.error(f"cannot compare a {lt} with a {rt}", node.pos)
                else:
                    self.reachable(node)
                return "bool"
            if "bool" in (lt, rt):
                # A condition that cannot be told (0 / 0 > 1) is no 0 or 1: adding to it ended the run with a TypeError.
                self.error(f"'{node.op}' works on numbers and quantities, not on a true/false condition", node.pos)
                return None
            if node.op in ("+", "-"):
                if lt != rt and "number" in (lt, rt):
                    # `residual(A).high + 0.1 < 0.15 ft`: 0.1 of what? It was taken as 0.1 of the SI unit (metres
                    # here), whatever the site's. A bare number where a quantity belongs is an error, as everywhere.
                    dim = rt if lt == "number" else lt
                    self.error(f"{'adding' if node.op == '+' else 'subtracting'} a bare number and a {dim}: add a unit",
                               node.pos)
                    return dim
                if lt != rt:
                    self.error(f"cannot add a {lt} and a {rt}", node.pos)
                return lt
            if node.op in ("*", "/"):
                if "number" in (lt, rt):
                    return lt if lt != "number" else rt
                self.error("only multiplying or dividing by a plain number is supported", node.pos)
                return None
        self.error("unsupported expression", getattr(node, "pos", A.Pos(0, 0)))
        return None

    def reachable(self, node: A.BinOp) -> None:
        """Report a comparison of a function with a fixed value it can never have: a rule on it never acts, or always
        does, and looks like protection meanwhile. `proximity(person, machine) < -20 ft` passed the check."""
        for call, other in ((node.left, node.right), (node.right, node.left)):
            if not isinstance(call, A.Call) or (v := constant(other)) is None:
                continue
            if call.fn == "proximity" and not 0 < v < math.inf:
                self.error("a distance in proximity(...) must be more than 0: nothing is ever nearer than that, so the "
                           "rule would never act", node.pos)
            elif call.fn in NEVER_BELOW_0 and not 0 <= v < math.inf:
                self.error(f"{call.fn}() is never below 0: this is always, or never, true", node.pos)
            elif v > (most := AT_MOST.get(call.fn, math.inf)):
                self.error(f"{call.fn}() is never above {most:.0%}: this is always, or never, true", node.pos)

    def condition(self, s: A.Stmt):
        """Check that the statement's expression is a true/false condition, and return it."""
        t = self.expr_type(s.args[0])
        if t is not None and t != "bool":
            self.error(f"'{s.key}' needs a true/false condition, e.g. residual(A) < 0.2 ft", s.pos)
        return s.args[0]

    # -- declarations ----------------------------------------------------
    def run(self) -> tuple[Model, list[Diagnostic]]:
        """Check the whole program and return (model, diagnostics sorted by position).

        Declarations are checked kind by kind in a fixed order (site, probes, machines, zones, stockpiles, pipes,
        tasks, rules, replans), so a task can refer to a zone declared later in the file.
        """
        if self.prog.version not in SUPPORTED_VERSIONS:
            self.error(f"unsupported dirtlathe version {self.prog.version}; this checker supports "
                       f"{', '.join(sorted(SUPPORTED_VERSIONS))}", A.Pos(1, 1))
        for d in self.prog.decls:
            if d.name in self.names:
                prev = self.names[d.name]
                self.error(f"'{d.name}' is already declared as a {prev.kind} at line {prev.pos.line}", d.pos)
            else:
                self.names[d.name] = d
        sites = self.prog.of("site")
        if len(sites) != 1:
            self.error(f"a program needs exactly one site, found {len(sites)}",
                       sites[1].pos if len(sites) > 1 else A.Pos(1, 1))
        # Kinds are checked in this order so that each can rely on the ones before: a task names zones and
        # machines, a rule names tasks. The sort is stable, so declarations of one kind keep their file order.
        kind_order = ["site", "probe", "machine", "zone", "stockpile", "pipe", "task", "rule", "replan"]
        for d in sorted(self.prog.decls, key=lambda d: kind_order.index(d.kind)):
            seen: dict[str, A.Stmt] = {}
            for s in d.stmts:
                # A field given twice is a mistake (which one did they mean?), except the ones that build a list.
                if s.key in seen and s.key not in ("after", "layer"):
                    self.error(f"'{s.key}' is set twice in {d.kind} '{d.name}'", s.pos)
                seen[s.key] = s
            # Each kind has its own method, `decl_site`, `decl_zone`, ...: found here by name, so adding a kind to
            # the language means adding it to the parser's KINDS, to `kind_order` and one `decl_` method.
            getattr(self, f"decl_{d.kind}")(d)
        # The checker reports every problem it finds rather than stopping at the first: a person fixing a program
        # wants the whole list at once.
        self.check_tasks_graph()
        self.check_materials()
        self.check_sense()
        self.diags.sort(key=lambda d: (d.line, d.col))
        return self.model, self.diags

    def unknown_keys(self, d: A.Decl, allowed: set) -> None:
        """Report any field this kind of declaration does not have, listing the ones it does."""
        for s in d.stmts:
            if s.key not in allowed:
                self.error(f"unknown field '{s.key}' in {d.kind}; allowed: {', '.join(sorted(allowed))}", s.pos)

    def required(self, d: A.Decl, keys: list) -> None:
        """Report each required field that is missing."""
        for k in keys:
            if d.get(k) is None:
                self.error(f"{d.kind} '{d.name}' is missing required field '{k}'", d.pos)

    def decl_site(self, d: A.Decl) -> None:
        """The site: coordinate system, units, the design surface (and optionally the existing ground), the boundary
        and the grid cell size.
        """
        self.unknown_keys(d, {"crs", "units", "datum", "design", "boundary", "grid", "existing", "soil", "topsoil",
                              "swell", "shrink"})
        self.required(d, ["crs", "units", "design"])
        out: dict[str, Any] = {"name": d.name}
        # The pattern used for every field below: `d.get(key)` is the statement or None; `self.one(s)` reports an
        # error unless it has exactly one argument; and only a field that passes both is converted and stored. A bad
        # field is reported and left out, and checking carries on with the next.
        if (s := d.get("crs")) and self.one(s):
            out["crs"] = self.string(s.args[0], "crs")
        if (s := d.get("units")) and self.one(s):
            out["units"] = self.enum(s.args[0], "site.units", "site units")
        if (s := d.get("datum")) and self.one(s):
            out["datum"] = self.string(s.args[0], "datum")
        if (s := d.get("design")):
            out["design"] = self.surface_source(s)
        if (s := d.get("existing")):
            if len(s.args) == 1 and isinstance(s.args[0], A.Ident):
                out["existing"] = {"probe": self.ref(s.args[0], ("probe",), "existing")}
            else:
                out["existing"] = self.surface_source(s)
        if (s := d.get("boundary")):
            s2 = A.Stmt("area", s.args, s.pos)
            out["boundary"] = self.area(s2)
        if (s := d.get("grid")) and self.one(s):
            out["grid"] = self.qty(s.args[0], "length", "grid cell size")
        if (s := d.get("soil")) and self.one(s):
            out["soil"] = self.material(s.args[0], "soil", ("soil",))
        if (s := d.get("topsoil")) and self.one(s):
            out["topsoil"] = self.qty(s.args[0], "length", "topsoil depth")
        for k, lo, hi in (("swell", 1.0, 2.0), ("shrink", 0.5, 1.5)):
            if (s := d.get(k)) and self.one(s):
                v = s.args[0]
                if isinstance(v, A.Num) and lo <= v.value <= hi:
                    out[k] = float(v.value)
                else:
                    per = "loose" if k == "swell" else "compacted"
                    self.error(f"{k} is a factor between {lo:g} and {hi:g}: {per} volume per bank volume", s.pos)
        self.model.site = out

    def surface_source(self, s: A.Stmt):
        """A surface file: `"path" [format landxml|ifc|geotiff|dxf|points|asc] [surface "name"] [columns "PNEZD"]`.

        Without `format`, the file's extension says: .dxf, .csv/.txt/.xyz/.pnezd (survey points), .asc, .tif, .ifc,
        and LandXML for anything else. `surface` picks one of several surfaces in the file (a DXF layer); `columns`
        is the field order of a points file (see `cadfiles.read_points`).
        """
        a = s.args
        if not a or not isinstance(a[0], A.Str):
            self.error(f'{s.key} needs a file path: {s.key} "surface.xml" format landxml', s.pos)
            return None
        from .cadfiles import COLUMNS, format_of
        out: dict[str, Any] = {"file": a[0].value, "format": format_of(a[0].value)}
        rest = a[1:]
        i = 0
        while i < len(rest):
            k = rest[i]
            if not isinstance(k, A.Ident) or k.name not in ("format", "surface", "columns") or i + 1 >= len(rest):
                self.error(f"expected 'format <name>', 'surface \"name\"' or 'columns \"PNEZD\"' after the {s.key} "
                           "path", k.pos)
                return out
            v = rest[i + 1]
            if k.name == "format":
                out["format"] = self.enum(v, "design.format", "surface format")
            elif k.name == "surface":
                out["surface"] = self.string(v, "surface name")
            else:
                cols = self.string(v, "columns")
                if cols is not None and cols.upper() not in COLUMNS:
                    self.error(f"columns is one of {', '.join(COLUMNS)}", v.pos)
                out["columns"] = cols
            i += 2
        if "columns" in out and out["format"] != "points":
            self.error("columns applies to a survey points file (format points)", s.pos)
        return out

    def decl_probe(self, d: A.Decl) -> None:
        """A probe: what surveys the ground, how often, how accurately, and over what area. A survey older than
        `stale_after` (three survey intervals unless stated) is not trusted.
        """
        self.unknown_keys(d, {"kind", "sensor", "rate", "accuracy", "coverage", "stale_after", "endpoint"})
        self.required(d, ["kind", "rate", "accuracy"])
        out: dict[str, Any] = {"name": d.name}
        if (s := d.get("kind")) and self.one(s):
            out["kind"] = self.enum(s.args[0], "probe.kind", "probe kind")
        if (s := d.get("sensor")) and self.one(s):
            out["sensor"] = self.enum(s.args[0], "probe.sensor", "sensor")
        if (s := d.get("rate")) and self.one(s):
            out["rate"] = self.qty(s.args[0], "time", "probe rate")
        if (s := d.get("accuracy")) and self.one(s):
            out["accuracy"] = self.qty(s.args[0], "length", "probe accuracy")
        if (s := d.get("stale_after")) and self.one(s):
            out["stale_after"] = self.qty(s.args[0], "time", "stale_after")
        elif out.get("rate"):
            r = out["rate"]
            # Default: a survey is stale once three survey intervals have passed without a new one.
            out["stale_after"] = Quantity(r.value * 3, r.unit)
        if (s := d.get("coverage")):
            if len(s.args) == 1 and isinstance(s.args[0], A.Ident) and s.args[0].name == "site":
                out["coverage"] = "site"
            else:
                out["coverage"] = self.area(A.Stmt("area", s.args, s.pos))
        else:
            out["coverage"] = "site"
        if (s := d.get("endpoint")) and self.one(s):
            out["endpoint"] = self.string(s.args[0], "endpoint")
        self.model.probes[d.name] = out

    def decl_machine(self, d: A.Decl) -> None:
        """A machine: its class, what it can do (`caps`, defaulting to what its class normally does), its tool size
        and its top speed.
        """
        if d.name in {"all", *ENUMS["subject"]}:
            self.error(f"a machine cannot be named '{d.name}': in a rule that word already means "
                       f"{'every machine' if d.name in ('all', 'machine') else 'whatever the people sensors see'}",
                       d.pos)
        tool_keys = {"blade": "length", "bucket": "volume", "drum": "length", "capacity": "volume",
                     "width": "length", "weight": "mass", "blade_height": "length", "bucket_width": "length",
                     "lift": "mass", "max_object": "length", "max_object_mass": "mass",
                     "lidar_stop": "length", "lidar_slow": "length"}
        self.unknown_keys(d, {"class", "caps", "max_speed", "max_slope", "endpoint", *tool_keys})
        self.required(d, ["class"])
        out: dict[str, Any] = {"name": d.name}
        if (s := d.get("class")) and self.one(s):
            out["class"] = self.enum(s.args[0], "machine.class", "machine class")
        if (s := d.get("caps")):
            if self.one(s) and isinstance(s.args[0], A.ListLit):
                out["caps"] = [self.enum(c, "caps", "capability") for c in s.args[0].items]
            else:
                self.error("caps needs a list, e.g. caps [cut, push]", s.pos)
        elif out.get("class"):
            out["caps"] = list(DEFAULT_CAPS[out["class"]])
        for k, dim in tool_keys.items():
            if (s := d.get(k)) and self.one(s):
                out[k] = self.qty(s.args[0], dim, k)
        if (s := d.get("max_speed")) and self.one(s):
            out["max_speed"] = self.qty(s.args[0], "speed", "max_speed")
        if (s := d.get("max_slope")) and self.one(s):
            out["max_slope"] = self.qty(s.args[0], "ratio", "max_slope")
        if (s := d.get("endpoint")) and self.one(s):
            out["endpoint"] = self.string(s.args[0], "endpoint")
        self._lidar(d, out)
        self.model.machines[d.name] = out
        from .obstacle import missing
        if need := missing(out):
            self.warn(f"machine '{d.name}' declares no {' or '.join(need)}: what it can move out of the way is "
                      "unknown, so a rock reported with a size stops the work unless another machine can move it",
                      d.pos)

    def _lidar(self, d: A.Decl, out: dict[str, Any]) -> None:
        """A lidar on the machine (see `runtime/lidar.py`): it slows from `lidar_slow` in and stops at `lidar_stop`."""
        stop, slow = out.get("lidar_stop"), out.get("lidar_slow")
        if d.get("lidar_slow") and not d.get("lidar_stop"):
            self.error("lidar_slow needs lidar_stop: the distance at which the lidar stops the machine", d.pos)
        if stop is None:
            return
        if slow is not None and slow.si <= stop.si:
            self.error("lidar_slow must be farther out than lidar_stop: it is where the machine begins to slow", d.pos)
        from .runtime.lidar import stopping_m
        speed = (out.get("max_speed") or Quantity(3, "mph")).si        # as the bridge takes it where none is given
        if stop.si < (need := stopping_m(speed)):
            self.warn(f"machine '{d.name}': lidar_stop is {stop.si / 0.3048:.1f} ft, and from its max_speed a machine "
                      f"may need {need / 0.3048:.1f} ft to come to rest (simulated, not measured on a machine), "
                      "counted from the lidar and not from the blade", d.pos)

    def decl_zone(self, d: A.Decl) -> None:
        """A zone: a part of the site with a role (cut, fill, finish, or an exclusion nothing may enter), a finish
        tolerance (±0.1 ft unless stated) and, for fill, lift thickness and compaction.
        """
        self.unknown_keys(d, {"role", "area", "tolerance", "lift", "compaction", "buffer", "layer", "fill_with",
                              "structural", "density_tests"})
        self.required(d, ["role", "area"])
        out: dict[str, Any] = {"name": d.name}
        if (s := d.get("role")) and self.one(s):
            out["role"] = self.enum(s.args[0], "zone.role", "zone role")
        if (s := d.get("area")):
            out["area"] = self.area(s)
        if (s := d.get("tolerance")) and self.one(s):
            q = self.qty(s.args[0], "length", "tolerance", allow_tol=True)
            if q and not q.tol:
                self.warn("write tolerances with ±, e.g. ±0.1 ft", s.pos)
            out["tolerance"] = q
        else:
            # Default finish tolerance, a common figure for building pads.
            out["tolerance"] = Quantity(0.1, "ft", tol=True)
        if (s := d.get("lift")) and self.one(s):
            out["lift"] = self.qty(s.args[0], "length", "lift")
        if (s := d.get("compaction")) and s.args:
            out["compaction"] = self.qty(s.args[0], "ratio", "compaction")
            if len(s.args) == 2 and isinstance(s.args[1], A.Ident):
                out["compaction_method"] = s.args[1].name
            elif len(s.args) > 2:
                self.error("compaction takes a percent and an optional method, e.g. 95 % proctor", s.pos)
        if (s := d.get("density_tests")) and self.one(s):
            n = s.args[0]
            if isinstance(n, A.Num) and n.value == int(n.value) and 1 <= n.value <= 10_000:
                out["density_tests"] = int(n.value)
            else:
                self.error("density_tests is how many density tests must pass, a whole number from 1", s.pos)
        if (s := d.get("buffer")) and self.one(s):
            out["buffer"] = self.qty(s.args[0], "length", "buffer")
            if out.get("role") != "exclusion":
                self.warn("buffer only affects exclusion zones", s.pos)
        if (s := d.get("fill_with")) and self.one(s):
            out["fill_with"] = self.material(s.args[0], "fill_with", ("soil", "topsoil", "aggregate"))
        if (s := d.get("structural")):
            if s.args:
                self.error("structural takes no value: write `structural` in a zone that carries a building, slab "
                           "or pavement", s.pos)
            out["structural"] = True
        out["layers"] = [ly for s in d.all("layer") if (ly := self.layer(s)) is not None]
        if out.get("role") == "fill" and "lift" not in out:
            self.warn(f"fill zone '{d.name}' has no lift thickness; planners will use 8 in", d.pos)
        kinds = [(find(ly["material"]) or find("site soil")).kind for ly in out["layers"]]  # type: ignore[union-attr]
        if "others" in kinds and any(k != "others" for k in kinds[kinds.index("others"):]):
            self.error(f"zone '{d.name}': paving and slabs are work by others and must be its top layers", d.pos)
        above = next((i for i, k in enumerate(kinds) if k != "treatment"), len(kinds))
        if "treatment" in kinds[above:]:
            self.error(f"zone '{d.name}': a stabilized subgrade is the ground itself, treated in place: it is the "
                       "bottom layer", d.pos)
        if out["layers"] and out.get("role") in ("cut", "exclusion"):
            self.error(f"zone '{d.name}': layers are placed in fill and finish zones, not in a {out['role']} zone",
                       d.pos)
        self.model.zones[d.name] = out

    def layer(self, s: A.Stmt) -> dict[str, Any] | None:
        """One `layer <material> [<thickness>]` of a zone. Layers are written bottom to top; the design surface is
        the top of the last. Fabric has no thickness; every other layer needs one, and riprap at least its class's
        minimum (`Material.min_layer`).
        """
        if not s.args or len(s.args) > 2:
            self.error('layer reads \'layer <material> <thickness>\', e.g. layer "No. 57" 6 in', s.pos)
            return None
        key = self.material(s.args[0], "layer", ("topsoil", "aggregate", "riprap", "fabric", "soil", "others",
                                                  "treatment"))
        if key is None:
            return None
        m = find(key)
        assert m is not None
        if len(s.args) == 1:
            if m.kind != "fabric":
                self.error(f"layer {m.label!r} needs a thickness, e.g. 6 in", s.pos)
                return None
            return {"material": key, "thickness": None}
        q = self.qty(s.args[1], "length", "layer thickness")
        if q is None:
            return None
        if m.kind == "fabric":
            self.error("fabric has no thickness: write the layer without one", s.pos)
        elif q.si <= 0:
            self.error("a layer is thicker than nothing", s.pos)
        elif m.min_layer and q.si < m.min_layer - 1e-9:
            self.error(f"{m.label} is at least {m.min_layer / 0.0254:.0f} in thick (1.5 x its median stone and as "
                       "thick as its largest stone, never under 6 in)", s.pos)
        if m.key == "riprap":
            self.warn('riprap of no stated class: name it (e.g. "NCDOT Class B") so its thickness can be checked',
                      s.pos)
        return {"material": key, "thickness": q}

    def decl_stockpile(self, d: A.Decl) -> None:
        """A stockpile: where spoil goes or fill comes from, with its capacity and what is available."""
        self.unknown_keys(d, {"area", "capacity", "material", "available", "density"})
        self.required(d, ["area"])
        out: dict[str, Any] = {"name": d.name}
        if (s := d.get("area")):
            out["area"] = self.area(s)
        if (s := d.get("capacity")) and self.one(s):
            out["capacity"] = self.qty(s.args[0], "volume", "capacity")
        if (s := d.get("material")) and self.one(s):
            out["material"] = self.material(s.args[0], "material", ("soil", "topsoil", "aggregate", "riprap"))
        else:
            out["material"] = "site soil"
        m = find(out["material"] or "site soil")
        if (s := d.get("density")) and self.one(s):
            out["density"] = self.qty(s.args[0], "density", "density")
        if (s := d.get("available")) and self.one(s):
            out["available"] = self.qty(s.args[0], ("volume", "mass"), "available")
            if out["available"] is not None and out["available"].dim == "mass" and m and m.kind in ("soil", "topsoil") \
                    and "density" not in out:
                self.error(f"stockpile '{d.name}' gives soil by weight: give its density too (bank, e.g. "
                           "1.6 ton/yd3), or give the volume", s.pos)
        # Only where the two are measured alike: soil on hand is stated in bank volume and a capacity as the pile lies.
        have, most = out.get("available"), out.get("capacity")
        if have is not None and most is not None and have.dim == "volume" and have.si > most.si:
            self.error(f"stockpile '{d.name}' has {have} on hand and room for only {most}", d.pos)
        self.model.stockpiles[d.name] = out

    def decl_task(self, d: A.Decl) -> None:
        """A task: an operation on a zone, who does it, its limits, where material goes or comes from, what it waits
        for, and the measured condition that ends it.

        `until` is required: in dirtlathe a task is finished when the ground says so, not when a planned number of
        passes has been made.
        """
        self.unknown_keys(d, {"op", "zone", "by", "max_cut", "lift", "passes", "spoil", "source",
                              "after", "until", "priority", "depth", "along", "speed"})
        self.required(d, ["op", "by", "until"])
        out: dict[str, Any] = {"name": d.name, "after": []}
        if (s := d.get("op")) and self.one(s):
            out["op"] = self.enum(s.args[0], "task.op", "task op")
            if out["op"] in UNPLANNED:
                self.warn(f"task '{d.name}': no passes are planned for `op {out['op']}`. The task is done when its "
                          "`until` holds, by the work of other tasks or by hand; if nothing brings that about, the "
                          "run waits for it to the end", s.pos)
        if (s := d.get("zone")) and self.one(s):
            out["zone"] = self.ref(s.args[0], ("zone",), "zone")
        elif out.get("op") not in ("haul", "trench"):
            self.error(f"task '{d.name}' needs a zone", d.pos)
        if (s := d.get("by")):
            out["by"] = self.by(s, out.get("op"))
        if (s := d.get("max_cut")) and s.args:
            out["max_cut"] = self.qty(s.args[0], "length", "max_cut")
            tail = [a.name if isinstance(a, A.Ident) else "?" for a in s.args[1:]]
            if tail not in ([], ["per", "pass"]):
                self.error("max_cut reads '<depth> per pass', e.g. max_cut 0.5 ft per pass", s.pos)
        if (s := d.get("lift")) and self.one(s):
            out["lift"] = self.qty(s.args[0], "length", "lift")
        if (s := d.get("depth")) and self.one(s):
            out["depth"] = self.qty(s.args[0], "length", "depth")
        if (s := d.get("speed")) and self.one(s):
            out["speed"] = self.qty(s.args[0], "speed", "speed")
        for k in ("priority", "depth", "speed"):
            if (s := d.get(k)):
                # Read and checked, and used by nothing: the planner takes tasks in the order of their `after`, cuts
                # by `max_cut`, and drives at the machine's `max_speed`. Better said than left to be relied on.
                self.warn(f"task '{d.name}': `{k}` is read and not yet acted on by the planner"
                          + {"depth": " (a cut is limited by `max_cut`)",
                             "speed": " (a machine keeps to its `max_speed`, and a rule can `slow` it)",
                             "priority": " (tasks are ordered by `after`)"}[k], s.pos)
        if (s := d.get("passes")) and self.one(s):
            if isinstance(s.args[0], A.Num) and s.args[0].value >= 1 and s.args[0].value == int(s.args[0].value):
                out["passes"] = int(s.args[0].value)
            else:
                self.error("passes must be a whole number of passes", s.pos)
        if (s := d.get("priority")) and self.one(s):
            if isinstance(s.args[0], A.Num):
                out["priority"] = s.args[0].value
            else:
                self.error("priority must be a number", s.pos)
        if (s := d.get("spoil")):
            if self.one(s) and isinstance(s.args[0], A.Arrow):
                tg = s.args[0].target
                items = tg.items if isinstance(tg, A.ListLit) else [tg]
                out["spoil"] = [self.ref(i, ("zone", "stockpile"), "spoil") for i in items]
            else:
                self.error("spoil reads '-> <zone or stockpile>' or '-> [first, overflow, ...]'", s.pos)
        if (s := d.get("source")):
            items = s.args[0].items if (len(s.args) == 1 and isinstance(s.args[0], A.ListLit)) else s.args
            out["source"] = [self.ref(i, ("zone", "stockpile"), "source") for i in items]
        if (s := d.get("along")):
            pts = s.args[0].items if self.one(s) and isinstance(s.args[0], A.ListLit) else []
            if len(pts) >= 2 and all(isinstance(p, A.Point) for p in pts):
                out["along"] = [(p.x, p.y) for p in pts]
            else:
                self.error("along needs a list of at least two points", s.pos)
        for s in d.all("after"):
            if not s.args:
                self.error("after needs a task name", s.pos)
                continue
            t = self.ref(s.args[0], ("task",), "after")
            mode = "done"
            if len(s.args) == 2:
                if isinstance(s.args[1], A.Ident) and s.args[1].name in ("start", "done"):
                    mode = s.args[1].name
                else:
                    self.error("after reads 'after <task> [start | done]'", s.pos)
            elif len(s.args) > 2:
                self.error("after reads 'after <task> [start | done]'", s.pos)
            if t == d.name:
                self.error("a task cannot run after itself", s.pos)
            out["after"].append({"task": t, "when": mode})
        if (s := d.get("until")):
            out["until"] = self.condition(s)
        if out.get("op") == "trench" and "along" not in out:
            self.error("a trench task needs 'along [(x, y), ...]'", d.pos)
        if "along" in out and out.get("op") not in ("cut", "finish", "trench"):
            self.warn(f"task '{d.name}': only cut, finish and trench tasks follow a line; 'along' is ignored here",
                      d.pos)
        if out.get("op") == "cut" and "spoil" not in out:
            self.warn(f"cut task '{d.name}' has no spoil destination; the planner will choose one", d.pos)
        self.model.tasks[d.name] = out

    def by(self, s: A.Stmt, op: str | None):
        """Who does a task: `by <machine>`, `by class <class>` or `by cap <capability>`. Warns when a named machine
        lacks the capability the operation needs.
        """
        a = s.args
        if len(a) == 1 and isinstance(a[0], A.Ident):
            name = self.ref(a[0], ("machine",), "by")
            if name and op and (m := self.model.machines.get(name)) and OP_CAP.get(op) not in (m.get("caps") or []):
                self.warn(f"machine '{name}' has no '{OP_CAP[op]}' capability for a {op} task", s.pos)
            return {"machine": name}
        if len(a) == 2 and isinstance(a[0], A.Ident) and a[0].name in ("class", "cap"):
            if a[0].name == "class":
                return {"class": self.enum(a[1], "machine.class", "machine class")}
            return {"cap": self.enum(a[1], "caps", "capability")}
        self.error("by reads 'by <machine>', 'by class <class>' or 'by cap <capability>'", s.pos)
        return None

    def decl_pipe(self, d: A.Decl) -> None:
        """A pipe to lay in a trench: its line, its invert at each end, its diameter and material; the stone it is
        bedded and embedded in, what the trench is backfilled with, the trench's width and where its spoil goes.

        Defaults follow the national practice for each kind of pipe (see `pipes.py`): 6 in of No. 57 under it;
        rigid pipe haunched to its springline, flexible pipe embedded to 12 in over its crown; backfill of the
        site's soil; the trench as wide as ASTM D2321's minimum.
        """
        from .materials import find_pipe
        self.unknown_keys(d, {"along", "invert", "diameter", "material", "bedding", "embedment", "backfill",
                              "width", "outside", "spoil"})
        self.required(d, ["along", "invert", "diameter", "material"])
        out: dict[str, Any] = {"name": d.name}
        if (s := d.get("along")):
            pts = s.args[0].items if self.one(s) and isinstance(s.args[0], A.ListLit) else []
            if len(pts) >= 2 and all(isinstance(p, A.Point) for p in pts):
                out["along"] = [(p.x, p.y) for p in pts]
            else:
                self.error("along needs a list of at least two points", s.pos)
        if (s := d.get("invert")):
            if 1 <= len(s.args) <= 2:
                inv = [self.qty(a, "length", "invert") for a in s.args]
                out["invert"] = inv if len(inv) == 2 else inv * 2
            else:
                self.error("invert reads 'invert <elevation at the first point> [<at the last point>]'", s.pos)
        for k in ("diameter", "width", "outside"):
            if (s := d.get(k)) and self.one(s):
                out[k] = self.qty(s.args[0], "length", k)
        if (s := d.get("material")) and self.one(s):
            node = s.args[0]
            name = node.value if isinstance(node, A.Str) else getattr(node, "name", "")
            m = find_pipe(name)
            if m is None:
                self.error(f"material: unknown pipe {name!r}; pipes are RCP, VCP, DIP, PVC, HDPE, PP, CMP and steel "
                           "pipe", node.pos)
            else:
                out["material"] = m.key
        for k, kinds in (("bedding", ("aggregate", "soil", "poured")), ("embedment", ("aggregate", "soil", "poured")),
                         ("backfill", ("soil", "aggregate", "poured"))):
            if (s := d.get(k)):
                out[k] = self.pipe_layer(s, kinds, k)
        if (s := d.get("spoil")):
            if self.one(s) and isinstance(s.args[0], A.Arrow):
                tg = s.args[0].target
                items = tg.items if isinstance(tg, A.ListLit) else [tg]
                out["spoil"] = [self.ref(i, ("stockpile",), "spoil") for i in items]
            else:
                self.error("spoil reads '-> <stockpile>' or '-> [first, overflow, ...]'", s.pos)
        self.model.pipes[d.name] = out

    def pipe_layer(self, s: A.Stmt, kinds: tuple[str, ...], what: str) -> dict[str, Any] | None:
        """A pipe's `bedding`, `embedment` or `backfill`: a material, and for bedding a thickness under the pipe,
        for embedment a height over its crown or the word `springline`."""
        if not s.args or len(s.args) > 2:
            self.error(f"{what} reads '{what} <material> [<thickness>]'", s.pos)
            return None
        out: dict[str, Any] = {"material": self.material(s.args[0], what, kinds)}
        if len(s.args) == 2:
            a = s.args[1]
            if what == "embedment" and isinstance(a, A.Ident) and a.name in ("springline", "crown"):
                out["to"] = a.name
            elif what == "backfill":
                self.error("backfill takes no thickness: it fills the trench to grade", a.pos)
            else:
                out["thickness"] = self.qty(a, "length", f"{what} thickness")
        return out

    def decl_rule(self, d: A.Decl) -> None:
        """A rule: `when <condition>` and `do <action>`. Rules are checked every cycle and override the plan."""
        self.unknown_keys(d, {"when", "do", "priority"})
        self.required(d, ["when", "do"])
        out: dict[str, Any] = {"name": d.name}
        if (s := d.get("when")):
            out["when"] = self.condition(s)
        if (s := d.get("do")):
            out["do"] = self.action(s)
        self.model.rules[d.name] = out

    def action(self, s: A.Stmt):
        """A rule's action: `stop`, `hold`, `pause` or `resume` something; `slow` something to a speed; or `alert
        "message"`.
        """
        a = s.args
        if not a or not isinstance(a[0], A.Ident):
            self.error("do needs an action: stop, hold, pause, resume, slow or alert", s.pos)
            return None
        verb = self.enum(a[0], "action", "action")
        rest = a[1:]
        out: dict[str, Any] = {"verb": verb}
        if verb == "alert":
            # The message, and then, if the program says whom it is about, a target as for any other action. An alert
            # with a target was refused, though SPEC.md gives every action one; one without is as before.
            if not rest or not isinstance(rest[0], A.Str):
                self.error('alert needs a message: do alert "probe offline"', s.pos)
                return out
            out["message"] = rest[0].value
            if rest[1:]:
                out["target"] = self.target(rest[1:], s)
            return out
        if verb == "slow":
            # The speed before the target, as SPEC.md writes it (`slow 3 mph all`), or after it (`slow all 3 mph`),
            # which was the only order taken.
            at = next((i for i in (0, len(rest) - 1) if rest and isinstance(rest[i], (A.Qty, A.Num))), None)
            if at is not None:
                out["speed"] = self.qty(rest[at], "speed", "slow speed")
                rest = rest[:at] + rest[at + 1:]
            else:
                self.error("slow needs a speed limit, e.g. do slow 3 mph all", s.pos)
        out["target"] = self.target(rest, s)
        return out

    def target(self, rest: list, s: A.Stmt):
        """What an action applies to: `all`, one machine or task, `task <name>`, `class <class>`, or a list of names."""
        if not rest:
            self.error("action needs a target: all, a machine, 'task <name>', 'class <class>' or a list", s.pos)
            return None
        if len(rest) == 1 and isinstance(rest[0], A.Ident) and rest[0].name == "all":
            return {"all": True}
        if len(rest) == 2 and isinstance(rest[0], A.Ident) and rest[0].name in ("task", "class"):
            if rest[0].name == "task":
                return {"task": self.ref(rest[1], ("task",), "target")}
            return {"class": self.enum(rest[1], "machine.class", "machine class")}
        if len(rest) == 1 and isinstance(rest[0], A.ListLit):
            return {"names": [self.ref(i, ("task", "machine"), "target") for i in rest[0].items]}
        if len(rest) == 1 and isinstance(rest[0], A.Ident):
            return {"names": [self.ref(rest[0], ("task", "machine"), "target")]}
        self.error("could not read the action target", s.pos)
        return None

    def decl_replan(self, d: A.Decl) -> None:
        """A replan trigger: when its condition holds, the plan is rebuilt from the latest measured ground."""
        self.unknown_keys(d, {"when"})
        self.required(d, ["when"])
        if (s := d.get("when")):
            self.model.replans[d.name] = {"name": d.name, "when": self.condition(s)}

    # -- materials and task graph -----------------------------------------
    def check_materials(self) -> None:
        """Check that each material goes where it may: soil fill from soil stockpiles (or what the zone's `fill_with`
        names), no topsoil, fat clay or elastic silt under a structure (silt gets a warning), spoil never into a stone
        pile, a stockpile for each layer and a machine to place it, and lifts no thicker than the fill compacts through.
        """
        # The policy, for anyone adding a rule here: an *error* is a program that would build something wrong (stone
        # as earth fill, topsoil under a slab) and is refused; a *warning* is one that will run but stall or need a
        # person (no stockpile yet for a layer, a lift too thick to compact). Errors stop `dirtlathe run`; warnings
        # are printed and the job goes on.
        #
        # Materials are compared with `is`, not by name: `find` returns the catalogue's one object per material, so
        # "#57" and "No. 57 stone" are the same object, and a typo is simply not found.
        md = self.model
        site_soil = find(md.site.get("soil") or "site soil")
        pos = {d.name: d.pos for d in self.prog.decls}          # where each declaration is, for the messages
        mat = {n: find(sp.get("material") or "site soil") for n, sp in md.stockpiles.items()}
        caps = {c for m in md.machines.values() for c in m.get("caps") or []}   # everything the fleet can do
        # -- zones: what each is built of ---------------------------------------------------------------------
        for zn, z in md.zones.items():
            fw = find(z["fill_with"]) if z.get("fill_with") else None
            if fw is not None and fw.unsuitable:
                self.error(f"zone '{zn}': {fw.label} is dug out and wasted, never used as fill", pos[zn])
            body = fw or site_soil               # what the zone's earthwork is made of
            if z.get("structural") and body and not body.structural and z.get("role") in ("fill", "finish"):
                how = "its fill_with" if fw else "the site's soil"
                self.error(f"zone '{zn}' carries a structure, and {how} ({body.label}) is not fill under a structure"
                           + ("" if fw else ": give the zone a fill_with (e.g. \"select fill\")"), pos[zn])
            elif z.get("structural") and body and body.key == "silt":
                self.warn(f"zone '{zn}': silt under a structure loses strength when wet; compact it near its optimum "
                          "water and have the engineer approve it", pos[zn])
            # A roller compacts only so deep: clay through about 6 in, sand and stone deeper (the catalogue's
            # `max_lift`). A thicker lift ends up dense on top and loose underneath.
            lift = z.get("lift")
            if lift is not None and body and body.max_lift and lift.si > body.max_lift + 1e-9:
                self.warn(f"zone '{zn}': {body.label} compacts through about {body.max_lift / 0.0254:.0f} in; a "
                          f"{lift} lift will not compact at its bottom", pos[zn])
            for ly in z.get("layers", []):
                m = find(ly["material"])
                if m is None or m.kind in ("fabric", "others", "treatment"):
                    continue
                if not any(sm is m for sm in mat.values()):
                    self.warn(f"zone '{zn}': no stockpile holds {m.label} for its layer; the layer waits until one is "
                              "declared", pos[zn])
                need = "place" if m.kind == "riprap" else "spread"
                if md.machines and need not in caps:
                    self.warn(f"zone '{zn}': no machine can {need} its {m.label} layer"
                              + (" (riprap is set by an excavator)" if need == "place" else ""), pos[zn])
        # -- tasks: what each loads and where its spoil goes ---------------------------------------------------
        for tn, t in md.tasks.items():
            zn = t.get("zone")
            z = md.zones.get(zn or "", {})
            fw = find(z["fill_with"]) if z.get("fill_with") else None
            if t.get("op") in ("fill", "spread"):
                for src in t.get("source") or []:
                    m = mat.get(src)
                    if m is None:
                        continue
                    if m.unsuitable:
                        self.error(f"task '{tn}': stockpile '{src}' holds {m.label}, which is wasted, never used as "
                                   "fill", pos[tn])
                    elif fw is not None and m is not fw:
                        self.error(f"task '{tn}': zone '{zn}' is filled with {fw.label}, and stockpile '{src}' holds "
                                   f"{m.label}", pos[tn])
                    elif fw is None and m.kind in ("aggregate", "riprap"):
                        self.error(f"task '{tn}': stockpile '{src}' holds {m.label}, which is not earth fill; give the "
                                   f"zone a `layer` of it, or `fill_with \"{m.label}\"`", pos[tn])
                    elif m.kind == "topsoil" and z.get("structural"):
                        self.error(f"task '{tn}': topsoil is not fill under a structure (zone '{zn}')", pos[tn])
                    elif z.get("structural") and not m.structural:
                        # The zone's own soil is looked at above. What a task brings from a stockpile it names was
                        # not: fat clay or elastic silt went under a structure from there without a word.
                        self.error(f"task '{tn}': zone '{zn}' carries a structure, and stockpile '{src}' holds "
                                   f"{m.label}, which is not fill under a structure", pos[tn])
                    elif m.kind == "topsoil":
                        self.warn(f"task '{tn}': topsoil as fill settles; spread it as a top layer instead", pos[tn])
            for dest in t.get("spoil") or []:
                m = mat.get(dest)
                if m is not None and m.kind in ("aggregate", "riprap"):
                    self.error(f"task '{tn}': spoil cannot go to stockpile '{dest}', which holds {m.label}", pos[tn])
                elif m is not None and m.kind == "topsoil" and not t.get("implied"):
                    self.warn(f"task '{tn}': spoil into the topsoil pile '{dest}' mixes subsoil into it", pos[tn])
            if t.get("op") == "place" and not any(ly["material"] for ly in z.get("layers", [])):
                self.error(f"task '{tn}': place sets the layers of a zone, and zone '{zn}' has none", pos[tn])
            elif t.get("op") == "place" and not t.get("implied"):
                # A task that places a layer is made for each `layer` of the zone, with its material and thickness
                # (see stages.py). One written by hand has neither, and ended the run with KeyError('material').
                self.error(f"task '{tn}': the layers of zone '{zn}' are placed by tasks the site adds for them "
                           "(layer_<zone>_<n>); a place task cannot be written by hand", pos[tn])
        # -- pipes: their stone, and a machine for every step --------------------------------------------------
        for pn, p in md.pipes.items():
            want: set[str] = {"trench", "place"}        # capabilities the five steps need; pouring added if poured
            for k in ("bedding", "embedment", "backfill"):
                m = find((p.get(k) or {}).get("material") or ("no. 57" if k != "backfill" else "site soil"))
                if m is None:
                    continue
                if m.unsuitable:
                    self.error(f"pipe '{pn}': {m.label} is wasted, never used as {k}", pos[pn])
                if m.kind == "poured":
                    want.add("pour")
                elif not any(sm is m for sm in mat.values()):
                    self.warn(f"pipe '{pn}': no stockpile holds the {m.label} for its {k}; that step waits until "
                              "one is declared", pos[pn])
            if md.machines and (miss := sorted(want - caps)):
                self.warn(f"pipe '{pn}': no machine can {' or '.join(miss)} (an excavator digs, beds and lays "
                          "pipe; a mixer truck pours flowable fill)", pos[pn])
        if md.site.get("topsoil") and not any(m and m.kind == "topsoil" for m in mat.values()):
            self.warn("the site strips topsoil: declare a stockpile with material topsoil to keep it in",
                      pos.get(md.site.get("name", ""), A.Pos(1, 1)))

    def check_sense(self) -> None:
        """Programs that are well formed and cannot do what they say: a zone off the site, a condition no ground can
        meet, a survey that is stale before the next one is due.
        """
        md = self.model
        edge = (md.site.get("boundary") or {}).get("polygon")
        if edge:
            bx, by = [p[0] for p in edge], [p[1] for p in edge]
            for zn, z in md.zones.items():
                pts = (z.get("area") or {}).get("polygon")
                if pts and (max(p[0] for p in pts) <= min(bx) or min(p[0] for p in pts) >= max(bx)
                            or max(p[1] for p in pts) <= min(by) or min(p[1] for p in pts) >= max(by)):
                    self.error(f"zone '{zn}' lies wholly outside the site's boundary", self.names[zn].pos)
        for pn, p in md.probes.items():
            rate, stale = p.get("rate"), p.get("stale_after")
            if rate is not None and stale is not None and stale.si < rate.si:
                self.warn(f"probe '{pn}' surveys every {rate} and its survey is stale after {stale}: the machines "
                          "would hold before every survey", self.names[pn].pos)
        for tn, t in md.tasks.items():
            for zone, asked, pos in _compaction_asked(t.get("until")):
                z = md.zones.get(zone, {})
                stated = z.get("compaction")
                most = stated.si if stated is not None else 0.95
                if asked > most + 1e-9:
                    # The coverage map reads the zone's own target once all of it is rolled, and no more.
                    self.error(f"task '{tn}' waits for {asked * 100:g} % compaction in zone '{zone}', which is only "
                               f"compacted to {most * 100:g} %: it would never be done. Give the zone `compaction "
                               f"{asked * 100:g} %`", pos)

    def check_tasks_graph(self) -> None:
        """Order the tasks by their `after ... done` dependencies and report cycles; then check the program as a
        whole.

        The order comes from a depth-first walk (each task after everything it waits for). A task that waits only
        for another to *start* does not constrain the order.
        """
        tasks = self.model.tasks
        state: dict[str, int] = {}
        order: list[str] = []

        def visit(n: str, path: list[str]) -> None:
            """Depth-first visit: state 1 means in progress (meeting it again is a cycle), 2 means done."""
            if state.get(n) == 2:
                return
            if state.get(n) == 1:
                cyc = [*path[path.index(n):], n]
                d = self.names[n]
                self.error(f"task dependency cycle: {' -> '.join(cyc)}", d.pos)
                return
            state[n] = 1
            for dep in tasks[n].get("after", []):
                if dep["task"] in tasks and dep["when"] in ("done",):
                    visit(dep["task"], [*path, n])
            state[n] = 2
            order.append(n)

        for n in tasks:
            visit(n, [])
        self.model.order = order
        if not tasks:
            self.warn("program has no tasks", A.Pos(1, 1))
        if not self.model.probes:
            self.warn("program has no probe: tasks cannot be checked against measured ground", A.Pos(1, 1))
        # every task needs at least one machine able to do it
        for name, t in tasks.items():
            by = t.get("by") or {}
            if by.get("class") and not any(m.get("class") == by["class"] for m in self.model.machines.values()):
                self.error(f"task '{name}' needs a {by['class']} but none is declared", self.names[name].pos)
            elif by.get("class") and (need := OP_CAP.get(t.get("op") or "")) and not any(
                    m.get("class") == by["class"] and need in (m.get("caps") or [])
                    for m in self.model.machines.values()):
                # As for a machine named outright (`by`): legal, and probably not meant. The planner gives the task
                # to any machine of the class, whatever it can do; `by class roller` on a cut got no word at all.
                self.warn(f"task '{name}': no {by['class']} declared has the '{need}' capability for a "
                          f"{t['op']} task (give one `caps [...]`, or name another class)", self.names[name].pos)
            if by.get("cap") and not any(by["cap"] in (m.get("caps") or []) for m in self.model.machines.values()):
                self.error(f"task '{name}' needs capability '{by['cap']}' but no machine has it",
                           self.names[name].pos)


def _compaction_asked(node: Any) -> list[tuple[str, float, A.Pos]]:
    """Every `compaction(zone) >= x` a condition needs (joined by `and` at the top): the zone, x (1 is 100 %) and where
    it is written. Under an `or` or a `not` it need not hold, and is left out."""
    if not isinstance(node, A.BinOp):
        return []
    if node.op == "and":
        return _compaction_asked(node.left) + _compaction_asked(node.right)
    for call, q, ops in ((node.left, node.right, (">", ">=", "==")), (node.right, node.left, ("<", "<=", "=="))):
        if isinstance(call, A.Call) and call.fn == "compaction" and isinstance(q, A.Qty) and node.op in ops \
                and call.args and isinstance(call.args[0], A.Ident):
            return [(call.args[0].name, q.q.si, node.pos)]
    return []


def check(prog: A.Program) -> tuple[Model, list[Diagnostic]]:
    """Check a parsed program. Returns the Model and every diagnostic; use `has_errors` to see whether it is valid."""
    return Checker(prog).run()


def has_errors(diags: list[Diagnostic]) -> bool:
    """Whether any diagnostic is an error (warnings do not make a program invalid)."""
    return any(d.level == "error" for d in diags)
