"""Closed-loop reference simulator for dirtlathe programs.

A teaching and conformance tool, not a production planner. It runs a checked
dirtlathe program against a gridded site whose soil does not behave the way the
planner assumes, and evaluates the program's `until`, `rule` and `replan`
conditions on noisy probe measurements of the true ground. `open_loop=True`
runs the same program with one survey and no feedback, for comparison.

Model summary (full description in docs/SIMULATOR.md):

* Ground truth `z` and planner belief `pred` are height grids in site units.
* Every order is an in-flight `Pass`. Its effect is decided when the order is
  issued and lands on the ground when the pass completes, so surveys never see
  unfinished work and a `stop` delays the effect.
* Material factors: dug bank volume swells by `Soil.swell`; rolling keeps
  `Soil.keep` of the loose thickness. The planner starts from `Beliefs` and
  re-estimates both from surveys when a `replan` fires.
* Every change to `z` is booked in a volume ledger; `ledger_error()` must stay
  at rounding level, and the test suite checks it.
"""
from __future__ import annotations

import contextlib
import json
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
from itertools import pairwise
from typing import IO, Any

import numpy as np
from numpy.typing import NDArray

from . import fill, line, stages, wire
from .checker import OP_CAP, Model
from .evaluate import Context, evaluate, percentile
from .grid import SiteGrid, polygon_mask  # noqa: F401  (polygon_mask re-exported)
from .materials import find
from .rng import CounterRNG
from .units import FT, Quantity

# A number per cell, a yes/no per cell, and a rectangular block of cells as (row slice, column slice).
Grid = NDArray[np.float64]
Mask = NDArray[np.bool_]
Window = tuple[slice, slice]


@dataclass(frozen=True)
class Soil:
    """Ground truth. All dimensional values in metres."""
    swell: float = 1.30            # loose volume / bank volume when dug
    keep: float = 0.70             # compacted thickness / loose thickness when rolled
    cut_error: float = 0.06        # relative std-dev of blade cut depth
    finish_error_m: float = 0.006  # std-dev of a finishing pass


@dataclass(frozen=True)
class Beliefs:
    """What the planner assumes before it has measured anything."""
    swell: float = 1.25
    keep: float = 0.80


def _label(key: str) -> str:
    """A material's name as people write it, from its catalogue key."""
    m = find(key)
    return m.label if m else key


def beliefs_of(model: Model) -> Beliefs:
    """The planner's starting beliefs for a program: the site's `swell` and `shrink`, or its `soil`'s factors
    from the catalogue (`materials`), or, with neither, the defaults (common earth, rolled firmly)."""
    site = model.site
    m = find(site["soil"]) if site.get("soil") else None
    if m is None and "swell" not in site and "shrink" not in site:
        return Beliefs()
    swell = site.get("swell") or (m.swell if m else Beliefs.swell)
    shrink = site.get("shrink") or (m.shrink if m else Beliefs.keep * Beliefs.swell)
    return Beliefs(swell=swell, keep=min(shrink / swell, 1.0))


def soil_of(model: Model) -> Soil:
    """How the simulated ground truly behaves for a program: off from what the planner believes by the same
    margins as the default soil is off from the default beliefs (swell 4 % more, compaction keep 12.5 % less),
    so that the closed loop always has something to find out."""
    b = beliefs_of(model)
    if b == Beliefs():
        return Soil()
    return Soil(swell=b.swell * Soil.swell / Beliefs.swell, keep=min(b.keep * Soil.keep / Beliefs.keep, 1.0))


UNROLLED = 0.10              # how far under its target a zone reads with none of its loose fill rolled
RULE_LOG_MAX = 2000          # rule changes kept for the report
# The operations the planner makes no passes for (see `Sim.plan_pass`): the language has them, for a task that
# people or another system carry out, and the check says so (`checker.UNPLANNED`).
UNPLANNED = ("haul", "load")
REPLANS_MAX = 2000           # times of the latest replans kept (the count of them all is kept apart)


@dataclass(frozen=True)
class PlannerConfig:
    """Tuning of the reference planner: how long one push is, how long a machine takes to turn round, and how fussy it
    is about small errors.
    """
    segment_m: float = 30 * FT          # length of one dozer push
    turnaround_min: float = 0.3
    finish_step_m: float = 0.3 * FT     # most a finishing pass moves a cell
    work_fraction: float = 0.5          # ignore cells within this share of tolerance
    min_calibration_cells: int = 200


@dataclass(frozen=True)
class Events:
    """Scripted disturbances, minutes from start: (start, end)."""
    person: tuple[float, float] = (42.0, 45.0)
    person_distance_m: float = 30 * FT
    probe_outage: tuple[float, float] = (95.0, 118.0)
    rain: tuple[float, float] = (150.0, 175.0)
    rain_m_per_s: float = 0.4 * 0.0254 / 3600        # 0.4 inches an hour

    @staticmethod
    def none() -> Events:
        """No disturbances at all: a quiet day, for tests that need one."""
        return Events(person=(-1, -1), probe_outage=(-1, -1), rain=(-1, -1))


def in_window(t: float, w: tuple[float, float]) -> bool:
    """Whether time `t` falls in the window `w = (start, end)`."""
    return w[0] <= t < w[1]


@dataclass
class Machine:
    """A machine as the planner sees it: what it can do, how wide its tool is, how fast it travels, when it will be
    free, and how much it has done.
    """
    name: str
    cls: str
    caps: list[str]
    width: float           # site units
    speed: float           # site units per minute
    busy_until: float = 0.0
    passes: dict[str, int] = field(default_factory=dict)
    busy_min: float = 0.0


@dataclass
class Pass:
    """An issued order. Arrays are sparse: flat cell indices plus values."""
    machine: str
    task: str
    op: str
    window: Window | None
    idx: NDArray[np.intp]
    dz_true: Grid          # change to true ground (cut/fill/finish; compaction is resolved at completion)
    dz_pred: Grid          # change the planner expects
    dloose_true: Grid
    dloose_pred: Grid


class Sim(Context):
    """Runs a checked program against a simulated site and answers the program's questions about it.

    It is three things at once: the *world* (true ground `z`, true soil behaviour), the *probe* (noisy surveys
    `meas`) and the *planner* (its prediction `pred`, the passes it issues). Keeping them in one class is what lets
    the tests compare what the program believes with what is true. The runtime's Controller subclasses it and
    replaces the world and probe halves with messages from a real or simulated site.
    """
    def __init__(self, model: Model, base_dir: str = ".", seed: int = 7, open_loop: bool = False,
                 soil: Soil | None = None, beliefs: Beliefs | None = None, events: Events | None = None,
                 config: PlannerConfig | None = None, dt: float = 0.25, max_minutes: float = 24 * 60,
                 log: Callable[[str], Any] = print, start_epoch: float = 1796108400.0):  # 2026-12-01 07:00 UTC
        """Build the site from the model: grid, design and existing ground, stockpiles, machines.

        `seed` fixes the random noise; `open_loop` runs with one survey and no feedback; `soil` is how the ground
        really behaves and `beliefs` what the planner assumes; `dt` is the planning cycle in minutes; `log`
        receives progress lines; `start_epoch` is the wall-clock time of minute 0, used only to stamp messages.
        """
        if len(model.probes) > 1:
            raise ValueError("the reference simulator models one probe; fusing several is on the roadmap")
        self.m = model
        self.rng = CounterRNG(seed)
        self.open_loop = open_loop
        self.soil, self.bel = soil or soil_of(model), beliefs or beliefs_of(model)
        self.ev, self.cfg = events or Events(), config or PlannerConfig()
        self.dt, self.max_minutes, self.log_fn, self.start_epoch = dt, max_minutes, log, start_epoch
        self.t = 0.0
        self.wire_out: IO[str] | None = None
        self.wire_seq = 0
        site = model.site
        self.site_name: str = site["name"]
        g = self.grid = SiteGrid(model, base_dir)
        self.unit, self.u, self.cell = g.unit, g.u, g.cell
        self.x0, self.y0, self.nx, self.ny, self.xs, self.ys, self.area = g.x0, g.y0, g.nx, g.ny, g.xs, g.ys, g.area
        x1, y1 = g.x1, g.y1
        self.design, self.z = g.design_and_existing()
        self.z_start = self.z.copy()
        zeros = lambda: np.zeros_like(self.z)  # noqa: E731
        self.loose = zeros()
        for name, zd in model.zones.items():
            if "polygon" not in (zd.get("area") or {}) and "where" not in (zd.get("area") or {}):
                raise ValueError(f"zone '{name}': the simulator supports polygon and 'where' areas")
        self.masks: dict[str, Mask | None] = g.masks
        self.stock: dict[str, float] = {}
        self.stock_xy: dict[str, tuple[float, float]] = {}
        self.stock_room: dict[str, float] = {}       # the most each may hold (its `capacity`), counted as `stock` is
        self.full: set[str] = set()                  # those already said to be full
        for name, sp in model.stockpiles.items():
            self.stock[name] = fill.holds(model, name, self.bel.swell) / self.u ** 3
            self.stock_room[name] = fill.room(model, name, self.bel.swell) / self.u ** 3
            poly = np.array(sp["area"]["polygon"]) if "polygon" in sp.get("area", {}) else np.array([[x1, y1]])
            cx, cy = poly.mean(0)
            self.stock_xy[name] = (float(cx), float(cy))
        self.machines: dict[str, Machine] = {}
        for name, md in model.machines.items():
            # The width it works: its blade, drum or bucket. (A loader's `bucket_width` was passed over, and a machine
            # that stated nothing else was taken to be 8 ft wide.)
            w = md.get("blade") or md.get("drum") or md.get("bucket_width") or md.get("width") or Quantity(8, "ft")
            sp = md.get("max_speed") or Quantity(3, "mph")
            self.machines[name] = Machine(name, md["class"], md["caps"], w.to(self.unit), sp.si * 60 / self.u)
        self.inflight: dict[str, Pass] = {}
        # Lanes of the tasks that run `along` a line, by (task, tool width), and where each machine's last lane
        # ended, so that its next one starts from the nearer end.
        self.lanes: dict[tuple[str, float], tuple[NDArray[np.intp], Grid, NDArray[np.intp]]] = {}
        self.lane_end: dict[str, tuple[float, float]] = {}
        # planner state
        self.meas: Grid = self.z.copy()
        self.prev_meas: Grid | None = None
        self.has_survey = False
        self.last_probe, self.last_rebase, self.last_dev = -1e9, -1e9, 0.0
        # When the latest survey was taken and when the latest pass landed. A survey taken before a pass landed
        # does not show that pass, so the prediction is never rebased on it.
        self.last_scan, self.last_land = -1e9, -1e9
        self.pred, self.p_loose = zeros(), zeros()
        self.plan_dz, self.plan_dloose = zeros(), zeros()   # in-flight changes the planner has committed to
        self.est_swell, self.est_keep = self.bel.swell, self.bel.keep
        self.touched_dep = np.zeros_like(self.z, bool)
        self.touched_comp = np.zeros_like(self.z, bool)
        self.touched_other = np.zeros_like(self.z, bool)
        self.loose_rolled_pred, self.dep_pred = zeros(), zeros()
        self.excl = np.zeros_like(self.z, bool)              # `mask` leaves these cells out of the zones to be worked
        self.excl = self._exclusion()
        self.no_room: dict[str, Mask] = {}           # per zone, the cells its tools have no room for (see `_by_hand`)
        # Fill the design needs and the program does not ask for becomes a task of its own (see fill.py); so do
        # stripping the topsoil and placing each layer of stone (see stages.py). Earthwork aims at the subgrade.
        sub = stages.subgrade(model, self.design, self.masks, self.unit)
        fill.imply(model, sub * self.u, self.z * self.u, self.masks, self.excl, self.area * self.u ** 2,
                   self.cfg.finish_step_m, self.log)
        self.stages = stages.imply(model, self.design, self.z, self.masks, self.unit, self.log, self.xs, self.ys,
                                   self.u)
        self.own_cells = self.stages.cells            # strip and pipe tasks: the cells each works, and its target
        self.final = self.stages.final               # the design, less paving and slabs laid by others
        self.placed: dict[str, float] = {}           # stone placed, by material, in placed cubic site units
        for name, t in model.tasks.items():
            if t.get("top_up") and not t.get("source"):      # finishing over added fill tops up from the stockpiles
                t["source"] = self.sources(name)
        self.short_note: tuple | None = None         # the fill shortage last reported
        # bookkeeping
        self.started: dict[str, float | None] = dict.fromkeys(model.tasks)
        self.done_at: dict[str, float | None] = dict.fromkeys(model.tasks)
        self.task_passes = dict.fromkeys(model.tasks, 0)
        self.active_rules = dict.fromkeys(model.rules, False)
        self.builtin_stale = False
        # The latest rule changes, for the report. Bounded: a condition hovering at its threshold can change often.
        self.rule_log: deque[tuple[float, str, bool]] = deque(maxlen=RULE_LOG_MAX)
        self.idle_note: tuple | None = None          # what the site was last reported to be waiting for
        # When the plan was last made anew, and how often it has been in all. Only the latest times are kept: a site
        # that replans with every survey would otherwise add one for every minute it runs.
        self.replans: deque[float] = deque(maxlen=REPLANS_MAX)
        self.replan_count = 0
        self.ledger = 0.0                # booked change of true ground volume, site units^3
        self.windrow = 0.0               # bank volume cut by finishing, or by a cut with nowhere to tip, not yet reused
        self.cut_bank = self.import_bank = self.export_bank = 0.0
        self.probe_count = self.order_seq = 0
        self.order_tag = ""                          # set by a live controller: makes its order ids its own
        self.design = self.target()                  # the surface the work aims at now (see stages.py)
        self.by_hand = self._by_hand()               # the ground that no machine has room to work
        for name, t in self.m.tasks.items():
            if t["op"] in UNPLANNED:
                # Said once, at the start: such a task got no pass and no word, and a run could wait on it to its end.
                self.log(f"NOT PLANNED: task {name} is an `op {t['op']}`, for which no passes are planned. It is done "
                         "when its `until` holds, by the work of other tasks or by hand")

    # -- setup -----------------------------------------------------------
    def _exclusion(self) -> Mask:
        """Cells no work may touch (exclusion zones grown by their buffers)."""
        return self.grid.exclusion(self.mask)

    # -- small helpers ---------------------------------------------------
    def log(self, msg: str) -> None:
        """Log a line stamped with the site time as [hours:minutes]; before the start of the job as [-hours:minutes]."""
        tenths = round(abs(self.t) * 10)                 # in tenths of a minute, so 59.96 does not print as 60.0
        h, mm = divmod(tenths, 600)
        self.log_fn(f"[{'-' if self.t < 0 and tenths else ''}{h:02d}:{mm / 10:04.1f}] {msg}")

    def order_id(self, task: str) -> str:
        """The id of the order numbered last: the task, the controller's own tag if it has one, and a running number
        ("strip_A-12", or "strip_A-wf2k1z-12" from a live controller).
        """
        return f"{task}-{self.order_tag}{self.order_seq}"

    def emit(self, topic: str, msg: dict) -> None:
        """Record a dirtlathe Wire message, if a wire log is being written (see `run`)."""
        if self.wire_out is not None:
            self.wire_out.write(json.dumps({"topic": topic, "payload": msg}) + "\n")

    def ts(self) -> float:
        """The current site time as seconds since 1970, for message timestamps."""
        return self.start_epoch + self.t * 60

    def seq(self) -> int:
        """The next message sequence number."""
        self.wire_seq += 1
        return self.wire_seq

    def mask(self, zone: str) -> Mask:
        """The cells of a zone right now. A zone defined by `area where ...` changes as the ground does.

        A zone to be worked is without the cells of an exclusion inside it, as in the surfaces `dirtlathe target`
        makes: nothing may touch those, so a condition on the zone that counted them could stay false for ever. Nor
        has it the ground beside an exclusion that its tools have no room for: that is left as it is, nothing is
        placed there, and a person is told of it (`_by_hand`)."""
        mk = self.grid.zone_mask(zone, self.checked_surface(), self.design)
        if zone in self.m.zones and self.m.zones[zone].get("role") != "exclusion":
            mk = mk & ~self.excl
            if zone in self.no_room:
                mk &= ~self.no_room[zone]
        return mk

    def _by_hand(self) -> list[dict[str, Any]]:
        """Find the ground that no machine can work, because an exclusion leaves less room there than the tool is wide,
        and say so: per patch its zone, the box that bounds it (site coordinates), its area and the tool that is too
        wide.

        Fill used to be placed in such a gap, where no roller could follow. The zone never reached its compaction and
        the job never ended; and loose fill that is merely left out of the count would pass for compacted ground. So a
        zone is without these cells from the start (`mask`): no machine cuts, fills or rolls them, no condition counts
        them, and the log and the report name them as work for a person. A task that runs `along` a line is not looked
        at: its lanes follow the line, not the grid.
        """
        if not self.excl.any():
            return []
        wide: dict[str, tuple[float, str]] = {}          # per zone the widest tool that has to pass over all of it
        for name, t in self.m.tasks.items():
            if t["op"] not in ("cut", "trench", "compact", "finish") or not t.get("zone") or t.get("along"):
                continue
            # Of the machines that may do the task the narrowest gets furthest.
            fit = [m.width for m in self.machines.values() if self.fits(m, name)]
            if fit:
                wide[t["zone"]] = max(wide.get(t["zone"], (0.0, "")), (min(fit), name))
        out: list[dict[str, Any]] = []
        for zone, (width, name) in wide.items():
            tight = ~self.excl & ~_room(self.excl, max(1, round(width / self.cell)))
            fixed = self.masks.get(zone)
            left = tight if fixed is None else tight & fixed     # an `area where ...` may come to any of them
            if not left.any():
                continue
            self.no_room[zone] = tight
            for w, cells in _patches(left):
                box = [[round(float(v), 2) for v in p] for p in (self._window_poly(w)[0], self._window_poly(w)[2])]
                area = round(cells * self.area, 1)
                out.append({"zone": zone, "from": box[0], "to": box[1], "area": area, "task": name,
                            "tool": round(width, 2)})
                self.log(f"BY HAND: {area:g} {self.unit}2 of zone {zone} between ({box[0][0]:g}, {box[0][1]:g}) and "
                         f"({box[1][0]:g}, {box[1][1]:g}): an exclusion leaves less room than {name} needs "
                         f"({width:g} {self.unit}). It is left out of the zone and not counted: "
                         "cut, fill and compact it by hand")
        return out

    # -- surfaces --------------------------------------------------------
    def plan_view(self) -> Grid:
        """Finished surface the planner expects once in-flight passes land and loose fill is rolled."""
        return self.pred + self.plan_dz - (self.p_loose + self.plan_dloose) * (1 - self.est_keep)

    def checked_surface(self) -> Grid:
        """Surface the program's conditions are evaluated on: measured, or (open loop) predicted."""
        if self.open_loop:
            return self.pred - self.p_loose * (1 - self.est_keep)
        return self.meas

    # -- Context interface (SI units) -----------------------------------
    def residual(self, zone: str) -> Grid:
        """Height above design (+) or below (-) of every cell of the zone, in metres, as the program sees it."""
        return (self.checked_surface() - self.design)[self.mask(zone)] * self.u

    def tolerance(self, zone: str) -> float:
        """The zone's ± finish tolerance in metres (0.1 ft unless the program says otherwise). A stockpile, which the
        conditions may name as they may a zone, has none of its own and gets the 0.1 ft: `in_tolerance(sp1)` passed
        the check and then ended the run here, with a KeyError."""
        tol = self.m.zones.get(zone, {}).get("tolerance") or Quantity(0.1, "ft")
        return float(tol.si)

    def volume_remaining(self, zone: str) -> float:
        """Volume still to cut or fill in the zone, in cubic metres: the sum of |residual| over its cells."""
        r = (self.checked_surface() - self.design)[self.mask(zone)]
        return float(np.abs(r).sum() * self.area) * self.u ** 3

    def reached(self, task: str) -> bool:
        """Whether a strip or pipe task's cells are at its target (see stages.py): a cut or trench when 95 % of
        them are no more than 1.5 x the tolerance above it, a placing task when 95 % are no more than that under it.
        The tolerance is the zone's, or 0.1 ft for a pipe's trench. Cells the survey has no height for (a hole in a
        scan), or that lie in an exclusion or in a gap too narrow for the tool, are left out; a task none of whose cells
        were measured is not reached."""
        cells, height = self.own_cells[task]
        t = self.m.tasks[task]
        tol = 1.5 * (self.tolerance(t["zone"]) if t.get("zone") else 0.1 * FT)
        shut = self.no_room.get(t.get("zone") or "", self.excl) | self.excl
        r = (self.checked_surface() - height)[cells & ~shut] * self.u
        if r.size == 0:                      # the task has no cells of its own: nothing to wait for
            return True
        r = r[np.isfinite(r)]
        if r.size == 0:                      # not one of its cells measured: unknown, so not yet
            return False
        return bool(percentile(r, 95) <= tol + 1e-12 if t["op"] in ("cut", "trench")
                    else percentile(r, 5) >= -tol - 1e-12)

    def task_mask(self, name: str) -> Mask:
        """The cells a task works: its own (a strip or pipe task), or its zone's, or none."""
        t = self.m.tasks[name]
        if name in self.own_cells:
            return self.own_cells[name][0]
        return self.mask(t["zone"]) if t.get("zone") else np.zeros((self.ny, self.nx), bool)

    def compaction(self, zone: str) -> float:
        """How compacted the zone is, 0 to 1."""
        # Stand-in for an intelligent-compaction roller's coverage map: the zone's target once every loose lift in the
        # zone has been rolled, falling to 10 points under it with unrolled area. It says where the roller has been,
        # not what density it left: that takes a test (`dirtlathe density`).
        # It used to run from 85 to 95 % whatever the zone asked for. One at 98 % was never done, and one at 90 % was
        # called done with half of it still loose, and could then not be finished.
        mk = self.mask(zone)
        if self.open_loop:
            frac = float((self.p_loose[mk] > 1e-9).mean()) if mk.any() else 0.0
        else:
            frac = float((self.loose[mk] > 1e-9).mean()) if mk.any() else 0.0
        return self.density_target(zone) - UNROLLED * frac

    def density_target(self, zone: str) -> float:
        """The compaction the zone asks for, 0 to 1: 95 % if it states none."""
        q = self.m.zones.get(zone, {}).get("compaction")
        return float(q.si) if q is not None else 0.95

    def age(self, probe: str) -> float:
        """Seconds since the last survey (0 in open loop, which never looks again)."""
        return 0.0 if self.open_loop else (self.t - self.last_probe) * 60.0

    def proximity(self, a: str, b: str) -> float:
        """Distance in metres between people and machines."""
        # Passes land whole here: no machine has a position between them, so none is ever near another one.
        if not {"person", "vehicle"} & {a, b}:
            return float("inf")
        # Scripted: the only people on site are the event's visitor.
        return self.ev.person_distance_m if in_window(self.t, self.ev.person) else float("inf")

    def weather(self, kind: str) -> float:
        """Rain rate in metres per second during the scripted shower, otherwise 0."""
        return self.ev.rain_m_per_s if kind == "rain" and in_window(self.t, self.ev.rain) else 0.0

    def progress(self, task: str) -> float:
        """1 once the task is done, otherwise 0 (the reference planner does not estimate part-way progress)."""
        return 1.0 if self.done_at[task] is not None else 0.0

    def done(self, task: str) -> bool:
        """Whether the task's `until` condition has held."""
        return self.done_at[task] is not None

    def deviation(self) -> float:
        """How far the last survey was from the planner's prediction (95th percentile over the cells worked since the
        survey before), in metres. Large values mean the soil is not behaving as assumed.
        """
        return self.last_dev * self.u

    def elapsed(self) -> float:
        """Seconds since the job started."""
        return self.t * 60.0

    # -- surveys and replanning -----------------------------------------
    def probe(self) -> None:
        """Take a survey if one is due: the true ground plus the probe's measurement noise. Skipped during the
        scripted outage, and after the first survey in open loop.
        """
        if not self.m.probes:
            return
        p = next(iter(self.m.probes.values()))
        if self.has_survey and (self.open_loop or in_window(self.t, self.ev.probe_outage)
                                or self.t - self.last_probe < p["rate"].to("min") - 1e-9):
            return
        # A survey is the true ground plus independent noise in every cell.
        sigma = p["accuracy"].to(self.unit) / 2   # accuracy is read as a 2-sigma (95 %) bound
        meas = self.z + self.rng.normal(0, sigma, self.z.shape)
        self.emit(wire.topic(self.site_name, None, "terrain"),
                  wire.terrain(self.site_name, p["name"], self.seq(), (self.x0, self.y0), self.cell,
                               (self.ny, self.nx), sigma=sigma, ts=self.ts()))
        self.ingest_survey(meas, p["name"])

    def ingest_survey(self, meas: Grid, probe: str, taken: float | None = None) -> None:
        """A new measured surface: compare it with the prediction and replan if the program says so. `taken` is
        the site time the survey was made, if that was earlier than now."""
        self.prev_meas = self.meas if self.has_survey else None
        self.meas = meas
        self.last_probe, self.probe_count = self.t, self.probe_count + 1
        self.last_scan = self.t if taken is None else taken
        if not self.has_survey:
            self.has_survey = True
            self.pred[:] = self.meas
            self.log(f"{probe}: first survey, {self.nx}x{self.ny} cells at {self.cell:g} {self.unit}")
            return
        touched = self.touched_dep | self.touched_comp | self.touched_other
        # How far the ground has strayed from the prediction where work was done, leaving out unmeasured cells.
        dev = np.abs(self.meas - self.pred)[touched]
        dev = dev[np.isfinite(dev)]
        self.last_dev = percentile(dev, 95) if dev.size else 0.0
        if any(evaluate(r["when"], self) for r in self.m.replans.values()):
            self.replan()
        for a in (self.touched_dep, self.touched_comp, self.touched_other):
            a[:] = False
        self.loose_rolled_pred[:] = 0
        self.dep_pred[:] = 0

    def replan(self, reason: str | None = None) -> None:
        """Rebase the prediction on the latest survey; on a drift replan also re-estimate soil factors
        from cells that saw exactly one kind of work since the previous survey."""
        notes = []
        if reason is None and self.prev_meas is not None:
            n_min = self.cfg.min_calibration_cells
            # Only cells both surveys measured: one hole in a scan made the sum, and with it the soil factor and every
            # plan after it, not-a-number.
            change = self.meas - self.prev_meas
            seen = np.isfinite(change)
            # Swell is learned where fill was placed and nothing else happened: the ground rose by (loose volume
            # placed), so measured rise over expected rise corrects the estimate.
            only_dep = self.touched_dep & ~self.touched_comp & ~self.touched_other & seen
            expected = self.dep_pred[only_dep].sum()
            if only_dep.sum() > n_min and expected > 1e-9:
                rise = change[only_dep].sum()
                self.est_swell = float(np.clip(self.est_swell * rise / expected, 0.9, 1.8))
                notes.append(f"swell now {self.est_swell:.2f}")
            # Compaction is learned the same way, where rolling was the only work: the drop over the loose thickness
            # rolled.
            only_comp = self.touched_comp & ~self.touched_dep & ~self.touched_other & seen
            rolled = self.loose_rolled_pred[only_comp].sum()
            if only_comp.sum() > n_min and rolled > 1e-9:
                drop = -change[only_comp].sum()
                self.est_keep = float(np.clip(1 - drop / rolled, 0.5, 1.0))
                notes.append(f"compaction keep now {self.est_keep:.2f}")
        self.pred[:] = self.meas
        self.last_rebase = self.last_probe
        self.replans.append(self.t)
        self.replan_count += 1
        why = reason or f"measured vs predicted p95 {self.last_dev:.2f} {self.unit}"
        self.log(f"replan #{self.replan_count}: {why}" + (f"; {', '.join(notes)}" if notes else ""))

    # -- rules -----------------------------------------------------------
    def apply_rules(self) -> dict[str, Any]:
        """Evaluate every rule and return what they demand this cycle.

        The result has `stop` (everything halts, passes in flight included), `hold` (no new orders), `paused` (task
        names that get no new passes) and `slow` (a speed limit). A rule turning on or off is logged and, for stop
        and hold, sent to the machines it targets.
        """
        eff: dict[str, Any] = {"stop": False, "hold": False, "paused": set(), "slow": None}
        # Built-in hold (spec, Safety model): stale probe data blocks new orders, rule or no rule.
        stale = any(self.age(n) > p["stale_after"].si for n, p in self.m.probes.items())
        if stale != self.builtin_stale:
            self.builtin_stale = stale
            self.log("built-in hold: probe data is stale" if stale else "built-in hold cleared: probe data fresh")
        eff["hold"] = stale
        for name, r in self.m.rules.items():
            act = r["do"]
            # A rule that restricts work and cannot be worked out (0 / 0, a reading that is not a number) holds: it
            # protects nobody by keeping quiet. A rule that lets work go on again does not act on a guess.
            on = bool(evaluate(r["when"], self, unknown=act["verb"] != "resume"))
            # Messages to machines go out only when a rule changes state (becomes active, or clears): a rule that
            # stays active for an hour sends one stop, not one per planning step. What the planner itself must not
            # do while the rule holds is in `eff`, rebuilt every step.
            if on != self.active_rules[name]:
                self.active_rules[name] = on
                self.rule_log.append((self.t, name, on))
                self.log(f"rule {name}: {'ACTIVE -> ' + act['verb'] if on else 'cleared'}")
                if act["verb"] in ("stop", "hold"):
                    for mn in self.targets(act.get("target")):
                        self.rule_action(mn, act["verb"] if on else "resume", name)
            if not on:
                continue
            tgt = act.get("target") or {}
            # Several rules can be active at once; their effects add up, and the strictest wins: stop over hold
            # over pause, and of two speed limits the lower.
            if act["verb"] == "stop":
                eff["stop"] = True
            elif act["verb"] == "hold" or (act["verb"] == "pause" and tgt.get("all")):
                eff["hold"] = True
            elif act["verb"] == "pause":
                eff["paused"].update([tgt["task"]] if tgt.get("task") else tgt.get("names", []))
            elif act["verb"] == "slow" and act.get("speed") is not None and (
                    eff["slow"] is None or act["speed"].si < eff["slow"].si):
                eff["slow"] = act["speed"]
        return eff

    def rule_action(self, machine: str, verb: str, rule: str) -> None:
        """Send a machine what a rule asks of it: a stop or a hold, and a resume when the rule clears."""
        self.emit(wire.topic(self.site_name, machine, "instantAction"),
                  wire.instant_action(self.site_name, machine, self.seq(), verb, rule, ts=self.ts(), auto=True))

    def targets(self, tgt: dict | None) -> list[str]:
        """The machine names an action's target stands for: all of them, one class, or those listed."""
        tgt = tgt or {}
        if tgt.get("all"):
            return list(self.machines)
        if tgt.get("class"):
            return [n for n, m in self.machines.items() if m.cls == tgt["class"]]
        return [n for n in tgt.get("names", []) if n in self.machines]

    # -- tasks -----------------------------------------------------------
    def eligible(self, name: str, paused: set[str]) -> bool:
        """Whether a task may be given work now: not done, not paused, and everything it comes `after` has started or
        finished as required.
        """
        if self.done_at[name] is not None or name in paused:
            return False
        for dep in self.m.tasks[name].get("after", []):
            ref = self.done_at if dep["when"] == "done" else self.started
            if ref[dep["task"]] is None:
                return False
        return True

    def fits(self, m: Machine, name: str) -> bool:
        """Whether a machine may do a task: it is the one named, or of the class named, or has the capability the
        operation needs.
        """
        by = self.m.tasks[name].get("by") or {}
        if by.get("machine"):
            return bool(by["machine"] == m.name)
        if by.get("class"):
            return bool(by["class"] == m.cls)
        return (by.get("cap") or OP_CAP.get(self.m.tasks[name]["op"])) in m.caps

    def target(self) -> Grid:
        """The surface the work aims at now: topsoil off, then the subgrade, then each layer as it may start."""
        return self.stages.target(self.done_at, lambda n: self.eligible(n, set()))

    def sources(self, name: str) -> list[str]:
        """The stockpiles a fill or layer task loads at, in the order to try them (see `fill.sources`): only those
        holding what the task may place (`fill.fits`)."""
        t = self.m.tasks[name]
        cells = np.flatnonzero(self.task_mask(name))
        centre = self._centre(cells) if cells.size else (self.x0, self.y0)
        return fill.sources(t, self.stock_xy, centre, lambda s: fill.fits(self.m, t, s))

    def fill_short(self) -> dict[str, dict[str, float]]:
        """For each fill task that may run now, and each task that places stone from a stockpile, whose stockpiles
        hold less than its zone still needs: the volume `need`ed, what its stockpiles `hold` and how much is `short`,
        in cubic metres (bank volume for soil, placed volume for stone).

        The need is worked out from the surface the program's conditions see and the soil factors as estimated so
        far, so it moves a little from survey to survey. Stockpiles shared by two tasks are counted for both.
        """
        out: dict[str, dict[str, float]] = {}
        m3 = self.u ** 3
        for name, t in self.m.tasks.items():
            if t["op"] not in (*fill.FILLS, "place") or not self.eligible(name, set()):
                continue
            if t["op"] == "place" and getattr(find(t["material"]), "supplied", False):
                continue                                 # from the plant or the supplier: no stockpile to run out
            low = np.clip(self.design - self.checked_surface(), 0, None)[self.task_mask(name) & ~self.excl]
            # Stone is counted as placed, soil as bank volume, which swells when dug and shrinks when rolled.
            per = 1.0 if t["op"] == "place" else max(self.est_swell * self.est_keep, 1e-3)
            need = float(low.sum() * self.area) / per
            hold = sum(self.stock.get(s, 0.0) for s in self.sources(name))
            if need - hold > fill.SHORT_M3 / m3:
                out[name] = {"need": round(need * m3, 2), "hold": round(hold * m3, 2),
                             "short": round((need - hold) * m3, 2)}
        return out

    def deliver(self, stockpile: str, volume: float, total: bool = False, loose: bool = False,
                mass: bool = False) -> bool:
        """Book material tipped at a stockpile: `volume` cubic metres more, or, with `total`, `volume` as all it now
        holds. With `loose` the volume is as it lies in the truck or the pile; with `mass` it is kilograms, as
        weighed at the quarry. Either is brought to the stockpile's count (`fill.counted`): bank volume for soil,
        with the swell estimated so far, and placed volume for stone. Returns False for a stockpile the program
        does not declare, and for soil by weight with no density.
        """
        if stockpile not in self.stock or not np.isfinite(volume) or volume < 0:
            return False
        try:
            v = fill.counted(self.m, stockpile, volume, "mass" if mass else "loose" if loose else "bank",
                             self.est_swell) / self.u ** 3
        except ValueError as e:
            self.log(str(e))
            return False
        self.stock[stockpile] = v if total else self.stock[stockpile] + v
        self.short_note = None
        yd3 = (3 * FT / self.u) ** 3
        how = "placed" if fill.is_stone(self.m, stockpile) else "bank"
        self.log(f"stockpile {stockpile}: {'now holds' if total else 'delivered'} {v / yd3:.1f} yd3 ({how})"
                 + ("" if total else f"; holds {self.stock[stockpile] / yd3:.1f} yd3"))
        return True

    def check_done(self) -> None:
        """A task is done once it is eligible to run and its `until` holds, even if it never ran."""
        if not self.has_survey:
            return
        for name, t in self.m.tasks.items():
            if self.done_at[name] is None and any(p.task == name for p in self.inflight.values()):
                continue  # never close a task with work still landing
            ready = self.started[name] is not None or self.eligible(name, set())
            if self.done_at[name] is None and ready and evaluate(t["until"], self):
                self.done_at[name] = self.t
                self.log(f"task {name} DONE after {self.task_passes[name]} passes")
                self.design = self.target()          # the next stage of the ground, if this ends one

    # -- planning one pass -----------------------------------------------
    def _windows(self, mk: Mask, width: float, seg: float) -> list[Window]:
        """Candidate work windows over a zone: strips one tool-width wide and one push long, stepped half a push at a
        time along the strip so the best spot is not missed.
        """
        wr, wc = max(1, round(width / self.cell)), max(1, round(seg / self.cell))
        rows, cols = np.flatnonzero(mk.any(1)), np.flatnonzero(mk.any(0))
        if rows.size == 0:
            return []
        return [(slice(r, min(r + wr, self.ny)), slice(c, min(c + wc, self.nx)))
                for r in range(rows[0], rows[-1] + 1, wr)
                for c in range(cols[0], cols[-1] + 1, max(1, wc // 2))]

    def _best_window(self, score: Grid, mk: Mask, width: float, seg: float) -> Window | None:
        """Highest-scoring free window: not reserved by an in-flight pass and clear of exclusions. Where none of the
        usual windows is free but work is left, one is fitted in beside an exclusion (`_beside`)."""
        busy = [p.window for p in self.inflight.values() if p.window is not None]
        best, best_s, met = None, 0.0, False
        for w in self._windows(mk, width, seg):
            if self.excl[w].any():
                met = True
                continue
            if any(_overlap(w, b) for b in busy):
                continue
            s = float((score[w] * mk[w]).sum())
            if s > best_s:
                best, best_s = w, s
        return self._beside(score * mk, mk, width, seg, busy) if best is None and met else best

    def _beside(self, work: Grid, mk: Mask, width: float, seg: float, busy: list[Window]) -> Window | None:
        """The best window right up against an exclusion, for work that the usual windows cannot reach.

        Those lie in fixed strips, and one that any exclusion touches is not used at all. A roller's window is as
        long as the zone, so a small exclusion inside a zone left the whole width of the site unrolled beside it,
        and a cut left a rim: the task never ended. Here a strip may start at any row, and between exclusions it is
        as long as there is room for. It is never narrower than the tool, nor shorter than the tool is wide: the
        machine drives a window along its longer side, and in a shorter one its blade or drum would hang over into
        the exclusion. So ground in a gap narrower than the tool stays as it is.
        """
        wr, wc = max(1, round(width / self.cell)), max(1, round(seg / self.cell))
        rows, cols = np.flatnonzero(mk.any(1)), np.flatnonzero(mk.any(0))
        shut = self.excl.copy()
        for taken in busy:
            shut[taken] = True
        first, last = max(0, int(rows[0]) - wr + 1), min(int(rows[-1]), self.ny - wr)
        c0, c1 = max(0, int(cols[0]) - wr + 1), min(int(cols[-1]) + wr, self.nx)
        best, best_s = None, 1e-9
        for r in range(first, last + 1):
            across = np.cumsum(np.concatenate(([0.0], work[r:r + wr, c0:c1].sum(0))))
            if across[-1] <= best_s:
                continue                                         # not even the whole strip would be better
            # Where the strip runs into shut ground, with an end added on both sides: the free runs lie between.
            ends = np.concatenate(([-1], np.flatnonzero(shut[r:r + wr, c0:c1].any(0)), [c1 - c0]))
            for a, b in pairwise(ends):
                room = int(b - a - 1)
                n = min(wc, room)
                if room < min(wr, wc):
                    continue
                got = across[a + 1 + n:b + 1] - across[a + 1:b + 1 - n]
                k = int(np.argmax(got))
                if got[k] > best_s:
                    lo = int(c0 + a + 1 + k)
                    best, best_s = (slice(r, r + wr), slice(lo, lo + n)), float(got[k])
        return best

    def _lane_cells(self, name: str, width: float) -> tuple[NDArray[np.intp], Grid, NDArray[np.intp]]:
        """The grid in the coordinates of a task's `along` line, for a tool `width` wide: every cell, sorted by
        lane and then by station, with each cell's station and lane number.

        Lane 0 is centred on the line and lane k is centred k tool-widths to its left, so the lanes tile the
        ground on both sides without overlap. All cells are kept, not only those of the task's zone: a zone given
        by `area where ...` moves with the ground, and a lane must be clear of exclusions over all of it. Worked
        out once per task and width, because the line does not move.
        """
        key = (name, round(width, 6))
        if key not in self.lanes:
            gx, gy = np.meshgrid(self.xs, self.ys)
            s, off = line.project(self.m.tasks[name]["along"], gx.ravel(), gy.ravel())
            lane = np.floor(off / width + 0.5).astype(np.intp)
            order = np.lexsort((s, lane))
            self.lanes[key] = (order, s[order], lane[order])
        return self.lanes[key]

    def _best_lane(self, score: Grid, mk: Mask, name: str, m: Machine,
                   seg: float) -> tuple[NDArray[np.intp], Window, list[tuple[float, float]]] | None:
        """For a task that runs `along` a line: the best free piece of a lane, one push long. Returns its cells, the
        block of the grid that bounds them, and the line to drive, or None if no piece has work in it.

        Candidates start at the first station of each lane that has work and step half a push at a time, as the
        rectangular windows do. The best is the one with the most work for the distance driven: its score over its
        length plus the distance to it from where this machine's last lane ended. So a machine works its way along
        the line and comes back along it, in place of crossing the site for a slightly better piece. The path is
        the task's line moved sideways to the middle of the lane. A piece stops short of an exclusion that lies
        across its lane, or starts beyond it.
        """
        cells, s, lane = self._lane_cells(name, m.width)
        along = self.m.tasks[name]["along"]
        sc = (score * mk).ravel()[cells]
        total = np.concatenate(([0.0], np.cumsum(sc)))
        shut = self.excl.ravel()[cells]
        edges = [0, *(np.flatnonzero(np.diff(lane)) + 1).tolist(), len(cells)]
        last = self.lane_end.get(m.name)
        at = [float(v[0]) for v in line.project(along, np.array([last[0]]), np.array([last[1]]))] if last else None
        cands: list[tuple[float, float, int, int]] = []          # work per distance, start, the lane's cells
        for a, b in pairwise(edges):
            live = np.flatnonzero(sc[a:b] > 0)
            if not live.size:
                continue
            starts = np.arange(s[a + live[0]], s[a + live[-1]] + 1e-9, max(seg / 2, self.cell))
            lo = a + np.searchsorted(s[a:b], starts, "left")
            hi = a + np.searchsorted(s[a:b], starts + seg, "left")
            # The distance to the nearer end of the piece, measured along the line and across it.
            away = 0.0 if at is None else np.minimum(np.abs(starts - at[0]), np.abs(starts + seg - at[0])) + abs(
                float(lane[a]) * m.width - at[1])
            cands += zip(((total[hi] - total[lo]) / (seg + away)).tolist(), starts.tolist(), [a] * len(starts),
                         [b] * len(starts), strict=True)
        busy = [p.window for p in self.inflight.values() if p.window is not None]
        for got, s0, a, b in sorted(cands, key=lambda c: -c[0]):
            if got <= 0:
                break
            clear = _clear(s0, s0 + seg, s[a:b][shut[a:b]], self.cell)
            if clear is None:
                continue
            c0, c1 = (a + int(np.searchsorted(s[a:b], v, "left")) for v in clear)
            idx = cells[c0:c1]
            if total[c1] - total[c0] <= 0:
                continue                                         # what was worth doing lay behind the exclusion
            j, i = np.divmod(idx, self.nx)
            w = (slice(int(j.min()), int(j.max()) + 1), slice(int(i.min()), int(i.max()) + 1))
            if any(_overlap(w, bw) for bw in busy):
                continue
            return idx, w, line.piece(along, clear[0], clear[1], float(lane[a]) * m.width)
        return None

    def _work_cells(self, score: Grid, mk: Mask, name: str, m: Machine,
                    seg: float) -> tuple[NDArray[np.intp], Window, list[tuple[float, float]] | None] | None:
        """Where the next cut or finishing pass of a task goes: the best lane along the task's line if it has
        one, otherwise the best rectangular window. Returns the cells, the block of the grid that bounds them, and
        the line to drive (None for a window: the machine runs down its middle)."""
        if self.m.tasks[name].get("along"):
            return self._best_lane(score, mk, name, m, seg)
        w = self._best_window(score, mk, m.width, seg)
        return None if w is None else (self._window_idx(w), w, None)

    def _place(self, zone: str | Mask, lift: float, loose_pred: float,
               stays: float | None = None) -> tuple[NDArray[np.intp], Grid]:
        """Choose cells of a zone (or of a mask) for `loose_pred` of loose material: lowest planned cells first, at
        most one lift. `stays` is what rolling leaves of it (the estimate for soil unless given; 1 for stone, which
        is placed as it stays)."""
        mk = (self.mask(zone) if isinstance(zone, str) else zone) & ~self.excl
        need = np.clip((self.design - self.plan_view()) / max(self.est_keep if stays is None else stays, 1e-3), 0,
                       lift)
        flat = np.where(mk, need, 0).ravel()
        order = np.argsort(-flat, kind="stable")
        cum = np.cumsum(flat[order]) * self.area
        k = int(np.searchsorted(cum, loose_pred))
        idx = order[:k + 1] if k < flat.size else order
        amt = flat[idx].copy()
        if k < flat.size:
            amt[-1] = max(0.0, (loose_pred - (cum[k - 1] if k > 0 else 0.0)) / self.area)
            amt[-1] = min(amt[-1], flat[idx[-1]])
        keep = amt > 0
        return idx[keep], amt[keep]

    def _zone_lift(self, zone: str) -> float:
        """The thickness of one layer of fill in a zone, in site units (8 inches unless the program says otherwise)."""
        return float((self.m.zones[zone].get("lift") or Quantity(8, "in")).to(self.unit))

    def plan_pass(self, m: Machine, name: str, speed_cap: Quantity | None) -> bool:
        """Plan one pass of a task for a machine and issue it. Returns False when there is nothing useful to do.

        What a pass is depends on the operation:

        - cut: shave the highest remaining strip, at most `max_cut` deep, and place the spoil in the task's
          destinations in order (a fill zone, lowest cells first, or a stockpile).
        - fill / spread: bring one load from a stockpile and spread it one lift thick where the zone is lowest.
        - compact: roll a strip where loose fill has landed.
        - finish: trim a strip toward design by a small step, cutting the highs and filling the lows.

        Each pass is planned twice over: what the planner *expects* (using its estimated soil factors) and what
        will *truly* happen (using the real ones, plus blade error). The difference is what the next survey
        reveals.
        """
        t = self.m.tasks[name]
        op, zone = t["op"], t.get("zone")
        mk = self.mask(zone) if zone else np.zeros((self.ny, self.nx), bool)
        if name in self.own_cells:                   # a strip or pipe task works only its own cells
            mk = self.own_cells[name][0] & (mk if zone else True)
        tol = self.m.zones[zone]["tolerance"].to(self.unit) if zone else 0.1 * FT / self.u
        res = self.plan_view() - self.design
        seg = self.cfg.segment_m / self.u
        thr = tol * self.cfg.work_fraction
        speed = min(m.speed, speed_cap.si * 60 / self.u) if speed_cap is not None else m.speed
        limits: dict[str, Any] = {}
        deposit_msg: dict[str, Any] | None = None
        dist = 0.0
        w: Window | None = None
        path: list[tuple[float, float]] | None = None
        parts: list[tuple[NDArray[np.intp], Grid, Grid, Grid, Grid]] = []   # idx, dz_t, dz_p, dl_t, dl_p
        if op in ("cut", "trench"):
            found = self._work_cells(np.where(res > thr, res, 0), mk, name, m, seg)
            if found is None:
                return False
            widx, w, path = found
            max_cut = t["max_cut"].to(self.unit) if t.get("max_cut") else 0.5 * FT / self.u
            r = res.ravel()[widx]
            sub = np.where(mk.ravel()[widx] & (r > thr), np.clip(r, 0, max_cut), 0)
            # What the blade really takes: the planned depth with a random relative error per cell.
            d_true = sub * np.clip(1 + self.rng.normal(0, self.soil.cut_error, sub.shape), 0, None)
            parts.append((widx, -d_true, -sub, np.zeros(widx.size), np.zeros(widx.size)))
            bank_pred, bank_true = sub.sum() * self.area, d_true.sum() * self.area
            self.cut_bank += bank_true
            # Dug soil takes more room than it did in the ground. The planner expects `est_swell` times the bank
            # volume; the truth is the real swell of what was really cut. `scale` converts planned loose amounts to
            # true ones.
            loose_pred, scale = bank_pred * self.est_swell, (bank_true * self.soil.swell) / max(
                bank_pred * self.est_swell, 1e-12)
            centre: tuple[float, float] | None = None
            planned_loose = loose_pred
            placed: list[tuple[NDArray[np.intp], Grid]] = []
            for dest in t.get("spoil") or []:
                if loose_pred <= 1e-12:
                    break
                if dest in self.m.zones:
                    idx, amt = self._place(dest, self._zone_lift(dest), loose_pred)
                    if idx.size:
                        parts.append((idx, amt * scale, amt, amt * scale, amt))
                        loose_pred -= amt.sum() * self.area
                        centre = centre or self._centre(idx)
                        placed.append((idx, amt))
                        deposit_msg = deposit_msg or {"zone": dest, "lift": round(self._zone_lift(dest) * self.u, 4)}
                elif dest in self.stock:
                    # No more than the pile has room for (its `capacity`, which used to be read and never kept to).
                    # What does not fit goes on to the next place the task names, or stays on the cut.
                    back = loose_pred * scale / self.soil.swell
                    fits = min(back, max(self.stock_room[dest] - self.stock[dest], 0.0))
                    if fits < back - 1e-9 and dest not in self.full:
                        self.full.add(dest)
                        self.log(f"stockpile {dest} is full (its capacity): what does not fit goes to the next place "
                                 f"task {name} names, or stays where it was cut")
                    if fits <= 1e-12:
                        continue
                    self.stock[dest] += fits
                    self.export_bank += fits
                    centre = centre or self.stock_xy[dest]
                    if deposit_msg is None:
                        deposit_msg = {"stockpile": dest}
                    else:
                        deposit_msg["overflow"] = dest
                    loose_pred *= 1 - fits / back
            if loose_pred > 1e-12:   # nowhere left to put it: leave it on the cut as a windrow
                self.windrow += loose_pred * scale / self.soil.swell
            if placed and deposit_msg is not None:
                deposit_msg.update(self._pattern(np.concatenate([p[0] for p in placed]),
                                                 np.concatenate([p[1] for p in placed])))
                deposit_msg["planned"] = round(planned_loose * self.u ** 3, 4)
            if centre is not None:
                dist = 2 * float(np.hypot(centre[0] - self.xs[w[1]].mean(), centre[1] - self.ys[w[0]].mean()))
            limits["maxCut"] = round(max_cut * self.u, 4)
        elif op in ("fill", "spread"):
            lift = (t.get("lift") or Quantity(self._zone_lift(zone), self.unit)).to(self.unit)
            # Nothing worth a pass left: less than a tenth of a load. A load is half a foot deep over the width and
            # length of one push. (Both stood here as bare numbers of the site's unit, 0.5 and 0.05: on a site in
            # metres a load was 3.28 times what it is on one in feet.)
            deep = 0.5 * FT / self.u
            if (np.clip(self.design - self.plan_view(), 0, None) * mk).sum() * self.area < 0.1 * deep * m.width * seg:
                return False
            src = next((s for s in self.sources(name) if self.stock.get(s, 0) > 0), None)
            if src is None:
                return False
            # One load: what the machine carries per trip, in bank (in-the-ground) volume.
            load_bank = min(self.stock[src], deep * m.width * seg / self.est_swell)
            idx, amt = self._place(zone, lift, load_bank * self.est_swell)
            if not idx.size:
                return False
            used_bank = amt.sum() * self.area / self.est_swell
            self.stock[src] -= used_bank
            self.import_bank += used_bank
            scale = self.soil.swell / self.est_swell
            parts.append((idx, amt * scale, amt, amt * scale, amt))
            sx, sy = self.stock_xy[src]
            cx, cy = self._centre(idx)
            dist = 2 * float(np.hypot(cx - sx, cy - sy))
            limits["lift"] = round(lift * self.u, 4)
            deposit_msg = {"zone": zone, "lift": round(lift * self.u, 4), "source": src,
                           "bank": round(used_bank * self.u ** 3, 4), **self._pattern(idx, amt)}
        elif op == "place":
            # A layer of stone, one lift a pass from a pile of its material. Stone is a manufactured product of known
            # density, so it is placed as it will stay (spread and rolled in the same pass for dense-graded base,
            # set in place for riprap), with a small error in thickness; the soil's uncertainty does not apply.
            mat = find(t["material"])
            assert mat is not None
            thick = t["thickness"].to(self.unit)
            lift = min(thick, mat.max_lift / self.u) if mat.max_lift else thick
            # Nothing worth a pass left: less than a twentieth of a load one lift (at most half a foot) thick.
            if (np.clip(self.design - self.plan_view(), 0, None) * mk).sum() * self.area < 0.05 * m.width * seg * min(
                    lift, 0.5 * FT / self.u):
                return False
            # Pipe and flowable fill come straight from the supplier's truck; anything else from a pile of it.
            src = None if mat.supplied else next((s for s in self.sources(name) if self.stock.get(s, 0) > 0), None)
            if src is None and not mat.supplied:
                return False
            per = mat.shrink if mat.kind == "soil" else 1.0
            deep = 0.5 * FT / self.u                      # a load: half a foot over one push, as for earth above
            load = deep * m.width * seg if src is None else min(self.stock[src] * per, deep * m.width * seg)
            idx, amt = self._place(mk, lift, load, stays=1.0)
            if not idx.size:
                return False
            # A layer of soil is drawn from its pile's bank volume, rolled to its shrink; topsoil and stone are counted
            # as they are laid.
            if src is not None:
                self.stock[src] -= float(amt.sum() * self.area) / per
            self.placed[mat.key] = self.placed.get(mat.key, 0.0) + float(amt.sum() * self.area)
            # 5 % error in thickness; flowable fill levels itself, so 1 %.
            rel = 0.01 if mat.kind == "poured" else 0.05
            true = amt * np.clip(1 + self.rng.normal(0, rel, amt.shape), 0, None)
            parts.append((idx, true, amt, np.zeros(idx.size), np.zeros(idx.size)))
            if src is not None:
                sx, sy = self.stock_xy[src]
                cx, cy = self._centre(idx)
                dist = 2 * float(np.hypot(cx - sx, cy - sy))
            limits["lift"] = round(lift * self.u, 4)
            deposit_msg = {"zone": zone or t.get("pipe"), "material": mat.label, "placed": True,
                           **({"source": src} if src else {}), **self._pattern(idx, amt)}
        elif op == "compact":
            # Roll only lifts that have landed: cells with fill still in flight wait for the next pass.
            ready = (self.p_loose > 1e-9) & ~(self.plan_dloose > 1e-9)
            w = self._best_window(ready.astype(float), mk, m.width, 1e9)
            if w is None:
                return False
            passes = t.get("passes") or 4
            # The roller compacts everything it drives over. Expected effect (held in plan_dz/plan_dloose
            # until landing) counts the lifts ready now; `land` recomputes it from the loose material
            # actually under the whole window then.
            widx = self._window_idx(w)
            lp = np.where(ready[w].ravel(), self.p_loose[w].ravel(), 0.0)
            n = widx.size
            parts.append((widx, np.zeros(n), -lp * (1 - self.est_keep), np.zeros(n), -lp))
            dist = (passes - 1) * (w[1].stop - w[1].start) * self.cell
            limits["passes"] = passes
        elif op == "finish":
            found = self._work_cells(np.where(np.abs(res) > thr, np.abs(res), 0), mk, name, m, 1.5 * seg)
            if found is None:
                return False
            widx, w, path = found
            r = res.ravel()[widx]
            sel = mk.ravel()[widx] & (np.abs(r) > thr)
            step = np.where(sel, np.clip(r, -self.cfg.finish_step_m / self.u, self.cfg.finish_step_m / self.u), 0)
            err = np.where(sel, self.rng.normal(0, self.soil.finish_error_m / self.u, r.shape), 0)
            cut_t, fill_t = np.clip(step + err, 0, None), np.clip(-(step + err), 0, None)
            # Finishing fill is blade-compacted in place: bank volume needed = fill / (swell * keep).
            need = fill_t.sum() * self.area / (self.soil.swell * self.soil.keep)
            self.windrow += cut_t.sum() * self.area
            draw = min(need, self.windrow)
            self.windrow -= draw
            for s in t.get("source") or []:   # top up from the task's declared sources, in order
                take = min(self.stock.get(s, 0.0), need - draw)
                self.stock[s] -= take
                self.import_bank += take
                draw += take
            fill_t *= draw / need if need > 1e-12 else 0.0
            parts.append((widx, fill_t - cut_t, -step, np.zeros(widx.size), np.zeros(widx.size)))
            limits["step"] = round(self.cfg.finish_step_m, 4)
            if t.get("source"):             # tell the machine the stockpile that still has earth
                deposit_msg = {"source": next((s for s in t["source"] if self.stock.get(s, 0) > 1e-9),
                                              t["source"][0])}
        else:
            return False
        # "design" while the work aims at the finished surface; "stage" while it aims below it (topsoil stripped,
        # subgrade under layers), which a machine's grade control must not stop at the design for.
        stage = bool(mk.any()) and not np.allclose(self.design[mk], self.final[mk])
        target: dict[str, Any] = {"surface": "stage" if stage else "design", "tolerance": round(thr * self.u, 4)}
        if op in ("cut", "trench", "finish") and w is not None:
            # The planned change over the block that bounds the pass. A lane does not fill its block: the cells of
            # the block outside the lane are zero, which is "leave this ground alone".
            tile = np.zeros((w[0].stop - w[0].start, w[1].stop - w[1].start))
            j, i = np.divmod(parts[0][0], self.nx)
            tile[j - w[0].start, i - w[1].start] = parts[0][2] * self.u
            target.update(pattern=wire.encode_heights(tile), shape=list(tile.shape))
        self._issue(m, name, op, w, parts, speed, dist, limits, deposit_msg, target, path)
        return True

    def _window_idx(self, w: Window) -> NDArray[np.intp]:
        """The flat cell indices of a window, row by row."""
        r = np.arange(w[0].start, w[0].stop)
        c = np.arange(w[1].start, w[1].stop)
        return (r[:, None] * self.nx + c[None, :]).ravel()

    def _centre(self, idx: NDArray[np.intp]) -> tuple[float, float]:
        """The mean position of a set of cells, in site coordinates."""
        j, i = np.divmod(idx, self.nx)
        return float(self.xs[i].mean()), float(self.ys[j].mean())

    def _issue(self, m: Machine, name: str, op: str, w: Window | None, parts: list, speed: float,
               dist: float, limits: dict, deposit_msg: dict | None, target: dict | None = None,
               path: list[tuple[float, float]] | None = None) -> None:
        """Commit a planned pass: reserve its effect in the plan, mark the machine busy for the time the pass takes,
        and send the order.

        `parts` are (cells, true height change, predicted height change, true loose change, predicted loose change)
        pieces; `dist` is extra travel (hauling) in site units. `path` is the line to drive for a pass along a
        task's line; it is turned round if this machine's last lane ended nearer to its far end.
        """
        idx = np.concatenate([p[0] for p in parts]).astype(np.intp)
        cat = [np.concatenate([p[k] for p in parts]).astype(float) for k in range(1, 5)]
        ps = Pass(m.name, name, op, w, idx, *cat)
        np.add.at(self.plan_dz.ravel(), idx, ps.dz_pred)
        np.add.at(self.plan_dloose.ravel(), idx, ps.dloose_pred)
        self.inflight[m.name] = ps
        length = (w[1].stop - w[1].start) * self.cell if w is not None else self.cfg.segment_m / self.u
        swath, drive = None, None
        if path:
            last = self.lane_end.get(m.name)
            if last and np.hypot(*np.subtract(path[-1], last)) < np.hypot(*np.subtract(path[0], last)):
                path = path[::-1]
            self.lane_end[m.name] = path[-1]
            length = float(np.hypot(*np.diff(np.asarray(path), axis=0).T).sum())
            swath = round(m.width * self.u, 4)
            drive = [[round(x, 2), round(y, 2)] for x, y in path]
        else:
            self.lane_end.pop(m.name, None)        # after any other pass the machine is somewhere else
        dur = (length + dist) / max(speed, 1e-9) + self.cfg.turnaround_min
        m.busy_until, m.busy_min = self.t + dur, m.busy_min + dur
        m.passes[name] = m.passes.get(name, 0) + 1
        self.task_passes[name] += 1
        if self.started[name] is None:
            self.started[name] = self.t
            self.log(f"task {name} started ({m.name})")
        self.order_seq += 1
        limits["maxSpeed"] = round(speed * self.u / 60, 3)
        self.emit(wire.topic(self.site_name, m.name, "order"),
                  wire.order(self.site_name, m.name, self.seq(), self.order_id(name), 0, name, op,
                             self._window_poly(w) if w is not None else None,
                             target or {"surface": "design"},
                             limits, deposit_msg, ts=self.ts(), path=drive, swath=swath))

    def _pattern(self, idx: NDArray[np.intp], amt: Grid) -> dict[str, Any]:
        """Where loose material goes: the bounding window of the cells, the planned loose thickness per
        cell over that window (metres, float32 base64, row-major from the window's low corner), and its
        total volume (m3). A machine with 3D grade control spreads to this pattern."""
        j, i = np.divmod(idx, self.nx)
        w = (slice(int(j.min()), int(j.max()) + 1), slice(int(i.min()), int(i.max()) + 1))
        tile = np.zeros((w[0].stop - w[0].start, w[1].stop - w[1].start))
        np.add.at(tile, (j - w[0].start, i - w[1].start), amt * self.u)
        return {"window": self._window_poly(w), "pattern": wire.encode_heights(tile), "shape": list(tile.shape),
                "volume": round(float(amt.sum() * self.area) * self.u ** 3, 4)}

    def _window_poly(self, w: Window) -> list[list[float]]:
        """A window as a four-corner polygon in site coordinates, for the order message."""
        x0, x1 = self.x0 + w[1].start * self.cell, self.x0 + w[1].stop * self.cell
        y0, y1 = self.y0 + w[0].start * self.cell, self.y0 + w[0].stop * self.cell
        return [[round(float(x), 2), round(float(y), 2)] for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]

    def land(self, ps: Pass) -> None:
        """A pass completes: its effect reaches the true ground and the planner's prediction."""
        self.last_land = max(self.last_land, self.t)
        z, loose = self.z.ravel(), self.loose.ravel()
        np.add.at(self.plan_dz.ravel(), ps.idx, -ps.dz_pred)        # release the commitment
        np.add.at(self.plan_dloose.ravel(), ps.idx, -ps.dloose_pred)
        if ps.op == "compact":
            # Rolling acts on whatever loose fill is there now, in truth and in the planner's belief.
            dz_true = -loose[ps.idx] * (1 - self.soil.keep)
            z[ps.idx] += dz_true
            self.ledger += float(dz_true.sum()) * self.area
            loose[ps.idx] = 0.0
            p_loose, pred = self.p_loose.ravel(), self.pred.ravel()
            self.loose_rolled_pred.ravel()[ps.idx] += p_loose[ps.idx]
            pred[ps.idx] -= p_loose[ps.idx] * (1 - self.est_keep)
            p_loose[ps.idx] = 0.0
            self.touched_comp.ravel()[ps.idx] = True
            return
        np.add.at(z, ps.idx, ps.dz_true)
        np.add.at(loose, ps.idx, ps.dloose_true)
        self.ledger += float(ps.dz_true.sum()) * self.area
        dep = ps.dloose_pred > 0
        np.add.at(self.dep_pred.ravel(), ps.idx[dep], ps.dloose_pred[dep])
        self.touched_dep.ravel()[ps.idx[dep]] = True
        self.touched_other.ravel()[ps.idx[~dep & (ps.dz_pred != 0)]] = True
        np.add.at(self.pred.ravel(), ps.idx, ps.dz_pred)
        np.add.at(self.p_loose.ravel(), ps.idx, ps.dloose_pred)

    # -- main loop -------------------------------------------------------
    def run(self, wire_path: str | None = None) -> dict[str, Any]:
        """Run to completion or `max_minutes`. Optionally write dirtlathe Wire messages as JSON lines."""
        with open(wire_path, "w", encoding="utf-8") if wire_path else contextlib.nullcontext() as f:
            self.wire_out = f
            try:
                self._loop()
            finally:
                self.wire_out = None
        return self.report()

    def _loop(self) -> None:
        """The main loop: plan, advance the clock by `dt`, repeat until every task is done or time runs out."""
        self.probe()
        self.check_done()
        while self.t < self.max_minutes:
            if self.step():
                break
            self.t += self.dt

    def machine_ready(self, name: str) -> bool:
        """Whether a machine can take a new order (a runtime overrides this with live machine state)."""
        return True

    def step(self) -> bool:
        """One planning cycle at time `self.t`. Returns True when every task is done."""
        for name, ps in list(self.inflight.items()):
            if self.machines[name].busy_until <= self.t:
                self.land(ps)
                del self.inflight[name]
        self.probe()
        eff = self.apply_rules()
        if eff["stop"]:
            for name in self.inflight:
                self.machines[name].busy_until += self.dt
        elif not eff["hold"]:
            # A task whose `until` already holds on measured ground gets no new passes, so the passes
            # still landing can finish and the task can close.
            met: dict[str, bool] = {}
            # A new phase of the job (nothing in flight, a task not yet begun) is planned from measured ground. A
            # survey taken before the last pass landed does not show that pass, so the phase waits for the next.
            wait = not (self.inflight or self.open_loop) and self.last_scan < self.last_land
            for m in self.machines.values():
                if m.name in self.inflight or not self.machine_ready(m.name):
                    continue
                for name in self.m.order:
                    if not (self.eligible(name, eff["paused"]) and self.fits(m, name)):
                        continue
                    if wait and self.started[name] is None:
                        continue
                    if name not in met:
                        met[name] = self.has_survey and bool(evaluate(self.m.tasks[name]["until"], self))
                    if not met[name] and self.plan_pass(m, name, eff["slow"]):
                        break
        self.check_done()
        if all(v is not None for v in self.done_at.values()):
            return True
        # Built-in stall rule (spec): an eligible, unfinished task with no work in the plan forces
        # a rebase on the latest survey. That covers three situations, and the log says which. The survey must
        # have been taken since the last pass landed: an older one does not show that pass, and a prediction
        # rebased on it would have the planner do the pass again.
        if not (self.inflight or eff["stop"] or eff["hold"] or self.open_loop) and (
                self.last_probe > self.last_rebase and self.last_scan >= self.last_land):
            pending = [n for n in self.m.tasks if self.done_at[n] is None and self.eligible(n, eff["paused"])]
            held_up = sorted(n for n in eff["paused"] if self.done_at[n] is None)
            if not held_up:
                self.idle_note = None
            short = {n: v for n, v in self.fill_short().items() if n in pending}
            if short:
                # A fill task is waiting for earth and nothing else has work: nothing to plan until some arrives.
                # Say what is missing once per change, and keep the prediction on the latest survey.
                note = tuple(sorted((n, round(v["short"])) for n, v in short.items()))
                if note != self.short_note:
                    self.short_note = note
                    for n, v in short.items():
                        self.log(f"waiting for fill: {n} needs about {v['need']:.0f} m3 (bank) and "
                                 f"{', '.join(self.sources(n)) or 'no stockpile'} holds {v['hold']:.0f} m3: "
                                 f"{v['short']:.0f} m3 short. Report a delivery with `dirtlathe deliver`")
                self.pred[:] = self.meas
                self.last_rebase = self.last_probe
            elif pending and all(self.started[n] is None for n in pending):
                # The tasks before these have just finished: plan them from the ground as it now is.
                self.replan(reason=f"{', '.join(pending)} can start: planning from the latest survey")
            elif pending and held_up:
                # Nothing is wrong: the remaining work belongs to a task a rule has paused (rolling in the rain).
                # Say so once, and keep the prediction on the latest survey without counting a replan each time.
                if self.idle_note != (tuple(pending), tuple(held_up)):
                    self.idle_note = (tuple(pending), tuple(held_up))
                    self.log(f"waiting: no work left for {', '.join(pending)} while {', '.join(held_up)} "
                             f"{'is' if len(held_up) == 1 else 'are'} paused")
                self.pred[:] = self.meas
                self.last_rebase = self.last_probe
            elif pending:
                self.replan(reason=f"stalled: {', '.join(pending)} not done but nothing left in the plan")
        return False

    # -- results ---------------------------------------------------------
    def ledger_error(self) -> float:
        """Booked volume change minus actual change of true ground (site units^3); ~0 if conserved."""
        return float(self.ledger - (self.z - self.z_start).sum() * self.area)

    def report(self) -> dict[str, Any]:
        """The result of a run: time taken, passes per task and machine, volumes moved, surveys and replans, the soil
        factors learned, and how close the finish zone ended up, both in truth and as the program saw it.
        """
        yd3 = (3 * FT / self.u) ** 3
        finish = [n for n, z in self.m.zones.items() if z.get("role") == "finish"]
        zone = finish[-1] if finish else next(iter(self.m.zones))
        mk = self.mask(zone)
        if not mk.any():                             # it lies wholly in an exclusion: say how the ground there is
            mk = self.grid.zone_mask(zone, self.checked_surface(), self.design)
        tol = float(self.m.zones[zone]["tolerance"].to(self.unit))
        true_r = (self.z - self.final)[mk]
        seen_r = (self.checked_surface() - self.final)[mk]

        def stats(r: Grid) -> dict[str, float]:
            """Summary of a set of residuals: 95th percentile of |error|, mean error, and share within tolerance."""
            return {"p95_abs": round(float(np.percentile(np.abs(r), 95)), 4),
                    "mean": round(float(r.mean()), 4),
                    "within_tolerance_pct": round(float((np.abs(r) <= tol).mean() * 100), 2)}

        return {
            "mode": "open-loop" if self.open_loop else "closed-loop",
            "minutes": round(self.t, 2),
            "finished": all(v is not None for v in self.done_at.values()),
            "tasks": {n: {"passes": self.task_passes[n], "started_min": self.started[n],
                          "done_min": self.done_at[n]} for n in self.m.tasks},
            "machines": {n: {"passes": m.passes, "busy_min": round(m.busy_min, 2)} for n, m in self.machines.items()},
            "cut_bank_yd3": round(self.cut_bank / yd3, 2),
            "imported_bank_yd3": round(self.import_bank / yd3, 2),
            "exported_bank_yd3": round(self.export_bank / yd3, 2),
            "placed_yd3": {_label(k): round(v / yd3, 2) for k, v in self.placed.items()},
            "probes": self.probe_count,
            "replans": self.replan_count,
            "material_estimates": {"swell": round(self.est_swell, 4), "keep": round(self.est_keep, 4),
                                   "true_swell": self.soil.swell, "true_keep": self.soil.keep},
            "rule_events": [{"min": round(t, 3), "rule": n, "active": on} for t, n, on in self.rule_log],
            "zone": zone, "tolerance": tol, "units": self.unit,
            "by_hand": self.by_hand,                 # ground no machine had room to work, and which nothing here counts
            "true_ground": stats(true_r),
            "as_seen_by_program": stats(seen_r),
            "ledger_error": self.ledger_error(),
        }

    def plot(self, path: str, title: str = "") -> None:
        """Save a before-and-after picture of height minus design (needs matplotlib)."""
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(1, 2, figsize=(11, 3.8), constrained_layout=True)
        try:
            ext = (self.x0, self.x0 + self.nx * self.cell, self.y0, self.y0 + self.ny * self.cell)
            for ax, data, ttl, lim in ((axes[0], self.z_start - self.final, "Before: existing minus design", 3.0),
                                       (axes[1], self.z - self.final, "After: true ground minus design", 0.4)):
                im = ax.imshow(data, origin="lower", extent=ext, cmap="RdBu_r", vmin=-lim, vmax=lim)
                ax.set_title(ttl, fontsize=10)
                ax.set_xlabel(self.unit)
                fig.colorbar(im, ax=ax, label=self.unit, shrink=0.85)
            if title:
                fig.suptitle(title, fontsize=11)
            fig.savefig(path, dpi=120)
        finally:
            plt.close(fig)


def _room(shut: Mask, wide: int) -> Mask:
    """The cells that a square of `wide` x `wide` cells can cover while it is clear of `shut` and inside the grid. (On a
    grid smaller than that, a square as large as the grid allows.)"""
    ny, nx = shut.shape
    h, w = min(wide, ny), min(wide, nx)
    # How many shut cells lie in the square at each place it can stand, from running totals.
    total = np.zeros((ny + 1, nx + 1), np.int64)
    total[1:, 1:] = shut.cumsum(0).cumsum(1)
    free = (total[h:, w:] - total[:-h, w:] - total[h:, :-w] + total[:-h, :-w]) == 0
    # And a cell can be covered if a free place lies within reach below and to the left of it.
    total = np.zeros((ny + h, nx + w), np.int64)
    total[h:h + free.shape[0], w:w + free.shape[1]] = free
    total = total.cumsum(0).cumsum(1)
    # Past the last place the totals stay level: fill them on to the edge of the grid (the cumulative sums did).
    return (total[h:, w:] - total[:-h, w:] - total[h:, :-w] + total[:-h, :-w])[:ny, :nx] > 0


def _patches(mk: Mask) -> list[tuple[Window, int]]:
    """The separate patches of a mask, cells touching at a side: for each the block that bounds it, and its cells."""
    left, out = mk.copy(), []
    while left.any():
        j, i = divmod(int(np.argmax(left)), mk.shape[1])                 # the first cell not yet in a patch
        todo, left[j, i] = [(j, i)], False
        r0, r1, c0, c1, n = j, j, i, i, 0
        while todo:
            j, i = todo.pop()
            r0, r1, c0, c1, n = min(r0, j), max(r1, j), min(c0, i), max(c1, i), n + 1
            for a, b in ((j - 1, i), (j + 1, i), (j, i - 1), (j, i + 1)):
                if 0 <= a < mk.shape[0] and 0 <= b < mk.shape[1] and left[a, b]:
                    left[a, b] = False
                    todo.append((a, b))
        out.append(((slice(r0, r1 + 1), slice(c0, c1 + 1)), n))
    return out


def _clear(s0: float, s1: float, shut: Grid, pad: float) -> tuple[float, float] | None:
    """The part of a lane between stations `s0` and `s1` that keeps `pad` clear of every station in `shut` (the
    stations, in rising order, of the lane's cells that lie in an exclusion), or None if there is none.

    A piece that runs into shut ground is ended before it. A piece that starts in shut ground is moved to start
    beyond that stretch of it, and ended before the next.
    """
    k = int(np.searchsorted(shut, s0 - pad, "right"))
    if k == len(shut) or shut[k] >= s1 + pad:
        return s0, s1                                            # nothing shut within reach
    if shut[k] - pad - s0 < pad:                                 # no room before it: go to the far side
        while k + 1 < len(shut) and shut[k + 1] - shut[k] <= 2 * pad:
            k += 1
        s0, s1, k = shut[k] + pad, shut[k] + pad + (s1 - s0), k + 1
    if k < len(shut):
        s1 = min(s1, shut[k] - pad)
    return (float(s0), float(s1)) if s1 - s0 >= pad else None


def _overlap(a: Window, b: Window) -> bool:
    """Whether two windows share any cell."""
    return (a[0].start < b[0].stop and b[0].start < a[0].stop
            and a[1].start < b[1].stop and b[1].start < a[1].stop)
