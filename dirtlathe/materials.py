"""What earth and stone a site moves: soils, topsoil, aggregates, riprap and fabric, and how each behaves.

A dirtlathe program names materials by the words a site uses: `"lean clay"`, `topsoil`, `"No. 57"`, `"crusher run"`,
`"Class B riprap"`. `find` resolves such a name to a `Material` of this catalogue; names are matched without case,
punctuation or the words "AASHTO", "No." and "size", so "#57", "57 stone" and "AASHTO No. 57" are one material.

What each material is used for decides where it may go (`checker` enforces it):

* **Soil** is cut and filled. Its volume is counted in the ground ("bank"); dug, it swells; rolled, it shrinks.
  The factors below are the U.S. Army's (FM 5-434, Table 1-2, bank to loose and bank to compacted). They are the
  planner's starting beliefs only: the controller measures the real ones from its surveys.
* **Topsoil** is stripped before earthwork, kept in its own pile and spread back where things will grow. It is
  never fill under a structure.
* **Fat clay (CH)** shrinks and swells with its water and is not fill under a structure; silt (ML) is allowed with a
  warning, because it loses strength when wet. Clays and silts are compacted in thin lifts with a padfoot roller;
  sands and gravels with a vibratory smooth drum (Rogers, Missouri S&T GE441, compaction equipment by soil group).
* **Aggregate** is a manufactured product bought by the ton. Dense-graded base (crusher run, GAB, ABC, DGA)
  compacts into a structural base in lifts of about 6 in; open-graded stone (AASHTO M 43 sizes such as No. 57)
  drains and barely compacts. Densities are typical figures for ordering; a supplier's own figure is declared on
  the stockpile with `density`.
* **Riprap** is set by an excavator, not spread by a blade, and is not rolled. A layer must be at least 1.5 times
  its median stone (D50) and as thick as its largest stone (FHWA HEC-23), and never under 6 in (NC DEQ Erosion
  and Sediment Control Planning and Design Manual, 6.15). Classes are those of NCDOT and VDOT.
* **Geotextile** and geogrid are layers with no thickness, laid by hand under stone.
* **Stabilized subgrade** (lime or cement mixed into the top of the subgrade) is a treatment of the ground in
  place: it has a depth but adds no height, and is the bottom layer when there is one.
* **Unsuitable soil** (organic soil, muck, peat) is dug out and never used as fill.
* **Flowable fill** (CLSM) is poured from a ready-mix truck: self-levelling, self-compacting, never rolled. It comes
  from the plant, not from a stockpile.
* **Pipe** is laid in a trench by an excavator, on bedding and in embedment of stone (see `pipes.py`). Rigid pipe
  (concrete, clay, ductile iron) is bedded to its springline; flexible pipe (PVC, HDPE, corrugated metal) is
  embedded to 12 in over its crown (ASTM D2321).
* **Paving and slabs** (asphalt, concrete) are work by others. As the top layers of a zone they lower the surface
  the earthwork and stone finish at by their thickness; nothing here places them.
"""
from __future__ import annotations

import re
from dataclasses import dataclass

INCH = 0.0254
TON_PER_YD3 = 907.18474 / 0.764554857984       # kg/m3 in one US short ton per cubic yard (1186.55)
KINDS = ("soil", "topsoil", "aggregate", "riprap", "fabric", "treatment", "poured", "pipe", "others")
# Agencies whose riprap classes are in the catalogue; a class is always named with its agency, because "Class 1" or
# "Type 1" means a different stone in each state.
AGENCIES = ("ncdot", "vdot", "aldot", "gdot", "gswcc")


@dataclass(frozen=True)
class Material:
    """One material of the catalogue.

    `swell` is loose volume per bank volume and `shrink` compacted volume per bank volume, for soil. For aggregate
    and riprap, which have no bank state, `density` is as delivered (loose, kg/m3) and `in_place` once placed and,
    for dense-graded base, compacted. `max_lift` is the thickest lift that compacts through, in metres (0: not
    compacted in lifts). `structural` says whether it may be fill under a structure; `compactor` is the roller that
    works it. `d50` and `dmax` are a riprap class's median and largest stone, in metres.
    """
    key: str
    kind: str
    uscs: str = ""
    swell: float = 1.0
    shrink: float = 1.0
    density: float = 0.0
    in_place: float = 0.0
    max_lift: float = 8 * INCH
    structural: bool = True
    compactor: str = "smooth drum vibratory"
    drains: bool = False
    d50: float = 0.0
    dmax: float = 0.0
    aliases: tuple[str, ...] = ()
    note: str = ""
    unsuitable: bool = False            # dug out and wasted, never fill
    supplied: bool = False              # comes straight from the plant or the supplier's truck, not a stockpile
    rigid: bool = False                 # pipe: rigid (bedded to its springline) or flexible (embedded over its crown)

    @property
    def label(self) -> str:
        """The name as a person writes it: "No. 57", "NCDOT Class B riprap", "lean clay"."""
        if self.key.startswith("no. "):
            return "No. " + self.key[4:]
        if self.kind == "pipe" and len(self.key) <= 4:
            return self.key.upper()
        org, _, rest = self.key.partition(" ")
        if org in AGENCIES:
            rest = " ".join(w.upper() if w in ("i", "ii", "iii", "ai") or w[:2] == "r-" else w.title()
                            for w in rest.split())
            return f"{org.upper()} {rest} riprap"
        return self.key

    @property
    def keep(self) -> float:
        """Compacted thickness per loose thickness: what rolling leaves of a loose lift."""
        if self.kind in ("soil", "topsoil"):
            return self.shrink / self.swell
        return self.density / self.in_place if self.in_place else 1.0

    @property
    def min_layer(self) -> float:
        """The thinnest layer of it that does its job, in metres: for riprap the larger of 1.5 x D50, its largest
        stone and 6 in; 0 for anything else."""
        return max(1.5 * self.d50, self.dmax, 6 * INCH) if self.kind == "riprap" else 0.0


def _soil(key: str, uscs: str, swell: float, shrink: float, **kw) -> Material:
    """A soil, with its Army bank-to-loose and bank-to-compacted factors."""
    return Material(key, kw.pop("kind", "soil"), uscs, swell, shrink, **kw)


def _stone(key: str, ton_yd3: float, compacted: float, **kw) -> Material:
    """An aggregate sold by the ton: its loose density in short tons per cubic yard, and how far it compacts
    (compacted thickness per loose thickness: about 0.85 for dense-graded base, 0.95 for open-graded stone)."""
    d = ton_yd3 * TON_PER_YD3
    return Material(key, "aggregate", density=d, in_place=d / compacted, **kw)


def _riprap(key: str, d50_in: float, dmax_in: float, **kw) -> Material:
    """A riprap class: its median and largest stone in inches. Placed stone has about 38 % voids (density 1.40
    short tons per cubic yard of granite or limestone)."""
    d = 1.40 * TON_PER_YD3
    return Material(key, "riprap", density=d, in_place=d, max_lift=0.0, structural=False, compactor="none",
                    drains=True, d50=d50_in * INCH, dmax=dmax_in * INCH, **kw)


def _riprap_lb(key: str, max_lb: float, **kw) -> Material:
    """A riprap class given by the weight of its largest stone, as ALDOT's are: the largest stone is the sphere of
    that weight in stone of 165 lb/ft3, and the median (D50) the sphere of a quarter of it, the usual ratio of
    W50 to W100 in a well-graded riprap."""
    def size(lb: float) -> float:
        """The diameter in inches of a stone sphere weighing `lb`."""
        return (6 * lb / (3.141592653589793 * 165.0)) ** (1 / 3) * 12
    return _riprap(key, size(max_lb / 4), size(max_lb), **kw)


# Open-graded stone: AASHTO M 43 sizes. Nominal sizes from the standard; all at 1.40 t/yd3 loose, the figure
# suppliers bill No. 57 at (the FHWA measured 95.4 to 108.7 lb/ft3 for a No. 57).
_M43 = {"1": "3 1/2 to 1 1/2 in", "2": "2 1/2 to 1 1/2 in", "3": "2 to 1 in", "357": "2 in to No. 4",
        "4": "1 1/2 to 3/4 in", "467": "1 1/2 in to No. 4", "5": "1 to 1/2 in", "56": "1 to 3/8 in",
        "57": "1 in to No. 4", "6": "3/4 to 3/8 in", "67": "3/4 in to No. 4", "68": "3/4 in to No. 8",
        "7": "1/2 in to No. 4", "78": "1/2 in to No. 8", "8": "3/8 in to No. 8", "89": "3/8 in to No. 16",
        "9": "No. 4 to No. 16"}

CATALOG: tuple[Material, ...] = (
    _soil("site soil", "", 1.25, 0.90, aliases=("common earth", "earth", "loam", "native", "native soil",
                                                "on site soil", "borrow", "fill", "general fill", "dirt"),
          compactor="padfoot or smooth drum", note="the site's own soil, as the program states it"),
    _soil("topsoil", "OL", 1.25, 0.90, kind="topsoil", structural=False, compactor="none", max_lift=0.0,
          aliases=("top soil", "loam topsoil", "strippings"),
          note="stripped first, kept apart, spread back on ground that will grow"),
    _soil("lean clay", "CL", 1.43, 0.90, max_lift=6 * INCH, compactor="padfoot",
          aliases=("clay", "cl", "low plasticity clay", "sandy clay")),
    _soil("fat clay", "CH", 1.43, 0.90, max_lift=6 * INCH, compactor="padfoot", structural=False,
          aliases=("ch", "high plasticity clay", "expansive clay", "gumbo"),
          note="shrinks and swells with its water: not fill under a structure"),
    _soil("silt", "ML", 1.25, 0.90, max_lift=6 * INCH, compactor="padfoot",
          aliases=("ml", "silty soil", "sandy silt"), note="loses strength when wet; compact near optimum water"),
    _soil("elastic silt", "MH", 1.25, 0.90, max_lift=6 * INCH, compactor="padfoot", structural=False,
          aliases=("mh", "micaceous silt", "high plasticity silt"), note="compressible: not fill under a structure"),
    _soil("organic soil", "OH", 1.25, 0.90, max_lift=0.0, compactor="none", structural=False, unsuitable=True,
          aliases=("ol", "oh", "pt", "muck", "peat", "organic silt", "organic clay", "unsuitable",
                   "unsuitable material", "unsuitable soil", "swamp mud", "undercut"),
          note="dug out and wasted: never fill"),
    _soil("sand", "SP", 1.11, 0.95, max_lift=12 * INCH, drains=True,
          aliases=("sw", "sp", "fill sand", "clean sand", "concrete sand", "masonry sand", "bedding sand")),
    _soil("silty sand", "SM", 1.15, 0.92, max_lift=8 * INCH, aliases=("sm", "clayey sand", "sc")),
    _soil("gravel", "GW", 1.11, 0.95, max_lift=12 * INCH, drains=True,
          aliases=("gw", "gp", "pit run", "bank run gravel", "pit run gravel", "river gravel")),
    _soil("rock", "", 1.50, 1.30, max_lift=24 * INCH, compactor="vibratory, heavy",
          aliases=("blasted rock", "shot rock", "rock fill", "rockfill", "ledge", "shale", "weathered rock",
                   "rippable rock", "hard rock", "bedrock", "sandstone")),
    _soil("select fill", "SM", 1.15, 0.92, aliases=("structural fill", "engineered fill", "select borrow",
                                                    "imported fill"),
          note="an engineer's fill specification, bought or approved; behaves as a silty sand"),
    _stone("dense graded aggregate", 1.40, 0.85, max_lift=6 * INCH,
           aliases=("dga", "crusher run", "gab", "graded aggregate base", "abc", "aggregate base course",
                    "aggregate base", "road base", "base rock", "21a", "21b", "class 5", "qp", "quarry process",
                    "411", "crushed stone base", "dense grade", "type 1", "304", "granular base", "granular subbase",
                    "subbase", "sub base", "base course", "aggregate subbase", "cement treated base", "ctb",
                    "crushed aggregate base", "crushed gravel base"),
           note="compacts into a structural base in lifts of about 6 in"),
    _stone("recycled concrete aggregate", 1.30, 0.85, max_lift=6 * INCH,
           aliases=("rca", "recycled concrete", "crushed concrete", "recycled base"),
           note="crushed concrete graded as a base; check it is free of steel and dirt"),
    _stone("reclaimed asphalt pavement", 1.25, 0.85, max_lift=6 * INCH,
           aliases=("rap", "asphalt millings", "millings", "recycled asphalt", "ground asphalt")),
    _stone("chert", 1.35, 0.85, max_lift=6 * INCH, aliases=("pit chert", "chert gravel", "red rock", "slate chert"),
           note="natural chert gravel dug from pits, used as road base and fill across the Southeast"),
    _stone("surge stone", 1.40, 0.95, max_lift=12 * INCH, compactor="heavy vibratory drum", drains=True,
           aliases=("surge rock", "surge", "shot rock 3 to 8"), note="3 to 8 in stone bridged over soft subgrade"),
    _stone("screenings", 1.35, 0.85, max_lift=4 * INCH,
           aliases=("10", "stone dust", "rock dust", "quarry dust", "manufactured sand")),
    *(_stone(f"no. {n}", 1.40, 0.95, max_lift=12 * INCH, compactor="vibratory plate or light drum", drains=True,
             aliases=(n, f"{n} stone", f"#{n}"), note=f"AASHTO M 43 open-graded stone, {size}")
      for n, size in _M43.items()),
    _stone("pea gravel", 1.35, 0.95, max_lift=12 * INCH, drains=True, compactor="none", structural=False),
    _riprap("ncdot class a", 4, 6, aliases=("erosion control stone a", "erosion control stone class a")),
    _riprap("ncdot class b", 8, 12, aliases=("erosion control stone b", "erosion control stone class b")),
    _riprap("ncdot class 1", 10, 17),
    _riprap("ncdot class 2", 14, 23),
    _riprap("vdot class ai", 10.8, 16),
    _riprap("vdot class i", 13.2, 20),
    _riprap("vdot class ii", 19.2, 29),
    _riprap("vdot class iii", 26.4, 40),
    _riprap("vdot type i", 33.6, 50),
    _riprap("vdot type ii", 54, 81),
    *(_riprap_lb(f"aldot class {n}", lb) for n, lb in ((1, 100), (2, 200), (3, 500), (4, 1000), (5, 2000))),
    _riprap("gdot type 3", 9, 12, note="general use, normal drainage: creek banks, pipe outlets"),
    _riprap("gdot type 1", 12, 24, note="lakes, shorelines, rivers"),
    *(_riprap(f"gswcc r-{n}", avg, mx) for n, avg, mx in ((2, 1.5, 3), (3, 3, 6), (4, 6, 12), (5, 9, 18),
                                                          (6, 12, 24), (7, 15, 30))),
    Material("riprap", "riprap", density=1.40 * TON_PER_YD3, in_place=1.40 * TON_PER_YD3, max_lift=0.0,
             structural=False, compactor="none", drains=True, aliases=("rip rap", "rip-rap", "rock riprap"),
             note="a class with no stated size: name the class with its agency (ALDOT Class 2, GDOT Type 3, NCDOT "
                  "Class B ...) so its thickness can be checked"),
    Material("asphalt", "others", max_lift=0.0, structural=False, compactor="none",
             aliases=("pavement", "paving", "hma", "hot mix asphalt", "blacktop", "bituminous", "pavement high type",
                      "pavement intermediate type", "pavement low type", "paved", "wearing course", "binder course")),
    Material("concrete", "others", max_lift=0.0, structural=False, compactor="none",
             aliases=("slab", "concrete slab", "pcc", "portland cement concrete", "sidewalk", "curb", "footing",
                      "gutter", "curb and gutter", "valley gutter", "median", "barrier", "jersey barrier",
                      "concrete pavement", "rigid pavement", "slab on grade", "walk")),
    Material("pavers", "others", max_lift=0.0, structural=False, compactor="none",
             aliases=("paver", "brick pavers", "concrete pavers", "unit pavers", "permeable pavers")),
    Material("structure by others", "others", max_lift=0.0, structural=False, compactor="none",
             aliases=("metal", "metal grate", "timber", "retaining wall", "wall", "bridge deck",
                      "structure"), note="a wall, deck or other built work on top of the ground"),
    Material("landscaping", "others", max_lift=0.0, structural=False, compactor="none",
             aliases=("sod", "seed", "seeding", "hydroseed", "mulch", "planting", "landscape"),
             note="laid by the landscaper on the topsoil"),
    Material("lime stabilized subgrade", "treatment", max_lift=0.0, compactor="padfoot",
             aliases=("lime treated subgrade", "lime stabilization", "lime treatment", "lime modified subgrade"),
             note="lime mixed into the top of a clay subgrade in place"),
    Material("cement stabilized subgrade", "treatment", max_lift=0.0, compactor="padfoot",
             aliases=("cement treated subgrade", "cement stabilization", "soil cement", "cement modified subgrade",
                      "full depth reclamation", "fdr"), note="cement mixed into the top of the subgrade in place"),
    Material("flowable fill", "poured", density=1840.0, in_place=1840.0, max_lift=0.0, compactor="none",
             supplied=True, aliases=("clsm", "controlled low strength material", "controlled density fill", "cdf",
                                     "lean concrete slurry", "unshrinkable fill", "flowable", "lean mix backfill"),
             note="poured from a ready-mix truck; self-levelling and self-compacting (about 115 lb/ft3)"),
    *(Material(key, "pipe", max_lift=0.0, structural=False, compactor="none", supplied=True, rigid=rigid,
               aliases=aliases, note=note)
      for key, rigid, aliases, note in (
          ("rcp", True, ("reinforced concrete pipe", "concrete pipe", "concrete", "cp", "class iii rcp"),
           "rigid: bedded, haunched to its springline (ASTM C1479)"),
          ("vcp", True, ("vitrified clay pipe", "clay pipe", "clay"), "rigid"),
          ("dip", True, ("ductile iron pipe", "ductile iron", "di", "dip class 52", "cast iron"), "rigid"),
          ("pvc", False, ("pvc pipe", "polyvinyl chloride", "c900", "c905", "sdr 35", "sdr35", "sdr 26"),
           "flexible: embedded to 12 in over its crown (ASTM D2321)"),
          ("hdpe", False, ("hdpe pipe", "corrugated polyethylene", "cpp", "n-12", "n12", "polyethylene", "pe",
                           "dual wall hdpe"), "flexible"),
          ("pp", False, ("polypropylene", "polypropylene pipe", "sanitite", "hp storm"), "flexible"),
          ("cmp", False, ("corrugated metal pipe", "corrugated steel pipe", "csp", "cmp pipe", "aluminum pipe"),
           "flexible"),
          ("steel pipe", False, ("steel", "welded steel pipe"), "flexible"))),
    Material("geogrid", "fabric", max_lift=0.0, structural=False, compactor="none",
             aliases=("biaxial geogrid", "triaxial geogrid", "grid", "reinforcement grid")),
    Material("geotextile", "fabric", max_lift=0.0, structural=False, compactor="none",
             aliases=("filter fabric", "fabric", "geofabric", "nonwoven geotextile", "woven geotextile",
                      "separation fabric")),
)

# Words that say nothing about which material is meant ("AASHTO", "M 43", "size", "stone" ...), and punctuation.
_NOISE = re.compile(r"\b(aashto|astm|m ?43|size|stone|aggregate|agg|material)\b|[^a-z0-9 ]")


def _norm(name: str) -> str:
    """A name reduced to its words: lower case, without punctuation or filler words."""
    s = name.lower().replace("#", " ").replace("no.", " ").replace("number", " ")
    return " ".join(_NOISE.sub(" ", s).split())


# Every name a material goes by, reduced and as written, to the material. Where two share a name, the one earlier in
# the catalogue keeps it (`setdefault`): "concrete" is the slab, not the pipe; `find_pipe` finds the pipe.
_INDEX: dict[str, Material] = {}
for _m in CATALOG:
    for _n in (_m.key, _m.label, *_m.aliases):
        _INDEX.setdefault(_norm(_n), _m)
        _INDEX.setdefault(_n.lower(), _m)


def find(name: str) -> Material | None:
    """The catalogue's material for `name`, or None. `"#57"`, `"No. 57 stone"` and `"AASHTO 57"` all find No. 57; a
    riprap class needs its agency ("ALDOT Class 2"), because each state numbers its classes its own way."""
    m = _INDEX.get(name.lower().strip()) or _INDEX.get(_norm(name))
    if m is None and re.search(r"rip ?-?rap", name, re.I):          # "ALDOT Class 2 riprap": the class alone
        m = _INDEX.get(re.sub(r"\s*rip ?-?rap\s*", " ", _norm(name)).strip())
        m = m if m is not None and m.kind == "riprap" else None
    return m


def find_pipe(name: str) -> Material | None:
    """The catalogue's pipe material for `name`, which in a pipe's context may also be a word that elsewhere names
    another material ("Concrete" is RCP here, not a slab)."""
    m = find(name)
    if m is not None and m.kind == "pipe":
        return m
    for p in CATALOG:
        if p.kind == "pipe" and _norm(name) in {_norm(a) for a in (p.key, *p.aliases)}:
            return p
    return None


def suggest(name: str, n: int = 4) -> list[str]:
    """The catalogue names nearest to an unknown `name`, for an error message: those sharing the most words with it
    first, and only riprap classes for a name that says riprap."""
    words = set(_norm(name).split()) - {"riprap", "rip", "rap", "class", "type"}
    pool = [m for m in CATALOG if m.kind == "riprap" and m.d50] if re.search(r"rip ?-?rap", name, re.I) else CATALOG
    ranked = sorted(pool, key=lambda m: -len(words & set(_norm(m.label).split() + [a for x in m.aliases
                                                                                for a in _norm(x).split()])))
    return [m.label for m in ranked[:n]]


def factors_from_landxml(swell: float | None, shrink: float | None) -> tuple[float | None, float | None]:
    """A LandXML `<CrossSects swellFactor shrinkFactor>` pair as dirtlathe's (swell, shrink). Design software
    writes both as factors (1.25) or as percent (25, or -10 for a shrink); either is accepted.
    """
    def f(v: float | None, sign: int) -> float | None:
        """One factor as a ratio near 1."""
        if v is None:
            return None
        if v > 3 or v < 0:                          # percent: 25 is 1.25; a shrink of 10 or -10 is 0.90
            return 1 + sign * abs(v) / 100
        return v
    return f(swell, 1), f(shrink, -1)
