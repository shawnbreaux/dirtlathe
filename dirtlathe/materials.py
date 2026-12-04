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
* **Geotextile** is a layer with no thickness, laid by hand under stone.
* **Paving and slabs** (asphalt, concrete) are work by others. As the top layers of a zone they lower the surface
  the earthwork and stone finish at by their thickness; nothing here places them.
"""
from __future__ import annotations

import re
from dataclasses import dataclass

INCH = 0.0254
TON_PER_YD3 = 907.18474 / 0.764554857984       # kg/m3 in one US short ton per cubic yard (1186.55)
KINDS = ("soil", "topsoil", "aggregate", "riprap", "fabric", "others")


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

    @property
    def label(self) -> str:
        """The name as a person writes it: "No. 57", "NCDOT Class B riprap", "lean clay"."""
        if self.key.startswith("no. "):
            return "No. " + self.key[4:]
        if self.key[:5] in ("ncdot", "vdot "):
            org, rest = self.key.split(" ", 1)
            return f"{org.upper()} {rest.title().replace('Ai', 'AI').replace('Iii', 'III').replace('Ii', 'II')} riprap"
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
          aliases=("top soil", "loam topsoil", "strippings", "organic soil"),
          note="stripped first, kept apart, spread back on ground that will grow"),
    _soil("lean clay", "CL", 1.43, 0.90, max_lift=6 * INCH, compactor="padfoot",
          aliases=("clay", "cl", "low plasticity clay", "sandy clay")),
    _soil("fat clay", "CH", 1.43, 0.90, max_lift=6 * INCH, compactor="padfoot", structural=False,
          aliases=("ch", "high plasticity clay", "expansive clay", "gumbo"),
          note="shrinks and swells with its water: not fill under a structure"),
    _soil("silt", "ML", 1.25, 0.90, max_lift=6 * INCH, compactor="padfoot",
          aliases=("ml", "silty soil", "sandy silt"), note="loses strength when wet; compact near optimum water"),
    _soil("sand", "SP", 1.11, 0.95, max_lift=12 * INCH, drains=True,
          aliases=("sw", "sp", "fill sand", "clean sand", "concrete sand", "masonry sand", "bedding sand")),
    _soil("silty sand", "SM", 1.15, 0.92, max_lift=8 * INCH, aliases=("sm", "clayey sand", "sc")),
    _soil("gravel", "GW", 1.11, 0.95, max_lift=12 * INCH, drains=True,
          aliases=("gw", "gp", "pit run", "bank run gravel", "pit run gravel", "river gravel")),
    _soil("rock", "", 1.50, 1.30, max_lift=24 * INCH, compactor="vibratory, heavy",
          aliases=("blasted rock", "shot rock", "rock fill", "rockfill", "ledge")),
    _soil("select fill", "SM", 1.15, 0.92, aliases=("structural fill", "engineered fill", "select borrow",
                                                    "imported fill"),
          note="an engineer's fill specification, bought or approved; behaves as a silty sand"),
    _stone("dense graded aggregate", 1.40, 0.85, max_lift=6 * INCH,
           aliases=("dga", "crusher run", "gab", "graded aggregate base", "abc", "aggregate base course",
                    "aggregate base", "road base", "base rock", "21a", "21b", "class 5", "qp", "quarry process",
                    "411", "crushed stone base", "dense grade", "type 1", "304"),
           note="compacts into a structural base in lifts of about 6 in"),
    _stone("screenings", 1.35, 0.85, max_lift=4 * INCH,
           aliases=("10", "stone dust", "rock dust", "quarry dust", "manufactured sand")),
    *(_stone(f"no. {n}", 1.40, 0.95, max_lift=12 * INCH, compactor="vibratory plate or light drum", drains=True,
             aliases=(n, f"{n} stone", f"#{n}"), note=f"AASHTO M 43 open-graded stone, {size}")
      for n, size in _M43.items()),
    _stone("pea gravel", 1.35, 0.95, max_lift=12 * INCH, drains=True, compactor="none", structural=False),
    _riprap("ncdot class a", 4, 6, aliases=("class a riprap", "class a stone", "erosion control stone a")),
    _riprap("ncdot class b", 8, 12, aliases=("class b riprap", "class b stone", "erosion control stone b")),
    _riprap("ncdot class 1", 10, 17, aliases=("class 1 riprap", "class i riprap ncdot")),
    _riprap("ncdot class 2", 14, 23, aliases=("class 2 riprap", "class ii riprap ncdot")),
    _riprap("vdot class ai", 10.8, 16, aliases=("class ai riprap",)),
    _riprap("vdot class i", 13.2, 20, aliases=("class i riprap",)),
    _riprap("vdot class ii", 19.2, 29, aliases=("class ii riprap",)),
    _riprap("vdot class iii", 26.4, 40, aliases=("class iii riprap",)),
    _riprap("vdot type i", 33.6, 50, aliases=("type i riprap",)),
    _riprap("vdot type ii", 54, 81, aliases=("type ii riprap",)),
    Material("riprap", "riprap", density=1.40 * TON_PER_YD3, in_place=1.40 * TON_PER_YD3, max_lift=0.0,
             structural=False, compactor="none", drains=True, aliases=("rip rap", "rip-rap", "rock riprap"),
             note="a class with no stated size: name the class (NCDOT, VDOT) so its thickness can be checked"),
    Material("asphalt", "others", max_lift=0.0, structural=False, compactor="none",
             aliases=("pavement", "paving", "hma", "hot mix asphalt", "blacktop", "bituminous", "pavement high type",
                      "pavement intermediate type", "pavement low type", "paved", "wearing course", "binder course")),
    Material("concrete", "others", max_lift=0.0, structural=False, compactor="none",
             aliases=("slab", "concrete slab", "pcc", "portland cement concrete", "sidewalk", "curb", "footing")),
    Material("geotextile", "fabric", max_lift=0.0, structural=False, compactor="none",
             aliases=("filter fabric", "fabric", "geofabric", "nonwoven geotextile", "woven geotextile",
                      "separation fabric")),
)

_NOISE = re.compile(r"\b(aashto|astm|m ?43|size|stone|aggregate|agg|material)\b|[^a-z0-9 ]")


def _norm(name: str) -> str:
    """A name reduced to its words: lower case, without punctuation or filler words."""
    s = name.lower().replace("#", " ").replace("no.", " ").replace("number", " ")
    return " ".join(_NOISE.sub(" ", s).split())


_INDEX: dict[str, Material] = {}
for _m in CATALOG:
    for _n in (_m.key, _m.label, *_m.aliases):
        _INDEX.setdefault(_norm(_n), _m)
        _INDEX.setdefault(_n.lower(), _m)


def find(name: str) -> Material | None:
    """The catalogue's material for `name`, or None. `"#57"`, `"No. 57 stone"` and `"AASHTO 57"` all find No. 57."""
    return _INDEX.get(name.lower().strip()) or _INDEX.get(_norm(name))


def suggest(name: str, n: int = 4) -> list[str]:
    """The catalogue names nearest to an unknown `name`, for an error message: names sharing a word with it first."""
    words = set(_norm(name).split())
    keys = [m.key for m in CATALOG]
    near = [k for k in keys if words & set(_norm(k).split())]
    return (near + [k for k in keys if k not in near])[:n]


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
