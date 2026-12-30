"""The `dirtlathe` command line.

    Understand a program     check, explain, compile
    Try it on a model        sim (the reference simulator)
    Start from a design      plan (LandXML grading model -> dirtlathe program), inspect (what a LandXML file holds),
                             level (design a levelled field), swale (design a drainage swale)
    Price it                 takeoff (cut, fill, import and export, stone, trenches)
    Work with field data     export, terrain, score, nmea
    One page for all of it   ui (import, check, simulate, run, live map, e-stop, fill, in the browser;
                             --remote: on paired phones too)
    Run a site               run (controller), monitor (dashboard), estop, resume (after a stop), deliver (fill),
                             delay (stop work for a cause), obstacle (report a find: rock, material),
                             density (report a compaction test),
                             schedule (files for project managers)
    Connect site sensors     sense (people from cameras, rain from a gauge), terrain --watch (scans as they arrive),
                             wifi-fit (fit the Wi-Fi distance model to a walk)
    Simulate a site          simulate-site, soil-calibrate
    Secure the site          broker (write a secured Mosquitto setup)
    Connect real machines    mavlink, vda5050, nav2, opera; conform (check a machine keeps its side of the wire);
                             drive (one machine, one straight line, for its first movement);
                             preflight (before the bridge: settings, position, known mark, broker), stoptime (time
                             and measure a stop, from the autopilot's own reports), sicklidar (a SICK TiM571 on the
                             machine), blade (a grade box beside AgOpenGPS)

Run `dirtlathe <command> --help` for a command's options. Heavy or optional modules are imported inside the
commands that need them, so `dirtlathe check` starts fast and works with nothing but numpy installed.
"""
from __future__ import annotations

import argparse
import contextlib
import json
import math
import os
import sys
import time
import zlib
from typing import Any

from . import __version__
from .checker import ENUMS, check, has_errors
from .compiler import explain, manifest
from .lexer import DirtlatheSyntaxError
from .parser import parse_file


def load(path: str):
    """Parse and check a `.dirt` file. Diagnostics go to stderr; the process exits with status 2 for a syntax or file
    error and 1 for a program that does not check.
    """
    try:
        prog = parse_file(path)
    except DirtlatheSyntaxError as e:
        print(f"{e}", file=sys.stderr)
        sys.exit(2)
    except OSError as e:
        print(f"dirtlathe: {e}", file=sys.stderr)
        sys.exit(2)
    model, diags = check(prog)
    for d in diags:
        print(d.format(path), file=sys.stderr)
    if has_errors(diags):
        sys.exit(1)
    # Which copy of the program this is, by its text. The controller's heartbeat names it and a machine's bridge
    # compares (`wire.new_sender`): on a site the two read their own copies, on two computers.
    with open(path, "rb") as f:
        model.digest = f"{zlib.crc32(f.read()):08x}"
    return model


def _for_estop(path: str):
    """The program, for `dirtlathe estop`, which needs nothing of it but the site's name. A program that was changed
    during the run and no longer checks must not take the e-stop away, so then the name is read from the text.
    """
    import re
    from types import SimpleNamespace
    try:
        return load(path)
    except (SystemExit, ValueError, RecursionError):
        with contextlib.suppress(OSError), open(path, encoding="utf-8", errors="replace") as f:
            if m := re.search(r"^\s*site\s+(\w+)", f.read(), re.MULTILINE):
                print(f"dirtlathe: the program does not check; e-stop for site '{m.group(1)}' all the same",
                      file=sys.stderr)
                return SimpleNamespace(site={"name": m.group(1)})
        raise


def _delivered(ok: bool, what: str) -> None:
    """End the program, loudly, if a message that people rely on was not confirmed by the broker, or did not come
    back from it (`_heard`)."""
    if not ok:
        sys.exit(f"dirtlathe: {what} WAS NOT DELIVERED: the broker did not confirm it and pass it on. Use the stop on "
                 "the machine. (On the secured broker only `supervisor` and `controller` may send it: a machine's own "
                 "name may not)")


def _heard(bus, topic: str, payload: dict, wait: float = 3.0) -> bool:
    """Whether this message, just published, came back from the broker on `topic`, which `bus` listens to.

    A broker's confirmation says only that it took the message. Mosquitto confirms one that its access rules then
    drop: `dirtlathe estop` under a machine's own name printed "pressed", ended with 0, and reached nobody (tried on
    the secured broker). What the broker passes on it passes back to the sender too, so its coming back is what shows
    that the others were sent it.
    """
    end = time.monotonic() + wait
    while (left := end - time.monotonic()) > 0:
        for t, m in bus.drain(timeout=min(left, 0.2)):
            if (t == topic and isinstance(m, dict) and m.get("headerId") == payload.get("headerId")
                    and m.get("timestamp") == payload.get("timestamp")):
                return True
    return False


VERDICT_S = 4.0                 # how long `dirtlathe obstacle` listens for the controller's stop

# commands that run until stopped: a service manager's SIGTERM must still run their cleanup (hold the
# vehicle, cancel its goal, report it offline), which Python's default SIGTERM action skips
LONG_RUNNING = {"ui", "run", "simulate-site", "monitor", "_role", "mavlink", "vda5050", "opera", "nav2", "nmea",
                "sense", "terrain", "blade", "stoptime", "drive", "record", "sicklidar"}
TIMED = {"mavlink", "drive"}                     # their lines are printed with the time of day (`fieldlog.Stamped`)


def _stop_cleanly_on_sigterm() -> None:
    """Turn SIGTERM into a normal exit, so `finally` blocks run. Only possible on the main thread; elsewhere (tests
    calling `main` from a thread) it does nothing.
    """
    import signal
    import threading

    def stop(signum, frame):
        """Exit with the conventional status for death by signal (128 + signal number)."""
        raise SystemExit(128 + signum)
    if threading.current_thread() is threading.main_thread():
        signal.signal(signal.SIGTERM, stop)


def main(argv=None) -> None:
    """The `dirtlathe` command: parse the arguments, load the program and run the chosen sub-command. `argv` defaults to
    the process arguments; tests pass a list.
    """
    ap = argparse.ArgumentParser(prog="dirtlathe",
                                 description="dirtlathe: an open language for programmable earthmoving")
    ap.add_argument("--version", action="version", version=f"dirtlathe {__version__}")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name, hlp in (("check", "parse and check a program"), ("explain", "describe a program in plain English"),
                      ("compile", "write the execution manifest as JSON"), ("sim", "run the closed-loop simulator")):
        p = sub.add_parser(name, help=hlp)
        p.add_argument("file")
        if name == "compile":
            p.add_argument("-o", "--out", help="output file (default: stdout)")
        if name == "sim":
            p.add_argument("--open-loop", action="store_true", help="one survey, no feedback (for comparison)")
            p.add_argument("--no-events", action="store_true", help="no scripted people, outage or rain")
            p.add_argument("--seed", type=int, default=7)
            p.add_argument("--plot", help="write before/after PNG")
            p.add_argument("--wire", help="write dirtlathe Wire messages as JSON lines")
            p.add_argument("--json", action="store_true", help="print the report as JSON")
            p.add_argument("--quiet", action="store_true", help="no event log")
    add_field_commands(sub)
    a = ap.parse_args(argv)
    from .session import recording
    try:
        with recording(a.cmd, sys.argv[1:] if argv is None else argv, getattr(a, "file", None)):
            _command(a)
    except BrokenPipeError:
        # Whoever read the output has gone (`dirtlathe sim ... | head`). Every command's own cleanup has run by now.
        # Python would trip over the same pipe once more as it closes: give it somewhere to write.
        os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
        sys.exit(141)                                    # as a program ended by SIGPIPE


def _command(a) -> None:
    """Load the program, if the sub-command takes one, and run it."""
    from .session import note
    if a.cmd in STANDALONE:                      # commands that do not start from a program
        if a.cmd in LONG_RUNNING:
            _stop_cleanly_on_sigterm()
        try:
            STANDALONE[a.cmd](a)
        except (ValueError, OSError) as e:
            print(f"dirtlathe {a.cmd}: {e}", file=sys.stderr)
            sys.exit(1)
        return
    model = _for_estop(a.file) if a.cmd == "estop" else load(a.file)
    if a.cmd in LONG_RUNNING:
        _stop_cleanly_on_sigterm()
    if a.cmd in FIELD_COMMANDS:
        with contextlib.ExitStack() as streams:
            if a.cmd in TIMED:
                # Every line these print gets the time of day: they say what a machine did as it did it, and are
                # read afterwards beside the other computer's.
                from .fieldlog import Stamped
                streams.enter_context(contextlib.redirect_stdout(Stamped(sys.stdout)))
                streams.enter_context(contextlib.redirect_stderr(Stamped(sys.stderr)))
            try:
                FIELD_COMMANDS[a.cmd](model, a)
            except (ValueError, OSError) as e:
                print(f"dirtlathe {a.cmd}: {e}", file=sys.stderr)
                sys.exit(1)
        return
    if a.cmd == "check":
        print(f"{a.file}: ok ({len(model.tasks)} tasks, {len(model.machines)} machines, {len(model.rules)} rules)")
    elif a.cmd == "explain":
        print(explain(model))
    elif a.cmd == "compile":
        text = json.dumps(manifest(model), indent=2)
        if a.out:
            with open(a.out, "w") as f:
                f.write(text + "\n")
            print(f"wrote {a.out}")
        else:
            print(text)
    elif a.cmd == "sim":
        from .sim import Events, Sim
        sim = Sim(model, base_dir=os.path.dirname(os.path.abspath(a.file)), seed=a.seed, open_loop=a.open_loop,
                  events=Events.none() if a.no_events else None,
                  log=(lambda *_: None) if a.quiet or a.json else print)
        rep = sim.run(wire_path=a.wire)
        note("report", rep)
        if a.plot:
            sim.plot(a.plot, f"{model.site['name']} ({rep['mode']})")
        if a.json:
            print(json.dumps(rep, indent=2))
        else:
            print_report(rep)


# -- field adapters ------------------------------------------------------------------
def _pair(text: str) -> tuple[float, float]:
    """Two comma-separated numbers, e.g. "34.4459,-85.7197"."""
    a, b = (float(v) for v in text.split(","))
    return a, b


def _four(text: str) -> tuple[float, float, float, float]:
    """Four comma-separated numbers: a rectangle as x0,y0,x1,y1."""
    a, b, c, d = (float(v) for v in text.split(","))
    return a, b, c, d


def _points(text: str) -> list[tuple[float, float]]:
    """A line as points: "x,y x,y ...", at least two of them."""
    pts = [_pair(p) for p in text.split()]
    if len(pts) < 2:
        raise ValueError("a line needs at least two points")
    return pts


def _frame_args(p: argparse.ArgumentParser) -> None:
    """The options, shared by every command that reads or writes real-world coordinates, that say where the site is on
    the earth.
    """
    g = p.add_argument_group("placing the site on the earth")
    g.add_argument("--origin", type=_pair, metavar="LAT,LON", help="WGS84 position of site point (0, 0)")
    g.add_argument("--world-origin", type=_pair, metavar="E,N", default=(0.0, 0.0),
                   help="projected easting,northing of site point (0, 0) (for clouds, surveys, LandXML out)")
    g.add_argument("--world-units", default="m", choices=["m", "ft", "usft"],
                   help="units of projected coordinates and heights in files (default m)")
    g.add_argument("--rotation", type=float, default=0.0, metavar="DEG",
                   help="bearing of the site +y axis, degrees clockwise from north")
    g.add_argument("--dz", type=float, default=0.0, help="site units added to incoming heights")
    g.add_argument("--crs", help="CRS of the projected coordinates, e.g. EPSG:6355 (needs pyproj)")
    g.add_argument("--source-crs", help="CRS of the input file when it differs from --crs "
                   "(GeoTIFF and LAZ declare their own)")


def _frame(grid, a):
    """The coordinate frame described by those options (see geo.Frame)."""
    from .geo import Frame
    from .units import length_unit_si
    lat0, lon0 = a.origin if a.origin else (None, None)
    return Frame(grid.u, a.rotation, lat0, lon0, a.world_origin[0], a.world_origin[1],
                 length_unit_si(a.world_units), a.dz, getattr(a, "crs", None))


def _grid(model, a):
    """The site grid of a program; relative file names in it are looked up next to the `.dirt` file."""
    from .grid import SiteGrid
    return SiteGrid(model, os.path.dirname(os.path.abspath(a.file)))


def _is_survey_csv(path: str) -> bool:
    """A .csv is a survey (Emlid and the like) if it has an Elevation column or is headerless PNEZD/PENZD."""
    with open(path, encoding="utf-8-sig") as f:
        first = f.readline().strip().lower()
    cols = [c.strip() for c in first.split(",")]
    if any(ch.isalpha() for ch in "".join(cols[1:])):
        return "elevation" in cols
    return len(cols) >= 4


def load_ground(path: str, grid, frame, a):
    """Measured ground on the site grid from 'existing', a survey (CSV or GeoJSON), a point cloud, a GeoTIFF DEM or an
    OpenDroneMap project folder."""
    import os

    import numpy as np

    from .pointcloud import fill_gaps, grid_cloud
    from .survey import idw, read_points
    if path == "existing":
        ex = grid.m.site.get("existing") or {}
        if "file" not in ex:
            raise ValueError("the site declares no existing surface")
        return grid.surface(ex, allow_gaps=True), {"source": "existing"}
    if path.lower().endswith(".geojson") or (path.lower().endswith(".csv") and _is_survey_csv(path)):
        s = read_points(path, frame, a.layout)
        z = idw(grid, s.x, s.y, s.z, a.radius / grid.u)
        return z, {"source": "survey", "points": len(s.z),
                   "cells_covered_pct": round(100 * float(np.isfinite(z).mean()), 2)}
    src = getattr(a, "source_crs", None)
    pmf: dict | None = {} if getattr(a, "ground_filter", False) else None
    if os.path.isdir(path):                              # OpenDroneMap project: DTM, else filtered cloud
        dtm = os.path.join(path, "odm_dem", "dtm.tif")
        laz = os.path.join(path, "odm_georeferencing", "odm_georeferenced_model.laz")
        if os.path.exists(dtm):
            path = dtm
        elif os.path.exists(laz):
            path, pmf = laz, pmf if pmf is not None else {}
        else:
            raise ValueError(f"{path}: no odm_dem/dtm.tif or odm_georeferencing/odm_georeferenced_model.laz")
    if path.lower().endswith((".tif", ".tiff")):
        from .surfaces import geotiff_ground
        z = fill_gaps(geotiff_ground(path, grid, frame, src), a.fill)
        return z, {"source": "geotiff", "file": os.path.basename(path),
                   "cells_covered_pct": round(100 * float(np.isfinite(z).mean()), 2)}
    z, info = grid_cloud(path, grid, frame, a.stat, a.ground_only, pmf=pmf, src_crs=src,
                         objects=getattr(a, "objects", False))
    return fill_gaps(z, a.fill), {"source": "point cloud", **info}


def _ground_args(p: argparse.ArgumentParser) -> None:
    """The options, shared by every command that reads measured ground, that say where it comes from and how to grid
    it.
    """
    p.add_argument("--stat", choices=["mean", "min"], default="mean", help="per-cell statistic for clouds")
    p.add_argument("--ground-only", action="store_true", help="LAS/LAZ: keep only class 2 (ground) points")
    p.add_argument("--ground-filter", action="store_true",
                   help="clouds: drop machines, people and brush with a morphological ground filter")
    p.add_argument("--fill", type=int, default=2, metavar="CELLS", help="fill cloud holes up to this deep")
    p.add_argument("--radius", type=float, default=3.0, metavar="M",
                   help="survey CSV: interpolation radius in metres (default 3)")
    p.add_argument("--layout", default="PNEZD", choices=["PNEZD", "PENZD"], help="survey CSV without a header")


def add_field_commands(sub) -> None:
    """Declare every sub-command beyond the four basic ones, with its options."""
    # How this function is laid out: one block per command, each starting with `sub.add_parser(name, help=...)`.
    # The help strings are the user's documentation (`dirtlathe <command> --help` prints them), so they say what an
    # option is for and its unit, not how the code uses it. Options several commands share are added by small
    # helpers (`_frame_args`, `_ground_args`). A new command needs a block here and an entry in FIELD_COMMANDS (or
    # STANDALONE, if it does not start from a program); long-running ones also go in LONG_RUNNING, so a service
    # manager's SIGTERM still runs their cleanup.
    p = sub.add_parser("plan", help="write a dirtlathe program from a grading model (LandXML existing + design)")
    p.add_argument("file", help="LandXML file with the design (and usually the existing) surface")
    p.add_argument("-o", "--out", required=True, help="the .dirt program to write")
    p.add_argument("--design", help="design surface name (default: guessed, e.g. FG, Proposed)")
    p.add_argument("--existing", help="existing surface name (default: guessed, e.g. EG, Existing)")
    p.add_argument("--existing-file", help="existing ground in a separate LandXML file")
    p.add_argument("--fleet", help="dirtlathe machine and probe declarations (default: 2 dozers, roller, mast lidar)")
    p.add_argument("--tolerance", help="finish tolerance, e.g. '0.1 ft' or '3 cm'")
    p.add_argument("--max-cells", type=int, default=40_000, help="grid size limit (default 40000 cells)")
    p.add_argument("--name", help="site name (default: from the file name)")
    p.add_argument("--subgrade", help="the surface under the stone and paving (default: guessed, e.g. Datum)")
    p.add_argument("--soil", help="the site's soil, e.g. 'lean clay' (sets the planner's swell and compaction)")
    p.add_argument("--topsoil", help="topsoil depth stripped first and kept apart, e.g. '6 in'")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("inspect", help="list everything a LandXML file holds, and what `dirtlathe plan` uses")
    p.add_argument("file")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("level", help="design a levelled field from its ground (LandXML or GeoTIFF) and write the "
                                     "dirtlathe program")
    p.add_argument("ground", help="the ground: a LandXML surface, or a GeoTIFF elevation model (USGS 3DEP, drone)")
    p.add_argument("-o", "--out", required=True, help="the .dirt program to write (design files go beside it)")
    p.add_argument("--boundary", help="the field: GeoJSON, KML, KMZ, shapefile or DXF (default: all the ground covers)")
    p.add_argument("--surface", help="surface name, for a LandXML file with several")
    p.add_argument("--min-slope", type=float, default=0.0, metavar="PCT", help="least grade, percent (default 0)")
    p.add_argument("--max-slope", type=float, metavar="PCT", help="steepest grade, percent (default: no limit)")
    p.add_argument("--fall", type=float, metavar="DEG",
                   help="bearing the field should drain toward, degrees clockwise from north (default: the way "
                        "the ground already falls)")
    p.add_argument("--cross-slope", type=float, metavar="PCT", help="limit on the grade across --fall, percent")
    p.add_argument("--cut-fill", type=float, default=1.3, metavar="RATIO",
                   help="cut over fill, to allow for soil packing down in the fills (default 1.3)")
    p.add_argument("--edge", metavar="WIDTH", help="blend into the ground over this width at the edge, e.g. '20 ft'")
    p.add_argument("--units", choices=["ft", "usft", "m"], help="length unit, if the ground file does not say")
    p.add_argument("--height-unit", choices=["ft", "usft", "m"],
                   help="unit of a raster's heights, if it differs from its map unit")
    p.add_argument("--compaction", action="store_true",
                   help="roll the fills to 95 %% (a building pad or yard; cropland is left unrolled)")
    p.add_argument("--fleet", help="dirtlathe machine and probe declarations (default: 2 dozers, mast lidar)")
    p.add_argument("--tolerance", help="finish tolerance, e.g. '0.1 ft' or '3 cm'")
    p.add_argument("--max-cells", type=int, default=40_000, help="grid size limit (default 40000 cells)")
    p.add_argument("--name", help="site name (default: from the output file name)")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("swale", help="design a drainage swale along a line on its ground (LandXML or GeoTIFF) and "
                                     "write the dirtlathe program")
    p.add_argument("ground", help="the ground: a LandXML surface, or a GeoTIFF elevation model (USGS 3DEP, drone)")
    p.add_argument("-o", "--out", required=True, help="the .dirt program to write (design files go beside it)")
    p.add_argument("--line", help="the centreline: a path drawn in Google Earth (KML, KMZ), a GeoJSON LineString "
                                  "a shapefile or DXF polyline")
    p.add_argument("--along", type=_points, metavar="'X,Y X,Y ...'",
                   help="the centreline as points, in the ground file's coordinates or as longitude,latitude")
    p.add_argument("--bottom", default=None, metavar="WIDTH", help="width of the flat bottom (default '4 ft' or "
                                                                   "'1.2 m')")
    p.add_argument("--depth", default=None, metavar="DEPTH", help="least depth below the ground on the centreline "
                                                                  "(default '1 ft' or '0.3 m')")
    p.add_argument("--side-slope", type=float, default=4.0, metavar="RUN",
                   help="side slope as run over rise: 4 is 4:1 (default 4; 0 for upright sides)")
    p.add_argument("--grade", type=float, default=0.5, metavar="PCT",
                   help="least fall along the bottom, percent (default 0.5)")
    p.add_argument("--flow", choices=["forward", "reverse"],
                   help="water runs the way the line is drawn (forward) or against it (default: whichever moves "
                        "less earth)")
    p.add_argument("--surface", help="surface name, for a LandXML file with several")
    p.add_argument("--units", choices=["ft", "usft", "m"], help="length unit, if the ground file does not say")
    p.add_argument("--height-unit", choices=["ft", "usft", "m"],
                   help="unit of a raster's heights, if it differs from its map unit")
    p.add_argument("--fleet", help="dirtlathe machine and probe declarations (default: 2 dozers, mast lidar)")
    p.add_argument("--tolerance", help="finish tolerance, e.g. '0.1 ft' or '3 cm'")
    p.add_argument("--max-cells", type=int, default=100_000, help="grid size limit (default 100000 cells)")
    p.add_argument("--name", help="site name (default: from the output file name)")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("export", help="write a surface or field files for grade-control and guidance tools")
    p.add_argument("file")
    p.add_argument("--to", required=True, choices=["landxml", "dxf", "agd", "agopengps", "geotiff", "geojson"],
                   help="landxml: Cat Grade 3D and most machine control; dxf: 3D faces for any CAD and the "
                        "Trimble, Topcon and Leica office tools; agd: OpenGrade3D; agopengps: field folder; "
                        "geotiff: surface raster (QGIS, GDAL); geojson: boundary, zones, stockpiles")
    p.add_argument("-o", "--out", required=True, help="output file (folder for agopengps)")
    p.add_argument("--surface", choices=["design", "next"], default="next",
                   help="design, or the next-pass target computed from --ground (default)")
    p.add_argument("--ground", default="existing",
                   help="measured ground: 'existing', a survey .csv or .geojson, or a .las/.pcd/.xyz cloud")
    p.add_argument("--benchmark", type=_pair, default=(0.0, 0.0), metavar="X,Y",
                   help="agd: site position of the master benchmark")
    p.add_argument("--json", action="store_true")
    _frame_args(p)
    _ground_args(p)
    p = sub.add_parser("terrain", help="grid a lidar point cloud onto the site and emit a Wire terrain message")
    p.add_argument("file")
    p.add_argument("cloud")
    p.add_argument("--probe", default=None, help="probe name for the message (default: the program's first)")
    p.add_argument("--wire", help="append the terrain message to this JSON-lines file")
    p.add_argument("--landxml", help="also write the gridded scan as a LandXML surface (site coordinates)")
    p.add_argument("--broker", help="publish the terrain message to this MQTT broker, for a running controller")
    p.add_argument("--watch", action="store_true",
                   help="CLOUD is a folder: publish every scan that appears in it, until stopped (needs --broker)")
    p.add_argument("--settle", type=float, default=2.0, metavar="S",
                   help="with --watch: a file counts as complete once it has not changed for S seconds")
    p.add_argument("--objects", action="store_true",
                   help="clouds, with --ground-filter and --broker: also publish the person-sized things standing "
                        "on the ground, as sightings for `dirtlathe sense --tags` to match with phones")
    p.add_argument("--max-seconds", type=float, help=argparse.SUPPRESS)       # for tests: stop --watch after this
    _frame_args(p)
    _ground_args(p)
    p = sub.add_parser("score", help="score a survey against the design inside a zone")
    p.add_argument("file")
    p.add_argument("survey")
    p.add_argument("--zone", required=True)
    p.add_argument("--layout", default="PNEZD", choices=["PNEZD", "PENZD"])
    p.add_argument("--json", action="store_true")
    _frame_args(p)
    p = sub.add_parser("run", help="run the site controller over MQTT (real machines or a simulated site)")
    p.add_argument("file")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--record", help="write every message the controller sends as JSON lines")
    p.add_argument("--real-time", action="store_true", help="no simulated clock: run at wall-clock speed")
    p.add_argument("--expect-sensor", action="append", metavar="NAME",
                   help="a people sensor the site relies on (the --name of a `dirtlathe sense`; may be repeated): "
                        "until it has reported it counts as seeing a person everywhere, so one that never starts "
                        "stops the site (requires a rule using proximity(...); warns at startup if none)")
    p.add_argument("--max-minutes", type=float, default=48 * 60)
    p.add_argument("--status-dir", metavar="DIR", help="keep the schedule files (MS Project XML, P6 XER, CSV, "
                   "calendar, PDF, JSON) current in DIR, for project managers' software")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("schedule", help="write the planned schedule (MS Project XML, P6 XER, CSV, calendar, PDF) "
                                        "from the program run in the simulator")
    p.add_argument("file")
    p.add_argument("-o", "--out", required=True, help="the folder to write the files into")
    p.add_argument("--start", help="when the job starts, local time 'YYYY-MM-DD HH:MM' (default: now)")
    p.add_argument("--baseline-only", action="store_true", help=argparse.SUPPRESS)
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("delay", help="stop the work for a cause (cave-in, weather, ...) and record it for the "
                                     "schedule; `dirtlathe resume` ends it")
    p.add_argument("file")
    p.add_argument("cause", help="weather, cave-in, utility, water, equipment, safety, inspection, survey, or "
                                 "other (a rock or a material: `dirtlathe obstacle`)")
    p.add_argument("--note", default="", help="what happened, in a few words")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("obstacle", help="report something found in the ground (rock, geode, material, ...); the "
                                        "work stops only if no machine here can move it")
    p.add_argument("file")
    p.add_argument("kind", help="rock, geode, boulder, material, debris or other")
    p.add_argument("--size", help="its largest dimension, e.g. '2 ft' or '60 cm'")
    p.add_argument("--mass", help="its mass if known, e.g. '800 kg', '2 tonne' or '1500 lb'")
    p.add_argument("--cannot-move", action="store_true", help="a machine tried and could not move it, or you judge "
                                                              "that none can: the work stops")
    p.add_argument("--at", help="where it is, site coordinates 'x,y'")
    p.add_argument("--note", default="")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("simulate-site", help="start a simulated world, probe and machines as separate processes")
    p.add_argument("file")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--speed", type=float, default=60.0,
                   help="site minutes per wall minute (default 60; above about 100 the messages' own delays, "
                        "minutes of site time by then, distort the job)")
    p.add_argument("--faults", help="JSON fault script (default: person, outage, rain, GNSS, link loss, e-stop)")
    p.add_argument("--quiet", action="store_true")
    p.add_argument("--physics", action="store_true", help="drive machines as PyBullet bodies (try --speed 60)")
    p.add_argument("--soil-table", help="roller compaction curves from `dirtlathe soil-calibrate` (Project Chrono)")
    p = sub.add_parser("mavlink",
                       help="drive an ArduPilot Rover (or any MAVLink ground vehicle) as a dirtlathe machine")
    p.add_argument("file")
    p.add_argument("--machine", required=True, help="the dirtlathe machine this vehicle is")
    p.add_argument("--vehicle", required=True, metavar="URL", help="pymavlink connection, e.g. udpin:0.0.0.0:14550, "
                   "tcp:127.0.0.1:5760, /dev/ttyACM0")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--min-fix", type=int, default=6, choices=range(0, 7), metavar="0-6",
                   help="lowest GPS fix type to work on (6 RTK fixed, 5 float, 3 3D; default 6)")
    p.add_argument("--sim-world", action="store_true", help="part of `dirtlathe simulate-site`: its clock and world")
    _frame_args(p)
    p.add_argument("--no-vehicle-setup", action="store_true",
                   help="leave the vehicle's own parameters and fences alone (default: upload the site boundary and "
                        "exclusion zones as fences and switch on its ground-station failsafe)")
    p.add_argument("--kill-relay", type=int, metavar="N", help="the autopilot relay (0 for RELAY1) wired so the "
                   "engine runs only while it is on: switched on at start, off by an e-stop or on exit, and off by "
                   "the autopilot's kill_watchdog.lua when the bridge falls silent (see docs/FIELD.md)")
    p.add_argument("--fence-margin", type=float, default=10.0, metavar="M", help="turning room around the work area, "
                   "metres (default 10). Make it as small as the machine can turn in")
    p.add_argument("--allow-open-broker", action="store_true", help="start on a broker on another computer that is not "
                   "the secured one (mqtts:// with a name): anybody on that network could then resume the machine")
    g = p.add_argument_group("a blade held by the bridge (for a machine with nobody aboard)")
    g.add_argument("--blade-servo", type=int, metavar="N", help="the autopilot servo output that moves the blade; "
                   "switches blade control on")
    g.add_argument("--blade-height", type=float, metavar="H", help="reported altitude above the cutting edge with "
                   "the blade fully down, site units (measure it with --blade-zero)")
    g.add_argument("--blade-pwm", type=_pair, default=(1100.0, 1900.0), metavar="DOWN,UP",
                   help="pulse widths for fully down and fully up, microseconds (default 1100,1900)")
    g.add_argument("--blade-travel", type=float, default=0.0, metavar="T", help="rise of the edge over the full "
                   "stroke, site units, when the height sensor is on the machine's body (default 0: it rides on "
                   "the blade)")
    g.add_argument("--blade-reach", type=float, default=0.0, metavar="R", help="how far the edge is ahead of the "
                   "reported position, site units (negative for a towed blade)")
    g.add_argument("--blade-gps2", action="store_true", help="take the blade's height from the autopilot's second "
                   "GPS, whose antenna rides on the blade or its frame (default: the vehicle's own position)")
    g.add_argument("--blade-zero", type=float, metavar="Z", help="measure --blade-height: lower the blade onto a "
                   "mark of site elevation Z, print the height, and exit")
    p = sub.add_parser("preflight", help="before `dirtlathe mavlink`: read the autopilot's settings, its position, a "
                                         "known mark and the broker, and say what is not right; it changes nothing")
    p.add_argument("file")
    p.add_argument("--machine", required=True, help="the dirtlathe machine this vehicle is")
    p.add_argument("--vehicle", required=True, metavar="URL", help="pymavlink connection, as for `dirtlathe mavlink` "
                   "(with the bridge stopped, or another port)")
    p.add_argument("--broker", help="also look at the broker, the site e-stop and the clocks")
    p.add_argument("--kill-relay", type=int, metavar="N", help="the engine's kill relay, as for `dirtlathe mavlink`")
    p.add_argument("--min-fix", type=int, default=6, choices=range(0, 7), metavar="0-6",
                   help="the fix that is needed (default 6, RTK fixed)")
    p.add_argument("--mark", type=_pair, metavar="X,Y", help="the GPS antenna stands on a mark at these site "
                   "coordinates: compare")
    p.add_argument("--marks", metavar="FILE", help="keep the readings of the mark in this JSON-lines file, so that the "
                   "second one, ten minutes later, is compared with the first")
    p.add_argument("--fence-margin", type=float, default=10.0, metavar="M", help="as for `dirtlathe mavlink`")
    p.add_argument("--controls", choices=("levers", "one", "wheel", "pedals", "dozer"), help="the drive "
                   "controls the machine has, to compare with what the autopilot is set up for (`dirtlathe controls` "
                   "lists the machines)")
    p.add_argument("--json", action="store_true")
    _frame_args(p)
    p = sub.add_parser("record", help="write every Wire message of the site to a file as it arrives, until Ctrl-C; "
                                      "it only listens, and needs no ground surfaces (a first drive has none)")
    p.add_argument("file")
    p.add_argument("-o", "--out", required=True, metavar="FILE", help="JSON lines, added to if it is there")
    p.add_argument("--broker", default="localhost:1883")
    p = sub.add_parser("fieldlog", help="gather a day in the field into one dated folder: the logs and the program "
                                        "given, the versions installed, and with --vehicle the autopilot's settings")
    p.add_argument("folder", help="where the day's folder is made")
    p.add_argument("files", nargs="*", help="bridge.log, drive.log, stops.jsonl, marks.jsonl, the program ...")
    p.add_argument("--vehicle", metavar="URL", help="also read every parameter of the autopilot on this port (one "
                   "the bridge does not use, or with the bridge stopped): it only asks and listens")
    p = sub.add_parser("learn", help="gather a run into one dated folder: the records dirtlathe keeps of its own "
                                     "sessions, and the logs, messages, stops and videos given; and report what in "
                                     "them is worth improving. It changes no program, setting or limit, and sends "
                                     "nothing anywhere")
    p.add_argument("folder", help="where the run's folder is made; earlier runs in it are compared with")
    p.add_argument("files", nargs="*", help="wire.jsonl, stops.jsonl, bridge.log, a video, or a whole folder, such as "
                   "the one `learn` made on the machine's computer")
    p.add_argument("--label", default="", metavar="TEXT", help="what this run was (\"run 3 RC kill\")")
    p.add_argument("--since", type=float, default=24.0, metavar="H", help="take the sessions of this computer that "
                   "were still going in the last H hours (default 24; 0: none of them)")
    p.add_argument("--vehicle", metavar="URL", help="also read every parameter of the autopilot on this port, as for "
                   "`dirtlathe fieldlog`")
    p = sub.add_parser("fieldkit", help="write the files a first field test starts from into a folder: the program "
                                        "for a first drive, the autopilot's settings and its two scripts "
                                        "(docs/FIELD_SETUP.md says what to do with them)")
    p.add_argument("folder", help="where to write them (made if it is not there)")
    p.add_argument("--overwrite", action="store_true", help="replace files that are already there")
    p = sub.add_parser("controls", help="how the machines of each class and maker are driven, from their manuals, and "
                                        "which of the field kit's autopilot settings fit")
    p.add_argument("--class", dest="cls", choices=sorted(ENUMS["machine.class"]), help="only this class of machine")
    p.add_argument("--brand", help="only this maker")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("stoptime", help="time a stop of an ArduPilot vehicle and measure how far it goes, from its own "
                                        "reports on a second telemetry port; it only listens")
    p.add_argument("--vehicle", metavar="URL", help="pymavlink connection on a port the bridge does not use, e.g. "
                   "/dev/ttyUSB0, udpin:0.0.0.0:14551")
    p.add_argument("--name", default="stop", help="which stop this is, for the record (\"RC kill\")")
    p.add_argument("--do", metavar="COMMAND", help="the command that gives the stop, run at the moment the clock "
                   "starts, e.g. \"dirtlathe estop site.dirt\" (default: press Enter as you give it)")
    p.add_argument("--standing", type=float, metavar="S", help="measure a machine that stands still for S seconds: "
                   "does its position wander enough for the bridge to cut the engine for nothing?")
    p.add_argument("--record", metavar="FILE", help="add the result to this JSON-lines file")
    p.add_argument("--show", metavar="FILE", help="print a file written with --record as the checklist's table, and "
                   "exit")
    p.add_argument("--limit", type=float, default=2.0, metavar="S", help="the longest a stop may take (default 2)")
    p.add_argument("--watch", type=float, default=60.0, metavar="S", help="how long to watch afterwards that it does "
                   "not set off again (default 60)")
    p.add_argument("--kill-relay", type=int, default=0, metavar="N", help="the engine's kill relay, as in "
                   "`dirtlathe mavlink` (default 0: RELAY1)")
    p = sub.add_parser("sicklidar", help="a SICK TiM571 lidar on an ArduPilot machine: read it over Ethernet and tell "
                                         "the autopilot how far things are (never yet run against a real one)")
    p.add_argument("--host", default="192.168.0.1", help="the lidar's address (default 192.168.0.1, as SICK delivers "
                                                         "it)")
    p.add_argument("--port", type=int, default=2112, help="its TCP port (default 2112)")
    p.add_argument("--vehicle", metavar="URL", help="pymavlink connection to the autopilot, on a port the bridge does "
                   "not use, e.g. /dev/ttyACM1")
    p.add_argument("--bench", action="store_true", help="the bench test instead: is the lidar sound, and does it see a "
                   "box where one is put? Needs no autopilot")
    p.add_argument("--seconds", type=float, default=10.0, metavar="S", help="with --bench: how long to listen "
                   "(default 10)")
    p.add_argument("--no-box", action="store_true", help="with --bench: leave out the box, for want of a person at the "
                   "keyboard. The test is then not passed")
    p = sub.add_parser("blade", help="a grade box that works alone, beside AgOpenGPS: hold a blade to the next-pass "
                                     "surface through an OpenGrade valve board")
    p.add_argument("file")
    p.add_argument("--valve", required=True, metavar="LINK",
                   help="the lift valve board: serial:PORT (Nano, USB) or udp://ADDRESS (Teensy, network)")
    p.add_argument("--tilt-valve", metavar="LINK", help="a second valve board, on the tilt cylinder")
    p.add_argument("--gnss", required=True, metavar="LINK",
                   help="the blade antenna's sentences ($PAOGI, $PANDA, or GGA with a two-antenna receiver's "
                        "$GNHPR): serial:PORT[:BAUD], tcp://HOST:PORT, udp://:PORT, or udp://SENDER:PORT to hear "
                        "one sender only; or 'board' for a Teensy valve board's own antenna")
    p.add_argument("--box", metavar="FILE", help="where --zero and --calibrate keep what they measure (JSON)")
    p.add_argument("--zero", type=float, metavar="Z",
                   help="measure the antenna's height: stand the cutting edge, level, on ground of site elevation Z; "
                        "written to --box")
    p.add_argument("--calibrate", choices=["lift", "tilt"],
                   help="measure a valve and work out its board's settings: blade in the air near the middle of its "
                        "travel, work switch on, everyone clear; written to --box")
    p.add_argument("--machine", help="the machine whose `blade` is the length of the cutting edge (default: the "
                                     "program's only machine with one)")
    p.add_argument("--mast", type=float, default=0.0, metavar="LEN",
                   help="the antenna's true height above the cutting edge, site units, to correct for the mast "
                        "leaning with the blade (default 0: no correction)")
    p.add_argument("--reach", type=float, default=0.0, metavar="LEN",
                   help="how far the cutting edge is ahead of the antenna, site units (default 0)")
    p.add_argument("--heading-offset", type=float, default=0.0, metavar="DEG",
                   help="degrees added to a two-antenna heading to get the direction of travel. Antennas side by "
                        "side: -90 if the second is to the right of the first, 90 if to the left (0 if the board "
                        "already allows for it)")
    p.add_argument("--roll-invert", action="store_true",
                   help="a board's roll is positive with the left side down (a receiver's own $GNHPR needs only "
                        "--heading-offset)")
    p.add_argument("--allow-float", action="store_true", help="grade on an RTK float position too")
    p.add_argument("--hold-on-loss", action="store_true",
                   help="when the position is lost, leave the blade where it is in place of lifting it")
    p.add_argument("--with-agopengps", type=int, nargs="?", const=8888, metavar="PORT",
                   help="grade only while AgOpenGPS says it is steering (heard on this UDP port, default 8888)")
    p.add_argument("--seconds", type=float, help=argparse.SUPPRESS)        # for tests: stop after this long
    _frame_args(p)
    p = sub.add_parser("conform", help="check that a machine keeps its side of dirtlathe Wire (it will drive short "
                                       "passes: clear the area)")
    p.add_argument("file")
    p.add_argument("--machine", required=True, help="the machine to check, as the program names it")
    p.add_argument("--window", required=True, type=_four, metavar="X0,Y0,X1,Y1",
                   help="a clear strip of the site the machine may drive along, site coordinates")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--timeout", type=float, default=120.0, metavar="S", help="how long one pass may take")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("drive", help="drive one machine in a straight line to a point, without digging, for the first "
                                     "movement and for trying the stops (IT DRIVES: clear the area)")
    p.add_argument("file")
    p.add_argument("--machine", required=True, help="the machine, as the program names it")
    p.add_argument("--to", required=True, type=_pair, metavar="X,Y", help="where to, site coordinates")
    p.add_argument("--mph", type=float, default=1.0, help="its speed at most (default 1; never above its max_speed)")
    p.add_argument("--broker", default="localhost:1883")
    p = sub.add_parser("vda5050", help="drive a VDA 5050 3.0 mobile robot as a dirtlathe machine")
    p.add_argument("file")
    p.add_argument("--machine", required=True, help="the dirtlathe machine this robot is")
    p.add_argument("--manufacturer", required=True)
    p.add_argument("--serial", required=True, help="the robot's serialNumber")
    p.add_argument("--interface", default="uagv", help="first MQTT topic level (default uagv)")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--sim-world", action="store_true", help="part of `dirtlathe simulate-site`: its clock and world")
    p = sub.add_parser("resume", help="restart machines after an e-stop or a stop: the deliberate human step")
    p.add_argument("file")
    p.add_argument("--machine", help="one machine (default: the whole site)")
    p.add_argument("--reason", default="resumed by operator")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("ui", help="the whole site on one local web page: import, check, simulate, run, e-stop")
    p.add_argument("--dir", default="~/dirtlathe-sites", help="the work folder, one folder per site "
                   "(default ~/dirtlathe-sites)")
    p.add_argument("--broker", default="localhost:1883", help="the site's MQTT broker, for runs")
    p.add_argument("--port", type=int, default=8090, help="the page's port on this computer (default 8090)")
    p.add_argument("--monitor-port", type=int, default=8091, help="the live map's port during a run (default 8091)")
    p.add_argument("--no-browser", action="store_true", help="do not open the page in a browser")
    g = p.add_argument_group("phones and other devices (see docs/RUNTIME.md)")
    g.add_argument("--remote", type=int, nargs="?", const=8443, metavar="PORT",
                   help="also serve the page over HTTPS on the site network, to devices paired by QR code "
                        "(default port 8443)")
    g.add_argument("--address", help="the address devices reach this computer by (default: its address on the "
                                     "site network; a VPN or Tailscale name works too)")
    g.add_argument("--cert", help="a certificate the devices already trust (e.g. from `tailscale cert`), with --key; "
                                  "by default one is made and kept in the work folder")
    g.add_argument("--key", help="the key of --cert")
    p = sub.add_parser("deliver", help="tell the controller that fill or stone has been tipped at a stockpile")
    p.add_argument("file")
    p.add_argument("stockpile", help="the stockpile's name in the program")
    p.add_argument("volume", type=float, help="how much, in --unit")
    p.add_argument("--unit", default="yd3", help="yd3 (default), m3 or ft3; or by weight: ton (US), tonne, lb, kg")
    p.add_argument("--total", action="store_true",
                   help="the volume is all the stockpile now holds (after measuring it), not an addition")
    p.add_argument("--loose", action="store_true",
                   help="the volume is as it lies in the truck or the pile, not bank volume")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("density", help="report a field density test: one that fails holds the zone back until its "
                                       "retest passes")
    p.add_argument("file")
    p.add_argument("zone", help="the zone's name in the program")
    p.add_argument("percent", type=float, nargs="?", help="the result, in percent of the reference (Proctor) density")
    p.add_argument("--at", metavar="X,Y", type=_pair, help="where it was taken, in site coordinates (a retest within "
                                                           "3 m of a failed test makes it good)")
    p.add_argument("--strike", action="store_true", help="take back the zone's last test, entered by mistake")
    p.add_argument("--note", default="", help="e.g. the test's number, or the lift")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("takeoff", help="quantities before the job: cut, fill, import and export, stone by weight, "
                                       "trenches, truck loads")
    p.add_argument("file")
    p.add_argument("--truck", metavar="VOLUME", help="the loose load of one truck, e.g. '14 yd3', to count loads")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("estop", help="press (or release) the site e-stop from the supervisor's computer")
    p.add_argument("file")
    p.add_argument("--release", action="store_true", help="release it; machines stay stopped until `dirtlathe resume`")
    p.add_argument("--reason", help="why (default: pressed, or released, by operator)")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("broker", help="write a secured Mosquitto setup for the site: certificates, a password per "
                                      "client, access rules, and an install script")
    p.add_argument("file")
    p.add_argument("--host", required=True, help="the name or address clients will connect to")
    p.add_argument("--address", action="append", default=[], metavar="NAME_OR_IP",
                   help="another name or address of the same computer (repeatable)")
    p.add_argument("--out", default="broker", help="folder to write (default: broker); a rerun keeps its "
                                                   "certificate authority and passwords")
    p.add_argument("--etc", default="/etc/mosquitto", help="where install.sh puts the files (default: /etc/mosquitto)")
    p.add_argument("--port", type=int, default=8883)
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("sense", help="site sensors as Wire messages: people from Frigate cameras and from their "
                                     "phones or trackers, rain from rtl_433")
    p.add_argument("file")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--tags", help='people by what they carry: JSON file, {"people": {"sam": {"owntracks": '
                                  '"sam/phone", "wifi": "aa:bb:cc:dd:ee:ff", "meshtastic": "!a1b2c3d4"}}, "wifi": '
                                  '{"aps": {"barn": {"x": 40, "y": 120}}}} (see docs/FIELD.md)')
    p.add_argument("--areas", help='people: JSON file placing Frigate\'s cameras and zones on the site, '
                                   '{"cameras": {"yard": {"x": 80, "y": 50, "radius": 60, "zones": {...}}}}')
    p.add_argument("--frigate-prefix", default="frigate", help="Frigate's MQTT topic prefix")
    p.add_argument("--rain", nargs="?", const="rtl_433/+/events", metavar="TOPIC",
                   help="rain: rtl_433's events topic (default rtl_433/+/events)")
    p.add_argument("--gauge", metavar="MODEL[:ID]", help="the rain gauge to use (default: the first one heard)")
    p.add_argument("--name", default="sense", help="this sensor's name in the messages")
    p.add_argument("--max-seconds", type=float, help=argparse.SUPPRESS)       # for tests
    p.add_argument("--json", action="store_true")
    _frame_args(p)
    p = sub.add_parser("wifi-fit", help="fit the Wi-Fi distance model to a walk: a CSV of distance in metres and "
                                        "signal in dBm, one pair per line")
    p.add_argument("walk", help="CSV file: distance_m,rssi_dbm")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("nav2", help="drive any ROS 2 vehicle that runs Nav2 as a dirtlathe machine")
    p.add_argument("file")
    p.add_argument("--machine", required=True, help="the dirtlathe machine this is")
    p.add_argument("--namespace", required=True, help="the vehicle's ROS namespace")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--map-offset", default="0,0,0", metavar="X,Y,Z", help="site origin in the map frame (m)")
    p.add_argument("--map-yaw", type=float, default=0.0, help="site +x axis in the map frame (deg)")
    p.add_argument("--sim-world", action="store_true", help="part of `dirtlathe simulate-site`: its clock and world")
    p = sub.add_parser("opera", help="drive an OPERA (ROS 2) machine as a dirtlathe machine: IC120 carrier, ZX200")
    p.add_argument("file")
    p.add_argument("--machine", required=True, help="the dirtlathe machine this is")
    p.add_argument("--namespace", required=True, help="the machine's ROS namespace, e.g. ic120 or zx200")
    p.add_argument("--kind", choices=["carrier", "excavator"], default="carrier")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--dump", action="store_true", help="carrier: raise the vessel at the deposit (com3_msgs)")
    p.add_argument("--urdf", help="excavator: URDF file (default: /<ns>/robot_description)")
    p.add_argument("--map-offset", default="0,0,0", metavar="X,Y,Z", help="site origin in the map frame (m)")
    p.add_argument("--map-yaw", type=float, default=0.0, help="site +x axis in the map frame (deg)")
    p.add_argument("--sim-world", action="store_true", help="part of `dirtlathe simulate-site`: its clock and world")
    p = sub.add_parser("soil-calibrate", help="roller compaction per pass from Project Chrono's SCM soil model")
    p.add_argument("file")
    p.add_argument("--machine", required=True, help="the roller (its drum width comes from the program)")
    p.add_argument("--mass", required=True, help="operating mass, e.g. 10t or 22000lb")
    p.add_argument("--diameter", required=True, help="drum diameter, e.g. 1.5m or 59in")
    p.add_argument("--passes", type=int, default=8)
    p.add_argument("--soil", help="JSON of SCM soil parameters (default: an illustrative sandy loam)")
    p.add_argument("-o", "--out", required=True)
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("monitor", help="live web dashboard for a site, or a replay page from a recording")
    p.add_argument("file")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--host", default="127.0.0.1",
                   help="address to listen on; 0.0.0.0 lets other machines (a Prometheus server) reach it")
    p.add_argument("--record", help="record dashboard frames as JSON lines (about a gigabyte a day on a busy site: "
                                    "see that the disk has room)")
    p.add_argument("--mcap", help="record every Wire message to this MCAP file (for Lichtblick, PlotJuggler)")
    p.add_argument("--replay", help="a recording to turn into a self-contained page (with --html)")
    p.add_argument("--html", help="where to write the replay page")
    p.add_argument("--split", action="store_true", help="write a folder: index.html + run.json")
    p.add_argument("--photo", help="an aerial photo to draw under the map: PNG or JPEG with its world file, or a "
                                   "GeoTIFF, in site coordinates (default: one found beside the program)")
    p = sub.add_parser("_role", help=argparse.SUPPRESS)
    p.add_argument("file")
    p.add_argument("--role", required=True, choices=["world", "probe", "machine"])
    p.add_argument("--soil-table")
    p.add_argument("--broker", default="localhost:1883")
    p.add_argument("--speed", type=float, default=600.0)
    p.add_argument("--faults")
    p.add_argument("--name")
    p.add_argument("--index", type=int, default=0)
    p.add_argument("--physics", action="store_true")
    p = sub.add_parser("nmea", help="turn a receiver's position sentences (GGA, $PANDA, $PAOGI) into Wire state "
                                    "messages")
    p.add_argument("file")
    p.add_argument("input", nargs="?", default="-",
                   help="NMEA file, - for stdin, tcp://host:port (RTKLIB str2str/rtkrcv, RTKBase, a receiver), or "
                        "udp://:port (an AgOpenGPS GPS board: port 9999; udp://sender:port to hear one board only)")
    p.add_argument("--machine", required=True)
    p.add_argument("-o", "--out", help="write JSON lines here (default stdout)")
    p.add_argument("--broker", help="publish the states to this MQTT broker instead of writing them")
    _frame_args(p)


def cmd_plan(a) -> None:
    """`dirtlathe plan`: write a dirtlathe program from a grading model, then check what was written."""
    from .plan import plan
    try:
        r = plan(a.file, a.out, a.design, a.existing, a.existing_file, a.fleet, a.tolerance, a.max_cells, a.name,
                 subgrade=a.subgrade, soil=a.soil, topsoil=a.topsoil)
    except (ValueError, OSError) as e:
        print(f"dirtlathe plan: {e}", file=sys.stderr)
        sys.exit(1)
    load(r["out"])          # parses and checks; exits with the diagnostics if the program is wrong
    r["check"] = "ok"
    _show(r, a.json)


def cmd_inspect(a) -> None:
    """`dirtlathe inspect`: everything a LandXML file holds, part by part, with what `dirtlathe plan` does with
    each (see `landxml_data`)."""
    from . import landxml_data
    try:
        info = landxml_data.read(a.file)
    except (ValueError, OSError, SyntaxError) as e:
        print(f"dirtlathe inspect: {e}", file=sys.stderr)
        sys.exit(1)
    if a.json:
        print(json.dumps(info, indent=1, default=str))
    else:
        print("\n".join(landxml_data.report(info)))


def cmd_level(a) -> None:
    """`dirtlathe level`: design a levelled field from its ground, write the program, then check what was written."""
    from .level import level
    try:
        r = level(a.ground, a.out, a.surface, a.boundary, a.units, a.height_unit, a.min_slope, a.max_slope,
                  a.fall, a.cross_slope, a.cut_fill, a.edge, a.fleet, a.tolerance, a.max_cells, a.name,
                  a.compaction)
    except (ValueError, OSError) as e:
        print(f"dirtlathe level: {e}", file=sys.stderr)
        sys.exit(1)
    load(r["out"])          # parses and checks; exits with the diagnostics if the program is wrong
    r["check"] = "ok"
    _show(r, a.json)


def cmd_swale(a) -> None:
    """`dirtlathe swale`: design a swale along a line, write the program, then check what was written."""
    from .swale import swale
    try:
        r = swale(a.ground, a.out, a.along, a.line, a.surface, a.units, a.height_unit, a.bottom, a.depth,
                  a.side_slope, a.grade, a.flow, a.fleet, a.tolerance, a.max_cells, a.name)
    except (ValueError, OSError) as e:
        print(f"dirtlathe swale: {e}", file=sys.stderr)
        sys.exit(1)
    load(r["out"])          # parses and checks; exits with the diagnostics if the program is wrong
    r["check"] = "ok"
    _show(r, a.json)


def cmd_export(model, a) -> None:
    """`dirtlathe export`: write the design, or the next-pass target computed from measured ground, in a format field
    tools load (LandXML, DXF, OpenGrade3D, AgOpenGPS, GeoTIFF, GeoJSON).
    """
    from . import export
    from .target import next_target
    grid = _grid(model, a)
    frame = _frame(grid, a)
    design = grid.surface(model.site["design"], allow_gaps=True)
    out: dict = {"to": a.to, "out": a.out}
    if a.to == "agopengps":
        out.update(export.agopengps(a.out, grid, frame))
    elif a.to == "geojson":
        import json as _json

        from .surfaces import site_geojson
        fc = site_geojson(model, grid, frame)
        with open(a.out, "w") as fh:
            _json.dump(fc, fh)
        out["features"] = len(fc["features"])
    else:
        ground = design
        if a.surface != "design" or a.to == "agd":
            ground, out["ground"] = load_ground(a.ground, grid, frame, a)
        if a.surface == "design":
            surf = design
        else:
            surf, ti = next_target(grid, design, ground)
            out["target"] = ti
        if a.to == "landxml":
            world = frame if (a.world_origin != (0.0, 0.0) or a.rotation or a.dz) else None
            out["triangles"] = export.landxml(a.out, grid, surf, world,
                                              "FG" if a.surface == "design" else "DIRTLATHE_NEXT", a.world_units)
            out["coordinates"] = "projected" if world else "site"
        elif a.to == "dxf":
            world = frame if (a.world_origin != (0.0, 0.0) or a.rotation or a.dz) else None
            out["faces"] = export.dxf(a.out, grid, surf, world, "FG" if a.surface == "design" else "DIRTLATHE_NEXT")
            out["coordinates"] = "projected" if world else "site"
        elif a.to == "geotiff":
            from .surfaces import write_geotiff
            write_geotiff(a.out, surf, grid, frame)
            out["cells"] = int(surf.size)
        else:
            out["grid_points"] = export.agd(a.out, grid, ground, surf, frame, a.benchmark)
    _show(out, a.json)


# The files `terrain --watch` takes for scans; anything else that appears in the folder is ignored.
SCAN_TYPES = (".las", ".laz", ".pcd", ".xyz", ".csv", ".geojson", ".tif", ".tiff")


def cmd_terrain(model, a) -> None:
    """`dirtlathe terrain`: grid measured ground onto the site and hand it on as a dirtlathe Wire terrain message (to a
    file and/or a broker) and/or a LandXML surface. With `--watch`, do so for every scan that appears in a folder.
    """
    import json as _json

    from . import wire
    from .landxml import write_grid_tin
    grid = _grid(model, a)
    frame = _frame(grid, a)
    site = model.site["name"]
    probe = a.probe or next(iter(model.probes), "probe")
    topic = wire.topic(site, None, "terrain")

    def message(path: str, seq: int):
        """Grid one scan. The message is stamped with the file's time: when the scan was taken, not when it was
        processed. The controller needs that to know which passes the scan already shows.
        """
        z, info = load_ground(path, grid, frame, a)
        if a.objects:
            # The things standing on the ground in this scan, as a sightings picture (see dirtlathe.tags). It goes out
            # with the terrain message, on its own topic, and is not part of dirtlathe Wire.
            info["sightings"] = (f"sightings/{probe}", {"t": os.path.getmtime(path), "objects": [
                {k: o[k] for k in ("x", "y", "r")} for o in info.get("objects", [])]})
        return z, info, wire.terrain(site, probe, seq, (grid.x0, grid.y0), grid.cell, grid.shape,
                                     data=wire.encode_heights(z), ts=os.path.getmtime(path))

    if a.objects and not (a.broker and a.ground_filter):
        raise ValueError("--objects needs --ground-filter and --broker")

    if a.watch:
        if not a.broker or not os.path.isdir(a.cloud):
            raise ValueError("--watch needs --broker and a folder to watch")
        _watch_scans(a, topic, message)
        return
    z, info, msg = message(a.cloud, 1)
    seen = info.pop("sightings", None)
    if a.wire:
        with open(a.wire, "a", encoding="utf-8") as f:
            f.write(_json.dumps({"topic": topic, "payload": msg}) + "\n")
        info["wire"] = a.wire
    if a.landxml:
        write_grid_tin(a.landxml, "SCAN", grid.xs, grid.ys, z, grid.unit)
        info["landxml"] = a.landxml
    if a.broker:
        from .runtime.bus import Bus
        bus = Bus(a.broker, f"dirtlathe-terrain-{os.getpid()}").start([])
        try:
            bus.pub(topic, msg, qos=1, wait=10.0)
            if seen:
                bus.pub(seen[0], seen[1], qos=1, wait=10.0)
        finally:
            bus.stop()
        info["published"] = topic
    _show(info, False)


def _watch_scans(a, topic: str, message) -> None:
    """Publish each scan file that appears in the folder `a.cloud`, oldest first, until stopped.

    This is how a mast lidar or a drone-mapping computer feeds a running site: it writes scan files into a
    folder, by whatever means it has. Of the files already there at the start only the newest is published: it
    is the current ground. A file is taken once it has stopped changing for `a.settle` seconds, since the writer
    may still be writing it. A file that cannot be read is reported and skipped, never retried.
    """
    from .runtime.bus import Bus

    def scans() -> dict[str, float]:
        """The scan files in the folder now, with their modification times."""
        out = {}
        for e in os.scandir(a.cloud):
            if e.is_file() and e.name.lower().endswith(SCAN_TYPES):
                out[e.path] = e.stat().st_mtime
        return out

    done = scans()
    newest = max(done, key=lambda path: done[path], default=None)
    if newest is not None:
        del done[newest]
    bus = Bus(a.broker, f"dirtlathe-terrain-{os.getpid()}").start([])
    seq = int(time.time())
    end = time.time() + a.max_seconds if a.max_seconds else float("inf")
    try:
        while time.time() < end:
            for path, mtime in sorted(scans().items(), key=lambda kv: kv[1]):
                if done.get(path) == mtime or time.time() - mtime < a.settle:
                    continue
                done[path] = mtime
                seq += 1
                try:
                    _, info, msg = message(path, seq)
                except (ValueError, OSError) as e:
                    print(f"dirtlathe terrain: skipped {path}: {e}", file=sys.stderr, flush=True)
                    continue
                bus.pub(topic, msg, qos=1, wait=10.0)
                if "sightings" in info:
                    bus.pub(info["sightings"][0], info["sightings"][1], qos=1, wait=10.0)
                print(f"published {os.path.basename(path)} ({info.get('source', 'scan')})", flush=True)
            for path in set(done) - set(scans()):               # forget files that were removed
                del done[path]
            time.sleep(0.5)
    finally:
        bus.stop()


def cmd_score(model, a) -> None:
    """`dirtlathe score`: how much of a zone a survey shows within tolerance of the design. This is the number a field
    test is judged by.
    """
    from .survey import read_points, score
    grid = _grid(model, a)
    frame = _frame(grid, a)
    z = model.zones.get(a.zone)
    if z is None or "polygon" not in (z.get("area") or {}):
        raise ValueError(f"no polygon zone named {a.zone!r}")
    tol = z["tolerance"].to(grid.unit) if z.get("tolerance") else 0.1 / (grid.u / 0.3048)
    design = grid.surface(model.site["design"], allow_gaps=True)
    s = read_points(a.survey, frame, a.layout)
    r = score(grid, design, s, z["area"]["polygon"], tol)
    r.update({"zone": a.zone, "tolerance": tol, "units": grid.unit})
    _show(r, a.json)


def cmd_nmea(model, a) -> None:
    """`dirtlathe nmea`: turn a receiver's position sentences (file, stdin, TCP or UDP) into machine state messages,
    written as JSON lines or published to MQTT.
    """
    import json as _json

    from . import wire
    from .survey import nmea_states
    grid = _grid(model, a)
    frame = _frame(grid, a)
    src: Any               # a text file, a socket's file, or a generator of lines: each has close()
    if a.input.startswith("tcp://"):
        import socket
        host, _, port = a.input[6:].rpartition(":")
        conn = socket.create_connection((host or "localhost", int(port)), timeout=30)
        src = conn.makefile("r", encoding="ascii", errors="replace")
    elif a.input.startswith("udp://"):
        from .survey import udp_lines
        sender, _, port = a.input[6:].rpartition(":")
        src = udp_lines(int(port), only=sender or None)
    else:
        src = sys.stdin if a.input == "-" else open(a.input, encoding="ascii", errors="replace")  # noqa: SIM115
    bus = None
    if a.broker:
        from .runtime.bus import Bus
        bus = Bus(a.broker, f"dirtlathe-nmea-{a.machine}-{os.getpid()}").start([])
    dst = open(a.out, "w", encoding="utf-8") if a.out else sys.stdout  # noqa: SIM115
    try:
        topic = wire.topic(model.site["name"], a.machine, "state")
        for msg in nmea_states(src, frame, model.site["name"], a.machine):
            if bus is not None:
                bus.pub(topic, msg)
            else:
                dst.write(_json.dumps({"topic": topic, "payload": msg}) + "\n")
                dst.flush()
    finally:
        if src is not sys.stdin:
            src.close()
        if dst is not sys.stdout:
            dst.close()
        if bus is not None:
            bus.stop()


def _show(d: dict, as_json: bool) -> None:
    """Print a result: as JSON, or as `key: value` lines with one level of nesting."""
    if as_json:
        print(json.dumps(d, indent=2))
        return
    for k, v in d.items():
        if isinstance(v, dict):
            print(f"{k}:")
            for k2, v2 in v.items():
                print(f"  {k2}: {v2}")
        else:
            print(f"{k}: {v}")


def cmd_run(model, a) -> None:
    """`dirtlathe run`: run the site controller against the machines on an MQTT broker until every task is done."""
    from .runtime.controller import run_controller
    if a.real_time:
        from .drive import controller_there
        if controller_there(a.broker, model.site["name"]):
            # A machine that hears two controllers stops. Better said here than found out on the site.
            raise ValueError("another controller is running on this broker (`dirtlathe run`, `drive` or `conform`): "
                             "stop it first")
    r = run_controller(model, os.path.dirname(os.path.abspath(a.file)), a.broker, a.record, a.max_minutes,
                       wait_for_clock=not a.real_time, status_dir=a.status_dir, program=a.file,
                       expect_sensors=tuple(a.expect_sensor or ()))
    r.pop("log", None)
    from .session import note
    note("report", r)
    if a.json:
        print(json.dumps(r, indent=2))


def cmd_schedule(model, a) -> None:
    """`dirtlathe schedule`: the planned schedule, from the program run in the simulator with nothing going wrong,
    written in every format project managers' software imports. Its task IDs are the ones a run's status files use,
    so a tool that imported the plan updates the same activities.
    """
    from . import schedule as sch
    base = os.path.dirname(os.path.abspath(a.file))
    key = sch.program_key(a.file, model)
    plan = sch.baseline_minutes(model, base)
    os.makedirs(a.out, exist_ok=True)
    cache = os.path.join(a.out, f".baseline-{key}.json")
    with open(cache + ".part", "w", encoding="utf-8") as f:
        json.dump(plan, f)
    os.replace(cache + ".part", cache)
    if a.baseline_only:
        return
    start = time.mktime(time.strptime(a.start, "%Y-%m-%d %H:%M")) if a.start else time.time()
    from .sim import Sim
    Sim(model, base, log=lambda s: None)            # adds the fill the program left out, as the run will
    s = sch.build(model, start, start, {}, {}, {}, plan, [], "planned")
    paths = sch.write_all(s, a.out)
    _show({"tasks": len(s.tasks), "start": sch._local(s.start), "finish": sch._local(s.finish),
           "files": paths}, a.json)


def cmd_delay(model, a) -> None:
    """`dirtlathe delay`: stop the work for a cause. Every machine stops at once (a site stop on the safety topic,
    as `dirtlathe estop` does, without the e-stop's latch), and the controller records the stoppage with its cause
    and note in the schedule files. `dirtlathe resume` restarts the work and ends the stoppage.
    """
    from . import wire
    from .runtime.bus import Bus
    from .schedule import CAUSES
    cause = a.cause.lower()
    if cause not in CAUSES:
        sys.exit(f"dirtlathe: the cause is one of {', '.join(CAUSES)}")
    if cause in ("rock", "material"):
        # A rock or a material stops the work only if no machine here can deal with it: that is judged, not chosen.
        sys.exit(f"dirtlathe: a {cause} stops the work only if no machine here can move or handle it. Report it "
                 f"with `dirtlathe obstacle {a.file} {cause} --size '2 ft'` (or --cannot-move if a machine tried "
                 "and could not): it stops the work if it must")
    site = model.site["name"]
    topic = wire.topic(site, None, "safety")
    bus = Bus(a.broker, f"dirtlathe-delay-{os.getpid()}").start([topic])
    try:
        seq, now = int(time.time()), time.time()
        reason = f"{CAUSES[cause]}" + (f": {a.note}" if a.note else "")
        stop = wire.safety(site, seq, "stop", reason, ts=now)
        sent = bus.pub(topic, stop, qos=1, wait=5.0) and _heard(bus, topic, stop)
        bus.pub(wire.topic(site, None, "delay"), wire.delay(site, seq, cause, a.note, True, ts=now), qos=1,
                retain=True, wait=5.0)
    finally:
        bus.stop()
    _delivered(sent, "the stop")
    _show({"stopped": CAUSES[cause], "note": a.note, "resume with": f"dirtlathe resume {a.file}"}, a.json)


def _amount(text: str | None, dim: str) -> float | None:
    """A number with a unit ('2 ft', '60cm', '2 tonne') in SI, or None for no text. Exits on anything else."""
    if text is None:
        return None
    import re

    from .units import UnitError, lookup
    m = re.fullmatch(r"\s*([0-9]*\.?[0-9]+)\s*([A-Za-z0-9%/]+)\s*", text)
    try:
        if m is None:
            raise UnitError(text)
        d, factor = lookup(m.group(2))
        if d != dim:
            raise UnitError(text)
    except UnitError:
        sys.exit(f"dirtlathe: '{text}' is not a {dim} with a unit")
    return float(m.group(1)) * factor


def cmd_obstacle(model, a) -> None:
    """`dirtlathe obstacle`: report something found in the ground. The controller decides whether the work stops, by the
    rule in `dirtlathe.obstacle`: only if the find is the size of a person, or beyond every machine at work, or
    reported as impossible to move.

    What is printed is "stops" only if the controller's stop was heard here, and "goes on" only if none was heard in
    `VERDICT_S` and the same rule, asked here of every machine in the program, does not ask for one either. (It knows
    not which of them are working now; the controller does, and may stop for a find that one standing broken down could
    have moved.) A report that was not delivered, and a stop that should have come and did not, end the command with an
    error: people go up to a find on the strength of what is printed.
    """
    from . import wire
    from .obstacle import KINDS, judge
    from .runtime.bus import Bus
    kind = a.kind.lower()
    if kind not in KINDS:
        sys.exit(f"dirtlathe: the kind is one of {', '.join(KINDS)}")
    size, mass = _amount(a.size, "length"), _amount(a.mass, "mass")
    x = y = None
    if a.at:
        try:
            x, y = (float(v) for v in a.at.split(","))
        except ValueError:
            sys.exit("dirtlathe: --at is 'x,y' in site coordinates")
    v = judge(model.machines, kind, size, mass, False if a.cannot_move else None)
    site = model.site["name"]
    topic, safety = wire.topic(site, None, "obstacle"), wire.topic(site, None, "safety")
    bus = Bus(a.broker, f"dirtlathe-obstacle-{os.getpid()}").start([topic, safety])
    stop: str | None = None                      # why the controller stopped the site, once it has
    try:
        msg = wire.obstacle(site, int(time.time()), kind, size, mass, False if a.cannot_move else None, x, y,
                            a.note, ts=time.time())
        sent, came = bus.pub(topic, msg, qos=1, wait=5.0), False
        # One loop for both: the controller's stop may be here before this program's own report has come back.
        end = time.monotonic() + VERDICT_S
        while sent and stop is None and (left := end - time.monotonic()) > 0:
            for t, m in bus.drain(timeout=min(left, 0.2)):
                if t == topic:
                    came = came or (m.get("headerId"), m.get("timestamp")) == (msg["headerId"], msg["timestamp"])
                elif came and m.get("command") == "stop":
                    stop = str(m.get("reason") or "")
    finally:
        bus.stop()
    _delivered(sent and came, "the report")
    if stop is None and v.stop:
        sys.exit(f"dirtlathe: NO STOP WAS HEARD from the controller, and this find should stop the work ({v.why}). Is "
                 f"`dirtlathe run` running? Stop the site yourself: `dirtlathe estop {a.file}`, or the stop on the "
                 "machine")
    if stop is None:
        _show({"work": "goes on", "why": v.why, "note": "the controller sent no stop; it decides, by the machines "
               "that are working now"}, a.json)
    else:
        _show({"work": "stops", "why": stop or v.why, "resume with": f"dirtlathe resume {a.file}"}, a.json)


def cmd_simulate_site(model, a) -> None:
    """`dirtlathe simulate-site`: start a simulated world, probe and machines as separate processes and print the true
    result when the job ends.
    """
    from .runtime.site import launch
    r = launch(a.file, a.broker, a.speed, a.faults, model, quiet=a.quiet, physics=a.physics,
               soil_table=a.soil_table)
    print(json.dumps(r, indent=2))


def cmd_blade(model, a) -> None:
    """`dirtlathe blade`: the standalone grade box, or one of its two one-off measurements."""
    from .runtime.blade import Surface
    from .runtime.gradebox import run_blade
    grid = _grid(model, a)
    edges = {n: m["blade"] for n, m in model.machines.items() if m.get("blade")}
    if a.machine and a.machine not in edges:
        raise ValueError(f"machine '{a.machine}' has no `blade` length in the program")
    if not a.machine and len(edges) != 1:
        raise ValueError("say which machine's blade this is (--machine): the program has "
                         f"{len(edges)} machines with a `blade` length")
    width = edges[a.machine or next(iter(edges))].to(grid.unit)
    r = run_blade(Surface(grid, width), _frame(grid, a), a.valve, a.gnss, a.box, a.tilt_valve, a.zero, a.calibrate,
                  a.mast, a.reach, a.heading_offset, a.roll_invert, a.allow_float, not a.hold_on_loss,
                  a.with_agopengps, a.seconds)
    _show(r, False)


def cmd_mavlink(model, a) -> None:
    """`dirtlathe mavlink`: make an ArduPilot Rover (or other MAVLink ground vehicle) one of the program's machines."""
    from .runtime.mavlink import blade_zero, run_mavlink
    grid = _grid(model, a)
    frame = _frame(grid, a)
    pwm = (round(a.blade_pwm[0]), round(a.blade_pwm[1]))
    if not 0 <= a.fence_margin <= 50:
        raise ValueError("--fence-margin is 0 to 50 metres")
    if a.blade_zero is not None:
        if a.blade_servo is None:
            raise ValueError("--blade-zero needs --blade-servo")
        _show(blade_zero(a.vehicle, frame, a.blade_servo, pwm[0], a.blade_zero, gps2=a.blade_gps2,
                         min_fix=a.min_fix), False)
        return
    blade = None
    if a.blade_servo is not None:
        from .runtime.blade import Blade
        if a.blade_height is None:
            raise ValueError("--blade-servo needs --blade-height (measure it with --blade-zero)")
        # The length of the cutting edge is the machine's `blade` in the program, where it gives one.
        edge = model.machines[a.machine].get("blade")
        blade = Blade(grid, a.blade_height, pwm, a.blade_travel, a.blade_reach,
                      width=edge.to(grid.unit) if edge else 0.0)
    from .runtime.bus import parse_broker
    b = parse_broker(a.broker)
    secured = b.tls and bool(b.user or os.environ.get("DIRTLATHE_BROKER_USER"))
    here = b.host in ("localhost", "127.0.0.1", "::1")
    if not (secured or here or a.sim_world or a.allow_open_broker):
        # On this computer alone an open broker is the bench. Across a network it lets anybody on it say "resume".
        raise ValueError(f"the broker at {b.host} is open: anybody on that network could resume the machine. Use the "
                         "secured one (`dirtlathe broker`, then mqtts://NAME@HOST), or give --allow-open-broker")
    run_mavlink(model, a.machine, a.broker, a.vehicle, frame, a.min_fix, a.sim_world,
                setup=not a.no_vehicle_setup, blade=blade, blade_servo=a.blade_servo, blade_gps2=a.blade_gps2,
                kill_relay=a.kill_relay, margin_m=a.fence_margin)


def cmd_drive(model, a) -> None:
    """`dirtlathe drive`: one straight line for one machine. Exits with status 1 if it did not get there."""
    from .drive import drive
    try:
        ok = drive(model, a.machine, a.broker, a.to, a.mph * 0.44704, say=lambda s: print(s, flush=True))
    except KeyboardInterrupt:                    # the machine has been told to stop on the way out
        ok = False
    if not ok:
        sys.exit(1)


def cmd_preflight(model, a) -> None:
    """`dirtlathe preflight`: look at everything the bridge does not. Exits with status 1 if something is wrong."""
    from .runtime.preflight import run_preflight, text
    if not a.origin and not a.crs:
        raise ValueError("--origin is needed: the same one the bridge is given")
    checks = run_preflight(model, a.machine, a.vehicle, _frame(_grid(model, a), a), a.kill_relay, a.min_fix, a.broker,
                           a.mark, a.marks, a.fence_margin, controls=a.controls)
    print(json.dumps([c._asdict() for c in checks], indent=2) if a.json else text(checks))
    if any(c.ok is False for c in checks):
        sys.exit(1)


def cmd_record(model, a) -> None:
    """`dirtlathe record`: every Wire message of the site, to a file, until interrupted."""
    from .fieldlog import record
    n = record(model.site["name"], a.broker, a.out)
    print(f"{n} messages in {a.out}")


def cmd_fieldlog(a) -> None:
    """`dirtlathe fieldlog`: the day's logs, versions and autopilot settings in one dated folder."""
    from .fieldlog import bundle
    bundle(a.folder, a.files, a.vehicle)


def cmd_learn(a) -> None:
    """`dirtlathe learn`: gather what a run left behind and report what in it is worth improving."""
    from .learn import learn
    learn(a.folder, a.files, a.label, a.since, a.vehicle)


def cmd_fieldkit(a) -> None:
    """`dirtlathe fieldkit`: write the first field test's files into a folder."""
    from . import fieldkit
    for path in fieldkit.write(a.folder, a.overwrite):
        print(path)


def cmd_sicklidar(a) -> None:
    """`dirtlathe sicklidar`: a SICK TiM571's distances to the autopilot, or its bench test (status 1: not passed)."""
    from .runtime.sicklidar import run_bench, run_sicklidar
    if a.bench:
        if not 2 <= a.seconds <= 600:
            raise ValueError("--seconds is 2 to 600")
        from .session import note
        if not (a.no_box or sys.stdin.isatty()):
            raise ValueError("the bench test needs a person at the keyboard, to put a box in place (or --no-box)")
        r = run_bench(a.host, a.port, a.seconds, not a.no_box)
        note("bench", r)
        if not r["ok"]:
            sys.exit(1)
        return
    if not a.vehicle:
        raise ValueError("--vehicle is needed (or --bench)")
    from .fieldlog import Stamped
    with contextlib.redirect_stdout(Stamped(sys.stdout)):       # read afterwards beside the bridge's log
        try:
            run_sicklidar(a.host, a.port, a.vehicle, lambda s: print(s, flush=True))
        except KeyboardInterrupt:
            print("stopped: the autopilot is told nothing any more, so a machine that relies on the lidar stops")


def cmd_controls(a) -> None:
    """`dirtlathe controls`: list machines and their drive controls."""
    from .controls import machines, text
    rows = machines(a.cls, a.brand)
    if not rows:
        raise ValueError("no such machine in the list: look in its manual, and compare with docs/DRIVE_CONTROLS.md")
    print(json.dumps(rows, indent=2, ensure_ascii=False) if a.json else text(rows))


def cmd_stoptime(a) -> None:
    """`dirtlathe stoptime`: time a stop from the autopilot's reports. Exits with status 1 if it was not ok."""
    from .runtime.stoptime import run_stoptime, show
    if a.show:
        sys.exit(0 if show(a.show) else 1)
    if not a.vehicle:
        raise ValueError("--vehicle is needed (or --show FILE)")
    if a.standing is not None and not 5 <= a.standing <= 1800:
        raise ValueError("--standing is 5 to 1800 seconds")
    r = run_stoptime(a.vehicle, a.name, a.do, a.standing, a.record, a.limit, a.watch, a.kill_relay)
    from .session import note
    note("stop", r)
    if a.standing is not None:
        _show(r, False)
        print("the bridge would take this for standing still" if r["ok"] else
              "TOO MUCH: after a stop the bridge could cut the engine for nothing. Improve the fix first")
    if r["ok"] is False:
        sys.exit(1)


def cmd_conform(model, a) -> None:
    """`dirtlathe conform`: play the controller for one machine and check that it keeps its side of dirtlathe Wire.
    Exits with status 1 unless every check passed."""
    from .conform import conform
    quiet = (lambda line: None) if a.json else print
    quiet(f"checking {a.machine} on {a.broker}: it will drive short passes across the window")
    r = conform(model, a.machine, a.broker, a.window, a.timeout, quiet)
    if a.json:
        print(json.dumps(r, indent=2))
    else:
        print(f"{r['passed']} passed, {r['failed']} failed, {r['not_tested']} not tested")
    if r["failed"] or r["not_tested"] or not r["passed"]:
        sys.exit(1)


def cmd_vda5050(model, a) -> None:
    """`dirtlathe vda5050`: make a VDA 5050 mobile robot one of the program's machines."""
    from .runtime.vda5050 import run_vda5050
    run_vda5050(model, a.machine, a.broker, a.manufacturer, a.serial, a.interface, a.sim_world)


MASS_UNITS = {"kg": 1.0, "t": 1000.0, "lb": 0.45359237, "ton": 907.18474}     # ton = US short ton


def _si(text: str, units: dict[str, float]) -> float:
    """'10t', '22000 lb', '1.5m' -> SI, for CLI options."""
    import re
    m = re.fullmatch(r"\s*([0-9]*\.?[0-9]+)\s*([a-z]+)\s*", text)
    if not m or m.group(2) not in units:
        raise ValueError(f"{text!r}: expected a number and one of {', '.join(sorted(units))}")
    return float(m.group(1)) * units[m.group(2)]


def cmd_soil_calibrate(model, a) -> None:
    """`dirtlathe soil-calibrate`: compute a roller's settlement per pass with Project Chrono and save it for
    `simulate-site --soil-table`. The output file holds one table per roller; an existing file is added to.
    """
    import json as _json

    from .runtime.chrono_soil import SoilParams, calibrate
    from .units import UNITS, Quantity
    m = model.machines.get(a.machine)
    if m is None or m.get("class") != "roller":
        raise ValueError(f"{a.machine!r} is not a roller in this program")
    if "drum" not in m:
        raise ValueError(f"roller {a.machine!r} needs a drum width (drum 84 in)")
    width = m["drum"].si if isinstance(m["drum"], Quantity) else float(m["drum"])
    soil = SoilParams()
    if a.soil:
        with open(a.soil, encoding="utf-8") as f:
            soil = SoilParams(**_json.load(f))
    table = calibrate(_si(a.mass, MASS_UNITS), width, _si(a.diameter, {u: f for u, (d, f) in UNITS.items()
                                                                      if d == "length"}), soil, a.passes)
    tables = {}
    try:
        with open(a.out, encoding="utf-8") as f:
            tables = _json.load(f)
    except FileNotFoundError:
        pass
    if "settlement_m" in tables:             # an older file, a single table with no roller's name: start afresh
        tables = {}
    tables[a.machine] = table
    with open(a.out, "w", encoding="utf-8") as f:
        _json.dump(tables, f, indent=1)
    _show({"machine": a.machine, **{k: table[k] for k in ("settlement_m", "first_pass_sinkage_m",
                                                         "bekker_wong_sinkage_m")}}, a.json)


def cmd_resume(model, a) -> None:
    """`dirtlathe resume`: the deliberate restart after an e-stop or stop, for the whole site or one machine. Releasing
    an e-stop restarts nothing by itself.
    """
    from . import wire
    from .runtime.bus import Bus
    site = model.site["name"]
    if a.machine and a.machine not in model.machines:
        raise ValueError(f"no machine named {a.machine!r}")
    topic = wire.topic(site, a.machine, "instantAction") if a.machine else wire.topic(site, None, "safety")
    bus = Bus(a.broker, f"dirtlathe-resume-{os.getpid()}").start([topic])
    try:
        seq = int(time.time())
        if a.machine:
            msg = wire.instant_action(site, a.machine, seq, "resume", a.reason, ts=time.time())
        else:
            msg = wire.safety(site, seq, "resume", a.reason, ts=time.time())
        sent = bus.pub(topic, msg, qos=1, wait=5.0) and _heard(bus, topic, msg)
        if not a.machine:
            bus.clear(wire.topic(site, None, "delay"))   # a work stoppage, if there was one, is over
        time.sleep(0.3)                                  # let the QoS 1 publish complete
    finally:
        bus.stop()
    _delivered(sent, "the resume")
    _show({"resumed": a.machine or "site", "reason": a.reason}, a.json)


def cmd_deliver(model, a) -> None:
    """`dirtlathe deliver`: tell the running controller that fill has been tipped at a stockpile, or, with
    `--total`, how much the stockpile holds now.

    The controller counts what each stockpile holds: what the program says is `available`, less every load it
    has ordered out, plus every delivery reported here. Fill tasks waiting for earth go on as soon as it is
    booked. Volumes are bank volume (as the earth will lie in the ground) unless `--loose`. A restarted controller
    starts again from the program's `available`: correct it with `--total`.
    """
    from . import wire
    from .runtime.bus import Bus
    from .units import Quantity
    site = model.site["name"]
    if a.stockpile not in model.stockpiles:
        sys.exit(f"dirtlathe: the program declares no stockpile '{a.stockpile}'"
                 + (f" (it has {', '.join(model.stockpiles)})" if model.stockpiles else ""))
    if not (math.isfinite(a.volume) and a.volume >= 0):
        sys.exit("dirtlathe: the volume must be 0 or more")
    q = Quantity(a.volume, a.unit)
    try:
        mass = q.dim == "mass"
        si = q.to("kg" if mass else "m3")
    except ValueError:
        sys.exit(f"dirtlathe: '{a.unit}' is not a unit of volume or weight; use yd3, m3, ft3, ton, tonne, lb or kg")
    from .fill import counted
    try:
        counted(model, a.stockpile, si, "mass" if mass else "bank")
    except ValueError as e:
        sys.exit(f"dirtlathe: {e}")
    bus = Bus(a.broker, f"dirtlathe-deliver-{os.getpid()}").start([])
    try:
        bus.pub(wire.topic(site, None, "stockpile"),
                wire.stockpile(site, int(time.time() * 1000) % 2 ** 31, a.stockpile, si, a.total, a.loose and not mass,
                               ts=time.time(), mass=mass), qos=1, wait=5.0)
    finally:
        bus.stop()
    _show({"stockpile": a.stockpile, "holds" if a.total else "delivered": f"{a.volume:g} {a.unit}",
           "measure": "mass" if mass else "loose" if a.loose else "bank"}, a.json)


def cmd_density(model, a) -> None:
    """`dirtlathe density`: tell the running controller the result of a field density test, or take back the last."""
    from . import wire
    from .density import Tests
    from .runtime.bus import Bus
    from .units import length_unit_si
    if a.zone not in model.zones:
        raise ValueError(f"the program declares no zone '{a.zone}' (it has {', '.join(model.zones)})")
    if (a.percent is None) != a.strike:
        raise ValueError("give the test's result in percent, or --strike to take the last one back")
    z = model.zones[a.zone]
    q = z.get("compaction")
    tests = Tests(float(q.si) if q is not None else 0.95, unit_m=length_unit_si(model.site["units"]))
    passed = None if a.strike else tests.add(a.percent / 100, a.at)        # ValueError for a result no soil gives
    poly = (z.get("area") or {}).get("polygon")
    if a.at and poly:
        import numpy as np

        from .grid import points_in_polygon
        if not points_in_polygon(poly, np.array([a.at[0]]), np.array([a.at[1]]))[0]:
            raise ValueError(f"({a.at[0]:g}, {a.at[1]:g}) is not in zone '{a.zone}'")
    site = model.site["name"]
    topic = wire.topic(site, None, "density")
    bus = Bus(a.broker, f"dirtlathe-density-{os.getpid()}").start([topic])
    try:
        x, y = a.at or (None, None)
        msg = wire.density(site, int(time.time() * 1000) % 2 ** 31, a.zone, a.percent, x, y, a.note, ts=time.time())
        sent = bus.pub(topic, msg, qos=1, wait=5.0) and _heard(bus, topic, msg)
    finally:
        bus.stop()
    if not sent:
        sys.exit("dirtlathe: the density test WAS NOT DELIVERED: the broker did not confirm it and pass it on. (A "
                 "secured broker set up before 0.0.23 refuses it: write its files again with `dirtlathe broker`)")
    _show({"zone": a.zone, **({"taken back": "the zone's last test"} if a.strike else
                              {"density": f"{a.percent:g} %", "asked for": f"{tests.target * 100:g} %",
                               "result": "passed" if passed else "FAILED: rework that ground, then test it again"})},
          a.json)


def cmd_takeoff(model, a) -> None:
    """`dirtlathe takeoff`: the program's quantities, for an estimate and for ordering material."""
    from .takeoff import takeoff, text, truck_size
    r = takeoff(model, os.path.dirname(os.path.abspath(a.file)), truck_size(a.truck) if a.truck else None)
    print(json.dumps(r, indent=2) if a.json else text(r))


def cmd_ui(a) -> None:
    """`dirtlathe ui`: serve the one-page site console on this computer until stopped."""
    from .ui import run_ui
    if bool(a.cert) != bool(a.key):
        raise ValueError("--cert and --key go together")
    run_ui(a.dir, a.broker, a.port, a.monitor_port, not a.no_browser, a.remote, a.address, a.cert, a.key)


def cmd_estop(model, a) -> None:
    """`dirtlathe estop`: press or release the site e-stop over the broker.

    Every machine stops at once on a press, without waiting for the controller. A release restarts nothing: the
    machines stay stopped until `dirtlathe resume`. The message is retained, so a machine that connects during an
    e-stop learns of it. This is a software stop over a radio link; it does not replace the hard-wired stop
    button on each machine.
    """
    from . import wire
    from .runtime.bus import Bus
    site = model.site["name"]
    reason = a.reason or ("released by operator" if a.release else "pressed by operator")
    topic = wire.topic(site, None, "estop")
    bus = Bus(a.broker, f"dirtlathe-estop-{os.getpid()}").start([topic])
    try:
        msg = wire.estop(site, int(time.time()), not a.release, reason, ts=time.time())
        sent = bus.pub(topic, msg, qos=1, retain=True, wait=5.0) and _heard(bus, topic, msg)
    finally:
        bus.stop()
    _delivered(sent, "the e-stop")
    _show({"estop": "released" if a.release else "pressed", "reason": reason}, a.json)


def cmd_broker(model, a) -> None:
    """`dirtlathe broker`: write the folder that sets up a secured Mosquitto for this site, and say what to do with
    it."""
    from .broker import site_broker
    r = site_broker(model, a.out, a.host, a.address, etc=a.etc, port=a.port)
    if a.json:
        print(json.dumps(r, indent=2))
        return
    kept = len(r["users"]) - len(r["new"])
    print(f"{r['out']}/: broker files for {len(r['users'])} clients ({', '.join(r['users'])})")
    print(f"  {'new' if r['ca_created'] else 'kept the'} certificate authority; new passwords: {len(r['new'])}, "
          f"kept: {kept}")
    print("on the site server:")
    print(f"  sudo sh {r['out']}/install.sh")
    print(f"on each client, with its copy of {r['out']}/ca.crt and of its own clients/<name>.password:")
    print("  export DIRTLATHE_BROKER_CA=ca.crt DIRTLATHE_BROKER_PASSWORD_FILE=<name>.password")
    print(f"  dirtlathe ... --broker mqtts://<name>@{r['host']}{'' if r['port'] == 8883 else f':{a.port}'}")
    print(f"keep {r['out']}/ca.key and clients/ off the machines; back the folder up.")


def cmd_sense(model, a) -> None:
    """`dirtlathe sense`: republish people seen by Frigate's cameras and rain measured by an rtl_433 gauge as dirtlathe
    Wire detection and weather messages, until stopped.
    """
    from .sensors import load_areas, run_sense
    tags = None
    if a.tags:
        from .tags import Tags
        g = _grid(model, a)
        with open(a.tags, encoding="utf-8") as f:
            tags = Tags(json.load(f), _frame(g, a), g.u, (g.x0, g.y0, g.x1, g.y1), model.site["name"])
    sent = run_sense(model, a.broker, load_areas(a.areas) if a.areas else None, a.frigate_prefix, a.rain, a.gauge,
                     a.name, a.max_seconds, tags)
    _show({"sent": sent}, a.json)


def cmd_wifi_fit(a) -> None:
    """`dirtlathe wifi-fit`: fit the Wi-Fi distance model to a walk with a phone, and print the three numbers for the
    tags file. Lines that are not two numbers (a header) are skipped.
    """
    from .tags import K_SIGMA, fit_path_loss, wifi_range
    samples = []
    with open(a.walk, encoding="utf-8-sig") as f:
        for line in f:
            parts = line.replace(";", ",").split(",")
            with contextlib.suppress(ValueError, IndexError):
                samples.append((float(parts[0]), float(parts[1])))
    rssi_1m, exponent, sigma = fit_path_loss(samples)
    out = {"samples": len(samples), "rssi_1m": round(rssi_1m, 1), "exponent": round(exponent, 2),
           "sigma_db": round(sigma, 1),
           "radius_m": {f"at {r} dBm": round(wifi_range(r, rssi_1m, exponent, sigma, K_SIGMA), 1)
                        for r in (-50, -60, -70, -80)}}
    _show(out, a.json)


def cmd_opera(model, a) -> None:
    """`dirtlathe opera`: make an OPERA (ROS 2) machine one of the program's machines."""
    from .runtime.opera import run_opera
    off = tuple(float(v) for v in a.map_offset.split(","))
    if len(off) != 3:
        raise ValueError("--map-offset takes X,Y,Z")
    urdf = None
    if a.urdf:
        with open(a.urdf, encoding="utf-8") as f:
            urdf = f.read()
    run_opera(model, a.machine, a.broker, a.namespace, a.kind, off, a.map_yaw,
              os.path.dirname(os.path.abspath(a.file)), a.dump, urdf, a.sim_world)


def cmd_nav2(model, a) -> None:
    """`dirtlathe nav2`: make any ROS 2 vehicle that runs Nav2 one of the program's machines. It is `dirtlathe opera`'s
    carrier without the parts that are particular to OPERA's machines."""
    a.kind, a.dump, a.urdf = "carrier", False, None
    cmd_opera(model, a)


def cmd_monitor(model, a) -> None:
    """`dirtlathe monitor`: serve the live dashboard, or build a replay page from a recording."""
    from . import monitor
    from .photo import find
    base = os.path.dirname(os.path.abspath(a.file))
    photo = a.photo or find(base)
    if a.replay:
        if not a.html:
            raise ValueError("--replay needs --html OUT")
        _show(monitor.replay_html(a.replay, a.html, split=a.split, photo=photo), False)
        return
    monitor.serve(model, base, a.broker, a.port, a.record, a.host, a.mcap, photo)


def cmd_role(model, a) -> None:
    """Internal: one process of a simulated site (world, probe or machine), started by `simulate-site`."""
    from .runtime.site import role
    role(a.file, model, a)


# Sub-command name to the function that runs it. Their errors (ValueError, OSError) are printed as one line, without a
# traceback.
FIELD_COMMANDS = {"run": cmd_run, "simulate-site": cmd_simulate_site, "mavlink": cmd_mavlink,
                  "preflight": cmd_preflight, "vda5050": cmd_vda5050,
                  "soil-calibrate": cmd_soil_calibrate, "opera": cmd_opera,
                  "resume": cmd_resume, "estop": cmd_estop, "deliver": cmd_deliver, "delay": cmd_delay,
                  "density": cmd_density, "takeoff": cmd_takeoff,
                  "obstacle": cmd_obstacle, "schedule": cmd_schedule, "sense": cmd_sense,
                  "broker": cmd_broker, "conform": cmd_conform, "drive": cmd_drive, "nav2": cmd_nav2,
                  "blade": cmd_blade,
                  "_role": cmd_role, "monitor": cmd_monitor,
                  "export": cmd_export, "terrain": cmd_terrain, "score": cmd_score, "nmea": cmd_nmea,
                  "record": cmd_record}


# Sub-commands that take something other than a program.
STANDALONE = {"plan": cmd_plan, "inspect": cmd_inspect, "level": cmd_level, "swale": cmd_swale,
              "wifi-fit": cmd_wifi_fit, "ui": cmd_ui, "stoptime": cmd_stoptime, "sicklidar": cmd_sicklidar,
              "fieldkit": cmd_fieldkit, "fieldlog": cmd_fieldlog, "learn": cmd_learn,
              "controls": cmd_controls}


def print_report(r: dict) -> None:
    """Print a simulator report for people: time, volumes, passes per task, and the finish zone as the program saw it
    and as it truly is.
    """
    u = r["units"]
    print()
    print(f"== {r['mode']} result after {r['minutes']} min ({'all tasks done' if r['finished'] else 'NOT finished'})")
    print(f"cut {r['cut_bank_yd3']} yd3 bank, imported {r['imported_bank_yd3']} yd3 bank, "
          f"{r['probes']} surveys, {r['replans']} replans")
    me = r["material_estimates"]
    print(f"material: planner ended at swell {me['swell']} / keep {me['keep']} "
          f"(true {me['true_swell']} / {me['true_keep']})")
    for n, t in r["tasks"].items():
        print(f"  {n:<12} passes {t['passes']:>4}  done at {t['done_min']} min")
    for g in r["by_hand"]:                           # said at the start too, but `--quiet` leaves the log out
        print(f"  BY HAND: {g['area']:g} {u}2 of zone {g['zone']} from {g['from']} to {g['to']}, too narrow for "
              f"{g['task']}")
    tg, sg = r["true_ground"], r["as_seen_by_program"]
    print(f"zone {r['zone']} (±{r['tolerance']:g} {u}):")
    for label, s in (("as the program saw it", sg), ("true ground", tg)):
        print(f"  {label:<22}: p95 |error| {s['p95_abs']} {u}, {s['within_tolerance_pct']}% of cells in tolerance, "
              f"mean {s['mean']:+} {u}")
    print(f"volume ledger error: {r['ledger_error']:.2e} {u}3")


if __name__ == "__main__":
    main()
