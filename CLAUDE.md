# dirtlathe — Developer Notes

**What it is:** An open language (CC BY 4.0) + reference implementation (Apache 2.0) for programmable, closed-loop earthmoving. A `.dirt` program states the finished ground, machines, sensors, and safety rules; a runtime turns it into passes and checks real ground from overhead until the site is in tolerance. Think G-code for a CNC machine — but soil moves.

**Repo:** `shawnbreaux/dirtlathe` · **Latest release:** v0.0.24 · **Branch:** `main`; work goes on a branch off it and in through a pull request

## Tech stack

| Layer | Choice |
|---|---|
| Language | Python 3.10–3.13 (core needs `numpy` only) |
| Test runner | `pytest` + `coverage` + `hypothesis` (fuzzing) |
| Lint | `ruff` (E/F/W/B/UP/SIM/I/N/RUF, 120-char lines) |
| Types | `mypy` |
| CI | GitHub Actions: pytest on 3.10–3.13 + broker security + lint/types + surface reproducibility |
| Optional extras | `matplotlib`, `paho-mqtt`, `pybullet`, `pyproj`, `laspy`, `rasterio`, `ifcopenshell`, `pymavlink`, `mcap`, `pyshp`, `pyserial`, `segno` |
| Doc gen | Sphinx (planned) |

## Folder map

```
dirtlathe/                  # Core package (~16k loc)
  lexer.py / parser.py      # Tokenizer + recursive-descent parser
  checker.py                # Units, refs, cycles, capability coverage
  evaluate.py               # when/until condition evaluation
  compiler.py               # JSON manifest + plain-English explain
  sim.py                    # Closed-loop reference simulator
  cli.py                    # `dirtlathe` CLI entrypoint (~1600 loc)
  plan.py / fill.py         # LandXML → program, auto-fill logic
  materials.py              # Soils, aggregates, riprap catalogue
  density.py / takeoff.py   # Density tests; quantities and steep ground
  pipes.py / stages.py      # Trenching stages, topsoil/subgrade/layer build
  cadfiles.py / surfaces.py # DXF, GeoTIFF, IFC, survey points
  pointcloud.py             # LAS/LAZ/PCD readers
  monitor.py / ui.py        # Live map UI + one-page web console
  brand.py / brand.css      # The look the pages share; colours with a safety meaning do not change
  broker.py                 # Secured Mosquitto setup
  controls.py               # How machines are driven, by maker (`dirtlathe controls`)
  kill_watchdog.lua / drive_controls.lua  # The autopilot's two scripts
  fieldkit/ / fieldlog.py   # First-drive files; timestamps, message recorder, the day's log folder
  session.py / learn.py     # Each command's own record; the report on a run (it changes nothing by itself)
  conform.py                # Machine conformance checks
  sensors.py / tags.py      # People detection (Frigate, phone, Wi-Fi)
  schedule.py               # MS Project XML, P6 XER, CSV, iCal, PDF
  ...
dirtlathe/runtime/          # Runtime engine (~8k loc)
  controller.py             # MQTT controller loop (~990 loc)
  world.py / machine.py     # Simulated world & machine models
  blade.py / gradebox.py    # Grade box for AgOpenGPS
  mavlink.py / vda5050.py / opera.py  # Vehicle bridges
  physics.py                # PyBullet integration
  guard.py / probe.py       # Safety guard, lidar probe
  lidar.py / sicklidar.py   # A lidar on a machine; reading a SICK TiM571 (never run against a real one)
  ...
examples/                   # Example sites + study scripts
tests/                      # 1,317 tests (conftest, 51 test_*.py)
  ros/                        # ROS 2 rig configs
  vda5050/                    # VDA 5050 JSON schemas
docs/                       # Reference docs
schemas/wire/               # Wire JSON schemas
tools/                      # Site soak, integration env scripts
```

## Build / test / lint commands

```bash
# Install dev deps
pip install -e ".[dev]"        # core + test + plot
pip install -e ".[all]"       # every optional extra

# Run tests (1,317 tests, ~25 min; MQTT tests need mosquitto installed)
pytest -q --cov=dirtlathe --cov-report=term --cov-fail-under=85

# Specific test patterns
pytest -k "safety" tests/          # safety-related
pytest -k "sim" tests/             # simulator
pytest tests/test_language.py      # single file
pytest --cov-report=html           # browser-readable report

# Lint + types
ruff check dirtlathe tests examples   # lint
ruff check --fix dirtlathe tests examples  # auto-fix
mypy dirtlathe                        # type check

# Soak test (full simulated site, ~4 min)
python tools/site_soak.py out/ --speed 60

# Reproduce example surfaces
python examples/make_surfaces.py

# CLI usage
dirtlathe check   examples/pad_north.dirt      # parse + validate
dirtlathe explain examples/pad_north.dirt      # plain English summary
dirtlathe compile examples/pad_north.dirt -o plan.json
dirtlathe sim     examples/pad_north.dirt --plot result.png
dirtlathe takeoff examples/pad_north.dirt      # quantities
dirtlathe ui                              # one-page console on :8090
```

## Architecture essentials

- **Parser:** Hand-written recursive-descent (`parser.py`), errors carry line:column. Uses `lexer.py` tokenizer.
- **Checker (`checker.py`):** Validates units/dimensions, cross-references, dependency cycles, capability coverage for tasks.
- **Simulator (`sim.py`):** Grid-based height model (design/actual/residual per cell). Closed-loop: surveys every N min, replans passes. ~1400 lines, self-contained.
- **Runtime (`runtime/`):** Controller loop over MQTT. World simulation, machine models, vehicle bridges (MAVLink, VDA 5050, OPERA/ROS2). Safety guard is central.
- **Wire protocol:** JSON messages over MQTT. Schema in `schemas/wire/`. Every message validated against the schema in soak tests.
- **Safety model:** E-stop rules, heartbeat checks, machine guards. Recent releases (v0.0.15→0.0.20) focused heavily on safety margins and fail-safes.

## Git notes

- `main` is the current branch; `safety-followup` was merged into it (PR #4) and is no longer worked on.
- No TODO/FIXME comments found in the codebase.
- Versions v0.0.15-v0.0.20 focused on safety margins, heartbeat enforcement, and engine kill watchdogs. Pre-alpha: language/wire subject to change.
- v0.0.21 added session records and `dirtlathe learn`, the pages' new look, and the longest measured stops in docs/SAFETY.md.
- v0.0.22 made `dirtlathe stoptime` stop reading short; times taken with older versions need 0.2 s added.
- v0.0.23 added the tilt stop (`max_slope`), density tests, `dirtlathe takeoff`, a lidar on a machine, distance between machines, and stricter checks.
- v0.0.24 fixed 17 faults that could miss a person or a stop (all in 0.0.23 and older), and added `dirtlathe sicklidar`, `dirtlathe controls` and `drive_controls.lua`.
