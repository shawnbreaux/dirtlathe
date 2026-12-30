https://github.com/user-attachments/assets/aac42a3b-9484-4770-8657-8a6f84e973b1

<p align="center"><b><a href="https://github.com/shawnbreaux/dirtlathe/releases/download/v0.0.20/dirtlathe_technical_walkthrough_v2.mp4">Watch the technical walkthrough (8:57, a 236 MB download)</a></b><br><sub>Above, in about one minute: a drone survey, a re-plan, cutting, a whole fleet on one plan, and every machine stopping for a person on foot. Simulation and illustration: nothing here has run on a real machine yet. The earlier film is <a href="https://www.youtube.com/watch?v=iqg8xaqbWOk">on YouTube (6:51)</a>.</sub></p>

<h1>
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/shawnbreaux/dirtlathe/main/docs/logo/dirtlathe-wordmark-light.svg">
    <img alt="dirtlathe" src="https://raw.githubusercontent.com/shawnbreaux/dirtlathe/main/docs/logo/dirtlathe-wordmark.svg" width="420">
  </picture>
</h1>

**An open language for programmable, closed-loop earthmoving.**

You write down what the finished ground should be. dirtlathe plans the passes, checks the real ground, and keeps at it
until the ground is right. It works in simulation today. It has not run on a real machine yet.

dirtlathe is to a job site roughly what G-code is to a CNC machine, with one difference that drives the whole
design: soil is not a rigid workpiece. A dirtlathe program states the finished ground, the machines, the
sensors and the safety rules, and says *when the work is done* in terms of **measured** ground. A runtime
turns it into passes for each machine and keeps checking the real ground, for example from a tethered
drone, until the site is in tolerance.

```dirtlathe
dirtlathe 0.0.2

site pad_north {
  crs      "LOCAL:ft"
  units    ft
  design   "pad_north_design.xml"   format landxml surface "FG"
  existing "pad_north_existing.xml" format landxml surface "EG"
  boundary rect (0, 0) (160, 100)
  soil     "lean clay"                  # starting swell and shrink; the real ones are measured as work goes on
  topsoil  4 in                         # stripped first and kept apart
}

probe overhead { kind tethered_uav; sensor lidar; rate 5 min; accuracy 0.05 ft; stale_after 15 min }

machine dz1 { class dozer;     blade 12 ft; blade_height 4.3 ft; weight 44000 lb }
machine ex1 { class excavator; bucket 1.5 yd3; bucket_width 4 ft; lift 9000 lb; weight 48000 lb }
machine rl1 { class roller;    drum 7 ft }

stockpile top  { area rect (-40, 0) (-10, 40);  material topsoil }
stockpile sel  { area rect (170, 0) (200, 40);  material "select fill";   available 900 yd3 }
stockpile st57 { area rect (170, 50) (190, 70); material "#57";           available 400 ton }
stockpile gab  { area rect (170, 75) (190, 95); material "crusher run";   available 600 ton }
stockpile rr   { area rect (-40, 60) (-10, 90); material "NCDOT Class B"; available 80 ton }
stockpile dirt { area rect (-40, 100) (-10, 130) }

# The design is the finished surface. Earthwork stops at the subgrade under the layers; asphalt is by others.
zone pad   { role finish; area rect (0, 20) (160, 100); tolerance ±0.1 ft; structural
             layer "#57" 4 in; layer "crusher run" 6 in; layer asphalt 3 in }
zone A     { role cut;    area rect (0, 0) (85, 100) }
zone C     { role fill;   area rect (85, 0) (160, 100); lift 6 in; compaction 95 % proctor }
zone apron { role finish; area rect (0, 0) (20, 20); tolerance ±0.2 ft; layer geotextile; layer "NCDOT Class B" 18 in }

# Trench, bedding, pipe, embedment, backfill: five steps, ASTM defaults from the pipe's material.
pipe sd1 { along [(30, 10), (150, 10)]; invert 94.0 ft 93.0 ft; diameter 15 in; material RCP; spoil -> dirt }

task cut_A   { op cut;     zone A;   by class dozer;  max_cut 0.5 ft per pass; spoil -> [C, sel]
               until residual(A).high < 0.15 ft }
task fill_C  { op fill;    zone C;   by class dozer;  source [sel]; lift 6 in; after cut_A done
               until residual(C).low > -0.15 ft and compaction(C) >= 95 % }
task roll_C  { op compact; zone C;   by class roller; passes 4; after cut_A start
               until done(fill_C) and compaction(C) >= 95 % }
task trim    { op finish;  zone pad; by class dozer;  source [sel]; after fill_C done
               until in_tolerance(pad) and in_tolerance(apron) }

rule people { when proximity(person, machine) < 50 ft; do stop all }
rule stale  { when age(overhead) > 15 min;             do hold all }
replan drift { when deviation() > 0.15 ft }
```

This is
[examples/pad_north_full.dirt](https://github.com/shawnbreaux/dirtlathe/blob/main/examples/pad_north_full.dirt).
Nothing in it says how to drive: the runtime strips the topsoil to its own pile, cuts and fills the earth to the
subgrade under the stone, digs and lays the storm drain, then spreads the #57 and crusher run and has the excavator
set the riprap on fabric, checking the measured ground after every survey. In the simulator (`dirtlathe sim
examples/pad_north_full.dirt`) it finishes in about 6½ hours of site time with about 95 % of the pad within 0.1 ft
of design.

| Document | Contents |
| --- | --- |
| [SPEC.md](https://github.com/shawnbreaux/dirtlathe/blob/main/SPEC.md) | Language, execution semantics, dirtlathe Wire messages, safety model |
| [docs/RUNTIME.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/RUNTIME.md) | Running a site: plan, controller, simulated site, secured broker, monitor; what the system tests showed |
| [docs/MATERIALS.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/MATERIALS.md) | Soils, topsoil, aggregate and riprap: the catalogue, where each may go, how a zone is built in layers, what LandXML gives |
| [docs/FIELD.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/FIELD.md) | Field equipment: grade control, RTK, lidar, cameras; coordinates; levelling a field and cutting a swale with no design; a grade box beside AgOpenGPS; a rented Cat driven from its remote console by the operator's guide; what cannot be connected |
| [docs/SICK_LIDAR.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/SICK_LIDAR.md) | A SICK TiM571 on the machine: wiring, a ten-minute bench test, setting it up; not yet tried on a real one |
| [docs/MACHINES.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/MACHINES.md) | Which machine to use with nobody aboard: what is sold without a cab, and how to make an old machine's controls open |
| [docs/DRIVE_CONTROLS.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/DRIVE_CONTROLS.md) | How each kind of machine is driven, by maker, with the source; the settings, wiring and limits for levers, one joystick, a wheel, pedals and a dozer (simulated only) |
| [docs/INTEGRATIONS.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/INTEGRATIONS.md) | Every integration, its licence and what it was tested against; what was left out and why |
| [docs/SIMULATOR.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/SIMULATOR.md) | Reference simulator: model, equations, invariants, limitations |
| [results/study.md](https://github.com/shawnbreaux/dirtlathe/blob/main/results/study.md) | Monte Carlo study, 420 seeded runs |
| [schemas/wire](https://github.com/shawnbreaux/dirtlathe/tree/main/schemas/wire) | JSON Schema for dirtlathe Wire (controller ↔ machines ↔ probes over MQTT) |
| [CHANGELOG.md](https://github.com/shawnbreaux/dirtlathe/blob/main/CHANGELOG.md) | What changed in each release |

## Quick start

dirtlathe is on [PyPI](https://pypi.org/project/dirtlathe/). `pip install dirtlathe` installs the core, which
needs numpy only; `pip install "dirtlathe[all]"` adds every integration. To try the examples, work from a clone:

```bash
git clone https://github.com/shawnbreaux/dirtlathe && cd dirtlathe
pip install -e ".[plot]"                 # Python ≥ 3.10; numpy (matplotlib only for plots)

dirtlathe check   examples/pad_north.dirt      # parse + units, references, cycles, capabilities
dirtlathe explain examples/pad_north.dirt      # the program in plain English
dirtlathe compile examples/pad_north.dirt -o plan.json    # execution manifest and MQTT topics
dirtlathe sim     examples/pad_north.dirt --wire messages.jsonl --plot result.png
dirtlathe sim     examples/pad_north.dirt --open-loop     # same program, one survey, no feedback
dirtlathe takeoff examples/pad_north.dirt --truck "14 yd3"  # cut, fill, import and truck loads
```

## One page for the whole site

```bash
pip install "dirtlathe[all]"
dirtlathe ui                               # opens http://127.0.0.1:8090/ in the browser
```

Everything on one screen, served from your own computer:

- **Import.** Drop the files that came with the job onto the page: the `.dirt` program and the surface files it
  names (LandXML, DXF, survey points, ASCII grids, GeoTIFF, IFC), a `.zip` of them, or only a grading LandXML (a
  program is planned from it). The page lists any file the program names that has not been dropped yet; drop it
  and the site turns ready. Add a drone photo of the site and it shows under the map.
- **Check.** Errors with their line, and what the program does in plain English.
- **Simulate.** The job run in the simulator, with the result and a before-and-after picture of the ground.
- **Run.** *Simulated site* runs the job on simulated machines; it starts its own broker if none is running.
  *Real machines* starts the controller on the site's broker; it asks for a second press.
- **Watch.** A live overview map of the whole site: the ground against the design (red to cut, blue to fill) over
  the aerial photo, every machine with its heading and its trail, zones by name, stockpiles with what they hold,
  people detected, and each rock or geode found where it was found. A red banner says when the work is stopped
  and why.
- **E-stop, Release, Resume** are always at the top of the page. **Stop work** stops it for a cause (weather,
  cave-in, a find too big to move, ...). **Fill or stone delivered** books what the trucks tipped at a stockpile,
  by volume or by weight. **Schedule files** downloads the schedule for project managers' software, kept current
  while the job runs.

Each site is kept in its own folder under `~/dirtlathe-sites`. The page answers only this computer and only
itself: another web site open in the browser cannot press its buttons. Its e-stop is the same software stop as
`dirtlathe estop` and does not replace the hard-wired stop on each machine.

### On a phone

```bash
dirtlathe ui --remote          # also serves the page over HTTPS on the site network (port 8443)
```

The same page then opens on any phone, tablet or computer on the site's network, in its ordinary browser; nothing
is installed, and the phone can add the page to its home screen like an app. A device is let in by **pairing**:
press *Pair a phone* on the site computer's page (or use the code printed when `dirtlathe ui` starts) and scan the
QR code with the phone's camera. No password is typed. Each paired device is listed with when it was last seen
and can be removed from the page, which cuts it off at once. The connection is encrypted; the first time, the phone
warns that the certificate is not from a public authority, and the page shows the fingerprint to compare. With
[Tailscale](https://tailscale.com/), `--address` and `--cert`/`--key` from `tailscale cert` give a certificate the
phone already trusts and reach the site from anywhere. If the phone loses the site computer, a red bar says so: from
then on nothing pressed on the phone reaches the machines, the e-stop included. See
[docs/RUNTIME.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/RUNTIME.md#phones-and-other-devices).

## What the simulation shows

`examples/study.py` runs the example program with 50 seeds per mode. The simulated soil swells and
compacts differently than the planner initially assumes (net 0.91 vs 1.00 bank-to-fill), and blades
cut with 6 % random error. The table gives means with 95 % bootstrap confidence intervals:

| Pad cells within ±0.1 ft | Open loop (one survey) | Closed loop (survey every 5 min) |
| --- | --- | --- |
| On the true ground | 60.8 % [60.7, 60.9] | 98.5 % [98.4, 98.6] |
| As the program believed | 95.5 % [95.4, 95.6] | 97.4 % [97.2, 97.5] |

The open-loop run reports success while 39 % of the pad is out of tolerance. The closed loop stops as soon
as the program's own completion rule holds on measured ground (95 % of cells in tolerance), so its
true-ground figure sits a little above that line rather than at 100 %. A 2×2 factorial separates
the causes. Belief error accounts for most of the gap (open loop 92.2 % → 60.8 %); execution noise
accounts for the rest. With correct beliefs and noiseless blades, open loop is unbiased and meets its
completion rule. That control is checked in the test suite, so the gap cannot be an artefact of the
simulator favouring feedback.

![Sensitivity to compaction belief error](https://raw.githubusercontent.com/shawnbreaux/dirtlathe/main/results/study.png)

These are results of a simplified model with assumed soil factors, not field measurements; see
[docs/SIMULATOR.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/SIMULATOR.md) for every assumption and limitation.

## Commands

| Command | What it does |
| --- | --- |
| `dirtlathe check`, `explain`, `compile` | Check a program; describe it in plain English; write its execution manifest |
| `dirtlathe sim` | The reference simulator, in one process (closed or open loop) |
| `dirtlathe plan` | Write a site program from a grading LandXML: existing and design surfaces, and the stone and paving under the design where the file gives a subgrade; `--soil`, `--topsoil` |
| `dirtlathe inspect` | List everything a LandXML file holds (surfaces, corridor layers, grade models, parcels, pipes, points, volumes, materials) and what `plan` does with each |
| `dirtlathe level` | Design a levelled field from its ground alone (a free elevation model and a boundary traced in Google Earth), and write its program |
| `dirtlathe swale` | Design a drainage swale along a line drawn on the ground (bottom width, side slope, depth, fall), and write a program whose passes follow the line |
| `dirtlathe run` | The site controller: orders, replans and safety rules over MQTT |
| `dirtlathe simulate-site` | A simulated site to run the controller against: world, lidar probe, one process per machine, scripted faults |
| `dirtlathe monitor` | Live overview map of the site (aerial photo, machines and trails, finds, stoppages), Prometheus metrics, replay pages, MCAP recording |
| `dirtlathe mavlink`, `vda5050`, `nav2`, `opera` | Drive a real vehicle as a dirtlathe machine: ArduPilot Rover (with its blade, if nobody is aboard), VDA 5050 robots, any ROS 2 vehicle on Nav2, OPERA machines |
| `dirtlathe conform` | Check that a machine keeps its side of dirtlathe Wire, whoever built it |
| `dirtlathe drive` | One machine, one straight line, nothing dug: a real machine's first movement |
| `dirtlathe preflight` | Before an ArduPilot machine is started: its settings, position, a known mark, the broker |
| `dirtlathe stoptime` | Time a stop of an ArduPilot machine and measure how far it goes, from its own reports |
| `dirtlathe sicklidar` | Read a SICK TiM571 lidar on the machine and tell the autopilot how far things are; `--bench` tests the lidar on a table. Never yet run against a real one |
| `dirtlathe controls` | How the machines of a class or a maker are driven, where that was read, and which of the kit's settings fit |
| `dirtlathe fieldkit` | Write the first drive's program, the autopilot's settings files (the board's, and one for each kind of drive control) and its two scripts into a folder |
| `dirtlathe record` | Write every message of a site to a file as it arrives; needs no ground surfaces |
| `dirtlathe fieldlog` | Gather a day's logs, the versions and the autopilot's settings into one dated folder |
| `dirtlathe learn` | Gather a run (the record every command keeps of itself, messages, stops, video) and report what in it is worth improving, with a copy made for sharing |
| `dirtlathe nmea` | Publish an RTK receiver's position as a machine's state (GGA, or an AgOpenGPS GPS board's `$PANDA` and `$PAOGI`) |
| `dirtlathe blade` | A grade box beside AgOpenGPS: hold a blade, and its tilt, to the next-pass surface through OpenGrade valve boards; tune a board by measuring its valve |
| `dirtlathe terrain` | Grid a lidar scan onto the site; publish scans as they are written (`--watch`), with the person-sized things in them (`--objects`) |
| `dirtlathe sense` | People from Frigate cameras, from their phones and trackers, and the two matched; rain from an rtl_433 gauge |
| `dirtlathe wifi-fit` | Measure a site's Wi-Fi signal model from a walk, for locating phones |
| `dirtlathe ui` | The whole site on one local web page: import, check, simulate, run, live map, e-stop, fill |
| `dirtlathe estop`, `resume` | Press or release the site e-stop; restart machines after a stop |
| `dirtlathe delay` | Stop the work for a cause (cave-in, weather, utility, ...) and record it in the schedule |
| `dirtlathe obstacle` | Report a rock, geode or material found; the work stops only if no machine here can deal with it |
| `dirtlathe schedule` | The planned schedule as MS Project XML, P6 XER, CSV, calendar and PDF; `run --status-dir` keeps it current |
| `dirtlathe deliver` | Tell the controller that fill or stone has been tipped at a stockpile (by volume or by weight), or how much the stockpile holds now |
| `dirtlathe density` | Report a density test (nuclear gauge, sand cone): a failed one keeps its zone from counting as compacted until it is reworked and passes |
| `dirtlathe takeoff` | Quantities before the job: cut, fill, import or export with swell and shrink, stone by weight, pipe trenches, truck loads, and ground too steep for the machines |
| `dirtlathe broker` | Write a secured Mosquitto setup for the site, with its install script |
| `dirtlathe export`, `score` | Next-pass surfaces and field files for grade control and guidance (AgOpenGPS curve tracks included); score a survey against the design |
| `dirtlathe soil-calibrate` | Roller compaction curves from Project Chrono's soil model |

## From a grading file to a running site

`dirtlathe plan` turns the LandXML a project manager receives (existing and finished-grade surfaces) into a
checked site program. `dirtlathe run` is the site controller: it sends dirtlathe Wire orders over MQTT, reads
terrain and machine state, replans, and enforces the safety rules. `dirtlathe simulate-site` starts a world,
a lidar probe and one process per machine to test it against, with scripted faults, and
`dirtlathe monitor` is a live overview map of the site: the ground against the design over an aerial photo,
every machine with its heading and trail, zones, stockpiles, finds in the ground and any work stoppage. See
[docs/RUNTIME.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/RUNTIME.md).

```bash
pip install "dirtlathe[run]"   &&   mosquitto -p 1883 &
dirtlathe plan job.xml -o job.dirt
dirtlathe simulate-site job.dirt --speed 60 &
dirtlathe monitor job.dirt --port 8080 &        # http://127.0.0.1:8080/
dirtlathe run job.dirt
```

In end-to-end runs on real design surfaces, with a person near a machine, a lidar outage, rain, GNSS
float, a lost radio, a site e-stop and a crashed dozer, every fault was handled and the jobs finished
with 95.8–97.6 % of cells in tolerance on the simulated true ground.

## Fill from stockpiles

A `stockpile` is a place where fill is tipped and machines load: an area, and how much it holds. A site can have
several. The controller counts what each one holds, and every fill order names the stockpile to load at and the
volume to take.

```
stockpile north { area rect (170, 0) (200, 40);    available 600 yd3 }
stockpile gate  { area rect (-60, 80) (-30, 110);  available 0 yd3 }      # empty until the trucks come
```

- **Fill the program forgot is still placed.** When a site is set up, the design is compared with the ground.
  Where a fill or finish zone lies under design by more than finishing can make up (deeper than 0.3 ft, 5 m³ or
  more) and no task of the program fills it, a `fill_<zone>` task is added: any machine that can spread, in
  lifts, until the measured ground is up to design. It runs after the cuts that place spoil in the same ground and
  before the finishing of it. If the program rolls none of that ground and the fleet has a roller, a
  `roll_<zone>` task is added too. The log says what was added and why.
- **The nearest stockpile with earth in it is used.** A task that names its `source` takes from those
  stockpiles in the order written. A task that names none, as an added task does, takes from every stockpile of
  the site, the nearest to its zone first, and moves on to the next when one is empty.
- **When the earth runs out the work waits and says what is missing.** The log and the status message give
  the volume each waiting task still needs and what its stockpiles hold. The dashboard shows each stockpile's
  count on the map.
- **A delivery starts it again.** `dirtlathe deliver job.dirt gate 12 --loose` books 12 loose yards tipped at
  `gate`; `--total` sets the count after someone has measured the pile.

Stockpile volumes are bank volume: the room the earth takes once it is in the ground. A loose volume is
converted with the swell the controller has measured on this site so far. The count is kept by the running
controller and starts again from the program's `available` when the controller is restarted; nothing measures the
pile itself yet.

## Soil, topsoil, stone and riprap

A site names what it moves and builds with, and each stockpile what it holds. Each zone can be built in layers,
bottom to top, over the subgrade. The names come from a catalogue of soils, topsoil, AASHTO aggregate sizes,
dense-graded base, riprap classes, fabric, and paving laid by others
([docs/MATERIALS.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/MATERIALS.md)).

```
site pad_north { ...; soil "lean clay"; topsoil 6 in }
stockpile top  { area rect (-40, 0) (-10, 40);  material topsoil }
stockpile st57 { area rect (170, 50) (190, 70); material "#57";  available 400 ton }
stockpile gab  { area rect (170, 75) (190, 95); material GAB;    available 600 ton; density 1.45 ton/yd3 }
stockpile rr   { area rect (-40, 60) (-10, 90); material "NCDOT Class B"; available 80 ton }
zone pad   { role fill; area rect (0, 20) (160, 100); structural; fill_with "select fill"
             layer "No. 57" 4 in; layer "crusher run" 6 in; layer asphalt 3 in }
zone apron { role finish; area rect (0, 0) (20, 20); layer geotextile; layer "NCDOT Class B" 18 in }
```

- **The ground is built in order.** Topsoil comes off first to its own pile. Then the earthwork goes down to the
  subgrade (the design less the layers), and every `until` is measured against it. Then each layer goes on in
  turn from the stockpiles of its material. The paving on top is work by others: the stone finishes under it.
- **Each material stays where it belongs.** Stone and riprap are never earth fill, nor is organic soil anywhere.
  No topsoil, fat clay or elastic silt goes under a structure. Riprap is at least 1.5 times its median stone, as thick as its largest stone, and 6 in.
  Clays are compacted in 6 in lifts. The checker says what is wrong and where.
- **Riprap is set, not pushed.** An excavator sets it, because the class can `place`. A dozer spreads aggregate.
- **Stone is bought by the ton.** `available 400 ton`, and `dirtlathe deliver job.dirt st57 22 --unit ton`.
  A weight becomes placed volume through the material's density or the stockpile's own.
- **The soil sets the planner's first guess.** `soil "lean clay"` (or the file's own swell and shrink) is where
  the planner starts. The controller then measures the real factors from its surveys.

**Pipes** are laid in a trench in five steps: dig along the line to the bottom of the bedding, bed, lay, embed,
backfill. An excavator does each, and a mixer truck pours flowable fill. Trench width, bedding and embedment follow
ASTM D2321 and C1479 unless the program says otherwise, and a trench is flagged from 4 ft deep for a way out, from 5 ft for a trench box and over 20 ft for an engineer's design:

```
pipe p1 { along [(20, 50), (140, 50)]; invert 94.0 ft 93.0 ft; diameter 15 in; material RCP; spoil -> dirt }
```

From LandXML, `dirtlathe plan` builds these layers when the file gives a subgrade surface under the design
(Civil 3D's Datum, say). The materials come from the corridor's layers (Pave1, Base) or a grade model's zone
materials, and their swell and shrink from its cross sections. It writes each pipe of the file as a `pipe` and
orders its stone. Areas the file marks only by material get a typical section marked CHECK.
`dirtlathe inspect job.xml` lists everything in the file and what is used.

## Schedules for project managers

The job's schedule and every work stoppage, as files project managers' software imports:

```bash
dirtlathe schedule job.dirt -o plan --start "2026-12-07 07:00"     # the plan, before the job
dirtlathe run      job.dirt --status-dir status --broker ...        # kept current while it runs
dirtlathe delay    job.dirt cave-in --note "east wall sloughed"     # stop the work for a cause
dirtlathe obstacle job.dirt rock --size "2 ft"                      # a find: stops the work only if it must
dirtlathe resume   job.dirt                                         # restart it; the stoppage ends
```

| File | For |
| --- | --- |
| `<site>.xml` | Microsoft Project XML: Microsoft Project, Procore, Autodesk Construction Cloud, Primavera P6 |
| `<site>.xer` | Primavera P6, Procore, Autodesk Construction Cloud |
| `<site>.csv` | Excel; Buildertrend (it documents no schedule file import: enter from the sheet, or through its API) |
| `<site>.ics` | Outlook, Google and other calendars: each task and stoppage as an event |
| `<site>.pdf` | A status sheet for Bluebeam Revu (markup, Studio sessions) and for print |
| `<site>.json` | Everything, for scripts and integrations |

- **Planned, actual and forecast dates.** The plan (the baseline) is the program run in the simulator. A run adds
  actual starts and finishes, percent complete measured from the latest survey, and forecasts from the pace so
  far, with the time stopped taken out.
- **Every stoppage, with its cause.** `dirtlathe delay` stops every machine at once and records why: weather,
  cave-in, utility, water, equipment, safety, inspection, survey or other, with a note.
- **A rock, a geode or a material does not stop the work unless it must.** `dirtlathe obstacle` (or a machine's
  own report) gives what was found and its size, and the work stops only if it is the size of a person (5.6 ft) or
  more, larger or heavier than every machine on the site can move, or a machine tried and could not move it.
  Anything smaller is moved and the work goes on; the find is logged and kept with the schedule. What each
  machine can move is worked out from its own specification, and only machines online and working count: a dozer
  pushes a rock up to its `blade_height` and half its `weight`; an excavator lifts its rated `lift` (or a fifth of
  its weight); a loader takes half its `bucket_width` and its rated `lift`; a grader half its moldboard and a tenth
  of its weight; a roller or truck nothing. A rock's mass, when not given, is taken as a solid granite sphere of its
  size. A manufacturer's or engineer's figure can be declared instead (`max_object`, `max_object_mass`); none goes
  past a person's size. The checker names any machine whose specification is missing:
  `machine dz1 { class dozer; blade 12 ft; blade_height 4.3 ft; weight 44000 lb }`. Each find is marked on the
  live map. The site e-stop and the program's rules (rain, people near machines, no recent survey) are recorded
  too. Each is an activity under "Work stoppages", and a task it interrupted carries MS Project's Stop
  and Resume dates and a note.
- **The same IDs every time.** A task's ID comes from its name, so re-importing a newer file updates the same
  activities (Procore's lookaheads stay linked) instead of adding new ones.
- **Always whole.** Each file is written beside the old one and renamed over it, on every task start and finish
  and every stoppage, and every minute otherwise. Point the tool, or a synced folder (OneDrive, Google Drive,
  Procore Drive), at the folder.

The one-page console has the same: a **Stop work** control with the causes, and the files to download. The files
are tested by reading them back with MPXJ, the open-source reader of Microsoft Project and Primavera files.

## A field or a swale with no design

A farm field usually comes with no grading model. Two commands write the design from the ground itself (a free
USGS elevation tile, a drone survey, a rover walk) and then the program for it. See
[docs/FIELD.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/FIELD.md).

```bash
# level a field: one plane with enough fall to drain, the cuts paying for the fills
dirtlathe level dem.tif --boundary north_field.kml -o north.dirt --min-slope 0.1 --max-slope 0.3 --edge "20 ft"

# cut a swale along a path drawn in Google Earth
dirtlathe swale dem.tif --line swale.kml -o swale.dirt --bottom "4 ft" --depth "1 ft" --side-slope 4 --grade 0.5
```

`dirtlathe swale` finds the highest bottom that drains: at least the asked depth below the ground everywhere, and
falling at least the asked grade the whole way. No line that drains moves less earth. The channel has a flat
bottom, sloped sides and rounded ends, and is only ever cut.

**Work along a line.** A cut or finish task may carry `along [(x, y), ...]`: a swale's centreline, a ditch, a
road's edge. Each pass is then a lane, the line itself or the line moved a whole number of tool widths to one
side. A machine works its way along the line and comes back along it, and a lane stops short of an exclusion
zone. The line says where to drive. The measured ground still says how deep each pass cuts and when the task
is done.

```dirtlathe
task ditch {
  op      cut
  zone    strip
  by      class dozer
  max_cut 0.4 ft per pass
  along   [(20, 20), (60, 50), (100, 100)]
  spoil   -> sp1
  until   in_tolerance(strip)
}
```

The sides of a swale slope across the direction of travel. They need a blade that tilts, or a machine whose own
grade control takes the surface. `dirtlathe blade --tilt-valve` (next section) tilts a blade through a second valve
board. `dirtlathe mavlink --blade-servo` moves one actuator and cuts the flat bottom.

## A grade box beside AgOpenGPS

AgOpenGPS steers the tractor; `dirtlathe blade` holds the blade behind it. One program on the tractor's computer reads
an RTK antenna on the blade, works out how far the cutting edge is above the surface the next pass should leave,
and sends that to an **OpenGrade** valve board: the Nano board on USB, or OpenGrade3D's Teensy board on the
network. It needs no controller, no broker and no survey. The board acts only while its work switch is on, so
the person on the tractor keeps the last word. The antenna may be on an AgOpenGPS GPS board or be any RTK
receiver read directly. A board on a serial port needs one extra, pyserial: `pip install "dirtlathe[serial]"`.

```bash
# once: the cutting edge standing level on ground of known site elevation
dirtlathe blade field.dirt --valve serial:/dev/ttyUSB0 --gnss udp://:9999 --origin LAT,LON --box box.json --zero 101.25

# once per valve: blade in the air near the middle of its travel, work switch on, everyone clear
dirtlathe blade field.dirt --valve serial:/dev/ttyUSB0 --gnss udp://:9999 --origin LAT,LON --box box.json --calibrate lift

# grade, only while AgOpenGPS is steering
dirtlathe blade field.dirt --valve serial:/dev/ttyUSB0 --gnss udp://:9999 --origin LAT,LON --box box.json --with-agopengps

# with a tilt cylinder: a second board, and a two-antenna receiver read directly, its second antenna on the right
dirtlathe blade field.dirt --valve serial:/dev/ttyUSB0 --tilt-valve serial:/dev/ttyUSB1 --gnss tcp://localhost:9001 \
     --heading-offset -90 --origin LAT,LON --box box.json
```

- **Valves are measured, not looked up.** A valve's standard size (D03, D05) says how it bolts on. How fast your
  blade moves also depends on the cylinder, the pump and the hoses. `--calibrate` pulses the valve, watches the
  antenna and sets the board's eight numbers from what it measured. It recognises an open-and-shut valve,
  swapped coils, a work switch left off and a valve too quick for the board.
- **Several passes with no survey.** The ground is followed from the blade's own cuts: each pass may cut one
  `max_cut` deeper than the last, down to the design and never past it. Fill is not followed.
- **Tilt.** `--tilt-valve` names a second valve board, on the tilt cylinder. With two antennas side by side on
  the blade the edge is laid on the cross slope of the wanted surface, which the sides of a swale need.
- **Two antennas, with or without a board.** The blade's heading and roll come from an AgOpenGPS two-antenna
  board, from OpenGrade3D's Teensy board, or straight from a two-antenna receiver such as a Unicore UM982: GGA
  for the position and `$GNHPR` for the line between the antennas. `--heading-offset -90` or `90` says which
  antenna is on which side. So lift and tilt need two Nano boards and one receiver, and nothing else.
- **It does not cut on a guess.** Without an RTK-fixed position the blade is lifted and left alone, and so is
  a blade with a tilt cylinder whose roll is not known. Positions from two GPS boards on one port, the
  tractor's and the blade's, are refused until the blade's is named.

**It has not moved a real blade.** It is tested against stand-ins for both boards that follow the published
firmware, a simulated valve and cylinder, and a noisy, late antenna, over real serial and network ports. Make
the first passes in the air. See
[docs/FIELD.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/FIELD.md#a-grade-box-beside-agopengps-dirtlathe-blade) for the links, the box file and
every case in which it will not cut.

## On a real site

The same controller runs real machines. What a first field test needs, in the order it is set up:

```bash
# 1. The broker: encrypted, a name and password per client, each machine limited to its own topics
dirtlathe broker job.dirt --host site-server --address 192.168.1.10 && sudo sh broker/install.sh

# 2. Positions and vehicles (each on its machine's computer, with its own password file)
dirtlathe mavlink job.dirt --machine dz1 --vehicle udp:127.0.0.1:14550 --origin LAT,LON --broker mqtts://dz1@site-server

# 3. Ground, people, rain
dirtlathe terrain job.dirt scans/ --watch --ground-filter --objects --broker mqtts://sensors@site-server
dirtlathe sense   job.dirt --areas cameras.json --tags people.json --rain --origin LAT,LON \
             --broker mqtts://sensors@site-server

# 4. The controller, the dashboard with a recording of every message, and the e-stop
dirtlathe run     job.dirt --real-time --broker mqtts://controller@site-server
dirtlathe monitor job.dirt --mcap run.mcap            --broker mqtts://supervisor@site-server
dirtlathe estop   job.dirt                            --broker mqtts://supervisor@site-server

# 5. Everyone clear? Then, and only then: nothing moves before this, nor after any fault until it is given again
#    (docs/SAFETY.md; take docs/FIELD_CHECKLIST.md to the machine)
dirtlathe resume  job.dirt                            --broker mqtts://supervisor@site-server

# 6. A truck has tipped 12 loose yards at stockpile sp1
dirtlathe deliver job.dirt sp1 12 --loose             --broker mqtts://supervisor@site-server
```

- **Any machine that is open can be driven.** ArduPilot, ROS 2 with Nav2, VDA 5050, or dirtlathe Wire spoken
  directly. `dirtlathe conform` checks a machine before it is trusted. For a machine with nobody aboard,
  `dirtlathe mavlink --blade-servo` also holds the blade to the next-pass surface, level across its width and
  never deeper at either end than that end's ground allows. See "Connecting a machine" in
  [docs/FIELD.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/FIELD.md), which also lists which machines on the market are open and which are not.
- **Machines protect themselves.** `dirtlathe mavlink` uploads the site boundary and exclusion zones to the vehicle
  as fences and switches on its failsafe, so it holds if dirtlathe or the radio dies. `dirtlathe opera` reports stops by
  Nav2's Collision Monitor and carries on when the way is clear.
- **What cannot be seen is unsafe.** A blind camera, a silent camera system or a stopped sensor program counts
  as a person there. A machine whose clock is more than 2 s off gets no orders. Stale survey data holds
  every machine.
- **People are found two ways and the two are compared.** Phones (OwnTracks, Wi-Fi signal, Meshtastic) say who
  is on the site and roughly where; cameras calibrated to the ground and lidar scans say exactly where someone
  stands. Where everyone on foot is tagged, a phone's wide circle becomes the place the person is seen, and a
  phone heard where nobody is seen stops the machines. Wi-Fi alone places nobody: its circle is about 170 m
  across a site. See "People on foot" in [docs/FIELD.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/FIELD.md).
- **Nothing depends on one message.** A machine announces itself again after every reconnect, sensors repeat
  what they see, and the e-stop is retained, so after a dropped radio link or a restarted broker everyone knows again
  where things stand. A real machine that stopped meanwhile stays stopped until a person resumes it.

dirtlathe works with the equipment through files and simple streams, with no vendor SDKs: LandXML next-pass
surfaces for **Cat Grade with 3D** (and Trimble, Topcon, Leica), `.agd` design grids for **OpenGrade3D**,
field folders for **AgOpenGPS** (boundary, AB lines, and a curve track for every line a task runs along),
survey points from **Emlid Reach**, **QField** and **QGIS**, NMEA from any
RTK receiver (the `$PANDA` and `$PAOGI` of **AgOpenGPS GPS boards** and the `$GNHPR` of a two-antenna
**Unicore UM982** included), and LAS/PCD scans from a
**DJI Zenmuse L2** or **Livox Mid-360**. See
[docs/FIELD.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/FIELD.md) for the commands, the coordinate setup and what cannot be connected
(Cat Command, closed retrofit kits).

```bash
dirtlathe terrain site.dirt scan.las --world-origin 600000,3812000          # grid a lidar scan
dirtlathe export  site.dirt --to landxml -o next.xml --ground scan.las --world-origin 600000,3812000
dirtlathe score   site.dirt rover.csv --zone pad --world-origin 600000,3812000
```

## Tested as a whole system

`tools/site_soak.py` runs a complete job on the example site the way a real one runs: a broker, the
controller, the dashboard and one process per machine, with a person near a machine, a lidar outage, rain,
GNSS float, a lost radio and an e-stop along the way. It samples every process and validates every recorded
message. The run for v0.0.8, 35 minutes at 6× real time:

| Checked | Result |
| --- | --- |
| The job | finished in 209 site minutes with 6 replans; 97.4 % of the pad within ±0.1 ft on the true ground; soil factors learned as 1.300 and 0.708 (true: 1.3 and 0.7) |
| Errors | none logged by any of the nine processes; all exited cleanly; none left running |
| Messages | 24,819 recorded, all valid against the Wire schema |
| Memory | no leak found: Python-level allocations flat in every process; controller level at 48 MB after 10 minutes; each machine process 40.3 to 40.9 MB over the run, still creeping by 2 to 6 kB a minute at the end |
| Message transport | 490,120 messages (27 machine-hours of state) in 150 s: all delivered, memory flat |
| Broker restarted mid-job | every process reconnected; job finished, 98.5 % in tolerance |
| Controller killed mid-job | restarted 8 s later and finished the job, 97.8 % in tolerance |

Run again in December 2026 on the whole example (topsoil, earthwork, a storm drain, stone layers and riprap) for 79
minutes at 6×, with a phone-sized browser on the live map throughout: no errors, all 56,116 messages valid, no process
growing by more than 18 kB a minute, and the phone page's memory flat at 1–2 MB. It found one fault, in the
simulator's own scoring (details in [docs/RUNTIME.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/RUNTIME.md)); after the fix the job scores 98.6 % on the true ground.

The first run of this test, on v0.0.7, was not that clean. It found that a machine stayed written off after any
reconnect, that a restarted controller reused its order ids, that one lost message could hold the site for good,
that late surveys upset the soil estimates, and that the published schema did not match the messages. All are
fixed in v0.0.8;
[docs/RUNTIME.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/RUNTIME.md) has the details, and [CHANGELOG.md](https://github.com/shawnbreaux/dirtlathe/blob/main/CHANGELOG.md) the list.

## Integrations

Every integration is an optional, FOSS extra (`pip install "dirtlathe[all]"`); the core needs numpy only.
[docs/INTEGRATIONS.md](https://github.com/shawnbreaux/dirtlathe/blob/main/docs/INTEGRATIONS.md) lists each one with its licence and what it was tested against.

- **Vehicles:** ArduPilot Rover and other MAVLink ground vehicles (`dirtlathe mavlink`), VDA 5050 3.0 robots
  (`dirtlathe vda5050`), and PWRI's OPERA machines on ROS 2 (`dirtlathe opera`: IC120 carriers through Nav2, the ZX200's
  arm cutting to grade). Tested against ArduPilot SITL, the official VDA 5050 schemas, Nav2 and ros2_control.
- **AgOpenGPS and its boards:** field folders with AB lines and curve tracks (`dirtlathe export`), GPS boards'
  `$PANDA` and `$PAOGI` sentences (`dirtlathe nmea`, `dirtlathe blade`), and both OpenGrade valve boards (`dirtlathe blade`).
  dirtlathe speaks their message formats and copies none of their code.
- **Site sensors:** people from Frigate's cameras and rain from an rtl_433 gauge (`dirtlathe sense`); lidar scans as
  they are written (`dirtlathe terrain --watch`).
- **Broker:** Mosquitto with TLS, set up by `dirtlathe broker`; tested in CI on Ubuntu's packaged, AppArmor-confined
  service.
- **Positioning:** `dirtlathe nmea tcp://…` reads RTKLIB, RTKBase or a receiver directly; `dirtlathe blade` also reads a
  two-antenna receiver's heading and roll (`$GNHPR`); chrony and gpsd keep the site's clocks together.
- **Survey data:** OpenDroneMap project folders, LAZ with a ground filter that removes machines, people
  and brush (checked against PDAL's SMRF), GeoTIFF DEMs, QField and QGIS survey points, and real CRSs
  through pyproj.
- **Design data:** LandXML; DXF 3D faces and polyface meshes (what Civil 3D, Carlson and every machine control
  office tool exchange); survey point files (PNEZD and the like, triangulated); ESRI ASCII grids; IFC 4.3 surfaces
  through IfcOpenShell; GeoTIFF surfaces; boundaries and zones from GeoJSON, shapefiles or DXF polylines;
  `export --to landxml | dxf | geotiff | geojson`. The vendors' closed formats (Trimble TTM, SVD, SVL, DSZ, VCL;
  Topcon TP3, TN3, LN3; Leica DBX) are not read: every one of their office tools exports LandXML or DXF.
- **Soil physics:** `dirtlathe soil-calibrate` derives roller compaction per pass from Project Chrono's SCM
  soil model; `simulate-site --soil-table` uses it.
- **Operations:** Prometheus `/metrics` for Grafana, and every Wire message recorded to MCAP for Lichtblick
  or PlotJuggler (`dirtlathe monitor --mcap`).

## Repository layout

| Path | Purpose |
| --- | --- |
| `dirtlathe/lexer.py`, `dirtlathe/parser.py` | Tokenizer and recursive-descent parser; errors carry line:column |
| `dirtlathe/checker.py` | Units and dimensions, references, dependency cycles, capability coverage |
| `dirtlathe/evaluate.py` | Evaluates `when` / `until` conditions against a site context (SI units) |
| `dirtlathe/compiler.py` | JSON manifest and plain-English explanation |
| `dirtlathe/landxml.py` | LandXML TIN reader/writer and rasterizer |
| `dirtlathe/sim.py` | Closed-loop reference simulator with a volume ledger |
| `dirtlathe/ui.py`, `dirtlathe/ui.html` | `dirtlathe ui`: the one-page site console and its server |
| `dirtlathe/brand.css`, `dirtlathe/brand.py` | The look the pages share: colours and heading font; the colours with a safety meaning stay in each page |
| `dirtlathe/fill.py` | Fill the design needs and the program does not ask for; which stockpile a load comes from, by its material; stockpiles counted by volume or weight |
| `dirtlathe/materials.py` | The catalogue: soils, topsoil, aggregates, riprap, fabric, paving; their factors, densities and limits |
| `dirtlathe/density.py`, `dirtlathe/takeoff.py` | Density tests and what they hold back; quantities, and ground too steep for the machines |
| `dirtlathe/pipes.py` | Pipes: trench, bedding, pipe, embedment, backfill; widths and depths by national practice |
| `dirtlathe/stages.py` | Topsoil off, earthwork to subgrade, each layer in turn: the targets and the tasks dirtlathe adds |
| `dirtlathe/landxml_data.py` | Everything a LandXML file holds, and `dirtlathe inspect`'s report |
| `dirtlathe/rng.py` | Specified counter-based RNG, reproducible in any language |
| `dirtlathe/wire.py` | dirtlathe Wire message builders |
| `dirtlathe/grid.py`, `dirtlathe/geo.py` | The site height grid; placing it on WGS84 and projected coordinates |
| `dirtlathe/pointcloud.py` | Streaming LAS/LAZ and PCD readers (DJI L2, Livox Mid-360), gridding, ground filter |
| `dirtlathe/obstacle.py` | Whether a find (rock, geode, material) stops the work: the size of a person, or beyond every machine |
| `dirtlathe/schedule.py` | Schedules and stoppages as MS Project XML, P6 XER, CSV, iCalendar, PDF and JSON |
| `dirtlathe/cadfiles.py` | DXF 3D faces, polylines and DXF export; survey points and their Delaunay triangulation; ESRI ASCII grids |
| `dirtlathe/surfaces.py` | IFC 4.3 and GeoTIFF surfaces; GeoJSON, KML and shapefile areas; GeoTIFF and GeoJSON export |
| `dirtlathe/survey.py` | Emlid/RTK survey CSV, NMEA GGA to Wire state, scoring against design |
| `dirtlathe/plan.py` | `dirtlathe plan`: grading LandXML to a site program |
| `dirtlathe/level.py` | `dirtlathe level`: a levelling design (best-fit plane, slope limits, cut/fill balance) from the ground alone |
| `dirtlathe/swale.py`, `dirtlathe/line.py` | `dirtlathe swale`: a channel that drains, designed along a line; stations and offsets along a line, for tasks that run `along` one |
| `dirtlathe/runtime/` | Controller over MQTT, simulated world, machines (optionally PyBullet physics) and probe |
| `dirtlathe/runtime/lidar.py` | A lidar on a machine: stops it for what is near, slows it on the way there, and has other machines pass that place slowly |
| `dirtlathe/runtime/sicklidar.py` | `dirtlathe sicklidar`: a SICK TiM571's scans to the autopilot, and its bench test |
| `dirtlathe/runtime/bridge.py`, `mavlink.py`, `vda5050.py`, `opera.py` | Real vehicles as dirtlathe machines: one safety loop, three protocols |
| `dirtlathe/runtime/blade.py` | A blade held to the next-pass surface by the bridge, for a machine with nobody aboard |
| `dirtlathe/runtime/gradebox.py`, `dirtlathe/aog.py` | `dirtlathe blade`: the grade box, its valve calibration, and the AgOpenGPS family's message formats |
| `dirtlathe/conform.py` | `dirtlathe conform`: the eight checks a machine must pass to be driven by dirtlathe |
| `dirtlathe/sensors.py` | `dirtlathe sense`: people from Frigate (placed on the ground by calibrated cameras), rain from rtl_433, as Wire messages |
| `dirtlathe/tags.py` | People located by phone, Wi-Fi and tracker; matching them with what lidar and cameras see; the Wi-Fi model learnt on site |
| `dirtlathe/wirelog.py` | MCAP recorder for Wire messages |
| `dirtlathe/session.py`, `dirtlathe/learn.py` | The record every command keeps of itself, and the report on a run |
| `dirtlathe/broker.py` | `dirtlathe broker`: certificates, passwords, access rules and install script for the site's Mosquitto |
| `dirtlathe/runtime/chrono_soil.py` | Roller compaction curves from Project Chrono's SCM soil model |
| `tools/integration-envs.sh` | Conda environments for Chrono, ROS 2 (OPERA) and PDAL, for the integration tests |
| `tools/site_soak.py` | Runs a whole simulated site and reports each process's memory, files and threads; can restart the broker or the controller mid-job, and keep the live map open in a phone-sized browser |
| `dirtlathe/monitor.py`, `dirtlathe/monitor.html` | Live overview map and replay pages |
| `dirtlathe/photo.py` | An aerial photo under the map: PNG or JPEG with a world file, or a GeoTIFF |
| `dirtlathe/target.py`, `dirtlathe/export.py` | Next-pass surface; LandXML (Cat Grade 3D), OpenGrade3D `.agd`, AgOpenGPS field folder with AB lines and curve tracks |
| `examples/` | Example program and surfaces, comparison plot, Monte Carlo study |
| `tests/` | 1,313 tests: the console on a phone over HTTPS, paired by QR code (in a real browser too), pipes trenched, bedded, laid, embedded and backfilled in order (simulator and live controller), flowable fill poured, soils, stone and riprap kept where they belong, a pad built in order (topsoil, subgrade, stone) by the simulator and by the live controller against the simulated site, deliveries by weight, every part of a Civil 3D LandXML file read and planned from, the overview map in a real browser (photo, trails, finds, stoppages), finds the machines move and finds that stop the work, schedule files read back by MPXJ, a cave-in stoppage through a whole run, surfaces from DXF, survey points and ASCII grids checked against LandXML, the one-page console (imports, unsafe zips, other sites refused, a simulated run with its own broker), language, I/O, simulator invariants, field adapters, planner, fill from stockpiles (added tasks, the nearest stockpile, running out, deliveries), field levelling from rasters and boundary files, passes along a line and the swale designer, controller loopback, a full multi-process MQTT run with faults in which every message is validated against the schema, reconnects and restarts, vehicle bridges (ArduPilot SITL and a fake ArduPilot, VDA 5050, RTKLIB, OPERA on Nav2 and ros2_control, ArduPilot fences and failsafe, Nav2's Collision Monitor), e-stop and SIGTERM safety, a TLS broker with access rules (also on a system-installed Mosquitto), site sensors (a stand-in Frigate, rtl_433 on recorded gauges), people located by phone and matched with cameras and scans (3,000 random sites), a blade held by the bridge and the conformance check (both against a fake ArduPilot), the grade box and its valve calibration against stand-ins for both OpenGrade valve boards on real serial and UDP ports, Chrono soil, integrations (PDAL cross-check included), a machine that leans too far or rolls over, a lidar on a machine, density tests, takeoff quantities against the simulator, parser fuzzing; every test also fails on a leaked thread, process or file |

## Development

```bash
pip install -e ".[dev]"
pytest -q --cov=dirtlathe          # 1,313 tests, about 25 min; the MQTT tests need mosquitto
python tools/site_soak.py out/ --speed 60     # a whole simulated site, watched; about 4 min
ruff check dirtlathe tests examples
mypy dirtlathe
python examples/study.py      # about 1 min on 2 cores; rewrites results/
```

CI runs the tests on Python 3.10 to 3.13, sets up the secured broker on Ubuntu's packaged Mosquitto and
tests against it, and runs lint, type checks and a reproducibility check of the example surfaces. Contributions: see [CONTRIBUTING.md](https://github.com/shawnbreaux/dirtlathe/blob/main/CONTRIBUTING.md).

## Status and safety

v0.0.23 is an early draft; the language and wire format will change. Releases are pre-releases on
[GitHub](https://github.com/shawnbreaux/dirtlathe/releases); [CHANGELOG.md](https://github.com/shawnbreaux/dirtlathe/blob/main/CHANGELOG.md) says what each one changed. **dirtlathe does not make a
machine safe.** Machines directed by dirtlathe need their own certified safety systems and a site risk
assessment (ISO 17757). The reference simulator is a test tool, not a planner for real equipment.

## License

Code: [Apache 2.0](https://github.com/shawnbreaux/dirtlathe/blob/main/LICENSE), which includes an explicit patent grant. Specification: [CC BY 4.0](https://github.com/shawnbreaux/dirtlathe/blob/main/LICENSE-SPEC).
If you use dirtlathe in research, please cite it (see [CITATION.cff](https://github.com/shawnbreaux/dirtlathe/blob/main/CITATION.cff)).
