# dirtlathe: An Open Language for Programmable Earthmoving

Specification v0.0.1 (draft), 2026-11-25. Licensed under CC BY 4.0 (see `LICENSE-SPEC`).

## Purpose and principles

dirtlathe is an open, vendor-neutral language for writing a program for a whole earthmoving site. It describes the finished ground, the machines and sensors on hand, the work to be done and the safety rules. A planner turns that into passes for each machine, then checks the real ground against the goal from overhead sensing until the site is in tolerance.

It fills the gap between what is already standardized (design surfaces in LandXML and IFC, server-to-server site data in ISO/TS 15143-4) and the proprietary pass planners inside each vendor's autonomy stack.

| CNC | dirtlathe |
| --- | --- |
| CAD part model | `site` + `design` (a LandXML, DXF, IFC or raster surface) |
| Stock and fixtures | `zone`, `stockpile`, exclusion areas |
| Machine and tool table | `machine` declarations with capabilities |
| CAM operations | `task` blocks (cut, fill, spread, compact, trench, haul) |
| Touch probe | `probe` (tethered drone lidar, machine-mounted sensors, rovers) |
| Interlocks | `rule` blocks |
| G-code sent to the controller | dirtlathe Wire orders over MQTT |

Design principles:

1. **Goals, not toolpaths.** A program says what the ground must become and the limits on getting there. The planner chooses the passes. Soil swells, shrinks and moves, so fixed toolpaths written in advance would be wrong by the second pass.
2. **Closed loop by default.** Every task ends on a measured condition (`until residual(A) < 0.2 ft`), never on a pass count alone.
3. **Units are mandatory.** Every length, rate and volume carries its unit. A bare number where a quantity is expected is an error.
4. **Readable by an operator.** A foreman should be able to read a `.dirt` file and say what the site will do.
5. **Safety is layered, never delegated.** Machine-level safety and hardware e-stops always win. dirtlathe rules add site-level holds on top and can never switch a machine's own protections off.
6. **Vendor-neutral.** Any machine that speaks dirtlathe Wire can take orders, whatever its brand or autonomy kit.

License: the specification is published under CC BY 4.0 and the reference implementation under Apache 2.0, whose explicit patent grant and patent-retaliation clause protect implementers. Publishing the spec openly, with a date, also puts the ideas on the public record as prior art.

## Core model

A dirtlathe program is a set of declarations. Order in the file doesn't matter; dependencies are stated with `after`.

| Declaration | What it describes | Key fields |
| --- | --- | --- |
| `site` | The job: coordinate system, units, finished surface, boundary, soil | `crs`, `units`, `datum`, `design`, `existing`, `boundary`, `grid`, `soil` (a soil of the catalogue: the planner's starting swell and compaction), `swell`, `shrink` (factors, overriding the soil's), `topsoil` (depth stripped first) |
| `probe` | A source of measured ground surface | `kind`, `sensor`, `rate`, `accuracy`, `coverage`, `stale_after`, `endpoint` |
| `machine` | One physical machine and what it can do | `class`, `caps`, tool size (`blade`, `bucket`, `drum`, `capacity`, `width`), specification (`weight`, `blade_height`, `bucket_width`, `lift`; or `max_object`, `max_object_mass`): what it can move out of the way, `max_speed`, `max_slope` (the steepest ground it is to stand on, a ratio such as `25 %`; 25 % if not stated), `endpoint`; `lidar_stop` and `lidar_slow` (it carries a lidar: how near a thing may come before the machine stops, and from where in it slows) |
| `zone` | An area of the site with a role | `role` (cut, fill, finish, exclusion), `area`, `tolerance`, `lift`, `compaction` (the density its fill must reach; 95 % if not stated), `density_tests <n>` (how many density tests must pass before the zone counts as compacted), `buffer`, `structural` (it carries a building, slab or pavement), `fill_with` (the material its fill must be), `layer <material> [<thickness>]` (repeatable, bottom to top) |
| `stockpile` | A place where spoil is put, fill or stone is tipped and loaded; a site may have several | `area`, `capacity` (the most it may hold, as it lies: what does not fit goes to the next place a task names), `available` (what it holds at the start, a volume or a weight; nothing if not stated), `material` (default site soil), `density` |
| `pipe` | A pipe to lay in a trench | `along` (its line), `invert` (at the first and last point), `diameter`, `material` (RCP, VCP, DIP, PVC, HDPE, PP, CMP, steel pipe), `bedding <material> [<thickness>]`, `embedment <material> [<height over the crown> \| springline \| crown]`, `backfill <material>`, `width`, `outside`, `spoil` |
| `task` | Work to be done, ending on a measured condition | `op`, `zone`, `by`, `max_cut`, `lift`, `passes`, `along`, `spoil`, `source`, `after`, `until`; and `depth`, `speed` and `priority`, which the checker reads and the reference planner does not yet act on (it warns) |
| `rule` | A site-level safety or quality condition and its response | `when`, `do` |
| `replan` | When the planner must recompute passes | `when` |

**The ground is a height grid.** The site is a raster of cells (`grid 1 ft` by default). Each cell holds three values: `design` (target elevation), `actual` (latest probe measurement) and `residual = actual - design`. A positive residual means material still to remove; a negative one means material still to place.

**Design surfaces need not cover the site.** Outside the design surface the design is the existing ground, so no work is wanted there; the existing surface must cover the whole site grid.

**Zones can be drawn or derived.** A zone is either a polygon (`area rect (...) (...)`, `area polygon [...]` or `area file "x.geojson"`) or computed from the grid (`area where residual > 0.1 ft`). Derived zones are re-evaluated after every probe update, so a cut zone shrinks as it is cut.

**Materials are named, and kept where they belong.** A site's soil, its stockpiles' contents and its zones' layers name materials of the catalogue in [docs/MATERIALS.md](docs/MATERIALS.md): soils (`"lean clay"`, `"fat clay"`, `sand`...), `topsoil`, aggregates (`"No. 57"`, `"crusher run"`...), riprap (`"NCDOT Class B"`...), `geotextile`, and paving and slabs laid by others (`asphalt`, `concrete`). A fill task takes soil, or what its zone's `fill_with` names; stone and riprap are never earth fill and spoil never goes into a stone pile; a `structural` zone takes no topsoil and no fat clay; riprap is at least 1.5 × its median stone, as thick as its largest and 6 in; paving is only ever the top layer. Soil is counted in bank volume and stone in placed volume; a weight becomes a volume through the material's density, or the stockpile's.

**A zone with layers is built in stages.** The design is the finished surface. Where a site declares `topsoil`, each zone first loses that depth to a topsoil stockpile; then the earthwork aims at the subgrade (the design less every layer); then each layer is placed in turn, bottom to top, from the stockpiles of its material. Every condition (`residual`, `in_tolerance`, ...) is measured against the stage the zone is in, so a cut ends at the subgrade. Paving and slabs on top are laid by others: the work finishes under them.

**Machines are matched by capability.** A task names a class (`by class dozer`), a specific machine (`by dz1`) or a capability (`by cap compact`). The planner assigns any idle machine that matches.

**Tasks are goals with limits.** A task's `until` is the done condition. Its limits (`max_cut 0.5 ft per pass`, `lift 8 in`, `passes 4`) bound how each pass may be planned. The planner may split a task into as many passes as it needs. `along [(x, y), ...]` on a cut or finish task gives a line to work along (a swale's centreline, a road's edge): every pass then follows that line, or the line moved a whole number of tool widths to one side, and a machine comes back along it in the other direction. The line says where to drive; the measured ground still says how deep to cut and when the task is done. `spoil -> [C, sp1]` lists destinations in order: fill `C` first, overflow to `sp1`. `after T start` waits for task `T` to begin; `after T` or `after T done` waits for it to finish.

## Syntax reference

A file starts with `dirtlathe 0.0.1`, then declarations of the form `kind name { field value ... }`. Fields end at a newline or `;`, so one-line blocks use semicolons: `machine dz1 { class dozer; blade 12 ft }`. Comments start with `#`.

```
program    = header { decl } ;
header     = "dirtlathe" VERSION ;          (* dirtlathe 0.0.1 or dirtlathe 0.0.2 *)
decl       = KIND NAME "{" { stmt ( NEWLINE | ";" ) } "}" ;
KIND       = "site" | "probe" | "machine" | "zone" | "stockpile"
           | "pipe" | "task" | "rule" | "replan" ;
stmt       = KEY ( expr                       (* when, until *)
                 | "where" expr               (* area where ... *)
                 | { atom } ) ;
atom       = quantity | NUMBER | STRING | IDENT | list | point | "->" atom ;
quantity   = [ "±" ] NUMBER UNIT ;
list       = "[" [ atom { "," atom } ] "]" ;
point      = "(" NUMBER "," NUMBER ")" ;
expr       = or ;  or = and { "or" and } ;  and = not { "and" not } ;
not        = "not" not | cmp ;
cmp        = sum [ ( "<" | "<=" | ">" | ">=" | "==" | "!=" ) sum ] ;
sum        = prod { ( "+" | "-" ) prod } ;
prod       = unary { ( "*" | "/" ) unary } ;
postfix    = primary { "(" args ")" | "." IDENT } ;
```

**Units.** Every quantity carries a unit, and the checker rejects a bare number where a quantity belongs. Coordinates in points are the exception: they are always in the site's units and CRS.

| Dimension | Units |
| --- | --- |
| Length | `mm` `cm` `m` `in` `ft` `usft` (US survey foot) `yd` |
| Area | `ft2` `yd2` `m2` `ac` |
| Volume | `ft3` `yd3` `m3` |
| Mass | `kg` `lb` `ton` (US short ton) `tonne` |
| Density | any mass/volume, e.g. `ton/yd3` |
| Time | `s` `min` `h` |
| Speed | `mph` `kmh` |
| Rate | any length/time, e.g. `in/h` |
| Ratio | `%` |

**Areas.** `rect (x1, y1) (x2, y2)`, `polygon [(x, y), ...]`, `file "area.geojson"`, or `where <cell condition>` using the cell values `residual`, `design` and `actual`.

**Condition functions.** These are the only names a `when` or `until` condition may use.

| Function | Returns | Meaning |
| --- | --- | --- |
| `residual(Z)` | length | 95th percentile of \|actual − design\| in zone Z. Also `.high` (95th percentile, signed), `.low` (5th percentile, signed), `.max`, `.min`, `.mean` |
| `in_tolerance(Z)` | true/false | `residual(Z)` is within Z's ± tolerance |
| `volume_remaining(Z)` | volume | Absolute cut plus fill still to do in Z |
| `compaction(Z)` | ratio | How far Z's fill is rolled: Z's stated `compaction` when all of it has been rolled, less by up to 0.10 for the share that has not. It is **coverage, not a measured density**. Density tests reported for Z (the `density` message) can only lower it: it stays under the target while a failed test stands, or while fewer than `density_tests` have passed |
| `age(P)` | time | Time since probe P last delivered a surface |
| `proximity(a, b)` | length | Closest distance between the two: `person`, `machine` (any) or a machine by its name. Between machines it is the distance between their reported positions, not their edges, so allow for their size. No sensor reports a `vehicle` as one: what cannot be told apart counts as a person |
| `weather(rain \| wind)` | rate or speed | Current site weather reading |
| `done(T)`, `progress(T)` | true/false, ratio | Task state |
| `deviation()` | length | 95th percentile difference between the measured and predicted surface over ground worked since the last survey |
| `elapsed()` | time | Time since the program started |

Comparisons convert both sides to SI and use a relative epsilon of 1e-9, so `compaction(C) >= 95 %` behaves as written.

**Actions** (rules only): `stop`, `hold`, `pause`, `resume`, `slow <speed>`, `alert "message"`. Each takes a target: `all`, a machine name, `task <name>`, `class <class>` or a list. An alert may leave it out; a `slow` may give its speed before the target or after it (`slow 3 mph all`, `slow all 3 mph`).

**Checker guarantees.** A program that passes `dirtlathe check` has: exactly one site; no duplicate names; every reference resolved to the right kind; every quantity in the right dimension; true/false conditions in every `when` and `until`; no `after ... done` cycles; and at least one declared machine of the class, or with the capability, each task names. It also refuses numbers no site has (a negative speed, a slope over 100 %, a pile holding more than its `capacity`), areas that enclose nothing or cross themselves, a zone wholly outside the boundary, a `proximity` of things that have no position, an `until compaction(Z)` that asks for more than Z's own `compaction` and so could never hold, a comparison of a function with a fixed value it can never have (`proximity(person, machine) < -20 ft`), and a machine named `all`, `machine`, `person` or `vehicle`, which mean something else in a rule. A machine or a class that lacks the capability its task's operation needs is a warning, not an error: the planner gives the task to it all the same.

## Closed-loop execution

A dirtlathe runtime repeats one loop for every new survey, and every decision in it is made from measured ground, not from what the plan expected.

```
 1 Probe surveys ──► 2 Compare to design ──► 3 Apply rules
       ▲                                          │
       │ machines move the earth                  ▼
 6 Send orders ◄── 5 Replan if needed ◄── 4 Close finished tasks
```

Rules run before anything else in each cycle, so a safety stop is never queued behind planning work.

1. **Measured, not predicted.** `until`, `when` and `replan` conditions are evaluated on the latest probe surface. The planner may keep a predicted surface between surveys to plan passes, but it never closes a task on a prediction.
2. **Eligible and satisfied means done.** A task is done when its `after` dependencies are met and its `until` holds, even if it never ran a pass. A fill zone that is already at grade needs no work.
3. **Replan on drift.** When a `replan` condition holds, typically `deviation() > 0.15 ft`, the planner rebases its prediction on the measured surface. It also re-estimates material factors (swell, compaction shrink) from ground worked since the last survey.
4. **Replan on stall.** If a task is eligible and not done, but the planner has no work for it, the runtime must rebase on the latest survey before trying again. This is built in and needs no declaration. A survey taken before the last pass finished does not show that pass and must not be rebased on: the runtime waits for the next one.
5. **Stale data stops work.** If no probe has delivered within its `stale_after` time (default 3 × `rate`), a conforming runtime must hold new orders, whether or not the program has a rule for it.
6. **Orders are small.** Each order covers one pass in one work window (a strip, or a piece of a lane along a task's line), so a replan never has to unwind a long queued sequence.
7. **The design is filled whether or not the program says so.** Where a fill or finish zone starts under design by more than finishing passes make up, and no `fill` or `spread` task covers it, the runtime adds one (`fill_<zone>`, `by cap spread`), after the cuts that place spoil in that ground and before its finishing, and a rolling task if the program has none there and a machine can compact. It reports every task it adds.
8. **Topsoil, subgrade, layers.** Where the program strips topsoil or a zone has layers, the runtime adds a `strip_<zone>` task before all other work there, aims the earthwork at the subgrade, and adds a `layer_<zone>_<n>` task (`op place`) for each layer, after every task touching the zone and the layer under it, `by cap place` for riprap and `by cap spread` for anything else. Each takes only from stockpiles of its material.
9. **Pipes, in five steps.** For each `pipe` the runtime adds `trench_<pipe>` (by cap trench, along the pipe's line, spoil to a stockpile), `bed_<pipe>`, `lay_<pipe>`, `embed_<pipe>` (by cap place) and `backfill_<pipe>` (by cap place, or cap pour for flowable fill), each after the one before, the first after every task working the trench's ground, and the layers of any zone over it after the last. Each ends when its cells reach its target. Defaults: ASTM D2321's minimum trench width, 6 in of No. 57 bedding, rigid pipe haunched to its springline and flexible pipe embedded to 12 in over its crown, backfill of the site's soil. A trench 4 ft deep or more is reported as needing a way out within 25 ft of anyone in it (29 CFR 1926.651), one 5 ft deep or more a protective system (1926.652), and one over 20 ft deep a protective system designed by a registered professional engineer. The figures are the United States' rules, and a reminder, not a trench safety plan.
10. **Fill comes from stockpiles, counted.** A fill order names the stockpile to load at and the bank volume to take. A task's `source` list is tried in the order written; a task with no `source` takes from every stockpile, the nearest to its zone first. The runtime keeps each stockpile's count (`available`, less what it ordered out, plus `stockpile` messages). A fill task whose stockpiles hold less than its zone needs waits without replanning, and the status says how much is short.

## dirtlathe Wire: machine messages

dirtlathe Wire is the JSON-over-MQTT layer that carries orders to machines and state back, so any machine with a dirtlathe Wire adapter can join a site. Its shape follows VDA 5050 (orders, state and connection over MQTT), with the node-and-edge route swapped for a work window and a target surface. The JSON Schema is in `schemas/wire/dirtlathe-wire-0.0.1.schema.json`.

| Topic | Direction | Purpose |
| --- | --- | --- |
| `dirtlathe/v0/<site>/<machine>/order` | controller → machine | One pass of work: task, op, window, target, limits, where spoil goes. The target's `surface` is `design`, or `stage` while the work aims under the design (topsoil off, subgrade under stone): grade control then follows the pattern and does not stop at the design. `op place` lays a layer of stone, its deposit naming the `material` and the thickness it stays at |
| `dirtlathe/v0/<site>/<machine>/instantAction` | controller → machine | `stop`, `hold`, `resume`, `slow`, applied immediately, ahead of any order |
| `dirtlathe/v0/<site>/<machine>/state` | machine → controller | Pose, tool pose, progress, `safetyState` (`ok`, `degraded`, `stopped`), errors, at 1 Hz or faster. May carry `stopLatencyS`, the slowest stop so far in seconds, and `lidar`: whether the machine's lidar is declared and works, the nearest thing it sees (metres, and degrees clockwise from ahead) and the speed it has slowed the machine to |
| `dirtlathe/v0/<site>/<machine>/connection` | machine → controller | `online`, `offline`, `connectionBroken`, retained and set as the MQTT last will. `online` is published again after every reconnect |
| `dirtlathe/v0/<site>/terrain` | probe → controller | Measured surface tiles: origin, cell size, shape, σ, encoded heights |
| `dirtlathe/v0/<site>/safety` | controller → all | Site-wide stop or hold, plus a heartbeat at least twice a second |
| `dirtlathe/v0/<site>/estop` | e-stop radio → all | `pressed` true/false, retained so that a machine connecting later still gets it. Machines stop at once without waiting for the controller. Releasing it restarts nothing: machines stay stopped (`estopReset`) until a `resume` (ISO 13850) |
| `dirtlathe/v0/<site>/detection` | site sensors → controller | A person seen at (x, y), per `sensor`. With `radius`, anywhere in that circle: distances are measured from its edge. `kind: "unknown"` means the sensor cannot see its area and counts as a person; `kind: "clear"` ends a sensor's detection. A message that cannot be read, a `radius` below 0 and a missing `sensor` count as a person everywhere; without a `sensor` only a site `resume` ends that. A sensor repeats what it sees at least every 5 s; one silent for 15 s counts as a person everywhere (4 s on a site of real machines, where a sensor therefore repeats every second). Feeds `proximity()` |
| `dirtlathe/v0/<site>/weather` | site sensors → controller | Rain rate (m/s). Feeds `weather(rain)` |
| `dirtlathe/v0/<site>/delay` | supervisor → controller | Work stopped for a `cause` (weather, cave-in, utility, water, equipment, safety, inspection, survey, other; a rock or a material is an `obstacle`, judged) with a `note`; retained. Sent with a site `stop` on the safety topic, which is what stops the machines. A site `resume` ends it |
| `dirtlathe/v0/<site>/obstacle`, `dirtlathe/v0/<site>/<machine>/obstacle` | supervisor, sensors, a machine → controller | Something found in the ground: `kind` (rock, geode, boulder, material, debris, other), `sizeM` (largest dimension), `massKg`, `movable` (false: it was tried and could not be moved), `x`, `y`, `note`. The controller stops the work (a site `stop`, recorded as a stoppage) only if it is the size of a person (1.7 m) or more, beyond what every machine online and working can move (from its `blade_height`, `bucket_width`, `weight` and `lift`, or its declared `max_object` and `max_object_mass`; see `dirtlathe/obstacle.py`), or `movable` is false. Not retained |
| `dirtlathe/v0/<site>/stockpile` | supervisor → controller | Fill or stone tipped at a stockpile: `delivered` more, or all it now `holds`; `measure` is `bank` (m³ in the ground, or placed for stone; default), `loose` (m³ as it lies) or `mass` (kg, as weighed). Not retained: a delivery is an event |
| `dirtlathe/v0/<site>/density` | supervisor → controller | A density test in a `zone`: the `compaction` it read (1.0 = 100 % of the laboratory maximum), `x`, `y` if known, a `note`; `strike: true` takes back the zone's last test, entered by mistake. A test that passes within 3 m of a failed one makes it good. Not retained |
| `dirtlathe/v0/<site>/status` | controller → monitors | Tasks, machines, active rules, replans, what each stockpile holds, fill tasks short of earth, density tests, measured % in tolerance (retained) |

Conventions:

- Positions are in the site CRS and units. Every other quantity is SI: metres, seconds, m/s, m³.
- `pose.heading` is in radians, counter-clockwise from the site +x axis (the VDA 5050 convention). A state may add `pose.z` (site units) and a `gnss` object (`fix`, `sats`, `hdop`, `age`).
- A new `orderId` replaces the machine's current order; a higher `orderUpdateId` amends it. A machine never executes an `orderId` twice, and after losing its link it drops the current order rather than resume it unasked.
- **Targets and spread patterns.** Cut and finish orders carry `target.pattern`: the planned height change per grid cell over the window (metres, negative = cut, `float32-le-base64`, row-major from the window's low corner, `target.shape` = rows, cols). Grade control holds the blade to it and never cuts below design. Deposits carry `deposit.pattern` the same way: the planned loose thickness per cell, with `volume` (m³ in the pattern), `planned` (all loose spoil of a cut, m³; the rest goes to `overflow`) or `bank` (m³ to take from `source`).
- **A pass along a line.** An order for a task that runs `along` a line carries `path`: the line the middle of the tool follows for the working part of the pass, as points in site coordinates, in the order to drive them. It also carries `swath`: the width of ground the pass works, centred on the path, in metres. The `window` is then the block of the grid that bounds the pass, and `target.pattern` is zero in the cells of that block that the pass leaves alone. A machine follows the path as given; a blade is in the ground only within half the swath of it. An order without a path is driven down the middle of its window along its longer side.
- **Order ids are never reused.** Because a machine never executes an `orderId` twice, a controller that is restarted in the middle of a job must not issue the ids of its earlier run again. The reference controller puts its start time into every id (`strip_A-wf2k1z-12`).
- **No single message may matter.** MQTT does not deliver what was published while a client was away, and a broker that restarts forgets its subscribers. So: a machine says `online` again after every reconnect; a sensor sends changes with QoS 1, repeats what it currently sees at least every 5 s (`clear` included; every second on a site of real machines), and after a restart says `clear` for every sensor name it does not currently report; the e-stop and the status are retained.
- **Clocks.** Timestamps are UTC from the sender's clock. A controller on a real site must not send orders to a machine whose state stamps differ from its own clock by more than 2 s, and must ignore a survey stamped more than 2 s in the future.
- **Protective stops.** A machine halted by its own protective device reports `safetyState: stopped` with a warning-level error (`vehicleObstacle`), keeps its order, and carries on when the device releases it.
- **A machine's lean.** An adapter whose vehicle reports its attitude holds the machine once it leans more than its `max_slope`, and when the attitude stops coming. One that has rolled over has its engine cut.
- **Done means done.** A machine reports `progress: 1.0` for an order only once the work has really been done, and stamps that state with the time it finished. The controller matches each survey's timestamp against these, so a survey taken before a pass finished never counts that pass twice.
- Timestamps are ISO 8601 UTC with optional milliseconds (`2026-12-01T07:00:00.250Z`).
- **Fail-safe heartbeat:** a machine that hears no `safety` heartbeat for 2 s stops on its own and reports `safetyState: "stopped"`. A real machine should be standing still by then, so it begins sooner (the reference bridges at 0.8 s, and the reference controller beats five times a second).
- **Only a person restarts a real machine.** After a fault, a lost link, a rule's stop or a restart of its adapter it reports `stopped` with `restartNeeded` (the cause in `text`) until a `resume` without `auto`, stamped at most 3 s ago by its own clock.
- **What cannot be understood is a stop:** an `estop` message that does not say `pressed: false`, and an unknown `safety` command or `instantAction`, stop the machine.
- Every message carries `version`, `headerId` (increasing per sender) and a UTC `timestamp`.

Example order:

```json
{
  "version": "0.0.1", "headerId": 2, "timestamp": "2026-12-01T07:00:00Z",
  "site": "pad_north", "machine": "dz1",
  "orderId": "strip_A-1", "orderUpdateId": 0,
  "task": "strip_A", "op": "cut",
  "window": [[0, 0], [30, 0], [30, 12], [0, 12]],
  "target": {"surface": "design"},
  "limits": {"maxCut": 0.1524, "maxSpeed": 1.341},
  "deposit": {"zone": "C", "lift": 0.2032}
}
```

## Safety model

dirtlathe is a planning and coordination layer. It adds site-level holds on top of a machine's own safety system and can never weaken that system.

| Layer | Owner | Can dirtlathe override it? |
| --- | --- | --- |
| Hardware e-stop, all-stop and remote stop | Machine and site hardware | Never |
| Machine perception and obstacle stop | Autonomy kit or OEM | Never |
| Fail-safe heartbeat (stop after 2 s of silence) | dirtlathe Wire adapter on the machine | Never |
| Built-in runtime holds (stale probe data) | dirtlathe runtime | Never; programs cannot remove them |
| Program `rule` blocks | Site program author | They only add restrictions |

Requirements on a conforming runtime:

1. Rules are evaluated every cycle, before task checks or planning, and on every new machine state or probe message.
2. `stop` sends an `instantAction` to each targeted machine at once. On a simulated site the runtime sends `resume` when the condition clears; with real machines it does not, and a person restarts them. A message sent by a rule carries `auto: true`, and an automatic `resume` ends only that rule's own stop: never an e-stop, nor a stop a person ordered. The runtime never resends a stale order.
3. There is no `do` action that disables a stop, raises a speed limit above a machine's `max_speed`, or enters an `exclusion` zone.
4. Exclusion zones (`role exclusion`, with an optional `buffer`) are never placed inside an order's work window or travel path.
5. Every rule activation, clearance and instant action is logged with its timestamp, for after-incident review.

The target safety standard for machines and systems built on dirtlathe is [ISO 17757:2019](https://www.iso.org/standard/76126.html) (earth-moving and mining, autonomous and semi-autonomous machine system safety). dirtlathe does not certify anything by itself; a site using dirtlathe still needs the risk assessment that standard calls for.

## Worked example

See `examples/pad_north.dirt`: a 160 × 100 ft building pad with two dozers, a roller, a tethered lidar
drone and a stockpile. `examples/study.py` runs it 50 times in each mode, against soil that swells 30 %
and keeps 70 % of its loose thickness when rolled, while the planner starts out assuming 25 % and 80 %.
Figures are means with 95 % bootstrap confidence intervals; full results are in `results/study.md`.

| Pad within ±0.1 ft | Open loop (one survey) | Closed loop (survey every 5 min) |
| --- | --- | --- |
| As the program saw it | 95.5 % [95.4, 95.6] | 97.4 % [97.2, 97.5] |
| True ground | 60.8 % [60.7, 60.9] | 98.5 % [98.4, 98.6] |

The model and its limitations are documented in `docs/SIMULATOR.md`. The numbers describe how the loop
behaves under that model, not field performance.

## Interoperability and roadmap

| Standard | How dirtlathe uses it |
| --- | --- |
| [LandXML](https://highways.dot.gov/federal-lands/pddm/dpg/data-exchange-standards) | Design and existing surfaces (`format landxml`); the reference tool reads TIN surfaces |
| [IFC 4.3](https://www.autodesk.com/blogs/aec/2023/05/12/whats-new-in-openbim-and-infrastructure-ifc-4-3-for-civil-3d/) | Design and existing surfaces (`format ifc`): triangulated face sets and TINs, through IfcOpenShell |
| GeoTIFF | Surfaces (`format geotiff`) and measured ground (an OpenDroneMap DTM, say); `dirtlathe export --to geotiff` |
| DXF | Surfaces as 3D faces or polyface meshes (`format dxf`), boundaries and zones as closed polylines, lines as polylines; `dirtlathe export --to dxf` |
| Survey points | Surfaces from shots (`format points`: PNEZD, ENZ and the like), triangulated |
| ESRI ASCII grid | Surfaces (`format asc`) |
| GeoJSON | Areas (`area file "x.geojson"`), drawn in QGIS; `dirtlathe export --to geojson` |
| [VDA 5050 3.0](https://github.com/VDA5050/VDA5050) | Template for dirtlathe Wire, and `dirtlathe vda5050` drives VDA 5050 robots as dirtlathe machines |
| [MAVLink 2](https://mavlink.io/) | `dirtlathe mavlink` drives ArduPilot Rover and other MAVLink ground vehicles as dirtlathe machines |
| [OPERA](https://github.com/pwri-opera) (ROS 2) | `dirtlathe opera` drives OPERA machines: Nav2 carriers and the ZX200 excavator |
| [ISO/TS 15143-4:2025](https://www.iso.org/standard/74485.html) | Server-to-server design and as-built exchange. It excludes machine-to-server and machine-to-machine traffic; dirtlathe Wire covers that |
| [ISO 23725:2024](https://www.iso.org/standard/76769.html) | Fleet-to-autonomy dispatch for mining haul trucks; a model for dirtlathe's task assignment |
| [ISO 17757:2019](https://www.iso.org/standard/76126.html) | Safety requirements for the autonomous machines dirtlathe directs |

Roadmap:

- [ ] **0.0.2 language:** trench and haul tasks in the simulator, multiple probes fused by accuracy, machine-mounted probes, `deposit` windows
- [x] **0.0.3 tooling:** IFC 4.3 and GeoTIFF surfaces, LAZ point clouds with ground filtering, CRSs, GeoJSON areas
- [x] **Runtime:** a reference MQTT controller that runs a `.dirt` file against dirtlathe Wire machines; MAVLink and VDA 5050 bridges
- [ ] **Tooling:** Assembly port (x86-64 and ARM64), a `dirtlathe fmt` formatter, editor syntax highlighting
- [x] **0.0.4 bridges:** OPERA on ROS 2 (Nav2 carriers, ZX200 excavator), Project Chrono soil physics
- [ ] **Conformance suite:** test programs and message traces any runtime or machine adapter must pass
- [ ] **Governance:** public repository, an RFC process for language changes, versioned spec releases

On patents: the Apache 2.0 license gives every user an explicit patent license from each contributor, and it ends that license for anyone who sues over the code. Publishing this spec with a date also puts its methods on the public record as prior art. Specific implementations can still be patented by others, so have a patent attorney review this before you rely on it.
