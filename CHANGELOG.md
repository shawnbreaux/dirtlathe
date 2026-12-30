# Changelog

All notable changes are recorded here. The project follows [Semantic Versioning](https://semver.org/);
before 1.0 any minor release may change the language.

## [Unreleased]

## [0.0.24] - 2026-12-30

**Faults that could miss a person or a stop, fixed. 0.0.23 and older have them: do not use those on a machine.** Nothing
here has run on a real machine. **Coming from 0.0.23:** put this version on every computer of the site, and run
`dirtlathe check` on every program again: it is stricter. A machine with one lever, pedals or a dozer's controls also needs
`drive_controls.lua` on the autopilot's SD card. The broker's files, the watchdog script and the autopilot's settings for a
machine with two levers are the same.

- **`dirtlathe sicklidar`** reads a SICK TiM571 lidar over Ethernet on the machine's computer and tells an ArduPilot
  machine how far things are, for `lidar_stop`. When in doubt it tells nothing, and the machine stops. `--bench` tests the
  lidar on a table with a cardboard box. **Never run against a real SICK**: tried with a stand-in and ArduPilot's simulator
  ([docs/SICK_LIDAR.md](docs/SICK_LIDAR.md)).

**Faults that could miss a person or a stop.** Found by another AI model, each checked against the code and fixed with a test
that fails on the code before. **All but those of `drive_controls.lua` and `dirtlathe sicklidar`,
which are new in this release, are in 0.0.23 and older: do not use those on a machine.** Table: "Failure by failure" in
[docs/SAFETY.md](docs/SAFETY.md), marked *(fault list, 30 Dec)*. Nothing here has run on a machine.

- **People**: a radius below 0 no longer moves a person away, and a report without its sensor's name is a person everywhere,
  not thrown away. `dirtlathe sicklidar` does not use a scan with more than 3 degrees side by side that could not measure, nor
  one whose view has changed, and connects again when only garbled or repeated scans come.
- **Stops**: `dirtlathe obstacle` says "stops" only when the controller's stop was heard, and a find with text for a place
  stops the work instead of raising an error. A VDA 5050 robot that missed a pause gets it again. An OPERA carrier no longer
  raises its vessel into an e-stop. A request to the page that says it is -1 bytes long is refused.
- **`drive_controls.lua` is version 4: copy it to the SD card again** if you took an earlier copy from GitHub (no
  release had one). In MANUAL the brake comes on when the stick is let go of; it rolled away down a slope in the simulator.
  A dozer begins a turn on the spot only standing.
- **A machine with pedals, or a dozer, is braked when it passes `max_speed`** (since version 3 of the script). Down a 12 % slope in the
  simulator it reached 2.15 m/s for 1.3 asked and stood 2.09 s after its bridge was killed, over the 2 s limit; now 1.59 m/s
  and 1.79 s.
- **Where a machine is**: a VDA 5050 robot on another map has no position here (`vehicleOtherMap`); an OPERA arm needs an angle
  for each of its joints (`noJointAngles`); heights from an NMEA receiver are right on a site in feet; `stoptime` and
  `sicklidar` listen to the autopilot alone; an order stamped more than 5 s ahead is refused.
- **`dirtlathe opera`, found while checking this release**: the excavator's bridge heard no stop and no controller while it
  planned an order, and dropped every order that took over 0.8 s to plan; it now listens all the while. A goal that OPERA's
  controller accepts late, after a stop or a newer one, is cancelled: the machine moved on it while it counted as held. A
  damaged order fails (`cannotPlan`). Tried with OPERA's own ROS 2 packages in simulation; no OPERA machine has been tried.
- **Rare cases, found by two more AI reviews of this release** (rows marked *(release check, 30 Dec)* in docs/SAFETY.md): the
  controller refuses an old resume, as the machines do; an old "person, far away" no longer takes
  the place of a person seen near or everywhere; the `opera` bridge cannot stand still when ROS answers at once; an order
  that makes no sense ends the one before it; a find with an absurd size, or `movable` 0, stops the work; `sicklidar` does not
  use a scan older than the newest; and `drive_controls.lua` keeps the brake on once the machine stands, until it is asked to
  drive, applies it fully when the stick goes the other way in MANUAL, and when an output fails.
- **`dirtlathe check` is stricter**: comparisons that can never hold, negative or impossible machine figures and `slow` speeds,
  and a machine named `all`, `machine`, `person` or `vehicle` are errors. Check your programs again.
- **Smaller**: `dirtlathe blade` over ground partly unmeasured, and the error estimate of the receiver on the blade; the live
  map's last change; `preflight` with a lidar that reports no distance, or without a position; waiting that a clock set back
  could prolong; one damaged phone entry that kept the console from starting, and sessions that never ran out while it ran.
- **`dirtlathe stoptime` and `preflight` connect again** to an autopilot on TCP that has been mute for 6 s, and say so. Seen once
  from the simulator on GitHub; the cause was not found.

**Settings for every kind of drive control, not two levers only.** Tried on ArduPilot's real firmware in its simulator; no
board, actuator or machine has been tried.

- **`dirtlathe controls`** lists how machines of every class are driven, by maker, with the manual and page, what is known of
  their interlocks, and which settings fit. The same, with wiring and limits: [docs/DRIVE_CONTROLS.md](docs/DRIVE_CONTROLS.md).
- **The field kit has settings for four more kinds**: one lever or joystick, a steering wheel with a travel lever, a wheel with
  pedal, selector and brake, and a dozer's joystick with decelerator and brake. Each is loaded after the board's file.
  The two with a wheel drive one way only: dirtlathe plans no room for them to turn, and a person has to turn them round.
- **`drive_controls.lua`**, a second script for the autopilot, works the controls that ArduPilot cannot. A stop puts them in
  neutral with the brake on, and so does the end of the script. It leaves the engine's kill to the watchdog.
- **`dirtlathe preflight --controls KIND`** checks the outputs against the machine in front of you. Without it,
  outputs set up for another kind than two levers are left to a person to confirm; until now they failed.

**Documentation**
- `docs/FIELD_SETUP.md` says which autopilot, receiver, base station and key switch are planned, why, what was not taken,
  and what changes for other machines. Prices and stock of 29 December 2026; nothing has been bought or tried.
- The key switch's wiring (`docs/FIELD.md`): the key comes out in both positions, the actuators get their power through a
  relay of their own, and which contacts it needs depends on how the engine stops. A switch stuck in MANUAL is in
  `docs/SAFETY.md` and is looked for in part B of the checklist.

## [0.0.23] - 2026-12-29

**A stop for steep ground, a lidar on the machine, and compaction that can fail a test.** From a review of the whole
project, by an AI, as a construction job and as software. Nothing here has run on a machine. **Coming from 0.0.22:** put
this version on every computer of the site, give each machine its `max_slope`, and set the broker up again
(`dirtlathe broker`) if density tests are to be reported. The watchdog script and the autopilot's settings are the same.
Programs that passed the check before may not now: see "Stricter checks".

**Safety**
- **A machine that leans too far is stopped.** `max_slope 15 %` in the machine's block (25 % if it does not say, a
  cautious figure and no machine's rating). `dirtlathe mavlink` holds a machine that leans more for 0.3 s, and one that
  no longer says how it leans; past 45 degrees it cuts the engine. `preflight` shows the lean, to compare with a level.
- **A machine can declare a lidar** (`lidar_stop`, `lidar_slow`): `dirtlathe mavlink` stops it for what is near and when
  the lidar fails, and slows it on the way there. Tried in the simulator only. `dirtlathe preflight` checks the lidar, and
  the machine's state message reports it (`lidar`).
- The controller orders passes beside something a machine's lidar has just seen at 1 mph.
- **`proximity(machine, machine)` measures between machines.** It measured to people whatever it was given, so a rule
  that should keep machines apart did not. A real site with several machines and no such rule is told so.
- A VDA 5050 robot or an OPERA machine that fell silent counted as heard from if the computer's clock was set back.

**Earthwork**
- **`dirtlathe density`** reports a density test. While a failed one stands, `compaction(Z)` stays under the zone's target;
  a passing retest within 3 m makes it good. `density_tests 4` in a zone asks for four that pass.
- **`dirtlathe takeoff`** gives the quantities before the job: cut, fill, import or export with swell and shrink, stone by
  weight, pipe trenches, truck loads, and the ground too steep for the machines.
- **Compaction targets other than 95 % work.** A zone at 98 % could never finish, and one at 90 % was done with half its
  fill still loose.
- Trenches are flagged from 4 ft deep for a way out and over 20 ft for an engineer's design, besides the trench box at
  5 ft (29 CFR 1926, Subpart P). A trench narrower than a grid cell is dug; it could be left out.

**Stricter checks.** `dirtlathe check` now refuses: probe rates, compactions, slopes, volumes and depths no site has; areas
that enclose nothing or cross themselves; a zone wholly outside the boundary; more in a stockpile than its capacity; a
`proximity` of things without a position; a wind compared with a rain rate; and an `until compaction(Z)` above what Z
asks for, which could never hold.

**Smaller**
- `dirtlathe fieldlog` kept one of two files with the same name; it keeps both. It wrote the autopilot's settings with six
  digits, so a sensor's number loaded back from the file was another sensor's; it writes them in full.
- A command whose output is cut short (`| head`) ends quietly.
- SPEC.md gave results of an older study, and two times that the code does not use.

## [0.0.22] - 2026-12-26

**A stop timer that does not read short.** Nothing here has run on a machine. The controller, the bridges, the guard,
the people sensor, the broker's access rules, the autopilot's watchdog script and its settings are those of 0.0.21: a
site set up with 0.0.21 keeps its broker and its autopilot's settings. Put this version on every computer of the site.

**`dirtlathe stoptime` could give a stop's time too short, by up to 0.2 s.** It went by the autopilot's position alone,
which runs ahead of the machine, so it was at the end while the machine still rolled. In ArduPilot's simulator about one
time in five was over 0.1 s short. It now takes the later of that and the receiver's own reports: 30 stops on the real
firmware came out 0.02 to 0.22 s long, none short. Add 0.2 s to times taken with 0.0.21 or older. The times in SAFETY.md
are the simulator's own and stand. Without the receiver's own positions it now gives no time ("by hand"), and it watches
the machine stand for 2 s instead of 1 before it says so. `stops.jsonl` has the same fields as before.

**`dirtlathe conform` could leave the e-stop untested.** After its heartbeat check it sent the resume just before its own
heartbeat was back. A machine that took the resume in first rightly stayed stopped, so the e-stop check ended as "not
tested: the machine did not start the pass" and the command exited with status 1. It now lets the heartbeat be heard for
a second before it resumes the machine. Nothing on the machine's side has changed.

## [0.0.21] - 2026-12-25

**Records to learn from, longer stop distances to plan around, and a new look.** Nothing here has run on a machine.
The controller, the bridges, the guard, the broker's access rules and the autopilot's watchdog script are those of
0.0.20: a site set up with 0.0.20 keeps its broker. Put this version on every computer of the site, and load the
autopilot's settings again for its log (below).

**A warmer look for the pages.** Brown on cream with friendlier headings, on the console, the live map, the operator's
guide, the pairing pages and the home-screen icon. What a button does, what an alarm says, and the colours for cut,
fill, warning, stop and people are as they were. The heading font (Fraunces, SIL Open Font License) is written into
the pages, which still ask the network for nothing.

**A new logo.** A dozer blade pushes a heap of soil and leaves flat ground behind it. It replaces the logo whose t ended
in a blade, in docs/logo, the README and the home-screen icon. There is a one-colour version for any page that shows a
run or an alarm, because the soil's mustard is close to the warning colour.

**SAFETY.md gave stops that were too short.** Its table was one simulator run. It now also has the longest of that run
and 56 later ones: after a people sensor freezes, 5.13 s and 5.93 m at 3 mph (it said 4.7 s and 5.4 m), and more on a
slow link. No code changed: the controller counts 4 s from the sensor's last report, so the time from the freeze depends
on when in its rhythm the sensor froze.

**Every session leaves something to learn from.** None of it has been tried on a machine.
- **Every command keeps a record of itself**: what it was asked, the version and the program, what it printed and
  when, and how it ended (an error, a crash with its trace, a kill). One small file for each in
  `~/.dirtlathe/sessions`, for the user alone; `DIRTLATHE_SESSIONS` names another folder, or `off`. Nothing is sent
  anywhere. A thread of its own writes it: a full, slow or hung disk costs the record lines, never the program time,
  and the end of a command 1 s at most. The newest 500 MB are kept.
- **`dirtlathe learn DIR [files]`** gathers a run into one dated folder and reports what to look at: stops that were
  too slow or not measured, crashes, errors, silences, lost RTK fixes, and why machines stopped, each with its file and
  line and whether earlier runs had it. `share/` is a copy for an AI or another person, with coordinates, home folders
  and passwords taken out as far as they can be recognised: look through it first. It changes no program, no setting
  and no limit.
- **The field kit's settings switch the autopilot's log on from power-up** (`LOG_DISARMED` 1). By default it ended 15 s
  after a stop had disarmed the autopilot. Load the settings again, or set it by hand.

## [0.0.20] - 2026-12-24

**The version for the first field test.** Nothing here has run on a machine. Set the broker up again with this
version (`dirtlathe broker`), and put it on every computer of the site.

From the last review before the release: Antigravity tried to show that it was not ready, fault by fault and line by
line of the field documents, and Claude ran the field day's commands against a secured broker and a stand-in
autopilot.
- **A machine that turns on the spot after a stop is found out.** With one lever stuck, a machine on tracks turns
  about the track that stands. An antenna over that track hardly moves, so by its position the machine stood, for
  ever, with the engine running. The guard now looks at the heading too: still turning 5 degrees a second or more
  1.5 s after the stop, and over the 1.2 s after that, is a machine that has not stopped, and gets the e-stop
  (about 3 s after the stop, simulated). One last seen turning does not count as standing.
- **Without its watchdog the engine does not run.** The script on the autopilot silent for 3 s held the machine and
  left the engine running, with nothing to cut it had the bridge crashed next. It is now an e-stop.
- **The hardest stop ends the wait for a vehicle that does not answer.** Given while an order was being sent, its
  relay-off was not sent again for up to 10 s if the first was lost.
- **The e-stop radio's name (`sensors`) may hear the e-stop it sends**, so that its own press is not called
  undelivered.
- **The field documents, walked line by line.** Every command's `--broker` and which name it logs in under; the
  paths of the certificate and the passwords; what the bridge prints when it starts (`stopped (startup)` is never
  printed); that an e-stop, a killed bridge and a stopped broker end the order, so a new `dirtlathe drive` is
  needed; that the **main** antenna is the one to unplug; the heading check before the bridge is started; no
  supervisor's password on the machine's computer; where the simulator tests can be run; and that a machine set
  up from the kit is not tuned.
- **A key switch, MANUAL and AUTO, in the engine kill's wiring** (`docs/FIELD.md`). As the kill was described, the
  engine ran only while the bridge held the relay, and the bridge cut it when the machine moved unasked: nobody
  could drive the machine off a trailer. MANUAL takes the autopilot's relay out of the kill circuit and the power
  off the actuators; the stop button and the RC kill work in both positions. The checklist's row that had a
  person drive toward the fence is now an order to a point outside it, which the bridge refuses.

From a review for the first field test (read by Antigravity, each point then tried by Claude). **None of it has run
on a machine.**
- **An e-stop the secured broker drops is no longer said to be given.** Under a machine's own name, the only
  password the machine's computer has, `dirtlathe estop` printed `pressed` and ended with 0 while nobody was sent
  it: Mosquitto confirms what its access rules then drop. `estop`, `delay` and `resume` now wait to hear their own
  message come back, and end with `WAS NOT DELIVERED` when it does not.
- **After an e-stop the bridge's heartbeat ends**, where there is an engine relay. With every relay-off command
  lost or refused the heartbeat kept the autopilot's watchdog waiting, and the relay on.
- **`dirtlathe stoptime` asks for MAVLink 2 itself.** Started by itself it spoke MAVLink 1: no relay time, and a
  port set to MAVLink 2 not heard.
- **`preflight` holds the clocks to 1 s**, as the checklist does; it passed 2 s.
- **`loader_pixhawk6c.param`**, in the field kit: the loader's settings for a Holybro Pixhawk 6C with a UM982. Matek
  says its H743 boards were discontinued in June 2026 and that nearly all sold new since are counterfeit. Read from
  ArduPilot's and Holybro's pages; not tried on a board.
- The checklist and the setup guide: what the bridge prints at its start (it never printed `restartNeeded`), a line
  that checks the heading against a staked line, what to do after the RC kill before the engine is started again,
  which name may send an e-stop, the broker on a Mac, the port's speed for `stoptime`, and the install from PyPI.

- **`dirtlathe run --expect-sensor NAME` warns at startup when the program has no rule about people.** Without a
  rule calling `proximity(...)`, `--expect-sensor` did nothing and printed no warning, so it could look as if people
  were being watched for. Startup now logs a clear warning naming the sensor(s) and explaining why they will not stop
  anything. When machines stop, hold, or resume has not changed.

## [0.0.19] - 2026-12-24

**For a first field test.** Nothing here has run on a machine. Every computer of a site needs this version: a machine
does not go by a controller of another.

What sets a machine going, and what cuts its engine. **A real machine refuses more than it did: see each line.**
- **A resume counts for 3 s, and has to say when it was given.** It was 10 s; one that said no time, and one the
  broker had kept from earlier, set the machine going. All three are refused on a real machine, with the reason
  printed. The clocks of the two computers have to agree to a second.
- **An order that says no time is refused**, and a real machine's bridge does not take one the broker had kept.
- **A second bridge for one machine does not start**, and does not touch the vehicle. Two each sent the autopilot the
  heartbeat its watchdog waits for: one that crashed left the engine running on the other's. For this a machine may
  now hear its own state on the secured broker: **run `dirtlathe broker` again** to write the new access rules.
- **The engine's relay has to come up off.** The bridge reads `RELAYn_DEFAULT` and `RELAYn_INVERTED` itself and does
  not start otherwise; only `preflight` looked.
- **Told to stop, not seen to stand, and no position for 2 s: the engine is cut.** Such a machine was held with its
  engine running for as long as the position stayed away. A receiver that dies while the machine drives now cuts the
  engine too; one that stood keeps it.
- **The bridge falls silent as it lets the relay go.** On its way out it went on sending its heartbeat while it
  waited for the relay's answer, so with the command lost the watchdog had nothing to act on for up to 2 s.
- **No open broker across a network.** `dirtlathe mavlink` does not start on a broker on another computer that is
  not the secured one, unless `--allow-open-broker` is given.
- **A controller of another version, or with another copy of the program, does not count.** The heartbeat's sender
  names both; a real machine says once whose it does not go by.

What the first day needs.
- **`dirtlathe fieldkit DIR`** writes `first_drive.dirt`, `loader.param`, the new `loader_um982.param` (a receiver
  with two antennas; its antenna offsets are placeholders, and it has not been tried on a receiver) and this
  version's `kill_watchdog.lua`. Installed with pip, a person had none of them.
- **`pip install dirtlathe[mavlink]` brings pyserial.** Without it the first command on a serial port ended in
  "No module named 'serial'"; a missing one is now said in a line.
- **`dirtlathe --version`.**
- **The bridge and `drive` print the time of day before every line.**
- **`dirtlathe record FILE -o wire.jsonl`** writes every message of the site as it arrives. `monitor --record`
  needs ground surfaces, and a first drive's program has none.
- **`dirtlathe fieldlog DIR files... --vehicle PORT`** gathers the day into one dated folder, with the versions and
  every setting of the autopilot as it stood.
- The checklist and the setup guide say what the above changes, and correct five rows: which transmitter is switched
  off, what "driven by hand" means, that "corrections switched off" is as slow as the receiver's own timeout, that
  the MANUAL row needs a receiver on the autopilot, and clocks within 1 s.

- **A comparison and its mirror always agree.** With two numbers exactly one rounding allowance apart, `a <= b` could be
  false and `b >= a` true (found by the random tests, once in many runs). All six comparisons are now asked of the one
  difference.

- **The real-firmware tests time a stop by the simulator's clock.** They took the moment each message was read, so on a
  busy runner a rover that stood after 1.7 s was written down at 2.0 s, and about one run in twenty failed the 2 s
  limit by a few hundredths. A message read late now gets the time the simulator sent it. The limits are as they
  were. In 18 runs before this, a bridge killed took 1.45 to 1.89 s to bring the rover to rest from 3 mph: 0.6 to 0.9 s
  until the autopilot holds, then about 0.9 s of braking.

Where SPEC.md and the code said different things. **Some programs plan differently now: see each line.**
- **An alert may name a target, and `slow` takes its speed before the target or after.** SPEC.md gives every action a
  target and writes `slow <speed>`; `do alert "x" all` and `do slow 2 mph all` were errors.
- **A stockpile starts with what is `available`, and nothing if it states none.** One that stated only a `capacity`
  began full of it. **Its `capacity` is kept to:** what a cut cannot tip there goes to the next place the task names, or
  stays on the cut, and the run says once that the pile is full. No example states a capacity.
- **Rigid pipe takes the embedment height it is given.** `embedment "No. 57" 12 in` on concrete pipe was read and the
  pipe stayed at its springline.
- **A machine is as wide as its `bucket_width`** when it states no blade or drum. It was taken to be 8 ft wide.
- **`priority`, `depth` and `speed` on a task are warned of:** read, checked, and acted on by nothing.
- `docs/SIMULATOR.md` says what a rule's target does in the planner: a `stop`, `hold` or `slow` acts on the whole
  site there, whatever the target.

Where the check let through what SPEC.md says it refuses. **Programs with these now fail the check, or are warned.**
- **A bare number in a sum is an error.** `residual(A).high + 0.1 < 0.15 ft` passed, and the 0.1 was taken as 0.1 of
  the SI unit, metres, whatever the site's. Every quantity carries its unit.
- **Soil a task brings under a structure from a stockpile is looked at.** A structural zone's own soil was; fat clay
  or elastic silt from a stockpile the fill task names went in without a word. An error.
- **A `place` task cannot be written by hand.** The tasks that place a zone's layers are added by the site, with their
  material and thickness; one written out passed the check and ended the run with a KeyError.
- **A class that cannot do the task is warned of**, as a machine named outright already was: `by class roller` on a
  cut passed in silence. A warning and not an error, because the planner gives the task to any machine of the class;
  SPEC.md's sentence on what a checked program is sure of says so now. The README's ditch is cut by a dozer.

Programs that passed the check and then failed in the run, and pages that said what the code does not. From a
review of the documents against the code. **None of it has run on a machine.**
- **`in_tolerance` of a stockpile no longer ends the run.** The conditions take a stockpile where they take a zone;
  this one passed the check and then ended the simulator with a KeyError. A stockpile gets the 0.1 ft of a zone that
  states no tolerance.
- **`area where` compares with `==` and `!=`**, which passed the check and ended the run; and **a function in
  `area where` is an error in the check**, where it was one in the run: the condition is worked out for each cell
  from `residual`, `design` and `actual` alone.
- **`op haul` and `op load` are warned of.** The planner makes no passes for them, and a run waited on such a task
  without a word. The check warns, and the run says so once at the start.
- **A load of fill is half a foot deep on every site.** It was half a unit: on a site in metres, 3.28 times as much.
  Sites in feet plan as before (in US survey feet a load is two parts in a million smaller).
- `docs/MATERIALS.md` gave four riprap classes a thinnest layer the check refuses (VDOT Class AI 16 in for 16.2, VDOT
  Type I, ALDOT Class 4 and 5): rounded up. `docs/MACHINES.md` says which class to declare, and that a mini skid
  steer is a `ctl`, not a `loader`. `docs/SIMULATOR.md` no longer says the model is never changed: the tasks a site
  adds when it is set up are added to it, once.

What a run of days must not let grow, from a review of the code for it (read by Antigravity and by Claude, the first
two measured). **None of it has run on a machine.**
- **People sensors are kept track of by name only up to 1,024.** Something was kept for every name a detection gave,
  for good: 20,000 names, 4.8 MB. A name past the limit is not kept, and counts as a sensor that cannot tell (a
  person everywhere), so the site stops until a person's resume. A sensor the program was told to expect
  (`--expect-sensor`) is never one too many.
- **The live map draws only the program's machines**, and at most 1,024 people sensors. It kept a place, a trail and an
  order for any machine name it heard: 20,000 names, 13 MB, sent to every browser.
- **A machine keeps rule stops by name only up to 64 that are not the program's own**; one more still stops it. A rule's resume drops what was kept
  to hear its stop again.
- **Replans are counted**, and only the times of the latest 2,000 kept. This was the one list that grew in an
  ordinary run: one entry for each replan.
- **The console plans one schedule at a time.** Each press started a process and a thread, and the one before ran on
  unseen. Smaller: what was kept about a paired device goes with the device; the simulated world keeps a place only
  for the program's machines; the grade box remembers 8 senders at most; an MCAP log has 500 channels at most, and
  one for all the rest.

- **A simulated machine stays on its path.** When a leg was as long as the last one, the machine drove on past that
  leg's end. The haul to a stockpile and the way back are such a pair, so it overran the stockpile on every haul and
  ended the pass in the wrong place. Real machines do not use this code.
- **The field guide and checklist, tried line by line against the code.** `dirtlathe delay` was written without its
  program, the checklist's `dz1` and `site.dirt` were not said to be `loader` and `first_drive.dirt`, `sim` cannot run
  on `first_drive.dirt`, and the standing-still line asked for less than `stoptime --standing` does.
  `examples/field/loader.param` now says that it sets no heading source, with the two lines for a receiver with two
  antennas (commented out, untried).
- **The engine kill's description follows 0.0.18.** After an e-stop it has to be released before the bridge is started
  again; the relay also drops when the watchdog script fails and when the autopilot is not heard for 3 s while the
  machine drives; the bridge refuses any other version of the script, not only an older one; `RELAYn_INVERTED` 0 is
  named. The README no longer says a lost link "heals by itself": a real machine waits for a person.

From a review of the stop paths against ArduPilot Rover 4.7.3's source. **None of it has run on a machine.**
- **The bridge takes away a range of ground stations.** ArduPilot 4.7 takes every system id from `MAV_GCS_SYSID` to
  `MAV_GCS_SYSID_HI` for its ground station. With the second at 255 an operator's laptop counted beside the bridge
  (254), and its heartbeat would have kept the failsafe from holding and the watchdog script from cutting the engine
  after the bridge had crashed. The bridge now sets it to 0 and says so, and with `--no-vehicle-setup` and a kill
  relay it will not start. Firmware from before 4.7 has no such parameter and is not asked.
- **`dirtlathe preflight` no longer takes one setting's word for the heading.** `EK3_SRC1_YAW` 2 or 3 passed as "from a
  receiver with two antennas" whatever receiver was set up. It now reads the receiver's type (two antennas: ok; the
  one-antenna Unicore, `GPS1_TYPE` 24: `NOT OK`; another: look), and a new line, "receiver's heading", says whether a
  heading is in the receiver's reports.

For long runs: what could build up or fail after hours, from a memory check on December 23. **None of it has run on a
machine**, and no real-time run of a day or more has been made.
- **A full disk no longer keeps a stop from being sent.** The controller wrote each order and each rule's stop to its
  `--record` file before sending it, and a write that failed ended the controller with the stop unsent: the machines
  then stopped only when its heartbeat ran out. It now sends first. A record that cannot be written is closed and said
  so once; nothing reads that file back, so nothing is forgotten by it. A log line that cannot be printed (output sent
  to a file on a full disk) and schedule files that cannot be written no longer end the controller either.
- **The schedule files are saved by a thread of their own**, not between two heartbeats. Of the saves that wait only
  the newest is made, and never an older one after a newer one.
- **A frozen program's inbox no longer grows without limit.** Heartbeats were exempt from the limit with everything
  else on the safety topic. Past the limit a plain heartbeat is now dropped, and nothing else there: every stop, hold,
  resume, e-stop, instant action and unreadable message is kept, in order.
- **The live map and the console take 64 connections at a time each** and answer 503 past that, and a connection
  that sends no request or takes nothing of what is written to it is dropped (after 30 s on the map, 60 s on the
  console). Each used to hold a thread for as long as it stayed. `dirtlathe monitor --record` that cannot be written
  ends the recording and not the map.

## [0.0.18] - 2026-12-22

For the first field test. **None of it has run on a machine.**
- **`docs/FIELD_SETUP.md`: from parts to the first bench run**, with `examples/field/loader.param` (the autopilot's
  settings for a two-lever machine on a Matek H743) and `examples/field/first_drive.dirt` (a 60 ft square, 1 mph). In
  ArduPilot Rover's simulator the settings file is loaded, checked, driven and stopped, with no radio receiver on the
  autopilot, as on the loader. It names a gap in the parts: neither that board nor a one-antenna receiver gives a
  heading, and `preflight` looks for one.
- **`dirtlathe drive`**: one machine, one straight line, nothing dug, for the first movement and for trying the stops.
  It waits for a person's resume, and goes on sending the heartbeat after a stop so that it can be seen that the
  machine stays where it is.
- **`dirtlathe preflight`** reads, before the bridge is started, what the bridge does not look at: the kill relay's
  settings, which outputs move the levers, the arming checks, the firmware's version, the fix and how much a standing
  machine's position wanders, whether the machine is on the site at all, a known mark (good only when two readings ten
  minutes apart are within 5 cm), and the broker, the site e-stop and the clocks. It changes nothing.
- **`dirtlathe stoptime`** times a stop and measures how far the machine goes, from the autopilot's own reports on a
  telemetry port of its own: when it went to HOLD, disarmed, dropped the kill relay and stood still, and whether it
  then stayed. The stop is a command (`--do`) or given by hand. `--standing` measures how much a standing machine's
  position wanders, by the rule the bridge cuts the engine by. `--record` keeps the results and `--show` prints them as
  the checklist's table. It only listens: no heartbeat, no mode, no parameter. Against ArduPilot Rover's simulator it
  is compared with the simulator's own position.

The engine's cutoff script
- **The bridge knows which copy of `kill_watchdog.lua` the autopilot runs, and whether it still runs.** The script says so
  twice a second, with its version and the relay it watches. The bridge will not start with another copy or another
  relay, and holds the machine when it has not heard it for 3 s (`killWatchdogLost`). It was looked for once, at the
  start, and any copy was accepted. **Copy the script to the autopilot again: the bridge refuses the old one.**
  It has to say so twice, half a second apart, before the bridge starts; what it said some time ago does not count, nor
  what another component or vehicle says; and the engine's relay stays off until it is heard.
- **An error in `kill_watchdog.lua` cannot end it**, not even when the message about the error fails too, and it looks again
  after 0.1 s and not after 1 s.

Findings of an outside audit (22 December), each with a test that fails on the code as it was. None has run on a machine:
- **A machine that drives off by itself is judged also when the autopilot is disarmed and the engine may be running, and
  when its fix is below RTK.** Neither was looked at: a jammed lever drove it as far as it liked. Stop the bridge before
  the machine is pushed or towed.
- **Only the autopilot is listened to**, not a gimbal or second computer with the same system id: their heartbeats ended
  an e-stop's repeated disarm and hid an autopilot that had fallen silent.
- **An e-stop or stop that is no JSON object is a stop**, as the documents said. It was dropped.
- **After an e-stop the machine says so (`vehicleEmergencyStopped`) until its bridge is started again.** Released and
  resumed, it said `ok`, and its blade was free to move.
- **The engine is no longer cut for one position 0.6 m off, nor for a machine that is at rest 1.2 to 1.5 s after the
  stop.** One that never stops is found out as soon as before.
- An OPERA carrier stopped while it dumps no longer drives on; a VDA 5050 robot is paused before it is given an order,
  not after; an order taken before the first state message starts from where the machine is; a late heartbeat about the
  last order no longer stops the next; `--blade-zero` wants the fix that `--min-fix` asks for (6, RTK fixed).

Findings of an outside review of the rest of the program (22 December), each with a test that fails on the code as it was:
- **A job with an exclusion inside a zone to be worked now ends.** A strip that any exclusion touched was not used at all.
  Beside a 4 ft well the whole width of the fill was never rolled, and a cut kept a rim, so the job ran until its time was
  up. A strip is now fitted in beside the exclusion, wherever there is room for the tool; a gap narrower than the tool
  stays as it is. **A condition on a zone (`residual`, `compaction`, `volume_remaining`) leaves out the cells of an
  exclusion and its buffer**, as `dirtlathe target` did: nothing may work them.
- **A "person" from a people sensor counts also when the message's time cannot be read**: a person everywhere, as with any
  other message that cannot be read. It was dropped, and the sensor's last "nobody" was still believed.
- **A comparison with an infinity (a reading divided by zero) is right**: `inf > 50` was false and `inf <= 50` true.
  Two conditions compared with `==` no longer end the controller when one of them cannot be told.
- A hole in a survey no longer makes the learned swell or compaction, and every plan after it, not-a-number.
- A controller that cannot start closes its broker connection and its record file.
- **Ground beside an exclusion that the tool has no room for is left to a person, and said.** Fill was placed in a gap
  between two exclusions where the roller does not fit: it stayed loose and the job never ended. No machine works there
  now and no condition counts it. The run names each such patch at its start (`BY HAND: ...`), and `by_hand` in the
  report and the status message lists them: **cut, fill and compact them by hand.** Tasks that run `along` a line are not
  looked at.
- A true/false condition in a sum or a product (`(0 / 0 > 1) + 1`) is refused by `dirtlathe check`; it passed, and could
  end the run.
- A people report that cannot be read means "near" also before any machine has said where it is.

Findings of a last review before the first field test (22 December), each with a test that fails on the code as it was:
- **A machine counts as standing only by positions reported after the stop.** With a jammed lever and a vehicle that fell
  silent just as it was told to stop, the last position was looked at again and again, passed for a machine that stood,
  and the engine was left running.
- **A runaway is found out at any speed, and with few position reports.** One much faster than the program's `max_speed`
  went farther between two reports than the program allows. Each report was taken for a leap of the position, which is
  not held against the machine. One that goes on the same way with every report is now a machine that drives.
- **A vehicle that reports its position less than three times a second is held** (`vehiclePositionSeldom`).
- **A real machine goes by one controller.** Heartbeats now name the program that sends them (`sender` in the `safety`
  message). A second one beside the first stops the machine (`twoControllers`) until only one is left and a person
  resumes; it used to keep the machine driving after the first had died. `dirtlathe run --real-time` does not start
  while another controller is on the broker. **Use the same version on every computer.**
- **A creeping machine is found out also when its RTK fix flickers.** Each drop to float forgot where it had stood.
- **A machine that moves is not said to stand.** Told to stop, one that reversed at once on a lever thrown the other
  way passed through "no distance covered in half a second" and counted as standing while it drove (for 1.0 to 2.6 s in
  the cases tried); one that had stood and set off by itself counted as standing until it had gone half a metre (1.1 s
  at 1 mph, 2.5 s at 0.2 m/s). A vehicle not heard from any more in that time kept its engine. Now a machine with an
  RTK fix does not stand while its last two positions lie more than 15 cm from where it was within 1.2 s
  (`guard._stirs`): never in those reversals (0.6 s at worst in 57 random ones with noise and lost reports), and 0.5 s
  (1 mph) to 0.9 s (0.2 m/s) after it sets off at ten reports a second, 0.6 to 1.1 s at five. When the engine is cut for moving has not changed. Not better than before: a set-off
  slower than about 0.15 m/s, and any on a fix that is not RTK fixed. See "Still open" in `docs/SAFETY.md`.

Simulator
- **A second site built from the same loaded program runs.** `Sim(model)` adds tasks to the model (strips, a
  pipe's steps, layers, the fill left out); a second `Sim` or controller built from that model added a second set
  beside them, and a site with topsoil, layers or a pipe ended in `KeyError: 'strip_pad'` at its first cycle.
  The second site now replaces the first one's strip, pipe and layer tasks (`stages.imply`, tasks marked
  `staged`). The command line was not affected: it loads the program anew for every run.

Findings of an audit of the runtime's safety rules (21 December), each with a test that fails on the code as it was:
- **A position that drops out no longer gives a moving machine its time again.** Told to stop and still moving, a
  machine whose position stopped being a measurement for a moment had its 1.5 s started anew each time
  (`runtime/guard.py`), so with a position that flickered every second it was never `vehicleNotStopping` and the
  engine's relay never dropped. Now only the time without a position is left out.
- **A person's resume does not lift a rule's stop that still holds** (real machines). It did, and the machine was
  free to drive toward the person the rule had seen until the controller sent the stop again, up to a second later.
  A rule's stop now stays while the controller repeats it and is forgotten 3 s after the last repeat
  (`machine.RULE_STOP_FRESH_S`); the machine then still needs a person's resume, as before.
- **A vehicle not heard from while it drives has its engine cut**, 3 s after its last heartbeat (e-stop and relay
  off, which it may still hear). The bridge's own heartbeat kept the relay on for as long as it ran. One that was
  standing keeps its engine. The engine and the bridge are started again afterwards.
- A vehicle disarmed by somebody after the bridge armed it, and before it was seen in AUTO, is not armed again (it
  was, a second later); an autopilot that refuses to arm is asked once a second, not every cycle.
- `dirtlathe mavlink --no-vehicle-setup --kill-relay` will not start unless `MAV_GCS_SYSID` is 254: otherwise the
  engine kill watchdog watches another ground station. **A vehicle never set up by dirtlathe must have it set.**
- A site e-stop that is pressed when the bridge starts is in force before the engine's relay is touched.
- People sensors: a detection held up on the way (over 1 s later than the quickest) does not count as hearing from
  the sensor, and its "nobody" is not believed; a message that cannot be read is "cannot tell", a person everywhere;
  and `dirtlathe run --expect-sensor NAME` makes a sensor that never starts stop the site.
- `test_mavlink_setup_makes_the_vehicle_protect_itself` is skipped without pymavlink, like the other MAVLink tests;
  it failed with `ModuleNotFoundError` there.

What was left of the second review's last look (17 December), each with a test that fails on the code as it was:
- **A heartbeat landing while the engine kill watchdog looks no longer cuts the engine.** `kill_watchdog.lua` read the
  time and then when the bridge was last heard; a heartbeat between the two made the silence 49.7 days. It reads them
  the other way round now. **Copy the script to the autopilot again.**
- **A program starts only once the broker has confirmed every subscription** (`Bus.start`), and a machine is announced
  online only then. A slow broker could hand over a pressed e-stop after the bridge had switched the engine's relay
  on. **A refused subscription, or one not confirmed within 10 s, is an error and the program exits**; it ran on,
  deaf to that topic. Refused after a reconnect, the program leaves the broker and says why, so a machine stops.
- The bridge listens for the whole 0.3 s to what the broker has kept before it touches the vehicle, not only until the
  first message, and looks for an e-stop before each relay-on command it sends, not after it.
- A phone, tracker or scanner whose time stamp is not a number, infinite or `true` is refused and its last good fix
  goes on growing old. Infinity counted as this very moment.

Property tests (Hypothesis) for the lexer, parser, units and evaluator (`tests/test_language.py`), and what they
found:
- **A division by zero in a condition no longer ends the controller.** `x / elapsed()` at the start of a job raised
  ZeroDivisionError. It is an infinity now (not-a-number for 0 / 0), `evaluate.divide`.
- **A rule that cannot be worked out holds.** A comparison with not-a-number (0 / 0, a reading that is not a number)
  cannot be told true or false, and neither can `not` of it; `and false` and `or true` still settle it. A rule that
  stops, holds, pauses, slows or alerts then counts as active; a `resume` rule, a `replan` and a task's `until` as
  not met (`evaluate(..., unknown=)`). It was simply false before, so a stop rule kept quiet, and true under `not`.
- **Deep nesting and very long expressions are syntax errors**, with a place: more than 50 levels of brackets, `not`,
  minus or `->`, or more than 200 operators in one statement. They ran the parser or the checker out of stack
  (RecursionError).
- A backslash at the end of a line inside a string is an unterminated string. It carried the string over the line
  end without counting the line, so every later error pointed a line too high.
- The line end after a comment carries its own column, not the column where the comment began.

Safety findings of a second review (Gemini), each checked against the code and fixed; docs/SAFETY.md has them marked
*(second review)*. **Copy `kill_watchdog.lua` to the autopilot again.**
- **A machine creeping after a stop is stopped the hard way.** Told to stop, a machine moving at 0.10 to 0.15 m/s was
  neither "standing" nor "moving" to the bridge's guard: its 1.5 s ran out unnoticed, its resting place was never
  taken, and the engine's relay never dropped. There is one threshold now: 1.5 s after a stop, 0.10 m/s or more is
  `vehicleNotStopping` (`runtime/guard.py`; `MOVING_M_S` is gone). Slower creep is caught after 0.5 m, as before.
- **A frozen Frigate is noticed in 2.5 s, not 6** (`sensors.SILENT_S`), and is asked every 0.5 s (was 1.5). While
  Frigate was frozen `dirtlathe sense` went on repeating its last picture every second, so the controller's own 4 s
  limit for a silent sensor never ran and "nobody here" stood for 6 s.
- **A camera with no reported picture rate is "unknown"**, not live (`sensors.People`). **After `dirtlathe sense`
  starts, every camera is unknown until Frigate's first statistics message**: up to a minute, or 15 s with
  `mqtt: stats_interval: 15`. A rule about people holds the machines until then.
- `dirtlathe sense` measures every interval on the monotonic clock; the time of day only stamps its messages. A clock
  set back an hour while Frigate was frozen made its last picture stand for an hour. `Tags.feed` takes the time of
  day separately (`wall=`), so the ages of phone and scanner fixes are kept on the same steady clock.
- The bridge keeps at most 1,000 messages for later while it hands its vehicle an order (it kept every one), and
  says how many it dropped. Stops were and are acted on at once.
- The controller kills its schedule child process if it has not ended 5 s after being asked, instead of waiting for
  ever (`StatusFiles.close`).
- `kill_watchdog.lua` compares the bridge's silence as the unsigned number it is. On ArduPilot's 32-bit Lua a
  silence of more than 24.9 days came out negative, and a relay switched on then was never dropped.
- `Vehicle.fix_ok` said 2 s where the limit is 1 s (`FIX_FRESH_S`); `Vehicle.fault` read the clock twice.
- Numbers in docstrings and in these notes brought in line with the code: the heartbeat goes out every 0.2 s
  (not "twice a second"), a real machine starts stopping 0.8 s after the last one (2 s is the simulated machine's
  limit and the Wire rule), a fix is stale after 1 s, and the real-time loop sleeps 0.1 s at most.
- Tests for each: a creep at every speed from 0.02 to 0.5 m/s, and at 0.13 m/s against the stand-in vehicle; a
  camera before Frigate's first statistics; a clock set back an hour as Frigate freezes, with the real limits; a
  flood during an upload; a child that ignores SIGTERM; the watchdog at 24.9, 34.7 and 49.7 days of uptime.
- CI builds ArduPilot Rover 4.7.3's simulator (kept between runs) and runs the firmware tests on every push: the
  `sitl` job. They used to run only on a computer that had the simulator.

Safety review before the first field test (docs/SAFETY.md has every failure, before and after)
- **Only a person starts a real machine again.** After any fault, lost link or rule, and when the bridge starts, it
  stays stopped (`restartNeeded`) until `dirtlathe resume`. **This changes how a run begins**: start the bridge, the
  controller, then resume.
- A rule that clears no longer lifts an e-stop's latch or a person's stop.
- `dirtlathe run --real-time` slept 15 s between heartbeats and looks at its rules; now a tenth of a second at most
  (`MAX_SLEEP_S`), with a heartbeat every 0.2 s.
- A crashed bridge's vehicle holds after 0.8 s, engine kill included, and so does one whose controller or broker dies.
  It took 4.5 s: Rover adds `FS_TIMEOUT` to `FS_GCS_TIMEOUT`. **Copy `kill_watchdog.lua` to the autopilot again.**
- New checks in the bridge (`runtime/guard.py`): the work area and exclusion zones, in orders and all the time;
  order numbers, age and speed; positions that jump, stop or disagree; a machine that does not move, leaves its path,
  or does not stop when told, which cuts the engine.
- The bridge no longer arms and restarts a vehicle that went to HOLD by its own failsafe, or was held and disarmed by
  someone.
- Stops are acted on during a mission upload; a lost HOLD is sent again after 0.2 s; the blade no longer rises by
  itself when the machine stops; the machines' heartbeat and vehicle timeouts no longer depend on the
  time of day (`dirtlathe sense` still did; that is put right above).
- `dirtlathe estop` works on a program that no longer checks, and fails loudly when the broker did not get it.
- A site with a rule about people and no people sensor is stopped, and says so. A people sensor that freezes is
  noticed after 4 s with real machines (was 15); `dirtlathe sense` repeats everything every second (was 5).
- **The speed limit holds after a stop.** ArduPilot forgets a mission's limit on every return to AUTO and then drives at
  `WP_SPEED`. That is now set to the machine's `max_speed`, the order's limit is given again while it drives, and a
  machine that is too fast is stopped.
- The bridge heeds the autopilot's own doubts about its position (`vehiclePositionUncertain`) and prints its warnings.
- A pass the machine no longer has is given up after 10 s.
- `tests/test_sitl_faults.py`: the faults on the real ArduPilot firmware, and a whole real-time site killed part by
  part.
- Senseless numbers in a program (`max_speed -3 mph`) are errors. `--fence-margin` sets the turning room.

Safety, for a machine with nobody aboard (`dirtlathe mavlink`)
- **Wire change:** a machine now stops after 2 s without the controller's safety heartbeat (was 3 s), and the
  controller sends it twice a second (was once), so one lost heartbeat stops nothing. (Superseded above: the
  controller now sends it every 0.2 s, and a real machine starts stopping after 0.8 s so as to stand within the 2 s.) `dirtlathe conform` expects
  a machine stopped within 4 s of the controller falling silent (was 5 s). A vehicle's own heartbeat to its
  bridge (ArduPilot's, once a second) still counts as lost after 3 s.
- The e-stop's HOLD and forced disarm are sent again every half second until the vehicle's heartbeat shows it
  disarmed. Before, they were sent once, and one lost radio packet left the vehicle armed.
- `--kill-relay N`: an autopilot relay holds the engine's run circuit. It is switched on at the first cycle (the
  bridge stops unless the vehicle acknowledges it) and off by the e-stop, sent again every half second until
  acknowledged, and off when the bridge exits. docs/FIELD.md shows the wiring, so that the engine also dies when
  the autopilot loses power.
- `kill_watchdog.lua`, shipped in the package, runs on the autopilot and drops the kill relay when the bridge has
  been silent for `FS_GCS_TIMEOUT`, so a crashed bridge or a dead companion computer also stops the engine. With
  `--kill-relay` the bridge does not start unless the script is running (`DLK_RELAY` parameter).
- docs/FIELD.md, "The engine kill": for a ground-to-kill engine the RC kill's normally-closed contact goes in
  parallel with the relay's (it said in series, which needs both to drop); warns against active-low relay boards;
  adds the stop button, the receiver's no-pulses failsafe and the starting order.
- The vehicle setup adds `MOT_SAFE_DISARM` 0, so the drive outputs send neutral while disarmed. With silent
  outputs, actuator controllers such as the Pololu Jrk freeze the levers where they are.
- A GNSS fix type not reported for 1 s (`FIX_FRESH_S`) counts as no fix (`no-report`), and message rates are asked for again when
  the autopilot comes back after a restart. Before, a GPS that stopped talking left its last fix standing.
- A person driving the vehicle (armed in MANUAL, ACRO, STEERING or SIMPLE) is reported as `vehicleManualMode`, and
  the bridge sends no mode or arming commands. Before, it switched the vehicle back to AUTO every second. Taken
  over during an order, the machine stays stopped after it is handed back until a deliberate resume.
- With no order, every bridge now tells its vehicle to hold every cycle, so a vehicle left running is caught.
- The controller counts a people sensor silent for 15 s as a person everywhere, so a hung `dirtlathe sense` cannot
  leave its last `clear` in force.

Added
- **The operator's guide**, for a machine dirtlathe cannot drive: a rented Cat run from its Cat Command console,
  or any machine with a person driving. `dirtlathe monitor` serves a phone page at `/guide` (`/map/guide` through
  the console): the ground under the machine as CUT, FILL or ON GRADE, the nearest ground still to cut and to fill
  as a distance and direction from the machine, and alarms with sound and vibration for a person in the work area,
  the site e-stop, a lost or rough position and a lost link. It needs only a position stream and surveys, no
  controller. Frames now carry each machine's GNSS fix and when it was heard (`fix`, `seen`) and the monitor's
  clock (`now`).
- docs/FIELD.md: "A rented Cat machine", how to set it up and what to ask the rental yard for.
- The dirtlathe logo, in docs/logo: the wordmark, whose t ends in a dozer blade, and a square icon, as SVG and PNG
  for light and dark backgrounds. The README opens with the wordmark.
- docs/MACHINES.md: which machines are sold without a cab, and how to make an old machine's controls open
  (mechanical, pilot and electro-hydraulic controls compared).

## [0.0.17] - 2026-12-05

Added
- **The console on phones and other devices.** `dirtlathe ui --remote` serves the page over HTTPS on the site
  network too. Devices are paired by scanning a QR code (no passwords); each is listed and can be removed; the live
  map is passed through the console; the page can be added to a phone's home screen; a red bar says when the phone
  cannot reach the site computer. `--cert`/`--key` for a certificate the phones trust (e.g. `tailscale cert`). New
  module `dirtlathe/remote.py`; QR codes need the optional `segno` (`dirtlathe[remote]`).
- `dirtlathe explain` also lists the site's soil and topsoil, each zone's layers, the stockpiles and the pipes.

Changed
- The README opens with a whole site in today's language (`examples/pad_north_full.dirt`): soil and topsoil,
  stockpiles of select fill, #57, crusher run and riprap, a pad built in layers under asphalt by others, a riprap
  apron on fabric and a storm drain; a test keeps the README and the file the same.
- **The one-page console works on a phone.** On a narrow screen the page is one column that scrolls, the header
  with the e-stop stays at the top, everything that can be pressed is at least 44 px, and the map or a simulation's
  result is scrolled into view when it appears. Before, most of the controls were hidden behind the map.
- Faster where it repeats: message timestamps are read 12 times faster (every process reads every message's);
  percentiles for tolerance checks 3 to 10 times faster, with identical results; the console's page poll no longer
  checks every site's program each time (0.3 ms against 12 ms with five sites); `dirtlathe check` no longer loads
  numpy (90 ms against 135). A whole job costs the controller 2.1 s of processor time against 2.6.
- The code is commented for someone new to it: why each non-obvious step is done, units, and the traps.
- The live map shows stockpiles in cubic yards on a site measured in feet (it said m³), and a find's size in the
  site's own unit for US survey feet too.
- `tools/site_soak.py --browser` keeps the live map open in a phone-sized browser for the whole job and reports its
  memory, page elements and event listeners after each garbage collection.

Fixed
- The live map wrote notes, task, machine and rule names into the page as HTML; a note with markup in it (typed
  when reporting a find, say) would have run as part of the page. All text from the site is now escaped.
- A person placed by a calibrated camera always gets a circle of at least 0.5 m, as documented; before, the floor was
  defined but never applied, so a person near the camera could get a circle of a few centimetres.
- A machine kept every e-stop latency it measured for as long as it ran; it now keeps only the worst.
- The console keeps at most 2,000 characters of each line its children print.
- `render` (conditions written back as text, in `explain` and the manifest) dropped parentheses: `(a or b) and c`
  came out as `a or b and c`, which means something else. It now writes every one the grouping needs, tested on
  thousands of random conditions against the parser.
- Two `slow` rules in force at once held machines to the last one read, not the lower speed.
- A strip or pipe task was never done if one of its cells had no height in the survey (a hole in a lidar scan);
  unmeasured cells are now left out, as they are in zone statistics.
- The simulated world scored the true ground against the design, not against what the site's work finishes at:
  a pad under asphalt laid by others scored 0 % in tolerance when it was 98.6 %. Found by a site soak.
- The controller's final report repeated every line it had printed, for the whole run; it now repeats the last
  1,000 and says how many there were. The simulated world remembers the last 4,096 order ids, not all of them.
- Removed code nothing used (`plan._tally_materials`, an unread list in the physics model, an unread time in the
  rain gauge, an unused constant in the console).

## [0.0.16] - 2026-12-04

Added
- **Soils, topsoil, aggregate and riprap.** A catalogue of materials (`dirtlathe/materials.py`,
  [docs/MATERIALS.md](docs/MATERIALS.md)): soils by USCS group with the Army's swell and shrink factors, topsoil,
  AASHTO M 43 stone sizes, dense-graded base (crusher run, GAB, ABC...), sand, select fill, NCDOT and VDOT riprap
  classes, fabric, and paving by others, found by the names sites use ("#57", "crusher run", "Class B riprap").
- **Typed stockpiles.** A stockpile's `material` is checked; `available` may be a weight (`400 ton`) with an
  optional `density`; deliveries by weight (`dirtlathe deliver ... --unit ton`, Wire `measure: mass`). Soil is
  counted in bank volume, stone in placed volume. Fill tasks load only at stockpiles they may take from.
- **Zones built in layers.** `layer <material> <thickness>` (bottom to top), `fill_with`, `structural`. The site's
  `soil`, `swell`, `shrink` (the planner's starting beliefs) and `topsoil` (stripped first, to its own pile). The
  controller adds `strip_<zone>` and `layer_<zone>_<n>` tasks, aims the earthwork at the subgrade and measures
  every condition against the current stage. Riprap is set by an excavator (`op place`, capability `place`);
  paving on top is work by others and the stone finishes under it.
- **Material rules in the checker.** No stone as earth fill, no spoil into a stone pile, no topsoil or fat clay
  under a structure, riprap at least 1.5 x D50 / its largest stone / 6 in, lifts no thicker than the fill
  compacts through, a stockpile and a machine for each layer.
- **Everything in a LandXML file.** `dirtlathe inspect` lists every part of a LandXML 1.0 to 2.0 file and what is
  done with it. `dirtlathe plan` now picks surfaces by their state, builds the stone and paving between a subgrade
  surface (Datum) and the design from the corridor's layers or a grade model's materials, sizes a stockpile for
  each stone in tons, takes the corridor's swell and shrink, strips topsoil (`--topsoil`), takes a soil
  (`--soil`, with thinner lifts for clays), balances in bank volume, and lists parcels, pipes and areas of a known
  material as comments to confirm.
- Wire: `op place`, target `surface: stage`, deposit `material` and `placed`, stockpile `measure: mass`.
- **Every material word LandXML uses has a meaning.** LandXML's fifteen zone and shoulder material words and Civil
  3D's six standard shape codes map to the catalogue ("composite" and "other" are reported for a person to name);
  corridor layers are stacked top to bottom by depth whatever order the file lists them in; curbs, walks, medians
  and ditches are listed beside the pavement, not stacked on it; material properties of the design software are
  read.
- **Pipes.** A `pipe` declaration (line, inverts, diameter, material; bedding, embedment, backfill, width,
  spoil) is built in five steps the runtime adds: trench, bed, lay, embed, backfill, after the earthwork over it
  and before any stone over it. Trench width, bedding and embedment default to ASTM D2321 and C1479 practice;
  trenches 5 ft or deeper are flagged for a protective system (29 CFR 1926.652). Pipe materials RCP, VCP, DIP,
  PVC, HDPE, PP, CMP and steel. Pipes are drawn on the overview map. `dirtlathe plan` writes the file's pipes as
  declarations and orders their stone.
- **Flowable fill** (CLSM), poured by a new `mixer` machine class (capability `pour`) straight from the plant.
- **Areas a file marks only by material** get a zone with a typical section (CHECK), made up to the subgrade
  surface where there is one, and their stone ordered.
- **Southeastern and site materials.** ALDOT riprap Classes 1 to 5, GDOT Types 1 and 3, GSWCC R-2 to R-7;
  recycled concrete, reclaimed asphalt (millings), chert, surge stone; elastic silt and organic soil (never
  fill); lime- and cement-stabilized subgrade (a bottom layer, mixed in place, adding no height); geogrid;
  pavers, landscaping and structures by others. A riprap class must be named with its agency.

Fixed
- The overview map compares the ground with what this site's work finishes at (under paving by others).

## [0.0.15.post1] - 2026-12-04

The same code as 0.0.15, published on PyPI: `pip install dirtlathe`.

Added
- Releases are published to PyPI by GitHub Actions with trusted publishing (no stored password or key), with a
  signed record of where each was built. The package lists its authors, links and supported Pythons.

Changed
- Install hints in the documents and error messages name the PyPI package; the README's links work on PyPI.

## [0.0.15] - 2026-12-04

Added
- **The overview map, completed.** The live map (`dirtlathe monitor`, and on the page of `dirtlathe ui`) now
  shows an aerial photo of the site under the survey colours (`--photo`: a drone orthophoto as PNG or JPEG with
  its world file, or a GeoTIFF; or one found beside the program), with switches for the photo, the colours'
  strength and the trails; each machine's trail, kept by the dashboard so a page opened mid-run sees it; finds in
  the ground where they were reported (amber: moved; red: stopped the work), with the verdict under the pointer;
  a banner while the work is stopped; and zone names. Replay pages carry the photo inside them.

Fixed
- Map labels no longer run off the map (a stockpile's was cut off at the bottom) or overlap each other, and
  machines are drawn larger with a halo, so an outline drawn over one cannot hide it.
- A find that stopped the work was listed twice in the dashboard's events.

## [0.0.14] - 2026-12-04

Added
- **Finds in the ground stop the work only when they must.** A rock, geode, boulder, material or debris is
  reported with `dirtlathe obstacle` (or the page, a sensor, or a machine about what it met), with its size and
  mass if known. The controller stops every machine only if the find is the size of a person (1.7 m, 5.6 ft) or
  more, larger or heavier than every machine on the site can move, or reported as impossible to move; anything
  smaller is moved and the work goes on, logged and kept with the schedule. What a machine can move is worked out
  from its own specification, declared in the program: `weight`, `blade_height`, `bucket_width` and `lift` (new
  mass units: kg, lb, tonne, ton). A dozer pushes up to its blade height and half its weight (traction against
  rock friction, with a margin); an excavator its rated lift; a loader half its bucket width and its rated
  capacity; a grader half its moldboard. `max_object` and `max_object_mass` take a manufacturer's figure instead;
  none goes past a person's size. Only machines online and working count, and a rock's mass when not given is that
  of a solid granite sphere its size. The checker names machines whose specification is missing. `dirtlathe delay` no longer takes rock or material: those are
  judged, not chosen. The page's Stop work card asks a find's size.
- **Schedules for project managers.** `dirtlathe schedule` writes the planned schedule (the program run in the
  simulator) and `dirtlathe run --status-dir` keeps it current, as Microsoft Project XML (Microsoft Project,
  Procore, Autodesk Construction Cloud, Primavera P6), Primavera P6 XER, CSV (Excel, and Buildertrend by hand
  or through its API), iCalendar, a PDF status sheet (Bluebeam Revu, print) and JSON. Tasks carry planned, actual
  and forecast dates, percent complete measured from the latest survey, and links; their IDs never change, so a
  re-import updates the same activities. Both schedule formats are tested by reading them back with MPXJ.
- **`dirtlathe delay`: stop the work for a cause.** Every machine stops at once and the stoppage is recorded with
  its cause (weather, cave-in, material, rock, utility, water, equipment, safety, inspection, survey, other) and a
  note; `dirtlathe resume` ends it. The site e-stop and rules that stop, hold or pause work are recorded too. Each
  stoppage is an activity in the schedule files, and the tasks it interrupted carry its Stop and Resume dates. New
  Wire message `delay`; only the supervisor may send it. The one-page console has a Stop work control and the
  files to download.
- **Surfaces from DXF, survey points and ASCII grids.** Besides LandXML, IFC and GeoTIFF, `design` and `existing`
  take a DXF of 3D faces or polyface meshes (`surface "LAYER"` keeps one layer), a survey points file (PNEZD and the
  like, triangulated with a Delaunay triangulation written for dirtlathe, numpy only) and an ESRI ASCII grid.
  Without `format` the file's extension decides. Each is checked in the tests against the example site's LandXML.
  Binary DXF and DWG are refused with what to convert them with.
- **DXF boundaries, zones and lines.** `area file "zone.dxf"` and the swale and level commands take the first
  closed (or open) polyline of a DXF.
- **`dirtlathe export --to dxf`.** The design or next-pass surface as R12 3D faces, for any CAD program and the
  office software of every machine control brand.

The closed machine formats (Trimble TTM, SVD, SVL, DSZ, VCL; Topcon TP3, TN3, LN3; Leica DBX) are not read: no
specification is published, and every brand's office software exports LandXML or DXF.

## [0.0.13] - 2026-12-03

Added
- **`dirtlathe ui`: the whole site on one page.** A local web page for everything the commands do one at a time.
  Drop a job's files on it (a `.dirt` program and its surfaces, a `.zip`, or a grading LandXML alone, which is
  planned into a program); it shows the errors, the files still missing and what the program does. From the same
  page: simulate with the result and a before-and-after picture; run a simulated site (starting its own Mosquitto
  if none answers) or the real machines (two presses), with the live map in the page; e-stop, release and resume
  in the header; book fill deliveries. It listens on 127.0.0.1 only; every change needs the token the page was
  served with and a Host header naming this computer, so another web site cannot press its buttons. Zips may not
  write outside their site's folder or hold links. Stopping a run, or `dirtlathe ui` itself, ends every child.
- **Fill the program does not ask for is placed anyway.** When a site is set up, a fill or finish zone that lies
  under design by more than finishing makes up (deeper than 0.3 ft, 5 m³ or more), and that no fill task covers,
  gets a `fill_<zone>` task: any machine that can spread, loaded at the stockpiles, after the cuts that feed the
  same ground and before its finishing. If the program rolls none of that ground and the fleet has a roller, a
  `roll_<zone>` task is added with it. A finish task over added fill that names no `source` tops up from the
  stockpiles. Every addition is logged with the volume behind it; with no stockpile or no spreader the log says
  what is missing.
- **Several stockpiles, the nearest first.** A fill task with no `source` takes from every stockpile of the
  site, the nearest to its zone first, and moves to the next when one is empty. A named `source` list is used
  in the order written, as before.
- **`dirtlathe deliver` and the `stockpile` message.** `dirtlathe deliver job.dirt sp1 12 --loose` tells the
  running controller that 12 loose yards were tipped at `sp1`; `--total` sets what the stockpile holds. The
  controller books each delivery once, the simulated world books it too, and under `dirtlathe broker`'s access
  rules only the supervisor may send one.
- **Running out of fill is reported, not replanned.** A fill task whose stockpiles hold less than its zone
  needs is listed in the status message (`fill`: need, hold, short, in bank m³) beside what each stockpile holds
  (`stockpiles`). Once the stockpiles are empty the log says how much is missing, once per change, where it used
  to count a replan at every survey. The dashboard labels each stockpile with its count.

Changed
- A finishing order names the first of its sources that still holds earth, not always the first one listed.
- **The project is now called dirtlathe, written in lowercase.** Through 0.0.12 it was called Loam; too many other things share that
  name. Everything that carried the old name carries the new one: the command is `dirtlathe`, the Python package
  is `dirtlathe`, site programs end in `.dirt` in place of `.loam`, the MQTT topics begin `dirtlathe/v0/`, the
  environment variables begin `DIRTLATHE_`, and the repository is `github.com/shawnbreaux/dirtlathe`. There is no
  alias for the old names. To move a site over: rename its `.loam` files to `.dirt`, reinstall, and restart the
  controller and every machine together, because a machine still on the old topics is not heard. The language
  itself and the messages are unchanged. The entries below use the new names throughout.

## [0.0.12] - 2026-11-28

Added
- **`dirtlathe blade` reads a two-antenna receiver's own attitude.** A Unicore UM982 with no AgOpenGPS board sends
  GGA for its position and `$GNHPR` for the line between its antennas. With the antennas side by side on the
  blade, `--heading-offset -90` or `90` says which is on which side, and dirtlathe takes the direction of travel
  and the blade's roll from that line. Tilt then needs two Nano boards and one receiver, and nothing else.
  Only an RTK-fixed attitude is used; with one antenna behind the other the sentence gives no roll.

Changed
- **A blade with a tilt board is not put in the ground while its roll is unknown.** Until now a position with
  no roll was taken to be level, which is right for a blade that cannot tilt and wrong for one that can. The
  blade is lifted and left alone, the status line says `no roll`, and `--zero` and `--calibrate tilt` say what
  is missing.
- `--calibrate tilt` names both causes of a blade that seems to move the wrong way: swapped coils, or a roll
  read the wrong way round.

Fixed
- **Install lines that could not be followed.** The README, the field guide and two error messages said
  `pip install "dirtlathe[...]"` or `pip install dirtlathe[run]`. dirtlathe is not on PyPI (the old name `loam` there
  belongs to another project). They now give the lines that work: `pip install -e ".[extra]"` in a clone, or
  `pip install "dirtlathe[all] @ git+https://github.com/shawnbreaux/dirtlathe"`. A test keeps it so.

## [0.0.11] - 2026-11-28

Added
- **`dirtlathe blade`: a grade box that works alone, beside AgOpenGPS.** It reads an RTK antenna on the blade,
  works out how far the cutting edge is above the surface the next pass should leave, and sends that to an
  OpenGrade valve board: the Nano board on USB or OpenGrade3D's Teensy board on the network. No controller,
  broker or survey is needed: the ground is followed from the blade's own cuts, one `max_cut` a pass, down to
  the design. Without an RTK-fixed position the blade is lifted and left alone. `--with-agopengps` grades
  only while AgOpenGPS says it is steering.
- **Valves tuned by measurement.** `dirtlathe blade --calibrate` pulses the valve with the blade in the air,
  measures where it starts to move, its speed, its delay and the antenna's noise, and sets the board's eight
  numbers from them. It recognises an open-and-shut valve, swapped coils, a work switch left off, and a valve
  too quick for the board.
- **Tilt.** A second valve board on the tilt cylinder (`--tilt-valve`) lays the edge on the cross slope of the
  wanted surface, which the sides of a swale need.
- **The AgOpenGPS family's messages** (`dirtlathe/aog.py`): the network frame, what AgOpenGPS says while it steers,
  the `$PANDA` and `$PAOGI` position sentences, and both OpenGrade valve boards. `dirtlathe nmea` reads `$PANDA` and
  `$PAOGI`, uses the heading they carry, and listens on UDP (`udp://:9999`). Positions arriving on one port
  from two senders (a tractor's GPS board and a blade's) are refused until the one to hear is named
  (`udp://SENDER:PORT`), never mixed.
- New optional extra `serial` (pyserial, BSD-3-Clause), for a valve board or receiver on a serial port.

Fixed
- **dirtlathe Wire schema: the `gnss` object of a state.** The specification allowed it and `dirtlathe nmea` sent it,
  but the published JSON Schema refused it. The schema now defines it. A value the receiver left empty is
  sent as `null`; it was `NaN`, which is not JSON.
- **A blade left one microsecond short of raised.** `dirtlathe mavlink --blade-servo` does not send a step smaller
  than two microseconds, and that included the last step to the top of the stroke. The step that reaches an
  end of the stroke is now always sent.

Not yet tested on hardware: `dirtlathe blade` has run only against stand-ins for the boards, a simulated valve and
cylinder, and a simulated antenna.

## [0.0.10] - 2026-11-27

Added
- **Work along a line.** `along [(x, y), ...]` on a cut or finish task is now planned: each pass is a lane (the
  line, or the line moved a whole number of tool widths to one side), a machine works its way along the line
  and comes back along it, and a lane stops short of an exclusion. The line says where to drive; the measured
  ground still says how deep each pass cuts and when the task is done. Until now `along` was read and ignored.
- **dirtlathe Wire: `path` and `swath` on an order.** The line the middle of the tool follows, and the width the
  pass works. Every machine and bridge follows a path it is given; an order without one is driven as before.
- **`dirtlathe swale`.** A drainage swale from the ground and a line drawn where the water should go: the bottom is
  the highest line that drains (a least depth, a least fall), with a flat bottom, sloped sides and rounded
  ends. The line may be a path from Google Earth, a GeoJSON LineString, a shapefile polyline or typed points.
  The program's passes follow the centreline.
- **AgOpenGPS curve tracks.** `dirtlathe export --to agopengps` writes a task's line as a curve track, laid out as
  AgOpenGPS (source of 2026-11-14) writes a curve drawn on its own map.
- The blade controller takes the blade's width from the program and holds a level edge at the highest point
  wanted under it. On a pass along a line the blade is down only within half a tool width of the path.

Fixed
- **A pass ordered twice after a stale survey.** When a task finished and the next could start, the planner
  rebased its prediction on the latest survey even if that survey was taken before the last pass landed. The
  survey still showed the ground that pass had cut, so its work was planned again: in the simulated site a
  finishing pass then went a third of a foot below design. The planner now rebases only on a survey taken
  since the last pass landed, and a task that has not begun waits for one. Found while testing swales; it
  affected every program.
- The simulated site's finishing passes stop at design, as the specification says grade control does.

Not built
- Blade tilt. The sides of a swale need a blade that tilts or a machine with its own grade control. dirtlathe's
  blade controller moves one actuator. Neither OpenGrade3D nor ArduPilot's u-blox driver offers what a tilt
  loop needs (a tilt output; the blade's roll from two antennas), so there is nothing sound to build on yet.

## [0.0.9] - 2026-11-27

Added
- **A blade held with nobody aboard.** `dirtlathe mavlink --blade-servo N` has the bridge hold a vehicle's blade to
  the next-pass surface through one servo output, with the height from the autopilot's own position
  (`--blade-zero` measures the geometry), or from its second GPS when that antenna rides on the blade
  (`--blade-gps2`). Until now a person had to load each surface into a grade-control system.
- **`dirtlathe conform`.** Plays the controller for one machine and checks eight promises of dirtlathe Wire: announces,
  reports, ready, works an order, never repeats one, stops, stops when the controller falls silent, and stays
  stopped when the e-stop is released. For any machine, whoever built it.
- **`dirtlathe nav2`.** Any ROS 2 vehicle that runs Nav2 as a dirtlathe machine (the carrier of `dirtlathe opera`, under its
  own name).
- docs/FIELD.md: "Connecting a machine", with the four ways in and which machines on the market are open.
- **People located by what they carry.** `dirtlathe sense --tags people.json` reports each listed person as a circle
  from the phone's GPS (OwnTracks), the Wi-Fi signal the site's access points hear (OpenWrt's hostapd table, or
  single readings), or a Meshtastic tracker. The circle grows at walking pace while the device is silent. An
  access point on a machine works as a proximity sensor. `dirtlathe wifi-fit` measures the signal model from a walk,
  and the model is also learnt on site from people whose place is known.
- **Phones matched with lidar and cameras.** A camera with ground calibration points places each person it
  sees on the site; `dirtlathe terrain --objects` publishes the person-sized things in each scan; any other detector
  can publish to `sightings/<name>`. Every sighting is a keep-out. On a site declared `everyone_tagged`, a
  phone's wide circle becomes the place its owner is seen, and a phone heard where nobody is seen, or more
  phones than people seen, keeps the wide circle.
- **`dirtlathe level`.** A levelling design from the ground alone: a best-fit plane within slope limits, cut
  balanced against fill, optionally blended into the ground at the edge. Ground from LandXML or a GeoTIFF
  elevation model (USGS 3DEP, OpenDroneMap); boundary from KML, KMZ, shapefile or GeoJSON.
- `dirtlathe plan` writes programs without compaction (`compaction=False`, used for cropland) and for fleets without
  dozers (tasks by capability).
- Shapefile area files (`area file "zone.shp"`, optional extra `shp`).
- Broker: a `trackers` account for phones and access points, which can report positions and nothing else.

Changed
- Reading a GeoTIFF reads only the block of pixels needed, not the whole tile (a 3DEP tile is 100 million
  pixels).
- The stale-data rule `dirtlathe plan` writes follows the probe's own `stale_after`.

Fixed
- **A machine ran an order twice if it was sent twice.** The spec says a machine never executes an order id
  twice, and MQTT delivers "at least once". The simulated machines and the bridges forgot an order once it was
  done, so a repeated message sent them over the same ground again. They now remember the ids they have taken.
  Found by `dirtlathe conform`.

Found while testing
- Wi-Fi signal strength cannot place a person across a site: three access points 120 m apart leave a circle
  about 170 m in radius. It is tight only close to an access point.
- The default Wi-Fi model is a guess. On a simulated site where signal carries farther than it assumes, its
  circles held the phone 8 % of the time; the model learnt on that site, 99 %.

## [0.0.8] - 2026-11-27

Found by running a complete job on the example site as separate processes over a broker, for up to
36 minutes at a time, while sampling every process, restarting the broker and the controller in the
middle, and checking every recorded message against the schema. See docs/RUNTIME.md, section 6.

Fixed
- **A machine stayed written off after a reconnect.** When its link dropped, the broker reported it as
  `connectionBroken`; when it reconnected, nothing said `online` again, so the controller never gave it
  another order. After a broker restart no machine came back and the job never finished. Machines now
  announce themselves on every connect.
- **A restarted controller reused its order ids.** Machines, which never execute an id twice, reported the
  new orders finished without doing them (56 passes in one run). Every run of the controller now tags its
  ids with its start time.
- **A lost "clear" held the site for good.** A detection, a "rain stopped" or an e-stop release published
  while a subscriber was reconnecting never reached it. `dirtlathe sense` now repeats everything it sees every
  5 s, `clear` included, and withdraws every stale detection when it starts or reconnects; the simulated
  sensors do the same, and the simulated e-stop is retained.
- **Soil factors swung to their limits when surveys arrived late.** A pass that finished after a survey
  was taken kept its place in the plan but lost the fill and rolling it was expected to show, so the next
  survey blamed the soil. With surveys two minutes late: 12 replans down to 5, and no estimate at a limit
  (was 6 of 26).
- **The Wire schema did not match the messages.** It listed five safety states of which only two are
  used, lacked `degraded` and `stopLatencyS`, and had no definition for `status`: 405 of 6,116 recorded
  messages were invalid. The schema is corrected, and the end-to-end test now validates every message.
- **Unbounded memory while the broker is unreachable.** Messages waiting to be sent grew without limit
  (37 MB to 69 MB in a simulated five-hour outage, and rising). Now capped at 2,000 messages.
- "Stalled" in the log for two things that are not stalls: a task that can start because the one before it
  finished (now "can start: planning from the latest survey"), and waiting for a task a rule has paused
  (now one "waiting" line, and no replan counted at each survey).
- The simulated rain gauge sent bursts of hundreds of messages every 5 site minutes at low speeds.
- Log times before the start of a job read `[-1:44.6]` for minus 15 minutes; now `[-00:15.4]`.
- The list of rule changes kept for the report is bounded.
- `simulate-site` defaults to 60× (was 600×): above about 100× the messages' own delays distort the job.

Added
- `tools/site_soak.py`: runs the whole simulated site, samples every process's memory, files and threads,
  can restart the broker or kill the controller mid-job, and validates the recorded messages.
- `Bus(birth=...)`: a message published on every connect, the counterpart of the last will.
- The Wire schema defines `status`.

## [0.0.7] - 2026-11-27

The secured broker of 0.0.6, made to work where a site server actually runs it.

- **`dirtlathe broker`** writes the whole secured Mosquitto setup for a site from its program: a certificate
  authority and broker certificate, a random password per client, the access rules and an `install.sh`.
  It replaces the hand-run `openssl` and `mosquitto_passwd` steps and `examples/broker/`.
- **Works on Ubuntu's confined Mosquitto.** The packaged broker may read only `/etc/mosquitto` (AppArmor)
  and reported the 0.0.6 example, run from any other folder, as "Unable to open config file".
  `install.sh` puts each file where the profile allows, owned as Mosquitto requires. CI now sets up the
  packaged, confined service this way and runs the security tests against it.
- **Tighter access rules.** Each machine gets its own rules. Before, the machine rules were a pattern for
  every user, so the camera system's account could have reported as a machine of its own name.
- Passwords are hashed in Mosquitto's format by dirtlathe, so none appears on a command line.
- A pressed e-stop survives a restart of the packaged broker (tested).

## [0.0.6] - 2026-11-26

What a first field test needs beyond the vehicle bridges: machines that protect themselves, real
sensors, a secured broker and a record of the run. Every new piece is FOSS and optional; the core
still needs numpy only.

Safety
- **ArduPilot protects itself.** `dirtlathe mavlink` uploads the working area and the exclusion zones as
  fences, has the rover plan around them, and switches on its ground-station failsafe, watched by the
  bridge's own 1 Hz heartbeat. On SITL the rover went around an exclusion zone it had driven straight
  through before, and held 4.3 s after the bridge was killed. `--no-vehicle-setup` leaves the vehicle
  alone. A fence breach is reported as `vehicleFenceBreach`. The bridge now requires MAVLink 2.
- **Protective stops.** A stop by Nav2's Collision Monitor is reported (`stopped`, `vehicleObstacle`
  warning) and no longer counts against the order: the carrier carries on when the way is clear.
  Before, the aborted goals could fail the order.
- **A secured broker.** `--broker mqtts://user@host` with TLS 1.2+, certificate and host-name checks,
  and passwords from the environment or a file, never from the command line. `examples/broker/` holds a
  Mosquitto configuration with access rules: a machine can read only its own orders and cannot publish
  one. A refused login is reported in words.
- **Clocks.** On a real site the controller sends no orders to a machine whose clock is more than 2 s
  off its own, and ignores a survey stamped in the future. Before, a wrong clock silently broke the
  matching of scans to finished passes.
- **What sensors cannot see is unsafe.** Detections can cover an area (`radius`) and can say `unknown`:
  a blind camera, a silent Frigate or a stopped `dirtlathe sense` counts as a person there.
- `dirtlathe estop` presses and releases the site e-stop. The message is retained, so machines that connect
  later still get it.

Added
- `dirtlathe sense`: people from Frigate's cameras (MIT) and rain from an rtl_433 gauge (GPL-2.0), both over
  MQTT, as Wire `detection` and `weather` messages.
- `dirtlathe terrain --broker` publishes a scan to a running controller; `--watch` does so for every scan
  written to a folder.
- `dirtlathe monitor --mcap`: every Wire message in one MCAP file for Lichtblick or PlotJuggler; a
  `machine_clock_skew_seconds` metric.
- Survey points from QField and QGIS (GeoJSON) wherever a survey CSV is accepted.
- The Wire schema defines `detection`, `weather` and `estop`.

Fixed
- **Ground filter.** A machine's low parts (blade, tracks) stayed in the filtered ground as a bump of
  up to 0.9 m, because next to the cab they passed for part of something wide. Around wide objects the
  filter is now repeated until it finds nothing new. Bare ground is unchanged. Found by checking the
  filter against PDAL's SMRF, which is now a test: the two agree to 0.4 mm RMS.
- A failed TLS handshake or refused login no longer leaves a socket open.

Checked and left out, with reasons in docs/INTEGRATIONS.md: EMQX, Foxglove Studio and Isaac Sim (not
FOSS); Fields2Cover and AgIsoStack++ (not needed yet). OpenGrade3D 4.0.2 reads the `.agd` files
unchanged.

## [0.0.5] - 2026-11-26

A review for leaks and errors, and CI fixed. CI had failed since 0.0.3: an unused `type: ignore` in
the lint job, and coverage at 77 % once the integration tests (ArduPilot, ROS 2, Chrono) skip there.

Safety
- Releasing the site e-stop no longer restarts machines (ISO 13850). They stay stopped (`estopReset`)
  until a deliberate resume. The new `dirtlathe resume` command issues it, site-wide or for one machine. A
  simulated site's fault script resumes `resume_after_min` after release.
- Bridges and site processes run their cleanup on SIGTERM (systemd, Docker): the vehicle is held, its
  goal cancelled and the machine reported offline. Before, Python's default action killed them on
  the spot.
- A real e-stop radio message (`pressed` only, no simulation timestamp) no longer crashes a bridge.
- Malformed messages on the broker are logged and skipped by every site process; before, one bad
  message could crash a machine, the controller, the world or the monitor.
- The stop latency is measured after the vehicle's stop command, not before.
- An order a vehicle cannot run is now a first-class failure (`orderFailed`). Before:
  - ArduPilot refusing a mission upload left the previous, finished mission's counters in place, so the
    new order was reported done without the vehicle moving;
  - a VDA 5050 robot that never took an order sat as "driving, ok, 0 %" for good;
  - a failed OPERA order left the machine "stopped" until an order that could never come.
  Now the bridge holds the vehicle, reports the failure once and drops the order; the controller
  withdraws the pass at once and re-plans, with a one-minute cooldown for that machine.
- Bridge shutdown finishes (machine reported offline, vehicle link closed) even if the last command to
  a dead vehicle link raises.

Wire
- State errors are `{code, level, text}`, as the schema always said; the code had been sending
  `{code, detail}`. The schema now rejects unknown error fields, and a test holds the two together.

Leaks and errors
- MQTT: a failed broker connection left paho's network thread and sockets behind, and a refusal
  raised a bare `ConnectionRefusedError`; both now exit cleanly. Waiting for the site clock no longer
  reorders the messages that arrived meanwhile.
- The monitor: it now shuts down at the end of a simulated site (it never subscribed to it). Live
  dashboard connections are woken and closed on shutdown, with a 15 s keep-alive to notice vanished
  browsers. The listening socket is closed, and nothing is left behind when the port is busy.
  `--host` lets a remote Prometheus scrape `/metrics`. Replay of long recordings is no longer quadratic.
- Site launcher: every child process is reaped (no zombies), and none is left running if start-up
  fails part-way.
- Bridges: the vehicle connection is closed on every exit path (no broker, no clock, unknown
  machine, no MAVLink heartbeat).
- OPERA: the ROS executor thread stops before its context is shut down, and dirtlathe keeps
  SIGINT/SIGTERM. An aborted Nav2 goal is retried 3 times, 2 s apart, before the order fails, since
  Nav2 also aborts while it is still starting up.
- Controller: incoming messages were handled with the clock one loop behind (it was read only after
  them), so log stamps and time-based decisions lagged by a planning cycle. Found by CI on Python 3.13.
- CLI: `soil-calibrate` and `resume` always printed JSON; they now honour `--json`.

Tests and CI
- Every test fails if it leaves a thread, child process or open file behind (tests/conftest.py).
- New offline tests:
  - the e-stop latch;
  - malformed traffic and message order;
  - the whole MAVLink path against a fake ArduPilot written with pymavlink;
  - SIGTERM holding the vehicle, checked against the unfixed code;
  - OPERA's goal handling with ROS stand-ins (the races met on live Nav2, replayed exactly);
  - refused orders on MAVLink and VDA 5050, and the controller withdrawing them, each seen to fail
    on the unfixed code first;
  - the monitor and `dirtlathe resume`.
- CI: actions checkout and setup-python v7 (Node 24), `apt-get update` before installing Mosquitto,
  RTKLIB pinned to the tested commit, job timeouts, least-privilege permissions, superseded runs
  cancelled, pip cache. Coverage in CI is 86 %; with every integration live it is 89 %.
- Packaging: SPDX licence (`Apache-2.0`) and `license-files`, replacing the deprecated table.

Code comments
- All the code is commented for outside readers: every module, class and function says what it is
  for, with units, and the reasoning behind non-obvious steps and constants is written beside them.
  That covers the package, the dashboard page, the tests (each says what it proves), the examples
  and the setup script. No behaviour changed: for every Python file, the syntax tree with docstrings
  removed is identical to the one before.

## [0.0.4] - 2026-11-26

Project Chrono soil physics and OPERA machines on ROS 2. Both are FOSS; see docs/INTEGRATIONS.md.

- `dirtlathe opera`: PWRI's OPERA machines as dirtlathe machines.
  - Carriers (IC120, or any Nav2 machine): work passes go to Nav2's `follow_path` so the machine holds the
    work line; travel goes to `navigate_through_poses`. With `--dump`, the vessel is raised only once the
    machine stands still.
  - The ZX200 excavator cuts to the order's target surface: inverse kinematics from its own URDF, a
    trajectory for its ros2_control arm controller, never below design.
  - Measured: the ZX200 held the grade to 0.3 mm RMS and never went as much as 1 mm below it, on
    ros2_control. An IC120 on Nav2 Jazzy held the work line to 1.2 cm RMS at its 0.8 m/s limit.
- `dirtlathe soil-calibrate`: roller compaction per pass from Project Chrono's SCM soil model. A towed drum
  stays within 1.25–1.31x of the Bekker–Wong closed form, mesh-converged. `simulate-site --soil-table`
  makes the simulated world compact loose fill by that curve.
- Bridges: no "ok" before the vehicle has reported a position (`vehicleNoPose`). A vehicle's action
  server that is missing or not yet active is waited for and retried (reported after 10 s), never
  turned into a failed order. MAVLink: positions are ignored until ArduPilot's EKF has an origin.
- `tools/integration-envs.sh`: conda environments for Chrono and ROS 2, plus PWRI's OPERA packages.

## [0.0.3] - 2026-11-25

Open-source integrations, all optional and all under OSI-approved licences (see docs/INTEGRATIONS.md).
The core still needs numpy only; the language stays at 0.0.2 (`format geotiff` is a new value).

- Vehicles: `dirtlathe mavlink` drives ArduPilot Rover (any MAVLink 2 ground vehicle) as a dirtlathe machine:
  orders become missions, stop is HOLD, e-stop is a forced disarm, GNSS fix is gated. Tested against
  ArduPilot Rover SITL: 1.17 ft from the end of the work line, held within 0.62 ft of it, 9 ms e-stop.
  `dirtlathe vda5050` is the VDA 5050 3.0 fleet-control side for one robot, checked against the official
  schemas. Both share one bridge loop, so the safety rules are those of the simulated machines.
- Positioning: `dirtlathe nmea` reads `tcp://host:port` (RTKLIB str2str/rtkrcv, RTKBase, receivers) and
  publishes to MQTT with `--broker`. Tested through RTKLIB's str2str.
- Survey data: LAZ (laspy, lazrs); `--ground-filter`, a progressive morphological ground filter with
  harmonic infill (2 cm on clean ground, machines removed); OpenDroneMap project folders; GeoTIFF DEMs.
- Coordinates: `--crs` and `--source-crs` (pyproj): real projections, reprojection of clouds and
  rasters, heights too with compound CRSs.
- Design data: IFC 4.3 surfaces (IfcOpenShell), GeoTIFF surfaces, GeoJSON area files (QGIS);
  `dirtlathe export --to geotiff | geojson`, georeferenced and rotated as the site is.
- `dirtlathe monitor` serves Prometheus `/metrics` (Grafana): machines, tasks, safety, survey age, share
  of measured terrain in tolerance.
- Fixes: MQTT clients now release paho's wake-up sockets on stop (a machine reconnecting on a flaky
  radio no longer accumulates descriptors); `export --surface design` no longer needs measured ground.

## [0.0.2] - 2026-11-25

From a grading file to a running, monitored site, tested end to end over MQTT (see docs/RUNTIME.md).

- `dirtlathe plan`: writes a checked dirtlathe program from the LandXML a project manager receives (existing
  and finished-grade surfaces, one file or two): job limits traced from the design surface, derived cut
  and fill zones, earthwork balance, stockpile, tasks, safety rules. Assumptions are marked `CHECK`.
- `dirtlathe run`: the site controller over MQTT. Same planner as the reference simulator; surveys come from
  terrain messages, passes land when machines report them done, and survey and completion times are
  reconciled so no pass counts twice. Withdraws passes from machines that drop off.
- `dirtlathe simulate-site`: a world, a lidar probe and one process per machine speaking dirtlathe Wire, with
  scripted faults (person near a machine, lidar outage, rain, GNSS float, radio loss, e-stop, crash).
- `dirtlathe monitor`: live web dashboard (measured-vs-design map, machines, tasks, events) and
  self-contained replay pages of recorded runs.
- Wire: `estop`, `detection`, `weather` and `status` topics; per-cell `target.pattern` for cut and finish
  orders and `deposit.pattern` for spoil and fill; millisecond timestamps; idempotent orders.
- Planner fixes found by the end-to-end tests: a roller compacts everything under its window; no new
  passes once a task's `until` already holds on measured ground. Study numbers regenerated.
- Language 0.0.2: `usft` unit; design surfaces may stop short of the site (outside them, no work).
- Field adapters for testing on real equipment (see docs/FIELD.md):
  - `dirtlathe export --to landxml | agd | agopengps`: next-pass target surface (or the design) for Cat
    Grade with 3D and other machine control, OpenGrade3D design grids, and AgOpenGPS field folders.
  - `dirtlathe terrain`: streaming LAS 1.0-1.4 and PCD readers (DJI Zenmuse L2, Livox Mid-360) gridded onto
    the site, as a Wire terrain message or an as-built LandXML surface. Memory stays near 25 MB.
  - `dirtlathe score`: Emlid Flow / RTK survey CSVs scored against the design, with a bootstrap 95 % interval.
  - `dirtlathe nmea`: NMEA GGA from an RTK receiver to Wire `state` messages; non-fixed solutions are flagged.
  - Site placement on WGS84 and projected grids (`--origin`, `--world-origin`, `--rotation`), matching
    AgOpenGPS's local plane.
- The simulator's grid code moved to `dirtlathe/grid.py`.

## [0.0.1] - 2026-11-25

First public draft.

- Language: `site`, `probe`, `machine`, `zone`, `stockpile`, `task`, `rule` and `replan` declarations;
  mandatory units; measured completion conditions (`until`); safety rules.
- Checker: units and dimensions, references, dependency cycles, capability coverage; diagnostics with
  line and column, in source order.
- dirtlathe Wire 0.0.1: JSON Schema for order, instantAction, state, connection, terrain and safety messages.
- Reference simulator: in-flight passes that land on completion, a volume ledger, soil-factor
  calibration on replan, built-in stale-data hold and stall replan, exclusion zones.
- Portable counter-based RNG (SplitMix64, Irwin-Hall normals) with pinned reference values.
- Monte Carlo study (`examples/study.py`) with bootstrap confidence intervals, a 2×2 factorial
  and a sensitivity sweep.
