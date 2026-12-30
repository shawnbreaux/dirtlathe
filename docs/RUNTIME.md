# Running a site: plan, controller, machines, monitor

dirtlathe goes from the grading file a project manager receives to a monitored site with machines
taking orders. This page describes the parts, how to run them, and what the end-to-end tests showed.

```
 grading model (LandXML: existing + design)
        │  dirtlathe plan
        ▼
 site program (.dirt, checked)        dirtlathe monitor ──► web dashboard (live, or replay)
        │  dirtlathe run                      ▲
        ▼                                     │ status, orders, state, terrain
 ┌─────────────── MQTT broker (Mosquitto) ────┴──────────────────────────────┐
 │ dirtlathe/v0/<site>/<machine>/order ▼     state, connection ▲               │
 │ dirtlathe/v0/<site>/terrain ▲   safety ▼   estop / detection / weather ▲    │
 └──────┬──────────────┬──────────────┬──────────────┬───────────────────────┘
        │              │              │              │
     dozer 1        dozer 2        roller         lidar probe        (real machines with a dirtlathe Wire
     process        process        process        process             adapter, or `dirtlathe simulate-site`)
        └──────────────┴── sim/<site>/world/... ─────┘
                 world process: true ground, soil physics, site sensors, clock
                 (simulation only; the controller never sees these topics)
```

## 1. Plan: `dirtlathe plan`

```bash
dirtlathe plan job.xml -o job.dirt                   # existing + design in one LandXML
dirtlathe plan design.xml --existing-file topo.xml -o job.dirt --fleet my_fleet.dirt --tolerance "3 cm"
```

It reads the units and coordinate system from the file and picks the design and existing surfaces by
name (`FG`, `Proposed`, `EG`, `Existing`, ...), or takes `--design` / `--existing`. Then it:

- traces the job limits from the outer edge of the design surface and simplifies them to half a grid
  cell; outside the design surface no work is wanted;
- sizes the grid to stay under `--max-cells` (40,000 by default);
- writes a finish zone for the limits, plus derived cut and fill zones (`area where residual > tol`)
  that shrink as the work gets done;
- works out the earthwork balance and places a stockpile for the surplus or the borrow;
- writes the tasks (cut to fill, top up, compact, finish) with measured `until` conditions, safety
  rules and a drift replan;
- marks everything the file cannot tell it, such as fleet, stockpile location and coordinate system,
  with `# CHECK:`, and checks the program before returning.

A fleet file is plain dirtlathe: `machine` and `probe` declarations. Tasks go to `class dozer` when the fleet has
one, and otherwise to whatever machines have the capability (`by cap cut`), so a scraper and a grader will do.

With no grading model at all, `dirtlathe level` makes the design from the ground (a plane with a set fall, cut
balanced against fill) and then plans it the same way. See "A field with no design" in [FIELD.md](FIELD.md).

## 2. Control: `dirtlathe run`

```bash
dirtlathe run job.dirt --broker site-server:1883 --record orders.jsonl
```

The controller is the reference simulator's planner with the world taken away. The task, rule, replan
and safety logic is the same code, `Sim.step`. What changes:

| | Reference simulator | `dirtlathe run` |
| --- | --- | --- |
| Measured surface | simulated scan | `terrain` messages |
| A pass lands | after its planned duration | when the machine reports `progress: 1.0` |
| People, rain, e-stop | scripted | `detection`, `weather`, `estop` messages, from `dirtlathe sense` and `dirtlathe estop` or your own sensors |
| Fill arriving | the program's `available` only | `stockpile` messages, from `dirtlathe deliver` |
| Clocks | one clock | a machine whose clock is more than 2 s off the controller's gets no orders |
| A machine drops off | n/a | pass withdrawn; the machine gets no orders until it is back online, fresh, and `safetyState: ok` |
| A machine stays unsafe | n/a | after 30 site minutes not `ok` (outside an e-stop) its pass is withdrawn, e.g. after a rollover |

Two details matter on a real network.

- **Scans and completions are matched by time.** A machine reports completion only after the work is
  done, stamped with the time it finished. Before using a scan, the controller waits until every
  machine with a pass in flight has reported a state at or after the scan time (or 2 s go by). It then
  takes out of its plan any pass that finished after the scan. Without this, a scan that already
  shows a pass the controller has not yet booked counts that pass twice; that was the first bug the
  end-to-end tests found.
- **Done means done.** A task whose `until` already holds on measured ground gets no new passes, so
  its last passes can land and it can close.

### Schedule files and work stoppages

With `--status-dir DIR` the controller keeps the job's schedule current in DIR as Microsoft Project XML, Primavera
P6 XER, CSV, iCalendar, PDF and JSON (see `dirtlathe/schedule.py` for what each holds). They are rewritten whole
(written beside, then renamed) when a task starts or finishes and when a stoppage begins or ends, and every minute
otherwise. The planned dates come from the program run in the simulator in a child process at start-up, cached in
DIR for the next run of the same program; `dirtlathe schedule` writes the plan before the job.

A rock, a geode or a material found in the ground is an `obstacle` report (from `dirtlathe obstacle`, the page, a
sensor, or a machine about what it met). The controller does not stop for what the site's machines can move: it
stops the work only for a find the size of a person or more, larger or heavier than every machine online and working
can move (worked out from each machine's declared `blade_height`, `bucket_width`, `weight` and `lift`, or its
`max_object` and `max_object_mass`; see `dirtlathe/obstacle.py`), or reported as impossible to move. It sends the site stop itself and records the stoppage with the reason; `dirtlathe resume` ends it. A
size or a mass that cannot be read counts as one no machine can move. `dirtlathe obstacle` says "stops" only when it has heard
that stop, and ends with an error if one should have come and did not. Every
find, stopped for or not, is logged and kept in the schedule JSON under `finds`.

A stoppage is any time the work was stopped: `dirtlathe delay <cause>` (sends a site `stop` and a retained
`delay` record; the controller plans nothing until a site `resume`, which also clears the record), the site e-stop
from press to release, and each rule that stops, holds or pauses work while it is on. The status message lists the
stoppages open now under `stopped`. A controller that restarts with the same folder keeps the record the files
already hold.

### Fill and stockpiles

At start-up the controller compares the design with the existing ground and adds a `fill_<zone>` task
(and a `roll_<zone>` task, if the program rolls none of that ground) wherever a fill or finish zone needs
earth that no task of the program places. Each added task is logged with the volume that led to it.

Every fill order carries `deposit.source`, the stockpile to load at, and `deposit.bank`, the volume to
take. The controller keeps the count of each stockpile and publishes it in `status.stockpiles` (bank m³).
When a fill task's stockpiles hold less than its zone still needs, `status.fill.<task>` gives `need`,
`hold` and `short`, and once they are empty the log says `waiting for fill` once per change. Report a
delivery, and the work goes on at the next survey:

```bash
dirtlathe deliver job.dirt sp1 12 --loose --broker site-server:1883    # 12 loose yd3 tipped at sp1
dirtlathe deliver job.dirt sp1 40 --unit m3 --total                    # the pile was measured: 40 m3 bank
```

The count lives in the running controller. A restarted controller starts from the program's `available`;
set it right with `--total`. Under `dirtlathe broker`'s access rules only the supervisor may report a
delivery.

Stone is bought by the ton, and a stockpile of stone is counted in placed volume (see
[MATERIALS.md](MATERIALS.md)):

```bash
dirtlathe deliver job.dirt st57 22 --unit ton --broker site-server:1883      # a 22 ton load of No. 57
```

A fill task loads only at stockpiles whose material it may take: soil (or its zone's `fill_with`), never stone.
Where the program strips topsoil or a zone has `layer` statements, the controller adds `strip_<zone>` and
`layer_<zone>_<n>` tasks at start-up and logs each, aims the earthwork at the subgrade, and sends each layer as
`op place` orders whose target `surface` is `stage` while the work aims under the design.

### Density tests

`compaction(Z)` says how much of the fill has been rolled. Whether it is dense enough is for a test to say: a nuclear
gauge or a sand cone. Report each one:

```bash
dirtlathe density job.dirt C 96.5 --at 40,25 --broker site-server:1883     # 96.5 % of the laboratory maximum
dirtlathe density job.dirt C 91 --at 60,25 --note "wet" --broker site-server:1883
dirtlathe density job.dirt C --strike --broker site-server:1883            # the last one was entered by mistake
```

A test can only hold the work back. While a failed one stands, `compaction(C)` stays under the zone's target, so a task
that waits for it does not finish. Rework the ground and test it again: a passing test within 3 m of the
failed one makes it good (any later pass does, for one entered without `--at`). With `density_tests 4` in the zone, four have to pass first. Who tests, how often and to which standard is
the job's specification to say; dirtlathe checks none of that. The tests live in the running controller and are printed in
its report: after a restart, report them again. The broker lets only the supervisor report them; a broker set up before
this command existed refuses it until it is set up again (`dirtlathe broker`).

### Machines and each other

The controller never plans two passes over the same ground at once, but it does not watch the way there. On a real site
with two machines or more it says so when it starts, if no rule keeps them apart:

```
rule apart { when proximity(machine, machine) < 40 ft; do stop all }
```

The distance is between the positions the machines report, not between their edges.

### Steep ground

At start-up on a real site the controller lists the ground, existing or finished, that is steeper than the machines'
`max_slope` (25 % if the program does not say, which is dirtlathe's own cautious figure and no machine's rating). It does
not plan around it. On the machine the MAVLink bridge holds it when it really leans that far
([SAFETY.md](SAFETY.md)).

## 3. Simulated site: `dirtlathe simulate-site`

```bash
mosquitto -p 1883 &
dirtlathe simulate-site job.dirt --speed 60 --faults faults.json &
dirtlathe monitor job.dirt --port 8080 --record run.jsonl &     # open http://127.0.0.1:8080/
dirtlathe run job.dirt
```

The launcher starts the world, one probe and one process per machine. Each machine:

- takes one order at a time and drives the work window and the haul;
- stops at once on `stop`, a site e-stop, a missing safety heartbeat (2 s) or a GNSS solution that is
  not RTK fixed;
- stays stopped when the e-stop is released (`estopReset`): resetting an e-stop must not restart a
  machine (ISO 13850). A person restarts the site with `dirtlathe resume job.dirt`, or one machine with
  `--machine`, which sends `resume` on the safety topic or as an instant action;
- (simulated machines go on by themselves when a fault or a rule clears, so that a job can run to its end; a real
  one waits for `dirtlathe resume`, also when its bridge starts: see [SAFETY.md](SAFETY.md));
- on SIGTERM (systemd, Docker), as on Ctrl-C, holds its vehicle and reports itself offline before it exits;
- reports state four times a second;
- has a retained connection status with `connectionBroken` as its last will;
- never executes an order twice, and drops its current order if its radio comes back after a loss.

With `--physics`, each machine is a PyBullet rigid body steered by pure pursuit over the site's ground:
a six-roller undercarriage, a low centre of mass, and roll and pitch inertia raised the way wide tracks
resist tipping. Its pose, heading and tilt then come from the physics engine. If it tips past 45° it
reports `safetyState: stopped` with a `rollover` error and stays out of service. Use `--speed 30` or less, because physics is CPU-bound. Gazebo is not used: its and ROS 2's
package servers were not reachable from the build environment, so that stage remains to be done on a
machine that can install them.

### Faults (`--faults`, site minutes)

`resume_after_min` is the simulated supervisor: a site-wide `resume` that many minutes after the
e-stop is released. Leave it out and the site stays stopped, as a real one would until someone resumes it.

```json
{"person":       [{"from": 42, "to": 45, "near": "dz1", "distance_m": 9.0}],
 "probe_outage": [{"from": 95, "to": 118}],
 "rain":         [{"from": 150, "to": 175, "rate_m_per_s": 2.8e-06}],
 "gnss_float":   [{"machine": "dz2", "from": 60, "to": 70}],
 "link_loss":    [{"machine": "dz1", "at": 130, "wall_s": 4.0}],
 "estop":        [{"at": 200, "for_min": 3, "resume_after_min": 1}],
 "crash":        [{"machine": "dz2", "at": 170}]}
```

## Securing the broker

On a real site, anyone who can reach an open broker can publish an order. `dirtlathe broker` writes everything a
Mosquitto broker needs to serve the site encrypted, with a name and password for every client and with access
rules:

```bash
dirtlathe broker job.dirt --host site-server --address 192.168.1.10     # writes the folder broker/
sudo sh broker/install.sh                                          # on the site server
```

| User | May |
| --- | --- |
| `controller` | read and write everything under `dirtlathe/v0/` |
| `supervisor` | read everything; publish the site stop, `resume` and the e-stop |
| `sensors` | publish detections, weather, terrain and the e-stop; read the camera system's and the rain gauge's topics |
| `frigate`, `rtl433` | their own topics only |
| a machine, logged in under its machine name | read its own orders and the site's safety topics; publish its own state |

A machine cannot publish an order, not even to itself, and cannot speak for another machine. Whatever the rules
do not allow is refused.

The folder holds:

| File | What it is | Goes to |
| --- | --- | --- |
| `ca.crt` | the site's certificate authority | every client |
| `clients/<name>.password` | one random password per client | that client only |
| `server.crt`, `server.key`, `passwords`, `acl`, `dirtlathe.conf` | the broker's certificate, the password list (hashed) and the rules | the site server, by `install.sh` |
| `ca.key` | signs broker certificates | nowhere; keep it, and the folder, off the machines and backed up |

- **`--host` and `--address`** are the names and addresses clients will connect to. A client refuses a broker
  whose certificate does not name the address it dialled.
- **Rerun it** after adding a machine to the program, or to renew the broker's certificate (valid 825 days; the
  authority 10 years). The authority and the passwords already handed out are kept, so the other clients go on
  working. Then run `install.sh` again.
- **Where the files go is fixed.** On Ubuntu, Mosquitto is confined by AppArmor to `/etc/mosquitto` (its top
  level, `conf.d/`, `certs/` and `ca_certificates/`) and reports a file anywhere else as "Unable to open config
  file". It reads the key, the passwords and the rules after giving up root, so they must belong to the user
  `mosquitto` and be closed to everyone else. `install.sh` does both, and restarts the service.
- **Nothing is served without TLS afterwards.** The listener on port 8883 replaces the package's default one on
  1883, so Frigate and rtl_433 must use it too (Frigate: `mqtt: port: 8883`, `user: frigate`, `tls_ca_certs`;
  rtl_433: `-F "mqtts://site-server:8883,user=rtl433,pass=…"`).
- **Retained messages survive a restart** of the packaged broker, a pressed e-stop among them.

Every client gets `ca.crt` and its own password file, and connects with `mqtts://`:

```bash
export DIRTLATHE_BROKER_CA=ca.crt DIRTLATHE_BROKER_PASSWORD_FILE=dz1.password
dirtlathe mavlink job.dirt --machine dz1 --vehicle … --broker mqtts://dz1@site-server
```

- The password comes from `DIRTLATHE_BROKER_PASSWORD` or the file named by `DIRTLATHE_BROKER_PASSWORD_FILE`. A password
  in the address is refused, because every user of the computer can read it in the process list.
- `DIRTLATHE_BROKER_USER` names the user when the address does not. `DIRTLATHE_BROKER_CERT` and `DIRTLATHE_BROKER_KEY` add a
  client certificate. Without `DIRTLATHE_BROKER_CA` the system's certificate store is used.
- TLS 1.2 or later, and the broker's certificate and host name are always checked.
- A wrong password or a certificate that does not match is reported in words, not as a timeout.

Tested twice (`tests/test_security.py`): on a Mosquitto started for the test with the installed files, and in CI
on Ubuntu's packaged, AppArmor-confined Mosquitto service after `sudo sh broker/install.sh`. In both a machine
reads only its own orders, an order it tries to publish is not delivered, and a wrong password is refused; on
the packaged service a pressed e-stop is still there after a restart.

## Phones and other devices

`dirtlathe ui --remote [PORT]` serves the one-page console to the site network as well as to this computer, over
HTTPS (default port 8443). It is the same page: import, check, simulate, run, the live map, e-stop, fill deliveries,
schedule files. Nothing is installed on a phone; its browser opens the page and can add it to the home screen.

**Pairing.** Only a paired device is let in. On the site computer's page, *Pair a phone* shows a QR code (and
`dirtlathe ui` prints one when it starts, for a site computer with no screen); the phone's camera opens the link,
and the phone is signed in. A code works once and for ten minutes. Only someone at the site computer can hand out
codes. Each device keeps its own session for a year of not being used; the page lists every paired device and can
remove any of them, which ends its session at once. Sessions are stored as hashes in `<work folder>/.remote/
devices.json`, readable by this user only.

**Encryption.** The certificate is made the first time and kept in `<work folder>/.remote/`, for the address phones
use (`--address`, or this computer's address on the site network). No public authority vouches for it, so the first
time a phone's browser warns; compare the fingerprint it shows with the one `dirtlathe ui` prints and the page
shows, then continue. A certificate the phones already trust can be given with `--cert` and `--key`. With
[Tailscale](https://tailscale.com/) (BSD-3), `tailscale cert <name>` gives one for the computer's Tailscale name,
which also reaches the site from anywhere the phone has a signal:

```bash
tailscale cert site-pc.example.ts.net
dirtlathe ui --remote --address site-pc.example.ts.net \
  --cert site-pc.example.ts.net.crt --key site-pc.example.ts.net.key
```

**What a phone can do.** Everything the page can, e-stop included, with the same safeguards: the second press for
real machines, and the token written into the page on every action. The live map is passed through the console
(`/map/`), so it needs no second port. The e-stop on a phone is a software stop over the network; when the page
cannot reach the site computer it shows a red bar saying that nothing pressed reaches the machines.

| Protection | How |
| --- | --- |
| Eavesdropping, a fake site computer | HTTPS only (TLS 1.2 or newer); the certificate's fingerprint is shown to compare |
| Strangers on the network | every request needs a paired device's session cookie |
| Another web site pressing buttons | the session cookie is `SameSite=Strict`; every action also needs the page's token |
| A stolen device list | only hashes of the sessions are stored |
| A lost phone | *Remove* on the page ends its session at once |
| Guessing | codes and sessions are 128 and 256 random bits; ten failures in a minute shut an address out for the minute |

## 4. Monitor: `dirtlathe monitor`

The dashboard shows:

- the latest survey as measured-minus-design: red is high and needs cutting, blue is low and needs fill;
- an aerial photo of the site underneath, if there is one (below), with the survey colours see-through over it;
- zones by name, stockpiles with what they hold, work windows, deposit windows and people detected;
- machines as arrows showing their heading, coloured by safety state, with a trail of where each has been (the
  last 400 points, kept by the dashboard, so a page opened mid-run sees them too);
- finds in the ground where they were reported: amber when the machines moved them, red when they stopped the
  work; the pointer over one shows the verdict;
- a red banner whenever the work is stopped (`dirtlathe delay`, a find no machine can move), with the cause and
  how to restart;
- tasks, machine link and safety state, rules in force, replans and the event log;
- on a simulated site, the world's ground-truth score, labelled as such.

**The aerial photo.** `--photo FILE` takes a drone orthophoto or any aerial image: a PNG or JPEG with its world
file beside it (`.pgw`, `.jgw`, `.wld`: what OpenDroneMap, QGIS and Pix4D write), or a GeoTIFF (needs the `raster`
extra). It must be north up and in the site's own coordinates, as other site files are. Without `--photo` the
dashboard uses one it finds beside the program, so dropping it into a site on `dirtlathe ui` is enough. The
photo, the survey colours' strength and the trails can be switched from the page.

It uses Server-Sent Events, has no JavaScript dependencies, and nothing leaves the machine.
`dirtlathe monitor job.dirt --replay run.jsonl --html replay.html` builds a self-contained replay page, with
the photo written into it
(`--split` writes `index.html` + `run.json` instead). `--mcap run.mcap` records every Wire message for
Lichtblick or PlotJuggler (see [INTEGRATIONS.md](INTEGRATIONS.md)).

### Session records

Every command writes one small file about itself, `~/.dirtlathe/sessions/<time>_<command>_<process>.session.jsonl`: the
arguments (without passwords), the version, the program's text, every line it printed with the time, results such as a
simulator's report or a timed stop, and how it ended. `DIRTLATHE_SESSIONS=FOLDER` keeps them elsewhere, `off` keeps none.
`dirtlathe learn` gathers and reads them ([FIELD_SETUP.md](FIELD_SETUP.md), "Learn from it").

- **It does not hold up the command.** Printing puts the text on a queue of 10,000 pieces; a thread of its own does all
  that touches the disk. If the disk is full, slow or hung, lines are lost and counted, the command says so when it ends,
  and its end is delayed by 1 s at most.
- **It does not fill the disk.** A session keeps its newest 10 to 20 MB, the folder its newest 500 MB; older records are
  removed. A run gathered with `learn` is a copy in a folder of yours, and is never removed.
- **What it misses:** what a program printed in the last seconds before the computer lost its power, what child programs
  print by themselves (each has its own record if it is dirtlathe), and what was typed wrongly on the command line.
- The files are readable by their user only, because they say where the site is. They are sent nowhere.

## 5. What the end-to-end tests showed

The test files are real design surfaces:

- the Autodesk Land Desktop "subdivision" sample (FG, feet);
- a Civil 3D design model from a Norwegian project ("00201-31B Total topp", metres).

Both come from public GitHub repositories under open licences. **No public file pairs a design with a
matching existing-ground survey** (the subdivision sample's EG sits about 1,000 ft below its FG), so
existing ground was synthesized: the design plus smooth undulation. Results are on the world's true
ground. Everything runs at 300× real time unless noted, with the full fault script above.

| Job | Machines | Faults | Site time | In tolerance (true ground) | Replans |
| --- | --- | --- | --- | --- | --- |
| `examples/pad_north.dirt`, 160 × 100 ft, ±0.1 ft | 2 dozers, roller | all 7 | 240 min | 97.3 % | 18 |
| subdivision lots, 679 yd³ cut, ±0.1 ft | 2 dozers, roller | all 7 (dz2 crashes at 170 min) | 37.4 h | 95.8 % | 5 |
| Total topp, 195 m³ cut, ±3 cm | 2 dozers, roller | all 7 | 279 min | 97.6 % | 2 |
| `pad_north`, physics machines (PyBullet), 30× | 2 dozers, roller | all 7 | 339 min | 97.9 % | 6 |
| `pad_north`, loopback (no broker, deterministic) | 2 dozers, roller | none | 420 min | 97.8 % | 6 |

In every run:

- every fault was handled: the stop rule fired, the GNSS hold applied, the stale-data hold covered the
  lidar outage, the lost pass was withdrawn, compaction paused for rain, all machines stopped on the
  e-stop, and the crashed machine's work moved to the remaining dozer;
- the volume ledger closed to about 1e-11;
- the e-stop reached every machine within about 1 ms of wall time on a local broker (a radio link adds
  its own latency; measure it on site);
- every process exited cleanly, apart from the one that was crashed on purpose (exit code 3).

The completion rule (`in_tolerance` = 95 % of cells as measured) is what ends a job. The cells still
out at the end cluster along the job's edge, where the design ties into existing ground.

### Bugs the end-to-end tests found and fixed

1. **Double-counted passes.** A scan could include a pass whose completion the controller had not yet
   received. Fixed by time-stamped completions and scan reconciliation (above).
2. **Machines reported 1.0 too early.** They reported completion before the earth had actually moved.
   They now report 0.999 until then.
3. **Spoil spread differently from the plan.** Orders gave only a deposit rectangle, so the machine
   spread spoil in a different place from the one planned. Orders now carry per-cell patterns
   (`target.pattern`, `deposit.pattern`).
4. **Roller modelled on too few cells.** The planner modelled the roller compacting only the cells
   ready when it planned the pass. A roller compacts everything it drives over.
5. **Tasks that never closed.** With one dozer left, a task whose `until` already held kept getting
   noise-driven passes and never closed.
6. **Retained state from an earlier run.** A retained "done" status from a previous run ended the next
   one at once. The launcher now clears retained topics.
7. **Lost messages at start-up.** Messages that arrived in the same batch as the clock were dropped,
   including the fault script.
8. **Fault replay.** A lost-radio fault replayed on every reconnect. Person detections flooded the
   broker.
9. **A silent rollover.** In the first physics run a dozer body rolled over and kept crawling
   upside down, and nothing reported it. Rollovers are now detected and reported, the body was made
   much harder to tip, and the controller withdraws a pass whose machine stays unsafe for 30 minutes.
10. **Speed limit for testing.** Above about 600× real time on two cores, wall-clock latency becomes
   many site minutes and planning degrades. The tests use 300×. With `--physics` at 300×, the
   machines' heartbeats went stale and every machine stopped itself, which is the correct fail-safe
   behaviour.

## 6. A long run, restarts and memory

`tools/site_soak.py` runs the example job as on a site (broker, controller, monitor with MCAP recording, world,
probe, one process per machine, the default fault script) and samples every process every two seconds. Slower
is the harder test: messages go out at wall-clock rates, so a run at 6× sends a hundred times as many per site
minute as one at 600×.

```bash
python tools/site_soak.py out/ --speed 6                              # 35 minutes
python tools/site_soak.py out/ --speed 60 --event broker-restart@45   # restart the broker 45 s in
python tools/site_soak.py out/ --speed 60 --event controller-kill@60  # kill -9 the controller, start it again
python tools/site_soak.py out/ --speed 6 --browser                    # and a phone-sized browser on the live map
```

**The whole example, with a phone watching** (`examples/pad_north_full.dirt`: topsoil, earthwork to subgrade, a
storm drain, two stone layers and a riprap apron; 79 minutes at 6×, December 2026). The job finished in 473 site
minutes, every task in order, 408 passes, the volume ledger closed to 2e-11. No process logged a warning or an
error, all exited with code 0, all 56,116 recorded messages were valid. Memory over the second half of the run:
the controller 52 MB, growing 18 kB/min (a cache of work lanes that stops growing once each task has its lanes:
traced with `tracemalloc`, 289 KB over the whole job); the monitor 50 MB, 4 kB/min; each machine 42 MB, 1–3
kB/min; world, probe and broker under 2 kB/min. A phone-sized browser kept the live map open throughout: its
JavaScript heap stayed between 0.9 and 1.7 MB (0.3 kB/min after garbage collection), page elements and event
listeners steady, no page errors. This run found that the simulated world scored the pad against the design,
not under the asphalt laid by others (0 % "in tolerance" against 96.7 % measured); after the fix the same job at
60× scores 98.6 % on the true ground.

**The job** (35 minutes at 6×): finished in 209 site minutes with 6 replans, 97.4 % of the pad in tolerance on
the true ground, soil factors learned as 1.300 and 0.708 (true 1.3 and 0.7), volume ledger closed to 2e-12.
No process logged a warning or an error, all exited with code 0, and all 24,819 recorded messages were valid
against the Wire schema.

**Memory.** No leak was found.

| Process | MB at 2 min | at 10 min | at 35 min | Growth over the last 15 min |
| --- | --- | --- | --- | --- |
| controller (`dirtlathe run`) | 45.7 | 47.7 | 48.0 | 7 kB/min |
| each machine | 40.2–40.3 | 40.3–40.6 | 40.6–40.9 | 2–6 kB/min |
| world, probe, broker | 46.4, 43.5, 7.7 | same | same | under 1 kB/min |
| monitor, recording MCAP | 45.2 | 47.9 | 49.7 | 59 kB/min (the recording's index, see below) |

- **Python-level allocations** were traced in all eight processes over an 18-minute job (`tracemalloc`): flat in
  each, with the number of live objects constant to 0.2 %.
- **The message transport** carried 490,120 messages in 150 s, 27 machine-hours of state: every one delivered,
  memory 37.84 to 37.88 MB, open files constant.
- **The monitor** is flat without `--mcap` (replaying eight jobs' messages into it: 42.3 to 42.5 MB) and
  when serving requests (16,000 requests: 41.5 MB throughout). With `--mcap` it holds the recording's index
  until the file is closed: about 10 MB in the first minutes, then about 1 byte per message (1.5 MB over 1.36
  million messages, a 213 MB file, 35 hours of traffic). Start a new recording each day.
- **The machine processes** were still creeping by a few kB a minute at the end of the 35 minutes, slower than
  at the start. Nothing at Python level grows, and the transport does not. A run of several hours would settle
  whether it levels off completely.
- **A broker outage** used to grow a publishing client without limit, 37 MB to 69 MB in the equivalent of five
  hours. Waiting messages are now capped at 2,000 (41 MB).

**Restarts in the middle of the job.**

| Event | Before the fixes | Now |
| --- | --- | --- |
| Broker stopped for 4 s while a person was near a machine | the job never finished | finished, 214 site minutes, 98.5 % in tolerance |
| Controller stopped and started again | finished in 251 site minutes; the world ignored 56 passes as repeats | killed with `kill -9`, back after 8 s: finished in 220 site minutes, no repeats, 97.8 % in tolerance |

### Bugs this run found and fixed

1. **A machine stayed written off after a reconnect.** The broker reports a dropped machine as
   `connectionBroken`. When the machine reconnected nothing said `online` again, so it never got another
   order. On a real site the first radio drop longer than the keepalive would have cost the machine for the
   rest of the job. Machines now announce themselves on every connect.
2. **A restarted controller reused its order ids.** Machines never execute an id twice, so they reported the
   new orders finished without doing them. Each run of the controller now puts its start time into its ids.
3. **One lost message could hold the site for good.** MQTT does not deliver what is published while a
   subscriber is reconnecting. A lost `clear`, "rain stopped" or e-stop release left the controller waiting
   for ever. Sensors now repeat everything they see every 5 s, `clear` included, and `dirtlathe sense` withdraws
   every stale detection when it starts or reconnects.
4. **Late surveys upset the soil estimates.** A pass that finished after a survey was taken kept its place in
   the plan but lost the fill and rolling it was expected to show. The next survey found its effect with
   nothing expected, and blamed the soil: compaction estimates of 0.50 and 1.00, their limits, in successive
   replans. With surveys arriving two minutes late, replans fell from 12 to 5 and no estimate reached a limit.
5. **The schema did not match the messages.** 405 of 6,116 recorded messages were invalid: the schema listed
   safety states nobody sends, lacked `degraded` and `stopLatencyS`, and had no definition for `status`. The
   end-to-end test now validates every message it sees.
6. **Smaller things.** "Stalled" in the log for things that are not stalls; a replan counted at every survey
   while rain paused the roller; bursts of hundreds of weather messages from the simulated gauge at low
   speeds; log times before the start of a job that read as minus one hour.

Above about 100× the simulation itself gets in the way: a message's delay becomes minutes of site time, the
soil estimates swing and the job takes longer (236 site minutes at 300× against 209 at 6×). Use high speeds
to see a job through quickly and 60× or less to judge it. `simulate-site` now defaults to 60×.

### Limits

- Soil physics is the simulator's simple model: swell, compaction keep, blade error. There is no
  slip, no material flow and no stability modelling.
- The world applies a pass's effect at completion. Real ground changes during the pass.
- Physics machines model motion only. The blade's interaction with soil stays in the world process.
- One probe per site. Lidar occlusion by machines is not modelled.
- People are located only as well as the cameras allow: a detection is a circle, not a point, and cameras
  miss people. `dirtlathe sense` is supervision, not a certified safety function.
- Results are simulation results, not field measurements.
