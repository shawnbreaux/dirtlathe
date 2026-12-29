# Field tools

dirtlathe talks to field equipment through files and simple streams, so it works with the tools you already have and does not need anyone's SDK. This page shows what each tool exchanges with dirtlathe and the commands that do it.

## Compatibility

| Tool | What it does on the test site | How dirtlathe connects | Command |
|---|---|---|---|
| **Cat Grade with 3D** (dozers) | Holds the blade to a design surface | dirtlathe writes the next-pass surface as LandXML; load it by USB or VisionLink | `dirtlathe export --to landxml` |
| Trimble, Topcon, Leica machine control | Same | LandXML, as above | `dirtlathe export --to landxml` |
| **OpenGrade3D** | Open-source blade control on a tractor | dirtlathe writes the next-pass surface as an `.agd` design grid | `dirtlathe export --to agd` |
| **AgOpenGPS** | Open-source autosteer | dirtlathe writes a field folder: origin, boundary, exclusion zones, one AB line per work zone, one curve per task that runs `along` a line | `dirtlathe export --to agopengps` |
| **OpenGrade valve boards** (Nano on USB, Teensy on Ethernet) | Move a blade's hydraulic valve | dirtlathe is the grade box: it sends the board how far the edge is from the next-pass surface, and can tune the board by measuring the valve | `dirtlathe blade` |
| **Two-antenna RTK receivers** (Unicore UM982: GGA with `$GNHPR`) | A blade's position, heading and roll, with no board between | dirtlathe reads both sentences and works the roll out from how the antennas are mounted | `dirtlathe blade --gnss … --heading-offset -90` |
| **AgOpenGPS GPS boards** (`$PANDA`, `$PAOGI`) | Position, heading and roll | dirtlathe reads their sentences from serial, TCP or the UDP port they broadcast to | `dirtlathe blade --gnss`, `dirtlathe nmea udp://:9999` |
| **Emlid Reach RS3** (rover) | Truth surveys | dirtlathe reads Emlid Flow CSV exports (All columns, PNEZD, PENZD) | `dirtlathe score`, `--ground survey.csv` |
| Emlid Reach (or any RTK receiver) on a machine | Live position | dirtlathe reads NMEA GGA (file, stdin, TCP or UDP) and emits Wire `state` messages | `dirtlathe nmea` |
| **QField** (phone or tablet) or QGIS | Survey points | dirtlathe reads GeoJSON points | `dirtlathe score`, `--ground points.geojson` |
| **Livox Mid-360** on a mast | Overhead scans | Record with livox_ros_driver2 and save PCD (or LAS); dirtlathe grids each scan as it is written | `dirtlathe terrain --watch`, `--ground scan.pcd` |
| IP cameras with **Frigate** | Sees people on the site; calibrated to the ground, says where each one stands | dirtlathe reads Frigate's MQTT messages | `dirtlathe sense --areas` |
| Phones with **OwnTracks** | Each person's GPS position | dirtlathe reads OwnTracks' MQTT messages | `dirtlathe sense --tags` |
| Wi-Fi access points (**OpenWrt**, others) | Which phones are on the site, and near which access point | dirtlathe reads hostapd's client table, or single signal readings | `dirtlathe sense --tags`, `dirtlathe wifi-fit` |
| **Meshtastic** trackers | A person's position where there is no phone signal | dirtlathe reads the gateway's JSON over MQTT | `dirtlathe sense --tags` |
| **USGS 3DEP**, OpenDroneMap, any DEM | The ground of a field | dirtlathe reads the GeoTIFF | `dirtlathe level`, `--ground dem.tif` |
| **Google Earth**, FSA field boundaries, **farmOS** | The field's boundary, or the line of a swale | dirtlathe reads KML, KMZ, shapefile, GeoJSON | `dirtlathe level --boundary`, `dirtlathe swale --line` |
| Wireless rain gauge with **rtl_433** | Rain rate | dirtlathe reads rtl_433's MQTT events | `dirtlathe sense --rain` |
| **DJI Zenmuse L2** | Drone scans | Process in DJI Terra, export LAS; dirtlathe grids it | `dirtlathe terrain`, `--ground scan.las` |
| Any lidar or photogrammetry tool | Scans | LAS 1.0–1.4 (uncompressed), PCD, or x y z text | same |

### What dirtlathe cannot connect to

These have no public interface that third-party software can use to command the machine, so dirtlathe can only feed them design files:

- **Cat Command** (remote control). It is a closed radio link between Cat's console or station and the machine. dirtlathe cannot send it steering commands. A person at the console can still drive by dirtlathe's plan: see [A rented Cat machine](#a-rented-cat-machine-dirtlathe-measures-and-plans-a-person-drives-from-outside).
- **Teleo** retrofit kits are closed. **Bluelight** kits (rollers and haul trucks) are closed too, but its maker says it will write an integration and an API for a customer. dirtlathe Wire and `dirtlathe conform` are what to hand them.
- **Bobcat** remote control (the radio kit and the MaxControl iPhone app) and the handsets of remote trench rollers. Built to run with nobody aboard, and closed.
- **DJI flight control.** Fly with DJI's own apps; dirtlathe only reads the scans.
- **Livox SDK2 live stream.** dirtlathe reads recordings (PCD/LAS), not the live UDP stream. `dirtlathe terrain --watch` publishes each recording as soon as it is written.
- **Cat VisionLink API.** It carries machine hours, location and fuel (ISO 15143-3), not control. A reader is possible later; it isn't needed for grading.

## Connecting a machine

dirtlathe drives any machine that is open to being driven. There are four ways in, and a test that tells you whether
a machine is through.

| The machine has | Use | What dirtlathe needs from it |
|---|---|---|
| An **ArduPilot** (or other MAVLink) autopilot | `dirtlathe mavlink` | Position, missions, HOLD and AUTO. With `--blade-servo`, one servo output for the blade |
| **ROS 2 with Nav2** | `dirtlathe nav2` | A `navigate_through_poses` action, odometry, a `map` frame |
| A **VDA 5050** interface (factory and yard robots) | `dirtlathe vda5050` | VDA 5050 3.0 over MQTT |
| Its **own controller**, by you or its maker | Speak dirtlathe Wire directly | JSON over MQTT, as [SPEC.md](../SPEC.md) and the JSON Schema define it |

The fourth is the general one. A machine subscribes to its orders, reports its state four times a second, and
obeys the stops. The reference is `dirtlathe/runtime/machine.py`, a few hundred lines.

**Check it before you trust it:**

```
dirtlathe conform site.dirt --machine dz1 --window 20,-5,60,5 --broker mqtts://controller@site-server
```

`dirtlathe conform` plays the controller for that one machine and checks eight promises: it announces itself, reports
well-formed state at least once a second, reports itself ready, works an order and reports it done once, never
runs an order twice, stops within 2 s of a stop and goes on after a resume, stops by itself within 2 s when the
controller falls silent, and stops on the e-stop without restarting when it is released. **The machine drives
short passes across the window, so clear the area**, and run it with no other controller on the broker (a real machine that hears two stops: `twoControllers`). Any
maker can run it against their own machine; passing it is what "works with dirtlathe" means.

### The engine kill, for a machine with nobody aboard

An autopilot's disarm stops its outputs, not the engine, and an actuator that holds a drive lever can hold it
pushed whatever the autopilot does. The last word should be the engine. Wire it so that **anything that fails
stops the engine**: the engine runs only while every link in the chain is holding it on. What the software does about
each failure, and what it cannot do, is in [SAFETY.md](SAFETY.md); the checks to make at the machine are in
[FIELD_CHECKLIST.md](FIELD_CHECKLIST.md).

**The parts.** A relay module with its own driver input and a 12 V coil (for example Pololu's Basic SPDT Relay
Carrier, #2482), a handheld RC kill (for example Pololu's RC Switch with Relay, #2804, on a receiver channel), a
latching normally-closed stop button on the machine (push to stop, pull or twist to release), a 1 A fuse, and a
10 kΩ resistor.

- **Never use an "active-low" relay board** (the common blue boards that switch on when the input is pulled to
  ground). An unplugged or broken signal wire switches those *on*. The relay input here must switch on only when
  the autopilot drives it high, so a broken wire stops the engine. Put the 10 kΩ resistor from the relay's input
  to ground, so a loose wire reads as off.
- The relay's coil runs from the machine's 12 V through the fuse and the stop button's NC contact. Pressing the
  button drops the relay whatever the autopilot is doing.
- **Give the button a second contact that stops the engine directly**, not through the relay: a relay whose contact
  has welded shut no longer drops, and then a button that only works the relay stops nothing. For ground to kill, a
  normally-open contact from the kill wire to ground; for power to run, a normally-closed contact in series with the
  run power.
- Put a diode across the relay's coil if the module has none, and check that the contacts are rated for what they
  switch: a kill wire carries pulses of some hundred volts, a run solenoid some ten amps at the start.
- In ArduPilot the output is a relay: `RELAYn_FUNCTION` 1, `RELAYn_PIN` that output, `RELAYn_DEFAULT` 0 (off at
  power-up) and `RELAYn_INVERTED` 0. `dirtlathe preflight` reads all four.

**Which contact.** Find out first how the engine stops; check it with a meter, engine off.

- **Ground to kill** (most small petrol engines, Briggs & Stratton included: the engine stops when its kill wire
  is grounded). The kill wire goes to engine ground through the relay's **normally-closed** contact, and the RC
  kill's normally-closed contact goes **in parallel** with it, from the same kill wire to ground. Either relay
  dropping grounds the wire and stops the engine. (In series, both would have to drop.) **This one is not fail-safe
  against a broken kill wire or a bad ground**: the engine then runs on whatever the relays do. Take the RC kill's
  wire and the relay's to the engine separately, each with its own ground, and try both before every session.
- **Power to run** (a run solenoid, a powered ignition). The run power goes through the relay's **normally-open**
  contact and the RC kill's normally-open contact **in series**. Either relay dropping opens the circuit.
- **A diesel** runs without any electricity once it is going. It needs a fuel shut-off solenoid that must be powered to
  run, wired as above. One that is powered to *stop* will not do.

Stopping the engine stops a hydrostatic drive, but it is not a parking brake: on a slope the machine may creep, and
raised arms may come down.

**Moving the machine by hand: a key switch, MANUAL and AUTO.** Wired as above, the engine runs only while the bridge
holds the relay on, and the bridge cuts it when the machine moves half a metre unasked. So as it stands the machine
cannot be driven off a trailer or to its place by a person: with the bridge stopped the engine does not run, and with
it running the engine is cut. Fit a key switch with two poles, whose two positions stay where they are put and whose
**key comes out in both**: out in AUTO, nobody can take the autopilot's relay out of the kill; out in MANUAL, nobody
can give the actuators power while a person is at the controls.

- One pole takes the autopilot's relay out of the kill circuit in MANUAL, and nothing else. Ground to kill: in
  series with the relay's normally-closed contact, open in MANUAL. Power to run: across the relay's normally-open
  contact, closed in MANUAL. The stop button's own contact and the RC kill stay in the circuit in both positions.
- The other pole, closed in AUTO, energizes **a relay of its own** that feeds the actuators' controllers (or the valves,
  on a machine worked by valves). In MANUAL, or with a wire off, that relay drops and no control is moved by a computer
  while a person stands on the machine. An actuator without power holds its place: pull its pin to free the lever.
- **So which contacts it needs depends on the engine.** Power to run: one normally open and one normally closed, taking
  MANUAL as the switched position. Ground to kill: two normally closed.
- **A switch like this carries little current.** A common 22 mm one is rated 1.5 A at 24 V DC for a coil or a solenoid
  (AutomationDirect's GCX series), and one stalled actuator takes 7 A (Pololu's LACT6P-12V-20). That is why the actuators have a relay. For
  the run circuit, measure what the solenoid takes as it pulls in and while it holds. If that is over the switch's
  rating, let the key work a relay there too, rated for it, and wired so that without power it is the **AUTO** position.
  A relay or a switch stuck in the MANUAL position is not noticed by anything but part B of the checklist, in AUTO.

**In MANUAL nothing dirtlathe does can stop the engine**, and the software cannot see the key. Turn it only with the
engine off. The person who drives by hand keeps the key; it is back in AUTO, the pins are back in and the person is
off the machine and clear before the bridge is started. The checklist tries both positions. Not tried on a
machine, like the rest of the wiring.

Give the RC kill a receiver of its own (an ExpressLRS PWM receiver, for example RadioMaster's ER4, powered from a
5 V supply off the machine's 12 V), so it shares nothing with the autopilot. Set the kill channel's failsafe value
to the switch's **off** position, so losing the transmitter throws the kill (ExpressLRS goes to failsafe within
1 s). The receiver sends no pulses until the transmitter connects, the RC switch counts no pulses as off after
about 130 ms, and it stays off at power-up until the kill switch is moved to off and back on.

**The watchdog on the autopilot.** The bridge switches the relay on and off, but a bridge that crashes, or a
companion computer that loses power, cannot switch anything off. So the autopilot runs a short script that drops
the relay when the bridge falls silent:

1. Copy `kill_watchdog.lua` from the installed package (the bridge prints its path if it is missing; it is also
   in the repository, `dirtlathe/kill_watchdog.lua`) to `APM/scripts/` on the autopilot's SD card.
2. Set `SCR_ENABLE` to 1 and restart the autopilot.

Route planning round the fences (`OA_TYPE` 2) counts only from a restart of the autopilot, and ArduPilot will not arm
before. The kit's settings files set it; where it was not set, the bridge sets it when it first starts and says
`RESTART THE AUTOPILOT`.

The bridge checks for it: with `--kill-relay` it refuses to start unless the script is running, and it tells the
script which relay to watch (the script's `DLK_RELAY` parameter). The script drops the relay once the bridge has
been silent for `FS_GCS_TIMEOUT` and `FS_TIMEOUT` together (dirtlathe sets 0.5 and 0.3 s), and never later than 0.8 s
whatever they are. It never switches the relay on. **Copy the script again after updating dirtlathe**: it says
twice a second which copy it is and which relay it watches, and the bridge starts with nothing but its own version and
gives the e-stop when the script falls silent for 3 s: without its watchdog the engine does not run.

Then `dirtlathe mavlink ... --kill-relay 0` (0 is RELAY1) and the relay drops, and the engine dies:

- on an e-stop (the bridge sends relay-off again every half second until the autopilot acknowledges it, and ends
  its own heartbeat, so that the watchdog cuts the relay 0.8 s later whatever becomes of the commands);
- when the bridge stops, on Ctrl-C or a normal exit;
- when the bridge crashes, hangs or loses its radio link (the watchdog, after 0.8 s);
- when the watchdog script itself fails (it switches the relay off before it says so), or is not heard for 3 s;
- when the bridge has heard nothing from the autopilot for 3 s, and the machine was driving or had not yet been seen
  to stand (the bridge sends the e-stop: the autopilot may still hear it);
- when the machine is still moving 1.5 s after it was told to stop, at 0.10 m/s (4 inches a second) or faster, or
  has crept 0.5 m from where it came to rest (a stuck actuator, or a lever that does not quite return);
- when it still turns on the spot after it was told to stop, at 5 degrees a second or more (one lever stuck): found
  out about 3 s after the stop;
- when it was told to stop, was not yet seen to stand, and no position has come for 2 s;
- when it moves 0.5 m although nobody has sent it off, also with the autopilot disarmed: **stop the bridge before the
  machine is pushed or towed, and to drive it by its own levers stop the bridge and turn the key to MANUAL** (above),
  or the engine is cut and the bridge has to be started again.
  (With the receiver at less than RTK fixed the position wanders, and it takes more: 0.3 m/s or faster for 1.5 s, and
  2 m);
- when the autopilot loses power, restarts or its output wire breaks;
- when the stop button is pressed or the RC kill is thrown.

**Starting order.** Power the autopilot, start the bridge (the relay clicks on at its first cycle), then start
the engine, then `dirtlathe resume`: the machine drives only after that. After an e-stop or a watchdog trip the relay
stays off. Stop the bridge (Ctrl-C): a second one does not start beside it. If the site e-stop was pressed, release
it (`dirtlathe estop site.dirt --release`): it is kept by the broker, and a bridge that starts while it is pressed
leaves the relay off. Then start the bridge again, then the engine, then a new order, then resume.

**Check on the bench, engine off, with a meter** across the kill wire and ground (or across the run circuit):
the engine would stop with the relay's signal wire unplugged, when the bridge stops, when the bridge is killed
outright (`kill -9`; within 2 s), when the site e-stop is pressed, when the autopilot is unplugged,
when the stop button is pressed, when the RC kill is thrown, and when the transmitter is switched off. Then once
more with the engine running, everyone clear.

### A lidar on the machine

A lidar (or a depth camera) wired to the machine's autopilot is one more reason to stop: for something near the
machine, whoever or whatever it is. Say in the program that the machine has one:

```
machine dz1 { class ctl; max_speed 3 mph; lidar_stop 12 ft; lidar_slow 30 ft }
```

- **Nearer than `lidar_stop`, in any direction it looks, the machine stops** (`lidarObstacle`), and stays stopped until
  the thing has gone **and** a person sends `dirtlathe resume`.
- **From `lidar_slow` in it drives slower, the nearer the slower** (twice `lidar_stop` if you leave it out). It only ever
  lowers the speed an order allows.
- **If the lidar fails or falls silent, the machine stops** (`lidarSilent`). If the autopilot has none set up, the bridge
  does not start.
- **It serves the other machines too.** For a minute, a pass beside a place where a machine's lidar saw something (that is
  not another machine) is ordered at 1 mph, also for machines without a lidar. The way to a stockpile is not covered.
- A lidar that the program does not mention is noticed and told of. It stops nothing.

**It replaces nothing.** Cameras, phones, the RC kill, the button and its holder stay as they are.
[SAFETY.md](SAFETY.md), "Still open", 30, says what it does not see. **It has been tried only on ArduPilot's simulator, with
a lidar played by a test**: no real sensor, and no machine.

**How far.** Both distances count from the lidar, not from the blade or bucket. `lidar_stop` must hold the reach of the
machine beyond the lidar on its farthest side, the distance it takes to stop, and room to spare. `dirtlathe check` warns
when it is less than the stop alone may take.

**Setting it up** on ArduPilot (parameters of Rover 4.7.3):

1. `PRX1_TYPE` for the sensor: 5 RPLidar, 7 and 8 LightWare SF40C and SF45B, 16 LD06, 13 Cygbot D1; 2 for one that a
   companion computer reports over MAVLink (`OBSTACLE_DISTANCE`), which is the way for a depth camera. The serial ones
   also need their port's `SERIALn_PROTOCOL` 11 and baud rate. Restart the autopilot. A SICK TiM571 is read by
   `dirtlathe sicklidar` on the machine's computer, with type 2: [SICK_LIDAR.md](SICK_LIDAR.md) (never tried on a real one).
2. `PRX1_ORIENT` and `PRX1_YAW_CORR` for how it is mounted. Mask the machine's own parts with `PRX1_IGN_ANG1` and
   `PRX1_IGN_WID1` (up to 4): in a masked direction it sees nobody.
3. `RNGFND1_TYPE` must be 0: with a rangefinder as well, ArduPilot does not say when the lidar fails.
4. `dirtlathe preflight` says whether it is there, works and sees far enough. Then walk round the standing machine, engine
   off, and see that it stops for you on every side ([FIELD_CHECKLIST.md](FIELD_CHECKLIST.md), D).

### A blade with nobody aboard

A machine that drives itself has nobody to load a design into its grade control. `dirtlathe mavlink --blade-servo N`
has the bridge hold the blade itself: every cycle it works out where the cutting edge should be (the latest
survey, cut by at most the task's limit, never below design), reads the vehicle's height, and moves one servo
output.

```
# once: blade resting on a mark of known elevation, to measure how far the antenna is above the edge
dirtlathe mavlink site.dirt --machine dz1 --vehicle /dev/ttyACM0 --origin LAT,LON --blade-servo 9 --blade-zero 101.25

dirtlathe mavlink site.dirt --machine dz1 --vehicle /dev/ttyACM0 --origin LAT,LON --broker mqtts://dz1@site-server \
     --blade-servo 9 --blade-height 3.02
```

- **Put an RTK antenna on the blade**, above the cutting edge. The edge is then measured, not worked out, and
  the actuator is stepped until it is within a quarter of an inch. Make it the autopilot's second GPS and pass
  `--blade-gps2`: the first GPS stays on the body and steers, the second gives the blade's height.
- A height older than a second, or from a second GPS without an RTK fix, is treated as no height.
- The actuator must go to a position on command: a servo, or a linear actuator with position feedback and a
  controller that takes a servo pulse. A plain up-down actuator will not do.
- With the antenna on the machine's body, give `--blade-travel` (how far the edge rises over the actuator's
  stroke). The edge is then worked out from the actuator's position, which is only as good as that geometry.
- `--blade-reach` says how far the edge is ahead of the position the vehicle reports (negative for a towed blade).
- The blade is in the ground only inside the order's window, during an order that moves earth, while the machine
  may move. Otherwise, and whenever the height is lost, it is carried fully raised. On a pass along a line it is
  down only within half a tool width of the path, so the drive to the start of a lane cuts nothing.
- One actuator holds the whole edge level. The edge's length is the machine's `blade` in the program, and the
  edge is held at the highest point wanted anywhere under it. So neither end cuts deeper than its own ground
  allows, and an end that hangs over ground outside the job stays on top of that ground. **It cannot shape a
  slope across its own width**: the sides of a swale need a blade that tilts, which `dirtlathe blade` (below) drives
  through a second valve board and `dirtlathe mavlink` does not.
- The servo output can drive a hobby or linear servo directly, or a hydraulic valve through a driver that takes
  a servo pulse.

Tested against a fake ArduPilot over a real broker. It has not moved a real blade yet.

### A grade box beside AgOpenGPS: `dirtlathe blade`

AgOpenGPS steers a tractor; `dirtlathe blade` holds the blade behind it. It needs no controller, no broker and no
survey: one program on the tractor's computer reads an RTK antenna on the blade, works out how far the cutting
edge is above the surface the next pass should leave, and sends that number, in millimetres, to an **OpenGrade
valve board**. The board's firmware moves the valve, and it acts only while its work switch is on, so the
person on the tractor keeps the last word.

```
# 1. once: the cutting edge standing level on ground of known site elevation
dirtlathe blade field.dirt --valve serial:/dev/ttyUSB0 --gnss udp://:9999 --origin LAT,LON --box box.json --zero 101.25

# 2. once per valve: blade in the air near the middle of its travel, work switch on, everyone clear
dirtlathe blade field.dirt --valve serial:/dev/ttyUSB0 --gnss udp://:9999 --origin LAT,LON --box box.json --calibrate lift

# 3. grade, only while AgOpenGPS is steering
dirtlathe blade field.dirt --valve serial:/dev/ttyUSB0 --gnss udp://:9999 --origin LAT,LON --box box.json --with-agopengps
```

**What it talks to.**

| Part | Which | Link |
|---|---|---|
| Valve board | OpenGrade's Nano board (USB) | `--valve serial:PORT` (needs pyserial: `pip install "dirtlathe[serial]"`) |
| Valve board | OpenGrade3D's Teensy board (Ethernet), with the blade's antennas on it | `--valve udp://ADDRESS --gnss board` |
| Blade antenna | Any AgOpenGPS GPS board (`$PANDA`, `$PAOGI`), or any receiver that sends GGA | `--gnss serial:PORT`, `tcp://HOST:PORT`, `udp://:PORT` or `udp://SENDER:PORT` |
| Blade antennas, two | A two-antenna receiver with no board, such as a Unicore UM982: GGA and its own `$GNHPR` | The same links, with `--heading-offset -90` or `90` |
| AgOpenGPS | AgIO's own messages, heard on the network; nothing is sent to it | `--with-agopengps` |

Both valve boards drive one valve section through a motor driver (pulse width and direction), so any 12 V
valve that driver can power will do: proportional, or plain open-and-shut.

**Valves are measured, not looked up.** A valve's standard size (ISO 4401-03, sold as D03, CETOP 3 or NG6;
ISO 4401-05, sold as D05, CETOP 5 or NG10) says how it bolts on and roughly how much oil it can pass. How fast
your blade moves also depends on the cylinder, the pump and the hoses, so no table by valve size can give the
board's settings. `--calibrate` measures them instead. With the blade in the air it pulses the valve up for a
second and down for a second at stronger and stronger duties, watches the antenna, and finds for each
direction the duty at which the blade starts to move and how much speed each further step adds, the valve's
delay, and the antenna's noise. From those it sets the board's eight numbers: least and greatest duty,
deadband (two and a half times the noise, at least 3 mm), and a gain that makes the error die away over twice
the delay. It takes about a minute, stops early once the blade moves 150 mm/s both ways, gives the blade one
pulse back if it has wandered 200 mm, and gives up at 600 mm. It says so if the blade does not move (the work
switch is off, or there is no oil), if it moves the wrong way (the coils are swapped), and if the valve is too
quick for the board to place the blade finely (fit a flow restrictor). An open-and-shut valve is recognised:
the board is set to switch it fully on outside a deadband as wide as the blade coasts.

**The box file** (`--box`) keeps what `--zero` and `--calibrate` measured, as JSON you can read. The settings
in it are sent to the board every time grading starts.

**Several passes with no survey.** The ground starts as the program's `existing` surface. Wherever the edge
passes below the ground as it is known, the ground is now there, so each pass may cut one `max_cut` deeper than
the last, down to the design and never past it. A piece of ground keeps its target until the edge has left it
by more than its own length, so one pass cannot chase its own cut down. **Fill is not followed**: a blade
cannot tell what it spilled, so low ground stays as last known and the edge is carried over it.

**Tilt.** `--tilt-valve` names a second valve board, on the tilt cylinder (`--calibrate tilt` tunes it). It
needs the blade's roll, so two antennas side by side on the blade, and `--mast`, the antenna's true height over
the edge, so that the lean of the mast is taken out of the position. The edge is tilted to the straight line
that best fits the wanted surface under it, at most 0.35 across (19 degrees), and its middle is held just high
enough that neither end cuts deeper than wanted. This is what the sides of a swale need. Two Teensy boards
cannot share a network (the firmware gives every one the same address), so with a Teensy on the lift put a
Nano on the tilt.

**Where the roll comes from.** Three ways, and the first needs no AgOpenGPS board at all:

- **A two-antenna receiver read directly.** A Unicore UM982 sends GGA for its position and `$GNHPR` for the
  line from its first antenna to its second: that line's heading, and how steeply it rises. Set the receiver to
  send both ten times a second. `--heading-offset` says how the antennas are mounted: `-90` with the second
  antenna to the right of the first (looking the way the machine travels), `90` with it to the left. From that
  dirtlathe knows the direction of travel and which way round the roll is. With one antenna behind the other the
  sentence gives a heading but no roll. Only an RTK-fixed attitude is used.
- **An AgOpenGPS two-antenna board**, which sends `$PAOGI` with heading and roll in it.
- **OpenGrade3D's Teensy valve board** (`--gnss board`), which reads the same `$GNHPR` itself.

If `--calibrate tilt` says the blade moves the wrong way, either the valve's coils are swapped or the roll is
read the wrong way round: try the other sign of `--heading-offset` (or `--roll-invert` for a board's roll).

**When it will not cut.**

- No RTK-fixed position from the blade's antenna in the last half second (`--allow-float` accepts RTK float):
  the blade is lifted for a second and a half, then left alone. `--hold-on-loss` leaves it where it is.
- Outside every work zone, or where the task is done: the edge is carried half a foot above the ground.
- With `--with-agopengps`, whenever AgOpenGPS has not said in the last 2 s that it is steering. The status
  line shows the pass AgOpenGPS is on.
- With one antenna, until the tractor has moved 0.2 m: the edge's direction is the direction of travel.
- With a tilt board, whenever the blade's roll is not known: an edge at an unknown slope cannot be placed, so
  the blade is lifted and left alone, and the status line says `no roll`.
- The board's work switch is off, or the board has heard nothing for 0.28 s (Nano); both are the firmware's own.
- Positions arriving on one UDP port from two senders, such as the tractor's GPS board and the blade's: it
  stops and asks for `--gnss udp://SENDER:PORT`.

**Limits.** Tested against a stand-in for each board that follows the published firmware's arithmetic, a
simulated cylinder and valve, and a noisy, late antenna, over real serial and network ports. **It has not
moved a real blade.** Not tested on Windows. The first passes on a real machine should be made in the air,
with `--zero` given an elevation a foot too low.

### Machines, by how open they are

Checked in November 2026. "Open" means outside software can command it without the maker's private agreement.

| Machine | Nobody aboard? | Open to dirtlathe? | Way in |
|---|---|---|---|
| A hydrostatic two-lever machine with an ArduPilot and servos on its levers (the zero-turn mower conversions of the ArduPilot community) | Yes | Yes | `dirtlathe mavlink` |
| **Amiga** robots (farm-ng, now Bonsai Robotics) | Yes | Yes: a published SDK and API | Its SDK or ROS bridge; `dirtlathe nav2` once Nav2 runs on it |
| **AgileX Bunker Pro** tracked chassis | Yes | Yes: CAN protocol, open-source ROS 2 driver | `dirtlathe nav2` |
| OPERA machines (PWRI, Japan) | Yes | Yes | `dirtlathe opera` |
| Cat soil compactor with a **Bluelight** kit | Yes | On request: its maker says it will write an integration and an API | Their API to dirtlathe Wire |
| Dozers with the **Polymath Robotics** and Hard-Line kit | Yes | A commercial SDK and API | Their API to dirtlathe Wire |
| **Bobcat** loaders with the Radio Remote Control kit or MaxControl | Yes | No: a closed radio link and an iPhone app | None |
| **Cat Command**, **Teleo** | Yes | No | None |
| Remote trench rollers (Wacker Neuson RTLx-SC3, Bomag BMP 8500) | Yes | No: an infrared or radio handset | None |
| Any machine with **Cat Grade with 3D** | No: a person steers | Files only | `dirtlathe export --to landxml` |

No rental yard offers a machine in the first four rows. The machines that can be rented and run with nobody
aboard are closed, except where a kit maker opens an API.

### A rented Cat machine: dirtlathe measures and plans, a person drives from outside

Do not fit anything to a rented machine, or plan for it to drive itself, without the owner's written consent. Rental
agreements commonly forbid changes, and use against the maker's manual can end the damage cover. An owner may agree to
outside controls; [MACHINES.md](MACHINES.md#renting-one) lists what to settle first. A rented Cat is not a candidate for
that here: Cat's own remote control, Cat Command, is closed (above). What can be done with one, with nobody in the seat:

| Part | What does it | Who |
|---|---|---|
| Driving | **Cat Command** line-of-sight console, worn on a harness, within sight of the machine | A person, outside the machine |
| The blade's height | **Cat Grade with 3D**, on the dozers that have it, holding the next-pass surface dirtlathe writes | The machine |
| Where the machine is | An RTK receiver in a box with magnet feet on the roof, nothing wired into the machine | dirtlathe (`dirtlathe nmea`) |
| What the ground is | Mast lidar or a walked rover, between passes | dirtlathe (`dirtlathe terrain --watch`) |
| Where to cut and fill next | The operator's guide on a phone strapped beside the console | dirtlathe (`/guide`) |
| People on the site | Cameras, tags, Wi-Fi | dirtlathe (`dirtlathe sense`), shown as a red alarm on the guide |
| Stopping | The console's own stop, and Cat's optional A-Stop for people on the ground | The machine |

**What to ask the rental yard for.** Ask for a D3-series skid steer or compact track loader that is
**Command-ready** (a dealer-installed field kit makes one so), with the line-of-sight console, or a small dozer
with Cat Command for Dozing and Cat Grade with 3D. Ask, in writing, whether a magnet-mount receiver on the roof
is allowed. If neither Command machine is in the fleet, dirtlathe still measures and plans, and a person in the
seat drives by the same phone page; that is not autonomy, and the docs do not call it that.

**Setting up, once per rental.**

```
# the site computer: the monitor (it serves the guide) on the console's map port, the console for phones,
# and the scans as they come in
dirtlathe monitor site.dirt --broker mqtts://monitor@site-server --port 8091
dirtlathe ui --remote
dirtlathe terrain site.dirt --watch scans/ --broker mqtts://probe@site-server --world-origin E,N

# the receiver on the rented machine, streaming over Wi-Fi to the site computer
dirtlathe nmea site.dirt tcp://receiver:2101 --machine cat1 --origin LAT,LON --broker mqtts://cat1@site-server

# a dozer with Cat Grade with 3D: the next pass, loaded by USB stick or VisionLink
dirtlathe export site.dirt --to landxml -o next.xml --ground scans/latest.las --world-origin E,N
```

Pair the phone with the console (its QR code), then open `https://SITE-COMPUTER:8443/map/guide?machine=cat1`.
The console passes the page through from the monitor, so the phone gets it with the console's sign-in and
encryption; the monitor itself listens on the site computer only. While a run is going the console also links
to it as **Operator's guide**, under the live map.

**What the guide shows.** One machine, its front up. In large type the ground under it: CUT, FILL or ON GRADE,
with the amount. Beneath that, the nearest ground still to cut and still to fill, as a distance and a direction
from the machine ("23 ft ahead-left"). Full-width alarms, with a beep and a buzz once each is new: a person in
the work area (with how far and which way), the site e-stop, a position that has stopped coming for 3 seconds,
a receiver without an RTK fix, and a lost link to the site. A position or a link that is lost blanks the
readings rather than show old ones. The page keeps the phone's screen on where the browser allows it.

**What it does not do.** dirtlathe cannot stop the rented machine; the person at the console does, and the
guide tells them when. It reads the ground from the last survey, so a reading is as old as the survey, which the
page shows. Its readings are of the ground, not of the blade: on a Cat Grade machine the blade is the machine's
business.

## Placing the site on the earth

dirtlathe programs use site-local coordinates. Every field command takes the same options to tie them to real coordinates:

| Option | Meaning |
|---|---|
| `--origin LAT,LON` | WGS84 position of site point (0, 0). Needed for AgOpenGPS, OpenGrade3D and NMEA. |
| `--world-origin E,N` | Projected easting and northing of site point (0, 0), e.g. UTM 16N or Alabama East State Plane. Needed for LAS/PCD clouds and projected survey exports. |
| `--world-units m\|ft\|usft` | Units of projected coordinates and heights in files. State Plane in Alabama is often US survey feet. |
| `--rotation DEG` | Bearing of the site's +y axis, degrees clockwise from north. |
| `--dz VALUE` | Site units added to incoming heights (a datum or benchmark correction). |

Set the RTK base over a control point, survey site (0, 0) and one point along the site's +y axis, and you have all of these.

Latitude and longitude use the same local tangent plane as AgOpenGPS, so an AgOpenGPS field whose origin is site (0, 0) lines up with the site grid exactly. Over a 20-acre site the plane is accurate to well under a millimetre.

**Heights must share one vertical datum.** Cat Grade, OpenGrade3D and the Reach all compare blade height with the design. Use the same datum (for example NAVD88 through the receiver's geoid model) for the design, the scans and the receivers, or correct with `--dz`.

## The closed loop with a grade-control system

A grade-control system holds the blade to whatever surface it has loaded. dirtlathe closes the loop around it by computing what the *next* pass should leave, from the latest measured ground:

```
dirtlathe export site.dirt --to landxml -o next.xml --ground scan.las --world-origin 600000,3812000
```

For every cell in a cut, fill or finish zone: in tolerance → design; too high → cut toward design by at most `max_cut` (0.5 ft if no task sets it); too low → build up by at most one `lift` (8 in if none). Exclusion zones and their buffers get no surface at all, so the machine has nothing to grade there. The command prints the cut and fill volumes and `done: True` once every cell is in tolerance.

Each cycle:

1. Scan (mast lidar) or survey (rover).
2. `dirtlathe export ... --ground <scan>` writes the next-pass surface.
3. Load it into the machine (USB stick for Cat Grade, file open in OpenGrade3D).
4. Grade one pass over the zone.
5. Repeat until `done: True`, then `dirtlathe score` with an independent rover survey.

On a Cat machine, LandXML must be in the same projected coordinate system as the machine's site calibration: pass `--world-origin` (and `--rotation`) and the file is written in those coordinates.

## People on foot

Cameras see people without knowing who they are. Phones know who they are without knowing well where. `dirtlathe sense`
takes both and reports every person as a circle the machines keep clear of.

```
dirtlathe sense site.dirt --areas cameras.json --tags people.json --origin LAT,LON --broker mqtts://sensors@site-server
```

### What a person carries: the tags file

```json
{"people": {"sam": {"owntracks": "trackers/sam", "wifi": "a4:83:e7:12:34:56", "meshtastic": "!a1b2c3d4"},
            "ana": {"wifi": "a4:83:e7:00:00:02"}},
 "wifi": {"aps": {"barn": {"x": 0, "y": 0, "bssid": "74:ac:b9:00:11:22"},
                  "well": {"x": 400, "y": 0},
                  "dz1-ap": {"machine": "dz1"}},
          "rssi_1m": -40, "exponent": 2.7, "sigma_db": 6},
 "sightings": {"everyone_tagged": true, "watch": {"mast": 10}, "fixtures": [{"x": 300, "y": 300, "r": 4}]}}
```

| Source | What it needs | What it gives |
|---|---|---|
| **OwnTracks** (phone app, Android and iPhone) | MQTT mode, the site broker, user `trackers`. The phone then publishes to `owntracks/trackers/<device>` | The phone's GPS position and its accuracy: usually a circle of 5 to 15 m |
| **Wi-Fi signal strength** | Each access point reports the clients it hears to `wifi/<ap>`. No app on the phone | A distance from each access point, roughly. See below for how roughly |
| **Meshtastic** tracker | A gateway node with MQTT and JSON output switched on | The tracker's GPS position, where there is no phone signal |

A person is the tightest circle any source gives, grown by walking pace (2.5 m/s, `speed_m_s`) for every second
since the fix. A phone that goes quiet on the site therefore becomes a circle that grows until the machines stop.

- **Access points.** On OpenWrt, send hostapd's own client table as it is:
  `while sleep 2; do ubus call hostapd.phy0-ap0 get_clients | mosquitto_pub -s -t wifi/barn …; done`.
  Any other access point or controller (UniFi's Network application lists each client's signal and access point)
  can publish single observations instead: `{"mac": "a4:83:e7:12:34:56", "rssi": -61}`, or a measured Wi-Fi RTT
  range as `{"mac": …, "range_m": 12.4, "std_m": 1.0}`. The UniFi route is not tested here.
- **An access point on a machine** (`{"machine": "dz1"}`) is a proximity sensor: its place is wherever that
  machine reports itself, and a strong signal there means a person is near that machine.
- **Phones use a private Wi-Fi address** for each network. Read it in the phone's Wi-Fi settings for the site's
  network, and set it to fixed, not rotating.
- **Leave machine operators out of the file.** An operator's phone is a person a few feet from a machine, and the
  proximity rule would stop that machine.

### How precise Wi-Fi is, and is not

Signal strength is a poor ruler. With the default model and three access points 120 m apart, the circle that
holds the phone 99 % of the time has a median radius of about 170 m: it says the phone is on the site, not where.
It is tight only near an access point (about 18 m at 5 m), which is why one on a machine is useful.

The default model is also only a guess about your site. On a simulated site where the signal carries farther than
the default assumes, the default's circles held the phone 8 % of the time. So measure it:

```
dirtlathe wifi-fit walk.csv          # distance_m,rssi_dbm from a walk away from an access point
```

or let it be learnt. Whenever a person's place is known to within 10 m from another source (a phone's GPS, or a
person pinned to a sighting) while an access point hears the phone, that is a sample. After 40 samples the model
is refitted, and again at every 20 more (`"wifi": {"learn": false}` switches this off). In the tests the learnt
model's circles hold the phone 99 % of the time on a site the default gets badly wrong, and are half the size on a
site with steady signal. A learnt model is not trusted outside the distances it was taught at.

### Putting phones together with lidar and cameras

The precise sensors report *sightings*: where a person-sized thing stands, without a name.

| Sighting source | Precision | Set up |
|---|---|---|
| **A camera calibrated to the ground** | About a foot near the camera, a few feet across a pad | Add `"ground": [[px, py, x, y], …]` to the camera in the areas file: four or more ground marks, each as its pixel in Frigate's detect picture and its site coordinates. Flat ground only |
| **A lidar scan** | The site grid's cell | `dirtlathe terrain … --ground-filter --objects` publishes the person-sized things in every scan (0.8 to 2.4 m tall, no wider than 1.5 m) |
| **Anything else** (a drone's detector) | Its own | Publish `{"t": seconds, "people": [{"x", "y", "r"}], "objects": […]}` to `sightings/<name>`, in site units, or `{"lat", "lon", "acc"}` with the accuracy in metres. Each message is the whole picture: what is not in it is gone |

Every sighting is reported as a small keep-out circle of its own (`sense/seen/1` … `sense/seen/12`), whatever
else is known. What happens to the phones' wide circles depends on one site rule.

**`"everyone_tagged": true`: everyone on foot carries a listed phone or tracker.** Then the two are matched:

- a person whose circle holds exactly one sighting is that sighting. The detection `sense/tag/sam` moves to where
  the camera or lidar sees sam, a few feet wide;
- a person whose circle holds several is one of them, and is not reported separately;
- a person whose circle holds none keeps the wide circle. A phone is heard and nobody is seen where it could be:
  someone is behind a machine or in a blind spot;
- when more phones are heard in a place than things are seen there, everyone concerned keeps the wide circle,
  because nobody can say which of them is the one not seen.

One person seen by both a camera and a lidar counts once. In 3,000 random test sites with hidden people, double
sightings and posts, no person was ever left outside every reported circle.

**Without that rule** (the default) nothing a phone says is narrowed by a sighting, because a visitor who is seen
could stand in for a worker who is not. Phones and sightings are reported side by side.

Three more things to know:

- **A lidar sees shapes, not people.** A shape counts toward the head count only if it has moved in the last
  10 minutes (`fixture_s`), so a post or a barrel never accounts for a phone. It is still a keep-out. List the
  shapes that belong to the site under `fixtures` and they are not reported at all.
- **A source the site relies on** goes under `watch` with the seconds it may be silent. Longer than that, and the
  whole site is `unknown`, as with a dead camera.
- **A person leaning on a machine** is part of the machine to a lidar. The access point on the machine is what
  covers that case.

All of this is supervision, not a safety function. A phone can be left in the truck, a camera can be blinded by
dust. The e-stop and each machine's own protective devices stay in charge.

## A field with no design: `dirtlathe level`

`dirtlathe plan` starts from an engineer's grading model. A farm field usually has none. `dirtlathe level` writes the design
from the ground itself: one plane, with enough fall to drain and the cuts paying for the fills.

```
dirtlathe level dem.tif --boundary north_field.kml -o north.dirt --min-slope 0.1 --max-slope 0.3 --edge "20 ft"
dirtlathe level survey.xml -o pad.dirt --fall 135 --cross-slope 0.1 --compaction      # a building pad, rolled
```

| Input | Where it comes from |
|---|---|
| Ground as a **GeoTIFF** | USGS 3DEP elevation (free; 1 m tiles are in UTM metres), an OpenDroneMap terrain model from your own drone, any GIS |
| Ground as **LandXML** | A surveyor, or `dirtlathe terrain --landxml` from your own scan |
| Boundary as **KML or KMZ** | Trace the field in Google Earth and save it |
| Boundary as a **shapefile** | FSA common land units, farm management software. Needs `pip install pyshp` |
| Boundary as **GeoJSON** | QGIS, a farmOS export |

What it does:

1. fits a plane to the ground inside the boundary by least squares, which is the plane that moves the least earth;
2. brings its grade within `--min-slope` and `--max-slope` (percent). With `--fall` (a bearing, degrees clockwise
   from north) the main grade runs that way and `--cross-slope` limits the grade across it;
3. raises or lowers the plane until cut is `--cut-fill` times fill (1.3 by default), because soil spread in a fill
   ends up denser than it lay in the ground. **Ask your NRCS office what ratio they use for your soil**;
4. with `--edge`, blends the plane into the ground over that width, so the field does not end in a bank;
5. writes the design (and, from a raster, the ground) as LandXML next to the program, and the program itself.

The summary gives the deepest cut. **Compare it with the depth of your topsoil** before any work: where the cut
goes through it, raise the slope limits or level the field in two benches.

- Cropland is not rolled: the program has no compaction task, and rain holds all work. `--compaction` puts the
  roller back for a pad or a yard.
- A fleet without dozers works. Give `--fleet` a scraper and a land plane (`class grader`) and the tasks go to
  whatever machines can cut, spread and finish.
- Boundaries in latitude and longitude are placed on the ground file by its coordinate system. A ground file in
  degrees is worked in the UTM zone it lies in. A raster whose heights are in a different unit from its map
  needs `--height-unit`.
- The design reaches to within one grid cell of the boundary.

## A swale along a line: `dirtlathe swale`

A swale carries water off a field. `dirtlathe swale` designs one from the ground and a line drawn where the water
should go, and writes a program whose passes follow that line.

```
dirtlathe swale dem.tif --line swale.kml -o swale.dirt --bottom "4 ft" --depth "1 ft" --side-slope 4 --grade 0.5
dirtlathe swale survey.xml --along "40,60 150,100 260,90" -o swale.dirt --flow forward
```

The line is a path drawn in Google Earth (KML, KMZ), a GeoJSON LineString, a shapefile polyline, or points
typed on the command line. What it does:

1. finds the bottom: the highest line along the centreline that is at least `--depth` below the ground
   everywhere and falls at least `--grade` percent the whole way. Water never stands in it, and no line that
   drains moves less earth. Water runs the way that needs less digging, or the way `--flow` says;
2. shapes the channel: a flat bottom `--bottom` wide, sides rising one unit for every `--side-slope` units
   out, rounded ends. The design is the lower of that and the ground: a swale is cut, never filled;
3. widens the strip it works on until the sides have met the ground, as they must on a hillside;
4. writes the design (and, from a raster, the ground) as LandXML next to the program, and the program itself.

The program's cut and finishing tasks carry `along [...]`, the centreline. Each pass is then a lane: the
centreline, or the centreline moved a whole number of tool widths to one side, one push long. A machine works
its way along the swale and comes back along it in the other direction. The line says where to drive. The
measured ground still says how deep each pass cuts and when the swale is done.

- **Check the outlet.** The summary gives how far below the ground the swale ends. Water leaves only if the
  ground beyond is lower: a ditch, a pond, a slope.
- **The sides need a blade that tilts**, or a machine whose own grade control takes the surface (`dirtlathe export
  --to landxml`). A level blade on one actuator cuts the flat bottom.
- The summary gives the grade of the bottom. Where it is steep the water will cut the channel deeper: ask your
  NRCS office what your soil carries bare and under grass.
- The site grid must show the channel: at least two cells across the bottom or one side. A long swale drawn
  diagonally needs many cells; the message says how many (`--max-cells`), or design it in shorter pieces.
- `along` works on any cut or finish task, not only on a swale: give it the line of a ditch, a road's edge, a
  terrace.

For AgOpenGPS, `dirtlathe export --to agopengps` writes the line as a curve track. AgOpenGPS lays its passes one
implement width apart on both sides of a curve, which are the lanes dirtlathe plans for a tool of that width.

## Commands

```
# Mast scan to the site grid; also as a Wire terrain message and an as-built surface
dirtlathe terrain site.dirt scan.pcd --world-origin E,N --wire terrain.jsonl --landxml asbuilt.xml

# The same for every scan that appears in a folder, sent to the running controller, with the people in it
dirtlathe terrain site.dirt scans/ --watch --ground-filter --objects --broker mqtts://sensors@site-server

# Next-pass surface for Cat Grade 3D (projected LandXML)
dirtlathe export site.dirt --to landxml -o next.xml --ground scan.las --world-origin E,N --world-units usft

# Design (not next-pass) surface, site coordinates
dirtlathe export site.dirt --to landxml --surface design -o design.xml

# Next-pass design grid for OpenGrade3D, master benchmark at site (0, 0)
dirtlathe export site.dirt --to agd -o next.agd --ground scan.las --origin LAT,LON --world-origin E,N

# AgOpenGPS field folder: copy it into AgOpenGPS's Fields directory
dirtlathe export site.dirt --to agopengps -o Fields/pad_north --origin LAT,LON

# Score a rover survey against the design inside a zone (bootstrap 95 % interval)
dirtlathe score site.dirt rover.csv --zone pad --world-origin E,N

# Live machine position from a Reach streaming NMEA over TCP
nc reach.local 9001 | dirtlathe nmea site.dirt --machine dz1 --origin LAT,LON

# The same from an AgOpenGPS GPS board, which broadcasts $PANDA or $PAOGI to UDP port 9999
dirtlathe nmea site.dirt udp://:9999 --machine tr1 --origin LAT,LON --broker mqtts://tr1@site-server

# A grade box beside AgOpenGPS (zero and calibrate first; see "A grade box beside AgOpenGPS")
dirtlathe blade field.dirt --valve serial:/dev/ttyUSB0 --gnss udp://:9999 --origin LAT,LON --box box.json --with-agopengps
```

Reading and gridding stream in chunks of 250,000 points, so memory stays near 25 MB however large the scan is (measured on 5 million points; the test suite checks 3 million). Gridding runs at roughly 20 million points a second on a laptop.

## File formats

Formats were taken from each tool's own source code, and the tests parse dirtlathe's output with line-for-line restatements of those parsers:

- **AgOpenGPS** (`github.com/agopengps-official/AgOpenGPS`): `Field.txt` (`StartFix` origin), `Boundary.txt` (outer ring, then exclusion zones as inner rings; easting, northing, heading in radians), `TrackLines.txt` (AB tracks, mode 2; curve tracks, mode 4, written as AgOpenGPS writes a curve drawn on its own map: points at most a metre apart, a straight tail of 99 one-metre points at each end, each point's heading from its two neighbours).
- **OpenGrade3D** (`github.com/Pat-I/OpenGrade3D`): `.agd` rows `lat,lon,existing,proposed,cutfill,code` with codes `MB` (master benchmark), `2PER` (perimeter) and `3GRD` (grid). Heights are metres. `cutfill` is proposed minus existing (positive = fill); OpenGrade3D steers on the proposed height. A blank proposed height means "no design here". The grid is thinned to about 1 m spacing, as OpenGrade3D recommends.
- **LandXML 1.2** TIN surfaces, which Cat VisionLink lists among its accepted design files alongside Trimble formats.
- **Emlid Flow** CSV: columns found by name (`Easting`, `Northing`, `Elevation`, `Latitude`, `Longitude`, and a solution-status column if present; only FIX rows are kept). Headerless PNEZD and PENZD also work.
- **`$GNHPR`** (`dirtlathe blade` only): time, heading, pitch, roll, quality, satellites, age, station. Heading and pitch are those of the line from the receiver's first antenna to its second; the roll field is not read, because two antennas cannot measure it.
- **NMEA GGA**, and the `$PANDA` and `$PAOGI` sentences of AgOpenGPS GPS boards: checksums are verified. Anything but an RTK fixed solution is reported in the Wire state as `degraded` with a `gnssQuality` error, so a controller holds the machine instead of trusting the position. The state carries a `gnss` object with what the receiver said about its fix; a field the receiver left empty is `null`.
- **AgOpenGPS family messages** (`dirtlathe/aog.py`): the network frame `0x80 0x81 source pgn length data crc`; an OpenGrade valve board is sent a *cut value*, 100 on grade and one step per millimetre the edge is too high (to 199) or too low (to 1), and eight settings (gain up and down, least and greatest duty up and down, damping, deadband).
