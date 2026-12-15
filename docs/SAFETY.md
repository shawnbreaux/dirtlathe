# Safety review before the first field test

December 2026, for a stand-on mini track loader with actuators on its levers, steered by RTK GPS through an ArduPilot
autopilot (`dirtlathe mavlink`). This page says what can move the machine, what stops it, how each failure is handled
and what is **not** handled. The checklist to take to the machine is [FIELD_CHECKLIST.md](FIELD_CHECKLIST.md).

**What this is not.** Everything below was tested against a simulated vehicle that speaks MAVLink, not on a machine
and, for the changes of this review, not on ArduPilot's own simulator either. dirtlathe is not a certified safety
system. The stops that count are the ones that cut the engine without any of this software: the button on the
machine and the RC kill.

## What can move the machine

| Path | How | What gates it |
|---|---|---|
| Orders | `dirtlathe run` → order → bridge → mission → HOLD to AUTO (`runtime/mavlink.py`, `pause`) | The bridge's `go` (`runtime/bridge.py`): no stop in force, no latch, good fix, no fault, fresh heartbeat |
| Arming | `Vehicle.arm`, only from `pause(False)` | The same; never after an e-stop |
| `resume` | `dirtlathe resume`, the console's button, or any client allowed to publish it | A person. A rule's own resume never starts a real machine |
| The blade's actuator | `runtime/blade.py` → `implement` → servo output | Moves only while the machine may; frozen while it is stopped |
| `--blade-zero` | Lowers the blade at once when the command is run | **Nothing: stand clear before running it** |
| `dirtlathe conform` | Drives short passes, and sends its own resume | The person who runs it |
| `dirtlathe blade` | Valve boards beside AgOpenGPS, a person aboard | The board's work switch |
| `vda5050`, `nav2`, `opera` | Other vehicles through the same bridge loop | The same `go` |
| The transmitter or a ground station | Straight to the autopilot | The person holding it; the bridge keeps its hands off |
| A stuck or drifting actuator, the autopilot's outputs | No software | The guard sees the movement; the engine kill |

## What stops it

| Stop | Path | Needs |
|---|---|---|
| Stop button on the machine | Wire | Nothing else |
| RC kill | Its own receiver and relay | Nothing else |
| `dirtlathe estop`, the console | Broker → bridge → HOLD, forced disarm, kill relay off; repeated until confirmed | Broker, bridge, autopilot |
| `stop`, a rule, `dirtlathe delay` | Broker → bridge → HOLD, five times a second until confirmed | The same |
| Controller silent | Bridge, 1.5 s after the last heartbeat | Bridge, autopilot |
| Bridge silent | Autopilot failsafe → HOLD, and `kill_watchdog.lua` → relay off, both 1.5 s after its last heartbeat | Autopilot |
| Autopilot dead | Its relay output goes low → relay drops | The wiring |
| Told to stop and still moving | Bridge, 1.5 s after the stop → e-stop and relay off | Good position, bridge, autopilot |
| Fence | Bridge → HOLD; also ArduPilot's own fence → HOLD | Good position |
| A person takes the transmitter | Autopilot changes mode; the bridge stands back | Transmitter |

## Failure by failure

Code is in `dirtlathe/runtime/`. Each "now" has a simulated fault in `tests/test_faults.py`.

| Failure | Before | Now |
|---|---|---|
| RTK fix lost or float | Held, then **went on by itself** when the fix came back | Held within 1 s (`mavlink.fix_ok`), and stays so until a resume (`machine.watch`) |
| Receiver says its error is large | Not looked at | Over 15 cm counts as no fix, where RTK is required |
| Position jumps | **Not handled** | More than the machine can move → stopped (`guard.look`); the receiver and the autopilot over 2 m apart → stopped |
| Position stops coming | **Not handled**: the last one stood for ever | Older than 1 s → stopped (`mavlink.fault`) |
| Controller or broker lost | Stopping *began* at 2 s; **went on by itself** when the link came back | Begins at 1.5 s; the order is dropped; a resume is needed |
| Heartbeats held up on the radio, then delivered | Counted as fresh | Over 1 s late does not count (`guard.Beat`) |
| The computer's clock is set back | **The heartbeat timeout stopped working** for as long as the step | Timeouts use a clock that cannot be set |
| Bridge crashes | HOLD after 4.5 s (3 s, plus a second timeout nobody had counted), engine at 3 s | Both 1.5 s |
| Bridge restarts | **Ready to drive at once**; the old mission went on during the set-up | HOLD is the first command; a resume is needed |
| E-stop or stop during a mission upload | **Waited up to 10 s** | Acted on at once, and the upload is given up |
| A HOLD command is lost | Sent again after 1 s | After 0.2 s |
| Actuator sticks, machine keeps moving | **Not handled** | Engine killed 1.5 s after the stop (`guard`, `vehicleNotStopping`) |
| Actuator dead, machine does not move or turns away | **Not handled** | Stopped after 20 s without movement, or 4 m off its path |
| Blade actuator stuck or at its end (antenna on the blade) | **Not handled** | Stopped after 5 s a quarter foot off grade, or at once on a height jump |
| Blade while the machine is stopped | **Rose by itself**, e-stop included | Stays where it is |
| Out of the work area, into an exclusion zone | ArduPilot's fence only | Also refused in the order, and watched by the bridge |
| The autopilot goes to HOLD by itself (its own failsafe), or somebody holds and disarms it | **The bridge armed it and set AUTO again** within a second or two | Not sent off again until a resume |
| A rule (a person near, say) clears | The machine went on; **an e-stop's latch was lifted too** | Stays stopped until a resume; a rule never touches a person's stop |
| No people sensor at all | The rule about people was silently never true | The site is stopped, and the log says why |
| `dirtlathe run --real-time` | Looked at rules and sent heartbeats **every 15 s** | Four times a second |
| Bad numbers in an order | Passed on: 50 m/s, negative, not a number | Refused; speed never above the machine's `max_speed` |
| Bad numbers in the program | `max_speed -3 mph` and `300 mph` checked | Errors (`checker.SANE`) |
| A parse error in mid run | The program is read once, at the start, so the run goes on; but **`dirtlathe estop` refused to work** | The e-stop needs only the site's name |
| An e-stop the broker never got | Printed `pressed` | Fails: `WAS NOT DELIVERED` |
| A garbled stop or e-stop message | Ignored | Is a stop |
| An unhandled error in the bridge or controller | Held: the bridge holds and drops the relay on its way out (`run_bridge`'s `finally`); a dead controller's heartbeat ends | The same, and it makes sure of the HOLD |
| Memory in long runs | The inbox had no limit | 10,000 messages, stops never dropped. A whole bridge at work for 6 minutes, 180 orders and 60 GPS faults: 69.0 MB throughout, threads and open files constant. A run of hours has not been made |

## How long a stop takes

The 2 s is made of: noticing, telling the autopilot, the actuators bringing the levers back, the tracks coming to rest.
**Software can only vouch for the first two.** Measured on the simulated vehicle, from the fault to the command
reaching it, before this review and after:

| Fault | Before | Now |
|---|---|---|
| A stop is ordered | 0.02 s | 0.02 s |
| Controller silent | 1.98 s | 1.18 s (1.5 s at most) |
| Fix stops coming | 2.07 s | 1.07 s |
| Position stops coming | never | 1.04 s |
| Position jumps 10 m | never | 0.09 s |
| E-stop pressed during a mission upload | not within 9 s | 0.05 s |
| Lever stuck, stop ordered: engine relay off | never | 1.60 s |
| Bridge killed (by ArduPilot's source, not measured) | 4.5 s | 1.5 s |

What is left for the machine is therefore about half a second after a lost link. Whether the
machine can do that is not known until it is measured: see the checklist. If it cannot, lower its `max_speed`.

## Still open

1. **Never run on the real thing.** The new failsafe times (`FS_GCS_TIMEOUT` 1, `FS_TIMEOUT` 0.5) are below the ranges
   ArduPilot's documentation gives. Its source takes them as they are, but nobody has tried. Run the two SITL tests
   in `tests/test_bridges.py` first, then the bench tests.
2. **No sensing of people on the machine.** People are kept safe by the cameras and phones of `dirtlathe sense`, if
   set up, and by the person with the RC kill. Nothing on the machine sees anybody.
3. **A slow position drift** is not seen: an RTK fix on a wrong solution, a base station that was moved, or a wrong
   `--origin` puts the fences in the wrong place with every check content. Check a known mark each time.
4. **With the kill relay absent** (`--kill-relay` not given) a stuck lever cannot be stopped by software.
5. **A blade measured from the machine's body** (`--blade-travel`) works its edge out from the command, so a stuck
   actuator cannot be seen.
6. **Actuators report nothing to dirtlathe.** A wrong position is noticed only by what the machine then does.
7. **The watchdog script** is checked when the bridge starts, not afterwards.
8. **The fence has a margin** for turning: 10 m unless `--fence-margin` says less.
9. **`slow` rules** change the next order, not the one being driven.
10. **`vda5050`, `nav2` and `opera` have weaker checks**: no stuck-lever or off-path check, a VDA 5050 robot may be
    silent for 35 s, and ROS odometry has no fix quality. Not for this test.
11. **An unsecured broker** lets anybody on the network resume the machine. Use `dirtlathe broker`.
