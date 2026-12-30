# Safety review before the first field test

December 2026, for a stand-on mini track loader with actuators on its levers, steered by RTK GPS through an ArduPilot
autopilot (`dirtlathe mavlink`). This page says what can move the machine, what stops it, how each failure is handled
and what is **not** handled. The checklist to take to the machine is [FIELD_CHECKLIST.md](FIELD_CHECKLIST.md).

**What this is not.** Everything below was tested on ArduPilot Rover 4.7.3 itself, running in its own simulator, and
against a stand-in vehicle. **Nothing has run on a machine.** The simulator has no real GPS, levers, hydraulics or
ground. dirtlathe is not a certified safety system. The stops that count are the ones that cut the engine without any
of this software: the button on the machine and the RC kill.

**Second review.** A second reviewer (Gemini) read the code after the first review and found eight things, one of them
critical: a machine creeping at 0.10 to 0.15 m/s after a stop was never stopped the hard way. All eight were checked
against the code, all eight held, and all are fixed. A look at those fixes found a few more (the watchdog's clock, the
e-stop at the start, time stamps that are no time), fixed too. They are in "Failure by failure" below, marked *(second
review)*, each with a test that fails on the code as it was.

**A list of faults, 30 December.** Another AI model read the code and named faults; each was then checked against the code
as it stood. Seventeen that could matter on a site held, most of them ways to miss a person or a stop, with some smaller
ones. All are fixed, and marked *(fault list, 30 Dec)* below. **0.0.24 has the fixes. All
but the faults of `drive_controls.lua` and `dirtlathe sicklidar`, which no release had before it, are in 0.0.23 and older:
do not use those on a machine.**

## What can move the machine

| Path | How | What gates it |
|---|---|---|
| Orders | `dirtlathe run` → order → bridge → mission → HOLD to AUTO (`runtime/mavlink.py`, `pause`) | The bridge's `go` (`runtime/bridge.py`): no stop in force, no latch, good fix, no fault, fresh heartbeat |
| Arming | `Vehicle.arm`, only from `pause(False)` | The same; never after an e-stop |
| `resume` | `dirtlathe resume`, the console's button, or any client allowed to publish it | A person. A rule's own resume never starts a real machine. A real machine takes one only if it says when it was given, that was at most 3 s ago by the machine's clock, and the broker had not kept it from earlier |
| The blade's actuator | `runtime/blade.py` → `implement` → servo output | Moves only while the machine may; frozen while it is stopped |
| `--blade-zero` | Lowers the blade at once when the command is run | **Nothing: stand clear before running it** |
| `dirtlathe conform` | Drives short passes, and sends its own resume | The person who runs it |
| `dirtlathe drive` | One straight line, for the first movement. It stops the machine first and never sends a resume | A person's resume: **it then sets off at once** |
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
| Controller silent | Bridge, 0.8 s after the last heartbeat | Bridge, autopilot |
| Bridge silent | Autopilot failsafe → HOLD, and `kill_watchdog.lua` → relay off, both 0.8 s after its last heartbeat | Autopilot |
| Autopilot dead | Its relay output goes low → relay drops | The wiring |
| A second controller on the broker (`drive`, `run` or `conform` left open in another window) | Bridge → HOLD as soon as it is heard (`twoControllers`). A resume does nothing until only one is left, 1.6 s after the other was last heard | Bridge, autopilot |
| Vehicle not heard from while it drives or is stopping | Bridge, 3 s after its last heartbeat → e-stop and relay off (the vehicle may still hear) | Bridge, autopilot's receiving side |
| Fewer than 3 positions a second from the vehicle | Bridge → HOLD within 3 s (`vehiclePositionSeldom`). The checks need them; ten a second are asked for | Bridge, autopilot |
| Told to stop and still moving | Bridge, 1.5 s after the stop, at 0.10 m/s or faster → e-stop and relay off. Slower than that, once it has drifted 0.5 m from where it stood | Good position, bridge, autopilot |
| The watchdog script silent, another copy or on another relay | Bridge → HOLD, 3 s after the script last said that it watches the relay (counted from when it said so, not from when that arrived), or at once when it says something else. With the script silent, the relay on and the vehicle itself still heard, the bridge also gives the e-stop and the relay goes off (`THE ENGINE'S WATCHDOG IS NOT HEARD`): the script was all that would stop the engine if the bridge crashed next. (A script that fails in its own protected calls cuts the engine itself, before it falls silent; one that ArduPilot takes away, out of memory for one, cuts nothing.) At the start the relay stays off until the script is heard | Bridge, autopilot |
| Told to stop (or stopped by losing its position), not yet seen to stand, and no position for 2 s | Bridge → e-stop and relay off (`NO POSITION`). One that stood when the position went keeps its engine | Bridge, autopilot |
| The machine leans further than its `max_slope` (25 % if the program does not say) for 0.3 s | Bridge → HOLD (`vehicleTilted`). The engine stays on, because a machine on a slope may need its hydraulics | The autopilot's attitude, bridge |
| The machine leans past 100 % (45 degrees) for 0.3 s | Bridge → e-stop and relay off (`vehicleRolledOver`) | The same, and the relay |
| The autopilot's attitude does not come for 1 s | Bridge → HOLD (`vehicleTiltUnknown`) | Bridge, autopilot |
| Something nearer than `lidar_stop` to the machine's lidar, for a machine that declares one | Bridge → HOLD, told five times a second how far things are (`lidarObstacle`). A person's resume does nothing while it is still there | Lidar, autopilot, bridge |
| A declared lidar failed, or not heard to be working for 1 s, or it cannot see as far as `lidar_stop` | Bridge → HOLD (`lidarSilent`, `lidarRangeShort`) | Bridge, autopilot |
| Fence | Bridge → HOLD; also ArduPilot's own fence → HOLD | Good position |
| A person takes the transmitter | Autopilot changes mode; the bridge stands back | Transmitter |

## Failure by failure

Code is in `dirtlathe/runtime/`. Each "now" has a simulated fault in `tests/test_faults.py`.

| Failure | Before | Now |
|---|---|---|
| RTK fix lost or float | Held, then **went on by itself** when the fix came back | Held within 1 s (`mavlink.fix_ok`), and stays so until a resume (`machine.watch`) |
| Receiver says its error is large | Not looked at | Over 15 cm counts as no fix, where RTK is required |
| Position jumps | **Not handled** | More than the machine can move → stopped (`guard.look`); the receiver and the autopilot over 2 m apart, or the autopilot itself doubts its position → stopped |
| Speed limit after a stop and resume | **Forgotten**: the machine drove at ArduPilot's default speed | Given again while it drives; the default is the machine's `max_speed`; a third faster than that → stopped |
| The machine lost or dropped its order, and the message saying so was lost | The controller waited for ever | Given up after 10 s, and planned again |
| Position stops coming | **Not handled**: the last one stood for ever | Older than 1 s → stopped (`mavlink.fault`) |
| Controller or broker lost | Stopping *began* at 2 s; **went on by itself** when the link came back | Begins at 0.8 s; the order is dropped; a resume is needed |
| Heartbeats held up on the radio, then delivered | Counted as fresh | Over half a second late does not count (`guard.Beat`) |
| The computer's clock is set back | **The heartbeat timeout stopped working** for as long as the step | The machines' timeouts use a clock that cannot be set. `dirtlathe sense` did not until the second review (below) |
| Bridge crashes | HOLD after 4.5 s (3 s, plus a second timeout nobody had counted), engine at 3 s | Both 0.8 s |
| Bridge restarts | **Ready to drive at once**; the old mission went on during the set-up | HOLD is the first command; a resume is needed |
| E-stop or stop during a mission upload | **Waited up to 10 s** | Acted on at once, and the upload is given up |
| A HOLD command is lost | Sent again after 1 s | After 0.2 s |
| Actuator sticks, machine keeps moving | **Not handled** | Engine killed 1.5 s after the stop (`guard`, `vehicleNotStopping`) |
| A lever comes back almost to neutral: told to stop, the machine creeps at 0.10 to 0.15 m/s *(second review)* | **Never stopped.** Under 0.10 m/s counted as standing and over 0.15 as moving; in between it was neither, so the 1.5 s were never looked at again and its resting place was never taken. It crept on with the engine running | One threshold: 1.5 s after the stop, 0.10 m/s or more is not stopping and the engine is killed. Slower creep is caught as before, after 0.5 m (`guard._motion`) |
| Told to stop and still moving, while its position drops out for a moment every second or so *(audit, 21 Dec)* | **Never stopped.** Each dropout started the 1.5 s anew (`guard._motion`), so a machine with a stuck lever drove on for as long as the position kept flickering | The time without a position does not count, the time before it does: the engine is killed once the machine has been seen for 1.5 s in all since the stop |
| Actuator dead, machine does not move or turns away | **Not handled** | Stopped after 20 s without movement, or 4 m off its path |
| Blade actuator stuck or at its end (antenna on the blade) | **Not handled** | Stopped after 5 s a quarter foot off grade, or at once on a height jump |
| Blade while the machine is stopped | **Rose by itself**, e-stop included | Stays where it is |
| Out of the work area, into an exclusion zone | ArduPilot's fence only | Also refused in the order, and watched by the bridge |
| The autopilot goes to HOLD by itself (its own failsafe), or somebody holds and disarms it | **The bridge armed it and set AUTO again** within a second or two | Not sent off again until a resume |
| A rule (a person near, say) clears | The machine went on; **an e-stop's latch was lifted too** | Stays stopped until a resume; a rule never touches a person's stop |
| A person sends a resume while the rule that stopped the machine still holds (somebody is still near) *(audit, 21 Dec)* | **The resume lifted the rule's stop**, and the machine could drive until the controller sent the stop again, up to 1 s later | The rule's stop stays for as long as the controller repeats it (`machine.RULE_STOP_FRESH_S`, 3 s). The machine stays stopped, and needs a resume once the rule has cleared: **wait 3 s after the rule clears, or resume again** |
| A rule's condition cannot be worked out: it comes to 0 / 0, or a reading in it is not a number *(audit, 21 Dec)* | A division by zero **ended the controller**; with that mended, the comparison would have been false, and the rule silent | The rule holds, if it stops, holds, pauses, slows or alerts: also under `not`, and unless the rest of the condition settles it. A `resume` rule and a task's `until` are not met by it (`evaluate`, `sim.apply_rules`) |
| Nothing is heard from the vehicle (its radio's sending side, a cable) while it drives or before it was seen to stand *(audit, 21 Dec)* | Held and latched (`vehicleLinkLost`), but **the bridge's own heartbeat kept the engine's relay on** for as long as it ran, with nobody able to see whether the machine had stopped | E-stop and relay off 3 s after the last heartbeat (`bridge.check`, `guard.standing`). **The engine and the bridge then have to be started again.** A vehicle that was standing, nothing asked of it, keeps its engine. A position that has stopped coming is no longer read as "it stands" (`mavlink.position_known`) |
| A vehicle is disarmed by somebody after the bridge armed it and before it was seen in AUTO *(audit, 21 Dec)* | **Armed again a second later**: only one already seen in AUTO counted as stopped by somebody | Not armed again until a resume (`vehicleStoppedItself`). An autopilot that refuses to arm is asked once a second, not fifty times |
| `--no-vehicle-setup` with `--kill-relay`, the autopilot's ground station still an operator's laptop *(audit, 21 Dec)* | Started. **The watchdog then watched the laptop**: a crashed bridge left the engine running while the laptop was connected | The bridge reads `MAV_GCS_SYSID` and will not start unless it is 254 (`mavlink.Vehicle._watched`) |
| The autopilot takes a range of ground stations for its own (`MAV_GCS_SYSID_HI` 255, ArduPilot 4.7), the bridge being 254 *(readiness review, 23 Dec)* | **Not looked at.** An operator's laptop then counted as well: left connected, its heartbeat kept the failsafe from holding and the watchdog from cutting the engine after the bridge had crashed | The bridge sets it to 0 and says so; with `--no-vehicle-setup` it will not start (`mavlink.Vehicle._one_station`). `preflight` names it among what the bridge will set |
| The autopilot is set to take its heading from the receiver (`EK3_SRC1_YAW` 2 or 3), and the receiver has one antenna *(readiness review, 23 Dec)* | `dirtlathe preflight` said **ok, "from a receiver with two antennas"**, by that one setting | It reads which receiver is set up: one with two antennas is ok, the one-antenna Unicore (`GPS1_TYPE` 24) is `NOT OK`, any other is to be looked at. And it reads the receiver's reports: no heading coming is `NOT OK` (`preflight._heading`, `yaw_check`). **Only `preflight` looks: the bridge does not check where the heading comes from** |
| The site e-stop is pressed when the bridge starts *(audit, 21 Dec)* | The engine's relay was **switched on**, then off about 0.1 s later when the e-stop was read | What the broker has kept is read before the vehicle is touched: the relay is never switched on (`run_bridge`) |
| A people sensor's messages are held up on the way and delivered together *(audit, 21 Dec)* | Each counted as hearing from the sensor **now**, so a "nobody" seconds old stood, and the 4 s limit started again | Over 1 s later than the quickest from that sensor does not count (`controller.SENSOR_LATE_S`): a late "nobody" is not believed, a late person is. **A sensor whose clock is set back looks late until a person's resume** |
| A people sensor sends a message that cannot be read *(audit, 21 Dec)* | Counted as hearing from it, **its last "nobody" left standing** | Taken as "cannot tell": a person everywhere, until one that can be read comes |
| One of two people sensors never starts *(audit, 21 Dec)* | **Not missed**: only sensors that had reported once were watched | Named with `dirtlathe run --expect-sensor NAME`, it counts as seeing a person everywhere until it reports. **Not named, it is still not missed** |
| `dirtlathe run --expect-sensor NAME` on a program with no rule about people | **Did nothing and said nothing**, so it looked as if people were watched for | Warns at startup, naming the sensor(s), that they will not stop anything because the program has no rule about people (`controller._has_people_rule`). Stop, hold and resume behaviour is unchanged |
| No people sensor at all | The rule about people was silently never true | The site is stopped, and the log says why |
| Frigate freezes (connected, "online", answering nothing) while `dirtlathe sense` runs *(second review)* | Its last picture stood for **6 s**, "nobody here" included. `dirtlathe sense` repeated it every second meanwhile, so the controller's own 4 s limit for a silent sensor never ran | The site is "unknown" 2.5 s after Frigate's last answer (`sensors.SILENT_S`), and Frigate is asked every 0.5 s. Measured against a stand-in Frigate: 2.6 s, so within the controller's 4 s |
| A camera whose picture rate Frigate has not reported *(second review)* | **Counted as delivering pictures**, so a camera dead since before `dirtlathe sense` started vouched for its area until Frigate's next statistics (a minute by default) | Its area is "unknown" until Frigate's statistics name it with a rate (`sensors.People._watching`). **After `dirtlathe sense` starts, every camera is therefore unknown until the first statistics: up to a minute, 15 s with `stats_interval: 15`** |
| The site computer's clock is set back while Frigate is frozen *(second review)* | `dirtlathe sense` measured Frigate's silence by the time of day: set back an hour, the last picture stood for **an hour**, and the program ran an hour longer than told | Every "how long since" in `dirtlathe sense` uses a clock that cannot be set; the time of day only stamps messages. The ages of phone and scanner fixes are worked out when they arrive and kept on that clock too (`tags.Tags.feed`) |
| `dirtlathe run --real-time` | Looked at rules and sent heartbeats **every 15 s** | Ten times a second |
| Bad numbers in an order | Passed on: 50 m/s, negative, not a number | Refused; speed never above the machine's `max_speed` |
| Bad numbers in the program | `max_speed -3 mph` and `300 mph` checked | Errors (`checker.SANE`) |
| A parse error in mid run | The program is read once, at the start, so the run goes on; but **`dirtlathe estop` refused to work** | The e-stop needs only the site's name |
| An e-stop the broker never got | Printed `pressed` | Fails: `WAS NOT DELIVERED` |
| An e-stop, a stop or a resume sent under a name that may not send it (a machine's own, the only password the machine's computer has) *(readiness review, 24 Dec)* | The secured broker confirmed it and dropped it: **`dirtlathe estop` printed `pressed`, ended with 0, and nobody was sent it** (tried on Mosquitto 2.1) | The command listens for its own message and counts it given only when it comes back from the broker; otherwise `WAS NOT DELIVERED` (`cli._heard`) |
| Every relay-off command of an e-stop is lost or refused *(readiness review, 24 Dec)* | Sent again every half second, with the bridge's heartbeat going on meanwhile: the watchdog had nothing to act on, and **the relay stayed on** for as long as that lasted | With an engine relay the bridge's heartbeat ends with the e-stop, so the autopilot's watchdog cuts the engine within 0.8 s whatever is lost. Tried on the stand-in vehicle, not on a machine |
| One lever stuck after a stop, the receiver's antenna over the track that stands *(final review, 24 Dec)* | The machine turns on the spot about that track. Its position moves slower than 0.10 m/s and never leaves half a metre: **it counted as standing, for ever, engine running** | The heading is looked at too: told to stand, a machine that still turns at 5 degrees a second or more, the same way, 1.5 s after the stop, and still does over the 1.2 s after that, gets the e-stop (`guard._turns`). Simulated at 3.4 to 10 reports a second: found out 2.9 to 3.1 s after the stop, later where the position drops out in between. Only new reports count, so a heading that steps once, with or without a pause in the reports after it, or is a degree off with every report, cuts nothing; and a machine seen to turn does not count as standing |
| The watchdog script is taken away by ArduPilot while the machine works *(final review, 24 Dec)* | Held after 3 s, **engine running, and nothing left to cut it** if the bridge then crashed | E-stop and relay off, as above |
| The hardest stop is given while an order is being sent to a vehicle that does not answer *(final review, 24 Dec)* | The wait for the vehicle went on, up to 10 s: a relay-off lost on the way was **not sent again**, and nothing was reported, for that long | The wait ends at once, and the e-stop is sent until the vehicle confirms it |
| The e-stop radio's own name (`sensors`) presses the e-stop *(final review, 24 Dec)* | It may send it and could not hear it back, so the new check would have called its own press undelivered | It may read the e-stop too: **set the broker up again** (`dirtlathe broker`) |
| `dirtlathe stoptime` started by itself *(readiness review, 24 Dec)* | Spoke MAVLink 1: no relay time in its table, and a port set to MAVLink 2 not heard (the tests loaded the bridge first, which asks for 2) | Asks for MAVLink 2 itself |
| A garbled stop or e-stop message | Ignored | Is a stop |
| An e-stop message that is no JSON object at all (`garbage`, nothing, `true`) *(outside audit)* | **Dropped before the machine saw it**, whatever the row above said | Is an e-stop, on the machines, in the controller and on the dashboard (`bus.Bus._on_message`). So **clearing the kept e-stop with an empty message presses it**: release it with `dirtlathe estop --release` |
| A lever jams while the autopilot is disarmed and the engine runs *(outside audit)* | **Not judged at all**, taken for a machine being towed: the engine ran on | Judged for as long as the kill relay is on (`mavlink.can_drive`): the engine is killed after 0.5 m. Without a kill relay a disarmed machine is still not judged |
| A lever jams while the receiver is below RTK fixed and the machine stands *(outside audit)* | **Not judged at all** | The engine is killed once it has gone on moving at 0.3 m/s or more for 1.5 s and 2 m (`guard._motion`): after about 2.5 s at 3 mph, 5 s at 1 mph. Slower than that it is not found out on a poor fix |
| A gimbal, camera or second computer on the machine sends MAVLink heartbeats of its own *(outside audit)* | Taken for the autopilot's: they **ended an e-stop's repeated disarm** while the machine was still armed, and hid that the autopilot had fallen silent | Only the autopilot (component 1) is listened to (`mavlink.Vehicle._ours`) |
| After an e-stop: released, and a person resumes, with the bridge still running *(outside audit)* | Said `ok`, though it could not be armed again. **Its blade was free to move** | Stopped (`vehicleEmergencyStopped`) until the bridge is started again |
| One position report leaps 0.5 to 0.75 m while the machine stands *(outside audit)* | **The engine was cut**, as if it had crept there | The position leapt, not the machine: stopped (`vehiclePositionJump`), engine on. What the machine moves by itself counts as before |
| The machine is at rest 1.2 to 1.5 s after a stop *(outside audit)* | **The engine was cut**: the speed is measured over 0.6 s and still showed the braking | It must also have moved in the last 0.2 s. One that never stops is found out as soon as before |
| A stop or e-stop while an OPERA carrier dumps *(outside audit)* | **It was sent its next goal** when the vessel was down again | It stays where it is; a vessel not yet raised stays down |
| A lever is jammed, and nothing more is heard from the vehicle from about the moment it is told to stop (up to 0.2 s before or 0.5 s after) *(last review, 22 Dec)* | **The engine ran on.** The last position was looked at again and again as if it were new, so the machine seemed to stand, and one that stands keeps its engine | Only positions reported after the stop can show that it stands (`guard._motion`). Not shown to stand: e-stop and relay off 3 s after the vehicle's last heartbeat |
| Told to stop, the machine runs away much faster than the program's `max_speed`, or its positions come seldom *(last review, 22 Dec)* | **Never found out.** Each report was farther from the last than the program's speed allows, so it was taken for a leap of the position: at 1 mph in the program, 2.0 m/s with five reports a second, 1.3 m/s with two | A position leaps once, a machine goes on: one that moves on the same way over three reports and half a second drives, at any speed (`guard._runs`). Engine killed within 1.5 s and one more report, down to two reports a second |
| A second program sends the controller's heartbeat *(last review, 22 Dec)* | **The machine drove on** by the second one's when the controller that had sent it off was dead. The heartbeats did not say whose they were | Each names its sender. A real machine goes by one and stops when it hears two (`machine._ours`). `dirtlathe run --real-time` does not start beside another; `drive` already did not |
| A held machine creeps while its fix drops from RTK fixed to float for a moment every few seconds *(last review, 22 Dec)* | **Never found out**: each drop forgot where it had stood, so the half metre started anew | The place is kept, and what the machine creeps while the fix is good adds up (`guard._settle`). What the position does while the fix is poor is not held against it |
| Told to stop, the machine reverses at once; or it has stood, and sets off by itself. Then nothing more is heard from the vehicle *(last review, 22 Dec)* | **The engine ran on.** Back where it had been half a second before, the reversing machine counted as standing (for 1.0 to 2.6 s while it drove); the one that set off counted as standing until it had gone half a metre (1.1 s at 1 mph, 2.5 s at 0.2 m/s) | With an RTK fix a machine does not stand while its last two positions lie more than 15 cm from where it was within 1.2 s (`guard._stirs`): at no time in the reversals above, and 0.6 s at worst in 57 random ones with noise and lost reports; 0.5 to 0.9 s after it sets off (1 mph to 0.2 m/s, ten reports a second). Not shown to stand: e-stop and relay off 3 s after the vehicle's last heartbeat. When a machine that is heard from is cut has not changed |
| The machine drives onto ground too steep for it *(review, 29 Dec)* | **Not looked at**: it drove on until it slid or went over | Held once it leans more than its `max_slope` for 0.3 s (`vehicleTilted`), until a resume |
| The machine rolls over *(review, 29 Dec)* | **The engine ran on**, with a machine that seemed to stand | Engine cut past 45 degrees (`vehicleRolledOver`), also when it is already held for something else |
| Two machines come near each other *(review, 29 Dec)* | `proximity(machine, machine)` passed the check and **measured to people instead**, so a rule to keep machines apart never fired for machines | Measures between the machines. A real site with two or more and no such rule is told so at the start |
| A zone's fill fails its density test *(review, 29 Dec)* | **No way to say so**: rolled counted as compacted, and the next lift went on | The zone stays uncompacted until the ground passes (`dirtlathe density`) |
| A VDA 5050 robot or OPERA machine falls silent, and the computer's clock is set back *(review, 29 Dec)* | It **counted as heard from** for as long as the clock had been set back | Timed by a clock that cannot be set |
| A people report gives a radius below 0 *(fault list, 30 Dec)* | The radius is taken off the distance, so **the person moved away**: one 50 ft off with a radius of -50 was 100 ft off, and no rule stopped | Cannot be read, so a person everywhere |
| A people sensor's message says no sensor name *(fault list, 30 Dec)* | **Thrown away**, a person in it too, and the last "nobody" stood | A person everywhere until a person's `resume`, because no later "clear" can take it back |
| `dirtlathe obstacle` with the broker or the controller down *(fault list, 30 Dec)* | It **said "stops"** though nothing had arrived, and people go up to a find on the strength of that | "stops" only once the controller's stop is heard. Otherwise an error that says how to stop the site |
| A find's place, size or mass is text *(fault list, 30 Dec)* | An error came **before the stop was sent**: none was | What cannot be read counts as a find no machine can move. The stop goes out first |
| 40 lidar beams side by side cannot measure (`dirtlathe sicklidar`) *(fault list, 30 Dec)* | Under a twentieth of the view, so **passed as "nothing there"**: 13 degrees, 0.7 m wide at 3 m | More than 3 degrees side by side and the scan is not used: the machine stops (`lidarSilent`) |
| The lidar is set to look over less while it works; its scans repeat or are garbled for good *(fault list, 30 Dec)* | A narrower view was noticed on the bench only; a lidar that sent only bad scans was never connected to anew | A changed view is not used; after 2 s without a whole new scan it connects again |
| An OPERA carrier waits for its dump controller when an e-stop comes *(fault list, 30 Dec)* | **The vessel went up** when the controller answered, in the middle of the e-stop | Whether it is held is asked with the sending. A held carrier raises nothing |
| A VDA 5050 robot is out of reach when a pause is sent *(fault list, 30 Dec)* | It came back and **drove on**: each pause was sent once | Sent again when it comes back, after a long silence, and whenever it says it is not paused |
| A VDA 5050 robot reports another map *(fault list, 30 Dec)* | It **kept its last place** on this one, and `proximity` went by that | No position, and `vehicleOtherMap`: it gets no work |
| An OPERA excavator's arm falls silent while another joint reports *(fault list, 30 Dec)* | Counted as **heard from**; an angle never heard was taken as 0, so the arm's path began where it was not | Every joint of the arm has to be fresh; no angle, no path (`noJointAngles`) |
| The stick is let go of in MANUAL on a slope (pedals, dozer) *(fault list, 30 Dec)* | **It ran away**: from 3.8 to 9.1 m/s in the 5 s after, down 12 % in the simulator. AUTO was right | `drive_controls.lua` puts the brake fully on; it stands in about 1.1 s |
| A dozer rolls in neutral and the joystick is touched aside *(fault list, 30 Dec)* | The brake was **let go** for the turn on the spot | Such a turn begins only once it stands, and the brake comes on if it rolls faster than 0.8 m/s meanwhile |
| A rule that can never act, such as `proximity(person, machine) < -20 ft`; a machine with a negative weight or lift; a machine named `all` *(fault list, 30 Dec)* | It **passed the check** and looked like protection | `dirtlathe check` refuses it |
| A request to the page says it is -1 bytes long *(fault list, 30 Dec)* | Read without end, before asking who sent it: **the page's e-stop could go down with the computer's memory** | Refused before anything is read |
| An order is stamped well ahead of the controller's clock *(fault list, 30 Dec)* | Taken as new, however old it was | Refused more than 5 s ahead (`orderStale`) |
| A stop, or a lost controller, while an OPERA excavator's bridge plans an order *(release check, 30 Dec)* | **Nothing was heard until the plan was ready**, 0.6 s to 3 s and more. The arm normally stood. Any order that took over 0.8 s to plan was dropped for a lost controller | It listens all through the planning, and acts on a stop at once |
| A stop and a resume, or a new order, come before an OPERA machine's controller has answered the last goal *(release check, 30 Dec)* | The late answer was taken: **the arm or carrier moved on the old goal while it counted as held**, and the next stop might not cancel it | Each goal has its number: whatever is accepted that is not the newest is cancelled |
| An OPERA excavator gets a damaged order *(release check, 30 Dec)* | The order never failed, and the last order's path stayed ready to run under its name | It fails (`cannotPlan`), and the old path is gone |
| ROS answers an OPERA goal request on the spot *(release check, 30 Dec)* | **The bridge could stand still for good**, deaf to every stop, and the goal drove on. Made to happen with stand-ins; not seen on real ROS | It goes on, and hears the stop |
| A person is seen near, and then an old "person, far away" from the same sensor comes, held up on the way *(release check, 30 Dec)* | The old place **took the place of the new** | Two places, and no telling which is right: a person everywhere until a prompt message |
| A people sensor sends something unreadable, and then an old "person, far away" that was held up *(release check, 30 Dec)* | The old one **ended the "person everywhere"** | Only a prompt message ends it |
| A resume is old, or was kept by the broker *(release check, 30 Dec)* | No machine took it, but the **controller did**: it ended the alarm for a sensor without a name | The controller refuses it as well |
| An order that makes no sense (a list for a stockpile's name, a number of 400 digits) *(release check, 30 Dec)* | Thrown away: the machine **went on with the order before** | It fails (`orderInvalid`), and the order before ends with it |
| A find's size has over 308 digits, or its `movable` is 0 and not `false` *(release check, 30 Dec)* | **No stop was sent** | Taken as one that cannot be moved |
| A lidar sends two old scans in turn (`dirtlathe sicklidar`) *(release check, 30 Dec)* | **Passed on as new**: each time it was taken for restarted | A scan from before the newest is not used; after 2 s it connects again. One old scan can pass after each new connection, and the machine by then waits for a resume |
| A machine with pedals, or a dozer, stands in gear, and one speed reading is 0.01 m/s too high *(release check, 30 Dec)* | **The brake was let go of** for half a second in AUTO | It stays on until the machine is asked to drive |
| In MANUAL, pedals or dozer: the stick is moved a hair the other way *(release check, 30 Dec)* | The brake came on only as far as the stick went | Fully on |
| An output of `drive_controls.lua` fails: a dozer turns on the spot, or one control's turn is lost *(release check, 30 Dec)* | The brake stayed off, or the machine drove on unsteered; HOLD stopped it | Brake on, control in neutral, at once |
| Another part of the vehicle (a gimbal, a computer) reports a mode or a position *(fault list, 30 Dec)* | `stoptime` and `sicklidar` took it for the autopilot's | Only the autopilot's own messages count |
| Heights from an NMEA receiver on a site surveyed in feet *(fault list, 30 Dec)* | Metres written down as feet: **3.28 times too low** | Converted |
| The live map's last change comes within 0.2 s of the one before *(fault list, 30 Dec)* | Not shown until something else changed | Shown |
| An unhandled error in the bridge or controller | Held: the bridge holds and drops the relay on its way out (`run_bridge`'s `finally`); a dead controller's heartbeat ends | The same, and it makes sure of the HOLD |
| A flood on the broker while the bridge gives its vehicle an order *(second review)* | Everything that arrived during the upload (up to 10 s) was kept, without limit | The newest 1,000 are kept and the bridge says how many it dropped. Stops are never among them: they are acted on at once, as before |
| The controller's schedule child process does not end when asked *(second review)* | The controller waited for it without limit on its way out, its broker connection never closed | Killed after 5 s, and collected (`controller.StatusFiles.close`) |
| The autopilot has been on for 24.9 days and has never heard the bridge (or not for that long) *(second review)* | The watchdog script's silence, as a signed 32-bit number, went **negative**: a relay switched on then was never dropped | Compared as the unsigned number it is (`kill_watchdog.lua`). **Copy the script to the autopilot again** |
| A heartbeat lands on the autopilot between the watchdog script's two readings of the clock *(second review)* | The silence came out as 49.7 days and **the engine was cut** with the bridge alive | The last heartbeat is read before the time (`kill_watchdog.lua`). **Copy the script to the autopilot again** |
| The site e-stop is pressed when the bridge starts, and the broker is slow to hand it over *(second review)* | The bridge did not wait for its subscriptions: **the engine's relay could go on** and off again a moment later | It waits until the broker has confirmed them, listens 0.3 s for what the broker kept, and looks for an e-stop before each relay-on (`bus.Bus.start`, `mavlink.relay`) |
| The broker refuses a subscription, or never confirms it *(second review)* | The program ran on, **deaf to that topic**, and said nothing | It does not start, and names the topic. After a reconnect it leaves the broker, so a machine hears no heartbeat and stops |
| A phone, tracker or scanner stamps its message with a time that is no time (NaN, Infinity, `true`) *(second review)* | Infinity counted as **this very moment**; the others gave a fix whose age was no number | Refused; the last good fix goes on growing (`tags.Tags._when`) |
| Memory in long runs | The inbox had no limit | 10,000 messages, stops never dropped. A whole bridge at work for 6 minutes, 180 orders and 60 GPS faults: 69.0 MB throughout, threads and open files constant. A run of hours has not been made |
| The controller's disk is full: its `--record` file, its log or its schedule files cannot be written *(long-run check, 23 Dec)* | The record was written before each order and each rule's stop was sent: the write failed, **the stop was never sent and the controller ended**, and the machines stopped only when its heartbeat ran out, 0.8 s later. A log line or a schedule save that failed ended it the same way | Sent first, then recorded. A record that cannot be written is closed and said so once; nothing reads it back, so nothing is forgotten by it. A log line that cannot be printed, a schedule save that fails and the report of a malformed message end nothing (`controller.Controller.emit`, `run_controller`, `StatusFiles`, `bus.tolerant`). **Tried with a file that refuses every write, not on a disk that is really full** |
| The disk is full, slow or hung while a command's session record is written *(24 Dec, with the records)* | There were no such records | Printing never waits for the record: it goes on a queue of limited length and another thread writes it. Lines are dropped and counted, and the command's own end waits 1 s at most, after it has held the machine (`session.Session`). Tried with a file that hangs for good and with one that refuses every write (`tests/test_learn.py`), **not on a disk that is really full**. What `tee` or a terminal does with the same lines is as before |
| The schedule files are large (thousands of stoppages) or their disk is slow *(long-run check, 23 Dec)* | They were written in the controller's loop, between two heartbeats: about 0.12 s at the 2,000-stoppage limit on the computer it was measured on, more on a slower one, of the 0.8 s the machines allow | Written by a thread of their own. Only the newest save that waits is made, never an older one after a newer one, and the last one of a run is waited for 5 s at most (`StatusFiles`). **The 0.12 s was not measured again** |
| A program has frozen and reads no messages *(long-run check, 23 Dec)* | Heartbeats were exempt from the inbox's limit with everything else on the safety topic: **its memory grew for as long as it hung** | Past the limit a plain heartbeat is dropped, and nothing else on the stop topics: every stop, hold, resume, e-stop, instant action and unreadable message is kept, in order. It is the newest heartbeats that go, so a program that wakes finds none it may count as fresh, and stops (`bus.Bus._on_message`). A flood of real stops or of unreadable messages still grows it: those are never dropped |
| Many connections to the live map or the console are opened and left open, or a viewer stops reading *(long-run check, 23 Dec)* | Each held a thread for as long as it stayed: 200 stalled viewers, 200 threads | 64 at a time on each listener, 503 past that; one that sends no request or takes nothing of what is written to it is dropped after 30 s (the map) or 60 s (the console) (`httpcap.CappedServer`). A recording that cannot be written ends the recording, not the map |
| People sensors report under more names than a site has sensors (one that restarts under a new name each time, or anybody who may publish detections) *(review for long runs, 23 Dec)* | Something was kept for every name, for good: 20,000 names, 4.8 MB, measured | 1,024 are kept track of by name (`controller.MAX_SENSORS`; `dirtlathe sense` uses one for each camera zone, tag and sighting). One more is not kept and is not ignored: it counts as a sensor that cannot tell, a person everywhere, so **the site stops until a person's resume, and again for as long as such a sensor goes on reporting**. One named with `--expect-sensor` is never one too many. A machine keeps the stops of rules that are not the program's own by name up to 64 in the same way, and one more still stops it (`machine.MAX_RULES`) |

| A resume the broker had kept, one that says no time, or one given up to 10 s ago *(readiness review, 23 Dec)* | **Set the machine going.** A retained resume would do so at every start of the bridge; 10 s is long enough for somebody to have walked in | Refused on a real machine, with the reason printed: kept, untimed, or older than 3 s (`machine.RESUME_MAX_AGE_S`). The clocks have to agree to a second |
| An order that says no time, or one the broker had kept *(readiness review, 23 Dec)* | Its age could not be asked, so it was **not asked** | Refused (`orderInvalid`); a kept one is not taken by a real machine's bridge |
| Two bridges are started for one machine *(readiness review, 23 Dec)* | Both ran. Each sent the autopilot the heartbeat its watchdog waits for, so **one that crashed left the engine running on the other's**, and each undid the other's commands | The second hears the first report the machine's state within a second of starting, and ends there without touching the vehicle |
| The engine's relay is set to come up on when the autopilot starts (`RELAY1_DEFAULT` 1), or inverted *(readiness review, 23 Dec)* | `preflight` said so; **the bridge started** | The bridge reads both and does not start |
| A lever is jammed, the machine is told to stop, and its position is gone while the autopilot is still heard *(readiness review, 23 Dec; "Still open" 15)* | Held, **engine running**, for as long as the position stayed away | Engine cut 2 s after the position went (`bridge.BLIND_S`). The cost: a receiver that dies while the machine drives cuts the engine too |
| The bridge is ended (Ctrl-C, SIGTERM) and its relay-off command is lost on the way *(readiness review, 23 Dec)* | It went on sending its heartbeat while it waited up to 2 s for the answer, so **the watchdog had no silence to act on** | No heartbeat from the moment it lets go, and the command five times a second: the watchdog cuts at 0.8 s whatever becomes of it |
| The broker is on another computer and open *(readiness review, 23 Dec)* | The bridge started; anybody on that network could resume the machine | Not started, unless `--allow-open-broker` is given |
| The site computer and the machine's run different versions, or different copies of the program *(readiness review, 23 Dec)* | Not looked at | The controller's heartbeat names its version and the program; a real machine does not go by another's, and says so once |

## How long a stop takes

Measured on ArduPilot Rover 4.7.3 in its simulator (skid steer, 3 mph), from the fault until the rover stands still by
the simulator's own position (`tests/test_sitl_faults.py`). The first three columns are one run. "Longest" is the
longest time and the longest distance seen in that run, in 56 later ones, and in those for 0.0.22, 0.0.23,
`dirtlathe sicklidar` and 0.0.24 below. **Plan distances around the longest, not around the one run**, and a real machine
may take longer still:

| Fault | HOLD after | At rest after | Distance | Longest, at rest | Longest, distance |
|---|---|---|---|---|---|
| A stop is ordered | 0.0 s | 1.0 s | 0.5 m | 1.19 s | 0.59 m |
| `dirtlathe estop` (the command, started from nothing) | 0.4 s | 1.2 s | 0.7 m | 1.2 s | 0.7 m |
| A person comes near (rule) | 0.4 s | 1.4 s | 0.9 m | 1.56 s | 1.09 m |
| It leans 25 %, its `max_slope` being 15 % *(new in 0.0.23)* | 0.4 s | 1.3 s | 1.1 m | 1.49 s | 1.21 m |
| GPS lost | 0.5 s | 1.4 s | 1.1 m | 1.64 s | 1.39 m |
| GPS jumps 11 m | 0.5 s | 1.5 s | 1.3 m | 1.63 s | 1.36 m |
| Controller killed | 0.7 s | 1.6 s | 1.4 m | 1.89 s | 1.64 m |
| Broker killed | 0.7 s | 1.5 s | 1.5 m | 1.94 s | 1.64 m |
| Bridge killed (autopilot and watchdog script alone) | 0.8 s | 1.7 s | 1.6 m | 1.96 s | 1.70 m |
| Levers stuck, stop ordered | | engine relay off after 1.6 s | | engine relay off after 1.66 s | |
| People sensor freezes | 3.7 s | 4.7 s | 5.4 m | **5.15 s** | **5.93 m** |

**With a lidar on the machine** (`test_a_lidar_on_the_machine`; `lidar_stop 12 ft`, `lidar_slow 30 ft`, 3 mph, 29 December,
fifteen runs). The lidar is played by the test, which tells the firmware ten times a second how far things are; the rest
is the real firmware, the real bridge and the simulated rover. **No real lidar has been tried, and nothing on a machine.**

| | Stops | HOLD after | At rest after, longest | Distance, longest |
|---|---|---|---|---|
| Somebody is suddenly 3 m ahead of it, at 1.2 to 1.3 m/s | 45 | 0.10 to 0.34 s | 1.19 s | 0.93 m; 2.02 m were left, at the least |
| The lidar fails | 15 | 0.50 to 0.75 s | 1.70 s | 1.61 m |
| A thing in its way, seen from afar | 15 | slowed from 1.3 to 0.3 m/s first | | stood 3.46 m from it, at the least, for a `lidar_stop` of 3.66 m |

A real lidar adds the time it takes to see, and may take longer to be found failed than the 0.5 s after which the
firmware gives up the simulated one. With the lidar in the code but none declared, the stops of the table above were taken
once more; none was longer than its "Longest".

**With a SICK TiM571 read by `dirtlathe sicklidar`** (`test_a_sick_lidar_on_the_machine`; the same distances and speed, 29
and 30 December, fourteen runs, eight of them GitHub's). The program is the real one, on a port of the firmware of its own; the SICK
is a stand-in that sends 15 scans a second. **The program has never run against a real SICK.**

| | Stops | HOLD after | At rest after, longest | Distance, longest |
|---|---|---|---|---|
| Somebody is suddenly 3 m ahead of it, at 1.2 to 1.3 m/s | 42 | 0.06 to 0.32 s | 1.24 s | 0.88 m; 2.07 m were left, at the least |
| The SICK falls silent | 14 | 0.50 to 0.73 s | 1.68 s | 1.58 m |
| It sends the same scan for ever | 14 | 0.53 to 0.74 s | 1.70 s | 1.58 m |
| `dirtlathe sicklidar` is killed | 14 | 0.49 to 0.71 s | 1.69 s | 1.56 m |

"People sensor freezes" is `dirtlathe sense` itself hanging: the controller counts it silent 4 s after its last report.
How long that is after the freeze depends on when in its rhythm the sensor froze. The simulator's sensor reports twice a
second, so HOLD came between 3.61 and 4.11 s after the freeze, and braking took another 0.75 to 1.12 s. The table's one
run had HOLD at 3.7 s, so its freeze came late in the rhythm, which made it one of the short ones: 42 of the 56 runs
took longer than its 4.7 s, and 45 went farther than its 5.4 m. Tried on 25 December with the real controller and
broker, without a vehicle: the stop went out 4.07 to 4.10 s after the last report whenever the freeze came, so 4.07 s
after a freeze that followed a report at once and 3.08 s after one that came 0.99 s later. `dirtlathe sense` reports
once a second, so its stops spread over a whole second, and the longest is the same. The latest HOLD and the longest
braking did not fall in the same run; together they make just under 5.3 s and about 6 m at 3 mph.

A slow link adds to that. A report up to 1 s later than the quickest still counts as heard when it arrives
(`controller.SENSOR_LATE_S`), so if the last report before the freeze was held up, the stop comes up to 1 s later: one
held up 0.9 s put it 4.96 to 4.99 s after that report was sent. That makes up to 6.3 s and about 7.3 m at 3 mph, worked
out and not measured on the simulated rover.

A Frigate that freezes behind a `dirtlathe sense` that is alive is a different path and is not in the simulator:
`dirtlathe sense` reports the site unknown 2.5 s after Frigate's last answer (2.6 s measured against a stand-in Frigate,
`tests/test_sensors.py`), and from there the path is the same as "a person comes near", about 0.4 s to HOLD.

A machine that creeps after a stop was tried on the stand-in vehicle only (0.13 m/s with the autopilot in HOLD: relay
off within 3 s on a quiet computer, within 5 s on CI runners, where position noise sometimes reads the crawl as
standing and the 0.5 m creep limit trips instead, `tests/test_faults.py`). The simulator's stuck levers drive at speed, not at a creep.

The longest times are from the 56 CI runs between 23 and 25 December that finished and timed the stops by the simulator's
own clock. They cover every version from then to the pull request before this was written, so the code differs a little
between them. At the median the rover was at rest 1.60 s after the bridge was killed, 1.69 s when a whole site's bridge
was, 1.68 s after the controller and 1.63 s after the broker: 0.6 to 0.9 s until the autopilot holds, then about 0.9 s
of braking.

Measured for 0.0.19, on the code that was released (one run, 23 December): at rest 1.75 s and 1.68 m after the
bridge was killed, 1.64 s and 1.55 m after the controller went silent, 1.21 s and 1.13 m after GPS was lost, 1.31 s and
1.15 m after a jump of 11 m, 1.14 s and 0.78 m for a person near, and 4.75 s and 5.59 m for a people sensor that froze.
The relay was off 1.55 s after a stop with the levers stuck. Each is within 0.3 s of the table.

Measured again for 0.0.20, on the code that was released (one run, 24 December), because the guard and the
bridge's e-stop changed: at rest 1.70 s and 1.61 m after the bridge was killed, 1.82 s and 1.47 m after the site's
controller was killed, 1.76 s and 1.41 m after the broker was, 1.41 s and 1.30 m after GPS was lost, 1.46 s and
1.30 m after a jump of 11 m, 1.36 s and 1.07 m for a person near, 0.88 s and 0.37 m for `dirtlathe estop`, and
4.88 s and 5.74 m for a people sensor that froze. The relay was off 1.60 s after a stop with the levers stuck, and
0.90 s after the bridge was killed. Each is within 0.3 s of the table, and under the 2 s the tests allow (the
people sensor apart, which has its own limit). A machine that turns on the spot is not in the simulator's runs: its
3 s are from the guard's own tests.

Measured again with the session records (two runs, 24 December, on commit 99ca75f), because everything the bridge and the
controller print is now copied for them; the site's programs kept their records during the tests. The larger of the
two: at rest 1.68 s and 1.70 m after the bridge was killed, 1.79 s and 1.55 m after the site's controller was, 1.85 s
and 1.62 m after the broker was, 1.47 s and 1.20 m after GPS was lost, 1.44 s and 1.20 m after a jump of 11 m, 1.48 s
and 1.08 m for a person near, 0.69 s and 0.40 m for `dirtlathe estop`, and 4.79 s and 5.50 m for a people sensor that
froze. The relay was off 1.65 s after a stop with the levers stuck, and 0.88 s after the bridge was killed. All are
under the 2 s the tests allow (the people sensor apart). None is more than 0.3 s over the table but the broker's, 0.35 s
over it in one run and 0.18 s in the other. Two runs cannot tell a small change from the spread between runs.

Measured again for 0.0.21, on the code that is released (two runs, 25 December, on commit 5e82153; only documents changed
after it). The larger of the two: at rest 1.84 s and 1.69 m after the bridge was killed, 1.86 s and 1.52 m after the
site's controller was, 1.69 s and 1.50 m after the broker was, 1.42 s and 1.14 m after GPS was lost, 1.22 s and 1.08 m
after a jump of 11 m, 1.29 s and 1.01 m for a person near, 0.80 s and 0.39 m for `dirtlathe estop`, and 4.94 s and
5.75 m for a people sensor that froze. The relay was off 1.65 s after a stop with the levers stuck, and 0.85 s after the
bridge was killed. None is longer than the table's "Longest", and all are under the 2 s the tests allow (the people
sensor apart). With the watchdog script stopped on the autopilot, the rover stood 3.52 s and 3.98 m later: the
bridge holds it 3 s after it last heard the script.

Measured again for 0.0.22, on the code that is released (two runs, 26 December, on commit dd9ea4f; only documents and the
version changed after it). The larger of the two: at rest 1.68 s and 1.61 m after the bridge was killed, 1.70 s and
1.51 m after the site's controller was, 1.93 s and 1.64 m after the broker was, 1.31 s and 1.19 m after GPS was lost,
1.27 s and 1.09 m after a jump of 11 m, 1.29 s and 0.76 m for a person near, 0.95 s and 0.38 m for `dirtlathe estop`, and
4.99 s and 5.91 m for a people sensor that froze. The relay was off 1.55 s after a stop with the levers stuck, and
0.80 s after the bridge was killed. All are under the 2 s the tests allow (the people sensor apart). The 1.64 m after the
broker was killed is 2 cm more than the longest before, and is in the table now; none of the others is longer than its
"Longest". With the watchdog script stopped on the autopilot, the rover stood 3.55 s and 4.03 m later.

Measured again for 0.0.23, whose bridge and controller changed (three runs, 29 December, two of them on commit
4cc571f; only documents changed after it). The largest of the three: at rest 1.90 s and 1.67 m after the bridge was
killed, 1.69 s and 1.56 m after the site's controller was, 1.75 s and 1.54 m after the broker was, 1.40 s and 1.20 m after
GPS was lost, 1.38 s and 1.24 m after a jump of 11 m, 1.54 s and 1.08 m for a person near, 0.88 s and 0.43 m for
`dirtlathe estop`, and 4.85 s and 5.59 m for a people sensor that froze. The relay was off 1.59 s after a stop with the
levers stuck, and 0.85 s after the bridge was killed. With the watchdog script stopped on the autopilot, the rover stood
3.55 s and 3.91 m later. A stop that is ordered took 1.13 s once, 0.08 s more than the longest before, and a person near
1.54 s, 0.02 s more: both are in the table now. The rest are within their "Longest", and all are under the 2 s the tests
allow (the people sensor apart). Two more runs the same day, with only this page changed, were within these but for the
tilt stop's distance (1.18 m, in the table) and the relay with the levers stuck (1.66 s, as long as the longest before).

**The tilt stop** was measured by telling the simulated autopilot that it is mounted askew, so that it reads a slope of
25 % on flat ground, at 3 mph: the time and distance are of the stop, on the flat. **On a real slope a machine takes longer
to stop going down, and can slide.** The engine cut of a machine on its side was tried on the stand-in vehicle only
(`tests/test_tilt.py`).

Not in the simulator's table, and tried on the stand-in vehicle only (`tests/test_faults.py`,
`tests/test_safety.py`): told to stop with a jammed lever and no position, relay off 2 s after the position went
(between 1.5 and 5 s is what the test allows); the bridge ended with two relay-off commands lost, relay off within
1.5 s. In the simulator "GPS lost" now ends with the engine's relay off as well, about 2 s after the rover is at rest.

So a lost link leaves about 0.3 s of the 2 s to spare at 3 mph in a usual run, and left 0.04 s in the longest, with the
simulator's brakes. **A real machine may take longer**:
its actuators have to bring the levers back. Measure it (the checklist says how; `dirtlathe stoptime` takes the times
from the autopilot's reports), start at 1 mph, and lower `max_speed` if it does not make it.

**How good `dirtlathe stoptime` is.** None of the times above come from it: they are the simulator's own. Up to 0.0.21 it
could give a stop's time too short. It went by the autopilot's position alone, which is a forecast: in the simulator it
ran 4 to 8 cm ahead of the rover at 3 mph, and was at the end while the rover still rolled. Against the simulator's own
time (bridge killed, 3 mph):

| | Stops | Shortest against the simulator | Usual | Longest | Over 0.1 s short |
|---|---|---|---|---|---|
| 0.0.21's way, CI runs since 23 December | 142 | **0.18 s short** | 0.01 s short | 0.16 s long | 28, one in five |
| 0.0.21's way, recorded for this on 26 December | 72 | **0.20 s short** | 0.02 s short | 0.18 s long | 12, one in six |
| Now, on 30 further stops, 26 December | 30 | 0.02 s long | 0.12 s long | 0.22 s long | none |

It now takes the later of two moments: when the autopilot's position says the machine stands and when the receiver's
own reports do, which forecast nothing and can only be late. **Add 0.2 s to a time taken with 0.0.21 or older.** The
simulator's own time is known to about 0.06 s here, and the 72 recorded stops worked out again the new way came out
between 0.03 s short and 0.41 s long (0.22 s where the autopilot's time on each fix had been recorded). So a stop that
takes 1.8 s or more may be called over the 2 s limit when it was not. The distance it gives was between 6 cm short and
17 cm long. A real receiver is late by a time of its own: the tape and the stopwatch of the checklist stay.

What the simulator showed that the stand-in had not, all fixed: the speed limit was forgotten after every stop and
resume, and the machine then drove at ArduPilot's default; a lost link took 2.5 s to come to rest, so the limits are
now 0.8 s and not 1.5; a lost GPS cut the engine for nothing; the machine said `ok` half a minute before the autopilot
trusted its position; and after the broker had died the controller could wait for ever for an order the machine had
dropped.

Measured again on 29 December with `drive_controls.lua` aboard, which has nothing to do on this rover (three runs, two of
them CI's on commit e0d26da). A stop that is ordered took 1.19 s once, 0.06 s more than the longest before, and is in the
table now. The rover stood 3.46 m from the thing in its way once, 1 cm nearer than the least above. The rest are within
their "Longest".

Read again from the log of every firmware run that GitHub finished that day from 17:50 UTC on (16 to 18 stops of each
kind). Two were longer than the table said, and are in it now: a person near, 1.56 s (it said 1.54 s), and the tilt stop,
1.49 s and 1.21 m (1.45 s and 1.18 m).

Measured again on 30 December, because the controller, the guard, the MAVLink bridge and `dirtlathe sicklidar` changed (one
run): at rest 1.59 s and 1.50 m after the bridge was killed, 1.68 s and 1.49 m after the controller went silent, 1.79 s and
1.53 m after the broker was killed, 1.33 s and 1.10 m after GPS was lost, 1.53 s and 1.23 m after a jump of 11 m, 0.99 s and
0.58 m for a stop that is ordered, 0.98 s and 0.60 m for a person near, 1.39 s and 1.17 m for the tilt stop, 1.00 s and 0.47 m
for `dirtlathe estop`, and 4.78 s and 5.64 m for a people sensor that froze. The relay was off 1.61 s after a stop with the
levers stuck. With the watchdog script stopped on the autopilot, the rover stood 3.46 s and 3.93 m later. None is longer than
its "Longest" above but one of the SICK's (1.24 s; it was 1.16 s), which is in its table now.

Measured again for 0.0.24 (GitHub's three runs of 30 December on commits 0f8c4dc and 359f315). After them came the rows marked
*(release check, 30 Dec)* above: messages that make no sense or come late, the `opera` bridge, and a brake that stays on. None
is part of a stop measured here, and the same tests ran again on the final code before it was released. The largest of the
three: at rest 1.76 s and 1.68 m after the bridge was killed, 1.84 s and 1.56 m after the site's controller was, 1.75 s and
1.52 m after the broker was, 1.33 s and 1.07 m after GPS was lost, 1.42 s and 1.20 m after a jump of 11 m, 0.99 s and 0.55 m for a stop that is ordered, 1.24 s and 0.96 m for a
person near, 1.45 s and 1.17 m for the tilt stop, 0.90 s and 0.41 m for `dirtlathe estop`, and 5.00 s and 5.81 m for a people
sensor that froze. The relay was off 1.66 s after a stop with the levers stuck. With the watchdog script stopped on the
autopilot, the rover stood 3.45 s and 3.91 m later. All are under the 2 s the tests allow (the people sensor and the stopped
watchdog script apart, which have limits of their own).

Read again from the log of every firmware run that GitHub finished on 30 December, earlier code of that day among it (up to
11 stops of each kind). What was longer than the tables of this page said is in them now, though not in their counts of runs:
a frozen people sensor 5.15 s (they said 5.13 s), a lidar that fails 1.70 s (1.63 s), a SICK that repeats its scan 1.70 s and
1.58 m (1.64 s and 1.54 m), 2.02 m left before somebody 3 m ahead (2.03 m), and, for the other kinds of control below, a wheel
and travel lever 1.47 m after the bridge is killed and 4.21 m after the scripts stop (1.42 m and 4.15 m), pedals 0.95 m after
the scripts stop (0.94 m), and down the 12 % slope a dozer 1.79 s after its bridge is killed (1.76 s), with the stops that are
ordered and the stick let go of up to 0.03 s and 0.09 m longer.

### The other kinds of control

One lever, a wheel with a travel lever, a wheel with pedals, and a dozer's controls ([DRIVE_CONTROLS.md](DRIVE_CONTROLS.md)),
measured on 29 and 30 December (`tests/test_sitl_controls.py`, 3 mph, flat ground). The firmware, the
kit's settings, the script and the bridge are the real ones; the machine is a simple one made for this test, whose brake
(3 m/s2, fully on in 0.5 s) and actuators (0.5 s from neutral to one end) are assumed figures and no machine's. The figures
are the longest:

| Fault | One lever or joystick | Wheel, travel lever | Wheel, pedal, brake | Dozer |
|---|---|---|---|---|
| Runs | 18 | 18 | 16 | 15 |
| A stop is ordered | 0.17 s, 0.18 m | 0.31 s, 0.29 m | 0.64 s, 0.64 m | 0.65 s, 0.63 m |
| Bridge killed | 1.04 s, 1.30 m | 1.19 s, 1.47 m | 1.64 s, 2.24 m | **1.64 s, 2.27 m** |
| The scripts stop on the autopilot | 0.36 s, 0.36 m | **3.16 s, 4.21 m** | 0.90 s, 0.95 m | 0.85 s, 0.97 m |
| Turned round on the spot, off its line (27 turns or more) | 0.60 m | cannot | cannot | 1.14 m |

**Down a slope of 12 %** (30 December, the longest; `test_a_slope`). Only these two roll by themselves: the simulated drive
of the other two holds them. "Now" is version 3 of `drive_controls.lua`, which brakes a machine that passes its
`max_speed` (version 4, which is released, also keeps the brake on once it stands); five runs of each kind, three of them GitHub's. "Before" is version 2, four runs of each, two of them GitHub's.

| | Wheel, pedal, brake: before | now | Dozer: before | now |
|---|---|---|---|---|
| Fastest as it sets off, 1.3 m/s asked for | 2.15 m/s | 1.59 m/s | 2.15 m/s | 1.58 m/s |
| A stop is ordered | 0.74 s, 0.63 m | 0.78 s, 0.70 m | 0.75 s, 0.64 m | 0.75 s, 0.63 m |
| Bridge killed as it sets off, at its fastest | **2.09 s, 3.10 m** | 1.75 s, 2.29 m | **2.09 s, 3.06 m** | 1.79 s, 2.29 m |
| MANUAL, the stick is let go of at 1 m/s | 1.15 s, 1.19 m | 1.11 s, 1.21 m | 1.12 s, 1.16 m | 1.13 s, 1.21 m |

**Before, the 2 s limit was not kept on this slope**; now 0.21 s is left, with the brake assumed here (3 m/s2). The slope alone
takes 1.2 m/s2 of that. On a steeper one, with a weaker brake or a load, the limit may not be kept: that was not tried. Each
stood still for 4 s after its stop. In MANUAL version 1 let go of the brake with the stick, and the machine ran away (9.1 m/s
after 5 s). On the flat version 3 was tried once with each: none was longer than the table above.

- One lever, and wheel with travel lever, stop so quickly because the simulated machine stands when its lever is in the
  middle. A real one takes longer.
- With a wheel and a travel lever no script drives, so scripts that stop are noticed by the bridge, 3 s after it last heard
  the watchdog. The watchdog speaks twice a second, so HOLD comes 2.5 to 3 s after the scripts stop, and a little later on a
  slow link: 2.57 to 3.05 s in GitHub's nine runs. The longest here is a late HOLD, not a slower stop. **It is not a 2 s
  stop**: at 3 mph the machine goes on for 4 m. The 10 m `--fence-margin` it has unless told otherwise covers that; one of
  5 m leaves less than 1 m. A stop or an e-stop given meanwhile does not go through the scripts.
- With a brake that took 1 s to come on, the machine with pedals stood 1.95 s after its bridge was killed. The limit is 2 s:
  the brake's actuator has to be quick.
- **Not tried with these kinds**: the other faults of the table above, a steeper slope, a load, a stuck actuator, an autopilot that
  dies, and any real machine.

## Still open

1. **Never run on a machine.** The failsafe times (`FS_GCS_TIMEOUT` 0.5, `FS_TIMEOUT` 0.3) are below the ranges
   ArduPilot's documentation gives. Rover 4.7.3 takes them and keeps to them in its simulator; other versions have not
   been tried.
2. **No sensing of people on the machine unless it has a lidar and the program declares it** (30 below), and a people
   sensor that freezes is noticed only after 4 s (at 3 mph the machine takes up to 5.15 s and 5.93 m to come to rest after the
   freeze, and longer on a slow link);
   a Frigate that freezes behind it after about 3 s. One that crashes or loses its connection is noticed by the broker.
   People are kept safe by the cameras and phones of `dirtlathe sense`, if
   set up, and by the person with the RC kill. Without a lidar nothing on the machine sees anybody.
   **A single camera that dies is noticed only at Frigate's next statistics message**: a minute by default, 15 s at
   best (`mqtt: stats_interval: 15`). Until then its last picture stands. And a statistics message is believed until
   the next one comes: if Frigate stopped sending statistics while still answering, the old rates would stand.
3. **A slow position drift** is not seen: an RTK fix on a wrong solution, a base station that was moved, or a wrong
   `--origin` puts the fences in the wrong place with every check content. Check a known mark each time:
   `dirtlathe preflight --mark X,Y --marks FILE` reads the receiver on the mark, twice, ten minutes apart. **It is a
   check before the start, not a watch**: a base that is moved during the work is still not seen.
4. **With the kill relay absent** (`--kill-relay` not given) a stuck lever cannot be stopped by software.
5. **A blade measured from the machine's body** (`--blade-travel`) works its edge out from the command, so a stuck
   actuator cannot be seen.
6. **Actuators report nothing to dirtlathe.** A wrong position is noticed only by what the machine then does.
7. **The watchdog script is heard, not proved.** It says twice a second that it runs, which copy it is and which relay
   it watches, and the bridge gives the e-stop 3 s after the last time (`killWatchdogLost`). That it would cut the
   engine is shown only by the checklist's `kill -9`.
8. **The fence has a margin** for turning: 10 m unless `--fence-margin` says less.
9. **`slow` rules** change the next order, not the one being driven.
10. **`vda5050`, `nav2` and `opera` have weaker checks**: no stuck-lever or off-path check, a VDA 5050 robot may be
    silent for 35 s, and ROS odometry has no fix quality. An OPERA carrier's vessel that is already going up when a stop
    or e-stop comes goes all the way up and down again, with the carrier held. Not for this test.
11. **An unsecured broker** lets anybody on the network resume the machine. Use `dirtlathe broker`. The bridge
    refuses an open one on another computer; one on the machine's own computer is taken for a bench.
12. **"Not stopping" is judged at 0.10 m/s, by the autopilot's position.** With an RTK fix a standing machine's
    position moves a centimetre or two, far below that. On a poor fix (float, or 3D only with `--min-fix 3`) the
    estimate can wander faster than 0.10 m/s while the machine stands, and the engine would then be cut 1.5 s after
    a stop for nothing. That fails the safe way, and it has not been seen in the simulator (GPS lost, GPS jumping),
    but it has never been tried on a real receiver: **stop the machine a few times on the stands and at the field
    before trusting it**, and expect to restart the engine if the fix is poor. `dirtlathe stoptime --standing 120`
    measures how much the position of a standing machine wanders, by the same rule. It has not seen a real receiver
    either.
13. **The version of `kill_watchdog.lua`** is a number written in it by hand. The bridge refuses another number, and a
    copy from before it had one; a copy that somebody has edited and left the number alone is accepted.
14. **People located by phone still lean on the time of day at the moment a fix arrives**, to know how old the phone
    says it is. A clock that is wrong at that moment makes that one fix look older (a wider circle) or newer than it
    is, until the phone's next fix.
15. **A position that drops out more often than every 0.4 s** leaves no stretch long enough to measure a speed in,
    so a machine that does not stop is not found out by its speed for as long as that lasts (the autopilot's own
    failsafe and the fence still act). A position that is gone altogether, with the vehicle still heard, is not
    judged either: such a machine has its engine cut 2 s after the position went, unless it had been seen to stand.
    Until then **the RC kill is the stop for that.** "Seen to stand" asks for good positions: a machine whose fix
    went poor within about a second of an ordinary stop, and whose position then goes altogether for 2 s, has its
    engine cut though it stands.
16. **People sensors the site relies on have to be named** (`dirtlathe run --expect-sensor`), or one that never
    starts is not missed. The program does not say which sensors there are. Naming a sensor on a program with no
    rule about people (`proximity(...)`) prints a warning at startup and stops nothing.
17. **A vehicle not heard from for 3 s while driving loses its engine**, also when only its radio hiccuped: the
    bridge and the engine are started again. With a poor telemetry link this will be a nuisance; the alternative
    (hold, and leave the relay on) leaves a stuck lever unseen and unstopped.
18. **Handed back from the transmitter while it still rolls, a machine loses its engine.** Switched from MANUAL to HOLD at
    speed, it counts as one that was standing, so half a metre of braking is taken for creeping. That fails the safe way:
    bring it to a stand first, then hand it back.
19. **A creep of less than 0.3 m/s on a fix that never stays good for more than half a second** is not found out. After
    each drop the position is given that long to come back to where the machine is, and only what it creeps after that
    adds up. So with a fix that flickers a creep is found out later than with a steady one: at 0.2 m/s and a drop every
    1.5 s after about 6.5 s and 1.3 m, not 2.5 s and 0.5 m.
20. **A controller from before the `sender` name** (0.0.17 and older) sends heartbeats without one. Two of those look
    like one, so the machine cannot tell them apart. Use the same version on every computer. From 0.0.19 the name
    carries the version and the program, and a real machine does not go by another's; a sender that names neither is
    still taken.
21. **Whether a machine stands again is seen later, and a slow or poorly placed set-off is not seen at all**, for the
    one case in which the vehicle falls silent just then. After an ordinary stop from 1 mph the machine counts as
    standing 1.0 to 1.6 s after the stop (it was 0.6 to 1.1 s): heard from no more in the 0.4 to 0.5 s between, it
    loses its engine where it used to keep it. A machine that has stood and sets off slower than about 0.15 m/s (0.16
    at five reports a second) still counts as standing until it has gone half a metre and is cut for that, and so does
    any that sets off while the fix is not RTK fixed, until the rules for a poor fix cut it (4.9 s at 1 mph, 1.5 s at
    3 mph; at 0.2 m/s not within 30 s). The 15 cm are above a hand's width and the noise of a good position: no false
    "moving" in 20 simulated minutes each at 10, 5 and 3 reports a second with 1 to 2 cm of noise on each position and
    2 cm of slow wander; one spell of 1.3 s with 3 cm on each position at ten a second, and with 4 cm a standing machine
    is said to move a quarter of the time. Simulated, not measured on a receiver.
22. **A resume counts for 3 s, by two clocks.** The machine compares the time the resume says with its own clock.
    With the clocks more than 3 s apart no resume is taken at all (the safe way, and `preflight` compares them); with
    the machine's clock behind, one counts for that much longer.
23. **The second bridge is found by listening for one second**, before the vehicle is connected to. A first bridge
    that reports nothing in that second (it is four reports a second; a broker or link that holds them up) is not
    heard, and both then run. On the secured broker a machine may hear its own state only from 0.0.19 on: **set the
    broker up again with this version** (`dirtlathe broker`), or the second bridge is not found.
24. **The UM982 settings (`loader_um982.param`), the Pixhawk 6C's (`loader_pixhawk6c.param`) and the notes on the
    receiver's correction timeout and on the Raspberry Pi are read from documentation.** None has been tried on the
    hardware. On the Pixhawk the relay's output number (9, for the first FMU output) is ArduPilot's usual order and
    is not on the board's page: `preflight` reads the relay's settings, and only a meter says the pin switches.
25. **The RC kill and the stop button stop the engine and tell the autopilot nothing.** It goes on pushing the levers
    for up to 20 s, until the bridge stops the machine for not moving. An engine started again in that time drives
    off at once. The checklist says what to do first: `dirtlathe estop`, or stop the bridge.
26. **The heading is looked at before the drive, not during it.** `preflight` says whether the receiver gives one;
    the bridge does not watch for its loss. A second antenna that drops out while the first keeps its RTK fix leaves
    the autopilot to carry the heading on its gyros: the path error limit and the fence are what act then. Antenna
    offsets entered the wrong way round give a heading 180 degrees out, which only the checklist's line finds.

27. **A turn on the spot is found out about 3 s after the stop, and one slower than 5 degrees a second not at all**, and none is where the autopilot has no
    heading to report. The heading is the autopilot's: with a receiver that gives one it is measured, otherwise it
    is carried on the gyros. The stop button and the RC kill are the stop for a machine that turns and should not.
28. **A stop command that the broker took and then could not pass on is called undelivered**, and so is one whose
    echo is lost when the broker dies in that moment: `WAS NOT DELIVERED` then means "not known to be", and the
    stop on the machine is the answer either way.
29. **With the key in MANUAL the autopilot's relay is out of the kill circuit**, so that a person can drive the
    machine by its levers ([FIELD.md](FIELD.md)): nothing the software does stops the engine then, and the software
    cannot see the key. The same switch takes the power off the actuators' controllers, so a machine left in MANUAL
    does not drive itself; the stop button and the RC kill work in both positions. **A key switch, or a relay it operates,
    that sticks in the MANUAL position leaves the autopilot's relay out of the kill with the key in AUTO**, and nothing
    but part B of the checklist finds that.
30. **A lidar on the machine is an added layer, not a protection to rely on alone.** It is tried in the simulator only.
    What is known not to be covered:
    - It sees shapes in one plane or a narrow band, and not who or what they are: it stops for a post or a pile as for a
      person, and does not see somebody lying down, or in a hole, below that plane.
    - **Nearer than its shortest range it sees nothing**, and ArduPilot then reports nothing there. The machine has
      stopped by then and stays stopped, but a resume given with somebody that close goes through: look before a resume.
    - Dust, rain, fog, a dirty window or low sun can blind it, or make it see things. A window that is covered may read as
      "nothing near" while the sensor says that it works.
    - **ArduPilot sends no distances when it sees nothing**, so if the distances alone are lost on the way (a radio
      link with no room for them) that looks like a clear view. Connect the machine computer by cable.
    - With two lidars ArduPilot says only that one of them works. The bridge warns at the start and does not notice when
      the other fails.
    - The parts of the machine it must not see have to be masked (`PRX1_IGN_ANG1`, `PRX1_IGN_WID1`), and in a masked
      direction it is blind.
    - While a person drives the machine by the transmitter the bridge keeps its hands off, for the lidar too.
    - Only `dirtlathe mavlink` reads it. `vda5050`, `nav2` and `opera` do not start for a machine that declares one.
31. **The tilt stop sees a slope once the machine is on it**, not before: it is no substitute for keeping machines off
    ground that is too steep, and it cannot see an edge that gives way. It goes by the autopilot's idea of level, so one
    mounted askew reads wrong (the checklist holds a level against it). The 25 % it uses when the program states no
    `max_slope` is a cautious guess and no machine's rating. A blade, a raised bucket, soft ground and a turn all lower what
    a machine can stand on. `vda5050`, `nav2` and `opera` do not look at the lean. While a person drives by the
    transmitter the bridge keeps its hands off, for the lean too.
32. **`proximity(machine, machine)` goes by the positions the machines report**, each up to a second old and measured to
    its antenna, not its edge. Leave room for both machines' lengths and for the longest stop.
33. **For a machine with pedals, and a dozer, the engine's kill is not a stop.** It rolls on until the brake is applied, so the
    brake has to come on by a spring when its power is cut, and that power has to go through the kill. dirtlathe cannot see
    whether it was built so: try it, with the engine off and then at 1 mph.
34. **`dirtlathe sicklidar` has never run against a real SICK TiM571**, only a stand-in made from the same documents, so
    a mistake in reading them would be in both. The bench test ([SICK_LIDAR.md](SICK_LIDAR.md)) is there to find it. A beam
    that comes back with nothing counts as "nothing there", also for a thing too dark to see; a covered window that gives
    nothing in any direction is said on the screen and does not stop the machine. It is blind over the 90 degrees behind it,
    and nothing warns of that but its first lines.
