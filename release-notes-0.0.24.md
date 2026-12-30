Fixes for faults that could miss a person or a stop. **None of this has run on a real machine yet**; it is tested in simulation, ArduPilot Rover's simulator included. A release is not clearance for a field test: docs/FIELD_CHECKLIST.md comes first. Also on PyPI: `pip install dirtlathe`.

**Do not use 0.0.23 or older on a machine.** 0.0.23 has 17 faults, most of them ways to miss a person or a stop. Another AI model found them; each was checked against the code and fixed with a test that fails on the code before. All are fixed here. The table "Failure by failure" in docs/SAFETY.md lists them, marked *(fault list, 30 Dec)*. More were found while checking this release, by running tests that are not run on GitHub and by two more AI reviews. They are fixed too, marked *(release check, 30 Dec)*.

## Before you run a real machine with this release
- **Put this version on every computer of the site.**
- **Run `dirtlathe check` on every program again.** It is stricter, and may refuse a program that passed before.
- **Copy `drive_controls.lua` (version 4) to the autopilot's SD card, again if you took an earlier copy from GitHub.** Only a machine with one lever or joystick, pedals, or a dozer's controls needs it. `dirtlathe fieldkit` writes the file, and `dirtlathe preflight` names an old copy.
- Coming from 0.0.23, the broker's files, the watchdog script (`kill_watchdog.lua`) and the autopilot's settings for a machine with two levers are unchanged. Coming from 0.0.22 or older, read the notes of the releases between as well: each machine needs its `max_slope`.

## Fixed: people and stops
- A report from a people sensor with a radius below 0 no longer moves the person away. One without its sensor's name counts as a person everywhere, instead of being thrown away.
- `dirtlathe obstacle` says "stops" only when the controller's stop was heard. A find whose place is given as text stops the work instead of raising an error.
- A VDA 5050 robot that missed a pause gets it again. One that is on another map has no position here, and is stopped.
- An OPERA carrier no longer raises its vessel into an e-stop. An OPERA excavator does not move without an angle for each joint.
- An OPERA excavator's bridge heard no stop and no controller while it planned an order (0.6 s to 3 s and more), and dropped every order that took over 0.8 s to plan. It now listens all the while. An old goal that OPERA's controller accepts late, after a stop or a newer one, no longer moves the machine, and a damaged order fails. Tried with OPERA's own ROS 2 packages in simulation, never on an OPERA machine.
- An order stamped more than 5 s ahead is refused. One that makes no sense ends the order before it, instead of being thrown away while the machine goes on.
- Rare cases: the controller refuses an old resume, as the machines do. An old "person, far away" no longer takes the place of a person seen near or everywhere. The OPERA bridge can no longer freeze when ROS answers at once. A find with an absurd size stops the work.
- A request that says it is -1 bytes long can no longer fill the console's memory, and one damaged phone entry no longer keeps the console, its e-stop included, from starting.

## New
- **`dirtlathe controls`**, and settings for four more kinds of drive control besides two levers: one lever or joystick, a wheel with a travel lever, a wheel with pedals, and a dozer's. Tried on ArduPilot's real firmware in its simulator, with a simple simulated machine.
- **`drive_controls.lua`**, a second script for the autopilot, works the controls that ArduPilot cannot. It brakes a machine with pedals, or a dozer, that passes its `max_speed`.
- **`dirtlathe sicklidar`** reads a SICK TiM571 lidar for `lidar_stop`. **It has never run against a real SICK.**
- `dirtlathe stoptime` and `preflight` connect again to an autopilot that has been mute for 6 s, and say so.

## Stop times, in the simulator only
Measured again on this code; the longest seen are in docs/SAFETY.md. Plan distances around those.
- At 3 mph a frozen people sensor took up to 5.15 s and 5.93 m (it said 5.13 s).
- Down a 12 % slope, a dozer whose bridge is killed stood after up to 1.79 s, against 2 s allowed. A steeper slope, a load or a weaker brake was not tried.
- A machine with a wheel and a travel lever goes on for up to 4.21 m if the scripts on its autopilot stop.
- GitHub's three runs of the released code were a little longer than docs/SAFETY.md says in a few places, all under 2 s; the page gets them at its next change: with the bridge killed, a wheel and travel lever took 1.22 s and 1.54 m (the page says 1.19 s, 1.47 m) and one lever 1.05 s and 1.32 m; with the scripts stopped, pedals went on for 1.01 m (0.95 m); on the 12 % slope the stick let go of took 1.18 s and 1.23 m (1.13 s, 1.21 m).
- A real machine may take longer. Start at 1 mph.

See CHANGELOG.md for the full history.
