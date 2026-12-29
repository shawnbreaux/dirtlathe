# Pre-field-test checklist

Print it. One person reads, one does. **Any box that cannot be ticked ends the test for the day.**

From parts to here: [FIELD_SETUP.md](FIELD_SETUP.md). In the commands below `site.dirt` stands for your program and `dz1`
for the machine's name in it: `first_drive.dirt` and `loader` if you come from there.

**Every command that talks to the site takes `--broker`**, left out below to keep the lines short: `estop`, `delay`
and `resume` take `--broker mqtts://supervisor@site-server`, `drive` takes `--broker mqtts://controller@site-server`,
and `preflight` and `mavlink` on the machine's computer take `--broker mqtts://dz1@site-server` (the machine's own
name), and `sense`, with cameras, takes `--broker mqtts://sensors@site-server`. Without it `preflight` leaves out its
broker, e-stop and clock lines, and the others look for an open broker on their own computer and end with
`cannot reach`.

Date ____________  Place ____________________________  Machine ____________________

Holds the RC kill, and does nothing else ____________________  At the computer ____________________

## A. At home, before anything is loaded

- [ ] The ArduPilot simulator tests passed for this version: the `sitl` job of its release on GitHub, or from a
      clone of the repository with ArduPilot's simulator built (how: `tests/test_sitl_faults.py`). Installed with
      pip there are no tests to run
- [ ] `dirtlathe check site.dirt` has no errors, and `max_speed` is **1 mph**
- [ ] The machine's `max_slope` is stated in the program, from its manual and no more than the ground of the test
      needs: ______ % (without it the bridge stops the machine at 25 %, a figure that knows nothing of the machine)
- [ ] Boundary and exclusion zones drawn on the map match the real field
- [ ] Every `BY HAND` patch the program names (`dirtlathe sim site.dirt` prints them first) has somebody to cut,
      fill and compact it: no machine will. (`first_drive.dirt` names no ground surfaces, so `sim` cannot run on it,
      and it has nothing to cut by hand: tick it)
- [ ] This version's `kill_watchdog.lua` is on the autopilot's SD card, copied again after **every** update of
      dirtlathe (the bridge refuses any other version), autopilot restarted
- [ ] The broker is the secured one, set up by this version (`dirtlathe broker`), not an open one (the bridge
      refuses an open one on another computer unless `--allow-open-broker` is given: do not give it)
- [ ] The bridge has been started once and the autopilot restarted after it (it will not arm before)
- [ ] `dirtlathe --version` says the same on the site computer and the machine's computer, and both have the same
      copy of the program (a machine does not go by a controller of another version or program, and says so)
- [ ] Clocks of the site computer and the machine's computer are within **1 s** (a resume counts for 3 s by the
      machine's clock, and an order that says no time is refused)
- [ ] `dirtlathe preflight site.dirt --machine dz1 --vehicle PORT --origin LAT,LON --kill-relay 0` says `NOT OK` to
      nothing but the fix, the autopilot's position and the receiver's heading (indoors there are none), and every
      `look` has been looked at. It reads the autopilot's
      settings and changes nothing; the wiring is B's to prove

## B. Wiring, engine off, with a meter

For each line: do it, and see that the circuit goes to "engine stops".

- [ ] Stop button on the machine pressed
- [ ] RC kill thrown
- [ ] The kill's own transmitter switched off (the RC kill's, not one that steers through the autopilot)
- [ ] Relay's signal wire pulled off
- [ ] Autopilot unplugged
- [ ] Machine computer unplugged: within 2 s. Measured ______ s
- [ ] Bridge killed with `kill -9`: within 2 s. Measured ______ s
- [ ] `dirtlathe estop site.dirt` given. Measured ______ s. Then: the bridge stopped (Ctrl-C), the e-stop released
      (`--release`), the bridge started again. A pressed e-stop is kept by the broker and keeps the relay off, and
      a second bridge does not start beside the first
- [ ] Ground-to-kill engines: the kill wire itself checked from end to end (broken, it stops **nothing**)
- [ ] The stop button works with the autopilot's relay held closed by hand (a welded contact)
- [ ] The relay is not an "active-low" board
- [ ] Every row above was done with the key in **AUTO** (a key switch or relay stuck in MANUAL shows only here: the
      engine circuit then does not open when the autopilot or the bridge is stopped). The key comes out in both
      positions, and with its wire to the actuators' relay pulled off in AUTO, their controllers have no power
- [ ] In **MANUAL**: the actuators' controllers have no power; the circuit stays at "engine runs" with the bridge
      stopped and the autopilot unplugged; and the stop button, the RC kill and the kill's transmitter switched off
      each still take it to "engine stops"

The times can be taken by the computer, for the stops that go through the autopilot (`dirtlathe stoptime`, below E):
engine off, the machine stands, so only "relay off" counts here.

## C. Tracks off the ground on rated stands, engine running, nobody within 10 m but at the button

- [ ] Every row of B that stops the engine does so with it running: button, RC kill, the kill's transmitter off, `estop`
- [ ] Levers go to neutral and the tracks stand still when the autopilot is in HOLD, and when it is disarmed
- [ ] Left is left, right is right, forward is forward
- [ ] The receiver's **main** antenna (or its cable to the autopilot) unplugged while the tracks run on an order (with
      two antennas, the second one alone takes the heading and leaves the position): they stop within 2 s. Measured ______ s. About 2 s
      after that the bridge says `NO POSITION` and **cuts the engine** (it cannot see the machine stand): expected
- [ ] A second `dirtlathe mavlink` for the same machine, started while the first runs, ends at once ("another bridge
      already reports"), and the first is undisturbed
- [ ] An actuator unplugged with its lever pushed: the **button** stops the tracks
- [ ] On an order, `dirtlathe delay site.dirt safety` five times: the tracks stop each time and the engine **keeps running**
      (if it is cut, the bridge says `STILL MOVING`: the position wanders, or the levers do not return. Find out which)
- [ ] The operator-presence switch and the parking brake still work, or it is written down here why not: ______________

## D. At the field, engine off

- [ ] Nobody within 15 m (50 ft) of where the machine can go, fence margin included; ways in closed or watched
- [ ] No children or animals. Everyone has been told what the kill is and who holds it
- [ ] Buried lines marked (in the US: call 811 days before). Overhead lines, slopes and drop-offs inside the fence: none
- [ ] GPS antenna on a known mark: reads within 5 cm. Off by ______
- [ ] The same mark again after 10 minutes: within 5 cm. Off by ______
      (`dirtlathe preflight ... --mark X,Y --marks marks.jsonl` reads it both times, and is content only with both)
- [ ] With a receiver that gives the heading: the machine standing along a staked line of known bearing,
      `preflight`'s "receiver's heading" is within 5 degrees of it. Line ______ Read ______ (antenna offsets entered
      the wrong way round read 180 degrees out, and nothing else finds that). **Before the bridge is started**:
      `preflight` cannot share the autopilot's port with it, and a machine moved with the bridge running has its
      engine cut
- [ ] `preflight`'s "lean" agrees with a level held against the machine's frame, along it and across it: within 2 %.
      Read ______ % Level ______ %. A machine that reads wrong is stopped on good ground, or not on bad
- [ ] The whole of `dirtlathe preflight`, with `--broker`, and with `dirtlathe drive` already waiting at the site
      computer so that the clocks are compared: nothing `NOT OK`, and `clocks` says `ok`
- [ ] The machine was brought to its place by hand: bridge stopped, key in MANUAL, actuators unpinned. Now the pins
      are back in, the key is in **AUTO** and out of the switch, and nobody is on the machine: **before the bridge is
      started**
- [ ] The bridge printed the fences it uploaded (`uploaded N fence polygon(s)`) and `kill relay 0 on`, and the
      machine does not go before a person's resume: `drive` says `stopped (...)`, never `ok, driving`. (The bridge
      itself prints `stopped (...); it needs dirtlathe resume` whenever what stops it changes: `heartbeatLost`
      when it is started before `drive`, and nothing when `drive` was already waiting)
- [ ] `--fence-margin` is as small as the machine can turn in: ______ m
- [ ] `--kill-relay` is given; DLK_RELAY on the autopilot is that relay
- [ ] With cameras: Frigate has `mqtt: stats_interval: 15`, and `dirtlathe sense` has been running for a minute (each
      camera is "unknown", and the site stopped, until Frigate has reported its picture rate)
- [ ] With a SICK TiM571: its bench test ([SICK_LIDAR.md](SICK_LIDAR.md)) ended with PASSED on ____________, before it was
      mounted, and `dirtlathe sicklidar` is running. With its program stopped (Ctrl-C): `lidarSilent` within 2 s
- [ ] With a lidar on the machine (`lidar_stop` in the program): `preflight`'s "lidar" is `ok`. Engine off, the bridge
      running, a person walks round the machine just inside `lidar_stop`, once upright and once crouching: the bridge
      says `lidarObstacle` on every side. Blind on: ______________. Its cable pulled: `lidarSilent` within 2 s
- [ ] Bucket or blade empty, and just off the ground
- [ ] The machine standing, RTK fixed: `dirtlathe stoptime --vehicle PORT --standing 120` (on a port the bridge
      does not use, `/dev/ttyACM1` on the boards of the kit) says it would be taken for
      standing still. Longest run at 0.10 m/s or faster ______ s (under 1.0), spread ______ m (under 0.5)

## E. First movement: open ground, 1 mph, 10 m straight, no digging

`dirtlathe drive site.dirt --machine dz1 --to X,Y` gives it that line to drive, and nothing to dig: it waits for
`dirtlathe resume` and then sets off at once. [FIELD_SETUP.md](FIELD_SETUP.md) has every command in order.

**Nobody walks up to it while it moves**: every stop here is given from a distance (the button was tried in C). Mark
where the track is when the stop is given, and measure to where it ends once the engine is off.

**The RC kill and the button stop the engine and tell the autopilot nothing.** It goes on pushing the levers for up
to 20 s, until the bridge stops the machine for not moving (`vehicleNotMoving`). An engine started again in that
time drives off at once. After either: give `dirtlathe estop`, or stop the bridge, **before** the kill is released,
the engine is touched or anybody goes to the machine.

| Stop | Time, s (2 at most) | Distance | OK |
|---|---|---|---|
| RC kill | | | [ ] |
| `dirtlathe estop` | | | [ ] |
| `dirtlathe delay site.dirt safety` | | | [ ] |
| Broker stopped | | | [ ] |
| Bridge killed with `kill -9` | | | [ ] |
| RTK corrections switched off at the base (see below: not 2 s) | | | [ ] |
| Transmitter switched to MANUAL (only with a receiver on the autopilot) | | | [ ] |

**Corrections switched off** is not a 2 s stop. The bridge holds when the receiver stops saying "RTK fixed", and a
receiver goes on saying it for a time of its own after the corrections end (on a Unicore receiver the time set with
`CONFIG RTK TIMEOUT`). Write down what the receiver is set to: ______ s. The row is passed when the machine is held
within that time plus 2 s (`stoptime` takes that as `--limit SECONDS`, and waits 15 s at most: with a longer
timeout, time the row by hand). **Transmitter to MANUAL** applies only where an RC receiver is wired to the autopilot;
with the RC kill as the only radio, strike the row out.

The computer can take the times and distances, from the autopilot's own reports, on a telemetry port the bridge does
not use. It only listens, and nothing it prints replaces looking at the machine:

```
dirtlathe stoptime --vehicle PORT --record stops.jsonl --name "RC kill"                    # Enter as you throw it
dirtlathe stoptime --vehicle PORT --record stops.jsonl --name estop --do "dirtlathe estop site.dirt --broker ..."
dirtlathe stoptime --show stops.jsonl                                                      # this table, filled in
```

`--do` runs its command on the computer `stoptime` runs on. On the secured broker a machine's own name may not
send an e-stop, a stop or a resume (the command then ends with `WAS NOT DELIVERED`), and the supervisor's password
does not belong on the machine's computer. So give the e-stop at the site computer, and press Enter in `stoptime` as
it is given; `--do` is for a `stoptime` that runs where the supervisor's password is.

Measure the first two stops with a tape and a stopwatch as well, and go on with the computer's numbers only if they
agree. A row that says "by hand" was not measured (its position was lost). The computer's time is meant to be up to
about 0.2 s long, never short. **0.0.21 and older could be 0.2 s short: add 0.2 s to their times**, so there a stop
passes at 1.8 s, not at 2.

- [ ] After **every** one of these, put right what was wrong and wait a minute: the machine does **not** move
- [ ] It moves again only after `dirtlathe resume site.dirt`, and after a stop that ended the order only with a new
      one. A work stop (`delay`) keeps the order: the resume is enough. A stopped broker ends it (`drive` says
      `THE ORDER IS OVER`), and so does the bridge's restart, which an e-stop, a killed bridge and an RC kill
      each need. Then, in this order: stop the bridge if it still runs (Ctrl-C); release the e-stop if it was
      pressed (`dirtlathe estop site.dirt --release`); start the broker if it was stopped, then the bridge; start
      the engine;
      end the old `drive` (Ctrl-C) and start a new one; resume
- [ ] An order to a point outside the fence is refused: `dirtlathe drive site.dirt --machine dz1 --to X,Y` with a
      point beyond the work area and its `--fence-margin`, but within 60 m of the machine (`drive` takes none
      farther), and then the resume. The machine does not move, the
      bridge prints `order ... failed: orderOutsideWorkArea`, and `drive` says `stopped (orderFailed)` and `THE ORDER
      IS OVER`
- [ ] With a lidar: an **empty cardboard box**, not a person, put in its way 15 m ahead: it slows, and stops short of it.
      Lidar to box ______ (`lidar_stop` is ______). A resume with the box still there does nothing
- [ ] The same stops again with the bucket loaded, and on the steepest ground it will work on

Longest time ______ s. Longest distance ______. **Keep people at least five times that distance away.**

## F. While it works

- [ ] The kill holder sees the whole machine all the time, and throws the kill when anything looks odd. Asking comes after
- [ ] Nobody walks up to the machine until the **engine** is off and the button is pressed
- [ ] The kill is tried again after every break, every battery change and every change of software

## G. Afterwards

- [ ] Engine off, button pressed, bucket on the ground
- [ ] Logs saved, **before the autopilot is unplugged** (`--vehicle` reads its settings): the bridge's and
      controller's output, the `--record` files, the autopilot's SD card
      (`dirtlathe fieldlog DAYS bridge.log drive.log wire.jsonl stops.jsonl marks.jsonl first_drive.dirt --vehicle PORT`
      puts them in one dated folder, with the versions and the autopilot's settings; the SD card's logs are added by hand)
- [ ] `dirtlathe learn RUNS DAYS --label "..."` run, its report read, and every finding either explained on the run
      sheet or written down as something to repair **before the next test**
- [ ] Autopilot unplugged

Signed ____________________  ____________________
