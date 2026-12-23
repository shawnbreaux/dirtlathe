# Pre-field-test checklist

Print it. One person reads, one does. **Any box that cannot be ticked ends the test for the day.**

From parts to here: [FIELD_SETUP.md](FIELD_SETUP.md). In the commands below `site.dirt` stands for your program and `dz1`
for the machine's name in it: `first_drive.dirt` and `loader` if you come from there.

Date ____________  Place ____________________________  Machine ____________________

Holds the RC kill, and does nothing else ____________________  At the computer ____________________

## A. At home, before anything is loaded

- [ ] The ArduPilot simulator tests pass with this version: `pytest -k sitl` (how: `tests/test_sitl_faults.py`)
- [ ] `dirtlathe check site.dirt` has no errors, and `max_speed` is **1 mph**
- [ ] Boundary and exclusion zones drawn on the map match the real field
- [ ] Every `BY HAND` patch the program names (`dirtlathe sim site.dirt` prints them first) has somebody to cut,
      fill and compact it: no machine will. (`first_drive.dirt` names no ground surfaces, so `sim` cannot run on it,
      and it has nothing to cut by hand: tick it)
- [ ] This version's `kill_watchdog.lua` is on the autopilot's SD card, copied again after **every** update of
      dirtlathe (the bridge refuses any other version), autopilot restarted
- [ ] The bridge has been started once and the autopilot restarted after it (it will not arm before)
- [ ] The broker is the secured one (`dirtlathe broker`), not an open one
- [ ] Clocks of the site computer and the machine's computer are within 2 s
- [ ] `dirtlathe preflight site.dirt --machine dz1 --vehicle PORT --origin LAT,LON --kill-relay 0` says `NOT OK` to
      nothing but the fix (indoors there is none), and every `look` has been looked at. It reads the autopilot's
      settings and changes nothing; the wiring is B's to prove

## B. Wiring, engine off, with a meter

For each line: do it, and see that the circuit goes to "engine stops".

- [ ] Stop button on the machine pressed
- [ ] RC kill thrown
- [ ] RC transmitter switched off
- [ ] Relay's signal wire pulled off
- [ ] Autopilot unplugged
- [ ] Machine computer unplugged: within 2 s. Measured ______ s
- [ ] Bridge killed with `kill -9`: within 2 s. Measured ______ s
- [ ] `dirtlathe estop` pressed. Measured ______ s
- [ ] Ground-to-kill engines: the kill wire itself checked from end to end (broken, it stops **nothing**)
- [ ] The stop button works with the autopilot's relay held closed by hand (a welded contact)
- [ ] The relay is not an "active-low" board

The times can be taken by the computer, for the stops that go through the autopilot (`dirtlathe stoptime`, below E):
engine off, the machine stands, so only "relay off" counts here.

## C. Tracks off the ground on rated stands, engine running, nobody within 10 m but at the button

- [ ] Every row of B that stops the engine does so with it running: button, RC kill, transmitter off, `estop`
- [ ] Levers go to neutral and the tracks stand still when the autopilot is in HOLD, and when it is disarmed
- [ ] Left is left, right is right, forward is forward
- [ ] GPS antenna unplugged while the tracks run on an order: they stop within 2 s. Measured ______ s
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
- [ ] The whole of `dirtlathe preflight`, with `--broker`: nothing `NOT OK`
- [ ] The bridge printed the fences it uploaded, and says `restartNeeded`, not `ok`
- [ ] `--fence-margin` is as small as the machine can turn in: ______ m
- [ ] `--kill-relay` is given; DLK_RELAY on the autopilot is that relay
- [ ] With cameras: Frigate has `mqtt: stats_interval: 15`, and `dirtlathe sense` has been running for a minute (each
      camera is "unknown", and the site stopped, until Frigate has reported its picture rate)
- [ ] Bucket or blade empty, and just off the ground
- [ ] The machine standing, RTK fixed: `dirtlathe stoptime --vehicle PORT --standing 120` says it would be taken for
      standing still. Longest run at 0.10 m/s or faster ______ s (under 1.0), spread ______ m (under 0.5)

## E. First movement: open ground, 1 mph, 10 m straight, no digging

`dirtlathe drive site.dirt --machine dz1 --to X,Y` gives it that line to drive, and nothing to dig: it waits for
`dirtlathe resume` and then sets off at once. [FIELD_SETUP.md](FIELD_SETUP.md) has every command in order.

**Nobody walks up to it while it moves**: every stop here is given from a distance (the button was tried in C). Mark
where the track is when the stop is given, and measure to where it ends once the engine is off.

| Stop | Time, s (2 at most) | Distance | OK |
|---|---|---|---|
| RC kill | | | [ ] |
| `dirtlathe estop` | | | [ ] |
| `dirtlathe delay site.dirt safety` | | | [ ] |
| Broker stopped | | | [ ] |
| Bridge killed with `kill -9` | | | [ ] |
| RTK corrections switched off at the base | | | [ ] |
| Transmitter switched to MANUAL | | | [ ] |

The computer can take the times and distances, from the autopilot's own reports, on a telemetry port the bridge does
not use. It only listens, and nothing it prints replaces looking at the machine:

```
dirtlathe stoptime --vehicle PORT --record stops.jsonl --name "RC kill"                    # Enter as you throw it
dirtlathe stoptime --vehicle PORT --record stops.jsonl --name estop --do "dirtlathe estop site.dirt --broker ..."
dirtlathe stoptime --show stops.jsonl                                                      # this table, filled in
```

Measure the first two stops with a tape and a stopwatch as well, and go on with the computer's numbers only if they
agree. A row that says "by hand" was not measured (its position was lost).

- [ ] After **every** one of these, put right what was wrong and wait a minute: the machine does **not** move
- [ ] It moves again only after `dirtlathe resume` (after an e-stop: `dirtlathe estop site.dirt --release`,
      then bridge, engine, resume)
- [ ] Driven by hand toward the fence, then given an order outside it: the order is refused
- [ ] The same stops again with the bucket loaded, and on the steepest ground it will work on

Longest time ______ s. Longest distance ______. **Keep people at least five times that distance away.**

## F. While it works

- [ ] The kill holder sees the whole machine all the time, and throws the kill when anything looks odd. Asking comes after
- [ ] Nobody walks up to the machine until the **engine** is off and the button is pressed
- [ ] The kill is tried again after every break, every battery change and every change of software

## G. Afterwards

- [ ] Engine off, button pressed, autopilot unplugged, bucket on the ground
- [ ] Logs saved: the bridge's and controller's output, the `--record` files, the autopilot's SD card

Signed ____________________  ____________________
