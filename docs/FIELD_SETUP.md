# From parts to the first bench run

For a stand-on mini track loader: an ArduPilot autopilot (Matek H743 or Holybro Pixhawk 6C), an actuator on each drive
lever, an RTK receiver (Unicore UM980 or UM982), a fail-safe engine relay, a Raspberry Pi on the machine and a laptop as the site computer. It ends
where [FIELD_CHECKLIST.md](FIELD_CHECKLIST.md) begins. What can go wrong and what is not handled is in
[SAFETY.md](SAFETY.md); the engine kill's wiring is in [FIELD.md](FIELD.md).

**None of this has been done on a machine.** The settings and commands are tried in ArduPilot Rover 4.7.3's own simulator.
Pin numbers and port names are from ArduPilot's and the makers' pages, as of December 2026: check them on your board.

## The parts chosen, and why

Looked at again on 29 December 2026: prices, stock and what else there is. Prices are the sellers' that day, without
tax, freight or duty. **This is a plan, not an order: the design is still being worked on, and none of these parts has
been bought or tried.**

| Part | Choice | Why | Looked at, and not taken |
|---|---|---|---|
| Autopilot | [Holybro Pixhawk 6C](https://holybro.com/products/pixhawk-6c), $199 alone, $219.99 with the PM06 power module | The cheapest board with a settings file here. A dearer one adds spare sensors, and what stops the machine is the engine's relay, on any board | Pixhawk 6X, from $388.99 and sold out: a third motion sensor. Cube Orange+, [$545.99 and back-ordered](https://www.getfpv.com/electronics/autopilot-systems/cubepilot-the-cube-orange-standard-set.html). Matek H743: discontinued (below) |
| Position and heading | A Unicore UM982 with two antennas, as [Holybro's set](https://holybro.com/products/h-rtk-unicore-um982), $249.99 with both antennas and the cables for the Pixhawk | One receiver gives the position and the heading, standing still too | [ArduSimple's kit](https://www.ardusimple.com/product/gnss-compass-starter-kit/) with the same receiver, 399 €: take it if Holybro's is sold out, as it was at three resellers that day |
| Corrections | A base station of your own: a second set of the same, $249.99 | It needs no mobile data and nobody's account, the two receivers are one make, and the base is a spare for the machine | ArduSimple's UM980 board (223 €) with an antenna (98 €): works as well, costs more, no spare. Alabama's network (ALDOT): lists disagree on whether it is free, and it needs steady mobile data at the field. A [$90 receiver of another make](https://www.waveshare.com/lg290p-gnss-rtk-module.htm) (Quectel LG290P): with it at one end and another make at the other, [one user got no further than RTK float](https://community.sparkfun.com/t/cant-get-better-than-rtk-float-with-the-sparkfun-lg290p-gnss-rtk-breakout-module/67085), and at float the machine does not drive |
| Moved by hand | A key switch, MANUAL and AUTO, with the key out in both positions, for example [AutomationDirect GCX1420](https://cdn.automationdirect.com/static/specs/centskeyswitches.pdf), $24 with one normally open contact; the second contact block is extra | It works with every computer off, takes the power from the actuators, and the key locks it | A radio transmitter on the autopilot: the bridge's relay would still have to be on. A plug pulled by hand: nothing locks it |

**On the Pixhawk 6C page choose the sensors "ICM42688 + BMI088".** Holybro says the other set (BMI423 + LSM6DSK320X)
needs another firmware, and nothing here has been looked at for it.

**For which machines.** The three choices are the same for everything dirtlathe is meant to drive; what changes is:

| Machine | What changes |
|---|---|
| Tracks or wheels that turn on the spot (mini loader, skid steer, track loader, dozer) | Nothing with two levers. With one joystick, or a dozer's controls, a second settings file and a script: [DRIVE_CONTROLS.md](DRIVE_CONTROLS.md) |
| Wheels or a frame that steer (truck, wheel loader, grader, scraper, roller) | It cannot turn on the spot, and drives one way only for now: a person has to turn it round. It needs a second settings file from the kit ([DRIVE_CONTROLS.md](DRIVE_CONTROLS.md)). If the frame bends in the middle, both antennas go on the same half |
| An excavator | The antennas on the house give the way the house faces, not the tracks. ArduPilot drives the tracks at most; the digging is another controller's ([MACHINES.md](MACHINES.md)) |
| 24 V electrics (common on large machines) | The power module takes it (2 to 14 lithium cells, up to 58.8 V). **The relays, the RC kill's supply, the actuators and their controllers have to be 24 V ones**, or run from a converter |
| Controls worked by valves or over the machine's own network | The key's AUTO relay feeds the valves or the box that sends the messages. If the maker fitted a switch between operator and remote control, use that one and leave it as it is |
| A rented machine | Everything has to come off again: clamps, and a plug-in lead between the solenoid's own plugs in place of a cut wire. Ask first, in writing |

## Four things to settle before buying or wiring

- **Which autopilot.** The files here were written for a Matek H743. Its maker says the H743 boards were
  discontinued in June 2026, that none are in stock, and that nearly all sold new since are counterfeit (read on
  its site, 24 December 2026). The one planned is the Pixhawk 6C (above). `loader_pixhawk6c.param` is the same setup for a Holybro Pixhawk 6C with a UM982:
  the relay on the first "FMU PWM OUT" (pin 50), no safety switch to wait for, its own compass switched off, and
  its second USB port for `stoptime`. **It has not been tried on a board**: it is read from ArduPilot's page for
  the board and Holybro's list of its ports. Power it from a power module on `POWER1`, not from the Pi's USB.
- **Where the heading comes from.** The Matek H743 has no compass on it, and a UM980 has one antenna: it says where the
  machine is, not which way it faces. A machine on tracks turns on the spot, so this matters. Either
  - a receiver with two antennas (a Unicore **UM982**, both antennas on the machine a fixed distance apart): `GPS1_TYPE`
    25 and `EK3_SRC1_YAW` 2, with the antennas' offsets as
    [ArduPilot describes](https://ardupilot.org/copter/docs/common-gps-for-yaw.html).
    `loader_um982.param` (below) holds these settings. **ArduPilot gives no heading, and does not say why, when the
    distance between the antennas by those offsets differs from what the receiver measures by more than a fifth** (read in
    the source of Rover 4.7.3): measure it, to the middle of each antenna; or
  - a compass on the autopilot's I2C port, on a mast well away from the engine and the steel, calibrated on the machine
    with the engine running; or
  - neither (`EK3_SRC1_YAW` 8): ArduPilot then works the heading out from movement. It has none until the machine has been
    driven by hand, and at 1 mph there is little movement to work with. **Do not count on it.**

  `dirtlathe preflight` says which one the autopilot is set to, and says `NOT OK` to a compass that is not there, to
  the receiver's heading with a one-antenna receiver set up (`GPS1_TYPE` 24), and to a receiver that reports none
  (an antenna without sky, or its offsets not set).
- **How the machine is moved by hand.** With the engine kill wired as [FIELD.md](FIELD.md) describes, the engine runs
  only while the bridge holds its relay on, and the bridge cuts it when the machine moves unasked: a person cannot
  drive it off a trailer. FIELD.md's key switch (MANUAL takes the autopilot's relay out of the kill circuit and the
  power off the actuators' controllers, by a relay) is what makes that possible. Fit it with the rest of the kill, and
  find out how the engine stops before buying it: that decides its contacts.
- **How the actuator's controller behaves when its signal stops.** dirtlathe keeps the autopilot sending the neutral pulse
  when it is disarmed. If the autopilot loses power there is no pulse, and a Pololu Jrk then stops its actuator **where it
  is**, lever pushed. Set the controller to return to neutral on a lost signal if it can; the engine's relay is what
  stops the machine either way.

## 1. The autopilot

`dirtlathe fieldkit DIR` writes the files named here into a folder: `first_drive.dirt`, `loader.param`,
`loader_um982.param`, `loader_pixhawk6c.param` the `controls_*.param` for machines without two levers,
and this version's two scripts, `kill_watchdog.lua` and `drive_controls.lua`. Installed with pip there is no `examples/` folder.

1. Load **ArduPilot Rover 4.7.3** (the version SAFETY.md was measured on) for your board.
2. Load [`loader.param`](../examples/field/loader.param), and read its comments: outputs 1 and 3 are the
   levers, 11 the engine's relay. It sets no heading source, because that is the choice above. For a UM982 with two
   antennas load [`loader_um982.param`](../examples/field/loader_um982.param) after it, and **measure the antenna
   offsets on the machine**: the file's are placeholders. Until a heading source is set, `preflight` says `NOT OK` to
   the heading. On a Pixhawk 6C load [`loader_pixhawk6c.param`](../examples/field/loader_pixhawk6c.param) alone:
   it holds all of it, the UM982's settings included, with the relay on output 9 (the first FMU output).
   **Loading either UM982 file again, after an update for example, puts the placeholder offsets back**: enter the
   measured ones again and repeat the checklist's heading check.
3. Copy `kill_watchdog.lua` to `APM/scripts/` on the SD card, and restart. A machine without two levers needs more here:
   [DRIVE_CONTROLS.md](DRIVE_CONTROLS.md).
4. The engine's relay has to come up off: `RELAY1_DEFAULT` 0 and `RELAY1_INVERTED` 0 (every settings file
   of the kit sets both). The bridge reads both and does not start otherwise.

**The UM982 settings have not been tried on a receiver.** They are read from ArduPilot's documentation and its
Unicore driver: the receiver's port to the autopilot at 230400 baud (`SERIAL3_BAUD` 230), because the driver gives
up the heading when the receiver's heading message is late, and a slower port can fall behind. Whether ArduPilot sets
the receiver's messages up by itself or the receiver needs its maker's commands first is one of the things to find
out on the bench: `preflight` says whether a heading arrives.

## 2. The computers

On the Pi and on the laptop (Python 3.10 or later):

```
python3 -m venv ~/dirtlathe && . ~/dirtlathe/bin/activate
pip install --upgrade "dirtlathe[mavlink]"
```

**Keep the `--upgrade`**: without it, pip leaves an older dirtlathe that is already there in place, and gives no warning.

`[mavlink]` brings pymavlink, the MQTT client and pyserial, which a serial port such as `/dev/ttyACM0` needs.
`dirtlathe --version` has to say the same on both, and both need the same copy of the program: a machine does not go
by the heartbeat of a controller of another version or another program, and its bridge says so once. On the laptop,
the broker, as [RUNTIME.md](RUNTIME.md) describes ("Securing the broker"):
`dirtlathe broker first_drive.dirt --host site-server --address ADDRESS`. Copy `broker/ca.crt` and
`broker/clients/loader.password` to the Pi, and no other password. Both computers must take their time from the same place, to within a second; `preflight` compares them,
once a controller is heard (`dirtlathe drive` waiting for its resume will do).
The bridge refuses a broker on another computer that is not the secured one.

Every window that talks to the broker needs the site's certificate and the password of the name it logs in under:

```
# the laptop, where `dirtlathe broker` was run: record, resume, estop, delay
export DIRTLATHE_BROKER_CA=broker/ca.crt DIRTLATHE_BROKER_PASSWORD_FILE=broker/clients/supervisor.password
# the laptop, in the window of `dirtlathe drive`
export DIRTLATHE_BROKER_CA=broker/ca.crt DIRTLATHE_BROKER_PASSWORD_FILE=broker/clients/controller.password
# the Pi, in the folder the two files were copied to: preflight, mavlink
export DIRTLATHE_BROKER_CA=ca.crt DIRTLATHE_BROKER_PASSWORD_FILE=loader.password
```

Only `supervisor` and `controller` may send a stop or a resume, and they and `sensors` (the e-stop radio) an e-stop. Under a machine's own name the command
ends with `WAS NOT DELIVERED`.

**The site computer is a Mac** (tried on macOS with Homebrew's Mosquitto 2.1; `install.sh` as written is for a Linux
computer with the packaged Mosquitto): there is no `/etc/mosquitto` and no user `mosquitto`, so name a folder and
run the broker yourself, without `sudo`:

```
dirtlathe broker first_drive.dirt --host site-server --address ADDRESS --etc ~/dirtlathe-broker
sh broker/install.sh $(whoami)
mosquitto -c ~/dirtlathe-broker/conf.d/dirtlathe.conf        # leave it running in a window of its own
```

On a Raspberry Pi (**read, not tried**): the user that runs the bridge has to be in the group `dialout` to open the
serial port, and a Pi without a network at the field has no time source: give it one (the laptop as its NTP server,
or a clock module) before trusting `preflight`'s comparison.

**Do not have the Pi start the bridge by itself** (a systemd service, a line in cron): starting the bridge switches the
engine's relay on. A person starts it, standing at the machine or having it in sight.

## 3. RTK corrections

The receiver needs corrections all the time, from a base of your own or a network. On Holybro's UM982 the 10-pin plug
(COM1, 230400 baud) goes to the autopilot's GPS1 port and the USB port (COM3) to the Pi; the base's USB port goes to the
site computer. [Holybro names the ports](https://docs.holybro.com/gps-and-rtk-system/h-rtk-unicore-um982/factory-setting-and-com-port-allocation)
and does not say which take corrections: that they come in by USB is to be tried on the bench. RTKLIB's `str2str` on the Pi carries
them into the receiver's second serial port, apart from everything dirtlathe does:

```
str2str -in ntrip://USER:PASSWORD@CASTER:2101/MOUNTPOINT -out serial://ttyUSB0:115200       # a network (needs data)
str2str -in tcpcli://BASE-ADDRESS:2101 -out serial://ttyUSB0:115200                         # your own base
```

(The password can be seen in the Pi's list of programs.) Set the receiver to take RTCM on that port and to send the
autopilot its position on the other; its maker's guide has the commands. Without corrections the fix drops from
`rtk-fixed`, and the bridge holds the machine: that is a line of the checklist.

**How soon it drops is the receiver's setting, not dirtlathe's.** A Unicore receiver goes on reporting an RTK
solution for a set time after the corrections stop (`CONFIG RTK TIMEOUT`, in seconds; its commands manual gives a
range of 1 to 1800, and states no default). Set it short, a few seconds, save it, and write the number
on the checklist: until it has run out, a machine whose corrections have ended drives on with a position that is
getting worse. Read from the manual, not tried on a receiver.

## 4. The program

Start from [`examples/field/first_drive.dirt`](../examples/field/first_drive.dirt), a 60 x 60 ft square at 1 mph. Stand
the receiver on its south-west corner until it is RTK fixed; that latitude and longitude are `--origin` for every
command. Measure a second mark inside the square and write down its site coordinates, for `preflight --mark`.

## 5. Each time, in this order

**A machine set up from the kit drives, and is not tuned.** The settings files set what is wired to what. How hard
the autopilot steers and how it holds its speed (`CRUISE_SPEED`, `CRUISE_THROTTLE`, the `ATC_STR_RAT_*` and
`ATC_SPEED_*` gains, `WP_PIVOT_ANGLE` and `WP_PIVOT_RATE`) are ArduPilot's defaults, made for no machine in
particular: expect a first line that weaves or stalls, and tune on open ground as
[ArduPilot describes](https://ardupilot.org/rover/docs/rover-tuning-process.html), at 1 mph, kill in hand. The
bridge stops a machine that leaves its path by 4 m, or goes faster than its `max_speed` allows.

```
# on the laptop: the check, then every message recorded, then the line to drive. `drive` waits for a resume;
# started first, it is also what `preflight` compares the clocks with
dirtlathe check first_drive.dirt
dirtlathe record first_drive.dirt -o wire.jsonl --broker mqtts://supervisor@site-server   # a window of its own
dirtlathe drive first_drive.dirt --machine loader --to 45,30 --broker mqtts://controller@site-server 2>&1 | tee -a drive.log

# on the Pi, bridge not running: reads everything, changes nothing
dirtlathe preflight first_drive.dirt --machine loader --vehicle /dev/ttyACM0 --origin LAT,LON --kill-relay 0 \
     --broker mqtts://loader@site-server --mark X,Y --marks marks.jsonl

# on the Pi: the relay clicks on, and the engine can then be started
dirtlathe mavlink first_drive.dirt --machine loader --vehicle /dev/ttyACM0 --origin LAT,LON --kill-relay 0 \
     --fence-margin 5 --broker mqtts://loader@site-server 2>&1 | tee -a bridge.log

# on the laptop, all clear: one straight line, 30 ft, nothing dug. IT DRIVES AT ONCE
dirtlathe resume first_drive.dirt --broker mqtts://supervisor@site-server        # in the supervisor's window

# a stop, timed, on a port the bridge does not use
dirtlathe stoptime --vehicle /dev/ttyACM1 --record stops.jsonl --name "RC kill"
```

The first time, the bridge writes the settings it keeps for itself; if `OA_TYPE` was not 2 already (the kit's files
set it), it asks for one more restart. The bridge and `drive`
print the time of day before every line. **One bridge for one machine**: a second one started for the same machine
ends at once. **A resume counts for 3 s**: give it when the site is clear, and if the machine does not set off, look
at the bridge's output before giving another (one the broker had kept, one that says no time, and one older than 3 s
by the machine's clock are refused, and so is an order that says no time).

ArduPilot's port list for the Matek H743 has a second USB port on the same cable (`OTG2`, the last in its list, which
makes it `SERIAL8`). If it shows on the Pi as `/dev/ttyACM1`, that is the port for `stoptime`. `SERIAL8_PROTOCOL` has
to be 2 (MAVLink 2) for that, which ArduPilot's parameter list gives as its default: look, `loader.param` does not set
it. On a Pixhawk 6C the second USB port is `SERIAL7`, and `loader_pixhawk6c.param` sets it. Otherwise use a telemetry
port with a USB adapter, and give the port's speed after a comma if it is not 115200
(ArduPilot's telemetry ports start at 57600): `--vehicle /dev/ttyUSB1,57600`.

On stands (the checklist's part C) `drive` pushes the levers as it would on the ground. The machine does not move, so
after 20 s the bridge stops it (`vehicleNotMoving`): that is expected, and is itself one of the checks.

## 6. Keep

```
dirtlathe fieldlog days bridge.log drive.log wire.jsonl stops.jsonl marks.jsonl first_drive.dirt --vehicle /dev/ttyACM1
```

(on the Pi, where the autopilot's port is: copy `drive.log` and `wire.jsonl` over from the laptop first, and run it
before the autopilot is unplugged) makes a folder named for the date and time inside `days`, copies those files into it (it says which were not there),
and adds `versions.txt` (dirtlathe, Python, every package) and, with `--vehicle`, `autopilot.param`: every setting of
the autopilot as it stood. It only asks and listens. Add the newest files of `APM/LOGS/` from the autopilot's SD card
by hand. With them a stop that went wrong can be looked at afterwards; without the autopilot's log it cannot.

## 7. Learn from it

Every `dirtlathe` command keeps a record of itself, on the computer it ran on: what it was asked, what it said and when,
and how it ended (`~/.dirtlathe/sessions`; [RUNTIME.md](RUNTIME.md), "Session records"). After each run, or at the end of
the day:

```
dirtlathe learn runs --since 2 --label "run 3 RC kill" bridge.log stops.jsonl            # on the Pi
dirtlathe learn runs --since 2 --label "run 3 RC kill" PI-FOLDER wire.jsonl drive.log    # on the laptop
```

(`PI-FOLDER` is the folder the first command made, copied to the laptop.) Each makes a folder with `share/report.md` in
it: the stops that were too slow or not measured, crashes, errors, silences, lost fixes and why the machine stopped, each
with its file and line, and whether earlier runs in `runs` had it. Then:

1. Compare the report with the run sheet and the video. They show what the software cannot: whether the engine died.
2. Give the files in `share/` to whoever helps, a person or an AI. **Look through them first**: coordinates, home folders
   and passwords were taken out as far as they could be recognised. `raw/` has everything, and stays with you.
3. For each finding worth a change: a test that fails, the change, the test passing, a pull request, and a person's yes.
   A change to the controller, the bridge, the broker or a people sensor also needs the firmware tests, and its stop
   times measured again.

**dirtlathe does not change itself.** `learn` alters no program, no setting and no safety limit. The gaps it reports are
those the recorder saw: a silent recorder looks the same as a silent machine.
