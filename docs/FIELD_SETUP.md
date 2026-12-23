# From parts to the first bench run

For a stand-on mini track loader: an ArduPilot autopilot (Matek H743), an actuator on each drive lever, an RTK receiver
(Unicore UM980), a fail-safe engine relay, a Raspberry Pi on the machine and a laptop as the site computer. It ends
where [FIELD_CHECKLIST.md](FIELD_CHECKLIST.md) begins. What can go wrong and what is not handled is in
[SAFETY.md](SAFETY.md); the engine kill's wiring is in [FIELD.md](FIELD.md).

**None of this has been done on a machine.** The settings and commands are tried in ArduPilot Rover 4.7.3's own simulator.
Pin numbers and port names are from ArduPilot's and the makers' pages, as of December 2026: check them on your board.

## Two things to settle before buying or wiring

- **Where the heading comes from.** The Matek H743 has no compass on it, and a UM980 has one antenna: it says where the
  machine is, not which way it faces. A machine on tracks turns on the spot, so this matters. Either
  - a receiver with two antennas (a Unicore **UM982**, both antennas on the machine a fixed distance apart): `GPS1_TYPE`
    25 and `EK3_SRC1_YAW` 2, with the antennas' offsets as
    [ArduPilot describes](https://ardupilot.org/copter/docs/common-gps-for-yaw.html); or
  - a compass on the autopilot's I2C port, on a mast well away from the engine and the steel, calibrated on the machine
    with the engine running; or
  - neither (`EK3_SRC1_YAW` 8): ArduPilot then works the heading out from movement. It has none until the machine has been
    driven by hand, and at 1 mph there is little movement to work with. **Do not count on it.**

  `dirtlathe preflight` says which one the autopilot is set to, and says `NOT OK` to a compass that is not there, to
  the receiver's heading with a one-antenna receiver set up (`GPS1_TYPE` 24), and to a receiver that reports none
  (an antenna without sky, or its offsets not set).
- **How the actuator's controller behaves when its signal stops.** dirtlathe keeps the autopilot sending the neutral pulse
  when it is disarmed. If the autopilot loses power there is no pulse, and a Pololu Jrk then stops its actuator **where it
  is**, lever pushed. Set the controller to return to neutral on a lost signal if it can; the engine's relay is what
  stops the machine either way.

## 1. The autopilot

1. Load **ArduPilot Rover 4.7.3** (the version SAFETY.md was measured on) for your board.
2. Load [`examples/field/loader.param`](../examples/field/loader.param), and read its comments: outputs 1 and 3 are the
   levers, 11 the engine's relay. It sets no heading source, because that is the choice above: its last lines say what
   to add for a receiver with two antennas. Until one is set, `preflight` says `NOT OK` to the heading.
3. Copy `kill_watchdog.lua` to `APM/scripts/` on the SD card, and restart.

## 2. The computers

On the Pi and on the laptop (Python 3.10 or later):

```
python3 -m venv ~/dirtlathe && . ~/dirtlathe/bin/activate
pip install "dirtlathe[mavlink] @ git+https://github.com/shawnbreaux/dirtlathe"
```

The same version on both (`preflight`, `drive` and `stoptime` are new in 0.0.18), and the same copy of the program. On the laptop, the broker, as [RUNTIME.md](RUNTIME.md)
describes ("Securing the broker"): `dirtlathe broker first_drive.dirt --host site-server --address ADDRESS`. Copy
`ca.crt` and `clients/loader.password` to the Pi. Both computers must take their time from the same place; `preflight`
compares them.

**Do not have the Pi start the bridge by itself** (a systemd service, a line in cron): starting the bridge switches the
engine's relay on. A person starts it, standing at the machine or having it in sight.

## 3. RTK corrections

The receiver needs corrections all the time, from a base of your own or a network. RTKLIB's `str2str` on the Pi carries
them into the receiver's second serial port, apart from everything dirtlathe does:

```
str2str -in ntrip://USER:PASSWORD@CASTER:2101/MOUNTPOINT -out serial://ttyUSB0:115200       # a network (needs data)
str2str -in tcpcli://BASE-ADDRESS:2101 -out serial://ttyUSB0:115200                         # your own base
```

(The password can be seen in the Pi's list of programs.) Set the receiver to take RTCM on that port and to send the
autopilot its position on the other; its maker's guide has the commands. Without corrections the fix drops from
`rtk-fixed`, and the bridge holds the machine: that is a line of the checklist.

## 4. The program

Start from [`examples/field/first_drive.dirt`](../examples/field/first_drive.dirt), a 60 x 60 ft square at 1 mph. Stand
the receiver on its south-west corner until it is RTK fixed; that latitude and longitude are `--origin` for every
command. Measure a second mark inside the square and write down its site coordinates, for `preflight --mark`.

## 5. Each time, in this order

```
# on the laptop
dirtlathe check first_drive.dirt

# on the Pi, bridge not running: reads everything, changes nothing
dirtlathe preflight first_drive.dirt --machine loader --vehicle /dev/ttyACM0 --origin LAT,LON --kill-relay 0 \
     --broker mqtts://loader@site-server --mark X,Y --marks marks.jsonl

# on the Pi: the relay clicks on, and the engine can then be started
dirtlathe mavlink first_drive.dirt --machine loader --vehicle /dev/ttyACM0 --origin LAT,LON --kill-relay 0 \
     --fence-margin 5 --broker mqtts://loader@site-server 2>&1 | tee -a bridge.log

# on the laptop: one straight line, 30 ft, nothing dug. It waits for the resume, and THEN DRIVES AT ONCE
dirtlathe drive first_drive.dirt --machine loader --to 45,30 --broker mqtts://controller@site-server | tee -a drive.log
dirtlathe resume first_drive.dirt --broker mqtts://supervisor@site-server        # in another window, all clear

# a stop, timed, on a port the bridge does not use
dirtlathe stoptime --vehicle /dev/ttyACM1 --record stops.jsonl --name "RC kill"
```

The first time, the bridge changes the autopilot's settings and asks for one more restart.

ArduPilot's port list for the Matek H743 has a second USB port on the same cable (`OTG2`, the last in its list, which
makes it `SERIAL8`). If it shows on the Pi as `/dev/ttyACM1`, that is the port for `stoptime`. `SERIAL8_PROTOCOL` has
to be 2 (MAVLink) for that: look it up in the parameter list, `loader.param` does not set it. Otherwise use a telemetry
port with a USB adapter.

On stands (the checklist's part C) `drive` pushes the levers as it would on the ground. The machine does not move, so
after 20 s the bridge stops it (`vehicleNotMoving`): that is expected, and is itself one of the checks.

## 6. Keep

`bridge.log`, `drive.log`, `stops.jsonl`, `marks.jsonl`, the program, `pip freeze > versions.txt`, and the newest files
of `APM/LOGS/` on the autopilot's SD card, in one folder with the day's date. With them a stop that went wrong can be
looked at afterwards; without the autopilot's log it cannot.
