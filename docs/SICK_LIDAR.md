# A SICK TiM571 lidar on the machine

`dirtlathe sicklidar` reads a SICK TiM571-2050101 over Ethernet on the machine's computer (the Raspberry Pi) and tells the
autopilot how far things are. With `lidar_stop` in the program the machine then stops for what is near:
[FIELD.md](FIELD.md), "A lidar on the machine", says how, and that part is the same for every lidar.

**This program has never run against a real SICK.** It was written from SICK's documents and from what two published
drivers do, and tried with a stand-in made from the same descriptions: on a desk, and with ArduPilot Rover's firmware in
its simulator ([SAFETY.md](SAFETY.md), "How long a stop takes"). The wiring and the Raspberry Pi's settings below are **read, not
tried**. So the bench test comes first, before anything is bolted to a machine.

**It does not make the machine safe for people.** SICK says of the TiM571 that it is not a safety component. It is one
more reason to stop, beside the cameras, the RC kill, the stop button and the person holding it. None of them may be left
out because of it.

## Wiring

| Plug on the lidar | Cable | Goes to |
|---|---|---|
| Power: M12, 5 pins, male | M12 **A-coded**, 5-pole **female**, open ends | Pin 1: + 9 to 28 V. Pin 3: ground. The others stay unconnected, each end insulated |
| Ethernet: M12, 4 pins, female | M12 **D-coded**, 4-pin **male**, to RJ45 | The Raspberry Pi's network socket |

- **A 0.8 A slow-blow fuse** in the plus wire, at the supply's end (SICK's own figure).
- **Find pins 1 and 3 with a meter**, not by the colour of the wires: cables of other makers have their own colours.
- Keep the black cover of the small USB socket screwed down. Without it the lidar is not sealed.
- An engine that is being started can pull a 12 V battery down so far that the lidar restarts. That takes it about 20 s, and
  a machine under way stops for it.

As delivered the lidar has the address 192.168.0.1, mask 255.255.255.0. The Pi needs an address beside it on its network
socket, with the site's network on Wi-Fi or a second adapter:

```
sudo nmcli con add type ethernet ifname eth0 con-name lidar ip4 192.168.0.2/24 ipv4.never-default yes
ping 192.168.0.1
```

If the site's own network is 192.168.0.x too, one of the two has to change. A used lidar may have been given another
address, a smaller field of view or the other language (CoLa B): SICK's program SOPAS ET, on a Windows computer, shows and
resets them. `dirtlathe sicklidar` changes no setting.

## The bench test

About ten minutes, indoors, with a 12 V supply (1 A or more), the two cables, the fuse and a cardboard box about 30 cm wide.
No autopilot and no machine. **Do it on the day the lidar arrives**, while it can still go back.

1. Stand the lidar upright on a table in a room, the 90° mark on its hood pointing away from you, with 2 m free ahead and on
   both sides. Connect power. After about 20 s the green light is on and the red one off.
2. Connect the Ethernet cable to a laptop or the Pi, set the address as above, and `ping` it.
3. Run the test, and do what it says. It listens for 10 s, then asks for the box 1 m ahead, to the right and to the left:

   ```
   dirtlathe sicklidar --bench
   ```

4. It must end with **PASSED**. Then pull the Ethernet cable during a second run: it must stop with an error, not go on.

| Check | Right |
|---|---|
| model | names itself a TiM57x |
| scans, rate | about 15 a second (13.5 at the least) |
| longest wait | 0.3 s at the most |
| looks over | 270 degrees from -45, a third of a degree apart |
| window | the lidar reports no fault and no dirt |
| beams | at most 1 in 100 cannot measure |
| box ahead, right, left | seen within 25 cm and 20 degrees of where it stands |

Read the line about beams that saw nothing at all as well: in a room nearly every beam comes back, so many side by side mean
a scratched or damaged window. Look at the hood.

**What a pass does not say:** that it sees people, dark clothes, or anything at all in sun, dust or rain.

| It says | Look at |
|---|---|
| `timed out`, `No route to host` | power, the green light, the Pi's address, the lidar's address |
| `Connection refused` | another device at that address, or `--port 2111` |
| `set to CoLa B` | SOPAS ET: set the Ethernet port to CoLa A |
| box on the wrong side | the lidar stands upside down, or the 90° mark does not point ahead |

## On the machine

1. **Mount it** upright, level, on rubber dampers, the 90° mark straight ahead, so that its flat slice crosses the legs
   of somebody who stands and the body of somebody who crouches. **It is blind in the 90 degrees behind it.** Nobody lying
   down, and nothing above or below the slice, is seen.
2. **The autopilot:** `PRX1_TYPE` 2 and `RNGFND1_TYPE` 0, then restart it. `PRX1_ORIENT`, `PRX1_YAW_CORR` and the masks for the
   machine's own parts are as in FIELD.md.
3. **A port the bridge does not use.** On the boards of the kit that is the second USB port, `/dev/ttyACM1`, which
   `dirtlathe stoptime` is told to use too. **Only one of them can have it**: with the lidar running, give `stoptime` a
   telemetry port.
4. **Start it before the bridge**, and leave it running:

   ```
   dirtlathe sicklidar --vehicle /dev/ttyACM1 2>&1 | tee -a sicklidar.log
   ```

   It says what it looks over, and once a minute how far the nearest thing is. It moves nothing, sends no heartbeat, and may
   be started by the Pi itself, unlike the bridge.
5. `dirtlathe preflight`, then the walk round the standing machine in [FIELD_CHECKLIST.md](FIELD_CHECKLIST.md), D.

**When it cannot be sure, it says nothing**, and the machine stops within about 2 s (`lidarSilent`): no scan, the same
scan again, one more than 0.25 s old, one that is garbled, a fault or a window too dirty that the lidar reports, or more
than 1 beam in 20 that cannot measure, or more than 3 degrees of them side by side (16 cm at 3 m; a person's width, 40 cm,
at 7.6 m). It connects again by itself. The machine still waits for a person's `resume`.

**Its view is taken from the first scan** and has to stay that. A lidar set to look over less while the program runs is not
used any more: if that is meant, do the bench test again and start the program again. One that looks over less than the whole
270 degrees from the start is used, with a warning on the screen. Read it: the machine is blind in the rest.

**What it cannot tell:** a beam that comes back with nothing means "nothing there" and also "too dark, or too far". Dark
things are seen to about 8 m, bright ones to 25 m (SICK's figures). Heavy rain or dust may stop the machine for nothing, or
hide somebody. If it sees nothing in any direction it says so on the screen and does not stop: that is right on open
ground, and wrong with a covered window.

Sources: SICK's data sheet and operating instructions for the TiM57x, its telegram listing (`LMDscandata`), and the drivers
`sick_tim` (University of Osnabrück) and `tim-ws`. No code was taken from either.
