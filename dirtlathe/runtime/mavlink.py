"""ArduPilot Rover (and any MAVLink ground vehicle) as a dirtlathe machine.

`dirtlathe mavlink` runs one bridge per vehicle. dirtlathe Wire on one side, MAVLink 2
on the other (UDP, TCP or serial, as pymavlink accepts). ArduPilot is GPL and
is never linked: the bridge speaks the protocol only, through pymavlink
(LGPL-3.0).

Orders become missions: the bridge works out the same path the simulated
machine drives (work window, haul to the deposit or from the source), turns
it into WGS84 waypoints through the site frame, uploads it with a
DO_CHANGE_SPEED for the order's speed limit, and starts it in AUTO. The pass
is done when the last waypoint is reached.

Safety mapping:

* `stop`, site stop, or no safety heartbeat for 0.8 s → HOLD, sent again until the vehicle shows it; a person's
  `resume` → AUTO;
* e-stop → HOLD and a forced disarm, repeated until the vehicle's heartbeat shows it disarmed (one MAVLink
  command can be lost on a radio link), and the engine's kill relay dropped if there is one (`--kill-relay`),
  repeated until the vehicle acknowledges it; the vehicle needs re-arming by a person;
* with a kill relay, the engine also stops when this bridge stops (the relay is dropped on the way out) and when
  it falls silent without stopping (crashed, killed, the companion computer off): the autopilot's own watchdog
  script, `kill_watchdog.lua`, drops the relay 0.8 s without the bridge's heartbeat;
* GNSS fix below `min_fix` (6 = RTK fixed), no fix report for 1 s, or an RTK receiver that puts its own
  error above 15 cm → HOLD, `safetyState` degraded; a position that stops, jumps or disagrees with the receiver's
  → HOLD, stopped;
* the vehicle leaves AUTO or disarms without being told to (its own failsafe, or the transmitter) → it is not sent
  off again until a `resume`;
* no vehicle heartbeat for 3 s → `safetyState` stopped (vehicleLinkLost);
* the machine leans more than its `max_slope` (25 % unless the program says) for 0.3 s → HOLD (vehicleTilted); past
  45 degrees → the e-stop, which cuts the engine (vehicleRolledOver); its lean not reported for 1 s → HOLD
  (vehicleTiltUnknown). It needs a person's `resume` after any of them;
* a person driving it (armed in MANUAL, ACRO, STEERING or SIMPLE, from the RC transmitter or a ground
  station) → `safetyState` stopped (vehicleManualMode), and the bridge sends it no mode or arming commands, so
  it never fights the person for the machine. Handing it back (switching to HOLD) leaves the machine stopped
  until a deliberate `dirtlathe resume`.

By default the bridge steers only, and blade height stays with the machine's
own grade control, which takes the surfaces from `dirtlathe export`. A vehicle with
nobody aboard can instead have its blade held by the bridge (`--blade-servo`,
see `blade.py`): the edge follows the next-pass surface, moved through one of
the autopilot's servo outputs (MAV_CMD_DO_SET_SERVO), with the height taken
from the autopilot's own position, or from its second GPS when that one's
antenna rides on the blade (`--blade-gps2`). A height older than a second, or
from a second GPS without an RTK fix, is no height: the blade is carried.
"""
from __future__ import annotations

import contextlib
import math
import os
import sys
import time
from collections.abc import Callable
from importlib import resources
from typing import Any

# pymavlink chooses its protocol version when it is first imported: ask for MAVLink 2 before that can happen.
os.environ.setdefault("MAVLINK20", "1")

from ..checker import DEFAULT_MAX_SLOPE, Model
from ..geo import Frame
from ..takeoff import slope_limit
from ..units import Quantity
from .blade import Blade
from .bridge import other_bridge, run_bridge
from .guard import EMERGENCY_STOPPED, site_limits
from .lidar import Lidar, distances
from .stoptime import open_link

# Numbers from the MAVLink common message set and ArduPilot Rover: GPS_FIX_TYPE names, command ids, the coordinate
# frame for waypoints, Rover's mode numbers, and the magic value that forces a disarm.
FIX_NAMES = {0: "no-gps", 1: "no-fix", 2: "2d", 3: "3d", 4: "dgps", 5: "rtk-float", 6: "rtk-fixed"}
CMD_WAYPOINT, CMD_CHANGE_SPEED, CMD_SET_RELAY, CMD_SET_SERVO, CMD_ARM = 16, 178, 181, 183, 400
FRAME_REL_ALT = 3                     # MAV_FRAME_GLOBAL_RELATIVE_ALT (the INT variant takes the same id)
MODE_HOLD, MODE_AUTO = 4, 10          # ArduPilot Rover custom modes
# Rover's modes in which a person steers (MANUAL, ACRO, STEERING, SIMPLE). Armed in one of these, the vehicle is
# being driven by someone, and the bridge keeps its hands off it.
PILOT_MODES = frozenset({0, 1, 3, 7})
FORCE_DISARM = 21196
HEIGHT_FRESH_S = 1.0                  # a height older than this is not graded by
# The vehicle's own heartbeat comes once a second (ArduPilot's rate), so its link counts as lost after three missed.
VEHICLE_LINK_TIMEOUT_S = 3.0
FIX_FRESH_S = 1.0                     # a fix type not reported again within this is no fix (GPS_RAW_INT comes at 5 Hz)
POSITION_FRESH_S = 1.0                # nor is a position (GLOBAL_POSITION_INT comes at 10 Hz)
TILT_FRESH_S = 1.0                    # nor is a lean (ATTITUDE comes at 10 Hz)
TILT_FOR_S = 0.3                      # it must lean too far for this long: a clod under one track is over by then
ROLLED_SLOPE = 1.0                    # 45 degrees, as rise over run: no machine works like this, it is going over
MAX_H_ACC_M = 0.15                    # an RTK receiver that puts its own error above this is not working as one
DISAGREE_M = 2.0                      # the receiver's position and the autopilot's estimate may differ by this much
BEAT_S = 0.2                          # how often this bridge sends its heartbeat: three may be lost before the failsafe
HOLD_RESEND_S = 0.2                   # a hold is sent again this often until the vehicle's heartbeat shows it
# EKF_STATUS_REPORT flags: the autopilot knows where it is on the Earth; it only supposes that it stands still; it finds
# that the receiver has jumped.
EKF_POSITION, EKF_GUESSING, EKF_GPS_GLITCH = 16, 128, 32768
UNCONFIRMED_S = 2.0                   # an e-stop the vehicle has not confirmed after this is reported as such
RESEND_S = 0.5                        # how often an unconfirmed e-stop is sent again
ARM_RESEND_S = 1.0                    # how often an arming command not yet taken is sent again
# The engine kill watchdog that runs on the autopilot (see `kill_watchdog.lua`), and the parameter it adds. The
# bridge reads the parameter to know the script is running, and sets it to the relay to watch.
WATCHDOG_SCRIPT = "kill_watchdog.lua"
WATCHDOG_PARAM = "DLK_RELAY"
# Twice a second the script says that it is alive (NAMED_VALUE_FLOAT), which copy of it is on the SD card (an older one
# had faults that are mended since) and which relay it watches: the version times 100, plus the relay; 0 for none.
# Six of its messages can be lost before the machine is stopped.
WATCHDOG_ALIVE = "DLK_WDOG"
WATCHDOG_VERSION = 3                  # VERSION in kill_watchdog.lua: raise both with every change to the script
WATCHDOG_SILENT_S = 3.0


def watchdog_script() -> str:
    """Where the installed copy of the autopilot's engine kill watchdog script is, to copy to its SD card."""
    return str(resources.files("dirtlathe") / WATCHDOG_SCRIPT)


# Fences travel by the same upload protocol as missions, told apart by the mission type.
MISSION, FENCE = 0, 1                 # MAV_MISSION_TYPE_MISSION, MAV_MISSION_TYPE_FENCE
CMD_FENCE_INSIDE, CMD_FENCE_OUTSIDE = 5001, 5002   # MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION / _EXCLUSION
GCS_SYSTEM = 254                      # the MAVLink system id this bridge speaks as
# A vehicle may carry other things that speak MAVLink under its own system id (a gimbal, a camera, a second computer),
# each with a component id of its own. The autopilot's is 1 (MAV_COMP_ID_AUTOPILOT1), and only it is listened to.
AUTOPILOT = 1
# What `Vehicle.setup` asks of an ArduPilot Rover, so that the vehicle protects itself when dirtlathe, the radio or
# this bridge fails. Each entry: the parameter (and its name in older firmware), the value, and what it does.
VEHICLE_SETUP: list[tuple[tuple[str, ...], float, str]] = [
    (("FENCE_ENABLE",), 1, "fences on"),
    (("FENCE_TYPE",), 4, "polygon fences"),
    (("FENCE_ACTION",), 2, "hold at a fence breach"),
    (("OA_TYPE",), 2, "plan routes around fences (Dijkstra)"),
    (("FS_GCS_ENABLE",), 1, "ground-station failsafe on"),
    (("FS_ACTION",), 2, "hold on failsafe"),
    # Rover adds the two: it holds FS_GCS_TIMEOUT + FS_TIMEOUT seconds after the last heartbeat (`gcs_failsafe_check`
    # and `failsafe_trigger` in its source). With FS_TIMEOUT left at its 1.5 s, "3" meant four and a half.
    # Coming to rest takes a second more.
    (("FS_GCS_TIMEOUT",), 0.5, "seconds without this bridge's heartbeat before the failsafe begins"),
    (("FS_TIMEOUT",), 0.3, "and the seconds it must last before the vehicle holds"),
    (("FS_EKF_ACTION",), 1, "hold when the position estimate fails"),
    (("MAV_GCS_SYSID", "SYSID_MYGCS"), GCS_SYSTEM, "the failsafe watches this bridge, not an operator's laptop"),
    # Disarmed, the drive outputs keep sending their trim (neutral) pulse. With 1 they would go silent, and a
    # servo controller that loses its pulse (a Pololu Jrk, say) stops its actuator wherever it is: the drive
    # levers would stay pushed and the machine would keep going. Neutral pulses bring the levers back.
    (("MOT_SAFE_DISARM",), 0, "neutral, not silence, on the drive outputs while disarmed"),
]


# ArduPilot 4.7 takes every system id from MAV_GCS_SYSID up to this parameter for its ground station, when this one
# is the higher (`GCS::sysid_is_gcs`). Above the bridge's id, an operator's laptop (255) counts as well: its heartbeat
# would keep the failsafe and the engine's watchdog content after the bridge has crashed. 0 is "no range".
GCS_RANGE = "MAV_GCS_SYSID_HI"


# SYS_STATUS's bit for a laser that measures distances (MAV_SYS_STATUS_SENSOR_LASER_POSITION): there ArduPilot Rover
# puts whether its proximity sensor, the lidar, is there and works. Its first rangefinder shares the bit.
LASER = 256
PACE_S = 0.2                          # a speed the lidar has lowered is sent again this often


def lean(roll: float, pitch: float) -> float:
    """How far a machine leans, whichever way, from its roll and pitch (radians): the slope of the plane it stands on,
    as rise over run. Infinite once it lies on its side or beyond."""
    if not (math.isfinite(roll) and math.isfinite(pitch)):
        return math.inf                                  # not a number: how it leans is not known, so too far
    up = math.cos(roll) * math.cos(pitch)                # the cosine of the angle between its own "up" and the real one
    return math.inf if not up > 1e-6 else math.sqrt(max(0.0, 1.0 - up * up)) / up


def bearing_to_heading(bearing_deg: float, frame: Frame) -> float:
    """Compass bearing (degrees clockwise from north) to a site heading (radians from +x, CCW)."""
    return (math.pi / 2 - math.radians(bearing_deg - frame.rotation_deg)) % (2 * math.pi)


def _e7(deg: float) -> int:
    """Degrees as the integer MAVLink sends: degrees times ten million, rounded half up (about 1 cm on the ground)."""
    return math.floor(float(deg) * 1e7 + 0.5)


def mission_items(path: list[tuple[float, float]], frame: Frame, speed_ms: float | None) -> list[tuple]:
    """MISSION_ITEM_INT fields (seq, frame, command, p1..p4, lat*1e7, lon*1e7, alt) for a site path.
    Item 0 is ArduPilot's home slot, which it overwrites; waypoints follow, skipping the start point."""
    lat, lon = frame.local_to_wgs84([p[0] for p in path], [p[1] for p in path])
    items: list[tuple] = [(0, 0, CMD_WAYPOINT, 0, 0, 0, 0, _e7(lat[0]), _e7(lon[0]), 0)]
    if speed_ms:
        items.append((len(items), FRAME_REL_ALT, CMD_CHANGE_SPEED, 1, speed_ms, -1, 0, 0, 0, 0))
    for la, lo in zip(lat[1:], lon[1:], strict=True):
        items.append((len(items), FRAME_REL_ALT, CMD_WAYPOINT, 0, 0, 0, 0,
                      _e7(la), _e7(lo), 0))
    return items


def fence_items(model: Model, frame: Frame, margin_m: float = 10.0) -> list[tuple]:
    """The site's limits as MAVLink fence items, in the same tuple layout as `mission_items`.

    * One inclusion polygon, which the vehicle may not leave: the convex hull of the site boundary, every zone
      and every stockpile, grown by `margin_m` metres for turning room. Stockpiles often lie outside the stated
      boundary, so the boundary alone would fence a machine off from its own work.
    * One exclusion polygon per exclusion zone, grown by the zone's buffer, which the vehicle may not enter.

    Each item is one corner and carries the number of corners of its polygon. A program that names no areas at
    all gives no fence.
    """
    inside, out = site_limits(model, margin_m)
    polys = [(CMD_FENCE_INSIDE, inside)] if inside else []
    polys += [(CMD_FENCE_OUTSIDE, z) for z in out]
    items: list[tuple] = []
    for cmd, poly in polys:
        lat, lon = frame.local_to_wgs84([p[0] for p in poly], [p[1] for p in poly])
        for la, lo in zip(lat, lon, strict=True):
            items.append((len(items), 0, cmd, len(poly), 0, 0, 0, _e7(la), _e7(lo), 0))     # frame 0: MAV_FRAME_GLOBAL
    return items


class UploadStoppedError(ValueError):
    """A mission upload given up because the machine has to stop."""


class Vehicle:
    """A MAVLink ground vehicle as a bridge adapter: telemetry, missions, HOLD/AUTO, arming."""

    measured_motion = True                      # its position comes ten times a second: the guard judges its movement

    def __init__(self, url: str, frame: Frame, min_fix: int = 6, timeout: float = 30.0,
                 fences: list[tuple] | None = None, blade_servo: int | None = None, blade_gps2: bool = False,
                 kill_relay: int | None = None, top_speed: float | None = None,
                 max_slope: float = DEFAULT_MAX_SLOPE,
                 lidar: Lidar | None = None):
        """Connect and wait up to `timeout` seconds for the vehicle's heartbeat.

        `url` is a pymavlink connection string (for example `udpin:0.0.0.0:14550` or `/dev/ttyUSB0`). `frame`
        places the site grid on the Earth. `min_fix` is the lowest GNSS fix type good enough to work by (6 is RTK
        fixed, centimetre level). With `fences` (from `fence_items`; may be empty) the vehicle is set up to
        protect itself: see `setup`. With None its parameters and fences are left alone. `blade_servo` is the
        number of the autopilot's servo output that moves the blade, if the bridge is to hold it; with
        `blade_gps2` the blade's height is read from the autopilot's second GPS (its antenna on the blade)
        and not from the vehicle's own position. `kill_relay` is the autopilot relay (MAVLink's numbering: 0 for
        ArduPilot's RELAY1) that holds the engine's run circuit closed. The autopilot must be running the engine
        kill watchdog (`kill_watchdog.lua`), which is pointed at that relay here. The relay is switched off here
        (so the vehicle has to answer for it), on at the first `poll` (the bridge is then running and sending its
        heartbeat, which the watchdog needs), and off again by an e-stop and by `close`. Wired so that the engine
        dies when the relay lets go, the engine also dies when the autopilot loses power or restarts, and when
        this bridge falls silent (see docs/FIELD.md). `top_speed` (m/s) is the machine's own limit, which becomes
        the autopilot's default speed too, so that it holds whatever becomes of an order's limit. `max_slope` (rise
        over run) is how far the machine may lean before it is stopped.
        `lidar`: what to do about a lidar on the machine (see `lidar.Lidar`). One that the program declares has to be
        set up on the autopilot (`_lidar_there`); without this, one that shows itself is only reported.
        """
        try:
            from pymavlink import mavutil
        except ImportError as e:
            raise ValueError("MAVLink vehicles need pymavlink: pip install pymavlink") from e
        self.frame, self.min_fix = frame, min_fix
        if mavutil.mavlink.WIRE_PROTOCOL_VERSION != "2.0":
            # Something imported pymavlink before this module could ask for MAVLink 2. Fences and their
            # acknowledgements only exist in MAVLink 2, so do not run half-protected.
            raise ValueError("pymavlink is running MAVLink 1; set MAVLINK20=1 in the environment")
        # The bridge identifies itself as a ground station (system 254), component 191 (MAV_COMP_ID_ONBOARD_COMPUTER).
        self.m: Any = open_link(mavutil, url, source_system=GCS_SYSTEM, source_component=191)
        first = self._first(timeout)
        if first is None:
            self.m.close()
            raise ValueError(f"no MAVLink heartbeat on {url}")
        # Called while waiting for the vehicle; the bridge puts its own here (see `run_bridge`).
        self.urgent: Callable[[], bool] = lambda: False
        self.plans_around = fences is not None      # it has the exclusion zones and OA_TYPE 2
        self.pose: tuple[float, float, float] | None = None
        self.pose_at = 0.0
        self.disagree = 0                       # how often in a row the receiver was far from the autopilot's estimate
        self.ekf: int | None = None             # what the autopilot thinks of its position (EKF_STATUS_REPORT flags)
        self.said = ""                          # the last warning it sent, so that a repeated one is printed once
        self.h_acc = 0.0                        # the receiver's own estimate of its error, m (0: not given)
        self.height: float | None = None        # the height to grade by, in site units, and when it was reported
        self.height_at = 0.0
        self.blade_servo, self.blade_gps2 = blade_servo, blade_gps2
        self.fix, self.armed, self.mode, self.reached = 0, False, -1, -1
        self.fix_at = 0.0                       # when the fix type was last reported
        self.n_wp, self.paused, self.stopped_hard = 0, True, False
        self.disarming = False                  # an e-stop's disarm not yet confirmed by the vehicle's heartbeat
        self.stop_sent_at = self.estop_at = 0.0
        self.top_speed = top_speed
        self.max_slope = max_slope
        self.slope = 0.0                        # how far it leans, rise over run, and when it last said so
        self.slope_at = time.monotonic()
        self.over_since: float | None = None    # since when it leans further than it may
        self.rolled_since: float | None = None  # and since when it lies past 45 degrees
        self.lidar = lidar if lidar is not None else Lidar()
        self.paced_at = 0.0                     # when a speed lowered for the lidar's sake was last sent
        self.paced: float | None = None         # and what it was
        self.limit: float | None = None         # the current order's speed limit, m/s
        self.in_auto = False                    # it has been seen driving our mission since it was last released
        self.left_auto = False                  # and then stopped by itself, or was stopped by someone
        self.sent_at = 0.0
        self.arm_at = 0.0                       # when it was last asked to arm
        self.failed: str | None = None          # why the current order cannot run, until the next order
        self.last_hb = time.monotonic()
        self.beat_at = 0.0                      # when this bridge last sent its own heartbeat
        self.breached = False                   # the vehicle reports it is outside its fences
        self.kill_relay = kill_relay
        self.relay_wanted = False               # the kill relay is to be switched on at the next poll
        self.relay_unconfirmed = False          # an e-stop's relay-off not yet acknowledged by the vehicle
        self.relay_on = False                   # the relay has been told to go on, and not off since
        self.ons = 0                            # relay-on commands not yet answered: their answers come first
        self.relay_answer: tuple[bool, int] | None = None     # the latest answer: (to an "on", MAV_RESULT)
        self.dog: float | None = None           # what the autopilot's watchdog script last said (WATCHDOG_ALIVE)
        self.dog_at = -1.0e9                    # and when it last said that it watches the relay: when it was sent
        self.dog_boot = -1.0                    # the autopilot's own time on that message, seconds since it started
        # How far this computer's clock is ahead of the autopilot's, by the quickest message, and when that was found.
        self.dog_lead: tuple[float, float] | None = None
        try:
            # Before anything else, and above all before our heartbeat is sent: a vehicle still driving the mission
            # of a bridge that crashed must not be kept going by the next one while it is being set up.
            self._take(first)
            self._hold_first()
            self._streams()
            if self.lidar.declared:
                self._lidar_there()
            if fences is not None:
                self.setup(fences)
            if kill_relay is not None:
                self.watchdog(kill_relay)         # the autopilot cuts the engine by itself if this bridge goes silent
                if fences is None:
                    self._watched()               # not set up here: at least see that the watchdog watches us
                self.relay(False)                 # answered for, and off until the bridge is running
                self.relay_wanted = True
            self.slope_at = time.monotonic()      # asked for just now: it has `TILT_FRESH_S` to be heard
        except ValueError:
            self.close()
            raise

    def _first(self, timeout: float) -> Any:
        """The first heartbeat of a vehicle's autopilot, or None if none came in time. That vehicle is the one spoken to
        from then on. A gimbal, another computer aboard (autopilot 8: none) or a ground station (type 6) may be heard
        before it, and is not taken for the vehicle."""
        end = time.monotonic() + timeout
        while (left := end - time.monotonic()) > 0:
            msg = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=left)
            if msg is not None and msg.get_srcComponent() == AUTOPILOT and msg.type != 6 and msg.autopilot != 8:
                self.m.target_system, self.m.target_component = msg.get_srcSystem(), AUTOPILOT
                return msg
        return None

    def _ours(self, msg: Any) -> bool:
        """Whether a message comes from this vehicle's autopilot, and not from another vehicle or another component."""
        return msg.get_srcSystem() == self.m.target_system and msg.get_srcComponent() == AUTOPILOT

    def _streams(self) -> None:
        """Ask the vehicle for the messages the bridge reads, and how often. An autopilot forgets this when it
        restarts, so it is asked again whenever its heartbeat comes back after a gap (see `poll`).

        ATTITUDE, GLOBAL_POSITION_INT, GPS_RAW_INT, FENCE_STATUS, EKF_STATUS_REPORT, and GPS2_RAW when the blade's
        antenna is the second GPS.
        """
        # A lidar the program declares: whether it works (SYS_STATUS) and what it sees (DISTANCE_SENSOR, up to eight at
        # a time, so not faster: a telemetry radio has little room). One nobody declared is looked for once a second.
        lidar = ((1, 5), (132, 5)) if self.lidar.declared else ((132, 1),)
        for msg_id, hz in ((30, 10), (33, 10), (24, 5), (162, 2), (193, 5), *lidar,
                           *(((124, 10),) if self.blade_gps2 else ())):
            self.command(511, msg_id, 1e6 / hz)                # MAV_CMD_SET_MESSAGE_INTERVAL

    # -- adapter -------------------------------------------------------------------------
    @property
    def altitude(self) -> float | None:
        """The height to grade by, in site units, or None if none has been reported within the last second."""
        return self.height if time.monotonic() - self.height_at <= HEIGHT_FRESH_S else None

    def _height(self, alt_mm: float) -> None:
        """Take in a height reported in millimetres above mean sea level."""
        self.height = float(self.frame.height_to_local(alt_mm / 1000.0 / self.frame.world_m))
        self.height_at = time.monotonic()

    @property
    def fix_ok(self) -> bool:
        """Is the GNSS fix good enough to grade by, and was it reported within the last second (`FIX_FRESH_S`)? A
        fix type that has stopped coming (the GPS unplugged, the stream lost when the autopilot restarted) is no fix.
        """
        return self.fix >= self.min_fix and time.monotonic() - self.fix_at <= FIX_FRESH_S and not self._inaccurate

    @property
    def position_known(self) -> bool:
        """Is the position measured: a receiver with a 3D fix or better, reporting, and an autopilot that uses it?"""
        ekf = self.ekf is None or (bool(self.ekf & EKF_POSITION) and not self.ekf & (EKF_GUESSING | EKF_GPS_GLITCH))
        now = time.monotonic()
        # A position that has stopped coming is not a measurement of where the machine is now: the last one must not
        # be read as "it stands".
        fresh = self.pose is None or now - self.pose_at <= POSITION_FRESH_S
        return ekf and fresh and self.fix >= 3 and now - self.fix_at <= FIX_FRESH_S and self.disagree < 2

    @property
    def _inaccurate(self) -> bool:
        """Does the receiver itself put its error above what RTK gives? Asked only where RTK is required."""
        return self.min_fix >= 5 and self.h_acc > MAX_H_ACC_M

    @property
    def fix_name(self) -> str:
        """The fix type in words, for the state message."""
        if time.monotonic() - self.fix_at > FIX_FRESH_S:
            return "no-report"
        if self.fix >= self.min_fix and self._inaccurate:
            return f"{FIX_NAMES.get(self.fix, self.fix)}, error {self.h_acc:.2f} m"
        return FIX_NAMES.get(self.fix, str(self.fix))

    @property
    def person_driving(self) -> bool:
        """Is a person driving the vehicle: armed, in a mode where someone steers it?"""
        return self.armed and self.mode in PILOT_MODES

    @property
    def can_drive(self) -> bool:
        """Can the machine drive: is it armed, or may its engine be running? Disarmed, the autopilot moves no lever; but
        a lever that is jammed moves the machine for as long as the engine runs, and the kill relay lets it run."""
        return self.armed or self.relay_on

    @property
    def watchdog_lost(self) -> bool:
        """With a kill relay: has the watchdog script not said for 3 s that it watches the relay, or said otherwise?"""
        return self.kill_relay is not None and time.monotonic() - self.dog_at > WATCHDOG_SILENT_S

    @property
    def fault(self) -> str | None:
        """`vehicleLinkLost` when the vehicle's own heartbeat has not been heard for 3 s; `vehicleManualMode` while
        a person drives it; `killWatchdogLost` when the engine-kill script on the vehicle is no longer heard;
        `vehicleFenceBreach` while it reports being outside its fences (it holds there until a
        person drives it back); `vehiclePositionStale` when its position has stopped coming;
        `vehiclePositionUncertain` while the autopilot itself does not trust its position (for half a minute after
        it starts, or when it finds that the receiver jumped);
        `vehiclePositionDisagrees` when the receiver and the autopilot put it in different places;
        `vehicleStoppedItself` when it left our mission without being told to (its own failsafe, or someone on the
        transmitter: either way it is not to be sent off again); `stopUnconfirmed` when an e-stop has not been
        confirmed: use the button on the machine; `vehicleTilted` when it leans further than its `max_slope`,
        `vehicleRolledOver` past 45 degrees, and `vehicleTiltUnknown` when its lean is no longer reported;
        `vehicleEmergencyStopped` after an e-stop, for as long as this bridge
        runs: it arms the vehicle no more. Else None.
        """
        now = time.monotonic()                  # read once: every age below is measured from the same moment
        if now - self.last_hb >= VEHICLE_LINK_TIMEOUT_S:
            return "vehicleLinkLost"
        if self.person_driving:
            return "vehicleManualMode"
        if (self.disarming or self.relay_unconfirmed) and now - self.estop_at > UNCONFIRMED_S:
            return "stopUnconfirmed"
        # Before all that follow, which only hold the machine: one on its side has its antenna in the dirt and soon no
        # position either, and that must not hide the one fault here that cuts the engine.
        if self.rolled_since is not None and now - self.rolled_since >= TILT_FOR_S and not self.stopped_hard:
            return "vehicleRolledOver"
        if self.watchdog_lost:
            return "killWatchdogLost"
        if self.pose is not None and now - self.pose_at > POSITION_FRESH_S:
            return "vehiclePositionStale"
        if self.ekf is not None and (not self.ekf & EKF_POSITION or self.ekf & (EKF_GUESSING | EKF_GPS_GLITCH)):
            return "vehiclePositionUncertain"
        if self.breached:
            return "vehicleFenceBreach"
        if self.stopped_hard:
            return EMERGENCY_STOPPED
        if self.over_since is not None and now - self.over_since >= TILT_FOR_S:
            return "vehicleTilted"
        if now - self.slope_at > TILT_FRESH_S:
            return "vehicleTiltUnknown"
        if self.disagree >= 2:
            return "vehiclePositionDisagrees"
        # Last, because the machine stands for any of these and the others say more. `run_bridge` remembers it as it
        # does every fault: the machine stays stopped until a person's resume.
        return self.lidar.fault(now) or ("vehicleStoppedItself" if self.left_auto else None)

    @property
    def order_error(self) -> str | None:
        """Why the current order cannot run (the mission was refused), or None."""
        return self.failed

    @property
    def blocked(self) -> None:
        """Never: an ArduPilot vehicle does not report protective stops of its own."""
        return None

    def poll(self) -> None:
        """Read every MAVLink message that has arrived: heartbeat (armed, mode), position, fix type, waypoint reached,
        fence status. Also send this bridge's own heartbeat when one is due, and an e-stop again until the vehicle
        shows it took effect.

        The first poll after connecting switches the kill relay on, if there is one: by then the bridge is running
        and its heartbeat flows, so the autopilot's watchdog lets it stay on. What has arrived is read before that, and
        while the watchdog is not heard the relay stays off: nothing would drop it if this bridge crashed. It goes on at
        the first poll that hears the watchdog again. Raises ValueError if the vehicle refuses it or does not answer.
        """
        self._beat()
        while (msg := self.m.recv_match(blocking=False)) is not None:
            self._take(msg)
        if self.relay_wanted and not self.watchdog_lost:
            self.relay_wanted = False
            if not self.stopped_hard:
                self.relay(True)                # the engine may run from now until an e-stop or the bridge stops
        if (self.disarming or self.relay_unconfirmed) and time.monotonic() - self.stop_sent_at >= RESEND_S:
            self._hard_stop()                   # not yet confirmed: the command may have been lost
        self._pace()

    def _pace(self) -> None:
        """Slow the vehicle for what its lidar sees, and let it go faster again (`Lidar.allow`): a speed below the
        order's limit is sent at once and five times a second (the mission sets its own when it starts, and a command
        can be lost), and the order's limit once when the way is free (after that with each heartbeat, see `_take`).
        Only while it drives for us; never while a person does."""
        full = self.limit or self.top_speed
        if full is None or not self.lidar.declared or self.paused or self.person_driving:
            self.paced = self.lidar.cap = None
            return
        now = time.monotonic()
        speed = self.lidar.allow(full, now)
        if speed >= full:
            if self.paced is None:
                return                          # nothing was lowered
            self.paced = None
        elif self.paced is not None and speed >= self.paced - 0.05 and now - self.paced_at < PACE_S:
            return
        else:
            self.paced = speed
        self.paced_at = now
        self.command(CMD_CHANGE_SPEED, 1, speed, -1)

    def _take(self, msg: Any) -> None:
        """Take in one message. Only the vehicle's autopilot counts: on a shared link another vehicle's position, or a
        ground station's heartbeat (type 6), is somebody else's. So is that of a gimbal or a second computer on the same
        vehicle: its heartbeat, which is never "armed", once ended an e-stop's repeated disarm, and hid that the
        autopilot itself had fallen silent."""
        if not self._ours(msg):
            return
        t, now = msg.get_type(), time.monotonic()
        if t == "HEARTBEAT" and msg.type != 6:
            if now - self.last_hb >= VEHICLE_LINK_TIMEOUT_S:
                self._streams()                 # back after a gap: it may have restarted and forgotten the rates
            self.last_hb = now
            self.armed = bool(msg.base_mode & 128)      # 128: MAV_MODE_FLAG_SAFETY_ARMED
            self.mode = msg.custom_mode
            driving = self.armed and self.mode == MODE_AUTO
            if not self.paused:
                # It was armed when it was sent off (see `pause`): disarmed now, somebody or something disarmed it,
                # whether or not it had got as far as AUTO. It is not armed again from here.
                self.left_auto = self.left_auto or (self.in_auto and not driving) or not self.armed
                if driving and self.limit and self.paced is None:      # one lowered for the lidar's sake: see `_pace`
                    # A mission's speed limit is forgotten each time the vehicle goes back to AUTO after a hold: it
                    # then drives at its default. So the limit is given again, with every heartbeat it drives.
                    self.command(CMD_CHANGE_SPEED, 1, self.limit, -1)
                self.in_auto = self.in_auto or driving
            if not self.armed:
                self.disarming = False          # the e-stop has taken effect
            elif self.stopped_hard and not self.person_driving:
                self.disarming = True           # armed after an e-stop: an arming command crossed it on the way
        elif t == "GLOBAL_POSITION_INT":
            if msg.lat == 0 and msg.lon == 0:          # ArduPilot sends zeros until the EKF has an origin
                return
            x, y = self.frame.wgs84_to_local(msg.lat / 1e7, msg.lon / 1e7)
            h = bearing_to_heading(msg.hdg / 100.0, self.frame) if msg.hdg != 65535 else \
                (self.pose[2] if self.pose else 0.0)
            self.pose, self.pose_at = (float(x), float(y), h), now
            if not self.blade_gps2:
                self._height(msg.alt)                  # as the autopilot's position estimate has it
        elif t == "ATTITUDE":
            slope = lean(msg.roll, msg.pitch)          # not a number: infinite, as `lean` has it, and so too far
            self.slope, self.slope_at = slope, now
            self.over_since = (self.over_since or now) if slope > self.max_slope else None
            self.rolled_since = (self.rolled_since or now) if slope > ROLLED_SLOPE else None
        elif t == "GPS2_RAW" and self.blade_gps2 and msg.fix_type >= self.min_fix:
            # The antenna on the blade, only on a fix good enough, and, as for the first receiver, only while its own
            # error estimate is what RTK gives (0: it gives none).
            if self.min_fix < 5 or (getattr(msg, "h_acc", 0) or 0) / 1000.0 <= MAX_H_ACC_M:
                self._height(msg.alt)
        elif t == "GPS_RAW_INT":
            self.fix, self.fix_at = msg.fix_type, now
            self.h_acc = (getattr(msg, "h_acc", 0) or 0) / 1000.0
            if self.pose is not None and msg.fix_type >= 3:
                # The autopilot smooths the receiver's position, and goes on by its other sensors for a while when
                # the receiver jumps: the two part company before either looks wrong by itself.
                x, y = self.frame.wgs84_to_local(msg.lat / 1e7, msg.lon / 1e7)
                far = math.hypot(float(x) - self.pose[0], float(y) - self.pose[1]) * self.frame.unit_m
                self.disagree = self.disagree + 1 if far > DISAGREE_M else 0
        elif t == "SYS_STATUS":
            self.lidar.health(bool(msg.onboard_control_sensors_present & LASER
                                   and msg.onboard_control_sensors_health & LASER), now)
        elif t == "DISTANCE_SENSOR":
            if not self.lidar.seen and not self.lidar.declared and 0 <= msg.orientation < 8:
                print("dirtlathe: this machine has a lidar (or another sensor that measures distances), and the "
                      "program does not say so: IT STOPS NOTHING. To use it, give the machine a lidar_stop "
                      "(docs/FIELD.md)",
                      file=sys.stderr, flush=True)
            self.lidar.distance(msg.orientation, msg.current_distance / 100.0, msg.max_distance / 100.0, now)
        elif t == "MISSION_ITEM_REACHED":
            self.reached = msg.seq
        elif t == "EKF_STATUS_REPORT":
            self.ekf = msg.flags
        elif t == "STATUSTEXT" and msg.severity <= 4 and msg.text != self.said:      # warnings and worse
            self.said = msg.text
            print(f"dirtlathe: autopilot says: {msg.text}", file=sys.stderr, flush=True)
        elif t == "NAMED_VALUE_FLOAT" and str(msg.name).rstrip("\x00") == WATCHDOG_ALIVE:
            self._heard_watchdog(float(msg.value), msg.time_boot_ms / 1000.0, now)
        elif t == "FENCE_STATUS":
            self.breached = bool(msg.breach_status)
        elif t == "COMMAND_ACK" and msg.command == CMD_SET_RELAY:
            # Answers do not say which command they answer, only the order they come in: those to our "on"s first.
            on = self.ons > 0
            self.ons -= on
            self.relay_answer = (on, msg.result)
            if not on and msg.result == 0:
                self.relay_unconfirmed = False  # the e-stop's relay-off has taken effect

    def _heard_watchdog(self, value: float, boot: float, now: float) -> None:
        """The watchdog script has said `value`, at `boot` seconds by the autopilot's clock.

        It counts from when it was sent, not from when it came: messages held up on the way (a radio link, a buffer
        nobody read) and then delivered say that the script ran some time ago. The quickest message so far tells how
        the two clocks stand to each other, which may drift by a thousandth. One that is not newer than the last is a
        repeat, or came late, and says nothing. (After the autopilot has restarted none is newer. Its relay is off then,
        and this bridge has to be started again anyway.) Any value but this version's with this relay is no watchdog, at
        once: another copy, one that watches nothing, or another relay."""
        if boot <= self.dog_boot:
            return
        self.dog, self.dog_boot = value, boot
        lead = now - boot
        if self.dog_lead is not None:
            lead = min(lead, self.dog_lead[0] + (now - self.dog_lead[1]) * 1e-3)
        self.dog_lead = (lead, now)
        good = self.kill_relay is not None and value == WATCHDOG_VERSION * 100 + self.kill_relay
        self.dog_at = boot + lead if good else -1.0e9

    def _hold_first(self, timeout: float = 10.0) -> None:
        """Put the vehicle in HOLD before anything else is done with it, and see that it goes. One that a person
        drives, or that sits disarmed in a mode a person steers in, is left alone. Raises ValueError if it does not
        hold: a vehicle that does not obey that is not to be given a mission."""
        end, sent = time.monotonic() + timeout, 0.0
        while self.mode != MODE_HOLD and self.mode not in PILOT_MODES:
            if time.monotonic() > end:
                raise ValueError(f"the vehicle does not go to HOLD (it stays in mode {self.mode})")
            if time.monotonic() - sent >= HOLD_RESEND_S:
                sent = time.monotonic()
                self.set_mode(MODE_HOLD)
            msg = self.m.recv_match(blocking=True, timeout=0.1)
            if msg is not None:
                self._take(msg)

    def start(self, path: list[tuple[float, float]], order: dict, max_speed_ms: float | None) -> None:
        """Upload the order as a mission. The vehicle is in HOLD for the upload (which blocks for up to
        10 s). If it refuses or does not answer, the last mission is still on board: nothing of it may
        count toward this order, and the vehicle must not be put in AUTO to run it again."""
        self.n_wp, self.reached, self.paused, self.failed = 0, -1, True, None
        self.in_auto = False                    # not seen driving this one yet: a late heartbeat may tell of the last
        self.limit = max_speed_ms
        if not self.person_driving:             # never take the machine from someone driving it
            self.set_mode(MODE_HOLD)
        try:
            items = mission_items(path, self.frame, max_speed_ms)
            self.upload(items)
        except UploadStoppedError:
            self.failed = "stoppedDuringUpload"
            return
        except ValueError as e:
            self.failed = "vehicleMissionRejected"
            print(f"dirtlathe: {order.get('orderId')}: {e}", file=sys.stderr, flush=True)
            return
        self.n_wp = len(items) - 1              # it is armed when it may go (see `pause`), and not before

    def pause(self, on: bool) -> None:
        """Hold the vehicle (`on`) or let it run its mission.

        The command is repeated (a hold five times a second, a start once a second) until the vehicle's heartbeat
        shows the mode, because a single MAVLink command can be lost. AUTO needs the vehicle armed, so a resume arms
        first and sets the mode on a later call. A vehicle stopped by an e-stop is never re-armed from here, nor is
        one that left AUTO or was disarmed without being told to, until it has been held once more.

        The bridge calls this every cycle, also with no order, so a vehicle left running a mission is held. It
        sends nothing while a person drives the vehicle, and a hold is not repeated to a vehicle sitting
        disarmed in a mode a person steers in (as ArduPilot starts up): it cannot move by itself there, and
        someone may be about to drive it.
        """
        if on:
            self.in_auto = self.left_auto = False
        if self.person_driving:
            return
        # HOLD is the only mode without a mission of ours on board, after an e-stop, and once it has stopped itself.
        on = on or self.n_wp == 0 or self.stopped_hard or self.left_auto
        want = MODE_HOLD if on else MODE_AUTO
        settled = on and self.mode in PILOT_MODES
        again = HOLD_RESEND_S if on else 1.0
        if on != self.paused or (self.mode != want and not settled and time.monotonic() - self.sent_at > again):
            self.sent_at = time.monotonic()          # resend until the vehicle's heartbeat shows the mode
            if on or self.armed:
                self.set_mode(MODE_HOLD if on else MODE_AUTO)
            elif self.mode in PILOT_MODES:
                self.set_mode(MODE_HOLD)          # out of a mode a person steers in before it is armed
                return
            elif not self.stopped_hard:
                # AUTO needs arming; a later call sets the mode. Asked once a second, not every cycle: an autopilot
                # that refuses to arm was sent fifty commands a second, and each refusal is a warning to its pilot.
                if time.monotonic() - self.arm_at >= ARM_RESEND_S:
                    self.arm_at = time.monotonic()
                    self.arm(True)
                return
            self.paused = on

    def estop(self) -> None:
        """Emergency stop: HOLD, a forced disarm, and the engine's kill relay off. Each is sent again every half
        second (by `poll`) until it is confirmed: the disarm by the vehicle's heartbeat, the relay by the vehicle's
        acknowledgement. From then on only a person at the vehicle can arm it, and the kill relay stays off until
        this bridge is started again.
        """
        self.stopped_hard = self.disarming = True
        self.estop_at = time.monotonic()
        self.relay_wanted = self.relay_on = False
        self.relay_unconfirmed = self.kill_relay is not None
        self._hard_stop()

    def _hard_stop(self) -> None:
        """Send what of the e-stop is not yet confirmed, once: HOLD and a forced disarm, and the kill relay off."""
        self.stop_sent_at = time.monotonic()
        if self.disarming:
            self.set_mode(MODE_HOLD)
            self.arm(False, force=True)
        if self.relay_unconfirmed and self.kill_relay is not None:
            self.command(CMD_SET_RELAY, self.kill_relay, 0)

    def fraction(self) -> float:
        """How far through the mission, 0 to 1, by waypoints reached."""
        return max(self.reached, 0) / max(self.n_wp, 1)

    def done(self) -> bool:
        """Has the last waypoint of this order's mission been reached?"""
        return self.n_wp > 0 and self.reached >= self.n_wp

    def close(self) -> None:
        """Drop the engine's kill relay, if there is one, and close the MAVLink connection.

        Every way the bridge stops goes through here (`run_bridge` closes its adapter in a `finally`, and the
        command line turns a service manager's SIGTERM into a normal exit), so stopping the bridge stops the
        engine. If the vehicle does not confirm it, the autopilot's watchdog drops the relay once this bridge's
        heartbeat stops.
        """
        try:
            self._see_it_hold()
            if self.kill_relay is not None:
                try:
                    # Without this bridge's heartbeat from here on, and asked five times a second: the autopilot's
                    # watchdog then cuts the engine 0.8 s from now whatever becomes of these commands. With the
                    # heartbeat going on while an answer was waited for, a command lost on the way put the cut off
                    # by up to two seconds.
                    self.relay(False, timeout=2.0, beat=False, again=0.2)
                except ValueError as e:
                    print(f"dirtlathe: {e}; the autopilot's watchdog drops it once this bridge is silent",
                          file=sys.stderr, flush=True)
        finally:
            self.m.close()                      # the link is closed whatever happened to the relay

    def _see_it_hold(self, timeout: float = 1.2) -> None:
        """Before leaving: if the vehicle is in AUTO, send HOLD until its heartbeat shows it. One command can be lost,
        and after this nobody is left to repeat it but the autopilot's own failsafe."""
        end = time.monotonic() + timeout
        while self.armed and self.mode == MODE_AUTO and time.monotonic() < end:
            self.set_mode(MODE_HOLD)
            msg = self.m.recv_match(blocking=True, timeout=0.1)
            if msg is not None:
                self._take(msg)

    def implement(self, pwm: int) -> None:
        """Move the blade's actuator: set the blade servo output to a pulse width in microseconds."""
        if self.blade_servo is not None:
            self.command(CMD_SET_SERVO, self.blade_servo, pwm)

    # -- MAVLink -------------------------------------------------------------------------
    def command(self, cmd: int, *p: float) -> None:
        """Send a COMMAND_LONG with up to seven parameters (the rest are zero)."""
        q = [*p, *[0.0] * (7 - len(p))]
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, *q)

    def upload(self, items: list[tuple], timeout: float = 10.0, kind: int = MISSION) -> None:
        """Upload a mission (or, with `kind=FENCE`, the fences) with the MAVLink mission protocol: send the count,
        then answer each request for an item until the vehicle acknowledges.

        Raises ValueError if the vehicle rejects the upload or does not finish within `timeout` seconds. Meanwhile
        stops are acted on (`urgent`), and end a mission's upload at once, and a vehicle that has not yet gone to HOLD
        is told again.
        """
        m = self.m
        what = "fence" if kind == FENCE else "mission"
        end, asked, counted = time.monotonic() + timeout, False, -1.0e9
        while time.monotonic() < end:
            if not asked and time.monotonic() - counted >= 1.0:     # sent again until the vehicle answers
                counted = time.monotonic()
                m.mav.mission_count_send(m.target_system, m.target_component, len(items), kind)
            self._beat()
            if kind == MISSION:
                if self.urgent():
                    raise UploadStoppedError("stopped during the mission upload")
                if not self.person_driving and self.mode not in (MODE_HOLD, *PILOT_MODES) \
                        and time.monotonic() - self.sent_at >= HOLD_RESEND_S:
                    self.sent_at = time.monotonic()
                    self.set_mode(MODE_HOLD)
            msg = m.recv_match(blocking=True, timeout=0.1)
            if msg is None:
                continue
            if msg.get_type() not in ("MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"):
                self._take(msg)
                continue
            if not self._ours(msg) or getattr(msg, "mission_type", MISSION) != kind:
                continue
            asked = True
            if msg.get_type() == "MISSION_ACK":
                if msg.type != 0:
                    raise ValueError(f"vehicle rejected the {what} (MAV_MISSION_RESULT {msg.type})")
                return
            if not 0 <= msg.seq < len(items):
                continue
            s, fr, cmd, p1, p2, p3, p4, x, y, z = items[msg.seq]
            m.mav.mission_item_int_send(m.target_system, m.target_component, s, fr, cmd, 0, 1,
                                        p1, p2, p3, p4, x, y, z, kind)
        raise ValueError(f"{what} upload timed out")

    def _beat(self) -> None:
        """Send this bridge's heartbeat five times a second, as a ground station (type 6, no autopilot: 8).

        The vehicle's ground-station failsafe watches for it: if this bridge or the radio link dies, the vehicle
        holds by itself (see `setup`).
        """
        if self.stopped_hard and self.kill_relay is not None:
            # After an emergency stop the engine's relay is to go off and stay off until this bridge is started again.
            # The relay-off command is sent until the vehicle confirms it, but one that is lost or refused each time
            # left the relay on for as long as this heartbeat went on: it is what the autopilot's watchdog waits for.
            # Silent from here, the watchdog drops the relay within 0.8 s whatever becomes of the commands, and the
            # autopilot's own failsafe holds, which the e-stop has asked for already.
            return
        if time.monotonic() - self.beat_at >= BEAT_S:
            self.beat_at = time.monotonic()
            self.m.mav.heartbeat_send(6, 8, 0, 0, 0)

    def param(self, names: tuple[str, ...], value: float | None = None, timeout: float = 2.0) -> tuple[str, float]:
        """Read a parameter, or set it when `value` is given; returns its name and the value the vehicle reports.

        `names` lists the parameter's name in current firmware first, then older names. Raises ValueError if the
        vehicle answers to none of them.
        """
        m = self.m
        for name in names:
            if value is None:
                m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
            else:
                m.mav.param_set_send(m.target_system, m.target_component, name.encode(), float(value), 9)  # REAL32
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                self._beat()
                msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
                if msg is not None and self._ours(msg) and str(msg.param_id).rstrip("\x00") == name:
                    return name, float(msg.param_value)
        raise ValueError(f"the vehicle does not answer for parameter {' / '.join(names)}")

    def _lidar_there(self) -> None:
        """The program says that this machine has a lidar: see that the autopilot is set up for one, and that it can be
        told when it fails. Nothing is written. Raises ValueError otherwise: better not to start than to rely on a
        sensor that is not there."""
        def ask(name: str) -> float:
            """One parameter, asked for three times: a request can be lost."""
            for left in (2, 1, 0):
                try:
                    return self.param((name,))[1]
                except ValueError:
                    if not left:
                        raise
            raise AssertionError
        if ask("PRX1_TYPE") == 0:
            raise ValueError("the program says this machine has a lidar (lidar_stop), and the autopilot has none set "
                             "up (PRX1_TYPE is 0): set it up (docs/FIELD.md), or take lidar_stop out of the program")
        if ask("RNGFND1_TYPE") != 0:
            # Both answer in one bit of SYS_STATUS: a rangefinder that works would vouch for a lidar that has died.
            raise ValueError("the autopilot has a rangefinder as well (RNGFND1_TYPE is not 0), and then does not say "
                             "when the lidar has failed: set RNGFND1_TYPE to 0, or take lidar_stop out of the program")
        with contextlib.suppress(ValueError):               # firmware without a second one does not answer
            if self.param(("PRX2_TYPE",))[1] != 0:
                print("dirtlathe: WARNING: the autopilot has two lidars and says only that one of them works: when the "
                      "other fails, nothing here notices", file=sys.stderr, flush=True)

    def setup(self, fences: list[tuple]) -> None:
        """Make the vehicle protect itself, and say what was changed.

        * Its ground-station failsafe is switched on and pointed at this bridge: without the bridge's heartbeat
          for 0.8 s (bridge crashed, radio lost), the vehicle holds.
        * `fences` are uploaded and switched on: the vehicle holds if it leaves the working area or enters an
          exclusion zone, and plans its routes around them, whatever mission it is given.
        * A range of ground stations that takes in more than this bridge is taken away (`_one_station`).

        Parameters that already have the wanted value are not touched. The changes are stored on the vehicle
        and stay after this program ends. Raises ValueError if the vehicle refuses any of it: better not to
        start than to run unprotected.
        """
        top = [(("WP_SPEED",), round(self.top_speed, 2), "m/s: the machine's max_speed")] if self.top_speed else []
        station = ""                                      # the name its firmware has for "my ground station"
        for names, want, why in [*VEHICLE_SETUP, *top]:
            if not fences and names[0] in ("FENCE_ENABLE", "FENCE_TYPE", "FENCE_ACTION", "OA_TYPE"):
                continue                                  # the program states no boundary and no exclusion zone
            name, have = self.param(names)
            if names[0] == "MAV_GCS_SYSID":
                station = name
            if abs(have - want) > 1e-6:
                name, now = self.param((name,), want)
                if abs(now - want) > 1e-6:
                    raise ValueError(f"the vehicle did not accept {name} = {want:g} (it reports {now:g})")
                print(f"dirtlathe: vehicle parameter {name}: {have:g} -> {want:g} ({why})", file=sys.stderr, flush=True)
                if name == "OA_TYPE":
                    print("dirtlathe: RESTART THE AUTOPILOT, then start this again: it takes OA_TYPE only when it "
                          "starts, and will not arm before (once per autopilot)", file=sys.stderr, flush=True)
        self._one_station(station, write=True)
        if fences:
            self.upload(fences, kind=FENCE)
            n, i = 0, 0
            while i < len(fences):                        # each corner carries its polygon's corner count
                n, i = n + 1, i + int(fences[i][3])
            print(f"dirtlathe: uploaded {n} fence polygon(s), {len(fences)} corners", file=sys.stderr, flush=True)

    def watchdog(self, relay: int) -> None:
        """Check that the autopilot runs the engine kill watchdog script, and point it at `relay`.

        The script adds the parameter DLK_RELAY when it starts, so a vehicle that does not answer for it is not
        running the script. Raises ValueError then (saying where the script is and how to install it), and if
        the vehicle will not take the relay number: without the watchdog a crashed bridge would leave the engine
        running.
        """
        try:
            name, have = self.param((WATCHDOG_PARAM,))
        except ValueError:
            raise ValueError(f"the autopilot is not running the engine kill watchdog, so a crashed bridge would leave "
                             f"the engine running: copy {watchdog_script()} to APM/scripts/ on its SD card, set "
                             f"SCR_ENABLE to 1 and restart it (docs/FIELD.md, \"The engine kill\")") from None
        if abs(have - relay) > 1e-6:
            name, now = self.param((name,), relay)
            if abs(now - relay) > 1e-6:
                raise ValueError(f"the vehicle did not accept {name} = {relay} (it reports {now:g})")
            print(f"dirtlathe: vehicle parameter {name}: {have:g} -> {relay} (the engine kill watchdog watches this "
                  "relay)", file=sys.stderr, flush=True)
        # The relay has to come up off when the autopilot starts, and on has to mean on: it is the autopilot starting
        # again (a brown-out, a crash) that cuts the engine then, with nothing of this bridge's left to do it.
        # `dirtlathe preflight` looks at the two as well; a bridge started without it did not.
        n = f"RELAY{relay + 1}"
        for what, must in (("DEFAULT", True), ("INVERTED", False)):
            value = None
            for _ in range(3):                            # asked three times: one lost request must not pass for
                try:                                      # "this firmware has no such setting"
                    value = self.param((f"{n}_{what}",), timeout=1.0)[1]
                    break
                except ValueError:
                    continue
            if value is None:
                if must:
                    raise ValueError(f"the vehicle does not answer for {n}_{what}: is {n} set up "
                                     f"({n}_FUNCTION 1, {n}_PIN)?")
                continue                                  # firmware from before it could be inverted
            if abs(value) > 1e-6:
                raise ValueError(f"the autopilot's {n}_{what} is {value:g}, not 0: " + (
                    "the engine's relay would come up ON when the autopilot starts again, and the engine run with "
                    "nothing watching" if what == "DEFAULT" else "off would be on") + f". Set {n}_{what} to 0")
        # It now has to say that it is this version's copy and watches this relay. What it said before does not count,
        # and may still be on its way or lie in a buffer: so it has to say it twice, as far apart here as by its own
        # clock (half a second). Old messages come all at once.
        while (msg := self.m.recv_match(blocking=False)) is not None:
            self._take(msg)
        self.dog, self.dog_at, asked = None, -1.0e9, time.monotonic()
        heard: tuple[float, float] | None = None              # the first good one: (when it came, its own time)
        alive = False
        while not alive and time.monotonic() - asked < WATCHDOG_SILENT_S:
            self._beat()
            last = self.dog_boot
            msg = self.m.recv_match(blocking=True, timeout=0.1)
            if msg is not None:
                self._take(msg)
            if self.dog_boot == last:
                continue                                      # nothing new from the script
            came = time.monotonic()
            if self.dog_at < -1.0e8:
                heard = None                                  # it says something else
            elif heard is None or came - heard[0] < self.dog_boot - heard[1] - 0.25:
                heard = came, self.dog_boot                   # the first, or those before it were old
            else:
                alive = self.dog_boot - heard[1] >= 0.4
        if not alive:
            said = self.dog
            pin = f"RELAY{relay + 1}_FUNCTION and RELAY{relay + 1}_PIN"
            raise ValueError("the engine kill watchdog on the autopilot " + (
                "is an older copy, which does not say what it is" if said is None else
                f"watches no relay that is set up: check {pin}" if said == 0 else
                f"says it is version {said // 100:g} and watches relay {said % 100:g}"
                if said != WATCHDOG_VERSION * 100 + relay else "said once that it runs, and then no more")
                + f". This dirtlathe needs version {WATCHDOG_VERSION} on relay {relay}: copy "
                f"{watchdog_script()} to APM/scripts/ on its SD card again and restart it")

    def _watched(self) -> None:
        """With the vehicle's set-up left alone (`--no-vehicle-setup`): check that the autopilot counts this bridge,
        and nothing else, as its ground station. The watchdog script measures the silence of the system MAV_GCS_SYSID
        names. Set to an operator's laptop (255 is the usual default), a crashed bridge would leave the engine running
        for as long as the laptop stays connected; so would a range of ground stations that takes the laptop in
        (`_one_station`). Nothing is written. Raises ValueError otherwise."""
        name, have = self.param(("MAV_GCS_SYSID", "SYSID_MYGCS"))
        if abs(have - GCS_SYSTEM) > 1e-6:
            raise ValueError(f"the autopilot's {name} is {have:g}, not {GCS_SYSTEM}: its engine kill watchdog would "
                             f"watch another ground station and not this bridge. Set {name} to {GCS_SYSTEM}, or run "
                             "without --no-vehicle-setup")
        self._one_station(name, write=False)

    def _one_station(self, station: str, write: bool) -> None:
        """See that the autopilot takes this bridge alone for its ground station, and no range of system ids above it.

        ArduPilot 4.7 has a second parameter, MAV_GCS_SYSID_HI: set higher than the bridge's id (to 255, that is), an
        operator's laptop is a ground station too, and its heartbeat keeps the failsafe from holding and the watchdog
        script from cutting the engine when this bridge has crashed. With `write` it is set to 0 (no range); without,
        ValueError is raised and nothing is written. Firmware from before 4.7 has no such parameter and takes one id
        only: it is known by the older name of the first one (`station` is the name it answered to), and is not asked.
        The two new names came in together (ArduPilot's source for Rover 4.6.3 has neither, for 4.7.3 both), so one that
        has the new name has the second parameter: if it does not answer for it, asked three times, the answer was
        lost on the way and ValueError is raised. It is not taken for "no range"."""
        if station != "MAV_GCS_SYSID":
            return
        for _ in range(3):
            try:
                have = self.param((GCS_RANGE,))[1]
                break
            except ValueError:
                continue
        else:
            raise ValueError(f"the vehicle does not answer for parameter {GCS_RANGE}, so it cannot be told whether its "
                             "engine kill watchdog watches this bridge alone: check the link and start again")
        if have <= GCS_SYSTEM:
            return                                # no range, or one that ends at this bridge
        if not write:
            raise ValueError(f"the autopilot's {GCS_RANGE} is {have:g}: it takes every ground station from "
                             f"{GCS_SYSTEM} to {have:g} for its own, so its engine kill watchdog would be kept content "
                             f"by an operator's laptop and not by this bridge alone. Set {GCS_RANGE} to 0, or run "
                             "without --no-vehicle-setup")
        now = self.param((GCS_RANGE,), 0)[1]
        if abs(now) > 1e-6:
            raise ValueError(f"the vehicle did not accept {GCS_RANGE} = 0 (it reports {now:g})")
        print(f"dirtlathe: vehicle parameter {GCS_RANGE}: {have:g} -> 0 (the failsafe and the engine kill watchdog "
              "watch this bridge alone, not an operator's laptop as well)", file=sys.stderr, flush=True)

    def relay(self, on: bool, timeout: float = 3.0, beat: bool = True, again: float = 1.0) -> None:
        """Switch the kill relay on or off and wait for the vehicle to acknowledge it (sent again every `again`
        seconds; with `beat`, this bridge's heartbeat goes on meanwhile).

        Before each "on" is sent, and while its answer is awaited, stops that have arrived are acted on (`urgent`).
        After an e-stop no "on" is sent and this returns at once: the e-stop has switched the relay off itself.

        Raises ValueError if the vehicle refuses or does not answer: a run circuit nobody controls is not started.
        """
        assert self.kill_relay is not None
        m = self.m
        end, sent = time.monotonic() + timeout, 0.0
        while time.monotonic() < end:
            if beat:
                self._beat()
            if on:
                self.urgent()                             # first: an e-stop may be waiting to be read
                if self.stopped_hard:
                    return
            if time.monotonic() - sent >= again:
                sent = time.monotonic()
                self.ons += on
                self.relay_on = on
                self.command(CMD_SET_RELAY, self.kill_relay, 1 if on else 0)
            msg = m.recv_match(blocking=True, timeout=0.1)
            self.relay_answer = None
            if msg is not None:
                self._take(msg)
            if self.relay_answer is not None and self.relay_answer[0] == on:
                result = self.relay_answer[1]
                if result != 0:                           # MAV_RESULT_ACCEPTED
                    raise ValueError(f"the vehicle refused relay {self.kill_relay} (MAV_RESULT {result}): "
                                     "check RELAYn_PIN and RELAYn_FUNCTION")
                print(f"dirtlathe: kill relay {self.kill_relay} {'on' if on else 'off'}", file=sys.stderr,
                      flush=True)
                return
        raise ValueError(f"the vehicle did not acknowledge relay {self.kill_relay}")

    def set_mode(self, mode: int) -> None:
        """Ask for an ArduPilot custom mode (the 1 says the number is a custom mode)."""
        self.m.mav.set_mode_send(self.m.target_system, 1, mode)

    def arm(self, on: bool, force: bool = False) -> None:
        """Arm or disarm the motors. `force` disarms even while moving."""
        self.command(CMD_ARM, 1 if on else 0, FORCE_DISARM if force else 0)


def run_mavlink(model: Model, name: str, broker: str, url: str, frame: Frame, min_fix: int = 6,
                sim_world: bool = False, max_wall_s: float | None = None, setup: bool = True,
                blade: Blade | None = None, blade_servo: int | None = None, blade_gps2: bool = False,
                kill_relay: int | None = None, margin_m: float = 10.0):
    """Bridge one MAVLink vehicle as dirtlathe machine `name` (see `bridge.run_bridge`).

    With `setup` (the default) the vehicle is first given the site's fences and its failsafe is switched on; see
    `Vehicle.setup`. Without, its own configuration is trusted as it is. With `blade` and `blade_servo` the
    bridge also holds the vehicle's blade to the next-pass surface through that servo output, by the height of
    the vehicle or, with `blade_gps2`, of the second GPS antenna on the blade. With `kill_relay` the engine's
    run circuit is held through that autopilot relay, and dropped by an e-stop, when the bridge stops, and by the
    autopilot's watchdog when the bridge falls silent (see `Vehicle`). `margin_m` is the turning room around the
    work area, for the vehicle's fences and for the bridge's own check.
    """
    if not sim_world:
        other_bridge(str(model.site["name"]), name, broker)   # before the vehicle is touched: see there
    fences = fence_items(model, frame, margin_m) if setup else None
    vehicle = Vehicle(url, frame, min_fix, fences=fences, blade_servo=blade_servo if blade else None,
                      blade_gps2=bool(blade) and blade_gps2, kill_relay=kill_relay,
                      top_speed=float((model.machines[name].get("max_speed") or Quantity(3, "mph")).si)
                      if name in model.machines else None,
                      max_slope=slope_limit(model.machines.get(name, {})),
                      # On a simulated site nothing real is near, and its vehicles have no lidar.
                      lidar=Lidar(*(distances(model.machines.get(name) or {}) or ())) if not sim_world else None)
    return run_bridge(model, name, broker, vehicle, sim_world, max_wall_s, blade=(blade, vehicle) if blade else None,
                      margin_m=margin_m)


def blade_zero(url: str, frame: Frame, servo: int, down_pwm: int, elevation: float, seconds: float = 3.0,
               gps2: bool = False, min_fix: int = 6) -> dict:
    """Measure a blade's `height` for `--blade-height`: lower the blade onto a mark of known `elevation` (site
    units), read the vehicle's altitude for a few seconds, and return how far it is above the cutting edge.

    Returns {"blade_height", "altitude", "spread", "samples"}; `spread` is the highest reading minus the lowest,
    which says how steady the height is. `gps2` reads the second GPS, as `--blade-gps2` does. A height counts only on
    a fix of `min_fix` or better, as when grading: without RTK it can be metres off, and as steady as a good one.
    """
    v = Vehicle(url, frame, min_fix=min_fix, blade_servo=servo, blade_gps2=gps2)
    try:
        v.implement(down_pwm)
        got: list[float] = []
        end, seen = time.monotonic() + seconds, 0.0
        while time.monotonic() < end:
            v.poll()
            if v.height is not None and v.height_at != seen and (gps2 or v.fix_ok):    # a new reading, on a good fix
                seen = v.height_at
                got.append(v.height)
            time.sleep(0.05)
    finally:
        v.close()
    if not got:
        raise ValueError(f"the vehicle reported no height on a fix good enough (--min-fix {min_fix}, "
                         f"{FIX_NAMES.get(min_fix, min_fix)}): wait for it and try again")
    mean = sum(got) / len(got)
    return {"blade_height": round(mean - elevation, 4), "altitude": round(mean, 4),
            "spread": round(max(got) - min(got), 4), "samples": len(got)}
