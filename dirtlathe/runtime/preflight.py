"""Before the bridge is started: `dirtlathe preflight` reads the autopilot, the position, the program and the broker,
and says what is not as the field test needs it.

The bridge sets up what it can and refuses to start without the engine's watchdog. This looks at what the bridge does
not: the wiring settings a person typed in, the version of the firmware, where on the site the machine says it is, and
the known mark. The mark is the only thing that shows a fix on a wrong solution, a base station that was moved or a
wrong `--origin` (docs/SAFETY.md, "Still open", 3): every other check is content with a position that is a metre off.

**It changes nothing.** It reads parameters and listens. Start it with the bridge stopped, on the bridge's port, or on
a port of its own.

Each line of the result is one of three:

* `ok`      it was looked at and is as it should be;
* `NOT OK`  it was looked at and is wrong: do not go on. The command exits with status 1;
* `look`    it could not be told from here, or is a person's to judge.

"All ok" is not permission to start. It says nothing about wires, levers, people or ground: that is the rest of
docs/FIELD_CHECKLIST.md.
"""
from __future__ import annotations

import json
import math
import os
import time
from collections import deque
from collections.abc import Sequence
from typing import Any, NamedTuple

import numpy as np

from .. import wire
from ..checker import Model
from ..geo import Frame
from ..grid import points_in_polygon
from ..takeoff import slope_limit
from .bus import Bus, parse_broker
from .guard import site_limits
from .lidar import distances
from .mavlink import FIX_NAMES, GCS_RANGE, GCS_SYSTEM, LASER, MAX_H_ACC_M, VEHICLE_SETUP, WATCHDOG_PARAM, lean
from .stoptime import Listener, standing

FIRST_SPEED_M_S = 0.45                  # 1 mph, and a hair: the checklist's speed for the first movement
MARK_OFF_M = 0.05                       # the checklist's limit at the known mark
MARK_AGAIN_S, MARK_OLD_S = 600.0, 12 * 3600.0    # a second reading at least ten minutes after one of today's
CLOCKS_S = 1.0                          # the checklist's limit: a resume counts for 3 s by the machine's clock
TESTED = (4, 7, 3)                      # the ArduPilot Rover that docs/SAFETY.md was measured on
MAV_TYPE_ROVER = 10
LEFT, RIGHT = 73, 74                    # SERVOn_FUNCTION: throttle left and throttle right, the two drive levers
STEER, THROTTLE = 26, 70                # the same: steering and throttle, of a machine that steers with its wheels
DRIVE, TURN = 94, 95                    # one control's two actuators, worked by drive_controls.lua
PEDAL, SELECTOR, BRAKE = 96, 97, 98     # and a pedal, a selector and a brake, worked by it too
CONTROLS_PARAM = "DLC_VERSION"          # the parameter that script adds: there only if it has run
CONTROLS_VERSION = 2                    # VERSION in drive_controls.lua: raise both with every change to the script
# The kinds of drive control the kit has settings for: the outputs each needs, one of each, with what it is for. Those
# after the bar are only read by the script: nothing may be wired to them. docs/DRIVE_CONTROLS.md says which machine has
# which.
CONTROLS: dict[str, tuple[str, dict[int, str], tuple[int, ...]]] = {
    "levers": ("two levers", {LEFT: "left lever", RIGHT: "right lever"}, ()),
    "one": ("one control", {DRIVE: "pushes and pulls it", TURN: "turns it"}, (LEFT, RIGHT)),
    "wheel": ("steering and a travel lever", {STEER: "steers", THROTTLE: "travel lever"}, ()),
    "pedals": ("steering, pedal, selector and brake", {STEER: "steers", PEDAL: "pedal", SELECTOR: "selector",
                                                        BRAKE: "brake"}, (THROTTLE,)),
    "dozer": ("a dozer's joystick, decelerator and brake", {TURN: "turns it", PEDAL: "decelerator",
                                                             SELECTOR: "selector", BRAKE: "brake"}, (LEFT, RIGHT)),
}
SCRIPTED = {DRIVE: "both", TURN: "both", SELECTOR: "both", PEDAL: "one", BRAKE: "one"}      # the ends each is moved to
OUTPUTS = range(1, 17)                  # SERVO1 to SERVO16
# GPSn_TYPE (GPS_TYPE and GPS_TYPE2 before Rover 4.6). A heading comes from one receiver with two antennas (Unicore,
# Septentrio), or from two receivers with one antenna each that are set up as a pair, base and rover (u-blox, DroneCAN):
# half a pair gives none. The Unicore with one antenna is the one on the buy list, and gives none.
RECEIVERS = ("GPS1_TYPE", "GPS2_TYPE", "GPS_TYPE", "GPS_TYPE2")
TWO_ANTENNAS = frozenset({25, 26})
PAIRS = (frozenset({17, 18}), frozenset({22, 23}))
ONE_ANTENNA_UNICORE = 24
YAW_FROM_GPS = (2, 3)                   # EK3_SRC1_YAW: the receiver's heading; the same, with a compass to fall back on


class Check(NamedTuple):
    """One line of the result: what was looked at, whether it is right (None: a person has to look), and what was
    seen."""
    name: str
    ok: bool | None
    detail: str


# -- what the values mean (no vehicle needed) ---------------------------------------------------------------------
def program_checks(model: Model, machine: str) -> list[Check]:
    """The program: a fence to keep to, and a first movement no faster than the checklist says."""
    out = []
    boundary = (model.site.get("boundary") or {}).get("polygon")
    out.append(Check("work area", bool(boundary), "the site states a boundary" if boundary else
                     "the site states no boundary: only its zones and stockpiles would fence the machine in"))
    q = model.machines[machine].get("max_speed")
    slow = q is not None and float(q.si) <= FIRST_SPEED_M_S
    out.append(Check("speed", True if slow else None, f"max_speed is {float(q.si) / 0.44704:.1f} mph" + (
        "" if slow else ": the first movements are to be made at 1 mph") if q is not None else
        "the machine has no max_speed, which means 3 mph: the first movements are to be made at 1 mph"))
    return out


def wanted_params(relay: int | None) -> list[str]:
    """The parameters `param_checks` looks at, besides those the bridge sets (`VEHICLE_SETUP`)."""
    n = None if relay is None else relay + 1
    names = ["ARMING_SKIPCHK", "ARMING_CHECK", "EK3_SRC1_YAW", "COMPASS_ENABLE", "COMPASS_DEV_ID", *RECEIVERS,
             GCS_RANGE, *(f"SERVO{i}_FUNCTION" for i in OUTPUTS)]
    if n is not None:
        names += ["SCR_ENABLE", WATCHDOG_PARAM, *(f"RELAY{n}_{w}" for w in ("FUNCTION", "PIN", "DEFAULT", "INVERTED"))]
    return names


def script_params(p: dict[str, float]) -> list[str]:
    """What more to read of a machine whose controls drive_controls.lua works, from the parameters read so far: the
    script's version and the travel of its outputs. Nothing for any other: asking for what is not there takes
    seconds."""
    ends = [f"SERVO{i}_{w}" for i in OUTPUTS if p.get(f"SERVO{i}_FUNCTION") in SCRIPTED
            for w in ("MIN", "TRIM", "MAX", "REVERSED")]
    return [CONTROLS_PARAM, *ends] if ends else []


def param_checks(p: dict[str, float], relay: int | None, controls: str | None = None) -> list[Check]:
    """The autopilot's settings, from the parameters it answered for (one it does not have is not in `p`). `controls`:
    the kind of drive control the machine has (a key of `CONTROLS`), if the person has said."""
    out = []
    if relay is None:
        out.append(Check("engine kill", False, "no --kill-relay: a stuck lever could not be stopped by software"))
    else:
        n = f"RELAY{relay + 1}"
        bad = [f"{name} is {p[name]:g}, not {want:g}" if name in p else f"{name} is not there"
               for name, want in ((f"{n}_FUNCTION", 1), (f"{n}_DEFAULT", 0), (f"{n}_INVERTED", 0))
               if p.get(name) != want]
        if p.get(f"{n}_PIN", -1) < 0:
            bad.append(f"{n}_PIN is not set")
        out.append(Check("kill relay", not bad, "; ".join(bad) or
                         f"{n} on pin {p[f'{n}_PIN']:g}, off at power-up, not inverted"))
        runs = p.get("SCR_ENABLE") == 1 and WATCHDOG_PARAM in p
        out.append(Check("engine kill watchdog", runs, "kill_watchdog.lua is running" if runs else
                         "kill_watchdog.lua is not running: copy it to APM/scripts/ on the SD card, set SCR_ENABLE to "
                         "1 and restart the autopilot"))
    out.append(_drive(p, controls))
    out.append(_heading(p))
    if "ARMING_SKIPCHK" in p:                                    # 4.7 names the checks left out; older ones those made
        skips = p["ARMING_SKIPCHK"] != 0
    elif "ARMING_CHECK" in p:
        skips = p["ARMING_CHECK"] != 1
    else:
        skips = None
    out.append(Check("arming checks", None if skips is None else not skips,
                     "could not be read" if skips is None else
                     "some of the autopilot's own checks before arming are switched off" if skips else "all are on"))
    differ = [names[0] for names, want, _ in VEHICLE_SETUP
              if (have := next((p[k] for k in names if k in p), None)) is None or abs(have - want) > 1e-6]
    if p.get(GCS_RANGE, 0) > GCS_SYSTEM:
        # A range of ground stations that takes in an operator's laptop: its heartbeat would keep the engine's watchdog
        # content after the bridge has crashed. The bridge sets it to 0, or with --no-vehicle-setup will not start.
        differ.append(GCS_RANGE)
    elif "MAV_GCS_SYSID" in p and GCS_RANGE not in p:
        differ.append(f"{GCS_RANGE} (it could not be read)")     # firmware with the one name has the other
    out.append(Check("bridge's settings", None if differ else True,
                     f"the bridge will set {', '.join(differ)}" + (
                         ". Start it once, then RESTART the autopilot: OA_TYPE counts only from its start"
                         if "OA_TYPE" in differ else "") if differ else "already as the bridge wants them"))
    return out


def _drive(p: dict[str, float], want: str | None = None) -> Check:
    """What the autopilot drives with (`CONTROLS`), and whether all of it is there. It cannot be seen from here what the
    machine has: without `want`, anything but two levers is for a person to confirm."""
    name = "drive outputs"
    on = {code: [i for i in OUTPUTS if p.get(f"SERVO{i}_FUNCTION") == code]
          for _, worked, read in CONTROLS.values() for code in (*worked, *read)}
    used = {code for code, where in on.items() if where}
    # The kind whose own outputs are there. Those that the script works are told by those, and come first: they have
    # the plain ones besides.
    boxed = bool(used & {PEDAL, SELECTOR, BRAKE})
    kind = "dozer" if boxed and TURN in used else "pedals" if boxed else "one" if used & {DRIVE, TURN} else \
        "wheel" if used & {STEER, THROTTLE} and not used & {LEFT, RIGHT} else "levers"
    what, worked, read = CONTROLS[kind]
    wrong = [f"{worked.get(code, 'read by the script')} (SERVOn_FUNCTION {code}) on "
             f"{on[code] or 'none'}" for code in (*worked, *read) if len(on[code]) != 1]
    if wrong:
        return Check(name, False, f"{what}: one output each is needed, but {'; '.join(wrong)}")
    extra = sorted(used - set(worked) - set(read))
    if extra:
        return Check(name, False, f"{what}, and outputs of another kind of control as well (SERVOn_FUNCTION "
                                  f"{', '.join(map(str, extra))}): set those to 0")
    for code in worked:
        if code not in SCRIPTED:
            continue
        s = f"SERVO{on[code][0]}"
        low, mid, high = (p.get(f"{s}_{w}", math.nan) for w in ("MIN", "TRIM", "MAX"))
        there = mid - low if p.get(f"{s}_REVERSED") == 1 else high - mid         # how far it can go the way it must
        if not (low <= mid <= high and (low < mid < high if SCRIPTED[code] == "both" else there > 0)):
            return Check(name, False, f"{what}: {s}_MIN, _TRIM and _MAX are {low:g}, {mid:g} and {high:g}, which gives "
                                      f"the output for \"{worked[code]}\" no travel the way it has to go")
    if kind in ("one", "pedals", "dozer") and (p.get("SCR_ENABLE") != 1 or p.get(CONTROLS_PARAM) != CONTROLS_VERSION):
        return Check(name, False, f"{what}: drive_controls.lua is not running, or is not this version's. Copy it to "
                                  "APM/scripts/ on the SD card, set SCR_ENABLE to 1 and restart the autopilot")
    said = f"{what}: " + ", ".join(f"output {on[code][0]} {text}" for code, text in worked.items()) + (
        f". Nothing may be wired to {' and '.join(str(on[code][0]) for code in read)}" if read else "")
    if kind in ("wheel", "pedals"):
        said += ". It cannot turn on the spot, and no room for a turn is planned: one way only"
    if want is not None and want != kind:
        return Check(name, False, f"{said}. The machine was said to have {CONTROLS[want][0]}: load the file for that")
    if want is None and kind != "levers":
        return Check(name, None, f"{said}. Is that what this machine has? (--controls {kind} says so)")
    return Check(name, True, said)


def _heading(p: dict[str, float]) -> Check:
    """Where the autopilot takes its heading from. A machine on tracks turns on the spot, so its position does not tell
    which way it faces, and some boards (the Matek H743) have no compass of their own.

    Set to the receiver's heading, the receiver has to be one that gives it: the setting alone says nothing about what
    is plugged in. A Unicore set up as one with one antenna (a UM980, or a UM982 still set as one) gives none, and is
    wrong. Any other kind that is not known for its two antennas is for a person to look at."""
    source = p.get("EK3_SRC1_YAW")
    if source in YAW_FROM_GPS:
        kinds = {name: p[name] for name in RECEIVERS if p.get(name)}       # 0 is "no receiver here"
        two = [f"{name} {kind:g}" for name, kind in kinds.items() if kind in TWO_ANTENNAS]
        if two:
            return Check("heading", True, f"from a receiver with two antennas ({', '.join(two)})")
        said = ", ".join(f"{name} is {kind:g}" for name, kind in kinds.items())
        have = set(kinds.values())
        if any(pair <= have for pair in PAIRS):
            return Check("heading", True, f"from two receivers set up as a pair ({said})")
        if any(pair & have for pair in PAIRS):
            # Base or rover alone. With no other receiver set up at all there is certainly no heading; with one of
            # another kind (1 is "find out which") it may yet be the other half.
            alone = len(kinds) == 1
            return Check("heading", False if alone else None, f"set to the receivers' (EK3_SRC1_YAW {source:g}), but "
                         f"{said}: half a pair of two" + ("" if alone else ". See that the other is its other half"))
        if ONE_ANTENNA_UNICORE in kinds.values():
            return Check("heading", False, f"set to the receiver's (EK3_SRC1_YAW {source:g}), but {said}: a Unicore "
                                           "with one antenna, which gives none. With two antennas (a UM982) it is "
                                           "GPS1_TYPE 25")
        return Check("heading", None, f"set to the receiver's (EK3_SRC1_YAW {source:g}), and " + (
            f"{said}: see that it gives one" if kinds else "which receiver it is could not be read"))
    if source == 8:
        return Check("heading", None, "worked out from movement: it has none until it has been driven, and at 1 mph "
                                      "there is little to go by")
    if source == 1:
        there = p.get("COMPASS_ENABLE") == 1 and p.get("COMPASS_DEV_ID", 0) != 0
        return Check("heading", there, "from a compass" if there else
                     "set to a compass, and there is none: connect one, or use a receiver with two antennas")
    return Check("heading", None, "could not be read" if source is None else f"EK3_SRC1_YAW is {source:g}")


def yaw_check(gps: Any, gps2: Any = None, second: bool = False) -> Check:
    """Whether a heading is coming from the receiver now, for an autopilot set to take it from there. In GPS_RAW_INT
    and GPS2_RAW the field `yaw` is 0 for a receiver that is not set up to give one, 65535 for one that is and cannot
    just now (an antenna unplugged or under cover, the two not yet fixed to each other), and otherwise the heading in
    hundredths of a degree, 36000 for north. With a `second` receiver set up, the heading may be in its report alone:
    if that did not come (not every port sends it), nothing can be said from the first one's 0."""
    yaws = [y for y in (getattr(m, "yaw", None) for m in (gps, gps2)) if y is not None]
    good = [y for y in yaws if 0 < y <= 36000]
    if good:
        return Check("receiver's heading", True, f"{good[0] % 36000 / 100:.1f} degrees from north")
    if 65535 in yaws:
        return Check("receiver's heading", False, "none now: both antennas need the sky, and their cables the receiver")
    if second and getattr(gps2, "yaw", None) is None:
        return Check("receiver's heading", None, "the second receiver did not report (GPS2_RAW): look at it in a "
                                                 "ground station")
    return Check("receiver's heading", False if yaws else None,
                 "the receiver is not set up to give one (GPS1_TYPE, and GPS1_MB_TYPE with the antennas' offsets)"
                 if yaws else "the receiver did not report")


def lidar_check(declared: tuple[float, float] | None, p: dict[str, float], status: Any,
                distance: Any) -> list[Check]:
    """A lidar on the machine: what the program says (`declared`, from `lidar.distances`) against what the autopilot
    has and reports. Nothing for a machine that has none and says so. Whether it sees a person where one stands is for
    the checklist: that takes a person, not a message."""
    fitted = p.get("PRX1_TYPE", 0.0)
    if declared is None:
        return [Check("lidar", None, "the autopilot has one (PRX1_TYPE is not 0) and the program does not say so: IT "
                                     "STOPS NOTHING. Give the machine a lidar_stop to use it")] if fitted else []
    if not fitted:
        return [Check("lidar", False, "the program declares one (lidar_stop) and the autopilot has none: PRX1_TYPE is "
                                      + ("0" if "PRX1_TYPE" in p else "not there"))]
    if p.get("RNGFND1_TYPE"):
        return [Check("lidar", False, "RNGFND1_TYPE is not 0: with a rangefinder as well the autopilot does not say "
                                      "when the lidar has failed")]
    if status is None or not status.onboard_control_sensors_present & status.onboard_control_sensors_health & LASER:
        return [Check("lidar", False, "it does not work" if status is not None else
                      "the autopilot does not say whether it works")]
    if distance is None:
        # The autopilot reports no distance when it sees nothing at all: right on open ground, and just what a covered
        # window looks like. So how far it reaches is not known either, and it is not said to work.
        return [Check("lidar", None, "the autopilot says it works, but NO DISTANCE CAME: right only where nothing "
                                     "stands around the machine. Put something in its view and run this again")]
    reach = distance.max_distance / 100.0
    if 0 < reach < declared[0]:
        return [Check("lidar", False, f"it sees {reach:.1f} m, and is to stop the machine at {declared[0]:.1f} m")]
    if p.get("PRX2_TYPE"):
        return [Check("lidar", None, "the autopilot has two and says only that one of them works: the bridge does not "
                                     "notice when the other fails")]
    return [Check("lidar", True, f"works; stops the machine at {declared[0]:.1f} m and slows it from {declared[1]:.1f} "
                                 "m, measured from the lidar")]


def position_checks(gps: Any, ekf: bool | None, wander: dict | None, at: tuple[float, float] | None,
                    inside: Sequence | None, min_fix: int) -> list[Check]:
    """The position: the receiver's fix and its own error estimate, the autopilot's trust in it, whether a standing
    machine would be taken for standing, and whether it is on the site at all."""
    fix = getattr(gps, "fix_type", 0)
    error = (getattr(gps, "h_acc", 0) or 0) / 1000.0
    good = fix >= min_fix and (min_fix < 5 or error <= MAX_H_ACC_M)
    out = [Check("fix", good, f"{FIX_NAMES.get(fix, fix)}, {getattr(gps, 'satellites_visible', '?')} satellites"
                 + (f", its own error estimate {error:.3f} m" if error else ", no error estimate given")
                 + ("" if good else f": {FIX_NAMES[min_fix]} is needed")),
           Check("autopilot's position", ekf, "it trusts it" if ekf else
                 "it does not trust it (yet): wait a minute, sky in view" if ekf is False else "not reported")]
    if wander is not None:
        out.append(Check("standing still", wander["ok"], f"fastest {wander['fastest_m_s']} m/s (the engine is cut at "
                         f"{wander['limit_m_s']}), spread {wander['spread_m']} m in {wander['seconds']:.0f} s"))
    else:
        out.append(Check("standing still", False, "too few positions came to tell"))
    if at is None and inside is not None:
        out.append(Check("on the site", False, "no position came: where it is is not known"))
    if at is not None and inside is not None:
        on = bool(points_in_polygon(list(inside), np.array([at[0]]), np.array([at[1]]))[0])
        out.append(Check("on the site", on, f"it is at ({at[0]:.1f}, {at[1]:.1f})" + (
            "" if on else ", outside the work area: is --origin right?")))
    return out


def mark_check(read: tuple[float, float], mark: tuple[float, float], unit_m: float, fix: int, earlier: list[dict],
               now: float, spread_m: float = 0.0, min_fix: int = 6) -> tuple[Check, dict]:
    """The receiver's reading at a known mark, in site units, beside those taken before (`earlier`). Good only when
    it is within `MARK_OFF_M` and so was one taken at least ten minutes ago, today: one good reading can be luck, and
    a base that settles or drifts shows only in time. A reading without the fix that is needed counts for nothing, and
    one that jumped about (`spread_m`, from its mean) is not a reading. Also returns the line for the record."""
    off = math.hypot(read[0] - mark[0], read[1] - mark[1]) * unit_m
    row = {"mark": [round(c, 4) for c in mark], "read": [round(c, 4) for c in read], "off_m": round(off, 3),
           "fix": fix, "wall": round(now, 1), "when": time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(now))}
    said = f"the antenna reads {off * 100:.1f} cm from the mark"
    row["spread_m"] = round(spread_m, 3)
    if fix < min_fix:
        return Check("known mark", False, f"{said}, but only with a {FIX_NAMES.get(fix, fix)} position"), row
    if spread_m > MARK_OFF_M:
        return Check("known mark", False, f"the readings jumped about, up to {spread_m * 100:.0f} cm: no use"), row
    if off > MARK_OFF_M:
        return Check("known mark", False, f"{said}, over {MARK_OFF_M * 100:.0f}: a wrong base position, --origin, "
                                          "rotation or fix. Do not go on"), row
    before = [r for r in earlier if r.get("mark") == row["mark"] and r.get("fix", 0) >= min_fix
              and r.get("spread_m", 0.0) <= MARK_OFF_M and MARK_AGAIN_S <= now - r["wall"] <= MARK_OLD_S]
    if not before:
        return Check("known mark", None, f"{said}. Read it again in ten minutes (with --marks FILE, to compare)"), row
    then = before[-1]
    return Check("known mark", then["off_m"] <= MARK_OFF_M,
                 f"{said}, and read {then['off_m'] * 100:.1f} cm {(now - then['wall']) / 60:.0f} minutes ago"), row


def lean_check(attitude: Any, limit: float) -> Check:
    """How far the autopilot says the machine leans. An autopilot mounted askew, or never levelled, reads a slope where
    there is none and none where there is one: a person has to hold it against a level."""
    if attitude is None:
        return Check("lean", False, "the autopilot does not say how the machine leans (ATTITUDE): it would be stopped")
    slope = lean(attitude.roll, attitude.pitch)
    said = f"it reads {slope * 100:.0f} % (it is stopped at {limit * 100:g} %)" if math.isfinite(slope) else \
        "it reads as lying on its side"
    if slope > limit:
        return Check("lean", False, f"{said}: is the autopilot mounted level, and AHRS_ORIENTATION right?")
    return Check("lean", None, f"{said}: hold a level against the machine's frame and compare")


def version_check(msg: Any, vehicle_type: int | None) -> Check:
    """The firmware: an ArduPilot Rover, and the version the failsafe times were measured on."""
    if vehicle_type != MAV_TYPE_ROVER:
        return Check("firmware", False, f"this is not a ground rover (MAV_TYPE {vehicle_type}): load ArduPilot Rover")
    v = getattr(msg, "flight_sw_version", 0)
    if not v:
        return Check("firmware", None, "a rover; it does not say which version")
    have = (v >> 24 & 255, v >> 16 & 255, v >> 8 & 255)
    text = "ArduPilot Rover " + ".".join(map(str, have))
    return Check("firmware", True if have == TESTED else None, text + ("" if have == TESTED else
                 f": docs/SAFETY.md was measured on {'.'.join(map(str, TESTED))}, others have not been tried"))


# -- reading it ---------------------------------------------------------------------------------------------------
class Reader(Listener):
    """The listener of `stoptime`, which also reads parameters and keeps the receiver's own positions."""

    def __init__(self, url: str, timeout: float = 30.0, relay: int = 0):
        """Connect; see `Listener`."""
        self.antenna: deque[tuple[float, float]] = deque(maxlen=2_000)     # (lat, lon) as the receiver gave them
        self.params: dict[str, float] = {}
        super().__init__(url, timeout, relay)

    def take(self, msg: Any) -> None:
        """Take in one message."""
        super().take(msg)
        if msg.get_srcSystem() != self.system:
            return
        if msg.get_type() == "GPS_RAW_INT" and msg.fix_type >= 3:
            self.antenna.append((msg.lat / 1e7, msg.lon / 1e7))
        elif msg.get_type() == "PARAM_VALUE":
            self.params[str(msg.param_id).rstrip("\x00")] = float(msg.param_value)

    def read_params(self, names: list[str], tries: int = 3) -> dict[str, float]:
        """The parameters it answers for. One it does not have it does not answer for, so what is missing is asked for
        `tries` times: a request can be lost."""
        for _ in range(tries):
            missing = [n for n in names if n not in self.params]
            for i in range(0, len(missing), 10):                 # a few at a time: a slow radio link has little room
                part = missing[i:i + 10]
                for n in part:
                    self.m.mav.param_request_read_send(self.system, self.component, n.encode(), -1)
                self.listen(1.0, lambda: self.params.keys() >= set(part))     # noqa: B023 (called before `part` changes)
        return {n: self.params[n] for n in names if n in self.params}

    def version(self) -> Any:
        """Its AUTOPILOT_VERSION message, or None."""
        self.m.mav.command_long_send(self.system, self.component, 512, 0, 148, 0, 0, 0, 0, 0, 0)
        self.listen(2.0, lambda: "AUTOPILOT_VERSION" in self.newest)
        return self.newest.get("AUTOPILOT_VERSION")


def broker_checks(site: str, broker: str, seconds: float = 3.0) -> list[Check]:
    """The broker: that not just anybody may use it, that no e-stop is pressed, and, by the controller's heartbeat,
    that this computer's clock agrees with the site computer's."""
    b = parse_broker(broker)
    closed = b.tls and bool(b.user or os.environ.get("DIRTLATHE_BROKER_USER"))
    out = [Check("broker", closed, "encrypted, with a name and password" if closed else
                 "open: anybody on the network could resume the machine. Use `dirtlathe broker` and mqtts://NAME@HOST")]
    bus = Bus(broker, f"dirtlathe-preflight-{os.getpid()}").start(
        [wire.topic(site, None, "safety"), wire.topic(site, None, "estop")])
    pressed: bool | None = None
    least: float | None = None                                   # the quickest heartbeat says most about the clocks
    try:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for topic, msg in bus.drain(0.1):
                if topic.endswith("/estop"):
                    pressed = msg.get("pressed") is not False    # one that cannot be read is a pressed one
                elif isinstance(msg.get("timestamp"), str):
                    try:
                        d = time.time() - wire.parse_ts(msg["timestamp"])
                    except ValueError:
                        continue
                    least = d if least is None or abs(d) < abs(least) else least
    finally:
        bus.stop()
    out.append(Check("site e-stop", not pressed, "PRESSED" if pressed else "not pressed"))
    out.append(Check("clocks", None if least is None else abs(least) <= CLOCKS_S,
                     "no controller is heard: start `dirtlathe drive` (or `run`) on the site computer to compare them"
                     if least is None else
                     f"{abs(least):.1f} s apart from the site computer's"))
    return out


def _rows(path: str | None) -> list[dict]:
    """The readings of the mark kept in a file, if there is one."""
    if not path or not os.path.exists(path):
        return []
    with open(path, encoding="utf-8") as f:
        return [json.loads(ln) for ln in f if ln.strip()]


def run_preflight(model: Model, machine: str, url: str, frame: Frame, relay: int | None = 0, min_fix: int = 6,
                  broker: str | None = None, mark: tuple[float, float] | None = None, marks: str | None = None,
                  margin_m: float = 10.0, seconds: float = 10.0, controls: str | None = None) -> list[Check]:
    """`dirtlathe preflight`: every check, in the order they are printed."""
    if machine not in model.machines:
        raise ValueError(f"no machine named {machine!r}")
    out = program_checks(model, machine)
    earlier = _rows(marks)                                       # read first: a broken file is told before the wait
    v = Reader(url, relay=relay or 0)
    try:
        out.append(version_check(v.version(), v.kind))
        names = [n for group, _, _ in VEHICLE_SETUP for n in group]
        params = v.read_params([*wanted_params(relay), *names, "PRX1_TYPE", "PRX2_TYPE", "RNGFND1_TYPE"])
        params |= v.read_params(script_params(params))
        out += param_checks(params, relay, controls)
        from_gps = params.get("EK3_SRC1_YAW") in YAW_FROM_GPS
        second = bool(params.get("GPS2_TYPE") or params.get("GPS_TYPE2"))
        if from_gps and second:
            # "Send me this message": the second receiver's report (GPS2_RAW, 124), twice a second. A port sends it
            # only if asked, and of two receivers that make a pair it is the second that has the heading.
            v.m.mav.command_long_send(v.system, v.component, 511, 0, 124, 1e6 / 2, 0, 0, 0, 0, 0)
        v.m.mav.command_long_send(v.system, v.component, 511, 0, 30, 1e6 / 5, 0, 0, 0, 0, 0)    # ATTITUDE, 5 a second
        if params.get("PRX1_TYPE"):
            for msg_id in (1, 132):                              # SYS_STATUS and DISTANCE_SENSOR, for `lidar_check`
                v.m.mav.command_long_send(v.system, v.component, 511, 0, msg_id, 1e6 / 5, 0, 0, 0, 0, 0)
        # The position is judged by what comes from here on: one that has stopped coming must not pass on its last word.
        v.track.clear()
        v.antenna.clear()
        for old in ("GPS_RAW_INT", "GPS2_RAW", "GLOBAL_POSITION_INT", "ATTITUDE", "SYS_STATUS", "DISTANCE_SENSOR"):
            v.newest.pop(old, None)
        v.now.pop("ekf", None)
        v.listen(seconds)
        track, antenna = list(v.track), list(v.antenna)
        try:
            wander = standing(track)
        except ValueError:
            wander = None                                        # no positions: `position_checks` says so
        gps, where = v.newest.get("GPS_RAW_INT"), v.newest.get("GLOBAL_POSITION_INT")
        at = None
        if where is not None and (where.lat or where.lon):
            x, y = frame.wgs84_to_local(where.lat / 1e7, where.lon / 1e7)
            at = (float(x), float(y))
        out += position_checks(gps, v.now.get("ekf"), wander, at, site_limits(model, margin_m)[0], min_fix)
        out.append(lean_check(v.newest.get("ATTITUDE"), slope_limit(model.machines[machine])))
        if from_gps:
            out.append(yaw_check(gps, v.newest.get("GPS2_RAW"), second))
        out += lidar_check(distances(model.machines[machine]), params, v.newest.get("SYS_STATUS"),
                           v.newest.get("DISTANCE_SENSOR"))
    finally:
        v.close()
    if mark is not None:
        if not antenna:
            out.append(Check("known mark", False, "the receiver gave no position"))
        else:
            # The receiver's own position, not the autopilot's: the mark is under the antenna.
            xs, ys = frame.wgs84_to_local([a[0] for a in antenna], [a[1] for a in antenna])
            mx, my = float(xs.mean()), float(ys.mean())
            spread = float(np.hypot(xs - mx, ys - my).max()) * frame.unit_m
            check, row = mark_check((mx, my), mark, frame.unit_m, getattr(gps, "fix_type", 0), earlier, time.time(),
                                    spread, min_fix)
            out.append(check)
            if marks:
                with open(marks, "a", encoding="utf-8") as f:
                    f.write(json.dumps(row) + "\n")
    if broker:
        out += broker_checks(model.site["name"], broker)
    return out


def text(checks: list[Check]) -> str:
    """The result for people, one check a line."""
    word = {True: "ok", False: "NOT OK", None: "look"}
    return "\n".join(f"{word[c.ok]:7} {c.name:22} {c.detail}" for c in checks)
