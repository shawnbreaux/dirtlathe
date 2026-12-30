"""How long a stop takes and how far the machine goes: `dirtlathe stoptime`.

The field checklist asks for every way of stopping to be tried, timed and measured. This does the timing from the
autopilot's own reports, on a telemetry port of its own, so that a number on the checklist is a measurement and not a
thumb on a stopwatch. For one stop it says when the autopilot went to HOLD, when it disarmed, when the engine's kill
relay was reported off, when the machine stood still and how far it had gone, and then watches that it does not set
off again.

It also measures a machine that *stands* (`--standing`): how fast and how far its reported position wanders. The
bridge cuts the engine when a machine told to stop still moves at 0.10 m/s (`guard.STILL_M_S`); a receiver whose
position wanders faster than that would have it cut for nothing, and this is how to find out before relying on it.

**It only listens.** It asks the autopilot to send some messages on this one port, and nothing else: no heartbeat (so
the autopilot's failsafe and the engine's watchdog never take it for the bridge), no mode, no parameter. The one thing
it can set going is the command given with `--do`, which is the person's own.

**What it cannot see.** The machine's position as the autopilot has it, not the tracks: on stands the machine does not
move, and only the times of HOLD, disarm and relay mean anything. The relay as the autopilot drives it, not the
engine. And no position, no measurement: a stop caused by a lost GPS is measured by hand.

**Two witnesses for "at rest".** The autopilot's position is a forecast: it adds the speed times the delay it takes its
receiver to have. Where it takes too much, its position runs ahead of the machine, and it is already at the end while
the machine still rolls the last centimetres. By that position alone the time came out up to 0.20 s short in ArduPilot's
simulator. The receiver's own reports forecast nothing and can only be late, so the time given is the later of the two:
it errs on the long side (docs/SAFETY.md says by how much).

Nothing grows without limit: the newest `MAX_TRACK` positions and `MAX_CHANGES` changes are kept.
"""
from __future__ import annotations

import json
import math
import os
import shlex
import subprocess
import sys
import time
from collections import deque
from collections.abc import Callable, Sequence
from itertools import pairwise
from typing import Any

# pymavlink chooses its protocol version when it is first imported, and takes MAVLink 1 unless told otherwise: ask for
# MAVLink 2 before that can happen. `dirtlathe stoptime` loads this module and not the bridge's, which asks too, so
# by itself it spoke MAVLink 1: the relay's report (message 376) is not in it, and a port set to MAVLink 2 is not heard.
os.environ.setdefault("MAVLINK20", "1")

from ..geo import m_per_deg_lat, m_per_deg_lon
from .guard import CREEP_M, STILL_M_S, STOP_PROOF_S

Sample = tuple[float, float, float]     # when (seconds, a clock that cannot be set), metres east, metres north
Change = tuple[float, str, Any]         # when, what ("mode", "armed", "relay", "fix", "ekf"), its new value

# The same numbers as in `mavlink.py` (a test compares them). That module needs an MQTT client; this one does not, so
# a record can be printed on any computer.
MODE_HOLD = 4
EKF_POSITION, EKF_GUESSING, EKF_GPS_GLITCH = 16, 128, 32768
FIX_NAMES = {0: "no-gps", 1: "no-fix", 2: "2d", 3: "3d", 4: "dgps", 5: "rtk-float", 6: "rtk-fixed"}

AUTOPILOT = 1                           # its MAVLink component: a gimbal or a computer on the machine has another
LISTENER_SYSTEM = 200                   # the MAVLink system this speaks as: not the bridge's 254, nor a laptop's 255
MUTE_S = 6.0                            # nothing heard on a TCP link for this long: connect anew, while there is time
LIMIT_S = 2.0                           # the checklist's limit from the stop to standing still
# This close to where it ended up, it has arrived. A stop dies away slowly, some 0.1 m/s with 3 cm to go, so a position
# a centimetre or two out is a tenth or two of a second.
REST_M = 0.02
# The same for the receiver's own reports, which come later than the machine and so need no such allowance. It is the
# distance the simulator's own times in docs/SAFETY.md are taken at.
FIX_REST_M = 0.03
MOVED_M = 0.3                           # after it stood, this far from there is setting off again
GAP_S = 1.0                             # no position for this long: the machine was not seen (the bridge's own limit)
# Standing for this long ends the measurement. The last centimetre can take a second: ended after 1 s, the place where
# it ended up was not yet known, and the time came out up to 0.05 s shorter.
SETTLED_S = 2.0
MAX_TRACK, MAX_CHANGES = 20_000, 1_000  # over half an hour of positions at 10 Hz


# -- working it out, from positions and changes alone --------------------------------------------------------------
def speeds(track: Sequence[Sample]) -> list[tuple[float, float]]:
    """(when, m/s) by the same rule as the bridge's guard: from the oldest position of the last 0.6 s, where that is at
    least 0.4 s old. A gap in the positions gives no speed until there are 0.4 s of them again."""
    out: list[tuple[float, float]] = []
    first = 0
    for i, (t, x, y) in enumerate(track):
        if i and t - track[i - 1][0] > GAP_S:
            first = i
        while t - track[first][0] > 0.6:
            first += 1
        t0, x0, y0 = track[first]
        if t - t0 >= 0.4:
            out.append((t, math.hypot(x - x0, y - y0) / (t - t0)))
    return out


def _pairs(track: Sequence[Sample], apart_s: float) -> list[tuple[Sample, Sample]]:
    """Each position with the newest one at least `apart_s` older."""
    out: list[tuple[Sample, Sample]] = []
    k = 0
    for p in track:
        while k + 1 < len(track) and p[0] - track[k + 1][0] >= apart_s - 1e-6:
            k += 1
        if p[0] - track[k][0] >= apart_s - 1e-6:
            out.append((track[k], p))
    return out


def standing(track: Sequence[Sample]) -> dict:
    """How much the position of a machine that stands still wanders, and whether the bridge would take that for a
    machine that has not stopped.

    `fast_run_s` is the longest time without a single speed below the guard's limit: the guard cuts the engine when a
    stop is followed by such a run from 0.5 to 1.5 s after it. `spread_m` is the diagonal of the box the positions
    lie in, the most the machine can seem to have drifted."""
    v = speeds(track)
    if not v:
        raise ValueError("too few positions to say anything: was the autopilot reporting its position?")
    run = longest = 0.0
    since: float | None = None
    for t, s in v:
        since = None if s < STILL_M_S else (t if since is None else since)
        run = t - since if since is not None else 0.0
        longest = max(longest, run)
    xs, ys = [p[1] for p in track], [p[2] for p in track]
    spread = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
    proof = STOP_PROOF_S - 0.5                       # the guard looks from 0.5 s after the stop
    return {"seconds": round(track[-1][0] - track[0][0], 1), "positions": len(track),
            "fastest_m_s": round(max(s for _, s in v), 3), "limit_m_s": STILL_M_S,
            "fast_run_s": round(longest, 2), "spread_m": round(spread, 3), "limit_m": CREEP_M,
            "ok": longest < proof and spread < CREEP_M}


def value_at(changes: Sequence[Change], what: str, t: float) -> Any:
    """What `what` was at time `t`: its newest change up to then, or None if there was none."""
    return next((v for when, w, v in reversed(changes) if w == what and when <= t), None)


def _first(changes: Sequence[Change], what: str, value: Any, t0: float) -> float | None:
    """How long after `t0` `what` became `value`, or None if it did not, or was so already."""
    if value_at(changes, what, t0) == value:
        return None
    return next((when - t0 for when, w, v in changes if w == what and v == value and when > t0), None)


def seen_well(track: Sequence[Sample], changes: Sequence[Change], t0: float, t1: float) -> bool:
    """Whether the machine's position was a measurement all the way from `t0` to `t1`: a 3D fix or better, an
    autopilot that trusts it, and no gap. What was never reported is not taken for good."""
    times = [t0, *(p[0] for p in track if t0 < p[0] < t1), t1]
    if any(b - a > GAP_S for a, b in pairwise(times)):
        return False
    for what, good in (("fix", lambda f: f >= 3), ("ekf", bool)):
        values = [value_at(changes, what, t0), *(v for t, w, v in changes if w == what and t0 < t <= t1)]
        if any(v is None or not good(v) for v in values):
            return False
    return True


def receiver_rest(fixes: Sequence[Sample], t0: float, t1: float) -> float | None:
    """When the machine had come to within `FIX_REST_M` of where it ended up, by the receiver's own positions alone;
    None if they do not show it: too few, a gap, or still moving at the end.

    Between two reports the moment is taken on the straight line. A machine that brakes is nearer its end than that
    line, so this too errs on the long side."""
    after = [p for p in fixes if t0 <= p[0] <= t1]
    v = speeds(after)
    times = [t0, *(p[0] for p in after), t1]
    if not v or v[-1][1] >= STILL_M_S or any(b - a > GAP_S for a, b in pairwise(times)):
        return None
    last = [p for p in after if after[-1][0] - p[0] <= 0.5]
    x, y = sum(p[1] for p in last) / len(last), sum(p[2] for p in last) / len(last)
    # What a position wanders by long after the stop is not the stop: look no further than this.
    until = next((t for t, s in reversed(v) if s >= STILL_M_S), t0) + SETTLED_S
    rest = after[0][0]
    for a, b in pairwise(after):
        far, near = math.hypot(a[1] - x, a[2] - y), math.hypot(b[1] - x, b[2] - y)
        if a[0] <= until and far > FIX_REST_M:
            rest = b[0] if near >= FIX_REST_M else a[0] + (b[0] - a[0]) * (far - FIX_REST_M) / (far - near)
    return rest


def measure(track: Sequence[Sample], changes: Sequence[Change], t0: float, t1: float,
            limit_s: float = LIMIT_S, *, fixes: Sequence[Sample]) -> dict:
    """One stop, given at `t0`, from what was seen until `t1`, when the machine stood (or was given up on). `track` is
    the autopilot's position, `fixes` the receiver's own; at rest is when both say so.

    `ok` is True or False only for a machine that was moving when the stop was given and was seen all the way; else
    None, and `why` says what to do instead."""
    out: dict[str, Any] = {
        "hold_s": _first(changes, "mode", MODE_HOLD, t0), "disarm_s": _first(changes, "armed", False, t0),
        "relay_off_s": _first(changes, "relay", False, t0), "speed_m_s": None, "rest_s": None, "distance_m": None,
        "ok": None, "why": ""}
    before = [s for t, s in speeds([p for p in track if t0 - 2.0 <= p[0] <= t0]) if t0 - t <= GAP_S]
    after = [p for p in track if p[0] >= t0]
    fix_types = [value_at(changes, "fix", t0), *(v for t, w, v in changes if w == "fix" and t0 < t <= t1)]
    out["lowest_fix"] = min((f for f in fix_types if f is not None), default=None)
    if not before or not after:
        out["why"] = "its position was not reported when the stop was given: measure by hand"
    elif before[-1] < STILL_M_S:
        out["speed_m_s"], out["why"] = before[-1], "it was standing when the stop was given: only the times above count"
    else:
        out["speed_m_s"] = before[-1]
        end = after[-1]
        last = [p for p in after if end[0] - p[0] <= 0.5]       # where it ended up: the mean of the last half second
        x, y = sum(p[1] for p in last) / len(last), sum(p[2] for p in last) / len(last)
        v = speeds(after)
        # At rest from the later of two moments: when it had come to where it ended up, which can be while its last few
        # centimetres are still being driven, and when it last moved at the guard's limit or faster over 0.2 s. The
        # guard's own speed looks back over 0.6 s and shows the braking for up to that long after it is over, so it
        # only says how far to look: a machine it calls standing is not set moving again by the noise in one position.
        slow = next((t for t, s in reversed(v) if s >= STILL_M_S), after[0][0])
        away = [b[0] for a, b in pairwise(after) if a[0] <= slow and math.hypot(a[1] - x, a[2] - y) > REST_M]
        moved = [b[0] for a, b in _pairs(after, 0.2)
                 if b[0] <= slow and math.hypot(b[1] - a[1], b[2] - a[2]) >= STILL_M_S * (b[0] - a[0])]
        at_rest = max([after[0][0], *away, *moved])
        by_receiver = receiver_rest(fixes, t0, t1)
        if not seen_well(track, changes, t0, t1):
            out["why"] = "its position was lost or not trusted meanwhile: measure by hand"
        elif not v or v[-1][1] >= STILL_M_S:
            out["ok"], out["why"] = False, f"STILL MOVING {t1 - t0:.0f} s after the stop"
        elif by_receiver is None:
            out["why"] = "the receiver's own positions do not show the stop: measure by hand"
        else:
            at_rest = max(at_rest, by_receiver)
            start = max((p for p in track if p[0] <= t0), key=lambda p: p[0])
            out["rest_s"], out["distance_m"] = at_rest - t0, math.hypot(x - start[1], y - start[2])
            out["ok"] = out["rest_s"] <= limit_s
            out["why"] = "" if out["ok"] else f"over the limit of {limit_s:g} s"
    return {k: round(v, 3) if isinstance(v, float) else v for k, v in out.items()}


# -- listening to the autopilot -----------------------------------------------------------------------------------
def open_link(mavutil: Any, url: str, **kw: Any) -> Any:
    """A MAVLink connection (`mavutil.mavlink_connection`), with a plain word where a serial port cannot be opened for
    want of pyserial: pymavlink needs it for a port such as /dev/ttyACM0 and does not ask for it when it is installed,
    so the first command on a machine's computer ended in a traceback."""
    try:
        return mavutil.mavlink_connection(url, **kw)
    except ModuleNotFoundError as e:
        if e.name != "serial":
            raise
        raise ValueError(f"{url} is a serial port, and that needs pyserial: pip install pyserial (or install "
                         "dirtlathe[mavlink] again: it brings it since 0.0.19)") from e


class Listener:
    """An autopilot heard on a port of its own. Nothing is asked of it but to send its messages here (`preflight.py`,
    which shares this, also reads its parameters)."""

    def __init__(self, url: str, timeout: float = 30.0, relay: int = 0):
        """Connect (a pymavlink connection string) and wait for the vehicle's heartbeat. `relay` is the kill relay, as
        `--kill-relay` counts them: 0 is RELAY1."""
        try:
            from pymavlink import mavutil
        except ImportError as e:
            raise ValueError("this needs pymavlink: pip install pymavlink") from e
        self.track: deque[Sample] = deque(maxlen=MAX_TRACK)
        self.fixes: deque[Sample] = deque(maxlen=MAX_TRACK)      # the receiver's own positions, as `track` counts them
        self.fix_stamp = 0                               # the autopilot's time on the newest of them
        # This clock minus the autopilot's, by each of the last position reports: the smallest is the one read soonest.
        # Only the newest 5 s, because the two clocks drift apart while a person takes their time over the stop.
        self.leads: deque[float] = deque(maxlen=50)
        self.changes: deque[Change] = deque(maxlen=MAX_CHANGES)
        self.now: dict[str, Any] = {}                    # the latest value of each thing that `changes` follows
        self.newest: dict[str, Any] = {}                 # the vehicle's newest message of each type
        self.relay = relay
        self.origin: tuple[float, float] | None = None   # the first position: metres are counted from there
        self.m: Any = open_link(mavutil, url, source_system=LISTENER_SYSTEM)
        try:
            end = time.monotonic() + timeout
            again, came = time.monotonic() + MUTE_S, 0
            while True:
                hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
                # The autopilot passes on what it hears on its other ports, the bridge's heartbeat too: only a
                # vehicle's own counts (6 is a ground station, 8 "not an autopilot").
                if hb is not None and hb.type != 6 and hb.autopilot != 8 and hb.get_srcComponent() == AUTOPILOT:
                    break
                now = time.monotonic()
                if now > end:
                    came += self.m.mav.total_bytes_received
                    raise ValueError(f"no vehicle heard on {url} in {timeout:.0f} s ({came} bytes came)")
                if now > again and url.startswith("tcp:"):
                    # Seen once, on GitHub, from a simulator that had answered on this port a minute before and drove
                    # on: connected, and not a heartbeat in 30 s. The cause was not found. This only listens, so to
                    # connect once more can hide nothing about the machine; and it is said.
                    came += self.m.mav.total_bytes_received
                    print(f"nothing heard on {url} for {MUTE_S:.0f} s ({came} bytes came): connecting again",
                          flush=True)
                    self.m.close()
                    self.m = open_link(mavutil, url, source_system=LISTENER_SYSTEM)
                    again = time.monotonic() + MUTE_S
            self.system, self.component, self.kind = hb.get_srcSystem(), hb.get_srcComponent(), hb.type
            # HEARTBEAT, GLOBAL_POSITION_INT, GPS_RAW_INT, EKF_STATUS_REPORT, RELAY_STATUS, on this port only.
            for msg_id, hz in ((0, 10), (33, 10), (24, 10), (193, 5), (376, 10)):
                self.m.mav.command_long_send(self.system, self.component, 511, 0, msg_id, 1e6 / hz,
                                             0, 0, 0, 0, 0)
            self.take(hb)
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        """Close the port."""
        self.m.close()

    def _set(self, what: str, value: Any) -> None:
        """Remember a value if it is new."""
        if self.now.get(what) != value:
            self.now[what] = value
            self.changes.append((time.monotonic(), what, value))

    def _metres(self, msg: Any) -> tuple[float, float]:
        """A message's position in metres east and north of the first one heard."""
        lat, lon = msg.lat / 1e7, msg.lon / 1e7
        if self.origin is None:
            self.origin = (lat, lon)
        north, east = m_per_deg_lat(self.origin[0]), float(m_per_deg_lon(self.origin[0]))
        return (lon - self.origin[1]) * east, (lat - self.origin[0]) * north

    def _came(self, stamp_s: float) -> float:
        """When the autopilot got a fix from its receiver, on this clock. It sends one on up to a tenth of a second
        later, and says when it came by its own clock. A time that makes no sense here is not used: the fix then came
        when it was read, which is later."""
        now = time.monotonic()
        came = stamp_s + min(self.leads) if self.leads else now
        return came if now - GAP_S < came < now else now

    def take(self, msg: Any) -> None:
        """Take in one message, if it is this vehicle's autopilot's own. Another part of the vehicle speaks under the
        same system id: a computer that reported a mode or a position would have been timed as the machine."""
        if msg.get_srcSystem() != self.system or msg.get_srcComponent() != self.component:
            return
        t = msg.get_type()
        self.newest[t] = msg
        if t == "HEARTBEAT" and msg.type != 6 and msg.autopilot != 8:
            self._set("mode", msg.custom_mode)
            self._set("armed", bool(msg.base_mode & 128))      # 128: MAV_MODE_FLAG_SAFETY_ARMED
        elif t == "GLOBAL_POSITION_INT" and (msg.lat or msg.lon):       # zeros until the autopilot knows where it is
            now = time.monotonic()
            self.leads.append(now - msg.time_boot_ms / 1e3)
            self.track.append((now, *self._metres(msg)))
        elif t == "GPS_RAW_INT":
            self._set("fix", msg.fix_type)
            # The autopilot passes on its newest fix whenever this message is due: the same one twice is one report.
            # One without a place (zeros) is none, as above: metres would be counted from the equator.
            fresh = msg.time_usec != self.fix_stamp or not msg.time_usec
            if msg.fix_type >= 3 and (msg.lat or msg.lon) and fresh:
                self.fix_stamp = msg.time_usec
                self.fixes.append((self._came(msg.time_usec / 1e6), *self._metres(msg)))
        elif t == "EKF_STATUS_REPORT":
            self._set("ekf", bool(msg.flags & EKF_POSITION) and not msg.flags & (EKF_GUESSING | EKF_GPS_GLITCH))
        elif t == "RELAY_STATUS" and msg.present & (1 << self.relay):
            self._set("relay", bool(msg.on & (1 << self.relay)))

    def listen(self, seconds: float, until: Callable[[], bool] = lambda: False) -> bool:
        """Take in messages for so long, or until `until` says so; returns whether it did."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if until():
                return True
            msg = self.m.recv_match(blocking=True, timeout=0.05)
            if msg is not None:
                self.take(msg)
        return False

    def still(self) -> bool:
        """Has it stood still for the last `SETTLED_S`, by the autopilot's position and by the receiver's own?"""
        now = time.monotonic()
        for positions in (self.track, self.fixes):
            last = [p for p in positions if now - p[0] <= SETTLED_S + 0.6]
            v = [s for t, s in speeds(last) if now - t <= SETTLED_S]
            if len(v) < 3 or now - last[0][0] < SETTLED_S or max(v) >= STILL_M_S:
                return False
        return True


def _enter_pressed() -> bool:
    """Has Enter been pressed? Looks without waiting, so the autopilot is listened to meanwhile."""
    if sys.platform == "win32":                       # there, `select` takes sockets only
        import msvcrt
        while msvcrt.kbhit():
            if msvcrt.getwch() in "\r\n":
                return True
        return False
    import select
    if not select.select([sys.stdin], [], [], 0)[0]:
        return False
    if sys.stdin.readline() == "":
        raise ValueError("nobody at the keyboard to press Enter: give the stop with --do")
    return True


def time_stop(v: Listener, name: str, do: str | None = None, limit_s: float = LIMIT_S, watch_s: float = 60.0,
              pressed: Callable[[], bool] = _enter_pressed, timeout_s: float = 15.0,
              say: Callable[[str], None] = print) -> dict:
    """Time one stop. `do` is a command that gives it, run here (without a shell) at the moment the clock starts;
    without one the clock starts when `pressed` says so. Then the machine is watched for `watch_s` seconds more: put
    right meanwhile what was wrong, and it must not set off again."""
    argv = shlex.split(do) if do else None
    if do is not None and not argv:
        raise ValueError("--do is empty")
    v.listen(3.0)                                         # some positions from before the stop
    proc = None
    try:
        if argv:
            t0 = time.monotonic()
            proc = subprocess.Popen(argv, stdin=subprocess.DEVNULL)
        else:
            say(f"{name}: press Enter at the moment you give the stop")
            while not v.listen(3600.0, pressed):
                pass
            t0 = time.monotonic()
        v.listen(2.0)                                     # at least the limit: a slow stop starts late
        v.listen(timeout_s - 2.0, v.still)
        t1 = time.monotonic()
        r = {"stop": name, "when": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "by": "command" if argv else "hand",
             **measure(list(v.track), list(v.changes), t0, t1, limit_s, fixes=list(v.fixes)),
             "watched_s": 0.0, "moved_again_m": None}
        say(line(r))
        if watch_s > 0 and r["rest_s"] is not None:
            say(f"  now put right what was wrong. Watching for {watch_s:g} s that it stays where it is")
            began, at = time.monotonic(), v.track[-1]

            def off() -> bool:
                """Has it left the place where it stood?"""
                return math.hypot(v.track[-1][1] - at[1], v.track[-1][2] - at[2]) > MOVED_M
            v.listen(watch_s, off)
            r["watched_s"] = round(time.monotonic() - began, 1)
            r["moved_again_m"] = round(max(math.hypot(p[1] - at[1], p[2] - at[2]) for p in v.track if p[0] >= at[0]),
                                       3)
            if not seen_well(v.track, v.changes, began, time.monotonic()):
                say("  its position was lost or not trusted meanwhile: whether it stayed was not seen")
                r["ok"], r["why"] = (None if r["ok"] else r["ok"]), r["why"] or "not seen to stay where it stood"
            if r["moved_again_m"] > MOVED_M:
                r["ok"], r["why"] = False, "IT SET OFF AGAIN BY ITSELF"
                say(f"  {r['why']}")
        if proc is not None:
            try:
                r["do_status"] = proc.wait(5.0)
            except subprocess.TimeoutExpired:
                r["do_status"] = None                     # it is still running, and is ended below
            if r["do_status"] != 0:
                say(f"  the command given with --do {'did not end' if r['do_status'] is None else 'failed'}: "
                    "was this the stop that was meant?")
                r["ok"], r["why"] = (None if r["ok"] else r["ok"]), r["why"] or "the --do command failed"
        return r
    finally:
        if proc is not None and proc.poll() is None:      # nothing started here is left behind
            proc.kill()
            proc.wait()


def line(r: dict) -> str:
    """One stop in one line, for people."""
    def s(key: str) -> str:
        """A time, or a dash."""
        return f"{r[key]:5.2f} s" if r.get(key) is not None else "   -   "
    far = f"{r['distance_m']:5.2f} m" if r.get("distance_m") is not None else "   -   "
    word = {True: "ok", False: "NOT OK", None: "by hand"}[r["ok"]]
    fix = r.get("lowest_fix")
    text = f"{r['stop'][:28]:28} HOLD {s('hold_s')}  relay off {s('relay_off_s')}  at rest {s('rest_s')}  {far}  {word}"
    return (text + (f" ({r['why']})" if r["why"] else "")
            + (f" [fix {FIX_NAMES.get(fix, fix)}]" if fix is not None else ""))


def show(path: str, say: Callable[[str], None] = print) -> bool:
    """Print a file of stops as the checklist's table, with the longest time and distance; False if any was not ok."""
    with open(path, encoding="utf-8") as f:
        rows = [json.loads(ln) for ln in f if ln.strip()]
    for r in rows:
        say(line(r))
    times = [r["rest_s"] for r in rows if r.get("rest_s") is not None]
    far = [r["distance_m"] for r in rows if r.get("distance_m") is not None]
    if times:
        say(f"longest time {max(times):.2f} s, longest distance {max(far):.2f} m ({max(far) / 0.3048:.1f} ft): keep "
            f"people at least {5 * max(far):.1f} m ({5 * max(far) / 0.3048:.0f} ft) away")
    if any(r["ok"] is None for r in rows):
        say("a row that says \"by hand\" was not measured here: time it and measure it, and write it down")
    return all(r["ok"] is not False for r in rows)


def run_stoptime(url: str, name: str, do: str | None = None, standing_s: float | None = None,
                 record: str | None = None, limit_s: float = LIMIT_S, watch_s: float = 60.0, relay: int = 0) -> dict:
    """`dirtlathe stoptime`: time one stop, or measure a standing machine, and add the result to `record`."""
    v = Listener(url, relay=relay)
    try:
        if standing_s is not None:
            print(f"listening for {standing_s:g} s: the machine must stand still", flush=True)
            v.listen(standing_s)
            r = {"standing": True, "when": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "fix": v.now.get("fix"),
                 **standing(list(v.track))}
        else:
            r = time_stop(v, name, do, limit_s, watch_s, say=lambda s: print(s, flush=True))
    finally:
        v.close()
    if record and standing_s is None:
        with open(record, "a", encoding="utf-8") as f:    # one line per stop, so a crash loses at most the last one
            f.write(json.dumps(r) + "\n")
    return r
