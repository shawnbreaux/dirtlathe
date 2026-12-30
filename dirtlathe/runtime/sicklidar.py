"""A SICK TiM571 lidar on the machine: `dirtlathe sicklidar`, for the machine's computer (a Raspberry Pi).

ArduPilot cannot read this lidar itself: it speaks SICK's own language (CoLa A) over Ethernet. This program reads it
and tells the autopilot, scan by scan, how far things are in each direction (OBSTACLE_DISTANCE, which ArduPilot takes
with `PRX1_TYPE` 2). From there on it is the lidar that the program's `lidar_stop` relies on (`lidar.py`).

**It has never run against a real SICK.** It is written from SICK's telegram listing and from how two published drivers
(sick_tim, tim-ws) read these scanners, and tried against a stand-in made from the same descriptions. `--bench` is for
finding out, on a table, whether a real one does as they say.

**What it does when in doubt: it says nothing.** The autopilot takes a lidar that has been silent for half a second for
failed, and `dirtlathe mavlink` then stops the machine (`lidarSilent`). So every scan is told once, when it is new, and
never a second time. Not told are:

* a scan that cannot be read, or the same one again (its counter stands still);
* one that was held up on the way for more than `LATE_S`: old news about where people are is worse than none;
* one from a scanner that reports a fault, or a window too dirty to see through;
* one in which more than `MAX_BLIND` of the beams could not measure (dazzled by the sun or another laser), or more than
  `MAX_BLIND_DEG` of them side by side: a person fits into a gap that is small beside the whole view;
* one that looks another way, or over less, than the first scan did: somebody has set the lidar anew.

A beam that comes back with nothing (0) is taken as "nothing there", as it has to be on open ground. SICK gives the same
0 for a thing too dark to see, so **a clear view is never proof that nobody is there**.

It only reads: no setting of the lidar or the autopilot is changed, and no heartbeat is sent, so the autopilot's
failsafe never takes this program for the bridge.

Nothing here grows: one scan is kept, and the unread bytes are limited to `MAX_BYTES`.
"""
from __future__ import annotations

import contextlib
import math
import os
import socket
import struct
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

# As in `stoptime.py`: pymavlink chooses its protocol when it is first imported, and takes MAVLink 1 unless told.
os.environ.setdefault("MAVLINK20", "1")

from .stoptime import AUTOPILOT, _enter_pressed, open_link

HOST, PORT = "192.168.0.1", 2112          # as SICK delivers it; 2111 speaks the same language
STX, ETX = b"\x02", b"\x03"
MAX_BYTES = 65_536                        # a scan is some 5,000; this much without an end is not a scan
MAX_TAIL = 60                             # the most words a scan has after its distances and strengths
CODES = 16                                # a distance below this is no distance but says why there is none
FAULT_BITS = 1 | 4                        # of the device's status: an error; a window too dirty to measure through
DIRTY_BIT = 2                             # ...and a window that is getting dirty: told of, still trusted
MAX_BLIND = 0.05                          # the most beams, of all, that may fail to measure: 40 of 811, 13 degrees
# ...and the widest gap of such beams side by side. 40 of them passed as "nothing there": 0.7 m wide at 3 m, straight
# ahead perhaps. 3 degrees is 16 cm at 3 m and 40 cm, a person's width, at 7.6 m.
MAX_BLIND_DEG = 3.0
LATE_S = 0.25                             # a scan held up for longer than this is not told
DRIFT = 5e-4                              # how far the lidar's clock may run apart from this one, seconds a second
LOST_S = 2.0                              # no whole new scan for this long: connect again
WHOLE_DEG = 269.0                         # a TiM571 left as it was delivered looks over 270
GIVEN_UP_S = 0.5                          # silent for this long, the autopilot takes the lidar for failed
WORD_S = 60.0                             # how often it says that all is well

SECTORS, SECTOR_DEG = 72, 5               # what the autopilot is told: the nearest thing in every 5 degrees
NEAREST_CM, FARTHEST_CM = 5, 2500         # the TiM571's range
NOTHING, UNSEEN = FARTHEST_CM + 1, 65535  # OBSTACLE_DISTANCE's own words for "nothing there" and "not looked at"

SENDER = 201                              # the MAVLink system this speaks as: not the bridge's 254, nor stoptime's 200
VEHICLE_S = 5.0                           # no heartbeat from the autopilot for this long: give up


# -- reading a scan ---------------------------------------------------------------------------------------------------
@dataclass
class Scan:
    """One turn of the mirror. Beam i looks at `start + i * step` degrees, counted as SICK does: counter-clockwise from
    above, with 90 straight ahead (the mark on the hood)."""
    counter: int                          # goes up by one with each scan
    clock_us: int                         # the lidar's own time, which starts over after 71 minutes
    status: int                           # 0, or `FAULT_BITS` and `DIRTY_BIT`
    hz: float
    start: float
    step: float
    mm: list[int]                         # millimetres; 0: nothing came back; 1 to 15: could not measure

    @property
    def blind(self) -> int:
        """How many beams could not measure."""
        return sum(0 < d < CODES for d in self.mm)

    @property
    def gap(self) -> float:
        """The widest gap in what it sees, in degrees: the most beams side by side that could not measure."""
        longest = run = 0
        for d in self.mm:
            run = run + 1 if 0 < d < CODES else 0
            longest = max(longest, run)
        return longest * self.step

    @property
    def view(self) -> tuple[float, float, int]:
        """Where it looks: the first beam's direction, the step between two, and how many there are."""
        return self.start, self.step, len(self.mm)

    def bearing(self, i: float) -> float:
        """Where beam `i` looks: degrees clockwise from straight ahead, 0 to 360."""
        return (90.0 - self.start - i * self.step) % 360.0


def _number(word: str) -> int:
    """A number of CoLa A: hexadecimal, or decimal if it has a sign."""
    return int(word) if word[0] in "+-" else int(word, 16)


def _signed(word: str) -> int:
    """The same for one that may be negative: 32 bits."""
    n = _number(word)
    return n - 2**32 if n >= 2**31 else n


def read_scan(telegram: bytes) -> Scan:
    """A scan from the text between STX and ETX (`LMDscandata`). Raises ValueError for anything that is not wholly as
    SICK describes it: a scan that is half understood is not to be relied on."""
    try:
        w = telegram.decode("ascii").split()
        if w[1] != "LMDscandata" or w[0] not in ("sSN", "sRA"):
            raise ValueError("not a scan")
        if w[18] != "0" or w[20] != "DIST1":              # an encoder's fields would move all the others
            raise ValueError("a scan laid out otherwise than a TiM571's (an encoder, or no DIST1)")
        scale, offset = (struct.unpack(">f", bytes.fromhex(x.zfill(8)))[0] for x in w[21:23])
        count = _number(w[25])
        raw = [_number(x) for x in w[26:26 + count]]
        scan = Scan(counter=_number(w[8]), clock_us=_number(w[9]), status=_number(w[5]) | _number(w[6]),
                    hz=_number(w[16]) / 100.0, start=_signed(w[23]) / 1e4, step=_number(w[24]) / 1e4, mm=raw)
        after = w[26 + count:]
    except (IndexError, UnicodeDecodeError, struct.error) as e:
        raise ValueError(f"a scan that breaks off or is garbled ({e})") from e
    # What follows the distances is the number of 8-bit channels: none, or the echoes' strengths under their own name.
    # Anything else is a further distance: the count is too small, and what was left out would go unseen.
    # (A distance can be 0 as well, hence the length: beyond the channels come a name, a time and some zeros.)
    if after and not (after[0] == "0" and len(after) <= MAX_TAIL) \
            and not (len(after) > 1 and after[1].startswith("RSSI")):
        raise ValueError(f"a scan that says it has {count} distances, and more follow")
    if len(raw) != count or not count or min(raw) < 0:
        raise ValueError(f"a scan with {len(raw)} distances that says it has {count}")
    if not 0.05 <= scan.step <= SECTOR_DEG or (count - 1) * scan.step > 360.0:
        raise ValueError(f"a scan of {count} beams {scan.step:g} degrees apart")
    if offset != 0.0 or not 0.0 < scale <= 100.0:         # not a number fails here too
        raise ValueError(f"distances scaled by {scale:g} and moved by {offset:g}")
    if scale != 1.0:
        scan.mm = [d if d < CODES else round(d * scale) for d in raw]
    return scan


def why_not(scan: Scan) -> str | None:
    """Why this scan is not to be relied on, or None."""
    if scan.status & ~DIRTY_BIT:                          # a bit nobody has described counts as a fault too
        return ("its window is too dirty to see through" if scan.status & 4 else
                f"the lidar reports a fault (status {scan.status})")
    if scan.blind > MAX_BLIND * len(scan.mm):
        return f"{scan.blind} of its {len(scan.mm)} beams cannot measure (the sun, or another laser?)"
    if scan.gap > MAX_BLIND_DEG:
        return f"{scan.gap:.0f} degrees side by side cannot measure (the sun, or another laser?)"
    return None


def sectors(scan: Scan) -> list[int]:
    """The nearest thing in centimetres in each of 72 directions, clockwise from straight ahead: what the autopilot is
    told. `NOTHING` where nothing came back, `UNSEEN` where no beam measured."""
    out = [UNSEEN] * SECTORS
    for i, d in enumerate(scan.mm):
        if 0 < d < CODES:
            continue
        # Rounded down, and never below the shortest range: the autopilot leaves out whatever is nearer than that.
        cm = NOTHING if d == 0 else min(max(d // 10, NEAREST_CM), NOTHING)
        k = round(scan.bearing(i) / SECTOR_DEG) % SECTORS
        out[k] = min(out[k], cm)
    return out


def nearest(scan: Scan) -> tuple[float, float] | None:
    """The nearest thing: (metres, degrees clockwise from straight ahead), or None."""
    got = min(((d, i) for i, d in enumerate(scan.mm) if d >= CODES), default=None)
    return (got[0] / 1000.0, scan.bearing(got[1])) if got else None


def where(degrees: float) -> str:
    """A direction in words."""
    turn = (degrees + 180.0) % 360.0 - 180.0
    return f"{abs(turn):.0f} degrees {'right' if turn > 0 else 'left'}" if abs(turn) >= 1 else "straight ahead"


# -- the lidar on the network -----------------------------------------------------------------------------------------
class Sick:
    """A connection to the lidar. Raises OSError when it is lost, and ValueError for a lidar that speaks otherwise."""

    def __init__(self, host: str = HOST, port: int = PORT, timeout: float = 2.0):
        """Connect, ask what it is, and have it send its scans."""
        self.unread, self.waiting = b"", list[bytes]()
        self.counter: int | None = None               # of the newest scan
        self.clock: int | None = None                 # the lidar's time on it, and since the first one
        self.ran = 0.0
        self.lead = math.inf                          # this clock minus the lidar's, by the scan that came quickest
        self.at = -math.inf                           # when the newest scan came
        self.dropped = ""                             # why the last scan that was not used was not
        self.sock = socket.create_connection((host, port), timeout=timeout)
        try:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.name = self._ask("sRI0", ("sRA 0", "sFA"), timeout) or "it does not say what it is"
            if self._ask("sEN LMDscandata 1", ("sEA LMDscandata 1",), timeout) is None:
                raise ValueError(f"{host} does not send scans when asked to: is it a TiM571, set to CoLa A (SOPAS)?")
        except BaseException:
            self.sock.close()
            raise
        self.at = time.monotonic()

    def close(self) -> None:
        """Tell it to stop sending, and hang up."""
        with contextlib.suppress(OSError):
            self.sock.sendall(STX + b"sEN LMDscandata 0" + ETX)
        self.sock.close()

    def _receive(self, wait: float) -> None:
        """Take in what has come, waiting at most `wait` seconds for it, and cut it into telegrams."""
        self.sock.settimeout(max(wait, 0.001))
        try:
            got = self.sock.recv(MAX_BYTES)
        except TimeoutError:
            return
        if not got:
            raise ConnectionError("the lidar hung up")
        self.unread += got
        if STX * 4 in self.unread:
            raise ValueError("the lidar is set to CoLa B: set it to CoLa A with SICK's SOPAS ET")
        *whole, self.unread = self.unread.split(ETX)
        self.waiting += [t.rpartition(STX)[2] for t in whole]
        if len(self.unread) > MAX_BYTES:
            raise ValueError("what it sends has no end: not a TiM571's scans")

    def _ask(self, what: str, answers: tuple[str, ...], timeout: float) -> str | None:
        """Send a command and wait for one of these answers; what else comes meanwhile is let go."""
        self.sock.sendall(STX + what.encode("ascii") + ETX)
        end = time.monotonic() + timeout
        while (left := end - time.monotonic()) > 0:
            self._receive(left)
            come, self.waiting = self.waiting, []
            for t in come:
                text = "".join(c if c.isprintable() else "?" for c in t.decode("ascii", "replace"))
                if text.startswith(answers):
                    return text[:80]
        return None

    def scan(self, wait: float = 0.1) -> Scan | None:
        """The newest scan if a new one has come that can be relied on, else None (and `dropped` says why). Several may
        have come at once: only the last says how things are."""
        self._receive(wait)
        come, self.waiting = self.waiting, []
        now = time.monotonic()
        newest = next((t for t in reversed(come) if t.startswith((b"sSN LMDscandata", b"sRA LMDscandata"))), None)
        if newest is None:
            self._lost(now, "")
            return None
        try:
            got = read_scan(newest)
        except ValueError as e:
            self.dropped = str(e)
            self._lost(now, f" that can be read ({e})")
            return None
        late = self._late(got, now)
        if late == math.inf:
            self.dropped = "it sends an older scan again"
            self._lost(now, ": it sends old ones again")
            return None
        if got.counter == self.counter:
            self.dropped = "it sends the same scan again and again"
            self._lost(now, ": it sends the same one again and again")
            return None
        self.at = now                                 # only a whole, new scan counts as hearing from it
        first, self.counter = self.counter is None, got.counter
        if first:
            # Whether it is new cannot be known yet: it may be the one that made us connect again. The next will show.
            return None
        if late > LATE_S:
            self.dropped = f"its scans come {late:.1f} s late"
            return None
        self.dropped = why_not(got) or ""
        return None if self.dropped else got

    def _lost(self, now: float, what: str) -> None:
        """Give the connection up if there has been no whole new scan for `LOST_S`. One that sent only garbled or
        repeated ones was never connected to again."""
        if now - self.at > LOST_S:
            raise ConnectionError(f"no scan for {LOST_S:g} s{what}")

    def _late(self, scan: Scan, now: float) -> float:
        """How much longer this scan was on its way than the quickest one, by the lidar's own clock. Endless for one
        from before the newest: two old scans sent in turn passed for new ones, each time as if the lidar had been
        started again. One that is started again hangs up, and is connected to anew."""
        step = (scan.clock_us - self.clock) % 2**32 / 1e6 if self.clock is not None else 0.0
        if step > 60.0:                                   # its clock went back
            return math.inf
        self.clock, self.ran = scan.clock_us, self.ran + step
        lead = now - self.ran
        self.lead = min(self.lead + DRIFT * step, lead)
        return lead - self.lead


# -- the autopilot ----------------------------------------------------------------------------------------------------
class Autopilot:
    """The port of the autopilot that the distances go to: one that the bridge does not use."""

    def __init__(self, url: str, timeout: float = 30.0):
        """Connect (a pymavlink connection string), wait for its heartbeat, and see that it takes a lidar's distances
        from here."""
        try:
            from pymavlink import mavutil
        except ImportError as e:
            raise ValueError("this needs pymavlink: pip install pymavlink") from e
        self.url, self.system, self.type = url, 0, math.nan
        self.heard = -math.inf
        self.m: Any = open_link(mavutil, url, source_system=SENDER)
        try:
            if not self._until(lambda: self.system > 0, timeout):
                raise ValueError(f"no vehicle heard on {url}")
            for _ in range(5):                            # a request can be lost
                self.m.mav.param_request_read_send(self.system, 1, b"PRX1_TYPE", -1)
                if self._until(lambda: not math.isnan(self.type), 1.0):
                    break
            if self.type != 2:
                raise ValueError("the autopilot is not set to take a lidar's distances from here: set PRX1_TYPE to 2 "
                                 f"and restart it (it is {'not known' if math.isnan(self.type) else int(self.type)})")
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        """Close the port."""
        self.m.close()

    def listen(self) -> None:
        """Take in all that has come, so that it does not pile up. Raises ConnectionError if the autopilot is gone."""
        while (msg := self.m.recv_match(blocking=False)) is not None:
            t = msg.get_type()
            if msg.get_srcComponent() != AUTOPILOT:           # a gimbal or a computer on the machine is not it
                continue
            if t == "HEARTBEAT" and msg.type != 6 and msg.autopilot != 8:    # not a ground station's, nor a gadget's
                if not self.system:
                    self.system = msg.get_srcSystem()
                if msg.get_srcSystem() == self.system:
                    self.heard = time.monotonic()
            elif t == "PARAM_VALUE" and str(msg.param_id).rstrip("\x00") == "PRX1_TYPE":
                self.type = float(msg.param_value)
        if self.system and time.monotonic() - self.heard > VEHICLE_S:
            raise ConnectionError(f"the autopilot on {self.url} has not been heard for {VEHICLE_S:g} s")

    def _until(self, done: Callable[[], bool], seconds: float) -> bool:
        """Listen until it is so, or for so long."""
        end = time.monotonic() + seconds
        while not done():
            if time.monotonic() > end:
                return False
            self.listen()
            time.sleep(0.02)
        return True

    def tell(self, cm: list[int]) -> None:
        """How far things are, in each of the 72 directions."""
        self.m.mav.obstacle_distance_send(int(time.monotonic() * 1e6), 0, cm, SECTOR_DEG, NEAREST_CM, FARTHEST_CM,
                                          0.0, 0.0, 12)               # 12: directions count from the machine's front


def run_sicklidar(host: str, port: int, vehicle: str, say: Callable[[str], None] = print) -> None:
    """`dirtlathe sicklidar`: tell the autopilot what the lidar sees until stopped. A lidar that is lost is connected to
    again; the autopilot has by then taken it for failed, and the machine waits for a person's resume. An autopilot that
    is lost ends the program."""
    pilot = Autopilot(vehicle)
    lidar: Sick | None = None
    trouble = ""                                          # what was last said to be wrong; said once
    view: tuple[float, float, int] | None = None          # where the first scan looked; kept when connecting again
    try:
        while True:
            pilot.listen()
            try:
                if lidar is None:
                    lidar = Sick(host, port)
                    say(f"lidar: {lidar.name}")
                    told, words, last = 0, -math.inf, time.monotonic()
                scan = lidar.scan()
            except (OSError, ValueError) as e:
                if str(e) != trouble:
                    trouble = str(e)
                    say(f"NO LIDAR: {trouble}. The autopilot is told nothing, so the machine stops. Trying again")
                if lidar is not None:
                    lidar.close()
                    lidar = None
                time.sleep(1.0)
                continue
            if scan is None:
                # One scan left out now and then is nothing to tell a person; half a second of them stops the machine.
                if lidar.dropped and lidar.dropped != trouble and time.monotonic() - last > GIVEN_UP_S:
                    trouble = lidar.dropped
                    say(f"NOT USED: {trouble}. The autopilot is told nothing meanwhile")
                continue
            view = view or scan.view
            if scan.view != view:
                # Set anew while the machine works, or a scan whose count was garbled: what it no longer looks at
                # would silently count as "not looked at", and the machine would drive on.
                if trouble != (trouble := "its view has changed since this program started"):
                    say(f"NOT USED: {trouble} ({view[2]} beams, now {scan.view[2]}). The autopilot is told nothing. "
                        "If the change is meant, do the bench test again and start this program again")
                continue
            pilot.tell(sectors(scan))
            told += 1
            now = last = time.monotonic()
            seen = f"{scan.bearing(len(scan.mm) - 1):.0f} to {scan.bearing(0):.0f}"
            if told == 1:                                 # a used one may be set to look at less
                narrow = (len(scan.mm) - 1) * scan.step < WHOLE_DEG
                say(("LESS THAN THE WHOLE VIEW OF A TiM571 (270 degrees): " if narrow else "")
                    + f"it looks over {(len(scan.mm) - 1) * scan.step:.0f} degrees, clockwise from {seen} (0 is "
                      "ahead). BLIND elsewhere")
            if trouble or now - words >= WORD_S:
                got = nearest(scan)
                say(("working again: " if trouble else "working: ") + f"{told} scans told, "
                    + (f"nearest {got[0]:.2f} m, {where(got[1])}" if got else
                       "NOTHING SEEN AT ALL: right on open ground, wrong if its window is covered")
                    + ("; its window is getting dirty: clean it" if scan.status & DIRTY_BIT else ""))
                trouble, words = "", now
    finally:
        if lidar is not None:
            lidar.close()
        pilot.close()


# -- on the bench -----------------------------------------------------------------------------------------------------
PLACES = (("straight ahead of it (the mark on its hood)", 0.0), ("to its right", 90.0), ("to its left", 270.0))
BOX_M, BOX_OFF_M, BOX_OFF_DEG = 1.0, 0.25, 20.0           # where the box is put, and how far out it may be seen
NEARER_MM = 200                                           # this much nearer than before: something was put there


def _watch(lidar: Sick, seconds: float) -> tuple[list[Scan], float]:
    """The scans of so many seconds that can be relied on, and the longest wait between two of them."""
    scans: list[Scan] = []
    at = start = time.monotonic()
    gap = 0.0
    while (now := time.monotonic()) - start < seconds:
        got = lidar.scan()
        if got is not None:
            now = time.monotonic()
            gap, at = max(gap, now - at), now
            scans.append(got)
    return scans, max(gap, now - at)


def _depths(scans: list[Scan], pick: Callable[..., float]) -> list[float]:
    """Each beam's distance over these scans in millimetres, the least or the most (`pick`); nothing seen: infinite."""
    return [pick(d if d >= CODES else math.inf for d in beam) for beam in zip(*(s.mm for s in scans), strict=False)]


def put_there(before: list[Scan], after: list[Scan]) -> tuple[float, float] | None:
    """What stands there now and did not before: (metres, degrees clockwise from straight ahead) of its near side, or
    None. Three beams side by side at the least, in every scan."""
    if not before or not after:
        return None
    was, now = _depths(before, min), _depths(after, max)
    new = [n < w - NEARER_MM for w, n in zip(was, now, strict=False)]
    solid = [i for i in range(1, len(new) - 1) if new[i - 1] and new[i] and new[i + 1]]
    if not solid:
        return None
    close = min(now[i] for i in solid)
    face = [i for i in solid if now[i] < close + 150]     # its near side, a box's depth at the most
    return close / 1000.0, after[0].bearing(sum(face) / len(face))


def bench(lidar: Sick, seconds: float = 10.0, pressed: Callable[[], bool] | None = _enter_pressed,
          say: Callable[[str], None] = print) -> dict:
    """The bench test: `seconds` of scans looked at, then a box put in three places by a person (`pressed` says
    when they have pressed Enter; None leaves that out). Prints each check; `ok` in what it returns is True only if all
    were made and passed."""
    results: list[tuple[str, bool]] = []

    def check(name: str, ok: bool, text: str) -> None:
        """Say one check's outcome, and keep it."""
        results.append((name, ok))
        say(f"  {'ok  ' if ok else 'FAIL'} {name}: {text}")

    def ready(text: str) -> None:
        """Wait for the person, reading on meanwhile: what piled up unread would be old by the time it was read."""
        say(text + " Then press Enter")
        while pressed is not None and not pressed():
            lidar.scan(0.05)
        _watch(lidar, 0.5)

    say(f"lidar: {lidar.name}")
    check("model", "tim57" in lidar.name.lower(), "a TiM57x is what this is written for")
    say(f"listening for {seconds:g} s ...")
    scans, gap = _watch(lidar, seconds)
    check("scans", bool(scans), f"{len(scans)} that can be relied on"
          + (f" ({lidar.dropped})" if lidar.dropped else ""))
    if scans:
        s, n = scans[-1], len(scans[-1].mm)
        rate = len(scans) / seconds
        check("rate", rate >= 13.5, f"{rate:.1f} a second (15 is right)")
        check("longest wait", gap <= 0.3, f"{gap:.2f} s (the autopilot gives it up after 0.5)")
        over = (n - 1) * s.step
        check("looks over", over >= WHOLE_DEG and abs(s.start + 45.0) < 1.0,
              f"{over:.0f} degrees from {s.start:.0f}, {s.step:.2f} apart (270 from -45, 0.33 apart, is right)")
        check("window", not any(x.status for x in scans), "clean, by its own account" if not s.status else
              "it says it is getting dirty: clean it with a soft damp cloth")
        blind, wide = max(x.blind for x in scans), max(x.gap for x in scans)
        check("beams", blind <= n // 100, f"{blind} of {n} could not measure, at the worst, and {wide:.1f} "
              "degrees side by side")
        dark = sum(math.isinf(d) for d in _depths(scans, min))
        say(f"       {dark} of {n} beams saw nothing at all. In a room that should be few: many side by side mean a "
            "damaged or covered window")
    if pressed is None:
        say("  the box was NOT TRIED: that needs a person at the keyboard")
    elif scans:
        say(f"Now a box, about 30 cm wide and taller than the lidar stands, its near side {BOX_M:g} m from the lidar.")
        ready("First without it: nothing within 2 m of the lidar, and stand back.")
        before, _ = _watch(lidar, 1.5)
        for words, way in PLACES:
            ready(f"Put the box {words}, {BOX_M:g} m away, and stand behind it or well back.")
            got = put_there(before, _watch(lidar, 1.5)[0])
            off = abs((got[1] - way + 180.0) % 360.0 - 180.0) if got else math.inf
            check(f"box {words.split(' (')[0]}", got is not None and off <= BOX_OFF_DEG
                  and abs(got[0] - BOX_M) <= BOX_OFF_M,
                  f"seen {got[0]:.2f} m away, {where(got[1])}" if got else "NOT SEEN")
    ok = pressed is not None and all(good for _, good in results)
    say("PASSED. That says this lidar can be read, on a bench: not that it sees people, nor in sun, dust or rain"
        if ok else "NOT PASSED: do not put it on a machine")
    return {"ok": ok, "lidar": lidar.name, "checks": dict(results)}


def run_bench(host: str, port: int, seconds: float, person: bool) -> dict:
    """`dirtlathe sicklidar --bench`."""
    lidar = Sick(host, port)
    try:
        return bench(lidar, seconds, _enter_pressed if person else None, lambda s: print(s, flush=True))
    finally:
        lidar.close()
