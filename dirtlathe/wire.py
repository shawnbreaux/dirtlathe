"""dirtlathe Wire: the message layer between a dirtlathe site controller and machines.

Modelled on VDA 5050 (orders + state over MQTT), adapted to earthmoving:
orders carry a work window and a target surface instead of a node graph.

Topics (all JSON, UTF-8):
    dirtlathe/v0/<site>/<machine>/order          controller -> machine
    dirtlathe/v0/<site>/<machine>/instantAction  controller, supervisor -> machine (stop, hold, resume, slow)
    dirtlathe/v0/<site>/<machine>/state          machine -> controller, at >= 1 Hz
    dirtlathe/v0/<site>/<machine>/connection     machine -> controller (retained, with last will)
    dirtlathe/v0/<site>/terrain                  probe -> controller (surface tile updates)
    dirtlathe/v0/<site>/safety                   controller, supervisor -> all (heartbeat, site-wide stop/hold/resume)
    dirtlathe/v0/<site>/estop                    e-stop radio -> all (pressed / released)
    dirtlathe/v0/<site>/detection                site sensors -> controller (a person, unknown, or clear)
    dirtlathe/v0/<site>/weather                  site sensors -> controller
    dirtlathe/v0/<site>/stockpile                supervisor -> controller (fill delivered to a stockpile)
    dirtlathe/v0/<site>/density                  supervisor -> controller (a field density test of a zone)
    dirtlathe/v0/<site>/delay                    supervisor -> controller (work stopped for a cause)
    dirtlathe/v0/<site>/obstacle                 supervisor, sensors -> controller (something found in the ground)
    dirtlathe/v0/<site>/<machine>/obstacle       machine -> controller (what it met and could, or could not, move)
    dirtlathe/v0/<site>/status                   controller -> monitors (task progress, holds)
"""
from __future__ import annotations

import base64
import datetime as _dt
import secrets
import time
from typing import TYPE_CHECKING

if TYPE_CHECKING:                  # numpy is loaded only by the two functions that use it (see encode_heights)
    import numpy as np

# Version of the message format, carried in every message. It changes separately from the language and the package.
WIRE_VERSION = "0.0.1"
# A timestamp before this (September 2001) was never set: simple senders, such as an e-stop button, have no clock.
UNSTAMPED = 1.0e9


def topic(site: str, machine: str | None, kind: str) -> str:
    """The MQTT topic for one kind of message: per machine when `machine` is given, site-wide otherwise."""
    return f"dirtlathe/v0/{site}/{machine}/{kind}" if machine else f"dirtlathe/v0/{site}/{kind}"


def header(seq: int, ts: float | None = None) -> dict:
    """The fields every message starts with: protocol version, a sequence number and a UTC timestamp.

    `ts` is seconds since 1970 (0 if not given). Timestamps carry milliseconds when they have any, because a
    simulated site runs faster than real time and events a second apart in site time can be milliseconds apart.
    """
    ts = ts if ts is not None else 0.0
    # Round to whole milliseconds, carrying into the seconds when rounding reaches 1000.
    ms = round((ts - int(ts)) * 1000)
    sec = int(ts) + ms // 1000
    stamp = time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(sec))
    return {"version": WIRE_VERSION, "headerId": seq,
            "timestamp": stamp + (f".{ms % 1000:03d}Z" if ms % 1000 else "Z")}


def parse_ts(stamp: str) -> float:
    """Header timestamp (ISO 8601, UTC when no zone is given, optional fraction of a second) to epoch seconds.

    Every process reads the timestamp of every message, so this is on the hot path. `datetime.fromisoformat` is
    written in C and about ten times faster than `time.strptime`; it reads "Z" only from Python 3.11, so the "Z" is
    swapped for "+00:00" first. Python 3.10 also refuses fractions that are not 3 or 6 digits long: those, and
    anything else it cannot read, go the slow way, which raises ValueError for a stamp that is not a time at all.
    """
    try:
        d = _dt.datetime.fromisoformat(stamp[:-1] + "+00:00" if stamp.endswith("Z") else stamp)
        return (d if d.tzinfo else d.replace(tzinfo=_dt.timezone.utc)).timestamp()
    except ValueError:
        import calendar
        base, _, frac = stamp.rstrip("Z").partition(".")
        return calendar.timegm(time.strptime(base, "%Y-%m-%dT%H:%M:%S")) + (float("0." + frac) if frac else 0.0)


def order(site: str, machine: str, seq: int, order_id: str, update_id: int, task: str, op: str,
          window: list | None, target: dict, limits: dict, deposit: dict | None = None, ts: float = 0,
          path: list | None = None, swath: float | None = None) -> dict:
    """A unit of work for one machine.

    window : polygon [[x, y], ...] in site coordinates where the machine works
    target : {"surface": "design"} or {"elevation": z} or {"offset": dz} — what the ground should become
    limits : {"maxCut": m, "lift": m, "passes": n, "maxSpeed": m/s} (SI units)
    deposit: optional {"window": [[x, y], ...], "lift": m} where spoil goes
    path   : optional line [[x, y], ...] in site coordinates for the middle of the tool to follow, in the order
             given, for the working part of the pass. Without it the machine runs down the middle of the window.
    swath  : with a path, the width of ground the pass works, m, centred on the path
    """
    msg = header(seq, ts)
    msg.update({"site": site, "machine": machine, "orderId": order_id, "orderUpdateId": update_id,
                "task": task, "op": op, "window": window, "target": target, "limits": limits})
    if deposit:
        msg["deposit"] = deposit
    if path:
        msg["path"] = path
        if swath:
            msg["swath"] = swath
    return msg


def instant_action(site: str, machine: str, seq: int, action: str, reason: str, ts: float = 0,
                   auto: bool = False) -> dict:
    """An order to one machine that takes effect at once: `stop`, `hold`, `resume` or `slow`, with the reason for the
    log. `auto` marks one sent by a program's rule and not by a person: an automatic `resume` ends only that rule's
    own stop, never an e-stop or a stop a person ordered.
    """
    assert action in ("stop", "hold", "resume", "slow")
    msg = header(seq, ts)
    msg.update({"site": site, "machine": machine, "action": action, "reason": reason})
    if auto:
        msg["auto"] = True
    return msg


def state(site: str, machine: str, seq: int, order_id: str | None, x: float, y: float, heading: float,
          driving: bool, progress: float, safety: str = "ok", errors: list | None = None, ts: float = 0) -> dict:
    """A machine's report: where it is, what it is doing and whether it is safe to work.

    `pose` is in site coordinates with heading in radians (0 along +x, counter-clockwise). `progress` is 0 to 1 for
    the current order and reaches 1 only when the pass is finished. `safetyState` is `ok`, `degraded` (keep going
    carefully is not allowed: the controller holds the machine) or `stopped`.
    """
    msg = header(seq, ts)
    msg.update({"site": site, "machine": machine, "orderId": order_id,
                "pose": {"x": x, "y": y, "heading": heading}, "driving": driving,
                "progress": progress, "safetyState": safety, "errors": errors or []})
    return msg


def connection(site: str, machine: str, seq: int, state: str, ts: float = 0) -> dict:
    """Whether a machine is reachable. Machines publish `online` retained and register `connectionBroken` as their
    MQTT last will, so the broker announces a machine that drops off the network.
    """
    assert state in ("online", "offline", "connectionBroken")
    msg = header(seq, ts)
    msg.update({"site": site, "machine": machine, "connectionState": state})
    return msg


def error(code: str, text: str = "", level: str = "fatal") -> dict:
    """An entry of a state message's `errors`. `orderFailed` means the machine cannot carry out its
    current order (`text` says why): the controller withdraws the pass and the machine is free again."""
    assert level in ("warning", "fatal")
    return {"code": code, "level": level, "text": text}


def new_sender(program: str = "") -> str:
    """A name for one run of a program that sends heartbeats, different each time (`sender` in `safety`).

    After the name it says which dirtlathe sends them and, with `program` (the program's digest, see `cli.load`),
    from which copy of the program: `1a2b3c4d@0.0.19+9f8e7d6c`. A machine's bridge reads that (`sender_says`) and does
    not go by a controller of another version or another program: the two computers of a site are set up apart, and
    nothing else tells one of them that the other was left behind."""
    from . import __version__
    return f"{secrets.token_hex(4)}@{__version__}" + (f"+{program}" if program else "")


def sender_says(sender: str) -> tuple[str | None, str | None]:
    """The dirtlathe version and the program digest a heartbeat's `sender` names, each None if it names none (a
    sender from before 0.0.19, or another program that speaks the Wire)."""
    _, at, rest = sender.partition("@")
    if not at:
        return None, None
    version, plus, program = rest.partition("+")
    return version or None, (program or None) if plus else None


def safety(site: str, seq: int, command: str = "heartbeat", reason: str = "", ts: float = 0,
           sender: str = "") -> dict:
    """Site-wide message on dirtlathe/v0/<site>/safety. The protocol's rule is that a machine stops when none
    arrives for 2 s, and that the controller sends one at least twice a second. This implementation is stricter: a
    real machine starts stopping after 0.8 s (`machine.REAL_HEARTBEAT_TIMEOUT_S`) and the controller sends one every
    0.2 s (`controller.HEARTBEAT_EVERY_S`). `sender` names the running program a heartbeat comes from:
    a real machine goes by one controller, and stops when it hears two."""
    assert command in ("heartbeat", "stop", "hold", "resume")
    msg = header(seq, ts)
    msg.update({"site": site, "command": command, "reason": reason})
    if sender:
        msg["sender"] = sender
    return msg


def encode_heights(z: np.ndarray) -> str:
    """Encode a height grid as float32 little-endian, base64 (the `float32-le-base64` encoding).

    numpy is imported here, not at the top of the module: `dirtlathe check` and `explain` use this module for its
    topic names and would otherwise spend half their start-up loading numpy. (Python imports a module once; later
    `import` lines are a dictionary lookup.)"""
    import numpy as np
    return base64.b64encode(np.ascontiguousarray(z, dtype="<f4").tobytes()).decode("ascii")


def decode_heights(data: str, shape: tuple[int, int]) -> np.ndarray:
    """The inverse of `encode_heights`: a `[rows, columns]` float32 grid from its base64 text."""
    import numpy as np
    return np.frombuffer(base64.b64decode(data), dtype="<f4").reshape(shape)


def terrain(site: str, probe: str, seq: int, origin: tuple, cell: float, shape: tuple,
            encoding: str = "float32-le-base64", data: str | None = None, sigma: float | None = None,
            ts: float = 0) -> dict:
    """A survey of the ground from a probe: a height grid on the site grid.

    `origin` is the corner of the grid in site coordinates, `cell` the cell size and `shape` (rows, columns), all
    in site units; `sigma` is the probe's stated accuracy. `data` is the grid encoded as named by `encoding`.
    """
    msg = header(seq, ts)
    msg.update({"site": site, "probe": probe, "origin": list(origin), "cell": cell,
                "shape": list(shape), "encoding": encoding, "sigma": sigma, "data": data})
    return msg


# A detection radius that covers any site: "somewhere here, we cannot say where".
EVERYWHERE = 1.0e9


def detection(site: str, sensor: str, seq: int, kind: str, x: float, y: float, ts: float = 0,
              radius: float | None = None) -> dict:
    """Something a site sensor saw at (x, y) in site coordinates.

    `kind` is "person", "unknown" (the sensor cannot say who is where, for example because it has failed: treated
    as a person) or "clear", which ends that sensor's earlier detection. `radius`, in site units, says how well
    the position is known: the person is somewhere within that distance of (x, y). A camera that only knows
    "in my field of view" reports the middle of its view and its reach.
    """
    msg = header(seq, ts)
    msg.update({"site": site, "sensor": sensor, "kind": kind, "x": x, "y": y})
    if radius is not None:
        msg["radius"] = radius
    return msg


def estop(site: str, seq: int, pressed: bool, reason: str = "", ts: float = 0) -> dict:
    """The site e-stop: pressed (every machine stops at once) or released (nothing restarts until a resume)."""
    msg = header(seq, ts)
    msg.update({"site": site, "pressed": pressed, "reason": reason})
    return msg


def stockpile(site: str, seq: int, name: str, volume_m3: float, total: bool = False, loose: bool = False,
              ts: float = 0, mass: bool = False) -> dict:
    """Material tipped at a stockpile: `delivered` cubic metres more, or, with `total`, all it now `holds`.

    The volume is bank volume (placed volume for stone) unless `loose` (as it lies in the truck or the pile); with
    `mass` the amount is kilograms, as weighed at the quarry. The message is not retained: a delivery is an event,
    and one kept by the broker would be booked again by every controller that starts.
    """
    msg = header(seq, ts)
    msg.update({"site": site, "stockpile": name, "holds" if total else "delivered": volume_m3,
                "measure": "mass" if mass else "loose" if loose else "bank"})
    return msg


def delay(site: str, seq: int, cause: str, note: str = "", active: bool = True, ts: float = 0) -> dict:
    """Work stopped for a cause (`active`), or that stop over. Sent with a site `stop` on the safety topic, which is
    what stops the machines; this message is the record of why. Retained, so a controller that starts during the
    stop knows of it."""
    msg = header(seq, ts)
    msg.update({"site": site, "cause": cause, "note": note, "active": active})
    return msg


def obstacle(site: str, seq: int, kind: str, size_m: float | None = None, mass_kg: float | None = None,
             movable: bool | None = None, x: float | None = None, y: float | None = None, note: str = "",
             machine: str | None = None, ts: float = 0) -> dict:
    """Something found in the ground: its `kind` (rock, geode, boulder, material, debris, other), its largest
    dimension and mass if known, whether it can be moved (false: the machine tried and could not, or the person who
    saw it judged so), where it is in site coordinates, and a note. The controller decides whether it stops the work
    (see `dirtlathe.obstacle`). Not retained: it is a report of an event."""
    msg = header(seq, ts)
    msg.update({"site": site, "kind": kind, "note": note})
    for k, v in (("sizeM", size_m), ("massKg", mass_kg), ("movable", movable), ("x", x), ("y", y),
                 ("machine", machine)):
        if v is not None:
            msg[k] = v
    return msg


def weather(site: str, sensor: str, seq: int, rain_m_per_s: float = 0.0, ts: float = 0) -> dict:
    """A weather reading; `rain` is a rate in metres per second."""
    msg = header(seq, ts)
    msg.update({"site": site, "sensor": sensor, "rain": rain_m_per_s})
    return msg


def density(site: str, seq: int, zone: str, percent: float | None, x: float | None = None, y: float | None = None,
            note: str = "", ts: float = 0) -> dict:
    """A field density test of a zone: `percent` of the reference (Proctor) density, and where it was taken. Without a
    percent the message takes back the zone's last test (`strike`). Not retained: a test is an event."""
    msg = header(seq, ts)
    msg.update({"site": site, "zone": zone, **({"strike": True} if percent is None else {"percent": percent})})
    if x is not None and y is not None:
        msg.update({"x": x, "y": y})
    if note:
        msg["note"] = note
    return msg


def status(site: str, seq: int, body: dict, ts: float = 0) -> dict:
    """Controller summary for monitors: tasks, machines, holds, replans."""
    msg = header(seq, ts)
    msg.update({"site": site, **body})
    return msg
