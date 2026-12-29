"""What a day in the field leaves behind, so that a stop that went wrong can be looked at afterwards.

Three small things, none of which touches a machine:

* `Stamped` puts the time of day before every line a program prints. The bridge and `dirtlathe drive` print what
  they do as they do it, and the lines had no time: two logs from two computers could not be laid side by side.
* `record` writes every Wire message of a site to a file as it arrives, one JSON object a line, with when it arrived.
  `dirtlathe monitor --record` does more (a map, a replay page), but it needs the site's ground surfaces, and the
  program of a first drive has none.
* `bundle` gathers the day into one dated folder: the logs and the program it is given, which dirtlathe and which
  Python and packages made them, and, with a port, every setting of the autopilot as it stands. docs/FIELD_SETUP.md
  ("Keep") listed these to be collected by hand.
"""
from __future__ import annotations

import json
import os
import platform
import shutil
import time
from importlib import metadata
from typing import IO, Any

from . import __version__

LIST_S = 30.0                 # how long an autopilot is given to send all its parameters (about a thousand)
QUIET_S = 3.0                 # and how long without a new one before the list is taken to be over


class Stamped:
    """A stream that writes the time of day before each line, to the millisecond, by this computer's clock."""

    def __init__(self, stream: IO[str]):
        """Write to `stream`."""
        self.stream, self.fresh = stream, True

    def write(self, text: str) -> int:
        """Write `text`, with the time before every line that begins in it."""
        for part in text.splitlines(keepends=True):
            if self.fresh:
                now = time.time()
                self.stream.write(time.strftime("%H:%M:%S", time.localtime(now)) + f".{int(now % 1 * 1000):03d} ")
            self.stream.write(part)
            self.fresh = part.endswith("\n")
        return len(text)

    def flush(self) -> None:
        """Pass it on."""
        self.stream.flush()

    def __getattr__(self, name: str) -> Any:
        """Everything else is the stream's own (`isatty`, `fileno`, `encoding`)."""
        return getattr(self.stream, name)


def record(site: str, broker: str, out: str, max_s: float | None = None) -> int:
    """Write every Wire message of `site` to the file `out` as it arrives, until interrupted (or for `max_s` seconds).
    Returns how many were written. Each line is {"at": seconds since 1970 when it arrived, "topic": ..., "payload":
    ...}, written at once: what was recorded up to a crash is in the file. It only listens."""
    from .runtime.bus import Bus
    bus = Bus(broker, f"dirtlathe-record-{os.getpid()}").start([f"dirtlathe/v0/{site}/#"])
    n, end = 0, None if max_s is None else time.monotonic() + max_s
    try:
        with open(out, "a", encoding="utf-8") as f:
            while end is None or time.monotonic() < end:
                for topic, payload in bus.drain(0.2):
                    f.write(json.dumps({"at": round(time.time(), 3), "topic": topic, "payload": payload},
                                       separators=(",", ":")) + "\n")
                    n += 1
                f.flush()
    except KeyboardInterrupt:
        pass
    finally:
        bus.stop()
    return n


def versions() -> str:
    """Which dirtlathe, Python and computer, and every installed package with its version, as text."""
    packages = sorted({f"{d.metadata['Name']}=={d.version}" for d in metadata.distributions() if d.metadata["Name"]},
                      key=str.lower)
    return "\n".join([f"dirtlathe {__version__}", f"python {platform.python_version()}",
                      f"{platform.system()} {platform.release()} {platform.machine()}",
                      time.strftime("%Y-%m-%d %H:%M:%S %z"), "", *packages]) + "\n"


def all_params(url: str, timeout: float = 30.0) -> dict[str, float]:
    """Every parameter of the autopilot on `url`, as it stands. It asks for the list and listens; it sets nothing and
    sends no heartbeat. Use a port the bridge does not use, or stop the bridge first."""
    from .runtime.preflight import Reader
    v = Reader(url, timeout)
    try:
        v.m.mav.param_request_list_send(v.system, v.component)
        end, last, seen = time.monotonic() + LIST_S, time.monotonic(), 0
        while time.monotonic() < end and time.monotonic() - last < QUIET_S:
            v.listen(0.5)
            if len(v.params) != seen:
                seen, last = len(v.params), time.monotonic()
        return dict(sorted(v.params.items()))
    finally:
        v.close()


def write_params(vehicle: str, path: str) -> int:
    """Write every parameter of the autopilot on `vehicle` to `path`, in the form a ground station loads. Returns how
    many there were."""
    params = all_params(vehicle)
    with open(path, "w", encoding="utf-8") as f:
        f.write(f"# read from the autopilot on {time.strftime('%Y-%m-%d %H:%M:%S %z')}: {len(params)} parameters\n")
        # A whole number in full: six digits made 3997954, a sensor's number, into 3.99795e+06, and settings loaded back
        # from the file then named another sensor. The rest to seven digits, which is what the autopilot sends.
        f.writelines(f"{name},{value:.0f}\n" if float(value).is_integer() else f"{name},{value:.7g}\n"
                     for name, value in params.items())
    return len(params)


def bundle(folder: str, files: list[str], vehicle: str | None = None, say: Any = print) -> str:
    """Gather the day into a new folder inside `folder`, named for the date and time, and return its path: a copy of
    each of `files` that is there (a missing one is said, and is not an error: the day may not have made it), the
    versions, and with `vehicle` the autopilot's parameters as `autopilot.param`, in the form a ground station loads."""
    day = os.path.join(folder, time.strftime("%Y-%m-%d_%H%M%S"))
    os.makedirs(day)
    for path in files:
        if os.path.isfile(path):
            to, n = os.path.join(day, os.path.basename(path)), 2
            while os.path.exists(to):               # two machines each have a bridge.log: keep both
                to, n = os.path.join(day, f"{n}-{os.path.basename(path)}"), n + 1
            shutil.copy2(path, to)
            say(f"kept {path}")
        else:
            say(f"NOT THERE: {path}")
    with open(os.path.join(day, "versions.txt"), "w", encoding="utf-8") as f:
        f.write(versions())
    if vehicle:
        say(f"kept {write_params(vehicle, os.path.join(day, 'autopilot.param'))} of the autopilot's parameters")
    say(f"in {day}. Add the newest files of APM/LOGS/ from the autopilot's SD card by hand: this does not read them")
    return day
