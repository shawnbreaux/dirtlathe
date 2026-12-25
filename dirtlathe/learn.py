"""What a run can teach: `dirtlathe learn`.

It gathers what a run left behind into one dated folder, looks through it for what went wrong or could not be told, and
writes a report of it. In the folder:

* `raw/`: everything as it was, for whoever looks into it. It says where the site is.
* `share/`: the report, the sessions in one file and every text file given, with coordinates, home folders and passwords
  taken out as far as they can be recognised: for an AI or another person to read. **Look through it before sharing.**
* `findings.json`: the findings, for the next run's report to compare with ("seen before").

**It only reports.** It changes no code, no setting and no safety limit, and nothing here is read by a program that
drives a machine. A finding is where to look, not a verdict: the change that follows from it is made by a person or with
their yes, with a test that fails before it, like any other. Nothing is sent anywhere.
"""
from __future__ import annotations

import contextlib
import json
import math
import os
import re
import shutil
import time
from collections.abc import Callable, Iterable, Iterator
from typing import Any

from . import __version__, session
from .fieldlog import versions, write_params

STATE_GAP_S = 1.0                   # a machine reports at least once a second
BEAT_GAP_S = 0.8                    # a machine stops after so long without the controller
LOOK = {                            # what to do about each kind of finding
    "stop-not-ok": "Find out why before the machine moves again. Change the software only once the cause is known.",
    "stop-unmeasured": "Measure it again: this stop has not been shown to work.",
    "crash": "A fault in dirtlathe. Write a test that ends the same way, then repair it.",
    "no-end": "Expected if it was killed on purpose or is still running. If not: power, memory or a killed process.",
    "error": "Was the message enough to know what to do? If not, improve the message or the document that led there.",
    "record-incomplete": "Do not conclude anything from what is missing. Look at the disk.",
    "machine-stopped": "Was this stop meant? If not, look at its reason in the logs of the same time.",
    "stop-command": "Compare with the run sheet: was it given on purpose?",
    "estop": "Compare with the run sheet: was it given on purpose?",
    "fix-lost": "Look at the corrections link and the sky at that place, before any limit is touched.",
    "state-gap": "The radio, the recorder or the bridge was silent. Compare with bridge.log at that time.",
    "beat-gap": "The controller, the network or the recorder was silent. The machine should have stopped.",
    "unfinished": "Look at which task was waiting, and for what.",
    "unreadable": "Do not conclude anything from what is missing.",
}
ORDER = list(LOOK)                  # and the order they are reported in: the gravest first

# What says where the site is. Five decimals of a degree are a metre, and little else is printed so finely; a pair with
# four is a latitude and a longitude typed by hand. A number below 1 (an error in feet) is no coordinate worth hiding.
_FINE = re.compile(r"-?\b[1-9]\d{0,7}\.\d{5,}\b")
_PAIR = re.compile(r"-?\b\d{1,3}\.\d{4,}\s*,\s*-?\d{1,3}\.\d{4,}\b")
_ORIGIN = re.compile(r"(--(?:world-)?origin(?:=|\s+))[^\s]+")
_HOME = re.compile(r"(/Users/|/home/|[A-Za-z]:\\+Users\\+)[^/\\\s\"']+")
_PLACE_KEYS = {"lat", "lon", "latitude", "longitude", "origin", "world_origin"}


def masked(text: str) -> str:
    """`text` without what looks like a coordinate, a home folder's name or a password."""
    text = _ORIGIN.sub(r"\1[place]", session.without_password(text))
    return _HOME.sub(r"\1[user]", _FINE.sub("[place]", _PAIR.sub("[place]", text)))


def masked_data(value: Any) -> Any:
    """The same for what was read from JSON, so that it stays JSON."""
    if isinstance(value, str):
        return masked(value)
    if isinstance(value, float):
        return "[place]" if _FINE.fullmatch(repr(value)) else value
    if isinstance(value, dict):
        return {k: "[place]" if str(k).lower() in _PLACE_KEYS else masked_data(v) for k, v in value.items()}
    if isinstance(value, list):                     # an option and its value are two entries of a command's arguments
        return ["[place]" if i and value[i - 1] in ("--origin", "--world-origin") else masked_data(v)
                for i, v in enumerate(value)]
    return value


class Findings:
    """Findings by kind and subject: how often, and where the first of them is."""

    def __init__(self) -> None:
        """None yet."""
        self.rows: dict[str, dict] = {}

    def add(self, kind: str, subject: str, what: str, where: str) -> None:
        """One more of `kind` about `subject`. `what` and `where` are kept of the first."""
        key = f"{kind}: {subject}"
        if key in self.rows:
            self.rows[key]["count"] += 1
        else:
            self.rows[key] = {"key": key, "kind": kind, "count": 1, "what": what, "where": where}

    def sorted(self) -> list[dict]:
        """The gravest first, and of one kind the most frequent."""
        return sorted(self.rows.values(), key=lambda r: (ORDER.index(r["kind"]), -r["count"]))


def _rows(path: str, found: Findings) -> Iterator[tuple[str, dict]]:
    """Each row of a JSON-lines file with where it is ("file line n"). A line that is none is a finding, not an error:
    the last line of a program that was killed is often half a line."""
    name = os.path.basename(path)
    with open(path, encoding="utf-8", errors="replace") as f:
        for n, text in enumerate(f, 1):
            if not text.strip():
                continue
            try:
                row = json.loads(text)
            except ValueError:
                row = None
            if isinstance(row, dict):
                yield f"{name} line {n}", row
            else:
                found.add("unreadable", name, "a line that is not a whole message", f"{name} line {n}")


def _clock(at: float) -> str:
    """The time of day, on this computer's clock, as the programs' logs have it."""
    try:
        return time.strftime("%H:%M:%S", time.localtime(at)) + f".{int(at % 1 * 1000):03d}"
    except (ValueError, OverflowError, OSError):    # a damaged file can hold a number that is no time
        return "an unreadable time"


# -- reading each kind of file ---------------------------------------------------------------------------------
def read_session(path: str, found: Findings, stops: dict) -> dict:
    """One session's record as a row of the report's table; what went wrong in it goes to `found`, and the stops it
    timed to `stops`."""
    s: dict[str, Any] = {"cmd": "?", "version": "?", "at": None, "seconds": None, "ended": "no end recorded"}
    where = where_file = os.path.basename(path)
    for where, r in _rows(path, found):
        if r.get("session") == "start":
            s.update(cmd=r.get("cmd", "?"), version=r.get("version", "?"), at=s["at"] or r.get("at"))
        elif r.get("session") == "end":
            s.update(ended=str(r.get("status")), seconds=r.get("seconds"))
            error = str(r.get("error", ""))
            if r.get("status") == "crashed":
                at = [x.strip() for x in str(r.get("trace", "")).splitlines() if x.strip().startswith("File ")]
                found.add("crash", f"{s['cmd']}: {error}", f"{error}, at {at[-1] if at else 'an unknown place'}", where)
            elif isinstance(r.get("status"), int) and 0 < r["status"] < 128:      # above: ended by a signal
                found.add("error", s["cmd"], error or s.get("said") or f"ended with status {r['status']}", where)
            if r.get("dropped"):
                found.add("record-incomplete", s["cmd"], f"{r['dropped']} pieces of output were not written", where)
        elif r.get("note") == "stop" and isinstance(r.get("data"), dict):
            _stop(r["data"], where, stops)
        elif r.get("note") == "report" and isinstance(r.get("data"), dict) and r["data"].get("finished") is False:
            found.add("unfinished", s["cmd"], "the work was not finished when it ended", where)
        elif "err" in r:
            s["said"] = str(r["err"])               # the last thing it complained of, for an error without words
    if s["ended"] == "no end recorded" and ".old." not in where_file:
        found.add("no-end", s["cmd"], "its record just ends: killed, without power, or still running", where)
    return s


def _stop(r: dict, where: str, stops: dict) -> None:
    """One result of `stoptime`. The same one is in the session's record and in the `--record` file: kept once."""
    if "stop" in r:
        stops.setdefault((str(r.get("when")), str(r["stop"])), (where, r))


def judge_stops(stops: dict, found: Findings) -> None:
    """The stops that were too slow, went on, or were not measured."""
    for where, r in stops.values():
        if r.get("ok") is False:
            found.add("stop-not-ok", str(r["stop"]), str(r.get("why") or "not ok"), where)
        elif r.get("ok") is None:
            found.add("stop-unmeasured", str(r["stop"]), str(r.get("why") or "not measured"), where)


def read_wire(path: str, found: Findings) -> dict:
    """The messages of `dirtlathe record`: who was silent, who stopped and why, and what became of the GPS fix."""
    n, first, last = 0, 0.0, 0.0
    beat: float | None = None
    seen: dict[str, dict] = {}                       # of each machine, its newest report
    pressed = False
    for where, r in _rows(path, found):
        at, topic, p = r.get("at"), str(r.get("topic", "")).split("/"), r.get("payload")
        if not isinstance(at, (int, float)) or not math.isfinite(at) or not isinstance(p, dict):
            found.add("unreadable", "message", "a message that is not one of dirtlathe Wire", where)
            continue
        n, first, last = n + 1, first if n else at, at
        if topic[-1] == "safety":
            if p.get("command") == "heartbeat":
                if beat is not None and at - beat > BEAT_GAP_S:
                    found.add("beat-gap", "controller", f"no heartbeat for {at - beat:.1f} s before {_clock(at)}",
                              where)
                beat = at
            elif p.get("command") in ("stop", "hold"):
                found.add("stop-command", str(p.get("reason", "no reason")), f"{p['command']} at {_clock(at)}", where)
        elif topic[-1] == "estop":
            if p.get("pressed") is True and not pressed:
                found.add("estop", str(p.get("reason", "no reason")), f"pressed at {_clock(at)}", where)
            pressed = p.get("pressed") is True
        elif topic[-1] == "state" and len(topic) >= 2:
            name, gnss = topic[-2], p.get("gnss")
            errors = p.get("errors")
            codes = sorted({str(e.get("code")) for e in errors if isinstance(e, dict)}
                           if isinstance(errors, list) else ())
            now = {"at": at, "stopped": codes if p.get("safetyState") == "stopped" else None,
                   "fix": gnss.get("fix") if isinstance(gnss, dict) else None}
            was = seen.get(name)
            if was and at - was["at"] > STATE_GAP_S:
                found.add("state-gap", name, f"silent for {at - was['at']:.1f} s before {_clock(at)}", where)
            if now["stopped"] is not None and (was is None or was["stopped"] != now["stopped"]):
                found.add("machine-stopped", f"{name}: {', '.join(codes) or 'no reason'}", f"at {_clock(at)}", where)
            if was and was["fix"] == "rtk-fixed" and now["fix"] != "rtk-fixed":
                found.add("fix-lost", name, f"rtk-fixed became {now['fix']} at {_clock(at)}", where)
            seen[name] = now
    return {"file": os.path.basename(path), "messages": n, "seconds": round(last - first, 1),
            "machines": sorted(seen)}


# -- gathering -------------------------------------------------------------------------------------------------
def _given(paths: Iterable[str], say: Callable[[str], None]) -> Iterator[str]:
    """Every file given, and every one in a folder given. Of a folder `learn` made, only `raw/`: the rest is made from
    it."""
    for path in paths:
        if os.path.isfile(path):
            yield path
        elif os.path.isdir(path):
            if os.path.isfile(os.path.join(path, "findings.json")) and os.path.isdir(os.path.join(path, "raw")):
                path = os.path.join(path, "raw")
            for at, folders, files in os.walk(path):
                folders.sort()
                yield from (os.path.join(at, f) for f in sorted(files) if not os.path.islink(os.path.join(at, f)))
        else:
            say(f"NOT THERE: {path}")


def _own(since_h: float) -> Iterator[str]:
    """This computer's session records that were still being written in the last `since_h` hours."""
    where = session.folder()
    if where is None or since_h <= 0 or not os.path.isdir(where):
        return
    for name in sorted(os.listdir(where)):
        path = os.path.join(where, name)
        if session.NAME.fullmatch(name) and not os.path.islink(path):
            try:
                recent = time.time() - os.path.getmtime(path) <= since_h * 3600
            except OSError:                         # cleared away meanwhile
                continue
            if recent:
                yield path


def _keep(paths: Iterable[str], raw: str, say: Callable[[str], None]) -> list[str]:
    """Copy each file into `raw`; two of one name keep both, except a session's record, which is the same one."""
    os.makedirs(raw)
    out: list[str] = []
    for path in paths:
        name = os.path.basename(path)
        to, n = os.path.join(raw, name), 2
        if os.path.exists(to) and session.NAME.fullmatch(name):
            continue
        while os.path.exists(to):
            to, n = os.path.join(raw, f"{n}-{name}"), n + 1
        try:
            shutil.copy2(path, to)
        except FileNotFoundError:                   # an old record, cleared away since it was listed
            say(f"NOT THERE: {path}")
            continue
        out.append(to)
    return out


def _kind(path: str) -> str:
    """What a file is, by what is in it: "session", "wire", "stops", "text" or "other" (a video, the SD card's log)."""
    if session.NAME.fullmatch(os.path.basename(path)):
        return "session"
    with open(path, "rb") as f:
        head = f.read(4096)
    try:                                            # the cut at 4096 bytes may be in the middle of a character
        text = head.decode("utf-8") if len(head) < 4096 else head[:-4].decode("utf-8", "ignore")
    except UnicodeDecodeError:
        return "other"
    if b"\0" in head or (len(head) == 4096 and len(text.encode()) < len(head) - 16):
        return "other"
    if path.endswith(".jsonl"):
        for ln in text.splitlines()[:1]:
            if '"topic"' in ln and '"payload"' in ln:
                return "wire"
            if '"stop"' in ln and '"ok"' in ln:
                return "stops"
    return "text"


def _share(path: str, to: str, name: str = "") -> None:
    """A masked copy of a text file, added to `to`, line by line. With `name`, each row says where it is from, as the
    report's findings do: many files become one."""
    with open(path, encoding="utf-8", errors="replace") as f, open(to, "a", encoding="utf-8") as out:
        for n, ln in enumerate(f, 1):
            if path.endswith(".jsonl"):
                with contextlib.suppress(ValueError):
                    row = masked_data(json.loads(ln))
                    if name and isinstance(row, dict):
                        row = {"where": f"{name} line {n}", **row}
                    out.write(json.dumps(row, separators=(",", ":")) + "\n")
                    continue
            out.write(masked(ln))


def _earlier(folder: str, but: str) -> dict[str, list[str]]:
    """Which earlier runs in `folder` had each finding: key -> their versions, oldest first."""
    seen: dict[str, list[str]] = {}
    for name in sorted(os.listdir(folder)):
        path = os.path.join(folder, name, "findings.json")
        if name == but or not os.path.isfile(path):
            continue
        try:
            with open(path, encoding="utf-8") as f:
                old = json.load(f)
            for r in old["findings"]:
                seen.setdefault(r["key"], []).append(str(old["version"]))
        except (OSError, ValueError, KeyError, TypeError):
            continue                                # an unreadable old report says nothing about this run
    return seen


# -- the report ------------------------------------------------------------------------------------------------
def _cell(value: Any) -> str:
    """A value in a Markdown table: one line, no bars."""
    return "" if value is None else str(value).replace("|", "/").replace("\n", " ")


def _began(s: dict) -> float:
    """When a session began, to sort by; a damaged record that says no time comes first."""
    return s["at"] if isinstance(s["at"], (int, float)) else 0.0


def _table(head: str, rows: Iterable[Iterable[Any]]) -> list[str]:
    """A Markdown table; `head` is its headings, with bars between."""
    return [f"| {head} |", "|" + " --- |" * (head.count("|") + 1),
            *("| " + " | ".join(_cell(v) for v in r) + " |" for r in rows), ""]


def report(label: str, sessions: list[dict], stops: dict, wires: list[dict], rows: list[dict],
           before: dict[str, list[str]], other: list[str]) -> str:
    """The report, as Markdown."""
    out = [f"# {label or 'A run'}, {time.strftime('%Y-%m-%d %H:%M')}", "",
           f"Written by `dirtlathe learn` {__version__}. It shows where to look. It decides nothing, and it has "
           "changed nothing.", "", "## What to look at", ""]
    if rows:
        out += _table("Finding | Times | The first | Where | Seen before | What to do", (
            (r["key"], r["count"], r["what"], r["where"],
             f"in {len(before[r['key']])} earlier (last {before[r['key']][-1]})" if r["key"] in before else "no",
             LOOK[r["kind"]]) for r in rows))
    else:
        out += ["Nothing was found in these files. That is not proof that nothing went wrong.", ""]
    out += ["## Stops that were timed", ""]
    if stops:
        out += _table("Stop | When | Rest, s | Distance, m | OK | Why", (
            (r["stop"], r.get("when"), r.get("rest_s"), r.get("distance_m"),
             {True: "yes", False: "NO"}.get(r.get("ok"), "by hand"), r.get("why")) for _, r in stops.values()))
    else:
        out += ["None.", ""]
    out += ["## Sessions", ""]
    out += _table("Command | Version | Began | Seconds | Ended", (
        (s["cmd"], s["version"], _clock(s["at"]) if isinstance(s["at"], (int, float)) else "", s["seconds"], s["ended"])
        for s in sorted(sessions, key=_began))) if sessions else ["None.", ""]
    if len({s["version"] for s in sessions} - {"?"}) > 1:
        out += ["**The sessions are of different versions of dirtlathe.**", ""]
    out += ["## Messages", ""]
    out += _table("File | Messages | Seconds | Machines", (
        (w["file"], w["messages"], w["seconds"], ", ".join(w["machines"])) for w in wires)) if wires else [
        "None were recorded (`dirtlathe record`): gaps, GPS fixes and the reasons of stops were not looked at.", ""]
    if other:
        out += [f"Only in `raw/`, and not looked at: {', '.join(other)}.", ""]
    return "\n".join([*out, "## What these files cannot show", "",
                      "Whether the engine died, whether the tracks stood still, and who was near. The stop button and "
                      "the RC kill leave no trace of their own. The video, the tape and the run sheet show these.", "",
                      "## For whoever reads this, a person or an AI", "",
                      "Review only. For each change you propose, give the evidence (file and line), what else could "
                      "explain it, and a test that fails before the change and passes after it. Say what is a guess. "
                      "Do not propose a looser safety limit to make a finding go away. Nothing is changed, merged or "
                      "put on a machine without the owner's yes, and a change to the controller, the bridge, the "
                      "broker or a people sensor needs the firmware tests and its stop times measured again.", ""])


def learn(folder: str, files: list[str], label: str = "", since_h: float = 24.0, vehicle: str | None = None,
          say: Callable[[str], None] = print) -> str:
    """Gather a run into a new folder inside `folder`, report on it, and return the new folder's path."""
    name = "-".join([time.strftime("%Y-%m-%d_%H%M%S"), *re.findall(r"[A-Za-z0-9]+", label)])[:80]
    day = os.path.join(folder, name)
    raw, share = os.path.join(day, "raw"), os.path.join(day, "share")
    given = [*_given(files, say), *_own(since_h)]   # listed before the new folder is there to be found in them
    os.makedirs(day)
    kept = _keep(given, raw, say)
    os.makedirs(share)
    with open(os.path.join(raw, "versions.txt" if not os.path.exists(os.path.join(raw, "versions.txt"))
                           else "versions-here.txt"), "w", encoding="utf-8") as f:
        f.write(versions())
    if vehicle:
        path = os.path.join(raw, "autopilot.param")
        n = 2
        while os.path.exists(path):
            path, n = os.path.join(raw, f"{n}-autopilot.param"), n + 1
        say(f"kept {write_params(vehicle, path)} of the autopilot's parameters")
        kept.append(path)

    found, stops = Findings(), {}                    # type: ignore[var-annotated]
    sessions, wires, other = [], [], []
    for path in kept:
        kind = _kind(path)
        if kind == "other":
            other.append(os.path.basename(path))
            continue
        if kind == "session":
            row = read_session(path, found, stops)
            if ".old." not in os.path.basename(path):       # the older half of a long record: one session, not two
                sessions.append(row)
        elif kind == "wire":
            wires.append(read_wire(path, found))
        elif kind == "stops":
            for where, r in _rows(path, found):
                _stop(r, where, stops)
        # All sessions go into one file: an AI takes a limited number of files, and there can be dozens of sessions.
        _share(path, os.path.join(share, "sessions.jsonl" if kind == "session" else os.path.basename(path)),
               os.path.basename(path) if kind == "session" else "")
    judge_stops(stops, found)
    rows = found.sorted()
    with open(os.path.join(day, "findings.json"), "w", encoding="utf-8") as f:
        json.dump({"version": __version__, "label": label, "findings": rows}, f, indent=2)
    text = report(label, sessions, stops, wires, rows, _earlier(folder, name), other)
    with open(os.path.join(share, "report.md"), "w", encoding="utf-8") as f:
        f.write(masked(text))
    say(f"{len(sessions)} sessions, {len(stops)} timed stops, {sum(w['messages'] for w in wires)} messages: "
        f"{len(rows)} findings")
    for r in rows[:10]:
        say(f"  {r['key']} ({r['count']}x): {r['what']}")
    say(f"report: {os.path.join(share, 'report.md')}")
    say(f"To share, give the files in {share}, and look through them first: what says where the site is was taken out "
        "as far as it could be recognised. raw/ has everything")
    return day
