"""The job's schedule and its stoppages, as files project managers' software imports.

A site program has no dates: a task ends when the ground says so. Project managers still need dates, milestones and
the record of every stop. This module turns the state of a site (planned, running or finished) into a `Schedule` and
writes it in the formats their tools read:

| File            | Read by                                                                                    |
| --------------- | ------------------------------------------------------------------------------------------ |
| `<site>.xml`    | Microsoft Project XML (MSPDI): Microsoft Project, Procore, Autodesk Construction Cloud, P6   |
| `<site>.xer`    | Primavera P6 XER: P6, Procore, Autodesk Construction Cloud                                  |
| `<site>.csv`    | Excel and any tool that imports a spreadsheet (Buildertrend, by hand or through its API)    |
| `<site>.ics`    | Calendars (Outlook, Google): each task and each stoppage as an event                       |
| `<site>.pdf`    | A one-page-per-screen status sheet, for Bluebeam Revu (markup, Studio sessions) and print  |
| `<site>.json`   | Everything above, for scripts and integrations                                              |

**Tasks** keep the same ID from one file to the next (a number derived from the task's name), so a tool that is sent
a new file updates its activities rather than adding new ones. Each has planned dates (the baseline: the same program
simulated before the job), actual start and finish once known, and a forecast start and finish while it is not done:
from the pace measured so far, or from the baseline when it has not started.

**Stoppages** are every period the work was stopped: by `dirtlathe delay` (a cause and a note, such as a cave-in, a
material problem, a large rock or a utility strike), by the site e-stop, or by a rule of the program (rain, people
near machines, no survey). Each is an activity of its own under "Work stoppages", with its cause, and a task under
way during one carries the stop and the resume (MS Project's Stop and Resume) and a note.

Dates are written in this computer's local time, without a time zone, as the tools expect. The calendar is 24 hours,
7 days: autonomous machines are not held to a shift, and a stoppage is real time lost.
"""
from __future__ import annotations

import contextlib
import csv
import io
import json
import os
import time
import zlib
from collections.abc import Callable
from dataclasses import asdict, dataclass, field
from typing import Any
from xml.sax.saxutils import escape

# What a stoppage was for. `dirtlathe delay` takes one of these; rules and the e-stop are recorded by their own name.
CAUSES = {
    "weather": "Weather", "cave-in": "Cave-in or slope failure", "material": "Material problem",
    "rock": "Rock, boulder or geode", "utility": "Utility found or struck", "water": "Water or flooding",
    "equipment": "Equipment breakdown", "safety": "Safety", "inspection": "Inspection or hold point",
    "survey": "Survey or design question", "other": "Other",
}
MAX_STOPPAGES = 2000          # kept in a schedule; a rule that flickers all day must not grow it without bound
STOPPAGE_UID0 = 900_000       # stoppage activity IDs start here, clear of the task IDs


@dataclass
class Task:
    """One activity of the schedule. Times are seconds since 1970 (UTC); None where not known."""
    uid: int
    name: str
    op: str
    zone: str | None
    start: float | None             # forecast, or actual once started
    finish: float | None            # forecast, or actual once done
    actual_start: float | None = None
    actual_finish: float | None = None
    baseline_start: float | None = None
    baseline_finish: float | None = None
    percent: float = 0.0            # 0 to 100
    preds: list[tuple[int, str]] = field(default_factory=list)      # (uid, "FS" or "SS")
    stop: float | None = None       # when a stoppage interrupted it, and when it resumed
    resume: float | None = None
    notes: str = ""

    @property
    def status(self) -> str:
        """Not started, In progress, Stopped or Complete."""
        if self.actual_finish is not None:
            return "Complete"
        if self.actual_start is None:
            return "Not started"
        return "Stopped" if self.stop is not None and self.resume is None else "In progress"


@dataclass
class Stoppage:
    """A period with the work stopped: its cause (a `CAUSES` key, `e-stop` or `rule:<name>`), a note, and where it
    came from (`delay`, `estop` or `rule`). `end` is None while it lasts."""
    cause: str
    start: float
    end: float | None = None
    note: str = ""
    source: str = "delay"

    @property
    def label(self) -> str:
        """The cause in words."""
        if self.cause.startswith("rule:"):
            return f"Rule {self.cause[5:]}"
        return CAUSES.get(self.cause, "Site e-stop" if self.cause == "e-stop" else self.cause)


@dataclass
class Schedule:
    """The whole schedule: the site, the data date (when it was true), the tasks in order and the stoppages."""
    site: str
    data_date: float
    tasks: list[Task]
    stoppages: list[Stoppage]
    state: str = "planned"          # planned, working, stopped or finished

    @property
    def start(self) -> float:
        """The earliest date in the schedule."""
        times = [t.start for t in self.tasks if t.start] + [s.start for s in self.stoppages]
        return min(times, default=self.data_date)

    @property
    def finish(self) -> float:
        """The latest date in the schedule (a forecast while the job is not done)."""
        times = [t.finish for t in self.tasks if t.finish] + [s.end or self.data_date for s in self.stoppages]
        return max(times, default=self.data_date)


def task_uid(name: str, taken: set[int]) -> int:
    """A task's ID: the same for the same name every time (CRC-32 of it, 1 to 899,999), moved on by one past an ID
    another task has."""
    uid = zlib.crc32(name.encode()) % (STOPPAGE_UID0 - 1) + 1
    while uid in taken:
        uid = uid % (STOPPAGE_UID0 - 1) + 1
    taken.add(uid)
    return uid


def build(model, epoch0: float, now: float, started: dict[str, float | None], done: dict[str, float | None],
          progress: dict[str, float], baseline: dict[str, tuple[float, float]] | None,
          stoppages: list[Stoppage], state: str) -> Schedule:
    """Assemble a schedule.

    `epoch0` is the job's start (seconds since 1970), `now` the data date. `started` and `done` give each task's
    actual start and finish in site minutes from `epoch0` (None if not yet), `progress` its fraction done (0 to 1)
    as measured, and `baseline` its planned start and finish in minutes from the job start (None while unknown).

    A task under way finishes, by forecast, when its measured pace says: the time it has worked (stoppages taken
    out) times what is left over what is done. Below 5 % done, and for a task not started, its baseline duration is
    used instead, starting when what it waits for is forecast to be done (or now, if later).
    """
    taken: set[int] = set()
    uids = {n: task_uid(n, taken) for n in model.order}
    mins = lambda m: None if m is None else epoch0 + m * 60       # noqa: E731
    out: dict[str, Task] = {}
    for n in model.order:
        t = model.tasks[n]
        a_start, a_finish = mins(started.get(n)), mins(done.get(n))
        b = (baseline or {}).get(n)
        b_start, b_finish = (mins(b[0]), mins(b[1])) if b else (None, None)
        b_len = (b_finish - b_start) if b_start is not None and b_finish is not None else None
        p = 1.0 if a_finish is not None else max(0.0, min(0.99, progress.get(n, 0.0)))
        preds = [(uids[d["task"]], "FS" if d["when"] == "done" else "SS") for d in t.get("after", [])
                 if d["task"] in uids]
        ready = now
        for d in t.get("after", []):
            other = out.get(d["task"])
            if other is not None:
                at = other.finish if d["when"] == "done" else other.start
                ready = max(ready, at or ready)
        if a_finish is not None:
            start, finish = a_start, a_finish
        elif a_start is not None:
            worked = (now - a_start) - _stopped(stoppages, a_start, now)
            remaining = worked * (1 - p) / p if p >= 0.05 else (b_len * (1 - p) if b_len is not None else None)
            start, finish = a_start, None if remaining is None else now + remaining
        else:
            start = ready
            finish = None if b_len is None else ready + b_len
        task = Task(uids[n], n, t["op"], t.get("zone"), start, finish, a_start, a_finish, b_start, b_finish,
                    round(100 * p, 1), preds)
        if t.get("implied"):
            task.notes = t.get("note") or "Added by dirtlathe: the design needs this and the program did not ask " \
                                          "for it."
        out[n] = task
    # A stoppage during a task: MS Project's Stop (the last one that began while it was under way) and Resume.
    for task in out.values():
        if task.actual_start is None:
            continue
        end = task.actual_finish or now
        hits = [s for s in stoppages if s.start >= task.actual_start and s.start <= end]
        if hits:
            last = hits[-1]
            task.stop, task.resume = last.start, last.end
            lines = [f"Stopped {_local(s.start)} to {_local(s.end) if s.end else 'now'}: {s.label}"
                     + (f" ({s.note})" if s.note else "") for s in hits[-5:]]
            task.notes = "\n".join(([task.notes] if task.notes else []) + lines)
    return Schedule(model.site["name"], now, list(out.values()), stoppages[-MAX_STOPPAGES:], state)


def _stopped(stoppages: list[Stoppage], a: float, b: float) -> float:
    """Seconds of the interval a to b during which the work was stopped (overlapping stoppages counted once)."""
    spans = sorted((max(a, s.start), min(b, s.end if s.end is not None else b)) for s in stoppages)
    total, upto = 0.0, a
    for s, e in spans:
        s = max(s, upto)
        if e > s:
            total, upto = total + (e - s), e
    return total


# -- formats --------------------------------------------------------------------------------------------------------


def _local(t: float | None, fmt: str = "%Y-%m-%dT%H:%M:%S") -> str:
    """A time as local wall-clock text."""
    return "" if t is None else time.strftime(fmt, time.localtime(t))


def _hours(seconds: float) -> str:
    """A duration in MSPDI's form, PT<h>H<m>M<s>S."""
    s = max(0, round(seconds))
    return f"PT{s // 3600}H{s % 3600 // 60}M{s % 60}S"


def _rows(sch: Schedule) -> list[dict[str, Any]]:
    """Every activity as a flat row: the tasks, then the stoppages. A task with no forecast is given its start."""
    rows = []
    for t in sch.tasks:
        rows.append({"uid": t.uid, "name": t.name, "kind": "task", "status": t.status, "percent": t.percent,
                     "start": t.start or sch.data_date, "finish": t.finish or t.start or sch.data_date,
                     "actual_start": t.actual_start, "actual_finish": t.actual_finish,
                     "baseline_start": t.baseline_start, "baseline_finish": t.baseline_finish,
                     "preds": t.preds, "notes": t.notes, "cause": "", "estimated": t.finish is None,
                     "stop": t.stop, "resume": t.resume, "zone": t.zone or "", "op": t.op})
    for i, s in enumerate(sch.stoppages):
        rows.append({"uid": STOPPAGE_UID0 + i + 1, "name": f"Stopped: {s.label}" + (f" - {s.note}" if s.note else ""),
                     "kind": "stoppage", "status": "Complete" if s.end else "In progress",
                     "percent": 100.0 if s.end else 0.0, "start": s.start, "finish": s.end or sch.data_date,
                     "actual_start": s.start, "actual_finish": s.end, "baseline_start": None, "baseline_finish": None,
                     "preds": [], "notes": s.note, "cause": s.cause, "estimated": False, "stop": None, "resume": None,
                     "zone": "", "op": s.source})
    return rows


def mspdi(sch: Schedule) -> str:
    """Microsoft Project XML (the MSPDI schema). A 24-hour calendar; task 0 is the project summary; stoppages sit
    under a "Work stoppages" summary task."""
    x: list[str] = ['<?xml version="1.0" encoding="UTF-8" standalone="yes"?>',
                    '<Project xmlns="http://schemas.microsoft.com/project">']
    e = lambda tag, v: x.append(f"<{tag}>{escape(str(v))}</{tag}>")        # noqa: E731
    e("SaveVersion", 14)
    e("Name", f"{sch.site}.xml")
    e("Title", f"{sch.site} (dirtlathe)")
    e("ScheduleFromStart", 1)
    e("StartDate", _local(sch.start))
    e("FinishDate", _local(sch.finish))
    e("CalendarUID", 1)
    e("DefaultStartTime", "00:00:00")
    e("DefaultFinishTime", "00:00:00")
    e("MinutesPerDay", 1440)
    e("MinutesPerWeek", 10080)
    e("DaysPerMonth", 30)
    e("StatusDate", _local(sch.data_date))
    e("CurrentDate", _local(sch.data_date))
    e("DurationFormat", 5)                 # 5: show durations in hours
    x.append("<Calendars><Calendar><UID>1</UID><Name>24 Hours</Name><IsBaseCalendar>1</IsBaseCalendar>"
             "<BaseCalendarUID>-1</BaseCalendarUID><WeekDays>" + "".join(
                 f"<WeekDay><DayType>{d}</DayType><DayWorking>1</DayWorking><WorkingTimes><WorkingTime>"
                 "<FromTime>00:00:00</FromTime><ToTime>00:00:00</ToTime></WorkingTime></WorkingTimes></WeekDay>"
                 for d in range(1, 8)) + "</WeekDays></Calendar></Calendars>")
    rows = _rows(sch)
    x.append("<Tasks>")

    def task(r: dict[str, Any], uid: int, ident: int, level: int, outline: str, summary: bool = False) -> None:
        """One <Task>."""
        start, finish = r["start"], max(r["finish"], r["start"])
        x.append("<Task>")
        # Type 1: fixed duration. DurationFormat 5: hours. ConstraintType 0: as soon as possible.
        for tag, v in (("UID", uid), ("ID", ident), ("Name", r["name"]), ("Type", 1), ("IsNull", 0),
                       ("WBS", outline), ("OutlineNumber", outline), ("OutlineLevel", level),
                       ("Start", _local(start)), ("Finish", _local(finish)), ("Duration", _hours(finish - start)),
                       ("DurationFormat", 5), ("Milestone", 0), ("Summary", int(summary)),
                       ("PercentComplete", round(r["percent"])), ("ConstraintType", 0),
                       ("CalendarUID", -1), ("Estimated", int(r["estimated"]))):
            e(tag, v)
        if r["actual_start"] is not None:
            e("ActualStart", _local(r["actual_start"]))
            done_s = (r["actual_finish"] or sch.data_date) - r["actual_start"]
            e("ActualDuration", _hours(done_s if r["actual_finish"] else (finish - start) * r["percent"] / 100))
        if r["actual_finish"] is not None:
            e("ActualFinish", _local(r["actual_finish"]))
        e("RemainingDuration", _hours((finish - start) * (1 - r["percent"] / 100)))
        if r["stop"] is not None:
            e("Stop", _local(r["stop"]))
        if r["resume"] is not None:
            e("Resume", _local(r["resume"]))
        if r["notes"]:
            e("Notes", r["notes"])
        for puid, kind in r["preds"]:
            # Type 1 is finish to start and 3 start to start; LagFormat 7 is days (the lag is 0).
            x.append(f"<PredecessorLink><PredecessorUID>{puid}</PredecessorUID><Type>{1 if kind == 'FS' else 3}"
                     "</Type><CrossProject>0</CrossProject><LinkLag>0</LinkLag><LagFormat>7</LagFormat>"
                     "</PredecessorLink>")
        if r["baseline_start"] is not None and r["baseline_finish"] is not None:
            x.append(f"<Baseline><Number>0</Number><Start>{_local(r['baseline_start'])}</Start><Finish>"
                     f"{_local(r['baseline_finish'])}</Finish><Duration>"
                     f"{_hours(r['baseline_finish'] - r['baseline_start'])}</Duration></Baseline>")
        x.append("</Task>")

    whole = {"name": sch.site, "start": sch.start, "finish": sch.finish, "actual_start": None, "actual_finish": None,
             "baseline_start": None, "baseline_finish": None, "preds": [], "notes": "", "estimated": False,
             "stop": None, "resume": None, "percent": _weighted(sch)}
    task(whole, 0, 0, 0, "0", summary=True)
    tasks = [r for r in rows if r["kind"] == "task"]
    stops = [r for r in rows if r["kind"] == "stoppage"]
    for i, r in enumerate(tasks, 1):
        task(r, r["uid"], i, 1, str(i))
    if stops:
        k = len(tasks) + 1
        head = {**whole, "name": "Work stoppages", "start": min(r["start"] for r in stops),
                "finish": max(r["finish"] for r in stops), "percent": 100.0 if all(r["actual_finish"] for r in stops)
                else 0.0}
        task(head, STOPPAGE_UID0, k, 1, str(k), summary=True)
        for j, r in enumerate(stops, 1):
            task(r, r["uid"], k + j, 2, f"{k}.{j}")
    x.append("</Tasks></Project>")
    return "\n".join(x) + "\n"


def _weighted(sch: Schedule) -> float:
    """The job's percent complete: the mean of its tasks'."""
    return sum(t.percent for t in sch.tasks) / len(sch.tasks) if sch.tasks else 0.0


def xer(sch: Schedule) -> str:
    """Primavera P6 XER: one project, a 24-hour calendar, a WBS node for the tasks and one for the stoppages, the
    activities and their links. Physical percent complete."""
    # How an XER file is laid out, for whoever touches this next: a header line, then tables. Each table is a
    # `%T name` line, a `%F` line naming its fields, and a `%R` line per row, all tab-separated; `%E` ends the file.
    # Primavera imports by table and field name, so the order of the tables matters (a row may only refer to rows
    # of tables above it) and the field lists must be exactly these names. Lines end in CRLF: P6 is Windows software.
    d = lambda t: _local(t, "%Y-%m-%d %H:%M") if t is not None else ""                # noqa: E731
    hours = lambda s: f"{max(0.0, s) / 3600:.2f}"                                      # noqa: E731
    lines = ["\t".join(["ERMHDR", "19.12", _local(sch.data_date, "%Y-%m-%d"), "Project", "dirtlathe", "dirtlathe",
                        "dbxDatabaseNoName", "Project Management", "USD"])]

    def table(name: str, fields: list[str], rows: list[list[Any]]) -> None:
        """A %T table: its fields, then a %R line per row."""
        lines.append(f"%T\t{name}")
        lines.append("%F\t" + "\t".join(fields))
        for r in rows:
            lines.append("%R\t" + "\t".join(str(v).replace("\t", " ").replace("\n", " ") for v in r))

    # One calendar of 24 hours a day, 7 days a week: the machines work round the clock, and the dates are already
    # the forecast's, so P6 must not stretch them over working hours. (The nested brackets are P6's own notation.)
    cal = "(0||CalendarData()(  (0||DaysOfWeek()(" + "".join(
        f"  (0||{k}()(  (0||0(s|00:00|f|00:00)())))" for k in range(1, 8)) + "))  (0||Exceptions()())))"
    table("CURRTYPE", ["curr_id", "decimal_digit_cnt", "curr_symbol", "decimal_symbol", "digit_group_symbol",
                       "pos_curr_fmt_type", "neg_curr_fmt_type", "curr_type", "curr_short_name", "group_digit_cnt",
                       "base_exch_rate"], [[1, 2, "$", ".", ",", "#1.1", "(#1.1)", "US Dollar", "USD", 3, 1]])
    table("PREFER", ["prefer_id", "max_wbs_level", "max_task_code_len", "day_hr_cnt", "week_hr_cnt", "month_hr_cnt",
                     "year_hr_cnt", "default_timesheet_flag"], [[1, 10, 20, 24, 168, 720, 8760, "N"]])
    table("CALENDAR", ["clndr_id", "default_flag", "clndr_name", "proj_id", "base_clndr_id", "last_chng_date",
                       "clndr_type", "day_hr_cnt", "week_hr_cnt", "month_hr_cnt", "year_hr_cnt", "rsrc_private",
                       "clndr_data"],
          [[1, "Y", "24 Hours", "", "", d(sch.data_date), "CA_Base", 24, 168, 720, 8760, "N", cal]])
    table("PROJECT", ["proj_id", "fy_start_month_num", "rsrc_self_add_flag", "allow_complete_flag",
                      "rsrc_multi_assign_flag", "checkout_flag", "project_flag", "step_complete_flag",
                      "cost_qty_recalc_flag", "proj_short_name", "clndr_id", "plan_start_date", "plan_end_date",
                      "scd_end_date", "last_recalc_date", "def_complete_pct_type", "def_duration_type",
                      "def_task_type", "task_code_base", "task_code_step", "guid"],
          [[1, 1, "Y", "Y", "Y", "N", "Y", "N", "N", sch.site[:40], 1, d(sch.start), d(sch.finish), d(sch.finish),
            d(sch.data_date), "CP_Phys", "DT_FixedDUR2", "TT_Task", 1000, 10, ""]])
    table("PROJWBS", ["wbs_id", "proj_id", "obs_id", "seq_num", "proj_node_flag", "sum_data_flag", "status_code",
                      "wbs_short_name", "wbs_name", "parent_wbs_id"],
          [[1, 1, "", 0, "Y", "N", "WS_Open", sch.site[:40], sch.site, ""],
           [2, 1, "", 1, "N", "N", "WS_Open", "WORK", "Earthwork tasks", 1],
           [3, 1, "", 2, "N", "N", "WS_Open", "STOP", "Work stoppages", 1]])
    status = {"Not started": "TK_NotStart", "In progress": "TK_Active", "Stopped": "TK_Active",
              "Complete": "TK_Complete"}
    rows: list[list[Any]] = []
    preds: list[list[Any]] = []
    for r in _rows(sch):
        dur = max(0.0, r["finish"] - r["start"])
        # Remaining duration follows physical percent complete ("CP_Phys"): measured ground, not elapsed time.
        left = 0.0 if r["actual_finish"] else dur * (1 - r["percent"] / 100)
        rows.append([r["uid"], 1, 2 if r["kind"] == "task" else 3, 1, f"{r['percent']:.1f}", "CP_Phys", "TT_Task",
                     "DT_FixedDUR2", status[r["status"]],
                     (f"A{r['uid']}" if r["kind"] == "task" else f"S{r['uid'] - STOPPAGE_UID0}")[:40],
                     r["name"][:120], hours(left), hours(dur),
                     d(r["actual_start"]), d(r["actual_finish"]), d(r["start"]), d(r["finish"]),
                     d(r["baseline_start"] or r["start"]), d(r["baseline_finish"] or r["finish"]),
                     d(sch.data_date if not r["actual_finish"] and r["actual_start"] else None),
                     d(r["finish"] if not r["actual_finish"] and r["actual_start"] else None)])
        # A program's `after T done` is finish-to-start (PR_FS); `after T start` is start-to-start (PR_SS).
        for puid, kind in r["preds"]:
            preds.append([len(preds) + 1, r["uid"], puid, 1, 1, "PR_FS" if kind == "FS" else "PR_SS", "0"])
    table("TASK", ["task_id", "proj_id", "wbs_id", "clndr_id", "phys_complete_pct", "complete_pct_type",
                   "task_type", "duration_type", "status_code", "task_code", "task_name", "remain_drtn_hr_cnt",
                   "target_drtn_hr_cnt", "act_start_date", "act_end_date", "early_start_date", "early_end_date",
                   "target_start_date", "target_end_date", "restart_date", "reend_date"], rows)
    table("TASKPRED", ["task_pred_id", "task_id", "pred_task_id", "proj_id", "pred_proj_id", "pred_type",
                       "lag_hr_cnt"], preds)
    lines.append("%E")
    return "\r\n".join(lines) + "\r\n"


CSV_FIELDS = ["ID", "Name", "Type", "Status", "Percent complete", "Start", "Finish", "Actual start", "Actual finish",
              "Baseline start", "Baseline finish", "Predecessors", "Cause", "Zone", "Notes"]


def to_csv(sch: Schedule) -> str:
    """A spreadsheet: one row per activity, dates as `YYYY-MM-DD HH:MM` local time. Excel opens it as it is (UTF-8
    with a byte-order mark)."""
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\r\n")
    w.writerow(CSV_FIELDS)
    d = lambda t: _local(t, "%Y-%m-%d %H:%M")                                          # noqa: E731
    for r in _rows(sch):
        w.writerow([r["uid"], r["name"], "Stoppage" if r["kind"] == "stoppage" else "Task", r["status"],
                    f"{r['percent']:.0f}", d(r["start"]), d(r["finish"]), d(r["actual_start"]),
                    d(r["actual_finish"]), d(r["baseline_start"]), d(r["baseline_finish"]),
                    ";".join(f"{u}{'' if k == 'FS' else k}" for u, k in r["preds"]), r["cause"], r["zone"],
                    r["notes"]])
    return "\ufeff" + buf.getvalue()


def ics(sch: Schedule) -> str:
    """An iCalendar file: every task (its dates as forecast) and every stoppage as an event, with stable UIDs so a
    subscribed calendar updates them in place."""
    def esc(s: str) -> str:
        """Text as an iCalendar value."""
        return s.replace("\\", "\\\\").replace(";", "\\;").replace(",", "\\,").replace("\n", "\\n")

    def fold(line: str) -> list[str]:
        """Lines over 75 bytes folded, as RFC 5545 asks."""
        out: list[str] = []
        b = line.encode()
        while len(b) > 75:
            cut = 75 if not out else 74
            while (b[cut] & 0xC0) == 0x80:                       # never split a UTF-8 character
                cut -= 1
            out.append(b[:cut].decode())
            b = b[cut:]
        out.append(b.decode())
        return [out[0]] + [" " + s for s in out[1:]]

    utc = lambda t: time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(t))                     # noqa: E731
    lines = ["BEGIN:VCALENDAR", "VERSION:2.0", "PRODID:-//dirtlathe//schedule//EN", "CALSCALE:GREGORIAN",
             f"X-WR-CALNAME:{esc(sch.site)} earthwork"]
    for r in _rows(sch):
        end = max(r["finish"], r["start"] + 60)
        desc = f"{r['status']}, {r['percent']:.0f}% complete" + (f"\n{r['notes']}" if r["notes"] else "")
        lines += ["BEGIN:VEVENT", f"UID:dirtlathe-{sch.site}-{r['uid']}@dirtlathe", f"DTSTAMP:{utc(sch.data_date)}",
                  f"DTSTART:{utc(r['start'])}", f"DTEND:{utc(end)}", f"SUMMARY:{esc(r['name'])}",
                  f"DESCRIPTION:{esc(desc)}", f"CATEGORIES:{'STOPPAGE' if r['kind'] == 'stoppage' else 'EARTHWORK'}",
                  f"STATUS:{'CONFIRMED' if r['actual_start'] else 'TENTATIVE'}", "TRANSP:TRANSPARENT", "END:VEVENT"]
    lines.append("END:VCALENDAR")
    return "\r\n".join(part for ln in lines for part in fold(ln)) + "\r\n"


def pdf(sch: Schedule) -> bytes:
    """A status sheet as a PDF (Letter, landscape, Helvetica): the state of the job, its tasks and its stoppages.
    Long schedules run onto more pages."""
    state = {"planned": "PLANNED", "working": "WORKING", "stopped": "WORK STOPPED", "finished": "FINISHED"}
    open_stop = next((s for s in reversed(sch.stoppages) if s.end is None), None)
    head = [(16, f"{sch.site}: earthwork status"),
            (11, f"Data date {_local(sch.data_date, '%Y-%m-%d %H:%M')}    {state.get(sch.state, sch.state.upper())}"
                 + (f": {open_stop.label} since {_local(open_stop.start, '%m-%d %H:%M')}"
                    + (f" ({open_stop.note})" if open_stop.note else "") if open_stop else "")),
            (11, f"{_weighted(sch):.0f}% complete    forecast finish {_local(sch.finish, '%Y-%m-%d %H:%M')}"),
            (11, "")]
    d = lambda t: _local(t, "%m-%d %H:%M") if t else "-"                               # noqa: E731
    body = [(9, f"{'Task':<26}{'Status':<13}{'%':>5}  {'Start':<12}{'Finish':<14}{'Planned finish':<15}")]
    for t in sch.tasks:
        body.append((9, f"{t.name[:25]:<26}{t.status:<13}{t.percent:>5.0f}  {d(t.start):<12}"
                        f"{d(t.finish) + ('' if t.actual_finish or t.finish is None else '*'):<14}"
                        f"{d(t.baseline_finish):<15}"))
    body += [(9, ""), (9, "* forecast"), (9, "")]
    if sch.stoppages:
        body.append((9, f"{'Stopped':<13}{'Until':<13}{'Hours':>6}  Cause"))
        for s in sch.stoppages[-60:]:
            hrs = ((s.end or sch.data_date) - s.start) / 3600
            body.append((9, f"{d(s.start):<13}{d(s.end) if s.end else 'now':<13}{hrs:>6.1f}  {s.label}"
                            + (f": {s.note}"[:70] if s.note else "")))
    return _pdf_pages(head + body)


def _pdf_pages(lines: list[tuple[int, str]]) -> bytes:
    """A minimal PDF of text lines (size, text): Helvetica for the heading, Courier for the table, 792 x 612 pt pages.
    Characters outside Latin-1 are replaced."""
    pages: list[list[tuple[int, str]]] = [[]]
    y = 570.0
    for size, text in lines:
        if y < 40:
            pages.append([])
            y = 570.0
        pages[-1].append((size, text))
        y -= size * 1.45
    objs: list[bytes] = []
    kids = []
    for pg in pages:
        ops, yy = ["BT"], 570.0
        for size, text in pg:
            font = "F1" if size >= 11 else "F2"
            safe = text.encode("latin-1", "replace").decode("latin-1")
            safe = safe.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")
            ops.append(f"/{font} {size} Tf 1 0 0 1 40 {yy:.1f} Tm ({safe}) Tj")
            yy -= size * 1.45
        ops.append("ET")
        stream = "\n".join(ops).encode("latin-1")
        objs.append(b"<< /Length %d >>\nstream\n" % len(stream) + stream + b"\nendstream")
        objs.append(b"PAGE")                                          # filled in below, once its number is known
        kids.append(len(objs))
    n = len(objs)
    fonts = n + 1, n + 2
    objs += [b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>",
             b"<< /Type /Font /Subtype /Type1 /BaseFont /Courier /Encoding /WinAnsiEncoding >>"]
    pages_obj = len(objs) + 1
    for k in kids:
        objs[k - 1] = (b"<< /Type /Page /Parent %d 0 R /MediaBox [0 0 792 612] /Contents %d 0 R "
                       b"/Resources << /Font << /F1 %d 0 R /F2 %d 0 R >> >> >>" % (pages_obj, k - 1, *fonts))
    objs.append(b"<< /Type /Pages /Kids [%s] /Count %d >>" % (b" ".join(b"%d 0 R" % k for k in kids), len(kids)))
    objs.append(b"<< /Type /Catalog /Pages %d 0 R >>" % pages_obj)
    out = io.BytesIO()
    out.write(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
    offsets = []
    for i, body in enumerate(objs, 1):
        offsets.append(out.tell())
        out.write(b"%d 0 obj\n" % i + body + b"\nendobj\n")
    xref = out.tell()
    out.write(b"xref\n0 %d\n0000000000 65535 f \n" % (len(objs) + 1))
    out.write(b"".join(b"%010d 00000 n \n" % o for o in offsets))
    out.write(b"trailer\n<< /Size %d /Root %d 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (len(objs) + 1, len(objs), xref))
    return out.getvalue()


def to_json(sch: Schedule) -> str:
    """The schedule as JSON: times as seconds since 1970 and as local text."""
    doc = {"site": sch.site, "state": sch.state, "data_date": sch.data_date, "data_date_local": _local(sch.data_date),
           "percent_complete": round(_weighted(sch), 1), "start": sch.start, "finish": sch.finish,
           "tasks": [{**asdict(t), "status": t.status} for t in sch.tasks],
           "stoppages": [{**asdict(s), "label": s.label} for s in sch.stoppages]}
    return json.dumps(doc, indent=1)


WRITERS: dict[str, Callable[[Schedule], str | bytes]] = {"xml": mspdi, "xer": xer, "csv": to_csv, "ics": ics,
                                                          "pdf": pdf, "json": to_json}


def write_all(sch: Schedule, folder: str, formats: tuple[str, ...] = tuple(WRITERS)) -> list[str]:
    """Write the schedule into `folder` as `<site>.<format>` for each format, each file replaced whole (written
    beside it, then renamed), so a tool that reads it never sees half a file. Returns the paths."""
    os.makedirs(folder, exist_ok=True)
    out = []
    for fmt in formats:
        data = WRITERS[fmt](sch)
        path = os.path.join(folder, f"{sch.site}.{fmt}")
        tmp = f"{path}.part"
        with open(tmp, "wb") as f:
            f.write(data if isinstance(data, bytes) else data.encode("utf-8"))
        os.replace(tmp, path)
        out.append(path)
    return out


def baseline_minutes(model, base_dir: str) -> dict[str, tuple[float, float]]:
    """The planned start and finish of each task, in site minutes from the job's start: the program run in the
    reference simulator with nothing going wrong. Tasks it did not finish get its last minute as their finish."""
    import copy

    from .sim import Events, Sim
    sim = Sim(copy.deepcopy(model), base_dir, events=Events.none(), log=lambda s: None)
    rep = sim.run()
    end = float(rep["minutes"])
    return {n: (float(t["started_min"]), float(t["done_min"] if t["done_min"] is not None else end))
            for n, t in rep["tasks"].items() if t["started_min"] is not None}


def program_key(path: str, model) -> str:
    """What the baseline depends on: the program text and the size and time of every file it names."""
    from .ui import referenced_files
    with open(path, "rb") as fh:
        h = zlib.crc32(fh.read())
    base = os.path.dirname(os.path.abspath(path))
    for name in referenced_files(model):
        with contextlib.suppress(OSError):
            st = os.stat(os.path.join(base, name))
            h = zlib.crc32(f"{name}:{st.st_size}:{int(st.st_mtime)}".encode(), h)
    return f"{h:08x}"
