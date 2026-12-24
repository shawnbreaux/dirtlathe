"""A record of every session: what each `dirtlathe` command was asked, what it said, and how it ended.

`cli.main` wraps each command in `recording`. The record is one small JSON-lines file in `~/.dirtlathe/sessions`, or in
the folder `DIRTLATHE_SESSIONS` names (`off` keeps none). `dirtlathe learn` reads them (`learn.py`). They stay on this
computer: nothing here sends anything anywhere.

**The record is only a copy, and may never hold up the program it copies.** The bridge and the controller print from the
loops that stop machines. So the program only puts what it printed on a queue of limited length; a thread of its own
does everything that touches the disk: making the folder, clearing old records, opening, writing. With a full, slow or
hung disk lines are dropped and counted, and the program goes on. Leaving waits for the thread `CLOSE_S` at most.

Nothing grows without limit: the queue holds `MAX_QUEUED` pieces of `MAX_PIECE` characters, a session keeps its newest
`MAX_FILE` to twice that, and the folder its newest `MAX_FOLDER`. A computer that loses its power loses what the
operating system had not put on the disk yet, some seconds of lines.
"""
from __future__ import annotations

import contextlib
import json
import os
import platform
import queue
import re
import sys
import threading
import time
import traceback
from collections.abc import Iterator, Sequence
from typing import IO, Any

from . import __version__

MAX_QUEUED = 10_000                 # pieces of output waiting for the disk
MAX_PIECE = 2_000                   # characters kept of one piece of output (a compiled plan is one piece)
MAX_FILE = 10_000_000               # bytes; then the file becomes the older half, and a new one is begun
MAX_FOLDER = 500_000_000            # bytes of records kept, the newest
MAX_PROGRAM = 200_000               # characters of the program kept with the record
MAX_NOTE = 60_000                   # characters of one result (`note`)
CLOSE_S = 1.0                       # how long a command that has ended waits for its record to be written

# Only files with such a name are ever read as a record, or cleared away as an old one.
NAME = re.compile(r"\d{8}T\d{6}Z_[\w-]+_\d+(\.old)?\.session\.jsonl")
UNRECORDED = {"learn"}              # it reads the records; its own would only be about them
_PASSWORD = re.compile(r"(://[^/\s:@]*):[^/\s@]+@")


def folder() -> str | None:
    """Where the records are kept, or None if none are (`DIRTLATHE_SESSIONS=off`, or no home folder to keep them in)."""
    path = os.environ.get("DIRTLATHE_SESSIONS") or os.path.join("~", ".dirtlathe", "sessions")
    path = os.path.expanduser(path)
    return None if path.lower() == "off" or path.startswith("~") else path


def without_password(text: str) -> str:
    """`text` without the password of any address in it (`mqtts://user:password@host`)."""
    return _PASSWORD.sub(r"\1:***@", text)


class Session:
    """The record of one command. Every method returns at once, whatever the disk does, except `close`."""

    def __init__(self, where: str, cmd: str, argv: Sequence[str], program: str | None = None):
        """Begin the record of `cmd` in the folder `where`. `program` is the path of its `.dirt` file, if it has one."""
        self.began = time.time()
        stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(self.began))
        self.where, self.program = where, program
        self.path = os.path.join(where, f"{stamp}_{cmd}_{os.getpid()}.session.jsonl")
        self.first = {"at": round(self.began, 3), "session": "start", "cmd": cmd,
                      "argv": [without_password(str(x)) for x in argv], "version": __version__,
                      "python": platform.python_version(), "system": f"{platform.system()} {platform.machine()}"}
        self.dropped = 0                            # pieces lost because the disk could not keep up
        self.failed = ""                            # why the record ended before the command did, if it did
        self._last: dict[str, Any] | None = None    # the closing line. Kept beside the queue, which may be full
        self._ending = threading.Event()
        self._queue: queue.Queue[tuple[float, str, Any]] = queue.Queue(MAX_QUEUED)
        self._partial: dict[str, tuple[float, str]] = {}      # of each stream, the line that has not ended yet
        self._file: IO[str] | None = None
        self._size = 0
        self._thread = threading.Thread(target=self._work, name="dirtlathe-session", daemon=True)
        self._thread.start()

    # -- called by the program ---------------------------------------------------------------------------------
    def put(self, kind: str, what: Any) -> None:
        """Hand over one piece of output (`kind` "out" or "err") or a result. Never waits."""
        try:
            self._queue.put_nowait((time.time(), kind, what))
        except queue.Full:
            self.dropped += 1

    def close(self, status: int | str, error: str = "", trace: str = "") -> None:
        """End the record, waiting `CLOSE_S` for it at most. A disk that hangs keeps nobody longer than that."""
        self._last = {"at": round(time.time(), 3), "session": "end", "status": status,
                      "seconds": round(time.time() - self.began, 1)}
        if error:
            self._last["error"] = without_password(error)[:MAX_PIECE]
        if trace:
            self._last["trace"] = without_password(trace)[-MAX_PIECE:]
        self._ending.set()
        with contextlib.suppress(queue.Full):       # wakes the thread now. If it is full, it is not asleep
            self._queue.put_nowait((time.time(), "end", ""))
        self._thread.join(CLOSE_S)
        if self._thread.is_alive():
            self.failed = self.failed or "the disk did not answer"

    # -- the thread that touches the disk ----------------------------------------------------------------------
    def _work(self) -> None:
        """Write what is handed over until the command ends or the disk refuses."""
        try:
            self._open()
            _clear(self.where, keep=self.path)
            while True:
                ending = self._ending.is_set()      # asked first: what was put before the end is then in the queue
                wrote = False
                with contextlib.suppress(queue.Empty):
                    self._take(*self._queue.get(timeout=0 if ending else 1.0))
                    wrote = True
                    while True:
                        self._take(*self._queue.get_nowait())
                if wrote and self._file is not None:
                    self._file.flush()              # to the operating system: a killed program loses no more
                if ending:
                    break
            for kind, (at, text) in self._partial.items():
                if text.strip():
                    self._line({"at": round(at, 3), kind: text})
            if self._last is not None:
                self._line({**self._last, "dropped": self.dropped})
        except Exception as e:                      # whatever is wrong with the record is not the command's trouble
            self.failed = f"{type(e).__name__}: {e}"
        finally:
            if self._file is not None:
                with contextlib.suppress(OSError):
                    self._file.close()

    def _open(self) -> None:
        """Open the file, for this user alone (it says where the site is), and write what the session is."""
        os.makedirs(self.where, mode=0o700, exist_ok=True)
        self._file = open(os.open(self.path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600), "w",  # noqa: SIM115
                          encoding="utf-8", errors="replace")
        self._size = 0
        first = dict(self.first)
        if self.program:
            with contextlib.suppress(OSError, UnicodeDecodeError), open(self.program, encoding="utf-8") as f:
                first["program"] = f.read(MAX_PROGRAM)
        self._line(first)
        self._file.flush()

    def _take(self, at: float, kind: str, what: Any) -> None:
        """One piece from the queue: a result as it is, output once its line is complete."""
        if kind == "end":
            return
        if kind == "note":
            self._line({"at": round(at, 3), "note": what[0], "data": what[1]})
            return
        began, text = self._partial.get(kind, (at, ""))
        began = began if text else at
        *lines, rest = (text + what).split("\n")
        for ln in lines:
            if ln.strip():
                self._line({"at": round(began, 3), kind: without_password(ln)})
            began = at
        self._partial[kind] = (began, rest[-MAX_PIECE:])

    def _line(self, row: dict) -> None:
        """Write one row. A file that has reached its limit becomes the older half, in place of the one before it."""
        assert self._file is not None
        text = json.dumps(row, separators=(",", ":"), default=str) + "\n"
        if self._size and self._size + len(text) > MAX_FILE:
            self._file.close()
            os.replace(self.path, self.path.removesuffix(".session.jsonl") + ".old.session.jsonl")
            self._open()
        self._file.write(text)
        self._size += len(text)


def _clear(where: str, keep: str) -> None:
    """Remove the oldest records past `MAX_FOLDER`, and nothing that is not a record."""
    found = []
    for e in os.scandir(where):
        with contextlib.suppress(OSError):
            if NAME.fullmatch(e.name) and e.is_file(follow_symlinks=False):
                found.append((e.stat().st_mtime, e.stat().st_size, e.path))
    total = 0
    for _, size, path in sorted(found, reverse=True):
        total += size
        if total > MAX_FOLDER and path != keep:
            with contextlib.suppress(OSError):      # another command may have been clearing too
                os.remove(path)


class Recorded:
    """A stream that prints as before, and then hands a copy of what was printed to the session."""

    def __init__(self, stream: IO[str], kind: str, session: Session):
        """Copy what is written to `stream` into `session`, as `kind`."""
        self.stream, self.kind, self.session = stream, kind, session

    def write(self, text: str) -> int:
        """Print it, then copy it."""
        n = self.stream.write(text)
        self.session.put(self.kind, text if len(text) <= MAX_PIECE else text[:MAX_PIECE] + " ... (cut)\n")
        return n

    def flush(self) -> None:
        """Pass it on."""
        self.stream.flush()

    def __getattr__(self, name: str) -> Any:
        """Everything else is the stream's own (`isatty`, `fileno`, `encoding`)."""
        return getattr(self.stream, name)


_current: Session | None = None


def note(kind: str, data: Any) -> None:
    """Keep a command's result (a simulator's report, a timed stop) with its session, if one is being recorded."""
    session = _current
    if session is None:
        return
    with contextlib.suppress(TypeError, ValueError):
        if len(json.dumps(data, default=str)) <= MAX_NOTE:
            session.put("note", (kind, data))


@contextlib.contextmanager
def recording(cmd: str, argv: Sequence[str], program: str | None = None) -> Iterator[None]:
    """Record the command that runs inside, however it ends. It ends as it would have: every exception goes on.

    Only on the main thread are its lines kept: `sys.stdout` belongs to the whole process, and two commands in two
    threads would put back each other's.
    """
    global _current
    where = folder()
    if where is None or cmd in UNRECORDED:
        yield
        return
    try:
        session = Session(where, cmd, argv, program)
    except (OSError, RuntimeError):                 # no thread to be had: the command matters, its record does not
        yield
        return
    before, out, err = _current, sys.stdout, sys.stderr
    main = threading.current_thread() is threading.main_thread()
    status: int | str = 0
    error = trace = ""
    try:
        if main:
            _current = session
            sys.stdout, sys.stderr = Recorded(out, "out", session), Recorded(err, "err", session)
        yield
    except KeyboardInterrupt:
        status = "interrupted"
        raise
    except SystemExit as e:
        status = e.code if isinstance(e.code, int) else 0 if e.code is None else 1
        error = e.code if isinstance(e.code, str) else ""
        raise
    except BaseException as e:
        status, error, trace = "crashed", f"{type(e).__name__}: {e}", traceback.format_exc()
        raise
    finally:
        if main:
            _current, sys.stdout, sys.stderr = before, out, err
        session.close(status, error, trace)
        if session.failed or session.dropped:
            why = session.failed or f"{session.dropped} pieces of output came faster than the disk took them"
            with contextlib.suppress(OSError, ValueError):
                print(f"dirtlathe: the record of this session is not complete ({why})", file=err)
