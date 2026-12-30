"""`dirtlathe ui`: the whole site on one page, served from this computer.

One browser page does what the commands do one at a time: import a site's files, check the program, simulate it,
run it (on a simulated site or on real machines), watch it on the live map, press the e-stop, resume, and book fill
tipped at a stockpile.

**Import.** Drop the files that came with the job onto the page: a `.dirt` program and the surfaces and boundary
files it names, or a `.zip` of them, or only a grading LandXML. A LandXML with no program is planned into one, as
`dirtlathe plan` does. Each site gets its own folder under the work folder (`~/dirtlathe-sites` unless `--dir`
says otherwise). The page lists what the program names and has not been dropped yet.

**Running.** A run starts `dirtlathe run` and `dirtlathe monitor` as child processes, and for a simulated site
`dirtlathe simulate-site` too, with no scripted faults; the monitor's live map is shown in the page. When the broker
is this computer and nothing answers on its port, a private Mosquitto is started for a simulated site (never for real
machines, whose broker must be the secured one). Stopping the run, or quitting `dirtlathe ui`, ends every child.

**Safety of the page itself.** By default it listens on this computer only (127.0.0.1); with `--remote` it also
serves paired devices on the site network over HTTPS (see `remote.py`). Every request that changes anything must
carry the token written into the page when it was served, and must name this computer in its Host header or come
from a paired device: a web site open in another tab can neither press a button here nor reach the page through a
name that points at this computer. Uploaded names are reduced to a plain file name, and a zip may not write
outside its site's folder. The e-stop here is the same software stop as `dirtlathe estop`; it does not replace the
hard-wired stop on each machine.
"""
from __future__ import annotations

import contextlib
import io
import json
import os
import re
import secrets
import shutil
import socket
import subprocess
import sys
import threading
import time
import zipfile
from collections import deque
from collections.abc import Iterator
from http.server import BaseHTTPRequestHandler
from typing import Any
from urllib.parse import parse_qs, urlsplit

from .brand import styled
from .checker import Model, check, has_errors
from .httpcap import CappedServer
from .lexer import DirtlatheSyntaxError
from .parser import parse_file

MAX_FILE = 512 * 2 ** 20          # one uploaded file
MAX_UNZIPPED = 2 * 2 ** 30        # everything one zip may hold, unpacked
MAX_MEMBERS = 5000                # files in one zip
LOG_LINES = 500                   # output lines kept from the children
LINE_CHARS = 2000                 # characters kept of each line (a child's JSON report can be one very long line)
# How long a connection to the page may send nothing when something is awaited from it, or take nothing of what is
# written to it (the live map's stream, a schedule file), before it is dropped. A minute: a phone on a weak signal is
# slow, not silent.
STALLED_S = 60.0
NAME_OK = re.compile(r"^[^/\\:\x00-\x1f]{1,128}$")


def safe_name(name: str) -> str:
    """A file name as it may be saved: the last part of a path, no leading dots, no control characters or separators.
    Raises ValueError for a name with nothing left.
    """
    base = re.split(r"[/\\]", name.strip())[-1].lstrip(".").strip()
    if not NAME_OK.match(base):
        raise ValueError(f"not a usable file name: {name!r}")
    return base


def site_slug(text: str) -> str:
    """A folder name for a site: letters, digits, `_`, `-` and `.`, at most 64 characters."""
    slug = re.sub(r"[^A-Za-z0-9_.-]+", "_", text).strip("._")[:64]
    if not slug:
        raise ValueError(f"not a usable site name: {text!r}")
    return slug


def referenced_files(model: Model) -> list[str]:
    """Every file the program names (surfaces, boundary and area files), as written, in order, once each."""
    found: list[str] = []

    def walk(v: Any) -> None:
        """Collect the `file` entries of nested settings."""
        if isinstance(v, dict):
            if isinstance(v.get("file"), str) and v["file"] not in found:
                found.append(v["file"])
            for x in v.values():
                walk(x)
        elif isinstance(v, list):
            for x in v:
                walk(x)

    walk([model.site, model.zones, model.stockpiles])
    return found


def unzip(data: bytes, dest: str) -> list[str]:
    """Unpack a zip into `dest` and return the paths written, relative to `dest`.

    A zip whose files all sit in one top folder is unpacked without that folder. Members that would land outside
    `dest` (absolute paths, `..`), links, and zips over `MAX_MEMBERS` files or `MAX_UNZIPPED` bytes are refused.
    """
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        infos = [i for i in z.infolist() if not i.is_dir() and not i.filename.startswith("__MACOSX/")]
        if len(infos) > MAX_MEMBERS or sum(i.file_size for i in infos) > MAX_UNZIPPED:
            raise ValueError("the zip is too large to unpack here")
        tops = {i.filename.split("/", 1)[0] for i in infos}
        strip = len(tops) == 1 and all("/" in i.filename for i in infos)
        root = os.path.realpath(dest)
        out = []
        for i in infos:
            if (i.external_attr >> 16) & 0o170000 == 0o120000:          # a symbolic link
                raise ValueError(f"the zip holds a link: {i.filename}")
            rel = i.filename.split("/", 1)[1] if strip else i.filename
            if i.filename.startswith("/") or ".." in rel.split("/"):
                raise ValueError(f"the zip would write outside its folder: {i.filename}")
            parts = [safe_name(p) for p in rel.split("/") if p and p != "."]
            target = os.path.realpath(os.path.join(root, *parts))
            if os.path.commonpath([root, target]) != root:
                raise ValueError(f"the zip would write outside its folder: {i.filename}")
            os.makedirs(os.path.dirname(target), exist_ok=True)
            with z.open(i) as src, open(target, "wb") as f:
                shutil.copyfileobj(src, f, 2 ** 20)
            out.append(os.path.relpath(target, root))
        return out


def broker_answers(broker: str, timeout: float = 0.5) -> bool:
    """Whether something accepts a connection at the broker's address (it does not check that it is MQTT)."""
    from .runtime.bus import parse_broker
    try:
        b = parse_broker(broker)
    except SystemExit:
        return False
    with contextlib.suppress(OSError), socket.create_connection((b.host, b.port), timeout):
        return True
    return False


class Children:
    """The processes a run starts, and the last `LOG_LINES` lines they printed. Every method is thread-safe."""
    def __init__(self) -> None:
        """No processes yet."""
        self.procs: dict[str, subprocess.Popen] = {}
        self.readers: list[threading.Thread] = []
        self.log: deque[tuple[int, str]] = deque(maxlen=LOG_LINES)
        self.n = 0
        self.lock = threading.Lock()

    def say(self, who: str, line: str) -> None:
        """Add a line to the log, numbered so the page can ask for the lines after the last one it has. A line longer
        than `LINE_CHARS` is cut short, so the log's memory stays bounded."""
        text = line.rstrip()
        if len(text) > LINE_CHARS:
            text = text[:LINE_CHARS] + f" … ({len(text) - LINE_CHARS} more characters)"
        with self.lock:
            self.n += 1
            self.log.append((self.n, f"{time.strftime('%H:%M:%S')} {who}: {text}"))

    def lines(self, after: int) -> list[tuple[int, str]]:
        """The log lines numbered above `after`."""
        with self.lock:
            return [x for x in self.log if x[0] > after]

    def start(self, name: str, argv: list[str], cwd: str) -> None:
        """Start a child whose output (stdout and stderr) goes to the log, one reader thread each."""
        p = subprocess.Popen(argv, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
                             stdin=subprocess.DEVNULL, env={**os.environ, "PYTHONUNBUFFERED": "1"})
        t = threading.Thread(target=self._read, args=(name, p), name=f"ui-{name}", daemon=True)
        with self.lock:
            self.procs[name] = p
            self.readers = [r for r in self.readers if r.is_alive()] + [t]
        t.start()
        self.say("ui", f"started {name}")

    def _read(self, name: str, p: subprocess.Popen) -> None:
        """Copy a child's output to the log until it exits, then log how it ended."""
        assert p.stdout is not None
        with p.stdout:
            for line in p.stdout:
                self.say(name, line)
        self.say("ui", f"{name} ended (exit {p.wait()})")

    def running(self) -> list[str]:
        """The names of the children still running."""
        with self.lock:
            return [n for n, p in self.procs.items() if p.poll() is None]

    def stop(self, timeout: float = 15.0) -> None:
        """End every child: SIGTERM, which each handles by stopping cleanly, then SIGKILL after `timeout` s."""
        with self.lock:
            procs, readers = list(self.procs.items()), self.readers
            self.procs, self.readers = {}, []
        for _, p in procs:
            if p.poll() is None:
                p.terminate()
        t_end = time.time() + timeout
        for name, p in procs:
            try:
                p.wait(max(0.1, t_end - time.time()))
            except subprocess.TimeoutExpired:
                self.say("ui", f"{name} did not stop; killed")
                p.kill()
                p.wait()
        for r in readers:                            # each ends once its child's output is closed
            r.join(5.0)


class Workspace:
    """The sites in the work folder, which one is chosen, the children of its run and its last simulation."""
    def __init__(self, root: str, broker: str, monitor_port: int) -> None:
        """`root` is the work folder (made if missing); `broker` the MQTT broker for runs; `monitor_port` where the
        live map of a run is served.
        """
        self.root = os.path.abspath(os.path.expanduser(root))
        os.makedirs(self.root, exist_ok=True)
        self.broker, self.monitor_port = broker, monitor_port
        self.site: str | None = None
        self.kids = Children()
        self.planning = threading.Lock()              # held while a schedule is started (see `plan_schedule`)
        self.mode: str | None = None                 # "simulated" or "real" while a run is going
        self.sim: dict[str, Any] = {"state": "idle"}
        self.lock = threading.Lock()
        # Checked sites, so the page's poll (every 1.5 s, from every open page) does not parse and check every
        # program each time: {site: (what its folder held, the result)}. A file added, changed or removed changes
        # the first part, and the site is checked again.
        self.checked: dict[str, tuple[tuple, dict[str, Any]]] = {}
        self.remote: dict[str, Any] | None = None     # set by `make_server` when phones may connect
        sites = self.sites()
        self.site = sites[0]["name"] if sites else None

    # -- the sites --------------------------------------------------------------------------------
    def folder(self, site: str) -> str:
        """A site's folder; raises ValueError for a name that is not a site folder here."""
        path = os.path.join(self.root, site_slug(site))
        if site_slug(site) != site or not os.path.isdir(path):
            raise ValueError(f"no site {site!r}")
        return path

    def program(self, site: str) -> str | None:
        """The site's program: its `.dirt` file (the newest, if there are several), or None."""
        folder = self.folder(site)
        progs = [os.path.join(folder, f) for f in os.listdir(folder) if f.endswith(".dirt")]
        return max(progs, key=os.path.getmtime) if progs else None

    def sites(self) -> list[dict[str, Any]]:
        """Every site folder, newest first, with whether its program checks."""
        out = []
        for name in os.listdir(self.root):
            path = os.path.join(self.root, name)
            if os.path.isdir(path) and site_slug(name) == name:
                info = self.inspect(name)
                out.append({"name": name, "ok": info["ok"], "t": os.path.getmtime(path)})
        return sorted(out, key=lambda s: -s["t"])

    def inspect(self, site: str) -> dict[str, Any]:
        """Check a site's program: its diagnostics, the files it names that are missing, its explanation, machines
        and stockpiles. `ok` means the program checks and every file it names is present.
        """
        folder = self.folder(site)
        # One walk of the folder: the names, sizes and change times of its files. Cheap next to a check.
        seen = sorted((os.path.relpath(os.path.join(d, f), folder), st.st_size, st.st_mtime_ns)
                      for d, _, fs in os.walk(folder) for f in fs
                      if (st := os.stat(os.path.join(d, f), follow_symlinks=False)))
        key = tuple(seen)
        with self.lock:
            hit = self.checked.get(site)
        if hit is not None and hit[0] == key:
            return dict(hit[1])                     # a copy: callers add to it
        info = self._inspect(site, folder, [s[0] for s in seen])
        with self.lock:
            self.checked[site] = (key, info)
            if len(self.checked) > 200:              # bounded: forget the sites not asked about lately
                del self.checked[next(iter(self.checked))]
        return dict(info)

    def _inspect(self, site: str, folder: str, files: list[str]) -> dict[str, Any]:
        """Check a site's program, with the folder's `files` already listed (see `inspect`)."""
        from .compiler import explain
        info: dict[str, Any] = {"name": site, "files": files, "program": None, "diagnostics": [], "missing": [],
                                "explain": "", "machines": [], "stockpiles": [], "ok": False,
                                "designs": [f for f in files if f.lower().endswith(".xml")]}
        prog = self.program(site)
        if prog is None:
            return info
        info["program"] = os.path.basename(prog)
        try:
            model, diags = check(parse_file(prog))
        except DirtlatheSyntaxError as e:
            info["diagnostics"] = [{"level": "error", "text": str(e)}]
            return info
        info["diagnostics"] = [{"level": d.level, "text": f"line {d.line}: {d.msg}"} for d in diags]
        info["missing"] = [f for f in referenced_files(model) if not os.path.exists(os.path.join(folder, f))]
        if not has_errors(diags):
            info["site_name"] = str(model.site["name"])   # the schedule files are named after it
            info["explain"] = explain(model)
            info["machines"] = list(model.machines)
            info["stockpiles"] = list(model.stockpiles)
            info["ok"] = not info["missing"]
        return info

    def add(self, filename: str, data: bytes, site: str | None) -> str:
        """Save one uploaded file into a site (a new one, named after the file, if `site` is None) and return the
        site's name. A `.zip` is unpacked.
        """
        name = safe_name(filename)
        if site is None:
            slug = site_slug(os.path.splitext(name)[0])
            site, k = slug, 1
            while os.path.exists(os.path.join(self.root, site)):
                k += 1
                site = f"{slug}-{k}"
            os.makedirs(os.path.join(self.root, site))
        folder = self.folder(site)
        if name.lower().endswith(".zip"):
            unzip(data, folder)
        else:
            with open(os.path.join(folder, name), "wb") as f:
                f.write(data)
        self.site = site
        return site

    def plan(self, site: str, design: str) -> str:
        """Write a program for a site from one of its grading LandXML files, as `dirtlathe plan` does."""
        from .plan import plan
        folder = self.folder(site)
        src = os.path.join(folder, safe_name(design))
        if not os.path.isfile(src):
            raise ValueError(f"no file {design!r} in site {site!r}")
        plan(src, os.path.join(folder, f"{site}.dirt"), name=site)
        return site

    # -- simulating, in this process ----------------------------------------------------------------
    def simulate(self, site: str) -> None:
        """Start the reference simulator on the site in a thread. Only one at a time."""
        prog = self.program(site)
        if prog is None or not self.inspect(site)["ok"]:
            raise ValueError("the program must check, with every file it names present, before it is simulated")
        with self.lock:
            if self.sim["state"] == "running":
                raise ValueError("a simulation is already running")
            self.sim = {"state": "running", "site": site, "started": time.time()}
        threading.Thread(target=self._simulate, args=(site, prog), daemon=True).start()

    def _simulate(self, site: str, prog: str) -> None:
        """Run the simulator to the end, then keep its report and, if matplotlib is installed, its picture."""
        from .sim import Events, Sim
        try:
            model, _ = check(parse_file(prog))
            sim = Sim(model, os.path.dirname(prog), events=Events.none(), log=lambda s: self.kids.say("simulate", s))
            rep = sim.run()
            plot = os.path.join(self.folder(site), "simulation.png")
            try:
                sim.plot(plot, f"{site}: simulated")
            except ImportError:
                plot = ""
            res = {"state": "done", "report": rep, "plot": bool(plot)}
        except Exception as e:                       # a broken surface file, say: tell the page, keep serving
            err = f"{type(e).__name__}: {e}"
            res = {"state": "failed", "error": err}
            self.kids.say("simulate", err)
        with self.lock:
            self.sim = {**res, "site": site}

    # -- running, in child processes ----------------------------------------------------------------
    def start(self, site: str, mode: str) -> None:
        """Run the site: `simulated` (a simulated world, probe and machines) or `real` (the machines on the broker).
        """
        if mode not in ("simulated", "real"):
            raise ValueError("mode is simulated or real")
        prog = self.program(site)
        if prog is None or not self.inspect(site)["ok"]:
            raise ValueError("the program must check, with every file it names present, before it is run")
        if self.kids.running():
            raise ValueError("a run is already going: stop it first")
        from .runtime.bus import parse_broker
        b = parse_broker(self.broker)
        folder = self.folder(site)
        cli = [sys.executable, "-m", "dirtlathe.cli"]
        # No broker answering: for a simulated site on this computer, start a private Mosquitto and carry on. Never
        # for real machines: they must talk through the site's secured broker (TLS, a password per client, access
        # rules), and a plain one started here would let anyone on the network send them orders.
        if not broker_answers(self.broker):
            local = b.host in ("localhost", "127.0.0.1", "::1") and not b.tls
            mosq = shutil.which("mosquitto") or ("/usr/sbin/mosquitto" if os.path.exists("/usr/sbin/mosquitto")
                                                 else None)
            if mode == "real" or not local or mosq is None:
                raise ValueError(f"no MQTT broker answers at {self.broker}" + (
                    "" if mode == "real" else ": install Mosquitto, or start the site's broker"))
            self.kids.start("broker", [mosq, "-p", str(b.port)], folder)
            for _ in range(50):                      # up to ~10 s for it to start listening
                if broker_answers(self.broker, 0.1):
                    break
                time.sleep(0.1)
        rec = os.path.join(folder, f"orders-{time.strftime('%Y%m%d-%H%M%S')}.jsonl")
        self.kids.start("monitor", [*cli, "monitor", prog, "--broker", self.broker, "--port",
                                    str(self.monitor_port)], folder)
        status = ["--status-dir", os.path.join(folder, "status")]
        if mode == "simulated":
            # The test fault script (lidar outage, lost radio, rain ...) is for soak tests, not for someone trying a
            # site out on the page: an empty script turns it off.
            faults = os.path.join(folder, ".no-faults.json")
            with open(faults, "w", encoding="utf-8") as f:
                f.write("{}\n")
            self.kids.start("site", [*cli, "simulate-site", prog, "--broker", self.broker, "--faults", faults],
                            folder)
            self.kids.start("controller", [*cli, "run", prog, "--broker", self.broker, "--record", rec, *status],
                            folder)
        else:
            # `--real-time`: real machines run on the wall clock; there is no simulated clock to follow.
            self.kids.start("controller", [*cli, "run", prog, "--broker", self.broker, "--real-time",
                                           "--record", rec, *status], folder)
        self.mode = mode

    def stop(self) -> None:
        """End the run: every child process."""
        self.kids.stop()
        self.mode = None

    def schedule_files(self, site: str) -> list[str]:
        """The schedule files a site has: those a run keeps current, or the planned ones."""
        from .schedule import WRITERS
        folder, name = self.folder(site), self._site_name(site)
        if name is None:
            return []
        for sub in ("status", "plan"):
            names = [f"{sub}/{name}.{fmt}" for fmt in WRITERS
                     if os.path.isfile(os.path.join(folder, sub, f"{name}.{fmt}"))]
            if names:
                return names
        return []

    def _site_name(self, site: str) -> str | None:
        """The name the site program gives its site (the schedule files are named after it), from the cached check."""
        return self.inspect(site).get("site_name")

    def plan_schedule(self, site: str) -> None:
        """Write the planned schedule files for a site (`dirtlathe schedule`), in a child process."""
        prog = self.program(site)
        if prog is None or not self.inspect(site)["ok"]:
            raise ValueError("the program must check, with every file it names present, first")
        with self.planning:                       # looked at and started as one step: two presses are two threads
            if "schedule" in self.kids.running():
                # One at a time. Each start is a process and a thread, and a second one took the first one's place in
                # the list of children: the first then ran on unseen, and was not stopped with the others.
                raise ValueError("the schedule is still being planned: wait until it is done")
            self.kids.start("schedule", [sys.executable, "-m", "dirtlathe.cli", "schedule", prog, "-o",
                                         os.path.join(self.folder(site), "plan")], self.folder(site))

    def command(self, site: str, argv: list[str]) -> str:
        """Run a short `dirtlathe` command on the site's program (e-stop, resume, deliver) and return what it
        printed. Raises ValueError with its message if it fails.
        """
        prog = self.program(site)
        if prog is None:
            raise ValueError("the site has no program")
        r = subprocess.run([sys.executable, "-m", "dirtlathe.cli", argv[0], prog, *argv[1:],
                            "--broker", self.broker], capture_output=True, text=True, timeout=20,
                           stdin=subprocess.DEVNULL)
        out = (r.stdout + r.stderr).strip()
        self.kids.say(argv[0], out or f"exit {r.returncode}")
        if r.returncode:
            raise ValueError(out or f"{argv[0]} failed")
        return out

    def state(self, after: int = 0) -> dict[str, Any]:
        """Everything the page shows: the sites, the chosen one checked, the run, the simulation, new log lines."""
        site = None
        if self.site:
            with contextlib.suppress(ValueError):
                site = self.inspect(self.site)
        running = self.kids.running()
        sim = dict(self.sim)
        if site is not None:
            site["schedule"] = self.schedule_files(site["name"])
        return {"sites": self.sites(), "site": site, "broker": self.broker, "running": running,
                "mode": self.mode if running else None,
                "broker_up": broker_answers(self.broker, 0.2), "sim": sim,
                "log": self.kids.lines(after),
                "remote": None if self.remote is None else {"url": self.remote["url"],
                                                            "fingerprint": self.remote["fingerprint"],
                                                            "devices": self.remote["devices"].listing()}}


def _page(token: str) -> bytes:
    """The page, with this server's token written into it."""
    with open(os.path.join(os.path.dirname(__file__), "ui.html"), encoding="utf-8") as f:
        return styled(f.read()).replace("__TOKEN__", token).encode()


# The page may load only from this server and talk only to it. Inline script and style are allowed because the page
# is one file, and so is its heading font (a data: address, no request); nothing else is. `frame-ancestors 'none'`:
# no other page may show this one in a frame.
CSP = ("default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; "
       "img-src 'self' data:; font-src 'self' data:; frame-src 'self'; frame-ancestors 'none'; base-uri 'none'; "
       "form-action 'none'")


def make_server(ws: Workspace, port: int, remote: dict[str, Any] | None = None
                ) -> tuple[list[CappedServer], str]:
    """The page's web servers and its token.

    Always one on 127.0.0.1:`port` (0: any free port), for this computer. With `remote` (see `run_ui`), a second on
    `remote["host"]`:`remote["port"]` over HTTPS, for paired devices; `remote` then also carries the certificate,
    the devices (`remote.Devices`) and the address phones use. Both serve the same page and the same actions;
    what differs is who is let in (`Handler.allowed`).
    """
    from . import remote as rm
    token = secrets.token_urlsafe(24)
    limiter = rm.Limiter()
    devices: rm.Devices | None = remote["devices"] if remote else None
    page = _page(token)

    class Handler(BaseHTTPRequestHandler):
        """One request from the page. Each runs in its own thread, of which each listener has only so many
        (`CappedServer`); `self.server.remote` says which listener."""
        timeout = STALLED_S                        # the socket's, for reading the request and for every write

        def log_message(self, *a: Any) -> None:
            """Say nothing per request."""

        def _send(self, code: int, body: bytes, ctype: str = "application/json", headers: dict | None = None) -> None:
            """Answer with a body that no other site may read, frame or have cached."""
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Content-Security-Policy", CSP)
            self.send_header("Referrer-Policy", "no-referrer")
            for k, v in (headers or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj: Any, code: int = 200, headers: dict | None = None) -> None:
            """Answer with JSON."""
            self._send(code, json.dumps(obj).encode(), headers=headers)

        @property
        def remote(self) -> bool:
            """Whether this request came in on the remote (HTTPS, paired devices) listener."""
            return bool(getattr(self.server, "remote", False))

        def _local(self) -> bool:
            """Whether the request names this computer as its host (a guard against DNS rebinding: a web site whose
            name is made to point at 127.0.0.1 still sends its own name)."""
            host = (self.headers.get("Host") or "").rsplit(":", 1)
            port = getattr(self.server, "server_port", None)
            return host[0] in ("127.0.0.1", "localhost", "[::1]") and host[-1] == str(port)

        def allowed(self) -> str | None:
            """Who is asking, or None if nobody we know: "here" on this computer, or a paired device's id.

            This computer: by the Host header, as before. The remote listener: by the session cookie of a paired
            device, and an address that keeps failing is shut out for the rest of the minute.
            """
            if not self.remote:
                return "here" if self._local() else None
            addr = self.client_address[0]
            if devices is None or limiter.blocked(addr):
                return None
            who = devices.who(self.headers.get("Cookie"))
            if who is None:
                limiter.fail(addr)
            return who

        def _file(self, path: str, ctype: str, name: str | None = None) -> None:
            """Answer with a file from disk."""
            with open(path, "rb") as f:
                data = f.read()
            self._send(200, data, ctype, {"Content-Disposition": f'attachment; filename="{name}"'} if name else None)

        def _map(self, path: str) -> None:
            """Pass a request for the live map through to the monitor on this computer, and its answer back.

            The monitor listens on 127.0.0.1 only. Going through here, a phone reaches it with the same sign-in and
            encryption as the page, and the page can show it from its own address. The live stream (`events`) is
            copied as it arrives, chunk by chunk, until either side closes.
            """
            import http.client
            up = http.client.HTTPConnection("127.0.0.1", ws.monitor_port, timeout=30)
            try:
                up.request("GET", path or "/")
                r = up.getresponse()
            except OSError:
                up.close()
                return self._send(502, b"the live map is not running", "text/plain")
            try:
                self.send_response(r.status)
                for k in ("Content-Type", "Content-Length", "Cache-Control"):
                    if (v := r.getheader(k)) is not None:
                        self.send_header(k, v)
                self.send_header("X-Frame-Options", "SAMEORIGIN")   # shown in the page's own frame, nowhere else
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                while chunk := r.read1(65536):
                    self.wfile.write(chunk)
                    self.wfile.flush()
            except OSError:                          # the phone went away, or the monitor stopped
                pass
            finally:
                up.close()

        def do_GET(self) -> None:
            """The page, the state, the live map, a schedule file, or the picture of the last simulation."""
            url = urlsplit(self.path)
            # Pages a device may open before it is paired: the pairing page, and what lets it be an app.
            if self.remote and url.path == "/pair":
                return self._send(200, rm.PAIR_PAGE.encode(), "text/html; charset=utf-8")
            if url.path == "/manifest.json":
                return self._send(200, rm.MANIFEST, "application/manifest+json")
            if url.path == "/icon.svg":
                return self._send(200, rm.ICON, "image/svg+xml")
            who = self.allowed()
            if who is None:
                if self.remote and url.path == "/":
                    return self._send(403, rm.NOT_PAIRED_PAGE.encode(), "text/html; charset=utf-8")
                return self._send(403, b"forbidden", "text/plain")
            if url.path == "/":
                return self._send(200, page, "text/html; charset=utf-8")
            if url.path == "/api/state":
                after = int((parse_qs(url.query).get("after") or ["0"])[0] or 0)
                st = ws.state(after)
                st["you"] = who
                return self._json(st)
            if url.path == "/map":
                return self._send(301, b"", "text/plain", {"Location": "/map/"})
            if url.path.startswith("/map/"):
                return self._map(url.path[len("/map"):])
            if url.path.startswith("/files/") and ws.site:
                # A schedule file of the chosen site, and nothing else: the name must be one the site has.
                rel = url.path[len("/files/"):]
                if rel in ws.schedule_files(ws.site):
                    kind = {"xml": "application/xml", "json": "application/json", "pdf": "application/pdf",
                            "csv": "text/csv", "ics": "text/calendar"}.get(rel.rsplit(".", 1)[-1],
                                                                          "application/octet-stream")
                    return self._file(os.path.join(ws.folder(ws.site), rel), kind, os.path.basename(rel))
            if url.path == "/simulation.png" and ws.sim.get("plot"):
                return self._file(os.path.join(ws.folder(ws.sim["site"]), "simulation.png"), "image/png")
            self._send(404, b"not found", "text/plain")

        def _pair(self, body: bytes) -> None:
            """`POST /api/pair` from the pairing page: redeem the code, give the device its session cookie."""
            addr = self.client_address[0]
            if devices is None or limiter.blocked(addr):
                return self._json({"error": "too many tries; wait a minute"}, 429)
            with contextlib.suppress(ValueError, AttributeError):
                secret = devices.redeem(json.loads(body).get("code"),
                                        rm.device_name(self.headers.get("User-Agent", "")))
                if secret:
                    return self._json({"ok": True}, headers={"Set-Cookie": rm.session_cookie(secret)})
            limiter.fail(addr)
            self._json({"error": "this code is used up or has expired"}, 403)

        def do_POST(self) -> None:
            """An action. Each needs the token written into the page (which only those allowed to see the page
            have) and, from a phone, its session; errors come back as `{"error": ...}` with status 400."""
            url = urlsplit(self.path)
            said = (self.headers.get("Content-Length") or "0").strip()
            if not (said.isascii() and said.isdigit() and len(said) < 20):
                # Before anything is read, and before anybody is asked who they are: a length of -1 was read as "until
                # it ends", and whoever could reach the port could fill this computer's memory, the page's e-stop
                # with it.
                self.close_connection = True
                return self._json({"error": "a request has to say how long it is"}, 400)
            length = int(said)
            if length > MAX_FILE:
                self.close_connection = True
                return self._json({"error": f"files over {MAX_FILE // 2 ** 20} MB are not taken"}, 413)
            if self.remote and url.path == "/api/pair":
                return self._pair(self.rfile.read(min(length, 4096)))
            who = self.allowed()
            if who is None or not secrets.compare_digest(self.headers.get("X-dirtlathe-Token", ""), token):
                # Read (and drop) a small body before refusing: a server that closes with data unread resets the
                # connection, and the browser then shows a network error instead of the refusal. A large body from
                # someone not let in is not read at all.
                self.rfile.read(min(length, 65536))
                self.close_connection = True
                return self._send(403, b"forbidden", "text/plain")
            body = self.rfile.read(length)
            try:
                if url.path == "/api/upload":
                    q = parse_qs(url.query)
                    into = q["site"][0] if q.get("site") else None
                    return self._json({"site": ws.add(q["name"][0], body, into)})
                a = json.loads(body or b"{}")
                site = str(a.get("site") or ws.site or "")
                if url.path == "/api/pair-code":
                    # Only someone at this computer hands out pairing codes: a phone cannot invite another.
                    if who != "here" or remote is None or devices is None:
                        return self._send(403, b"forbidden", "text/plain")
                    code = devices.new_code()
                    link = f"{remote['url']}/pair#{code}"
                    return self._json({"link": link, "svg": rm.qr(link)[0], "minutes": rm.PAIR_TTL_S // 60})
                if url.path == "/api/unpair":
                    if devices is None or not devices.remove(str(a.get("id"))):
                        raise ValueError("no such device")
                elif url.path == "/api/select":
                    ws.folder(site)
                    ws.site = site
                elif url.path == "/api/plan":
                    ws.plan(site, a["design"])
                elif url.path == "/api/simulate":
                    ws.simulate(site)
                elif url.path == "/api/start":
                    ws.start(site, a.get("mode", ""))
                elif url.path == "/api/stop":
                    ws.stop()
                elif url.path == "/api/estop":
                    ws.command(site, ["estop", *(["--release"] if a.get("release") else [])])
                elif url.path == "/api/resume":
                    ws.command(site, ["resume"])
                elif url.path == "/api/delay":
                    ws.command(site, ["delay", str(a["cause"]), "--note", str(a.get("note") or "")[:200]])
                elif url.path == "/api/obstacle":
                    # A find: the work stops only if no machine can move it (see dirtlathe.obstacle).
                    out = ws.command(site, ["obstacle", str(a["kind"]), "--note", str(a.get("note") or "")[:200],
                                            *(["--size", str(a["size"])] if a.get("size") else []),
                                            *(["--cannot-move"] if a.get("cannotMove") else [])])
                    return self._json({"ok": True, "verdict": out})
                elif url.path == "/api/schedule":
                    ws.plan_schedule(site)
                elif url.path == "/api/deliver":
                    ws.command(site, ["deliver", str(a["stockpile"]), str(float(a["volume"])),
                                      "--unit", str(a.get("unit") or "yd3"),
                                      *(["--loose"] if a.get("loose") else []),
                                      *(["--total"] if a.get("total") else [])])
                else:
                    return self._send(404, b"not found", "text/plain")
                self._json({"ok": True})
            except (ValueError, KeyError, TypeError, OSError, zipfile.BadZipFile, subprocess.TimeoutExpired) as e:
                self._json({"error": str(e) or type(e).__name__}, 400)

    local = CappedServer(("127.0.0.1", port), Handler)
    servers: list[CappedServer] = [local]
    if remote is not None:
        far = rm.TLSServer((remote["host"], remote["port"]), Handler, rm.tls_context(remote["cert"], remote["key"]))
        far.remote = True                                            # type: ignore[attr-defined]
        servers.append(far)
        ws.remote = {"url": remote["url"], "fingerprint": remote["fingerprint"], "devices": devices}
    return servers, token


def remote_setup(root: str, port: int, address: str | None = None, host: str = "0.0.0.0",
                 cert: str | None = None, key: str | None = None) -> dict[str, Any]:
    """Everything the remote listener needs, made or loaded from `<root>/.remote/`: its certificate (made here
    unless `cert` and `key` are given), the paired devices, and the address phones will use (`address`, or this
    computer's first address on the site network)."""
    from . import remote as rm
    folder = os.path.join(root, ".remote")
    os.makedirs(folder, mode=0o700, exist_ok=True)
    names = [address] if address else rm.lan_addresses()
    if cert and key:
        fp = rm.fingerprint(cert)
    else:
        cert, key, fp = rm.certificate(folder, names or ["localhost"])
    where = names[0] if names else "localhost"
    return {"host": host, "port": port, "cert": cert, "key": key, "fingerprint": fp,
            "url": f"https://{where}:{port}", "devices": rm.Devices(os.path.join(folder, "devices.json"))}


@contextlib.contextmanager
def serving(root: str, broker: str, port: int = 8090, monitor_port: int = 8091,
            remote: dict[str, Any] | None = None) -> Iterator[tuple[str, Workspace]]:
    """Serve the page until the block ends, then stop the servers and every child of a run. Yields this computer's
    address for the page and the workspace."""
    ws = Workspace(root, broker, monitor_port)
    servers, _ = make_server(ws, port, remote)
    for srv in servers:
        threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        yield f"http://127.0.0.1:{servers[0].server_port}/", ws
    finally:
        for srv in servers:
            srv.shutdown()
            srv.server_close()
        ws.stop()


def run_ui(root: str, broker: str, port: int, monitor_port: int, open_browser: bool,
           remote_port: int | None = None, address: str | None = None, cert: str | None = None,
           key: str | None = None) -> None:
    """`dirtlathe ui`: serve the page until stopped (Ctrl-C or SIGTERM). With `remote_port`, paired phones and
    other devices may use it too, over HTTPS on that port."""
    root = os.path.abspath(os.path.expanduser(root))
    remote = remote_setup(root, remote_port, address, cert=cert, key=key) if remote_port else None
    with serving(root, broker, port, monitor_port, remote) as (url, ws):
        print(f"dirtlathe ui: {url}  (sites in {ws.root}; Ctrl-C to stop)", flush=True)
        if remote is not None:
            # A first pairing code right away, for a site computer with no screen of its own; more come from the
            # page's "Pair a phone" button.
            from .remote import PAIR_TTL_S, qr
            link = f"{remote['url']}/pair#{remote['devices'].new_code()}"
            print(f"phones and other devices: {remote['url']}/\n"
                  f"certificate fingerprint, for the phone's warning the first time: {remote['fingerprint']}\n"
                  f"to pair a phone in the next {PAIR_TTL_S // 60} minutes, scan this with its camera "
                  f"(or open the link on it):", flush=True)
            print(qr(link)[1] or "", link, sep="", flush=True)
        if open_browser:
            import webbrowser
            with contextlib.suppress(Exception):
                webbrowser.open(url)
        with contextlib.suppress(KeyboardInterrupt):
            while True:
                time.sleep(3600)
