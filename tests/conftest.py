"""Shared test setup: the example program, a private MQTT broker, and the leak check.

Run the tests with `python -m pytest tests/`. Tests that need a program that is not
installed (Mosquitto, ArduPilot, ROS 2, Project Chrono, RTKLIB) skip themselves and
say what they need.
"""
import atexit
import contextlib
import functools
import gc
import itertools
import json
import os
import re
import shutil
import socket
import subprocess
import tempfile
import threading
import time

import pytest

from dirtlathe.checker import check, has_errors
from dirtlathe.parser import parse

# Every command the tests run records its session (dirtlathe/session.py), as it would on a site, in a folder of this
# run's own: never in the home folder of whoever runs them. Child processes inherit it.
os.environ["DIRTLATHE_SESSIONS"] = tempfile.mkdtemp(prefix="dirtlathe-sessions-")
atexit.register(shutil.rmtree, os.environ["DIRTLATHE_SESSIONS"], ignore_errors=True)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EXAMPLES = os.path.join(ROOT, "examples")
EXAMPLE = os.path.join(EXAMPLES, "pad_north.dirt")

# The smallest complete dirtlathe program. Tests change one thing in it and look at what the checker says.
MINI = """dirtlathe 0.0.1
site s { crs "LOCAL:ft"; units ft; design "d.xml" }
probe p { kind uav; rate 10 min; accuracy 0.1 ft }
machine d1 { class dozer; blade 10 ft }
zone A { role cut; area rect (0, 0) (10, 10) }
task t { op cut; zone A; by class dozer; spoil -> A; until residual(A) < 0.2 ft }
"""


def read(path: str) -> str:
    """A text file's contents."""
    with open(path, encoding="utf-8") as f:
        return f.read()


def errors(src: str) -> list[str]:
    """The checker's error messages for a dirtlathe program given as text."""
    _, diags = check(parse(src))
    return [d.msg for d in diags if d.level == "error"]


@pytest.fixture(scope="session")
def example_src() -> str:
    """The text of the example program, `examples/pad_north.dirt`."""
    return read(EXAMPLE)


@pytest.fixture(scope="session")
def example_model(example_src):
    """The example program, parsed and checked. Tests must not change it: it is shared by the whole run."""
    model, diags = check(parse(example_src))
    assert not has_errors(diags), [d.msg for d in diags]
    return model


MOSQUITTO = shutil.which("mosquitto") or ("/usr/sbin/mosquitto" if os.path.exists("/usr/sbin/mosquitto") else None)


@functools.cache
def _wire_validator(kind: str):
    """A validator for one message kind of the published dirtlathe Wire JSON Schema (read once per kind)."""
    jsonschema = pytest.importorskip("jsonschema")
    with open(os.path.join(ROOT, "schemas", "wire", "dirtlathe-wire-0.0.1.schema.json"), encoding="utf-8") as f:
        defs = json.load(f)["$defs"]
    assert kind in defs, f"the Wire schema does not define {kind!r}"
    return jsonschema.Draft202012Validator({"$defs": defs, "$ref": f"#/$defs/{kind}"})


def wire_valid(kind: str, payload: dict) -> None:
    """Check a message against one definition in the published dirtlathe Wire JSON Schema; raises if it does not fit."""
    _wire_validator(kind).validate(payload)


_ports = itertools.count(20_000 + os.getpid() * 499 % 11_000)    # runs started side by side begin far apart


def free_port() -> int:
    """A port that is free for TCP and for UDP, and stays free until it is used. Every test gets its ports here.

    The ones the system hands out by itself (from 32768 up on Linux) are no good for that: the next socket opened
    without a number, a broker connection for one, can be given the same one before the test's own server has it. So
    these are taken from below, and none twice."""
    for port in _ports:
        with socket.socket() as tcp, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            try:
                tcp.bind(("127.0.0.1", port))
                udp.bind(("127.0.0.1", port))
            except OSError:
                continue
        return port
    raise AssertionError("no free port")


@pytest.fixture
def mqtt_broker():
    """A private MQTT broker on a free port; yields 'host:port'. Mosquitto where it is installed; otherwise the
    stand-in (`minibroker.py`), so that a safety test never skips for want of a broker."""
    if MOSQUITTO is None:
        from minibroker import MiniBroker
        with MiniBroker() as mini:
            yield mini.address
        return
    port = free_port()
    proc = subprocess.Popen([MOSQUITTO, "-p", str(port)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for _ in range(50):
        with socket.socket() as s:
            if s.connect_ex(("127.0.0.1", port)) == 0:
                break
        time.sleep(0.05)
    yield f"127.0.0.1:{port}"
    proc.terminate()
    proc.wait(5)


# -- leak check: every test must leave no thread, child process or open file behind ------------------------
# Read-only library data that a library opens once and keeps for the life of the process is not a leak.
CACHES = re.compile(r"(proj\.db|\.(ttf|otf|ttc))$")


def _resources() -> tuple[dict, dict, dict]:
    """What this process holds right now: open files (by descriptor), child processes and live threads."""
    fds = {}
    if os.path.isdir("/proc/self/fd"):
        for f in os.listdir("/proc/self/fd"):
            with contextlib.suppress(OSError):
                fds[f] = os.readlink(f"/proc/self/fd/{f}")
    out = subprocess.run(["ps", "-o", "pid=,args=", "--ppid", str(os.getpid())], capture_output=True, text=True,
                         check=False).stdout
    kids = {ln.split()[0]: ln.strip()[:100] for ln in out.splitlines() if ln.strip() and "ps -o" not in ln}
    threads = {t.ident: t.name for t in threading.enumerate() if t.is_alive()}
    return fds, kids, threads


def _new(before: tuple, after: tuple) -> list[str]:
    """What is held `after` that was not held `before`, as lines for the failure message."""
    fds = sorted({v for k, v in after[0].items() if k not in before[0] and not CACHES.search(v)})
    kids = sorted(v for k, v in after[1].items() if k not in before[1])
    threads = sorted(v for k, v in after[2].items() if k not in before[2])
    return [f"{what}: {items}" for what, items in (("files", fds), ("processes", kids), ("threads", threads))
            if items]


@pytest.fixture(autouse=True)
def no_leaks(request):
    """Runs around every test: fail it if it leaves a thread, a child process or an open file behind.

    Earthmoving controllers run for days, so a leak per order is a fault, not a nuisance. Set DIRTLATHE_LEAKCHECK=0 to
    switch the check off (for example under a debugger, which opens files of its own).
    """
    if os.environ.get("DIRTLATHE_LEAKCHECK", "1") == "0":
        yield
        return
    gc.collect()
    before = _resources()
    yield
    for _ in range(20):                       # shutdown threads and child processes may take a moment
        gc.collect()
        left = _new(before, _resources())
        if not left:
            return
        time.sleep(0.1)
    pytest.fail(f"{request.node.nodeid} left resources behind: " + "; ".join(left), pytrace=False)
