"""`dirtlathe simulate-site`: start a simulated site as separate processes.

One process each for the world (true ground, physics, site sensors, clock),
the probe, and every machine. They talk over MQTT exactly as hardware would;
only the world-physics topics under `sim/` are simulation-specific.
"""
from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import time

import numpy as np

from .. import wire
from .bus import Bus


def tidy(broker: str, model) -> None:
    """Remove what an earlier run left with the broker. An e-stop left pressed is released with a message that says so:
    an empty one would clear it too, but whoever is listening (a dashboard left open) takes an e-stop message that says
    nothing as a press."""
    site = model.site["name"]
    estop = wire.topic(site, None, "estop")
    cleaner = Bus(broker, f"dirtlathe-site-launcher-{site}").start([estop])
    try:
        for t in [f"dirtlathe/v0/{site}/status", f"sim/{site}/world/truth", f"sim/{site}/clock", f"sim/{site}/faults",
                  *(f"dirtlathe/v0/{site}/{n}/connection" for n in model.machines)]:
            cleaner.clear(t)
        time.sleep(0.3)
        if any(msg.get("pressed") is not False for _, msg in cleaner.drain()):
            cleaner.pub(estop, wire.estop(site, 0, False, "a new simulated site", ts=time.time()), qos=1, retain=True,
                        wait=5.0)
    finally:
        cleaner.stop()


def launch(path: str, broker: str, speed: float, faults_path: str | None, model, until_done: bool = True,
           timeout_min: float = 48 * 60, quiet: bool = False, physics: bool = False,
           soil_table: str | None = None) -> dict:
    """Start the simulated site, wait for the job to end, and return the true result.

    `speed` is how many times faster than real time the site runs. `faults_path` is a JSON fault script (see
    world.DEFAULT_FAULTS). The site ends when the controller reports every task done (`until_done`), when the world
    exits, or after `timeout_min` site minutes. Returns the world's final truth report and each process's exit
    code.
    """
    site = model.site["name"]
    tidy(broker, model)
    base = [sys.executable, "-m", "dirtlathe.cli", "_role", path, "--broker", broker]
    out = subprocess.DEVNULL if quiet else None
    procs: list[subprocess.Popen] = []
    bus: Bus | None = None
    truth: dict = {}
    try:                                             # whatever fails from here, no child is left running
        world = subprocess.Popen([*base, "--role", "world", "--speed", str(speed)]
                                 + (["--faults", faults_path] if faults_path else [])
                                 + (["--soil-table", soil_table] if soil_table else []), stdout=out)
        procs.append(world)
        time.sleep(1.0)                              # the world publishes the clock first
        procs.append(subprocess.Popen([*base, "--role", "probe"], stdout=out))
        for i, n in enumerate(model.machines):
            procs.append(subprocess.Popen([*base, "--role", "machine", "--name", n, "--index", str(i)]
                                          + (["--physics"] if physics else []), stdout=out))
        bus = Bus(broker, f"dirtlathe-site-launcher-{site}").start(
            [f"dirtlathe/v0/{site}/status", f"sim/{site}/world/truth"])
        t_end = time.time() + timeout_min * 60 / speed
        # Watch the controller's status and the world's truth until the job ends. The timeout is in site minutes,
        # turned into wall seconds by the speed (a 48-hour job at 600x is under five minutes of waiting).
        while time.time() < t_end:
            for topic, msg in bus.drain(0.5):
                if topic.endswith("/truth"):
                    truth = msg                  # keep the latest; the final one comes after `end`
                elif until_done and msg.get("done"):
                    time.sleep(1.0)              # let the last pass's state reach the world before stopping it
                    bus.pub(f"sim/{site}/end", {"why": "controller reports all tasks done"}, qos=1)
                    t_end = 0
            if world.poll() is not None:
                break
        # Every role ends on `sim/<site>/end` by itself (cleanly, closing its connection); only one that does not
        # within ten seconds is sent SIGTERM.
        bus.pub(f"sim/{site}/end", {"why": "launcher stopping"}, qos=1)
        for p in procs:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                p.send_signal(signal.SIGTERM)
        for topic, msg in bus.drain(2.0):        # the world's final word: the truth with `final: true`
            if topic.endswith("/truth"):
                truth = msg
        _reap(procs)
        return {"truth": truth, "exit_codes": {name: p.returncode for name, p in
                                               zip(["world", "probe", *model.machines], procs, strict=True)}}
    finally:
        _reap(procs, force=True)
        if bus is not None:
            bus.stop()


def _reap(procs: list[subprocess.Popen], force: bool = False) -> None:
    """Wait for every child (no zombies); SIGTERM, then SIGKILL, for any that will not end."""
    for p in procs:
        if p.poll() is None and force:
            p.terminate()
        try:
            p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()


def role(path: str, model, a) -> None:
    """Run one process of the simulated site: the world, the probe, or one machine (`a` holds the command-line
    options).
    """
    from .machine import run_machine
    from .probe import run_probe
    from .world import DEFAULT_FAULTS, run_world
    base = os.path.dirname(os.path.abspath(path))
    if a.role == "world":
        faults = DEFAULT_FAULTS
        if a.faults:
            with open(a.faults, encoding="utf-8") as f:
                faults = json.load(f)
        compaction = None
        if getattr(a, "soil_table", None):
            from .chrono_soil import load_tables
            compaction = load_tables(a.soil_table)
        run_world(model, base, a.broker, a.speed, faults, compaction=compaction)
    elif a.role == "probe":
        run_probe(model, base, a.broker)
    elif a.role == "machine":
        from ..grid import SiteGrid
        g = SiteGrid(model, base)
        ground = None
        if a.physics:                                   # the machine's own copy of the ground, as surveyed
            _, z = g.design_and_existing()
            # The ground must reach every stockpile and parking spot, with room to turn: extend the
            # grid's edge heights outward to cover them plus 30 m.
            pts = [(g.x0, g.y0), (g.x1, g.y1), (g.x0, g.y0 - 10 * g.cell)]
            pts += [tuple(p) for sp in model.stockpiles.values() for p in (sp.get("area") or {}).get("polygon", [])]
            arr = np.array(pts, float)
            margin = 30.0 / g.u
            lo = np.ceil(np.maximum([g.x0, g.y0] - arr.min(0) + margin, 0) / g.cell).astype(int)
            hi = np.ceil(np.maximum(arr.max(0) - [g.x0 + g.nx * g.cell, g.y0 + g.ny * g.cell] + margin, 0)
                         / g.cell).astype(int)
            zp = np.pad(z, ((lo[1], hi[1]), (lo[0], hi[0])), mode="edge")
            ground = (zp, g.x0 - lo[0] * g.cell, g.y0 - lo[1] * g.cell, g.cell)
        # Machines start in a row just south of the site, six cells apart.
        park = (g.x0 + (a.index + 1) * 6 * g.cell, g.y0 - 10 * g.cell)
        run_machine(model, a.name, a.broker, park, ground)
