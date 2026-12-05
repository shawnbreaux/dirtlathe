"""A simulated lidar probe (mast or tethered drone): scans the true ground on its rate and adds noise.

Accuracy in the program is read as a 2-sigma bound, as in the reference simulator.
Scripted outages stop it publishing, which is what makes the controller's
stale-data hold fire.

The probe never sees the true ground itself. It asks the world process for a scan (as a real drone would fly a
survey), and the world answers with the ground as it is at that moment. Keeping the truth in one process is what
lets the test report score the job against ground the controller never saw.
"""
from __future__ import annotations

import time

import numpy as np

from .. import wire
from ..checker import Model
from ..grid import SiteGrid
from .bus import Bus, tolerant, wait_clock


def run_probe(model: Model, base_dir: str, broker: str, seed: int = 11) -> None:
    """Run the simulated probe until the site ends.

    On its survey interval it asks the world for the true ground (`sim/<site>/world/scan`), adds measurement noise
    and publishes the result as a dirtlathe Wire terrain message, stamped with the time the world took the scan. `seed`
    fixes the noise.
    """
    site = model.site["name"]
    name, p = next(iter(model.probes.items()))
    g = SiteGrid(model, base_dir)
    sigma = p["accuracy"].to(g.unit) / 2          # "±0.05 ft" in the program is two standard deviations
    rate = p["rate"].to("min")                     # site minutes between surveys
    rng = np.random.default_rng(seed)              # seeded: the same run makes the same noise, so tests repeat
    bus = Bus(broker, f"dirtlathe-probe-{site}-{name}").start(
        [f"sim/{site}/clock", f"sim/{site}/faults", f"sim/{site}/world/scan/{name}", f"sim/{site}/end"])
    clock = wait_clock(bus, site)
    while clock.minutes() < 0:                     # the world publishes its clock a little before minute 0
        time.sleep(0.01)
    faults: dict = {}                              # the fault script: when the probe is "out" (see runtime/site.py)
    seq, last = 0, -1e9                            # message counter; site minute of the last survey asked for
    while True:
        t = clock.minutes()
        # Wait up to 50 ms for messages. This one wait is the loop's whole pacing: no extra sleep, so the probe
        # wakes 20 times a second at most and costs almost nothing while it waits.
        for topic, msg in bus.drain(0.05):
            with tolerant(topic):
                if topic == f"sim/{site}/end":
                    bus.stop()
                    return
                if topic == f"sim/{site}/faults":
                    faults = msg
                elif topic.startswith(f"sim/{site}/world/scan/"):
                    # The world's answer: the true ground. Add each cell's measurement error and publish it as the
                    # site's terrain, stamped with when the scan was taken (not when it is sent).
                    z = wire.decode_heights(msg["data"], tuple(msg["shape"])).astype(float)
                    z = z + rng.normal(0, sigma, z.shape)
                    seq += 1
                    bus.pub(wire.topic(site, None, "terrain"),
                            wire.terrain(site, name, seq, (g.x0, g.y0), g.cell, g.shape, data=wire.encode_heights(z),
                                         sigma=sigma, ts=clock.ts(msg["t"])), qos=1)
        out = any(f["from"] <= t < f["to"] for f in faults.get("probe_outage", []))
        if not out and t - last >= rate:           # time for a survey, and not in a scripted outage
            last = t
            bus.pub(f"sim/{site}/world/scan", {"probe": name}, qos=1)
