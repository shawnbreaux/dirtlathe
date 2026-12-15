"""Simulated faults found by the safety review: each test fails on the code as it was before the review."""
import itertools
import time

import pytest
from conftest import EXAMPLE, EXAMPLES

from dirtlathe import wire
from dirtlathe.cli import load

pytest.importorskip("paho.mqtt")
from dirtlathe.runtime import controller as rc
from dirtlathe.runtime import machine as rm


def machine() -> rm.MachineSim:
    """The example's first machine, with no broker: only its safety logic is used."""
    m = load(EXAMPLE)
    return rm.MachineSim(m, next(iter(m.machines)), "localhost:1", (0.0, 0.0))


def act(action: str, rule: str | None = None) -> dict:
    """An instant action from a person, or from a rule of the program."""
    return wire.instant_action("s", "dz1", 1, action, rule or "operator", auto=rule is not None)


def test_a_rule_that_clears_never_undoes_a_persons_stop():
    """People walk away, the rule clears and sends its resume: an e-stop's latch, a stop someone ordered and
    another rule's stop all stay. Only a person's resume ends them."""
    ms = machine()
    ms.control("instantAction", act("stop", "people"))
    ms.control("instantAction", act("stop", "rain"))
    ms.control("instantAction", act("resume", "people"))
    assert ms.safety_state()[0] == "stopped"                       # the other rule still holds it
    ms.control("instantAction", act("resume", "rain"))
    assert ms.safety_state()[0] == "ok"
    ms.control("estop", {"pressed": True})
    ms.control("estop", {"pressed": False})
    ms.control("instantAction", act("resume", "people"))
    assert ms.safety_state()[1][0]["code"] == "estopReset"
    ms.control("instantAction", act("resume"))
    assert ms.safety_state()[0] == "ok"
    ms.control("instantAction", act("stop"))
    ms.control("instantAction", act("resume", "people"))
    assert ms.safety_state()[0] == "stopped"


def test_a_clock_set_back_does_not_hide_a_lost_controller(monkeypatch):
    """The computer's clock is set back an hour while the controller is silent: the machine still stops."""
    ms = machine()
    now = time.time()
    monkeypatch.setattr(rm.time, "time", lambda: now - 3600)
    ms.last_hb -= rm.HEARTBEAT_TIMEOUT_S + 0.1
    assert ms.safety_state()[1][0]["code"] == "heartbeatLost"


def test_the_real_time_controller_beats_twice_a_second(monkeypatch):
    """On a real site (no simulated clock) the controller used to sleep 15 s between heartbeats and rule checks."""
    beats = []

    class Wire:
        """A bus that notes when heartbeats go out and delivers nothing."""
        def start(self, *a):
            """Connect."""
            return self

        def drain(self, *a):
            """No messages."""
            return []

        def pub(self, topic, msg, **k):
            """Note the heartbeats."""
            if msg.get("command") == "heartbeat":
                beats.append(time.monotonic())

        def stop(self):
            """Disconnect."""
    monkeypatch.setattr(rc, "Bus", lambda *a, **k: Wire())
    rc.run_controller(load(EXAMPLE), EXAMPLES, "x", max_minutes=3 / 60, wait_for_clock=False)
    assert len(beats) >= 4 and max(b - a for a, b in itertools.pairwise(beats)) < 1.0
