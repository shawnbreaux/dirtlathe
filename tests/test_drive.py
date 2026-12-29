"""`dirtlathe drive`: the first movement of a machine, against the stand-in vehicle behind the real bridge."""
import threading
import time

import pytest

pytest.importorskip("paho.mqtt")
from dirtlathe import wire
from dirtlathe.checker import check
from dirtlathe.drive import drive
from dirtlathe.geo import Frame
from dirtlathe.parser import parse
from dirtlathe.runtime.bus import Bus

SITE = """dirtlathe 0.0.2
site yard { crs "LOCAL:ft"; units ft; design "d.xml"; boundary rect (0, 0) (200, 100); grid 2 ft }
probe p { kind static; sensor lidar; rate 5 s; accuracy 0.05 ft }
machine dz1 { class dozer; blade 4 ft; max_speed 1 mph }
zone pad { role cut; area rect (0, 0) (200, 100); tolerance ±0.1 ft }
task t { op cut; zone pad; by dz1; until in_tolerance(pad) }
"""


def until(pred, timeout: float = 15.0) -> bool:
    """Wait for something to become true."""
    end = time.time() + timeout
    while time.time() < end and not pred():
        time.sleep(0.02)
    return bool(pred())


def test_the_first_movement(mqtt_broker):
    """The machine waits for a person's resume, then drives ten feet at 1 mph at most and is there. Stopped on the way,
    it goes on only after a resume. A point outside the fence is refused and it stays where it is. When a drive
    ends the machine is left stopped, so the next one waits for a person again."""
    pytest.importorskip("pymavlink")
    from conftest import free_port
    from test_safety import FakeRover

    from dirtlathe.runtime.mavlink import run_mavlink
    model, _ = check(parse(SITE))
    frame = Frame(0.3048, 0.0, 34.4459, -85.7197)
    at = frame.local_to_wgs84(50.0, 50.0)
    port = free_port()
    rover = FakeRover(port, float(at[0]), float(at[1]))
    rover.origin, rover.speed = True, 0.44
    rover.start()
    bridge = threading.Thread(target=run_mavlink, args=(model, "dz1", mqtt_broker, f"udpin:127.0.0.1:{port}", frame, 6,
                                                       False, 90), daemon=True)
    bridge.start()
    person = Bus(mqtt_broker, "person").start([])

    def say_to_it(action: str) -> None:
        """What a person sends."""
        person.pub(wire.topic("yard", "dz1", "instantAction"),
                   wire.instant_action("yard", "dz1", 1, action, "test", ts=time.time()), qos=1)

    def x() -> float:
        """How far east it is, site feet."""
        return float(frame.wgs84_to_local(rover.lat, rover.lon)[0])

    def start(to, max_s: float):
        """`drive` in a thread, once it waits for a resume: (the thread, what it said, what it returned)."""
        said, out = [], []
        t = threading.Thread(target=lambda: out.append(drive(model, "dz1", mqtt_broker, to, max_s=max_s,
                                                             say=said.append)), daemon=True)
        t.start()
        assert until(lambda: any("AT ONCE" in s for s in said)), said
        return t, said, out
    try:
        t, said, out = start((60.0, 50.0), 60.0)
        time.sleep(1.5)
        assert x() == pytest.approx(50.0, abs=0.05) and not rover.armed         # nobody has said go
        with pytest.raises(ValueError, match="a controller is running"):
            drive(model, "dz1", mqtt_broker, (60.0, 50.0))
        end = time.time() + 15
        while not rover.armed and time.time() < end:                            # given while a stop still holds, again
            say_to_it("resume")
            time.sleep(0.5)
        assert until(lambda: x() > 53.0), said
        assert [i.param2 for i in rover.items if i.command == 178] == [pytest.approx(0.447, abs=0.001)]
        say_to_it("stop")
        assert until(lambda: rover.mode == 4)
        here = x()
        time.sleep(1.5)
        assert x() == pytest.approx(here, abs=0.05) and here < 59.0
        say_to_it("resume")
        t.join(30)
        assert out == [True] and x() == pytest.approx(60.0, abs=0.2), said
        assert until(lambda: rover.mode == 4)

        before = list(rover.items)
        t, said, out = start((60.0, 190.0), 12.0)                                # beyond the fence and its margin
        while t.is_alive() and not any("ORDER IS OVER" in s for s in said):
            say_to_it("resume")
            time.sleep(0.5)
        t.join(20)
        assert out == [False] and any("ORDER IS OVER" in s for s in said), said
        assert rover.items == before and x() == pytest.approx(60.0, abs=0.2)
        with pytest.raises(ValueError, match="60 m at most"):
            drive(model, "dz1", mqtt_broker, (60.0, 400.0), max_s=20.0, say=said.append)
    finally:
        person.pub("sim/yard/end", {}, qos=1)
        bridge.join(10)
        person.stop()
        rover.running = False
        rover.join(5)
