"""What the last review before the first field test found (December 2026): the guard judges the positions a vehicle
really reported, whatever their number and quality, and a real machine goes by one controller.

The tests that name a fault fail on the code as it was before. Those that say what must not cost a machine its engine
are the other side of them."""
import math
import random
import time
import types

import pytest
from conftest import EXAMPLE, wire_valid
from test_audit import FT, program

pytest.importorskip("paho.mqtt")
from dirtlathe import cli, drive, wire
from dirtlathe.runtime import machine as rm
from dirtlathe.runtime.guard import CREEP_M, NOT_STOPPING, STOP_PROOF_S, Guard

MPH1 = 0.447                                         # m/s


class Watched:
    """A machine, its reports, and a guard that looks fifty times a second, as the bridge does: `known` is false once
    the last report is more than a second old, as `mavlink.Vehicle.position_known` says."""

    def __init__(self, hz: float = 10.0):
        """It stands at (60, 50) and reports its position `hz` times a second."""
        self.g = Guard(program(), "dz1", strict=True)
        self.hz, self.t, self.x, self.due = hz, 100.0, 60.0, 0.0
        self.seen, self.at = (60.0, 50.0, 0.0), 100.0
        self.said: list[str] = []                    # what the guard found, each once
        self.sends = True

    def run(self, seconds: float, speed=0.0, go: bool = False, fixed=lambda t: True, off=lambda t: 0.0) -> float | None:
        """Let it move at `speed` m/s (a number, or a function of the time in this run): after how long the engine would
        be cut, or None. `fixed`: whether it has an RTK fix then; `off`: how far off its position is then, metres."""
        t0 = self.t
        for _ in range(round(seconds * 50)):
            t = self.t - t0
            self.x += (speed(t) if callable(speed) else speed) * 0.02 / FT
            if self.sends and self.t >= self.due - 1e-9:
                self.seen, self.at, self.due = (self.x + off(t) / FT, 50.0, 0.0), self.t, self.t + 1 / self.hz
            why = self.g.look(self.seen, go, trusted=fixed(t), known=self.t - self.at <= 1.0, now=self.t, at=self.at)
            self.t += 0.02
            if why == NOT_STOPPING:
                return t
            if why is not None and why not in self.said:
                self.said.append(why)
        return None


# -- a machine that turns on the spot ------------------------------------------------------------------------------
def turned(rate_deg_s=0.0, hz: float = 10.0, go: bool = False, step_deg: float = 0.0, noise_deg: float = 0.0,
           seconds: float = 8.0, drift_m_s: float = 0.0) -> float | None:
    """A machine that drove and is then told to stand (or, with `go`, drives on), with its antenna over the track that
    stands: its position does not move (or drifts at `drift_m_s`), and its heading turns at `rate_deg_s` (a number,
    or a function of the time since the stop). `step_deg`: the heading steps once by so much, 2 s after the stop.
    `noise_deg`: each report's heading is off by up to so much. After how long the engine would be cut, or None."""
    g, rnd = Guard(program(), "dz1", strict=True), random.Random(7)
    t, due, x, h, seen, at = 100.0, 0.0, 60.0, 0.0, (60.0, 50.0, 0.0), 100.0
    for _ in range(round(2.0 * 50)):                                     # it drives first, straight, at 1 mph
        x += MPH1 * 0.02 / FT
        if t >= due - 1e-9:
            seen, at, due = (x, 50.0, 0.0), t, t + 1 / hz
        assert g.look(seen, True, now=t, at=at) is None
        t += 0.02
    t0, stepped = t, False
    for _ in range(round(seconds * 50)):
        since = t - t0
        h += math.radians(rate_deg_s(since) if callable(rate_deg_s) else rate_deg_s) * 0.02
        x += drift_m_s * 0.02 / FT
        if step_deg and not stepped and since >= 2.0:
            h, stepped = h + math.radians(step_deg), True
        if t >= due - 1e-9:
            off = math.radians(rnd.uniform(-noise_deg, noise_deg))
            seen, at, due = (x, 50.0, (h + off) % (2 * math.pi)), t, t + 1 / hz
        if g.look(seen, go, now=t, at=at) == NOT_STOPPING:
            return since
        t += 0.02
    return None


@pytest.mark.parametrize("hz", [10.0, 5.0, 3.4])
@pytest.mark.parametrize("rate", [8.0, -8.0, 20.0, 60.0, -150.0])
def test_a_machine_that_turns_on_the_spot_after_a_stop_is_found_out(hz, rate):
    """One lever is stuck, and the antenna is over the track that stands: the machine turns about it, its position
    goes nowhere, and by its position alone it stood for ever with the engine running. Its heading says otherwise,
    as soon as the time it has to stop is over and the turn has been seen twice."""
    took = turned(rate, hz)
    assert took is not None and STOP_PROOF_S + 1.0 < took < STOP_PROOF_S + 2.2, took


@pytest.mark.parametrize("hz", [3.3, 3.2, 5.8, 8.3, 10.0, 5.0])
@pytest.mark.parametrize("rate", [5.0, -5.0, 5.2])
def test_a_turn_of_just_the_limit_is_found_out_at_every_rate_of_reports(hz, rate):
    """Five degrees a second is the limit, and a turn of just that counts. The means of the reports' headings were
    held against a fixed span of time; at 3.3 reports a second (and a few other rates) they lie closer together than
    that, so such a turn stayed a hair under what was asked and was never found out."""
    took = turned(rate, hz)
    assert took is not None and took < STOP_PROOF_S + 2.5, took


@pytest.mark.parametrize("hz", [10.0, 5.0, 3.4])
def test_a_machine_that_stood_and_then_turns_is_found_out(hz):
    """It stops and stands for 3 s, and then a lever creeps: found out within 3 s of the turn's beginning."""
    took = turned(lambda t: 12.0 if t > 3.0 else 0.0, hz)
    assert took is not None and 4.0 < took < 6.0, took


@pytest.mark.parametrize("hz", [10.0, 5.0, 3.4])
def test_what_is_no_turn_does_not_cut_the_engine(hz):
    """The other side. A heading that steps once (an autopilot sets it anew when a receiver's heading arrives), by a
    little or by half a circle; a heading that is a degree off with every report; a machine that swings on for a
    second as it brakes out of a turn; and one that turns because it was told to drive."""
    for step in (15.0, 90.0, 180.0, -40.0):
        assert turned(step_deg=step, hz=hz) is None, step
    assert turned(noise_deg=1.0, hz=hz, seconds=60.0) is None
    assert turned(lambda t: 40.0 * max(1.0 - t, 0.0), hz) is None        # from 40 degrees a second to rest in 1 s
    assert turned(lambda t: 50.0 if t < 1.5 else 0.0, hz) is None        # at 50 until the last moment it may
    assert turned(lambda t: 3.0, hz, step_deg=20.0) is None              # a step, and a drift under the limit
    assert turned(30.0, hz, go=True) is None


def test_a_turn_is_confirmed_by_reports_and_never_by_the_clock():
    """The heading steps once, and then the reports pause for most of a second (not long enough to count as no
    position). The step looked like a turn; with the same report looked at again and again while the clock ran on, it
    would have been "confirmed" 0.6 s later and the engine of a standing machine cut. Only a later report confirms."""
    g = Guard(program(), "dz1", strict=True)
    t, at, h = 100.0, 100.0, 0.0
    for i in range(round(3.0 * 50)):                                     # told to stand, standing, 10 reports a second
        if i % 5 == 0:
            at = t
        assert g.look((60.0, 50.0, h), False, now=t, at=at) is None
        t += 0.02
    for i in range(round(0.6 * 50)):                                     # the heading steps a quarter turn in 0.6 s
        if i % 5 == 0:
            at, h = t, h + math.radians(15.0)
        assert g.look((60.0, 50.0, h), False, now=t, at=at) is None
        t += 0.02
    for _ in range(round(0.95 * 50)):                                    # and no report comes for 0.95 s
        assert g.look((60.0, 50.0, h), False, now=t, at=at) is None
        t += 0.02
    for i in range(round(3.0 * 50)):                                     # then they come again, and it stands
        if i % 5 == 0:
            at = t
        assert g.look((60.0, 50.0, h), False, now=t, at=at) is None
        t += 0.02
    assert g.standing


@pytest.mark.parametrize("every", [1.5, 2.0, 3.0])
def test_a_turn_is_found_out_though_the_position_drops_out_now_and_then(every):
    """The position is not known for 0.1 s every second or two while the machine turns. Each dropout gave it its
    whole time to stop again, so with dropouts closer together than that time a turn was never found out."""
    g = Guard(program(), "dz1", strict=True)
    t, at, h, cut = 100.0, 100.0, 0.0, None
    for i in range(round(12.0 * 50)):
        since = i * 0.02
        h += math.radians(20.0) * 0.02
        known = (since % every) >= 0.1
        if known and i % 5 == 0:
            at = t
        if g.look((60.0, 50.0, h % (2 * math.pi)), False, known=known, now=t, at=at) == NOT_STOPPING:
            cut = since
            break
        t += 0.02
    assert cut is not None and cut < 8.0, cut


def test_a_machine_seen_to_turn_does_not_count_as_standing():
    """Between the first sight of a turn and its confirmation the vehicle falls silent: first no new report, then no
    position that counts as known. A machine that stands keeps its engine then, so one that was last seen turning must
    not count as standing, however long nothing is heard."""
    g = Guard(program(), "dz1", strict=True)
    t, at, h = 100.0, 100.0, 0.0
    for i in range(round(2.0 * 50)):
        if i % 5 == 0:
            at = t
        assert g.look((60.0, 50.0, h), False, now=t, at=at) is None
        t += 0.02
    assert g.standing
    for i in range(round(1.5 * 50)):                                     # it begins to turn, and is seen to
        h += math.radians(30.0) * 0.02
        if i % 5 == 0:
            at = t
        assert g.look((60.0, 50.0, h), False, now=t, at=at) is None       # not yet confirmed
        t += 0.02
    assert g.turning and not g.standing
    for _ in range(round(6.0 * 50)):                                     # and then nothing more is heard
        assert g.look((60.0, 50.0, h), False, known=t - at <= 1.0, now=t, at=at) != NOT_STOPPING
        assert not g.standing
        t += 0.02


def test_a_turn_slower_than_the_limit_is_not_found_out_by_the_heading():
    """What the check does not do, so that the documents say it: 2 degrees a second is under its limit."""
    assert turned(2.0) is None


# -- a machine that is not heard from ------------------------------------------------------------------------------
@pytest.mark.parametrize("after", [-0.9, -0.5, -0.2, 0.0, 0.2, 0.45])
def test_a_machine_whose_reports_end_is_not_seen_to_stand(after):
    """A lever is jammed, and the reports end about when the machine is told to stop (`after` seconds later, or before).
    The last position was looked at again and again, with the time of each look: the machine seemed to stand, so its
    engine was left running when nothing more was heard from the vehicle. The bridge cuts it only while `standing` is
    false."""
    m = Watched()
    assert m.run(3.0 + min(after, 0.0), MPH1, go=True) is None
    m.sends = after > 0
    assert m.run(max(after, -after), MPH1, go=after < 0) is None
    m.sends = False
    assert m.run(4.0, MPH1) is None                                       # nothing to judge it by, so no verdict here
    assert not m.g.standing


def test_a_machine_that_was_seen_to_stand_keeps_its_engine_when_the_reports_end():
    """The other side: it stopped, was seen to stand for as long as is asked, and then the reports end."""
    m = Watched()
    m.run(3.0, MPH1, go=True)
    assert m.run(1.5) is None and m.g.standing
    m.sends = False
    assert m.run(4.0) is None and m.g.standing


def test_late_reports_do_not_cut_the_engine_of_a_machine_that_stops():
    """It brakes within a second. Then its reports pause for 0.9 s, with the last of them still showing it braking. That
    says nothing about the machine after it: no verdict until the next report, which shows it standing."""
    m = Watched()
    m.run(3.0, MPH1, go=True)
    assert m.run(0.7, lambda t: MPH1 * max(1 - t, 0.0)) is None
    m.sends = False
    assert m.run(0.9, lambda t: MPH1 * max(0.3 - t, 0.0)) is None and not m.g.standing
    m.sends = True
    assert m.run(3.0) is None and m.g.standing


# -- a machine that moves when it was said to stand ---------------------------------------------------------------
def moving(m: Watched, seconds: float, speed=0.0, off=lambda t: 0.0, **how) -> tuple[float, float | None]:
    """Let it move as `Watched.run` does, look by look: (for how long it was said to stand while it went at 0.1 m/s or
    more, after how long its engine would be cut or None). `speed` and `off` are given the time in these seconds."""
    wrong = 0.0
    for i in range(round(seconds * 50)):
        v = speed(i * 0.02) if callable(speed) else speed
        if m.run(0.02, v, off=lambda t, i=i: off(i * 0.02), **how) is not None:
            return wrong, i * 0.02
        wrong += 0.02 if m.g.standing and abs(v) >= 0.1 else 0.0
    return wrong, None


def restless(m: Watched, seconds: float, **how) -> float:
    """For how long a machine that does not move was said not to stand. Its engine is not to be cut."""
    said = 0.0
    for i in range(round(seconds * 50)):
        assert m.run(0.02, off=lambda t, i=i: how["off"](i * 0.02) if "off" in how else 0.0,
                     **{k: v for k, v in how.items() if k != "off"}) is None
        said += 0.0 if m.g.standing else 0.02
    return said


@pytest.mark.parametrize("hz", [10.0, 5.0, 3.0])
@pytest.mark.parametrize("back", [lambda t: MPH1 - 10 * MPH1 * (t - 0.2) if t < 0.4 else -MPH1,
                                  lambda t: -0.2, lambda t: -MPH1 if t > 0.3 else 0.0])
def test_a_machine_that_reverses_after_the_stop_is_not_seen_to_stand(hz, back):
    """Told to stop, it goes on for 0.2 s and then backwards, on a lever thrown the other way. It was back where it had
    been half a second before, which was taken for standing: for one to two and a half seconds it drove with nothing
    owed, and a vehicle that fell silent then kept its engine."""
    m = Watched(hz)
    m.run(3.0, MPH1, go=True)
    wrong, cut = moving(m, 8.0, lambda t: MPH1 if t < 0.2 else back(t))
    assert wrong == 0.0 and cut is not None


@pytest.mark.parametrize("hz", [10.0, 5.0])
@pytest.mark.parametrize("speed", [MPH1, -MPH1, 0.2, -0.2])
def test_a_machine_that_sets_off_after_it_stood_does_not_stand(hz, speed):
    """It stopped and was seen to stand. Then it sets off by itself, either way. It was said to stand until it had gone
    half a metre, and then its engine was cut: for 1.1 s at 1 mph, and for 2.5 s at 0.2 m/s. Now for as long as it takes
    to go 15 cm, and two reports. Its engine is cut when it was before."""
    m = Watched(hz)
    m.run(3.0, MPH1, go=True)
    assert m.run(2.0) is None and m.g.standing
    wrong, cut = moving(m, 8.0, speed)
    assert wrong <= 0.15 / abs(speed) + 2 / hz + 0.05
    assert cut is not None and abs(cut - CREEP_M / abs(speed)) <= 2 / hz


def test_a_machine_that_moved_and_stands_again_is_seen_to_stand():
    """The other side: it rolls a foot and comes to rest. It does not stand while it rolls, and does a second later."""
    for hz in (10.0, 5.0):
        m = Watched(hz)
        m.run(5.0)
        wrong, cut = moving(m, 1.0, 0.3)
        assert cut is None and wrong <= 0.5 + 2 / hz + 0.05 and not m.g.standing
        assert restless(m, 4.0) <= 1.2 + 1 / hz and m.g.standing


@pytest.mark.parametrize("hz", [10.0, 5.0, 3.0])
def test_noise_does_not_make_a_standing_machine_move(hz):
    """The other side: a minute and a half on the spot with an RTK fix, each position a centimetre off and wandering by
    two more, one report in ten lost. It stands all the while: a link lost at any moment leaves its engine running."""
    rng, m = random.Random(21), Watched(hz)
    m.run(2.0)
    slow, at = 0.0, 0.0

    def off(t: float) -> float:
        """A part that wanders over some twenty seconds, and a part that is new with every report."""
        nonlocal slow, at
        if m.t >= m.due - 1e-9:
            m.sends = rng.random() > 0.1
            slow = 0.995 * slow + rng.gauss(0.0, 0.002)
            at = slow + rng.gauss(0.0, 0.01)
        return at
    assert restless(m, 90.0, off=off) == 0.0


def test_a_nudge_and_a_bad_report_do_not_make_a_standing_machine_move():
    """The other side: it is pushed a hand's width (9 cm, at once or over a second), and now and then one report is 20
    to 40 cm off, which is not far enough to be taken for a leap. Neither is driving."""
    rng = random.Random(8)
    for hz in (10.0, 5.0, 3.0):
        m = Watched(hz)
        m.run(2.0)
        noise = lambda t: rng.gauss(0.0, 0.008)                           # noqa: E731
        for way in (1, -1, 1, -1):
            m.x += way * 0.09 / FT
            assert restless(m, 3.0, off=noise) == 0.0
            assert moving(m, 1.0, -way * 0.09, off=noise)[1] is None and m.g.standing
            assert restless(m, 2.0, off=noise) == 0.0
            restless(m, max(m.due - m.t, 0.0))                            # until the next report is due: the bad one
            bad = way * rng.uniform(0.2, 0.4)
            assert restless(m, 1 / hz, off=lambda t, b=bad: b) == 0.0
            assert restless(m, 2.0, off=noise) == 0.0


@pytest.mark.parametrize("hz", [10.0, 5.0])
def test_leaps_and_a_flickering_fix_do_not_make_a_standing_machine_move(hz):
    """The other side: its position leaps by metres and back, and its fix goes for a moment while the position wanders
    off by up to half a metre and comes back. It is held for the leaps, and it stands all the while."""
    rng, m = random.Random(13), Watched(hz)
    m.run(2.0)
    for _ in range(12):
        at = float(rng.randint(-3, 3))
        assert restless(m, rng.uniform(0.7, 2.0), off=lambda t, a=at: a) == 0.0
    m = Watched(hz)
    m.run(2.0)
    wander, aim = 0.0, 0.0

    def off(t: float) -> float:
        """How far the position is off, eased toward where it is going (0 with a fix) with every report."""
        nonlocal wander
        if m.t >= m.due - 1e-9:
            wander += (aim - wander) * (0.3 if hz == 10.0 else 0.5)
        return wander
    for _ in range(15):
        aim = 0.0
        assert restless(m, rng.uniform(0.3, 4.0), off=off) == 0.0
        aim = rng.uniform(-0.5, 0.5)
        assert restless(m, rng.uniform(0.1, 1.0), fixed=lambda t: False, off=off) == 0.0


def test_a_machine_that_is_towed_stands():
    """The other side: it cannot drive (disarmed, engine off) and is pulled away. Nothing is owed by it."""
    m = Watched()
    m.run(2.0)
    for _ in range(200):
        m.x += 0.5 * 0.02 / FT
        assert m.g.look((m.x, 50.0, 0.0), False, powered=False, now=m.t, at=m.t) is None and m.g.standing
        m.t += 0.02


# -- few reports, and a machine faster than its program says ----------------------------------------------------------
@pytest.mark.parametrize("hz", [10.0, 5.0, 4.0, 3.0, 2.0])
@pytest.mark.parametrize("speed", [0.15, MPH1, 1.34, 2.0, 4.0, 6.0])
def test_a_machine_that_does_not_stop_is_found_out_whatever_its_speed_and_however_few_its_reports(hz, speed):
    """Told to stop, it goes on, or runs away faster than its `max_speed` (3 mph). At 4 m/s each report was taken for a
    leap of the position, and with few of them also at 2 m/s. A leap is not held against the machine: it was said to
    stand, and never found out."""
    m = Watched(hz)
    assert m.run(3.0, 1.0, go=True) is None
    cut = m.run(6.0, speed)
    assert cut is not None and cut <= STOP_PROOF_S + 1 / hz + 0.05


@pytest.mark.parametrize("hz", [10.0, 5.0, 3.0])
@pytest.mark.parametrize("speed", [2.0, 5.0])
def test_a_machine_that_sets_off_by_itself_is_found_out_at_any_speed(hz, speed):
    """It stands, nothing asked of it, and a lever jams hard over."""
    m = Watched(hz)
    assert m.run(5.0) is None
    cut = m.run(5.0, speed)
    assert cut is not None and cut <= 4 / hz + 0.55


@pytest.mark.parametrize("hz, few", [(10.0, False), (5.0, False), (4.0, False), (2.5, True), (1.5, True)])
def test_a_vehicle_that_reports_too_seldom_is_held(hz, few):
    """Asked for ten positions a second, a vehicle on a poor link sends fewer. With fewer than three the machine is
    held, and says so; it used to drive on, with nothing said."""
    m = Watched(hz)
    assert m.run(8.0, 1.0, go=True) is None
    assert ("vehiclePositionSeldom" in m.said) is few
    m.hz, m.said = 10.0, []                                               # the link is good again
    m.run(1.5)
    m.said.clear()
    m.run(3.0)
    assert m.said == []


def test_leaps_of_the_position_do_not_cut_the_engine():
    """A standing machine's position leaps by 1 to 6 m, out and back, or twice the same way: held, engine on."""
    rng = random.Random(3)
    for hz in (10.0, 5.0, 4.0):
        m = Watched(hz)
        assert m.run(2.0) is None
        for _ in range(40):
            at = float(rng.randint(-3, 3))
            assert m.run(rng.uniform(0.7, 2.0), off=lambda t, a=at: a) is None
        assert m.said == ["vehiclePositionJump"] and m.g.standing


# -- a fix that flickers ---------------------------------------------------------------------------------------------
@pytest.mark.parametrize("creep, every, lost", [(0.2, 1.5, 0.3), (0.2, 2.0, 0.3), (0.08, 5.0, 0.3), (0.08, 2.0, 0.3),
                                                (0.2, 8.0, 6.0)])
def test_a_machine_that_creeps_while_its_fix_flickers_is_found_out(creep, every, lost):
    """It stands, and then creeps away on a lever not quite in neutral, while the receiver drops from RTK fixed to float
    for a moment every few seconds. Each time the place where it had stood was forgotten, so it crept on for ever. Now
    what it creeps while the fix is good adds up, but for the half second after the fix comes back."""
    m = Watched()
    m.run(2.0)
    judged = creep * (every - lost - 0.5) / every                         # how fast that adds up, m/s
    cut = m.run(120.0, creep, fixed=lambda t: t % every >= lost)
    assert cut is not None and cut <= CREEP_M / judged + 2 * every


def test_a_flickering_fix_does_not_cut_the_engine_of_a_machine_that_stands():
    """The other side: ten minutes on the spot. The fix goes some two hundred times, the position wanders off by up to
    half a metre meanwhile and comes back over the next moments, and it is never still to better than a centimetre."""
    rng, m = random.Random(11), Watched()
    m.run(2.0)
    wander = 0.0

    def off(t: float) -> float:
        """How far the position is off, eased toward where it is going (0 with a fix)."""
        nonlocal wander
        wander += (aim - wander) * 0.3
        return wander + rng.gauss(0.0, 0.007)
    for _ in range(200):
        aim = 0.0
        assert m.run(rng.uniform(0.3, 4.0), off=off) is None
        aim = rng.uniform(-0.5, 0.5)
        assert m.run(rng.uniform(0.1, 1.0), fixed=lambda t: False, off=off) is None


def test_stops_with_noise_and_lost_reports_do_not_cut_the_engine():
    """Two hundred ordinary stops from 1 mph, at rest 0.4 to 1.2 s after the stop, one report in ten lost and the rest a
    few millimetres off: the machine is seen to stand each time, and its engine runs on."""
    rng = random.Random(4)
    for _ in range(200):
        m, rest = Watched(rng.choice([10.0, 5.0])), rng.uniform(0.4, 1.2)
        noise = lambda t: rng.gauss(0.0, 0.004)                          # noqa: E731
        assert m.run(2.0, MPH1, go=True, off=noise) is None
        for _ in range(35):
            m.sends = rng.random() > 0.1
            since = m.t - 102.0
            assert m.run(0.1, lambda t, s=since, r=rest: MPH1 * max(1 - (s + t) / r, 0.0), off=noise) is None
        assert m.g.standing


# -- two controllers ---------------------------------------------------------------------------------------------------
class Heard:
    """A machine and the heartbeats it hears, on a clock of its own."""

    def __init__(self, monkeypatch, real: bool = True):
        """A real machine (or a simulated one), just started and resumed."""
        self.now, self.wall = 1000.0, time.time()
        clock = types.SimpleNamespace(monotonic=lambda: self.now, time=lambda: self.wall)
        monkeypatch.setattr(rm, "time", clock)
        self.ms = rm.MachineSim(program(), "dz1", "x", (0.0, 0.0), human_restart=real)

    def hear(self, seconds: float, *senders: str) -> set:
        """Heartbeats five times a second from each of `senders`; everything that stopped the machine meanwhile."""
        why = set()
        for _ in range(round(seconds * 5)):
            for s in senders:
                self.ms.control("safety", wire.safety("yard", 1, ts=self.wall, sender=s))
            for _ in range(10):                      # the bridge looks fifty times a second
                self.ms.watch(None)
                why.add(self.ms.stop_reason())
                self.now, self.wall = self.now + 0.02, self.wall + 0.02
        return why - {None}

    def resume(self) -> None:
        """A person says go on."""
        self.ms.control("safety", wire.safety("yard", 1, "resume", ts=self.wall))


def test_a_second_controller_does_not_keep_a_machine_going(monkeypatch):
    """`dirtlathe run` drives the machine while a `dirtlathe drive` is left open in another window. Their heartbeats
    looked the same: when the first died, the machine drove on by the second one's, on an order that was nobody's.
    Now the second one stops the machine as soon as it is heard, and only a person's resume starts it again."""
    m = Heard(monkeypatch)
    m.hear(1.0, "run1")
    m.resume()
    assert m.hear(2.0, "run1") == set() and m.ms.safety_state()[0] == "ok"
    assert m.hear(1.0, "run1", "drive1") == {"twoControllers"}
    m.resume()                                                            # no use while both are there
    assert m.hear(1.0, "run1", "drive1") == {"twoControllers"}
    m.hear(5.0, "drive1")                                                 # the first one dies: no help either
    assert m.ms.safety_state()[0] == "stopped" and m.ms.trip in ("twoControllers", "heartbeatLost")
    m.resume()
    assert m.hear(1.0, "drive1") == set() and m.ms.safety_state()[0] == "ok"


@pytest.mark.parametrize("gap", [0.0, 0.4, 0.85, 1.2, 3.0])
def test_a_controller_started_again_never_takes_over_a_machine_that_drives(monkeypatch, gap):
    """The controller ends and another starts, `gap` seconds later: the machine has stopped by then or stops now, and
    waits for a person. It goes by the new one afterwards."""
    m = Heard(monkeypatch)
    m.hear(1.0, "old")
    m.resume()
    assert m.hear(1.0, "old") == set()
    m.hear(gap)
    m.hear(3.0, "new")
    assert m.ms.safety_state()[0] == "stopped" and m.ms.stop_reason() is None      # nothing but the wait for a person
    m.resume()
    assert m.hear(1.0, "new") == set() and m.ms.safety_state()[0] == "ok"


def test_a_heartbeat_without_a_name_still_counts(monkeypatch):
    """A controller from before the name, or a simple one: it is one sender like any other. A simulated machine does not
    look at names at all."""
    m = Heard(monkeypatch)
    m.hear(1.0, "")
    m.resume()
    assert m.hear(2.0, "") == set() and m.hear(0.4, "", "x") == {"twoControllers"}
    assert Heard(monkeypatch, real=False).hear(2.0, "a", "b") == set()


def test_heartbeats_name_who_sent_them():
    """Each run has a name of its own, and the message is as the schema says, with it and without."""
    assert len({wire.new_sender() for _ in range(20)}) == 20
    beat = wire.safety("yard", 1, ts=time.time(), sender=wire.new_sender())
    wire_valid("safety", beat)
    wire_valid("safety", wire.safety("yard", 1, ts=time.time()))
    assert "sender" not in wire.safety("yard", 1)


def test_run_does_not_start_beside_another_controller(monkeypatch):
    """`dirtlathe drive` looked for another controller before it started; `dirtlathe run` on a real site did not."""
    monkeypatch.setattr(drive, "controller_there", lambda broker, site: True)
    a = types.SimpleNamespace(real_time=True, broker="x", file=EXAMPLE)
    with pytest.raises(ValueError, match="another controller"):
        cli.cmd_run(cli.load(EXAMPLE), a)
