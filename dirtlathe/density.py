"""Compaction as tested, not as rolled.

The controller knows where the roller has been. That is coverage, and it is what `compaction(zone)` reads by itself: the
zone's target once every loose lift has been rolled. Whether the ground came up to the density the job asks for is
found out by a person with a gauge or a sand cone (ASTM D6938, D1556), against a Proctor test of the same soil.
`dirtlathe density` reports each such test to the controller, which keeps them here.

Tests only ever hold work back, they never speed it up:

* a test below the zone's target holds `compaction(zone)` down to what was measured, so a task that waits for the
  compaction is not done, until a test **at the same spot** passes. The ground there has to be reworked first, which is
  a person's to arrange: the planner sends no roller back over ground it has already rolled;
* a zone that states `density_tests <n>` stays below its target until that many tests have passed.

A test holds for the whole zone and for all its lifts: how many tests a lift or an area needs is the job
specification's to say, and the technician's to place. The record lives in the running controller, like the count of a
stockpile: after a restart the tests that still matter have to be reported again.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

SAME_SPOT_M = 3.0          # a passing test clears the failed ones within this distance of it
SHORT_OF = 0.01            # a zone still waiting for tests reads this much under its target
MAX_TESTS = 5000           # kept per zone; a job that has more has been going for years


@dataclass
class Test:
    """One density test: the measured share of the reference density (1 is 100 %), and where, in site coordinates."""
    __test__ = False                                  # not a test case, whatever pytest makes of the name
    share: float
    at: tuple[float, float] | None = None


@dataclass
class Tests:
    """The density tests of one zone. `target` is the compaction it asks for (0 to 1), `need` how many tests have to
    pass before the zone counts as compacted (0: none is asked for), and `unit_m` the metres in a site unit."""
    target: float
    need: int = 0
    unit_m: float = 1.0
    taken: list[Test] = field(default_factory=list)

    def passes(self, share: float) -> bool:
        """Whether a result is up to the target."""
        return share >= self.target - 1e-9

    def add(self, share: float, at: tuple[float, float] | None = None) -> bool:
        """Book a test and say whether it passed. Raises ValueError for a result no soil gives, or one too many."""
        if not math.isfinite(share) or not 0.3 <= share <= 1.5:
            raise ValueError(f"{share:.4g} is not a share of the reference density (0.95 is 95 %)")
        if len(self.taken) >= MAX_TESTS:
            raise ValueError(f"more than {MAX_TESTS} tests for one zone")
        self.taken.append(Test(share, at))
        return self.passes(share)

    def strike(self) -> Test | None:
        """Take back the last test (a wrong zone, a slip of the finger). Returns it, or None if there is none."""
        return self.taken.pop() if self.taken else None

    @property
    def failing(self) -> list[Test]:
        """The failed tests no later one has made good. One without a position is made good by any later pass."""
        out: list[Test] = []
        for t in self.taken:
            if self.passes(t.share):
                out = [f for f in out if not self._clears(t, f)]
            else:
                out.append(t)
        return out

    def _clears(self, good: Test, bad: Test) -> bool:
        """Whether a passing test makes good a failed one: it was taken at the same spot."""
        if bad.at is None:
            return True
        return good.at is not None and math.dist(good.at, bad.at) * self.unit_m <= SAME_SPOT_M

    @property
    def passed(self) -> int:
        """How many tests have passed."""
        return sum(self.passes(t.share) for t in self.taken)

    def cap(self) -> float:
        """The most the zone's compaction may read, by its tests: infinite if they hold nothing back."""
        most = min((t.share for t in self.failing), default=math.inf)
        return min(most, self.target - SHORT_OF) if self.passed < self.need else most

    def summary(self) -> dict[str, float | int]:
        """For the status message and the report: percentages, and counts."""
        out: dict[str, float | int] = {"target": round(self.target * 100, 1), "tests": len(self.taken),
                                       "passed": self.passed, "failing": len(self.failing), "need": self.need}
        if self.taken:
            out["lowest"] = round(min(t.share for t in self.taken) * 100, 1)
        return out
