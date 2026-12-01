"""Replan rules (PURPLE, milestone M6): WHO should recompute their route when something changes.

Problem 2 in plain words: when a robot stalls or a cell closes, routes that were fine a moment
ago may now be wrong. Recomputing everything is safe but costs compute. Recomputing nothing is
cheap but risks jams. A *replan rule* picks the middle.

How it plugs in: a path-based planner (prioritized planning) tells the rule what happened as a
list of ``Event`` objects; the rule answers with the robots to replan (or ``ALL``). Robots whose
plan is already broken (path used up, new goal, pushed off path, closed cell on path) are always
replanned; the rule only decides about EXTRA robots. A robot whose very next cell is occupied by
a stalled robot but is NOT replanned simply waits one step (cheap local repair).

Rules:
- ``local_wait``  replan nobody extra; robots about to hit a stalled robot just wait a step.
- ``affected``    replan only robots whose route crosses a stalled robot's cell soon.
- ``all``         any event => replan every robot (best view, most compute).
- ``periodic``    like ``affected``, plus replan everyone every ``period`` steps.

PIBT needs no rule: it recomputes every robot's next move each step by design, which is cheap.
"""

from collections.abc import Sequence
from dataclasses import dataclass

from study.interfaces import ALL, Observation, ReplanRule, _AllRobots
from study.types import Cell


@dataclass(frozen=True)
class Event:
    """Something that changed.

    kind: "stalled" (a robot cannot move now), "blocked" (a cell just closed), or
    "threatened" (a robot's stored route crosses a stalled robot's cell).
    ``imminent`` (threatened only): the robot's very NEXT cell is affected.
    """

    kind: str
    robot: int | None = None
    cell: Cell | None = None
    imminent: bool = False


def _threatened(events: Sequence[object]) -> set[int]:
    return {
        e.robot
        for e in events
        if isinstance(e, Event) and e.kind == "threatened" and e.robot is not None
    }


class LocalWait:
    name = "local_wait"

    def should_replan(
        self, t: int, obs: Observation, events: Sequence[object]
    ) -> set[int] | _AllRobots:
        return set()


class Affected:
    name = "affected"

    def should_replan(
        self, t: int, obs: Observation, events: Sequence[object]
    ) -> set[int] | _AllRobots:
        return _threatened(events)


class ReplanAll:
    name = "all"

    def should_replan(
        self, t: int, obs: Observation, events: Sequence[object]
    ) -> set[int] | _AllRobots:
        return ALL if events else set()


class Periodic:
    name = "periodic"

    def __init__(self, period: int = 10) -> None:
        if period < 1:
            raise ValueError("period must be at least 1")
        self.period = period

    def should_replan(
        self, t: int, obs: Observation, events: Sequence[object]
    ) -> set[int] | _AllRobots:
        return ALL if t % self.period == 0 else _threatened(events)


def make_rule(name: str, period: int = 10) -> ReplanRule:
    """Build a rule by name: local_wait | affected | all | periodic."""
    rules: dict[str, ReplanRule] = {
        "local_wait": LocalWait(),
        "affected": Affected(),
        "all": ReplanAll(),
        "periodic": Periodic(period),
    }
    if name not in rules:
        raise ValueError(f"unknown replan rule {name!r}; choose from {sorted(rules)}")
    return rules[name]


__all__ = [
    "ALL",
    "Affected",
    "Event",
    "LocalWait",
    "Periodic",
    "ReplanAll",
    "ReplanRule",
    "make_rule",
]
