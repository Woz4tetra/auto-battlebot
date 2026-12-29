"""Report groups as queries over scenario tags, and the coverage a full verdict needs."""

from __future__ import annotations

from collections.abc import Callable, Collection

from auto_battlebot.eval.nav.scenario_key import ScenarioKey, Split
from auto_battlebot.eval.nav.suite.table import Opponent, ScenarioRow, Start, Suite

LOW_BATTERY_MAX_V = 14.4
TEST_BOX_MAX_M = 1.6

Query = Callable[[ScenarioRow], bool]

REQUIRED_GROUPS: dict[str, Query] = {
    "open_floor": lambda r: r.start is Start.OPEN,
    "near_wall": lambda r: r.start is Start.NEAR_WALL,
    "corner": lambda r: r.start is Start.CORNER,
    "wedge_in_edge_gap": lambda r: r.start is Start.WEDGE_IN_EDGE_GAP,
    "held_out_human": lambda r: r.opponent is Opponent.REPLAY and r.split is Split.HOLDOUT,
    "low_battery": lambda r: r.battery_v <= LOW_BATTERY_MAX_V,
}
DIAGNOSTIC_GROUPS: dict[str, Query] = {
    "facing_weapon": lambda r: r.start is Start.FACING_WEAPON,
    "large_arena": lambda r: r.arena_m > TEST_BOX_MAX_M,
    "pursuit_opponent": lambda r: r.opponent is Opponent.PURSUIT,
}


class IncompleteCoverageError(ValueError):
    """A full verdict was asked for without every required scenario scored."""


def groups_of(row: ScenarioRow) -> tuple[str, ...]:
    """Every report group the scenario belongs to, sorted."""
    queries = {**REQUIRED_GROUPS, **DIAGNOSTIC_GROUPS}
    return tuple(sorted(name for name, query in queries.items() if query(row)))


def scenario_key(suite: Suite, row: ScenarioRow) -> ScenarioKey:
    return ScenarioKey(suite.suite_hash, row.scenario_id, row.split, groups_of(row))


def scenario_keys(suite: Suite) -> tuple[ScenarioKey, ...]:
    return tuple(scenario_key(suite, row) for row in suite.rows)


def verdict_blockers(suite: Suite, scored: Collection[str]) -> dict[str, str]:
    """Why each required group blocks a full verdict; empty when none does."""
    unknown = sorted(set(scored) - {r.scenario_id for r in suite.rows})
    if unknown:
        raise ValueError(f"{suite.name} has no scenario {', '.join(unknown)}")
    blockers = {}
    for name, query in REQUIRED_GROUPS.items():
        members = [r.scenario_id for r in suite.rows if query(r)]
        unscored = [m for m in members if m not in scored]
        if not members:
            blockers[name] = "the suite has no scenario in this group"
        elif unscored:
            blockers[name] = f"{len(unscored)} of {len(members)} scenarios not scored"
    return blockers


def require_full_coverage(suite: Suite, scored: Collection[str]) -> None:
    """Raise IncompleteCoverageError unless every scenario of every required group was scored."""
    blockers = verdict_blockers(suite, scored)
    if blockers:
        reasons = "; ".join(f"{name}: {why}" for name, why in blockers.items())
        raise IncompleteCoverageError(f"no full verdict on {suite.name}: {reasons}")
