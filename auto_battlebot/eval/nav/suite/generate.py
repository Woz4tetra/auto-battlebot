"""Generate the `nav_suite_v1` scenario table from its seed."""

from __future__ import annotations

import argparse
import itertools
import math
import random
from collections import Counter
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from pathlib import Path

from auto_battlebot.eval.nav.scenario_key import Split
from auto_battlebot.eval.nav.suite.groups import (
    LOW_BATTERY_MAX_V,
    TEST_BOX_MAX_M,
    groups_of,
    verdict_blockers,
)
from auto_battlebot.eval.nav.suite.table import (
    DriveMode,
    EdgeGap,
    Opponent,
    OpponentDraw,
    Pose,
    ScenarioRow,
    Start,
    Suite,
    canonical_line,
)

SUITE_NAME = "nav_suite_v1"
SUITE_SEED = 20261229
DECIMALS = 4
EPISODE_S = 20.0
LATENCY_S = 0.06
NOMINAL_BATTERY_V = 15.2
LOW_BATTERY_V = (14.0, LOW_BATTERY_MAX_V)
TEST_BOX_M = (1.4, TEST_BOX_MAX_M)
LARGE_ARENA_M = (1.65, 2.5)
TEST_BOX_SHARE = 0.7

FRONT_M, REAR_M, HALF_WIDTH_M = 0.111, 0.030, 0.081
OPPONENT_HALF_DIAGONAL_M = 0.5 * math.hypot(0.2225, 0.2535)
OPPONENT_WALL_GAP_M = 0.05
MIN_SEPARATION_M = 0.5
WALL_GAP_M = (0.01, 0.05)
OPEN_GAP_M = 0.2
SIDE_WALL_GAP_M = 0.2
EDGE_GAP_ANGLE_DEG = (30.0, 80.0)
EDGE_GAP_HEIGHT_M = (0.002, 0.005)
EDGE_FILLET_M = (0.003, 0.006)
WEAPON_BEARING_DEG = 30.0
WEAPON_RANGE_M = (0.4, 0.6)

OPPONENT_CYCLE = (
    Opponent.PURSUIT,
    Opponent.STATIC,
    Opponent.CIRCLE,
    Opponent.PURSUIT,
    Opponent.RANDOM_WALK,
    Opponent.STRAIGHT,
    Opponent.PURSUIT,
    Opponent.CORNER,
)
OPPONENT_SPEED_MPS = {
    Opponent.STATIC: (0.0, 0.0),
    Opponent.STRAIGHT: (0.3, 1.5),
    Opponent.CIRCLE: (0.3, 1.5),
    Opponent.RANDOM_WALK: (0.2, 1.2),
    Opponent.PURSUIT: (0.8, 2.5),
    Opponent.CORNER: (0.6, 0.6),
}


@dataclass(frozen=True)
class Cell:
    """A block of scenarios sharing a start and a battery level; the first `smoke` are smoke."""

    start: Start
    low_battery: bool
    count: int
    smoke: int
    opponent_offset: int = 0


CELLS = (
    Cell(Start.OPEN, False, 48, 12),
    Cell(Start.NEAR_WALL, False, 48, 12),
    Cell(Start.CORNER, False, 48, 12),
    Cell(Start.WEDGE_IN_EDGE_GAP, False, 48, 12),
    Cell(Start.OPEN, True, 16, 4, opponent_offset=0),
    Cell(Start.NEAR_WALL, True, 16, 4, opponent_offset=4),
    Cell(Start.CORNER, True, 16, 4, opponent_offset=0),
    Cell(Start.WEDGE_IN_EDGE_GAP, True, 16, 4, opponent_offset=4),
    Cell(Start.FACING_WEAPON, False, 32, 8),
)


def between(rng: random.Random, limits: tuple[float, float]) -> float:
    low, high = limits
    return round(low + (high - low) * rng.random(), DECIMALS)


def reach(yaw: float, direction: float) -> float:
    """How far our footprint extends from the drive origin along a field direction."""
    along, across = math.cos(direction - yaw), abs(math.sin(direction - yaw))
    return (FRONT_M * along if along > 0 else -REAR_M * along) + HALF_WIDTH_M * across


def _turned(x: float, y: float, yaw: float, quarter_turns: int) -> Pose:
    """A pose drawn against the +x wall, turned to another wall."""
    for _ in range(quarter_turns):
        x, y = -y, x
    turned = math.remainder(yaw + quarter_turns * math.pi / 2, 2 * math.pi)
    return Pose(round(x, DECIMALS), round(y, DECIMALS), round(turned, DECIMALS))


def _along_wall(rng: random.Random, half: float, yaw: float) -> float:
    low = -half + SIDE_WALL_GAP_M + reach(yaw, -math.pi / 2)
    high = half - SIDE_WALL_GAP_M - reach(yaw, math.pi / 2)
    return between(rng, (low, high))


def _open(rng: random.Random, half: float, gap: EdgeGap | None) -> Pose:
    yaw = between(rng, (-math.pi, math.pi))
    room = [half - OPEN_GAP_M - reach(yaw, i * math.pi / 2) for i in range(4)]
    return Pose(between(rng, (-room[2], room[0])), between(rng, (-room[3], room[1])), yaw)


def _near_wall(rng: random.Random, half: float, gap: EdgeGap | None) -> Pose:
    yaw = between(rng, (-math.pi, math.pi))
    x = half - reach(yaw, 0.0) - between(rng, WALL_GAP_M)
    return _turned(x, _along_wall(rng, half, yaw), yaw, rng.randrange(4))


def _corner(rng: random.Random, half: float, gap: EdgeGap | None) -> Pose:
    yaw = between(rng, (-math.pi, math.pi))
    x = half - reach(yaw, 0.0) - between(rng, WALL_GAP_M)
    y = half - reach(yaw, math.pi / 2) - between(rng, WALL_GAP_M)
    return _turned(x, y, yaw, rng.randrange(4))


def _wedge_in_edge_gap(rng: random.Random, half: float, gap: EdgeGap | None) -> Pose:
    """Nose at 30 to 80 degrees to the wall, its leading corner one board radius past the face."""
    if gap is None:
        raise ValueError("a wedge_in_edge_gap start needs an edge gap")
    side = 1.0 if rng.random() < 0.5 else -1.0
    yaw = side * (math.pi / 2 - math.radians(between(rng, EDGE_GAP_ANGLE_DEG)))
    x = half - reach(yaw, 0.0) + gap.fillet_m
    return _turned(x, _along_wall(rng, half, yaw), yaw, rng.randrange(4))


STARTS: dict[Start, Callable[[random.Random, float, EdgeGap | None], Pose]] = {
    Start.OPEN: _open,
    Start.FACING_WEAPON: _open,
    Start.NEAR_WALL: _near_wall,
    Start.CORNER: _corner,
    Start.WEDGE_IN_EDGE_GAP: _wedge_in_edge_gap,
}


def _opponent_anywhere(rng: random.Random, limit: float) -> Pose:
    span = (-limit, limit)
    return Pose(between(rng, span), between(rng, span), between(rng, (-math.pi, math.pi)))


def _opponent_facing(rng: random.Random, ours: Pose) -> tuple[Pose, Pose]:
    """An opponent at close range with us in its front arc, and our pose turned to face it."""
    distance = between(rng, WEAPON_RANGE_M)
    direction = between(rng, (-math.pi, math.pi))
    offset = math.radians(between(rng, (-WEAPON_BEARING_DEG, WEAPON_BEARING_DEG)))
    x = round(ours.x + distance * math.cos(direction), DECIMALS)
    y = round(ours.y + distance * math.sin(direction), DECIMALS)
    yaw = round(math.remainder(direction + math.pi + offset, 2 * math.pi), DECIMALS)
    return Pose(ours.x, ours.y, direction), Pose(x, y, yaw)


def _poses(rng: random.Random, start: Start, arena_m: float, gap: EdgeGap | None) -> list[Pose]:
    half = arena_m / 2
    limit = half - OPPONENT_HALF_DIAGONAL_M - OPPONENT_WALL_GAP_M
    while True:
        ours = STARTS[start](rng, half, gap)
        if start is Start.FACING_WEAPON:
            ours, theirs = _opponent_facing(rng, ours)
            if max(abs(theirs.x), abs(theirs.y)) <= limit:
                return [ours, theirs]
        else:
            theirs = _opponent_anywhere(rng, limit)
            if math.hypot(ours.x - theirs.x, ours.y - theirs.y) >= MIN_SEPARATION_M:
                return [ours, theirs]


def _opponent_draw(rng: random.Random) -> OpponentDraw:
    """The draws `Opponents.reset` makes, over the training ranges."""
    return OpponentDraw(
        radius=between(rng, (0.2, 0.6)),
        direction=rng.choice((-1, 1)),
        noise=between(rng, (1.0, 4.0)),
        lead=between(rng, (0.0, 0.3)),
        delay_steps=rng.randint(2, 12),
        turn_rate=between(rng, (4.0, 10.0)),
        corner=rng.randrange(4),
        grip=between(rng, (8.0, 16.0)),
    )


def _row(cell: Cell, index: int) -> ScenarioRow:
    battery = "low" if cell.low_battery else "nominal"
    scenario_id = f"{cell.start.value}-{battery}-{index:03d}"
    rng = random.Random(f"{SUITE_NAME}/{SUITE_SEED}/{scenario_id}")
    opponent = OPPONENT_CYCLE[(index + cell.opponent_offset) % len(OPPONENT_CYCLE)]
    arena_m = between(rng, TEST_BOX_M if rng.random() < TEST_BOX_SHARE else LARGE_ARENA_M)
    gap = None
    if cell.start is Start.WEDGE_IN_EDGE_GAP:
        gap = EdgeGap(between(rng, EDGE_GAP_HEIGHT_M), between(rng, EDGE_FILLET_M))
    ours, theirs = _poses(rng, cell.start, arena_m, gap)
    return ScenarioRow(
        scenario_id=scenario_id,
        split=Split.EVAL,
        smoke=index < cell.smoke,
        seed=rng.getrandbits(31),
        start=cell.start,
        opponent=opponent,
        opponent_speed=between(rng, OPPONENT_SPEED_MPS[opponent]),
        arena_m=arena_m,
        battery_v=between(rng, LOW_BATTERY_V) if cell.low_battery else NOMINAL_BATTERY_V,
        surface_grip=1.0,
        sensing="provisional_rl",
        dropout=False,
        drive_mode=DriveMode.YAW_LOOP,
        robot="mr_stabs_mk2",
        opponent_robot="mrs_buff_mk3",
        our_pose=ours,
        opponent_pose=theirs,
        opponent_draw=_opponent_draw(rng),
        latency_s=LATENCY_S,
        episode_s=EPISODE_S,
        edge_gap=gap,
        source=None,
        source_offset_s=0.0,
    )


def rows() -> Iterator[ScenarioRow]:
    """Every scenario of the suite, the same on every machine and Python version."""
    for cell in CELLS:
        yield from (_row(cell, i) for i in range(cell.count))


def write_table(suite: Suite, path: Path) -> None:
    path.write_text("".join(canonical_line(r.to_json()) + "\n" for r in suite.rows))


def summary(suite: Suite) -> str:
    """The suite's hash, scenarios per group and what still blocks a full verdict."""
    full = Counter(itertools.chain.from_iterable(map(groups_of, suite.rows)))
    smoke = Counter(itertools.chain.from_iterable(map(groups_of, suite.smoke())))
    lines = [f"{suite.name} {suite.suite_hash}"]
    lines.append(f"  {'all':20} {len(suite.rows):4} scenarios, {len(suite.smoke()):3} smoke")
    lines += [f"  {g:20} {n:4} scenarios, {smoke[g]:3} smoke" for g, n in sorted(full.items())]
    blockers = verdict_blockers(suite, {r.scenario_id for r in suite.rows})
    lines += [f"  no full verdict: {name}: {why}" for name, why in blockers.items()]
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="JSONL table to write")
    args = parser.parse_args()
    suite = Suite.of(SUITE_NAME, list(rows()))
    write_table(suite, args.out)
    print(summary(suite))


if __name__ == "__main__":
    main()
