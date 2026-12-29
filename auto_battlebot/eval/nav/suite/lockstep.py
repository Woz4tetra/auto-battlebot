"""Suite rows as lockstep scenarios, refusing any condition the lockstep world cannot set."""

from __future__ import annotations

from collections.abc import Callable

from auto_battlebot.eval.nav.suite.table import DriveMode, ScenarioRow
from auto_battlebot.mujoco_sim.actuator import NOMINAL_PACK_V
from auto_battlebot.rl.envs.opponents import BEHAVIOURS
from auto_battlebot.rl.envs.warp_nav import (
    N_HAZARD_SLOTS,
    ROBOT_SIZE_M,
    Scenario,
    ScenarioHouse,
    ScenarioSlot,
)

LOCKSTEP_SENSING = "provisional_rl"
NO_SLOT = ScenarioSlot(present=False, kind=0, x=0.0, y=0.0, r=0.1)
NO_HOUSE = ScenarioHouse(present=False, x=0.0, y=0.0)

SETTABLE: dict[str, Callable[[ScenarioRow], bool]] = {
    "battery_v": lambda r: r.battery_v == NOMINAL_PACK_V,
    "surface_grip": lambda r: r.surface_grip == 1.0,
    "sensing": lambda r: r.sensing == LOCKSTEP_SENSING,
    "dropout": lambda r: not r.dropout,
    "drive_mode": lambda r: r.drive_mode is DriveMode.YAW_LOOP,
    "edge_gap": lambda r: r.edge_gap is None,
    "source": lambda r: r.source is None,
}


class UnsupportedScenarioError(ValueError):
    """A scenario the lockstep world would run under other conditions than its tags say."""


def unsupported_columns(row: ScenarioRow) -> tuple[str, ...]:
    """The columns whose value the lockstep world has no way to set."""
    return tuple(column for column, settable in SETTABLE.items() if not settable(row))


def to_scenario(row: ScenarioRow) -> Scenario:
    """The row as `LockstepWorld` input, or UnsupportedScenarioError naming the columns."""
    unsupported = unsupported_columns(row)
    if unsupported:
        raise UnsupportedScenarioError(
            f"{row.scenario_id}: the lockstep world cannot set {', '.join(unsupported)}"
        )
    draw, ours, theirs = row.opponent_draw, row.our_pose, row.opponent_pose
    return Scenario(
        seed=row.seed,
        robot=row.robot,
        opp_model=row.opponent_robot,
        arena_half=[row.arena_m / 2, row.arena_m / 2],
        our_pose=[ours.x, ours.y, ours.yaw],
        opp_pose=[theirs.x, theirs.y, theirs.yaw],
        opp_size=list(ROBOT_SIZE_M[row.opponent_robot]),
        opp_params={
            "behaviour": BEHAVIOURS.index(row.opponent.value),
            "speed": row.opponent_speed,
            "radius": draw.radius,
            "direction": draw.direction,
            "noise": draw.noise,
            "lead": draw.lead,
            "delay_steps": draw.delay_steps,
            "turn_rate": draw.turn_rate,
            "corner": draw.corner,
            "grip": draw.grip,
        },
        slots=[NO_SLOT] * N_HAZARD_SLOTS,
        house=NO_HOUSE,
        episode_s=row.episode_s,
        latency=row.latency_s,
    )
