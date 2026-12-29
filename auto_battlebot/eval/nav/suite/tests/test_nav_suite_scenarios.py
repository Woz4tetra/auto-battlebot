from __future__ import annotations

import math
from dataclasses import replace

import mujoco
import numpy as np
import pytest

from auto_battlebot.eval.nav.suite import generate
from auto_battlebot.eval.nav.suite.lockstep import (
    LOCKSTEP_SENSING,
    SETTABLE,
    UnsupportedScenarioError,
    to_scenario,
    unsupported_columns,
)
from auto_battlebot.eval.nav.suite.table import (
    DriveMode,
    Pose,
    ScenarioRow,
    Start,
    Suite,
    load_suite,
)
from auto_battlebot.kinematic_sim.rl_eval_server import sim_config
from auto_battlebot.rl.envs.opponents import BEHAVIOURS
from auto_battlebot.rl.envs.warp_nav import ROBOT_SIZE_M, WALL_MOCAPS, Scenario
from auto_battlebot.rl.lockstep_world import LockstepWorld

ROWS = load_suite("nav_suite_v1").rows
RUNNABLE = [r for r in ROWS if not unsupported_columns(r)]
ROLE_OURS, ROLE_OPPONENT, ROLE_WALL = 1, 2, 3


def _corners(pose: Pose) -> np.ndarray:
    body = np.array(
        [
            [x, y]
            for x in (generate.FRONT_M, -generate.REAR_M)
            for y in (generate.HALF_WIDTH_M, -generate.HALF_WIDTH_M)
        ]
    )
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    points: np.ndarray = body @ np.array([[c, s], [-s, c]]) + [pose.x, pose.y]
    return points


def _wall_gaps(row: ScenarioRow) -> list[float]:
    """Clearance to each wall, nearest first."""
    points, half = _corners(row.our_pose), row.arena_m / 2
    return sorted(half - np.concatenate([points.max(axis=0), -points.min(axis=0)]))


def test_the_published_table_regenerates_from_its_seed() -> None:
    assert Suite.of("nav_suite_v1", list(generate.rows())).rows == ROWS


def test_seeds_are_unique() -> None:
    assert len({r.seed for r in ROWS}) == len(ROWS)


def test_starts_match_their_tags() -> None:
    slack = 2e-4
    low, high = generate.WALL_GAP_M
    for row in ROWS:
        gaps = _wall_gaps(row)
        if row.start in (Start.OPEN, Start.FACING_WEAPON):
            assert gaps[0] >= generate.OPEN_GAP_M - slack, row.scenario_id
        elif row.start is Start.NEAR_WALL:
            assert low - slack <= gaps[0] <= high + slack, row.scenario_id
            assert gaps[1] >= generate.SIDE_WALL_GAP_M - slack, row.scenario_id
        elif row.start is Start.CORNER:
            assert low - slack <= gaps[0] <= gaps[1] <= high + slack, row.scenario_id
        else:
            assert row.edge_gap is not None
            assert gaps[0] == pytest.approx(-row.edge_gap.fillet_m, abs=slack), row.scenario_id
            assert gaps[1] >= generate.SIDE_WALL_GAP_M - slack, row.scenario_id


def test_edge_gap_starts_point_the_nose_into_the_wall() -> None:
    for row in (r for r in ROWS if r.start is Start.WEDGE_IN_EDGE_GAP):
        pose, half = row.our_pose, row.arena_m / 2
        depth = {
            math.cos(pose.yaw - wall): half - (pose.x * math.cos(wall) + pose.y * math.sin(wall))
            for wall in (0.0, math.pi / 2, math.pi, -math.pi / 2)
        }
        into_wall = min(depth, key=lambda k: depth[k])
        angle = math.degrees(math.asin(into_wall))
        assert 29.9 <= angle <= 80.1, row.scenario_id


def test_facing_weapon_starts_are_in_the_front_arc_at_close_range() -> None:
    for row in (r for r in ROWS if r.start is Start.FACING_WEAPON):
        ours, theirs = row.our_pose, row.opponent_pose
        bearing = math.atan2(ours.y - theirs.y, ours.x - theirs.x)
        off_nose = math.degrees(math.remainder(bearing - theirs.yaw, 2 * math.pi))
        our_error = math.remainder(bearing + math.pi - ours.yaw, 2 * math.pi)
        assert abs(off_nose) <= 30.1, row.scenario_id
        assert abs(our_error) < 1e-3, row.scenario_id


def test_opponents_start_inside_the_arena_and_apart_from_us() -> None:
    half_diagonal = math.hypot(*ROBOT_SIZE_M["mrs_buff_mk3"][:2]) / 2
    for row in ROWS:
        ours, theirs = row.our_pose, row.opponent_pose
        assert max(abs(theirs.x), abs(theirs.y)) + half_diagonal < row.arena_m / 2
        assert math.hypot(ours.x - theirs.x, ours.y - theirs.y) >= 0.399, row.scenario_id


def test_footprint_covers_the_collision_model() -> None:
    world = LockstepWorld(to_scenario(replace(RUNNABLE[0], our_pose=Pose(0.0, 0.0, 0.0))))
    points = []
    for geom in np.flatnonzero(world.role == ROLE_OURS):
        if world.model.geom_type[geom] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mesh = world.model.geom_dataid[geom]
        start = world.model.mesh_vertadr[mesh]
        vertices = world.model.mesh_vert[start : start + world.model.mesh_vertnum[mesh]]
        rotation = world.data.geom_xmat[geom].reshape(3, 3)
        points.append(world.data.geom_xpos[geom] + vertices @ rotation.T)
    hull = np.concatenate(points)
    assert hull[:, 0].max() == pytest.approx(generate.FRONT_M, abs=1e-3)
    assert np.abs(hull[:, 1]).max() == pytest.approx(generate.HALF_WIDTH_M, abs=1e-3)
    assert hull[:, 0].min() >= -generate.REAR_M


def test_every_runnable_row_starts_clear_in_the_lockstep_world() -> None:
    assert len(RUNNABLE) == 176
    for row in RUNNABLE:
        scenario = Scenario.from_json(to_scenario(row).to_json())
        world = LockstepWorld(scenario)
        touching = {
            int(world.role[g])
            for contact in world.data.contact[: world.data.ncon]
            for g in (contact.geom1, contact.geom2)
        }
        assert not touching & {ROLE_OPPONENT, ROLE_WALL}, row.scenario_id
        assert world.pose() == pytest.approx(
            (row.our_pose.x, row.our_pose.y, row.our_pose.yaw), abs=1e-6
        )
        assert world.opponent_pose()[:2] == (row.opponent_pose.x, row.opponent_pose.y)
        assert world.data.mocap_pos[:WALL_MOCAPS].max() == pytest.approx(row.arena_m / 2 + 0.025)
        assert int(world.opponents.p.behaviour) == BEHAVIOURS.index(row.opponent.value)
        assert float(world.opponents.p.speed) == row.opponent_speed


def test_each_column_the_world_ignores_is_refused() -> None:
    row = RUNNABLE[0]
    edits = {
        "battery_v": replace(row, battery_v=14.0),
        "surface_grip": replace(row, surface_grip=0.6),
        "sensing": replace(row, sensing="measured"),
        "dropout": replace(row, dropout=True),
        "drive_mode": replace(row, drive_mode=DriveMode.DIRECT_WHEELS),
    }
    assert set(edits) == set(SETTABLE) - {"edge_gap", "source"}
    for column, edited in edits.items():
        assert unsupported_columns(edited) == (column,)
        with pytest.raises(UnsupportedScenarioError, match=column):
            to_scenario(edited)


def test_rows_the_world_cannot_run_yet_are_only_low_battery_and_edge_gap() -> None:
    blocked = {unsupported_columns(r) for r in ROWS} - {()}
    assert blocked == {("battery_v",), ("edge_gap",), ("battery_v", "edge_gap")}


def test_sensing_tag_names_the_model_the_eval_server_loads() -> None:
    cfg = sim_config(to_scenario(RUNNABLE[0]).to_json(), 0)
    assert cfg.perception.sensing_model == f"simulation/sensing_models/{LOCKSTEP_SENSING}.toml"
    assert not cfg.perception.randomize
