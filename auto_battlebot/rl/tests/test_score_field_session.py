"""A recording and a simulated episode that saw the same things get the same score."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pytest
import torch

from auto_battlebot.eval.nav.events import Event, EventKind
from auto_battlebot.eval.nav.profile import load_profile
from auto_battlebot.eval.nav.scorer import BoutScore
from auto_battlebot.msg.status import status_pb2
from auto_battlebot.recording.mcap_io import DiagnosticSection
from auto_battlebot.recording.mcap_write import McapWriter
from auto_battlebot.recording.robot_telemetry import robot_telemetry
from auto_battlebot.rl import score_field_session
from auto_battlebot.rl.env import EnvSpec, Step, TrackedState
from auto_battlebot.rl.envs.warp_nav import ROBOT_SIZE_M, WarpNavConfig
from auto_battlebot.rl.evaluate import evaluate, score_episodes
from auto_battlebot.rl.policies.base import PolicyState

START_NS = 1_792_966_162_000_000_000
STEP_NS = 20_000_000
DT = 0.02
ARENA_HALF_M = 0.75
PROFILE = load_profile("mr_stabs_mk2")


@dataclass(frozen=True)
class Drive:
    """What both paths see: one row per 20 ms step, NaN where a robot is untracked."""

    ours: np.ndarray
    theirs: np.ndarray
    command: np.ndarray
    upside_down: np.ndarray


def drive() -> Drive:
    """A side wedge, a front hit, a 12 s rear pin with dropouts, a wall trap, a flip, avoidance."""
    legs: list[tuple[tuple[float, float, float], tuple[float, float, float], float]] = [
        ((0.0, 0.6, -math.pi / 2), (0.0, 0.233, -math.pi / 2), 1.0),
        ((0.6, 0.0, math.pi), (0.213, 0.0, math.pi), 1.0),
        ((-0.223, 0.0, 0.0), (-0.223, 0.0, 0.0), 12.0),
        ((0.658, 0.491, 0.2), (0.658, 0.491, 0.2), 2.0),
        ((-0.6, -0.6, 0.0), (-0.5, -0.6, 0.0), 16.0),
    ]
    ours = np.concatenate([np.linspace(a, b, round(s / DT)) for a, b, s in legs])
    rng = np.random.default_rng(7)
    ours = ours + rng.normal(0.0, 0.002, ours.shape)
    theirs = rng.normal(0.0, 0.002, ours.shape)
    theirs[300:315] = math.nan
    ours[640:680] = math.nan
    upside_down = np.zeros(len(ours), dtype=bool)
    upside_down[1200:1250] = True
    command = np.tile([0.4, -0.1], (len(ours), 1))
    command[:100] = 1.0
    return Drive(ours, theirs, command, upside_down)


def write_recording(path: Path, d: Drive, manual: slice = slice(0, 0)) -> None:
    """The topics a field session records; *manual* steps have the autonomy switch off."""
    driving = np.ones(len(d.ours) + 1, dtype=bool)
    driving[manual] = False
    driving[-1] = False
    with McapWriter(path) as writer:
        for i, on in enumerate(driving):
            stamp = START_NS + i * STEP_NS
            last = min(i, len(d.ours) - 1)
            row = {
                "armed": True,
                "autonomy_enabled": bool(on),
                "espnow_active": bool(on),
                "is_upside_down": bool(d.upside_down[last]),
                "guard_scale": 1.0,
            }
            writer.log_proto("/robot/espnow_telemetry", robot_telemetry(row), stamp)
            if i == len(d.ours):
                break
            linear, angular = (float(v) for v in d.command[i])
            command = DiagnosticSection(values={"linear_x_in": linear, "angular_z_in": angular})
            writer.log_diagnostics("espnow_transmitter", {"process": command}, stamp)
            hazards = DiagnosticSection(values={"static_count": 0})
            writer.log_diagnostics("hazards", {"hazards": hazards}, stamp)
            robots = [
                status_pb2.TrackedRobot(
                    id=name, label=name, ours=name == "mr_stabs_mk2", x=p[0], y=p[1], yaw=p[2]
                )
                for name, p in (("mr_stabs_mk2", d.ours[i]), ("mrs_buff_mk3", d.theirs[i]))
                if np.isfinite(p).all()
            ]
            tracks = status_pb2.Tracks(
                field_x=2 * ARENA_HALF_M, field_y=2 * ARENA_HALF_M, robots=robots
            )
            writer.log_proto("/status/tracks", tracks, stamp)


class ReplayEnv:
    """Plays a `Drive` in world 1, and one step that ends in a wedge in world 0."""

    def __init__(self, d: Drive) -> None:
        self.d = d
        self.num_worlds = 2
        self.device = torch.device("cpu")
        self.spec = EnvSpec(("o",), (), 0, DT, len(d.ours))
        self.i = 0

    def reset(self, seed: int) -> tuple[torch.Tensor, torch.Tensor]:
        self.i = 0
        return torch.zeros(2, 1), torch.zeros(2, 0)

    def step(self, action: torch.Tensor) -> Step:
        i, self.i = self.i, self.i + 1

        def rows(world_0: list[float], world_1: np.ndarray) -> torch.Tensor:
            return torch.tensor(np.stack([np.array(world_0), world_1]))

        done = torch.tensor([True, self.i == len(self.d.ours)])
        blank = torch.zeros(2, 1)
        return Step(
            obs=blank,
            privileged=torch.zeros(2, 0),
            reward=torch.zeros(2),
            terminated=done,
            truncated=torch.zeros_like(done),
            final_obs=blank,
            final_privileged=torch.zeros(2, 0),
            episode={"wall_events": torch.tensor([float(self.i), 3.0])},
            tracked=TrackedState(
                our_pose=rows([-0.223, 0.0, 0.0], self.d.ours[i]),
                opponent_pose=rows([0.0, 0.0, 0.0], self.d.theirs[i]),
                command=rows([0.0, 0.0], self.d.command[i]),
                upside_down=torch.tensor([False, bool(self.d.upside_down[i])]),
                arena_half_m=torch.full((2, 2), ARENA_HALF_M),
                holes=torch.full((2, 1, 3), math.nan),
            ),
        )


class ZeroPolicy:
    def act(
        self, obs: torch.Tensor, state: PolicyState | None, deterministic: bool
    ) -> tuple[torch.Tensor, None]:
        return torch.zeros(obs.shape[0], 2), None

    def reset_state(self, state: PolicyState | None, done: torch.Tensor) -> None:
        return None


def simulated(d: Drive) -> BoutScore:
    scores, _ = score_episodes(ZeroPolicy(), ReplayEnv(d), seed=0)  # type: ignore[arg-type]
    return scores[1]


def recorded(path: Path, d: Drive, manual: slice = slice(0, 0)) -> BoutScore:
    write_recording(path, d, manual)
    return score_field_session.score(score_field_session.load_session(path, PROFILE), PROFILE)


def numbers(e: Event) -> list[float]:
    return [
        e.start_s,
        e.end_s,
        e.active_s,
        e.credited_s,
        e.closest_m,
        e.our_bearing_deg,
        e.their_bearing_deg,
        float(e.wedge_in_edge_gap),
    ]


def test_both_callers_return_identical_events_for_identical_inputs(tmp_path: Path) -> None:
    sim = simulated(drive())
    field = recorded(tmp_path / "bout.mcap", drive())
    kinds = [e.kind for e in sim.events]
    assert set(kinds) == set(EventKind) - {EventKind.HAZARD_ENTRY}
    assert [e.kind for e in field.events] == kinds
    np.testing.assert_allclose(
        [numbers(e) for e in field.events], [numbers(e) for e in sim.events], atol=1e-6
    )
    assert max(e.credited_s for e in sim.of(EventKind.PIN)) == PROFILE.pin.cap_s


def test_both_callers_return_the_same_totals(tmp_path: Path) -> None:
    sim = simulated(drive()).totals
    field = recorded(tmp_path / "bout.mcap", drive()).totals
    assert field.metric_version == sim.metric_version
    for a, b in zip(field.metrics, sim.metrics, strict=True):
        assert (a.name, a.units, a.better) == (b.name, b.units, b.better)
        assert a.numerator == pytest.approx(b.numerator, abs=1e-6)
        if a.name != "guard_limited":
            assert a.denominator == pytest.approx(b.denominator, abs=1e-6)


def test_a_field_session_drops_the_stretch_driven_by_hand(tmp_path: Path) -> None:
    d = drive()
    whole = recorded(tmp_path / "whole.mcap", d)
    split = recorded(tmp_path / "split.mcap", d, manual=slice(150, 250))
    lost_s = [r.total("weapon_exposure").denominator for r in (whole, split)]
    assert lost_s[0] - lost_s[1] == pytest.approx(2.0)
    manual_s = (150 * DT, 250 * DT)
    assert not [e for e in split.events if e.start_s < manual_s[1] and e.end_s > manual_s[0] + DT]


def test_evaluate_scores_only_the_first_episode_of_each_world() -> None:
    env = ReplayEnv(drive())
    metrics = evaluate(ZeroPolicy(), env, seed=0)  # type: ignore[arg-type]
    scores, _ = score_episodes(ZeroPolicy(), env, seed=0)  # type: ignore[arg-type]
    assert scores[0].total("weapon_exposure").denominator == pytest.approx(DT)
    assert metrics.episodes == 2
    assert metrics.success_rate == 1.0
    assert metrics.hits_taken_per_episode == 0.5
    assert metrics.sim_wall_events_per_episode == 2.0


def test_profile_starts_from_the_values_the_policy_trained_on() -> None:
    cfg = WarpNavConfig()
    ours, theirs = PROFILE.our_robot, PROFILE.opponent_robot
    assert (ours.length_m, ours.width_m) == ROBOT_SIZE_M[PROFILE.name][:2]
    assert (theirs.length_m, theirs.width_m) == ROBOT_SIZE_M[PROFILE.opponent][:2]
    assert theirs.weapon_arc_half_deg == cfg.arc_half_angle_deg
    assert ours.wedge_back_x_m == cfg.strike_x_m
    assert ours.wedge_half_width_m == cfg.strike_half_width_m
    assert PROFILE.exposure.gap_m == cfg.danger_margin_m
    assert PROFILE.contact.merge_gap_s == cfg.engagement_gap_s
    assert PROFILE.stuck.speed_mps == cfg.still_speed_mps
    assert PROFILE.flip.min_s == cfg.flip_hold_s
