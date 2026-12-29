"""Simulated episodes scored by `auto_battlebot/eval/nav/`, the scorer field sessions use."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import asdict, dataclass

import numpy as np
import torch

from auto_battlebot.eval.nav.events import EventKind
from auto_battlebot.eval.nav.profile import NavProfile
from auto_battlebot.eval.nav.scorer import BoutScore, score_bout
from auto_battlebot.eval.nav.series import Interval, NavSeries
from auto_battlebot.rl.env import TrackedState

REAR_BEARING_DEG = 120.0


@dataclass
class EpisodeMetrics:
    """Rates from tracked poses; the contact counts at the end come from the simulator."""

    episodes: int
    success_rate: float
    clean_success_rate: float
    back_wedges_per_episode: float
    rear_wedges_per_episode: float
    hits_taken_per_episode: float
    wedges_per_hit_taken: float
    median_time_to_first_wedge_s: float
    net_exchange_per_min: float
    weapon_exposure: float
    pin_s_per_episode: float
    stuck_s_per_episode: float
    hazard_entries_per_episode: float
    flips_per_episode: float
    sim_wall_events_per_episode: float = 0.0
    sim_block_contacts_per_episode: float = 0.0

    def as_dict(self) -> dict[str, float]:
        return {k: float(v) for k, v in asdict(self).items()}


class EpisodeRecorder:
    """Keeps each world's tracked state up to the end of its first episode."""

    def __init__(self, policy_dt_s: float) -> None:
        self.dt_s = policy_dt_s
        self.steps: list[TrackedState] = []
        self.live: list[torch.Tensor] = []

    def add(self, state: TrackedState, live: torch.Tensor) -> None:
        """One policy step; *live* marks the worlds still in their first episode."""
        self.steps.append(state)
        self.live.append(live.clone())

    def series(self) -> list[tuple[NavSeries, list[Interval]]]:
        """One bout per world, in world order; each sample stands for the step it ends."""

        def stacked(name: str) -> np.ndarray:
            value: np.ndarray = (
                torch.stack([getattr(step, name) for step in self.steps], 1).cpu().numpy()
            )
            return value.astype(np.float64)

        ours, theirs, command, upside_down = (
            stacked(name) for name in ("our_pose", "opponent_pose", "command", "upside_down")
        )
        arena, holes = stacked("arena_half_m"), stacked("holes")
        lengths = torch.stack(self.live, 1).sum(1).cpu().numpy()
        bouts = []
        for world, n in enumerate(lengths):
            present = np.isfinite(holes[world, 0]).all(axis=1)
            t_s = np.arange(n) * self.dt_s
            bout = NavSeries(
                t_s=t_s,
                our_pose=ours[world, :n],
                opponent_pose=theirs[world, :n],
                arena_half_m=(float(arena[world, 0, 0]), float(arena[world, 0, 1])),
                command=command[world, :n],
                upside_down=upside_down[world, :n],
                holes=holes[world, 0][present],
            )
            bouts.append((bout, [Interval(0.0, n * self.dt_s)]))
        return bouts

    def scores(self, profile: NavProfile) -> list[BoutScore]:
        return [
            score_bout(f"world_{world}", series, intervals, profile)
            for world, (series, intervals) in enumerate(self.series())
        ]


def _first_s(score: BoutScore, kind: EventKind) -> float:
    return min((e.start_s for e in score.of(kind)), default=math.inf)


def summarize(
    scores: Sequence[BoutScore], sim_totals: dict[str, torch.Tensor], episode_s: float
) -> EpisodeMetrics:
    """`sim_totals` holds one row per episode of the `Step.episode` contact counts."""
    n = len(scores)
    wedges = np.array([len(s.of(EventKind.BACK_WEDGE)) for s in scores])
    first_wedge = np.array([_first_s(s, EventKind.BACK_WEDGE) for s in scores])
    first_hit = np.array([_first_s(s, EventKind.HIT_TAKEN) for s in scores])

    def rate(name: str) -> float:
        totals = [s.total(name) for s in scores]
        denominator = sum(t.denominator for t in totals)
        return sum(t.numerator for t in totals) / denominator if denominator > 0 else math.nan

    def per_episode(name: str) -> float:
        return sum(s.total(name).numerator for s in scores) / n

    def sim_mean(key: str) -> float:
        return float(sim_totals[key].float().mean()) if key in sim_totals else 0.0

    hits = sum(len(s.of(EventKind.HIT_TAKEN)) for s in scores)
    rear = sum(
        e.their_bearing_deg > REAR_BEARING_DEG for s in scores for e in s.of(EventKind.BACK_WEDGE)
    )
    return EpisodeMetrics(
        episodes=n,
        success_rate=float(np.mean(wedges > 0)),
        clean_success_rate=float(np.mean((wedges > 0) & (first_wedge < first_hit))),
        back_wedges_per_episode=float(np.mean(wedges)),
        rear_wedges_per_episode=rear / n,
        hits_taken_per_episode=hits / n,
        wedges_per_hit_taken=float(np.sum(wedges)) / max(hits, 1),
        median_time_to_first_wedge_s=float(np.median(np.minimum(first_wedge, episode_s))),
        net_exchange_per_min=rate("net_exchange"),
        weapon_exposure=rate("weapon_exposure"),
        pin_s_per_episode=per_episode("pin"),
        stuck_s_per_episode=per_episode("stuck"),
        hazard_entries_per_episode=per_episode("hazard_entries"),
        flips_per_episode=per_episode("flips"),
        sim_wall_events_per_episode=sim_mean("wall_events"),
        sim_block_contacts_per_episode=sim_mean("block_contacts"),
    )
