"""Batched evaluation of any `Policy` on a fixed, seeded scenario set."""

from __future__ import annotations

import torch

from auto_battlebot.eval.nav.profile import load_profile
from auto_battlebot.eval.nav.scorer import BoutScore
from auto_battlebot.rl.env import VecEnv
from auto_battlebot.rl.metrics import EpisodeMetrics, EpisodeRecorder, summarize
from auto_battlebot.rl.policies.base import Policy


def evaluate(policy: Policy, env: VecEnv, seed: int, deterministic: bool = True) -> EpisodeMetrics:
    """Metrics over every world's first episode."""
    scores, sim_totals = score_episodes(policy, env, seed, deterministic)
    return summarize(scores, sim_totals, env.spec.max_episode_steps * env.spec.policy_dt_s)


@torch.no_grad()
def score_episodes(
    policy: Policy, env: VecEnv, seed: int, deterministic: bool = True
) -> tuple[list[BoutScore], dict[str, torch.Tensor]]:
    """Each world's first episode scored from its tracks, and the simulator's own totals."""
    profile = load_profile(env.spec.robot)
    obs, _ = env.reset(seed)
    w = env.num_worlds
    finished = torch.zeros(w, dtype=torch.bool, device=env.device)
    totals: dict[str, torch.Tensor] = {}
    recorder = EpisodeRecorder(env.spec.policy_dt_s)
    state = None
    for _ in range(env.spec.max_episode_steps + 1):
        action, state = policy.act(obs, state, deterministic)
        step = env.step(action)
        if step.tracked is None:
            raise ValueError(f"{type(env).__name__} steps carry no tracked state to score")
        recorder.add(step.tracked, ~finished)
        first = step.done & ~finished
        if bool(first.any()):
            for key, value in step.episode.items():
                if key not in totals:
                    totals[key] = torch.zeros_like(value)
                totals[key] = torch.where(first, value, totals[key])
        finished |= step.done
        state = policy.reset_state(state, step.done)
        obs = step.obs
        if bool(finished.all()):
            break
    return recorder.scores(profile), totals
