"""Export a training checkpoint as the robot's next policy and add it to the registry."""

from __future__ import annotations

import argparse
from pathlib import Path

import torch

from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.rl.envs.warp_nav import WarpNavConfig, WarpNavEnv
from auto_battlebot.rl.export.bundle import (
    BundleSpec,
    git_hash,
    spec_from_policy,
    write_bundle,
)
from auto_battlebot.rl.policies.mlp import MlpGaussianPolicy
from auto_battlebot.rl.policy_registry import (
    NOT_SCORED,
    POLICY_ROOT,
    REGISTRY_PATH,
    Policy,
    PolicyName,
    append_policy,
    changed_slug,
    check_registry,
    load_registry,
    next_number,
)
from auto_battlebot.rl.training_runs import TrainingRun, exported_parent


def next_policy_name(
    registry_path: Path, robot: str, spec: int, changed: str, partway_steps: int | None
) -> str:
    """The robot's next version. An export partway through a run carries its step count."""
    words = changed_slug(changed)
    if partway_steps is not None:
        words += f"_{round(partway_steps / 1e6)}m"
    number = next_number(load_registry(registry_path), robot, spec)
    return str(PolicyName(robot, spec, number, words))


def export(
    bundle: BundleSpec,
    changed: str,
    run: TrainingRun,
    env_steps: int,
    repo: Path = REPO_ROOT,
    registry_path: Path = REGISTRY_PATH,
) -> Path:
    """Write the bundle under its run_id and register it, or do neither."""
    registry = load_registry(registry_path)
    policy = Policy(
        name=bundle.run_id,
        old_names=(),
        run=run.name,
        env_steps=env_steps,
        changed=f"{changed.strip().capitalize()}.",
        result=NOT_SCORED,
        actor_sha256=bundle.actor_sha256(),
        git_hash=git_hash(REPO_ROOT),
        parent=exported_parent(registry, run, env_steps, repo),
    )
    check_registry({**registry, policy.name: policy})
    out = write_bundle(bundle, repo / POLICY_ROOT / policy.name, REPO_ROOT)
    append_policy(policy, registry_path)
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("checkpoint", type=Path, help="a checkpoint inside its training run directory")
    ap.add_argument(
        "--changed", required=True, help='1 to 4 words for what changed, e.g. "wide hole margin"'
    )
    args = ap.parse_args()
    changed_slug(args.changed)
    run = TrainingRun.of_checkpoint(args.checkpoint.resolve())
    if run is None:
        raise SystemExit(f"{args.checkpoint} is not inside a training run directory")
    ckpt = torch.load(args.checkpoint, map_location="cuda")
    robot = ckpt.get("robot", "mr_stabs_mk2")
    env_steps = int(ckpt["env_steps"])
    env = WarpNavEnv(
        WarpNavConfig(worlds=64, stage="EVAL", holdout=True, robot=robot), "cuda", seed=7
    )
    policy = MlpGaussianPolicy(env.spec).cuda()
    policy.load_state_dict(ckpt["learner"]["policy"])
    obs, _ = env.reset(7)
    seen = []
    for _ in range(50):
        action, _ = policy.act(obs, None, True)
        obs = env.step(action).obs
        seen.append(obs[:1])
    sample = torch.cat(seen)[::3][:16]
    name = next_policy_name(
        REGISTRY_PATH,
        robot,
        env.spec.obs_spec_version,
        args.changed,
        None if run.finished_at(env_steps) else env_steps,
    )
    bundle = spec_from_policy(policy, name, env.spec.obs_spec_version, sample)
    print(f"wrote {export(bundle, args.changed, run, env_steps)}")
    print(f"added {name} to {REGISTRY_PATH}; commit it")


if __name__ == "__main__":
    main()
