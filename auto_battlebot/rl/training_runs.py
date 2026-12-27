"""Read what a training run directory says about one of its checkpoints."""

from __future__ import annotations

import json
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

from auto_battlebot.json_types import as_dict, as_float, as_str
from auto_battlebot.rl.policy_registry import Policy

CONFIG = "config.json"
METRICS = "metrics.jsonl"


@dataclass(frozen=True)
class TrainingRun:
    directory: Path
    resume: Path | None

    @classmethod
    def of_checkpoint(cls, checkpoint: Path) -> TrainingRun | None:
        """The run whose directory holds the checkpoint at any depth, if one does."""
        for directory in checkpoint.parents:
            config = directory / CONFIG
            if config.is_file():
                table = as_dict(json.loads(config.read_text()), str(config))
                resume = as_str(table.get("resume") or "None", f"{config}: resume")
                return cls(directory, None if resume == "None" else Path(resume))
        return None

    def resumed_run(self, repo: Path) -> TrainingRun | None:
        """The run this one continued. One that is not on this machine still has its name."""
        if self.resume is None:
            return None
        checkpoint = repo / self.resume
        return TrainingRun.of_checkpoint(checkpoint) or TrainingRun(checkpoint.parent, None)

    @property
    def name(self) -> str:
        return self.directory.name

    def finished_at(self, env_steps: int) -> bool:
        """Whether the run ended on this step. Only a finished run has a bundle directory."""
        lines = (self.directory / METRICS).read_text().splitlines()
        last = as_dict(json.loads(lines[-1]), METRICS)
        return (self.directory / "bundle").is_dir() and as_float(last["env_steps"]) == env_steps


def exported_parent(
    registry: Mapping[str, Policy], run: TrainingRun, env_steps: int, repo: Path
) -> str | None:
    """The newest earlier export of this run, else of the runs it resumed from."""
    ancestor: TrainingRun | None = run
    while ancestor is not None:
        exports = [
            policy
            for policy in registry.values()
            if policy.run == ancestor.name and policy.env_steps < env_steps
        ]
        if exports:
            return max(exports, key=lambda policy: policy.env_steps).name
        ancestor = ancestor.resumed_run(repo)
    return None
