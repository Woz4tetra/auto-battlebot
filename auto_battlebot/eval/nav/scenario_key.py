"""The scenario identity that joins the suite manifest to the results store."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class Split(str, Enum):
    TRAIN = "train"
    EVAL = "eval"
    HOLDOUT = "holdout"
    FIELD = "field"


@dataclass(frozen=True)
class ScenarioKey:
    """One scenario of one suite version, with every report group it belongs to."""

    suite_hash: str
    scenario_id: str
    split: Split
    groups: tuple[str, ...]

    def __post_init__(self) -> None:
        if not (self.suite_hash and self.scenario_id):
            raise ValueError("a scenario needs a suite hash and an id")
        if self.groups != tuple(sorted(set(self.groups))):
            raise ValueError(f"{self.scenario_id}: groups must be sorted and unique")
