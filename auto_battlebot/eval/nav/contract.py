"""Metric totals passed from the nav scorer to the results store."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum


class Direction(str, Enum):
    HIGHER = "higher"
    LOWER = "lower"
    UNGATED = "ungated"


@dataclass(frozen=True)
class MetricTotal:
    """One metric over one scenario or bout; numerator / denominator is in `units`."""

    name: str
    numerator: float
    denominator: float
    units: str
    better: Direction

    def __post_init__(self) -> None:
        if not (math.isfinite(self.numerator) and math.isfinite(self.denominator)):
            raise ValueError(f"{self.name}: totals must be finite")
        if self.denominator < 0:
            raise ValueError(f"{self.name}: denominator must not be negative")


@dataclass(frozen=True)
class UnitTotals:
    """Every metric for one resampling unit: a whole scenario or a whole bout."""

    unit_id: str
    metric_version: str
    metrics: tuple[MetricTotal, ...]

    def __post_init__(self) -> None:
        names = [metric.name for metric in self.metrics]
        if len(names) != len(set(names)):
            raise ValueError(f"{self.unit_id}: duplicate metric names")
