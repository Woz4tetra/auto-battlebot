"""The scorer's input: one bout as time series of tracked poses, our commands and telemetry."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Interval:
    """An autonomous stretch, seconds, end exclusive."""

    start_s: float
    end_s: float

    def __post_init__(self) -> None:
        if not self.start_s <= self.end_s:
            raise ValueError(f"interval ends before it starts: {self.start_s} to {self.end_s}")


@dataclass(frozen=True)
class NavSeries:
    """N samples in the field frame; a None signal was not recorded, NaN is unknown."""

    t_s: np.ndarray
    our_pose: np.ndarray
    opponent_pose: np.ndarray
    arena_half_m: tuple[float, float] = (math.nan, math.nan)
    command: np.ndarray | None = None
    upside_down: np.ndarray | None = None
    guard_scale: np.ndarray | None = None
    holes: np.ndarray | None = None

    def __post_init__(self) -> None:
        n = len(self.t_s)
        if np.any(np.diff(self.t_s) <= 0):
            raise ValueError("t_s must be strictly increasing")
        shapes = {
            "our_pose": (self.our_pose, (n, 3)),
            "opponent_pose": (self.opponent_pose, (n, 3)),
            "command": (self.command, (n, 2)),
            "upside_down": (self.upside_down, (n,)),
            "guard_scale": (self.guard_scale, (n,)),
        }
        for name, (value, shape) in shapes.items():
            if value is not None and value.shape != shape:
                raise ValueError(f"{name} must be {shape}, got {value.shape}")
        if self.holes is not None and (self.holes.ndim != 2 or self.holes.shape[1] != 3):
            raise ValueError(f"holes must be (H, 3) x, y, radius, got {self.holes.shape}")


def intervals_where(t_s: np.ndarray, on: np.ndarray, max_gap_s: float) -> list[Interval]:
    """Runs of true samples, split where the signal is false or silent past *max_gap_s*."""
    intervals = []
    start: int | None = None
    for i in range(len(t_s)):
        silent = i > 0 and t_s[i] - t_s[i - 1] > max_gap_s
        if start is not None and (silent or not on[i]):
            end = t_s[i - 1] if silent else t_s[i]
            intervals.append(Interval(float(t_s[start]), float(end)))
            start = None
        if start is None and on[i]:
            start = i
    if start is not None:
        intervals.append(Interval(float(t_s[start]), float(t_s[-1])))
    return intervals


def hold_last(
    t_s: np.ndarray, sample_t_s: np.ndarray, samples: np.ndarray, max_age_s: float
) -> np.ndarray:
    """The latest sample at or before each time; NaN before the first or past *max_age_s*."""
    out = np.full((len(t_s), *samples.shape[1:]), math.nan)
    if len(sample_t_s) == 0:
        return out
    index = np.searchsorted(sample_t_s, t_s, side="right") - 1
    held = index >= 0
    held &= t_s - sample_t_s[np.maximum(index, 0)] <= max_age_s
    out[held] = samples[index[held]]
    return out
