"""Vectorised planar geometry between tracked footprints."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

_CORNER_SIGNS = np.array([[1.0, 1.0], [-1.0, 1.0], [-1.0, -1.0], [1.0, -1.0]])


@dataclass(frozen=True)
class Box:
    """An axis-aligned box in a robot's body frame, x forward, metres."""

    center_x: float
    half_length: float
    half_width: float


def wrap(angle: np.ndarray) -> np.ndarray:
    return (angle + np.pi) % (2 * np.pi) - np.pi


def corners(pose: np.ndarray, box: Box) -> np.ndarray:
    """(N, 4, 2) field-frame corners of *box* carried by (N, 3) poses."""
    body = _CORNER_SIGNS * [box.half_length, box.half_width] + [box.center_x, 0.0]
    c, s = np.cos(pose[:, 2, None]), np.sin(pose[:, 2, None])
    x = pose[:, 0, None] + c * body[:, 0] - s * body[:, 1]
    y = pose[:, 1, None] + s * body[:, 0] + c * body[:, 1]
    return np.stack([x, y], axis=-1)


def _to_box_frame(points: np.ndarray, pose: np.ndarray, box: Box) -> np.ndarray:
    d = points - pose[:, None, :2]
    c, s = np.cos(pose[:, 2, None]), np.sin(pose[:, 2, None])
    x = c * d[..., 0] + s * d[..., 1] - box.center_x
    y = -s * d[..., 0] + c * d[..., 1]
    return np.stack([x, y], axis=-1)


def box_gap(pose_a: np.ndarray, a: Box, pose_b: np.ndarray, b: Box) -> np.ndarray:
    """(N,) distance between two oriented boxes, 0 where they overlap, NaN where untracked."""
    in_b = _to_box_frame(corners(pose_a, a), pose_b, b)
    in_a = _to_box_frame(corners(pose_b, b), pose_a, a)
    half_a, half_b = [a.half_length, a.half_width], [b.half_length, b.half_width]
    separated = np.zeros(len(pose_a), dtype=bool)
    gap = np.full(len(pose_a), np.inf)
    for points, half in ((in_b, half_b), (in_a, half_a)):
        separated |= np.any(np.min(points, axis=1) > half, axis=1)
        separated |= np.any(np.max(points, axis=1) < np.negative(half), axis=1)
        outside = np.maximum(np.abs(points) - half, 0.0)
        gap = np.minimum(gap, np.min(np.hypot(outside[..., 0], outside[..., 1]), axis=1))
    tracked = np.isfinite(pose_a).all(axis=1) & np.isfinite(pose_b).all(axis=1)
    result: np.ndarray = np.where(tracked, np.where(separated, gap, 0.0), np.nan)
    return result


def wall_gap(pose: np.ndarray, box: Box, arena_half_m: tuple[float, float]) -> np.ndarray:
    """(N,) distance from the box's nearest corner to a wall, negative past the wall line."""
    result: np.ndarray = np.min(np.asarray(arena_half_m) - np.abs(corners(pose, box)), axis=(1, 2))
    return result


def bearing_off_heading(observer: np.ndarray, target: np.ndarray, offset: float) -> np.ndarray:
    """(N,) unsigned angle from the observer's heading plus *offset* to the target's centre."""
    direction = np.arctan2(target[:, 1] - observer[:, 1], target[:, 0] - observer[:, 0])
    result: np.ndarray = np.abs(wrap(direction - observer[:, 2] - offset))
    return result
