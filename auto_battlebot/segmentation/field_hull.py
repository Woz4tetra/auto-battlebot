"""Cage floor region for a fixed camera: DeepLab floor mask plus a convex hull."""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import NamedTuple

import cv2
import numpy as np

from auto_battlebot.json_types import JsonObject, as_dict, as_float, as_int, as_list, as_str

DEEPLAB_CHECKPOINT = Path("data/models/field_deeplabv3p_r50_2026-07-29.pth")
FLOOR_CLASS = 1
MEDIAN_SAMPLES = 60


class FieldSegmenter:
    """The trained DeepLab floor model at its own input size."""

    def __init__(self, checkpoint: Path = DEEPLAB_CHECKPOINT) -> None:
        try:
            import torch

            from auto_battlebot.segmentation.load_deeplabv3 import common_transforms, load_model
        except ImportError as error:
            raise ImportError(
                "DeepLab helpers not importable. Install the project with "
                f"`pip install -e .` so auto_battlebot resolves. Original error: {error}"
            ) from error

        self._torch = torch
        self._device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self._model, self.config = load_model(checkpoint, self._device)
        self._transform = common_transforms(pad_size=self.config.pad_size)

    def raw_mask(self, bgr: np.ndarray) -> np.ndarray:
        """uint8 0/255 floor mask at the frame's own size."""
        size = self.config.image_size
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        resized = cv2.resize(rgb, (size, size), interpolation=cv2.INTER_LINEAR)
        tensor = self._transform(resized).unsqueeze(0).to(self._device)

        with self._torch.no_grad():
            output = self._model(tensor)
        prediction = output.argmax(dim=1).squeeze(0).cpu().numpy()

        pad = self.config.pad_size
        if pad > 0:
            prediction = prediction[pad:-pad, pad:-pad]

        mask = (prediction == FLOOR_CLASS).astype(np.uint8) * 255
        height, width = bgr.shape[:2]
        return np.asarray(cv2.resize(mask, (width, height), interpolation=cv2.INTER_NEAREST))


class HullResult(NamedTuple):
    mask: np.ndarray
    polygon: np.ndarray | None


def largest_component_hull(mask: np.ndarray) -> HullResult:
    """Largest blob in a 0/255 mask, replaced by its convex hull."""
    binary = (mask > 0).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(binary, connectivity=8)
    if count <= 1:
        return HullResult(np.zeros_like(mask), None)

    largest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    points = cv2.findNonZero((labels == largest).astype(np.uint8))
    if points is None:
        return HullResult(np.zeros_like(mask), None)

    polygon = cv2.convexHull(points)
    hull = np.zeros_like(mask)
    cv2.fillConvexPoly(hull, polygon, 255)
    return HullResult(hull, polygon)


def median_frame(video_path: Path, samples: int = MEDIAN_SAMPLES) -> np.ndarray:
    """Per-pixel median over frames spread evenly across the clip."""
    capture = cv2.VideoCapture(str(video_path))
    if not capture.isOpened():
        raise RuntimeError(f"Cannot open {video_path}")

    total = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    if total <= 0:
        raise RuntimeError(f"{video_path} reports no frames")

    indices = np.linspace(0, total - 1, min(samples, total), dtype=int)
    frames: list[np.ndarray] = []
    wanted = set(int(index) for index in indices)
    position = 0
    while True:
        ok, frame = capture.read()
        if not ok:
            break
        if position in wanted:
            frames.append(frame)
        position += 1
    capture.release()

    if not frames:
        raise RuntimeError(f"No frames read from {video_path}")
    return np.asarray(np.median(np.stack(frames), axis=0)).astype(np.uint8)


@dataclass(frozen=True)
class HullRecord:
    video: str
    width: int
    height: int
    samples: int
    polygon: list[list[int]]
    raw_mask_fraction: float
    hull_fraction: float

    @classmethod
    def from_json(cls, text: str) -> HullRecord:
        """Parse a ``.hull.json`` file's text."""
        data = as_dict(json.loads(text), "hull")
        return cls(
            video=as_str(data["video"], "video"),
            width=as_int(data["width"], "width"),
            height=as_int(data["height"], "height"),
            samples=as_int(data["samples"], "samples"),
            polygon=[
                [as_int(v, "polygon") for v in as_list(point, "polygon")]
                for point in as_list(data["polygon"], "polygon")
            ],
            raw_mask_fraction=as_float(data["raw_mask_fraction"], "raw_mask_fraction"),
            hull_fraction=as_float(data["hull_fraction"], "hull_fraction"),
        )

    def to_json(self) -> JsonObject:
        """The record as a JSON object."""
        out: JsonObject = asdict(self)
        return out


@dataclass(frozen=True)
class ComputedHull:
    record: HullRecord
    hull: np.ndarray
    background: np.ndarray


def compute_hull(
    video_path: Path, segmenter: FieldSegmenter, samples: int = MEDIAN_SAMPLES
) -> ComputedHull:
    """Median frame, DeepLab floor mask, convex hull. One call per clip."""
    background = median_frame(video_path, samples)
    mask = segmenter.raw_mask(background)
    hull, polygon = largest_component_hull(mask)

    height, width = background.shape[:2]
    frame_area = float(height * width)
    record = HullRecord(
        video=video_path.name,
        width=width,
        height=height,
        samples=samples,
        polygon=[] if polygon is None else polygon.reshape(-1, 2).tolist(),
        raw_mask_fraction=float((mask > 0).sum()) / frame_area,
        hull_fraction=float((hull > 0).sum()) / frame_area,
    )
    return ComputedHull(record=record, hull=hull, background=background)


def hull_mask_from_polygon(polygon: list[list[int]], shape: tuple[int, int]) -> np.ndarray:
    mask = np.zeros(shape, dtype=np.uint8)
    if polygon:
        cv2.fillConvexPoly(mask, np.array(polygon, dtype=np.int32), 255)
    return mask


def save_hull(record: HullRecord, destination: Path) -> None:
    destination.write_text(json.dumps(record.to_json(), indent=2) + "\n")


def load_hull(path: Path) -> HullRecord:
    return HullRecord.from_json(path.read_text())
