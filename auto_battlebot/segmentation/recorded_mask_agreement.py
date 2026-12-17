"""Score DeepLab preprocessing arms against the field masks a recording carries."""

from __future__ import annotations

import argparse
import dataclasses
import itertools
from collections.abc import Iterator
from glob import glob
from pathlib import Path

import cv2
import numpy as np
import pandas as pd
import torch
from tqdm import tqdm

from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.recording.mcap_io import decode_compressed_image, iter_messages
from auto_battlebot.segmentation.load_deeplabv3 import load_model
from auto_battlebot.segmentation.model_config import ModelConfig
from auto_battlebot.segmentation.preprocess import (
    DEPLOYED_UNTIL_2026_11,
    TRAINING,
    ChannelOrder,
    Geometry,
    Normalization,
    Preprocess,
    Resolution,
    model_input,
    output_labels,
)

FIELD_CHANNEL = 1
RECOVER_THRESHOLD = 64
STAMP_MATCH_NS = 1_000_000
FRAME_HISTORY = 120
OUT = REPO_ROOT / "data" / "segmentation" / "recorded_mask_agreement"


@dataclasses.dataclass(frozen=True)
class Sample:
    kind: str
    stamp_ns: int
    frame: np.ndarray
    recorded_overlay: np.ndarray | None


@dataclasses.dataclass(frozen=True)
class ArmScore:
    recording: str
    kind: str
    stamp_ns: int
    arm: str
    floor_fraction: float
    iou_vs_training: float
    iou_vs_deployed_arm: float
    iou_vs_recorded: float


def all_arms() -> list[Preprocess]:
    return [
        Preprocess(c, n, g) for c, n, g in itertools.product(ChannelOrder, Normalization, Geometry)
    ]


def recover_deployed_mask(overlay: np.ndarray, frame: np.ndarray) -> np.ndarray:
    """Floor pixels of a /field_mask overlay: 0.5 * frame + 0.5 * green where the mask is floor."""
    green = overlay[:, :, 1].astype(np.float32) - 0.5 * frame[:, :, 1].astype(np.float32)
    return (green > RECOVER_THRESHOLD).astype(np.uint8)


def iou(a: np.ndarray, b: np.ndarray) -> float:
    union = np.logical_or(a, b).sum()
    return float(np.logical_and(a, b).sum() / union) if union else 1.0


def samples_from(path: Path, every: int) -> Iterator[Sample]:
    """Each /field_mask with its matching /camera/image frame, plus every Nth frame."""
    pending: dict[int, np.ndarray] = {}
    frames: dict[int, np.ndarray] = {}
    count = 0
    for topic, _, data in iter_messages(path, ["/field_mask", "/camera/image"]):
        image = decode_compressed_image(data)
        if topic == "/field_mask":
            pending[image.stamp_ns] = image.image
        else:
            frames[image.stamp_ns] = image.image
            if count % every == 0:
                yield Sample("sample", image.stamp_ns, image.image, None)
            count += 1
            if len(frames) > FRAME_HISTORY:
                frames.pop(next(iter(frames)))
        if not frames:
            continue
        for stamp in list(pending):
            match = min(frames, key=lambda s: abs(s - stamp))
            if abs(match - stamp) <= STAMP_MATCH_NS:
                yield Sample("mask_event", stamp, frames[match], pending.pop(stamp))


def run_arms(
    model: torch.nn.Module,
    config: ModelConfig,
    arms: list[Preprocess],
    frame: np.ndarray,
    device: torch.device,
) -> dict[str, np.ndarray]:
    inputs = torch.stack([model_input(frame, config, arm) for arm in arms]).to(device)
    with torch.no_grad():
        labels = torch.argmax(model(inputs), dim=1).to(torch.uint8).cpu().numpy()
    shape = (frame.shape[0], frame.shape[1])
    return {
        arm.spec: (
            output_labels(label, shape, config, arm, Resolution.NATIVE) == FIELD_CHANNEL
        ).astype(np.uint8)
        for arm, label in zip(arms, labels)
    }


def score_sample(
    recording: str, sample: Sample, masks: dict[str, np.ndarray], arms: list[Preprocess]
) -> list[ArmScore]:
    recorded = (
        recover_deployed_mask(sample.recorded_overlay, sample.frame)
        if sample.recorded_overlay is not None
        else None
    )
    return [
        ArmScore(
            recording=recording,
            kind=sample.kind,
            stamp_ns=sample.stamp_ns,
            arm=arm.spec,
            floor_fraction=float(masks[arm.spec].mean()),
            iou_vs_training=iou(masks[arm.spec], masks[TRAINING.spec]),
            iou_vs_deployed_arm=iou(masks[arm.spec], masks[DEPLOYED_UNTIL_2026_11.spec]),
            iou_vs_recorded=iou(masks[arm.spec], recorded) if recorded is not None else np.nan,
        )
        for arm in arms
    ]


def save_overlay(path: Path, frame: np.ndarray, masks: dict[str, np.ndarray]) -> None:
    """Deployed arm in red, training arm in green, overlap in yellow."""
    deployed = masks[DEPLOYED_UNTIL_2026_11.spec].astype(bool)
    training = masks[TRAINING.spec].astype(bool)
    tint = np.zeros_like(frame)
    tint[deployed, 2] = 255
    tint[training, 1] = 255
    cv2.imwrite(str(path), cv2.addWeighted(frame, 0.55, tint, 0.45, 0.0))


def summarize(scores: list[ArmScore]) -> pd.DataFrame:
    table = pd.DataFrame([dataclasses.asdict(s) for s in scores])
    return (
        table.groupby(["kind", "arm"])
        .agg(
            frames=("stamp_ns", "size"),
            floor_fraction=("floor_fraction", "mean"),
            iou_vs_training=("iou_vs_training", "mean"),
            iou_vs_training_p10=("iou_vs_training", lambda s: s.quantile(0.1)),
            iou_vs_recorded=("iou_vs_recorded", "mean"),
        )
        .reset_index()
    )


def score_recordings(
    paths: list[Path],
    model: torch.nn.Module,
    config: ModelConfig,
    device: torch.device,
    every: int,
    overlay_dir: Path | None = None,
    overlays: int = 0,
) -> list[ArmScore]:
    arms = all_arms()
    scores: list[ArmScore] = []
    for path in tqdm(paths, desc="recordings", disable=len(paths) < 2):
        for sample in samples_from(path, every):
            masks = run_arms(model, config, arms, sample.frame, device)
            scores += score_sample(path.name, sample, masks, arms)
            if overlay_dir is not None and sample.kind == "mask_event" and overlays > 0:
                overlays -= 1
                save_overlay(
                    overlay_dir / f"{path.stem}_{sample.stamp_ns}.jpg", sample.frame, masks
                )
    return scores


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recordings", nargs="+", help="MCAP paths or globs")
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--every", type=int, default=150, help="also score every Nth camera frame")
    parser.add_argument("--overlays", type=int, default=12, help="overlay images to save")
    parser.add_argument("--output", type=Path, default=OUT)
    args = parser.parse_args(argv)

    paths = sorted({Path(p) for pattern in args.recordings for p in glob(pattern)})
    if not paths:
        raise SystemExit("No recordings matched")
    overlay_dir = args.output / "overlays"
    overlay_dir.mkdir(parents=True, exist_ok=True)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    model, config = load_model(args.checkpoint, device)
    scores = score_recordings(paths, model, config, device, args.every, overlay_dir, args.overlays)
    if not any(s.kind == "mask_event" for s in scores):
        raise SystemExit(
            "No /field_mask matched a /camera/image frame. Record with "
            "[mcap] ignored_topics = [] so /camera/image is kept."
        )
    pd.DataFrame([dataclasses.asdict(s) for s in scores]).to_csv(
        args.output / "frames.csv", index=False
    )
    summary = summarize(scores)
    summary.to_csv(args.output / "summary.csv", index=False)
    print(summary.to_string(index=False, float_format=lambda v: f"{v:.4f}"))


if __name__ == "__main__":
    main()
