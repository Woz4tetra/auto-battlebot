from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np
import pytest
import torch

from auto_battlebot.recording import mcap_write
from auto_battlebot.segmentation import recorded_mask_agreement as rma
from auto_battlebot.segmentation.model_config import ModelConfig

WIDTH, HEIGHT = 64, 48
FRAME_STAMPS = [1_000_000_000 + i * 16_666_667 for i in range(6)]
MASK_STAMP = FRAME_STAMPS[3]
CONFIG = ModelConfig(backbone="fake", image_size=32, pad_size=4, num_classes=2)


class RedIsField(torch.nn.Module):
    """Field where input channel 0 beats channel 2, so RGB and BGR arms disagree."""

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        field = x[:, 0] - x[:, 2]
        return torch.stack([torch.zeros_like(field), field], dim=1)


def red_left_blue_right() -> np.ndarray:
    frame = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
    frame[:, : WIDTH // 2, 2] = 255
    frame[:, WIDTH // 2 :, 0] = 255
    return frame


def png(image: np.ndarray) -> bytes:
    ok, encoded = cv2.imencode(".png", image)
    assert ok
    return encoded.tobytes()


def field_mask_overlay(frame: np.ndarray, field: np.ndarray) -> np.ndarray:
    colorized = np.zeros_like(frame)
    colorized[field.astype(bool), 1] = 255
    return cv2.addWeighted(frame, 0.5, colorized, 0.5, 0.0)


@pytest.fixture
def recording(tmp_path: Path) -> Path:
    path = tmp_path / "live.mcap"
    frame = red_left_blue_right()
    left_half = np.zeros((HEIGHT, WIDTH), np.uint8)
    left_half[:, : WIDTH // 2] = 1
    with mcap_write.McapWriter(path) as writer:
        for stamp in FRAME_STAMPS:
            image = mcap_write.compressed_image(stamp, "camera", png(frame), fmt="png")
            writer.log("/camera/image", image, stamp)
            if stamp == MASK_STAMP:
                overlay = png(field_mask_overlay(frame, left_half))
                mask = mcap_write.compressed_image(stamp, "camera_world", overlay, fmt="png")
                writer.log("/field_mask", mask, stamp + 1)
    return path


def test_recovers_the_floor_pixels_from_the_overlay() -> None:
    frame = red_left_blue_right()
    field = np.zeros((HEIGHT, WIDTH), np.uint8)
    field[10:30, 5:40] = 1
    recovered = rma.recover_deployed_mask(field_mask_overlay(frame, field), frame)
    assert np.array_equal(recovered, field)


def test_pairs_each_field_mask_with_its_frame_and_samples_every_nth(recording: Path) -> None:
    samples = list(rma.samples_from(recording, every=4))
    kinds = [(s.kind, s.stamp_ns) for s in samples]
    assert ("mask_event", MASK_STAMP) in kinds
    assert [stamp for kind, stamp in kinds if kind == "sample"] == [
        FRAME_STAMPS[0],
        FRAME_STAMPS[4],
    ]
    event = next(s for s in samples if s.kind == "mask_event")
    assert event.recorded_overlay is not None


def test_rgb_arms_match_a_mask_recorded_from_rgb_input(recording: Path) -> None:
    device = torch.device("cpu")
    scores = rma.score_recordings([recording], RedIsField(), CONFIG, device, every=1000)
    recorded = {s.arm: s.iou_vs_recorded for s in scores if s.kind == "mask_event"}
    assert len(recorded) == 8
    for arm, value in recorded.items():
        if arm.startswith("rgb,"):
            assert value > 0.9, arm
        else:
            assert value < 0.1, arm
    summary = rma.summarize(scores)
    assert set(summary["kind"]) == {"mask_event", "sample"}


def test_main_writes_csvs_under_the_output_dir(
    recording: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(rma, "load_model", lambda checkpoint, device: (RedIsField(), CONFIG))
    out = tmp_path / "out"
    rma.main([str(recording), "--checkpoint", "unused.pth", "--output", str(out)])
    assert (out / "frames.csv").exists()
    assert (out / "summary.csv").exists()
    assert len(list((out / "overlays").iterdir())) == 1


def test_main_explains_a_recording_without_camera_images(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(rma, "load_model", lambda checkpoint, device: (RedIsField(), CONFIG))
    path = tmp_path / "no_images.mcap"
    frame = red_left_blue_right()
    with mcap_write.McapWriter(path) as writer:
        mask = mcap_write.compressed_image(MASK_STAMP, "camera_world", png(frame), fmt="png")
        writer.log("/field_mask", mask, MASK_STAMP)
    with pytest.raises(SystemExit, match="ignored_topics"):
        rma.main([str(path), "--checkpoint", "unused.pth", "--output", str(tmp_path / "out")])
