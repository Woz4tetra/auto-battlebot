"""run_significance must keep reproducing the table recorded before its helpers were shared."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import pandas as pd

from auto_battlebot.eval.dataset import LEVELS
from auto_battlebot.eval.significance import run_significance

GOLDEN = Path(__file__).parent / "data" / "significance_golden.csv"
FRAMES = 24


def frame_stats(seed: int, hit_rate: float, keypoint_frames: int) -> dict:
    rng = np.random.default_rng(seed)
    boxes = rng.integers(1, 4, FRAMES)
    detections = {}
    for level in LEVELS:
        tp = rng.binomial(boxes, hit_rate)
        wrong = rng.binomial(boxes - tp, 0.3)
        detections[level] = {
            "tp": tp.astype(float),
            "wrong": wrong.astype(float),
            "fn": (boxes - tp - wrong).astype(float),
            "fp": rng.integers(0, 2, FRAMES).astype(float),
        }
    counted = np.zeros(FRAMES)
    counted[:keypoint_frames] = 2.0
    keypoints = {
        "err_sum": rng.uniform(1.0, 9.0, FRAMES) * counted,
        "err_cnt": counted,
        "pck_cnt": rng.integers(0, 3, FRAMES) * (counted > 0),
        "head_err_sum": rng.uniform(0.0, 20.0, FRAMES) * (counted > 0),
        "head_cnt": (counted > 0).astype(float),
        "head_correct": rng.integers(0, 2, FRAMES) * (counted > 0),
    }
    return {"n_frames": FRAMES, "pr": detections, "kp": keypoints}


def significance_table() -> pd.DataFrame:
    stats = {
        "base": frame_stats(1, 0.55, keypoint_frames=2),
        "strong": frame_stats(2, 0.95, keypoint_frames=20),
        "weak": frame_stats(3, 0.15, keypoint_frames=20),
        "no_keypoints": frame_stats(4, 0.55, keypoint_frames=0),
    }
    args = argparse.Namespace(seed=7, bootstrap=400, alpha=0.05)
    return run_significance(stats, "base", args)


def test_output_matches_the_recorded_table() -> None:
    golden = pd.read_csv(GOLDEN, keep_default_na=False, na_values=["nan"])
    table = significance_table()
    assert set(table["verdict"]) == {"better", "worse", "ns", "n/a"}
    for column in ("candidate", "baseline", "level", "metric", "verdict"):
        assert table[column].tolist() == golden[column].tolist()
    for column in ("baseline_val", "candidate_val", "delta", "ci_low", "ci_high"):
        np.testing.assert_allclose(
            table[column].to_numpy(dtype=float), golden[column].to_numpy(dtype=float), rtol=1e-12
        )
