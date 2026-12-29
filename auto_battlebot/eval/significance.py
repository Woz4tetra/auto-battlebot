"""Paired bootstrap of candidates against the baseline."""

from __future__ import annotations

import argparse

import numpy as np
import pandas as pd

from auto_battlebot.eval.bootstrap import (
    percentile_interval,
    resample_index,
    resample_ratio,
    verdict,
)
from auto_battlebot.eval.dataset import LEVELS
from auto_battlebot.eval.metrics import (
    HEADING_ACC_KEY,
    PCK_KEY,
    keypoint_metrics_from_stats,
)

HIGHER_IS_BETTER = {
    "recall",
    "precision",
    "f1",
    "localization_recall",
    PCK_KEY,
    HEADING_ACC_KEY,
}

DETECTION_METRICS = ("recall", "precision", "f1", "localization_recall")
KEYPOINT_METRICS = ("kp_err_px", PCK_KEY, "kp_heading_err_deg", HEADING_ACC_KEY)


def _metric_samples(stats: dict, metric: str, level: str, idx: np.ndarray) -> np.ndarray:
    """Bootstrap distribution of metric over the resamples in idx."""
    if metric in DETECTION_METRICS:
        c = stats["pr"][level]
        tp, fp, fn, wr = c["tp"], c["fp"], c["fn"], c["wrong"]
        if metric == "recall":
            return resample_ratio(tp, tp + wr + fn, idx)
        if metric == "precision":
            return resample_ratio(tp, tp + wr + fp, idx)
        if metric == "localization_recall":
            return resample_ratio(tp + wr, tp + wr + fn, idx)
        p = resample_ratio(tp, tp + wr + fp, idx)
        r = resample_ratio(tp, tp + wr + fn, idx)
        s = p + r
        return np.where(s > 0, 2 * p * r / np.where(s > 0, s, 1.0), 0.0)
    k = stats["kp"]
    if metric == "kp_err_px":
        return resample_ratio(k["err_sum"], k["err_cnt"], idx)
    if metric == PCK_KEY:
        return resample_ratio(k["pck_cnt"], k["err_cnt"], idx)
    if metric == "kp_heading_err_deg":
        return resample_ratio(k["head_err_sum"], k["head_cnt"], idx)
    if metric == HEADING_ACC_KEY:
        return resample_ratio(k["head_correct"], k["head_cnt"], idx)
    raise KeyError(metric)


def run_significance(
    stats_by_candidate: dict[str, dict], baseline: str, args: argparse.Namespace
) -> pd.DataFrame:
    """Paired-bootstrap each candidate against the baseline on the same resampled frames."""
    n = stats_by_candidate[baseline]["n_frames"]
    idx = resample_index(n, args.bootstrap, args.seed)
    full = np.arange(n)[None, :]

    plan = [(m, level) for level in LEVELS for m in DETECTION_METRICS]
    available = keypoint_metrics_from_stats(stats_by_candidate[baseline]["kp"])
    plan += [(m, "-") for m in KEYPOINT_METRICS if m in available]

    rows = []
    base = stats_by_candidate[baseline]
    for name, cand in stats_by_candidate.items():
        if name == baseline:
            continue
        for metric, level in plan:
            base_pt = float(_metric_samples(base, metric, level, full)[0])
            cand_pt = float(_metric_samples(cand, metric, level, full)[0])
            diff = _metric_samples(cand, metric, level, idx) - _metric_samples(
                base, metric, level, idx
            )
            lo, hi = percentile_interval(diff, args.alpha)
            rows.append(
                {
                    "candidate": name,
                    "baseline": baseline,
                    "level": level,
                    "metric": metric,
                    "baseline_val": base_pt,
                    "candidate_val": cand_pt,
                    "delta": cand_pt - base_pt,
                    "ci_low": lo,
                    "ci_high": hi,
                    "verdict": verdict(cand_pt - base_pt, lo, hi, metric in HIGHER_IS_BETTER),
                }
            )
    return pd.DataFrame(rows)
