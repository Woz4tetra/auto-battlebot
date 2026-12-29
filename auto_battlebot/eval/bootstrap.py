"""Paired percentile bootstrap over ratios of totals."""

from __future__ import annotations

import numpy as np


def resample_index(units: int, resamples: int, seed: int) -> np.ndarray:
    """(resamples, units) draws with replacement, shared by every arm of a comparison."""
    return np.random.default_rng(seed).integers(0, units, size=(resamples, units))


def resample_ratio(
    numerators: np.ndarray, denominators: np.ndarray, index: np.ndarray
) -> np.ndarray:
    """Ratio sum(num)/sum(den) over each resampled unit set; nan where den == 0."""
    n = numerators[index].sum(axis=1)
    d = denominators[index].sum(axis=1)
    return np.where(d > 0, n / np.where(d > 0, d, 1.0), np.nan)


def percentile_interval(samples: np.ndarray, alpha: float) -> tuple[float, float]:
    """Interval over the defined samples; (nan, nan) when none is defined."""
    if np.all(np.isnan(samples)):
        return float("nan"), float("nan")
    low, high = np.nanpercentile(samples, [100 * alpha / 2, 100 * (1 - alpha / 2)])
    return float(low), float(high)


def verdict(delta: float, low: float, high: float, higher_is_better: bool) -> str:
    """better, worse, ns, or n/a when the interval is undefined."""
    if np.isnan(low):
        return "n/a"
    if low > 0 or high < 0:
        return "better" if (delta > 0) == higher_is_better else "worse"
    return "ns"
