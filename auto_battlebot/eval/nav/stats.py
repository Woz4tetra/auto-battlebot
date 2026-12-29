"""Paired bootstrap of a candidate against a baseline over whole scenarios or bout pairs."""

from __future__ import annotations

from collections import Counter
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from enum import Enum

import numpy as np

from auto_battlebot.eval import bootstrap
from auto_battlebot.eval.nav.contract import Direction, MetricTotal
from auto_battlebot.eval.nav.store import ResultRow, totals_frame

MIN_VERDICT_PAIRS = 10
MAX_UNDEFINED_SHARE = 0.01


class PairingError(ValueError):
    """Runs that must not be compared; the message names the field that differs."""


class Verdict(str, Enum):
    BETTER = "better"
    WORSE = "worse"
    NOT_SIGNIFICANT = "ns"
    UNDEFINED = "n/a"
    PROVISIONAL = "provisional"
    UNGATED = "ungated"


@dataclass(frozen=True)
class BootstrapSettings:
    seed: int = 0
    resamples: int = 10_000
    alpha: float = 0.05

    def __post_init__(self) -> None:
        if self.resamples < 1 or not 0 < self.alpha < 1:
            raise ValueError("resamples must be positive and alpha between 0 and 1")


@dataclass(frozen=True)
class Arm:
    """One side of a comparison, pooled over its runs."""

    run_ids: tuple[str, ...]
    controller: str
    bundle_hash: str
    drive_mode: str
    git_hashes: tuple[str, ...]


@dataclass(frozen=True)
class MetricDelta:
    """Candidate minus baseline for one metric in one group; group None pools every scenario."""

    group: str | None
    metric: str
    units: str
    better: Direction
    pairs: int
    defined_pairs: int
    baseline: float
    candidate: float
    ci_low: float
    ci_high: float
    undefined_resamples: int
    verdict: Verdict

    @property
    def delta(self) -> float:
        return self.candidate - self.baseline


@dataclass(frozen=True)
class Comparison:
    candidate: Arm
    baseline: Arm
    suite_hash: str
    sim_hash: str
    metric_version: str
    split_counts: tuple[tuple[str, int], ...]
    settings: BootstrapSettings
    deltas: tuple[MetricDelta, ...]


@dataclass(frozen=True)
class MetricRate:
    """One run's rate for one metric, with the bootstrap interval over its scenarios."""

    metric: str
    units: str
    better: Direction
    rate: float
    ci_low: float
    ci_high: float


@dataclass(frozen=True)
class _Totals:
    """Numerators and denominators as (scenario, metric) arrays."""

    numerators: np.ndarray
    denominators: np.ndarray

    def samples(self, metric: int, members: np.ndarray, index: np.ndarray) -> np.ndarray:
        return bootstrap.resample_ratio(
            self.numerators[:, metric] * members, self.denominators[:, metric] * members, index
        )

    def rate(self, metric: int, members: np.ndarray) -> float:
        everything = np.arange(len(members))[None, :]
        return float(self.samples(metric, members, everything)[0])


_SHARED_FIELDS: tuple[tuple[str, Callable[[ResultRow], str]], ...] = (
    ("suite_hash", lambda row: row.scenario.suite_hash),
    ("sim_hash", lambda row: row.run.sim_hash),
    ("metric_version", lambda row: row.totals.metric_version),
)

_ARM_FIELDS: tuple[tuple[str, Callable[[ResultRow], str]], ...] = (
    *_SHARED_FIELDS,
    ("controller", lambda row: row.run.controller),
    ("bundle_hash", lambda row: row.run.bundle_hash),
    ("drive_mode", lambda row: row.run.drive_mode),
)


def _by_scenario(name: str, rows: Sequence[ResultRow]) -> dict[str, ResultRow]:
    """The arm's rows sorted by scenario, after refusing a mixed or repeated arm."""
    if not rows:
        raise PairingError(f"{name} has no rows")
    for field, read in _ARM_FIELDS:
        values = sorted({read(row) for row in rows})
        if len(values) > 1:
            raise PairingError(f"{name} mixes {field} values: {', '.join(map(repr, values))}")
    counts = Counter(row.scenario.scenario_id for row in rows)
    repeated = sorted(scenario for scenario, count in counts.items() if count > 1)
    if repeated:
        raise PairingError(f"{name} repeats scenario_id {', '.join(repeated)}")
    return {
        row.scenario.scenario_id: row for row in sorted(rows, key=lambda r: r.scenario.scenario_id)
    }


def _metric_definitions(row: ResultRow) -> dict[str, tuple[str, Direction]]:
    return {metric.name: (metric.units, metric.better) for metric in row.totals.metrics}


def _refuse_mismatch(where: str, field: str, candidate: str, baseline: str) -> None:
    if candidate != baseline:
        raise PairingError(
            f"cannot pair{where}: {field} differs (candidate {candidate!r}, baseline {baseline!r})"
        )


def _refuse_incompatible(candidate: dict[str, ResultRow], baseline: dict[str, ResultRow]) -> None:
    first_candidate, first_baseline = next(iter(candidate.values())), next(iter(baseline.values()))
    for field, read in _SHARED_FIELDS:
        _refuse_mismatch("", field, read(first_candidate), read(first_baseline))
    shared_runs = {r.run.run_id for r in candidate.values()} & {
        r.run.run_id for r in baseline.values()
    }
    if shared_runs:
        raise PairingError(f"run_id {', '.join(sorted(shared_runs))} is on both sides")
    if candidate.keys() != baseline.keys():
        only_candidate = sorted(candidate.keys() - baseline.keys())
        only_baseline = sorted(baseline.keys() - candidate.keys())
        raise PairingError(
            f"cannot pair: scenario_id differs (only in candidate {only_candidate}, "
            f"only in baseline {only_baseline})"
        )
    for scenario_id, row in candidate.items():
        other = baseline[scenario_id]
        where = f" {scenario_id}"
        _refuse_mismatch(where, "split", row.scenario.split.value, other.scenario.split.value)
        _refuse_mismatch(
            where, "groups", ", ".join(row.scenario.groups), ", ".join(other.scenario.groups)
        )
        ours, theirs = _metric_definitions(row), _metric_definitions(other)
        _refuse_mismatch(where, "metrics", ", ".join(sorted(ours)), ", ".join(sorted(theirs)))


def _metrics(rows: Sequence[ResultRow]) -> list[MetricTotal]:
    """Each metric once, in the scorer's order, refusing one whose definition varies."""
    seen: dict[str, MetricTotal] = {}
    for row in rows:
        for metric in row.totals.metrics:
            known = seen.setdefault(metric.name, metric)
            if known.units != metric.units:
                raise PairingError(
                    f"units of {metric.name} differ: {known.units!r}, {metric.units!r}"
                )
            if known.better is not metric.better:
                raise PairingError(
                    f"direction of {metric.name} differs: "
                    f"{known.better.value!r}, {metric.better.value!r}"
                )
    if not seen:
        raise PairingError("the rows hold no metrics")
    return list(seen.values())


def _totals(rows: dict[str, ResultRow], metrics: Sequence[MetricTotal]) -> _Totals:
    """A metric the scenario did not report contributes nothing to either total."""
    frame = totals_frame(rows.values())
    names = [metric.name for metric in metrics]

    def table(column: str) -> np.ndarray:
        wide = frame.pivot(index="scenario_id", columns="metric", values=column)
        filled = wide.reindex(index=list(rows), columns=names).fillna(0.0)
        return np.asarray(filled, dtype=float)

    return _Totals(table("numerator"), table("denominator"))


def _arm(rows: dict[str, ResultRow]) -> Arm:
    first = next(iter(rows.values())).run
    return Arm(
        run_ids=tuple(sorted({row.run.run_id for row in rows.values()})),
        controller=first.controller,
        bundle_hash=first.bundle_hash,
        drive_mode=first.drive_mode,
        git_hashes=tuple(sorted({row.run.git_hash for row in rows.values()})),
    )


def _judge(
    better: Direction,
    delta: float,
    interval: tuple[float, float],
    defined_pairs: int,
    undefined_share: float,
) -> Verdict:
    if better is Direction.UNGATED:
        return Verdict.UNGATED
    if undefined_share > MAX_UNDEFINED_SHARE:
        return Verdict.UNDEFINED
    if defined_pairs < MIN_VERDICT_PAIRS:
        return Verdict.PROVISIONAL
    return Verdict(bootstrap.verdict(delta, *interval, better is Direction.HIGHER))


def compare(
    candidate_rows: Sequence[ResultRow],
    baseline_rows: Sequence[ResultRow],
    settings: BootstrapSettings = BootstrapSettings(),
) -> Comparison:
    """Pair the arms by scenario_id and bootstrap every metric, pooled and per group."""
    candidate = _by_scenario("candidate", candidate_rows)
    baseline = _by_scenario("baseline", baseline_rows)
    _refuse_incompatible(candidate, baseline)
    metrics = _metrics([*candidate.values(), *baseline.values()])
    ours, theirs = _totals(candidate, metrics), _totals(baseline, metrics)
    index = bootstrap.resample_index(len(candidate), settings.resamples, settings.seed)
    scenarios = [row.scenario for row in candidate.values()]

    def delta_for(group: str | None, members: np.ndarray, column: int) -> MetricDelta:
        metric = metrics[column]
        samples = ours.samples(column, members, index) - theirs.samples(column, members, index)
        undefined = int(np.isnan(samples).sum())
        interval = bootstrap.percentile_interval(samples, settings.alpha)
        defined = (ours.denominators[:, column] > 0) & (theirs.denominators[:, column] > 0)
        defined_pairs = int((defined & members).sum())
        rate, reference = ours.rate(column, members), theirs.rate(column, members)
        return MetricDelta(
            group=group,
            metric=metric.name,
            units=metric.units,
            better=metric.better,
            pairs=int(members.sum()),
            defined_pairs=defined_pairs,
            baseline=reference,
            candidate=rate,
            ci_low=interval[0],
            ci_high=interval[1],
            undefined_resamples=undefined,
            verdict=_judge(
                metric.better,
                rate - reference,
                interval,
                defined_pairs,
                undefined / settings.resamples,
            ),
        )

    names = sorted({group for scenario in scenarios for group in scenario.groups})
    members_of: list[tuple[str | None, np.ndarray]] = [(None, np.ones(len(scenarios), dtype=bool))]
    members_of += [(name, np.array([name in s.groups for s in scenarios])) for name in names]
    first = scenarios[0]
    return Comparison(
        candidate=_arm(candidate),
        baseline=_arm(baseline),
        suite_hash=first.suite_hash,
        sim_hash=next(iter(candidate.values())).run.sim_hash,
        metric_version=next(iter(candidate.values())).totals.metric_version,
        split_counts=tuple(sorted(Counter(s.split.value for s in scenarios).items())),
        settings=settings,
        deltas=tuple(
            delta_for(group, members, column)
            for group, members in members_of
            for column in range(len(metrics))
        ),
    )


def run_rates(
    rows: Sequence[ResultRow], settings: BootstrapSettings = BootstrapSettings()
) -> list[MetricRate]:
    """One run's rates over all of its scenarios, each with its own unpaired interval."""
    run = _by_scenario("run", rows)
    metrics = _metrics(list(run.values()))
    totals = _totals(run, metrics)
    index = bootstrap.resample_index(len(run), settings.resamples, settings.seed)
    everything = np.ones(len(run), dtype=bool)
    rates = []
    for column, metric in enumerate(metrics):
        low, high = bootstrap.percentile_interval(
            totals.samples(column, everything, index), settings.alpha
        )
        rates.append(
            MetricRate(
                metric.name,
                metric.units,
                metric.better,
                totals.rate(column, everything),
                low,
                high,
            )
        )
    return rates
