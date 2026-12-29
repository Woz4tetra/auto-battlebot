"""Append-only Parquet store of metric totals, one file per scored run."""

from __future__ import annotations

import datetime
import os
import tempfile
from collections import Counter
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import TypeVar
from urllib.parse import quote

import pandas as pd
import pyarrow as pa
import pyarrow.parquet as pq

from auto_battlebot.eval.nav.contract import Direction, MetricTotal, UnitTotals
from auto_battlebot.eval.nav.scenario_key import ScenarioKey, Split
from auto_battlebot.json_types import ParsedTable, as_dict, as_float, as_list, as_str
from auto_battlebot.paths import REPO_ROOT

DEFAULT_STORE = REPO_ROOT / "data" / "nav_eval" / "store"

T = TypeVar("T")


class StoreError(ValueError):
    """A run the store refuses to write, or cannot find or read."""


@dataclass(frozen=True)
class RunInfo:
    """What produced a run. A controller without a policy bundle has an empty bundle_hash."""

    run_id: str
    ran_at: datetime.datetime
    controller: str
    bundle_hash: str
    git_hash: str
    sim_hash: str
    drive_mode: str

    def __post_init__(self) -> None:
        for name in ("run_id", "controller", "git_hash", "drive_mode"):
            if not getattr(self, name):
                raise ValueError(f"run {self.run_id!r}: {name} is empty")
        if self.ran_at.tzinfo is None:
            raise ValueError(f"run {self.run_id!r}: ran_at needs a timezone")


@dataclass(frozen=True)
class ResultRow:
    """The totals of one scenario or bout of one run."""

    run: RunInfo
    scenario: ScenarioKey
    totals: UnitTotals

    def __post_init__(self) -> None:
        if (self.scenario.split is Split.FIELD) != (self.run.sim_hash == ""):
            raise ValueError(
                f"{self.scenario.scenario_id}: sim_hash must be empty for field bouts "
                "and set for simulated scenarios"
            )


def _required(name: str, kind: pa.DataType) -> pa.Field:
    return pa.field(name, kind, nullable=False)


_METRIC = pa.struct(
    [
        _required("name", pa.string()),
        _required("numerator", pa.float64()),
        _required("denominator", pa.float64()),
        _required("units", pa.string()),
        _required("better", pa.string()),
    ]
)

SCHEMA = pa.schema(
    [
        _required("run_id", pa.string()),
        _required("ran_at", pa.timestamp("us", tz="UTC")),
        _required("controller", pa.string()),
        _required("bundle_hash", pa.string()),
        _required("git_hash", pa.string()),
        _required("sim_hash", pa.string()),
        _required("drive_mode", pa.string()),
        _required("suite_hash", pa.string()),
        _required("scenario_id", pa.string()),
        _required("split", pa.string()),
        _required("groups", pa.list_(_required("element", pa.string()))),
        _required("unit_id", pa.string()),
        _required("metric_version", pa.string()),
        _required("metrics", pa.list_(_required("element", _METRIC))),
    ]
)


def _table(rows: Sequence[ResultRow]) -> pa.Table:
    return pa.Table.from_pylist(
        [
            {
                "run_id": row.run.run_id,
                "ran_at": row.run.ran_at,
                "controller": row.run.controller,
                "bundle_hash": row.run.bundle_hash,
                "git_hash": row.run.git_hash,
                "sim_hash": row.run.sim_hash,
                "drive_mode": row.run.drive_mode,
                "suite_hash": row.scenario.suite_hash,
                "scenario_id": row.scenario.scenario_id,
                "split": row.scenario.split.value,
                "groups": list(row.scenario.groups),
                "unit_id": row.totals.unit_id,
                "metric_version": row.totals.metric_version,
                "metrics": [
                    {
                        "name": metric.name,
                        "numerator": float(metric.numerator),
                        "denominator": float(metric.denominator),
                        "units": metric.units,
                        "better": metric.better.value,
                    }
                    for metric in row.totals.metrics
                ],
            }
            for row in rows
        ],
        schema=SCHEMA,
    )


def _parse_metric(record: ParsedTable) -> MetricTotal:
    return MetricTotal(
        name=as_str(record["name"]),
        numerator=as_float(record["numerator"]),
        denominator=as_float(record["denominator"]),
        units=as_str(record["units"]),
        better=Direction(as_str(record["better"])),
    )


def _parse_row(record: ParsedTable) -> ResultRow:
    ran_at = record["ran_at"]
    if not isinstance(ran_at, datetime.datetime):
        raise TypeError(f"ran_at: expected datetime, got {type(ran_at).__name__}")
    return ResultRow(
        run=RunInfo(
            run_id=as_str(record["run_id"]),
            ran_at=ran_at.astimezone(datetime.timezone.utc),
            controller=as_str(record["controller"]),
            bundle_hash=as_str(record["bundle_hash"]),
            git_hash=as_str(record["git_hash"]),
            sim_hash=as_str(record["sim_hash"]),
            drive_mode=as_str(record["drive_mode"]),
        ),
        scenario=ScenarioKey(
            suite_hash=as_str(record["suite_hash"]),
            scenario_id=as_str(record["scenario_id"]),
            split=Split(as_str(record["split"])),
            groups=tuple(as_str(group) for group in as_list(record["groups"])),
        ),
        totals=UnitTotals(
            unit_id=as_str(record["unit_id"]),
            metric_version=as_str(record["metric_version"]),
            metrics=tuple(_parse_metric(as_dict(m)) for m in as_list(record["metrics"])),
        ),
    )


def _read(path: Path) -> list[ResultRow]:
    table = pq.read_table(path)
    if not table.schema.equals(SCHEMA):
        raise StoreError(f"{path}: schema differs from the store's")
    return [_parse_row(record) for record in table.to_pylist()]


def _only(run_id: str, name: str, values: Iterable[T]) -> T:
    distinct = set(values)
    if len(distinct) != 1:
        raise StoreError(f"run {run_id!r}: one run needs one {name}, got {len(distinct)}")
    return distinct.pop()


def _refuse_repeats(run_id: str, name: str, values: Sequence[str]) -> None:
    repeated = sorted(value for value, count in Counter(values).items() if count > 1)
    if repeated:
        raise StoreError(f"run {run_id!r}: repeated {name} {', '.join(repeated)}")


class ResultsStore:
    """A directory of run files. A run is identified by its run_id and metric_version."""

    def __init__(self, root: Path = DEFAULT_STORE) -> None:
        self.root = root

    def _path(self, run_id: str, metric_version: str) -> Path:
        return self.root / f"{quote(run_id, safe='')}@{quote(metric_version, safe='')}.parquet"

    def append(self, run: RunInfo, units: Sequence[tuple[ScenarioKey, UnitTotals]]) -> Path:
        """Write one complete run, or raise StoreError and leave the store unchanged."""
        if not units:
            raise StoreError(f"run {run.run_id!r} has no scenarios")
        rows = [ResultRow(run, scenario, totals) for scenario, totals in units]
        version = _only(run.run_id, "metric_version", (t.metric_version for _, t in units))
        _only(run.run_id, "suite_hash", (s.suite_hash for s, _ in units))
        _refuse_repeats(run.run_id, "scenario_id", [s.scenario_id for s, _ in units])
        _refuse_repeats(run.run_id, "unit_id", [t.unit_id for _, t in units])

        path = self._path(run.run_id, version)
        self.root.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=self.root, suffix=".partial") as partial:
            pq.write_table(_table(rows), partial.name)
            try:
                os.link(partial.name, path)
            except FileExistsError:
                raise StoreError(
                    f"run {run.run_id!r} with metric_version {version!r} is already stored"
                ) from None
        path.chmod(0o444)
        return path

    def rows(self) -> list[ResultRow]:
        """Every stored row, ordered by file name."""
        return [row for path in sorted(self.root.glob("*.parquet")) for row in _read(path)]

    def run(self, run_id: str, metric_version: str | None = None) -> list[ResultRow]:
        """One run's rows; metric_version may be omitted when the run was scored once."""
        prefix = f"{quote(run_id, safe='')}@"
        paths = [p for p in sorted(self.root.glob("*.parquet")) if p.name.startswith(prefix)]
        if metric_version is not None:
            paths = [p for p in paths if p == self._path(run_id, metric_version)]
        if not paths:
            scored = "" if metric_version is None else f" with metric_version {metric_version!r}"
            raise StoreError(f"no run {run_id!r}{scored} in {self.root}")
        if len(paths) > 1:
            versions = ", ".join(_read(p)[0].totals.metric_version for p in paths)
            raise StoreError(f"run {run_id!r} has several metric_versions, name one: {versions}")
        return _read(paths[0])


def totals_frame(rows: Iterable[ResultRow]) -> pd.DataFrame:
    """One row per scenario and metric, for pandas queries; divide sums, never average rates."""
    records = [
        {
            "run_id": row.run.run_id,
            "ran_at": row.run.ran_at,
            "controller": row.run.controller,
            "bundle_hash": row.run.bundle_hash,
            "git_hash": row.run.git_hash,
            "sim_hash": row.run.sim_hash,
            "drive_mode": row.run.drive_mode,
            "suite_hash": row.scenario.suite_hash,
            "scenario_id": row.scenario.scenario_id,
            "split": row.scenario.split.value,
            "groups": row.scenario.groups,
            "unit_id": row.totals.unit_id,
            "metric_version": row.totals.metric_version,
            "metric": metric.name,
            "numerator": metric.numerator,
            "denominator": metric.denominator,
            "units": metric.units,
            "better": metric.better.value,
        }
        for row in rows
        for metric in row.totals.metrics
    ]
    return pd.DataFrame.from_records(records)
