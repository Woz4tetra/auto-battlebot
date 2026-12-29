"""Scenarios and recordings shared between splits."""

from __future__ import annotations

import datetime
import hashlib
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass, replace
from itertools import combinations
from pathlib import Path

import numpy as np

from auto_battlebot.eval.nav.scenario_key import Split
from auto_battlebot.eval.nav.suite.table import ScenarioRow, Source, canonical_line
from auto_battlebot.paths import REPO_ROOT

TRAINING_TRACKS = REPO_ROOT / "simulation/opponent_tracks/replay_tracks.npz"
STEM_TIME_FORMAT = "%Y-%m-%dT%H-%M-%S"
STEM_TIME_CHARS = 19


@dataclass(frozen=True)
class SplitSource:
    """A recorded track and the split that already uses it."""

    split: Split
    source: Source


@dataclass(frozen=True)
class Overlap:
    """Two users of the same material in different splits."""

    kind: str
    first: str
    second: str


def parameters(row: ScenarioRow) -> str:
    """The row's seed and conditions, without its name, split or tier."""
    return canonical_line(replace(row, scenario_id="any", split=Split.EVAL, smoke=False).to_json())


def track_sha256(track: np.ndarray, rate_hz: float) -> str:
    """Content hash of an (N, 3) opponent track of normalized x, y and yaw."""
    digest = hashlib.sha256(f"{track.shape} {float(rate_hz)}".encode())
    digest.update(np.ascontiguousarray(track, dtype="<f4").tobytes())
    return digest.hexdigest()


def known_sources(path: Path = TRAINING_TRACKS) -> list[SplitSource]:
    """The replay tracks training and stage EVAL already draw from."""
    with np.load(path) as data:
        tracks, lengths, held_back = data["tracks"], data["lengths"], data["holdout"]
        names, rate_hz = data["names"], float(data["rate_hz"])
    out = []
    for track, length, evaluated, name in zip(tracks, lengths, held_back, names, strict=True):
        recording = str(name).split(":")[0]
        started = datetime.datetime.strptime(recording[:STEM_TIME_CHARS], STEM_TIME_FORMAT)
        source = Source(
            recording=recording,
            sha256=track_sha256(track[:length], rate_hz),
            started_at=started.isoformat(),
            duration_s=float(length) / rate_hz,
        )
        out.append(SplitSource(Split.EVAL if evaluated else Split.TRAIN, source))
    return out


def _same_time(a: Source, b: Source) -> bool:
    start_a, start_b = (datetime.datetime.fromisoformat(s.started_at) for s in (a, b))
    end_a = start_a + datetime.timedelta(seconds=a.duration_s)
    end_b = start_b + datetime.timedelta(seconds=b.duration_s)
    return start_a < end_b and start_b < end_a


SOURCE_CHECKS: dict[str, Callable[[Source, Source], bool]] = {
    "source content": lambda a, b: a.sha256 == b.sha256,
    "source recording": lambda a, b: a.recording == b.recording,
    "source session time": _same_time,
}


def _shared_scenarios(rows: Sequence[ScenarioRow]) -> Iterable[Overlap]:
    checks: dict[str, Callable[[ScenarioRow], str]] = {
        "scenario id": lambda r: r.scenario_id,
        "seed and parameters": parameters,
    }
    for kind, key in checks.items():
        seen: dict[str, list[ScenarioRow]] = {}
        for row in rows:
            seen.setdefault(key(row), []).append(row)
        for users in seen.values():
            for a, b in combinations(users, 2):
                if a.split is not b.split:
                    yield Overlap(kind, _label(a), _label(b))


def _label(row: ScenarioRow) -> str:
    return f"{row.split.value} {row.scenario_id}"


def split_overlaps(
    rows: Sequence[ScenarioRow], sources: Iterable[SplitSource] = ()
) -> list[Overlap]:
    """Everything shared between splits, within `rows` and against tracks already in use."""
    used: dict[SplitSource, str] = {
        s: f"{s.split.value} track {s.source.recording}" for s in sources
    }
    for row in rows:
        if row.source is not None:
            used.setdefault(SplitSource(row.split, row.source), _label(row))
    found = list(_shared_scenarios(rows))
    for (a, first), (b, second) in combinations(used.items(), 2):
        if a.split is not b.split:
            kind = next((k for k, same in SOURCE_CHECKS.items() if same(a.source, b.source)), None)
            if kind is not None:
                found.append(Overlap(kind, first, second))
    return found
