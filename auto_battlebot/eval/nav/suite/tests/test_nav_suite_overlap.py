from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from auto_battlebot.eval.nav.scenario_key import Split
from auto_battlebot.eval.nav.suite.overlap import (
    Overlap,
    SplitSource,
    known_sources,
    split_overlaps,
    track_sha256,
)
from auto_battlebot.eval.nav.suite.table import Opponent, ScenarioRow, Source, load_suite

TRAINED = Source("session_a", "a" * 64, "2030-01-01T10:00:00", 300.0)
OTHER_DAY = Source("session_b", "b" * 64, "2030-02-01T10:00:00", 300.0)


@pytest.fixture(scope="module")
def row() -> ScenarioRow:
    return load_suite("nav_suite_v1").rows[0]


def _replay(row: ScenarioRow, name: str, split: Split, source: Source, seed: int) -> ScenarioRow:
    return replace(
        row, scenario_id=name, split=split, opponent=Opponent.REPLAY, source=source, seed=seed
    )


def _kinds(found: list[Overlap]) -> list[str]:
    return [o.kind for o in found]


def test_the_published_suite_shares_nothing_with_the_tracks_in_use() -> None:
    assert split_overlaps(load_suite("nav_suite_v1").rows, known_sources()) == []


def test_a_shared_scenario_id_is_found(row: ScenarioRow) -> None:
    other = replace(row, split=Split.TRAIN, seed=row.seed + 1)
    found = split_overlaps([row, other])
    assert found == [Overlap("scenario id", f"eval {row.scenario_id}", f"train {row.scenario_id}")]


def test_a_shared_seed_and_parameters_are_found_under_another_id(row: ScenarioRow) -> None:
    copy = replace(row, scenario_id="copy", split=Split.TRAIN, smoke=not row.smoke)
    assert _kinds(split_overlaps([row, copy])) == ["seed and parameters"]
    assert split_overlaps([row, replace(copy, seed=row.seed + 1)]) == []
    assert split_overlaps([row, replace(copy, latency_s=0.05)]) == []


def test_material_reused_inside_one_split_is_not_an_overlap(row: ScenarioRow) -> None:
    rows = [_replay(row, f"r{i}", Split.HOLDOUT, TRAINED, i) for i in range(3)]
    assert split_overlaps(rows) == []


@pytest.mark.parametrize(
    ("source", "kind"),
    [
        (replace(OTHER_DAY, sha256=TRAINED.sha256), "source content"),
        (replace(OTHER_DAY, recording=TRAINED.recording), "source recording"),
        (replace(OTHER_DAY, started_at="2030-01-01T10:04:59"), "source session time"),
    ],
)
def test_a_shared_source_is_found(row: ScenarioRow, source: Source, kind: str) -> None:
    held_out = _replay(row, "held-out", Split.HOLDOUT, source, 2)
    trained = _replay(row, "trained", Split.TRAIN, TRAINED, 1)
    assert split_overlaps([trained, held_out]) == [
        Overlap(kind, "train trained", "holdout held-out")
    ]
    assert split_overlaps([held_out], [SplitSource(Split.TRAIN, TRAINED)]) == [
        Overlap(kind, "train track session_a", "holdout held-out")
    ]


def test_separate_sessions_do_not_overlap(row: ScenarioRow) -> None:
    held_out = _replay(row, "held-out", Split.HOLDOUT, OTHER_DAY, 2)
    adjacent = replace(OTHER_DAY, started_at="2030-01-01T10:05:00")
    assert split_overlaps([held_out], [SplitSource(Split.TRAIN, TRAINED)]) == []
    assert (
        split_overlaps([replace(held_out, source=adjacent)], [SplitSource(Split.TRAIN, TRAINED)])
        == []
    )


def test_every_recording_already_in_use_is_refused_as_held_out(row: ScenarioRow) -> None:
    known = known_sources()
    assert {s.split for s in known} == {Split.TRAIN, Split.EVAL}
    for used in known:
        renamed = replace(used.source, recording="2031-01-01T00-00-00_mk3_drive")
        held_out = _replay(row, "held-out", Split.HOLDOUT, renamed, 2)
        assert "source content" in _kinds(split_overlaps([held_out], known))
        reexported = replace(renamed, sha256="c" * 64)
        held_out = replace(held_out, source=reexported)
        assert "source session time" in _kinds(split_overlaps([held_out], known))


def test_known_sources_follow_the_training_flag(tmp_path: Path) -> None:
    tracks = np.arange(2 * 100 * 3, dtype=np.float32).reshape(2, 100, 3)
    path = tmp_path / "tracks.npz"
    np.savez(
        path,
        tracks=tracks,
        lengths=np.array([100, 50]),
        holdout=np.array([False, True]),
        names=np.array(["2030-01-01T10-00-00_CAM:THEIRS", "2030-02-01T10-00-00_CAM:THEIRS"]),
        rate_hz=50.0,
    )
    trained, evaluated = known_sources(path)
    assert (trained.split, evaluated.split) == (Split.TRAIN, Split.EVAL)
    assert evaluated.source == Source(
        "2030-02-01T10-00-00_CAM", track_sha256(tracks[1, :50], 50.0), "2030-02-01T10:00:00", 1.0
    )


def test_track_hash_follows_content() -> None:
    track = np.random.default_rng(0).random((50, 3)).astype(np.float32)
    assert track_sha256(track, 50.0) == track_sha256(np.asfortranarray(track), 50)
    assert track_sha256(track, 50.0) != track_sha256(track, 25.0)
    assert track_sha256(track, 50.0) != track_sha256(track[:-1], 50.0)
