from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path

import pytest

from auto_battlebot.eval.nav.scenario_key import ScenarioKey, Split
from auto_battlebot.eval.nav.suite.groups import (
    DIAGNOSTIC_GROUPS,
    REQUIRED_GROUPS,
    IncompleteCoverageError,
    groups_of,
    require_full_coverage,
    scenario_keys,
    verdict_blockers,
)
from auto_battlebot.eval.nav.suite.table import (
    PINNED_HASHES,
    SUITE_DIR,
    Opponent,
    ScenarioRow,
    Source,
    Start,
    Suite,
    SuiteError,
    load_suite,
    read_table,
)
from auto_battlebot.json_types import JsonObject

NAME = "nav_suite_v1"
TABLE = SUITE_DIR / f"{NAME}.jsonl"
SYNTHETIC_SOURCE = Source("synthetic", "0" * 64, "2030-01-01T00:00:00", 600.0)


@pytest.fixture(scope="module")
def suite() -> Suite:
    return load_suite(NAME)


def _raw() -> list[JsonObject]:
    return [json.loads(line) for line in TABLE.read_text().splitlines()]


def _write(tmp_path: Path, rows: list[JsonObject], indent: str = "") -> Path:
    path = tmp_path / f"{NAME}.jsonl"
    path.write_text("".join(indent + json.dumps(r) + "\n\n" for r in rows))
    return path


def _with_held_out(suite: Suite) -> Suite:
    held_out = replace(
        suite.rows[0],
        scenario_id="synthetic-held-out",
        split=Split.HOLDOUT,
        opponent=Opponent.REPLAY,
        source=SYNTHETIC_SOURCE,
    )
    return Suite.of("synthetic", [*suite.rows, held_out])


def test_hash_ignores_formatting_and_order(tmp_path: Path) -> None:
    rows = [dict(reversed(r.items())) for r in reversed(_raw())]
    for row in rows:
        row["episode_s"] = 20.0
        row["surface_grip"] = 1.0
    path = _write(tmp_path, rows, indent="  ")
    assert path.read_text() != TABLE.read_text()
    assert load_suite(NAME, tmp_path).suite_hash == PINNED_HASHES[NAME]


@pytest.mark.parametrize("column", sorted(_raw()[0]))
def test_hash_changes_with_every_column(suite: Suite, column: str) -> None:
    heavier = replace(suite.rows[0].opponent_draw, grip=9.0)
    replacements: JsonObject = {
        "scenario_id": "renamed",
        "split": "train",
        "start": "corner",
        "opponent": "static",
        "sensing": "other",
        "drive_mode": "direct_wheels",
        "robot": "mrs_buff_mk3",
        "opponent_robot": "mr_stabs_mk2",
        "our_pose": [0.1, 0.1, 0.1],
        "opponent_pose": [0.1, 0.1, 0.1],
        "opponent_draw": replace(suite.rows[0], opponent_draw=heavier).to_json()["opponent_draw"],
    }
    raw = suite.rows[0].to_json()
    value = raw[column]
    if column in replacements:
        raw[column] = replacements[column]
    elif column == "edge_gap":
        raw.update({"start": "wedge_in_edge_gap", "edge_gap": {"height_m": 0.1, "fillet_m": 0.1}})
    elif column == "source":
        source = {"recording": "a", "sha256": "b", "started_at": "c", "duration_s": 1}
        raw.update({"opponent": "replay", "source": source})
    elif isinstance(value, bool):
        raw[column] = not value
    else:
        assert isinstance(value, (int, float))
        raw[column] = value + 1
    edited = Suite.of(NAME, [ScenarioRow.from_json(raw), *suite.rows[1:]])
    assert edited.suite_hash != suite.suite_hash


def test_an_edited_table_is_refused_under_the_published_name(tmp_path: Path) -> None:
    rows = _raw()
    rows[5]["arena_m"] = 1.5001
    _write(tmp_path, rows)
    with pytest.raises(SuiteError, match="was edited.*new version name"):
        load_suite(NAME, tmp_path)


def test_a_removed_scenario_is_refused_under_the_published_name(tmp_path: Path) -> None:
    _write(tmp_path, _raw()[1:])
    with pytest.raises(SuiteError, match="was edited"):
        load_suite(NAME, tmp_path)


def test_every_table_in_the_package_is_published() -> None:
    assert {p.stem for p in SUITE_DIR.glob("*.jsonl")} == set(PINNED_HASHES)
    for name in PINNED_HASHES:
        load_suite(name)


def test_malformed_tables_are_refused(tmp_path: Path) -> None:
    first = _raw()[0]
    with pytest.raises(SuiteError, match="repeated scenario_id"):
        read_table(_write(tmp_path, [first, first]))
    with pytest.raises(SuiteError, match="unknown columns \\['extra'\\]"):
        read_table(_write(tmp_path, [{**first, "extra": 1}]))
    with pytest.raises(SuiteError, match="missing columns \\['seed'\\]"):
        read_table(_write(tmp_path, [{k: v for k, v in first.items() if k != "seed"}]))
    with pytest.raises(SuiteError, match="NaN"):
        read_table(_write(tmp_path, [{**first, "battery_v": float("nan")}]))
    with pytest.raises(SuiteError, match="repeats a column"):
        path = tmp_path / f"{NAME}.jsonl"
        path.write_text('{"seed": 1, "seed": 2}\n')
        read_table(path)


def test_six_groups_are_required_and_the_rest_are_diagnostics() -> None:
    assert list(REQUIRED_GROUPS) == [
        "open_floor",
        "near_wall",
        "corner",
        "wedge_in_edge_gap",
        "held_out_human",
        "low_battery",
    ]
    assert "facing_weapon" in DIAGNOSTIC_GROUPS
    assert not set(REQUIRED_GROUPS) & set(DIAGNOSTIC_GROUPS)


def test_group_membership_of_the_published_suite(suite: Suite) -> None:
    counts = {
        name: (
            sum(name in groups_of(r) for r in suite.rows),
            sum(name in groups_of(r) for r in suite.smoke()),
        )
        for name in (*REQUIRED_GROUPS, *DIAGNOSTIC_GROUPS)
    }
    assert counts == {
        "open_floor": (64, 16),
        "near_wall": (64, 16),
        "corner": (64, 16),
        "wedge_in_edge_gap": (64, 16),
        "held_out_human": (0, 0),
        "low_battery": (64, 16),
        "facing_weapon": (32, 8),
        "large_arena": (73, 18),
        "pursuit_opponent": (108, 29),
    }
    assert 64 <= len(suite.smoke()) <= 128


def test_each_row_yields_a_scenario_key(suite: Suite) -> None:
    keys = scenario_keys(suite)
    assert len({k.scenario_id for k in keys}) == len(suite.rows)
    row = next(r for r in suite.rows if r.scenario_id == "corner-low-000")
    key = keys[suite.rows.index(row)]
    assert isinstance(key, ScenarioKey)
    assert (key.suite_hash, key.split) == (PINNED_HASHES[NAME], Split.EVAL)
    assert {"corner", "low_battery"} <= set(key.groups)


def test_the_published_suite_has_no_full_verdict_without_held_out_driving(suite: Suite) -> None:
    everything = {r.scenario_id for r in suite.rows}
    assert not any(r.source for r in suite.rows)
    with pytest.raises(IncompleteCoverageError, match="held_out_human: the suite has no scenario"):
        require_full_coverage(suite, everything)
    assert list(verdict_blockers(suite, everything)) == ["held_out_human"]


def test_full_coverage_passes_once_every_required_group_is_scored(suite: Suite) -> None:
    full = _with_held_out(suite)
    require_full_coverage(full, {r.scenario_id for r in full.rows})
    without_diagnostics = {r.scenario_id for r in full.rows if r.start is not Start.FACING_WEAPON}
    require_full_coverage(full, without_diagnostics)


@pytest.mark.parametrize("group", REQUIRED_GROUPS)
def test_an_empty_or_unscored_required_group_is_named(suite: Suite, group: str) -> None:
    full = _with_held_out(suite)
    kept = [r for r in full.rows if group not in groups_of(r)]
    emptied = Suite.of("synthetic", kept)
    ids = {r.scenario_id for r in kept}
    with pytest.raises(IncompleteCoverageError, match=f"{group}: the suite has no scenario"):
        require_full_coverage(emptied, ids)
    with pytest.raises(IncompleteCoverageError, match=f"{group}: .* not scored"):
        require_full_coverage(full, ids)


def test_a_smoke_run_is_not_a_full_verdict(suite: Suite) -> None:
    full = _with_held_out(suite)
    with pytest.raises(IncompleteCoverageError, match="open_floor: 48 of 65"):
        require_full_coverage(full, {r.scenario_id for r in full.smoke()})


def test_scores_from_outside_the_suite_are_refused(suite: Suite) -> None:
    with pytest.raises(ValueError, match="has no scenario stranger"):
        verdict_blockers(suite, {"stranger"})


def test_held_out_human_needs_both_the_replay_and_the_holdout_split(suite: Suite) -> None:
    held_out = _with_held_out(suite).rows[-1]
    assert "held_out_human" in groups_of(held_out)
    assert "held_out_human" not in groups_of(replace(held_out, split=Split.EVAL))
    scripted = replace(held_out, opponent=Opponent.PURSUIT, source=None)
    assert "held_out_human" not in groups_of(scripted)


def test_contradictory_tags_are_refused(suite: Suite) -> None:
    row = suite.rows[0]
    with pytest.raises(SuiteError, match="replay opponent and a source"):
        replace(row, opponent=Opponent.REPLAY)
    with pytest.raises(SuiteError, match="edge_gap go together"):
        replace(row, start=Start.WEDGE_IN_EDGE_GAP)
    with pytest.raises(SuiteError, match="field split"):
        replace(row, split=Split.FIELD)
