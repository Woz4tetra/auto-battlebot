"""Results store, paired statistics and reports, on synthetic rows."""

from __future__ import annotations

import datetime
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from auto_battlebot.eval.nav.contract import Direction, MetricTotal, UnitTotals
from auto_battlebot.eval.nav.report import main
from auto_battlebot.eval.nav.scenario_key import ScenarioKey, Split
from auto_battlebot.eval.nav.stats import (
    BootstrapSettings,
    MetricDelta,
    PairingError,
    Verdict,
    compare,
)
from auto_battlebot.eval.nav.store import (
    ResultRow,
    ResultsStore,
    RunInfo,
    StoreError,
    totals_frame,
)

Unit = tuple[ScenarioKey, UnitTotals]
SETTINGS = BootstrapSettings(seed=3, resamples=500)


def run_info(run_id: str, controller: str = "pursuit", sim_hash: str = "sim-a") -> RunInfo:
    return RunInfo(
        run_id=run_id,
        ran_at=datetime.datetime(2026, 12, 29, 13, 5, 7, 123456, tzinfo=datetime.timezone.utc),
        controller=controller,
        bundle_hash="",
        git_hash="cd902467",
        sim_hash=sim_hash,
        drive_mode="velocity",
    )


def scenario(number: int, split: Split = Split.EVAL) -> ScenarioKey:
    groups = ("corner", "late") if number % 2 else ("open",)
    return ScenarioKey("suite-a", f"s{number:03d}", split, groups)


def totals(unit_id: str, score: float, seconds: float, version: str = "v1") -> UnitTotals:
    return UnitTotals(
        unit_id,
        version,
        (
            MetricTotal("gain", score, seconds / 60, "s/min", Direction.HIGHER),
            MetricTotal("cost", score, seconds / 60, "1/min", Direction.LOWER),
            MetricTotal("note", score, seconds, "fraction", Direction.UNGATED),
        ),
    )


def suite_units(shift: float, count: int = 40) -> list[Unit]:
    rng = np.random.default_rng(11)
    scores = rng.normal(5.0, 1.0, count) + shift
    seconds = rng.uniform(5.0, 60.0, count)
    return [
        (scenario(i), totals(f"s{i:03d}", float(scores[i]), float(seconds[i])))
        for i in range(count)
    ]


def as_rows(run: RunInfo, units: list[Unit]) -> list[ResultRow]:
    return [ResultRow(run, key, unit) for key, unit in units]


def only(deltas: tuple[MetricDelta, ...], metric: str, group: str | None = None) -> MetricDelta:
    (found,) = [d for d in deltas if d.metric == metric and d.group == group]
    return found


def with_metrics(row: ResultRow, *metrics: MetricTotal) -> ResultRow:
    return replace(row, totals=replace(row.totals, metrics=metrics))


def test_rows_round_trip_exactly(tmp_path: Path) -> None:
    store = ResultsStore(tmp_path / "store")
    awkward = [
        (ScenarioKey("suite-a", "x|y", Split.HOLDOUT, ()), UnitTotals("u1", "v1", ())),
        (scenario(1), UnitTotals("u2", "v1", (MetricTotal("n", 3, 0, "s", Direction.LOWER),))),
        (scenario(2), totals("u3", 0.1 + 0.2, 1 / 3)),
    ]
    simulated, named = run_info("sim"), run_info("a/b@c %41")
    field = run_info("field", sim_hash="")
    bouts = [(scenario(7, Split.FIELD), totals("bout-7", 1.0, 60.0))]
    store.append(simulated, awkward)
    store.append(named, awkward)
    store.append(field, bouts)
    assert store.run("sim") == as_rows(simulated, awkward)
    assert store.run("a/b@c %41") == as_rows(named, awkward)
    assert store.run("field") == as_rows(field, bouts)
    assert len(store.rows()) == 7


def test_a_run_is_stored_once_per_metric_version(tmp_path: Path) -> None:
    store = ResultsStore(tmp_path)
    store.append(run_info("a"), [(scenario(1), totals("u", 1.0, 60.0))])
    with pytest.raises(StoreError, match="already stored"):
        store.append(run_info("a"), [(scenario(1), totals("u", 9.0, 60.0))])
    assert store.run("a")[0].totals == totals("u", 1.0, 60.0)
    assert len(list(tmp_path.iterdir())) == 1

    store.append(run_info("a"), [(scenario(1), totals("u", 2.0, 60.0, version="v2"))])
    with pytest.raises(StoreError, match="several metric_versions, name one: v1, v2"):
        store.run("a")
    assert store.run("a", "v2")[0].totals.metric_version == "v2"
    with pytest.raises(StoreError, match="no run 'b'"):
        store.run("b")


@pytest.mark.parametrize(
    ("units", "message"),
    [
        ([], "no scenarios"),
        (
            [(scenario(1), totals("a", 1, 1)), (scenario(2), totals("b", 1, 1, version="v2"))],
            "one metric_version",
        ),
        (
            [
                (scenario(1), totals("a", 1, 1)),
                (replace(scenario(2), suite_hash="suite-b"), totals("b", 1, 1)),
            ],
            "one suite_hash",
        ),
        (
            [(scenario(1), totals("a", 1, 1)), (scenario(1), totals("b", 1, 1))],
            "repeated scenario_id s001",
        ),
        (
            [(scenario(1), totals("a", 1, 1)), (scenario(2), totals("a", 1, 1))],
            "repeated unit_id a",
        ),
        ([(scenario(1, Split.FIELD), totals("a", 1, 1))], "sim_hash must be empty"),
    ],
)
def test_append_refuses_a_malformed_run(tmp_path: Path, units: list[Unit], message: str) -> None:
    with pytest.raises(ValueError, match=message):
        ResultsStore(tmp_path).append(run_info("a"), units)
    assert not list(tmp_path.iterdir())


def test_frame_answers_a_per_group_query() -> None:
    frame = totals_frame(as_rows(run_info("a"), suite_units(0.0)))
    corner = frame[(frame["metric"] == "gain") & frame["groups"].map(lambda g: "corner" in g)]
    comparison = compare(
        as_rows(run_info("a"), suite_units(0.0)), as_rows(run_info("b"), suite_units(0.0)), SETTINGS
    )
    expected = corner["numerator"].sum() / corner["denominator"].sum()
    assert only(comparison.deltas, "gain", "corner").candidate == pytest.approx(expected)


def changed(field: str, rows: list[ResultRow]) -> list[ResultRow]:
    first, rest = rows[0], rows[1:]
    metric = first.totals.metrics[0]
    others = first.totals.metrics[1:]
    if field == "suite_hash":
        return [replace(r, scenario=replace(r.scenario, suite_hash="suite-b")) for r in rows]
    if field == "sim_hash":
        return [replace(r, run=replace(r.run, sim_hash="sim-b")) for r in rows]
    if field == "metric_version":
        return [replace(r, totals=replace(r.totals, metric_version="v2")) for r in rows]
    if field == "scenario_id":
        return rest
    if field == "groups":
        return [replace(first, scenario=replace(first.scenario, groups=("other",))), *rest]
    if field == "split":
        return [replace(first, scenario=replace(first.scenario, split=Split.TRAIN)), *rest]
    if field == "metrics":
        return [with_metrics(first, *others), *rest]
    if field == "units":
        return [with_metrics(first, replace(metric, units="ms"), *others), *rest]
    return [with_metrics(first, replace(metric, better=Direction.LOWER), *others), *rest]


@pytest.mark.parametrize(
    "field",
    [
        "suite_hash",
        "sim_hash",
        "metric_version",
        "scenario_id",
        "groups",
        "split",
        "metrics",
        "units",
        "direction",
    ],
)
def test_incompatible_runs_are_refused_by_field_name(field: str) -> None:
    candidate = as_rows(run_info("a"), suite_units(0.0))
    baseline = as_rows(run_info("b"), suite_units(0.0))
    compare(candidate, baseline, SETTINGS)
    with pytest.raises(PairingError, match=field):
        compare(changed(field, candidate), baseline, SETTINGS)
    with pytest.raises(PairingError, match=field):
        compare(candidate, changed(field, baseline), SETTINGS)


def test_a_mixed_or_shared_arm_is_refused() -> None:
    rows = as_rows(run_info("a"), suite_units(0.0))
    other = as_rows(run_info("b", controller="v1.09"), suite_units(0.0))
    with pytest.raises(PairingError, match="candidate mixes controller"):
        compare([*rows[:20], *other[20:]], other, SETTINGS)
    with pytest.raises(PairingError, match="candidate repeats scenario_id s000"):
        compare([*rows, rows[0]], other, SETTINGS)
    with pytest.raises(PairingError, match="run_id a is on both sides"):
        compare(rows, rows, SETTINGS)


def test_interval_is_a_paired_ratio_of_totals_over_whole_scenarios() -> None:
    candidate, baseline = suite_units(1.0), suite_units(0.0)
    comparison = compare(
        as_rows(run_info("a"), candidate[::-1]), as_rows(run_info("b"), baseline), SETTINGS
    )

    def columns(units: list[Unit]) -> np.ndarray:
        return np.array([[u.metrics[0].numerator, u.metrics[0].denominator] for _, u in units])

    ours, theirs = columns(candidate), columns(baseline)
    for group, member in ((None, np.ones(40, bool)), ("corner", np.arange(40) % 2 == 1)):
        samples = []
        for draw in np.random.default_rng(3).integers(0, 40, size=(500, 40)):
            chosen = draw[member[draw]]
            (n, d), (m, e) = ours[chosen].sum(axis=0), theirs[chosen].sum(axis=0)
            samples.append(n / d - m / e)
        delta = only(comparison.deltas, "gain", group)
        assert delta.pairs == member.sum()
        assert (delta.ci_low, delta.ci_high) == pytest.approx(np.percentile(samples, [2.5, 97.5]))
        n, d = ours[member].sum(axis=0)
        assert delta.candidate == pytest.approx(n / d)


def test_verdict_follows_the_metric_direction() -> None:
    better = compare(
        as_rows(run_info("a"), suite_units(3.0)), as_rows(run_info("b"), suite_units(0.0)), SETTINGS
    )
    assert only(better.deltas, "gain").verdict is Verdict.BETTER
    assert only(better.deltas, "cost").verdict is Verdict.WORSE
    assert only(better.deltas, "note").verdict is Verdict.UNGATED
    assert only(better.deltas, "note").ci_low > 0


def test_equal_runs_have_a_zero_interval_and_no_winner() -> None:
    same = compare(
        as_rows(run_info("a"), suite_units(0.0)), as_rows(run_info("b"), suite_units(0.0)), SETTINGS
    )
    gain = only(same.deltas, "gain")
    assert (gain.delta, gain.ci_low, gain.ci_high) == (0.0, 0.0, 0.0)
    assert gain.verdict is Verdict.NOT_SIGNIFICANT


@pytest.mark.parametrize(("count", "verdict"), [(9, Verdict.PROVISIONAL), (10, Verdict.BETTER)])
def test_fewer_than_ten_pairs_earn_no_verdict(count: int, verdict: Verdict) -> None:
    result = compare(
        as_rows(run_info("a"), suite_units(9.0, count)),
        as_rows(run_info("b"), suite_units(0.0, count)),
        SETTINGS,
    )
    assert only(result.deltas, "gain").verdict is verdict


def sparse_units(score: float, defined: int) -> list[Unit]:
    return [
        (
            scenario(i),
            UnitTotals(
                f"s{i:03d}",
                "v1",
                (
                    MetricTotal(
                        "rare",
                        score if i < defined else 0.0,
                        float(i < defined),
                        "s",
                        Direction.HIGHER,
                    ),
                ),
            ),
        )
        for i in range(40)
    ]


def test_zero_denominators_are_counted_and_withhold_the_verdict() -> None:
    def rare(defined: int, group: str | None = None) -> MetricDelta:
        result = compare(
            as_rows(run_info("a"), sparse_units(2.0, defined)),
            as_rows(run_info("b"), sparse_units(1.0, defined)),
            SETTINGS,
        )
        return only(result.deltas, "rare", group)

    nowhere = rare(0)
    assert np.isnan([nowhere.candidate, nowhere.delta, nowhere.ci_low, nowhere.ci_high]).all()
    assert (nowhere.undefined_resamples, nowhere.verdict) == (500, Verdict.UNDEFINED)

    index = np.random.default_rng(3).integers(0, 40, size=(500, 40))
    thin = rare(2)
    assert thin.undefined_resamples == int((index >= 2).all(axis=1).sum()) > 0
    assert (thin.ci_low, thin.ci_high) == (1.0, 1.0)
    assert (thin.defined_pairs, thin.verdict) == (2, Verdict.UNDEFINED)
    assert rare(1, "corner").defined_pairs == 0
    assert (rare(40).undefined_resamples, rare(40).verdict) == (0, Verdict.BETTER)


def field_units(session: int, shift: float) -> list[Unit]:
    return [
        (scenario(100 * session + i, Split.FIELD), totals(f"{session}-{i}-{shift}", i + shift, 60))
        for i in range(6)
    ]


def test_field_pairs_pool_across_sessions(tmp_path: Path) -> None:
    store = ResultsStore(tmp_path)
    for session in (1, 2):
        for controller, shift in (("v2.00", 5.0), ("v1.09", 0.0)):
            run = run_info(f"session{session}-{controller}", controller, sim_hash="")
            store.append(run, field_units(session, shift))
    pooled = compare(
        [*store.run("session1-v2.00"), *store.run("session2-v2.00")],
        [*store.run("session1-v1.09"), *store.run("session2-v1.09")],
        SETTINGS,
    )
    gain = only(pooled.deltas, "gain")
    assert (gain.pairs, gain.delta, gain.verdict) == (12, pytest.approx(5.0), Verdict.BETTER)
    assert pooled.split_counts == (("field", 12),)


def test_reports_regenerate_from_the_store_alone(tmp_path: Path) -> None:
    store = ResultsStore(tmp_path / "store")
    store.append(run_info("cand", "v2.00"), suite_units(3.0))
    store.append(run_info("base", "v1.09"), suite_units(0.0))
    command = ["compare", "--store", str(store.root), "--candidate", "cand", "--baseline", "base"]
    command += ["--seed", "3", "--resamples", "500"]
    first, second = tmp_path / "first.md", tmp_path / "second.md"
    main([*command, "-o", str(first)])
    main([*command, "-o", str(second)])
    text = first.read_text()
    assert text == second.read_text()

    in_memory = compare(
        as_rows(run_info("cand", "v2.00"), suite_units(3.0)),
        as_rows(run_info("base", "v1.09"), suite_units(0.0)),
        SETTINGS,
    )
    assert compare(store.run("cand"), store.run("base"), SETTINGS) == in_memory
    for group in ("corner", "late", "open"):
        assert f"## Group `{group}` (20 pairs)" in text
        delta = only(in_memory.deltas, "gain", group)
        assert f"[{delta.ci_low:.4g}, {delta.ci_high:.4g}] | 0 | better |" in text
    assert "--seed 3 --resamples 500 --alpha 0.05" in text


def test_compare_command_refuses_incompatible_runs(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    store = ResultsStore(tmp_path / "store")
    store.append(run_info("cand"), suite_units(0.0))
    store.append(run_info("base", sim_hash="sim-b"), suite_units(0.0))
    output = tmp_path / "report.md"
    command = ["compare", "--store", str(store.root), "--candidate", "cand", "--baseline", "base"]
    with pytest.raises(SystemExit):
        main([*command, "-o", str(output)])
    assert "sim_hash differs (candidate 'sim-a', baseline 'sim-b')" in capsys.readouterr().err
    assert not output.exists()


def test_results_record_separates_runs_that_cannot_be_compared(tmp_path: Path) -> None:
    store = ResultsStore(tmp_path / "store")
    store.append(run_info("one"), suite_units(0.0))
    store.append(run_info("two"), suite_units(1.0))
    store.append(run_info("three", sim_hash="sim-b"), suite_units(0.0))
    output = tmp_path / "results.md"
    command = ["results", "--store", str(store.root), "--resamples", "200", "-o", str(output)]
    main(command)
    sections = output.read_text().split("\n## ")[1:]
    assert [s.splitlines()[0] for s in sections] == [
        "Suite `suite-a`, simulator `sim-a`, metrics `v1`",
        "Suite `suite-a`, simulator `sim-b`, metrics `v1`",
    ]
    assert "| one |" in sections[0] and "| two |" in sections[0] and "| three |" in sections[1]
    assert "gain (s/min, higher)" in sections[0] and "note" not in sections[0]
    main([*command, "--metric", "note"])
    assert "gain" not in output.read_text()
    with pytest.raises(SystemExit):
        main([*command, "--metric", "missing"])


def test_an_empty_store_does_not_overwrite_the_results_record(tmp_path: Path) -> None:
    output = tmp_path / "results.md"
    output.write_text("kept")
    with pytest.raises(SystemExit):
        main(["results", "--store", str(tmp_path / "none"), "-o", str(output)])
    assert output.read_text() == "kept"
