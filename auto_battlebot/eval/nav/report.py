"""Markdown reports generated from the results store alone."""

from __future__ import annotations

import argparse
import math
import shlex
from collections import defaultdict
from collections.abc import Sequence
from pathlib import Path

from auto_battlebot.eval.nav.contract import Direction
from auto_battlebot.eval.nav.stats import (
    MAX_UNDEFINED_SHARE,
    MIN_VERDICT_PAIRS,
    Arm,
    BootstrapSettings,
    Comparison,
    MetricDelta,
    MetricRate,
    PairingError,
    Verdict,
    compare,
    run_rates,
)
from auto_battlebot.eval.nav.store import DEFAULT_STORE, ResultRow, ResultsStore, StoreError
from auto_battlebot.paths import REPO_ROOT

MODULE = "auto_battlebot.eval.nav.report"
RESULTS_PATH = REPO_ROOT / "docs" / "experiments" / "control" / "nav_eval" / "results.md"


def _table(header: Sequence[str], rows: Sequence[Sequence[str]]) -> list[str]:
    def line(cells: Sequence[str]) -> str:
        return "| " + " | ".join(cell.replace("|", "\\|") for cell in cells) + " |"

    return [line(header), line(["---"] * len(header)), *(line(row) for row in rows), ""]


def _number(value: float) -> str:
    return "n/a" if math.isnan(value) else f"{value:.4g}"


def _interval(low: float, high: float) -> str:
    return "n/a" if math.isnan(low) else f"[{_number(low)}, {_number(high)}]"


def _confidence(settings: BootstrapSettings) -> str:
    return f"{100 * (1 - settings.alpha):g}%"


def _method(settings: BootstrapSettings) -> str:
    return (
        f"Intervals: {_confidence(settings)} percentile bootstrap, {settings.resamples} resamples "
        f"of whole scenarios or bouts, seed {settings.seed}. Rates are ratios of totals."
    )


def _arm_row(side: str, arm: Arm) -> list[str]:
    return [
        side,
        arm.controller,
        arm.bundle_hash or "none",
        arm.drive_mode,
        ", ".join(arm.git_hashes),
        ", ".join(arm.run_ids),
    ]


def _delta_row(delta: MetricDelta) -> list[str]:
    return [
        delta.metric,
        delta.units,
        delta.better.value,
        str(delta.defined_pairs),
        _number(delta.baseline),
        _number(delta.candidate),
        _number(delta.delta),
        _interval(delta.ci_low, delta.ci_high),
        str(delta.undefined_resamples),
        delta.verdict.value,
    ]


def _verdict_notes(comparison: Comparison) -> list[str]:
    used = {delta.verdict for delta in comparison.deltas}
    notes = {
        Verdict.PROVISIONAL: f"`provisional`: fewer than {MIN_VERDICT_PAIRS} pairs define the "
        "metric on both sides, so the interval supports no verdict.",
        Verdict.UNDEFINED: f"`n/a`: a denominator summed to zero in over "
        f"{100 * MAX_UNDEFINED_SHARE:g}% of resamples. The interval covers the rest.",
    }
    return [f"- {note}" for verdict, note in notes.items() if verdict in used]


def _compare_command(comparison: Comparison) -> str:
    settings = comparison.settings
    return shlex.join(
        [
            *("python", "-m", MODULE, "compare"),
            *("--candidate", *comparison.candidate.run_ids),
            *("--baseline", *comparison.baseline.run_ids),
            *("--metric-version", comparison.metric_version),
            *("--seed", str(settings.seed)),
            *("--resamples", str(settings.resamples)),
            *("--alpha", str(settings.alpha)),
            *("-o", "<report.md>"),
        ]
    )


def comparison_report(comparison: Comparison) -> str:
    """The paired report: every scenario pooled, then each group."""
    candidate, baseline = comparison.candidate, comparison.baseline
    splits = ", ".join(f"{count} {split}" for split, count in comparison.split_counts)
    lines = [
        f"# {candidate.controller} against {baseline.controller}",
        "",
        *_table(
            ["Side", "Controller", "Bundle", "Drive mode", "Git", "Runs"],
            [_arm_row("candidate", candidate), _arm_row("baseline", baseline)],
        ),
        f"- Suite `{comparison.suite_hash}`, simulator `{comparison.sim_hash or 'field'}`, "
        f"metric version `{comparison.metric_version}`",
        f"- Pairs: {splits}",
        f"- {_method(comparison.settings)} Delta is candidate minus baseline.",
        *_verdict_notes(comparison),
        "",
    ]
    sections: dict[str | None, list[MetricDelta]] = defaultdict(list)
    for delta in comparison.deltas:
        sections[delta.group].append(delta)
    header = ["Metric", "Units", "Better", "Pairs with data", "Baseline", "Candidate", "Delta"]
    header += [f"{_confidence(comparison.settings)} CI", "Undefined resamples", "Verdict"]
    for group, deltas in sections.items():
        title = "All scenarios" if group is None else f"Group `{group}`"
        lines += [f"## {title} ({deltas[0].pairs} pairs)", ""]
        lines += _table(header, [_delta_row(delta) for delta in deltas])
    lines += ["## Reproduce", "", "```bash", _compare_command(comparison), "```", ""]
    return "\n".join(lines)


def _rate_cell(rate: MetricRate | None) -> str:
    if rate is None:
        return "n/a"
    return f"{_number(rate.rate)} {_interval(rate.ci_low, rate.ci_high)}"


def _results_section(
    runs: Sequence[Sequence[ResultRow]], wanted: Sequence[str], settings: BootstrapSettings
) -> list[str]:
    scored = [(rows, {rate.metric: rate for rate in run_rates(rows, settings)}) for rows in runs]
    columns: dict[str, MetricRate] = {}
    for _, rates in scored:
        for name, rate in rates.items():
            if name in wanted or (not wanted and rate.better is not Direction.UNGATED):
                columns.setdefault(name, rate)
    header = ["Run", "Date (UTC)", "Controller", "Bundle", "Drive mode", "Git", "Scenarios"]
    header += [f"{name} ({rate.units}, {rate.better.value})" for name, rate in columns.items()]
    table = []
    for rows, rates in scored:
        run = rows[0].run
        table.append(
            [
                run.run_id,
                run.ran_at.strftime("%Y-%m-%d"),
                run.controller,
                run.bundle_hash or "none",
                run.drive_mode,
                run.git_hash,
                str(len(rows)),
                *(_rate_cell(rates.get(name)) for name in columns),
            ]
        )
    return _table(header, table)


def results_record(
    rows: Sequence[ResultRow], metrics: Sequence[str], settings: BootstrapSettings
) -> str:
    """One table row per run, with a table per suite, simulator and metric version."""
    runs: dict[tuple[str, str], list[ResultRow]] = defaultdict(list)
    for row in rows:
        runs[row.run.run_id, row.totals.metric_version].append(row)
    unknown = set(metrics) - {metric.name for row in rows for metric in row.totals.metrics}
    if unknown:
        raise StoreError(f"no stored run has metric {', '.join(sorted(unknown))}")
    tables: dict[tuple[str, str, str], list[list[ResultRow]]] = defaultdict(list)
    for run in sorted(runs.values(), key=lambda r: (r[0].run.ran_at, r[0].run.run_id)):
        first = run[0]
        key = (first.scenario.suite_hash, first.run.sim_hash, first.totals.metric_version)
        tables[key].append(run)
    lines = [
        "# Navigation results",
        "",
        f"Generated from the results store by `python -m {MODULE} results`. {_method(settings)}",
        "Each interval covers one run on its own. Use a paired comparison to rank two controllers.",
        "",
    ]
    for (suite, sim, version), members in tables.items():
        lines += [f"## Suite `{suite}`, simulator `{sim or 'field'}`, metrics `{version}`", ""]
        lines += _results_section(members, metrics, settings)
    return "\n".join(lines)


def _arguments(argv: Sequence[str] | None) -> tuple[argparse.ArgumentParser, argparse.Namespace]:
    shared = argparse.ArgumentParser(add_help=False)
    shared.add_argument("--store", type=Path, default=DEFAULT_STORE)
    shared.add_argument("--seed", type=int, default=0)
    shared.add_argument("--resamples", type=int, default=10_000)
    shared.add_argument("--alpha", type=float, default=0.05)
    parser = argparse.ArgumentParser(prog=f"python -m {MODULE}", description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    paired = commands.add_parser("compare", parents=[shared], help="paired per-group report")
    paired.add_argument("--candidate", nargs="+", required=True, metavar="RUN_ID")
    paired.add_argument("--baseline", nargs="+", required=True, metavar="RUN_ID")
    paired.add_argument("--metric-version", help="needed when a run was scored more than once")
    paired.add_argument("-o", "--output", type=Path, required=True)
    results = commands.add_parser("results", parents=[shared], help="one row per stored run")
    results.add_argument("--metric", nargs="+", default=[], help="default: every gated metric")
    results.add_argument("-o", "--output", type=Path, default=RESULTS_PATH)
    return parser, parser.parse_args(argv)


def _render(args: argparse.Namespace) -> str:
    store = ResultsStore(args.store)
    settings = BootstrapSettings(args.seed, args.resamples, args.alpha)
    if args.command == "results":
        rows = store.rows()
        if not rows:
            raise StoreError(f"no runs in {store.root}")
        return results_record(rows, args.metric, settings)
    candidate, baseline = (
        [row for run_id in run_ids for row in store.run(run_id, args.metric_version)]
        for run_ids in (args.candidate, args.baseline)
    )
    return comparison_report(compare(candidate, baseline, settings))


def main(argv: Sequence[str] | None = None) -> None:
    parser, args = _arguments(argv)
    try:
        report = _render(args)
    except (PairingError, StoreError) as error:
        parser.error(str(error))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(report)
    print(args.output)


if __name__ == "__main__":
    main()
