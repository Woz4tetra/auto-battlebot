# Nav results store and reports

`auto_battlebot/eval/nav/store.py` keeps metric totals per scenario or bout, `stats.py` compares two
controllers on them, and `report.py` writes the comparison as Markdown.

## Store

`ResultsStore(root)` is a directory of Parquet files, one per run, under `data/nav_eval/store/` by
default. `append` writes a complete run or nothing. A run is identified by `run_id` and
`metric_version`: appending the same pair again raises `StoreError`, and a rescore under a new
metric version keeps the same `run_id`. Give each repeat in a baseline-against-itself test its own
`run_id`.

One Parquet row holds one scenario or bout:

| Columns | Meaning |
| --- | --- |
| `run_id`, `ran_at` | The run and its start time, UTC |
| `controller`, `bundle_hash`, `git_hash`, `drive_mode` | What drove. `bundle_hash` is empty for a controller with no policy bundle |
| `sim_hash` | Everything that defines the simulator. Empty for field bouts, required for the rest |
| `suite_hash`, `scenario_id`, `split`, `groups` | The `ScenarioKey` (`scenario_key.py`) |
| `unit_id`, `metric_version`, `metrics` | The `UnitTotals` (`contract.py`). `metrics` is a list of name, numerator, denominator, units and direction |

The store holds totals and no rates. `totals_frame(rows)` gives a pandas table with one row per
scenario and metric. To get a rate over any slice, divide the summed numerators by the summed
denominators:

```python
frame = totals_frame(ResultsStore().rows())
sums = frame.groupby(["run_id", "metric"])[["numerator", "denominator"]].sum()
rates = sums["numerator"] / sums["denominator"]
```

For a field bout, `scenario_id` names the bout pair and `unit_id` the bout, so both bouts of a pair
share a `scenario_id`. Use a separate `run_id` for each controller in a session. `suite_hash`
identifies the bout protocol and must stay the same for sessions to pool.

## Pairing

`compare(candidate_rows, baseline_rows)` raises `PairingError`, naming the field, when:

- `suite_hash`, `sim_hash` or `metric_version` differs
- one side has a `scenario_id` the other lacks, or has it twice
- a scenario's split, groups or metric names differ between the sides
- a metric's units or direction differ
- one side mixes controllers, bundles or drive modes, or a run is on both sides

`git_hash` and `drive_mode` may differ between the sides. A side may also pool runs from several
git hashes. The report lists all of them.

## Statistics

- The bootstrap draws whole scenarios or bout pairs. One index matrix serves both sides, every
  metric and every group. A group's totals come from its members among the scenarios drawn.
- Each resample recomputes the ratio of summed totals per side and takes candidate minus baseline.
  The interval is the 2.5th to 97.5th percentile over 10,000 resamples by default.
- `better` and `worse` need the whole interval on one side of zero. `ns` means it spans zero. An
  `ungated` metric gets an interval and no verdict.
- `provisional` replaces the verdict when fewer than 10 pairs have a non-zero denominator on both
  sides.
- A resample whose denominator sums to zero on either side is undefined. The report counts them, the
  interval covers the others, and over 1% undefined makes the verdict `n/a`.
- Rows are sorted by `scenario_id` before drawing, so the append order does not change a result.

`auto_battlebot/eval/bootstrap.py` holds the resampling, interval and verdict code shared with the
detector scorer's `significance.py`.

## Reports

```bash
python -m auto_battlebot.eval.nav.report compare --candidate <run_id> ... --baseline <run_id> ... \
  -o docs/experiments/control/nav_eval/<date>_<name>.md
python -m auto_battlebot.eval.nav.report results
```

`compare` writes one table for all scenarios and one per group, and ends with the command that
regenerates it. `results` writes `docs/experiments/control/nav_eval/results.md` with one line per
run and a separate table for each suite, simulator and metric version. It shows every gated metric
unless `--metric` picks some. Neither report contains a generation time, so the same store and seed
give the same file.
