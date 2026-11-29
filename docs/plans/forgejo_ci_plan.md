# Forgejo CI plan

This plan builds phase 5 of `docs/plans/verification_plan.md` (WP-V12 to WP-V14). Most of it is
built, and how it works now is in `ci/CLAUDE.md`. This plan holds what is left: lockstep against
the previous nightly, the metrics history and its home-apps page, and the PR reviewer.

## Status (2026-11-29)

- **WP-V12 done.** Forgejo 17.0.2 serves `/forgejo/`, the landing tile and README row are in
  home-apps, and `origin` points at Forgejo only.
- **WP-V13 done.** Push runs 17 and 18 passed on both runners. Forgejo `main`
  protection requires both `verify` statuses. PR #1 merged and `github-sync` mirrored `main` to
  GitHub (500f2353) and deleted the head branch.
- **WP-V14 done.**
  - Deploy warning: against red run 12 (652ab2a7), `warn_on_ci_status` printed one `WARNING:`
    line naming the failed `push / verify x86 (push)` job; on green `HEAD` it printed nothing.
  - Report-back: `forge run view 12 --log-failed` printed the failed step and each failing test
    with its error (`AttributeError: module 'cv2' has no attribute 'undistortPointsIter'`).
- **Lockstep depth tolerance:** PR #4 merged (06cb5142). The ZED depth image differs between
  runs on 767 of 1798 `wreck_creation` frames; the 7 depth-driven topics now pass within 1 mm
  (`docs/experiments/platform/2026-11-28_lockstep_depth_drift_jetson.md`).
- **Jetson playback baselines:** PR #7 (310f6971), recorded on compute-1 from 434305b3. Push CI
  passed (run 33).
- **WP-M0 done:** the first nightly passed. See "First nightly result" below.
- **WP-M1 planned:** `docs/plans/metrics_app_plan.md`.
- **Decisions (2026-11-28):** HIL stays a dev-box command, not a CI job. Forgejo stays on the 17
  major. `github-sync` replaced the question of Forgejo's built-in push mirror.

## Lockstep against the previous nightly

A committed lockstep baseline fails on almost every PR, because most PRs change perception or nav
output on purpose. Recording it again by hand on each box tells me nothing the PR did not. The
exact check stays useful for changes that should not move output (refactors, CI, dependency and
JetPack bumps) and for determinism, so it moves to the nightly and compares against the night
before.

- **Reference.** The nightly keeps its last lockstep digests on the box that ran them:
  `~ci/ci-data/playback_last/<machine class>.json`, with the sha. It is written after every
  nightly, pass or fail, so the reference moves forward without anyone recording it.
- **Gate.** A nightly fails on any of:
  - a metric past `CROSS_CLASS_TOLERANCE` against the previous nightly (coverage 0.05, jumps per
    minute 2.0, command means 0.05, moving fraction 0.05),
  - the same tolerance against the nightly 7 runs back, so slow drift that stays under the
    per-night step still trips,
  - a red check the reference did not have,
  - its own two runs disagreeing past the depth tolerance (1 mm, 0.001 on commands).
- **Exact hashes stay in the report.** The report lists every topic that differs from the previous
  nightly, with the metric deltas. A refactor that moves output shows up there even when no metric
  crosses its tolerance; I read that list on mornings after a no-behavior-change merge.
- **An intended regression.** It turns one nightly red. The next nightly compares against it and
  passes. The red night stays in the history with the PR that caused it.
- **First night on a new box or machine class.** No reference, so the gate runs only the
  determinism check and writes the reference.
- **Real-time stays committed.** `latency_p95_ms` and `frame_drop_rate` only move with hardware or
  pipeline speed, so `playback_baselines.json` keeps the `realtime` tier. The `lockstep` tier and
  `playback_series/` are deleted once the nightly gate has passed twice.
- **Push CI is unchanged.** Push jobs do not replay clips.

### Comparing a PR before merge

`.forgejo/workflows/compare.yml`, `workflow_dispatch` with a PR number:

1. On the Jetson, replay the lockstep clips at the PR's merge base and at its head (about 15 min).
2. Post one PR comment through the forge client: a table of metric deltas per clip, the topics that
   differ, and new red checks. It never fails the PR; the merge gate stays the two push statuses.
3. Post the result to Bencher as a `compare` run.

## Metrics history

Every nightly and every `compare` run writes one JSON document to its run directory and uploads it
as a Forgejo run artifact:

```json
{
  "kind": "nightly",
  "sha": "434305b3...",
  "base_sha": null,
  "pr": null,
  "forgejo_run": 34,
  "machine_class": "aarch64_sm87_trt10.3_zed5.2",
  "started_at": "2026-11-29T03:00:12Z",
  "clips": [
    {
      "clip": "sphinx",
      "tier": "lockstep",
      "metrics": {"opponent_coverage": 0.8788, "our_jumps_per_min": 9.0},
      "red_checks": ["relay_publish_link"],
      "differing_topics": ["/robot_markers"],
      "max_robot_move_um": 10.4,
      "gate": "pass",
      "problems": []
    }
  ]
}
```

- `auto_battlebot.verify.playback report` builds it from the run directory. The document is the
  full record: the lists (`red_checks`, `differing_topics`, `problems`) live only here and in the
  run's summary, and Bencher gets the numbers.
- `auto_battlebot.verify.playback post` turns the document into Bencher Metric Format and runs
  `bencher run --adapter json --file` (mapping below). The nightly's `record` job calls it.
- The post never decides the nightly. If Bencher is unreachable, the document goes to
  `~ci/ci-data/metrics_spool/` and the next nightly posts the backlog first, oldest first, each with
  its original `--hash`.
- The gate thresholds live in `auto_battlebot/verify/playback.py`. Bencher gets no thresholds, so it
  never raises an alert of its own; the gate result arrives as the `gate_pass` measure.
- `python -m auto_battlebot.verify.playback history --clip sphinx --metric opponent_coverage
  --last 30` resolves the names to UUIDs, reads `GET /v0/projects/auto-battlebot/perf`, and prints
  the table, for agents and the terminal.
- Token: a Bencher API key for a `ci` user with write access to the `auto-battlebot` project only,
  at `~ci/.config/auto-battlebot/bencher_key` on compute-1. Any job on compute-1 runs pushed code as
  `ci` and can read it, so a pushed branch could post a fake run. Each report carries its sha and
  `--ci-number` (the Forgejo run), so a fake shows up as a point with no matching nightly; I accept
  that.
- Egress: `ci` already reaches `100.97.149.90:443`, the Caddy in front of every home app, so
  `ci_egress.nft` needs no change.

### Mapping to Bencher

| Document | Bencher |
| --- | --- |
| `machine_class` | testbed |
| `kind: nightly` | branch `main` |
| `kind: compare` | branch `pr-<n>`, `--start-point main --start-point-hash <base_sha> --start-point-reset` |
| `sha` | `--hash` |
| `forgejo_run` | `--ci-number` |
| `clip` + `tier` | benchmark `<clip>/<tier>`, for example `sphinx/lockstep` |
| each key in `metrics` | measure of the same name |
| `max_robot_move_um` | measure `max_robot_move_um` |
| `red_checks`, `differing_topics` | measures `red_check_count`, `differing_topic_count` |
| `gate` | measure `gate_pass`, 1 or 0 |

A `compare` run posts twice to `pr-<n>`: the merge base, then the head. `--start-point-reset`
clears the branch first, so its plot is always base then head for the latest compare.

## Metrics app (home-apps)

Bencher Self-Hosted at `/metrics/` on genericservername, in the home-apps repo. Layout, compose,
Caddy, users, plots, backup and the spike that comes first: `docs/plans/metrics_app_plan.md`.

### What the old page plan loses

- The Overview table with deltas to the previous nightly and to 7 back, and red cells for failing
  metrics. The nightly's run summary carries those deltas instead; Bencher shows the trend.
- The tolerance band on the chart.
- Run and Compare pages with topic lists and problems. Those stay in the Forgejo run summary and
  artifact, and the compare PR comment carries the base against head table. Bencher reports link
  to the run through `--ci-number`.

### Not in v1

Other CI numbers (suite durations, test counts, the x86 runner) and a shared view outside the
tailnet. New `tier` values become new benchmarks with no schema change.

## Work packages

1. **WP-M0: first nightly on the current rule.** Done (run 50).
2. **WP-M1: metrics app**, in home-apps: `docs/plans/metrics_app_plan.md`.
3. **WP-M2: nightly gate and report**, in this repo: `playback_last/`, the previous and 7-back
   gate, `playback report`, `playback post` and the spool, `playback history`, and the `record`
   job change. Updates `ci/CLAUDE.md` and `docs/reference/tools/playback_regression.md`.
4. **WP-M3: compare workflow** and its PR comment.
5. **WP-M4: delete the committed lockstep tier** and `playback_series/` after two green nightlies
   on the new gate.

## First nightly result

Run 50, `workflow_dispatch` on 088ee1cd, 2026-11-29, green in 51m51s:

1. Forgejo 17 honours job `outputs`, `needs` and `if` on jobs that call a reusable workflow. All six
   jobs (`changed`, `jetson`, `x86`, `record`, `verify jetson`, `verify x86`) ran in order, so the
   `changed` gate stays in `nightly.yml`.
2. `verify jetson` passed lockstep and real-time playback against the `aarch64` baselines on all 3
   clips, plus the release build and ASan gtest.
3. `verify x86` ran pytest with no `-m` filter, so `slow` and `gpu` tests were selected: 1178
   passed, 33 skipped. I have not checked whether any of the 33 skips are `gpu` tests that found no
   free GPU.
4. `record` wrote `~ci/ci-data/nightly_last_sha` (088ee1cd). Run 51, on the same sha, finished in
   2 s with `record` and both `verify` jobs skipped.

Run 41 (9f835681) failed earlier in "Set up job" on both runners; run 50 did not repeat it.

## PR reviewer (later)

An agentic reviewer on megamind reads each Forgejo PR and leaves review comments. It replaces the
`verifier` agent and the Stop hook, which were removed 2026-11-28 (verification plan Q55). This
section fixes the interfaces; the build is a later work package.

- **Runtime.** opencode on megamind, driving an open-weight model served locally on the A6000.
  Model choice, serving stack and context size get picked when the work package starts.
- **Trigger.** A Forgejo repo webhook on `pull_request` (opened, synchronized) and on a PR comment
  that asks for a re-review. A comment trigger lets me re-run it without a push.
- **Input.** The PR diff, the base and head shas, the PR description, and the root and
  per-directory `CLAUDE.md` files the diff touches. It reads the checkout at the head sha and may
  run `scripts/verify --changed` there. It never pushes.
- **Output.** One Forgejo review per run, with inline comments anchored to file and line, through
  `POST /repos/{owner}/{repo}/pulls/{index}/reviews`. Agents read them with `forge pr view
  --comments`. Review state `COMMENT`, never `APPROVE` or
  `REQUEST_CHANGES`, so the merge gate stays the two CI statuses and my own read.
- **Isolation.** It runs pushed code, so it gets the same treatment as the `x86` runner: its own
  unprivileged user, the `ci_egress` nftables rules, a capped systemd slice, and the GPU queue
  check from `ci/CLAUDE.md`, so it waits while `training/gpu_queue.py status --json` shows a running
  job.
- **Token.** A Forgejo bot account with write access on `beb/auto-battlebot` only, so its
  comments carry its own name.

Open for that work package: which model, how it handles a diff larger than its context, and
whether it reruns automatically on every push to the PR or only on request.


## Open questions

- Whether the 7-back gate uses the same tolerances or tighter ones. I start with the same and
  change it after a month of history.
- Whether the Forgejo Actions automatic token can post the `compare` PR comment, or the workflow
  needs the `forge` token file on compute-1.

## Next steps

1. List the 33 skipped tests from a nightly x86 log (`pytest -rs`) and confirm the `gpu` tests ran.
2. Run the WP-M1 spike in `docs/plans/metrics_app_plan.md`, then build the app.
3. Build WP-M2 (nightly gate) as its own PR after WP-M1.
4. When WP-M4 lands, move "PR reviewer (later)" into its own plan and delete this one.
