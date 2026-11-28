# Forgejo CI plan

This plan builds phase 5 of `docs/plans/verification_plan.md` (WP-V12 to WP-V14). Most of it is
built, and how it works now is in `ci/CLAUDE.md`. This plan holds what is left: the first nightly,
lockstep against the previous nightly, the metrics history and its home-apps page, and the PR
reviewer.

## Status (2026-11-28)

- **WP-V12 done.** Forgejo 17.0.2 serves `/forgejo/`, the landing tile and README row are in
  home-apps, and `origin` points at Forgejo only.
- **WP-V13 done except the nightly.** Push runs 17 and 18 passed on both runners. Forgejo `main`
  protection requires both `verify` statuses. PR #1 merged and `github-sync` mirrored `main` to
  GitHub (500f2353) and deleted the head branch.
- **WP-V14 done except the nightly.**
  - Deploy warning: against red run 12 (652ab2a7), `warn_on_ci_status` printed one `WARNING:`
    line naming the failed `push / verify x86 (push)` job; on green `HEAD` it printed nothing.
  - Report-back: `forge run view 12 --log-failed` printed the failed step and each failing test
    with its error (`AttributeError: module 'cv2' has no attribute 'undistortPointsIter'`).
- **Lockstep depth tolerance:** PR #4 merged (06cb5142). The ZED depth image differs between
  runs on 767 of 1798 `wreck_creation` frames; the 7 depth-driven topics now pass within 1 mm
  (`docs/experiments/platform/2026-11-28_lockstep_depth_drift_jetson.md`).
- **Jetson playback baselines:** PR #7 (310f6971), recorded on compute-1 from 434305b3. Push CI
  passed (run 33).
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
3. Send the result to the metrics app as a `compare` run.

## Metrics history

Every nightly and every `compare` run sends its results to the metrics app
(below) as one JSON document:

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

- `auto_battlebot.verify.playback report` builds it from the run directory; the nightly's `record`
  job posts it with a bearer token.
- The post never decides the nightly. If the app is unreachable, the document goes to
  `~ci/ci-data/metrics_spool/` and the next nightly posts the backlog first, oldest first. The app
  dedupes on `(forgejo_run, kind, machine_class)`.
- The gate thresholds live in `auto_battlebot/verify/playback.py`. The app shows `gate` and
  `problems` as sent and never computes a verdict.
- `python -m auto_battlebot.verify.playback history --clip sphinx --metric opponent_coverage
  --last 30` reads the app's API and prints the table, for agents and the terminal.
- Token: `METRICS_INGEST_TOKEN` in home-apps `.env`, and
  `~ci/.config/auto-battlebot/metrics_token` on compute-1. Any job on compute-1 runs pushed code as
  `ci` and can read it, so a pushed branch could post a fake run. Each run names its
  `forgejo_run` and sha, which the app links to, so a fake shows up as a run with no matching
  nightly; I accept that.
- Egress: `ci` already reaches `100.97.149.90:443`, which is the Caddy in front of every home app,
  so `ci_egress.nft` needs no change.

## Metrics app (home-apps)

A new home app at `/metrics/` that shows the playback metrics over time. It lives in the
home-apps repo (`~/home-app` on genericservername), not in this one, and follows that repo's
"Adding an app" steps.

### Layout

Same shape as `tv/`:

```
metrics/
  Dockerfile        build context is the repo root, BASE_PATH build arg
  package.json      install:all, dev, dev:web, build, typecheck, test
  server/           Fastify 4, @home-apps/shared auth, better-sqlite3, vitest
  web/              React 18, Vite 5, Tailwind 4, @home-apps/ui, uPlot for charts
  data/             metrics.db (bind mount, gitignored)
  README.md
```

- Compose service `metrics`, container `home-apps-metrics`, `PORT=23114`, `DATA_DIR=/data`,
  `./metrics/data:/data`.
- Caddy: `redir /metrics /metrics/ 301` and `handle_path /metrics/*` to `metrics:23114`.
- Landing card in `caddy/site/index.html` with its own accent, and a row in the README table.
- Passcode login through `@home-apps/ui` for the pages. `POST /api/runs` takes only the bearer
  token and skips the session check.
- Backup: `deploy/backup-metrics.sh`, the `backup-recipes.sh` pattern, rsyncs `metrics/data/` to
  `megamind:backups/metrics-data` nightly. Losing it loses only history; the gate does not read it.

### Data

SQLite, two tables:

| Table | Columns |
| --- | --- |
| `runs` | `id`, `kind` (`nightly`, `compare`), `sha`, `base_sha`, `pr`, `forgejo_run`, `machine_class`, `started_at`, `received_at`, unique on `(forgejo_run, kind, machine_class)` |
| `clip_results` | `run_id`, `clip`, `tier`, `metrics` (JSON), `red_checks` (JSON), `differing_topics` (JSON), `max_robot_move_um`, `gate`, `problems` (JSON) |

Metrics stay a JSON column so a new metric in `playback.py` needs no migration; the app lists
whatever keys arrive.

### API

| Route | Does |
| --- | --- |
| `POST /api/runs` | Bearer token. Validates the document, inserts or replaces on the unique key |
| `GET /api/runs?kind=&machine=&limit=` | Newest first, with each clip's gate |
| `GET /api/runs/:id` | One run: every clip, metric, delta to the previous run of the same kind and class |
| `GET /api/series?clip=&tier=&metric=&machine=&last=` | Points for one chart: `started_at`, value, sha, run id, gate |
| `GET /api/metrics` | The metric names and clips seen, for the pickers |

### Pages

1. **Overview.** One row per clip and tier. Each key metric shows the latest value, the delta to
   the previous nightly and to 7 back, and a 30-night sparkline. A cell is red when that night's
   `problems` name the metric. A header line gives the latest nightly, its sha linked to the
   Forgejo commit, and its gate.
2. **Metric chart.** One metric, one line per clip, nightlies on the x axis, with the
   `CROSS_CLASS_TOLERANCE` band drawn around the previous value. A point links to its run. Red
   checks show as markers under the axis.
3. **Run.** Every clip's metrics with deltas, the differing topics, the largest robot move, the
   problems, and links to the Forgejo run and commit.
4. **Compare.** `compare` runs by PR: base against head per clip, the same table the PR comment
   carries.

The machine class is a picker on every page, defaulting to `aarch64_sm87_trt10.3_zed5.2`.

### Not in v1

Other CI numbers (suite durations, test counts, the x86 runner) and a shared view outside the
tailnet. The document format leaves room for more `tier` values if they come.

## Work packages

1. **WP-M0: first nightly on the current rule.** Merge PR #7, run "First nightly" below.
2. **WP-M1: metrics app**, in home-apps: server, data, API with tests, then pages, then compose,
   Caddy, landing card, README, backup. Seed it from PR #7's recorded runs so the pages have data
   before the first post.
3. **WP-M2: nightly gate and report**, in this repo: `playback_last/`, the previous and 7-back
   gate, `playback report`, the post and spool, `playback history`, and the `record` job change.
   Updates `ci/CLAUDE.md` and `docs/reference/tools/playback_regression.md`.
4. **WP-M3: compare workflow** and its PR comment.
5. **WP-M4: delete the committed lockstep tier** and `playback_series/` after two green nightlies
   on the new gate.

## First nightly

Nightly has not run yet: `~ci/ci-data/nightly_last_sha` does not exist. Run it once the Jetson
baselines are on `main`, by `workflow_dispatch` or at 03:00 UTC, and check:

1. Forgejo 17 honours job `outputs`, `needs` and `if` on jobs that call a reusable workflow. If it
   does not, the `changed` gate moves into `verify.yml` as its first step.
2. `verify jetson` passes lockstep and real-time playback against the `aarch64` baselines, plus
   the release build and ASan gtest.
3. `verify x86` runs the `slow` tests, and the `gpu` tests when no training job holds the GPU.
4. `record` writes `nightly_last_sha`, and a second scheduled night on the same `main` skips.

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

1. Merge PR #7, then run the first nightly by `workflow_dispatch` and work through "First nightly".
2. Build WP-M1 (metrics app) and WP-M2 (nightly gate) as separate PRs, the app first.
3. When WP-M4 lands, move "PR reviewer (later)" into its own plan and delete this one.
