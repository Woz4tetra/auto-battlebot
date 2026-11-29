# Metrics app plan (WP-M1)

WP-M1 of `docs/plans/forgejo_ci_plan.md`. It puts Bencher Self-Hosted at `/metrics/` on
genericservername, so the nightly gate (WP-M2) and the compare workflow (WP-M3) have somewhere to
post playback metrics. All of the work is in the home-apps repo (`~/home-app` on genericservername).
This repo gets no code in WP-M1, only this plan and the status line in the CI plan.

## Done when

- `https://genericservername.tail291fd.ts.net/metrics/` serves the Bencher console from the tailnet
  without a login.
- The `auto-battlebot` project holds seeded points for 3 clips (clyde, sphinx, wreck_creation) on
  testbed `aarch64_sm87_trt10.3_zed5.2`, for the `lockstep` and `realtime` tiers.
- A `ci` user's API key at `~ci/.config/auto-battlebot/bencher_key` on compute-1 posts a test report
  from compute-1 as `ci`.
- The landing card opens the coverage plot with the default testbed and lockstep benchmarks already
  selected.
- The 03:53 cron writes a consistent `bencher.db` copy to `megamind:backups/metrics-data`.

## Step 1: spike (one evening)

Run both upstream images by hand on genericservername with `docker run`, outside compose and Caddy,
and post the seed data from the dev box. Each check below decides part of step 2 and is written
down in `docs/experiments/platform/YYYY-MM-DD_bencher_spike.md` before moving on.

| Check | Pass | If it fails |
| --- | --- | --- |
| Console works under the `/metrics/` subpath behind `handle_path` | Pages, assets and API calls load through a scratch Caddy route | Console gets its own tailnet port; the landing card links there |
| API port and config path | Confirm the image's listen port (the CI plan says 6610; the upstream default may be 61016) and that it reads `/etc/bencher/bencher.json` | Use what the image does; fix the CI plan |
| No Bencher Plus license for 1 project, 2 users, self-hosted | Server starts and accepts reports with no license key | Stop and rethink WP-M1 before building it |
| `bencher` CLI has a linux aarch64 build | Binary runs on compute-1 and posts a report | WP-M2's `playback post` calls the REST API from Python |
| Replaying a report with the same `--hash`, branch and testbed | One point, not two | WP-M2's `playback post` checks for the hash before posting |
| Saved-plot and perf URLs keep their query | Reloading the URL shows the same testbed, benchmarks and measure | Landing card links to the plots page only |
| SMTP off | Signup confirmation token shows up in the API log | Create users through the API with the admin token |
| `sqlite3 .backup` on the host against the bind-mounted `bencher.db` while the API runs | `.backup` completes, the copy opens, `PRAGMA integrity_check` says `ok` | Back up through the API server's own backup endpoint |

### Seed data

The seed points come from `auto_battlebot/verify/playback_baselines.json` as it stands after PR #7:
the `aarch64_sm87_trt10.3_zed5.2` entries for both tiers, recorded from 434305b3, with
`--ci-number 33`. For each clip and tier, build one Bencher Metric Format file by hand using the CI
plan's "Mapping to Bencher" (benchmark `<clip>/<tier>`, one measure per key in `metrics`,
`red_check_count` from `red_checks`). Post it to branch `main` with `--hash 434305b3...`.

This tests the mapping before WP-M2 writes it as code. A mapping that doesn't fit Bencher gets fixed
in the CI plan, not worked around in the seed. Keep the seed files and the exact `bencher run`
command in the spike doc; WP-M2's tests use them as fixtures.

## Step 2: build it in home-apps

### Layout

```
metrics/
  etc/bencher.json   API server config: console URL, SMTP off, database path
  data/              bencher.db (bind mount, gitignored)
  README.md          users, token rotation, restore from backup
```

### Compose

Two services in `docker-compose.yml`, image-only like `forgejo` (no `build:`), both
`restart: unless-stopped`, reached only through Caddy (`expose`, no `ports`):

- `metrics-api`, container `home-apps-metrics-api`, `ghcr.io/bencherdev/bencher-api:<tag>`. Mounts
  `./metrics/etc:/etc/bencher` and `./metrics/data:/var/lib/bencher/data`.
- `metrics-console`, container `home-apps-metrics-console`, `ghcr.io/bencherdev/bencher-console:<tag>`
  at the same tag. `BENCHER_API_URL=https://genericservername.tail291fd.ts.net/metrics/api`,
  `INTERNAL_API_URL=http://metrics-api:<api port>`.

Pin `<tag>` to the exact release the spike passed on. Upgrades happen on purpose, with a backup first.

### Caddy

Same pattern as the other apps in `caddy/Caddyfile`, with the API route first so it wins:

```
redir /metrics /metrics/ 301

handle_path /metrics/api/* {
    reverse_proxy metrics-api:<api port>
}

handle_path /metrics/* {
    reverse_proxy metrics-console:3000
}
```

If the spike sent the console to its own port, this block shrinks to the API route and the console
port goes in the README.

### Project, users, plots

1. Admin account (me), then the `ci` user, both confirmed from the API log.
2. Project `auto-battlebot`, public. Testbeds are created by the first report that names them.
3. `ci` gets member access to `auto-battlebot` only. Its API key goes to
   `~ci/.config/auto-battlebot/bencher_key` on compute-1, mode 600, owner `ci`.
4. Post the seed files.
5. One saved plot per key measure: `opponent_coverage`, jumps per minute, command means, moving
   fraction, `gate_pass`. Each one on branch `main`, testbed `aarch64_sm87_trt10.3_zed5.2`, every
   `*/lockstep` benchmark. `gate_pass` has no seed point until WP-M2's first nightly.

### Landing card and README

- Card in `caddy/site/index.html` with its own accent. Main link goes to the coverage perf view (the
  URL the spike confirmed keeps its query); a second link goes to the project's plots page.
- Row in the home-apps README table.

### Backup

`deploy/backup-metrics.sh`, following `backup-recipes.sh`:

1. `sqlite3 metrics/data/bencher.db ".backup metrics/data/bencher.db.bak"` on the host (or the
   endpoint the spike picked).
2. `rsync -a --delete metrics/data/ megamind:backups/metrics-data/`, destination overridable with
   `METRICS_BACKUP_DEST`.
3. Remove the `.bak`.

Cron at `53 3 * * *`, after the recipes backup at 03:47 and before the nightly posts. Losing the
database loses only history; the gate never reads it.

## Verify

1. From the dev box: `/metrics/` loads; the coverage plot shows 3 points, one per clip.
2. From compute-1 as `ci`: post a throwaway report to branch `spike-check`, see it in the console,
   delete the branch.
3. Post the same report twice with the same `--hash`; the point count doesn't change (or
   the spike already recorded that it does, and WP-M2 owns the dedup).
4. Run `backup-metrics.sh` by hand; the copy on megamind passes `PRAGMA integrity_check`.
5. `docker compose restart metrics-api metrics-console`; the seed data survives.

## Not in WP-M1

- Posting from CI: that is WP-M2's `playback post` and the `record` job change.
- Thresholds or alerts in Bencher. The gate lives in `auto_battlebot/verify/playback.py`.
- Other CI numbers (suite durations, test counts), the x86 testbed's history, and access from
  outside the tailnet.

## Next steps

1. Run the spike and record each check's result in the spike doc.
2. Fix the CI plan's "Metrics history" and "Mapping to Bencher" sections wherever the spike
   disagrees with them (API port, CLI on aarch64, hash dedup).
3. Build step 2 as one home-apps commit, run "Verify", then mark WP-M1 done in the CI plan and
   delete this file.
