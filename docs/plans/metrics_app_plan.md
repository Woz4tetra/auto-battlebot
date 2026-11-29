# Metrics app plan (WP-M1)

WP-M1 of `docs/plans/forgejo_ci_plan.md`. It puts Grafana OSS at `/metrics/` on genericservername,
backed by Postgres, with PostgREST as the write and read API. The nightly gate (WP-M2) and the
compare workflow (WP-M3) post their report documents there. All of the work is in the home-apps
repo (`~/home-app` on genericservername). This repo gets no code in WP-M1, only this plan and the
CI plan's status line.

## Why three services

- **Grafana** draws dashboards and stores no metrics. It reads Postgres through its built-in
  datasource.
- **Postgres** holds every report document. It is the full record, lists included.
- **PostgREST** is the HTTP front for Postgres. compute-1's `ci` user and its tailnet grant reach
  only `genericservername:443`, so a raw Postgres port would need changes to both `ci_egress.nft`
  and the tailnet grant. PostgREST behind Caddy needs neither.

All three are upstream images with config only, no app code, each pinned to an exact tag.

## Done when

- `https://genericservername.tail291fd.ts.net/metrics/` opens the Nightly dashboard on the tailnet
  without a login.
- Postgres holds a seeded report for testbed `aarch64_sm87_trt10.3_zed5.2`, with 3 clips (clyde,
  sphinx, wreck_creation) on the `lockstep` and `realtime` tiers.
- `curl` from compute-1 as `ci`, using the token at `~ci/.config/auto-battlebot/metrics_token`,
  inserts a report. The same request without the token gets 401.
- Posting the same document twice leaves one row.
- `backup-metrics.sh` writes a `pg_dump` to `megamind:backups/metrics-data` and the dump restores.
- Grafana sends nothing to grafana.com.

## Schema

The writer inserts one row per report document. Views break the document into rows for the
dashboards. Normalizing happens in SQL, so the writer posts the document unchanged and a schema
change never touches the writer.

```sql
create table report (
  id          bigserial primary key,
  kind        text not null check (kind in ('nightly', 'compare')),
  side        text not null check (side in ('nightly', 'base', 'head')),
  sha         text not null,
  base_sha    text,
  pr          integer,
  forgejo_run integer not null,
  machine_class text not null,
  started_at  timestamptz not null,
  doc         jsonb not null,
  unique (forgejo_run, machine_class, side, started_at)
);
```

- The top-level columns are copied from the document when the row is inserted, and the trigger
  fails the insert if they disagree with `doc`.
- The unique key makes a spool replay a no-op: the replay has the same run, side and `started_at`.
  A re-run job in the same Forgejo run has a new `started_at`, so it gets a new row.
- View `measure`: one row per report, clip, tier and metric, with `value`. It covers every key in
  `metrics`, plus `max_robot_move_um`, `red_check_count`, `differing_topic_count` and `gate_pass`
  (1 or 0).
- View `measure_delta`: `measure` for `kind = 'nightly'`, plus `delta_prev` and `delta_7` (window
  `lag` over `started_at` per machine class, clip, tier and metric) and `tolerance`. It also has
  `ratio_prev` and `ratio_7`, each `abs(delta) / tolerance`.
- Tolerances come from the document. WP-M2 adds a top-level `tolerances` map, which is
  `CROSS_CLASS_TOLERANCE` as the gate used it that night. The dashboards read the numbers from the
  data, so `auto_battlebot/verify/playback.py` stays the only place they are set.
- Roles:
  - `metrics_writer`: `insert` on `report` and the sequence, nothing else.
  - `metrics_reader`: `select` on `report` and the views. PostgREST's anonymous role, and the role
    Grafana's datasource logs in as.
  - The owner role runs migrations only.

The schema lives in `metrics/db/init/*.sql`, which the Postgres image runs on first start. Later
changes go in numbered migration files that are applied by hand with `psql`, each logged in the
home-apps README.

## Dashboards

Provisioned from JSON in `metrics/grafana/dashboards/`, with `allowUiUpdates: false`. Every change
goes through a file, so the dashboards are in git. To change one, edit it in the UI, export the
JSON, and commit it.

Every dashboard has variables `machine_class` (default `aarch64_sm87_trt10.3_zed5.2`), `clip`
(multi, default all) and `tier` (default `lockstep`).

1. **Nightly** (home): one time-series panel per key metric (coverage, jumps per minute, command
   means, moving fraction, `gate_pass`), one series per clip, with the sha and Forgejo run in the
   tooltip. Below that is a table of the latest nightly from `measure_delta`: value, `delta_prev`
   and `delta_7`. Cells are colored on `ratio_prev` and `ratio_7`, red at 1 or over, so a single
   threshold works for every metric's tolerance.
2. **Run**: variable `forgejo_run`. Red checks, differing topics and problems per clip, read from
   `doc`, plus a link to `/forgejo/beb/auto-battlebot/actions/runs/<n>`.
3. **Compare**: variable `pr`, which selects the latest compare run for that PR. Base against head
   per clip and metric, with the delta, and the differing topics.

## Step 1: spike (one evening)

Run the three images by hand on genericservername with `docker run` on a scratch Docker network,
plus a scratch Caddy route, before any compose work. Each check decides part of step 2 and gets
recorded in `docs/experiments/platform/YYYY-MM-DD_grafana_metrics_spike.md`.

| Check | Pass | If it fails |
| --- | --- | --- |
| Grafana under `/metrics/` with `root_url` and `serve_from_sub_path = true` | Pages, assets, the API and live reload all load through Caddy `handle /metrics/*` with no prefix strip | Grafana gets its own tailnet port and the landing card links there |
| PostgREST under `/metrics/api/` with `handle_path` | `GET /metrics/api/measure?limit=1` returns JSON | Move it to `/metrics-api/` |
| Anonymous viewer (`[auth.anonymous] enabled = true`, `org_role = Viewer`) | Dashboards open with no login; editing and Explore need the admin login | Turn Explore off with `[explore] enabled = false` |
| Telemetry off (`[analytics] reporting_enabled`, `check_for_updates`, `check_for_plugin_updates` all `false`, and `[news] news_feed_enabled = false`) | Over 24 h, `conntrack` on the host shows no connection from the Grafana container outside the Docker network | Put Grafana on an `internal: true` network with Postgres only, with Caddy joined to both |
| JWT write through PostgREST (`Prefer: resolution=ignore-duplicates`) | Insert with the token returns 201; the same body again leaves one row; no token returns 401 | Write an `rpc/post_report` function that does `on conflict do nothing` |
| The column-versus-`doc` trigger | A body whose `sha` disagrees with `doc.sha` is rejected | Drop the copied columns and index on `doc` expressions instead |
| `measure_delta` table coloring on `ratio_*` | Cells at 1 or over render red; deltas below tolerance don't | Color on a boolean `over_tol` column computed in SQL instead |
| `pg_dump -Fc` restore into a fresh container | Row counts match | Fix the dump flags before writing the backup script |

### Seed data

The seed is one report document per tier, built by hand from
`auto_battlebot/verify/playback_baselines.json` as it stands after PR #7. It has `kind: nightly`,
`side: nightly`, sha 434305b3, `forgejo_run: 33`, and the `aarch64_sm87_trt10.3_zed5.2` entries
for all 3 clips. `tolerances` holds today's `CROSS_CLASS_TOLERANCE`.

Post it with `curl` and the writer token. That tests the document shape and the views before WP-M2
writes the code. If the shape doesn't fit, fix the CI plan's "Metrics history" section, not the
seed. Keep the seed files and the `curl` command in the spike doc, because WP-M2's tests use them
as fixtures.

## Step 2: build it in home-apps

### Layout

```
metrics/
  db/init/*.sql            schema, views, roles (first start only)
  db/migrations/*.sql      later changes, applied by hand
  db/data/                 Postgres data dir (bind mount, gitignored)
  postgrest/postgrest.conf
  grafana/grafana.ini
  grafana/provisioning/datasources/metrics.yaml
  grafana/provisioning/dashboards/metrics.yaml
  grafana/dashboards/{nightly,run,compare}.json
  grafana/data/            Grafana's own SQLite (bind mount, gitignored)
  backup/                  latest dump (gitignored)
  README.md                roles, token rotation, migrations, restore
```

Secrets go in `metrics/.env`, which is gitignored: the Postgres owner password, the reader
password, the PostgREST JWT secret and the Grafana admin password.

### Compose

Image-only services like `forgejo`, with no `build:`, all `restart: unless-stopped`, reached only
through Caddy (`expose`, no `ports`):

- `metrics-db`, container `home-apps-metrics-db`, `postgres:<tag>`. Mounts `./metrics/db/init` at
  `/docker-entrypoint-initdb.d` and `./metrics/db/data` at `/var/lib/postgresql/data`.
- `metrics-api`, container `home-apps-metrics-api`, `postgrest/postgrest:<tag>`, port 3000. Config
  comes from `postgrest.conf`, with `db-anon-role = "metrics_reader"` and `jwt-secret` from
  `.env`.
- `metrics-grafana`, container `home-apps-metrics-grafana`, `grafana/grafana-oss:<tag>`, port 3000.
  Mounts `grafana.ini`, `provisioning/` and `dashboards/` read-only and `grafana/data/` read-write.

Pin each `<tag>` to the exact release the spike passed on. Upgrade on purpose, with a backup first.

### Caddy

The API route goes first so it wins. Grafana keeps its prefix (`handle`, not `handle_path`),
because `serve_from_sub_path` expects to see `/metrics/`.

```
redir /metrics /metrics/ 301

handle_path /metrics/api/* {
    reverse_proxy metrics-api:3000
}

handle /metrics/* {
    reverse_proxy metrics-grafana:3000
}
```

### Token

A JWT with `{"role": "metrics_writer"}`, signed with the PostgREST secret and with no expiry,
stored at `~ci/.config/auto-battlebot/metrics_token` on compute-1, mode 600, owner `ci`. Rotating
it means a new secret in `.env`, a PostgREST restart and a new token file. The README has the
steps.

### Landing card and README

- A card in `caddy/site/index.html` with its own accent, linking to `/metrics/`, which opens the
  Nightly dashboard (set as the org home dashboard). A second link goes to the Run dashboard.
- A row in the home-apps README table.

### Backup

`deploy/backup-metrics.sh`, following `backup-recipes.sh`:

1. `docker exec home-apps-metrics-db pg_dump -U <owner> -Fc metrics > metrics/backup/metrics.dump`
2. `rsync -a --delete metrics/backup/ megamind:backups/metrics-data/`, with the destination
   overridable through `METRICS_BACKUP_DEST`.

Cron at `53 3 * * *`, after the recipes backup at 03:47. Grafana's own SQLite holds only the admin
user and preferences, since dashboards and the datasource are provisioned, so it isn't backed up.
Losing the database loses only history; the gate never reads it.

## Verify

1. From the dev box, `/metrics/` opens the Nightly dashboard with no login, and each panel shows the
   seed point for 3 clips.
2. From compute-1 as `ci`:
   - Post a throwaway document with `forgejo_run: 0`. Check that it appears on the Run dashboard,
     then delete it as the owner.
   - Post it twice and check that it is one row.
   - Post it without the token and check that it gets 401.
3. Run `backup-metrics.sh` by hand, restore the dump on megamind into a scratch `postgres`
   container, and compare row counts.
4. `docker compose restart metrics-db metrics-api metrics-grafana`. The seed survives, and the
   dashboards come back from files.

## Not in WP-M1

- Posting from CI. That is WP-M2's `playback post` and the `record` job change.
- Grafana alerting. The gate lives in `auto_battlebot/verify/playback.py`, and Grafana raises
  nothing.
- Other CI numbers (suite durations, test counts), the x86 testbed's history, and access from
  outside the tailnet.

## Next steps

1. Run the spike and record each check in the spike doc.
2. Fix the CI plan's "Metrics history" section wherever the spike disagrees with it.
3. Build step 2 as one home-apps commit and run "Verify". Then mark WP-M1 done in the CI plan and
   delete this file.
