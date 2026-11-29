# Metrics app plan (WP-M1)

WP-M1 of `docs/plans/forgejo_ci_plan.md`. It puts Grafana OSS at `/metrics/` on genericservername,
backed by Postgres, with PostgREST as the write and read API. The nightly gate (WP-M2) and the
compare workflow (WP-M3) post their report documents there. All of the work is in the home-apps
repo (`~/home-apps` on genericservername). This repo gets no code in WP-M1, only this plan and the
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
  - `metrics_writer`: `insert` on `report`, `usage` on the sequence, and `select` on the four
    unique-key columns only. `ON CONFLICT DO NOTHING` needs that `select`; without it every post
    gets 403. The writer still can't read `doc`.
  - `metrics_reader`: `select` on `report` and the views. PostgREST's anonymous role, and the role
    Grafana's datasource logs in as.
  - `authenticator`: the login role PostgREST connects as, `noinherit`, granted both roles above.
  - The owner role runs migrations only.

The schema lives in `metrics/db/init/`: `00_roles.sh` creates the roles with passwords from the
container environment, and `01_schema.sql` holds the table, trigger, views and grants. Both are in
the spike doc as they passed. The Postgres image runs them on first start. Later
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
   and `delta_7`. A field override on `ratio_prev` (and one on `ratio_7`) sets a colored-background
   cell, red at 1 or over, applied to the entire row, so a single threshold works for every
   metric's tolerance and the delta cells turn red with it.
2. **Run**: variable `forgejo_run`. Red checks, differing topics and problems per clip, read from
   `doc`, plus a link to `/forgejo/beb/auto-battlebot/actions/runs/<n>`.
3. **Compare**: variable `pr`, which selects the latest compare run for that PR. Base against head
   per clip and metric, with the delta, and the differing topics.

## Step 1: spike (done)

Done 2026-11-29: `docs/experiments/platform/2026-11-29_grafana_metrics_spike.md`. 7 of 8 checks
passed; the 24 h telemetry watch was skipped for the `internal: true` network below. The doc holds
the passing schema, the seed documents, the `curl` post and the token command, which WP-M2's tests
use as fixtures. Its findings are folded into step 2.

## Step 2: build it in home-apps

### Layout

```
metrics/
  db/init/00_roles.sh      roles, passwords from .env (first start only)
  db/init/01_schema.sql    table, trigger, views, grants (first start only)
  db/migrations/*.sql      later changes, applied by hand
  db/data/                 Postgres data dir (bind mount, gitignored)
  grafana/grafana.ini
  grafana/provisioning/datasources/metrics.yaml
  grafana/provisioning/dashboards/metrics.yaml
  grafana/dashboards/{nightly,run,compare}.json
  grafana/data/            Grafana's own SQLite (bind mount, gitignored)
  backup/                  latest dump (gitignored)
  README.md                roles, token rotation, migrations, restore
```

Secrets go in `metrics/.env`, which is gitignored, mode 600: the Postgres owner, reader and
`authenticator` passwords, the PostgREST JWT secret and the Grafana admin password. Each is
`openssl rand -hex 24` (`-hex 32` for the JWT secret, which PostgREST needs at 32 characters or
more). Create the data directories under the default `umask 002`: Postgres runs as UID 999 and
fails with `Permission denied` on a directory only `ben` can enter.

### Compose

Image-only services like `forgejo`, with no `build:`, all `restart: unless-stopped`, reached only
through Caddy (`expose`, no `ports`):

- `metrics-db`, container `home-apps-metrics-db`, `postgres:18.7`. Mounts `./metrics/db/init` at
  `/docker-entrypoint-initdb.d` and `./metrics/db/data` at `/var/lib/postgresql`. The 18 image
  refuses a mount at `/var/lib/postgresql/data`; the data lands in `db/data/18/docker/`.
- `metrics-api`, container `home-apps-metrics-api`, `postgrest/postgrest:v16.6`, port 3000. Config
  is all environment: `PGRST_DB_URI` as `authenticator`, `PGRST_DB_ANON_ROLE=metrics_reader` and
  `PGRST_JWT_SECRET` from `.env`. No `postgrest.conf`.
- `metrics-grafana`, container `home-apps-metrics-grafana`, `grafana/grafana:13.3.2`, port 3000.
  `grafana/grafana-oss` stopped at 13.0.2; `grafana/grafana` is the OSS build. Mounts
  `grafana.ini`, `provisioning/` and `dashboards/` read-only and `grafana/data/` read-write.

These are the tags the spike passed on. Upgrade on purpose, with a backup first.

The three metrics services join only `metrics-internal`, a network with `internal: true`, so none
of them has a route off the host. `caddy` joins both `default` and `metrics-internal` to proxy
them, and lists `default` explicitly because naming any network drops the implicit one. This
holds Grafana to "sends nothing to grafana.com" whatever `grafana.ini` says, including after an
upgrade adds a call the settings don't cover. Grafana can't install plugins at runtime, which
WP-M1 doesn't need: the Postgres datasource is built in.

### Caddy

PostgREST gets its own prefix, `/metrics-api/`, because Grafana serves its backend under
`/metrics/api/` (`frontend/settings`, `user`, `live/ws`). Grafana keeps its prefix (`handle`, not
`handle_path`), because `serve_from_sub_path` expects to see `/metrics/`.

```
redir /metrics /metrics/ 301

handle_path /metrics-api/* {
    reverse_proxy metrics-api:3000
}

handle /metrics/* {
    reverse_proxy metrics-grafana:3000
}
```

### Token

A JWT with `{"role": "metrics_writer"}`, signed with the PostgREST secret and with no expiry,
stored at `~ci/.config/auto-battlebot/metrics_token` on compute-1, mode 600, owner `ci`. The
spike doc has the standard-library command that mints it. Rotating it means a new secret in
`.env`, a PostgREST restart and a new token file. The README has the steps.

Every post goes to
`/metrics-api/report?on_conflict=forgejo_run,machine_class,side,started_at` with
`Prefer: resolution=ignore-duplicates`. Without `on_conflict`, PostgREST targets the `id` primary
key and the post fails with 403.

### Landing card and README

- A Grafana tile on the Caddy home page (`caddy/site/index.html`), after the `megamind-sensors`
  tile: `<a class="app" href="/metrics/" style="--app: #a67ce8">` with the same `mark`, `label` and
  `go` structure as the others. Name `Metrics`, description "Grafana: nightly playback metrics per
  clip, with deltas against the previous and 7-back nightly", and a chart-line `mark` icon. The
  accent is a purple no other tile uses. `/metrics/` opens the Nightly dashboard, set as the org
  home dashboard; the Run and Compare dashboards are one click away in Grafana, since a tile is a
  single link.
- A row in the home-apps README table.

### Backup

`deploy/backup-metrics.sh`, following `backup-recipes.sh`:

1. `docker exec home-apps-metrics-db pg_dump -U <owner> -Fc metrics > metrics/backup/metrics.dump`
2. `rsync -a --delete metrics/backup/ megamind:backups/metrics-data/`, with the destination
   overridable through `METRICS_BACKUP_DEST`.

The dump carries the grants but not the roles. A restore starts a fresh `postgres:18.7` with
`.env` and only `00_roles.sh` in `/docker-entrypoint-initdb.d`, then runs
`pg_restore -d metrics --exit-on-error`. The README has the steps; the spike restored this way
with matching row counts.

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
3. Run `backup-metrics.sh` by hand, restore the dump on megamind into a scratch `postgres:18.7`
   container that ran `00_roles.sh` first, and compare row counts.
4. `docker compose restart metrics-db metrics-api metrics-grafana`. The seed survives, and the
   dashboards come back from files.
5. `docker exec home-apps-metrics-grafana wget -q -T 5 -O /dev/null https://grafana.com` fails,
   because `metrics-internal` has no route out.

## Not in WP-M1

- Posting from CI. That is WP-M2's `playback post` and the `record` job change.
- Grafana alerting. The gate lives in `auto_battlebot/verify/playback.py`, and Grafana raises
  nothing.
- Other CI numbers (suite durations, test counts), the x86 testbed's history, and access from
  outside the tailnet.

## Next steps

1. Build step 2 as one home-apps commit and run "Verify". Then mark WP-M1 done in the CI plan and
   delete this file.
2. Tear down the spike: remove the `spike-metrics-*` containers and the scratch Caddy route
   (home-apps `c8d9458`), and delete `~/metrics-spike/` once step 2 has what it needs.
