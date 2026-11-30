# Metrics app

Grafana at `https://genericservername.tail291fd.ts.net/metrics/`, backed by Postgres, with
PostgREST at `/metrics-api/` as the write and read API. It holds the history of the playback
report documents that CI posts. It lives in the home-apps repo (`~/home-apps/metrics/` on
genericservername); `metrics/README.md` there has first start, roles, token rotation, migrations,
and backup and restore. The gate never reads it.

## Services

| Service | Image | Reached at |
| --- | --- | --- |
| `metrics-db` | `postgres:18.7` | nothing outside `metrics-internal` |
| `metrics-api` | `postgrest/postgrest:v16.6` | `/metrics-api/` through Caddy (`handle_path`) |
| `metrics-grafana` | `grafana/grafana:13.3.2` | `/metrics/` through Caddy (`handle`, prefix kept) |

- All three sit on `metrics-internal`, a Docker network with `internal: true`, so none has a
  route off the host. Caddy joins it and `default`. Grafana can't reach grafana.com whatever
  `grafana.ini` says.
- PostgREST is on `/metrics-api/` because Grafana serves its own backend under `/metrics/api/`.
- Anonymous viewers get the Viewer role. Nightly is the org home dashboard
  (`homeDashboardUID=metrics-nightly`), set through the API and stored in Grafana's SQLite.

## Schema

One `report` row per document:

```
report(id, kind, side, sha, base_sha, pr, forgejo_run, machine_class, started_at, doc jsonb)
unique (forgejo_run, machine_class, side, started_at)
```

- `kind` is `nightly` or `compare`; `side` is `nightly`, `base` or `head`.
- The top-level columns repeat fields of `doc`. A trigger rejects a row where they disagree
  (`23514 report columns disagree with doc`, HTTP 400).
- `measure`: one row per report, clip, tier and metric, with `value` and `tolerance` (from the
  document's `tolerances` map). Metrics are every number in a clip's `metrics`, plus
  `max_robot_move_um`, `red_check_count`, `differing_topic_count` and `gate_pass` (1 or 0).
- `measure_delta`: `measure` for `kind = 'nightly'`, plus `delta_prev` and `delta_7` (lag 1 and
  lag 7 over `started_at` per machine class, clip, tier and metric) and `ratio_prev` and `ratio_7`
  (`abs(delta) / tolerance`). A ratio of 1 or more is past the gate's tolerance.
- New metric keys and tiers show up in both views with no schema change.

## Roles

| Role | Can |
| --- | --- |
| `metrics_writer` | `insert` on `report`, `select` on its four unique-key columns only |
| `metrics_reader` | `select` on `report`, `measure`, `measure_delta`; PostgREST's anonymous role and Grafana's datasource login |
| `authenticator` | log in for PostgREST, `noinherit`, granted both roles above |
| `metrics_owner` | everything; migrations only |

## Writing a report

The writer token is an HS256 JWT `{"role": "metrics_writer"}` with no expiry, at
`~ci/.config/auto-battlebot/metrics_token` on compute-1 (mode 600, owner `ci`). Any job on compute-1 runs pushed
code as `ci` and can read it, so a pushed branch could post a fake run. Each report carries its sha
and Forgejo run, so a fake shows up as a point with no matching nightly.

```bash
U='https://genericservername.tail291fd.ts.net/metrics-api/report?on_conflict=forgejo_run,machine_class,side,started_at'
jq '{kind, side, sha, base_sha, pr, forgejo_run, machine_class, started_at, doc: .}' doc.json |
  curl -s -w '%{http_code}\n' "$U" -H 'Content-Type: application/json' \
    -H 'Prefer: resolution=ignore-duplicates' \
    -H "Authorization: Bearer $(cat ~/.config/auto-battlebot/metrics_token)" -d @-
```

| Response | Meaning |
| --- | --- |
| 201 | stored, or already stored (a replay is a no-op) |
| 400 | a column disagrees with `doc` |
| 401 | no token |
| 403 | `on_conflict` missing; PostgREST then targets `id` and the writer can't read it |

Reads need no token: `GET /metrics-api/measure?clip=eq.sphinx&metric=eq.opponent_coverage`.

## Dashboards

Provisioned from `metrics/grafana/dashboards/` in home-apps, with `allowUiUpdates: false`.
Variables `machine_class`, `clip` and `tier` on each.

- **Nightly** (`metrics-nightly`, 90 days): time series per key metric, one series per clip, and a
  table of the latest nightly from `measure_delta` with rows red at `ratio_prev` or `ratio_7` of 1
  or more.
- **Run** (`metrics-run`): one Forgejo run's reports, red checks, differing topics and problems
  per clip, and a link to the run.
- **Compare** (`metrics-compare`): base against head per clip and metric for a PR's latest
  compare run.

## Backup

`deploy/backup-metrics.sh` runs from cron at 03:53 and writes `pg_dump -Fc` to
`megamind:backups/metrics-data/metrics.dump`. The dump has the grants but not the roles, so a
restore starts a fresh `postgres:18.7` with only `00_roles.sh` in `/docker-entrypoint-initdb.d`,
then runs `pg_restore --exit-on-error`.
