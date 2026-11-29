# Grafana metrics spike

2026-11-29, genericservername (x86_64), WP-M1 step 1 of `docs/plans/metrics_app_plan.md`. Images:
`postgres:18.7`, `postgrest/postgrest:v16.6`, `grafana/grafana:13.3.2`. The three containers
ran by hand on `home-apps_default` behind the home-apps Caddy, with a scratch route.

## Result

7 of 8 checks passed. The telemetry watch was skipped, because step 2 puts Grafana on an
`internal: true` network with no route off the host. Five findings change the plan.

| Check | Result | Evidence |
| --- | --- | --- |
| Grafana under `/metrics/` | Pass | `/metrics/` 200, `/metrics/api/frontend/settings` 200 once PostgREST moved off `/metrics/api/` |
| PostgREST sub-path | Pass at `/metrics-api/` | `/metrics/api/` collides with Grafana's API (finding 3); `/metrics-api/measure?limit=1` 200 |
| Anonymous viewer | Pass | Dashboards open in a private window with no login |
| Telemetry off | Skipped | Replaced by the `internal: true` network in step 2 |
| JWT write and dedup | Pass | Token 201, same body again 201 with one row, no token 401 |
| Column-versus-`doc` trigger | Pass | `sha` mismatch 400, `23514 report columns disagree with doc` |
| `measure_delta` coloring | Pass | Run 34 with sphinx coverage -0.06 and clyde -0.02: `ratio_prev` 1.20 red, 0.400 green, rest 0 green |
| `pg_dump -Fc` restore | Pass | Source and restore both `2\|60` (reports, measure rows); `metrics_reader` reads 60 rows of `measure_delta` |

## Findings

1. **Grafana image.** `grafana/grafana-oss` stopped at 13.0.2 (2026-06-02). `grafana/grafana`
   carries every 13.x release and is the OSS build; Enterprise is `grafana/grafana-enterprise`.
2. **Postgres 18 data mount.** The 18 image refuses a mount at `/var/lib/postgresql/data` and
   exits with "in 18+, these Docker images are configured to store database data in a format
   which is compatible with pg_ctlcluster". Mount `/var/lib/postgresql`; data lands in
   `18/docker/`. The mount directory must be traversable by UID 999: one created under
   `umask 077` failed with `mkdir: cannot create directory '/var/lib/postgresql': Permission denied`.
3. **API route.** Grafana serves its own backend under `/metrics/api/` (`frontend/settings`,
   `user`, `live/ws`). With PostgREST on `/metrics/api/*`, those return PostgREST's
   `PGRST125 Invalid path`. PostgREST moved to `/metrics-api/`.
4. **Writer grant.** PostgREST's `resolution=ignore-duplicates` runs `ON CONFLICT DO NOTHING`,
   and Postgres requires `SELECT` on the conflict-target columns. With insert only, every post
   returned 403 `42501 permission denied for table report`. The writer gets
   `select (forgejo_run, machine_class, side, started_at)`; it still can't read `doc` (403).
5. **`on_conflict` parameter.** Without `?on_conflict=forgejo_run,machine_class,side,started_at`,
   PostgREST targets the `id` primary key and the post fails with 403. Every post carries it.
6. **Coloring.** A field override on `ratio_prev` with cell type Colored background and one
   red threshold at 1 colors the ratio cell. The override's "Apply to entire row" colors the row,
   `delta_prev` included, so no `over_tol` column is needed.
7. **Restore needs the roles.** `pg_dump` carries the grants but not the roles. The restore
   container ran `00_roles.sh` first, then `pg_restore --exit-on-error`.

## Seed

Built from `auto_battlebot/verify/playback_baselines.json` at PR #7 (310f6971), the
`aarch64_sm87_trt10.3_zed5.2` entries, sha 434305b3, run 33. `started_at` is the 310f6971 commit
time, with the realtime document one second later so the unique key keeps both. The baselines hold
realtime metrics as `[low, high]` ranges; the seed uses the midpoints. Realtime metrics have no
`tolerances` entry, so their ratios are null. `max_robot_move_um` is 0 and `differing_topics` is
empty, since a baseline has no previous nightly.

Lockstep document:

```json
{"kind": "nightly", "side": "nightly", "sha": "434305b3722ac39bf108a81696af15d06ba135f6", "base_sha": null, "pr": null, "forgejo_run": 33, "machine_class": "aarch64_sm87_trt10.3_zed5.2", "started_at": "2026-11-28T20:58:28Z", "tolerances": {"opponent_coverage": 0.05, "our_coverage": 0.05, "opponent_jumps_per_min": 2.0, "our_jumps_per_min": 2.0, "linear_mean_abs": 0.05, "angular_mean_abs": 0.05, "moving_fraction": 0.05}, "clips": [
  {"clip": "clyde", "tier": "lockstep", "metrics": {"angular_mean_abs": 0.16253042728564723, "frame_drop_rate": 0.0, "frames": 1800.0, "latency_p95_ms": -0.2053976058959962, "linear_mean_abs": 0.5848998003095172, "moving_fraction": 1.0, "opponent_coverage": 0.8954974986103391, "opponent_jumps_per_min": 8.0, "our_coverage": 0.7915508615897721, "our_jumps_per_min": 6.0}, "red_checks": [], "differing_topics": [], "max_robot_move_um": 0.0, "gate": "pass", "problems": []},
  {"clip": "sphinx", "tier": "lockstep", "metrics": {"angular_mean_abs": 0.16785384716334134, "frame_drop_rate": 0.0, "frames": 1800.0, "latency_p95_ms": -0.24318695068359375, "linear_mean_abs": 0.6274160627505531, "moving_fraction": 1.0, "opponent_coverage": 0.8788215675375208, "opponent_jumps_per_min": 5.0, "our_coverage": 0.9555308504724848, "our_jumps_per_min": 9.0}, "red_checks": [], "differing_topics": [], "max_robot_move_um": 0.0, "gate": "pass", "problems": []},
  {"clip": "wreck_creation", "tier": "lockstep", "metrics": {"angular_mean_abs": 0.16070843777106536, "frame_drop_rate": 0.0, "frames": 1800.0, "latency_p95_ms": -0.19116401672363287, "linear_mean_abs": 0.6136466814950488, "moving_fraction": 1.0, "opponent_coverage": 0.9794330183435241, "opponent_jumps_per_min": 3.0, "our_coverage": 0.9760978321289605, "our_jumps_per_min": 13.0}, "red_checks": [], "differing_topics": [], "max_robot_move_um": 0.0, "gate": "pass", "problems": []}
]}
```

Realtime document:

```json
{"kind": "nightly", "side": "nightly", "sha": "434305b3722ac39bf108a81696af15d06ba135f6", "base_sha": null, "pr": null, "forgejo_run": 33, "machine_class": "aarch64_sm87_trt10.3_zed5.2", "started_at": "2026-11-28T20:58:29Z", "tolerances": {"opponent_coverage": 0.05, "our_coverage": 0.05, "opponent_jumps_per_min": 2.0, "our_jumps_per_min": 2.0, "linear_mean_abs": 0.05, "angular_mean_abs": 0.05, "moving_fraction": 0.05}, "clips": [
  {"clip": "clyde", "tier": "realtime", "metrics": {"frame_drop_rate": 0.04072481977202553, "latency_p95_ms": 15.655326843261719}, "red_checks": ["relay_publish_link"], "differing_topics": [], "max_robot_move_um": 0.0, "gate": "pass", "problems": []},
  {"clip": "sphinx", "tier": "realtime", "metrics": {"frame_drop_rate": 0.09136764874469792, "latency_p95_ms": 15.767741203308105}, "red_checks": ["relay_publish_link"], "differing_topics": [], "max_robot_move_um": 0.0, "gate": "pass", "problems": []},
  {"clip": "wreck_creation", "tier": "realtime", "metrics": {"frame_drop_rate": 0.18653775845960108, "latency_p95_ms": 15.597200393676758}, "red_checks": ["camera_frames_link", "perception_link", "relay_publish_link"], "differing_topics": [], "max_robot_move_um": 0.0, "gate": "pass", "problems": []}
]}
```

Each post wraps the document as a row, with the top-level columns copied from it:

```bash
jq '{kind, side, sha, base_sha, pr, forgejo_run, machine_class, started_at, doc: .}' doc.json > row.json
U='https://genericservername.tail291fd.ts.net/metrics-api/report?on_conflict=forgejo_run,machine_class,side,started_at'
curl -s -w ' %{http_code}\n' "$U" -H 'Content-Type: application/json' \
  -H 'Prefer: resolution=ignore-duplicates' -H "Authorization: Bearer $(cat token)" -d @row.json
```

Writer token, an HS256 JWT signed with `PGRST_JWT_SECRET`:

```bash
python3 -c 'import base64,hmac,hashlib,json,sys
b=lambda x: base64.urlsafe_b64encode(x).rstrip(b"=")
h=b(json.dumps({"alg":"HS256","typ":"JWT"}).encode()); p=b(json.dumps({"role":"metrics_writer"}).encode())
print((h+b"."+p+b"."+b(hmac.new(sys.argv[1].encode(),h+b"."+p,hashlib.sha256).digest())).decode())' "$PGRST_JWT_SECRET"
```

## Schema that passed

`init/00_roles.sh`, which reads the passwords from the container environment:

```bash
#!/bin/bash
psql -v ON_ERROR_STOP=1 -U "$POSTGRES_USER" -d "$POSTGRES_DB" \
  -v reader_pw="$METRICS_READER_PASSWORD" -v auth_pw="$METRICS_AUTHENTICATOR_PASSWORD" <<'SQL'
create role metrics_reader login password :'reader_pw';
create role metrics_writer nologin;
create role authenticator login noinherit password :'auth_pw';
grant metrics_reader, metrics_writer to authenticator;
SQL
```

`init/01_schema.sql`:

```sql
create table report (
  id            bigserial primary key,
  kind          text not null check (kind in ('nightly', 'compare')),
  side          text not null check (side in ('nightly', 'base', 'head')),
  sha           text not null,
  base_sha      text,
  pr            integer,
  forgejo_run   integer not null,
  machine_class text not null,
  started_at    timestamptz not null,
  doc           jsonb not null,
  unique (forgejo_run, machine_class, side, started_at)
);

create function report_matches_doc() returns trigger language plpgsql as $$
begin
  if new.kind is distinct from new.doc->>'kind'
     or new.side is distinct from new.doc->>'side'
     or new.sha is distinct from new.doc->>'sha'
     or new.base_sha is distinct from new.doc->>'base_sha'
     or new.pr is distinct from (new.doc->>'pr')::integer
     or new.forgejo_run is distinct from (new.doc->>'forgejo_run')::integer
     or new.machine_class is distinct from new.doc->>'machine_class'
     or new.started_at is distinct from (new.doc->>'started_at')::timestamptz
  then
    raise exception 'report columns disagree with doc' using errcode = '23514';
  end if;
  return new;
end
$$;

create trigger report_matches_doc before insert or update on report
  for each row execute function report_matches_doc();

create view measure as
select r.id as report_id, r.kind, r.side, r.sha, r.base_sha, r.pr, r.forgejo_run,
       r.machine_class, r.started_at,
       c->>'clip' as clip, c->>'tier' as tier,
       m.metric, m.value,
       (r.doc->'tolerances'->>m.metric)::float8 as tolerance
from report r
cross join lateral jsonb_array_elements(r.doc->'clips') c
cross join lateral (
  select key as metric, value::float8 as value
  from jsonb_each(c->'metrics') where jsonb_typeof(value) = 'number'
  union all
  select * from (values
    ('max_robot_move_um', (c->>'max_robot_move_um')::float8),
    ('red_check_count', jsonb_array_length(coalesce(c->'red_checks', '[]'))::float8),
    ('differing_topic_count', jsonb_array_length(coalesce(c->'differing_topics', '[]'))::float8),
    ('gate_pass', case c->>'gate' when 'pass' then 1.0 when 'fail' then 0.0 end)
  ) v(metric, value) where value is not null
) m;

create view measure_delta as
with w as (
  select *,
         value - lag(value, 1) over k as delta_prev,
         value - lag(value, 7) over k as delta_7
  from measure where kind = 'nightly'
  window k as (partition by machine_class, clip, tier, metric order by started_at, report_id)
)
select *,
       abs(delta_prev) / nullif(tolerance, 0) as ratio_prev,
       abs(delta_7) / nullif(tolerance, 0) as ratio_7
from w;

revoke all on report, measure, measure_delta from public;
grant usage on schema public to metrics_reader, metrics_writer;
grant select on report, measure, measure_delta to metrics_reader;
grant insert on report to metrics_writer;
grant select (forgejo_run, machine_class, side, started_at) on report to metrics_writer;
grant usage on sequence report_id_seq to metrics_writer;
```

PostgREST ran with `PGRST_DB_URI` (as `authenticator`), `PGRST_DB_ANON_ROLE=metrics_reader` and
`PGRST_JWT_SECRET`, with no config file.

## Next steps

1. Fold findings 1 to 7 into `docs/plans/metrics_app_plan.md` and the CI plan's "Metrics history"
   section (`/metrics-api/`, `?on_conflict=`).
2. Build step 2 in home-apps from the schema above.
