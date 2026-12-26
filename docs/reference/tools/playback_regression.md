# Playback regression tiers

`scripts/verify --playback` and `scripts/verify --realtime` replay fixed clips of the NHRL May
eval recordings through the full app. The lockstep tier gates each clip on the runs stored on this
box; the real-time tier gates on committed A/A bounds. The code is the
`auto_battlebot/verify/playback/` package; tests are in `auto_battlebot/verify/playback/tests/`.

| Module | Holds |
| --- | --- |
| `clips.py` | the clip catalog (`clips.toml`), machine class, scratch profiles, running the app |
| `digest.py` | reading a clip's MCAP: topic hashes, metrics, red checks, series |
| `lockstep.py` | the lockstep gate: two runs agree, previous and 7-back runs, the stored reference |
| `realtime.py` | the real-time A/A bounds (`baselines.json`) and their check |
| `check.py` | one tier's run over the selected clips, `results.json` and `clips.json` |
| `metrics_report.py` | the report document, the spool, posting and `history` |
| `compare_comment.py` | the compare PR comment |
| `cli.py` | `python -m auto_battlebot.verify.playback` |

## Commands

```bash
scripts/verify --playback                 # build the app, lockstep clips against this box's last run
scripts/verify --realtime                 # build the app, real-time clips against A/A bounds
scripts/verify --fast --playback          # lint and the fast suites, then the lockstep clips
venv/bin/python -m auto_battlebot.verify.playback check --tier lockstep --clip sphinx
venv/bin/python -m auto_battlebot.verify.playback baseline       # real-time A/A bounds, 20 runs
venv/bin/python -m auto_battlebot.verify.playback machine    # this box's machine class
venv/bin/python -m auto_battlebot.verify.playback check --tier lockstep --nightly
venv/bin/python -m auto_battlebot.verify.playback report --kind nightly   # into the spool
venv/bin/python -m auto_battlebot.verify.playback post
venv/bin/python -m auto_battlebot.verify.playback history --clip sphinx --metric opponent_coverage --last 30
```

A tier flag alone runs only that tier. With `--fast`, `--changed`, or `--suite` the suites run
too, in parallel with the tier. Each clip's app log, scratch profile, and MCAP land in
`data/verify/playback/<stamp>_<tier>/<clip>/`; the newest 5 runs are kept. `results.json` in the
run directory holds every clip's hashes and metrics, and `clips.json` holds each clip's entry
for the report document.

`baseline` writes the real-time bounds to `auto_battlebot/verify/playback/baselines.json`. `check`
never writes it, so a bounds change always shows in the diff next to the code that caused it.

## Clips

`auto_battlebot/verify/playback/clips.toml` lists one 1,800-frame (60 s) clip per eval recording.
The path and start frame come from `config/playback/recordings.toml`; a clip can set its own
`start_frame`.

| Clip | Recording | Start frame | Profile base |
| --- | --- | --- | --- |
| `clyde` | `2026-05-02T10-06-06` | 8000 | `mrs_buff_mk3` |
| `sphinx` | `2026-05-02T11-45-08` | 13000 | `mrs_buff_mk3` |
| `wreck_creation` | `2026-05-02T14-12-27` | 3000 | `mrs_buff_mk3` |

The harness writes a scratch profile per clip that extends `playback/<robot>_lockstep` or
`playback/<robot>_playback` and sets `svo_file_path`, `svo_start_frame`, `svo_max_frames`, and
`[mcap] recordings_dir`. The app closes after `svo_max_frames` frames.

## Lockstep tier

`config/playback/_lockstep.toml` extends `_playback` and removes every run-to-run difference
found so far:

| Setting | Why |
| --- | --- |
| `svo_real_time_mode = false` | the SDK hands over every frame instead of skipping when the pipeline is slow |
| `svo_decode_to_start = true` | grabs with depth off up to the start frame; a seek lands on a non-keyframe and the next frames decode with garbage depth |
| `position_tracking = false` | ZED positional tracking drifts apart between runs (first difference at frame 108 of `clyde`); with it on, depth differs too |
| `rebase_stamps = false` | stamps stay on the recording clock instead of a wall-clock offset |
| `[clock] type = "SteppedClock"` | the clock follows frame stamps until the control loop steps it |
| `SteppedControlLoop`, `rate_hz = 250` | control cycles run inline, one 4 ms period per cycle |
| `max_loop_rate_hz = 0` | no sleep pacing |

`SteppedControlLoop::advance_to(stamp)` runs `floor(dt / period)` cycles and calls
`ControlLoop::run_cycle_at(t)` with `t = last + k * period` for each one. `run_cycle_at` calls
`ClockInterface::step_to(t)` before the cycle. `SteppedClock` takes that time and ignores later
`set()` calls from the runner, so the filter, navigation, and transmitter see a clock that
advances one period per cycle and coasts between frames. `ManualClock` ignores `step_to`, so the
simulation keeps one `now` for every catch-up cycle.

### What gets hashed

Every topic in the output MCAP is hashed in log order (SHA-256 over length-prefixed payloads),
except wall-time data:

- Topics: `/log`, `/diagnostics/health`, `/diagnostics/foxglove_publisher`, and every
  `/status/*` topic (rate-limited on wall time)
- Diagnostics entries with `held: true` (a held section expires on wall time) and the
  `relay_publish_link` entry
- Diagnostics fields `age_ms`, `rate`, `uptime_s`, `viz_dropped`, and every `*elapsed_ms`

What remains is 23 topics per clip, including `/robot_markers`, `/nav_markers`, `/tf`,
`/keypoint_detections`, `/hazard_markers`, and the filter, navigation, and transmitter
diagnostics.

### Two runs agree

Two lockstep runs of the same code on one machine class agree when:

- every topic upstream of the keypoint converter hashes equal, and the red liveness checks match.
- the depth-driven topics (`DEPTH_DRIVEN_TOPICS`: the converter, filter, motion estimator, nav and
  transmitter diagnostics, `/nav_markers`, `/robot_markers`) hash equal, or their per-frame series
  stays within tolerance: the same robot names on every frame, each robot within 1 mm
  (`POSITION_TOLERANCE_M`), and each `linear_out` and `angular_out` within 0.001
  (`COMMAND_TOLERANCE`). The series is the `/robot_markers` positions per frame and the
  transmitter commands, rounded to 6 decimals.

The machine class is `<arch>_sm<compute capability>_trt<major.minor>_zed<major.minor>`, for
example `x86_64_sm89_trt10.14_zed5.5`. TensorRT engines and ZED depth are both tied to it.

On x86 the engine builders use the pip TensorRT pinned in `pyproject.toml`. `run_clip` puts that
wheel's `tensorrt_libs/` first on the app's `LD_LIBRARY_PATH`, and `trt<major.minor>` and the engine
cache key name the wheel's version. A system or CUDA copy of `libnvinfer.so.10` then has no effect on
a clip. The Jetson has no wheel, so the app and the builder both use the apt library there.

### Remaining source of difference

The ZED SDK depth image differs between runs of the same SVO: on compute-1 (JetPack 6.2.1,
ZED 5.2) 767 of 1798 `wreck_creation` frames hash differently across 5 runs. The camera image, the
letterboxed YOLO input, the engine output, and the decoded keypoints match on every frame. The
height gate's median depth absorbs most of it; on 5 frames it changes a keypoint's height, which
moves the projected keypoint 0.7 to 10 µm in the field plane. The tolerance on the depth-driven
topics absorbs that. Measurements:
`docs/experiments/platform/2026-11-22_lockstep_playback_determinism.md`,
`docs/experiments/platform/2026-11-28_lockstep_depth_drift_jetson.md`.

## Lockstep gate

`playback check --tier lockstep` replays each clip twice and fails a clip on any of:

- its two runs disagreeing under the rule above,
- a metric past `METRIC_TOLERANCE` against the previous stored run,
- the same against the run 7 back, so drift under the per-run step still trips,
- a red check the previous run did not have,
- the app failing on the clip.

The reference is `<dir>/<machine class>.json`: the last 7 runs, oldest first, each with its sha, Forgejo run, start time, and per clip the topic hashes, metrics, red
checks and the first run's series, about 600 KB per run for 3 clips. The check appends this run
after every run, pass or fail, so an intended change turns one run red and the next compares
against it. With no stored run for the machine class or the clip, only the two-run check gates.
Both CI nightlies run the lockstep tier, the Jetson and megamind, each against its own file, so
the first x86 nightly gates on its two runs alone and writes the first x86 reference.

| Caller | `<dir>` |
| --- | --- |
| `scripts/verify --nightly --playback` (`check --nightly`) | `~/ci-data/playback_last/` |
| `scripts/verify --playback`, plain `check` | `data/verify/playback_last/` in the checkout |
| `check --reference DIR` | `DIR` |

A local run on a branch therefore compares against the last local run, usually `main`'s. To check
a refactor, run `scripts/verify --playback` on `main`, then on the branch.

The log and `clips.json` list every topic whose hash differs from the previous run, with the
metric deltas, even when nothing crosses a tolerance. When only depth-driven topics differ and the
series stays within tolerance of the previous run's, the list is empty, since depth noise
changes those hashes between runs of the same code. `max_robot_move_um` is the largest robot
move between the clip's two runs.

`--runs 1` replays each clip once and skips the two-run
check. `--app-root DIR` runs `DIR/build/auto_battlebot` with `DIR` as its working directory, so
the profile's `extends` resolves against that checkout's `config/` while this checkout's harness
hashes and scores the output.

## Comparing a PR

`.forgejo/workflows/compare.yml` replays the lockstep clips at a PR's merge base, stores them in a
fresh `compare_ref/`, then replays the head once and gates it on the base. `playback comment`
posts one PR comment: a table of base and head values for each metric in `METRIC_TOLERANCE`
with `**over**` past tolerance, each clip's differing topics, new red checks, and the clips over
the gate. Both documents go to the spool as `kind: compare`, `side: base` and `side: head`, with
`base_sha` and `pr` set, and `metrics post` sends them. The run never fails on the gate.

## Report document

`playback report` joins the `clips.json` of the newest run of each tier (or each `--run-dir`) into
one document: `kind`, `side`, `sha`, `base_sha`, `pr`, `forgejo_run` (`GITHUB_RUN_NUMBER`),
`machine_class`, `started_at` (the earliest tier start), `tolerances` (`METRIC_TOLERANCE`),
`reference` (the previous and 7-back shas), and `clips`. Each clip entry has `clip`, `tier`,
`metrics`, `red_checks`, `differing_topics`, `max_robot_move_um`, `gate` and `problems`. Without
`--out` it writes the document to `~/ci-data/metrics_spool/`.

`playback post` sends each spooled document oldest first to `POST /metrics-api/report` with the
token in `~/.config/auto-battlebot/metrics_token`. A 201 deletes the file, a 400 moves it to
`metrics_spool/rejected/`, and anything else stops the pass and leaves the rest for the next run.
It always exits 0. `playback history` reads `GET /metrics-api/measure` with no token and prints the
rows oldest first with each change. Schema and views: `docs/reference/tools/metrics_app.md`.

## Real-time tier

The clips run under the normal playback profile (`playback/<robot>_playback`: real-time SDK,
`ThreadedControlLoop`, `CameraFollowingClock`, positional tracking on). It scores:

| Metric | From |
| --- | --- |
| `latency_p95_ms` | `/diagnostics/runner` `pipeline.latency_ms` |
| `frame_drop_rate` | gaps in `/camera/frame_meta` `video_frame_index` |
| red checks | `/diagnostics/performance_monitor` entries at level 2 |

The baseline holds each metric's min and max over 20 A/A runs of the same code (about 75 min on
compute-1). Both metrics are better when lower, so a run fails only when a metric is above
`max + m`, with `m = max(max - min, floor)`; the floors are 5 ms and 0.02. A red check no A/A run
saw fails. Run it on an idle box: other GPU or CPU load moves latency more than any code change in
the tier's range.

## Metrics

Both tiers record the same metrics; the lockstep gate uses these:

| Metric | Definition |
| --- | --- |
| `opponent_coverage`, `our_coverage` | fraction of `/robot_markers` messages with a `their_robot*` / `our_robot*` label |
| `opponent_jumps_per_min`, `our_jumps_per_min` | frame-to-frame moves over 0.3 m of the same track, per minute of clip |
| `linear_mean_abs`, `angular_mean_abs` | mean absolute `linear_out` / `angular_out` of `/diagnostics/playback_transmitter` |
| `moving_fraction` | fraction of transmitter samples with either command over 0.05 |
