# Nav scoring

`auto_battlebot/eval/nav/` scores one bout or scenario. Two callers feed it:

- `auto_battlebot/rl/score_field_session.py` reads an MCAP and scores its autonomous intervals.
- `auto_battlebot/rl/evaluate.py` runs a policy in a `VecEnv`. `EpisodeRecorder` in
  `auto_battlebot/rl/metrics.py` keeps the `TrackedState` of each step, and `summarize` averages
  the scored episodes.

Both build a `NavSeries` and a list of `Interval`s and call `score_bout`, which returns the events
and a `UnitTotals`. `test_score_field_session.py` plays one drive through both and compares every
event and total.

```
source scripts/activate_python.sh
python -m auto_battlebot.rl.score_field_session data/recordings/<session>.mcap [...]
python -m auto_battlebot.rl.score_field_session data/recordings/<session>.mcap --clips hit_taken pin
```

## Inputs

`NavSeries` holds tracked poses, the requested command, the robot's upside-down flag, its motor
guard scale, the arena half size and known holes. A signal that was not recorded is `None`, and
every metric that needs it gets a denominator of 0. An untracked robot is NaN.

| Signal | Recording | Simulation (`Step.tracked`) |
| --- | --- | --- |
| Poses | `/status/tracks` | the estimator output the observation is built from |
| Command | transmitter `process` diagnostics | the policy action |
| Upside down | `/robot/espnow_telemetry` | our chassis up axis below 0 |
| Guard scale | `/robot/espnow_telemetry` | not modelled |
| Holes | none when `static_count` stays 0, otherwise unknown | the scenario's holes |

MuJoCo contacts and the opponent's intent never reach the scorer. `EpisodeMetrics` reports the
simulator's wall and block contact counts beside the scores under a `sim_` prefix.

A recording's autonomous intervals are the samples where the robot reports `armed`,
`autonomy_enabled` (SA) and `espnow_active` (it applied an ESP-NOW command). A false value, or
telemetry silent for over 0.2 s, ends the interval. Recordings without robot telemetry fall back
to `runner/autonomy_on_s`, and the report says arming is unknown.

## Events

Each interval is scored on its own, so no event spans two. Contact means the two hulls are within
`contact.gap_m`.

Mk2's tracked pose is its axle and Mk3's is its footprint centre. `our_robot.footprint_center_x_m`
puts Mk2's hull 0.043 m ahead of the pose, from 0.0255 m behind the axle to 0.1115 m ahead. The
wedge box runs from `wedge_back_x_m` ahead of the axle to the nose of that hull. Tests hold the
offset and both sizes to `config/_common.toml`, and Mk2's hull to its collision mesh within 2 mm.

| Quantity | Measured from | In training (`warp_nav.py`) |
| --- | --- | --- |
| Hull gap, wedge gap, wall gaps | Mk2's hull and wedge boxes | MuJoCo contacts on the collision mesh |
| Weapon arc: bearing off Mk3's heading | axle | axle for the danger term, the contact point for hits and strikes |
| Centre distance: closing rule, `min dist` | axle | axle in the danger term |
| Hazard entry | axle | axle in the hole term |
| `our bearing`: Mk3 off our heading | axle | axle in the observation |
| Our speed, for pins and stuck | axle | axle |

Tracks give no contact point, so contacts use the axle's bearing too. One arc for every rule means
a contact is either a hit candidate or a back wedge, never both.

| Event | Rule |
| --- | --- |
| `hit_taken` | Contact inside the arc, and the distance from our axle to Mk3's centre fell by `hit.closing_distance_m` within `hit.closing_window_s`. With no track in that window it counts |
| `back_wedge` | Our wedge box within `contact.gap_m` of the opponent, outside the arc. Credit stops while a pin inside it is past `pin.cap_s` |
| `pin` | A back wedge held `pin.min_s` with the opponent slow, or moving with us while we drive forward. Credit stops at `pin.cap_s` |
| `stuck` | Slow within `stuck.wall_gap_m` of a wall for `stuck.min_s`, with no back wedge. Marked `wedge_in_edge_gap` when the wedge was at the wall under command for over half of it |
| `flip` | Upside down for `flip.min_s` |
| `hazard_entry` | Our axle inside a hole |
| `disengaged` | No contact for `disengaged.min_s` with both robots tracked. A dropout does not restart the clock, and its time does not count |

Samples of one kind up to `contact.merge_gap_s` apart join into one event. The gap earns no time:
`active_s` sums only the samples that met the rule, and the minimum durations apply to it. A longer
gap starts a new event with its own cap. A flip or a disengaged stretch ends at the first sample
that breaks it. One sample stands for at most `sampling.max_sample_s`.

## Totals

Each metric is a numerator and a denominator (`contract.py`), so statistics can recompute the ratio
over resampled bouts.

- Headlines: `net_exchange` is (wedge s + credited pin s - `hit.penalty_s` x hits) over active
  minutes. `weapon_exposure` is seconds in the arc with the hulls within `exposure.gap_m`, over
  active seconds. Untracked time stays in the denominator, and `tracked` reports its share.
- Guardrails: `hits_taken`, `stuck`, `flips`, `hazard_entries`, `disengaged`.
- Everything else is `ungated`. `arc_contacts_not_closing` counts contacts inside the arc that the
  closing rule kept out of `hits_taken`.

A pin earns its credit on top of the wedge seconds under it. Both stop when that pin reaches
`pin.cap_s`, so one hold earns at most twice the cap. A wedge that never becomes a pin has no cap.

## Profiles

`auto_battlebot/eval/nav/profiles/<robot>.toml` holds the geometry and every threshold. Only
`mr_stabs_mk2` exists, and it is provisional. `metric_version` contains a digest of the profile, so
any edit to a value gives a new version. Bump `SCORER_VERSION` in `profile.py` when a rule changes.
