# Navigation scenario suite

Code: `auto_battlebot/eval/nav/suite/`. The suite is the fixed set of simulated starts every controller is scored on. Two scores compare only when they come from the same suite version.

## Table and version

- `nav_suite_v1.jsonl` holds one scenario per line. A row carries every parameter needed to rebuild the first tick, so editing the generator cannot change a published scenario.
- The version is the SHA-256 of the table's values (`table.content_hash`). Row order, column order, spacing and `1` against `1.0` don't change it. Any value does.
- `table.PINNED_HASHES` holds the published hash of each name. `load_suite` refuses a table that no longer matches. To change the suite, publish a new table under a new name and leave the old one in place.
- `groups.scenario_keys(suite)` gives the `ScenarioKey` per row that the results store joins on.
- `python -m auto_battlebot.eval.nav.suite.generate --out <file>` rebuilds the table from `SUITE_SEED` and prints the hash and the count per group. A test compares the result with the checked-in table.

## Groups

Groups are queries over tags in `groups.py`, so a scenario can be in several.

| Required group | Query | Scenarios in v1 | Smoke |
| --- | --- | --- | --- |
| `open_floor` | `start` is `open` | 64 | 16 |
| `near_wall` | `start` is `near_wall` | 64 | 16 |
| `corner` | `start` is `corner` | 64 | 16 |
| `wedge_in_edge_gap` | `start` is `wedge_in_edge_gap` | 64 | 16 |
| `low_battery` | `battery_v` at most 14.4 | 64, 16 from each start above | 16 |
| `held_out_human` | `opponent` is `replay` and `split` is `holdout` | 0 | 0 |

`facing_weapon` (32), `large_arena` (over 1.6 m) and `pursuit_opponent` are diagnostics. They never block a verdict.

`require_full_coverage(suite, scored_ids)` raises until every scenario of every required group is scored, and names each group that blocks. `held_out_human` is empty in v1 because the dedicated Mk3 driving session is not recorded, so v1 cannot give a full verdict. Adding that session makes `nav_suite_v2`.

The 72 smoke rows carry `smoke = true`.

## What the lockstep world can set

`lockstep.to_scenario(row)` returns the `Scenario` that `LockstepWorld` takes. It raises `UnsupportedScenarioError`, naming the columns, when the world would run the row under other conditions than its tags say.

| Column | Lockstep support |
| --- | --- |
| `seed`, `robot`, `opponent`, `opponent_speed`, `opponent_draw`, `opponent_robot`, `our_pose`, `opponent_pose`, `arena_m`, `latency_s`, `episode_s` | Set per scenario |
| `battery_v` | Fixed at `NOMINAL_PACK_V`, 15.2 V |
| `surface_grip` | Fixed at 1.0, the fitted tire and skid grip |
| `sensing` | Fixed at `simulation/sensing_models/provisional_rl.toml` by the eval server |
| `dropout` | Off in that sensing model |
| `drive_mode` | Fixed at `yaw_loop` |
| `edge_gap` | No wall notch in the world |
| `source`, `source_offset_s` | Replays come only from `simulation/opponent_tracks/replay_tracks.npz` |

176 of the 288 rows run today, 44 of them smoke. The `low_battery` and `wedge_in_edge_gap` rows wait on voltage and wall geometry in the world. When the world learns to set a column, change its entry in `lockstep.SETTABLE`.

## Starts

- `our_pose` is the drive origin, the pose `LockstepWorld` places. Mk2's collision shape reaches 0.111 m ahead of it, 0.030 m behind and 0.081 m to each side.
- Near-wall and corner starts leave 0.01 to 0.05 m between that shape and the wall. Open starts leave at least 0.2 m.
- Edge-gap starts point the nose 30 to 80 degrees to the wall with the leading corner `edge_gap.fillet_m` past its face. The gap (2 to 5 mm) and board radius (3 to 6 mm) are assumed ranges. Nobody has measured the box's rail.
- 70% of draws use a 1.4 to 1.6 m arena and the rest 1.65 to 2.5 m. There are no hazards and no house bot.

## Overlap between splits

`overlap.split_overlaps(rows, known_sources())` lists material used in two splits:

- the same scenario id, or the same seed and parameters under another id
- a recorded track with the same content hash, the same recording name, or an overlapping recording time

`known_sources` reads `replay_tracks.npz`. Its training tracks count as `train` and its `holdout` tracks as `eval`, because stage EVAL has already scored policies on them. Neither can pass as held-out driving.

Recording time catches a session that was renamed and exported again. It compares the start times in the recording names, so it misses a session whose copies were stamped by clocks in different time zones.
