# RL policy measurement ages, real against zero (2026-12-28)

Feeding `rl_nav_p4` (`mr_stabs_mk2_nav_v1.09_mostly_pursuit`) real measurement ages instead of zeros
changes every lockstep episode and moves no score beyond noise on 256 paired scenarios (issue #218).

## Setup

- Zeros: `671382d3`, where the C++ builder writes 0 for `our_age`, `our_stale`, `opp_age` and
  `opp_stale`. Real: the same commit plus the fix for #218.
- Scenarios: `python -m auto_battlebot.rl.lockstep_eval export --count 128` at seeds 2026 and 2027.
  Both arms play the same 256 scenarios, 207 attack and 49 run-away.
- The sim repeats exactly: 24 of 24 episodes gave identical rows when the same binary ran twice.
- The default lockstep profile has dropouts off (`provisional_rl.toml`, `[robots.*.dropout]
  enabled = false`), so the stale flags almost never fire. `rl_nav_p4` trained with dropouts on. The
  second run sets both `enabled` keys to `true` in a scratch copy.

## Inputs the policy read

Normalized units (1.0 = 0.5 s for ages), over the first 24 scenarios of seed 2026 with the fix.
Training values are the checkpoint's normalization statistics.

| Input | Training mean, std | Zeros | Real, dropouts off | Real, dropouts on |
| --- | --- | --- | --- | --- |
| `our_age` | 0.229, 0.230 | 0 | 0.162, 0.043 | 0.220, 0.197 |
| `our_stale` | 0.095, 0.293 | 0 | 0.003, 0.053 | 0.067, 0.250 |
| `opp_age` | 0.279, 0.277 | 0 | 0.160, 0.008 | 0.212, 0.164 |
| `opp_stale` | 0.311, 0.463 | 0 | 0.003, 0.052 | 0.159, 0.366 |

## Scores on the 207 attack episodes

The interval is the 95% paired bootstrap of real minus zeros, 5,000 resamples of scenarios.

| Metric | Off: zeros | Off: real | Off: interval | On: zeros | On: real | On: interval |
| --- | --- | --- | --- | --- | --- | --- |
| Strikes per hit taken | 1.847 | 2.144 | -0.419 to 1.033 | 1.515 | 1.544 | -0.492 to 0.577 |
| Strikes per episode | 6.280 | 6.193 | -0.647 to 0.541 | 5.232 | 5.140 | -0.773 to 0.589 |
| Hits taken per episode | 3.401 | 2.889 | -1.599 to 0.531 | 3.454 | 3.329 | -1.063 to 1.010 |
| Success | 0.657 | 0.628 | -0.068 to 0.010 | 0.614 | 0.614 | -0.053 to 0.058 |
| Danger share | 0.132 | 0.120 | -0.033 to 0.010 | 0.104 | 0.131 | -0.003 to 0.058 |
| Flips per episode | 0.188 | 0.217 | -0.034 to 0.097 | 0.251 | 0.227 | -0.101 to 0.053 |
| Holes per episode | 0.101 | 0.077 | -0.063 to 0.014 | 0.087 | 0.068 | -0.063 to 0.024 |

Every interval includes 0. The strikes per hit taken interval is about 1.1 to 1.5 wide, so a change
smaller than roughly 0.5 would not show here.

## Not measured

The robot, and any policy trained after `rl_nav_p4`. The sim's latency is 0.080 s from capture to
control tick, and the 2026-10-25 field recordings had a 0.043 s median pipeline latency.
