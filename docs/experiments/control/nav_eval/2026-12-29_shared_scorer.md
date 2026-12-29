# Shared nav scorer on 22-09-22

Issue #249. Recording
`auto_battlebot_mr_stabs_mk2_fid_rl_zed_box_2026-10-25_22-09-22.mcap`, scored before and after
`score_field_session` moved to `auto_battlebot/eval/nav/`
([rules](../../../reference/eval/nav_scoring.md)). No threshold was tuned.

## Mk3's weapon end

The tracked front is the weapon end. I drew the tracked heading on 35 frames of 22-09-22 and 33 of
02-16-22 and looked at each one.

- 22-09-22: the arrow leaves through the slot in Mk3's top plate in all 35 frames, between 5.0 s
  and 232.0 s. At 29.0 s and 75.0 s Mk3 is tipped up and the arrow is roughly 45 degrees off, still on
  the slot side.
- 02-16-22: 32 of 33 frames agree. At 47.0 s the tracked heading points away from the slot.
- In the CAD collision meshes the slot is at +x and the disk fills it, x = +0.041 to +0.125 m. The
  hull runs from -0.092 to +0.126 m and has no other slot.

I am sure of the slot end. The disk itself is not visible in the slot in any frame I looked at, so
the step from slot to weapon rests on the CAD. If the disk was off that day, `hit_taken` here means
contact with the weapon end, not a strike.

![Mk3 with its tracked heading, seconds into the recording](assets/2026-12-29_mk3_front_keypoint.jpg)

## Before and after

| | Before | After |
| --- | --- | --- |
| Autonomous time | 85.4 s | 60.0 s |
| Strikes / back wedges | 13 (9.1/min) | 14, 11.34 s |
| Pins | not scored | 4, 6.20 s credited |
| Hits taken | 3 (2.1/min) | 3 (3.0/min) |
| Danger time / weapon exposure | 1.47 s, 1.7% | 1.60 s, 2.7% |
| Still without contact / stuck | 35.1 s, 41% | 4.94 s in 2 events, both at the edge gap |
| Both robots tracked | 88% | 83% |
| Net exchange | not scored | +8.5 s/min |

## Why each number moved

Running the old rules on the new intervals separates the gate from the rules.

| | Active | Strikes | Hits | Danger | Still |
| --- | --- | --- | --- | --- | --- |
| Old rules, old gate | 85.4 s | 13 | 3 | 1.47 s, 1.7% | 35.1 s, 41% |
| Old rules, new gate | 60.5 s | 13 (12.9/min) | 3 (3.0/min) | 1.47 s, 2.4% | 12.7 s, 21% |

- **Autonomous time.** The old gate was the SA switch alone. From 1.9 s to 26.7 s the switch was on
  while the robot was disarmed or not applying ESP-NOW commands. The robot's own `espnow_active` flag was up for 60.5 s.
  The scorer counts 60.0 s because the time between an interval's start and its first track sample
  is dropped, about 27 ms on each of 17 intervals. No strike or hit was in the removed time, so the
  gate changes rates and leaves the counts alone.
- **Strikes to back wedges.** The old rule needed centres within 0.20 m and the opponent within 35
  degrees of our nose. The new one measures from the wedge box to Mk3's footprint, so corner and
  angled contacts count: 27.24, 35.68, 45.52 and 81.48 s are new. The strikes at 31.48, 32.59 and
  33.46 s are one wedge of 1.85 s, and those at 200.06 and 200.77 s are one of 2.90 s. The other
  eight strikes match one wedge each.
- **Hits.** The same three contacts, at 28.73, 85.81 and 200.12 s. The rate rises with the shorter
  denominator.
- **Exposure.** Hull gap within 0.10 m replaced centre distance within 0.30 m, which adds 0.13 s.
  The rest of the rise from 1.7% to 2.7% is the denominator.
- **Stuck.** Still time counted a parked robot anywhere. Stuck needs a wall, so it keeps 4.94 s, at
  190.4 and 192.4 s. The video shows Mk2's nose against the 2x4 there.
- **Tracked share.** The removed stretch was mostly parked robots with good tracks.

## What limits these numbers

Mk2's tracked heading was visibly wrong during contact and at the wall. At 27.4, 85.0, 85.3 and
190.4 to 191.0 s the footprint drawn from the track is roughly 40 to 90 degrees off the robot in the video, judged by eye.
Wedge contact and the edge-gap mark depend on that heading. The scorer has no precision or recall
until #251.

## Simulated episodes

The checkpoint `rl_nav_ppo_p4_s7_2026-10-18_04-04-10` on 128 `EVAL` holdout episodes, seed 2026, run
twice because Warp is not reproducible. The tracked columns are the shared scorer. The contact columns are
the environment's own MuJoCo counts, which the scorer never sees.

| Per episode | Tracked, run 1 | Contact, run 1 | Tracked, run 2 | Contact, run 2 |
| --- | --- | --- | --- | --- |
| Back wedges / strikes | 5.08 | 5.71 | 5.05 | 5.76 |
| Hits taken | 1.47 | 2.22 | 1.45 | 2.08 |
| Flips | 0.08 | 0.15 | 0.10 | 0.12 |
| Hole entries | 0.04 | 0.07 | 0.05 | 0.09 |

The environment counts another hit for every 0.5 s spent in the arc, and counts a pitch over 80
degrees as a flip. Net exchange was -12.7 and -12.6 s/min, and weapon exposure 9.0% and 9.8%.
