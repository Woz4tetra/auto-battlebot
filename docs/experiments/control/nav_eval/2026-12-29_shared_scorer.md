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
the step from slot to weapon rests on the CAD. Ben confirmed that Mk3 ran without the disk on
2026-10-25, so `hit_taken` in that day's recordings means contact with the weapon end, not a strike.

![Mk3 with its tracked heading, seconds into the recording](assets/2026-12-29_mk3_front_keypoint.jpg)

## Mk2's pose is its axle

The hull has to sit 0.043 m ahead of the tracked pose. I checked the recordings, the CAD and the
simulator:

| Check | 22-09-22 | 02-16-22 |
| --- | --- | --- |
| Published Mk2 pose against its keypoint midpoint, median | 45.4 mm behind | 44.9 mm behind |
| Published Mk3 pose against its keypoint midpoint, median | 10.4 mm ahead | 10.5 mm ahead |
| Recorded body cube against the pose, Mk2 / Mk3 | 43 mm ahead / 0 | 43 mm ahead / 0 |

- In the CAD, Mk2's keypoint midpoint is 45.45 mm ahead of the axle, so the published pose is the
  axle. The motion agrees roughly: turning below 0.4 m/s, the point that does not slip sideways is
  29 to 51 mm behind the midpoint. Faster turns slide too much to use.
- Mk3's CAD model has its bounding-box centre 10.4 mm ahead of its keypoint midpoint, so her pose is
  her footprint centre. Warp and the lockstep world centre her 0.2225 by 0.2535 m box on her pose.
- Mk2's collision mesh, resting on the skid, spans 0.025 m behind the axle to 0.1105 m ahead.

## Before and after

| | Old scorer | Shared scorer |
| --- | --- | --- |
| Autonomous time | 85.4 s | 60.0 s |
| Strikes / back wedges | 13 (9.1/min) | 14, 13.90 s |
| Pins | not scored | 5, 8.83 s credited |
| Hits taken | 3 (2.1/min) | 3 (3.0/min) |
| Danger time / weapon exposure | 1.47 s, 1.7% | 1.60 s, 2.7% |
| Still without contact / stuck | 35.1 s, 41% | 4.94 s in 2 events, both at the edge gap |
| Both robots tracked | 88% | 83% |
| Net exchange | not scored | +13.7 s/min |

The first version of the shared scorer centred Mk2's hull on the axle. Moving it changed these:

| | Hull on the axle | Hull 0.043 m ahead |
| --- | --- | --- |
| Back wedges | 14, 11.34 s | 14, 13.90 s |
| Pins | 4, 6.20 s | 5, 8.83 s |
| Net exchange | +8.5 s/min | +13.7 s/min |
| Hits, exposure, stuck | 3, 1.60 s, 4.94 s | 3, 1.60 s, 4.94 s |

On 02-16-22 net exchange went from +5.9 to +14.2 s/min, wedge time from 10.80 to 16.45 s, pins from
3.96 to 6.38 s and exposure from 1.05 to 1.18 s. Hits stayed at 3.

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
- **Strikes to back wedges.** The old rule needed the poses within 0.20 m and the opponent within 35
  degrees of our nose. The new one measures from the wedge box to Mk3's footprint. The 13 strikes
  fall inside 8 wedges, because contacts up to 0.5 s apart are one event. The other 6 wedges had no
  strike: 35.68, 40.74, 44.82, 46.24, 46.94 and 81.24 s. Those at 40.74, 46.24 and 46.94 s hold
  under 0.1 s of contact each.
- **Hits.** The same three contacts, at 28.73, 85.81 and 200.12 s. The rate rises with the shorter
  denominator.
- **Exposure.** Hull gap within 0.10 m replaced pose distance within 0.30 m, which adds 0.13 s.
  The rest of the rise from 1.7% to 2.7% is the denominator.
- **Stuck.** Still time counted a parked robot anywhere. Stuck needs a wall, so it keeps 4.94 s, at
  190.4 and 192.4 s. The video shows Mk2's nose against the 2x4 there.
- **Tracked share.** The removed stretch was mostly parked robots with good tracks.

## What limits these numbers

Mk2's tracked heading was visibly wrong during contact and at the wall. With the hull in the right
place, the drawn footprint is still turned roughly 40 to 90 degrees from the robot in the video at
27.4, 85.3, 190.4 to 191.0 and 230.5 s, judged by eye. Wedge contact and the edge-gap mark depend on
that heading. The scorer has no precision or recall on recordings until #251.

## Simulated episodes

The checkpoint `rl_nav_ppo_p4_s7_2026-10-18_04-04-10` on 128 `EVAL` holdout episodes, seed 2026, run
twice because Warp is not reproducible. Each run is scored with both hull positions, so the columns
differ only in geometry. The contact column is the environment's own MuJoCo count, which the scorer
never sees.

| Per episode, run 1 / run 2 | Hull on the axle | Hull 0.043 m ahead | MuJoCo contact |
| --- | --- | --- | --- |
| Back wedges / strikes | 4.84 / 5.09 | 4.63 / 5.03 | 5.45 / 5.95 |
| Hits taken | 1.45 / 1.55 | 1.70 / 1.87 | 2.71 / 2.20 |
| Flips | 0.09 / 0.12 | 0.09 / 0.12 | 0.15 / 0.13 |
| Hole entries | 0.04 / 0.06 | 0.04 / 0.06 | 0.06 / 0.08 |

| Policy steps against contact, run 1 / run 2 | Hull on the axle | Hull 0.043 m ahead |
| --- | --- | --- |
| Hull contact, precision | 0.31 / 0.24 | 0.37 / 0.29 |
| Hull contact, recall | 0.49 / 0.44 | 0.76 / 0.72 |
| Wedge outside the arc, precision | 0.34 / 0.31 | 0.31 / 0.30 |
| Wedge outside the arc, recall | 0.38 / 0.38 | 0.68 / 0.71 |

The new position finds contact far more often and brings the hit count closer. The wedge count moved
slightly further from the strike count, and its correlation with strikes across episodes fell from
0.94 and 0.95 to 0.89 in both runs. Wedge steps nearly doubled while wedge events fell, so more touches
join into one event. About two thirds of the steps scored as contact had none in MuJoCo: the scorer
accepts a 2 cm gap and reads estimated poses. `contact.gap_m` stays at its first guess until #251.

The environment counts another hit for every 0.5 s spent in the arc, and counts a pitch over 80
degrees as a flip. With the hull in place, net exchange was -11.9 and -13.1 s/min, and weapon
exposure 10.7% and 7.5%.
