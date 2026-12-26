# Field fit size in live recordings (2026-12-26)

Issue #188: `PointCloudFieldFilter` accepted any plane it found, and `RobotFrontBackFilter` then dropped measurements more than 0.2 m outside the fitted rectangle.

## Method

Read every distinct `field_description` entry on `/diagnostics/point_cloud_field_filter` in the live (non-playback) MCAPs on the dev box: 22 sessions, 101 fits, 2026-05-01 to 2026-08-29. Copies of one recording count once.

## Fits by shortest side

| Shortest side | Fits |
| --- | --- |
| 0.08 to 0.82 m | 19 |
| 0.82 to 1.36 m | 0 |
| 1.36 m and up | 82 |

- The 1.36 to 1.50 m group is mostly a field about 1.45 m square, recorded 2026-08-23 and 2026-08-28.
- NHRL and MassD fits are mostly 2.0 to 2.6 m on the shortest side.

`min_field_side_m = 1.2` rejects the 19 and keeps the 82.

## Sessions with a rejected fit

| Session | Rejected | Fits |
| --- | --- | --- |
| `main_2026-05-02_11-45-05` (vs Sphinx) | 9 | 16 |
| `main_2026-05-02_16-18-05` | 3 | 6 |
| `massd_ns_2026-08-29_13-08-16` | 1 | 7 |
| `massd_ns_2026-08-29_14-36-29` | 2 | 2 |
| `massd_ns_2026-08-29_15-13-24` | 2 | 2 |
| `massd_ns_2026-08-29_15-27-19` | 2 | 2 |

In the last three sessions every fit is under the limit. With the check, the runner tries up to 60 frames there and stays uninitialized if none fits.

## Not explained

Most of the rejected fits had depth on 96% or more of the mask pixels, so missing depth is not their cause. The masks were not inspected.

The check does not catch a fit that is wrong but over 1.2 m on both sides. A replay of `2026-05-02T11-45-08` from frame 12970 on compute-1 fitted 1.24 x 1.88 m and would pass.
