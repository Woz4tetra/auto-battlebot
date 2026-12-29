# Mk2 gyro against heading, and the gyro in the filter (2026-12-29)

The Mk2 gyro agrees with headings measured outside the filter, at a correlation of 0.886 to 0.962 on
six of seven recordings with keypoints, one of them after offline unwrapping. In replay, fusing it
raises the filter's yaw-rate correlation from 0.25-0.73 to 0.77-0.96 and cuts its 95th percentile
heading error on every recording (issue #245).

Two recordings named in the issue, 00-28-40 and 00-49-06, were not on this machine. Their check is
blocked.

## Method

- Gyro: `/robot/espnow_telemetry` `yaw_rate`, sign-flipped to counter-clockwise. Each sample is
  placed on the host clock by its robot `timestamp_ms` plus the smallest arrival offset seen.
- Heading reference 1: raw front and back keypoints from `/keypoint_detections`, projected on the
  floor. The filter never touches them. Rate is the heading change between two detections.
- Heading reference 2: AprilTag yaw from the sysid session 22-29-33 (674 s).
- The gyro is averaged over the same interval as the heading change. "Lag" is the shift that gives
  the highest correlation, searched from -60 to 100 ms in 4 ms steps.
- Every row uses the whole recording. No windows were selected.
- "Flips removed" drops steps faster than 3000 deg/s, a rule that does not look at the gyro. The
  keypoint model swaps front and back for single frames, which reads as a 180 degree jump.

## Gyro against raw keypoint heading

Correlation at the best lag. "1 frame" is about 17 ms.

| Recording | 1 frame, lag 0 | 1 frame | 50 ms | 100 ms | Autonomous | Manual | Lag | Gyro p99 (max), deg/s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 22-09-22 | 0.761 | 0.886 | 0.953 | 0.968 | 0.905 | 0.856 | 32 ms | 648 (1618) |
| 02-16-22 | 0.793 | 0.912 | 0.972 | 0.984 | 0.938 | 0.811 | 24 ms | 549 (925) |
| 02-09-42 | 0.878 | 0.952 | 0.981 | 0.986 | 0.954 | 0.280 | 28 ms | 1075 (1385) |
| 02-13-56 | 0.796 | 0.924 | 0.979 | 0.988 | 0.943 | 0.414 | 28 ms | 534 (685) |
| 01-43-26 | 0.256 | 0.293 | 0.546 | 0.705 | 0.952 | 0.204 | 28 ms | 516 (809) |
| 01-43-26, flips removed | 0.697 | 0.799 | 0.961 | 0.982 | 0.952 | 0.689 | 28 ms | 516 (809) |
| 01-44-47, as recorded | -0.156 | -0.128 | 0.006 | 0.056 | -0.120 | -0.076 | 32 ms | 2034 (2074) |
| 01-44-47, unwrapped | 0.947 | 0.962 | 0.991 | 0.996 | 0.976 | 0.292 | 28 ms | 2294 (2470) |
| 22-28-12 | 0.865 | 0.942 | 0.965 | 0.973 | none | 0.942 | 32 ms | 920 (1254) |

- Autonomous and manual columns are the 1 frame correlation split by the autonomy switch. The low
  manual values come from stretches where the robot barely turned.
- 01-44-47 predates the firmware gyro unwrap (`ecc27961`). The robot spun past the sensor's
  2000 deg/s range, and the reading wrapped. The unwrapped row adds multiples of 4096 deg/s offline
  with the firmware's rule. The keypoints confirm the speed: their 99th percentile is 2821 deg/s at
  1 frame and 2330 deg/s over 100 ms.
- 22-28-12 has no recorded detections or field pose. Its keypoints come from a rerun of the pose
  engine over the video, projected with the field pose of 22-29-33, recorded 81 s later. Video
  stamps run 24 ms behind the keypoint stamps, measured on 02-13-56 by running the engine again, and
  the row corrects for it.
- 02-04-01 has no detections, and its robot never turned (0.27 deg/s at most).
- AprilTag: 0.975 over 100 ms at a 32 ms lag, with a gain of 1.03.
- Regression slopes run from 0.94 to 1.09. Sign, scale and timing of the gyro are right.

The issue's 0.36-0.37 compared the gyro with the filter's own heading, which followed the stick
command. The older plan's 0.7-0.8 has no recorded method. The lag 0 column gives 0.76 to 0.88 on the
four field recordings without wraps or a flip-heavy stretch.

## Sign when inverted

Firmware projects the gyro on gravity, so `yaw_rate` keeps its sign upside down. `8560d6ea` checked
561 fast inverted samples, all agreeing with the heading change. The host flipped the sign again for
an inverted robot, which this change removes.

## Filter with and without the gyro

Replay of raw keypoints, commands and gyro samples at their recorded times through the Python mirror
(`auto_battlebot/perception/our_robot_filter.py`), 45 ms perception latency, defaults, 100 Hz ticks.
The reference is the raw keypoint rate over 50 ms at the control time, flips removed. Each cell is
without the gyro, then with it.

| Recording | Yaw-rate correlation | Yaw rate p99, deg/s (reference) | Heading error p95, deg | Heading error over 90 deg |
| --- | --- | --- | --- | --- |
| 22-09-22 | 0.299, 0.768 | 2151, 649 (613) | 35.5, 8.2 | 0.53%, 0% |
| 02-16-22 | 0.257, 0.767 | 2170, 549 (538) | 30.9, 8.4 | 0.09%, 0% |
| 02-09-42 | 0.250, 0.865 | 2958, 1072 (920) | 53.1, 9.6 | 0.80%, 0% |
| 02-13-56 | 0.353, 0.777 | 1823, 536 (496) | 27.2, 6.4 | 0%, 0% |
| 01-43-26 | 0.556, 0.782 | 520, 576 (535) | 15.9, 5.5 | 1.34%, 0.98% |
| 01-44-47, unwrapped | 0.452, 0.960 | 3435, 2288 (2429) | 112.1, 11.2 | 9.83%, 0.47% |
| 22-28-12 | 0.728, 0.855 | 1479, 836 (823) | 21.6, 6.3 | 0.28%, 0% |

- The 95th percentile position error moved by 3 mm at most.
- With 01-44-47 as recorded, the fused correlation is -0.012 and the heading error over 90 degrees is
  4.24%. Firmware older than `ecc27961` must not feed the filter above 2000 deg/s.
- The filter correlates less than the gyro does because the newest gyro sample describes the robot
  about 35 ms before the control time, and the filter holds that rate until the next one.

## Contact and wall frames on 22-09-22

A review of the recording judged the tracked heading 40 to 90 degrees off the video at 27.4, 85.0,
85.3 and 190.4 to 191 s. The tracked heading is wrong there, and the keypoints are right: drawn on
the video at 27.4, 85.0, 85.3 and 190.6 s, front and back sit on the matching ends of the robot. The
robot was in contact or against a wall, and the filter turned the heading with the stick anyway.

Difference from the raw keypoint heading in degrees, median (max). The integrated gyro starts at the
keypoint heading of each window's first frame, so it checks the change in heading over the window.

| Window | Integrated gyro | Replay with gyro | Replay without gyro | Recorded track |
| --- | --- | --- | --- | --- |
| 27.0-27.8 s | 3.4 (8.5) | 2.6 (8.7) | 17.9 (44.2) | 24.9 (63.4) |
| 84.6-85.7 s | 4.4 (11.8) | 3.2 (15.1) | 20.1 (90.8) | 21.0 (74.9) |
| 190.0-191.4 s | 0.8 (6.1) | 1.2 (19.7) | 45.7 (71.0) | 48.9 (80.6) |

Every table above includes these windows.

## Settings

| Setting | Value | Why |
| --- | --- | --- |
| `gyro_delay_s` | 0.028 | median best lag above |
| `gyro_yaw_accel_psd` | 100 | gyro rate changes measured 15 to 107 rad^2/s^3 |
| `gyro_yaw_rate_sigma` | 0.1 | any value from 0.02 to 1.0 moved the correlation by 0.006 at most |
| `gyro_max_age_s` | 0.1 | the telemetry stale limit; the longest run of repeated readings was 3 frames |

Delays from 20 to 36 ms and PSDs from 100 to 3000 also moved the correlation by 0.006 at most.

## Performance monitor

`yaw_rate_disagreement` compared the gyro with the tracked heading, which now contains the gyro. On
22-09-22 its median 5 s correlation rises from 0.20 to 0.74 with the same gyro data. With the gyro's
sign reversed, the tracked heading gives -0.48 where the raw keypoint heading gives -0.89. The
monitor now reads the raw keypoint heading. That gives medians of 0.87 to 0.92 on 22-09-22, 02-16-22,
02-09-42, 02-13-56 and 01-43-26, with 0 to 2% of windows under the 0.5 limit.

## Not measured

- 00-28-40 and 00-49-06.
- The robot. No run has used the C++ filter with a live gyro.
