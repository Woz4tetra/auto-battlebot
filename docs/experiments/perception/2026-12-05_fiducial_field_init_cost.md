# Fiducial field init cost (2026-12-05)

Issue #54: field init blocked the runner while the board was out of view.

## ZED Box Mini, before the fix

Recording `auto_battlebot_mr_stabs_mk2_fid_zed_box_2026-12-01_03-20-54.mcap`, reinit at 8.67 s, board out of view until about 13.9 s, lock at 14.50 s.

- 9 attempts, each `compute_field` 602 to 639 ms (`/diagnostics/fiducial_field_filter`). The DeepLab mask that precedes it costs 16 to 20 ms and the fiducial filter never reads it.
- Runner heartbeat dropped from 60 to 2 ticks/s, `tick_ms_max` 624 to 675 ms.
- Every attempt logged `saw 0 of the board's markers`, so the cost is `ArucoDetector::detectMarkers` with `CORNER_REFINE_APRILTAG` on a 1920x1200 frame. PnP never ran.

## Dev box detector timing

Frames decoded from the same recording and from three 2026-10-24 `fid` recordings (`fid_aer_zed_box_16-13-08`, `fid_aer_zed_box_18-34-57`, `fid_old_plant_zed_box_19-37-24`), board detector parameters as in `board_detector_parameters()`, OpenCV 4.13 in `venv/`.

| Parameters | Median ms | Board markers found |
| --- | --- | --- |
| `CORNER_REFINE_APRILTAG`, `aprilTagMinWhiteBlackDiff` 5 (default) | 138 to 149 | baseline |
| same, `aprilTagMinWhiteBlackDiff` 20 | 82 to 92 | identical on all 220 frames |
| same, `aprilTagQuadDecimate` 2 | 36 to 40 | loses markers past about 1.8 m |
| `CORNER_REFINE_SUBPIX` | 9 | 12 of 15 markers at 1.1 m, corners up to 3.9 px off |

- 220 frames: 100 from the 12-01 recording at native scale (18 with the board in view), 120 from the 10-24 recordings (all with the board in view). `aprilTagMinWhiteBlackDiff` 20 found the same markers on every frame, and on the 12-01 frames shrunk to 0.6, 0.5 and 0.4 scale to mimic a far board.
- On the 18 board-in-view 12-01 frames, the PnP pose with `aprilTagMinWhiteBlackDiff` 20 matched the default to under 0.05 mm.
- `cv::setNumThreads(1)` changed nothing, so the detector is single-threaded here.

The ZED Box Mini ran the default at about 4.4 times the dev box time (620 vs 140 ms). At that ratio `min_white_black_diff = 20` puts an attempt near 370 ms. Not measured on the box yet.

## Fix

- `FieldInitWorker` runs each attempt on a background thread, so the runner never waits on it (`docs/reference/perception/field_pose.md`, "Field init").
- `FiducialFieldFilter.min_white_black_diff = 20` shortens each attempt, which bounds the time from board in view to lock at about two attempts.

## Next steps

- On the ZED Box Mini: reinit with the board out of view for 5 s, then in view. Check the runner heartbeat holds 60 ticks/s with `tick_ms_max` under 20 ms, and the lock lands within 1 s of the board appearing.
