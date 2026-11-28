# Lockstep depth drift on the CI Jetson

2026-11-28, compute-1 (JetPack 6.2.1, CUDA 12.6, TensorRT 10.3, ZED SDK 5.2.3), machine class
`aarch64_sm87_trt10.3_zed5.2`, commit `500f2353`, clip `wreck_creation` (frames 3000 to 4799).

## Result

The lockstep baseline for `wreck_creation` failed 3 times: "two lockstep runs of the same code
differ". The source is the ZED SDK depth image, which differs between runs of the same SVO.

- 6 lockstep runs: 5 of 1751 frames differ downstream (SVO frames 4180, 4646, 4650, 4651, 4657).
  Each differing frame moves one keypoint 0.66 to 9.95 µm in the field plane; the out-of-plane
  fraction is about 1e-11. Each frame takes one of two values, and each frame splits the runs its
  own way.
- `/tf` and every topic upstream of the keypoint converter hash equal in every run.
- Downstream, 7 topics differ: `/diagnostics/front_back_keypoint_converter`,
  `/diagnostics/kalman_motion_estimator`, `/diagnostics/motion_profile_nav`,
  `/diagnostics/playback_transmitter`, `/diagnostics/robot_front_back_filter`, `/nav_markers`,
  `/robot_markers`. Between two failing runs the largest `/robot_markers` move is 4.4 µm, the
  largest `linear_out` change 1e-11, the largest `angular_out` change 6.3e-6.

## Stage hashes

FNV-1a hashes per frame, from a local patch on the `ci` checkout (not committed):

| Stage | Frames that differ across 5 runs |
| --- | --- |
| BGR image from `ZedRgbdCamera` | 0 |
| Letterboxed YOLO input tensor (device buffer) | 0 |
| Engine `output0` | 0 |
| Decoded keypoints | 0 |
| Keypoints into the height gate | 0 |
| Depth image into the height gate | 767 of 1798 |
| Heights the gate assigns | 5 of 1798 |

The 5 frames whose heights differ are the 5 frames that drift. The letterbox took the staging
copy path on every frame (`last_was_zero_copy` false), and inference replayed from the CUDA graph.

Separately, the aarch64 YOLO engine gave one distinct `output0` (1x14x5460) over 200 runs on a
fixed input for frame 4180, and over 300 runs under a competing fp16 GEMM load.

## Consequence

Lockstep compares the 7 depth-driven topics on a per-frame series (robot positions within 1 mm,
commands within 0.001) instead of on their hashes. Every other topic stays exact.
