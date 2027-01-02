# ZED depth model copies and lockstep repeatability

2027-01-02, megamind (RTX A6000, TensorRT 10.14.1), commit `60787f3c`'s `src/`, clip
`wreck_creation`, same YOLO and DeepLab engines throughout.

## Result

The ZED SDK optimizes `neural_depth_light_5.3.model` on first use and keeps the result in
`/usr/local/zed/resources`. Each optimization gives a different file. One of the three copies below
makes the clip's two lockstep runs disagree most of the time.

Six `playback check --tier lockstep --clip wreck_creation` per copy, two runs each:

| Where it ran | Optimized copy | Checks where the two runs disagree |
| --- | --- | --- |
| Host, ZED SDK 5.4.0 | the host's, from 2026-12-28 | 0 of 6 |
| CI container, ZED SDK 5.4.1 | made while two containers optimized at once | 5 of 6 |
| CI container, ZED SDK 5.4.1 | the host's | 0 of 6 |
| CI container, ZED SDK 5.4.1 | made by one container alone | 0 of 6 |

- The unoptimized `.model` file is byte-identical in both SDK versions.
- The failing checks differ in `/diagnostics/keypoint_height_gate`, and in some of them in the 7
  depth-driven topics too. The one failing nightly had command 1438 off by 0.0013, against the
  0.001 tolerance.
- Only one bad copy was seen, so the parallel optimization is the likely cause and not a proven one.

## Host against container

The same commit on the host passes against the container's stored run, with 16 topics differing:

| Clip | Metric | Container | Host |
| --- | --- | --- | --- |
| `clyde` | `moving_fraction` | 0.968 | 0.925 |
| `clyde` | `our_coverage` | 0.729 | 0.707 |
| `sphinx` | `linear_mean_abs` | 0.635 | 0.646 |
| `wreck_creation` | `our_coverage` | 0.978 | 0.971 |

The container's run used the copy that was made in parallel.
