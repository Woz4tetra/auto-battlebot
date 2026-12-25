---
name: eval
description: Score detector or keypoint model accuracy against a baseline with training/model_eval. Use when asked to "evaluate", "score", "benchmark a model", "compare against baseline", or measure detector performance. Nav/control sweeps are retired; this skill says how to restore one.
---

# eval

Detector and keypoint accuracy is the only live flow. A nav/control request goes to the last
section.

---

## Detector / keypoint accuracy (`training/model_eval/`)

`score.py` runs candidate TensorRT engines directly on ground-truth images (same
preprocessing and NMS as the C++ pipeline). No playback run, no hardware, seconds per
model. Full docs: `training/model_eval/README.md`.

Activate the project venv first: `source scripts/activate_python.sh`.

```bash
# blob model (YOLO-seg); --labels is the C++ label_indices map, lowercased
python training/model_eval/score.py training/data/nhrl_keypoints_eval_test \
    --candidate deployed=data/models/yolo26n-seg_nhrl_robots_2026-04-27_x86_64_sm89.engine \
    --labels opponent,opponent,house_bot,mr_stabs_mk2,mrs_buff_mk3 \
    --conf 0.6 --taxonomy training/model_eval/taxonomy.yaml

# keypoint model (YOLO-pose): our-robot GT only, keypoint metrics added automatically
python training/model_eval/score.py training/data/nhrl_keypoints_eval_test \
    --candidate deployed=data/models/yolo26n-pose_our_robots_2026-05-01_x86_64_sm89.engine \
    --labels mr_stabs_mk2,mrs_buff_mk3 \
    --conf 0.5 --taxonomy training/model_eval/taxonomy_keypoint.yaml
```

- GT arg is a dataset dir or a root of subdatasets. Review-state filtering, in priority order:
  `validation_state.json` (frames marked `pass`), else `.edit_state.json` (frames marked
  reviewed), else every label file. Check the printed frame count is what you expect: a stale
  state file silently scores a whole recording as zero frames.
- Repeat `--candidate name=engine` to compare models; two or more triggers the paired
  bootstrap significance table against the baseline (first candidate, or `--baseline`).
- Match the C++ config when grading deployed models: blob `--conf 0.6`, keypoint
  `--conf 0.5`, `--nms-iou 0.45` (default).
- Outputs `summary.csv`, `headline.png`, `confusion_*.png`, `significance.csv` to
  `<gt>/scores` (override with `--output`). Levels: `agnostic` (localize), `archetype`
  (via taxonomy), `instance` (labels as-is).

**Test dataset** (`training/data/nhrl_keypoints_eval_test/`): built with
`make_eval_dataset.py` from the May fight recordings, labeled from scratch in
`edit_labels.py` (one subdataset per recording). To build GT for new recordings, see the
README workflow (make_eval_dataset.py or export_labels.py pre-labels + edit_labels.py).

Baseline numbers: `docs/experiments/perception/baseline_2026-07-07.md`.
Scores come from direct inference, so they leave out the C++ stack context and run slightly
higher than a playback run would.

Related: perception reliability over a fight uses
`training/model_eval/perception_reliability.py`.

---

## Nav / control sweeps

The tree has no sim-sweep tool. Tell the user, and offer to restore it with
`git checkout 5af3d75 -- playground/control_stage0`; usage and gotchas (including
`diag_io.NAV_HW_IDS`) are in `docs/experiments/control/control_stage0_retired.md`.

---

## Notes

- Do not modify anything under `data/` (recordings, SVO, engines).
