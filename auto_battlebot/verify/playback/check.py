"""Replay the selected clips of one tier, gate each, and write the run's results."""

from __future__ import annotations

import json
import subprocess
import time
from pathlib import Path

from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.verify.playback import clips, digest, lockstep, metrics_report, realtime
from auto_battlebot.verify.playback.clips import Clip
from auto_battlebot.verify.playback.lockstep import (
    METRIC_TOLERANCE,
    SEVEN_BACK,
    ClipOutcome,
    Nightly,
    load_nightlies,
    nightly_file,
    nightly_lockstep,
    save_nightly,
)
from auto_battlebot.verify.playback.realtime import Baselines, compare_realtime


def check_clip(
    clip: Clip,
    tier: str,
    run_dir: Path,
    baselines: Baselines,
    machine: str,
    history: list[Nightly],
    runs: int = 2,
    app_root: Path = REPO_ROOT,
) -> ClipOutcome:
    if tier == "realtime":
        got = digest.replay(clip, tier, run_dir / clip.name)
        return ClipOutcome(
            clip.name, tier, got, compare_realtime(clip.name, got, baselines, machine)
        )
    return nightly_lockstep(clip, run_dir, history, runs, app_root)


def check(
    tier: str,
    names: list[str] | None = None,
    reference_dir: Path | None = None,
    runs: int = 2,
    app_root: Path = REPO_ROOT,
) -> int:
    """Replay each clip: lockstep gated on the runs in reference_dir, real time on A/A bounds."""
    machine = clips.machine_class()
    started_at = metrics_report.utc_now()
    baselines = realtime.load_baselines()
    gated_on_runs = tier == "lockstep"
    history_path = nightly_file(machine, reference_dir or lockstep.LOCAL_REFERENCE_DIR)
    history = load_nightlies(history_path) if gated_on_runs else []
    run_dir = clips.new_run_dir(tier)
    print(f"playback {tier} on {machine}; output in {run_dir}", flush=True)
    outcomes: list[ClipOutcome] = []
    for clip in clips.selected_clips(names):
        start = time.monotonic()
        try:
            outcome = check_clip(clip, tier, run_dir, baselines, machine, history, runs, app_root)
        except (RuntimeError, OSError, subprocess.TimeoutExpired) as error:
            outcome = ClipOutcome(clip.name, tier, None, [f"{clip.name}: {error}"])
        mark = "FAIL" if outcome.problems else "ok  "
        print(f"{mark} {clip.name} ({time.monotonic() - start:.0f} s)", flush=True)
        for line in outcome.notes + outcome.problems:
            print(f"     {line}", flush=True)
        outcomes.append(outcome)
    results = {o.clip: o.digest.to_json() for o in outcomes if o.digest is not None}
    (run_dir / "results.json").write_text(json.dumps(results, indent=2, sort_keys=True) + "\n")
    reference = None
    if gated_on_runs:
        reference = metrics_report.Reference(
            previous=history[-1].sha if history else None,
            seven_back=history[-SEVEN_BACK].sha if len(history) >= SEVEN_BACK else None,
        )
    metrics_report.ClipReport(
        tier=tier,
        machine_class=machine,
        started_at=started_at,
        tolerances=dict(METRIC_TOLERANCE),
        reference=reference,
        clips=[outcome.entry() for outcome in outcomes],
    ).write(run_dir)
    if gated_on_runs:
        digests = {o.clip: o.digest.lockstep_reference() for o in outcomes if o.digest is not None}
        sha = metrics_report.current_sha(app_root)
        save_nightly(history_path, Nightly(sha, metrics_report.forgejo_run(), started_at, digests))
        print(f"wrote reference {sha[:8]} to {history_path}", flush=True)
    failed = any(outcome.problems for outcome in outcomes)
    print(f"playback {tier}: " + ("FAIL" if failed else "PASS"))
    return 1 if failed else 0
