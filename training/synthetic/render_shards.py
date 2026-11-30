"""Render one venue's domain-mix dataset across several GPUs, one view per run, then merge it."""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from types import FrameType

from synthgen.constants import VIEWS, View
from synthgen.shards import (
    ShardRun,
    existing_frames,
    merge_parts,
    plan_shard_runs,
    resume_point,
)

SYNTHETIC_DIR = Path(__file__).resolve().parent
RUN_SYNTHETIC = SYNTHETIC_DIR / "docker" / "run_synthetic.sh"
DEFAULT_IMAGE = "auto-battlebot-synthetic"
DEFAULT_VIEW_ORDER = (View.PINHOLE.value, View.RECTIFIED.value, View.DISTORTED.value)
RESUME_SEED_STRIDE = 100_000
PROGRESS_SECONDS = 600
SUMMARY_NAME = "render_shards.json"

_print_lock = threading.Lock()
_children: list[subprocess.Popen] = []
_stopping = threading.Event()


def log(message: str) -> None:
    """One timestamped line to stdout, which the GPU queue keeps as the job log."""
    with _print_lock:
        print(f"[{time.strftime('%Y-%m-%dT%H:%M:%S')}] {message}", flush=True)


def parse_args(argv: list[str]) -> tuple[argparse.Namespace, list[str]]:
    """The script's own arguments, and the ones after ``--`` that go to render_scenes.py."""
    if "--" in argv:
        split = argv.index("--")
        own, passthrough = argv[:split], argv[split + 1 :]
    else:
        own, passthrough = argv, []
    parser = argparse.ArgumentParser(description=__doc__.split("\n", maxsplit=1)[0])
    parser.add_argument("config", help="Render config, relative to training/synthetic")
    parser.add_argument(
        "--out", type=Path, required=True, help="Merged dataset, relative to training/synthetic"
    )
    parser.add_argument("--total", type=int, required=True, help="Frames across every run")
    parser.add_argument(
        "--gpus", type=int, nargs="+", default=[0, 1, 2], help="One shard per GPU, host numbering"
    )
    parser.add_argument(
        "--views",
        nargs="+",
        choices=VIEWS,
        default=list(DEFAULT_VIEW_ORDER),
        help="Views each shard renders, in order; the last view runs short on an uneven split",
    )
    parser.add_argument("--seed-base", type=int, default=0, help="Seed of the first run")
    parser.add_argument("--image", default=DEFAULT_IMAGE, help="Synthetic docker image")
    parser.add_argument("--dry-run", action="store_true", help="Print the plan and exit")
    return parser.parse_args(own), passthrough


def host_path(relative: Path) -> Path:
    """A path given relative to the container's working directory, on the host."""
    return (SYNTHETIC_DIR / relative).resolve()


def render_command(
    run: ShardRun, start: int, count: int, config: str, container_part: Path, image: str
) -> list[str]:
    """The docker invocation for the remaining frames of *run*."""
    seed = run.seed + RESUME_SEED_STRIDE * (start - run.start_index)
    return [
        "bash",
        str(RUN_SYNTHETIC),
        "--require-gpu",
        image,
        "blenderproc",
        "run",
        "render_scenes.py",
        "--",
        config,
        "--num-images",
        str(count),
        "--start-index",
        str(start),
        "--seed",
        str(seed),
        "--view",
        run.view,
        "--out",
        str(container_part),
    ]


@dataclass(frozen=True)
class RunTiming:
    """One finished render run's timing for the summary record."""

    gpu: int
    frames: int
    seconds: float
    seconds_per_frame: float
    exit: int


def render_shard(
    runs: list[ShardRun],
    gpu: int,
    args: argparse.Namespace,
    passthrough: list[str],
    parts_dir: Path,
    timings: dict[str, RunTiming],
    failures: list[str],
) -> None:
    """Render one shard's runs back to back on one GPU."""
    for run in runs:
        if _stopping.is_set():
            return
        part = parts_dir / run.name
        start, count = resume_point(existing_frames(part / "images", run), run)
        if count <= 0:
            log(f"{run.name}: complete ({run.num_images} frames), skipping")
            continue
        part.mkdir(parents=True, exist_ok=True)
        container_part = args.out.parent / parts_dir.name / run.name
        cmd = render_command(run, start, count, args.config, container_part, args.image)
        cmd += passthrough
        env = {**os.environ, "CUDA_VISIBLE_DEVICES": str(gpu)}
        resumed = "" if start == run.start_index else f", resuming at {start}"
        log(f"{run.name}: GPU {gpu}, {count} frames from {start}{resumed}")
        began = time.monotonic()
        with (part / "render.log").open("a", encoding="utf-8") as handle:
            handle.write(f"# {' '.join(cmd)}\n")
            handle.flush()
            proc = subprocess.Popen(cmd, env=env, stdout=handle, stderr=subprocess.STDOUT)
            _children.append(proc)
            code = proc.wait()
        seconds = time.monotonic() - began
        written = len(existing_frames(part / "images", run)) - (start - run.start_index)
        per_frame = seconds / written if written > 0 else float("nan")
        timings[run.name] = RunTiming(
            gpu=gpu,
            frames=written,
            seconds=round(seconds, 1),
            seconds_per_frame=round(per_frame, 3),
            exit=code,
        )
        log(
            f"{run.name}: exit {code}, {written} frames in {seconds:.0f} s"
            f" ({per_frame:.2f} s/frame)"
        )
        if code != 0:
            failures.append(f"{run.name} exited {code}; see {part / 'render.log'}")
            return


def _timing_json(timing: RunTiming | None) -> dict[str, int | float]:
    return {} if timing is None else asdict(timing)


def report_progress(runs: list[ShardRun], parts_dir: Path, done: threading.Event) -> None:
    """Frames on disk per view, every PROGRESS_SECONDS, so `gpu_queue.py logs` shows movement."""
    total = sum(run.num_images for run in runs)
    while not done.wait(PROGRESS_SECONDS):
        per_view: dict[str, int] = {}
        for run in runs:
            found = len(existing_frames(parts_dir / run.name / "images", run))
            per_view[run.view] = per_view.get(run.view, 0) + found
        written = sum(per_view.values())
        views = ", ".join(f"{view} {count}" for view, count in per_view.items())
        log(f"progress: {written}/{total} frames ({views})")


def record_source(parts_dir: Path) -> Path:
    """The commit and uncommitted training/synthetic diff this attempt renders from."""
    parts_dir.mkdir(parents=True, exist_ok=True)

    def git(*args: str) -> str:
        return subprocess.run(
            ["git", *args], cwd=SYNTHETIC_DIR, capture_output=True, text=True, check=False
        ).stdout

    untracked = git("ls-files", "--others", "--exclude-standard", "--", ".").split()
    patch = parts_dir / f"source_{time.strftime('%Y-%m-%dT%H-%M-%S')}.patch"
    header = [f"# HEAD {git('rev-parse', 'HEAD').strip()}"]
    header += [f"# untracked: {name}" for name in untracked]
    patch.write_text("\n".join(header) + "\n" + git("diff", "HEAD", "--", "."), encoding="utf-8")
    return patch


def stop_children(signum: int, _frame: FrameType | None) -> None:
    """Pass a queue cancel on to the containers instead of orphaning them."""
    _stopping.set()
    log(f"signal {signum}: stopping {len(_children)} render(s)")
    for proc in _children:
        if proc.poll() is None:
            proc.terminate()


def render_all(
    runs: list[ShardRun], args: argparse.Namespace, passthrough: list[str], parts_dir: Path
) -> tuple[dict[str, RunTiming], list[str], float]:
    """Every shard at once, one worker thread per GPU: (timings, failures, wall seconds)."""
    timings: dict[str, RunTiming] = {}
    failures: list[str] = []
    done = threading.Event()
    progress = threading.Thread(target=report_progress, args=(runs, parts_dir, done), daemon=True)
    progress.start()
    began = time.monotonic()
    workers = [
        threading.Thread(
            target=render_shard,
            args=(
                [run for run in runs if run.shard == shard],
                gpu,
                args,
                passthrough,
                parts_dir,
                timings,
                failures,
            ),
        )
        for shard, gpu in enumerate(args.gpus)
    ]
    for worker in workers:
        worker.start()
    for worker in workers:
        worker.join()
    done.set()
    return timings, failures, time.monotonic() - began


def log_plan(args: argparse.Namespace, runs: list[ShardRun]) -> None:
    """The runs this job will make, first thing in the queue log."""
    log(f"{args.config}: {args.total} frames over GPUs {args.gpus}, views {args.views}")
    for run in runs:
        log(
            f"  {run.name}: frames {run.start_index}..{run.end_index - 1}"
            f" ({run.num_images}), seed {run.seed}"
        )


def main() -> int:
    args, passthrough = parse_args(sys.argv[1:])
    if len(set(args.gpus)) != len(args.gpus):
        raise SystemExit(f"--gpus repeats a GPU: {args.gpus}")
    runs = plan_shard_runs(args.total, len(args.gpus), args.views, args.seed_base)
    out = host_path(args.out)
    parts_dir = out.parent / f"{out.name}_parts"
    log_plan(args, runs)
    if args.dry_run:
        return 0
    if (out / "images").exists():
        raise SystemExit(f"{out} already holds a merged dataset; move it aside first")
    patch = record_source(parts_dir)
    log(f"source recorded in {patch}; containers read training/synthetic live until this ends")

    signal.signal(signal.SIGTERM, stop_children)
    signal.signal(signal.SIGINT, stop_children)
    timings, failures, wall = render_all(runs, args, passthrough, parts_dir)
    if _stopping.is_set():
        log("stopped before finishing; rerun the same command to resume")
        return 1
    for failure in failures:
        log(f"FAILED {failure}")
    if failures:
        return 1
    short = [
        run.name
        for run in runs
        if len(existing_frames(parts_dir / run.name / "images", run)) != run.num_images
    ]
    if short:
        log(f"runs short of their frame count: {short}; rerun to resume")
        return 1

    summary = merge_parts([parts_dir / run.name for run in runs if run.num_images > 0], out)
    log(f"merged {summary.images} frames into {out}: {summary.per_view}")
    record = {
        "config": args.config,
        "command": sys.argv,
        "gpus": args.gpus,
        "wall_seconds": round(wall, 1),
        "runs": [asdict(run) | _timing_json(timings.get(run.name)) for run in runs],
        "merged": asdict(summary),
    }
    (out / SUMMARY_NAME).write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
