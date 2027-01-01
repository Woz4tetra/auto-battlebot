"""Command line for the playback tiers, the report document, and the metrics app."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from auto_battlebot.ci.forge_api import forge_from_env
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.verify.playback import compare_comment, metrics_report
from auto_battlebot.verify.playback.check import check
from auto_battlebot.verify.playback.clips import BINARY, RUNS_DIR, TIERS, machine_class
from auto_battlebot.verify.playback.lockstep import LOCAL_REFERENCE_DIR, NIGHTLY_REFERENCE_DIR
from auto_battlebot.verify.playback.realtime import AA_RUNS, record_baseline


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(prog="python -m auto_battlebot.verify.playback")
    actions = parser.add_subparsers(dest="action", required=True)
    check_args = actions.add_parser("check")
    check_args.add_argument("--tier", choices=TIERS, default="lockstep")
    check_args.add_argument(
        "--reference",
        type=Path,
        help=f"Lockstep gates on the runs stored here, then appends this one"
        f" (default {LOCAL_REFERENCE_DIR})",
    )
    check_args.add_argument(
        "--nightly",
        dest="reference",
        action="store_const",
        const=NIGHTLY_REFERENCE_DIR,
        help=f"--reference {NIGHTLY_REFERENCE_DIR}",
    )
    check_args.add_argument(
        "--runs", type=int, choices=(1, 2), default=2, help="Lockstep runs per clip"
    )
    check_args.add_argument(
        "--app-root", type=Path, default=REPO_ROOT, help="Checkout whose build/ and config/ run"
    )
    baseline = actions.add_parser("baseline", help="Record this machine class's real-time bounds")
    baseline.add_argument("--runs", type=int, default=AA_RUNS, help="A/A runs per clip")
    for action in (check_args, baseline):
        action.add_argument("--clip", action="append", help="Limit to these clips")
    actions.add_parser("machine")
    report = actions.add_parser("report", help="Build the report document from run directories")
    report.add_argument("--kind", choices=metrics_report.KINDS, default="nightly")
    report.add_argument("--side", choices=metrics_report.SIDES)
    report.add_argument(
        "--run-dir", type=Path, action="append", help="Default: the newest run of each tier"
    )
    report.add_argument("--sha", help="Default: GITHUB_SHA, else HEAD")
    report.add_argument("--base-sha")
    report.add_argument("--pr", type=int)
    report.add_argument(
        "--out", type=Path, help=f"Default: a new file in {metrics_report.SPOOL_DIR}"
    )
    report.add_argument("--spool", action="store_true", help="Spool the document as well as --out")
    comment = actions.add_parser("comment", help="Post a compare run's PR comment")
    comment.add_argument("--pr", type=int, required=True)
    comment.add_argument("--base", type=Path, required=True, help="The base side's report")
    comment.add_argument("--head", type=Path, required=True, help="The head side's report")
    post = actions.add_parser("post", help="Post every spooled report document")
    post.add_argument("--spool", type=Path, default=metrics_report.SPOOL_DIR)
    history = actions.add_parser("history", help="Print one metric's history")
    history.add_argument("--clip", required=True)
    history.add_argument("--metric", required=True)
    history.add_argument("--last", type=int, default=30)
    history.add_argument("--tier", choices=TIERS)
    history.add_argument("--machine-class")
    history.add_argument("--kind", choices=metrics_report.KINDS, default="nightly")
    return parser.parse_args(argv)


def report(args: argparse.Namespace) -> int:
    run_dirs = args.run_dir or metrics_report.newest_run_dirs(RUNS_DIR, TIERS)
    if not run_dirs:
        print(f"no run directory with a {metrics_report.CLIPS_REPORT} in {RUNS_DIR}")
        return 1
    side = args.side or ("nightly" if args.kind == "nightly" else "head")
    built = metrics_report.build_report(
        run_dirs,
        args.kind,
        side,
        args.sha or metrics_report.current_sha(),
        metrics_report.forgejo_run(),
        args.base_sha,
        args.pr,
    )
    paths = [built.write(args.out)] if args.out else []
    if args.spool or not args.out:
        paths.append(metrics_report.spool(built))
    gates = ", ".join(f"{c.clip} {c.tier} {c.gate}" for c in built.clips)
    where = ", ".join(str(path) for path in paths)
    print(f"report {built.kind}/{built.side} {built.sha[:8]} -> {where}: {gates}")
    return 0


def main(argv: list[str] | None = None) -> int:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    if args.action == "machine":
        print(machine_class())
        return 0
    if args.action == "report":
        return report(args)
    if args.action == "comment":
        base, head = (metrics_report.Report.read(path) for path in (args.base, args.head))
        forge = forge_from_env()
        print(f"commented on PR {args.pr}: {compare_comment.post(args.pr, base, head, forge)}")
        return 0
    if args.action == "post":
        return metrics_report.post(args.spool)
    if args.action == "history":
        return metrics_report.history(
            args.clip, args.metric, args.last, args.tier, args.machine_class, args.kind
        )
    app_root = getattr(args, "app_root", REPO_ROOT).resolve()
    binary = app_root / BINARY.relative_to(REPO_ROOT)
    if not binary.exists():
        print(f"{binary} is missing; run scripts/build.sh", file=sys.stderr)
        return 2
    if args.action == "baseline":
        return record_baseline(args.clip, args.runs)
    return check(args.tier, args.clip, args.reference, args.runs, app_root)
