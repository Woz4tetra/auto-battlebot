"""Forgejo Actions runs: find a run, list its jobs, and print runs, steps, and logs."""

from __future__ import annotations

import argparse
import json
import re
from collections.abc import Iterator
from dataclasses import dataclass, replace
from datetime import datetime

from auto_battlebot.ci.forge.api import Client, ForgeError, Job, Query, Run, Step
from auto_battlebot.ci.forge.git import head_sha

RUN_URL = re.compile(r"/actions/runs/(\d+)(?:/jobs/(\d+)(?:/attempt/(\d+))?)?")


MARKS = {
    "success": "✓",
    "failure": "X",
    "cancelled": "-",
    "skipped": "-",
    "running": "*",
    "waiting": "*",
    "blocked": "*",
}


RED = {"failure", "cancelled"}


@dataclass(frozen=True)
class RunRef:
    """A run named by its number or web URL, optionally narrowed to one job index and attempt."""

    number: int | None = None
    job_index: int | None = None
    attempt: int | None = None


def parse_run_ref(arg: str | None) -> RunRef:
    if arg is None:
        return RunRef()
    if arg.isdigit():
        return RunRef(int(arg))
    match = RUN_URL.search(arg)
    if match is None:
        raise ValueError(f"not a run number or run URL: {arg}")
    number, job, attempt = (int(g) if g is not None else None for g in match.groups())
    return RunRef(number, job, attempt)


def newest(runs: list[Run]) -> Run | None:
    return max(runs, key=lambda r: r.id, default=None)


def find_run(client: Client, ref: RunRef, head_sha: str | None) -> Run:
    if ref.number is not None:
        params: Query = {"run_number": ref.number}
        missing = f"no run #{ref.number}"
    else:
        params = {"head_sha": head_sha}
        missing = f"no run for commit {str(head_sha)[:10]} (pushed?)"
    run = newest(client.runs(params))
    if run is None:
        raise ForgeError(missing)
    return run


def run_jobs(client: Client, run_id: int) -> list[Job]:
    """The run's jobs in web-URL index order, each with its steps."""
    return [j if j.steps else client.job(j.id) for j in client.jobs(run_id)]


def select_jobs(jobs: list[Job], job_index: int | None, job_id: int | None) -> list[Job]:
    if job_id is not None:
        chosen = [j for j in jobs if j.id == job_id]
        if not chosen:
            raise ForgeError(f"run has no job with ID {job_id}")
        return chosen
    if job_index is not None:
        if not 0 <= job_index < len(jobs):
            raise ForgeError(f"run has {len(jobs)} jobs, no index {job_index}")
        return [jobs[job_index]]
    return jobs


def mark(status: str) -> str:
    return MARKS.get(status, "?")


def elapsed(nanoseconds: int | None) -> str:
    seconds = int((nanoseconds or 0) // 1_000_000_000)
    hours, rest = divmod(seconds, 3600)
    minutes, secs = divmod(rest, 60)
    if hours:
        return f"{hours}h{minutes}m"
    return f"{minutes}m{secs}s" if minutes else f"{secs}s"


def age(stamp: str, now: datetime) -> str:
    seconds = int((now - datetime.fromisoformat(stamp.replace("Z", "+00:00"))).total_seconds())
    for unit, size in (("d", 86400), ("h", 3600), ("m", 60)):
        if seconds >= size:
            return f"{seconds // size}{unit} ago"
    return f"{max(seconds, 0)}s ago"


def list_line(run: Run, now: datetime) -> str:
    return "\t".join(
        [
            mark(run.status),
            run.title,
            run.workflow_id,
            run.prettyref,
            run.event,
            str(run.number),
            elapsed(run.duration),
            age(run.created, now),
        ]
    )


def failed_steps(job: Job) -> list[Step]:
    return [s for s in job.steps if s.status in RED]


def view_lines(run: Run, jobs: list[Job], verbose: bool, now: datetime) -> list[str]:
    status = run.status
    lines = [
        f"{mark(status)} {run.prettyref} {run.title} · "
        f"#{run.number} ({status}, {elapsed(run.duration)})",
        f"Triggered via {run.event} {age(run.created, now)} "
        f"(workflow {run.workflow_id}, commit {run.commit_sha[:10]})",
        "",
        "JOBS",
    ]
    for job in jobs:
        lines.append(f"{mark(job.status)} {job.name} (ID {job.id})")
        if verbose or job.status in RED:
            lines += [f"  {mark(s.status)} {s.number} {s.name}" for s in job.steps]
    lines += ["", f"URL {run.html_url}"]
    return lines


def log_lines(client: Client, job: Job, step: Step | None, attempt: int | None) -> Iterator[str]:
    params: Query = {"attempt": attempt or job.attempt}
    step_name = ""
    if step is not None:
        params["step"] = step.number
        step_name = step.name
    prefix = f"{job.name}\t{step_name}\t"
    try:
        text = client.job_log(job.id, params)
    except ForgeError as error:
        yield f"{prefix}(no log: {error})"
        return
    for line in text.splitlines():
        yield prefix + line


def logs(client: Client, jobs: list[Job], failed_only: bool, attempt: int | None) -> Iterator[str]:
    for job in jobs:
        if failed_only and job.status not in RED:
            continue
        steps = failed_steps(job) if failed_only else list(job.steps)
        if not steps:
            yield from log_lines(client, job, None, attempt)
            continue
        for step in steps:
            yield from log_lines(client, job, step, attempt)


def cmd_list(client: Client, args: argparse.Namespace, now: datetime) -> int:
    params: Query = {
        "limit": args.limit,
        "ref": f"refs/heads/{args.branch}" if args.branch else None,
        "head_sha": args.commit,
        "status": args.status,
        "event": args.event,
    }
    runs = sorted(client.runs(params), key=lambda r: r.id, reverse=True)[: args.limit]
    if args.json:
        print(json.dumps([r.api for r in runs], indent=2))
    else:
        print("\n".join(list_line(r, now) for r in runs))
    return 0


def cmd_view(client: Client, args: argparse.Namespace, now: datetime) -> int:
    ref = parse_run_ref(args.run)
    if args.attempt is not None:
        ref = replace(ref, attempt=args.attempt)
    sha = head_sha(args.root) if ref.number is None else None
    run = find_run(client, ref, sha)
    jobs = select_jobs(run_jobs(client, run.id), ref.job_index, args.job)
    if args.json:
        print(json.dumps({"run": run.api, "jobs": [j.api for j in jobs]}, indent=2))
    elif args.log or args.log_failed:
        for line in logs(client, jobs, args.log_failed, ref.attempt):
            print(line)
    else:
        print("\n".join(view_lines(run, jobs, args.verbose, now)))
    if args.exit_status and run.status in RED:
        return 1
    return 0
