"""Forgejo Actions runs: find a run, list its jobs, and print runs, steps, and logs."""

from __future__ import annotations

import argparse
import json
import re
from collections.abc import Iterator
from dataclasses import dataclass, replace
from datetime import datetime
from typing import Any

from auto_battlebot.ci.forge.api import Client, ForgeError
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


def newest(runs: list[dict[str, Any]]) -> dict[str, Any] | None:
    return max(runs, key=lambda r: int(r["id"]), default=None)


def find_run(client: Client, ref: RunRef, head_sha: str | None) -> dict[str, Any]:
    if ref.number is not None:
        params: dict[str, Any] = {"run_number": ref.number}
        missing = f"no run #{ref.number}"
    else:
        params = {"head_sha": head_sha}
        missing = f"no run for commit {str(head_sha)[:10]} (pushed?)"
    run = newest(client.runs(params))
    if run is None:
        raise ForgeError(missing)
    return run


def run_jobs(client: Client, run_id: int) -> list[dict[str, Any]]:
    """The run's jobs in web-URL index order, each with its steps."""
    return [j if j.get("steps") else client.job(int(j["id"])) for j in client.jobs(run_id)]


def select_jobs(
    jobs: list[dict[str, Any]], job_index: int | None, job_id: int | None
) -> list[dict[str, Any]]:
    if job_id is not None:
        chosen = [j for j in jobs if int(j["id"]) == job_id]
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


def list_line(run: dict[str, Any], now: datetime) -> str:
    return "\t".join(
        [
            mark(str(run.get("status"))),
            str(run.get("title", "")),
            str(run.get("workflow_id", "")),
            str(run.get("prettyref", "")),
            str(run.get("event", "")),
            str(run.get("index_in_repo", run.get("id"))),
            elapsed(run.get("duration")),
            age(str(run["created"]), now),
        ]
    )


def failed_steps(job: dict[str, Any]) -> list[dict[str, Any]]:
    return [s for s in job.get("steps") or [] if s.get("status") in RED]


def view_lines(
    run: dict[str, Any], jobs: list[dict[str, Any]], verbose: bool, now: datetime
) -> list[str]:
    status = str(run.get("status"))
    lines = [
        f"{mark(status)} {run.get('prettyref')} {run.get('title')} · "
        f"#{run.get('index_in_repo', run.get('id'))} ({status}, {elapsed(run.get('duration'))})",
        f"Triggered via {run.get('event')} {age(str(run['created']), now)} "
        f"(workflow {run.get('workflow_id')}, commit {str(run.get('commit_sha', ''))[:10]})",
        "",
        "JOBS",
    ]
    for job in jobs:
        lines.append(f"{mark(str(job.get('status')))} {job.get('name')} (ID {job.get('id')})")
        if verbose or job.get("status") in RED:
            lines += [
                f"  {mark(str(s.get('status')))} {s.get('number')} {s.get('name')}"
                for s in job.get("steps") or []
            ]
    lines += ["", f"URL {run.get('html_url')}"]
    return lines


def log_lines(
    client: Client, job: dict[str, Any], step: dict[str, Any] | None, attempt: int | None
) -> Iterator[str]:
    params: dict[str, Any] = {"attempt": attempt or job.get("attempt")}
    step_name = ""
    if step is not None:
        params["step"] = step["number"]
        step_name = str(step.get("name", ""))
    prefix = f"{job.get('name')}\t{step_name}\t"
    try:
        text = client.job_log(int(job["id"]), params)
    except ForgeError as error:
        yield f"{prefix}(no log: {error})"
        return
    for line in text.splitlines():
        yield prefix + line


def logs(
    client: Client, jobs: list[dict[str, Any]], failed_only: bool, attempt: int | None
) -> Iterator[str]:
    for job in jobs:
        if failed_only and job.get("status") not in RED:
            continue
        steps = failed_steps(job) if failed_only else list(job.get("steps") or [])
        if not steps:
            yield from log_lines(client, job, None, attempt)
            continue
        for step in steps:
            yield from log_lines(client, job, step, attempt)


def cmd_list(client: Client, args: argparse.Namespace, now: datetime) -> int:
    params = {
        "limit": args.limit,
        "ref": f"refs/heads/{args.branch}" if args.branch else None,
        "head_sha": args.commit,
        "status": args.status,
        "event": args.event,
    }
    runs = sorted(client.runs(params), key=lambda r: int(r["id"]), reverse=True)[: args.limit]
    if args.json:
        print(json.dumps(runs, indent=2))
    else:
        print("\n".join(list_line(r, now) for r in runs))
    return 0


def cmd_view(client: Client, args: argparse.Namespace, now: datetime) -> int:
    ref = parse_run_ref(args.run)
    if args.attempt is not None:
        ref = replace(ref, attempt=args.attempt)
    sha = head_sha(args.root) if ref.number is None else None
    run = find_run(client, ref, sha)
    jobs = select_jobs(run_jobs(client, int(run["id"])), ref.job_index, args.job)
    if args.json:
        print(json.dumps({"run": run, "jobs": jobs}, indent=2))
    elif args.log or args.log_failed:
        for line in logs(client, jobs, args.log_failed, ref.attempt):
            print(line)
    else:
        print("\n".join(view_lines(run, jobs, args.verbose, now)))
    if args.exit_status and run.get("status") in RED:
        return 1
    return 0
