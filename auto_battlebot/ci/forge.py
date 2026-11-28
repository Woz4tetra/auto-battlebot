"""Read Forgejo Actions runs, jobs, and logs with gh-style commands."""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import urllib.error
import urllib.parse
import urllib.request
from collections.abc import Iterator
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from auto_battlebot.ci.status import CONFIG_FILE, Forge, load_forge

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


class ForgeError(Exception):
    """An API call that Forgejo answered with an error."""


@dataclass
class Client:
    forge: Forge
    timeout: float = 30.0

    def request(self, path: str, params: dict[str, Any] | None = None) -> bytes:
        query = urllib.parse.urlencode(
            {k: v for k, v in (params or {}).items() if v is not None}, doseq=True
        )
        url = f"{self.forge.url}/api/v1/repos/{self.forge.repo}{path}"
        request = urllib.request.Request(f"{url}?{query}" if query else url)
        if self.forge.token:
            request.add_header("Authorization", f"token {self.forge.token}")
        try:
            with urllib.request.urlopen(request, timeout=self.timeout) as response:
                body: bytes = response.read()
                return body
        except urllib.error.HTTPError as error:
            raise ForgeError(f"HTTP {error.code} on {path}: {api_message(error.read())}") from error

    def json(self, path: str, params: dict[str, Any] | None = None) -> Any:
        return json.loads(self.request(path, params))

    def text(self, path: str, params: dict[str, Any] | None = None) -> str:
        return self.request(path, params).decode("utf-8", errors="replace")


def api_message(body: bytes) -> str:
    try:
        return str(json.loads(body).get("message", ""))
    except (ValueError, AttributeError):
        return body.decode("utf-8", errors="replace").strip()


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
    run = newest(client.json("/actions/runs", params).get("workflow_runs") or [])
    if run is None:
        raise ForgeError(missing)
    return run


def run_jobs(client: Client, run_id: int) -> list[dict[str, Any]]:
    """The run's jobs in web-URL index order, each with its steps."""
    jobs: list[dict[str, Any]] = client.json(f"/actions/runs/{run_id}/jobs")
    return [j if j.get("steps") else client.json(f"/actions/jobs/{j['id']}") for j in jobs]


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
        text = client.text(f"/actions/jobs/{job['id']}/logs", params)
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


def head_sha(root: Path) -> str:
    return subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=root, check=True, capture_output=True, text=True
    ).stdout.strip()


def cmd_list(client: Client, args: argparse.Namespace, now: datetime) -> int:
    params = {
        "limit": args.limit,
        "ref": f"refs/heads/{args.branch}" if args.branch else None,
        "head_sha": args.commit,
        "status": args.status,
        "event": args.event,
    }
    runs = client.json("/actions/runs", params).get("workflow_runs") or []
    runs = sorted(runs, key=lambda r: int(r["id"]), reverse=True)[: args.limit]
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


def parser() -> argparse.ArgumentParser:
    top = argparse.ArgumentParser(prog="forge", description=__doc__)
    top.add_argument("-R", "--repo", help="owner/repo, default from forgejo.toml")
    top.add_argument("--timeout", type=float, default=30.0, help="HTTP timeout in seconds")
    groups = top.add_subparsers(dest="group", required=True)
    run = groups.add_parser("run", help="Workflow runs").add_subparsers(dest="cmd", required=True)

    listing = run.add_parser("list", help="List recent runs, newest first")
    listing.add_argument("-L", "--limit", type=int, default=20)
    listing.add_argument("-b", "--branch")
    listing.add_argument("-c", "--commit", help="Full commit SHA")
    listing.add_argument("-s", "--status", action="append", help="success, failure, running...")
    listing.add_argument("-e", "--event", action="append", help="push, schedule...")
    listing.add_argument("--json", action="store_true", help="Print the API objects")
    listing.set_defaults(handler=cmd_list)

    view = run.add_parser("view", help="Show a run, its jobs, or their logs")
    view.add_argument("run", nargs="?", help="Run number or web URL, default: newest run on HEAD")
    view.add_argument("-j", "--job", type=int, help="Job ID from the JOBS list")
    view.add_argument("--attempt", type=int)
    view.add_argument("--log", action="store_true", help="Print every step's log")
    view.add_argument("--log-failed", action="store_true", help="Print failed steps' logs")
    view.add_argument("-v", "--verbose", action="store_true", help="List every job's steps")
    view.add_argument("--exit-status", action="store_true", help="Exit 1 if the run failed")
    view.add_argument("--json", action="store_true", help="Print the API objects")
    view.add_argument("--root", type=Path, default=Path.cwd(), help=argparse.SUPPRESS)
    view.set_defaults(handler=cmd_view)
    return top


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    try:
        forge = load_forge()
    except (OSError, KeyError, ValueError) as error:
        print(f"Forgejo not configured ({CONFIG_FILE}): {error}", file=sys.stderr)
        return 2
    if args.repo:
        forge = replace(forge, repo=args.repo)
    try:
        code: int = args.handler(Client(forge, args.timeout), args, datetime.now(timezone.utc))
        return code
    except (ForgeError, ValueError, OSError, subprocess.CalledProcessError) as error:
        print(f"forge: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
