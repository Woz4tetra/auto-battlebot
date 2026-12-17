"""Open a Forgejo issue for a failed nightly run, or comment on the open one for the same steps."""

from __future__ import annotations

import argparse
import os
import sys
from dataclasses import dataclass
from typing import Protocol

from auto_battlebot.ci.forge.api import Client, Issue, Job, Query
from auto_battlebot.ci.forge.runs import RED
from auto_battlebot.ci.status import forge_from_env

TITLE_PREFIX = "Nightly failed: "
RUNNER_STEPS = frozenset({"Set up job", "Complete job"})


class IssueClient(Protocol):
    def jobs(self, run_id: int) -> list[Job]: ...

    def job(self, job_id: int) -> Job: ...

    def issues(self, params: Query) -> list[Issue]: ...

    def create_issue(self, title: str, body: str) -> tuple[int, str]: ...

    def create_issue_comment(self, number: int, body: str) -> str: ...


@dataclass(frozen=True)
class Failure:
    job: str
    steps: tuple[str, ...]

    def label(self) -> str:
        return f"{self.job} / {', '.join(self.steps)}" if self.steps else self.job


def failures(jobs: list[Job], own_job: str) -> list[Failure]:
    """Failed jobs with their failed workflow steps; jobs with none only if no job has one."""
    failed = [
        Failure(
            job.name,
            tuple(s.name for s in job.steps if s.status in RED and s.name not in RUNNER_STEPS),
        )
        for job in jobs
        if job.status in RED and job.name != own_job
    ]
    with_steps = [failure for failure in failed if failure.steps]
    return with_steps or failed


def run_failures(client: IssueClient, run_id: int, own_job: str) -> list[Failure]:
    """The run's failures, fetching steps for each failed job, since the run listing omits them."""
    jobs = [
        client.job(job.id) if job.status in RED and not job.steps else job
        for job in client.jobs(run_id)
    ]
    return failures(jobs, own_job)


def title(found: list[Failure]) -> str:
    return TITLE_PREFIX + "; ".join(failure.label() for failure in found)


def body(found: list[Failure], run_url: str, sha: str) -> str:
    lines = [f"Nightly run {run_url} failed at commit {sha}.", "", "Failed:", ""]
    lines += [f"- {failure.label()}" for failure in found]
    lines += ["", "Logs: `python -m auto_battlebot.ci.forge run view " + run_url + " --log-failed`"]
    return "\n".join(lines) + "\n"


def report(client: IssueClient, run_id: int, run_url: str, sha: str, own_job: str) -> str | None:
    """Open or update the issue for this run's failures and return its URL, or None if none."""
    found = run_failures(client, run_id, own_job)
    if not found:
        return None
    name = title(found)
    text = body(found, run_url, sha)
    open_issues = client.issues({"state": "open", "q": TITLE_PREFIX.strip(), "limit": 50})
    for issue in open_issues:
        if issue.title == name:
            client.create_issue_comment(issue.number, text)
            return issue.html_url
    return client.create_issue(name, text)[1]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m auto_battlebot.ci.nightly_issue")
    parser.add_argument("--job", default="report", help="This job's name, left out of the report")
    parser.add_argument("--run-id", type=int, help="Run id, default: GITHUB_RUN_ID")
    parser.add_argument("--run-number", help="Run number for the URL, default: GITHUB_RUN_NUMBER")
    parser.add_argument("--dry-run", action="store_true", help="Print the issue, post nothing")
    args = parser.parse_args(argv)
    forge = forge_from_env()
    client = Client(forge)
    run_id = args.run_id if args.run_id is not None else int(os.environ["GITHUB_RUN_ID"])
    run_number = args.run_number or os.environ.get("GITHUB_RUN_NUMBER", str(run_id))
    run_url = f"{forge.url}/{forge.repo}/actions/runs/{run_number}"
    sha = os.environ.get("GITHUB_SHA", "")
    if args.dry_run:
        found = run_failures(client, run_id, args.job)
        print(f"{title(found)}\n\n{body(found, run_url, sha)}" if found else "no failed job")
        return 0
    url = report(client, run_id, run_url, sha, args.job)
    print(url or "no failed job in this run")
    return 0


if __name__ == "__main__":
    sys.exit(main())
