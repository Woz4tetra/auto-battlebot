"""Read Forgejo Actions runs and logs, open and read PRs, and start numbered branches."""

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


@dataclass(frozen=True)
class Endpoint:
    """A Forgejo API route under /repos/{owner}/{repo}, with the spec's parameter names."""

    method: str
    path: str


RUNS = Endpoint("GET", "/actions/runs")
RUN_JOBS = Endpoint("GET", "/actions/runs/{run_id}/jobs")
JOB = Endpoint("GET", "/actions/jobs/{job_id}")
JOB_LOGS = Endpoint("GET", "/actions/jobs/{job_id}/logs")
PULLS = Endpoint("GET", "/pulls")
CREATE_PULL = Endpoint("POST", "/pulls")
PULL = Endpoint("GET", "/pulls/{index}")
CREATE_ISSUE = Endpoint("POST", "/issues")
ISSUE_COMMENTS = Endpoint("GET", "/issues/{index}/comments")
CREATE_ISSUE_COMMENT = Endpoint("POST", "/issues/{index}/comments")
REVIEWS = Endpoint("GET", "/pulls/{index}/reviews")
REVIEW_COMMENTS = Endpoint("GET", "/pulls/{index}/reviews/{id}/comments")
CREATE_REVIEW = Endpoint("POST", "/pulls/{index}/reviews")
ENDPOINTS = (
    RUNS,
    RUN_JOBS,
    JOB,
    JOB_LOGS,
    PULLS,
    CREATE_PULL,
    PULL,
    CREATE_ISSUE,
    ISSUE_COMMENTS,
    CREATE_ISSUE_COMMENT,
    REVIEWS,
    REVIEW_COMMENTS,
    CREATE_REVIEW,
)
REPLY_PREFIX = "Claude: "
SLUG = re.compile(r"[a-z0-9]+(?:-[a-z0-9]+)*")
NUMBERED_BRANCH = re.compile(r"(?:^|/)(\d+)-[^/]+$")


def login(user: dict[str, Any] | None) -> str:
    return str((user or {}).get("login", ""))


@dataclass(frozen=True)
class PullRequest:
    number: int
    title: str
    state: str
    merged: bool
    head_ref: str
    head_sha: str
    base_ref: str
    html_url: str
    body: str

    @classmethod
    def from_api(cls, data: dict[str, Any]) -> PullRequest:
        head, base = data.get("head") or {}, data.get("base") or {}
        return cls(
            number=int(data["number"]),
            title=str(data.get("title", "")),
            state=str(data.get("state", "")),
            merged=bool(data.get("merged")),
            head_ref=str(head.get("ref", "")),
            head_sha=str(head.get("sha", "")),
            base_ref=str(base.get("ref", "")),
            html_url=str(data.get("html_url", "")),
            body=str(data.get("body") or ""),
        )

    @property
    def shown_state(self) -> str:
        return "merged" if self.merged else self.state


@dataclass(frozen=True)
class Comment:
    user: str
    created_at: str
    body: str

    @classmethod
    def from_api(cls, data: dict[str, Any]) -> Comment:
        return cls(
            login(data.get("user")), str(data.get("created_at", "")), str(data.get("body", ""))
        )


@dataclass(frozen=True)
class Review:
    id: int
    user: str
    state: str
    body: str

    @classmethod
    def from_api(cls, data: dict[str, Any]) -> Review:
        return cls(
            int(data["id"]),
            login(data.get("user")),
            str(data.get("state", "")),
            str(data.get("body") or ""),
        )


@dataclass(frozen=True)
class ReviewComment:
    id: int
    path: str
    new_line: int | None
    old_line: int | None
    commit_id: str
    body: str

    @classmethod
    def from_api(cls, data: dict[str, Any]) -> ReviewComment:
        new_line, old_line = data.get("position"), data.get("original_position")
        return cls(
            int(data["id"]),
            str(data.get("path", "")),
            int(new_line) if new_line else None,
            int(old_line) if old_line else None,
            str(data.get("commit_id", "")),
            str(data.get("body", "")),
        )

    @property
    def line(self) -> int | None:
        return self.new_line or self.old_line

    def reply(self, body: str) -> dict[str, Any]:
        """A review comment on the same path and diff side, which Forgejo threads under this one."""
        return {
            "path": self.path,
            "new_position": self.new_line or 0,
            "old_position": 0 if self.new_line else self.old_line or 0,
            "body": body,
        }


@dataclass
class Client:
    forge: Forge
    timeout: float = 30.0

    def request(
        self,
        endpoint: Endpoint,
        params: dict[str, Any] | None = None,
        body: Any = None,
        **path: object,
    ) -> bytes:
        route = endpoint.path.format(**path)
        query = urllib.parse.urlencode(
            {k: v for k, v in (params or {}).items() if v is not None}, doseq=True
        )
        url = f"{self.forge.url}/api/v1/repos/{self.forge.repo}{route}"
        data = None if body is None else json.dumps(body).encode()
        request = urllib.request.Request(
            f"{url}?{query}" if query else url, data=data, method=endpoint.method
        )
        if data is not None:
            request.add_header("Content-Type", "application/json")
        if self.forge.token:
            request.add_header("Authorization", f"token {self.forge.token}")
        try:
            with urllib.request.urlopen(request, timeout=self.timeout) as response:
                reply: bytes = response.read()
                return reply
        except urllib.error.HTTPError as error:
            raise ForgeError(
                f"HTTP {error.code} on {route}: {api_message(error.read())}"
            ) from error

    def json(
        self,
        endpoint: Endpoint,
        params: dict[str, Any] | None = None,
        body: Any = None,
        **path: object,
    ) -> Any:
        return json.loads(self.request(endpoint, params, body, **path))

    def runs(self, params: dict[str, Any]) -> list[dict[str, Any]]:
        return list(self.json(RUNS, params).get("workflow_runs") or [])

    def jobs(self, run_id: int) -> list[dict[str, Any]]:
        return list(self.json(RUN_JOBS, run_id=run_id))

    def job(self, job_id: int) -> dict[str, Any]:
        return dict(self.json(JOB, job_id=job_id))

    def job_log(self, job_id: int, params: dict[str, Any]) -> str:
        return self.request(JOB_LOGS, params, job_id=job_id).decode("utf-8", errors="replace")

    def pulls(self, state: str, limit: int) -> list[PullRequest]:
        pulls = self.json(PULLS, {"state": state, "limit": limit})
        return [PullRequest.from_api(pr) for pr in pulls]

    def pull(self, number: int) -> PullRequest:
        return PullRequest.from_api(self.json(PULL, index=number))

    def create_pull(self, base: str, head: str, title: str, body: str) -> PullRequest:
        fields = {"base": base, "head": head, "title": title, "body": body}
        return PullRequest.from_api(self.json(CREATE_PULL, body=fields))

    def create_issue(self, title: str, body: str) -> tuple[int, str]:
        issue = self.json(CREATE_ISSUE, body={"title": title, "body": body})
        return int(issue["number"]), str(issue.get("html_url", ""))

    def issue_comments(self, number: int) -> list[Comment]:
        return [Comment.from_api(c) for c in self.json(ISSUE_COMMENTS, index=number)]

    def reviews(self, number: int) -> list[Review]:
        return [Review.from_api(r) for r in self.json(REVIEWS, index=number)]

    def review_comments(self, number: int, review_id: int) -> list[ReviewComment]:
        notes = self.json(REVIEW_COMMENTS, index=number, id=review_id)
        return [ReviewComment.from_api(n) for n in notes]

    def create_review(self, number: int, commit_id: str, comments: list[dict[str, Any]]) -> Review:
        fields = {"event": "COMMENT", "body": "", "commit_id": commit_id, "comments": comments}
        return Review.from_api(self.json(CREATE_REVIEW, body=fields, index=number))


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


def head_sha(root: Path) -> str:
    return git_out(root, "rev-parse", "HEAD")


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


def git_out(root: Path, *args: str) -> str:
    return subprocess.run(
        ["git", *args], cwd=root, check=True, capture_output=True, text=True
    ).stdout.strip()


def current_branch(root: Path) -> str:
    branch = git_out(root, "rev-parse", "--abbrev-ref", "HEAD")
    if branch == "HEAD":
        raise ForgeError("HEAD is detached; pass --head")
    return branch


def fill_from_commits(root: Path, base: str, head: str) -> tuple[str, str]:
    """Title and body for a PR: one commit gives its own, several give a subject list."""
    log = git_out(root, "log", "--reverse", "--format=%s%x00%b%x1e", f"origin/{base}..{head}")
    commits = [entry.strip().split("\0", 1) for entry in log.split("\x1e") if entry.strip()]
    if not commits:
        raise ForgeError(f"{head} has no commits that origin/{base} lacks")
    if len(commits) == 1:
        subject, body = commits[0]
        return subject, body.strip()
    return head, "\n".join(f"- {subject}" for subject, _ in commits)


def pr_line(pr: PullRequest) -> str:
    return "\t".join([f"#{pr.number}", pr.title, pr.head_ref, pr.state])


def pr_for_branch(client: Client, branch: str) -> PullRequest:
    for pr in client.pulls("open", 50):
        if pr.head_ref == branch:
            return pr
    raise ForgeError(f"no open PR from {branch}")


def comment_lines(client: Client, number: int) -> list[str]:
    lines = []
    for comment in client.issue_comments(number):
        lines += ["", f"--- {comment.user} ({comment.created_at})", comment.body]
    for review in client.reviews(number):
        lines += ["", f"--- review by {review.user}: {review.state}"]
        if review.body:
            lines.append(review.body)
        for note in client.review_comments(number, review.id):
            lines += [f"{note.path}:{note.line} (comment {note.id})", f"  {note.body}"]
    return lines


def find_review_comment(client: Client, number: int, comment_id: int) -> ReviewComment:
    for review in client.reviews(number):
        for note in client.review_comments(number, review.id):
            if note.id == comment_id:
                return note
    raise ForgeError(f"PR #{number} has no review comment {comment_id}")


def reply_body(text: str) -> str:
    return text if text.startswith(REPLY_PREFIX) else REPLY_PREFIX + text


def cmd_pr_reply(client: Client, args: argparse.Namespace, now: datetime) -> int:
    if args.pr is None:
        pr = pr_for_branch(client, current_branch(args.root))
    else:
        pr = client.pull(args.pr)
    note = find_review_comment(client, pr.number, args.comment)
    client.create_review(
        pr.number, note.commit_id or pr.head_sha, [note.reply(reply_body(args.body))]
    )
    print(f"replied to comment {note.id} at {note.path}:{note.line} on #{pr.number}")
    return 0


def cmd_pr_create(client: Client, args: argparse.Namespace, now: datetime) -> int:
    head = args.head or current_branch(args.root)
    title, body = args.title, args.body
    if title is None:
        title, filled = fill_from_commits(args.root, args.base, head)
        body = filled if body is None else body
    print(client.create_pull(args.base, head, title, link_issue(head, body or "")).html_url)
    return 0


def link_issue(head: str, body: str) -> str:
    """The PR body with `Closes #N` appended when the branch is `<prefix>/<N>-<slug>`."""
    match = NUMBERED_BRANCH.search(head)
    if match is None:
        return body
    closes = f"Closes #{match.group(1)}"
    return f"{body}\n\n{closes}" if body else closes


def branch_name(prefix: str, number: int, slug: str) -> str:
    name = f"{number}-{slug}"
    return f"{prefix}/{name}" if prefix else name


@dataclass(frozen=True)
class Ticket:
    """The issue body a branch starts from: the problem and how to tell it is solved."""

    problem: str
    criteria: list[str]

    def __post_init__(self) -> None:
        if not self.problem.strip() or "\n" in self.problem.strip():
            raise ForgeError(f"--problem must be one sentence on one line: {self.problem!r}")
        if not self.criteria or not all(c.strip() for c in self.criteria):
            raise ForgeError("give at least one non-empty --criterion")

    def body(self) -> str:
        checks = "\n".join(f"- [ ] {criterion.strip()}" for criterion in self.criteria)
        return f"## Problem\n\n{self.problem.strip()}\n\n## Acceptance criteria\n\n{checks}\n"


def cmd_branch_new(client: Client, args: argparse.Namespace, now: datetime) -> int:
    if not SLUG.fullmatch(args.slug):
        raise ForgeError(f"slug must be lowercase words joined by dashes: {args.slug!r}")
    ticket = Ticket(args.problem, args.criterion)
    git_out(args.root, "fetch", "origin", args.base)
    number, url = client.create_issue(args.slug.replace("-", " ").capitalize(), ticket.body())
    branch = branch_name(client.forge.branch_prefix, number, args.slug)
    start = f"origin/{args.base}"
    if args.worktree is None:
        git_out(args.root, "switch", "-c", branch, "--no-track", start)
    else:
        git_out(args.root, "worktree", "add", "--no-track", "-b", branch, str(args.worktree), start)
    print(branch)
    print(url)
    return 0


def cmd_pr_list(client: Client, args: argparse.Namespace, now: datetime) -> int:
    pulls = client.pulls(args.state, args.limit)
    print("\n".join(pr_line(pr) for pr in pulls[: args.limit]))
    return 0


def cmd_pr_view(client: Client, args: argparse.Namespace, now: datetime) -> int:
    if args.number is None:
        pr = pr_for_branch(client, current_branch(args.root))
    else:
        pr = client.pull(args.number)
    lines = [
        f"#{pr.number} {pr.title} ({pr.shown_state})",
        f"{pr.head_ref} -> {pr.base_ref}, head {pr.head_sha[:10]}",
        f"URL {pr.html_url}",
    ]
    if pr.body:
        lines += ["", pr.body]
    if args.comments:
        lines += comment_lines(client, pr.number)
    print("\n".join(lines))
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

    pr = groups.add_parser("pr", help="Pull requests").add_subparsers(dest="cmd", required=True)
    create = pr.add_parser("create", help="Open a PR from a pushed branch")
    create.add_argument("-t", "--title", help="Default: from the branch's commits")
    create.add_argument("-b", "--body", help="Default: from the branch's commits")
    create.add_argument("-B", "--base", default="main")
    create.add_argument("-H", "--head", help="Default: the current branch")
    create.add_argument("--root", type=Path, default=Path.cwd(), help=argparse.SUPPRESS)
    create.set_defaults(handler=cmd_pr_create)

    pr_list = pr.add_parser("list", help="List PRs")
    pr_list.add_argument("-s", "--state", choices=("open", "closed", "all"), default="open")
    pr_list.add_argument("-L", "--limit", type=int, default=20)
    pr_list.set_defaults(handler=cmd_pr_list)

    pr_view = pr.add_parser("view", help="Show a PR, default: the current branch's open PR")
    pr_view.add_argument("number", nargs="?", type=int)
    pr_view.add_argument("-c", "--comments", action="store_true", help="Also print comments")
    pr_view.add_argument("--root", type=Path, default=Path.cwd(), help=argparse.SUPPRESS)
    pr_view.set_defaults(handler=cmd_pr_view)

    reply = pr.add_parser("reply", help="Reply to a review comment, prefixed with 'Claude: '")
    reply.add_argument("comment", type=int, help="Review comment ID from pr view --comments")
    reply.add_argument("body")
    reply.add_argument("-p", "--pr", type=int, help="Default: the current branch's open PR")
    reply.add_argument("--root", type=Path, default=Path.cwd(), help=argparse.SUPPRESS)
    reply.set_defaults(handler=cmd_pr_reply)

    branch = groups.add_parser("branch", help="Branches").add_subparsers(dest="cmd", required=True)
    new = branch.add_parser(
        "new", help="Open an issue and branch <prefix>/<number>-<slug> off base"
    )
    new.add_argument("slug", help="Short descriptor, e.g. adds-a-feature")
    new.add_argument("--problem", required=True, help="One sentence: the problem the branch solves")
    new.add_argument(
        "--criterion",
        action="append",
        required=True,
        help="One acceptance criterion; repeat for each",
    )
    new.add_argument("-B", "--base", default="main")
    new.add_argument("-w", "--worktree", type=Path, help="Add a worktree here instead of switching")
    new.add_argument("--root", type=Path, default=Path.cwd(), help=argparse.SUPPRESS)
    new.set_defaults(handler=cmd_branch_new)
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
