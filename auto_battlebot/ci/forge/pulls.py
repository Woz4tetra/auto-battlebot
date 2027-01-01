"""Pull requests (create, view, edit, reply, close), numbered branches, and field branches."""

from __future__ import annotations

import argparse
import re
import subprocess
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from auto_battlebot.ci.field import FIELD_PREFIX
from auto_battlebot.ci.forge.api import (
    Client,
    ForgeError,
    ForgeUnreachableError,
    PullRequest,
    ReviewComment,
)
from auto_battlebot.ci.forge.git import current_branch, git_out

REPLY_PREFIX = "Claude: "


SLUG = re.compile(r"[a-z0-9]+(?:-[a-z0-9]+)*")


NUMBERED_BRANCH = re.compile(r"(?:^|/)(\d+)-[^/]+$")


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
    base = args.base or client.default_branch()
    title, body = args.title, args.body
    if title is None:
        title, filled = fill_from_commits(args.root, base, head)
        body = filled if body is None else body
    print(client.create_pull(base, head, title, link_issue(head, body or "")).html_url)
    return 0


def cmd_pr_edit(client: Client, args: argparse.Namespace, now: datetime) -> int:
    body = args.body
    if args.body_file is not None:
        body = args.body_file.read_text()
    if args.title is None and body is None:
        raise ForgeError("give --title, --body or --body-file")
    number = args.number
    if number is None:
        number = pr_for_branch(client, current_branch(args.root)).number
    print(client.edit_pull(number, args.title, body, None).html_url)
    return 0


def cmd_pr_close(client: Client, args: argparse.Namespace, now: datetime) -> int:
    if args.number is None:
        pr = pr_for_branch(client, current_branch(args.root))
    else:
        pr = client.pull(args.number)
    if pr.shown_state != "open":
        raise ForgeError(f"PR #{pr.number} is {pr.shown_state}, not open")
    if args.comment:
        client.create_issue_comment(pr.number, reply_body(args.comment))
    closed = client.edit_pull(pr.number, None, None, "closed")
    print(f"#{closed.number} {closed.state} {closed.html_url}")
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


def issue_title(slug: str) -> str:
    return slug.replace("-", " ").capitalize()


def create_branch(root: Path, branch: str, start: str, worktree: Path | None) -> None:
    if worktree is None:
        git_out(root, "switch", "-c", branch, "--no-track", start)
    else:
        git_out(root, "worktree", "add", "--no-track", "-b", branch, str(worktree), start)


def track_same_name(root: Path, branch: str) -> None:
    """Point the branch at origin/<branch>, which its first push creates."""
    git_out(root, "config", f"branch.{branch}.remote", "origin")
    git_out(root, "config", f"branch.{branch}.merge", f"refs/heads/{branch}")


def fetch_default(client: Client, root: Path) -> str:
    """Fetch the repo's default branch and return its remote-tracking name."""
    base = client.default_branch()
    try:
        git_out(root, "fetch", "origin", base)
    except subprocess.CalledProcessError as error:
        raise ForgeUnreachableError(
            f"git fetch origin {base} failed: {error.stderr.strip()}"
        ) from error
    return f"origin/{base}"


def field_start(root: Path) -> str:
    """The default branch as of the last fetch, so a field branch needs no network."""
    for ref in ("origin/HEAD", "origin/main"):
        try:
            git_out(root, "rev-parse", "--verify", "-q", f"refs/remotes/{ref}")
        except subprocess.CalledProcessError:
            continue
        return ref
    return "main"


def open_issue_number(client: Client, number: int) -> tuple[int, str]:
    issue = client.issue(number)
    if issue.state != "open":
        raise ForgeError(f"issue #{number} is {issue.state}, not open")
    return issue.number, issue.html_url


def branch_existing_issue(client: Client, args: argparse.Namespace) -> int:
    if args.problem is not None or args.criterion:
        raise ForgeError("--issue takes its problem and criteria from the issue; drop them")
    if args.field:
        raise ForgeError("--issue needs Forgejo; --field cannot use it")
    start = fetch_default(client, args.root)
    number, url = open_issue_number(client, args.issue)
    branch = branch_name(client.forge.branch_prefix, number, args.slug)
    create_branch(args.root, branch, start, args.worktree)
    track_same_name(args.root, branch)
    print(branch)
    print(url)
    return 0


def cmd_branch_new(client: Client, args: argparse.Namespace, now: datetime) -> int:
    if not SLUG.fullmatch(args.slug):
        raise ForgeError(f"slug must be lowercase words joined by dashes: {args.slug!r}")
    if args.issue is not None:
        return branch_existing_issue(client, args)
    if args.problem is None or not args.criterion:
        raise ForgeError("give --problem and at least one --criterion, or --issue N")
    ticket = Ticket(args.problem, args.criterion)
    if args.field:
        branch = FIELD_PREFIX + args.slug
        create_branch(args.root, branch, field_start(args.root), args.worktree)
        git_out(args.root, "config", f"branch.{branch}.description", ticket.body())
        print(branch)
        print("Run `forge branch promote` on it once Forgejo is back.")
        return 0
    start = fetch_default(client, args.root)
    number, url = client.create_issue(issue_title(args.slug), ticket.body())
    branch = branch_name(client.forge.branch_prefix, number, args.slug)
    create_branch(args.root, branch, start, args.worktree)
    track_same_name(args.root, branch)
    print(branch)
    print(url)
    return 0


def field_branch(root: Path, name: str | None) -> str:
    branch = name or current_branch(root)
    if not branch.startswith(FIELD_PREFIX):
        raise ForgeError(f"{branch} is not a {FIELD_PREFIX} branch")
    return branch


def cmd_branch_promote(client: Client, args: argparse.Namespace, now: datetime) -> int:
    branch = field_branch(args.root, args.branch)
    slug = branch[len(FIELD_PREFIX) :]
    if args.problem is not None:
        body = Ticket(args.problem, args.criterion or []).body()
    else:
        try:
            body = git_out(args.root, "config", f"branch.{branch}.description")
        except subprocess.CalledProcessError as error:
            raise ForgeError(
                f"{branch} has no stored ticket; pass --problem and --criterion"
            ) from error
    number, url = client.create_issue(issue_title(slug), body)
    numbered = branch_name(client.forge.branch_prefix, number, slug)
    git_out(args.root, "branch", "-m", branch, numbered)
    track_same_name(args.root, numbered)
    print(numbered)
    print(url)
    return 0


def cmd_branch_push_github(client: Client, args: argparse.Namespace, now: datetime) -> int:
    branch = field_branch(args.root, None)
    url = git_out(args.root, "remote", "get-url", "github")
    subprocess.run(["git", "push", url, f"HEAD:refs/heads/{branch}"], cwd=args.root, check=True)
    print(f"pushed {branch} to {url}")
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
