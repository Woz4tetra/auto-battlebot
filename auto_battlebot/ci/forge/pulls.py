"""Pull requests and numbered branches: create, view, reply, and start a branch from an issue."""

from __future__ import annotations

import argparse
import re
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from auto_battlebot.ci.forge.api import Client, ForgeError, PullRequest, ReviewComment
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
