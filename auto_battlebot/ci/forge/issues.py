"""Issues: list, view, create, edit, close, reopen, and comment."""

from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path

from auto_battlebot.ci.forge.api import Client, ForgeError, Issue, Query
from auto_battlebot.ci.forge.pulls import reply_body


def issue_line(issue: Issue) -> str:
    return "\t".join([f"#{issue.number}", issue.title, issue.state, ",".join(issue.labels)])


def text_arg(text: str | None, path: Path | None) -> str | None:
    return path.read_text() if path is not None else text


def cmd_issue_list(client: Client, args: argparse.Namespace, now: datetime) -> int:
    params: Query = {"state": args.state, "limit": args.limit, "q": args.search}
    if args.label:
        params["labels"] = ",".join(args.label)
    found = client.issues(params)
    print("\n".join(issue_line(issue) for issue in found[: args.limit]))
    return 0


def cmd_issue_view(client: Client, args: argparse.Namespace, now: datetime) -> int:
    issue = client.issue(args.number)
    lines = [f"#{issue.number} {issue.title} ({issue.state})", f"by {issue.user}"]
    if issue.labels:
        lines.append(f"labels {', '.join(issue.labels)}")
    lines.append(f"URL {issue.html_url}")
    if issue.body:
        lines += ["", issue.body]
    if args.comments:
        for comment in client.issue_comments(issue.number):
            lines += ["", f"--- {comment.user} ({comment.created_at})", comment.body]
    print("\n".join(lines))
    return 0


def cmd_issue_create(client: Client, args: argparse.Namespace, now: datetime) -> int:
    body = text_arg(args.body, args.body_file) or ""
    _, url = client.create_issue(args.title, body)
    print(url)
    return 0


def cmd_issue_edit(client: Client, args: argparse.Namespace, now: datetime) -> int:
    body = text_arg(args.body, args.body_file)
    if args.title is None and body is None:
        raise ForgeError("give --title, --body or --body-file")
    print(client.edit_issue(args.number, args.title, body, None).html_url)
    return 0


def set_state(client: Client, args: argparse.Namespace, state: str) -> int:
    if args.comment:
        client.create_issue_comment(args.number, reply_body(args.comment))
    issue = client.edit_issue(args.number, None, None, state)
    print(f"#{issue.number} {issue.state} {issue.html_url}")
    return 0


def cmd_issue_close(client: Client, args: argparse.Namespace, now: datetime) -> int:
    return set_state(client, args, "closed")


def cmd_issue_reopen(client: Client, args: argparse.Namespace, now: datetime) -> int:
    return set_state(client, args, "open")


def cmd_issue_comment(client: Client, args: argparse.Namespace, now: datetime) -> int:
    body = text_arg(args.body, args.body_file)
    if not body or not body.strip():
        raise ForgeError("give a comment body or --body-file")
    print(client.create_issue_comment(args.number, reply_body(body)))
    return 0
