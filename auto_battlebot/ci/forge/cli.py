"""Read Forgejo CI runs and logs, open and read PRs and issues, start numbered branches."""

from __future__ import annotations

import argparse
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

from auto_battlebot.ci import status
from auto_battlebot.ci.field import UNREACHABLE_HINT
from auto_battlebot.ci.forge.api import Client, ForgeError, ForgeUnreachableError
from auto_battlebot.ci.forge.issues import (
    cmd_issue_close,
    cmd_issue_comment,
    cmd_issue_create,
    cmd_issue_edit,
    cmd_issue_list,
    cmd_issue_reopen,
    cmd_issue_view,
)
from auto_battlebot.ci.forge.prune import cmd_branch_prune
from auto_battlebot.ci.forge.pulls import (
    cmd_branch_new,
    cmd_branch_promote,
    cmd_branch_push_github,
    cmd_pr_close,
    cmd_pr_create,
    cmd_pr_edit,
    cmd_pr_list,
    cmd_pr_reply,
    cmd_pr_view,
)
from auto_battlebot.ci.forge.runs import cmd_list, cmd_view
from auto_battlebot.ci.status import load_error, load_forge


def parser() -> argparse.ArgumentParser:
    top = argparse.ArgumentParser(prog="forge", description=__doc__)
    top.add_argument("-R", "--repo", help="owner/repo, default: the current checkout's origin")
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
    create.add_argument("-B", "--base", help="Default: the repo's default branch")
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

    edit = pr.add_parser("edit", help="Change a PR's title or body")
    edit.add_argument("number", nargs="?", type=int, help="Default: current branch's open PR")
    edit.add_argument("-t", "--title")
    body = edit.add_mutually_exclusive_group()
    body.add_argument("-b", "--body")
    body.add_argument("-F", "--body-file", type=Path, help="Read the body from this file")
    edit.add_argument("--root", type=Path, default=Path.cwd(), help=argparse.SUPPRESS)
    edit.set_defaults(handler=cmd_pr_edit)

    close = pr.add_parser("close", help="Close a PR without merging it")
    close.add_argument("number", nargs="?", type=int, help="Default: current branch's open PR")
    close.add_argument("-c", "--comment", help="Comment first, prefixed with 'Claude: '")
    close.add_argument("--root", type=Path, default=Path.cwd(), help=argparse.SUPPRESS)
    close.set_defaults(handler=cmd_pr_close)

    reply = pr.add_parser("reply", help="Reply to a review comment, prefixed with 'Claude: '")
    reply.add_argument("comment", type=int, help="Review comment ID from pr view --comments")
    reply.add_argument("body")
    reply.add_argument("-p", "--pr", type=int, help="Default: the current branch's open PR")
    reply.add_argument("--root", type=Path, default=Path.cwd(), help=argparse.SUPPRESS)
    reply.set_defaults(handler=cmd_pr_reply)

    add_issue_commands(groups)

    branch = groups.add_parser("branch", help="Branches").add_subparsers(dest="cmd", required=True)
    new = branch.add_parser(
        "new",
        help="Open an issue or take --issue N, then branch <prefix>/<N>-<slug> off default",
    )
    new.add_argument("slug", help="Short descriptor, e.g. adds-a-feature")
    new.add_argument("--problem", help="One sentence: the problem the branch solves")
    new.add_argument(
        "--criterion",
        action="append",
        help="One acceptance criterion; repeat for each",
    )
    new.add_argument(
        "--issue",
        type=int,
        help="Branch for this open issue instead of opening one; takes no --problem or --criterion",
    )
    new.add_argument("-w", "--worktree", type=Path, help="Add a worktree here instead of switching")
    new.add_argument(
        "--field",
        action="store_true",
        help="Forgejo is down: branch field/<slug> with no issue and no fetch",
    )
    new.add_argument("--root", type=Path, default=Path.cwd(), help=argparse.SUPPRESS)
    new.set_defaults(handler=cmd_branch_new)

    promote = branch.add_parser(
        "promote", help="Open the issue for a field/ branch and rename it to its number"
    )
    promote.add_argument("branch", nargs="?", help="Default: the current branch")
    promote.add_argument("--problem", help="Default: the ticket branch new --field stored")
    promote.add_argument("--criterion", action="append")
    promote.add_argument("--root", type=Path, default=Path.cwd(), help=argparse.SUPPRESS)
    promote.set_defaults(handler=cmd_branch_promote)

    push_github = branch.add_parser(
        "push-github", help="Push the current field/ branch straight to the GitHub mirror"
    )
    push_github.add_argument("--root", type=Path, default=Path.cwd(), help=argparse.SUPPRESS)
    push_github.set_defaults(handler=cmd_branch_push_github)

    prune = branch.add_parser(
        "prune", help="List, or with --yes remove, local branches and worktrees of merged PRs"
    )
    prune.add_argument("--yes", action="store_true", help="Remove them; default: only list")
    prune.add_argument(
        "--pages", type=int, default=10, help="Closed-PR pages of 50 to search, newest first"
    )
    prune.add_argument("--root", type=Path, default=Path.cwd(), help=argparse.SUPPRESS)
    prune.set_defaults(handler=cmd_branch_prune)

    commit = groups.add_parser("status", help="A commit's CI status", description=status.__doc__)
    status.add_arguments(commit)
    return top


def add_body_args(command: argparse.ArgumentParser, positional: bool = False) -> None:
    body = command.add_mutually_exclusive_group()
    if positional:
        body.add_argument("body", nargs="?")
    else:
        body.add_argument("-b", "--body")
    body.add_argument("-F", "--body-file", type=Path, help="Read the body from this file")


def add_issue_commands(groups: argparse._SubParsersAction[argparse.ArgumentParser]) -> None:
    issue = groups.add_parser("issue", help="Issues").add_subparsers(dest="cmd", required=True)

    listing = issue.add_parser("list", help="List issues, newest first")
    listing.add_argument("-s", "--state", choices=("open", "closed", "all"), default="open")
    listing.add_argument("-L", "--limit", type=int, default=20)
    listing.add_argument("-l", "--label", action="append", help="Label name; repeat for each")
    listing.add_argument("-S", "--search", help="Keyword search over titles and bodies")
    listing.set_defaults(handler=cmd_issue_list)

    view = issue.add_parser("view", help="Show an issue")
    view.add_argument("number", type=int)
    view.add_argument("-c", "--comments", action="store_true", help="Also print comments")
    view.set_defaults(handler=cmd_issue_view)

    create = issue.add_parser("create", help="Open an issue with no branch")
    create.add_argument("-t", "--title", required=True)
    add_body_args(create)
    create.set_defaults(handler=cmd_issue_create)

    edit = issue.add_parser("edit", help="Change an issue's title or body")
    edit.add_argument("number", type=int)
    edit.add_argument("-t", "--title")
    add_body_args(edit)
    edit.set_defaults(handler=cmd_issue_edit)

    for name, handler in (("close", cmd_issue_close), ("reopen", cmd_issue_reopen)):
        state = issue.add_parser(name, help=f"{name.capitalize()} an issue")
        state.add_argument("number", type=int)
        state.add_argument("-c", "--comment", help="Comment first, prefixed with 'Claude: '")
        state.set_defaults(handler=handler)

    comment = issue.add_parser("comment", help="Comment on an issue, prefixed with 'Claude: '")
    comment.add_argument("number", type=int)
    add_body_args(comment, positional=True)
    comment.set_defaults(handler=cmd_issue_comment)


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    if args.group == "status":
        return status.report(args, args.repo)
    try:
        forge = load_forge(getattr(args, "root", Path.cwd()), args.repo)
    except (OSError, KeyError, ValueError) as error:
        print(load_error(error), file=sys.stderr)
        return 2
    try:
        code: int = args.handler(Client(forge, args.timeout), args, datetime.now(timezone.utc))
        return code
    except ForgeUnreachableError as error:
        print(f"forge: {error}\n{UNREACHABLE_HINT}", file=sys.stderr)
        return 3
    except (ForgeError, ValueError, OSError, subprocess.CalledProcessError) as error:
        print(f"forge: {error}", file=sys.stderr)
        return 2
