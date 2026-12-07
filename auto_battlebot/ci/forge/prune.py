"""Remove local branches, and their worktrees, whose Forgejo PR is merged."""

from __future__ import annotations

import argparse
import subprocess
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from auto_battlebot.ci.forge.api import Client, ForgeUnreachableError, PullRequest
from auto_battlebot.ci.forge.git import git_out

PAGE_SIZE = 50


@dataclass(frozen=True)
class Worktree:
    path: Path
    branch: str | None
    locked: bool


@dataclass(frozen=True)
class Candidate:
    branch: str
    pr: PullRequest
    worktree: Worktree | None
    skip: str | None

    def line(self) -> str:
        where = str(self.worktree.path) if self.worktree else "-"
        action = f"skip: {self.skip}" if self.skip else "remove"
        return "\t".join([self.branch, f"#{self.pr.number}", where, action])


def parse_worktrees(porcelain: str) -> list[Worktree]:
    """`git worktree list --porcelain`, main checkout first."""
    trees: list[Worktree] = []
    for block in porcelain.strip().split("\n\n"):
        fields: dict[str, str] = {}
        for line in block.splitlines():
            key, _, value = line.partition(" ")
            if key:
                fields[key] = value
        if "worktree" not in fields:
            continue
        ref = fields.get("branch")
        branch = ref.removeprefix("refs/heads/") if ref else None
        trees.append(Worktree(Path(fields["worktree"]), branch, "locked" in fields))
    return trees


def merged_pulls(client: Client, max_pages: int) -> dict[str, PullRequest]:
    """Newest merged PR per head branch."""
    merged: dict[str, PullRequest] = {}
    for page in range(1, max_pages + 1):
        found = client.pulls("closed", PAGE_SIZE, page)
        for pr in found:
            if pr.merged and pr.head_branch not in merged:
                merged[pr.head_branch] = pr
        if len(found) < PAGE_SIZE:
            break
    return merged


def open_heads(client: Client, max_pages: int) -> set[str]:
    heads: set[str] = set()
    for page in range(1, max_pages + 1):
        found = client.pulls("open", PAGE_SIZE, page)
        heads.update(pr.head_branch for pr in found)
        if len(found) < PAGE_SIZE:
            break
    return heads


def local_branches(root: Path) -> dict[str, str]:
    listing = git_out(root, "for-each-ref", "--format=%(refname:short) %(objectname)", "refs/heads")
    branches: dict[str, str] = {}
    for line in listing.splitlines():
        name, _, sha = line.partition(" ")
        if name:
            branches[name] = sha
    return branches


def is_ancestor(root: Path, commit: str, of: str) -> bool:
    result = subprocess.run(
        ["git", "merge-base", "--is-ancestor", commit, of],
        cwd=root,
        capture_output=True,
        text=True,
    )
    return result.returncode == 0


def is_dirty(tree: Path) -> bool:
    return bool(git_out(tree, "status", "--porcelain"))


def skip_reason(
    root: Path, tip: str, pr: PullRequest, tree: Worktree | None, main: Path, here: Path
) -> str | None:
    if not is_ancestor(root, tip, pr.head_sha):
        return f"has commits not in PR #{pr.number}"
    if tree is None:
        return None
    if tree.path == main:
        return "checked out in the main checkout"
    if here == tree.path or tree.path in here.parents:
        return "current worktree"
    if tree.locked:
        return "worktree is locked"
    if not tree.path.exists():
        return None
    if is_dirty(tree.path):
        return "worktree has uncommitted changes"
    return None


def candidates(client: Client, root: Path, max_pages: int) -> list[Candidate]:
    merged = merged_pulls(client, max_pages)
    still_open = open_heads(client, max_pages)
    trees = parse_worktrees(git_out(root, "worktree", "list", "--porcelain"))
    main = trees[0].path
    by_branch = {tree.branch: tree for tree in trees if tree.branch}
    here = Path(git_out(root, "rev-parse", "--show-toplevel")).resolve()
    found: list[Candidate] = []
    for branch, tip in sorted(local_branches(root).items()):
        pr = merged.get(branch)
        if pr is None or branch in still_open:
            continue
        tree = by_branch.get(branch)
        found.append(Candidate(branch, pr, tree, skip_reason(root, tip, pr, tree, main, here)))
    return found


def fetch_prune(root: Path) -> None:
    try:
        git_out(root, "fetch", "--prune", "origin")
    except subprocess.CalledProcessError as error:
        raise ForgeUnreachableError(
            f"git fetch --prune origin failed: {error.stderr.strip()}"
        ) from error


def remove(root: Path, candidate: Candidate) -> None:
    tree = candidate.worktree
    if tree is not None:
        if tree.path.exists():
            git_out(root, "worktree", "remove", str(tree.path))
        else:
            git_out(root, "worktree", "prune")
    git_out(root, "branch", "-D", candidate.branch)


def cmd_branch_prune(client: Client, args: argparse.Namespace, now: datetime) -> int:
    root: Path = args.root
    fetch_prune(root)
    found = candidates(client, root, args.pages)
    if not found:
        print("No local branches with a merged PR.")
        return 0
    for candidate in found:
        print(candidate.line())
    ready = [c for c in found if c.skip is None]
    if not args.yes:
        print(f"{len(ready)} to remove. Run again with --yes to remove them.")
        return 0
    for candidate in ready:
        remove(root, candidate)
        print(f"removed {candidate.branch}")
    return 0
