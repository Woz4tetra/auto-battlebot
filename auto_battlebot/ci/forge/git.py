"""Git commands the forge CLI runs in the checkout."""

from __future__ import annotations

import subprocess
from pathlib import Path

from auto_battlebot.ci.forge.api import ForgeError


def head_sha(root: Path) -> str:
    return git_out(root, "rev-parse", "HEAD")


def git_out(root: Path, *args: str) -> str:
    return subprocess.run(
        ["git", *args], cwd=root, check=True, capture_output=True, text=True
    ).stdout.strip()


def current_branch(root: Path) -> str:
    branch = git_out(root, "rev-parse", "--abbrev-ref", "HEAD")
    if branch == "HEAD":
        raise ForgeError("HEAD is detached; pass --head")
    return branch
