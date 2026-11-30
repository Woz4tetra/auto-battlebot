from __future__ import annotations

import json
import subprocess
import sys

import pytest

from auto_battlebot.ci import branch_guard
from auto_battlebot.paths import REPO_ROOT


@pytest.mark.parametrize(
    ("command", "names"),
    [
        ("git checkout -b benw/t1-hello", ["benw/t1-hello"]),
        ("git switch -c exp origin/main", ["exp"]),
        ("git switch --create=exp", ["exp"]),
        ("git worktree add -q -b benw/x .claude/worktrees/x origin/main", ["benw/x"]),
        ("cd /repo && rtk proxy git -C /repo checkout -B tmp", ["tmp"]),
        ("git fetch -q && git branch scratch origin/main", ["scratch"]),
        ("git branch -m old new-name", ["new-name"]),
        ("FOO=1 timeout 30 git switch -c a; git checkout -b b", ["a", "b"]),
        ("git checkout main", []),
        ("git switch -", []),
        ("git branch -a --sort=-committerdate | head -40", []),
        ("git branch -D benw/old", []),
        ("git branch --show-current", []),
        ("git worktree add ../tree benw/7-x", []),
        ("git worktree list", []),
        ("echo git checkout -b nope", []),
        ("python - <<'EOF'\ngit checkout -b in-a-heredoc\nEOF\ngit status", []),
        ('git commit -m "run git checkout -b x first"', []),
    ],
)
def test_created_branches(command: str, names: list[str]) -> None:
    assert branch_guard.created_branches(command) == names


def test_field_branches_pass() -> None:
    assert branch_guard.blocked("git checkout -b field/hotfix") == []
    assert branch_guard.blocked("git checkout -b hotfix") == ["hotfix"]


def run_hook(command: str) -> subprocess.CompletedProcess[str]:
    event = {"tool_name": "Bash", "tool_input": {"command": command}}
    return subprocess.run(
        [sys.executable, "-m", "auto_battlebot.ci.branch_guard"],
        cwd=REPO_ROOT,
        input=json.dumps(event),
        capture_output=True,
        text=True,
    )


def test_hook_blocks_with_exit_2_and_names_forge() -> None:
    result = run_hook("git worktree add -b benw/t1 .claude/worktrees/t1 origin/main")
    assert result.returncode == 2
    assert "forge branch new" in result.stderr and "benw/t1" in result.stderr


def test_hook_allows_other_commands_and_unparseable_ones() -> None:
    assert run_hook("git status").returncode == 0
    assert run_hook("echo 'unclosed").returncode == 0
