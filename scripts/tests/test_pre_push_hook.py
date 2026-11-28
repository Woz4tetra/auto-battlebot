"""Tests for scripts/git-hooks/pre-push against a stub scripts/lint in a temp repo."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

from auto_battlebot.paths import REPO_ROOT

HOOK = REPO_ROOT / "scripts/git-hooks/pre-push"
ZERO = "0" * 40
SHA = "1" * 40


def make_repo(tmp_path: Path, lint_exit: int) -> Path:
    subprocess.run(["git", "init", "-q", str(tmp_path)], check=True)
    scripts = tmp_path / "scripts"
    (scripts / "git-hooks").mkdir(parents=True)
    shutil.copy2(HOOK, scripts / "git-hooks/pre-push")
    lint = scripts / "lint"
    lint.write_text(f'#!/bin/bash\necho "$@" > "$(dirname "$0")/lint_args"\nexit {lint_exit}\n')
    lint.chmod(0o755)
    return tmp_path


def push(repo: Path, stdin: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [str(repo / "scripts/git-hooks/pre-push"), "origin", "url"],
        cwd=repo,
        input=stdin,
        capture_output=True,
        text=True,
    )


def test_hook_is_executable() -> None:
    assert HOOK.stat().st_mode & 0o111


@pytest.mark.parametrize(("lint_exit", "hook_exit"), [(0, 0), (1, 1)])
def test_push_runs_dry_run_lint_and_takes_its_result(
    tmp_path: Path, lint_exit: int, hook_exit: int
) -> None:
    repo = make_repo(tmp_path, lint_exit)
    result = push(repo, f"refs/heads/a {SHA} refs/heads/a {ZERO}\n")
    assert result.returncode == hook_exit
    assert (repo / "scripts/lint_args").read_text().split() == ["--dry-run"]
    assert ("--no-verify" in result.stderr) == bool(hook_exit)


def test_deleting_a_branch_skips_lint(tmp_path: Path) -> None:
    repo = make_repo(tmp_path, 1)
    result = push(repo, f"(delete) {ZERO} refs/heads/a {SHA}\n")
    assert result.returncode == 0
    assert not (repo / "scripts/lint_args").exists()
