"""Tests for scripts/git-hooks/pre-push against a stub scripts/lint and forge in a temp repo."""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

from auto_battlebot.paths import REPO_ROOT

HOOK = REPO_ROOT / "scripts/git-hooks/pre-push"
ZERO = "0" * 40
SHA = "1" * 40


def make_repo(tmp_path: Path, lint_exit: int, forge_exit: int = 0) -> Path:
    subprocess.run(["git", "init", "-q", str(tmp_path)], check=True)
    scripts = tmp_path / "scripts"
    (scripts / "git-hooks").mkdir(parents=True)
    shutil.copy2(HOOK, scripts / "git-hooks/pre-push")
    lint = scripts / "lint"
    lint.write_text(f'#!/bin/bash\necho "$@" > "$(dirname "$0")/lint_args"\nexit {lint_exit}\n')
    lint.chmod(0o755)
    forge = tmp_path / "bin/forge"
    forge.parent.mkdir()
    forge.write_text(
        f'#!/bin/bash\n{{ echo "$@"; cat; }} > "$(dirname "$0")/forge_call"\nexit {forge_exit}\n'
    )
    forge.chmod(0o755)
    return tmp_path


def push(
    repo: Path, stdin: str, path: str = os.environ["PATH"]
) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [str(repo / "scripts/git-hooks/pre-push"), "origin", "url"],
        cwd=repo,
        env={**os.environ, "PATH": f"{repo / 'bin'}:{path}"},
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
    result = push(repo, f"refs/heads/a {SHA} refs/heads/benw/7-a {ZERO}\n")
    assert result.returncode == hook_exit
    assert (repo / "scripts/lint_args").read_text().split() == ["--dry-run", "--tidy-changed"]
    assert ("--no-verify" in result.stderr) == bool(hook_exit)


def test_deleting_a_branch_skips_lint(tmp_path: Path) -> None:
    repo = make_repo(tmp_path, 1)
    result = push(repo, f"(delete) {ZERO} refs/heads/a {SHA}\n")
    assert result.returncode == 0
    assert not (repo / "scripts/lint_args").exists()


def test_forge_checks_every_pushed_ref(tmp_path: Path) -> None:
    repo = make_repo(tmp_path, 0)
    refs = f"refs/heads/a {SHA} refs/heads/benw/7-a {ZERO}\n(delete) {ZERO} refs/heads/b {SHA}\n"
    assert push(repo, refs).returncode == 0
    assert (repo / "bin/forge_call").read_text() == f"pre-push origin url\n{refs}"


def test_a_branch_forge_refuses_never_reaches_lint(tmp_path: Path) -> None:
    repo = make_repo(tmp_path, 0, forge_exit=1)
    assert push(repo, f"refs/heads/x {SHA} refs/heads/main {ZERO}\n").returncode == 1
    assert not (repo / "scripts/lint_args").exists()


def test_without_forge_the_push_warns_and_still_lints(tmp_path: Path) -> None:
    repo = make_repo(tmp_path, 0)
    (repo / "bin/forge").unlink()
    result = push(repo, f"refs/heads/x {SHA} refs/heads/x {ZERO}\n", path="/usr/bin:/bin")
    assert result.returncode == 0 and "forge is not installed" in result.stderr
    assert (repo / "scripts/lint_args").exists()


def test_a_push_with_nothing_new_checks_nothing(tmp_path: Path) -> None:
    repo = make_repo(tmp_path, 1, forge_exit=1)
    assert push(repo, "").returncode == 0
    assert not (repo / "bin/forge_call").exists()
