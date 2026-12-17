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


def push(repo: Path, stdin: str, remote: str = "origin") -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [str(repo / "scripts/git-hooks/pre-push"), remote, "url"],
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
    result = push(repo, f"refs/heads/a {SHA} refs/heads/benw/7-a {ZERO}\n")
    assert result.returncode == hook_exit
    assert (repo / "scripts/lint_args").read_text().split() == ["--dry-run", "--tidy-changed"]
    assert ("--no-verify" in result.stderr) == bool(hook_exit)


def test_deleting_a_branch_skips_lint(tmp_path: Path) -> None:
    repo = make_repo(tmp_path, 1)
    result = push(repo, f"(delete) {ZERO} refs/heads/a {SHA}\n")
    assert result.returncode == 0
    assert not (repo / "scripts/lint_args").exists()


@pytest.mark.parametrize("branch", ["benw/7-a", "7-fix-it", "amro/12-playback-speed"])
def test_forgejo_takes_numbered_branches(tmp_path: Path, branch: str) -> None:
    repo = make_repo(tmp_path, 0)
    assert push(repo, f"refs/heads/x {SHA} refs/heads/{branch} {ZERO}\n").returncode == 0


@pytest.mark.parametrize("branch", ["main", "field/hotfix", "benw/fix-it", "benw/7-Fix_It"])
def test_forgejo_refuses_other_branches_before_lint(tmp_path: Path, branch: str) -> None:
    repo = make_repo(tmp_path, 0)
    result = push(repo, f"refs/heads/x {SHA} refs/heads/{branch} {ZERO}\n")
    assert result.returncode == 1
    assert branch in result.stderr and "branch new" in result.stderr
    assert not (repo / "scripts/lint_args").exists()


def test_forgejo_refuses_by_url_as_well_as_by_name(tmp_path: Path) -> None:
    repo = make_repo(tmp_path, 0)
    subprocess.run(["git", "remote", "add", "origin", "forgejo:beb/x.git"], cwd=repo, check=True)
    result = subprocess.run(
        [str(repo / "scripts/git-hooks/pre-push"), "forgejo:beb/x.git", "forgejo:beb/x.git"],
        cwd=repo,
        input=f"refs/heads/x {SHA} refs/heads/field/x {ZERO}\n",
        capture_output=True,
        text=True,
    )
    assert result.returncode == 1


def test_other_remotes_take_field_branches(tmp_path: Path) -> None:
    repo = make_repo(tmp_path, 0)
    result = push(repo, f"refs/heads/x {SHA} refs/heads/field/hotfix {ZERO}\n", remote="github")
    assert result.returncode == 0
    assert (repo / "scripts/lint_args").read_text().split() == ["--dry-run", "--tidy-changed"]


def test_deletes_and_tags_skip_the_name_check(tmp_path: Path) -> None:
    repo = make_repo(tmp_path, 0)
    stdin = f"(delete) {ZERO} refs/heads/old {SHA}\nrefs/tags/v1 {SHA} refs/tags/v1 {ZERO}\n"
    assert push(repo, stdin).returncode == 0
