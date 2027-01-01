from __future__ import annotations

import json
import subprocess
import sys
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import pytest

from auto_battlebot.ci import status, wait_guard, wait_lock
from auto_battlebot.paths import REPO_ROOT

SHA_A = "a" * 40
SHA_B = "b" * 40


@dataclass(frozen=True)
class Trees:
    main: Path
    main_git: Path
    linked: Path
    linked_git: Path


def git(root: Path, *args: str) -> str:
    return subprocess.run(
        ["git", *args], cwd=root, check=True, capture_output=True, text=True
    ).stdout.strip()


@pytest.fixture
def trees(tmp_path: Path) -> Trees:
    main = tmp_path / "main"
    main.mkdir()
    git(main, "init", "-q", "-b", "main")
    git(
        main,
        "-c",
        "user.name=t",
        "-c",
        "user.email=t@t",
        "commit",
        "-q",
        "--allow-empty",
        "-m",
        "x",
    )
    linked = tmp_path / "linked"
    git(main, "worktree", "add", "-q", "--detach", str(linked))
    return Trees(
        main,
        Path(git(main, "rev-parse", "--absolute-git-dir")),
        linked,
        Path(git(linked, "rev-parse", "--absolute-git-dir")),
    )


def test_no_wait_means_no_lock(trees: Trees) -> None:
    assert wait_lock.running(trees.main_git) is None


def test_two_waits_in_one_worktree_hold_until_both_exit(trees: Trees) -> None:
    with wait_lock.hold(trees.main, SHA_A):
        with wait_lock.hold(trees.main, SHA_B):
            assert wait_lock.running(trees.main_git) == [SHA_A, SHA_B]
        assert wait_lock.running(trees.main_git) == [SHA_A]
    assert wait_lock.running(trees.main_git) is None
    assert list((trees.main_git / wait_lock.MARKER_DIR).iterdir()) == []


def test_a_wait_in_one_worktree_leaves_the_other_free(trees: Trees) -> None:
    with wait_lock.hold(trees.linked, SHA_A):
        assert wait_lock.running(trees.linked_git) == [SHA_A]
        assert wait_lock.running(trees.main_git) is None


def test_a_killed_watcher_does_not_block(trees: Trees) -> None:
    script = (
        "import sys, time\nfrom pathlib import Path\nfrom auto_battlebot.ci import wait_lock\n"
        f"with wait_lock.hold(Path({str(trees.main)!r}), {SHA_A!r}):\n"
        "    print('ready', flush=True)\n    time.sleep(60)\n"
    )
    watcher = subprocess.Popen(
        [sys.executable, "-c", script], cwd=REPO_ROOT, stdout=subprocess.PIPE, text=True
    )
    try:
        assert watcher.stdout is not None and watcher.stdout.readline().strip() == "ready"
        assert wait_lock.running(trees.main_git) == [SHA_A]
    finally:
        watcher.kill()
        watcher.wait()
    assert wait_lock.running(trees.main_git) is None
    assert list((trees.main_git / wait_lock.MARKER_DIR).iterdir()) == []


def test_status_run_holds_the_lock_only_while_waiting(
    trees: Trees, monkeypatch: pytest.MonkeyPatch
) -> None:
    seen: list[list[str] | None] = []

    def fake_wait(probe: Callable[[], status.Result]) -> status.Result:
        seen.append(wait_lock.running(trees.main_git))
        return status.Result(status.SUCCESS, [])

    monkeypatch.setattr(status, "wait", fake_wait)
    monkeypatch.setattr(status, "has_workflows", lambda root, sha: True)
    forge = status.Forge("http://127.0.0.1:9", "o/r", None)
    head = git(trees.main, "rev-parse", "HEAD")
    status.run("HEAD", trees.main, forge, 1.0, True)
    assert seen == [[head]]
    assert wait_lock.running(trees.main_git) is None


@pytest.mark.parametrize(
    ("command", "dirs"),
    [
        ("git commit -m x", ["."]),
        ("rtk git push origin b", ["."]),
        ("cd sub && git rebase origin/main", ["sub"]),
        ("git -C other reset --hard", ["other"]),
        ("cd /abs && git -C rel merge x", ["/abs/rel"]),
        ("git status && git diff && git log -3", []),
        ("git stash list", []),
        ("git stash push -m x", ["."]),
        ("echo git commit", []),
        ("scripts/forge pr create", []),
    ],
)
def test_git_write_dirs(command: str, dirs: list[str], tmp_path: Path) -> None:
    expected = [(tmp_path / d).resolve() for d in dirs]
    assert wait_guard.git_write_dirs(command, tmp_path) == expected


def run_hook(tool: str, tool_input: dict[str, str], cwd: Path) -> subprocess.CompletedProcess[str]:
    event = {"tool_name": tool, "tool_input": tool_input, "cwd": str(cwd)}
    return subprocess.run(
        [sys.executable, "-m", "auto_battlebot.ci.wait_guard"],
        cwd=REPO_ROOT,
        input=json.dumps(event),
        capture_output=True,
        text=True,
    )


def test_hook_blocks_only_the_worktree_that_waits(trees: Trees) -> None:
    with wait_lock.hold(trees.linked, SHA_A):
        edit = run_hook("Edit", {"file_path": str(trees.linked / "new" / "f.py")}, trees.main)
        assert edit.returncode == 2
        assert SHA_A[:10] in edit.stderr and "ci.status --wait" in edit.stderr
        assert (
            run_hook("Write", {"file_path": str(trees.main / "f.py")}, trees.linked).returncode == 0
        )
        assert run_hook("Bash", {"command": "git commit -m x"}, trees.linked).returncode == 2
        assert run_hook("Bash", {"command": "git status"}, trees.linked).returncode == 0
        moved = f"cd {trees.main} && git commit -m x"
        assert run_hook("Bash", {"command": moved}, trees.linked).returncode == 0
        aimed = f"git -C {trees.linked} push"
        assert run_hook("Bash", {"command": aimed}, trees.main).returncode == 2
    assert run_hook("Bash", {"command": "git commit -m x"}, trees.linked).returncode == 0


def test_hook_allows_edits_outside_a_repository(tmp_path: Path) -> None:
    assert run_hook("Write", {"file_path": str(tmp_path / "notes.md")}, tmp_path).returncode == 0
