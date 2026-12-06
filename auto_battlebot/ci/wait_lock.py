"""Per-worktree lock that `ci.status --wait` holds while it polls, so edits wait for CI."""

from __future__ import annotations

import fcntl
import subprocess
import uuid
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

LOCK_NAME = "ci-wait.lock"
MARKER_DIR = "ci-wait"


def git_dir(path: Path) -> Path | None:
    """The git dir of the worktree holding `path`, or None outside a repository."""
    start = path if path.is_dir() else path.parent
    while not start.exists():
        start = start.parent
    result = subprocess.run(
        ["git", "rev-parse", "--absolute-git-dir"], cwd=start, capture_output=True, text=True
    )
    if result.returncode != 0:
        return None
    return Path(result.stdout.strip())


@contextmanager
def hold(root: Path, sha: str) -> Iterator[None]:
    """Hold a shared lock on the worktree's CI wait lock, and name `sha` in it, for the body."""
    directory = git_dir(root.resolve())
    if directory is None:
        yield
        return
    with open(directory / LOCK_NAME, "a") as handle:
        fcntl.flock(handle, fcntl.LOCK_SH)
        markers = directory / MARKER_DIR
        markers.mkdir(exist_ok=True)
        marker = markers / f"{sha}.{uuid.uuid4().hex[:8]}"
        marker.touch()
        try:
            yield
        finally:
            marker.unlink(missing_ok=True)


def running(directory: Path) -> list[str] | None:
    """The SHAs the running waits in this git dir poll, or None when no wait holds the lock."""
    lock = directory / LOCK_NAME
    if not lock.exists():
        return None
    markers = directory / MARKER_DIR
    with open(lock, "a") as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return sorted({p.name.split(".")[0] for p in markers.glob("*")})
        for stale in markers.glob("*"):
            stale.unlink(missing_ok=True)
        return None
