"""Claude Code PreToolUse hook: block edits and git writes in a worktree whose CI wait runs."""

from __future__ import annotations

import json
import sys
from pathlib import Path

from auto_battlebot.ci.branch_guard import git_invocation, segments
from auto_battlebot.ci.wait_lock import git_dir, running
from auto_battlebot.json_types import ParsedTable, as_dict, as_str

EDIT_TOOLS = {"Write", "Edit", "MultiEdit", "NotebookEdit"}
GIT_WRITES = {
    "am",
    "checkout",
    "cherry-pick",
    "commit",
    "merge",
    "pull",
    "push",
    "rebase",
    "reset",
    "restore",
    "revert",
    "stash",
    "switch",
}
STASH_READS = {"list", "show"}
MESSAGE = (
    "Blocked: `ci.status --wait` is still polling CI for {shas} in {directory}. Answer "
    "questions and read code until it exits, then make this change. The wait ends on its own "
    "within 45 min; stopping it lifts the block."
)


def resolve(base: Path, value: str) -> Path:
    return (base / Path(value).expanduser()).resolve()


def is_git_write(args: list[str]) -> bool:
    if not args or args[0] not in GIT_WRITES:
        return False
    return not (args[0] == "stash" and args[1:2] and args[1] in STASH_READS)


def git_write_dirs(command: str, cwd: Path) -> list[Path]:
    """The directory each git call in `command` that changes the tree or a branch runs in."""
    here = cwd
    dirs: list[Path] = []
    for words in segments(command):
        if words[0] in {"cd", "pushd"} and len(words) > 1:
            here = resolve(here, words[1])
            continue
        invocation = git_invocation(words)
        if invocation is None or not is_git_write(invocation[1]):
            continue
        target = here
        options = invocation[0]
        for flag, value in zip(options, options[1:]):
            if flag == "-C":
                target = resolve(target, value)
        dirs.append(target)
    return dirs


def targets(event: ParsedTable) -> list[Path]:
    """The paths the tool call would change."""
    tool = event.get("tool_name")
    tool_input = as_dict(event.get("tool_input", {}), "tool_input")
    cwd = Path(as_str(event.get("cwd") or str(Path.cwd()), "cwd"))
    if tool in EDIT_TOOLS:
        for key in ("file_path", "notebook_path"):
            value = tool_input.get(key)
            if isinstance(value, str) and value:
                return [resolve(cwd, value)]
        return []
    if tool == "Bash":
        return git_write_dirs(as_str(tool_input.get("command", ""), "command"), cwd)
    return []


def held(paths: list[Path]) -> dict[Path, list[str]]:
    """Each git dir among `paths` that a running CI wait holds, with the SHAs it polls."""
    out: dict[Path, list[str]] = {}
    for path in paths:
        directory = git_dir(path)
        if directory is None or directory in out:
            continue
        shas = running(directory)
        if shas is not None:
            out[directory] = shas
    return out


def main() -> int:
    event = as_dict(json.load(sys.stdin), "hook event")
    try:
        locks = held(targets(event))
    except ValueError:
        return 0
    if not locks:
        return 0
    for directory, shas in locks.items():
        named = ", ".join(sha[:10] for sha in shas) or "a commit"
        print(MESSAGE.format(shas=named, directory=directory), file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main())
