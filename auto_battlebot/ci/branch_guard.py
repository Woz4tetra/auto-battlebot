"""Claude Code PreToolUse hook: block Bash commands that create a branch outside forge."""

from __future__ import annotations

import json
import re
import shlex
import sys
from collections.abc import Sequence

from auto_battlebot.ci.field import FIELD_PREFIX
from auto_battlebot.json_types import as_dict, as_str

HEREDOC = re.compile(r"<<-?\s*(['\"]?)(\w+)\1[^\n]*\n.*?\n[ \t]*\2[ \t]*(?=\n|$)", re.DOTALL)
SEPARATOR = re.compile(r"[;&|()<>]+")
WRAPPERS = {"rtk", "proxy", "command", "sudo", "env", "nice", "exec", "time"}
GIT_VALUE_OPTIONS = {"-C", "-c", "--git-dir", "--work-tree", "--namespace"}
BRANCH_QUERY_FLAGS = {
    "-d",
    "-D",
    "--delete",
    "-l",
    "--list",
    "-a",
    "--all",
    "-r",
    "--remotes",
    "-v",
    "-vv",
    "--verbose",
    "--show-current",
    "--contains",
    "--no-contains",
    "--merged",
    "--no-merged",
    "--points-at",
    "-u",
    "--set-upstream-to",
    "--unset-upstream",
    "--edit-description",
    "--sort",
    "--format",
    "--column",
    "--no-column",
}
BRANCH_RENAME_FLAGS = {"-m", "-M", "--move", "-c", "-C", "--copy"}
MESSAGE = (
    "Blocked: start branches with `scripts/forge branch new <slug> "
    '--problem "<sentence>" --criterion "<check>" [-w .claude/worktrees/<name>]`. '
    "It opens the Forgejo issue and numbers the branch. That covers experiment branches too. "
    f"If Forgejo is down, add --field; only {FIELD_PREFIX} branches may be made with plain git. "
    "Rename a branch to its number with `forge branch promote`."
)


def segments(command: str) -> list[list[str]]:
    """The shell command split into simple commands, heredoc bodies dropped."""
    text = HEREDOC.sub("", command).replace("\n", " ; ")
    lexer = shlex.shlex(text, posix=True, punctuation_chars=True)
    lexer.whitespace_split = True
    out: list[list[str]] = [[]]
    for token in lexer:
        if SEPARATOR.fullmatch(token):
            out.append([])
        else:
            out[-1].append(token)
    return [s for s in out if s]


def git_invocation(words: Sequence[str]) -> tuple[list[str], list[str]] | None:
    """A git call's global options and the words after them, or None when this is not one."""
    i = 0
    while i < len(words) and (words[i] in WRAPPERS or re.fullmatch(r"\w+=.*", words[i])):
        i += 1
    if i < len(words) and words[i] == "timeout":
        i += 2
    if i >= len(words) or words[i].rsplit("/", 1)[-1] != "git":
        return None
    i += 1
    start = i
    while i < len(words) and words[i].startswith("-"):
        i += 2 if words[i] in GIT_VALUE_OPTIONS else 1
    return list(words[start:i]), list(words[i:])


def git_args(words: Sequence[str]) -> list[str] | None:
    """The words after `git` and its global options, or None when this is not a git call."""
    invocation = git_invocation(words)
    return None if invocation is None else invocation[1]


def option_value(args: Sequence[str], short: set[str], long: set[str]) -> list[str]:
    names = []
    for i, arg in enumerate(args):
        if arg in short or arg in long:
            if i + 1 < len(args):
                names.append(args[i + 1])
        elif any(arg.startswith(f"{flag}=") for flag in long):
            names.append(arg.split("=", 1)[1])
    return names


def branch_command_names(args: Sequence[str]) -> list[str]:
    flags = [a for a in args if a.startswith("-")]
    positional = [a for a in args if not a.startswith("-")]
    if any(f.split("=", 1)[0] in BRANCH_QUERY_FLAGS for f in flags):
        return []
    if any(f in BRANCH_RENAME_FLAGS for f in flags):
        return positional[-1:]
    return positional[:1]


def created_branches(command: str) -> list[str]:
    """Every branch name the command creates or renames to with plain git."""
    names: list[str] = []
    for words in segments(command):
        args = git_args(words)
        if not args:
            continue
        sub, rest = args[0], args[1:]
        if sub == "checkout":
            names += option_value(rest, {"-b", "-B"}, {"--orphan"})
        elif sub == "switch":
            names += option_value(rest, {"-c", "-C"}, {"--create", "--force-create", "--orphan"})
        elif sub == "worktree" and rest[:1] == ["add"]:
            names += option_value(rest[1:], {"-b", "-B"}, set())
        elif sub == "branch":
            names += branch_command_names(rest)
    return names


def blocked(command: str) -> list[str]:
    return [name for name in created_branches(command) if not name.startswith(FIELD_PREFIX)]


def main() -> int:
    event = as_dict(json.load(sys.stdin), "hook event")
    tool_input = as_dict(event.get("tool_input", {}), "tool_input")
    try:
        names = blocked(as_str(tool_input.get("command", ""), "command"))
    except ValueError:
        return 0
    if not names:
        return 0
    print(f"{MESSAGE} Would have created: {', '.join(names)}", file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main())
