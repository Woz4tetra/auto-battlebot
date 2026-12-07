"""Print a commit's Forgejo CI status: 0 success, 1 failure, 2 pending, 3 unknown, 4 unreachable."""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
import urllib.error
import urllib.request
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

from auto_battlebot.ci.field import GATEWAY_CODES, UNREACHABLE_HINT
from auto_battlebot.ci.wait_lock import hold
from auto_battlebot.compat import tomllib
from auto_battlebot.json_types import JsonValue, ParsedValue, as_dict, as_list

CONFIG_DIR = Path.home() / ".config" / "auto-battlebot"
CONFIG_FILE = CONFIG_DIR / "forgejo.toml"
TOKEN_FILE = CONFIG_DIR / "forgejo_token"
SUCCESS, FAILURE, PENDING, UNKNOWN, UNREACHABLE = 0, 1, 2, 3, 4
WAIT_POLL_S = 30.0
WAIT_LIMIT_S = 45 * 60.0
STATE_CODES = {"success": SUCCESS, "warning": SUCCESS, "failure": FAILURE, "error": FAILURE}


@dataclass
class Forge:
    """Where the Forgejo API is and how to authenticate to it."""

    url: str
    repo: str
    token: str | None
    branch_prefix: str = ""


@dataclass(frozen=True)
class CommitStatus:
    context: str
    status: str
    target_url: str

    @classmethod
    def from_api(cls, value: ParsedValue) -> CommitStatus:
        data = as_dict(value, "status")
        return cls(
            str(data.get("context")), str(data.get("status")), str(data.get("target_url") or "")
        )


@dataclass(frozen=True)
class Combined:
    state: str
    statuses: tuple[CommitStatus, ...]

    @classmethod
    def from_api(cls, value: ParsedValue) -> Combined:
        data = as_dict(value, "combined status")
        statuses = as_list(data.get("statuses") or [], "statuses")
        return cls(
            str(data.get("state", "pending")), tuple(CommitStatus.from_api(s) for s in statuses)
        )


@dataclass
class Result:
    code: int
    lines: list[str]


def load_forge(config: Path = CONFIG_FILE, token_file: Path = TOKEN_FILE) -> Forge:
    """The forge from `forgejo.toml` (`url`, `repo`, `branch_prefix`) and the token beside it."""
    data = tomllib.loads(config.read_text())
    token = token_file.read_text().strip() if token_file.exists() else None
    prefix = str(data.get("branch_prefix", "")).strip("/")
    return Forge(str(data["url"]).rstrip("/"), str(data["repo"]), token, prefix)


def forge_from_env() -> Forge:
    """The forge a workflow runs against, else the one in forgejo.toml."""
    server, repo, token = (
        os.environ.get("GITHUB_SERVER_URL"),
        os.environ.get("GITHUB_REPOSITORY"),
        os.environ.get("FORGEJO_TOKEN"),
    )
    if server and repo and token:
        return Forge(server.rstrip("/"), repo, token)
    return load_forge()


def git(root: Path, *args: str) -> str:
    return subprocess.run(
        ["git", *args], cwd=root, check=True, capture_output=True, text=True
    ).stdout.strip()


def fetch_combined(forge: Forge, sha: str, timeout: float) -> Combined | None:
    """The combined status, or None when Forgejo has no such commit."""
    request = urllib.request.Request(f"{forge.url}/api/v1/repos/{forge.repo}/commits/{sha}/status")
    if forge.token:
        request.add_header("Authorization", f"token {forge.token}")
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            payload: JsonValue = json.load(response)
            return Combined.from_api(payload)
    except urllib.error.HTTPError as error:
        if error.code in (404, 422):
            return None
        if error.code in GATEWAY_CODES:
            raise ConnectionError(f"HTTP {error.code}") from error
        raise


def classify(sha: str, payload: Combined | None) -> Result:
    short = sha[:10]
    if payload is None:
        return Result(PENDING, [f"{short}: not on Forgejo (pushed?)"])
    if not payload.statuses:
        return Result(PENDING, [f"{short}: no CI status yet"])
    state = payload.state
    lines = [f"{short}: {state}"]
    for status in payload.statuses:
        lines.append(f"  {status.context}: {status.status} {status.target_url}".rstrip())
    return Result(STATE_CODES.get(state, PENDING), lines)


def check(forge: Forge, sha: str, timeout: float) -> Result:
    try:
        return classify(sha, fetch_combined(forge, sha, timeout))
    except urllib.error.HTTPError as error:
        return Result(UNKNOWN, [f"Forgejo answered HTTP {error.code}"])
    except OSError as error:
        return Result(
            UNREACHABLE,
            [f"Forgejo unreachable: {getattr(error, 'reason', error)}", UNREACHABLE_HINT],
        )
    except ValueError as error:
        return Result(UNKNOWN, [f"Forgejo reply unreadable: {error}"])


def wait(
    probe: Callable[[], Result],
    poll_s: float = WAIT_POLL_S,
    limit_s: float = WAIT_LIMIT_S,
    sleep: Callable[[float], None] = time.sleep,
) -> Result:
    """Poll until the status settles or the limit passes."""
    waited = 0.0
    result = probe()
    while result.code == PENDING and waited < limit_s:
        sleep(poll_s)
        waited += poll_s
        result = probe()
    return result


def run(ref: str, root: Path, forge: Forge, timeout: float, wait_for_result: bool) -> Result:
    if git(root, "status", "--porcelain", "--untracked-files=no"):
        return Result(UNKNOWN, ["dirty tree: CI never saw these changes"])
    sha = git(root, "rev-parse", ref)
    if wait_for_result:
        with hold(root, sha):
            return wait(lambda: check(forge, sha, timeout))
    return check(forge, sha, timeout)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ref", nargs="?", default="HEAD")
    parser.add_argument("--wait", action="store_true", help="Poll every 30 s, up to 45 min")
    parser.add_argument("--timeout", type=float, default=10.0, help="HTTP timeout in seconds")
    parser.add_argument("--root", type=Path, default=Path.cwd())
    args = parser.parse_args(argv)
    try:
        forge = load_forge()
    except (OSError, KeyError, ValueError) as error:
        print(f"Forgejo not configured ({CONFIG_FILE}): {error}")
        return UNKNOWN
    try:
        result = run(args.ref, args.root, forge, args.timeout, args.wait)
    except subprocess.CalledProcessError as error:
        print(f"git failed: {error.stderr.strip() if error.stderr else error}")
        return UNKNOWN
    print("\n".join(result.lines))
    return result.code


if __name__ == "__main__":
    sys.exit(main())
