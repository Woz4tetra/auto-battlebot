"""Which Forgejo repo a checkout belongs to, read from its origin remote."""

from __future__ import annotations

import re
import subprocess
from pathlib import Path
from urllib.parse import urlsplit

SCP_REMOTE = re.compile(r"(?:[^@/:]+@)?(?P<host>[^/:]+):(?!//)(?P<path>.+)")


class NotOnForgejoError(ValueError):
    """The checkout has no origin on the configured Forgejo."""


def origin_url(root: Path) -> str:
    result = subprocess.run(
        ["git", "remote", "get-url", "origin"], cwd=root, capture_output=True, text=True
    )
    if result.returncode != 0:
        raise NotOnForgejoError(f"{root} has no origin remote; pass -R owner/repo")
    return result.stdout.strip()


def path_on_forgejo(remote: str, url: str, ssh_host: str) -> str | None:
    """The remote's path below the Forgejo root, or None when it is on another host."""
    web = urlsplit(url)
    ssh_hosts = {ssh_host, web.hostname}
    scp = SCP_REMOTE.fullmatch(remote)
    if scp is not None:
        return scp["path"] if scp["host"] in ssh_hosts else None
    parts = urlsplit(remote)
    if parts.scheme == "ssh":
        return parts.path if parts.hostname in ssh_hosts else None
    base = web.path.rstrip("/") + "/"
    if (
        parts.scheme in {"http", "https"}
        and parts.hostname == web.hostname
        and parts.path.startswith(base)
    ):
        return parts.path[len(base) :]
    return None


def repo_of(remote: str, url: str, ssh_host: str) -> str | None:
    """`owner/name` of a remote on the Forgejo at `url`, or None for any other remote."""
    path = path_on_forgejo(remote, url, ssh_host)
    if path is None:
        return None
    parts = path.strip("/").removesuffix(".git").split("/")
    return "/".join(parts) if len(parts) == 2 and all(parts) else None


def origin_repo(root: Path, url: str, ssh_host: str) -> str:
    remote = origin_url(root)
    repo = repo_of(remote, url, ssh_host)
    if repo is None:
        raise NotOnForgejoError(
            f"origin {remote} is not a repo on {url} (ssh host {ssh_host}); pass -R owner/repo"
        )
    return repo
