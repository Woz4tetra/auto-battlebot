"""Mirror Forgejo branches and tags to GitHub, skipping the runner's own branch prefix."""

from __future__ import annotations

import base64
import hashlib
import hmac
import json
import os
import subprocess
import sys
import threading
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HEADS = "refs/heads/"
TAGS = "refs/tags/"
MIRROR = "refs/forgejo/"
SIGNATURE_HEADERS = ("X-Forgejo-Signature", "X-Gitea-Signature")


@dataclass
class Settings:
    forgejo_url: str
    forgejo_repo: str
    forgejo_token: str
    github_remote: str
    webhook_secret: str
    repo_dir: Path
    state_file: Path
    skip_prefix: str = "ci/"
    no_force: frozenset[str] = frozenset({"main"})
    deploy_key: Path | None = None
    known_hosts: Path | None = None
    port: int = 8080
    interval_s: float = 600.0
    retry_s: float = 30.0

    @classmethod
    def from_env(cls, env: dict[str, str]) -> Settings:
        data = Path(env.get("DATA_DIR", "/data"))
        key = env.get("DEPLOY_KEY", "/run/secrets/github_deploy_key")
        return cls(
            forgejo_url=env["FORGEJO_URL"].rstrip("/"),
            forgejo_repo=env["FORGEJO_REPO"],
            forgejo_token=env["FORGEJO_TOKEN"],
            github_remote=env["GITHUB_REMOTE"],
            webhook_secret=env["WEBHOOK_SECRET"],
            repo_dir=data / "repo.git",
            state_file=Path(env.get("STATE_FILE", str(data / "sync_state.json"))),
            skip_prefix=env.get("SKIP_PREFIX", "ci/"),
            no_force=frozenset(env.get("NO_FORCE_BRANCHES", "main").split()),
            deploy_key=Path(key) if key else None,
            known_hosts=data / "known_hosts",
            port=int(env.get("PORT", "8080")),
            interval_s=float(env.get("INTERVAL_S", "600")),
            retry_s=float(env.get("RETRY_S", "30")),
        )

    @property
    def forgejo_git_url(self) -> str:
        return f"{self.forgejo_url}/{self.forgejo_repo}.git"


@dataclass
class Remote:
    heads: dict[str, str] = field(default_factory=dict)
    tags: dict[str, str] = field(default_factory=dict)


class GitError(Exception):
    """A git command that exited non-zero."""


def git_env(settings: Settings) -> dict[str, str]:
    env = dict(os.environ, GIT_TERMINAL_PROMPT="0")
    basic = base64.b64encode(f"github-sync:{settings.forgejo_token}".encode()).decode()
    env.update(
        GIT_CONFIG_COUNT="1",
        GIT_CONFIG_KEY_0=f"http.{settings.forgejo_url}/.extraHeader",
        GIT_CONFIG_VALUE_0=f"Authorization: Basic {basic}",
    )
    if settings.deploy_key is not None:
        ssh = ["ssh", "-i", str(settings.deploy_key), "-o", "IdentitiesOnly=yes"]
        ssh += ["-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=accept-new"]
        if settings.known_hosts is not None:
            ssh += ["-o", f"UserKnownHostsFile={settings.known_hosts}"]
        env["GIT_SSH_COMMAND"] = " ".join(ssh)
    return env


def git(settings: Settings, *args: str) -> str:
    result = subprocess.run(
        ["git", "--git-dir", str(settings.repo_dir), *args],
        env=git_env(settings),
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        raise GitError(f"git {args[0]}: {result.stderr.strip()}")
    return result.stdout


def parse_refs(lines: str, heads: str = HEADS, tags: str = TAGS) -> Remote:
    remote = Remote()
    for line in lines.splitlines():
        sha, ref = line.split(maxsplit=1)
        if ref.endswith("^{}"):
            continue
        if ref.startswith(heads):
            remote.heads[ref[len(heads) :]] = sha
        elif ref.startswith(tags):
            remote.tags[ref[len(tags) :]] = sha
    return remote


def fetch_forgejo(settings: Settings) -> Remote:
    if not settings.repo_dir.exists():
        subprocess.run(["git", "init", "-q", "--bare", str(settings.repo_dir)], check=True)
    git(
        settings,
        "fetch",
        "--quiet",
        "--prune",
        "--no-tags",
        settings.forgejo_git_url,
        f"+{HEADS}*:{MIRROR}heads/*",
        f"+{TAGS}*:{MIRROR}tags/*",
    )
    refs = git(settings, "for-each-ref", "--format=%(objectname) %(refname)", MIRROR)
    return parse_refs(refs, f"{MIRROR}heads/", f"{MIRROR}tags/")


def list_github(settings: Settings) -> Remote:
    return parse_refs(git(settings, "ls-remote", "--heads", "--tags", settings.github_remote))


def read_state(settings: Settings) -> dict[str, str]:
    try:
        value = json.loads(settings.state_file.read_text())
    except (OSError, json.JSONDecodeError):
        return {}
    return {str(k): str(v) for k, v in value.get("pushed", {}).items()}


def write_state(settings: Settings, pushed: dict[str, str]) -> None:
    settings.state_file.parent.mkdir(parents=True, exist_ok=True)
    tmp = settings.state_file.with_suffix(".tmp")
    tmp.write_text(json.dumps({"pushed": dict(sorted(pushed.items()))}, indent=1) + "\n")
    tmp.replace(settings.state_file)


def push(settings: Settings, *args: str) -> None:
    git(settings, "push", "--quiet", "--porcelain", settings.github_remote, *args)


def push_branch(settings: Settings, branch: str, github_sha: str | None) -> None:
    target = f"{MIRROR}heads/{branch}:{HEADS}{branch}"
    if branch in settings.no_force:
        push(settings, target)
    else:
        push(settings, f"--force-with-lease={HEADS}{branch}:{github_sha or ''}", target)


def sync_heads(
    settings: Settings, forgejo: Remote, github: Remote, pushed: dict[str, str]
) -> list[str]:
    lines = []
    for branch, sha in sorted(forgejo.heads.items()):
        if branch.startswith(settings.skip_prefix):
            continue
        github_sha = github.heads.get(branch)
        if github_sha == sha:
            pushed[branch] = sha
            continue
        try:
            push_branch(settings, branch, github_sha)
        except GitError as error:
            lines.append(f"error {branch}: {error}")
            continue
        pushed[branch] = sha
        write_state(settings, pushed)
        lines.append(f"{branch} {(github_sha or 'new')[:12]} -> {sha[:12]}")
    return lines


def delete_gone(
    settings: Settings, forgejo: Remote, github: Remote, pushed: dict[str, str]
) -> list[str]:
    lines = []
    for branch, last in sorted(pushed.items()):
        if branch in forgejo.heads and not branch.startswith(settings.skip_prefix):
            continue
        github_sha = github.heads.get(branch)
        if github_sha is not None and github_sha != last:
            lines.append(f"error {branch}: GitHub moved to {github_sha[:12]}, not deleting")
            continue
        if github_sha is not None:
            try:
                push(settings, f"--force-with-lease={HEADS}{branch}:{last}", f":{HEADS}{branch}")
            except GitError as error:
                lines.append(f"error {branch}: {error}")
                continue
            lines.append(f"delete {branch}")
        del pushed[branch]
        write_state(settings, pushed)
    return lines


def sync_tags(settings: Settings, forgejo: Remote, github: Remote) -> list[str]:
    lines = []
    for tag, sha in sorted(forgejo.tags.items()):
        if tag in github.tags:
            continue
        try:
            push(settings, f"{MIRROR}tags/{tag}:{TAGS}{tag}")
        except GitError as error:
            lines.append(f"error tag {tag}: {error}")
            continue
        lines.append(f"tag {tag} -> {sha[:12]}")
    return lines


def reconcile(settings: Settings) -> list[str]:
    """Make GitHub match Forgejo once; returns one line per action or error."""
    forgejo = fetch_forgejo(settings)
    github = list_github(settings)
    pushed = read_state(settings)
    lines = sync_heads(settings, forgejo, github, pushed)
    lines += delete_gone(settings, forgejo, github, pushed)
    lines += sync_tags(settings, forgejo, github)
    write_state(settings, pushed)
    return lines


def signature_ok(secret: str, body: bytes, signature: str | None) -> bool:
    if not secret or not signature:
        return False
    expected = hmac.new(secret.encode(), body, hashlib.sha256).hexdigest()
    return hmac.compare_digest(expected, signature.strip().removeprefix("sha256="))


def make_server(settings: Settings, doorbell: threading.Event) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            self.send_response(200 if self.path == "/healthz" else 404)
            self.end_headers()

        def do_POST(self) -> None:
            body = self.rfile.read(int(self.headers.get("Content-Length") or 0))
            signature = next(
                (self.headers[h] for h in SIGNATURE_HEADERS if self.headers.get(h)), None
            )
            if self.path != "/hook":
                self.send_response(404)
            elif not signature_ok(settings.webhook_secret, body, signature):
                self.send_response(403)
            else:
                doorbell.set()
                self.send_response(204)
            self.end_headers()

        def log_message(self, format: str, *args: str | int) -> None:
            return

    return ThreadingHTTPServer(("", settings.port), Handler)


def tick(settings: Settings) -> bool:
    """Run one reconcile and print its lines; False when it could not run."""
    try:
        for line in reconcile(settings):
            print(line, flush=True)
    except (GitError, OSError, subprocess.CalledProcessError) as error:
        print(f"error reconcile: {error}", flush=True)
        return False
    return True


def run_forever(settings: Settings, doorbell: threading.Event) -> None:
    wait = 0.0
    while True:
        doorbell.wait(wait)
        doorbell.clear()
        wait = settings.interval_s if tick(settings) else settings.retry_s


def main() -> int:
    settings = Settings.from_env(dict(os.environ))
    print(f"mirroring {settings.forgejo_repo} to {settings.github_remote}", flush=True)
    doorbell = threading.Event()
    threading.Thread(target=run_forever, args=(settings, doorbell), daemon=True).start()
    make_server(settings, doorbell).serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
