"""Tests for auto_battlebot.ci.github_sync with two local bare repos as the forges."""

from __future__ import annotations

import hashlib
import hmac
import http.client
import subprocess
import threading
from dataclasses import dataclass
from pathlib import Path

import pytest

from auto_battlebot.ci import github_sync


@dataclass
class Forges:
    settings: github_sync.Settings
    work: Path
    forgejo: Path
    github: Path

    def commit(self, branch: str, name: str) -> str:
        run(self.work, "checkout", "-q", "-B", branch)
        (self.work / name).write_text(name)
        run(self.work, "add", name)
        run(self.work, "commit", "-q", "-m", name)
        return run(self.work, "rev-parse", "HEAD").strip()

    def to_forgejo(self, *refs: str) -> None:
        run(self.work, "push", "-q", "-f", str(self.forgejo), *refs)

    def github_heads(self) -> dict[str, str]:
        return github_sync.parse_refs(run(self.github, "ls-remote", "--heads", ".")).heads


def run(cwd: Path, *args: str) -> str:
    return subprocess.run(
        ["git", "-c", "user.name=t", "-c", "user.email=t@t", *args],
        cwd=cwd,
        check=True,
        capture_output=True,
        text=True,
    ).stdout


@pytest.fixture
def forges(tmp_path: Path) -> Forges:
    forgejo = tmp_path / "forge/beb/auto-battlebot.git"
    github = tmp_path / "github.git"
    for bare in (forgejo, github):
        bare.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(["git", "init", "-q", "--bare", "-b", "main", str(bare)], check=True)
    work = tmp_path / "work"
    subprocess.run(["git", "init", "-q", "-b", "main", str(work)], check=True)
    settings = github_sync.Settings(
        forgejo_url=str(tmp_path / "forge"),
        forgejo_repo="beb/auto-battlebot",
        forgejo_token="token",
        github_remote=str(github),
        webhook_secret="secret",
        repo_dir=tmp_path / "data/repo.git",
        state_file=tmp_path / "data/sync_state.json",
    )
    return Forges(settings, work, forgejo, github)


def test_branches_and_tags_reach_github_and_ci_branches_do_not(forges: Forges) -> None:
    main = forges.commit("main", "a")
    run(forges.work, "tag", "v1")
    feature = forges.commit("agent/x", "b")
    forges.commit("ci/baselines", "c")
    forges.to_forgejo("main", "agent/x", "ci/baselines", "v1")

    lines = github_sync.reconcile(forges.settings)

    assert forges.github_heads() == {"main": main, "agent/x": feature}
    assert "v1" in run(forges.github, "tag")
    assert not any("ci/" in line for line in lines)
    assert github_sync.reconcile(forges.settings) == []


def test_a_rebased_branch_is_force_pushed(forges: Forges) -> None:
    forges.commit("main", "a")
    forges.commit("agent/x", "b")
    forges.to_forgejo("main", "agent/x")
    github_sync.reconcile(forges.settings)
    run(forges.work, "checkout", "-q", "main")
    rebased = forges.commit("agent/x", "c")
    forges.to_forgejo("agent/x")

    github_sync.reconcile(forges.settings)

    assert forges.github_heads()["agent/x"] == rebased


def test_a_diverged_github_main_is_never_overwritten(forges: Forges) -> None:
    base = forges.commit("main", "a")
    forges.to_forgejo("main")
    github_sync.reconcile(forges.settings)
    stray = forges.commit("main", "github-only")
    run(forges.work, "push", "-q", str(forges.github), "main")
    run(forges.work, "reset", "-q", "--hard", base)
    forges.commit("main", "forgejo-only")
    forges.to_forgejo("main")

    lines = github_sync.reconcile(forges.settings)

    assert forges.github_heads()["main"] == stray
    assert any(line.startswith("error main") for line in lines)


def test_a_branch_deleted_on_forgejo_is_deleted_on_github(forges: Forges) -> None:
    forges.commit("main", "a")
    forges.commit("agent/x", "b")
    forges.to_forgejo("main", "agent/x")
    github_sync.reconcile(forges.settings)
    run(forges.work, "push", "-q", str(forges.forgejo), ":agent/x")

    assert github_sync.reconcile(forges.settings) == ["delete agent/x"]
    assert "agent/x" not in forges.github_heads()


def test_a_github_only_branch_is_left_alone(forges: Forges) -> None:
    forges.commit("main", "a")
    forges.to_forgejo("main")
    fork = forges.commit("fork-pr", "b")
    run(forges.work, "push", "-q", str(forges.github), "fork-pr")

    github_sync.reconcile(forges.settings)

    assert forges.github_heads()["fork-pr"] == fork


def post(port: int, body: bytes, signature: str | None, path: str = "/hook") -> int:
    connection = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    headers = {"X-Forgejo-Signature": signature} if signature else {}
    connection.request("POST", path, body=body, headers=headers)
    return connection.getresponse().status


def test_webhook_rings_the_doorbell_only_with_a_valid_signature(forges: Forges) -> None:
    forges.settings.port = 0
    doorbell = threading.Event()
    server = github_sync.make_server(forges.settings, doorbell)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    port = server.server_address[1]
    body = b'{"ref": "refs/heads/main"}'
    good = hmac.new(b"secret", body, hashlib.sha256).hexdigest()
    try:
        assert post(port, body, None) == 403
        assert post(port, body, "0" * 64) == 403
        assert post(port, body, good, "/other") == 404
        assert not doorbell.is_set()
        assert post(port, body, good) == 204
        assert doorbell.is_set()
    finally:
        server.shutdown()


def test_settings_from_env_uses_data_dir_defaults() -> None:
    settings = github_sync.Settings.from_env(
        {
            "FORGEJO_URL": "http://forgejo:3000/",
            "FORGEJO_REPO": "beb/auto-battlebot",
            "FORGEJO_TOKEN": "t",
            "GITHUB_REMOTE": "git@github.com:Woz4tetra/auto-battlebot.git",
            "WEBHOOK_SECRET": "s",
        }
    )
    assert settings.forgejo_git_url == "http://forgejo:3000/beb/auto-battlebot.git"
    assert settings.repo_dir == Path("/data/repo.git")
    assert settings.no_force == frozenset({"main"})
    env = github_sync.git_env(settings)
    assert env["GIT_CONFIG_KEY_0"] == "http.http://forgejo:3000/.extraHeader"
    assert "-i /run/secrets/github_deploy_key" in env["GIT_SSH_COMMAND"]


def test_tick_reports_an_unreachable_forgejo(
    forges: Forges, capsys: pytest.CaptureFixture[str]
) -> None:
    forges.settings.forgejo_url = str(forges.work / "missing")
    assert not github_sync.tick(forges.settings)
    assert "error reconcile" in capsys.readouterr().out
    forges.settings.forgejo_url = str(forges.forgejo.parent.parent)
    forges.commit("main", "a")
    forges.to_forgejo("main")
    assert github_sync.tick(forges.settings)
