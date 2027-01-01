"""scripts/setup_git_remotes.sh points a clone at Forgejo and is safe to re-run."""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

from auto_battlebot.paths import REPO_ROOT

SCRIPT = REPO_ROOT / "scripts" / "setup_git_remotes.sh"
GITHUB = "git@github.com:Woz4tetra/auto-battlebot.git"


def clone(tmp_path: Path) -> Path:
    repo = tmp_path / "repo"
    (repo / "scripts").mkdir(parents=True)
    shutil.copy(SCRIPT, repo / "scripts" / SCRIPT.name)
    subprocess.run(["git", "init", "-q", str(repo)], check=True)
    subprocess.run(["git", "-C", str(repo), "remote", "add", "origin", GITHUB], check=True)
    return repo


def run(repo: Path, home: Path, *args: str) -> subprocess.CompletedProcess[str]:
    env = {**os.environ, "HOME": str(home)}
    return subprocess.run(
        [str(repo / "scripts" / SCRIPT.name), "--no-auth-check", *args],
        env=env,
        capture_output=True,
        text=True,
    )


def git(repo: Path, *args: str) -> str:
    return subprocess.run(
        ["git", "-C", str(repo), *args], capture_output=True, text=True, check=True
    ).stdout.strip()


def test_moves_origin_to_forgejo_and_keeps_github_fetch_only(tmp_path: Path) -> None:
    repo, home = clone(tmp_path), tmp_path / "home"
    result = run(repo, home, "--prefix", "benw/")
    assert git(repo, "remote", "get-url", "origin") == "forgejo:beb/auto-battlebot.git"
    assert git(repo, "remote", "get-url", "--push", "origin") == "forgejo:beb/auto-battlebot.git"
    assert git(repo, "remote", "get-url", "github") == GITHUB
    assert git(repo, "remote", "get-url", "--push", "github") == "DISABLED"
    assert git(repo, "config", "core.hooksPath") == "scripts/git-hooks"
    ssh = (home / ".ssh" / "config").read_text()
    assert "Host forgejo" in ssh and "Port 2222" in ssh
    assert f"IdentityFile {home / '.ssh' / 'id_ed25519'}" in ssh
    assert (home / ".ssh" / "id_ed25519.pub").exists()
    toml = (home / ".config" / "forge" / "forgejo.toml").read_text()
    assert 'branch_prefix = "benw"' in toml and "repo =" not in toml
    assert result.returncode == 1 and "forgejo_token" in result.stdout


def test_rerun_changes_nothing(tmp_path: Path) -> None:
    repo, home = clone(tmp_path), tmp_path / "home"
    token = home / ".config" / "forge" / "forgejo_token"
    token.parent.mkdir(parents=True)
    token.write_text("t\n")
    assert run(repo, home, "--prefix", "benw").returncode == 0
    files = [home / ".ssh" / "config", home / ".config" / "forge" / "forgejo.toml"]
    before = [f.read_text() for f in files] + [git(repo, "config", "--list", "--local")]
    assert run(repo, home, "--prefix", "benw").returncode == 0
    after = [f.read_text() for f in files] + [git(repo, "config", "--list", "--local")]
    assert after == before


def test_keeps_an_existing_forgejo_host_and_replaces_the_prefix(tmp_path: Path) -> None:
    repo, home = clone(tmp_path), tmp_path / "home"
    (home / ".ssh").mkdir(parents=True)
    (home / ".ssh" / "config").write_text("Host forgejo\n  IdentityFile ~/.ssh/mine\n")
    (home / ".ssh" / "mine").write_text("key\n")
    config = home / ".config" / "forge"
    config.mkdir(parents=True)
    (config / "forgejo.toml").write_text('url = "u"\nrepo = "r"\nbranch_prefix = "old"\n')
    run(repo, home, "--prefix", "benw", "--identity", str(home / ".ssh" / "mine"))
    assert (home / ".ssh" / "config").read_text() == "Host forgejo\n  IdentityFile ~/.ssh/mine\n"
    assert (
        config / "forgejo.toml"
    ).read_text() == 'url = "u"\nrepo = "r"\nbranch_prefix = "benw"\n'


def test_copies_the_legacy_config_and_leaves_it_in_place(tmp_path: Path) -> None:
    repo, home = clone(tmp_path), tmp_path / "home"
    legacy, config = home / ".config" / "auto-battlebot", home / ".config" / "forge"
    legacy.mkdir(parents=True)
    old = 'url = "u"\nrepo = "r"\nbranch_prefix = "old"\n'
    (legacy / "forgejo.toml").write_text(old)
    (legacy / "forgejo_token").write_text("t\n")
    (legacy / "forgejo_token").chmod(0o600)
    assert run(repo, home, "--prefix", "benw").returncode == 0
    assert (legacy / "forgejo.toml").read_text() == old
    assert 'branch_prefix = "benw"' in (config / "forgejo.toml").read_text()
    assert (config / "forgejo_token").read_text() == "t\n"
    assert (config / "forgejo_token").stat().st_mode & 0o777 == 0o600


@pytest.mark.parametrize("uv_exit", [0, 1])
def test_installs_forge_and_its_plugin_once_forgejo_accepts_the_key(
    tmp_path: Path, uv_exit: int
) -> None:
    repo, home, bin_dir = clone(tmp_path), tmp_path / "home", tmp_path / "bin"
    config = home / ".config" / "forge"
    config.mkdir(parents=True)
    (config / "forgejo_token").write_text("t\n")
    bin_dir.mkdir()
    log = tmp_path / "log"
    for name, body in [
        ("ssh", "echo 'successfully authenticated with the key named k, but'"),
        ("uv", f'echo "uv $*" >>{log}; exit {uv_exit}'),
        ("claude", f'echo "claude $*" >>{log}'),
    ]:
        (bin_dir / name).write_text(f"#!/bin/sh\n{body}\n")
        (bin_dir / name).chmod(0o755)
    remote = tmp_path / "remote.git"
    subprocess.run(["git", "init", "-q", "--bare", str(remote)], check=True)
    env = {
        **os.environ,
        "HOME": str(home),
        "PATH": f"{bin_dir}:{os.environ['PATH']}",
        "GIT_CONFIG_COUNT": "1",
        "GIT_CONFIG_KEY_0": f"url.{remote}.insteadOf",
        "GIT_CONFIG_VALUE_0": "forgejo:beb/auto-battlebot.git",
    }
    script = str(repo / "scripts" / SCRIPT.name)
    result = subprocess.run([script, "--prefix", "benw"], env=env, capture_output=True, text=True)
    assert result.returncode == uv_exit, result.stdout + result.stderr
    assert ("uv could not install forge" in result.stdout) == bool(uv_exit)
    assert log.read_text().splitlines() == [
        "uv tool install --quiet --upgrade git+ssh://forgejo/beb/forge-cli.git",
        "claude plugin marketplace add git@forgejo:beb/forge-cli.git",
        "claude plugin install forge@forge-cli",
        "claude plugin update forge@forge-cli",
    ]


def test_refuses_a_missing_given_identity(tmp_path: Path) -> None:
    repo, home = clone(tmp_path), tmp_path / "home"
    result = run(repo, home, "--prefix", "benw", "--identity", str(home / "nope"))
    assert result.returncode == 1 and "No key at" in result.stderr
