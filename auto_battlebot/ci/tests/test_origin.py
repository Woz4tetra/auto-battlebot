from __future__ import annotations

import subprocess
from pathlib import Path

import pytest

from auto_battlebot.ci import origin

URL = "https://forge.example.net/forgejo"


@pytest.mark.parametrize(
    ("remote", "repo"),
    [
        ("forgejo:beb/home-apps.git", "beb/home-apps"),
        ("git@forgejo:beb/home-apps.git", "beb/home-apps"),
        ("forgejo:beb/home-apps", "beb/home-apps"),
        ("ssh://git@forgejo:2222/beb/home-apps.git", "beb/home-apps"),
        ("git@forge.example.net:beb/home-apps.git", "beb/home-apps"),
        ("https://forge.example.net/forgejo/beb/home-apps.git", "beb/home-apps"),
        ("https://forge.example.net/forgejo/beb/home-apps/", "beb/home-apps"),
        ("https://forge.example.net/other/beb/home-apps.git", None),
        ("git@github.com:beb/home-apps.git", None),
        ("https://github.com/forgejo/beb/home-apps.git", None),
        ("forgejo:home-apps.git", None),
        ("/srv/git/home-apps.git", None),
        ("../home-apps.git", None),
    ],
)
def test_repo_of(remote: str, repo: str | None) -> None:
    assert origin.repo_of(remote, URL, "forgejo") == repo


def test_the_ssh_host_is_configurable() -> None:
    assert origin.repo_of("mine:beb/x.git", URL, "mine") == "beb/x"
    assert origin.repo_of("forgejo:beb/x.git", URL, "mine") is None


def test_origin_repo_names_the_remote_it_refuses(tmp_path: Path) -> None:
    subprocess.run(["git", "init", "-q", str(tmp_path)], check=True)
    with pytest.raises(origin.NotOnForgejoError, match="no origin remote"):
        origin.origin_repo(tmp_path, URL, "forgejo")
    github = "git@github.com:beb/x.git"
    subprocess.run(["git", "remote", "add", "origin", github], cwd=tmp_path, check=True)
    with pytest.raises(origin.NotOnForgejoError, match="github.com:beb/x.git.*pass -R"):
        origin.origin_repo(tmp_path, URL, "forgejo")
