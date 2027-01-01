"""scripts/forge hands over to the installed forge."""

from __future__ import annotations

import subprocess
from pathlib import Path

from auto_battlebot.paths import REPO_ROOT

SCRIPT = REPO_ROOT / "scripts" / "forge"


def run(*path: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [str(SCRIPT), "pr", "create", "-b", "two words"],
        env={"PATH": ":".join([*map(str, path), "/usr/bin", "/bin"])},
        capture_output=True,
        text=True,
    )


def test_passes_arguments_to_the_installed_forge_past_a_link_to_itself(tmp_path: Path) -> None:
    linked, installed = tmp_path / "linked", tmp_path / "installed"
    linked.mkdir()
    installed.mkdir()
    (linked / "forge").symlink_to(SCRIPT)
    (installed / "forge").write_text("#!/bin/sh\nprintf '[%s]' \"$@\"\nexit 3\n")
    (installed / "forge").chmod(0o755)
    result = run(linked, installed)
    assert (result.returncode, result.stdout) == (3, "[pr][create][-b][two words]")


def test_names_the_install_command_when_forge_is_missing(tmp_path: Path) -> None:
    (tmp_path / "forge").symlink_to(SCRIPT)
    result = run(tmp_path)
    assert result.returncode == 127 and "uv tool install" in result.stderr
