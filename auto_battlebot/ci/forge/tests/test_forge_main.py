from __future__ import annotations

import subprocess
import sys
from pathlib import Path

from auto_battlebot.paths import REPO_ROOT


def test_python_m_runs_the_forge_cli() -> None:
    result = subprocess.run(
        [sys.executable, "-m", "auto_battlebot.ci.forge.__main__", "--help"],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    assert "{run,pr,issue,branch,status}" in result.stdout


def test_the_launcher_runs_through_a_symlink_from_a_directory_that_shadows_modules(
    tmp_path: Path,
) -> None:
    link = tmp_path / "forge"
    link.symlink_to(REPO_ROOT / "scripts" / "forge")
    (tmp_path / "json.py").write_text("raise SystemExit('shadowed')\n")
    result = subprocess.run([str(link), "--help"], cwd=tmp_path, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert "{run,pr,issue,branch,status}" in result.stdout
