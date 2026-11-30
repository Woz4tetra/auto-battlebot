from __future__ import annotations

import subprocess
import sys

from auto_battlebot.paths import REPO_ROOT


def test_python_m_runs_the_playback_cli() -> None:
    result = subprocess.run(
        [sys.executable, "-m", "auto_battlebot.verify.playback.__main__", "--help"],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    assert "{check,baseline,machine,report,comment,post,history}" in result.stdout
