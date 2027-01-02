from __future__ import annotations

import os
import shutil
import subprocess
import time
from collections.abc import Iterator
from pathlib import Path

import pytest

from auto_battlebot.paths import REPO_ROOT

pytestmark = pytest.mark.jetson

FAKE_PIP = '#!/bin/sh\necho "pip $*" >> "$CALLS"\n'
FAKE_PYTHON = (
    '#!/bin/sh\necho "python PYTHONPATH=$PYTHONPATH $*" >> "$CALLS"\nexit "${PYTHON_EXIT:-0}"\n'
)
FAKE_NPM = '#!/bin/sh\necho "npm $*" >> "$CALLS"\n'
FAKE_SETUP_PYTHON = f"""#!/bin/sh
echo "setup_python $AUTO_BATTLEBOT_VENV_DIR $*" >> "$CALLS"
[ "${{SETUP_EXIT:-0}}" = 0 ] || exit "$SETUP_EXIT"
mkdir -p "$AUTO_BATTLEBOT_VENV_DIR/bin"
printf '%s' '{FAKE_PIP}' > "$AUTO_BATTLEBOT_VENV_DIR/bin/pip"
printf '%s' '{FAKE_PYTHON}' > "$AUTO_BATTLEBOT_VENV_DIR/bin/python"
chmod +x "$AUTO_BATTLEBOT_VENV_DIR/bin/pip" "$AUTO_BATTLEBOT_VENV_DIR/bin/python"
"""
VENV_KEY_INPUTS = (
    "pyproject.toml",
    "install/python_constraints.txt",
    "install/install_python_environment.sh",
    "install/install_pytorch_jetson.sh",
    "install/install_platformio.sh",
)


LOCK_RELEASE_TIMEOUT_S = 15.0


@pytest.fixture(autouse=True)
def end_jobs(tmp_path: Path) -> Iterator[None]:
    """Remove every checkout's venv link, which ends the lock holders a test started."""
    yield
    for link in tmp_path.glob("*/venv"):
        if link.is_symlink():
            link.unlink()


def make_tool(path: Path, body: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(body)
    path.chmod(0o755)


def checkout(
    tmp_path: Path, python_exit: int = 0, name: str = "work"
) -> tuple[Path, dict[str, str]]:
    """A job checkout with .keep placeholders, and a ci home shared by every checkout."""
    work = tmp_path / name
    for placeholder in ("data/svo/.keep", "data/models/.keep"):
        (work / placeholder).parent.mkdir(parents=True)
        (work / placeholder).write_text("")
    shutil.copytree(REPO_ROOT / "ci", work / "ci", ignore=shutil.ignore_patterns("tests"))
    for name in VENV_KEY_INPUTS:
        (work / name).parent.mkdir(parents=True, exist_ok=True)
        (work / name).write_text(f"{name}\n")
    make_tool(work / "scripts" / "setup_python.sh", FAKE_SETUP_PYTHON)
    home = tmp_path / "home"
    for name in ("svo", "models", "third_party/foxglove", "npm"):
        (home / "ci-data" / name).mkdir(parents=True, exist_ok=True)
    make_tool(tmp_path / "bin" / "npm", FAKE_NPM)
    env = {
        **os.environ,
        "HOME": str(home),
        "PATH": f"{tmp_path / 'bin'}:{os.environ['PATH']}",
        "CALLS": str(tmp_path / "calls"),
        "GITHUB_ENV": str(work / "github_env"),
        "PYTHON_EXIT": str(python_exit),
        "NV_TEGRA_RELEASE_FILE": str(tmp_path / "no_tegra_release"),
        "DOCKERENV_FILE": str(tmp_path / "no_dockerenv"),
    }
    return work, env


def calls(tmp_path: Path) -> list[str]:
    path = tmp_path / "calls"
    return path.read_text().splitlines() if path.exists() else []


def link_data(
    work: Path, env: dict[str, str], *args: str, **extra: str
) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        ["ci/link_data.sh", *args],
        cwd=work,
        env={**env, **extra},
        capture_output=True,
        text=True,
    )


def pin(work: Path, text: str) -> None:
    (work / "install" / "python_constraints.txt").write_text(f"{text}\n")


def wait_until_unlocked(venv: Path) -> None:
    lock = venv.with_name(f"{venv.name}.lock")
    deadline = time.monotonic() + LOCK_RELEASE_TIMEOUT_S
    while subprocess.run(["flock", "-n", "-x", str(lock), "true"], check=False).returncode != 0:
        assert time.monotonic() < deadline, f"{lock} is still held"
        time.sleep(0.1)


def venv_dirs(env: dict[str, str]) -> list[Path]:
    return sorted(p for p in (Path(env["HOME"]) / "venvs").iterdir() if p.is_dir())


def test_link_data_points_the_checkout_at_ci_data_and_a_built_venv(tmp_path: Path) -> None:
    work, env = checkout(tmp_path)
    result = link_data(work, env)
    assert result.returncode == 0, result.stderr
    home = Path(env["HOME"])
    [venv] = venv_dirs(env)
    assert (venv / ".complete").exists()
    assert (work / "venv").resolve() == venv.resolve()
    assert (home / "venv").resolve() == venv.resolve()
    assert (work / "data" / "svo").resolve() == (home / "ci-data" / "svo").resolve()
    assert (work / "data" / "models").resolve() == (home / "ci-data" / "models").resolve()
    assert (work / "third_party" / "foxglove").resolve() == (
        home / "ci-data" / "third_party" / "foxglove"
    ).resolve()
    log = calls(tmp_path)
    assert log[0] == f"setup_python {venv} --no-recreate"
    assert log[1].startswith(f"python PYTHONPATH={work} -c import auto_battlebot")
    assert log[2] == f"npm ci --prefix web --cache {home}/ci-data/npm --no-audit --no-fund"


def test_link_data_reuses_a_complete_venv_without_running_setup(tmp_path: Path) -> None:
    work, env = checkout(tmp_path)
    assert link_data(work, env).returncode == 0
    (tmp_path / "calls").unlink()
    result = link_data(work, env)
    assert result.returncode == 0, result.stderr
    assert not any(c.startswith("setup_python") for c in calls(tmp_path))


def test_a_pin_change_builds_a_second_venv_and_keeps_the_first(tmp_path: Path) -> None:
    work, env = checkout(tmp_path)
    assert link_data(work, env).returncode == 0
    [first] = venv_dirs(env)
    (work / "install" / "python_constraints.txt").write_text("protobuf==9.9.9\n")
    assert link_data(work, env).returncode == 0
    assert first in venv_dirs(env)
    assert len(venv_dirs(env)) == 2
    assert (work / "venv").resolve() != first.resolve()


def test_a_container_gets_its_own_venv_for_each_base_image(tmp_path: Path) -> None:
    work, env = checkout(tmp_path)
    dockerfile = work / "docker" / "ci.Dockerfile"
    dockerfile.parent.mkdir()
    in_container = {"DOCKERENV_FILE": str(dockerfile)}
    counts = []
    for text, extra in (
        ("FROM zed:1\nRUN true\n", {}),
        ("FROM zed:1\nRUN true\n", in_container),
        ("FROM zed:1\nRUN false\n", in_container),
        ("FROM zed:2\nRUN false\n", in_container),
    ):
        dockerfile.write_text(text)
        assert link_data(work, env, **extra).returncode == 0
        counts.append(len(venv_dirs(env)))
    assert counts == [1, 2, 2, 3]


def test_link_data_keeps_only_the_newest_venvs(tmp_path: Path) -> None:
    work, env = checkout(tmp_path)
    keys = []
    for version in range(4):
        pin(work, f"pin=={version}")
        assert link_data(work, env).returncode == 0
        keys.append((work / "venv").resolve())
        (work / "venv").unlink()
        wait_until_unlocked(keys[-1])
    assert venv_dirs(env) == sorted(keys[1:])


def test_a_venv_a_running_job_uses_outlives_newer_ones_until_the_job_ends(tmp_path: Path) -> None:
    long_job, env = checkout(tmp_path, name="long_job")
    assert link_data(long_job, env).returncode == 0
    in_use = (long_job / "venv").resolve()
    push, push_env = checkout(tmp_path, name="push")
    for version in range(4):
        pin(push, f"pin=={version}")
        assert link_data(push, push_env).returncode == 0
    assert (in_use / ".complete").exists()

    shutil.rmtree(long_job)
    wait_until_unlocked(in_use)
    pin(push, "pin==4")
    assert link_data(push, push_env).returncode == 0
    assert not in_use.exists()
    assert not in_use.with_name(f"{in_use.name}.lock").exists()


def test_two_jobs_on_one_venv_both_hold_it(tmp_path: Path) -> None:
    first, first_env = checkout(tmp_path, name="first")
    second, second_env = checkout(tmp_path, name="second")
    assert link_data(first, first_env).returncode == 0
    assert link_data(second, second_env).returncode == 0
    [shared] = venv_dirs(first_env)
    shutil.rmtree(first)
    time.sleep(2)
    lock = shared.with_name(f"{shared.name}.lock")
    assert subprocess.run(["flock", "-n", "-x", str(lock), "true"], check=False).returncode == 1


def test_jobs_on_one_venv_each_import_their_own_checkout(tmp_path: Path) -> None:
    first, first_env = checkout(tmp_path, name="first")
    second, second_env = checkout(tmp_path, name="second")
    assert link_data(first, first_env).returncode == 0
    assert link_data(second, second_env).returncode == 0
    assert (first / "venv").resolve() == (second / "venv").resolve()
    for work in (first, second):
        assert (work / "github_env").read_text() == f"PYTHONPATH={work}\n"
    assert not any(call.startswith("pip") for call in calls(tmp_path))


def test_a_failed_build_leaves_no_venv_and_keeps_the_last_good_one(tmp_path: Path) -> None:
    work, env = checkout(tmp_path)
    assert link_data(work, env).returncode == 0
    [good] = venv_dirs(env)
    (work / "install" / "python_constraints.txt").write_text("broken==1\n")
    (tmp_path / "calls").unlink()
    result = link_data(work, env, SETUP_EXIT="1")
    assert result.returncode != 0
    assert venv_dirs(env) == [good]
    assert (Path(env["HOME"]) / "venv").resolve() == good.resolve()
    assert not any(c.startswith("npm") for c in calls(tmp_path))


def test_an_incomplete_venv_is_rebuilt(tmp_path: Path) -> None:
    work, env = checkout(tmp_path)
    assert link_data(work, env).returncode == 0
    [venv] = venv_dirs(env)
    (venv / ".complete").unlink()
    (tmp_path / "calls").unlink()
    assert link_data(work, env).returncode == 0
    assert calls(tmp_path)[0] == f"setup_python {venv} --no-recreate"
    assert (venv / ".complete").exists()


def test_data_only_links_the_last_good_venv_and_builds_nothing(tmp_path: Path) -> None:
    work, env = checkout(tmp_path)
    assert link_data(work, env).returncode == 0
    side = tmp_path / "side"
    (side / "data").mkdir(parents=True)
    result = subprocess.run(
        [str(work / "ci/link_data.sh"), "--data-only"],
        cwd=side,
        env=env,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    assert (side / "venv").resolve() == (work / "venv").resolve()
    assert (side / "data" / "svo").resolve() == (Path(env["HOME"]) / "ci-data" / "svo").resolve()
    assert sum(c.startswith("setup_python") for c in calls(tmp_path)) == 1


def test_link_data_fails_when_the_venv_imports_another_checkout(tmp_path: Path) -> None:
    work, env = checkout(tmp_path, python_exit=1)
    result = link_data(work, env)
    assert result.returncode != 0
    assert not any(line.startswith("npm") for line in calls(tmp_path))


def test_build_engines_runs_the_engine_cache_from_the_linked_venv(tmp_path: Path) -> None:
    work, env = checkout(tmp_path)
    make_tool(work / "venv" / "bin" / "python", FAKE_PYTHON)
    result = subprocess.run(
        ["ci/build_engines.sh", "--cache", "/x"], cwd=work, env=env, capture_output=True, text=True
    )
    assert result.returncode == 0, result.stderr
    [call] = calls(tmp_path)
    assert call.endswith(" -m auto_battlebot.verify.ci_engines build --cache /x")
