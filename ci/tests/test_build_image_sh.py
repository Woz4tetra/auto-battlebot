from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

from auto_battlebot.json_types import ParsedTable, as_dict, as_list, as_str
from auto_battlebot.paths import REPO_ROOT

DOCKERFILE = REPO_ROOT / "docker" / "ci.Dockerfile"
WORKFLOWS = REPO_ROOT / ".forgejo" / "workflows"
FAKE_DOCKER = """#!/bin/bash
echo "$*" >> "$CALLS"
case "$1 $2" in
"image inspect") grep -qxF "$3" "$IMAGES" ;;
"image ls") sed -n "s/^auto-battlebot-ci://p" "$IMAGES" ;;
"image rm") [ "$3" != "$IN_USE" ] ;;
"build --progress") tar -t > "$CONTEXT"; [ -z "$FAIL" ] && sed -i "1i $5" "$IMAGES" ;;
esac
"""


def copied_files() -> set[str]:
    """Every file ci.Dockerfile copies from the repo, not from another stage."""
    text = DOCKERFILE.read_text()
    copies = re.findall(r"^COPY (?!--from)(.+) \S+$", text, flags=re.MULTILINE)
    return {source for copy in copies for source in copy.split()}


@pytest.fixture
def job(tmp_path: Path) -> dict[str, str]:
    for name in {*copied_files(), "docker/ci.Dockerfile", "ci/build_image.sh"}:
        (tmp_path / "work" / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(REPO_ROOT / name, tmp_path / "work" / name)
    (tmp_path / "bin").mkdir()
    (tmp_path / "bin" / "docker").write_text(FAKE_DOCKER)
    (tmp_path / "bin" / "docker").chmod(0o755)
    (tmp_path / "images").write_text("\n")
    return {
        **os.environ,
        "HOME": str(tmp_path / "home"),
        "PATH": f"{tmp_path / 'bin'}:{os.environ['PATH']}",
        "CALLS": str(tmp_path / "calls"),
        "IMAGES": str(tmp_path / "images"),
        "CONTEXT": str(tmp_path / "context"),
        "GITHUB_OUTPUT": str(tmp_path / "output"),
        "IN_USE": "",
        "FAIL": "",
    }


def build(tmp_path: Path, env: dict[str, str], **extra: str) -> str | None:
    """Run the script and return the image it names, or None when it failed."""
    output = Path(env["GITHUB_OUTPUT"])
    output.unlink(missing_ok=True)
    Path(env["CALLS"]).write_text("")
    result = subprocess.run(
        ["ci/build_image.sh"], cwd=tmp_path / "work", env={**env, **extra}, capture_output=True
    )
    return output.read_text().strip().removeprefix("image=") if result.returncode == 0 else None


def built(env: dict[str, str]) -> bool:
    return "build --progress" in Path(env["CALLS"]).read_text()


def test_an_image_is_built_once_per_change(tmp_path: Path, job: dict[str, str]) -> None:
    first = build(tmp_path, job)
    assert first is not None and built(job)
    assert build(tmp_path, job) == first and not built(job)
    (tmp_path / "work" / ".llvm-version").write_text("99\n")
    second = build(tmp_path, job)
    assert second not in (None, first) and built(job)


def test_the_build_gets_every_file_the_dockerfile_copies(
    tmp_path: Path, job: dict[str, str]
) -> None:
    assert build(tmp_path, job) is not None
    assert set(Path(job["CONTEXT"]).read_text().split()) == {*copied_files(), "docker/ci.Dockerfile"}


def test_only_the_newest_images_stay(tmp_path: Path, job: dict[str, str]) -> None:
    images = Path(job["IMAGES"])
    images.write_text("".join(f"auto-battlebot-ci:old{n}\n" for n in range(4)))
    assert build(tmp_path, job, IN_USE="auto-battlebot-ci:old2") is not None
    removed = re.findall(r"^image rm (\S+)$", Path(job["CALLS"]).read_text(), flags=re.MULTILINE)
    assert removed == ["auto-battlebot-ci:old2", "auto-battlebot-ci:old3"]


def test_a_failed_build_names_no_image(tmp_path: Path, job: dict[str, str]) -> None:
    assert build(tmp_path, job, FAIL="1") is None


def workflow_jobs(name: str) -> ParsedTable:
    return as_dict(yaml.safe_load((WORKFLOWS / name).read_text())["jobs"], "jobs")


@pytest.mark.parametrize("name", ["push.yml", "nightly.yml"])
def test_only_x86_runs_in_the_image(name: str) -> None:
    jobs = workflow_jobs(name)
    inputs = {job: as_dict(as_dict(jobs[job], job)["with"], "with") for job in ("jetson", "x86")}
    assert inputs["x86"]["image"] == "${{ needs.image.outputs.image }}"
    assert "image" not in inputs["jetson"]


def test_the_zed_volumes_belong_to_the_images_sdk() -> None:
    verify = as_dict(workflow_jobs("verify.yml")["verify"], "verify")
    volumes = as_list(as_dict(verify["container"], "container")["volumes"], "volumes")
    version = re.search(r"^FROM stereolabs/zed:([\d.]+)-", DOCKERFILE.read_text(), re.MULTILINE)
    assert version is not None
    zed = [as_str(volume, "volume").split(":")[0] for volume in volumes if "zed" in str(volume)]
    assert zed == [f"zed-resources-{version[1]}", f"zed-settings-{version[1]}"]
