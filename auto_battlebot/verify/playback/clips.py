"""Playback clips: the catalog, the machine class, and running the app on one clip."""

from __future__ import annotations

import json
import platform
import re
import shutil
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path

from auto_battlebot.compat import tomllib
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.recording.recording_catalog import load_catalog

CLIPS_FILE = Path(__file__).with_name("clips.toml")


RUNS_DIR = REPO_ROOT / "data" / "verify" / "playback"


BINARY = REPO_ROOT / "build" / "auto_battlebot"


TIERS = ("lockstep", "realtime")


PROFILE_SUFFIX = {"lockstep": "lockstep", "realtime": "playback"}


RUNS_KEPT = 5


CLIP_TIMEOUT_S = 900.0


@dataclass(frozen=True)
class Clip:
    """One recording segment the playback tiers replay."""

    name: str
    recording: str
    robot: str
    frames: int
    start_frame: int
    svo_path: Path

    def profile(self, tier: str) -> str:
        return f"playback/{self.robot}_{PROFILE_SUFFIX[tier]}"


def load_clips(path: Path = CLIPS_FILE, catalog_path: Path | None = None) -> list[Clip]:
    """Clips from the clip table, with paths and start frames from the recording catalog."""
    catalog = load_catalog(catalog_path) if catalog_path else load_catalog()
    clips = []
    for name, entry in tomllib.loads(path.read_text()).get("clips", {}).items():
        recording = catalog.get(entry["recording"])
        if recording is None:
            raise ValueError(
                f"{path}: clip {name!r} names unknown recording {entry['recording']!r}"
            )
        svo_path = recording.path if recording.path.is_absolute() else REPO_ROOT / recording.path
        clips.append(
            Clip(
                name=name,
                recording=entry["recording"],
                robot=entry["robot"],
                frames=int(entry["frames"]),
                start_frame=int(entry.get("start_frame", recording.start_frame)),
                svo_path=svo_path,
            )
        )
    return clips


def machine_class() -> str:
    """Architecture, GPU compute capability, TensorRT and ZED SDK versions."""
    return "_".join([platform.machine(), gpu_tag(), tensorrt_tag(), zed_tag()])


def gpu_tag() -> str:
    if shutil.which("nvidia-smi"):
        out = subprocess.run(
            ["nvidia-smi", "--query-gpu=compute_cap", "--format=csv,noheader"],
            capture_output=True,
            text=True,
            check=False,
        ).stdout.split()
        if out:
            return "sm" + out[0].replace(".", "")
    compatible = Path("/proc/device-tree/compatible")
    if compatible.exists() and b"tegra234" in compatible.read_bytes():
        return "sm87"
    return "smunknown"


def loaded_tensorrt_version() -> str | None:
    """Version of the TensorRT the app loads, the first one in the dynamic linker's cache."""
    out = subprocess.run(["/sbin/ldconfig", "-p"], capture_output=True, text=True, check=False)
    link = re.search(r"^\s*libnvinfer\.so\.10 .*=> (\S+)$", out.stdout, re.MULTILINE)
    if link is None:
        return None
    version = re.search(r"\.so\.(\d+\.\d+\.\d+)$", Path(link.group(1)).resolve().name)
    return version.group(1) if version else None


def tensorrt_tag() -> str:
    version = loaded_tensorrt_version()
    return f"trt{version.rpartition('.')[0]}" if version else "trtunknown"


def zed_tag() -> str:
    header = Path("/usr/local/zed/include/sl/Camera.hpp")
    if not header.exists():
        return "zedunknown"
    text = header.read_text(errors="replace")
    major = re.search(r"#define ZED_SDK_MAJOR_VERSION (\d+)", text)
    minor = re.search(r"#define ZED_SDK_MINOR_VERSION (\d+)", text)
    if not major or not minor:
        return "zedunknown"
    return f"zed{major.group(1)}.{minor.group(1)}"


def clip_profile_text(clip: Clip, tier: str, out_dir: Path) -> str:
    return "\n".join(
        [
            f'extends = "{clip.profile(tier)}"',
            "",
            "[rgbd_camera]",
            f"svo_file_path = {json.dumps(str(clip.svo_path))}",
            f"svo_start_frame = {clip.start_frame}",
            f"svo_max_frames = {clip.frames}",
            "",
            "[mcap]",
            "enable = true",
            f"recordings_dir = {json.dumps(str(out_dir))}",
            "",
        ]
    )


def run_clip(clip: Clip, tier: str, out_dir: Path, app_root: Path = REPO_ROOT) -> Path:
    """Replay one clip through the app built in app_root and return its output MCAP."""
    out_dir.mkdir(parents=True, exist_ok=True)
    profile = out_dir / "clip.toml"
    profile.write_text(clip_profile_text(clip, tier, out_dir))
    with (out_dir / "app.log").open("w") as log:
        code = subprocess.run(
            [str(app_root / BINARY.relative_to(REPO_ROOT)), "-c", str(profile)],
            cwd=app_root,
            stdout=log,
            stderr=subprocess.STDOUT,
            timeout=CLIP_TIMEOUT_S,
            check=False,
        ).returncode
    mcaps = sorted(out_dir.glob("*.mcap"))
    if code != 0 or len(mcaps) != 1:
        raise RuntimeError(
            f"{clip.name}: app exited {code} with {len(mcaps)} MCAPs; see {out_dir / 'app.log'}"
        )
    return mcaps[0]


def new_run_dir(tier: str, runs_dir: Path = RUNS_DIR) -> Path:
    stamp = time.strftime("%Y-%m-%dT%H-%M-%S")
    run_dir = runs_dir / f"{stamp}_{tier}"
    run_dir.mkdir(parents=True, exist_ok=False)
    prune_runs(runs_dir)
    return run_dir


def prune_runs(runs_dir: Path, keep: int = RUNS_KEPT) -> None:
    runs = sorted(path for path in runs_dir.iterdir() if path.is_dir())
    for old in runs[:-keep]:
        shutil.rmtree(old)


def selected_clips(names: list[str] | None) -> list[Clip]:
    clips = load_clips()
    if not names:
        return clips
    unknown = sorted(set(names) - {clip.name for clip in clips})
    if unknown:
        raise ValueError(f"unknown clips {unknown}; known: {[clip.name for clip in clips]}")
    return [clip for clip in clips if clip.name in names]
