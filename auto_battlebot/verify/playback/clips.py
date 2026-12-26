"""Playback clips: the catalog, the machine class, and running the app on one clip."""

from __future__ import annotations

import importlib.util
import json
import os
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


SYSTEM_LIB_DIRS = (Path("/usr/lib/x86_64-linux-gnu"), Path("/usr/lib/aarch64-linux-gnu"))


def wheel_tensorrt_dir() -> Path | None:
    """The library directory of the pip TensorRT that builds the engines, None on a Jetson."""
    spec = importlib.util.find_spec("tensorrt_libs")
    if spec is None or spec.origin is None:
        return None
    lib_dir = Path(spec.origin).parent
    return lib_dir if (lib_dir / "libnvinfer.so.10").exists() else None


def tensorrt_tag() -> str:
    """Version of the TensorRT that builds the engines and that run_clip loads."""
    wheel_dir = wheel_tensorrt_dir()
    if wheel_dir is not None:
        names = [path.name for path in wheel_dir.glob("libnvinfer_builder_resource_*.so.*")]
    else:
        links = [lib_dir / "libnvinfer.so.10" for lib_dir in SYSTEM_LIB_DIRS]
        names = [link.resolve().name for link in links if link.exists()]
    for name in names:
        match = re.search(r"\.so\.(\d+)\.(\d+)", name)
        if match:
            return f"trt{match.group(1)}.{match.group(2)}"
    return "trtunknown"


def app_environment() -> dict[str, str]:
    """This environment, with the engine builder's TensorRT first on the library path."""
    env = dict(os.environ)
    wheel_dir = wheel_tensorrt_dir()
    if wheel_dir is not None:
        paths = [str(wheel_dir), env.get("LD_LIBRARY_PATH", "")]
        env["LD_LIBRARY_PATH"] = os.pathsep.join(path for path in paths if path)
    return env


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
            env=app_environment(),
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
