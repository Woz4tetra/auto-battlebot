"""Playback regression tiers: lockstep clips hashed against a baseline, real-time clips scored."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import platform
import re
import shutil
import subprocess
import sys
import time
from collections import defaultdict
from collections.abc import Iterable, Iterator
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from auto_battlebot.compat import tomllib
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.recording import mcap_io
from auto_battlebot.recording.recording_catalog import load_catalog
from auto_battlebot.verify import compare_comment, metrics_report

CLIPS_FILE = Path(__file__).with_name("playback_clips.toml")
BASELINE_FILE = Path(__file__).with_name("playback_baselines.json")
SERIES_DIR = Path(__file__).with_name("playback_series")
RUNS_DIR = REPO_ROOT / "data" / "verify" / "playback"
BINARY = REPO_ROOT / "build" / "auto_battlebot"
TIERS = ("lockstep", "realtime")
PROFILE_SUFFIX = {"lockstep": "lockstep", "realtime": "playback"}
CAMERA_FPS = 30.0
RUNS_KEPT = 5
CLIP_TIMEOUT_S = 900.0
AA_RUNS = 5
NIGHTLY_REFERENCE_DIR = Path.home() / "ci-data" / "playback_last"
SEVEN_BACK = 7

WALL_TIME_TOPICS = frozenset({"/log", "/diagnostics/health", "/diagnostics/foxglove_publisher"})
WALL_TIME_PREFIXES = ("/status/",)
WALL_TIME_ENTRIES = frozenset({"relay_publish_link"})
WALL_TIME_VALUES = frozenset({"rate", "uptime_s", "viz_dropped"})
WALL_TIME_VALUE_SUFFIX = "elapsed_ms"

DEPTH_DRIVEN_TOPICS = frozenset(
    {
        "/diagnostics/front_back_keypoint_converter",
        "/diagnostics/kalman_motion_estimator",
        "/diagnostics/motion_profile_nav",
        "/diagnostics/playback_transmitter",
        "/diagnostics/robot_front_back_filter",
        "/nav_markers",
        "/robot_markers",
    }
)
POSITION_TOLERANCE_M = 1e-3
COMMAND_TOLERANCE = 1e-3
SERIES_DIGITS = 6

JUMP_M = 0.3
MOVING_THRESHOLD = 0.05
RED_LEVEL = 2
LIVENESS_IGNORED = {"lockstep": frozenset({"relay_publish_link"}), "realtime": frozenset()}

CROSS_CLASS_TOLERANCE = {
    "opponent_coverage": 0.05,
    "our_coverage": 0.05,
    "opponent_jumps_per_min": 2.0,
    "our_jumps_per_min": 2.0,
    "linear_mean_abs": 0.05,
    "angular_mean_abs": 0.05,
    "moving_fraction": 0.05,
}
REALTIME_METRICS = ("latency_p95_ms", "frame_drop_rate")
REALTIME_FLOOR = {"latency_p95_ms": 5.0, "frame_drop_rate": 0.02}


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


def tensorrt_tag() -> str:
    for lib_dir in (Path("/usr/lib/x86_64-linux-gnu"), Path("/usr/lib/aarch64-linux-gnu")):
        link = lib_dir / "libnvinfer.so.10"
        if link.exists():
            match = re.search(r"\.so\.(\d+)\.(\d+)", link.resolve().name)
            if match:
                return f"trt{match.group(1)}.{match.group(2)}"
    return "trtunknown"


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


def canonical_diagnostics(data: bytes) -> bytes:
    """Diagnostics JSON with every wall-time field removed."""
    entries = json.loads(data)
    kept = {}
    for name, entry in sorted(entries.items()):
        if name in WALL_TIME_ENTRIES or entry.get("held"):
            continue
        values = {
            key: value
            for key, value in entry.get("values", {}).items()
            if key not in WALL_TIME_VALUES and not key.endswith(WALL_TIME_VALUE_SUFFIX)
        }
        kept[name] = {
            "level": entry.get("level"),
            "message": entry.get("message"),
            "values": values,
        }
    return json.dumps(kept, sort_keys=True).encode()


def iter_messages(mcap_path: Path) -> Iterator[tuple[str, bytes]]:
    for topic, _, data in mcap_io.iter_messages(mcap_path):
        yield topic, data


def topic_hashes(messages: Iterable[tuple[str, bytes]]) -> dict[str, str]:
    """SHA-256 of each deterministic topic's payloads in log order."""
    hashes: dict[str, Any] = defaultdict(hashlib.sha256)
    for topic, data in messages:
        if topic in WALL_TIME_TOPICS or topic.startswith(WALL_TIME_PREFIXES):
            continue
        payload = canonical_diagnostics(data) if topic.startswith("/diagnostics/") else data
        digest = hashes[topic]
        digest.update(len(payload).to_bytes(8, "little"))
        digest.update(payload)
    return {topic: digest.hexdigest() for topic, digest in sorted(hashes.items())}


@dataclass(frozen=True)
class Position:
    """A robot's field-plane position in metres."""

    x: float
    y: float

    def distance_to(self, other: Position) -> float:
        return math.hypot(self.x - other.x, self.y - other.y)

    def rounded(self) -> Position:
        return Position(round(self.x, SERIES_DIGITS), round(self.y, SERIES_DIGITS))


@dataclass(frozen=True)
class RobotFrame:
    """Every robot one /robot_markers message placed, by name."""

    robots: dict[str, Position] = field(default_factory=dict)

    def rounded(self) -> RobotFrame:
        return RobotFrame({name: position.rounded() for name, position in self.robots.items()})

    def to_json(self) -> dict[str, list[float]]:
        return {name: [position.x, position.y] for name, position in self.robots.items()}

    @classmethod
    def from_json(cls, data: dict[str, list[float]]) -> RobotFrame:
        return cls({name: Position(x, y) for name, (x, y) in data.items()})


@dataclass(frozen=True)
class Command:
    """One linear_out and angular_out pair from /diagnostics/playback_transmitter."""

    linear: float
    angular: float

    def rounded(self) -> Command:
        return Command(round(self.linear, SERIES_DIGITS), round(self.angular, SERIES_DIGITS))

    def offset_from(self, other: Command) -> float:
        return max(abs(self.linear - other.linear), abs(self.angular - other.angular))


@dataclass
class Tracks:
    """Per-frame robot positions, from /robot_markers."""

    frames: list[RobotFrame] = field(default_factory=list)


def decode_robot_frame(data: bytes) -> RobotFrame:
    names: dict[str, str] = {}
    positions: dict[str, Position] = {}
    for entity in mcap_io.decode_scene_update(data).entities:
        kind, _, index = entity.id.partition("/")
        if kind == "robot_labels" and entity.texts:
            names[index] = entity.texts[0].text.split(" ", 1)[0]
        elif kind == "robot_bounds" and entity.cubes:
            x, y, _ = entity.cubes[0].pose.position
            positions[index] = Position(x, y)
    return RobotFrame({names[i]: positions[i] for i in positions if i in names})


def coverage(tracks: Tracks, prefix: str) -> float:
    if not tracks.frames:
        return 0.0
    hits = sum(any(name.startswith(prefix) for name in frame.robots) for frame in tracks.frames)
    return hits / len(tracks.frames)


def jumps_per_min(tracks: Tracks, prefix: str, frames: int) -> float:
    jumps = 0
    for before, after in zip(tracks.frames, tracks.frames[1:]):
        for name, position in after.robots.items():
            previous = before.robots.get(name)
            if name.startswith(prefix) and previous and position.distance_to(previous) > JUMP_M:
                jumps += 1
    minutes = frames / CAMERA_FPS / 60.0
    return jumps / minutes if minutes > 0 else 0.0


def percentile(values: list[float], q: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    rank = q * (len(ordered) - 1)
    low = math.floor(rank)
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (rank - low)


@dataclass
class Series:
    """Per-frame robot positions and commands, the values depth-driven topics are compared on."""

    robots: list[RobotFrame] = field(default_factory=list)
    commands: list[Command] = field(default_factory=list)

    def to_json(self) -> dict[str, Any]:
        return {
            "robots": [frame.to_json() for frame in self.robots],
            "commands": [[command.linear, command.angular] for command in self.commands],
        }

    @classmethod
    def from_json(cls, data: dict[str, Any]) -> Series:
        return cls(
            robots=[RobotFrame.from_json(frame) for frame in data["robots"]],
            commands=[Command(linear, angular) for linear, angular in data["commands"]],
        )


@dataclass
class LockstepBaseline:
    """A clip's exact topic hashes, metrics, red checks, and the series depth topics match on."""

    hashes: dict[str, str]
    metrics: dict[str, float]
    red_checks: list[str]
    series: Series | None = None

    def to_json(self) -> dict[str, Any]:
        return {"hashes": self.hashes, "metrics": self.metrics, "red_checks": self.red_checks}

    @classmethod
    def from_json(cls, data: dict[str, Any], series: Series | None) -> LockstepBaseline:
        return cls(data["hashes"], data["metrics"], data["red_checks"], series)


@dataclass(frozen=True)
class Bounds:
    """The lowest and highest value a metric took over the A/A runs."""

    low: float
    high: float


@dataclass
class RealtimeBaseline:
    """A clip's A/A metric bounds and the red checks any run saw."""

    metrics: dict[str, Bounds]
    red_checks: list[str]
    runs: int

    def to_json(self) -> dict[str, Any]:
        return {
            "metrics": {name: [b.low, b.high] for name, b in self.metrics.items()},
            "red_checks": self.red_checks,
            "runs": self.runs,
        }

    @classmethod
    def from_json(cls, data: dict[str, Any]) -> RealtimeBaseline:
        metrics = {name: Bounds(low, high) for name, (low, high) in data["metrics"].items()}
        return cls(metrics, data["red_checks"], data["runs"])


@dataclass
class MachineBaselines:
    """One machine class's baselines, by clip name."""

    lockstep: dict[str, LockstepBaseline] = field(default_factory=dict)
    realtime: dict[str, RealtimeBaseline] = field(default_factory=dict)


@dataclass
class Baselines:
    """Every stored baseline, by machine class."""

    machines: dict[str, MachineBaselines] = field(default_factory=dict)

    def machine(self, name: str) -> MachineBaselines:
        return self.machines.setdefault(name, MachineBaselines())

    def lockstep(self, machine: str, clip: str) -> LockstepBaseline | None:
        own = self.machines.get(machine)
        return own.lockstep.get(clip) if own else None

    def realtime(self, machine: str, clip: str) -> RealtimeBaseline | None:
        own = self.machines.get(machine)
        return own.realtime.get(clip) if own else None

    def lockstep_by_machine(self, clip: str) -> dict[str, LockstepBaseline]:
        return {
            name: own.lockstep[clip] for name, own in self.machines.items() if clip in own.lockstep
        }


@dataclass
class Digest:
    """What one clip run produced: topic hashes, metrics, red liveness checks, and series."""

    hashes: dict[str, str]
    metrics: dict[str, float]
    red_checks: list[str]
    series: Series = field(default_factory=Series)

    def lockstep_baseline(self) -> LockstepBaseline:
        return LockstepBaseline(self.hashes, self.metrics, self.red_checks, self.series)

    def to_json(self) -> dict[str, Any]:
        return {**self.lockstep_baseline().to_json(), "series": self.series.to_json()}


@dataclass
class ClipReadings:
    """Per-message samples a clip's metrics are computed from."""

    tier: str
    tracks: Tracks = field(default_factory=Tracks)
    frame_indices: list[int] = field(default_factory=list)
    commands: list[Command] = field(default_factory=list)
    latencies: list[float] = field(default_factory=list)
    worst: dict[str, int] = field(default_factory=dict)

    def read(self, topic: str, data: bytes) -> None:
        reader = TOPIC_READERS.get(topic)
        if reader is not None:
            reader(self, data)

    def robot_markers(self, data: bytes) -> None:
        self.tracks.frames.append(decode_robot_frame(data))

    def frame_meta(self, data: bytes) -> None:
        index = json.loads(data).get("video_frame_index")
        if isinstance(index, int) and index >= 0:
            self.frame_indices.append(index)

    def transmitter(self, data: bytes) -> None:
        values = json.loads(data).get("process", {}).get("values", {})
        if "linear_out" in values:
            self.commands.append(Command(float(values["linear_out"]), float(values["angular_out"])))

    def runner(self, data: bytes) -> None:
        values = json.loads(data).get("pipeline", {}).get("values", {})
        if "latency_ms" in values:
            self.latencies.append(float(values["latency_ms"]))

    def monitor(self, data: bytes) -> None:
        for name, entry in json.loads(data).items():
            if name not in LIVENESS_IGNORED[self.tier]:
                self.worst[name] = max(self.worst.get(name, 0), int(entry.get("level", 0)))

    def metrics(self) -> dict[str, float]:
        frames = len(self.frame_indices)
        span = self.frame_indices[-1] - self.frame_indices[0] + 1 if frames else 0
        linear = [abs(command.linear) for command in self.commands]
        angular = [abs(command.angular) for command in self.commands]
        moving = sum(a > MOVING_THRESHOLD or b > MOVING_THRESHOLD for a, b in zip(linear, angular))
        count = len(self.commands)
        return {
            "frames": float(frames),
            "opponent_coverage": coverage(self.tracks, "their_robot"),
            "our_coverage": coverage(self.tracks, "our_robot"),
            "opponent_jumps_per_min": jumps_per_min(self.tracks, "their_robot", frames),
            "our_jumps_per_min": jumps_per_min(self.tracks, "our_robot", frames),
            "linear_mean_abs": sum(linear) / count if count else 0.0,
            "angular_mean_abs": sum(angular) / count if count else 0.0,
            "moving_fraction": moving / count if count else 0.0,
            "latency_p95_ms": percentile(self.latencies, 0.95),
            "frame_drop_rate": (span - frames) / span if span else 0.0,
        }

    def red_checks(self) -> list[str]:
        return sorted(name for name, level in self.worst.items() if level >= RED_LEVEL)

    def series(self) -> Series:
        return Series(
            robots=[frame.rounded() for frame in self.tracks.frames],
            commands=[command.rounded() for command in self.commands],
        )


TOPIC_READERS = {
    "/robot_markers": ClipReadings.robot_markers,
    "/camera/frame_meta": ClipReadings.frame_meta,
    "/diagnostics/playback_transmitter": ClipReadings.transmitter,
    "/diagnostics/runner": ClipReadings.runner,
    "/diagnostics/performance_monitor": ClipReadings.monitor,
}


def summarize(messages: Iterable[tuple[str, bytes]], tier: str) -> Digest:
    """Hashes, track and command metrics, and liveness from a clip's output messages."""
    collected: list[tuple[str, bytes]] = []
    readings = ClipReadings(tier)
    for topic, data in messages:
        collected.append((topic, data))
        readings.read(topic, data)
    return Digest(
        topic_hashes(collected), readings.metrics(), readings.red_checks(), readings.series()
    )


def digest_mcap(mcap_path: Path, tier: str) -> Digest:
    return summarize(iter_messages(mcap_path), tier)


def load_baselines(path: Path = BASELINE_FILE, series_dir: Path = SERIES_DIR) -> Baselines:
    data: dict[str, Any] = json.loads(path.read_text()) if path.exists() else {}
    stored_series = {
        series_file.stem: json.loads(series_file.read_text())
        for series_file in sorted(series_dir.glob("*.json"))
    }
    baselines = Baselines()
    for machine, clips in data.get("lockstep", {}).items():
        series = stored_series.get(machine, {})
        baselines.machine(machine).lockstep = {
            clip: LockstepBaseline.from_json(
                entry, Series.from_json(series[clip]) if clip in series else None
            )
            for clip, entry in clips.items()
        }
    for machine, clips in data.get("realtime", {}).items():
        baselines.machine(machine).realtime = {
            clip: RealtimeBaseline.from_json(entry) for clip, entry in clips.items()
        }
    return baselines


def save_baselines(
    baselines: Baselines, path: Path = BASELINE_FILE, series_dir: Path = SERIES_DIR
) -> None:
    machines = baselines.machines.items()
    tiers = {
        "lockstep": {
            machine: {clip: entry.to_json() for clip, entry in own.lockstep.items()}
            for machine, own in machines
            if own.lockstep
        },
        "realtime": {
            machine: {clip: entry.to_json() for clip, entry in own.realtime.items()}
            for machine, own in machines
            if own.realtime
        },
    }
    path.write_text(json.dumps(tiers, indent=2, sort_keys=True) + "\n")
    for machine, own in machines:
        series = {
            clip: entry.series.to_json()
            for clip, entry in own.lockstep.items()
            if entry.series is not None
        }
        if series:
            series_dir.mkdir(exist_ok=True)
            text = json.dumps(series, sort_keys=True, separators=(",", ":"))
            (series_dir / f"{machine}.json").write_text(text + "\n")


def robot_problem(
    clip: str, reference: list[RobotFrame], got: list[RobotFrame]
) -> tuple[str | None, float]:
    """The first frame whose robots differ or move past tolerance, and the largest move."""
    if len(reference) != len(got):
        return f"{clip}: {len(got)} robot frames, baseline {len(reference)}", 0.0
    worst = 0.0
    for index, (before, after) in enumerate(zip(reference, got)):
        if sorted(before.robots) != sorted(after.robots):
            return (
                f"{clip}: frame {index} robots {sorted(after.robots)},"
                f" baseline {sorted(before.robots)}",
                worst,
            )
        for name, position in after.robots.items():
            delta = position.distance_to(before.robots[name])
            worst = max(worst, delta)
            if delta > POSITION_TOLERANCE_M:
                return f"{clip}: frame {index} {name} moved {delta * 1000:.3f} mm", worst
    return None, worst


def command_problem(clip: str, reference: list[Command], got: list[Command]) -> str | None:
    """The command furthest from the baseline, when it is past tolerance."""
    if len(reference) != len(got):
        return f"{clip}: {len(got)} commands, baseline {len(reference)}"
    offsets = [after.offset_from(before) for before, after in zip(reference, got)]
    if not offsets or max(offsets) <= COMMAND_TOLERANCE:
        return None
    index = offsets.index(max(offsets))
    before, after = reference[index], got[index]
    return (
        f"{clip}: command {index} off by {offsets[index]:.6f}"
        f" (linear {before.linear} -> {after.linear}, angular {before.angular} -> {after.angular})"
    )


def series_problems(clip: str, reference: Series, got: Series) -> tuple[list[str], float]:
    """Problems where got leaves the reference tolerance, and the largest robot move."""
    robot_issue, worst = robot_problem(clip, reference.robots, got.robots)
    command_issue = command_problem(clip, reference.commands, got.commands)
    return [issue for issue in (robot_issue, command_issue) if issue], worst


def differing_topics(before: dict[str, str], after: dict[str, str]) -> list[str]:
    return sorted(
        topic for topic in set(before) | set(after) if before.get(topic) != after.get(topic)
    )


def metric_problems(
    clip: str, got: dict[str, float], reference: dict[str, float], where: str
) -> list[str]:
    """Each metric further than CROSS_CLASS_TOLERANCE from the reference."""
    problems = []
    for metric, tolerance in CROSS_CLASS_TOLERANCE.items():
        if abs(got[metric] - reference[metric]) > tolerance:
            problems.append(
                f"{clip}: {metric} {got[metric]:.4f} vs {reference[metric]:.4f}"
                f" {where} (tolerance {tolerance})"
            )
    return problems


def match_lockstep(clip: str, own: LockstepBaseline, got: Digest) -> tuple[list[str], list[str]]:
    """Exact hashes upstream of depth; depth-driven topics within the series tolerance."""
    problems: list[str] = []
    notes: list[str] = []
    differing = differing_topics(own.hashes, got.hashes)
    exact = [topic for topic in differing if topic not in DEPTH_DRIVEN_TOPICS]
    if exact:
        problems.append(f"{clip}: {len(differing)} topics differ: {', '.join(differing)}")
    elif differing and own.series is None:
        problems.append(f"{clip}: {len(differing)} topics differ and the baseline has no series")
    elif differing and own.series is not None:
        series_issues, worst = series_problems(clip, own.series, got.series)
        problems += series_issues
        if not series_issues:
            notes.append(
                f"{clip}: {len(differing)} depth-driven topics differ within tolerance,"
                f" largest robot move {worst * 1e6:.1f} um"
            )
    if problems and differing:
        problems += [f"{clip}:   {line}" for line in metric_deltas(own.metrics, got.metrics)]
    if sorted(own.red_checks) != got.red_checks:
        problems.append(f"{clip}: red checks {got.red_checks}, baseline {own.red_checks}")
    return problems, notes


def compare_lockstep(
    clip: str, got: Digest, baselines: Baselines, machine: str
) -> tuple[list[str], list[str]]:
    """Problems and notes for one lockstep clip against the stored baselines."""
    own = baselines.lockstep(machine, clip)
    if own is not None:
        return match_lockstep(clip, own, got)
    others = baselines.lockstep_by_machine(clip)
    if not others:
        return [f"{clip}: no lockstep baseline for any machine class"], []
    reference_class, reference = sorted(others.items())[0]
    notes = [f"{clip}: no {machine} baseline; metrics checked against {reference_class}"]
    problems = metric_problems(clip, got.metrics, reference.metrics, f"on {reference_class}")
    new_red = sorted(set(got.red_checks) - set(reference.red_checks))
    if new_red:
        problems.append(f"{clip}: new red checks {new_red}")
    return problems, notes


def metric_deltas(before: dict[str, float], after: dict[str, float]) -> list[str]:
    return [
        f"{name}: {before[name]:.6f} -> {after[name]:.6f}"
        for name in sorted(before)
        if name in after and before[name] != after[name]
    ]


def realtime_bounds(digests: list[Digest]) -> RealtimeBaseline:
    """Per-metric min and max over A/A runs, and the red checks any run saw."""
    return RealtimeBaseline(
        metrics={
            name: Bounds(
                min(d.metrics[name] for d in digests), max(d.metrics[name] for d in digests)
            )
            for name in REALTIME_METRICS
        },
        red_checks=sorted({check for d in digests for check in d.red_checks}),
        runs=len(digests),
    )


def compare_realtime(clip: str, got: Digest, baselines: Baselines, machine: str) -> list[str]:
    """Problems for one real-time clip against its A/A spread on this machine class."""
    own = baselines.realtime(machine, clip)
    if own is None:
        return [f"{clip}: no realtime baseline for {machine}"]
    problems = []
    for name in REALTIME_METRICS:
        bounds = own.metrics[name]
        margin = max(bounds.high - bounds.low, REALTIME_FLOOR[name])
        low, high = bounds.low - margin, bounds.high + margin
        value = got.metrics[name]
        if not low <= value <= high:
            problems.append(f"{clip}: {name} {value:.4f} outside [{low:.4f}, {high:.4f}]")
    new_red = sorted(set(got.red_checks) - set(own.red_checks))
    if new_red:
        problems.append(f"{clip}: new red checks {new_red}")
    return problems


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


def lockstep_with_retry(
    clip: Clip, run_dir: Path, baselines: Baselines, machine: str
) -> tuple[Digest, list[str], list[str]]:
    """One lockstep run, rerun once when it differs; both runs must differ to fail."""
    got = digest_mcap(run_clip(clip, "lockstep", run_dir / clip.name), "lockstep")
    problems, notes = compare_lockstep(clip.name, got, baselines, machine)
    if not problems or baselines.lockstep(machine, clip.name) is None:
        return got, problems, notes
    retry = digest_mcap(run_clip(clip, "lockstep", run_dir / f"{clip.name}_retry"), "lockstep")
    retry_problems, _ = compare_lockstep(clip.name, retry, baselines, machine)
    if retry_problems:
        return retry, problems + [f"{clip.name}: the rerun differs too"], notes
    flake = f"{clip.name}: first run differed and the rerun matched: {problems[0]}"
    return retry, [], notes + [flake]


@dataclass
class Nightly:
    """One nightly's lockstep digests, the reference later nightlies gate on."""

    sha: str
    forgejo_run: int | None
    started_at: str
    clips: dict[str, LockstepBaseline]

    def to_json(self) -> dict[str, Any]:
        return {
            "sha": self.sha,
            "forgejo_run": self.forgejo_run,
            "started_at": self.started_at,
            "clips": {name: nightly_clip_json(entry) for name, entry in sorted(self.clips.items())},
        }

    @classmethod
    def from_json(cls, data: dict[str, Any]) -> Nightly:
        clips = {
            name: LockstepBaseline.from_json(
                entry, Series.from_json(entry["series"]) if "series" in entry else None
            )
            for name, entry in data["clips"].items()
        }
        return cls(data["sha"], data["forgejo_run"], data["started_at"], clips)


def nightly_clip_json(entry: LockstepBaseline) -> dict[str, Any]:
    series = {"series": entry.series.to_json()} if entry.series is not None else {}
    return entry.to_json() | series


def changed_topics(reference: LockstepBaseline, got: Digest) -> list[str]:
    """Topics whose hash differs, less depth-driven ones whose series stays within tolerance."""
    differing = differing_topics(reference.hashes, got.hashes)
    upstream = [topic for topic in differing if topic not in DEPTH_DRIVEN_TOPICS]
    if reference.series is None or upstream or not differing:
        return differing
    issues, _ = series_problems("", reference.series, got.series)
    return differing if issues else []


def nightly_file(machine: str, directory: Path = NIGHTLY_REFERENCE_DIR) -> Path:
    return directory / f"{machine}.json"


def load_nightlies(path: Path) -> list[Nightly]:
    """Stored nightlies, oldest first."""
    if not path.exists():
        return []
    return [Nightly.from_json(entry) for entry in json.loads(path.read_text())["nightlies"]]


def save_nightly(path: Path, nightly: Nightly, kept: int = SEVEN_BACK) -> None:
    """Append a nightly and keep the newest `kept`, enough for the 7-back gate."""
    history = (load_nightlies(path) + [nightly])[-kept:]
    path.parent.mkdir(parents=True, exist_ok=True)
    scratch = path.with_suffix(".tmp")
    body = {"nightlies": [entry.to_json() for entry in history]}
    scratch.write_text(json.dumps(body, separators=(",", ":")) + "\n")
    scratch.replace(path)


@dataclass
class ClipOutcome:
    """One clip's gate result, in the shape the report document carries."""

    clip: str
    tier: str
    digest: Digest | None
    problems: list[str] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)
    differing_topics: list[str] = field(default_factory=list)
    max_robot_move_um: float | None = None

    def entry(self) -> metrics_report.ClipEntry:
        return metrics_report.ClipEntry(
            clip=self.clip,
            tier=self.tier,
            metrics=dict(self.digest.metrics) if self.digest else {},
            red_checks=list(self.digest.red_checks) if self.digest else [],
            differing_topics=self.differing_topics,
            max_robot_move_um=self.max_robot_move_um,
            gate="fail" if self.problems else "pass",
            problems=self.problems,
        )


def gate_nightly(
    clip: str,
    first: Digest,
    second: Digest | None,
    previous: Nightly | None,
    seven_back: Nightly | None,
) -> ClipOutcome:
    """Two runs of one clip against each other, the previous run, and the one 7 runs back."""
    outcome = ClipOutcome(clip, "lockstep", first)
    if second is not None:
        problems, notes = match_lockstep(clip, first.lockstep_baseline(), second)
        if problems:
            problems.insert(0, f"{clip}: its two runs disagree")
        _, worst = robot_problem(clip, first.series.robots, second.series.robots)
        outcome.problems, outcome.notes, outcome.max_robot_move_um = problems, notes, worst * 1e6
    reference = previous.clips.get(clip) if previous else None
    if (previous is None or reference is None) and second is not None:
        outcome.notes.append(f"{clip}: no previous run stored; gated on its own two runs only")
    elif previous is None or reference is None:
        outcome.notes.append(f"{clip}: no previous run stored; nothing to gate on")
    if previous is not None and reference is not None:
        where = f"on the previous run {previous.sha[:8]}"
        outcome.differing_topics = changed_topics(reference, first)
        outcome.problems += metric_problems(clip, first.metrics, reference.metrics, where)
        new_red = sorted(set(first.red_checks) - set(reference.red_checks))
        if new_red:
            outcome.problems.append(f"{clip}: red checks {new_red} not seen {where}")
        if outcome.differing_topics:
            topics = ", ".join(outcome.differing_topics)
            outcome.notes.append(
                f"{clip}: {len(outcome.differing_topics)} topics differ {where}: {topics}"
            )
            deltas = metric_deltas(reference.metrics, first.metrics)
            outcome.notes += [f"{clip}:   {line}" for line in deltas]
    old = seven_back.clips.get(clip) if seven_back else None
    if seven_back is not None and old is not None:
        where = f"on the run 7 back {seven_back.sha[:8]}"
        outcome.problems += metric_problems(clip, first.metrics, old.metrics, where)
    return outcome


def replay(clip: Clip, tier: str, out_dir: Path, app_root: Path = REPO_ROOT) -> Digest:
    return digest_mcap(run_clip(clip, tier, out_dir, app_root), tier)


def nightly_lockstep(
    clip: Clip, run_dir: Path, history: list[Nightly], runs: int, app_root: Path
) -> ClipOutcome:
    """Replay a clip once or twice and gate it on the stored runs."""
    first = replay(clip, "lockstep", run_dir / f"{clip.name}_0", app_root)
    second = replay(clip, "lockstep", run_dir / f"{clip.name}_1", app_root) if runs > 1 else None
    previous = history[-1] if history else None
    seven_back = history[-SEVEN_BACK] if len(history) >= SEVEN_BACK else None
    return gate_nightly(clip.name, first, second, previous, seven_back)


def check_clip(
    clip: Clip,
    tier: str,
    run_dir: Path,
    baselines: Baselines,
    machine: str,
    history: list[Nightly] | None,
    runs: int = 2,
    app_root: Path = REPO_ROOT,
) -> ClipOutcome:
    if tier == "realtime":
        got = replay(clip, tier, run_dir / clip.name)
        return ClipOutcome(
            clip.name, tier, got, compare_realtime(clip.name, got, baselines, machine)
        )
    if history is not None:
        return nightly_lockstep(clip, run_dir, history, runs, app_root)
    got, problems, notes = lockstep_with_retry(clip, run_dir, baselines, machine)
    own = baselines.lockstep(machine, clip.name)
    topics = differing_topics(own.hashes, got.hashes) if own else []
    return ClipOutcome(clip.name, tier, got, problems, notes, topics)


def check(
    tier: str,
    names: list[str] | None = None,
    reference_dir: Path | None = None,
    runs: int = 2,
    app_root: Path = REPO_ROOT,
) -> int:
    """Replay each clip and gate it on the committed baseline, or on the runs in reference_dir."""
    machine = machine_class()
    started_at = metrics_report.utc_now()
    baselines = load_baselines()
    gated_on_runs = reference_dir is not None and tier == "lockstep"
    history_path = nightly_file(machine, reference_dir or NIGHTLY_REFERENCE_DIR)
    history = load_nightlies(history_path) if gated_on_runs else None
    run_dir = new_run_dir(tier)
    print(f"playback {tier} on {machine}; output in {run_dir}", flush=True)
    outcomes: list[ClipOutcome] = []
    for clip in selected_clips(names):
        start = time.monotonic()
        try:
            outcome = check_clip(clip, tier, run_dir, baselines, machine, history, runs, app_root)
        except (RuntimeError, OSError, subprocess.TimeoutExpired) as error:
            outcome = ClipOutcome(clip.name, tier, None, [f"{clip.name}: {error}"])
        mark = "FAIL" if outcome.problems else "ok  "
        print(f"{mark} {clip.name} ({time.monotonic() - start:.0f} s)", flush=True)
        for line in outcome.notes + outcome.problems:
            print(f"     {line}", flush=True)
        outcomes.append(outcome)
    results = {o.clip: o.digest.to_json() for o in outcomes if o.digest is not None}
    (run_dir / "results.json").write_text(json.dumps(results, indent=2, sort_keys=True) + "\n")
    reference = None
    if history is not None:
        reference = metrics_report.Reference(
            previous=history[-1].sha if history else None,
            seven_back=history[-SEVEN_BACK].sha if len(history) >= SEVEN_BACK else None,
        )
    metrics_report.ClipReport(
        tier=tier,
        machine_class=machine,
        started_at=started_at,
        tolerances=dict(CROSS_CLASS_TOLERANCE),
        reference=reference,
        clips=[outcome.entry() for outcome in outcomes],
    ).write(run_dir)
    if history is not None:
        digests = {o.clip: o.digest.lockstep_baseline() for o in outcomes if o.digest is not None}
        sha = metrics_report.current_sha(app_root)
        save_nightly(history_path, Nightly(sha, metrics_report.forgejo_run(), started_at, digests))
        print(f"wrote reference {sha[:8]} to {history_path}", flush=True)
    failed = any(outcome.problems for outcome in outcomes)
    print(f"playback {tier}: " + ("FAIL" if failed else "PASS"))
    return 1 if failed else 0


def record_baseline(tier: str, names: list[str] | None = None, runs: int = AA_RUNS) -> int:
    """Replay clips and write this machine class's baseline for a tier."""
    machine = machine_class()
    baselines = load_baselines()
    run_dir = new_run_dir(tier)
    repeats = 2 if tier == "lockstep" else runs
    own = baselines.machine(machine)
    failed = False
    for clip in selected_clips(names):
        digests = [
            digest_mcap(run_clip(clip, tier, run_dir / f"{clip.name}_{i}"), tier)
            for i in range(repeats)
        ]
        if tier == "lockstep":
            reference = digests[0].lockstep_baseline()
            mismatches = [match_lockstep(clip.name, reference, d) for d in digests[1:]]
            problems = [line for found, _ in mismatches for line in found]
            if problems:
                print(f"FAIL {clip.name}: two lockstep runs of the same code differ", flush=True)
                for line in problems:
                    print(f"     {line}", flush=True)
                failed = True
                continue
            for _, notes in mismatches:
                for line in notes:
                    print(f"     {line}", flush=True)
            own.lockstep[clip.name] = reference
            metrics = reference.to_json()["metrics"]
        else:
            own.realtime[clip.name] = realtime_bounds(digests)
            metrics = own.realtime[clip.name].to_json()["metrics"]
        print(f"ok   {clip.name}: {json.dumps(metrics)}", flush=True)
    save_baselines(baselines)
    print(f"wrote {tier} baseline for {machine} to {BASELINE_FILE}")
    return 1 if failed else 0


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(prog="python -m auto_battlebot.verify.playback")
    actions = parser.add_subparsers(dest="action", required=True)
    for name in ("check", "baseline"):
        action = actions.add_parser(name)
        action.add_argument("--tier", choices=TIERS, default="lockstep")
        action.add_argument("--clip", action="append", help="Limit to these clips")
    check_args = actions.choices["check"]
    check_args.add_argument(
        "--reference",
        type=Path,
        help="Gate lockstep on the runs stored in this directory and append this one",
    )
    check_args.add_argument(
        "--nightly",
        dest="reference",
        action="store_const",
        const=NIGHTLY_REFERENCE_DIR,
        help=f"--reference {NIGHTLY_REFERENCE_DIR}",
    )
    check_args.add_argument(
        "--runs", type=int, choices=(1, 2), default=2, help="Runs per clip with --reference"
    )
    check_args.add_argument(
        "--app-root", type=Path, default=REPO_ROOT, help="Checkout whose build/ and config/ run"
    )
    actions.choices["baseline"].add_argument(
        "--runs", type=int, default=AA_RUNS, help="A/A runs for a realtime baseline"
    )
    actions.add_parser("machine")
    report = actions.add_parser("report", help="Build the report document from run directories")
    report.add_argument("--kind", choices=metrics_report.KINDS, default="nightly")
    report.add_argument("--side", choices=metrics_report.SIDES)
    report.add_argument(
        "--run-dir", type=Path, action="append", help="Default: the newest run of each tier"
    )
    report.add_argument("--sha", help="Default: GITHUB_SHA, else HEAD")
    report.add_argument("--base-sha")
    report.add_argument("--pr", type=int)
    report.add_argument(
        "--out", type=Path, help=f"Default: a new file in {metrics_report.SPOOL_DIR}"
    )
    report.add_argument("--spool", action="store_true", help="Spool the document as well as --out")
    comment = actions.add_parser("comment", help="Post a compare run's PR comment")
    comment.add_argument("--pr", type=int, required=True)
    comment.add_argument("--base", type=Path, required=True, help="The base side's report")
    comment.add_argument("--head", type=Path, required=True, help="The head side's report")
    post = actions.add_parser("post", help="Post every spooled report document")
    post.add_argument("--spool", type=Path, default=metrics_report.SPOOL_DIR)
    history = actions.add_parser("history", help="Print one metric's history")
    history.add_argument("--clip", required=True)
    history.add_argument("--metric", required=True)
    history.add_argument("--last", type=int, default=30)
    history.add_argument("--tier", choices=TIERS)
    history.add_argument("--machine-class")
    history.add_argument("--kind", choices=metrics_report.KINDS, default="nightly")
    return parser.parse_args(argv)


def report(args: argparse.Namespace) -> int:
    run_dirs = args.run_dir or metrics_report.newest_run_dirs(RUNS_DIR, TIERS)
    if not run_dirs:
        print(f"no run directory with a {metrics_report.CLIPS_REPORT} in {RUNS_DIR}")
        return 1
    side = args.side or ("nightly" if args.kind == "nightly" else "head")
    built = metrics_report.build_report(
        run_dirs,
        args.kind,
        side,
        args.sha or metrics_report.current_sha(),
        metrics_report.forgejo_run(),
        args.base_sha,
        args.pr,
    )
    paths = [built.write(args.out)] if args.out else []
    if args.spool or not args.out:
        paths.append(metrics_report.spool(built))
    gates = ", ".join(f"{c.clip} {c.tier} {c.gate}" for c in built.clips)
    where = ", ".join(str(path) for path in paths)
    print(f"report {built.kind}/{built.side} {built.sha[:8]} -> {where}: {gates}")
    return 0


def main(argv: list[str] | None = None) -> int:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    if args.action == "machine":
        print(machine_class())
        return 0
    if args.action == "report":
        return report(args)
    if args.action == "comment":
        base, head = (metrics_report.Report.read(path) for path in (args.base, args.head))
        forge = compare_comment.forge_from_env()
        print(f"commented on PR {args.pr}: {compare_comment.post(args.pr, base, head, forge)}")
        return 0
    if args.action == "post":
        return metrics_report.post(args.spool)
    if args.action == "history":
        return metrics_report.history(
            args.clip, args.metric, args.last, args.tier, args.machine_class, args.kind
        )
    app_root = getattr(args, "app_root", REPO_ROOT).resolve()
    binary = app_root / BINARY.relative_to(REPO_ROOT)
    if not binary.exists():
        print(f"{binary} is missing; run scripts/build.sh", file=sys.stderr)
        return 2
    if args.action == "baseline":
        return record_baseline(args.tier, args.clip, args.runs)
    return check(args.tier, args.clip, args.reference, args.runs, app_root)


if __name__ == "__main__":
    sys.exit(main())
