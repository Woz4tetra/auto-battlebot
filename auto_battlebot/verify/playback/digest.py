"""What one clip run produced: topic hashes, track and command metrics, liveness, series."""

from __future__ import annotations

import hashlib
import json
import math
from collections import defaultdict
from collections.abc import Iterable, Iterator
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.recording import mcap_io
from auto_battlebot.verify.playback.clips import Clip, run_clip

CAMERA_FPS = 30.0


WALL_TIME_TOPICS = frozenset({"/log", "/diagnostics/health", "/diagnostics/foxglove_publisher"})


WALL_TIME_PREFIXES = ("/status/",)


WALL_TIME_ENTRIES = frozenset({"relay_publish_link"})


WALL_TIME_VALUES = frozenset({"rate", "uptime_s", "viz_dropped"})


WALL_TIME_VALUE_SUFFIX = "elapsed_ms"


SERIES_DIGITS = 6


JUMP_M = 0.3


MOVING_THRESHOLD = 0.05


RED_LEVEL = 2


LIVENESS_IGNORED = {"lockstep": frozenset({"relay_publish_link"}), "realtime": frozenset()}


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
class LockstepReference:
    """A clip's exact topic hashes, metrics, red checks, and the series depth topics match on."""

    hashes: dict[str, str]
    metrics: dict[str, float]
    red_checks: list[str]
    series: Series | None = None

    def to_json(self) -> dict[str, Any]:
        return {"hashes": self.hashes, "metrics": self.metrics, "red_checks": self.red_checks}

    @classmethod
    def from_json(cls, data: dict[str, Any], series: Series | None) -> LockstepReference:
        return cls(data["hashes"], data["metrics"], data["red_checks"], series)


@dataclass
class Digest:
    """What one clip run produced: topic hashes, metrics, red liveness checks, and series."""

    hashes: dict[str, str]
    metrics: dict[str, float]
    red_checks: list[str]
    series: Series = field(default_factory=Series)

    def lockstep_reference(self) -> LockstepReference:
        return LockstepReference(self.hashes, self.metrics, self.red_checks, self.series)

    def to_json(self) -> dict[str, Any]:
        return {**self.lockstep_reference().to_json(), "series": self.series.to_json()}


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


def replay(clip: Clip, tier: str, out_dir: Path, app_root: Path = REPO_ROOT) -> Digest:
    return digest_mcap(run_clip(clip, tier, out_dir, app_root), tier)
