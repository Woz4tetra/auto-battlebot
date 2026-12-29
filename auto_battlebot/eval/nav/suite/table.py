"""The versioned scenario table: typed rows, a canonical content hash and a pinned loader."""

from __future__ import annotations

import hashlib
import json
import math
from collections import Counter
from collections.abc import Iterable, Sequence
from dataclasses import dataclass, fields
from enum import Enum
from pathlib import Path
from typing import TypeVar

from auto_battlebot.eval.nav.scenario_key import Split
from auto_battlebot.json_types import (
    JsonObject,
    JsonValue,
    ParsedTable,
    ParsedValue,
    as_bool,
    as_dict,
    as_float,
    as_int,
    as_list,
    as_str,
)

SUITE_DIR = Path(__file__).resolve().parent
PINNED_HASHES = {
    "nav_suite_v1": "b06994d9955b2e10b151ce49e0736f2102df72a3d3045c819e46120c4ffca33c",
}


class SuiteError(ValueError):
    """A scenario table that cannot be used as a suite."""


class Start(str, Enum):
    OPEN = "open"
    NEAR_WALL = "near_wall"
    CORNER = "corner"
    FACING_WEAPON = "facing_weapon"
    WEDGE_IN_EDGE_GAP = "wedge_in_edge_gap"


class Opponent(str, Enum):
    STATIC = "static"
    STRAIGHT = "straight"
    CIRCLE = "circle"
    RANDOM_WALK = "random_walk"
    PURSUIT = "pursuit"
    CORNER = "corner"
    REPLAY = "replay"


class DriveMode(str, Enum):
    YAW_LOOP = "yaw_loop"
    DIRECT_WHEELS = "direct_wheels"


E = TypeVar("E", bound=Enum)


def _exact_keys(table: ParsedTable, cls: type, where: str) -> None:
    expected = {f.name for f in fields(cls)}
    if set(table) != expected:
        missing, extra = sorted(expected - set(table)), sorted(set(table) - expected)
        raise SuiteError(f"{where}: missing columns {missing}, unknown columns {extra}")


@dataclass(frozen=True)
class Pose:
    """Drive origin or opponent centre in the field frame: metres, and radians CCW from +x."""

    x: float
    y: float
    yaw: float

    @classmethod
    def from_json(cls, value: ParsedValue, where: str) -> Pose:
        values = [as_float(v, where) for v in as_list(value, where)]
        if len(values) != 3:
            raise SuiteError(f"{where}: expected [x, y, yaw]")
        return cls(*values)


@dataclass(frozen=True)
class OpponentDraw:
    """The scripted opponent's per-episode draws, named as in `OpponentParams`."""

    radius: float
    direction: int
    noise: float
    lead: float
    delay_steps: int
    turn_rate: float
    corner: int
    grip: float

    @classmethod
    def from_json(cls, value: ParsedValue, where: str) -> OpponentDraw:
        d = as_dict(value, where)
        _exact_keys(d, cls, where)
        return cls(
            radius=as_float(d["radius"], where),
            direction=as_int(d["direction"], where),
            noise=as_float(d["noise"], where),
            lead=as_float(d["lead"], where),
            delay_steps=as_int(d["delay_steps"], where),
            turn_rate=as_float(d["turn_rate"], where),
            corner=as_int(d["corner"], where),
            grip=as_float(d["grip"], where),
        )


@dataclass(frozen=True)
class EdgeGap:
    """The notch at the base of the wall: floor gap height and board edge radius."""

    height_m: float
    fillet_m: float

    @classmethod
    def from_json(cls, value: ParsedValue, where: str) -> EdgeGap:
        d = as_dict(value, where)
        _exact_keys(d, cls, where)
        return cls(as_float(d["height_m"], where), as_float(d["fillet_m"], where))


@dataclass(frozen=True)
class Source:
    """A recorded opponent track, identified by content and by when it was recorded."""

    recording: str
    sha256: str
    started_at: str
    duration_s: float

    @classmethod
    def from_json(cls, value: ParsedValue, where: str) -> Source:
        d = as_dict(value, where)
        _exact_keys(d, cls, where)
        return cls(
            recording=as_str(d["recording"], where),
            sha256=as_str(d["sha256"], where),
            started_at=as_str(d["started_at"], where),
            duration_s=as_float(d["duration_s"], where),
        )


@dataclass(frozen=True)
class ScenarioRow:
    """One scenario: its tags, and every parameter needed to rebuild its first tick."""

    scenario_id: str
    split: Split
    smoke: bool
    seed: int
    start: Start
    opponent: Opponent
    opponent_speed: float
    arena_m: float
    battery_v: float
    surface_grip: float
    sensing: str
    dropout: bool
    drive_mode: DriveMode
    robot: str
    opponent_robot: str
    our_pose: Pose
    opponent_pose: Pose
    opponent_draw: OpponentDraw
    latency_s: float
    episode_s: float
    edge_gap: EdgeGap | None
    source: Source | None
    source_offset_s: float

    def __post_init__(self) -> None:
        where = self.scenario_id
        if not where:
            raise SuiteError("a row has no scenario_id")
        if self.split is Split.FIELD:
            raise SuiteError(f"{where}: a simulated scenario cannot be in the field split")
        if (self.opponent is Opponent.REPLAY) != (self.source is not None):
            raise SuiteError(f"{where}: a replay opponent and a source go together")
        if (self.start is Start.WEDGE_IN_EDGE_GAP) != (self.edge_gap is not None):
            raise SuiteError(f"{where}: a wedge_in_edge_gap start and an edge_gap go together")
        if min(self.arena_m, self.battery_v, self.surface_grip, self.episode_s) <= 0:
            raise SuiteError(f"{where}: arena, voltage, grip and episode length must be positive")

    @classmethod
    def from_json(cls, value: ParsedValue) -> ScenarioRow:
        d = as_dict(value, "scenario row")
        where = as_str(d.get("scenario_id", "scenario row"), "scenario_id")
        _exact_keys(d, cls, where)
        gap, source = d["edge_gap"], d["source"]
        return cls(
            scenario_id=where,
            split=_enum(Split, d["split"], where),
            smoke=as_bool(d["smoke"], where),
            seed=as_int(d["seed"], where),
            start=_enum(Start, d["start"], where),
            opponent=_enum(Opponent, d["opponent"], where),
            opponent_speed=as_float(d["opponent_speed"], where),
            arena_m=as_float(d["arena_m"], where),
            battery_v=as_float(d["battery_v"], where),
            surface_grip=as_float(d["surface_grip"], where),
            sensing=as_str(d["sensing"], where),
            dropout=as_bool(d["dropout"], where),
            drive_mode=_enum(DriveMode, d["drive_mode"], where),
            robot=as_str(d["robot"], where),
            opponent_robot=as_str(d["opponent_robot"], where),
            our_pose=Pose.from_json(d["our_pose"], where),
            opponent_pose=Pose.from_json(d["opponent_pose"], where),
            opponent_draw=OpponentDraw.from_json(d["opponent_draw"], where),
            latency_s=as_float(d["latency_s"], where),
            episode_s=as_float(d["episode_s"], where),
            edge_gap=None if gap is None else EdgeGap.from_json(gap, where),
            source=None if source is None else Source.from_json(source, where),
            source_offset_s=as_float(d["source_offset_s"], where),
        )

    def to_json(self) -> JsonObject:
        gap, source = self.edge_gap, self.source
        draw = self.opponent_draw
        return {
            "scenario_id": self.scenario_id,
            "split": self.split.value,
            "smoke": self.smoke,
            "seed": self.seed,
            "start": self.start.value,
            "opponent": self.opponent.value,
            "opponent_speed": self.opponent_speed,
            "arena_m": self.arena_m,
            "battery_v": self.battery_v,
            "surface_grip": self.surface_grip,
            "sensing": self.sensing,
            "dropout": self.dropout,
            "drive_mode": self.drive_mode.value,
            "robot": self.robot,
            "opponent_robot": self.opponent_robot,
            "our_pose": [self.our_pose.x, self.our_pose.y, self.our_pose.yaw],
            "opponent_pose": [self.opponent_pose.x, self.opponent_pose.y, self.opponent_pose.yaw],
            "opponent_draw": {
                "radius": draw.radius,
                "direction": draw.direction,
                "noise": draw.noise,
                "lead": draw.lead,
                "delay_steps": draw.delay_steps,
                "turn_rate": draw.turn_rate,
                "corner": draw.corner,
                "grip": draw.grip,
            },
            "latency_s": self.latency_s,
            "episode_s": self.episode_s,
            "edge_gap": None
            if gap is None
            else {"height_m": gap.height_m, "fillet_m": gap.fillet_m},
            "source": None
            if source is None
            else {
                "recording": source.recording,
                "sha256": source.sha256,
                "started_at": source.started_at,
                "duration_s": source.duration_s,
            },
            "source_offset_s": self.source_offset_s,
        }


def _enum(cls: type[E], value: ParsedValue, where: str) -> E:
    try:
        return cls(as_str(value, where))
    except ValueError as error:
        raise SuiteError(f"{where}: {error}") from None


def _canonical(value: ParsedValue) -> JsonValue:
    """The value with every integral number as an int, so 1, 1.0 and -0.0 have one spelling."""
    if isinstance(value, float):
        if not math.isfinite(value):
            raise SuiteError(f"{value} has no place in a scenario table")
        return int(value) if value.is_integer() else value
    if value is None or isinstance(value, (str, int)):
        return value
    if isinstance(value, list):
        return [_canonical(v) for v in value]
    return {k: _canonical(v) for k, v in as_dict(value).items()}


def canonical_line(value: ParsedValue) -> str:
    """One spelling per content: sorted keys, no spaces, canonical numbers."""
    return json.dumps(
        _canonical(value), sort_keys=True, separators=(",", ":"), ensure_ascii=True, allow_nan=False
    )


def content_hash(rows: Iterable[ParsedValue]) -> str:
    """SHA-256 of the table's values, whatever its row order, key order or spacing."""
    return hashlib.sha256("\n".join(sorted(map(canonical_line, rows))).encode()).hexdigest()


@dataclass(frozen=True)
class Suite:
    """One version of the scenario table, identified by the hash of its content."""

    name: str
    suite_hash: str
    rows: tuple[ScenarioRow, ...]

    @classmethod
    def of(cls, name: str, rows: Sequence[ScenarioRow]) -> Suite:
        """A suite from rows in memory, refusing a repeated scenario id."""
        repeated = [k for k, n in Counter(r.scenario_id for r in rows).items() if n > 1]
        if repeated:
            raise SuiteError(f"{name}: repeated scenario_id {', '.join(sorted(repeated))}")
        return cls(name, content_hash(r.to_json() for r in rows), tuple(rows))

    def smoke(self) -> tuple[ScenarioRow, ...]:
        """The short check's scenarios."""
        return tuple(r for r in self.rows if r.smoke)


def _reject_constant(name: str) -> float:
    raise SuiteError(f"{name} has no place in a scenario table")


def _unique_object(pairs: list[tuple[str, JsonValue]]) -> JsonObject:
    out = dict(pairs)
    if len(out) != len(pairs):
        raise SuiteError(f"a row repeats a column: {[k for k, _ in pairs]}")
    return out


def read_table(path: Path) -> Suite:
    """Parse a scenario table without checking it against a published version."""
    raw: list[JsonValue] = [
        json.loads(line, parse_constant=_reject_constant, object_pairs_hook=_unique_object)
        for line in path.read_text().splitlines()
        if line.strip()
    ]
    suite = Suite.of(path.stem, [ScenarioRow.from_json(value) for value in raw])
    if suite.suite_hash != content_hash(raw):
        raise SuiteError(f"{path}: parsing changed a value")
    return suite


def load_suite(name: str, directory: Path = SUITE_DIR) -> Suite:
    """A published suite, refused when its table no longer matches the pinned content hash."""
    if name not in PINNED_HASHES:
        raise SuiteError(f"{name} is not a published suite: {', '.join(PINNED_HASHES)}")
    suite = read_table(directory / f"{name}.jsonl")
    if suite.suite_hash != PINNED_HASHES[name]:
        raise SuiteError(
            f"{name} was edited: its content hashes to {suite.suite_hash}, not the published "
            f"{PINNED_HASHES[name]}. Publish the change under a new version name."
        )
    return suite
