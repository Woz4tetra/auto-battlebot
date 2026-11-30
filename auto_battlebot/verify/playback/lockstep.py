"""The lockstep gate: two runs agree, and each run against the stored previous and 7-back runs."""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

from auto_battlebot.json_types import (
    JsonObject,
    JsonValue,
    ParsedTable,
    ParsedValue,
    as_dict,
    as_int,
    as_list,
    as_str,
)
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.verify.playback import digest, metrics_report
from auto_battlebot.verify.playback.clips import Clip
from auto_battlebot.verify.playback.digest import (
    Command,
    Digest,
    LockstepReference,
    RobotFrame,
    Series,
)

NIGHTLY_REFERENCE_DIR = Path.home() / "ci-data" / "playback_last"


LOCAL_REFERENCE_DIR = REPO_ROOT / "data" / "verify" / "playback_last"


SEVEN_BACK = 7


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


METRIC_TOLERANCE = {
    "opponent_coverage": 0.05,
    "our_coverage": 0.05,
    "opponent_jumps_per_min": 2.0,
    "our_jumps_per_min": 2.0,
    "linear_mean_abs": 0.05,
    "angular_mean_abs": 0.05,
    "moving_fraction": 0.05,
}


def robot_problem(
    clip: str, reference: list[RobotFrame], got: list[RobotFrame]
) -> tuple[str | None, float]:
    """The first frame whose robots differ or move past tolerance, and the largest move."""
    if len(reference) != len(got):
        return f"{clip}: {len(got)} robot frames, reference {len(reference)}", 0.0
    worst = 0.0
    for index, (before, after) in enumerate(zip(reference, got)):
        if sorted(before.robots) != sorted(after.robots):
            return (
                f"{clip}: frame {index} robots {sorted(after.robots)},"
                f" reference {sorted(before.robots)}",
                worst,
            )
        for name, position in after.robots.items():
            delta = position.distance_to(before.robots[name])
            worst = max(worst, delta)
            if delta > POSITION_TOLERANCE_M:
                return f"{clip}: frame {index} {name} moved {delta * 1000:.3f} mm", worst
    return None, worst


def command_problem(clip: str, reference: list[Command], got: list[Command]) -> str | None:
    """The command furthest from the reference, when it is past tolerance."""
    if len(reference) != len(got):
        return f"{clip}: {len(got)} commands, reference {len(reference)}"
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
    """Each metric further than METRIC_TOLERANCE from the reference."""
    problems = []
    for metric, tolerance in METRIC_TOLERANCE.items():
        if abs(got[metric] - reference[metric]) > tolerance:
            problems.append(
                f"{clip}: {metric} {got[metric]:.4f} vs {reference[metric]:.4f}"
                f" {where} (tolerance {tolerance})"
            )
    return problems


def match_lockstep(clip: str, own: LockstepReference, got: Digest) -> tuple[list[str], list[str]]:
    """Exact hashes upstream of depth; depth-driven topics within the series tolerance."""
    problems: list[str] = []
    notes: list[str] = []
    differing = differing_topics(own.hashes, got.hashes)
    exact = [topic for topic in differing if topic not in DEPTH_DRIVEN_TOPICS]
    if exact:
        problems.append(f"{clip}: {len(differing)} topics differ: {', '.join(differing)}")
    elif differing and own.series is None:
        problems.append(f"{clip}: {len(differing)} topics differ and the reference has no series")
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
        problems.append(f"{clip}: red checks {got.red_checks}, reference {own.red_checks}")
    return problems, notes


def metric_deltas(before: dict[str, float], after: dict[str, float]) -> list[str]:
    return [
        f"{name}: {before[name]:.6f} -> {after[name]:.6f}"
        for name in sorted(before)
        if name in after and before[name] != after[name]
    ]


@dataclass
class Nightly:
    """One nightly's lockstep digests, the reference later nightlies gate on."""

    sha: str
    forgejo_run: int | None
    started_at: str
    clips: dict[str, LockstepReference]

    def to_json(self) -> JsonObject:
        return {
            "sha": self.sha,
            "forgejo_run": self.forgejo_run,
            "started_at": self.started_at,
            "clips": {name: nightly_clip_json(entry) for name, entry in sorted(self.clips.items())},
        }

    @classmethod
    def from_json(cls, value: ParsedValue) -> Nightly:
        data = as_dict(value, "nightly")
        clips = {
            name: LockstepReference.from_json(entry, nightly_series(as_dict(entry, name)))
            for name, entry in as_dict(data["clips"], "clips").items()
        }
        run = data["forgejo_run"]
        return cls(
            as_str(data["sha"], "sha"),
            None if run is None else as_int(run, "forgejo_run"),
            as_str(data["started_at"], "started_at"),
            clips,
        )


def nightly_series(entry: ParsedTable) -> Series | None:
    return Series.from_json(entry["series"]) if "series" in entry else None


def nightly_clip_json(entry: LockstepReference) -> JsonObject:
    series: JsonObject = {"series": entry.series.to_json()} if entry.series is not None else {}
    return entry.to_json() | series


def changed_topics(reference: LockstepReference, got: Digest) -> list[str]:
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
    body: JsonValue = json.loads(path.read_text())
    nightlies = as_list(as_dict(body, "nightly file")["nightlies"], "nightlies")
    return [Nightly.from_json(entry) for entry in nightlies]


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
        problems, notes = match_lockstep(clip, first.lockstep_reference(), second)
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


def nightly_lockstep(
    clip: Clip, run_dir: Path, history: list[Nightly], runs: int, app_root: Path
) -> ClipOutcome:
    """Replay a clip once or twice and gate it on the stored runs."""
    first = digest.replay(clip, "lockstep", run_dir / f"{clip.name}_0", app_root)
    second = (
        digest.replay(clip, "lockstep", run_dir / f"{clip.name}_1", app_root) if runs > 1 else None
    )
    previous = history[-1] if history else None
    seven_back = history[-SEVEN_BACK] if len(history) >= SEVEN_BACK else None
    return gate_nightly(clip.name, first, second, previous, seven_back)
