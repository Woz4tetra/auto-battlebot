"""Playback report documents: build them from run directories, post them, read the history back."""

from __future__ import annotations

import json
import os
import subprocess
import urllib.error
import urllib.parse
import urllib.request
from collections.abc import Callable
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from auto_battlebot.paths import REPO_ROOT

METRICS_API = "https://genericservername.tail291fd.ts.net/metrics-api"
TOKEN_FILE = Path.home() / ".config" / "auto-battlebot" / "metrics_token"
SPOOL_DIR = Path.home() / "ci-data" / "metrics_spool"
REJECTED = "rejected"
CLIPS_REPORT = "clips.json"
UNIQUE_KEY = "forgejo_run,machine_class,side,started_at"
COLUMNS = ("kind", "side", "sha", "base_sha", "pr", "forgejo_run", "machine_class", "started_at")
KINDS = ("nightly", "compare")
SIDES = ("nightly", "base", "head")
TIMEOUT_S = 15.0


def utc_now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def current_sha(root: Path = REPO_ROOT) -> str:
    """The commit checked out in root; GITHUB_SHA for the workflow's own checkout."""
    sha = os.environ.get("GITHUB_SHA")
    if sha and root.resolve() == REPO_ROOT.resolve():
        return sha
    return subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=root, capture_output=True, text=True, check=True
    ).stdout.strip()


def forgejo_run() -> int | None:
    number = os.environ.get("GITHUB_RUN_NUMBER")
    return int(number) if number else None


@dataclass
class ClipEntry:
    """One clip's result in a report document."""

    clip: str
    tier: str
    metrics: dict[str, float]
    red_checks: list[str]
    differing_topics: list[str]
    max_robot_move_um: float | None
    gate: str
    problems: list[str]

    def to_json(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_json(cls, data: dict[str, Any]) -> ClipEntry:
        move = data.get("max_robot_move_um")
        return cls(
            clip=str(data["clip"]),
            tier=str(data["tier"]),
            metrics={name: float(value) for name, value in data["metrics"].items()},
            red_checks=[str(name) for name in data.get("red_checks", [])],
            differing_topics=[str(topic) for topic in data.get("differing_topics", [])],
            max_robot_move_um=None if move is None else float(move),
            gate=str(data["gate"]),
            problems=[str(line) for line in data.get("problems", [])],
        )


@dataclass(frozen=True)
class Reference:
    """The shas a lockstep gate compared against."""

    previous: str | None
    seven_back: str | None

    def to_json(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_json(cls, data: dict[str, Any] | None) -> Reference | None:
        if data is None:
            return None
        return cls(data.get("previous"), data.get("seven_back"))


@dataclass
class ClipReport:
    """One tier's clip entries, the part of a report document a single check run knows."""

    tier: str
    machine_class: str
    started_at: str
    tolerances: dict[str, float]
    reference: Reference | None
    clips: list[ClipEntry]

    def to_json(self) -> dict[str, Any]:
        return {
            "tier": self.tier,
            "machine_class": self.machine_class,
            "started_at": self.started_at,
            "tolerances": self.tolerances,
            "reference": self.reference.to_json() if self.reference else None,
            "clips": [clip.to_json() for clip in self.clips],
        }

    @classmethod
    def from_json(cls, data: dict[str, Any]) -> ClipReport:
        return cls(
            tier=str(data["tier"]),
            machine_class=str(data["machine_class"]),
            started_at=str(data["started_at"]),
            tolerances={name: float(value) for name, value in data["tolerances"].items()},
            reference=Reference.from_json(data.get("reference")),
            clips=[ClipEntry.from_json(clip) for clip in data["clips"]],
        )

    def write(self, run_dir: Path) -> Path:
        path = run_dir / CLIPS_REPORT
        path.write_text(json.dumps(self.to_json(), indent=2, sort_keys=True) + "\n")
        return path

    @classmethod
    def read(cls, run_dir: Path) -> ClipReport:
        return cls.from_json(json.loads((run_dir / CLIPS_REPORT).read_text()))


@dataclass
class Report:
    """One report document: a nightly, or one side of a compare run."""

    kind: str
    side: str
    sha: str
    base_sha: str | None
    pr: int | None
    forgejo_run: int | None
    machine_class: str
    started_at: str
    tolerances: dict[str, float]
    reference: Reference | None
    clips: list[ClipEntry]

    def to_json(self) -> dict[str, Any]:
        return {
            "kind": self.kind,
            "side": self.side,
            "sha": self.sha,
            "base_sha": self.base_sha,
            "pr": self.pr,
            "forgejo_run": self.forgejo_run,
            "machine_class": self.machine_class,
            "started_at": self.started_at,
            "tolerances": self.tolerances,
            "reference": self.reference.to_json() if self.reference else None,
            "clips": [clip.to_json() for clip in self.clips],
        }

    @classmethod
    def from_json(cls, data: dict[str, Any]) -> Report:
        return cls(
            kind=str(data["kind"]),
            side=str(data["side"]),
            sha=str(data["sha"]),
            base_sha=data.get("base_sha"),
            pr=data.get("pr"),
            forgejo_run=data.get("forgejo_run"),
            machine_class=str(data["machine_class"]),
            started_at=str(data["started_at"]),
            tolerances={name: float(value) for name, value in data["tolerances"].items()},
            reference=Reference.from_json(data.get("reference")),
            clips=[ClipEntry.from_json(clip) for clip in data["clips"]],
        )

    def write(self, path: Path) -> Path:
        path.write_text(json.dumps(self.to_json(), indent=2, sort_keys=True) + "\n")
        return path

    @classmethod
    def read(cls, path: Path) -> Report:
        return cls.from_json(json.loads(path.read_text()))

    def spool_name(self) -> str:
        stamp = self.started_at.replace(":", "-")
        return f"{stamp}_{self.forgejo_run}_{self.machine_class}_{self.side}.json"

    def row(self) -> dict[str, Any]:
        """The `report` table row: the key columns beside the whole document."""
        doc = self.to_json()
        return {**{column: doc[column] for column in COLUMNS}, "doc": doc}


def newest_run_dirs(runs_dir: Path, tiers: tuple[str, ...]) -> list[Path]:
    """The newest run directory of each tier that holds a clip report."""
    found = []
    for tier in tiers:
        runs = sorted(p for p in runs_dir.glob(f"*_{tier}") if (p / CLIPS_REPORT).exists())
        if runs:
            found.append(runs[-1])
    return found


def build_report(
    run_dirs: list[Path],
    kind: str,
    side: str,
    sha: str,
    forgejo_run: int | None,
    base_sha: str | None = None,
    pr: int | None = None,
) -> Report:
    """One report document from the clip reports of one or more tier runs on one box."""
    parts = [ClipReport.read(run_dir) for run_dir in run_dirs]
    if not parts:
        raise ValueError("no clip reports to build a report from")
    classes = sorted({part.machine_class for part in parts})
    if len(classes) != 1:
        raise ValueError(f"clip reports come from more than one machine class: {classes}")
    references = [part.reference for part in parts if part.reference is not None]
    return Report(
        kind=kind,
        side=side,
        sha=sha,
        base_sha=base_sha,
        pr=pr,
        forgejo_run=forgejo_run,
        machine_class=classes[0],
        started_at=min(part.started_at for part in parts),
        tolerances=parts[0].tolerances,
        reference=references[0] if references else None,
        clips=[clip for part in parts for clip in part.clips],
    )


def spool(report: Report, spool_dir: Path = SPOOL_DIR) -> Path:
    spool_dir.mkdir(parents=True, exist_ok=True)
    return report.write(spool_dir / report.spool_name())


@dataclass(frozen=True)
class Response:
    """An HTTP status and body, or status 0 when the server could not be reached."""

    status: int
    body: str


Send = Callable[[urllib.request.Request], Response]


def send(request: urllib.request.Request) -> Response:
    try:
        with urllib.request.urlopen(request, timeout=TIMEOUT_S) as reply:
            return Response(reply.status, reply.read().decode(errors="replace"))
    except urllib.error.HTTPError as error:
        return Response(error.code, error.read().decode(errors="replace"))
    except (urllib.error.URLError, TimeoutError, OSError) as error:
        return Response(0, str(error))


def post_request(report: Report, token: str, api: str = METRICS_API) -> urllib.request.Request:
    query = urllib.parse.urlencode({"on_conflict": UNIQUE_KEY}, safe=",")
    return urllib.request.Request(
        f"{api}/report?{query}",
        data=json.dumps(report.row()).encode(),
        method="POST",
        headers={
            "Content-Type": "application/json",
            "Prefer": "resolution=ignore-duplicates",
            "Authorization": f"Bearer {token}",
        },
    )


@dataclass
class PostResult:
    """What one pass over the spool did."""

    posted: list[Path]
    rejected: list[Path]
    kept: list[Path]


def post_spool(
    token: str, spool_dir: Path = SPOOL_DIR, api: str = METRICS_API, sender: Send = send
) -> PostResult:
    """Post every spooled document oldest first; stop at the first one the server can't take."""
    pending = sorted(spool_dir.glob("*.json")) if spool_dir.exists() else []
    result = PostResult([], [], [])
    for index, path in enumerate(pending):
        try:
            report = Report.read(path)
        except (ValueError, KeyError, TypeError) as error:
            reply = Response(400, f"unreadable document: {error!r}")
        else:
            reply = sender(post_request(report, token, api))
        if reply.status in (200, 201):
            path.unlink()
            result.posted.append(path)
        elif reply.status == 400:
            rejected = spool_dir / REJECTED / path.name
            rejected.parent.mkdir(exist_ok=True)
            path.replace(rejected)
            result.rejected.append(rejected)
            print(f"metrics: {path.name} rejected: {reply.body}", flush=True)
        else:
            print(f"metrics: {path.name} not posted ({reply.status}): {reply.body}", flush=True)
            result.kept = pending[index:]
            break
    return result


def post(spool_dir: Path = SPOOL_DIR, token_file: Path = TOKEN_FILE) -> int:
    """Post the spool; always 0, because the post never decides a run."""
    if not token_file.exists():
        print(f"metrics: no token at {token_file}; documents stay in {spool_dir}")
        return 0
    result = post_spool(token_file.read_text().strip(), spool_dir)
    print(
        f"metrics: posted {len(result.posted)}, rejected {len(result.rejected)},"
        f" kept {len(result.kept)} in {spool_dir}"
    )
    return 0


def history_request(
    clip: str,
    metric: str,
    last: int,
    tier: str | None = None,
    machine_class: str | None = None,
    kind: str = "nightly",
    api: str = METRICS_API,
) -> urllib.request.Request:
    filters = {
        "clip": clip,
        "metric": metric,
        "kind": kind,
        "tier": tier,
        "machine_class": machine_class,
    }
    query = {key: f"eq.{value}" for key, value in filters.items() if value is not None}
    query |= {"order": "started_at.desc,report_id.desc", "limit": str(last)}
    return urllib.request.Request(f"{api}/measure?{urllib.parse.urlencode(query)}")


@dataclass(frozen=True)
class MeasureRow:
    """One row of the `measure` view."""

    started_at: str
    sha: str
    forgejo_run: int | None
    side: str
    value: float
    tolerance: float | None

    @classmethod
    def from_json(cls, data: dict[str, Any]) -> MeasureRow:
        tolerance = data.get("tolerance")
        return cls(
            started_at=str(data["started_at"]),
            sha=str(data["sha"]),
            forgejo_run=data.get("forgejo_run"),
            side=str(data["side"]),
            value=float(data["value"]),
            tolerance=None if tolerance is None else float(tolerance),
        )


def history_lines(rows: list[MeasureRow]) -> list[str]:
    """Oldest first, with each value's change from the row before it."""
    lines = [f"{'started_at':<25} {'sha':<8} {'run':>5} {'side':<7} {'value':>12} {'delta':>10}"]
    previous: float | None = None
    for row in reversed(rows):
        delta = "" if previous is None else f"{row.value - previous:+.4f}"
        run = "" if row.forgejo_run is None else str(row.forgejo_run)
        lines.append(
            f"{row.started_at:<25} {row.sha[:8]:<8} {run:>5} {row.side:<7}"
            f" {row.value:>12.4f} {delta:>10}"
        )
        previous = row.value
    tolerances = {row.tolerance for row in rows if row.tolerance is not None}
    if tolerances:
        lines.append(f"tolerance {', '.join(str(t) for t in sorted(tolerances))}")
    return lines


def history(
    clip: str,
    metric: str,
    last: int,
    tier: str | None = None,
    machine_class: str | None = None,
    kind: str = "nightly",
    sender: Send = send,
) -> int:
    reply = sender(history_request(clip, metric, last, tier, machine_class, kind))
    if reply.status != 200:
        print(f"metrics: {reply.status}: {reply.body}")
        return 1
    rows = [MeasureRow.from_json(row) for row in json.loads(reply.body)]
    if not rows:
        print(f"no {kind} rows for {clip} {metric}")
        return 0
    print("\n".join(history_lines(rows)))
    return 0
