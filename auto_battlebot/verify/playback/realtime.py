"""The real-time tier: committed A/A bounds per machine class and the check against them."""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

from auto_battlebot.json_types import JsonObject, JsonValue, ParsedValue, as_dict, as_int
from auto_battlebot.verify.playback import clips, digest
from auto_battlebot.verify.playback.digest import Digest

BASELINE_FILE = Path(__file__).with_name("baselines.json")


AA_RUNS = 20


REALTIME_METRICS = ("latency_p95_ms", "frame_drop_rate")


REALTIME_FLOOR = {"latency_p95_ms": 5.0, "frame_drop_rate": 0.02}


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

    def to_json(self) -> JsonObject:
        return {
            "metrics": {name: [b.low, b.high] for name, b in self.metrics.items()},
            "red_checks": list(self.red_checks),
            "runs": self.runs,
        }

    @classmethod
    def from_json(cls, value: ParsedValue) -> RealtimeBaseline:
        data = as_dict(value, "realtime baseline")
        metrics = {
            name: Bounds(*digest.float_pair(bounds, name))
            for name, bounds in as_dict(data["metrics"], "metrics").items()
        }
        return cls(
            metrics, digest.str_list(data["red_checks"], "red_checks"), as_int(data["runs"], "runs")
        )


@dataclass
class Baselines:
    """Every committed real-time baseline, by machine class and then clip name."""

    machines: dict[str, dict[str, RealtimeBaseline]] = field(default_factory=dict)

    def machine(self, name: str) -> dict[str, RealtimeBaseline]:
        return self.machines.setdefault(name, {})

    def realtime(self, machine: str, clip: str) -> RealtimeBaseline | None:
        return self.machines.get(machine, {}).get(clip)


def load_baselines(path: Path = BASELINE_FILE) -> Baselines:
    data: JsonValue = json.loads(path.read_text()) if path.exists() else {}
    realtime = as_dict(as_dict(data, "baselines").get("realtime", {}), "realtime")
    return Baselines(
        {
            machine: {
                clip: RealtimeBaseline.from_json(entry)
                for clip, entry in as_dict(entries, machine).items()
            }
            for machine, entries in realtime.items()
        }
    )


def save_baselines(baselines: Baselines, path: Path = BASELINE_FILE) -> None:
    realtime = {
        machine: {clip: entry.to_json() for clip, entry in entries.items()}
        for machine, entries in baselines.machines.items()
        if entries
    }
    path.write_text(json.dumps({"realtime": realtime}, indent=2, sort_keys=True) + "\n")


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
        high = bounds.high + max(bounds.high - bounds.low, REALTIME_FLOOR[name])
        value = got.metrics[name]
        if value > high:
            problems.append(f"{clip}: {name} {value:.4f} above {high:.4f}")
    new_red = sorted(set(got.red_checks) - set(own.red_checks))
    if new_red:
        problems.append(f"{clip}: new red checks {new_red}")
    return problems


def record_baseline(names: list[str] | None = None, runs: int = AA_RUNS) -> int:
    """Replay clips A/A and write this machine class's real-time bounds."""
    machine = clips.machine_class()
    baselines = load_baselines()
    run_dir = clips.new_run_dir("realtime")
    own = baselines.machine(machine)
    for clip in clips.selected_clips(names):
        digests = [
            digest.replay(clip, "realtime", run_dir / f"{clip.name}_{i}") for i in range(runs)
        ]
        own[clip.name] = realtime_bounds(digests)
        print(f"ok   {clip.name}: {json.dumps(own[clip.name].to_json()['metrics'])}", flush=True)
    save_baselines(baselines)
    print(f"wrote realtime baseline for {machine} to {BASELINE_FILE}")
    return 0
