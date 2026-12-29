"""Generate the golden fixture that holds the C++ filter for our own robot to its Python mirror."""

from __future__ import annotations

import math
import shutil
import subprocess
from dataclasses import dataclass, field, fields
from pathlib import Path

import numpy as np

from auto_battlebot.control.plant import PlantParams
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.perception.our_robot_filter import (
    KeypointFix,
    OurRobotFilter,
    OurRobotFilterConfig,
    PlantNoise,
    YawRateSample,
)

OUT_HEADER = REPO_ROOT / "tests/robot_filter/our_robot_filter_golden_data.hpp"
MK2_PLANT = REPO_ROOT / "config/robots/mr_stabs_mk2_geometry.toml"

T0 = 100.0
FRAME_DT = 1.0 / 60.0
TICK_DT = 0.01
FRAME_LATENCY_S = 0.045
END_S = 3.2
FIELD_SIZE = 4.0
MARGIN = 0.2
MAX_COAST_S = 0.2
Q_ALONG = 10.0
GYRO_TRANSPORT_S = 0.004
RECORD_STRIDE = 3
SEED = 11

GYRO_OUTAGE_S = (1.0, 1.45)
GYRO_STALL_S = (1.7, 1.78)
GYRO_REPLAYED_TICK = 60
BRIEF_FLIP_FRAMES = {30, 31}
LONG_FLIP_FRAMES = {42, 43, 44, 45}
FLIP_FRAMES_WITHOUT_GYRO = {72, 73, 74, 75}
CAMERA_OUTAGE_FRAMES = set(range(114, 132))
JUMP_FRAMES = set(range(150, 156))
JUMP_Y = 0.8

KIND_TICK = 0
KIND_MEASURED = 1
KIND_EMPTY = 2
RENDER_FIELDS = ("x", "y", "yaw", "vx", "vy", "omega", "position_sigma_m")
UPPER = [(i, j) for i in range(5) for j in range(i, 5)]


def plants() -> list[PlantParams]:
    """The shipped Mk2 plant, which has no lag, and one with lag, delay and deadband."""
    lagged = PlantParams(
        dz_lin_fwd=0.011,
        dz_lin_rev=0.025,
        dz_ang_l=0.016,
        dz_ang_r=0.024,
        k_fwd=4.9,
        k_rev=4.4,
        k_ang=31.7,
        tau_lin_a=0.149,
        tau_lin_d=0.123,
        tau_ang_a=0.174,
        tau_ang_d=0.088,
        delay_s=0.059,
    )
    return [PlantParams.from_toml(MK2_PLANT), lagged]


def filter_config(plant: PlantParams) -> OurRobotFilterConfig:
    return OurRobotFilterConfig(
        plant=plant, plant_noise=PlantNoise(q_along=Q_ALONG), max_coast_s=MAX_COAST_S
    )


@dataclass
class Event:
    kind: int
    deliver: float
    time_s: float
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    forward: float = 0.0
    yaw_command: float = 0.0
    samples: list[YawRateSample] = field(default_factory=list)


def true_rates(t: float) -> tuple[float, float]:
    """Forward speed and yaw rate of the robot, which does not follow its commands exactly."""
    return 1.2 * math.sin(2.1 * t), 9.0 * math.sin(5.0 * t) + 2.0 * math.sin(17.0 * t)


def commands(t: float) -> tuple[float, float]:
    return 0.3 * math.sin(2.1 * t + 0.2), 0.25 * math.sin(5.0 * t + 0.4)


def truth_at(times: np.ndarray) -> np.ndarray:
    """(len(times), 3) x, y, heading by fine integration."""
    step = 1e-3
    x, y, heading = -0.3, -0.2, 0.4
    path = [(x, y, heading)]
    for i in range(int(round(END_S / step)) + 1):
        v, w = true_rates(i * step)
        x += v * math.cos(heading) * step
        y += v * math.sin(heading) * step
        heading += w * step
        path.append((x, y, heading))
    grid = np.arange(len(path)) * step
    return np.stack([np.interp(times, grid, np.array(path)[:, k]) for k in range(3)], axis=1)


def frame_events(rng: np.random.Generator) -> list[Event]:
    stamps = np.arange(int((END_S - 0.1) / FRAME_DT)) * FRAME_DT
    events = []
    for k, (stamp, (x, y, heading)) in enumerate(zip(stamps, truth_at(stamps))):
        time_s = T0 + float(stamp)
        deliver = time_s + FRAME_LATENCY_S
        noise = rng.normal(0.0, [0.004, 0.004, 0.03])
        if k in CAMERA_OUTAGE_FRAMES:
            events.append(Event(KIND_EMPTY, deliver, time_s))
            continue
        if k in BRIEF_FLIP_FRAMES | LONG_FLIP_FRAMES | FLIP_FRAMES_WITHOUT_GYRO:
            heading += math.pi
        if k in JUMP_FRAMES:
            y += JUMP_Y
        yaw = heading + noise[2]
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        events.append(
            Event(KIND_MEASURED, deliver, time_s, float(x + noise[0]), float(y + noise[1]), yaw)
        )
    return events


def tick_events(rng: np.random.Generator) -> list[Event]:
    """Control ticks, each with the gyro samples that reached the host since the tick before."""
    delay = OurRobotFilterConfig(plant=PlantParams()).gyro_delay_s
    waiting: list[tuple[float, float]] = []
    events = []
    for i in range(int(round(END_S / TICK_DT))):
        t = i * TICK_DT
        if not GYRO_OUTAGE_S[0] <= t < GYRO_OUTAGE_S[1]:
            sent = t - GYRO_TRANSPORT_S
            waiting.append((sent, true_rates(sent - delay)[1] + float(rng.normal(0.0, 0.05))))
        samples: list[YawRateSample] = []
        if not GYRO_STALL_S[0] <= t < GYRO_STALL_S[1]:
            samples = [YawRateSample(t - sent, rate) for sent, rate in waiting]
            waiting.clear()
        if i == GYRO_REPLAYED_TICK:
            samples = [*samples, YawRateSample(samples[-1].age_s + 0.5 * TICK_DT, -40.0)]
        forward, yaw_command = commands(t)
        events.append(
            Event(
                KIND_TICK,
                T0 + t,
                T0 + t,
                forward=forward,
                yaw_command=yaw_command,
                samples=samples,
            )
        )
    return events


def scenario() -> list[Event]:
    rng = np.random.default_rng(SEED)
    events = frame_events(rng) + tick_events(rng)
    return sorted(events, key=lambda e: (round(e.deliver, 9), e.kind == KIND_TICK))


@dataclass
class Records:
    recorded: list[int]
    render: list[list[float]]
    state: list[list[float]]


def run_mirror(events: list[Event], plant: PlantParams) -> Records:
    half = FIELD_SIZE / 2
    mirror = OurRobotFilter(filter_config(plant), (half, half), MARGIN)
    records = Records([], [], [])
    for index, event in enumerate(events):
        if event.kind == KIND_TICK:
            mirror.predict(event.time_s, event.forward, event.yaw_command, event.samples)
            pose = mirror.coast(event.time_s)
        else:
            measured = event.kind == KIND_MEASURED
            pose = mirror.update(
                event.time_s, KeypointFix(event.x, event.y, event.yaw) if measured else None
            )
        track = mirror.track
        if pose is None or track is None or index % RECORD_STRIDE != 0:
            records.recorded.append(0)
            continue
        if event.kind != KIND_TICK:
            records.state.append(
                [
                    *(float(value) for value in track.state),
                    *(float(track.covariance[i, j]) for i, j in UPPER),
                    track.stamp,
                ]
            )
        records.recorded.append(1)
        records.render.append([float(getattr(pose, name)) for name in RENDER_FIELDS])
    return records


def emit_array(
    ctype: str, name: str, values: list[float] | list[int], per_line: int, digits: int = 17
) -> str:
    text = [f"{v:.{digits}g}" if ctype == "double" else str(int(v)) for v in values]
    body = ",\n    ".join(", ".join(text[i : i + per_line]) for i in range(0, len(text), per_line))
    return f"inline constexpr {ctype} {name}[] = {{\n    {body},\n}};\n"


def clang_format(text: str) -> str:
    """The header as scripts/lint will want it: the pinned clang-format, when installed."""
    version = (REPO_ROOT / ".llvm-version").read_text().strip()
    binary = shutil.which(f"clang-format-{version}")
    if binary is None:
        print(f"clang-format-{version} not found; the header is left unformatted")
        return text
    result = subprocess.run(
        [binary, f"--assume-filename={OUT_HEADER}"],
        input=text,
        capture_output=True,
        text=True,
        check=True,
        cwd=REPO_ROOT,
    )
    return result.stdout


def first_rows(lengths: list[int]) -> list[int]:
    """The row each case starts at when the cases are laid end to end."""
    return [sum(lengths[:case]) for case in range(len(lengths))]


def header_text() -> str:
    events = scenario()
    cases = [run_mirror(events, plant) for plant in plants()]
    samples = [sample for event in events for sample in event.samples]
    render_rows = [row for case in cases for row in case.render]
    state_rows = [row for case in cases for row in case.state]
    parts = [
        "#pragma once\n\n",
        f"// Generated by tests/fixtures/generators/{Path(__file__).name}.\n",
        "// Do not edit by hand: change the C++ filter for our robot and the Python mirror\n",
        "// together, then regenerate.\n\n",
        '#include "plant/plant_params.hpp"\n\n',
        "namespace auto_battlebot::our_robot_filter_golden {\n\n",
        f"inline constexpr double kFieldSize = {FIELD_SIZE:.17g};\n",
        f"inline constexpr double kMargin = {MARGIN:.17g};\n",
        f"inline constexpr double kMaxCoastS = {MAX_COAST_S:.17g};\n",
        f"inline constexpr double kQAlong = {Q_ALONG:.17g};\n",
        f"inline constexpr int kNumEvents = {len(events)};\n",
        f"inline constexpr int kNumCases = {len(cases)};\n",
        f"inline constexpr int kNumRecorded = {len(render_rows)};\n",
        f"inline constexpr int kNumStateRecords = {len(state_rows)};\n",
        f"inline constexpr int kRenderWidth = {len(RENDER_FIELDS)};\n",
        f"inline constexpr int kStateWidth = {len(state_rows[0])};\n",
        f"inline constexpr int kKindTick = {KIND_TICK};\n",
        f"inline constexpr int kKindMeasured = {KIND_MEASURED};\n",
        f"inline constexpr int kKindEmpty = {KIND_EMPTY};\n\n",
        "inline constexpr JigPlantParams kPlants[] = {\n",
        *(
            "{" + ", ".join(f".{f.name} = {getattr(p, f.name):.17g}" for f in fields(p)) + "},\n"
            for p in plants()
        ),
        "};\n\n",
        "// Render rows: " + ", ".join(RENDER_FIELDS) + ".\n",
        "// State rows: x, y, theta, v, w, the covariance upper triangle row by row, stamp.\n",
        "// kRecorded, kRender and kState hold one run per plant, in the order of kPlants.\n",
        "// kFirstRender and kFirstState are the rows each run starts at.\n\n",
        emit_array("int", "kEventKind", [e.kind for e in events], 24),
        emit_array("double", "kEventTime", [e.time_s for e in events], 4),
        emit_array("double", "kMeasX", [e.x for e in events], 4),
        emit_array("double", "kMeasY", [e.y for e in events], 4),
        emit_array("double", "kMeasYaw", [e.yaw for e in events], 4),
        emit_array("double", "kForward", [e.forward for e in events], 4),
        emit_array("double", "kYawCommand", [e.yaw_command for e in events], 4),
        emit_array("int", "kSampleCount", [len(e.samples) for e in events], 24),
        emit_array("double", "kSampleAge", [s.age_s for s in samples], 4),
        emit_array("double", "kSampleRate", [s.ccw_radps for s in samples], 4),
        emit_array("int", "kRecorded", [r for case in cases for r in case.recorded], 24),
        emit_array("int", "kFirstRender", first_rows([len(c.render) for c in cases]), 24),
        emit_array("int", "kFirstState", first_rows([len(c.state) for c in cases]), 24),
        emit_array("double", "kRender", [v for row in render_rows for v in row], 4, 12),
        emit_array("double", "kState", [v for row in state_rows for v in row], 4, 13),
        "\n}  // namespace auto_battlebot::our_robot_filter_golden\n",
    ]
    return clang_format("".join(parts))


def main() -> None:
    OUT_HEADER.write_text(header_text())
    print(f"wrote {OUT_HEADER}")


if __name__ == "__main__":
    main()
