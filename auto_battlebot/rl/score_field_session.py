"""Score field RL sessions with `auto_battlebot/eval/nav/`, the scorer the sim episodes use."""

from __future__ import annotations

import argparse
import csv
import math
import subprocess
from collections import Counter
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from mcap.reader import make_reader

from auto_battlebot.eval.nav.events import Event, EventKind
from auto_battlebot.eval.nav.profile import NavProfile, load_profile
from auto_battlebot.eval.nav.scorer import BoutScore, score_bout
from auto_battlebot.eval.nav.series import Interval, NavSeries, hold_last, intervals_where
from auto_battlebot.json_types import to_float
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.recording.diag_io import iter_diagnostic_statuses
from auto_battlebot.recording.mcap_io import (
    TRACKS_TOPIC,
    decode_tracks,
    iter_messages,
    iter_video_frames,
)
from auto_battlebot.recording.robot_telemetry import decode_robot_telemetry
from auto_battlebot.recording.sysid_io import ESPNOW_TELEMETRY_TOPIC

REPO = REPO_ROOT
OPPONENT_LABELS = ("mrs_buff_mk3", "opponent")
VIDEO_FPS = 60.0
CLIP_SPEED = 0.5
CLIP_PRE_S = 1.5
CLIP_POST_S = 1.5
CLIP_WIDTH = 960
CLIP_CROP = 0.5
FONT = cv2.FONT_HERSHEY_SIMPLEX


@dataclass(frozen=True)
class Session:
    """One recording as scorer input, with seconds counted from its first message."""

    path: Path
    start_ns: int
    series: NavSeries
    intervals: list[Interval]
    our_pixel: np.ndarray
    opponent_pixel: np.ndarray
    arming_recorded: bool


@dataclass
class _Samples:
    """Timestamped rows of one recorded signal."""

    t_s: list[float] = field(default_factory=list)
    rows: list[tuple[float, ...]] = field(default_factory=list)

    def add(self, t_s: float, *row: float) -> None:
        self.t_s.append(t_s)
        self.rows.append(row)

    def times(self) -> np.ndarray:
        return np.array(self.t_s)

    def column(self, index: int) -> np.ndarray:
        return np.array([row[index] for row in self.rows], dtype=float)


def recording_start_ns(path: Path) -> int:
    with open(path, "rb") as f:
        summary = make_reader(f).get_summary()
    assert summary is not None and summary.statistics is not None, f"{path} has no summary"
    return int(summary.statistics.message_start_time)


def load_tracks(path: Path, start_ns: int) -> tuple[_Samples, tuple[float, float]]:
    """Rows of both poses and pixels, NaN where a robot is untracked, and the arena half size."""
    samples = _Samples()
    sizes: Counter[tuple[float, float]] = Counter()
    absent = (math.nan,) * 3
    for _, log_time_ns, data in iter_messages(path, [TRACKS_TOPIC]):
        tracks = decode_tracks(data)
        if tracks.field_x > 0 and tracks.field_y > 0:
            sizes[(tracks.field_x / 2, tracks.field_y / 2)] += 1
        live = [r for r in tracks.robots if not r.stale]
        ours = next((r for r in live if r.ours), None)
        theirs = next((r for r in live if not r.ours and r.label in OPPONENT_LABELS), None)
        row: tuple[float, ...] = ()
        for robot in (ours, theirs):
            row += (robot.x, robot.y, robot.yaw) if robot else absent
        for robot in (ours, theirs):
            row += robot.image if robot and robot.image else absent[:2]
        samples.add((log_time_ns - start_ns) / 1e9, *row)
    arena = sizes.most_common(1)[0][0] if sizes else (math.nan, math.nan)
    return samples, arena


def load_robot_state(path: Path, start_ns: int) -> _Samples:
    """Rows of driving (armed, SA on, ESP-NOW command applied), upside down and guard scale."""
    samples = _Samples()
    for _, log_time_ns, data in iter_messages(path, [ESPNOW_TELEMETRY_TOPIC]):
        row = decode_robot_telemetry(data)
        driving = all(row.get(k) is True for k in ("armed", "autonomy_enabled", "espnow_active"))
        guard = row.get("guard_scale")
        samples.add(
            (log_time_ns - start_ns) / 1e9,
            float(driving),
            float(row.get("is_upside_down") is True),
            math.nan if guard is None else to_float(guard, "guard_scale"),
        )
    return samples


def load_diagnostics(path: Path, start_ns: int) -> tuple[_Samples, _Samples, bool]:
    """Autonomy switch rows, requested command rows, and whether the arena is free of hazards."""
    switch, command = _Samples(), _Samples()
    hazard_counts = []
    for log_time_ns, status in iter_diagnostic_statuses(path):
        t_s = (log_time_ns - start_ns) / 1e9
        values = status["values"]
        if status["hardware_id"] == "runner" and status["name"] == "runner":
            switch.add(t_s, float(to_float(values.get("autonomy_on_s", 0)) > 0))
        elif status["name"] == "process" and "linear_x_in" in values:
            command.add(t_s, to_float(values["linear_x_in"]), to_float(values["angular_z_in"]))
        elif status["hardware_id"] == "hazards" and "static_count" in values:
            hazard_counts.append(to_float(values["static_count"]))
    return switch, command, bool(hazard_counts) and max(hazard_counts) == 0


def load_session(path: Path, profile: NavProfile) -> Session:
    start_ns = recording_start_ns(path)
    tracks, arena = load_tracks(path, start_ns)
    if not tracks.rows:
        raise ValueError(f"{path} carries no {TRACKS_TOPIC}; there is nothing to score")
    robot = load_robot_state(path, start_ns)
    switch, command, no_hazards = load_diagnostics(path, start_ns)
    gate = robot if robot.rows else switch
    max_gap_s = profile.sampling.max_sample_s
    t_s = tracks.times()
    rows = np.array(tracks.rows)
    commands = np.array(command.rows).reshape(-1, 2)
    series = NavSeries(
        t_s=t_s,
        our_pose=rows[:, 0:3],
        opponent_pose=rows[:, 3:6],
        arena_half_m=arena,
        command=hold_last(t_s, command.times(), commands, max_gap_s) if command.rows else None,
        upside_down=hold_last(t_s, robot.times(), robot.column(1), max_gap_s)
        if robot.rows
        else None,
        guard_scale=hold_last(t_s, robot.times(), robot.column(2), max_gap_s)
        if robot.rows
        else None,
        holes=np.empty((0, 3)) if no_hazards else None,
    )
    return Session(
        path=path,
        start_ns=start_ns,
        series=series,
        intervals=intervals_where(gate.times(), gate.column(0) > 0, max_gap_s) if gate.rows else [],
        our_pixel=rows[:, 6:8],
        opponent_pixel=rows[:, 8:10],
        arming_recorded=bool(robot.rows),
    )


def score(session: Session, profile: NavProfile) -> BoutScore:
    """The recording's autonomous intervals as one unit."""
    return score_bout(session.path.stem, session.series, session.intervals, profile)


def print_score(session: Session, result: BoutScore) -> None:
    active_s = sum(i.end_s - i.start_s for i in session.intervals)
    print(f"\n{session.path.name}  {result.totals.metric_version}")
    print(f"  autonomous          {active_s:.1f} s in {len(session.intervals)} intervals")
    if not session.arming_recorded:
        print("  no robot telemetry: gated on the autonomy switch alone, arming unknown")
    for m in result.totals.metrics:
        rate = f"{m.numerator / m.denominator:9.3f}" if m.denominator > 0 else "  unknown"
        print(
            f"  {m.name:<26}{rate} {m.units:<9}"
            f" {m.numerator:8.2f} / {m.denominator:7.2f}  {m.better.value}"
        )
    print(
        "\n  event          elapsed s  wall clock    active s  credit s  min dist m"
        "  our bearing  their bearing"
    )
    for e in result.events:
        wall = datetime.fromtimestamp(session.start_ns / 1e9 + e.start_s)
        print(
            f"  {e.kind.value:<13}  {e.start_s:9.2f}  {wall.strftime('%H:%M:%S.%f')[:-3]}"
            f"  {e.active_s:8.2f}  {e.credited_s:8.2f}  {e.closest_m:10.2f}"
            f"  {e.our_bearing_deg:10.0f}d  {e.their_bearing_deg:12.0f}d"
            f"{'  wedge in edge gap' if e.wedge_in_edge_gap else ''}"
        )


def render_clips(session: Session, events: list[Event], out_dir: Path) -> None:
    """Write one slowed, cropped clip per event plus review.csv."""
    out_dir.mkdir(parents=True, exist_ok=True)
    clips = [(e, out_dir / f"{e.kind.value}_{e.start_s:07.2f}s.mp4") for e in events]
    last_t = max(e.end_s for e in events) + CLIP_POST_S
    encoders: dict[int, subprocess.Popen] = {}
    crops: dict[int, tuple[int, int]] = {}
    track_t = session.series.t_s
    for stamp_ns, frame in iter_video_frames(session.path):
        t = (stamp_ns - session.start_ns) / 1e9
        if t > last_t:
            break
        for i, (e, clip_path) in enumerate(clips):
            if not e.start_s - CLIP_PRE_S <= t <= e.end_s + CLIP_POST_S:
                if i in encoders and t > e.end_s + CLIP_POST_S:
                    close(encoders.pop(i))
                continue
            fh, fw = frame.shape[:2]
            if i not in crops:
                crops[i] = crop_origin(session, e.start_s, fw, fh)
            x0, y0 = crops[i]
            crop = frame[y0 : y0 + int(fh * CLIP_CROP), x0 : x0 + int(fw * CLIP_CROP)]
            scale = CLIP_WIDTH / crop.shape[1]
            img = cv2.resize(crop, (CLIP_WIDTH, int(crop.shape[0] * scale) // 2 * 2))
            h, w = img.shape[:2]
            row = max(int(np.searchsorted(track_t, t, side="right")) - 1, 0)
            for (u, v), color, name in (
                (session.our_pixel[row], (40, 40, 230), "ours"),
                (session.opponent_pixel[row], (230, 160, 20), "opp"),
            ):
                if not math.isnan(u):
                    center = (int((u * fw - x0) * scale), int((v * fh - y0) * scale))
                    cv2.circle(img, center, 50, color, 2, cv2.LINE_AA)
                    offset = (center[0] - 20, center[1] + (-58 if name == "ours" else 72))
                    cv2.putText(img, name, offset, FONT, 0.6, color, 2, cv2.LINE_AA)
            if e.start_s <= t <= e.end_s:
                cv2.rectangle(img, (0, 0), (w - 1, h - 1), (0, 0, 255), 8)
            label = (
                f"{e.kind.value.upper()}  elapsed {e.start_s:.2f}s  "
                f"t {t - e.start_s:+.2f}s  "
                f"dist {e.closest_m:.2f}m  their bearing {e.their_bearing_deg:.0f}d  "
                f"{CLIP_SPEED:g}x"
            )
            cv2.rectangle(img, (0, 0), (w, 30), (0, 0, 0), -1)
            cv2.putText(img, label, (8, 21), FONT, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
            if i not in encoders:
                encoders[i] = open_encoder(clip_path, w, h)
            stdin = encoders[i].stdin
            assert stdin is not None
            stdin.write(img.tobytes())
    for encoder in encoders.values():
        close(encoder)

    with open(out_dir / "review.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            ["clip", "kind", "elapsed_s", "dist_m", "their_bearing_deg", "confirmed", "notes"]
        )
        for e, clip_path in clips:
            writer.writerow(
                [
                    clip_path.name,
                    e.kind.value,
                    f"{e.start_s:.2f}",
                    f"{e.closest_m:.2f}",
                    f"{e.their_bearing_deg:.0f}",
                    "",
                    "",
                ]
            )
    print(f"\n  wrote {len(clips)} clips and review.csv to {out_dir}")


def crop_origin(session: Session, t: float, fw: int, fh: int) -> tuple[int, int]:
    """Top-left pixel of a CLIP_CROP window centered between the robots at time t."""
    row = max(int(np.searchsorted(session.series.t_s, t, side="right")) - 1, 0)
    pixels = np.stack([session.our_pixel[row], session.opponent_pixel[row]])
    pixels = pixels[np.isfinite(pixels).all(axis=1)]
    u, v = pixels.mean(axis=0) if len(pixels) else (0.5, 0.5)
    cw, ch = int(fw * CLIP_CROP), int(fh * CLIP_CROP)
    x0 = int(np.clip(u * fw - cw / 2, 0, fw - cw))
    y0 = int(np.clip(v * fh - ch / 2, 0, fh - ch))
    return x0, y0


def open_encoder(path: Path, width: int, height: int) -> subprocess.Popen:
    cmd = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo"]
    cmd += ["-pix_fmt", "bgr24", "-s", f"{width}x{height}", "-r", f"{VIDEO_FPS * CLIP_SPEED:g}"]
    cmd += ["-i", "pipe:0", "-c:v", "libx264", "-preset", "veryfast", "-crf", "20"]
    cmd += ["-pix_fmt", "yuv420p", str(path)]
    return subprocess.Popen(cmd, stdin=subprocess.PIPE)


def close(encoder: subprocess.Popen) -> None:
    assert encoder.stdin is not None
    encoder.stdin.close()
    encoder.wait()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("recordings", nargs="+", type=Path)
    parser.add_argument("--profile", default="mr_stabs_mk2", help="nav scoring profile")
    parser.add_argument(
        "--clips",
        nargs="+",
        choices=[k.value for k in EventKind],
        help="render a review clip per event of these kinds into --clips-dir/<recording>/",
    )
    parser.add_argument("--clips-dir", type=Path, default=REPO / "data/rl/field_clips")
    args = parser.parse_args()
    profile = load_profile(args.profile)
    for path in args.recordings:
        session = load_session(path, profile)
        result = score(session, profile)
        print_score(session, result)
        selected = [e for e in result.events if args.clips and e.kind.value in args.clips]
        if selected:
            render_clips(session, selected, args.clips_dir / path.stem)


if __name__ == "__main__":
    main()
