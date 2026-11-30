"""Fit the sensing model the RL environment and the lockstep sim sample from."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from enum import Enum
from pathlib import Path

import numpy as np
import tomli_w

from auto_battlebot.json_types import ParsedTable, ParsedValue, as_dict, as_float, as_list, as_str
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.perception.sensing_model import SPEC_VERSION, SensingModelFile
from auto_battlebot.perception.sysid_sessions import OUT as OPPONENT_OUT
from auto_battlebot.recording.mcap_io import decode_json, iter_messages

OUTPUT = REPO_ROOT / "simulation/sensing_models/provisional.toml"
REPORT = REPO_ROOT / "data/sim_assets/fit_report.json"
REPLAYS = OPPONENT_OUT / "replays"

FRAME_HZ = 30.0
FRAME_S = 1.0 / FRAME_HZ
SIM_FRAME_HZ = 60.0
LATENCY_S = 0.063
SPEED_BINS = [0.0, 0.25, 0.5, 1.0, 1.5]
ROBOT_DISTANCE_BINS = [0.0, 0.05, 0.2, 0.5]
WALL_DISTANCE_BINS = [0.0, 0.15, 0.3]
QUANTILES = [0.0, 0.01, 0.05, 0.1, 0.25, 0.5, 0.75, 0.9, 0.95, 0.99, 1.0]
MIN_CELL_SAMPLES = 30
MAX_SPAN_S = 20.0
GAP_MIN_FRAMES = 2.5
JITTER_HALF = 3
FLIP_RAD = math.radians(150.0)
MAX_FLIPPED_RUN_S = 1.0
MIN_ROLE_JUMPS = 10
RADIUS_BY_LABEL = {"mrs_buff_mk3": 0.119, "mr_stabs_mk2": 0.074, "house_bot": 0.146}
DEFAULT_RADIUS_M = 0.12
RANDOMIZATION: dict[str, float | list[float]] = {
    "frame_rate_hz": [30.0, 60.0],
    "latency_s": [0.04, 0.08],
    "frame_drop_scale": [0.5, 2.0],
    "error_scale": [0.7, 1.5],
    "offset_sigma_m": 0.0,
    "flip_scale": [0.5, 5.0],
    "dropout_stretch": [0.7, 2.0],
    "ekf_sigma_scale": [0.5, 1.5],
    "ekf_tau_scale": [0.5, 2.0],
}


def _robust(x: np.ndarray) -> float:
    return float(1.4826 * np.median(np.abs(x - np.median(x)))) if x.size else float("nan")


def _wrap(a: np.ndarray) -> np.ndarray:
    return np.asarray(np.angle(np.exp(1j * a)))


def _r(x: float, digits: int = 5) -> float:
    return round(float(x), digits)


def _windows(t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Measurements with JITTER_HALF contiguous neighbours on each side."""
    k = JITTER_HALF
    offsets = np.concatenate([np.arange(-k, 0), np.arange(1, k + 1)])
    if t.size < 2 * k + 1:
        return np.zeros(0, int), np.zeros((0, 2 * k), int)
    run = np.concatenate([[0], np.cumsum(np.diff(t) >= 1.5 * FRAME_S)])
    centres = np.arange(k, t.size - k)
    centres = centres[run[centres - k] == run[centres + k]]
    return centres, centres[:, None] + offsets[None, :]


def _fit(
    t: np.ndarray, centres: np.ndarray, idx: np.ndarray, values: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Least-squares quadratic through each centre's neighbours (`values`, one row per centre)."""
    dt = t[idx] - t[centres][:, None]
    design = np.stack([np.ones_like(dt), dt, dt * dt], axis=-1)
    gram_inv = np.linalg.inv(np.einsum("cni,cnj->cij", design, design))
    coef = np.einsum("cij,cnj,cn->ci", gram_inv, design, values)
    return coef[:, 0], coef[:, 1], gram_inv[:, 0, 0]


def jitter_noise(
    tracks: list[Track],
) -> tuple[dict[str, ParsedValue], dict[str, ParsedValue]]:
    """Body-frame position and heading jitter by speed bin, from the opponent measurements."""
    along_all, cross_all, herr_all, speed_all, hspeed_all = [], [], [], [], []
    for tr in tracks:
        if tr.role is not Role.OPPONENT or tr.x is None or tr.y is None:
            continue
        centres, idx = _windows(tr.stamps)
        if centres.size == 0:
            continue
        x_fit, vx, h = _fit(tr.stamps, centres, idx, tr.x[idx])
        y_fit, vy, _ = _fit(tr.stamps, centres, idx, tr.y[idx])
        scale = 1.0 / np.sqrt(1.0 + h)
        ex = (tr.x[centres] - x_fit) * scale
        ey = (tr.y[centres] - y_fit) * scale
        yaw = tr.yaw[centres]
        c, sn = np.cos(yaw), np.sin(yaw)
        along_all.append(c * ex + sn * ey)
        cross_all.append(-sn * ex + c * ey)
        speed = np.hypot(vx, vy)
        speed_all.append(speed)

        yaw_fit, _, _ = _fit(tr.stamps, centres, idx, _wrap(tr.yaw[idx] - yaw[:, None]))
        herr = _wrap(-yaw_fit) * scale
        window = centres[:, None] + np.arange(-JITTER_HALF, JITTER_HALF)[None, :]
        jumps = (np.abs(_wrap(np.diff(tr.yaw)))[window] > FLIP_RAD).any(axis=1)
        keep = ~jumps & (np.abs(herr) < math.pi / 2)
        herr_all.append(herr[keep])
        hspeed_all.append(speed[keep])

    along = np.concatenate(along_all)
    cross = np.concatenate(cross_all)
    speed = np.concatenate(speed_all)
    herr = np.concatenate(herr_all)
    hspeed = np.concatenate(hspeed_all)

    edges = SPEED_BINS + [math.inf]
    zeros = [0.0] * len(SPEED_BINS)
    sigma_along, sigma_cross, sigma_rad, samples, heading_samples = [], [], [], [], []
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = (speed >= lo) & (speed < hi)
        mh = (hspeed >= lo) & (hspeed < hi)
        if m.sum() < MIN_CELL_SAMPLES:
            m = np.ones_like(m)
        if mh.sum() < MIN_CELL_SAMPLES:
            mh = np.ones_like(mh)
        sigma_along.append(_r(_robust(along[m])))
        sigma_cross.append(_r(_robust(cross[m])))
        sigma_rad.append(_r(_robust(herr[mh])))
        samples.append(int(((speed >= lo) & (speed < hi)).sum()))
        heading_samples.append(int(((hspeed >= lo) & (hspeed < hi)).sum()))
    position: dict[str, ParsedValue] = {
        "sigma_along_m": sigma_along,
        "sigma_cross_m": sigma_cross,
        "bias_along_m": zeros,
        "bias_along_reverse_m": zeros,
        "bias_cross_m": zeros,
    }
    report: dict[str, ParsedValue] = {
        "position_samples_by_speed_bin": samples,
        "heading_samples_by_speed_bin": heading_samples,
        "position": position,
        "heading_sigma_rad": sigma_rad,
        "speed_quantiles_mps": [_r(q, 3) for q in np.quantile(speed, [0.5, 0.9, 0.99])],
    }
    return {"position": position, "heading_sigma_rad": sigma_rad}, report


class Role(str, Enum):
    OURS = "ours"
    OPPONENT = "opponent"


@dataclass
class Track:
    """One robot's measurement stream in one replay."""

    run: str
    role: Role
    track_id: str
    stamps: np.ndarray
    yaw: np.ndarray
    x: np.ndarray | None
    y: np.ndarray | None


@dataclass
class Scene:
    """Rendered robot positions and field size over one replay, for the dropout context."""

    stamps: np.ndarray
    ids: list[str]
    xy: np.ndarray
    radius: np.ndarray
    half_extent: np.ndarray

    def context(self, track_id: str, t: float) -> tuple[float, float]:
        """Edge-to-edge distance to the nearest other robot and distance to the nearest wall."""
        k = int(np.clip(np.searchsorted(self.stamps, t), 0, len(self.stamps) - 1))
        if k > 0 and abs(self.stamps[k - 1] - t) < abs(self.stamps[k] - t):
            k -= 1
        i = self.ids.index(track_id)
        me = self.xy[k, i]
        if np.any(np.isnan(me)):
            return math.inf, math.inf
        wall = float(np.max([0.0, np.min(self.half_extent[k] - np.abs(me))]))
        others = [
            float(np.hypot(*(self.xy[k, j] - me)) - self.radius[i] - self.radius[j])
            for j in range(len(self.ids))
            if j != i and not np.any(np.isnan(self.xy[k, j]))
        ]
        return (max(0.0, min(others)) if others else math.inf), wall


def load_replay(mcap: Path) -> tuple[list[Track], Scene]:
    run = mcap.stem
    opp: dict[str, list[tuple[float, ...]]] = {}
    ours: list[tuple[float, ...]] = []
    for _topic, log_ns, data in iter_messages(mcap, ["/diagnostics/kalman_motion_estimator"]):
        msg = decode_json(data)
        heading = msg.get("our_heading")
        if heading and not as_dict(heading, "our_heading")["held"]:
            values = as_dict(as_dict(heading, "our_heading")["values"], "values")
            stamp = log_ns / 1e9 - as_float(values["stamp_age_s"], "stamp_age_s")
            yaw = math.radians(as_float(values["measured_yaw_deg"], "measured_yaw_deg"))
            ours.append((stamp, yaw, math.nan, math.nan))
        for key, raw in msg.items():
            if not key.startswith("opponent_measurement_THEIR_ROBOT"):
                continue
            entry = as_dict(raw, key)
            if entry["held"]:
                continue
            values = as_dict(entry["values"], "values")
            if int(as_float(values["keypoint"], "keypoint")) != 1:
                continue
            opp.setdefault(key[len("opponent_measurement_") :], []).append(
                tuple(as_float(values[k], k) for k in ("stamp", "yaw", "x", "y"))
            )
    tracks = [_track(run, Role.OURS, "our_robot_1", ours)]
    tracks += [_track(run, Role.OPPONENT, fid.lower(), rows) for fid, rows in sorted(opp.items())]

    stamps: list[float] = []
    frames: list[dict[str, tuple[float, float, str]]] = []
    half: list[tuple[float, float]] = []
    for _topic, log_ns, data in iter_messages(mcap, ["/status/tracks"]):
        msg = decode_json(data)
        stamps.append(log_ns / 1e9)
        robots = [as_dict(r, "robot") for r in as_list(msg["robots"], "robots")]
        frames.append(
            {
                as_str(r["id"], "id"): (
                    as_float(r["x"], "x"),
                    as_float(r["y"], "y"),
                    as_str(r.get("label", ""), "label"),
                )
                for r in robots
            }
        )
        half.append(
            (0.5 * as_float(msg["field_x"], "field_x"), 0.5 * as_float(msg["field_y"], "field_y"))
        )
    ids = sorted({i for f in frames for i in f})
    xy = np.full((len(frames), len(ids), 2), np.nan)
    labels: dict[str, str] = {}
    for k, f in enumerate(frames):
        for rid, (x, y, label) in f.items():
            xy[k, ids.index(rid)] = (x, y)
            labels[rid] = label
    radius = np.array([RADIUS_BY_LABEL.get(labels.get(i, ""), DEFAULT_RADIUS_M) for i in ids])
    scene = Scene(np.array(stamps), ids, xy, radius, np.array(half))
    return [t for t in tracks if t.track_id in ids and t.stamps.size > 1], scene


def drop_repeated_measurements(a: np.ndarray) -> np.ndarray:
    kept: np.ndarray = a[np.concatenate([[True], np.diff(a[:, 0]) > 0.010])]
    return kept


def _track(run: str, role: Role, track_id: str, rows: list[tuple[float, ...]]) -> Track:
    if not rows:
        return Track(run, role, track_id, *np.zeros((4, 0)))
    a = np.array(sorted(rows))
    a = drop_repeated_measurements(a)
    if role is Role.OURS:
        return Track(run, role, track_id, a[:, 0], a[:, 1], None, None)
    return Track(run, role, track_id, a[:, 0], a[:, 1], a[:, 2], a[:, 3])


@dataclass(frozen=True)
class FlipStats:
    flipped_s: list[float]
    measured_s: float
    jumps: int


@dataclass
class Spans:
    """Measured runs and dropped gaps of one role, with the context at each span's start."""

    measured_s: list[float]
    measured_ctx: list[tuple[float, float]]
    dropped_s: list[float]
    dropped_ctx: list[tuple[float, float]]


def spans(tracks: list[Track], scenes: dict[str, Scene]) -> Spans:
    out = Spans([], [], [], [])
    for tr in tracks:
        scene = scenes[tr.run]
        t = tr.stamps
        d = np.diff(t)
        gap = np.flatnonzero(d > GAP_MIN_FRAMES * FRAME_S)
        starts = np.concatenate([[0], gap + 1])
        ends = np.concatenate([gap, [len(t) - 1]])
        for a, b in zip(starts, ends):
            out.measured_s.append(min(MAX_SPAN_S, float(t[b] - t[a] + FRAME_S)))
            out.measured_ctx.append(scene.context(tr.track_id, float(t[a])))
        for g in gap:
            out.dropped_s.append(min(MAX_SPAN_S, float(d[g] - FRAME_S)))
            out.dropped_ctx.append(scene.context(tr.track_id, float(t[g])))
    return out


def _cell(ctx: tuple[float, float]) -> tuple[int, int]:
    robot, wall = ctx
    i = int(np.searchsorted(ROBOT_DISTANCE_BINS, robot, side="right") - 1)
    j = int(np.searchsorted(WALL_DISTANCE_BINS, wall, side="right") - 1)
    return i, j


def conditioned_table(
    durations: list[float], contexts: list[tuple[float, float]]
) -> tuple[list[list[float]], list[int], list[str]]:
    """Quantile rows per (robot bin, wall bin) cell, row-major, with the borrowing rule."""
    nr, nw = len(ROBOT_DISTANCE_BINS), len(WALL_DISTANCE_BINS)
    by_cell: dict[tuple[int, int], list[float]] = {(i, j): [] for i in range(nr) for j in range(nw)}
    for d, ctx in zip(durations, contexts):
        by_cell[_cell(ctx)].append(d)
    pooled = np.array(durations)
    rows, counts, borrowed = [], [], []
    for i in range(nr):
        for j in range(nw):
            own = by_cell[(i, j)]
            counts.append(len(own))
            pool = list(own)
            how = ""
            if len(pool) < MIN_CELL_SAMPLES:
                pool += [x for jj in (j - 1, j + 1) if 0 <= jj < nw for x in by_cell[(i, jj)]]
                how = "wall"
            if len(pool) < MIN_CELL_SAMPLES:
                pool += [x for ii in (i - 1, i + 1) if 0 <= ii < nr for x in by_cell[(ii, j)]]
                how = "robot"
            values = np.array(pool) if len(pool) >= MIN_CELL_SAMPLES else pooled
            if len(pool) < MIN_CELL_SAMPLES:
                how = "pooled"
            if how:
                borrowed.append(f"robot{i}_wall{j}:{how}")
            rows.append([_r(q, 4) for q in np.quantile(values, QUANTILES)])
    return rows, counts, borrowed


def replay_flips(tracks: list[Track]) -> FlipStats:
    """Heading jumps past FLIP_RAD between contiguous measurements, with flipped and normal runs."""
    flipped_s: list[float] = []
    measured_s = 0.0
    jump_count = 0
    for tr in tracks:
        t, yaw = tr.stamps, tr.yaw
        if t.size < 2:
            continue
        d = np.diff(t)
        contiguous = d < 1.5 * FRAME_S
        measured_s += float(d[contiguous].sum())
        jumps = np.flatnonzero(contiguous & (np.abs(_wrap(np.diff(yaw))) > FLIP_RAD))
        jump_count += len(jumps)
        k = 0
        while k + 1 < len(jumps):
            a, b = jumps[k], jumps[k + 1]
            if t[b + 1] - t[a + 1] <= MAX_FLIPPED_RUN_S and np.all(contiguous[a:b]):
                flipped_s.append(float(t[b + 1] - t[a + 1]))
                k += 2
            else:
                k += 1
    return FlipStats(flipped_s=flipped_s, measured_s=measured_s, jumps=jump_count)


def flip_runs_table(flipped_s: list[float], onset_per_s: float) -> dict[str, ParsedValue]:
    """Bursty flip tables: flipped-run quantiles from data, normal runs exponential."""
    mean_normal = 1.0 / onset_per_s
    q = np.array(QUANTILES)
    normal = -np.log(1.0 - np.minimum(q, 0.999)) * mean_normal
    normal[0] = FRAME_S
    return {
        "quantiles": QUANTILES,
        "normal_s": [_r(x, 4) for x in np.maximum.accumulate(np.maximum(normal, FRAME_S))],
        "flipped_s": [_r(x, 4) for x in np.quantile(flipped_s, QUANTILES)],
    }


def main() -> None:
    mcaps = sorted(REPLAYS.glob("*_KALMAN.mcap"))
    if not mcaps:
        raise SystemExit(f"no KALMAN replays under {REPLAYS}; run run_replays.py --mode KALMAN")
    tracks: list[Track] = []
    scenes: dict[str, Scene] = {}
    for mcap in mcaps:
        tr, scene = load_replay(mcap)
        tracks += tr
        scenes[mcap.stem] = scene
    noise, noise_report = jitter_noise(tracks)

    roles_report: dict[str, ParsedValue] = {}
    report: dict[str, ParsedValue] = {
        "replays": [m.stem for m in mcaps],
        "noise": noise_report,
        "roles": roles_report,
    }
    all_flips = replay_flips(tracks)
    flipped_s = all_flips.flipped_s
    pooled_onset = 0.5 * all_flips.jumps / all_flips.measured_s
    report["flips"] = {
        "replay_jumps": all_flips.jumps,
        "replay_flipped_runs": len(flipped_s),
        "flipped_run_quantiles_s": [_r(q, 4) for q in np.quantile(flipped_s, QUANTILES)],
        "pooled_onsets_per_s": _r(pooled_onset),
    }
    robots: dict[str, ParsedValue] = {}
    for role in Role:
        role_tracks = [t for t in tracks if t.role == role]
        sp = spans(role_tracks, scenes)
        m_rows, m_counts, m_borrow = conditioned_table(sp.measured_s, sp.measured_ctx)
        d_rows, d_counts, d_borrow = conditioned_table(sp.dropped_s, sp.dropped_ctx)
        flips = replay_flips(role_tracks)
        onset = (
            0.5 * flips.jumps / flips.measured_s if flips.jumps >= MIN_ROLE_JUMPS else pooled_onset
        )
        robots[role.value] = {
            "speed_bins_mps": SPEED_BINS,
            "position": noise["position"],
            "heading": {
                "sigma_rad": noise["heading_sigma_rad"],
                "flip_model": "bursty",
                "flip_runs": flip_runs_table(flipped_s, onset),
            },
            "dropout": {
                "robot_distance_bins_m": ROBOT_DISTANCE_BINS,
                "wall_distance_bins_m": WALL_DISTANCE_BINS,
                "quantiles": QUANTILES,
                "measured_s": m_rows,
                "dropped_s": d_rows,
                "borrowed": sorted(set(m_borrow) | set(d_borrow)),
            },
        }
        roles_report[role.value] = {
            "tracks": len(role_tracks),
            "measured_runs_per_cell": m_counts,
            "dropped_gaps_per_cell": d_counts,
            "borrowed_measured": m_borrow,
            "borrowed_dropped": d_borrow,
            "pooled_gap_quantiles_s": [_r(q, 4) for q in np.quantile(sp.dropped_s, QUANTILES)],
            "clipped_spans": int(sum(x >= MAX_SPAN_S for x in sp.measured_s + sp.dropped_s)),
            "measured_fraction": _r(sum(sp.measured_s) / (sum(sp.measured_s) + sum(sp.dropped_s))),
            "heading_jumps": flips.jumps,
            "flip_onsets_per_s": _r(onset),
            "onset_pooled": flips.jumps < MIN_ROLE_JUMPS,
        }

    model: dict[str, ParsedValue] = {
        "spec_version": SPEC_VERSION,
        "venue": "provisional",
        "note": (
            "Provisional until the test-box sessions: everything from the NHRL May and MassD "
            "KALMAN replays. Noise is opponent frame-to-frame jitter with no truth, used for both "
            "roles; bias not measured (zero). Dropouts, flip onsets and flipped runs from the "
            "same replays. Latency nominal (not measured), frame drops not measured, "
            "randomization ranges from the plan. Generated by "
            "auto_battlebot/rl/fit_sensing_model.py."
        ),
        "fitted_from": report["replays"],
        "frame_rate_hz": SIM_FRAME_HZ,
        "latency_s": LATENCY_S,
        "frame_drop_prob": 0.0,
        "robots": robots,
        "randomization": RANDOMIZATION,
    }
    SensingModelFile.from_dict(model, "fit output")
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(tomli_w.dumps(model))
    REPORT.parent.mkdir(parents=True, exist_ok=True)
    REPORT.write_text(json.dumps(report, indent=1))
    print(f"wrote {OUTPUT.relative_to(REPO_ROOT)} and {REPORT.relative_to(REPO_ROOT)}")
    print(json.dumps(_summary(report), indent=1))


def _summary(report: ParsedTable) -> dict[str, ParsedValue]:
    roles = {
        role: {k: v for k, v in as_dict(r, role).items() if not k.startswith("borrowed")}
        for role, r in as_dict(report["roles"], "roles").items()
    }
    return {
        "replays": len(as_list(report["replays"], "replays")),
        "roles": roles,
        "flips": report["flips"],
        "noise": report["noise"],
    }


if __name__ == "__main__":
    main()
