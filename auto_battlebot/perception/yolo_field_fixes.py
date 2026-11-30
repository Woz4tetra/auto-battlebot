"""YOLO robot detections as field-frame position fixes for the sysid tag smoother."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np
import pandas as pd
from scipy.optimize import least_squares

from auto_battlebot.json_types import JsonObject

FIX_COLUMNS = ["stamp_ns", "x", "y", "yaw", "conf"]
HALF_FRAME_NS = 8_400_000


UpFromCameraAt = Callable[[np.ndarray], np.ndarray]


@dataclass(frozen=True)
class YoloFixSettings:
    gate_margin: float = 1.3
    min_conf: float = 0.5
    size_gate_inlier_radius_m: float = 0.03
    offsets_ms: tuple[int, ...] = tuple(range(-60, 61, 4))
    tag_pair_max_offset_ns: int = 20_000_000
    tag_dropout_min_gap_ns: int = 100_000_000
    upright_tilt_limit_deg: float = 15.0


@dataclass
class YoloCalibration:
    offset_ns: int
    plane_height_m: float
    axle_offset_m: float
    sigma_along_m: float
    sigma_across_m: float
    sigma_yaw_rad: float
    box_diag_px: tuple[float, float]
    keypoint_sep_m: tuple[float, float]
    pairs: int
    position_error_mm: dict[str, float]
    yaw_error_deg: dict[str, float]
    plot_samples: dict[str, np.ndarray] = field(default_factory=dict, repr=False)

    def as_dict(self) -> JsonObject:
        return {
            "offset_ms": self.offset_ns / 1e6,
            "plane_height_m": self.plane_height_m,
            "axle_offset_m": self.axle_offset_m,
            "sigma_along_mm": 1e3 * self.sigma_along_m,
            "sigma_across_mm": 1e3 * self.sigma_across_m,
            "sigma_yaw_deg": float(np.degrees(self.sigma_yaw_rad)),
            "box_diag_px": list(self.box_diag_px),
            "keypoint_sep_m": list(self.keypoint_sep_m),
            "pairs": self.pairs,
            "position_error_mm": {k: v for k, v in self.position_error_mm.items()},
            "yaw_error_deg": {k: v for k, v in self.yaw_error_deg.items()},
        }


def _wrap(a: np.ndarray) -> np.ndarray:
    return np.asarray((a + np.pi) % (2.0 * np.pi) - np.pi)


def _project(
    u: np.ndarray, v: np.ndarray, k_inv: np.ndarray, up_from_camera: np.ndarray, height: float
) -> tuple[np.ndarray, np.ndarray]:
    """Pixels onto the plane z = ``height`` of the up frame, one camera pose per pixel."""
    if up_from_camera.shape != (len(u), 4, 4):
        raise ValueError(f"up_from_camera must be ({len(u)}, 4, 4), got {up_from_camera.shape}")
    rays_cam = k_inv @ np.vstack([u, v, np.ones_like(u)])
    rays = np.einsum("nij,jn->ni", up_from_camera[:, :3, :3], rays_cam)
    origin = up_from_camera[:, :3, 3]
    scale = (height - origin[:, 2]) / rays[:, 2]
    return origin[:, 0] + scale * rays[:, 0], origin[:, 1] + scale * rays[:, 1]


def project_detections(
    det: pd.DataFrame,
    camera_matrix: np.ndarray,
    up_from_camera: np.ndarray,
    plane_height_m: float,
    axle_offset_m: float,
) -> dict[str, np.ndarray]:
    """Axle-centre x, y, heading and keypoint separation for each detection row."""
    k_inv = np.linalg.inv(camera_matrix)
    fx, fy = _project(
        det["front_u"].to_numpy(float),
        det["front_v"].to_numpy(float),
        k_inv,
        up_from_camera,
        plane_height_m,
    )
    bx, by = _project(
        det["back_u"].to_numpy(float),
        det["back_v"].to_numpy(float),
        k_inv,
        up_from_camera,
        plane_height_m,
    )
    yaw = np.arctan2(fy - by, fx - bx)
    return {
        "x": 0.5 * (fx + bx) + axle_offset_m * np.cos(yaw),
        "y": 0.5 * (fy + by) + axle_offset_m * np.sin(yaw),
        "yaw": yaw,
        "sep": np.hypot(fx - bx, fy - by),
    }


def _box_diag(det: pd.DataFrame) -> np.ndarray:
    return np.asarray(np.hypot(det["x2"] - det["x1"], det["y2"] - det["y1"]), dtype=np.float64)


def _best_per_frame(det: pd.DataFrame) -> pd.DataFrame:
    order = det.sort_values(["stamp_ns", "conf"], ascending=[True, False])
    return order.drop_duplicates("stamp_ns", keep="first").reset_index(drop=True)


def _robust_sigma(x: np.ndarray) -> float:
    return float(1.4826 * np.median(np.abs(x - np.median(x))))


def calibrate(
    det: pd.DataFrame,
    tag_stamp_ns: np.ndarray,
    tag_x: np.ndarray,
    tag_y: np.ndarray,
    tag_yaw: np.ndarray,
    camera_matrix: np.ndarray,
    up_from_camera_at: UpFromCameraAt,
    azimuth: float,
    settings: YoloFixSettings | None = None,
) -> YoloCalibration:
    """Fit the projection against stamp-sorted, yaw-unwrapped tag poses on co-visible frames."""
    cfg = settings or YoloFixSettings()
    best_per_frame = _best_per_frame(det[det["conf"] >= cfg.min_conf])
    stamps = best_per_frame["stamp_ns"].to_numpy(np.int64)
    pose = up_from_camera_at(stamps)

    def nearest_tag(shifted: np.ndarray) -> np.ndarray:
        """Signed stamp of the nearest tag frame minus ``shifted``."""
        j = np.clip(np.searchsorted(tag_stamp_ns, shifted), 1, len(tag_stamp_ns) - 1)
        after, before = tag_stamp_ns[j] - shifted, tag_stamp_ns[j - 1] - shifted
        return np.asarray(np.where(np.abs(after) < np.abs(before), after, before))

    def fit_at(offset_ns: int) -> tuple[float, np.ndarray, np.ndarray] | None:
        shifted = stamps + offset_ns
        pair = np.abs(nearest_tag(shifted)) < cfg.tag_pair_max_offset_ns
        if pair.sum() < 50:
            return None
        sub = best_per_frame[pair]
        tx = np.interp(shifted[pair], tag_stamp_ns, tag_x)
        ty = np.interp(shifted[pair], tag_stamp_ns, tag_y)

        def resid(p: np.ndarray) -> np.ndarray:
            proj = project_detections(sub, camera_matrix, pose[pair], p[0], p[1])
            return np.asarray(np.r_[proj["x"] - tx, proj["y"] - ty])

        fit = least_squares(resid, [0.0, 0.0], loss="soft_l1", f_scale=0.01)
        return float(np.median(np.hypot(*fit.fun.reshape(2, -1)))), fit.x, pair

    coarse: tuple[float, int] | None = None
    for off_ms in cfg.offsets_ms:
        result = fit_at(off_ms * 1_000_000)
        if result is not None and (coarse is None or result[0] < coarse[0]):
            coarse = (result[0], off_ms * 1_000_000)
    if coarse is None:
        raise ValueError("too few frames where both the tag and YOLO see the robot")
    d = nearest_tag(stamps + coarse[1])
    offset_ns = coarse[1] + int(np.median(d[np.abs(d) < HALF_FRAME_NS]))
    final = fit_at(offset_ns)
    if final is None:
        raise ValueError("too few frames where both the tag and YOLO see the robot")
    _, (height, axle), pair = final
    sub = best_per_frame[pair]
    shifted = stamps[pair] + offset_ns
    proj = project_detections(sub, camera_matrix, pose[pair], height, axle)
    dx = proj["x"] - np.interp(shifted, tag_stamp_ns, tag_x)
    dy = proj["y"] - np.interp(shifted, tag_stamp_ns, tag_y)
    dyaw = _wrap(proj["yaw"] - np.interp(shifted, tag_stamp_ns, tag_yaw))
    err = np.hypot(dx, dy)
    c, s = np.cos(azimuth), np.sin(azimuth)
    inl = err < cfg.size_gate_inlier_radius_m
    diag = _box_diag(sub)[inl]
    sep = proj["sep"][inl]
    confident = det[det["conf"] >= cfg.min_conf]
    every = project_detections(
        confident,
        camera_matrix,
        up_from_camera_at(confident["stamp_ns"].to_numpy(np.int64)),
        height,
        axle,
    )
    return YoloCalibration(
        offset_ns=int(offset_ns),
        plane_height_m=float(height),
        axle_offset_m=float(axle),
        sigma_along_m=_robust_sigma(c * dx + s * dy),
        sigma_across_m=_robust_sigma(-s * dx + c * dy),
        sigma_yaw_rad=_robust_sigma(dyaw),
        box_diag_px=(
            float(np.percentile(diag, 0.5) / cfg.gate_margin),
            float(np.percentile(diag, 99.5) * cfg.gate_margin),
        ),
        keypoint_sep_m=(
            float(np.percentile(sep, 0.5) / cfg.gate_margin),
            float(np.percentile(sep, 99.5) * cfg.gate_margin),
        ),
        pairs=int(pair.sum()),
        position_error_mm={f"p{q}": float(1e3 * np.percentile(err, q)) for q in (50, 90, 99)},
        yaw_error_deg={
            f"p{q}": float(np.degrees(np.percentile(np.abs(dyaw), q))) for q in (50, 90, 99)
        },
        plot_samples={
            "box_diag_px": _box_diag(confident),
            "keypoint_sep_m": every["sep"],
            "pair_error_m": err,
        },
    )


def flat_mask(
    esp32: pd.DataFrame, stamp_ns: np.ndarray, settings: YoloFixSettings | None = None
) -> np.ndarray:
    """True where the robot's own IMU says it is upright, within ``upright_tilt_limit_deg``."""
    cfg = settings or YoloFixSettings()
    e = esp32.sort_values("stamp_ns")
    t = e["stamp_ns"].to_numpy(np.int64)
    upright = e["is_upside_down"].to_numpy() == 0
    pitch = e["orientation_y"].to_numpy(float)
    roll = e["orientation_z"].to_numpy(float)
    ok = upright & (np.abs(pitch - np.median(pitch[upright])) < cfg.upright_tilt_limit_deg)
    ok &= np.abs(roll - np.median(roll[upright])) < cfg.upright_tilt_limit_deg
    at = np.clip(np.searchsorted(t, stamp_ns, side="right") - 1, 0, len(t) - 1)
    return np.asarray(ok[at])


def select_fixes(
    det: pd.DataFrame,
    cal: YoloCalibration,
    camera_matrix: np.ndarray,
    up_from_camera_at: UpFromCameraAt,
    tag_stamps_ns: np.ndarray,
    esp32: pd.DataFrame | None,
    settings: YoloFixSettings | None = None,
) -> tuple[pd.DataFrame, dict[str, int]]:
    """One fix per frame in a tag dropout, stamped on the tag image clock, plus counts."""
    cfg = settings or YoloFixSettings()
    report: dict[str, int] = {"detections": len(det)}
    cand = det[det["conf"] >= cfg.min_conf].reset_index(drop=True)
    report["confident"] = len(cand)
    stamps = cand["stamp_ns"].to_numpy(np.int64)
    proj = project_detections(
        cand, camera_matrix, up_from_camera_at(stamps), cal.plane_height_m, cal.axle_offset_m
    )
    diag = _box_diag(cand)
    sized = (diag >= cal.box_diag_px[0]) & (diag <= cal.box_diag_px[1])
    sized &= (proj["sep"] >= cal.keypoint_sep_m[0]) & (proj["sep"] <= cal.keypoint_sep_m[1])
    report["dropped_by_size_gate"] = int((~sized).sum())
    cand = cand[sized].assign(x=proj["x"][sized], y=proj["y"][sized], yaw=proj["yaw"][sized])
    cand = _best_per_frame(cand)
    shifted = cand["stamp_ns"].to_numpy(np.int64) + cal.offset_ns
    report["video_frames"] = len(shifted)

    tags = np.unique(np.asarray(tag_stamps_ns, dtype=np.int64))
    if len(shifted) == 0 or tags.size < 2:
        report["fixes"] = 0
        return pd.DataFrame(columns=FIX_COLUMNS), report
    j = np.searchsorted(tags, shifted)
    inside = (j > 0) & (j < tags.size)
    j = np.clip(j, 1, tags.size - 1)
    keep = inside & (tags[j] - tags[j - 1] > cfg.tag_dropout_min_gap_ns)
    keep &= (tags[j] - shifted > HALF_FRAME_NS) & (shifted - tags[j - 1] > HALF_FRAME_NS)
    report["video_frames_in_dropouts"] = int(keep.sum())
    if esp32 is not None and len(esp32):
        flat = flat_mask(esp32, shifted, cfg)
        report["dropped_not_flat"] = int((keep & ~flat).sum())
        keep &= flat
    rows = cand[keep]
    fixes = pd.DataFrame(
        {
            "stamp_ns": shifted[keep],
            "x": rows["x"].to_numpy(),
            "y": rows["y"].to_numpy(),
            "yaw": rows["yaw"].to_numpy(),
            "conf": rows["conf"].to_numpy(),
        }
    )
    report["fixes"] = len(fixes)
    return fixes, report
