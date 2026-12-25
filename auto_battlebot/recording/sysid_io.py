"""Readers for the drivetrain sysid topics: robot AprilTags, robot telemetry, sticks, field pose."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pandas as pd

from auto_battlebot.json_types import (
    JsonObject,
    JsonValue,
    ParsedTable,
    ParsedValue,
    as_dict,
    as_list,
    to_float,
    to_int,
)
from auto_battlebot.msg import recording_pb2
from auto_battlebot.recording.diag_io import TRANSMITTER_HW_ID, iter_diagnostic_statuses
from auto_battlebot.recording.mcap_io import (
    ENCODING_PROTOBUF,
    decode_json,
    decode_tf_message,
    encoding_of,
    iter_messages,
)
from auto_battlebot.recording.robot_telemetry import decode_robot_telemetry

ROBOT_TAGS_TOPIC = "/apriltag/robot_tags"
ESPNOW_TELEMETRY_TOPIC = "/robot/espnow_telemetry"
ESP32_DIAGNOSTICS_TOPIC = "/robot/esp32_diagnostics"
TF_TOPIC = "/tf"
TF_STATIC_TOPIC = "/tf_static"
FIELD_FRAME = "field"
CAMERA_WORLD_FRAME = "camera_world"
CAMERA_FRAME = "camera"

NUM_TRANSMITTER_CHANNELS = 16

ESP32_FIELDS: tuple[tuple[str, str], ...] = (
    ("host_receive_ns", "int64"),
    ("timestamp_ms", "int64"),
    ("radio_connected", "bool"),
    ("armed", "bool"),
    ("a_percent", "float64"),
    ("b_percent", "float64"),
    ("button_state", "bool"),
    ("flip_switch", "int64"),
    ("left_cmd", "float64"),
    ("right_cmd", "float64"),
    ("accel_x", "float64"),
    ("accel_y", "float64"),
    ("accel_z", "float64"),
    ("is_upside_down", "bool"),
    ("loop_us", "int64"),
    ("wifi_clients", "int64"),
    ("orientation_x", "float64"),
    ("orientation_y", "float64"),
    ("orientation_z", "float64"),
    ("pid_setpoint", "float64"),
    ("pid_output", "float64"),
    ("vbat", "float64"),
    ("ibat", "float64"),
    ("yaw_rate", "float64"),
    ("yaw_rate_cmd", "float64"),
    ("gyro_x", "float64"),
    ("gyro_y", "float64"),
    ("seq", "Int64"),
    ("backfill", "bool"),
)


@dataclass
class TagCamera:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @property
    def matrix(self) -> np.ndarray:
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])


@dataclass
class TagSolution:
    rvec_camera_from_marker: np.ndarray
    tvec_camera_m: np.ndarray
    reprojection_error_px: float

    @property
    def transform(self) -> np.ndarray:
        """4x4 T_camera_tag (maps marker-frame points into the camera frame)."""
        return pose_matrix(rodrigues(self.rvec_camera_from_marker), self.tvec_camera_m)


@dataclass
class TagDetection:
    tag_id: int
    corners_aruco_order_px: np.ndarray
    decision_margin: float | None
    solutions: list[TagSolution]

    def __post_init__(self) -> None:
        if self.corners_aruco_order_px.shape != (4, 2):
            raise ValueError(f"corners must be (4, 2), got {self.corners_aruco_order_px.shape}")

    @property
    def size_px(self) -> float:
        """Mean edge length of the corner quad in pixels."""
        edges = np.roll(self.corners_aruco_order_px, -1, axis=0) - self.corners_aruco_order_px
        return float(np.mean(np.linalg.norm(edges, axis=1)))


@dataclass
class RobotTagsFrame:
    log_time_ns: int
    image_stamp_ns: int
    frame_id: str
    camera: TagCamera
    tag_size_m: float
    roi: tuple[int, int, int, int] | None
    detections: list[TagDetection]


def rodrigues(rvec: np.ndarray) -> np.ndarray:
    """Rotation vector to 3x3 matrix, same result as ``cv2.Rodrigues``."""
    r = np.asarray(rvec, dtype=np.float64).reshape(3)
    theta = float(np.linalg.norm(r))
    if theta < 1e-12:
        return np.eye(3)
    k = r / theta
    kx = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    out: np.ndarray = np.eye(3) + math.sin(theta) * kx + (1.0 - math.cos(theta)) * (kx @ kx)
    return out


def pose_matrix(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    m = np.eye(4)
    m[:3, :3] = rotation
    m[:3, 3] = np.asarray(translation, dtype=np.float64).reshape(3)
    return m


def _float_or_none(value: ParsedValue | None) -> float | None:
    return None if value is None else to_float(value)


def robot_tags_from_json(payload: ParsedTable) -> recording_pb2.AprilTagRobotTags:
    """The ``/apriltag/robot_tags`` JSON object of older recordings as the generated message."""
    cam = as_dict(payload["camera"], "camera")
    tags = recording_pb2.AprilTagRobotTags(
        image_stamp_ns=to_int(payload["image_stamp_ns"], "image_stamp_ns"),
        frame_id=str(payload.get("frame_id", "")),
        camera=recording_pb2.CameraIntrinsics(
            fx=to_float(cam["fx"]),
            fy=to_float(cam["fy"]),
            cx=to_float(cam["cx"]),
            cy=to_float(cam["cy"]),
            width=to_int(cam["width"]),
            height=to_int(cam["height"]),
        ),
        tag_size_m=to_float(payload["tag_size_m"]),
        detections=[
            _tag_detection_from_json(as_dict(det, "detection"))
            for det in as_list(payload.get("detections", []), "detections")
        ],
    )
    roi_value = payload.get("roi")
    if roi_value is not None:
        x, y, w, h = (to_int(v, "roi") for v in as_list(roi_value, "roi"))
        tags.roi.CopyFrom(recording_pb2.PixelRoi(x=x, y=y, w=w, h=h))
    return tags


def _tag_detection_from_json(det: ParsedTable) -> recording_pb2.TagDetection:
    corners = [as_list(corner, "corner") for corner in as_list(det["corners"], "corners")]
    solutions = [as_dict(sol, "solution") for sol in as_list(det.get("solutions", []), "solutions")]
    return recording_pb2.TagDetection(
        id=to_int(det["id"], "id"),
        corners=[recording_pb2.PixelPoint(u=to_float(c[0]), v=to_float(c[1])) for c in corners],
        decision_margin=_float_or_none(det.get("decision_margin")),
        solutions=[
            recording_pb2.PnpSolution(
                rvec=[to_float(v) for v in as_list(sol["rvec"], "rvec")],
                tvec=[to_float(v) for v in as_list(sol["tvec"], "tvec")],
                reprojection_error_px=to_float(sol["reprojection_error_px"]),
            )
            for sol in solutions
        ],
    )


def robot_tags_frame(tags: recording_pb2.AprilTagRobotTags, log_time_ns: int) -> RobotTagsFrame:
    """The numpy view of one ``/apriltag/robot_tags`` message."""
    return RobotTagsFrame(
        log_time_ns=int(log_time_ns),
        image_stamp_ns=tags.image_stamp_ns,
        frame_id=tags.frame_id,
        camera=TagCamera(
            fx=tags.camera.fx,
            fy=tags.camera.fy,
            cx=tags.camera.cx,
            cy=tags.camera.cy,
            width=tags.camera.width,
            height=tags.camera.height,
        ),
        tag_size_m=tags.tag_size_m,
        roi=(tags.roi.x, tags.roi.y, tags.roi.w, tags.roi.h) if tags.HasField("roi") else None,
        detections=[
            TagDetection(
                tag_id=det.id,
                corners_aruco_order_px=np.array(
                    [[c.u, c.v] for c in det.corners], dtype=np.float64
                ),
                decision_margin=det.decision_margin if det.HasField("decision_margin") else None,
                solutions=[
                    TagSolution(
                        rvec_camera_from_marker=np.array(sol.rvec, dtype=np.float64).reshape(3),
                        tvec_camera_m=np.array(sol.tvec, dtype=np.float64).reshape(3),
                        reprojection_error_px=sol.reprojection_error_px,
                    )
                    for sol in det.solutions
                ],
            )
            for det in tags.detections
        ],
    )


def decode_robot_tags(data: bytes, log_time_ns: int) -> RobotTagsFrame:
    """Decode an ``/apriltag/robot_tags`` message from either encoding."""
    if encoding_of(data) == ENCODING_PROTOBUF:
        tags = recording_pb2.AprilTagRobotTags.FromString(bytes(data))
    else:
        tags = robot_tags_from_json(decode_json(data))
    return robot_tags_frame(tags, log_time_ns)


def load_robot_tags(path: Path | str) -> list[RobotTagsFrame]:
    """Every ``/apriltag/robot_tags`` message, in log order."""
    return [
        decode_robot_tags(data, log_time_ns)
        for _topic, log_time_ns, data in iter_messages(path, [ROBOT_TAGS_TOPIC])
    ]


def _esp32_value(value: JsonValue, dtype: str) -> float | bool | int | None:
    if dtype == "float64":
        return math.nan if value is None else to_float(value)
    if dtype == "bool":
        return bool(value) if value is not None else False
    if dtype == "Int64":
        return None if value is None else to_int(value)
    return to_int(value) if value is not None else 0


def esp32_events_frame(events: list[JsonObject]) -> pd.DataFrame:
    """Typed DataFrame from decoded ESP32 event dicts in ESP32_FIELDS order."""
    columns: dict[str, list[float | bool | int | None]] = {name: [] for name, _ in ESP32_FIELDS}
    for event in events:
        for name, dtype in ESP32_FIELDS:
            columns[name].append(_esp32_value(event.get(name), dtype))
    return pd.DataFrame(
        {name: pd.Series(columns[name], dtype=dtype) for name, dtype in ESP32_FIELDS}
    )


def load_robot_telemetry(path: Path | str) -> pd.DataFrame:
    """Every robot telemetry event in log order, plus the MCAP log_time_ns."""
    by_topic: dict[str, tuple[list[JsonObject], list[int]]] = {
        ESPNOW_TELEMETRY_TOPIC: ([], []),
        ESP32_DIAGNOSTICS_TOPIC: ([], []),
    }
    for topic, log_time_ns, data in iter_messages(path, list(by_topic)):
        if topic == ESPNOW_TELEMETRY_TOPIC:
            event = decode_robot_telemetry(data)
            event["seq"] = event.get("telemetry_seq")
        else:
            event = decode_json(data)
        by_topic[topic][0].append(event)
        by_topic[topic][1].append(log_time_ns)
    events, log_times = by_topic[ESPNOW_TELEMETRY_TOPIC]
    if not events:
        events, log_times = by_topic[ESP32_DIAGNOSTICS_TOPIC]
    df = esp32_events_frame(events)
    df.insert(0, "log_time_ns", pd.Series(log_times, dtype="int64"))
    return df


def load_transmitter_channels(path: Path | str) -> pd.DataFrame:
    """Stick channels as the radio reported them, one row per diagnostics tick."""
    rows = []
    for log_time_ns, status in iter_diagnostic_statuses(path):
        if status["hardware_id"] != TRANSMITTER_HW_ID or status["name"] != "channels":
            continue
        values = status["values"]
        row: dict[str, float] = {"stamp_ns": int(log_time_ns)}
        for ch in range(NUM_TRANSMITTER_CHANNELS):
            value = values.get(f"values/{ch}")
            row[f"ch{ch}"] = math.nan if value is None else to_float(value)
        rows.append(row)
    columns = ["stamp_ns"] + [f"ch{ch}" for ch in range(NUM_TRANSMITTER_CHANNELS)]
    return pd.DataFrame(rows, columns=columns)


@dataclass
class FieldFromCamera:
    """Time series of T_field_camera (4x4, maps OpenCV camera points into the field frame)."""

    stamps_ns: np.ndarray
    matrices: np.ndarray

    def __post_init__(self) -> None:
        if self.matrices.shape != (self.stamps_ns.shape[0], 4, 4):
            raise ValueError(f"matrices must be (N, 4, 4), got {self.matrices.shape}")
        if np.any(np.diff(self.stamps_ns) < 0):
            raise ValueError("stamps_ns must be ascending")

    def __len__(self) -> int:
        return int(self.stamps_ns.shape[0])

    def at(self, stamps_ns: np.ndarray) -> np.ndarray:
        """The latest transform at or before each stamp (the first one before the series)."""
        idx = np.searchsorted(self.stamps_ns, np.asarray(stamps_ns, dtype=np.int64), side="right")
        idx = np.clip(idx - 1, 0, len(self) - 1)
        return np.asarray(self.matrices[idx])


def load_field_from_camera(path: Path | str) -> FieldFromCamera:
    """Camera pose in the field frame per /tf tick."""
    field_from_world: np.ndarray | None = None
    stamps: list[int] = []
    mats: list[np.ndarray] = []
    for topic, log_time_ns, data in iter_messages(path, [TF_TOPIC, TF_STATIC_TOPIC]):
        transforms = decode_tf_message(data)
        for tr in transforms:
            if tr.key == (FIELD_FRAME, CAMERA_WORLD_FRAME):
                field_from_world = tr.parent_from_child
        if topic != TF_TOPIC or field_from_world is None:
            continue
        for tr in transforms:
            if tr.key == (CAMERA_WORLD_FRAME, CAMERA_FRAME):
                stamps.append(int(log_time_ns))
                mats.append(field_from_world @ tr.parent_from_child)
    if not mats:
        return FieldFromCamera(np.zeros(0, dtype=np.int64), np.zeros((0, 4, 4)))
    order = np.argsort(np.asarray(stamps, dtype=np.int64), kind="stable")
    return FieldFromCamera(
        stamps_ns=np.asarray(stamps, dtype=np.int64)[order], matrices=np.stack(mats)[order]
    )


def rotation_angle(r: np.ndarray) -> float:
    """Angle of a 3x3 rotation in radians."""
    c = (float(np.trace(r)) - 1.0) / 2.0
    return math.acos(min(1.0, max(-1.0, c)))


def field_transform_constancy(series: FieldFromCamera) -> dict[str, float]:
    """How far the camera pose wanders from its median over the session."""
    if len(series) == 0:
        return {"samples": 0, "max_translation_m": math.nan, "max_rotation_deg": math.nan}
    t = series.matrices[:, :3, 3]
    median_t = np.median(t, axis=0)
    ref = series.matrices[len(series) // 2, :3, :3]
    angles = [rotation_angle(ref.T @ m[:3, :3]) for m in series.matrices]
    return {
        "samples": len(series),
        "max_translation_m": float(np.max(np.linalg.norm(t - median_t, axis=1))),
        "max_rotation_deg": float(np.degrees(max(angles))),
    }
