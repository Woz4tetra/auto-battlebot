"""Write recordings in the layout of ``docs/reference/recording/foxglove_recording_format.md``."""

from __future__ import annotations

import json
import math
import struct
from collections.abc import Mapping
from enum import Enum
from pathlib import Path
from types import TracebackType
from typing import Callable, Protocol, Sequence

import foxglove
import foxglove.channels as fg_channels
import foxglove.messages as fg
import numpy as np
from foxglove.mcap import MCAPCompression, MCAPWriteOptions
from foxglove.messages import FoxgloveMessage
from google.protobuf.message import Message

from auto_battlebot.json_types import JsonScalar, JsonValue
from auto_battlebot.msg import diagnostics_pb2
from auto_battlebot.recording import mcap_io, proto_messages

_NS = 1_000_000_000

LATCHED_TOPICS = frozenset(
    {
        "/field_mask",
        "/field_mask/camera_info",
        "/field_markers",
        "/field_points",
        "/hazard_markers",
        "/robot_markers",
        "/nav_markers",
    }
)


class Compression(str, Enum):
    NONE = "none"
    ZSTD = "zstd"
    LZ4 = "lz4"


_COMPRESSION = {
    Compression.NONE: None,
    Compression.ZSTD: MCAPCompression.Zstd,
    Compression.LZ4: MCAPCompression.Lz4,
}


def chunk_compression(compression: Compression) -> MCAPCompression | None:
    """Writer option for a chunk compression."""
    return _COMPRESSION[compression]


def read_chunk_compression(path: Path | str) -> Compression:
    """The chunk compression a file was written with from its summary."""
    from mcap.reader import make_reader

    with open(path, "rb") as handle:
        summary = make_reader(handle).get_summary()
    if summary is None or not summary.chunk_indexes:
        return Compression.NONE
    return Compression(str(summary.chunk_indexes[0].compression or "none"))


def timestamp_from_ns(stamp_ns: int) -> fg.Timestamp:
    sec, nsec = divmod(int(stamp_ns), _NS)
    return fg.Timestamp(sec=sec, nsec=nsec)


def timestamp_from_seconds(stamp: float) -> fg.Timestamp:
    """``Header.stamp`` (double seconds) to ``Timestamp``, the same split the C++ writer uses."""
    return timestamp_from_ns(mcap_io.stamp_to_ns(stamp))


def duration_from_ns(duration_ns: int) -> fg.Duration | None:
    if duration_ns <= 0:
        return None
    sec, nsec = divmod(int(duration_ns), _NS)
    return fg.Duration(sec=sec, nsec=nsec)


def vector3(v: Sequence[float]) -> fg.Vector3:
    return fg.Vector3(x=float(v[0]), y=float(v[1]), z=float(v[2]))


def point3(p: Sequence[float]) -> fg.Point3:
    return fg.Point3(x=float(p[0]), y=float(p[1]), z=float(p[2]))


def quaternion(q: Sequence[float]) -> fg.Quaternion:
    """(x, y, z, w) to ``Quaternion``."""
    return fg.Quaternion(x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3]))


def pose(p: mcap_io.Pose) -> fg.Pose:
    return fg.Pose(position=vector3(p.position), orientation=quaternion(p.orientation_xyzw))


def identity_pose() -> fg.Pose:
    return pose(mcap_io.Pose())


def color(c: mcap_io.Color) -> fg.Color:
    return fg.Color(r=float(c.r), g=float(c.g), b=float(c.b), a=float(c.a))


def rotation_to_quaternion(r: np.ndarray) -> tuple[float, float, float, float]:
    """3x3 rotation matrix to (x, y, z, w)."""
    m = np.asarray(r, dtype=np.float64)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    return (float(x), float(y), float(z), float(w))


def frame_transform(
    stamp_ns: int, parent: str, child: str, matrix: np.ndarray
) -> fg.FrameTransform:
    """A 4x4 parent-from-child matrix to ``FrameTransform``."""
    m = np.asarray(matrix, dtype=np.float64)
    return fg.FrameTransform(
        timestamp=timestamp_from_ns(stamp_ns),
        parent_frame_id=parent,
        child_frame_id=child,
        translation=vector3(m[:3, 3].tolist()),
        rotation=quaternion(rotation_to_quaternion(m[:3, :3])),
    )


def frame_transform_from_parts(
    stamp_ns: int,
    parent: str,
    child: str,
    translation: Sequence[float],
    rotation_xyzw: Sequence[float],
) -> fg.FrameTransform:
    return fg.FrameTransform(
        timestamp=timestamp_from_ns(stamp_ns),
        parent_frame_id=parent,
        child_frame_id=child,
        translation=vector3(translation),
        rotation=quaternion(rotation_xyzw),
    )


def camera_calibration(
    stamp_ns: int,
    frame_id: str,
    width: int,
    height: int,
    k: Sequence[float] | np.ndarray,
    d: Sequence[float] | np.ndarray,
    distortion_model: str = "plumb_bob",
    r: Sequence[float] | np.ndarray | None = None,
    p: Sequence[float] | np.ndarray | None = None,
) -> fg.CameraCalibration:
    k9 = [float(v) for v in np.asarray(k, dtype=np.float64).ravel().tolist()]
    d_list = [float(v) for v in np.asarray(d, dtype=np.float64).ravel().tolist()]
    if r is None:
        r = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
    if p is None:
        p = (k9[0], k9[1], k9[2], 0.0, k9[3], k9[4], k9[5], 0.0, k9[6], k9[7], k9[8], 0.0)
    return fg.CameraCalibration(
        timestamp=timestamp_from_ns(stamp_ns),
        frame_id=frame_id,
        width=int(width),
        height=int(height),
        distortion_model=distortion_model if d_list else "",
        D=d_list,
        K=k9,
        R=[float(v) for v in np.asarray(r, dtype=np.float64).ravel().tolist()],
        P=[float(v) for v in np.asarray(p, dtype=np.float64).ravel().tolist()],
    )


def compressed_image(
    stamp_ns: int, frame_id: str, data: bytes, fmt: str = "jpeg"
) -> fg.CompressedImage:
    return fg.CompressedImage(
        timestamp=timestamp_from_ns(stamp_ns), frame_id=frame_id, data=bytes(data), format=fmt
    )


def raw_image(
    stamp_ns: int, frame_id: str, frame: np.ndarray, encoding: str = "bgr8"
) -> fg.RawImage:
    """An uncompressed image (``bgr8`` by default) as ``foxglove.RawImage``."""
    frame = np.ascontiguousarray(frame)
    height, width = frame.shape[:2]
    return fg.RawImage(
        timestamp=timestamp_from_ns(stamp_ns),
        frame_id=frame_id,
        width=int(width),
        height=int(height),
        encoding=encoding,
        step=int(frame.strides[0]),
        data=frame.tobytes(),
    )


def point_cloud_xyz(stamp_ns: int, frame_id: str, points: np.ndarray) -> fg.PointCloud:
    """``/field_points``: float32 xyz, 12-byte stride, no color."""
    xyz = np.ascontiguousarray(np.asarray(points, dtype=np.float32).reshape(-1, 3))
    return fg.PointCloud(
        timestamp=timestamp_from_ns(stamp_ns),
        frame_id=frame_id,
        pose=identity_pose(),
        point_stride=12,
        fields=[
            fg.PackedElementField(
                name="x", offset=0, type=fg.PackedElementFieldNumericType.Float32
            ),
            fg.PackedElementField(
                name="y", offset=4, type=fg.PackedElementFieldNumericType.Float32
            ),
            fg.PackedElementField(
                name="z", offset=8, type=fg.PackedElementFieldNumericType.Float32
            ),
        ],
        data=xyz.astype("<f4").tobytes(),
    )


_LINE_TYPES = {
    mcap_io.LineType.LINE_STRIP: fg.LinePrimitiveLineType.LineStrip,
    mcap_io.LineType.LINE_LOOP: fg.LinePrimitiveLineType.LineLoop,
    mcap_io.LineType.LINE_LIST: fg.LinePrimitiveLineType.LineList,
}

_LOG_LEVELS = {
    mcap_io.LogLevel.UNKNOWN: fg.LogLevel.Unknown,
    mcap_io.LogLevel.DEBUG: fg.LogLevel.Debug,
    mcap_io.LogLevel.INFO: fg.LogLevel.Info,
    mcap_io.LogLevel.WARN: fg.LogLevel.Warning,
    mcap_io.LogLevel.ERROR: fg.LogLevel.Error,
    mcap_io.LogLevel.FATAL: fg.LogLevel.Fatal,
}


def scene_entity(entity: mcap_io.SceneEntity) -> fg.SceneEntity:
    return fg.SceneEntity(
        timestamp=timestamp_from_ns(entity.stamp_ns),
        frame_id=entity.frame_id,
        id=entity.id,
        lifetime=duration_from_ns(entity.lifetime_ns),
        frame_locked=entity.frame_locked,
        lines=[
            fg.LinePrimitive(
                type=_LINE_TYPES[line.type],
                pose=pose(line.pose),
                thickness=float(line.thickness),
                scale_invariant=bool(line.scale_invariant),
                points=[point3(p) for p in line.points],
                color=color(line.color),
            )
            for line in entity.lines
        ],
        cubes=[
            fg.CubePrimitive(pose=pose(c.pose), size=vector3(c.size), color=color(c.color))
            for c in entity.cubes
        ],
        spheres=[
            fg.SpherePrimitive(pose=pose(s.pose), size=vector3(s.size), color=color(s.color))
            for s in entity.spheres
        ],
        arrows=[
            fg.ArrowPrimitive(
                pose=pose(a.pose),
                shaft_length=float(a.shaft_length),
                shaft_diameter=float(a.shaft_diameter),
                head_length=float(a.head_length),
                head_diameter=float(a.head_diameter),
                color=color(a.color),
            )
            for a in entity.arrows
        ],
        texts=[
            fg.TextPrimitive(
                pose=pose(t.pose),
                billboard=bool(t.billboard),
                font_size=float(t.font_size),
                scale_invariant=bool(t.scale_invariant),
                color=color(t.color),
                text=t.text,
            )
            for t in entity.texts
        ],
    )


def scene_entity_deletion(deletion: mcap_io.SceneEntityDeletion) -> fg.SceneEntityDeletion:
    return fg.SceneEntityDeletion(
        timestamp=timestamp_from_ns(deletion.stamp_ns),
        type=(
            fg.SceneEntityDeletionType.All
            if deletion.type == mcap_io.DeletionType.ALL
            else fg.SceneEntityDeletionType.MatchingId
        ),
        id=deletion.id,
    )


def scene_update(update: mcap_io.SceneUpdate) -> fg.SceneUpdate:
    return fg.SceneUpdate(
        deletions=[scene_entity_deletion(d) for d in update.deletions],
        entities=[scene_entity(e) for e in update.entities],
    )


def log_message(entry: mcap_io.LogMessage) -> fg.Log:
    return fg.Log(
        timestamp=timestamp_from_ns(entry.stamp_ns),
        level=_LOG_LEVELS.get(entry.level, fg.LogLevel.Unknown),
        message=entry.message,
        name=entry.name,
        file=entry.file,
        line=int(entry.line),
    )


def json_number(value: JsonScalar | np.integer | np.floating) -> JsonScalar:
    """JSON-safe scalar: NaN and infinities become null, numpy scalars become Python ones."""
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (float, np.floating)):
        f = float(value)
        return None if math.isnan(f) or math.isinf(f) else f
    return value


_DIAGNOSTIC_LEVELS = (
    diagnostics_pb2.DIAGNOSTIC_LEVEL_OK,
    diagnostics_pb2.DIAGNOSTIC_LEVEL_WARN,
    diagnostics_pb2.DIAGNOSTIC_LEVEL_ERROR,
    diagnostics_pb2.DIAGNOSTIC_LEVEL_STALE,
)


def diagnostics_message(
    sections: Mapping[str, mcap_io.DiagnosticSection],
) -> diagnostics_pb2.Diagnostics:
    """The `/diagnostics/<module>` message for sections keyed by subsection name."""
    message = diagnostics_pb2.Diagnostics()
    for name, section in sections.items():
        out = message.sections[name]
        out.level = _DIAGNOSTIC_LEVELS[section.level]
        out.message = section.message
        out.age_ms = section.age_ms
        out.held = section.held
        for key, value in section.values.items():
            _set_diagnostic_value(out.values[key], value)
    return message


def _set_diagnostic_value(out: diagnostics_pb2.DiagnosticValue, value: JsonValue) -> None:
    if isinstance(value, str):
        out.text = value
    elif isinstance(value, int):
        out.integer = value
    elif value is None or isinstance(value, float):
        out.number = math.nan if value is None else value
    else:
        raise TypeError(f"diagnostics value must be a scalar, got {type(value).__name__}")


class _Channel(Protocol):
    @property
    def log(self) -> Callable[..., None]: ...
    def close(self) -> None: ...


_PROTOBUF_CHANNEL_CLASSES: dict[str, Callable[..., _Channel]] = {
    "foxglove.CompressedImage": fg_channels.CompressedImageChannel,
    "foxglove.CompressedVideo": fg_channels.CompressedVideoChannel,
    "foxglove.CameraCalibration": fg_channels.CameraCalibrationChannel,
    "foxglove.FrameTransforms": fg_channels.FrameTransformsChannel,
    "foxglove.SceneUpdate": fg_channels.SceneUpdateChannel,
    "foxglove.PointCloud": fg_channels.PointCloudChannel,
    "foxglove.Log": fg_channels.LogChannel,
    "foxglove.ImageAnnotations": fg_channels.ImageAnnotationsChannel,
    "foxglove.RawImage": fg_channels.RawImageChannel,
}

_MESSAGE_SCHEMA_NAMES: dict[type, str] = {
    fg.CompressedImage: "foxglove.CompressedImage",
    fg.CompressedVideo: "foxglove.CompressedVideo",
    fg.CameraCalibration: "foxglove.CameraCalibration",
    fg.FrameTransforms: "foxglove.FrameTransforms",
    fg.SceneUpdate: "foxglove.SceneUpdate",
    fg.PointCloud: "foxglove.PointCloud",
    fg.Log: "foxglove.Log",
    fg.ImageAnnotations: "foxglove.ImageAnnotations",
    fg.RawImage: "foxglove.RawImage",
}


class McapWriter:
    """One output file. Channels are created on first use, keyed by topic."""

    def __init__(
        self,
        path: Path | str,
        active_profile: str | None = None,
        *,
        allow_overwrite: bool = False,
        compression: Compression = Compression.NONE,
        metadata: dict[str, dict[str, str]] | None = None,
    ) -> None:
        self.path = Path(path)
        self._context = foxglove.Context()
        options = MCAPWriteOptions(compression=chunk_compression(compression), profile="")
        self._writer = foxglove.open_mcap(
            str(self.path),
            allow_overwrite=allow_overwrite,
            context=self._context,
            writer_options=options,
        )
        if active_profile is not None:
            self._writer.write_metadata("auto_battlebot", {"active_profile": active_profile})
        for name, values in (metadata or {}).items():
            self._writer.write_metadata(name, dict(values))
        self._channels: dict[str, _Channel] = {}
        self._closed = False

    def __enter__(self) -> McapWriter:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.close()

    def write_metadata(self, name: str, values: dict[str, str]) -> None:
        self._writer.write_metadata(name, dict(values))

    def protobuf_channel(self, topic: str, schema_name: str) -> _Channel:
        channel = self._channels.get(topic)
        if channel is None:
            channel = _PROTOBUF_CHANNEL_CLASSES[schema_name](topic, context=self._context)
            self._channels[topic] = channel
        return channel

    def json_channel(self, topic: str, schema_name: str, json_schema: str) -> _Channel:
        channel = self._channels.get(topic)
        if channel is None:
            channel = foxglove.Channel(
                topic,
                message_encoding="json",
                schema=foxglove.Schema(
                    name=schema_name, encoding="jsonschema", data=json_schema.encode("utf-8")
                ),
                context=self._context,
            )
            self._channels[topic] = channel
        return channel

    def raw_channel(
        self,
        topic: str,
        message_encoding: str,
        schema_name: str | None,
        schema_encoding: str | None,
        schema_data: bytes | None,
    ) -> _Channel:
        """A channel that takes already-encoded bytes, for copying messages between files."""
        channel = self._channels.get(topic)
        if channel is None:
            schema = None
            if schema_name:
                schema = foxglove.Schema(
                    name=schema_name, encoding=schema_encoding or "", data=schema_data or b""
                )
            channel = foxglove.Channel(
                topic, message_encoding=message_encoding, schema=schema, context=self._context
            )
            self._channels[topic] = channel
        return channel

    def log_raw(
        self,
        topic: str,
        message_encoding: str,
        schema_name: str | None,
        schema_encoding: str | None,
        schema_data: bytes | None,
        data: bytes,
        log_time_ns: int,
    ) -> None:
        """Copy one already-encoded message through."""
        self.raw_channel(topic, message_encoding, schema_name, schema_encoding, schema_data).log(
            bytes(data), log_time=int(log_time_ns)
        )

    def log(self, topic: str, message: FoxgloveMessage, log_time_ns: int) -> None:
        """Log a Foxglove message object on ``topic``."""
        schema_name = _MESSAGE_SCHEMA_NAMES[type(message)]
        self.protobuf_channel(topic, schema_name).log(message, log_time=int(log_time_ns))

    def proto_channel(self, topic: str, message: Message) -> _Channel:
        channel = self._channels.get(topic)
        if channel is None:
            name, data = proto_messages.proto_schema(message)
            channel = foxglove.Channel(
                topic,
                message_encoding=mcap_io.ENCODING_PROTOBUF,
                schema=foxglove.Schema(name=name, encoding="protobuf", data=data),
                context=self._context,
            )
            self._channels[topic] = channel
        return channel

    def log_proto(self, topic: str, message: Message, log_time_ns: int) -> None:
        """Log an ``auto_battlebot.msg`` protobuf message on ``topic``."""
        self.proto_channel(topic, message).log(
            message.SerializeToString(), log_time=int(log_time_ns)
        )

    def log_json(
        self,
        topic: str,
        payload: Mapping[str, JsonValue] | bytes | str,
        log_time_ns: int,
        schema: tuple[str, str],
    ) -> None:
        """Log a JSON payload on a channel whose schema is (name, jsonschema text)."""
        channel = self.json_channel(topic, schema[0], schema[1])
        if isinstance(payload, str):
            payload = payload.encode("utf-8")
        if isinstance(payload, dict):
            payload = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        channel.log(payload, log_time=int(log_time_ns))

    def log_diagnostics(
        self, module: str, sections: Mapping[str, mcap_io.DiagnosticSection], log_time_ns: int
    ) -> None:
        topic = f"{mcap_io.DIAGNOSTICS_TOPIC_PREFIX}{module}"
        self.log_proto(topic, diagnostics_message(sections), log_time_ns)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        for channel in self._channels.values():
            channel.close()
        self._writer.close()


def pack_xyz_float32(points: np.ndarray) -> bytes:
    """Helper for tests and tools that build point cloud payloads by hand."""
    xyz = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    return b"".join(struct.pack("<3f", *row) for row in xyz.tolist())
