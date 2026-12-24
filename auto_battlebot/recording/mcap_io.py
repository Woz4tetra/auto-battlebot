"""MCAP readers for the layout in docs/reference/recording/foxglove_recording_format.md."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import (
    Callable,
    Iterator,
    NamedTuple,
    Protocol,
    Sequence,
    TypedDict,
    TypeGuard,
    Union,
)

import cv2
import numpy as np
from mcap.reader import McapReader, make_reader
from mcap.records import Schema
from mcap_protobuf.decoder import DecoderFactory as _ProtobufDecoderFactory

from auto_battlebot.json_types import JsonObject, JsonScalar, JsonValue, to_float, to_int
from auto_battlebot.msg import diagnostics_pb2, recording_pb2
from auto_battlebot.msg.status import status_pb2

_H264_IDR_NAL_TYPE = 5
DIAGNOSTICS_TOPIC = "/diagnostics"
DIAGNOSTICS_TOPIC_PREFIX = "/diagnostics/"
BLOB_DETECTIONS_TOPIC = "/blob_detections"
KEYPOINT_DETECTIONS_TOPIC = "/keypoint_detections"
CAMERA_IMAGE_TOPIC = "/camera/image"
CAMERA_VIDEO_TOPIC = "/camera/video"
CAMERA_INFO_TOPIC = "/camera/camera_info"
FRAME_META_TOPIC = "/camera/frame_meta"
TF_TOPIC = "/tf"
FIELD_MARKERS_TOPIC = "/field_markers"
FIELD_POINTS_TOPIC = "/field_points"
ROBOT_MARKERS_TOPIC = "/robot_markers"
LOG_TOPIC = "/log"
TRACKS_TOPIC = "/status/tracks"

ENCODING_PROTOBUF = "protobuf"
ENCODING_JSON = "json"

_NS = 1_000_000_000


class MessageBytes(bytes):
    """Raw message payload tagged with how to decode it."""

    encoding: str
    schema_name: str
    topic: str

    def __new__(cls, data: bytes, encoding: str, schema_name: str, topic: str) -> MessageBytes:
        obj = super().__new__(cls, data)
        obj.encoding = encoding
        obj.schema_name = schema_name
        obj.topic = topic
        return obj


def encoding_of(data: bytes) -> str:
    return getattr(data, "encoding", "")


def _require_current_format(data: bytes) -> None:
    """Refuse payloads that are untagged or carry a pre-migration encoding."""
    encoding = encoding_of(data)
    if encoding in (ENCODING_PROTOBUF, ENCODING_JSON):
        return
    raise ValueError(
        f"Message encoding {encoding or 'untagged'!r} is not readable; "
        "convert old recordings with scripts/convert_ros1_mcap.py"
    )


def topic_of(data: bytes) -> str:
    return getattr(data, "topic", "")


class _ProtoStamp(Protocol):
    seconds: int
    nanos: int


class _ProtoStamped(Protocol):
    timestamp: _ProtoStamp


class _ProtoVector3(Protocol):
    x: float
    y: float
    z: float


class _ProtoQuaternion(Protocol):
    x: float
    y: float
    z: float
    w: float


class _ProtoPose(Protocol):
    position: _ProtoVector3
    orientation: _ProtoQuaternion


class _ProtoColor(Protocol):
    r: float
    g: float
    b: float
    a: float


class _ProtoCompressedFrame(Protocol):
    timestamp: _ProtoStamp
    frame_id: str
    format: str
    data: bytes


class _ProtoRawImage(Protocol):
    timestamp: _ProtoStamp
    frame_id: str
    width: int
    height: int
    step: int
    encoding: str
    data: bytes


class _ProtoCameraCalibration(Protocol):
    timestamp: _ProtoStamp
    frame_id: str
    width: int
    height: int
    distortion_model: str
    D: Sequence[float]
    K: Sequence[float]
    R: Sequence[float]
    P: Sequence[float]


class _ProtoFrameTransform(Protocol):
    timestamp: _ProtoStamp
    parent_frame_id: str
    child_frame_id: str
    translation: _ProtoVector3
    rotation: _ProtoQuaternion


class _ProtoFrameTransforms(Protocol):
    transforms: Sequence[_ProtoFrameTransform]


class _ProtoPackedElementField(Protocol):
    name: str
    offset: int
    type: int


class _ProtoPointCloud(Protocol):
    point_stride: int
    data: bytes
    fields: Sequence[_ProtoPackedElementField]


class _ProtoLinePrimitive(Protocol):
    type: int
    pose: _ProtoPose
    thickness: float
    scale_invariant: bool
    points: Sequence[_ProtoVector3]
    color: _ProtoColor


class _ProtoSizedPrimitive(Protocol):
    pose: _ProtoPose
    size: _ProtoVector3
    color: _ProtoColor


class _ProtoArrowPrimitive(Protocol):
    pose: _ProtoPose
    shaft_length: float
    shaft_diameter: float
    head_length: float
    head_diameter: float
    color: _ProtoColor


class _ProtoTextPrimitive(Protocol):
    pose: _ProtoPose
    billboard: bool
    font_size: float
    scale_invariant: bool
    color: _ProtoColor
    text: str


class _ProtoSceneEntity(Protocol):
    id: str
    frame_id: str
    timestamp: _ProtoStamp
    lifetime: _ProtoStamp
    frame_locked: bool
    lines: Sequence[_ProtoLinePrimitive]
    cubes: Sequence[_ProtoSizedPrimitive]
    spheres: Sequence[_ProtoSizedPrimitive]
    arrows: Sequence[_ProtoArrowPrimitive]
    texts: Sequence[_ProtoTextPrimitive]


class _ProtoSceneEntityDeletion(Protocol):
    type: int
    id: str
    timestamp: _ProtoStamp


class _ProtoSceneUpdate(Protocol):
    entities: Sequence[_ProtoSceneEntity]
    deletions: Sequence[_ProtoSceneEntityDeletion]


class _ProtoLog(Protocol):
    timestamp: _ProtoStamp
    level: int
    name: str
    message: str
    file: str
    line: int


_ProtoMessage = Union[
    _ProtoCompressedFrame,
    _ProtoRawImage,
    _ProtoCameraCalibration,
    _ProtoFrameTransforms,
    _ProtoPointCloud,
    _ProtoSceneUpdate,
    _ProtoLog,
]


def _has_fields(msg: _ProtoMessage, shape: type) -> bool:
    return all(hasattr(msg, name) for name in shape.__annotations__)


def _is_camera_calibration(msg: _ProtoMessage) -> TypeGuard[_ProtoCameraCalibration]:
    return _has_fields(msg, _ProtoCameraCalibration)


def _is_compressed_frame(msg: _ProtoMessage) -> TypeGuard[_ProtoCompressedFrame]:
    return _has_fields(msg, _ProtoCompressedFrame)


def _is_frame_transforms(msg: _ProtoMessage) -> TypeGuard[_ProtoFrameTransforms]:
    return _has_fields(msg, _ProtoFrameTransforms)


def _is_log(msg: _ProtoMessage) -> TypeGuard[_ProtoLog]:
    return _has_fields(msg, _ProtoLog)


def _is_point_cloud(msg: _ProtoMessage) -> TypeGuard[_ProtoPointCloud]:
    return _has_fields(msg, _ProtoPointCloud)


def _is_raw_image(msg: _ProtoMessage) -> TypeGuard[_ProtoRawImage]:
    return _has_fields(msg, _ProtoRawImage)


def _is_scene_update(msg: _ProtoMessage) -> TypeGuard[_ProtoSceneUpdate]:
    return _has_fields(msg, _ProtoSceneUpdate)


def _is_stamped(msg: _ProtoMessage) -> TypeGuard[_ProtoStamped]:
    return _has_fields(msg, _ProtoStamped)


_PROTO_DECODERS: dict[str, Callable[[bytes], _ProtoMessage]] = {}


def _decoder_from_fresh_factory(schema: Schema) -> Callable[[bytes], _ProtoMessage] | None:
    return _ProtobufDecoderFactory().decoder_for("protobuf", schema)


def _register_proto_schema(schema: Schema | None) -> None:
    if schema is None or schema.encoding != "protobuf" or schema.name in _PROTO_DECODERS:
        return
    decoder = _decoder_from_fresh_factory(schema)
    if decoder is not None:
        _PROTO_DECODERS[schema.name] = decoder


def _proto(data: bytes) -> _ProtoMessage:
    name = getattr(data, "schema_name", "")
    try:
        decoder = _PROTO_DECODERS[name]
    except KeyError:
        raise ValueError(
            f"No protobuf decoder for schema {name!r}; read the message through iter_messages"
        ) from None
    return decoder(bytes(data))


def _not_a(data: bytes, shape: str) -> ValueError:
    return ValueError(f"{getattr(data, 'schema_name', '')!r} message is not a {shape}")


def _expand_topics(reader: McapReader, topics: list[str] | None) -> list[str] | None:
    """Map requested topics onto the channels the file has (/diagnostics expands per module)."""
    if topics is None:
        return None
    summary = reader.get_summary()
    if summary is None:
        return topics
    present = {channel.topic for channel in summary.channels.values()}
    selected: list[str] = []
    for topic in topics:
        if topic in present:
            selected.append(topic)
        if topic == DIAGNOSTICS_TOPIC:
            selected.extend(t for t in present if t.startswith(DIAGNOSTICS_TOPIC_PREFIX))
    return selected


def iter_messages(
    path: Path | str, topics: list[str] | None = None
) -> Iterator[tuple[str, int, MessageBytes]]:
    """Yield (topic, log_time_ns, tagged payload) from an MCAP recording, in log-time order."""
    with open(path, "rb") as file:
        reader = make_reader(file)
        selected = _expand_topics(reader, topics)
        if selected is not None and not selected:
            return
        for schema, channel, message in reader.iter_messages(topics=selected):
            _register_proto_schema(schema)
            yield (
                channel.topic,
                message.log_time,
                MessageBytes(
                    message.data,
                    channel.message_encoding,
                    schema.name if schema is not None else "",
                    channel.topic,
                ),
            )


def recording_topics(path: Path | str) -> set[str]:
    """Every topic the recording carries, from its summary."""
    with open(path, "rb") as file:
        summary = make_reader(file).get_summary()
        if summary is None:
            return set()
        return {channel.topic for channel in summary.channels.values()}


def message_counts(path: Path | str) -> dict[str, int]:
    """Messages per topic, from the summary. Does not read the message data."""
    with open(path, "rb") as file:
        summary = make_reader(file).get_summary()
        if summary is None or summary.statistics is None:
            return {}
        counts = summary.statistics.channel_message_counts
        return {
            channel.topic: int(counts.get(channel_id, 0))
            for channel_id, channel in summary.channels.items()
        }


def read_active_profile(path: Path | str) -> str | None:
    """The config profile id stored in the ``auto_battlebot`` metadata record, if any."""
    with open(path, "rb") as file:
        for record in make_reader(file).iter_metadata():
            if record.name == "auto_battlebot":
                return record.metadata.get("active_profile")
    return None


def _proto_stamp_ns(stamp: _ProtoStamp) -> int:
    return int(stamp.seconds) * _NS + int(stamp.nanos)


def stamp_to_ns(stamp_seconds: float) -> int:
    """``Header.stamp`` (double seconds) to integer nanoseconds, matching the C++ split."""
    sec = math.floor(stamp_seconds)
    nsec = int(round((stamp_seconds - sec) * 1e9))
    nsec = min(max(nsec, 0), _NS - 1)
    return sec * _NS + nsec


def decode_string(data: bytes) -> str:
    """The text of a JSON channel message."""
    _require_current_format(data)
    return bytes(data).decode("utf-8")


def _json_object(value: JsonValue, where: str) -> JsonObject:
    if not isinstance(value, dict):
        raise TypeError(f"{where}: expected JSON object, got {type(value).__name__}")
    return value


def decode_json(data: bytes) -> JsonObject:
    """The JSON object a JSON channel message carries."""
    value: JsonValue = json.loads(decode_string(data))
    return _json_object(value, topic_of(data) or "message")


def _json_list(value: JsonValue) -> list[JsonValue]:
    if not isinstance(value, list):
        raise TypeError(f"expected JSON array, got {type(value).__name__}")
    return value


def decode_frame_meta(data: bytes) -> recording_pb2.FrameMeta:
    """Decode a `/camera/frame_meta` message from either encoding."""
    if encoding_of(data) == ENCODING_PROTOBUF:
        return recording_pb2.FrameMeta.FromString(bytes(data))
    payload = decode_json(data)
    index = payload.get("video_frame_index", payload.get("svo_frame_index", -1))
    return recording_pb2.FrameMeta(
        image_stamp_ns=to_int(payload["image_stamp_ns"], "image_stamp_ns"),
        video_frame_index=to_int(index, "video_frame_index"),
    )


@dataclass(frozen=True)
class TrackedRobot:
    """One robot of `/status/tracks`: field-frame pose in meters and radians, image fractions."""

    id: str
    label: str
    ours: bool
    x: float
    y: float
    yaw: float
    image: tuple[float, float] | None
    stale: bool = False


@dataclass(frozen=True)
class Tracks:
    """The field size and tracked robots of one `/status/tracks` message."""

    field_x: float
    field_y: float
    robots: list[TrackedRobot]


def decode_tracks(data: bytes) -> Tracks:
    """Decode a `/status/tracks` message from either encoding."""
    if encoding_of(data) == ENCODING_PROTOBUF:
        msg = status_pb2.Tracks.FromString(bytes(data))
        return Tracks(msg.field_x, msg.field_y, [_proto_tracked_robot(r) for r in msg.robots])
    payload = decode_json(data)
    return Tracks(
        to_float(payload.get("field_x", 0.0), "field_x"),
        to_float(payload.get("field_y", 0.0), "field_y"),
        [_json_tracked_robot(_json_object(r, "robot")) for r in _json_list(payload["robots"])],
    )


def _proto_tracked_robot(r: status_pb2.TrackedRobot) -> TrackedRobot:
    image = (r.image.u, r.image.v) if r.HasField("image") else None
    return TrackedRobot(r.id, r.label, r.ours, r.x, r.y, r.yaw, image)


def _json_tracked_robot(r: JsonObject) -> TrackedRobot:
    raw = r.get("image")
    point = _json_object(raw, "image") if raw else None
    return TrackedRobot(
        id=str(r.get("id", "")),
        label=str(r.get("label", "")),
        ours=bool(r.get("ours", False)),
        x=to_float(r["x"], "x"),
        y=to_float(r["y"], "y"),
        yaw=to_float(r.get("yaw", math.nan), "yaw"),
        image=(to_float(point["u"], "u"), to_float(point["v"], "v")) if point else None,
        stale=bool(r.get("stale", False)),
    )


def frame_meta_svo_path(data: bytes) -> str:
    """The separate SVO path an older JSON `/camera/frame_meta` names, or empty."""
    if encoding_of(data) != ENCODING_JSON:
        return ""
    return str(decode_json(data).get("svo_path") or "")


class DiagnosticStatus(TypedDict):
    level: int
    name: str
    message: str
    hardware_id: str
    values: JsonObject


@dataclass
class DiagnosticSection:
    """One subsection of a `/diagnostics/<module>` message; level is 0 OK to 3 STALE."""

    level: int = 0
    message: str = ""
    values: JsonObject = field(default_factory=dict)
    age_ms: float = 0.0
    held: bool = False


def decode_diagnostics(data: bytes) -> dict[str, DiagnosticSection]:
    """Every section of a `/diagnostics/<module>` message by name, held ones included."""
    if encoding_of(data) == ENCODING_PROTOBUF:
        msg = diagnostics_pb2.Diagnostics.FromString(bytes(data))
        return {name: _proto_section(msg.sections[name]) for name in sorted(msg.sections)}
    return {
        name: _json_section(_json_object(section, name))
        for name, section in decode_json(data).items()
    }


def _proto_section(section: diagnostics_pb2.DiagnosticSection) -> DiagnosticSection:
    return DiagnosticSection(
        level=max(section.level - diagnostics_pb2.DIAGNOSTIC_LEVEL_OK, 0),
        message=section.message,
        values={key: _proto_scalar(section.values[key]) for key in sorted(section.values)},
        age_ms=section.age_ms,
        held=section.held,
    )


def _proto_scalar(value: diagnostics_pb2.DiagnosticValue) -> JsonScalar:
    kind = value.WhichOneof("kind")
    if kind == "text":
        return value.text
    if kind == "integer":
        return value.integer
    return value.number if kind == "number" and math.isfinite(value.number) else None


def _json_section(section: JsonObject) -> DiagnosticSection:
    return DiagnosticSection(
        level=to_int(section.get("level", 0), "level"),
        message=str(section.get("message", "")),
        values=dict(_json_object(section.get("values", {}), "values")),
        age_ms=to_float(section.get("age_ms", 0.0), "age_ms"),
        held=bool(section.get("held", False)),
    )


def decode_diagnostic_array(data: bytes) -> list[DiagnosticStatus]:
    """One status per diagnostic section that is not held."""
    topic = topic_of(data)
    module = (
        topic[len(DIAGNOSTICS_TOPIC_PREFIX) :] if topic.startswith(DIAGNOSTICS_TOPIC_PREFIX) else ""
    )
    return [
        {
            "level": section.level,
            "name": name,
            "message": section.message,
            "hardware_id": module,
            "values": section.values,
        }
        for name, section in decode_diagnostics(data).items()
        if not section.held
    ]


@dataclass
class CompressedImage:
    stamp_ns: int
    frame_id: str
    format: str
    image: np.ndarray


def decode_image_stamp_ns(data: bytes) -> int:
    """Only the header stamp of a compressed image, without JPEG decode."""
    _require_current_format(data)
    msg = _proto(data)
    if not _is_stamped(msg):
        raise _not_a(data, "stamped message")
    return _proto_stamp_ns(msg.timestamp)


def decode_compressed_image_bytes(data: bytes) -> tuple[int, str, str, bytes]:
    """(stamp_ns, frame_id, format, encoded bytes) without decoding the image."""
    _require_current_format(data)
    msg = _proto(data)
    if not _is_compressed_frame(msg):
        raise _not_a(data, "compressed image or video")
    return _proto_stamp_ns(msg.timestamp), str(msg.frame_id), str(msg.format), bytes(msg.data)


class RawImageFrame(NamedTuple):
    stamp_ns: int
    frame_id: str
    pixels: np.ndarray
    encoding: str


def decode_raw_image_bytes(data: bytes) -> RawImageFrame:
    """Decode a ``foxglove.RawImage``."""
    _require_current_format(data)
    msg = _proto(data)
    if not _is_raw_image(msg):
        raise _not_a(data, "RawImage")
    height, width, step = int(msg.height), int(msg.width), int(msg.step)
    encoding = str(msg.encoding)
    channels = max(step // max(width, 1), 1)
    frame = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(height, step)[
        :, : width * channels
    ]
    return RawImageFrame(
        _proto_stamp_ns(msg.timestamp),
        str(msg.frame_id),
        frame.reshape(height, width, channels),
        encoding,
    )


def decode_compressed_image(data: bytes) -> CompressedImage:
    """Decode a compressed image message into a BGR numpy image."""
    stamp_ns, frame_id, fmt, payload = decode_compressed_image_bytes(data)
    image = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"Failed to decode compressed image (format={fmt!r})")
    return CompressedImage(stamp_ns=stamp_ns, frame_id=frame_id, format=fmt, image=image)


@dataclass
class CompressedVideo:
    stamp_ns: int
    frame_id: str
    format: str
    image: np.ndarray


def decode_compressed_video_bytes(data: bytes) -> tuple[int, str, str, bytes]:
    """(stamp_ns, frame_id, format, Annex-B access unit) without decoding the frame."""
    _require_current_format(data)
    msg = _proto(data)
    if not _is_compressed_frame(msg):
        raise _not_a(data, "compressed image or video")
    return _proto_stamp_ns(msg.timestamp), str(msg.frame_id), str(msg.format), bytes(msg.data)


def _contains_idr(access_unit: bytes) -> bool:
    start = access_unit.find(b"\x00\x00\x01")
    while 0 <= start < len(access_unit) - 3:
        if access_unit[start + 3] & 0x1F == _H264_IDR_NAL_TYPE:
            return True
        start = access_unit.find(b"\x00\x00\x01", start + 3)
    return False


class VideoStreamDecoder:
    """Decodes ``/camera/video`` into BGR frames, fed in stream order from an IDR."""

    def __init__(self) -> None:
        import av

        self._codec = av.CodecContext.create("h264", "r")
        self._started = False

    def decode(self, packet_bytes: bytes) -> list[np.ndarray]:
        """BGR frames produced by one access unit. Usually one; empty while the decoder primes."""
        import av

        if not self._started:
            if not _contains_idr(packet_bytes):
                raise ValueError("video stream must start on an IDR access unit")
            self._started = True
        packets = [av.packet.Packet(packet_bytes)]
        frames = []
        for packet in packets:
            for frame in self._codec.decode(packet):
                frames.append(frame.to_ndarray(format="bgr24"))
        return frames

    def flush(self) -> list[np.ndarray]:
        frames = []
        for frame in self._codec.decode(None):
            frames.append(frame.to_ndarray(format="bgr24"))
        return frames


def iter_video_frames(path: Path | str) -> Iterator[tuple[int, np.ndarray]]:
    """(stamp_ns, BGR frame) for every frame on ``/camera/video``, in capture order."""
    decoder = VideoStreamDecoder()
    for _topic, _log_time, payload in iter_messages(path, [CAMERA_VIDEO_TOPIC]):
        stamp_ns, _frame_id, _fmt, access_unit = decode_compressed_video_bytes(payload)
        for image in decoder.decode(access_unit):
            yield stamp_ns, image
    for image in decoder.flush():
        yield 0, image


def iter_camera_frames(
    path: Path | str, prefer_video: bool = True
) -> Iterator[tuple[int, np.ndarray]]:
    """Frames from whichever camera topic the recording carries."""
    topics = recording_topics(path)
    if prefer_video and CAMERA_VIDEO_TOPIC in topics:
        yield from iter_video_frames(path)
        return
    if CAMERA_IMAGE_TOPIC not in topics:
        raise ValueError(
            f"{path} carries neither {CAMERA_VIDEO_TOPIC} nor {CAMERA_IMAGE_TOPIC}; there are no "
            "camera frames in it"
        )
    for _topic, _log_time, payload in iter_messages(path, [CAMERA_IMAGE_TOPIC]):
        image = decode_compressed_image(payload)
        yield image.stamp_ns, image.image


@dataclass
class CameraInfo:
    stamp_ns: int
    frame_id: str
    width: int
    height: int
    distortion_model: str
    distortion: np.ndarray
    intrinsics: np.ndarray
    projection: np.ndarray
    rectification: np.ndarray = field(default_factory=lambda: np.eye(3))

    def __post_init__(self) -> None:
        for name, shape in (
            ("intrinsics", (3, 3)),
            ("projection", (3, 4)),
            ("rectification", (3, 3)),
        ):
            if getattr(self, name).shape != shape:
                raise ValueError(
                    f"CameraInfo.{name} must be {shape}, got {getattr(self, name).shape}"
                )


def decode_camera_info(data: bytes) -> CameraInfo:
    _require_current_format(data)
    msg = _proto(data)
    if not _is_camera_calibration(msg):
        raise _not_a(data, "CameraCalibration")
    k = np.asarray(list(msg.K), dtype=np.float64)
    p = np.asarray(list(msg.P), dtype=np.float64)
    r = np.asarray(list(msg.R), dtype=np.float64)
    return CameraInfo(
        stamp_ns=_proto_stamp_ns(msg.timestamp),
        frame_id=str(msg.frame_id),
        width=int(msg.width),
        height=int(msg.height),
        distortion_model=str(msg.distortion_model),
        distortion=np.asarray(list(msg.D), dtype=np.float64),
        intrinsics=k.reshape(3, 3) if k.size == 9 else np.eye(3),
        projection=p.reshape(3, 4) if p.size == 12 else np.zeros((3, 4)),
        rectification=r.reshape(3, 3) if r.size == 9 else np.eye(3),
    )


@dataclass
class Transform:
    stamp_ns: int
    parent_frame_id: str
    child_frame_id: str
    parent_from_child: np.ndarray

    @property
    def key(self) -> tuple[str, str]:
        return (self.parent_frame_id, self.child_frame_id)


def quaternion_to_rotation(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def _transform_matrix(
    tx: float, ty: float, tz: float, qx: float, qy: float, qz: float, qw: float
) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = quaternion_to_rotation(qx, qy, qz, qw)
    matrix[:3, 3] = (tx, ty, tz)
    return matrix


def decode_tf_message(data: bytes) -> list[Transform]:
    """Decode a ``foxglove.FrameTransforms`` message into 4x4 matrices."""
    _require_current_format(data)
    msg = _proto(data)
    if not _is_frame_transforms(msg):
        raise _not_a(data, "FrameTransforms")
    return [
        Transform(
            stamp_ns=_proto_stamp_ns(tf.timestamp),
            parent_frame_id=str(tf.parent_frame_id),
            child_frame_id=str(tf.child_frame_id),
            parent_from_child=_transform_matrix(
                tf.translation.x,
                tf.translation.y,
                tf.translation.z,
                tf.rotation.x,
                tf.rotation.y,
                tf.rotation.z,
                tf.rotation.w,
            ),
        )
        for tf in msg.transforms
    ]


def detections_from_json(payload: JsonObject) -> recording_pb2.Detections:
    """The JSON detections payload of older recordings as the generated message."""
    return recording_pb2.Detections(
        stamp=to_float(payload["stamp"], "stamp"),
        w=to_int(payload["w"], "w"),
        h=to_int(payload["h"], "h"),
        dets=[_detection_from_json(_json_object(d, "det")) for d in _json_list(payload["dets"])],
    )


def _detection_from_json(det: JsonObject) -> recording_pb2.Detection:
    keypoints = [_json_list(kp) for kp in _json_list(det.get("kps", []))]
    return recording_pb2.Detection(
        x1=to_float(det["x1"], "x1"),
        y1=to_float(det["y1"], "y1"),
        x2=to_float(det["x2"], "x2"),
        y2=to_float(det["y2"], "y2"),
        conf=to_float(det["conf"], "conf"),
        class_id=to_int(det["class_id"], "class_id"),
        label=str(det["label"]),
        kps=[
            recording_pb2.Keypoint(x=to_float(kp[0]), y=to_float(kp[1]), confidence=to_float(kp[2]))
            for kp in keypoints
        ],
    )


def decode_detections(data: bytes) -> recording_pb2.Detections:
    """Decode a detections message from either encoding."""
    if encoding_of(data) == ENCODING_PROTOBUF:
        return recording_pb2.Detections.FromString(bytes(data))
    return detections_from_json(decode_json(data))


def detections_stamp_ns(detections: recording_pb2.Detections) -> int:
    return int(round(detections.stamp * 1e9))


def read_detections(
    path: Path | str, topic: str = BLOB_DETECTIONS_TOPIC
) -> list[recording_pb2.Detections]:
    """Read every detections message on a topic from an MCAP recording, in log-time order."""
    return [decode_detections(data) for _topic, _ts, data in iter_messages(path, [topic])]


_POINT_FIELD_DTYPES = {
    1: np.uint8,
    2: np.int8,
    3: np.uint16,
    4: np.int16,
    5: np.uint32,
    6: np.int32,
    7: np.float32,
    8: np.float64,
}


def decode_point_cloud(data: bytes) -> np.ndarray:
    """``foxglove.PointCloud`` to an (N, 3) float32 array of x, y, z."""
    msg = _proto(data)
    if not _is_point_cloud(msg):
        raise _not_a(data, "PointCloud")
    stride = int(msg.point_stride)
    buffer = bytes(msg.data)
    if stride == 0 or not buffer:
        return np.zeros((0, 3), dtype=np.float32)
    count = len(buffer) // stride
    columns = []
    for name in ("x", "y", "z"):
        matching = [f for f in msg.fields if f.name == name]
        if not matching:
            raise ValueError(f"PointCloud has no {name!r} field")
        f = matching[0]
        dtype = np.dtype(_POINT_FIELD_DTYPES[int(f.type)]).newbyteorder("<")
        view = np.ndarray(
            (count,), dtype=dtype, buffer=buffer, offset=int(f.offset), strides=(stride,)
        )
        columns.append(view.astype(np.float32))
    return np.stack(columns, axis=1)


class _NamedEnum(str, Enum):
    def __str__(self) -> str:
        return str(self.value)


class LineType(_NamedEnum):
    LINE_STRIP = "LINE_STRIP"
    LINE_LOOP = "LINE_LOOP"
    LINE_LIST = "LINE_LIST"


class DeletionType(_NamedEnum):
    MATCHING_ID = "MATCHING_ID"
    ALL = "ALL"


class LogLevel(_NamedEnum):
    UNKNOWN = "UNKNOWN"
    DEBUG = "DEBUG"
    INFO = "INFO"
    WARN = "WARN"
    ERROR = "ERROR"
    FATAL = "FATAL"


@dataclass
class Pose:
    position: tuple[float, float, float] = (0.0, 0.0, 0.0)
    orientation_xyzw: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)


@dataclass
class Color:
    r: float = 0.0
    g: float = 0.0
    b: float = 0.0
    a: float = 1.0


@dataclass
class LinePrimitive:
    type: LineType
    pose: Pose
    thickness: float
    scale_invariant: bool
    points: list[tuple[float, float, float]]
    color: Color


@dataclass
class CubePrimitive:
    pose: Pose
    size: tuple[float, float, float]
    color: Color


@dataclass
class SpherePrimitive:
    pose: Pose
    size: tuple[float, float, float]
    color: Color


@dataclass
class ArrowPrimitive:
    pose: Pose
    shaft_length: float
    shaft_diameter: float
    head_length: float
    head_diameter: float
    color: Color


@dataclass
class TextPrimitive:
    pose: Pose
    billboard: bool
    font_size: float
    scale_invariant: bool
    color: Color
    text: str


@dataclass
class SceneEntity:
    id: str
    frame_id: str
    stamp_ns: int
    lifetime_ns: int = 0
    frame_locked: bool = False
    lines: list[LinePrimitive] = field(default_factory=list)
    cubes: list[CubePrimitive] = field(default_factory=list)
    spheres: list[SpherePrimitive] = field(default_factory=list)
    arrows: list[ArrowPrimitive] = field(default_factory=list)
    texts: list[TextPrimitive] = field(default_factory=list)

    @property
    def namespace(self) -> str:
        """The legacy marker ``ns`` (everything before the last ``/`` in the id)."""
        return self.id.rsplit("/", 1)[0] if "/" in self.id else self.id

    @property
    def index(self) -> int:
        """The legacy marker ``id`` (the integer after the last ``/`` in the id), or -1."""
        tail = self.id.rsplit("/", 1)[-1] if "/" in self.id else ""
        try:
            return int(tail)
        except ValueError:
            return -1


@dataclass
class SceneEntityDeletion:
    type: DeletionType
    id: str
    stamp_ns: int


@dataclass
class SceneUpdate:
    entities: list[SceneEntity] = field(default_factory=list)
    deletions: list[SceneEntityDeletion] = field(default_factory=list)


_LINE_TYPES = {0: LineType.LINE_STRIP, 1: LineType.LINE_LOOP, 2: LineType.LINE_LIST}
_DELETION_TYPES = {0: DeletionType.MATCHING_ID, 1: DeletionType.ALL}


def _proto_pose(pose: _ProtoPose) -> Pose:
    return Pose(
        position=(pose.position.x, pose.position.y, pose.position.z),
        orientation_xyzw=(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ),
    )


def _proto_color(color: _ProtoColor) -> Color:
    return Color(r=color.r, g=color.g, b=color.b, a=color.a)


def _proto_entity(e: _ProtoSceneEntity) -> SceneEntity:
    entity = SceneEntity(
        id=str(e.id),
        frame_id=str(e.frame_id),
        stamp_ns=_proto_stamp_ns(e.timestamp),
        lifetime_ns=int(e.lifetime.seconds) * _NS + int(e.lifetime.nanos),
        frame_locked=bool(e.frame_locked),
    )
    for line in e.lines:
        entity.lines.append(
            LinePrimitive(
                type=_LINE_TYPES.get(int(line.type), LineType.LINE_STRIP),
                pose=_proto_pose(line.pose),
                thickness=float(line.thickness),
                scale_invariant=bool(line.scale_invariant),
                points=[(p.x, p.y, p.z) for p in line.points],
                color=_proto_color(line.color),
            )
        )
    for cube in e.cubes:
        entity.cubes.append(
            CubePrimitive(
                pose=_proto_pose(cube.pose),
                size=(cube.size.x, cube.size.y, cube.size.z),
                color=_proto_color(cube.color),
            )
        )
    for sphere in e.spheres:
        entity.spheres.append(
            SpherePrimitive(
                pose=_proto_pose(sphere.pose),
                size=(sphere.size.x, sphere.size.y, sphere.size.z),
                color=_proto_color(sphere.color),
            )
        )
    for arrow in e.arrows:
        entity.arrows.append(
            ArrowPrimitive(
                pose=_proto_pose(arrow.pose),
                shaft_length=float(arrow.shaft_length),
                shaft_diameter=float(arrow.shaft_diameter),
                head_length=float(arrow.head_length),
                head_diameter=float(arrow.head_diameter),
                color=_proto_color(arrow.color),
            )
        )
    for text in e.texts:
        entity.texts.append(
            TextPrimitive(
                pose=_proto_pose(text.pose),
                billboard=bool(text.billboard),
                font_size=float(text.font_size),
                scale_invariant=bool(text.scale_invariant),
                color=_proto_color(text.color),
                text=str(text.text),
            )
        )
    return entity


def decode_scene_update(data: bytes) -> SceneUpdate:
    """``foxglove.SceneUpdate`` to entities and deletions."""
    _require_current_format(data)
    msg = _proto(data)
    if not _is_scene_update(msg):
        raise _not_a(data, "SceneUpdate")
    update = SceneUpdate()
    for e in msg.entities:
        update.entities.append(_proto_entity(e))
    for d in msg.deletions:
        update.deletions.append(
            SceneEntityDeletion(
                type=_DELETION_TYPES.get(int(d.type), DeletionType.MATCHING_ID),
                id=str(d.id),
                stamp_ns=_proto_stamp_ns(d.timestamp),
            )
        )
    return update


@dataclass
class LogMessage:
    stamp_ns: int
    level: LogLevel
    name: str
    message: str
    file: str
    line: int


_FOXGLOVE_LOG_LEVELS = {
    0: LogLevel.UNKNOWN,
    1: LogLevel.DEBUG,
    2: LogLevel.INFO,
    3: LogLevel.WARN,
    4: LogLevel.ERROR,
    5: LogLevel.FATAL,
}


def decode_log(data: bytes) -> LogMessage:
    """``foxglove.Log``."""
    _require_current_format(data)
    msg = _proto(data)
    if not _is_log(msg):
        raise _not_a(data, "Log")
    return LogMessage(
        stamp_ns=_proto_stamp_ns(msg.timestamp),
        level=_FOXGLOVE_LOG_LEVELS.get(int(msg.level), LogLevel.UNKNOWN),
        name=str(msg.name),
        message=str(msg.message),
        file=str(msg.file),
        line=int(msg.line),
    )


def match_stamps(
    reference_ns: list[int], candidate_ns: list[int], tolerance_ns: int = 1_000_000
) -> dict[int, int]:
    """Match each reference stamp to the nearest candidate stamp within tolerance."""
    matches: dict[int, int] = {}
    if not reference_ns or not candidate_ns:
        return matches
    sorted_candidates = sorted(candidate_ns)
    arr = np.asarray(sorted_candidates, dtype=np.int64)
    for ref in reference_ns:
        idx = int(np.searchsorted(arr, ref))
        best: int | None = None
        for j in (idx - 1, idx):
            if 0 <= j < len(arr):
                if best is None or abs(int(arr[j]) - ref) < abs(best - ref):
                    best = int(arr[j])
        if best is not None and abs(best - ref) <= tolerance_ns:
            matches[ref] = best
    return matches
