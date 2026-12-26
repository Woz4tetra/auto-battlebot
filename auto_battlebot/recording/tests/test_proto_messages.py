from __future__ import annotations

from pathlib import Path

from google.protobuf import descriptor_pb2

from auto_battlebot.json_types import JsonObject, JsonValue
from auto_battlebot.msg import recording_pb2
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.recording import mcap_io, mcap_write, proto_messages, sysid_io

FIXTURES = REPO_ROOT / "tests" / "fixtures" / "msg"
STAMP_ABOVE_2_POW_53 = 1788011445339499712


def _fixture(name: str) -> bytes:
    return bytes.fromhex((FIXTURES / name).read_text().strip())


def golden_frame_meta() -> recording_pb2.FrameMeta:
    return recording_pb2.FrameMeta(image_stamp_ns=STAMP_ABOVE_2_POW_53, video_frame_index=42)


def test_python_encodes_the_golden_frame_meta() -> None:
    assert golden_frame_meta().SerializeToString() == _fixture("frame_meta.hex")


def test_python_decodes_the_golden_frame_meta() -> None:
    assert recording_pb2.FrameMeta.FromString(_fixture("frame_meta.hex")) == golden_frame_meta()


def test_schema_matches_the_descriptor_set_cpp_builds() -> None:
    name, data = proto_messages.proto_schema(recording_pb2.FrameMeta)
    assert name == "auto_battlebot.msg.FrameMeta"
    ours = descriptor_pb2.FileDescriptorSet.FromString(data)
    pinned = descriptor_pb2.FileDescriptorSet.FromString(_fixture("frame_meta.fds.hex"))
    assert ours == pinned


def test_descriptor_set_lists_imports_first_and_once() -> None:
    data = proto_messages.file_descriptor_set(descriptor_pb2.DESCRIPTOR)
    files = descriptor_pb2.FileDescriptorSet.FromString(data).file
    assert [f.name for f in files] == ["google/protobuf/descriptor.proto"]


def _write_both(path: Path) -> None:
    with mcap_write.McapWriter(path) as writer:
        writer.log_json(
            "/camera/frame_meta",
            {"image_stamp_ns": str(STAMP_ABOVE_2_POW_53), "video_frame_index": 42},
            1,
            schema=("auto_battlebot.FrameMeta", "{}"),
        )
        writer.log_proto("/camera/frame_meta_pb", golden_frame_meta(), 2)


def test_decode_frame_meta_gives_the_same_result_from_both_encodings(tmp_path: Path) -> None:
    path = tmp_path / "both.mcap"
    _write_both(path)
    metas = {
        topic: mcap_io.decode_frame_meta(data) for topic, _t, data in mcap_io.iter_messages(path)
    }
    assert metas["/camera/frame_meta"] == metas["/camera/frame_meta_pb"]
    assert metas["/camera/frame_meta_pb"].image_stamp_ns == STAMP_ABOVE_2_POW_53


def test_log_proto_writes_a_protobuf_channel_with_a_descriptor_set(tmp_path: Path) -> None:
    path = tmp_path / "both.mcap"
    _write_both(path)
    tagged = [
        data for topic, _t, data in mcap_io.iter_messages(path) if topic == "/camera/frame_meta_pb"
    ]
    assert mcap_io.encoding_of(tagged[0]) == "protobuf"
    assert tagged[0].schema_name == "auto_battlebot.msg.FrameMeta"


def test_decode_frame_meta_returns_the_generated_class_from_legacy_json() -> None:
    legacy = mcap_io.MessageBytes(
        f'{{"image_stamp_ns": "{STAMP_ABOVE_2_POW_53}", "svo_frame_index": 42}}'.encode(),
        "json",
        "auto_battlebot.FrameMeta",
        "/camera/frame_meta",
    )
    assert mcap_io.decode_frame_meta(legacy) == golden_frame_meta()


def test_svo_path_comes_only_from_legacy_json() -> None:
    legacy = mcap_io.MessageBytes(
        b'{"image_stamp_ns": "1", "video_frame_index": 0, "svo_path": "data/svo/a.svo2"}',
        "json",
        "auto_battlebot.FrameMeta",
        "/camera/frame_meta",
    )
    assert mcap_io.frame_meta_svo_path(legacy) == "data/svo/a.svo2"
    current = mcap_io.MessageBytes(
        golden_frame_meta().SerializeToString(),
        "protobuf",
        "auto_battlebot.msg.FrameMeta",
        "/camera/frame_meta",
    )
    assert mcap_io.frame_meta_svo_path(current) == ""


def test_detections_decode_the_same_from_both_encodings(tmp_path: Path) -> None:
    golden = recording_pb2.Detections.FromString(_fixture("detections.hex"))
    det = golden.dets[0]
    legacy = {
        "stamp": golden.stamp,
        "w": golden.w,
        "h": golden.h,
        "dets": [
            {
                "x1": det.x1,
                "y1": det.y1,
                "x2": det.x2,
                "y2": det.y2,
                "conf": det.conf,
                "class_id": det.class_id,
                "label": det.label,
                "kps": [[k.x, k.y, k.confidence] for k in det.kps],
            }
        ],
    }
    path = tmp_path / "detections.mcap"
    with mcap_write.McapWriter(path) as writer:
        writer.log_json(
            mcap_io.BLOB_DETECTIONS_TOPIC, legacy, 1, schema=("auto_battlebot.Detections", "{}")
        )
        writer.log_proto(mcap_io.KEYPOINT_DETECTIONS_TOPIC, golden, 2)
    assert mcap_io.read_detections(path, mcap_io.BLOB_DETECTIONS_TOPIC) == [golden]
    assert mcap_io.read_detections(path, mcap_io.KEYPOINT_DETECTIONS_TOPIC) == [golden]


def _legacy_tags(tags: recording_pb2.AprilTagRobotTags, with_roi: bool) -> JsonObject:
    roi: JsonValue = [tags.roi.x, tags.roi.y, tags.roi.w, tags.roi.h] if with_roi else None
    return {
        "image_stamp_ns": tags.image_stamp_ns,
        "frame_id": tags.frame_id,
        "camera": {
            "fx": tags.camera.fx,
            "fy": tags.camera.fy,
            "cx": tags.camera.cx,
            "cy": tags.camera.cy,
            "width": tags.camera.width,
            "height": tags.camera.height,
        },
        "tag_size_m": tags.tag_size_m,
        "roi": roi,
        "detections": [
            {
                "id": det.id,
                "corners": [[c.u, c.v] for c in det.corners],
                "decision_margin": None,
                "solutions": [
                    {
                        "rvec": list(sol.rvec),
                        "tvec": list(sol.tvec),
                        "reprojection_error_px": sol.reprojection_error_px,
                    }
                    for sol in det.solutions
                ],
            }
            for det in tags.detections
        ],
    }


def test_legacy_robot_tags_json_becomes_the_generated_message() -> None:
    golden = recording_pb2.AprilTagRobotTags.FromString(_fixture("apriltag_robot_tags.hex"))
    assert sysid_io.robot_tags_from_json(_legacy_tags(golden, with_roi=True)) == golden
    full_frame = sysid_io.robot_tags_from_json(_legacy_tags(golden, with_roi=False))
    assert not full_frame.HasField("roi")
    assert not full_frame.detections[0].HasField("decision_margin")


def test_robot_tags_protobuf_channel_reads_back_as_numpy(tmp_path: Path) -> None:
    golden = recording_pb2.AprilTagRobotTags.FromString(_fixture("apriltag_robot_tags.hex"))
    path = tmp_path / "tags.mcap"
    with mcap_write.McapWriter(path) as writer:
        writer.log_proto(sysid_io.ROBOT_TAGS_TOPIC, golden, 7)
    (frame,) = sysid_io.load_robot_tags(path)
    assert (frame.log_time_ns, frame.image_stamp_ns) == (7, golden.image_stamp_ns)
    assert frame.roi == (820, 410, 240, 236)
    (det,) = frame.detections
    assert det.decision_margin is None
    assert det.corners_aruco_order_px.tolist()[0] == [900.1, 480.2]
    assert det.solutions[0].tvec_camera_m.tolist() == [-0.05, 0.02, 0.71]
