from __future__ import annotations

from pathlib import Path

from google.protobuf import descriptor_pb2

from auto_battlebot.msg import recording_pb2
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.recording import mcap_io, mcap_write, proto_messages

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
