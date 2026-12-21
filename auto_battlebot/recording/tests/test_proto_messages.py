from __future__ import annotations

import math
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


def test_message_class_finds_generated_messages_only() -> None:
    assert proto_messages.message_class("auto_battlebot.msg.FrameMeta") is not None
    assert proto_messages.message_class("auto_battlebot.FrameMeta") is None
    assert proto_messages.message_class("foxglove.CompressedImage") is None


def test_to_dict_keeps_zero_fields_and_64_bit_ints() -> None:
    meta = recording_pb2.FrameMeta(image_stamp_ns=STAMP_ABOVE_2_POW_53, video_frame_index=0)
    assert proto_messages.to_dict(meta) == {
        "image_stamp_ns": STAMP_ABOVE_2_POW_53,
        "video_frame_index": 0,
    }


def test_to_dict_maps_non_finite_doubles_to_none() -> None:
    value = descriptor_pb2.UninterpretedOption(double_value=math.nan)
    assert proto_messages.to_dict(value)["double_value"] is None


def test_to_dict_gives_none_for_absent_optionals_and_strips_enum_prefixes() -> None:
    field = descriptor_pb2.FieldDescriptorProto(
        name="x", type=descriptor_pb2.FieldDescriptorProto.TYPE_DOUBLE
    )
    out = proto_messages.to_dict(field)
    assert out["number"] is None
    assert out["type"] == "double"
    nested = proto_messages.to_dict(descriptor_pb2.DescriptorProto(field=[field]))
    assert isinstance(nested["field"], list)
    assert nested["field"][0] == out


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


def test_decode_dict_reads_protobuf_frame_meta(tmp_path: Path) -> None:
    path = tmp_path / "both.mcap"
    _write_both(path)
    dicts = {topic: mcap_io.decode_dict(data) for topic, _t, data in mcap_io.iter_messages(path)}
    assert dicts["/camera/frame_meta_pb"] == {
        "image_stamp_ns": STAMP_ABOVE_2_POW_53,
        "video_frame_index": 42,
    }
    assert dicts["/camera/frame_meta"]["video_frame_index"] == 42


def test_log_proto_writes_a_protobuf_channel_with_a_descriptor_set(tmp_path: Path) -> None:
    path = tmp_path / "both.mcap"
    _write_both(path)
    tagged = [
        data for topic, _t, data in mcap_io.iter_messages(path) if topic == "/camera/frame_meta_pb"
    ]
    assert mcap_io.encoding_of(tagged[0]) == "protobuf"
    assert tagged[0].schema_name == "auto_battlebot.msg.FrameMeta"


def test_decode_dict_finds_the_generated_class_by_schema_name() -> None:
    raw = golden_frame_meta().SerializeToString()
    tagged = mcap_io.MessageBytes(raw, "protobuf", "auto_battlebot.msg.FrameMeta", "/x")
    assert mcap_io.decode_dict(tagged)["video_frame_index"] == 42
