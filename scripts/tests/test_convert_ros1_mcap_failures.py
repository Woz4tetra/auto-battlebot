"""convert_one reports a torn or unreadable input as a failed status instead of raising."""

from __future__ import annotations

import importlib.util
import json
import struct
import sys
from pathlib import Path

from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.recording import mcap_io, mcap_write

SCRIPT = REPO_ROOT / "scripts" / "convert_ros1_mcap.py"
SPEC = importlib.util.spec_from_file_location("convert_ros1_mcap", SCRIPT)
assert SPEC is not None and SPEC.loader is not None
convert = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = convert
SPEC.loader.exec_module(convert)

MCAP_MAGIC = b"\x89MCAP0\r\n"


def test_torn_header_fails_the_file_without_raising(tmp_path: Path) -> None:
    src = tmp_path / "torn.mcap"
    src.write_bytes(MCAP_MAGIC + b"\x01\xff")
    status, detail = convert.convert_one(src, tmp_path / "out.mcap", check=False, overwrite=False)
    assert status == "failed"
    assert detail.startswith("unreadable header")


def test_non_mcap_bytes_fail_the_file_without_raising(tmp_path: Path) -> None:
    src = tmp_path / "junk.mcap"
    src.write_bytes(b"not an mcap file at all")
    status, _ = convert.convert_one(src, tmp_path / "out.mcap", check=False, overwrite=False)
    assert status == "failed"


def test_empty_file_is_skipped(tmp_path: Path) -> None:
    src = tmp_path / "empty.mcap"
    src.write_bytes(b"")
    status, _ = convert.convert_one(src, tmp_path / "out.mcap", check=False, overwrite=False)
    assert status == "skipped"


def test_blob_detections_convert_to_protobuf(tmp_path: Path) -> None:
    det = {"x1": 1.0, "y1": 2.0, "x2": 3.0, "y2": 4.0, "conf": 0.5, "class_id": 0, "label": "a"}
    payload = {"stamp": 1.5, "w": 1280, "h": 720, "dets": [{**det, "kps": [[5.0, 6.0, 0.7]]}]}
    text = json.dumps(payload).encode()
    out = tmp_path / "out.mcap"
    with mcap_write.McapWriter(out) as writer:
        ros1_string = struct.pack("<I", len(text)) + text
        convert._convert_string(writer, mcap_io.BLOB_DETECTIONS_TOPIC, ros1_string, 10)
    ((_, _, data),) = mcap_io.iter_messages(out)
    assert mcap_io.encoding_of(data) == mcap_io.ENCODING_PROTOBUF
    assert mcap_io.read_detections(out, mcap_io.BLOB_DETECTIONS_TOPIC) == [
        mcap_io.detections_from_json(payload)
    ]
