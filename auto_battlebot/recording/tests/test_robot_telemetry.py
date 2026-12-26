"""Robot telemetry rows round trip through both encodings of ``/robot/espnow_telemetry``."""

import json
import math

from auto_battlebot.msg.link import link_pb2
from auto_battlebot.msg.telemetry_pb2 import RobotTelemetry
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.recording import robot_telemetry
from auto_battlebot.recording.mcap_io import MessageBytes

TOPIC = "/robot/espnow_telemetry"


def test_every_column_survives_a_protobuf_round_trip() -> None:
    row = {
        name: {"bool": True, "float64": 1.5, "Int64": 3}[dtype]
        for name, dtype in robot_telemetry.TELEMETRY_COLUMNS
    }
    data = robot_telemetry.robot_telemetry(row).SerializeToString()
    message = MessageBytes(data, "protobuf", "auto_battlebot.msg.RobotTelemetry", TOPIC)
    assert robot_telemetry.decode_robot_telemetry(message) == row


def test_json_recordings_still_decode() -> None:
    row = {"timestamp_ms": 7, "vbat": None}
    message = MessageBytes(
        json.dumps(row).encode(), "json", "auto_battlebot.EspNowTelemetry", TOPIC
    )
    assert robot_telemetry.decode_robot_telemetry(message) == row


def test_absent_and_non_finite_values_read_as_none() -> None:
    row = robot_telemetry.flat_row(RobotTelemetry(robot=link_pb2.Telemetry(a_percent=math.nan)))
    assert row["a_percent"] is None
    assert row["vbat"] is None
    assert row["round_trip_us"] is None
    assert row["guard_scale"] is None
    assert row["b_percent"] == 0.0


def test_leaf_names_are_unique() -> None:
    names = [name for name, _ in robot_telemetry.TELEMETRY_COLUMNS]
    assert len(names) == len(set(names))


def test_golden_robot_frame_reads_as_a_row() -> None:
    golden = REPO_ROOT / "tests" / "fixtures" / "msg" / "link_telemetry.hex"
    message = link_pb2.Telemetry.FromString(bytes.fromhex(golden.read_text().strip()))
    row = robot_telemetry.flat_row(message)
    assert robot_telemetry.link_telemetry(row) == message
