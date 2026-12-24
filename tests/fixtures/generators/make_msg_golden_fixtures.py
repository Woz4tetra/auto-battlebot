"""Write the `tests/fixtures/msg/` golden bytes and descriptor sets for `proto/` messages."""

from __future__ import annotations

from google.protobuf.message import Message

from auto_battlebot.msg import recording_pb2
from auto_battlebot.msg.link import link_pb2
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.recording import proto_messages

OUT = REPO_ROOT / "tests" / "fixtures" / "msg"


def link_telemetry() -> link_pb2.Telemetry:
    """Every field set, integers at the widest value their nanopb type holds."""
    message = link_pb2.Telemetry()
    fill_with_widest_values(message)
    message.flip_switch = -128
    for name in ("imu_calib_sys", "imu_calib_gyro", "imu_calib_accel", "imu_calib_mag"):
        setattr(message.imu, name, 255)
    for name in ("guard_state", "guard_sensors", "stall_flags"):
        setattr(message.guard, name, 255)
    message.guard.erpm_crc_errors = 65535
    message.espnow.espnow_channel = 255
    message.espnow.espnow_lq = 255
    return message


def fill_with_widest_values(message: Message) -> None:
    for field in message.DESCRIPTOR.fields:
        if field.message_type is not None:
            fill_with_widest_values(getattr(message, field.name))
        elif field.type == field.TYPE_FLOAT:
            setattr(message, field.name, field.number + 0.5)
        elif field.type == field.TYPE_BOOL:
            setattr(message, field.name, True)
        elif field.type != field.TYPE_SINT32:
            setattr(message, field.name, 0xFFFFFFFF)


def golden_messages() -> dict[str, Message]:
    return {
        "frame_meta": recording_pb2.FrameMeta(
            image_stamp_ns=1788011445339499712, video_frame_index=42
        ),
        "link_command": link_pb2.Command(
            seq=0x01020304, jetson_tx_us=4_000_000_000, channel_a=-0.25, channel_b=1.0
        ),
        "link_telemetry": link_telemetry(),
        "link_tunable_set": link_pb2.TunableSet(
            id=link_pb2.TUNABLE_ID_RIGHT_ESC_DEADZONE, value=3.5
        ),
        "link_stats": link_pb2.LinkStats(
            sent=1000, acked=990, failed=10, last_rtt_us=850, channel=1, robot_known=True
        ),
    }


def fixture_files() -> dict[str, str]:
    files: dict[str, str] = {}
    for stem, message in golden_messages().items():
        files[f"{stem}.hex"] = message.SerializeToString().hex() + "\n"
        _name, schema = proto_messages.proto_schema(message)
        files[f"{stem}.fds.hex"] = schema.hex() + "\n"
    return files


def main() -> None:
    for name, text in fixture_files().items():
        (OUT / name).write_text(text)
        print(f"wrote {OUT / name}")


if __name__ == "__main__":
    main()
