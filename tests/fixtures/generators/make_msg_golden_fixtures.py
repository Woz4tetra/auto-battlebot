"""Write the `tests/fixtures/msg/` golden bytes and descriptor sets for `proto/` messages."""

from __future__ import annotations

from google.protobuf.message import Message

from auto_battlebot.msg import recording_pb2
from auto_battlebot.msg.calibration import calibration_pb2
from auto_battlebot.msg.link import link_pb2
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.recording import mcap_io, mcap_write, proto_messages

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
        "detections": recording_pb2.Detections(
            stamp=1.5,
            w=1280,
            h=720,
            dets=[
                recording_pb2.Detection(
                    x1=10.0,
                    y1=20.0,
                    x2=110.0,
                    y2=120.0,
                    conf=0.9123,
                    class_id=1,
                    label="mr_stabs_mk1",
                    kps=[recording_pb2.Keypoint(x=55.0, y=70.0, confidence=0.98)],
                )
            ],
        ),
        "apriltag_robot_tags": recording_pb2.AprilTagRobotTags(
            image_stamp_ns=1788011445339499776,
            frame_id="camera",
            camera=recording_pb2.CameraIntrinsics(
                fx=665.0, fy=716.0, cx=960.0, cy=600.0, width=1920, height=1200
            ),
            tag_size_m=0.064,
            roi=recording_pb2.PixelRoi(x=820, y=410, w=240, h=236),
            detections=[
                recording_pb2.TagDetection(
                    id=76,
                    corners=[
                        recording_pb2.PixelPoint(u=900.1, v=480.2),
                        recording_pb2.PixelPoint(u=960.3, v=481.0),
                        recording_pb2.PixelPoint(u=959.8, v=540.9),
                        recording_pb2.PixelPoint(u=899.7, v=540.1),
                    ],
                    solutions=[
                        recording_pb2.PnpSolution(
                            rvec=[3.1, 0.02, 0.1],
                            tvec=[-0.05, 0.02, 0.71],
                            reprojection_error_px=0.12,
                        )
                    ],
                )
            ],
        ),
        "calibration_metadata": calibration_pb2.Metadata(
            t=10.0,
            camera_matrix=[800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0],
            dist_coeffs=[0.01, -0.02, 0.0, 0.0, 0.0],
            image_width=640,
            image_height=480,
            tag_size=0.1,
            tag_id=3,
            yaw_offset_deg=-90.0,
            floor=calibration_pb2.FloorBoard(
                cols=5, rows=7, marker_size=0.08, marker_sep=0.02, first_id=100
            ),
            image_format=calibration_pb2.IMAGE_FORMAT_RAW,
            clock="CLOCK_MONOTONIC",
        ),
        "transmitter_channels": calibration_pb2.TransmitterChannels(
            sample_t=10.99, channels=[100, -200, 0]
        ),
        "drive_command": calibration_pb2.DriveCommand(
            cmd_lin=0.5, cmd_ang=-0.25, trainer_lin=250, trainer_ang=-125, label="step"
        ),
        "diagnostics": mcap_write.diagnostics_message(
            {"tick": mcap_io.DiagnosticSection(1, "slow", {"elapsed_ms": 12.5}, 40.5, True)}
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
