"""Write the `tests/fixtures/msg/` golden bytes and descriptor sets for `proto/` messages."""

from __future__ import annotations

from google.protobuf.message import Message

from auto_battlebot.msg import recording_pb2
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.recording import proto_messages

OUT = REPO_ROOT / "tests" / "fixtures" / "msg"


def golden_messages() -> dict[str, Message]:
    return {
        "frame_meta": recording_pb2.FrameMeta(
            image_stamp_ns=1788011445339499712, video_frame_index=42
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
