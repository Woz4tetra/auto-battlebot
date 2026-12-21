from __future__ import annotations

from auto_battlebot.msg.hello_pb2 import Hello, HelloPoint
from auto_battlebot.paths import REPO_ROOT

GOLDEN = bytes.fromhex((REPO_ROOT / "tests/fixtures/msg/hello.hex").read_text().strip())


def golden_message() -> Hello:
    return Hello(
        name="hello",
        value=1.5,
        stamp_ns=1732838400123456789,
        samples=[0.25, -2.0],
        kind=Hello.KIND_GREETING,
        maybe=0.0,
        point=HelloPoint(x=1.0, y=-1.0),
    )


def test_python_encodes_the_golden_bytes() -> None:
    assert golden_message().SerializeToString() == GOLDEN


def test_python_decodes_the_golden_bytes() -> None:
    decoded = Hello.FromString(GOLDEN)
    assert decoded == golden_message()
    assert decoded.HasField("maybe")
    assert decoded.stamp_ns == 1732838400123456789
