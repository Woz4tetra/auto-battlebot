# noqa: INP001
Import("env")  # noqa: F821
from pathlib import Path

golden = Path(env.subst("$PROJECT_DIR")).parents[1] / "tests/fixtures/msg/hello.hex"  # noqa: F821
data = bytes.fromhex(golden.read_text().strip())
env.Append(CPPDEFINES=[("HELLO_GOLDEN_BYTES", "{" + ",".join(str(b) for b in data) + "}")])  # noqa: F821
