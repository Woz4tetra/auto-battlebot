"""scripts/gen_proto.sh: the committed generated code is current and hello stays out of it."""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import pytest

from auto_battlebot.paths import REPO_ROOT

SCRIPT = REPO_ROOT / "scripts" / "gen_proto.sh"
PROTOC = Path(f"/opt/protobuf-{(REPO_ROOT / '.protobuf-version').read_text().strip()}/bin/protoc")
PROTOC_GEN_ES = REPO_ROOT / "web" / "node_modules" / ".bin" / "protoc-gen-es"

MISSING_TOOLCHAIN = "needs install/install_protobuf.sh and web/node_modules"


def require_toolchain() -> None:
    """Skip on a dev box without protoc or protoc-gen-es; fail in CI, where both must exist."""
    if PROTOC.exists() and PROTOC_GEN_ES.exists():
        return
    if os.environ.get("CI"):
        pytest.fail(f"CI runner is missing the protobuf toolchain: {MISSING_TOOLCHAIN}")
    pytest.skip(MISSING_TOOLCHAIN)


def test_committed_generated_code_is_current() -> None:
    require_toolchain()
    result = subprocess.run([str(SCRIPT), "--check"], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr


def test_hello_has_no_host_generated_code() -> None:
    assert not list((REPO_ROOT / "auto_battlebot" / "msg").glob("hello_pb2*"))
    assert not list((REPO_ROOT / "web" / "src" / "generated" / "msg").rglob("hello_pb.ts"))


def test_every_host_proto_has_committed_python_and_ts() -> None:
    proto_root = REPO_ROOT / "proto"
    for proto in proto_root.rglob("*.proto"):
        if proto.name == "hello.proto":
            continue
        stem = proto.relative_to(proto_root).with_suffix("")
        assert (REPO_ROOT / f"{stem}_pb2.py").is_file(), stem
        assert (REPO_ROOT / "web/src/generated/msg" / f"{stem}_pb.ts").is_file(), stem


def test_missing_toolchain_fails_in_ci_and_skips_elsewhere(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    monkeypatch.setattr(sys.modules[__name__], "PROTOC", tmp_path / "no-protoc")
    monkeypatch.setenv("CI", "true")
    with pytest.raises(pytest.fail.Exception):
        require_toolchain()
    monkeypatch.delenv("CI")
    with pytest.raises(pytest.skip.Exception):
        require_toolchain()
