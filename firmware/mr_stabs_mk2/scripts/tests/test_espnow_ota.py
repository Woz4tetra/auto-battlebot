"""The OTA sender window and the robot's acknowledgement cadence stay compatible."""

from __future__ import annotations

import importlib.util
import re
import sys
from pathlib import Path
from types import ModuleType
from typing import Protocol

import pytest

import serial
from auto_battlebot.paths import REPO_ROOT

ROOT = REPO_ROOT
TRACKER_H = ROOT / "firmware/shared/espnow_protocol/src/command_tracker.h"
PROTOCOL_H = ROOT / "firmware/shared/espnow_protocol/src/espnow_protocol.h"
OTA_PY = ROOT / "firmware/mr_stabs_mk2/scripts/espnow_ota.py"
BLOCK_ERASE_S = 0.150


class RecordingPort:
    def __init__(self) -> None:
        self.writes: list[bytes] = []

    def write(self, data: bytes) -> None:
        self.writes.append(data)


@pytest.fixture(scope="module")
def ota() -> ModuleType:
    spec = importlib.util.spec_from_file_location("espnow_ota_under_test", OTA_PY)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class _OtaStatus(Protocol):
    state: int
    next_offset: int
    error: int
    running_md5: bytes


def status(ota: ModuleType, next_offset: int) -> _OtaStatus:
    return ota.OtaStatus(ota.OTA_RECEIVING, next_offset, 0, b"\x00" * 16)


def test_ack_every_stays_below_host_window() -> None:
    ack_every = int(re.search(r"ACK_EVERY = (\d+);", TRACKER_H.read_text()).group(1))  # type: ignore[union-attr]
    window = int(re.search(r"^WINDOW_CHUNKS = (\d+)", OTA_PY.read_text(), re.M).group(1))  # type: ignore[union-attr]
    assert 0 < ack_every < window


def test_chunk_size_matches_protocol_header(ota: ModuleType) -> None:
    match = re.search(r"OTA_CHUNK_DATA = (\d+);", PROTOCOL_H.read_text())
    assert match is not None
    assert ota.CHUNK == int(match.group(1))


def test_progress_timeout_exceeds_block_erase(ota: ModuleType) -> None:
    assert ota.PROGRESS_TIMEOUT_S > BLOCK_ERASE_S


def test_one_goback_per_dropped_chunk(ota: ModuleType) -> None:
    transfer = ota.Transfer(RecordingPort(), None, b"\x01" * (ota.CHUNK * ota.WINDOW_CHUNKS))
    transfer.fill_window()
    in_flight_end = transfer.send_offset
    assert in_flight_end == ota.CHUNK * ota.WINDOW_CHUNKS
    transfer.apply(status(ota, ota.CHUNK))
    assert transfer.send_offset == ota.CHUNK
    transfer.send_offset = in_flight_end
    transfer.apply(status(ota, ota.CHUNK))
    assert transfer.send_offset == in_flight_end


def run_main_with_service(
    ota: ModuleType, monkeypatch: pytest.MonkeyPatch, tmp_path: Path, active: bool
) -> list[str]:
    calls: list[str] = []
    image = tmp_path / "firmware.bin"
    image.write_bytes(b"\x00")

    def refuse_port(port: str, baud: int, timeout: float) -> None:
        raise serial.SerialException("busy")

    monkeypatch.setattr(ota, "service_active", lambda: active)
    monkeypatch.setattr(ota, "systemctl", calls.append)
    monkeypatch.setattr(ota, "open_esp32_serial", refuse_port)
    monkeypatch.setattr(sys, "argv", ["espnow_ota.py", str(image), "--manage-service"])
    assert ota.main() == 1
    return calls


def test_manage_service_stops_and_restarts_a_running_service(
    ota: ModuleType, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    assert run_main_with_service(ota, monkeypatch, tmp_path, active=True) == ["stop", "start"]


def test_manage_service_leaves_a_stopped_service_alone(
    ota: ModuleType, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    assert run_main_with_service(ota, monkeypatch, tmp_path, active=False) == []


def test_service_active_reads_systemctl(
    ota: ModuleType, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    fake = tmp_path / "systemctl"
    monkeypatch.setenv("PATH", str(tmp_path))
    fake.write_text("#!/bin/sh\nexit 0\n")
    fake.chmod(0o755)
    assert ota.service_active()
    fake.write_text("#!/bin/sh\nexit 3\n")
    assert not ota.service_active()
    fake.unlink()
    assert not ota.service_active()
