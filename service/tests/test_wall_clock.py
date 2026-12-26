"""service/wall_clock.py against a fake clock, and once as a real process that must not step it."""

from __future__ import annotations

import os
import signal
import socket
import subprocess
import threading
import time
from pathlib import Path

import pytest

from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.script_loader import load_script

pytestmark = pytest.mark.jetson

SCRIPT = REPO_ROOT / "service" / "wall_clock.py"
wall_clock = load_script("service/wall_clock.py")
SESSION_S = 1798080000.0


class FakeClock:
    """time.time(), time.monotonic() and time.clock_settime() on settable values."""

    def __init__(self, monkeypatch: pytest.MonkeyPatch, now_s: float) -> None:
        self.now_s = now_s
        self.mono_s = 10.0
        monkeypatch.setattr(wall_clock.time, "time", lambda: self.now_s)
        monkeypatch.setattr(wall_clock.time, "monotonic", lambda: self.mono_s)
        monkeypatch.setattr(wall_clock.time, "clock_settime", self.set)

    def set(self, _clock: int, now_s: float) -> None:
        self.now_s = now_s

    def advance(self, seconds: float) -> None:
        self.now_s += seconds
        self.mono_s += seconds


class Script(threading.Event):
    """A stop event whose wait() plays one step of the test instead of sleeping."""

    def __init__(self, steps: list) -> None:
        super().__init__()
        self.steps = steps

    def wait(self, timeout: float | None = None) -> bool:
        if not self.steps:
            return True
        self.steps.pop(0)()
        return False


def test_a_reset_rtc_gets_the_saved_time() -> None:
    assert wall_clock.restored_time(32.0, SESSION_S) == SESSION_S


def test_a_clock_past_the_saved_time_is_left_alone() -> None:
    assert wall_clock.restored_time(SESSION_S + 1, SESSION_S) is None
    assert wall_clock.restored_time(32.0, None) is None


@pytest.mark.parametrize("text", ["", "garbage", "32.0", "nan"])
def test_an_unusable_saved_file_is_ignored(tmp_path: Path, text: str) -> None:
    path = tmp_path / "wall_clock"
    path.write_text(text)
    assert wall_clock.read_saved(path) is None


def test_a_1970_clock_never_overwrites_the_saved_time(tmp_path: Path) -> None:
    path = tmp_path / "wall_clock"
    assert wall_clock.save(path, SESSION_S)
    assert not wall_clock.save(path, 41.0)
    assert wall_clock.read_saved(path) == SESSION_S


def test_a_late_rtc_driver_is_undone(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    clock = FakeClock(monkeypatch, SESSION_S)

    def rtc_resets_the_clock() -> None:
        clock.advance(1.0)
        clock.now_s = 32.0

    wall_clock.keep(tmp_path / "wall_clock", Script([rtc_resets_the_clock, lambda: None]))
    assert clock.now_s == SESSION_S + 1.0


def test_a_backward_correction_from_chrony_is_kept(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    clock = FakeClock(monkeypatch, SESSION_S + 86400)
    path = tmp_path / "wall_clock"

    def chrony_steps_back() -> None:
        clock.now_s = SESSION_S

    wall_clock.keep(path, Script([chrony_steps_back]))
    assert clock.now_s == SESSION_S
    assert wall_clock.read_saved(path) == SESSION_S


def test_saves_once_a_minute_and_on_stop(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    clock = FakeClock(monkeypatch, SESSION_S)
    saved: list[float] = []
    monkeypatch.setattr(wall_clock, "save", lambda _path, now_s: saved.append(now_s))
    wall_clock.keep(tmp_path / "wall_clock", Script([lambda: clock.advance(1.0)] * 90))
    assert saved == [SESSION_S, SESSION_S + 60, SESSION_S + 90]


def test_the_service_reports_ready_and_saves_on_sigterm(tmp_path: Path) -> None:
    path = tmp_path / "wall_clock"
    address = str(tmp_path / "notify")
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as ready:
        ready.bind(address)
        ready.settimeout(10)
        process = subprocess.Popen(
            ["/usr/bin/python3", "-I", str(SCRIPT), str(path)],
            env={**os.environ, "NOTIFY_SOCKET": address},
        )
        try:
            assert ready.recv(64) == b"READY=1"
            time.sleep(0.2)
            path.unlink(missing_ok=True)
            process.send_signal(signal.SIGTERM)
            assert process.wait(timeout=5) == 0
        finally:
            process.kill()
    saved = wall_clock.read_saved(path)
    assert saved is not None and abs(saved - time.time()) < 5
