"""service/wait_for_cuda.py: the retry loop, the driver probe, and the unit's ExecStartPre line."""

from __future__ import annotations

import importlib.util
import subprocess
import sys
from types import ModuleType, SimpleNamespace

import pytest

from auto_battlebot.paths import REPO_ROOT

pytestmark = pytest.mark.jetson

SCRIPT = REPO_ROOT / "service" / "wait_for_cuda.py"
CUDA_ERROR_NOT_SUPPORTED = 801


def load_script() -> ModuleType:
    spec = importlib.util.spec_from_file_location("wait_for_cuda", SCRIPT)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


wait_for_cuda = load_script()


class FakeClock:
    def __init__(self) -> None:
        self.now = 100.0
        self.sleeps: list[float] = []

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.sleeps.append(seconds)
        self.now += seconds


def fake_libcuda(
    init_code: int = 0, device_count: int = 1, retain_code: int = 0
) -> tuple[SimpleNamespace, list[int]]:
    released: list[int] = []

    def set_count(count_ref) -> int:
        count_ref._obj.value = device_count
        return 0

    def set_device(device_ref, ordinal: int) -> int:
        device_ref._obj.value = ordinal
        return 0

    def release(device) -> int:
        released.append(1)
        return 0

    library = SimpleNamespace(
        cuInit=lambda flags: init_code,
        cuDeviceGetCount=set_count,
        cuDeviceGet=set_device,
        cuDevicePrimaryCtxRetain=lambda context_ref, device: retain_code,
        cuDevicePrimaryCtxRelease=release,
    )
    return library, released


def test_returns_once_an_attempt_succeeds_after_boot_failures(capsys):
    codes = iter([CUDA_ERROR_NOT_SUPPORTED, CUDA_ERROR_NOT_SUPPORTED, 0])
    clock = FakeClock()

    ready = wait_for_cuda.wait_for_cuda(lambda: next(codes), 30.0, 0.5, clock, clock.sleep)

    assert ready
    assert clock.sleeps == [0.5, 0.5]
    out = capsys.readouterr().out
    assert out.count("code 801") == 1
    assert "CUDA ready after 1.0 s" in out


def test_gives_up_at_the_deadline():
    clock = FakeClock()

    ready = wait_for_cuda.wait_for_cuda(
        lambda: CUDA_ERROR_NOT_SUPPORTED, 2.0, 0.5, clock, clock.sleep
    )

    assert not ready
    assert clock.now - 100.0 == 2.0


def test_probe_opens_device_zero_and_releases_the_context(monkeypatch):
    library, released = fake_libcuda()
    monkeypatch.setattr(wait_for_cuda.ctypes, "CDLL", lambda name: library)

    assert wait_for_cuda.probe("libcuda.so.1") == 0
    assert released == [1]


@pytest.mark.parametrize(
    ("fake_args", "expected"),
    [
        ({"init_code": CUDA_ERROR_NOT_SUPPORTED}, CUDA_ERROR_NOT_SUPPORTED),
        ({"device_count": 0}, -2),
        ({"retain_code": CUDA_ERROR_NOT_SUPPORTED}, CUDA_ERROR_NOT_SUPPORTED),
    ],
)
def test_probe_reports_the_failing_step(monkeypatch, fake_args, expected):
    library, _ = fake_libcuda(**fake_args)
    monkeypatch.setattr(wait_for_cuda.ctypes, "CDLL", lambda name: library)

    assert wait_for_cuda.probe("libcuda.so.1") == expected


def test_missing_library_times_out_with_exit_1():
    result = subprocess.run(
        [sys.executable, "-I", str(SCRIPT), "--library", "libnot_cuda.so.0", "--timeout", "0.2"],
        capture_output=True,
        text=True,
        timeout=20,
    )

    assert result.returncode == 1
    assert "code -1" in result.stdout
    assert "gave up" in result.stdout


def test_app_unit_waits_for_cuda_without_blocking_the_app_on_a_timeout():
    unit = (REPO_ROOT / "service" / "auto-battlebot.service").read_text()
    pre = [line for line in unit.splitlines() if line.startswith("ExecStartPre=")]

    assert pre == [
        "ExecStartPre=-/usr/bin/python3 -I /home/__USER__/auto-battlebot/service/wait_for_cuda.py"
    ]
    assert "TimeoutStartSec" not in unit
    assert wait_for_cuda.TIMEOUT_S + wait_for_cuda.PROBE_TIMEOUT_S < 90.0
