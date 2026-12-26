#!/usr/bin/python3 -I
"""Carry the wall clock across a boot whose RTC lost the time."""

from __future__ import annotations

import argparse
import os
import signal
import socket
import sys
import threading
import time
from pathlib import Path

EARLIEST_PLAUSIBLE_S = 1767225600.0
RTC = Path("/sys/class/rtc/rtc0")
RTC_WAIT_S = 5.0
CHECK_PERIOD_S = 1.0
SAVE_PERIOD_S = 60.0


def read_saved(path: Path) -> float | None:
    try:
        saved = float(path.read_text())
    except (OSError, ValueError):
        return None
    return saved if saved >= EARLIEST_PLAUSIBLE_S else None


def save(path: Path, now_s: float) -> bool:
    """Write now_s atomically, unless the clock itself has lost the time."""
    if now_s < EARLIEST_PLAUSIBLE_S:
        return False
    staged = path.with_suffix(".tmp")
    with staged.open("w") as handle:
        handle.write(f"{now_s:.3f}\n")
        handle.flush()
        os.fsync(handle.fileno())
    staged.replace(path)
    return True


def restored_time(now_s: float, saved_s: float | None) -> float | None:
    """The time to set the clock to, or None when it is already at or past the saved time."""
    return saved_s if saved_s is not None and now_s < saved_s else None


def step_clock(target_s: float, reason: str) -> None:
    before_s = time.time()
    time.clock_settime(time.CLOCK_REALTIME, target_s)
    print(f"wall_clock: {reason}: moved {before_s:.0f} to {target_s:.0f}", flush=True)


def wait_for(path: Path, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while not path.exists():
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.05)
    return True


def notify_ready() -> None:
    address = os.environ.get("NOTIFY_SOCKET")
    if not address:
        return
    if address.startswith("@"):
        address = "\0" + address[1:]
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
        sock.sendto(b"READY=1", address)


def keep(path: Path, stop: threading.Event) -> None:
    """Save the clock every minute and undo a late RTC driver setting it back to 1970."""
    next_save_s = 0.0
    last_good_s, last_good_mono_s = time.time(), time.monotonic()
    while True:
        now_s, mono_s = time.time(), time.monotonic()
        if now_s < EARLIEST_PLAUSIBLE_S <= last_good_s:
            now_s = last_good_s + (mono_s - last_good_mono_s)
            step_clock(now_s, "clock lost the time")
        last_good_s, last_good_mono_s = now_s, mono_s
        if mono_s >= next_save_s:
            save(path, now_s)
            next_save_s = mono_s + SAVE_PERIOD_S
        if stop.wait(CHECK_PERIOD_S):
            save(path, time.time())
            return


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, help="File that holds the last known wall clock")
    args = parser.parse_args(argv)
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    if not wait_for(RTC, RTC_WAIT_S):
        print(f"wall_clock: no {RTC} after {RTC_WAIT_S:.0f} s", flush=True)
    target_s = restored_time(time.time(), read_saved(args.path))
    if target_s is not None:
        step_clock(target_s, "restored the saved time")
    notify_ready()
    keep(args.path, stop)
    return 0


if __name__ == "__main__":
    sys.exit(main())
