#!/usr/bin/python3 -I
"""Hold the app's start until a fresh process can open a CUDA context, up to a deadline."""

from __future__ import annotations

import argparse
import ctypes
import subprocess
import sys
import time
from collections.abc import Callable

LIBCUDA = "libcuda.so.1"
CUDA_SUCCESS = 0
LOAD_FAILED = -1
NO_DEVICE = -2
PROBE_CRASHED = -3
PROBE_HUNG = -4
TIMEOUT_S = 30.0
INTERVAL_S = 0.5
PROBE_TIMEOUT_S = 10.0


def probe(library: str) -> int:
    """Return 0 once cuInit and device 0's primary context succeed, else the failing code."""
    try:
        cuda = ctypes.CDLL(library)
    except OSError:
        return LOAD_FAILED
    result = int(cuda.cuInit(0))
    if result != CUDA_SUCCESS:
        return result
    count = ctypes.c_int(0)
    result = int(cuda.cuDeviceGetCount(ctypes.byref(count)))
    if result != CUDA_SUCCESS:
        return result
    if count.value < 1:
        return NO_DEVICE
    device = ctypes.c_int(0)
    result = int(cuda.cuDeviceGet(ctypes.byref(device), 0))
    if result != CUDA_SUCCESS:
        return result
    context = ctypes.c_void_p()
    result = int(cuda.cuDevicePrimaryCtxRetain(ctypes.byref(context), device))
    if result != CUDA_SUCCESS:
        return result
    cuda.cuDevicePrimaryCtxRelease(device)
    return CUDA_SUCCESS


def probe_in_child(library: str, timeout_s: float = PROBE_TIMEOUT_S) -> int:
    """Run probe() in a new interpreter, since a failed cuInit stays failed for its process."""
    command = [sys.executable, "-I", __file__, "--probe-once", "--library", library]
    try:
        completed = subprocess.run(command, capture_output=True, text=True, timeout=timeout_s)
    except subprocess.TimeoutExpired:
        return PROBE_HUNG
    try:
        return int(completed.stdout.strip())
    except ValueError:
        return PROBE_CRASHED


def wait_for_cuda(
    attempt: Callable[[], int],
    timeout_s: float,
    interval_s: float,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> bool:
    """Retry attempt() every interval_s until it returns 0 or timeout_s passes."""
    start = clock()
    last_code: int | None = None
    while True:
        code = attempt()
        elapsed = clock() - start
        if code == CUDA_SUCCESS:
            print(f"wait_for_cuda: CUDA ready after {elapsed:.1f} s", flush=True)
            return True
        if code != last_code:
            print(f"wait_for_cuda: CUDA not ready (code {code}) at {elapsed:.1f} s", flush=True)
            last_code = code
        if elapsed >= timeout_s:
            print(f"wait_for_cuda: gave up after {elapsed:.1f} s (code {code})", flush=True)
            return False
        sleep(interval_s)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--library", default=LIBCUDA, help=f"Default: {LIBCUDA}")
    parser.add_argument("--timeout", type=float, default=TIMEOUT_S, help=f"Default: {TIMEOUT_S}")
    parser.add_argument("--interval", type=float, default=INTERVAL_S, help=f"Default: {INTERVAL_S}")
    parser.add_argument("--probe-once", action="store_true", help="Print one probe's code")
    args = parser.parse_args(argv)
    if args.probe_once:
        print(probe(args.library), flush=True)
        return 0
    ready = wait_for_cuda(lambda: probe_in_child(args.library), args.timeout, args.interval)
    return 0 if ready else 1


if __name__ == "__main__":
    sys.exit(main())
