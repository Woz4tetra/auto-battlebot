# Kinematic sim step cost, 30 December 2026

On one megamind core the Mk2 plant with its Python firmware mixer ran at 8.1× real time.
The bare `mj_step` loop ran at 86.5× on the same model. It held the last actuator values
and continued from the first loop's final state.

This sizes the rate requirements in [the sparring sim plan](../../plans/sparring_sim_plan.md).

## Setup

- megamind, AMD Ryzen Threadripper PRO 7965WX (24 cores, 48 threads), one process, one thread
- commit `cd902467`, Python 3.12.3, MuJoCo 3.14.0, protobuf 7.36.2
- `simulation/sim_mr_stabs_mk2.toml`, `our_robot.mujoco.timestep` overridden to 1 ms, two moving
  hazard blocks placed in the arena
- 500 ticks of 20 ms (10 s of sim time), command `(0.6, ±0.3)` with the sign flipped every 25 ticks
- `MujocoPlant.step` calls `ClosedLoopSim.step`, including the Python `FirmwareMixer`, motor
  model and contact checks. The plant loop excludes the x86 firmware, opponent logic,
  sensing model and socket.

## Results

Three runs of the script below.

| Measurement | Run 1 | Run 2 | Run 3 |
|---|---|---|---|
| `MujocoPlant.step`, per 1 ms substep | 122.4 µs | 122.9 µs | 122.8 µs |
| `MujocoPlant.step`, real-time factor | 8.2× | 8.1× | 8.1× |
| bare `mujoco.mj_step`, per step | 11.5 µs | 11.6 µs | 11.6 µs |
| bare `mujoco.mj_step`, real-time factor | 86.7× | 86.2× | 86.5× |
| Python protobuf encode and decode of a 37-byte `link.Telemetry` | 0.5 µs | 0.5 µs | 0.5 µs |
| Python Unix-socket round trip, echo on a thread | 7.7 µs | 9.0 µs | 7.6 µs |

One earlier run at the config's own 2 ms timestep took 1.82 ms per 20 ms tick (11× real time).

## What the numbers tell us

- A 20 ms tick took 2.45 ms on average (20 × 122.7 µs). Scaling that mean to four substeps
  gives 0.49 ms. R1 needs a measured 99th percentile with the complete sparring workload.
- The bare loop cost about 9% of the plant loop's mean. Its different inputs and contact
  history make this a comparison of two workloads. Profile the full loop before deciding
  which work to move to C++.
- A 37-byte echo omits frame construction, queues and backpressure. Today's 640 × 360
  frame carries 1,612,800 bytes of RGB and depth alone (3 + 4 bytes per pixel).

## Not measured

- The cost of the compiled firmware, its pass schedule or a `ctypes` call per pass.
- A second dynamic robot, the navigation binary, the player link, recording or rendering.
- Anything on pathfinder.

## Script

```python
import socket
import threading
import time
from pathlib import Path

import mujoco

from auto_battlebot.kinematic_sim.config.kinematic import KinematicSimConfig
from auto_battlebot.kinematic_sim.config.loader import load_config
from auto_battlebot.kinematic_sim.plants import make_plant
from auto_battlebot.msg.link import link_pb2

cfg = load_config(Path("simulation/sim_mr_stabs_mk2.toml"), KinematicSimConfig)
cfg.our_robot.mujoco.timestep = 1e-3
blocks = [o for o in cfg.opponents if o.hazard_radius > 0]
plant = make_plant(cfg.our_robot, cfg.arena.width, cfg.arena.height, [], blocks)
plant.set_moving_blocks([(0.3, 0.1, 0, 0.168), (0.85, 0.75, 0, 0.2)])
ticks = 500
start = time.perf_counter()
for i in range(ticks):
    plant.step(0.6, 0.3 if i % 50 < 25 else -0.3, 0.02)
elapsed = time.perf_counter() - start
print(f"python loop: {1e6 * elapsed / (ticks * 20):.1f} us per substep, {ticks * 0.02 / elapsed:.1f}x")

start = time.perf_counter()
for _ in range(ticks * 20):
    mujoco.mj_step(plant.model, plant.data)
elapsed = time.perf_counter() - start
print(f"bare mj_step: {1e6 * elapsed / (ticks * 20):.1f} us per step, {ticks * 0.02 / elapsed:.1f}x")

telemetry = link_pb2.Telemetry(timestamp_ms=1, loop_us=900, a_percent=1.0, left_cmd=3.0, yaw_rate=2.0)
telemetry.imu.gyro_x = 1.0
telemetry.guard.guard_scale = 1.0
repeats = 20000
start = time.perf_counter()
for _ in range(repeats):
    payload = telemetry.SerializeToString()
    link_pb2.Telemetry.FromString(payload)
print(f"protobuf ({len(payload)} B): {1e6 * (time.perf_counter() - start) / repeats:.1f} us")

near, far = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)


def echo() -> None:
    while True:
        chunk = far.recv(4096)
        if not chunk:
            return
        far.sendall(chunk)


threading.Thread(target=echo, daemon=True).start()
start = time.perf_counter()
for _ in range(repeats):
    near.sendall(payload)
    near.recv(4096)
print(f"socket round trip: {1e6 * (time.perf_counter() - start) / repeats:.1f} us")
```

## Four-step blocks, 31 December 2026

On megamind at `1fc74911`, the plant, mixer and profile match `cd902467`. A separate count
found 20 calls to `FirmwareMixer.step` in one 20 ms tick. The timed runs used a fresh plant
each time, with the counter removed. Each run covered 2,500 calls of 4 ms and the same
10 s drive as above. These are plant-only samples under the load at the time of the run.

| Run | p50 (ms) | p95 (ms) | p99 (ms) | Max (ms) |
|---|---:|---:|---:|---:|
| 1 | 0.7394 | 0.8040 | 0.8554 | 1.0748 |
| 2 | 0.7466 | 0.8518 | 0.9006 | 1.0502 |
| 3 | 0.7399 | 0.8091 | 0.8624 | 1.0612 |

To repeat the block measurement, keep the imports and setup through `blocks` above and
replace the remaining script with this loop.

```python
from unittest.mock import patch

import numpy as np

from auto_battlebot.mujoco_sim.firmware import FirmwareMixer


def reset_plant():
    plant = make_plant(cfg.our_robot, cfg.arena.width, cfg.arena.height, [], blocks)
    plant.set_moving_blocks([(0.3, 0.1, 0, 0.168), (0.85, 0.75, 0, 0.2)])
    return plant


plant = reset_plant()
with patch.object(FirmwareMixer, "step", autospec=True, side_effect=FirmwareMixer.step) as calls:
    plant.step(0.6, 0.3, 0.020)
    assert calls.call_count == 20

for _ in range(3):
    plant = reset_plant()
    samples = []
    for i in range(2500):
        start = time.perf_counter_ns()
        plant.step(0.6, 0.3 if i % 250 < 125 else -0.3, 0.004)
        samples.append((time.perf_counter_ns() - start) / 1e6)
    print(np.round(np.percentile(samples, [50, 95, 99, 100]), 4))
```
