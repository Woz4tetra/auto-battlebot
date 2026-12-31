# Kinematic sim step cost, 30 December 2026

The Python loop around the Mk2 MuJoCo plant costs about ten times the physics step it wraps. At
1 ms physics the plant runs 8.1 times faster than real time on one megamind core. The bare
`mj_step` on the same model and state runs 86.5 times faster.

This sizes the rate requirements in [the sparring sim plan](../../plans/sparring_sim_plan.md).

## Setup

- megamind, AMD Ryzen Threadripper PRO 7965WX (24 cores, 48 threads), one process, one thread
- commit `cd902467`, Python 3.12.3, MuJoCo 3.14.0, protobuf 7.36.2
- `simulation/sim_mr_stabs_mk2.toml`, `our_robot.mujoco.timestep` overridden to 1 ms, two moving
  hazard blocks placed in the arena
- 500 ticks of 20 ms (10 s of sim time), command `(0.6, ±0.3)` with the sign flipped every 25 ticks
- no firmware model, no opponent logic, no sensing model and no socket in the plant loop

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

## What the numbers bound

- A 20 ms tick at 1 ms physics costs 2.5 ms in the Python loop (20 × 122.7 µs). A real-time
  sparring bout spends 12% of each tick on physics before any firmware runs.
- 91% of the Python loop's time is outside `mj_step` (11.6 of 122.7 µs is physics).
- A native inner loop cannot beat 11.6 µs per 1 ms substep on this model. At a 50 Hz decision
  rate that is at most 4,300 decisions per second per core.

## Not measured

- The cost of the compiled firmware and a `ctypes` call per loop pass. No x86 firmware build
  exists yet.
- The navigation binary's share of a lockstep tick.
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
