# Warp rollout: the 22 mm outlier is a brake hop

About 0.5% of GPU rollouts at 0.2 ohm stop 22 to 33 mm past the CPU one. The model has two
outcomes when the motors brake, and rounding noise picks between them. GPU load does not cause it.

Setup: the straight drive from `test_warp_rollout_matches_cpu_on_a_straight_drive` (4 V for 400 ms,
then a braking 0 V to 600 ms), on megamind (RTX A6000), mujoco 3.14.0, mujoco-warp 3.14.0,
warp-lang 1.17.0. Issue #173.

## How often

| Run at 0.2 ohm | Rollouts | Over 10 mm |
|---|---|---|
| GPU, 1 process, idle | 100 | 0 |
| GPU, 8 processes at once | 1200 | 5 |
| GPU, 1 process, 2048 identical worlds | 2048 | 10 |
| CPU, float64, start state moved by 1e-5 | 6000 | 8 |

The same 2048-world batch at 0.3, 0.5 and 0.8 ohm had no rollout over 4 mm.

## What happens

The GPU solver does not repeat bit for bit, so each world carries slightly different noise. At
0.2 ohm the brake step makes the robot hop. CPU traces of both outcomes:

| | Usual | Outlier (seed 11) |
|---|---|---|
| Wheel normal force at 402 ms, each | 11.8 N | 0 N |
| Speed at 404 ms | 0.92 m/s | 1.01 m/s |
| Final x | 429.9 mm | 449.0 mm |

In the usual run the wheels brake against the floor for about 2 ms before they lift. In the outlier
they are already unloaded, so the robot keeps the extra speed through the hop.

## Repeat it

Seeds 11, 65 and 110 give 449.0 mm, and no seed gives 429.9 mm. The dev laptop and megamind print
the same values. Run from the repo root with `PYTHONPATH=$PWD`:

```python
import mujoco
import numpy as np

from auto_battlebot.mujoco_sim import mass_properties
from auto_battlebot.mujoco_sim.actuator import PlantParams
from auto_battlebot.mujoco_sim.mjcf import CollisionSet, build_mjcf
from auto_battlebot.mujoco_sim.rollout import (
    InitialState,
    ModelIndex,
    initial_qpos_qvel,
    rest_height,
)

mp, collision = mass_properties.load(), CollisionSet.load()
height = rest_height(mp, collision, 1e-3)
xml = build_mjcf(mp, PlantParams(resistance_ohm=0.2), collision, 1e-3)


def final_x_mm(seed: int | None) -> float:
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    z = np.zeros(1)
    start = InitialState(z, z, z, z, z, z, np.full(1, 0.19), z, z)
    qpos, qvel = initial_qpos_qvel(model, ModelIndex.of(model), start, height, mp.gear_ratio)
    data.qpos[:], data.qvel[:] = qpos[0], qvel[0]
    if seed is not None:
        rng = np.random.default_rng(seed)
        data.qpos[:7] += 1e-5 * rng.standard_normal(7)
        data.qvel[:] += 1e-5 * rng.standard_normal(model.nv)
    for t in range(595):
        data.ctrl[:] = 4.0 if t < 400 else 0.0
        mujoco.mj_step(model, data)
    return 1000 * float(data.qpos[0])


for seed in (None, 0, 11, 65, 110):
    print(seed, round(final_x_mm(seed), 1))
```

## Test limits

The test compares the CPU with the median of 64 identical GPU worlds per resistance. Range of the
gap over 88 batches:

| Resistance, ohm | Drive phase, max gap, mm | Stop, mm | Drive phase against a CPU at 0.75x resistance, mm |
|---|---|---|---|
| 0.2 | 0.08 | 2.29 to 2.94 | 18.90 |
| 0.3 | 0.37 to 0.46 | 0.57 to 0.98 | 9.21 to 9.34 |
| 0.5 | 0.03 to 0.05 | 0.77 to 1.14 | 4.46 to 4.47 |
| 0.8 | 0.05 | 0.56 to 0.84 | 10.72 to 10.74 |
| Limit | 1 | 5 | |

- Final x alone is a weak check: the CPU stops at 429.9 mm at 0.2 ohm and 436.3 mm at 0.5 ohm, so
  the old 10 mm limit accepted either one for the other.
- At 0.3 ohm a 10% resistance change can still pass. Distance peaks near there, so x barely moves.
- The median hides a fault that hits fewer than half of the worlds at one resistance.
- The test passed 200 of 200 runs, 8 processes at a time on each of two GPUs.
