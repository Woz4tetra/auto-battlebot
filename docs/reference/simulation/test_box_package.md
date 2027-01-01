# Test-box Mk2 package

`auto_battlebot/mujoco_sim/box_package/` reads the test-box package for Mr Stabs Mk2: the motor, gyro, grip, radio and sensing fits that `load_fit_params` does not. No simulator, policy or config uses the import. The installed fit stays `training/rl/plant_fits/fit_2026-10-15_yolo_brake`.

The package is local and private. It carries radio telemetry and per-recording counts, so nothing extracted from it goes into git, CI or an exported bundle. The tests use an invented package that `tests/synthetic_box_package.py` writes to a temporary directory.

## Check an extracted package

Extract `auto-battlebot.zip` into a new, empty directory outside the checkout, then run from the repo root:

```bash
python -m auto_battlebot.mujoco_sim.box_package.load <dir>/test_box_adapter \
    --withheld <recording> <recording>
```

It prints which parameters are fitted, fixed or assumed, the independent physics sessions, and the repo files that changed since the package was built. It exits with a `PackageError` on the first problem. The package's own smoke test writes `training.json` into its tree, so run that in a second copy.

## What the import holds

`load_box_package(root, withheld)` returns a `BoxPackage`. Every value is in SI units, and `_ms` columns are converted to seconds.

| Field | Content |
| --- | --- |
| `plant` | The `PlantParams` subset, equal to what `load_fit_params` returns for the package's `fit.json` |
| `settings` | `DriveSettings`: all 23 jointly fitted columns. The 13 that `PlantParams` has no field for are rail grip, duty floor, gyro lag and filter, motor lag, neutral brake, reverse and overrun gains, and the signed slip losses with their speed scale |
| `draws` | Fitted combinations, one `DriveSettings` each. Draw a whole one per robot, because the columns are correlated |
| `drivetrain` | Mass, rotor inertia, gear ratio and motor constant. The MJCF models the rotors, so adding wheel armature counts their inertia twice |
| `radio` | Round trips in capture order. One way is half a round trip, by assumption |
| `sensing` | `SensingModelFile`, frame-to-frame error persistence per role, and field-lock run lengths for the stress mode |
| `splits` | Which sessions shaped which fit |
| `plant_notes`, `controller_notes` | Units, bounds, spread and whether each value was fitted, fixed or assumed |
| `unread_files` | Files that are hashed and not read: the README, two helper scripts and three check reports |

`selection.json` is a search log. The importer takes its recording list and draw count from it and nothing else.

## What it refuses

- A file that is missing, altered or unknown, or an unknown or missing key in any table it reads.
- A unit other than the expected one, or a value that differs between two files that both state it.
- A fit that used a session `splits.json` holds out or does not list, and any session named in `withheld`.
- Command, grip or sensing scripts other than the ones whose equations this code implements (`A34_EQUATIONS`).
- An MJCF whose mass, gearing, motors, friction, contact time or arena differs from the tables, or that names a mesh outside the package.

A changed repo file does not fail the load. `source_drift()` lists it, and the interface needs a check by hand.

## CPU drive

`BoxDrive` steps the package's MJCF on CPU MuJoCo, 1 ms at a time. One `step(DriveCommand)`:

1. Filters the simulated yaw rate and reads the heading, rate and tilt from `gyro_lag_s` ago.
2. Mixes the sticks, delayed by `transport_s`, with `FirmwareMixer`.
3. Multiplies the mixed request by the guard scale, or by zero when disarmed. The guard acts after the mixer saturates.
4. Waits `delay_s`, then applies the dead zones, duty floor, curve and gains, and the motor lag.
5. Brakes on back-EMF when the duty is zero or the wheel overruns its drive voltage.
6. Sets each tread's friction limit from its own signed slip, then integrates.

The dead zone is a threshold here. `shape_command` rescales the range above it, so the same `PlantParams` give a different duty through `ClosedLoopSim`.

The sampler that turns `sensing.temporal` into persistent camera errors is not implemented. `MeasurementModel` runs `sensing.model` without persistence.
