# RL policy bundle

## Layout

A bundle directory is parsed and checked on load:

```
manifest.toml         policy kind, observation spec, decoder, execution, networks
actor.rtneural.json   the network (NETWORK bundles)
selftest.bin          observation and decoded-action pairs from PyTorch (NETWORK bundles)
```

NETWORK bundles are written by `auto_battlebot/rl/export/bundle.py`. A CONSTANT bundle is written by hand for the bench and the lockstep sim before a trained bundle exists, and for the navigation tests (`tests/rl_policy/bundles/constant_forward/manifest.toml`). `RlPolicyNavigation` drives the action every tick with no network. It has no networks, decoder or self-test, only the action every tick:

```toml
format_version = 1
run_id = "constant_forward"
policy_kind = "CONSTANT"
obs_spec_version = 1
execution = "INLINE"
policy_period_ticks = 5

[constant]
action = [0.3, 0.0]
```

The action is linear then angular, normalized to [-1, 1].

## Policy names

```
<robot>_nav_v<spec>.<number>_<what changed>
mr_stabs_mk2_nav_v1.09_mostly_pursuit
```

| Part | Rule |
| --- | --- |
| `robot` | A key in `warp_nav.ROBOTS` |
| `spec` | The observation spec version, so it says which builds can load the policy |
| `number` | Two digits. Counts exports for that robot and spec and is never reused. Higher means newer, not better |
| `what changed` | One to four words for what differs from the parent. `final`, `interim`, `fix`, `new` and `v2` are refused |

- An export from partway through a run ends in its step count: `_616m`.
- The bundle folder and the manifest's `run_id` are the same string.
- Training runs are named `<robot>_nav_<what changed>_s<seed>_<timestamp>`, with no version, because
  most runs are never exported.

Export a checkpoint with:

```bash
python -m auto_battlebot.rl.export_checkpoint runs/rl_nav/<run>/checkpoint.pt --changed "wide hole margin"
```

It picks the next number, writes the bundle to `data/models/nav_policies/`, and adds the entry to
`config/navigation/policies.toml`, which you commit. The parent is the newest earlier export of the
same run or of the runs it resumed from. It refuses to replace a bundle or to register the same
weights twice. Fill in `result` once the policy is scored.

`policies.toml` lists every exported policy. Look one up by its name, an old name, or the training
run it came from:

```bash
python -m auto_battlebot.rl.policy_registry rl_nav_p4   # one policy, and the configs that use it
python -m auto_battlebot.rl.policy_registry             # every policy
```

- `old_names` holds earlier folder names and `run_id`s, which recordings and reports still use.
- `actor_sha256` is the hash of `actor.rtneural.json`. Two entries cannot share one.
- `parent` is the exported policy that training continued from.
- Recordings, dated reports and training runs from before 2026-12-26 keep their old names.
- `unconfirmed` says what still has to be checked. An entry without a hash must have it.
- `auto_battlebot/rl/tests/test_policy_registry.py` fails when a config names an unlisted bundle.

`python -m auto_battlebot.rl.rename_policy_bundles` finds the bundles on a machine by their weights,
prints which would be copied to their registered name, and lists any the registry does not know.
`--apply` copies them and checks each copy. It never deletes. `scripts/deploy_to_jetson.sh` syncs
`data/models/`, so a deploy carries the bundles to the box.

## Observation spec versions

One observation spec version maps robots, field, target and history to named tensors. The output depends on the context and nothing else. A new spec version is a new builder; old bundles keep loading because each bundle names the version it was trained on.

### Spec v1 layout

`ObservationBuilderV1` (`include/rl_policy/observations/observation_v1.hpp`) is the C++ twin of `build_v1` in `auto_battlebot/rl/obs_spec.py`. It writes 138 floats in our body frame (x forward, y left) at our axle centre. The field frame's origin is the field centre. Blocks, in order:

| Block | Floats | Contents |
| --- | --- | --- |
| our robot | 6 | forward speed, yaw rate, measurement age, stale flag, mode one-hot |
| history | 32 | last 8 policy steps, newest first: actions, then measured speed and yaw rate |
| target opponent | 16 | position, distance, bearing, relative heading, velocity, yaw rate, three sigmas, half-diagonal, measurement age, stale flag |
| range rays | 48 | 24 rays, solid and hole channel each |
| nearest hazards | 36 | 4 discs by edge distance |

- `obs_spec.py` holds the scales and caps.
- Measurement age is the control clock minus the capture stamp of the last measurement the filter accepted, so it never drops below the pipeline latency. `KalmanMotionEstimator` reports it in `RobotDescription::last_measurement`; a robot without one reads as never measured (age and stale flag both 1).
- Our stale flag reads 1 past `OUR_STALE_AGE_S` (0.263 s): the 0.2 s coast horizon plus the sensing model's 0.063 s nominal latency.
- The opponent's stale flag reads 1 past `OPP_STALE_AGE_S` (0.1 s), or when the newest delivered frame did not measure it.
- `obs_spec.measurement_inputs` holds the rule for training. `tests/rl_policy/measurement_age_golden.json` is a timeline written from it; `test_measurement_age.cpp` runs the C++ estimator and builder over the same timeline, and `test_make_measurement_age_golden_fixture.py` fails when the file no longer matches the Python rule.
- `rl_nav_p4` (`mr_stabs_mk2_nav_v1.09_mostly_pursuit`) trained on real ages and stale flags. Its opponent flag used the rule above. Its own-robot flag read 1 more than 0.2 s after the last delivery, with latency drawn from 0.04 to 0.08 s, so the fixed 0.263 s differs from it by up to 0.023 s. Real ages against zeros: `docs/experiments/control/2026-12-28_rl_policy_measurement_ages.md`.
- `RlPolicyNavigation` logs `our_measurement_age_s`, `target_measurement_age_s` and `target_missed_newest_frame` with each policy step.
- A hazard's radius is the raw object radius, never inflated. Hazard sorting is stable, so ties keep input order in both implementations.
- Scales and caps: forward speed /2.5 m/s, yaw rate /15 rad/s, measurement age /0.5 s (capped at 1), position /2 m, velocity /2.5 m/s, position sigma /0.1 m, heading sigma /(pi/2), yaw-rate sigma /15, footprint half-diagonal /0.2 m, hazard radius /0.3 m. The three sigmas are capped at 1, so an infinite (unknown) sigma reads 1.
- Our robot block: mode one-hot is ATTACK, RUN_AWAY. History holds 8 steps newest first: (linear, angular) actions x 8, then measured (forward speed, yaw rate) x 8.
- Target opponent block order: position x, y, distance /2, bearing sin, cos, heading relative to ours sin, cos, velocity x, y, yaw rate, the three sigmas, footprint half-diagonal, measurement age, stale flag. With no target opponent the block is all zeros except the three sigmas, the age and the stale flag, which read 1.
- Range rays: 24 rays from heading 0 counter-clockwise at 15 degrees, two channels each (solid, hole), distance /1.5 m, 1.0 when nothing is within 1.5 m. Solid rays see the field walls, wall blocks and tracked hazards (the house bot); hole rays see holes. A ray that starts inside a disc reads 0, and a ray whose origin is on or outside the field wall reads 0.
- Nearest hazards: 4 discs by edge distance, each: centre x, y /2, raw radius /0.3, kind one-hot (hole, wall block, tracked), velocity x, y /2.5, present flag.
- Input units: speeds in m/s, yaw rates in rad/s, `opp_velocity` in the field frame, `field_half` is the half size of the field rectangle, `hist_action` is (linear, angular).
- Any change to the layout, a scale or a cap bumps `OBS_SPEC_VERSION`, which breaks loading of every bundle trained on the old one.
- A layout change is a new spec version: bump the version in `obs_spec.py`, add a new builder, and regenerate `tests/rl_policy/rl_policy_golden_data.hpp` with `tests/fixtures/generators/make_rl_golden_fixture.py`.

## Manifest checks

`load_policy_bundle` parses `<directory>/manifest.toml` and checks everything that needs no network library: the format version, every enum field against its known values, required fields and tables, that the files it names exist, and that the decoder scale matches the actor's output size. It throws `PolicyBundleError` naming the problem. `policy_period_ticks` counts control-loop ticks between policy steps (5 gives 50 Hz on the 250 Hz loop). NETWORK bundles hold `[decoder]`, `[[networks]]` (the first is the actor) and `[selftest]`; CONSTANT bundles hold `[constant]`. Either kind may hold `[command_chain]`, string values for the transmitter chain the policy was exported for; `bundle.py` writes `MK2_ESPNOW_COMMAND_CHAIN` unless the spec names another. `RlPolicyNavigation` refuses to load a bundle whose chain differs from the profile's (`docs/reference/control/performance_monitor.md`).

## Startup checks

`make_navigation` runs `RlPolicyNavigation::initialize()` before it returns, so a bad bundle throws on the main thread and stops the app before the control loop starts.

## Real-time contract

`NetworkRuntimeInterface::run()` never allocates, so it is safe on the control thread. Recurrent state lives inside the runtime, and `reset()` zeros it. `ObservationBuilderV1::build()` does not allocate once its hazard scratch has grown to the field's hazard count. `ActionHistory` is a fixed ring allocated once, newest first. A slot never written reads as zeros, which is how the training environment starts an episode, so a fresh history feeds the policy nothing it did not see in training. `ActionDecoderInterface::decode()` throws `std::invalid_argument` if either span is not `action_size()` long.

## RTNeural runtime

The exporter writes `""` as the activation of the actor's last layer because the decoder applies `tanh`, not the network.

The deployed actor is 138 -> 256 -> 256 -> 128 -> 2 with ELU and no output activation.

## selftest.bin

Little-endian: the bytes `RLST`, uint32 version (1), uint32 pair count N, uint32 observation size D, uint32 action size A, then N x D float32 observations, then N x A float32 decoded actions (`scale * tanh(network output)`), both row-major.

`run_selftest` runs every observation through the runtime and decoder on the box and compares with the PyTorch actions. The runtime is reset before each pair, so a recurrent network sees each observation from a zero state, and again at the end. A size mismatch with the runtime input or the decoder throws `PolicyBundleError`; a numeric disagreement is reported in the result. `NetworkPolicy::load` runs it and throws when it fails, naming the worst pair and its error.

## RlPolicyNavigation

`RlPolicyNavigation` finds our robot and the target opponent, schedules policy steps, and logs. The bundle decides the policy kind, the network runtime, the decoder, and the observation spec.

- Every `policy_period_ticks` control ticks it builds the observation, runs the policy, and stores the action. Every tick it returns the stored action.
- By default nothing edits the action on its way to the transmitter, and hazards reach the policy only as observations.
- With `hazard_barrier_enable` the motion profile's velocity barrier clips `linear_x` every tick against the measured speed. The action history keeps the policy's own output, which is what training saw.
- `initialize()` loads and checks the bundle the first time it runs and throws naming what failed: the motion estimator must be `KalmanMotionEstimator`, the manifest must parse with known values, a builder must exist for its `obs_spec_version` and make the tensors the network reads, and the self-test must pass. Every call resets the policy, the history, and the schedule.
- With our robot missing it commands zero, and the next policy step runs on the tick our robot returns. Past `max_coast_s` the coasted track reports zero velocity and yaw rate, so the policy never sees a frozen mean still spinning at the last yaw rate.
