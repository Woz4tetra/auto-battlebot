# Sparring sim

**Goal.** A driver at pathfinder uses a controller to drive Mrs Buff Mk3 against the
autonomous Mr Stabs Mk2 in a rendered test box. The Mk2 side runs the production navigation
code and the real Mk2 and dongle firmware, compiled for x86. The driver feels what a policy
does before a field session and can rate two policies without knowing which one ran.

**Sparring** is the name of this mode. "Playback" already means SVO replay.

The simulator owns both robots and the clock. A Godot 4.7 desktop client reads the
controller and draws snapshots. A separate executable, `auto_battlebot_sim`, runs the
production control code with simulated devices. Its adapters translate sim messages.
Production libraries and firmware targets cannot import them.

**Start with one headless bout.** Before changing factories or splitting the firmware,
prove that the existing simulator and C++ controller can start without a dashboard, use a
late measurement at the right time, survive input loss and give the same score at two
lockstep speeds. Keep this test through the switch to x86 firmware.

A sim bout never replaces the real-box verdict in
[the nav plan](nav_scoring_and_rl_v2_plan.md#how-we-pick-the-winner).

[First bout](#phase-0-gates) · [Timeline](#one-simulation-clock) · [Messages](#message-categories) · [Firmware](#firmware-on-x86) · [Rates](#rates-and-the-native-core) · [Player link](#sparring-link) · [Godot](#godot-client) · [Quality gates](#quality-gates) · [Issue drafts](#forgejo-issue-drafts)

## The plan in one minute

| Phase | What we do | What lets us move on |
|---|---|---|
| [0. Gates](#phase-0-gates) | Run the headless test (S0). Probe the codec, hardware, assets and handset in parallel. | The controller drives, a delayed input leaves earlier decisions unchanged, and two speeds give identical samples, events and scores. |
| [1. Shared groundwork](#phase-1-shared-groundwork) | Separate the binaries and message libraries. Put both servers on one scheduler. | Each binary rejects the other's devices. The build catches an indirect sim dependency. Both servers pass S0. |
| [2. Firmware host build](#phase-2-build-the-firmware-for-x86) | Split Mk2 and dongle firmware into portable apps and hardware ports. Capture consecutive passes. | Host builds reproduce held-out bench captures. The robot passes its bench checks. |
| [3. Firmware in the loop](#phase-3-run-the-firmware-in-the-simulator) | Run the production transmitter, dongle and Mk2 in simulation. Validate the change. | Independent drives meet the agreed limits, the integrated run meets R1–R3, and both robot profiles can retire the old path. |
| [4. Sparring link](#phase-4-the-sparring-link) | Add a player, a wall-clock pacer and a launcher. | A scripted client drives a dynamic Mk3. Replaying the logged inputs reproduces the bout through stalls and disconnects. |
| [5. First playable](#phase-5-first-playable) | Build the Godot client, controller input, cameras and HUD. | A person plays a 60 s bout on pathfinder at the display's refresh rate. Push CI runs the Godot suite. |
| [6. Nightly](#phase-6-nightly-integration) | Run the simulator, navigation and a headless Godot client together. | Seven nights green. A failure opens an issue. |
| [7. Art](#phase-7-art-from-usd_generation) | Export local test box and robot art from `usd_generation`. | The client loads a local pack. The committed graybox pack passes every test. |
| [8. Rated bouts](#phase-8-rated-bouts) | Run blind A/B pairs and store judgments separately from scores. | Ten valid pairs for the same comparison survive a rescore and stay out of field reports. |

After S0, Phases 1 and 2 can start together. Phase 4 builds on Phase 1 and can reach
first playable with the Python mixer. Phase 3 joins the two paths for the rate test
**after S3 and S4**. Design the rated store early (B0). [B1](#phase-8-rated-bouts)
requires measured handset settings, push limits, a validated Mk3 fit and a passing run on
the exact rated configuration. The issue tables list dependencies across phases.

### Where we stand on 31 December 2026

- Issue #283 is a plan. The Godot stack (4.7.2, GUT 9.7.1, gdtoolkit 4.8.0, godobuf
  0.7.0) has yet to run here. Pathfinder was unreachable on 30 December. Its GPU,
  controller and refresh rate remain unknown.
- On megamind the Mk2 plant **including the Python mixer** averaged 122.7 µs per 1 ms step.
  The bare MuJoCo loop averaged 11.6 µs. The
  [block measurements](../experiments/control/2026-12-30_sim_step_cost.md#four-step-blocks-31-december-2026)
  exclude a second dynamic robot, compiled firmware, navigation and the player link.
- The opponent follows a prescribed mocap trajectory. #268 covers push forces and #274
  evaluates Mk3 drive fits. `LockstepWorld` uses constant pack voltage and `guard_scale`.
  The [fitter](../../auto_battlebot/mujoco_sim/session.py) starts from logged motor commands.
  The Python mixer runs in simulation and
  [closed-loop validation](../../auto_battlebot/mujoco_sim/validate.py).
- The production shared library includes the sim adapters. The dashboard generates
  `sim_pb.ts`. `EspNowTransmitter` reads `steady_clock` and opens a file-backed `SerialPort`.

## Decisions

| Decision | Choice | Why |
|---|---|---|
| Engine | Godot 4.7.2 desktop, Forward+ renderer | Players use machines with a GPU and a display. Web export supports only the Compatibility renderer. |
| Client language | Typed GDScript, warnings as errors | One toolchain. GUT and gdtoolkit cover tests, lint and format. No C# runtime or GDExtension build on the CI runner. |
| Physics | In the simulator only. Godot runs the `Dummy` 3D physics server | Two physics engines would disagree. A test fails if a scene contains a physics body. |
| Client authority | The server grants one player control of Mk3 and owns the bout lifecycle | A spectator can read the bout but cannot drive, pause or rate it. |
| Mk2 control path in sim | Production `EspNowTransmitter` to x86 dongle firmware to a modelled radio link to x86 Mk2 firmware | The code that runs in the box runs in the sim. |
| Control and recording time | One scheduler in integer microseconds, one control boundary every 4 ms. The controller and recorder read injected clocks | Sensor delivery, firmware passes, commands and scores keep their order at any lockstep speed. |
| Firmware host interface | Per-instance C API with `create`, `step` and `destroy`. Typed wrappers encode `host.proto` | Python calls through `ctypes`. A native core can link the same libraries. |
| Fit tools | Fit from motor commands. Validate upstream stages with host firmware when the inputs support it | We can isolate radio, steering and drivetrain errors. |
| Sim language | Python first. Move the inner loop to C++ only if profiling attributes a missed target to it | Startup, navigation, recording and frame copies have separate costs. |
| Sparring time | Pace against the wall clock. Log effective inputs in application order | A stalled client or controller cannot stop physics. A replay uses the original application times. |
| Where sparring runs | Try all three processes on pathfinder. If needed, run simulation and navigation together on megamind with the client on pathfinder over the tailnet | G2 picks a provisional host. L9 measures that configuration under load. |
| Sim outputs | Navigation MCAP, versioned Parquet tables, input log and bout stream | The scorer reads the same production topics as in the box. Physics replay and viewing use separate files. |
| Message layout | Three buf modules under `proto/`, package names unchanged | MCAP schema names and generated import paths stay the same, so old recordings still read. |
| Protobuf in GDScript | godobuf 0.7.0, pending gate G1 | It supports proto3, `oneof` and imports. Its README lists packages as unsupported, so the gate decides. |
| Third-party Godot addons | Fetched by pinned version and sha256, ignored by git | Vendored GDScript would fall under this repo's comment budget and formatter. |
| Art | Graybox pack in git. Packs from `usd_generation` stay local | That repo holds licensed and NHRL-derived assets and this repo mirrors to GitHub. |
| Names | `tools/sparring/` (Godot), `auto_battlebot/sparring/` (Python), `scripts/spar` (launcher) | `tools/CLAUDE.md` puts standalone non-Python tools in `tools/<name>/`. |

## Architecture

### Processes

```
auto_battlebot_sim                                Simulator
┌───────────────────────────────┐                 ┌──────────────────────────────────┐
│ Production filter, target,    │                 │ Scheduler and MuJoCo world       │
│ navigation and transmitter    │                 │ Mk2 and Mk3, contacts, sensors   │
│      ↕              ↕         │                 │       ↕                ↕         │
│ Clock, camera,   Sim serial   │   world.proto   │ x86 Mk2 ↔ radio ↔ x86 dongle     │
│ measurements     port         │ ◀─────────────▶ │ Measurements and USB frames      │
└───────────────────────────────┘                 │                                  │
                                                  │ Mk3 handset and player link      │
Godot  ◀────────────── sparring.proto ──────────▶ │ Snapshots, input and bout state  │
                                                  └──────────────────────────────────┘
```

`auto_battlebot_sim` links production libraries plus the sim adapters. The field executable
links only the production and firmware message libraries. The same production transmitter
encodes USB frames in both processes. In simulation `SimConnection` carries those bytes
inside a sim envelope. The x86 dongle forwards commands over the modelled radio, and
telemetry, link statistics and firmware information travel back through the simulated port.

**Device isolation.** Each executable registers its own devices. The sim composition root
must supply a simulated port at construction and on every reconnect. Remove the default
physical opener from the shared transmitter. Reject hardware device selection, missing
adapters and fallback to a real serial port before opening anything. A test passes a field
profile to the sim, forces a reconnect on a valid sim profile and asserts zero calls to the
physical opener. Production rejects sim types. Rated sessions disable dashboard commands,
profile changes and publication of the resolved policy to the driver.

**Profile check.** Derive the sim configuration from the selected field profile. Compare
the resolved filter, estimator, plant table, target selector, navigation bundle, control
rate, command shaper and transmitter settings. List allowed device and recording overrides.
The current Mk2 field profile loads `robots/mr_stabs_mk2_geometry` while the sim sensing
profile loads `robots/mr_stabs_mk2`. Reject unlisted differences before a rated run.

**Perception.** Only the adapters translate sim frames into production inputs. Send camera
calibration once, then timestamped measurements. Create any placeholder RGB and depth images
needed by existing interfaces locally. The estimator sees delivered measurements only.
Reserve ground truth for the trace, physics checks and explicitly labelled diagnostic runs.

### One simulation clock

The simulator owns time in integer microseconds. The inner loop exposes
`advance_until(deadline, ordered_inputs)`. It advances to the next external decision
boundary and returns the state, events and due deliveries. The first frame describes
the initial state at time zero. A frame after 20 ms of motion has stamp 20 ms.
`KinematicServer` currently stamps a stepped world before incrementing time and
`RlEvalServer` increments first. Record this correction in S1's comparison and
investigate any other difference.

| Schedule | Starting value | Rule |
|---|---|---|
| MuJoCo | 1 ms | Integrate with the actuator states in force at the start of the interval. |
| Firmware, radio and sensors | Individual deadlines | Keep the exact due time, even when a pass spans two calls. An output first affects physics at the first solver boundary at or after completion. |
| Control | 4 ms, 250 Hz | Run one production cycle per due boundary in lockstep, including when no new image arrives. |
| Policy | 20 ms for a five-tick bundle | Hold the action between decisions. Read the period from the bundle. |
| Camera | 20 ms for the existing sim profile | Schedule exposures and deliveries independently. Preserve fractional spacing for other rates. |
| Sparring snapshots | One per 4 ms block initially | A render or send delay cannot change the simulation clock. |

At a boundary `t`, finish the preceding interval and resolve ties in this order.

1. Complete due passes and deliver radio, serial and sensor events. Order equal-time events
   within each class by recorded sequence. Sample the world for exposures due now. Queue each
   observation with its exposure time, delivery time and sequence.
2. At a control boundary, set the logical clock, make due bytes available, then pump
   transmitter input. Apply due corrections once in delivery order, predict to `t`, run
   navigation and send the command. Retain the original exposure stamp for measurement age.
3. Latch eligible outside inputs, including new USB writes and player commands. Start due
   firmware passes from the resulting inputs. Schedule their completions. Advance physics
   to the next boundary with the last completed outputs.

[Runner](../../src/runner.cpp) currently pumps input before `camera_->get()` and submits
the newest correction before `SteppedControlLoop` catches up. A sim driver must separate
frame delivery from control scheduling. It queues inputs by delivery time and calls the
shared control cycle at each boundary. It never feeds a new observation into an older
cycle or runs five sends with a single `ManualClock` frame stamp.

| Control time (ms) | 20 | 24 | 28 | 32 | 36 | 40 | 44 |
|---|---:|---:|---:|---:|---:|---:|---:|
| Last exposure used if frames arrive at 20 and 40 ms | 20 | 20 | 20 | 20 | 20 | 40 | 40 |
| Last exposure used if the 40 ms frame arrives at 41 ms | 20 | 20 | 20 | 20 | 20 | 20 | 40 |

With the delay, the 44 ms cycle first uses the new observation. Change only that measurement
and require every earlier control, serial and physics sample to match. Test dropped and
out-of-order frames, two telemetry deliveries between images and a pass across a deadline.

**Lockstep.** In `world.proto` give each control request a session, sequence and
deadline. Carry due serial bytes, port events and zero or more timestamped observations.
The reply identifies the request and carries readiness and ordered USB writes, possibly
empty. Wait for that reply before advancing past the boundary. Abort a lost connection
with a diagnostic. Inject `ClockInterface` into `EspNowTransmitter` for telemetry
age, slew, dongle silence, reconnect and `jetson_tx_us`. Model reopen completion as
a scheduled event. A worker's wall-clock completion must never select the step at
which the port reopens.

**Live sparring.** The pacer runs the same schedule without waiting for either peer.
Allow one outstanding request. If navigation falls behind, offer the newest due
boundary and frame, count skipped cycles and preserve ordered serial deliveries in a
bounded queue. Apply a late reply at the next open boundary, recording its request and
application times. Reject expired or out-of-session replies. Never backdate a command
or replay missed cycles with a later observation. Log queue overflow and invalidate the
bout. Keep stepping on input loss so the simulated firmware can time out.

### Starting a bout

Use a bounded warm-up in lockstep for each side of a pair. Keep outputs neutral until
the drive path is ready. Give each wait a timeout and report the failed condition.

1. Reset the world, firmware, handset and queues. Load the intended profile and verify
   the resolved settings and bundle. Supply the first usable camera frame and explicitly
   request field initialization through `ReinitField` in the navigation process.
   Suppress the synthetic `SimTransmitter` button press in this path. `EspNowTransmitter`
   never supplies one.
2. Wait for the field lock, initialized filter, loaded policy and a valid control cycle.
   With host firmware, require `robot_known`, a connected virtual handset, `armed`,
   `autonomy_enabled` and `espnow_active` with an echoed neutral command sequence.
   Before firmware integration, the simulated transmitter must acknowledge neutral in
   the test driver. Mark that path as practice only.
3. Clear policy history before release. Check that the world, device state and random
   streams match the paired start. Use the same countdown. Define the bout origin at release,
   without rewinding the firmware clocks. Exclude warm-up and pauses from active time.
   In the scripted test require a nonzero command, wheel response and actual movement.
   A timed-out or idle run cannot pass by reproducing a stationary trace.

### Message categories

| Module | Path | Holds | May import from this repo |
|---|---|---|---|
| firmware | `proto/firmware/auto_battlebot/msg/link/` | `Command`, `Telemetry`, `Imu`, `MotorGuard`, `EspNowStatus`, `TunableSet`, `LinkStats` and bench captures | nothing |
| production | `proto/production/auto_battlebot/msg/` | `telemetry`, `recording`, `diagnostics`, `topic`, `common`, `camera`, `status/`, `command/`, `calibration/` | production, firmware |
| sim | `proto/sim/auto_battlebot/msg/sim/` | `host.proto` (firmware host config, initial state and step), `world.proto` (control requests, replies and serial bytes), `sparring.proto` (player link), `replay.proto` (private input log) | sim, firmware |

Preserve existing paths inside the modules and the package names. Test both decoding
an old `auto_battlebot.msg.RobotTelemetry` MCAP and importing
`from auto_battlebot.msg.link import link_pb2`. Keep `sim.proto` for the old adapters until L7.

| Code | firmware | production | sim |
|---|---|---|---|
| Firmware target builds | yes | no | no |
| Firmware host HAL and its typed wrapper | yes | no | `host.proto` only |
| Production libraries, `auto_battlebot` and dashboard | yes | yes | no |
| Sim adapters and `auto_battlebot_sim` | yes | through production libraries | `world.proto` and, until L7, `sim.proto` |
| Simulator runtime (worlds, plants, player link) | yes | no | yes |
| Godot client | yes | no | `sparring.proto` and its allowed dependencies |
| Offline fits, scoring, reporting and parity tests | yes | yes | no generated sim types |

The typed host wrapper is the only Python module that encodes `host.proto`. It accepts
plain typed inputs and returns plain outputs. Fits and parity tests may call that API.
No generated type crosses it. Sim worlds and offline readers live side by side in
`rl/` and `mujoco_sim/`, so enforce the rules per module.

Five checks run on planted violations as well as the real tree.

1. **Proto imports.** Lint the resolved import graph against the module table, including
   public imports and indirect dependencies. Allow the standard Protobuf descriptor
   import used by `topic.proto`. Keep host and replay schemas out of the player protocol.
2. **C++ builds.** Use separate message targets, target-specific include paths and explicit
   source lists. Check the transitive build and link dependencies of the production targets.
   Run `nm -C` on the unstripped release executable and every project library it loads.
   Reject sim adapters or `auto_battlebot::msg::sim` symbols. Plant a sim reference inside
   a shared library to catch the case where the executable itself has no matching symbol.
3. **Factories.** Test both configuration directions and the physical-opener prohibition
   at startup and reconnect. Check the installed production package excludes sim libraries.
4. **Python.** Follow imports through helpers, package initializers and re-exports.
   `auto_battlebot.recording` counts as production. Stop at the approved typed host API
   and test the wrapper separately, including the types it returns.
5. **Generated code.** `scripts/gen_proto.sh --check` verifies each target's output.
   Remove `sim_pb.ts` from `web/`. Check the firmware targets' `custom_nanopb_protos` and
   the Godot generation inputs against their allowlists.

### Sim outputs

| File | Writer | Consumers |
|---|---|---|
| Navigation MCAP | `auto_battlebot_sim`, production topics | Shared scorer (#278) and offline tools |
| Versioned Parquet tables | Simulator and bout director | Trace, physical events and session records for analysis |
| Input log | Simulator, sim messages | Simulator performing a fresh physics run |
| Bout stream | Simulator, framed player messages | Godot `SnapshotSource` for viewing |

**Score time.** The navigation recorder uses one fixed epoch plus elapsed simulation
time for MCAP log times on tracks, commands, diagnostics and telemetry. Stamp each
sample at its logical publication or receive time, before batching. Preserve capture
time separately. Record tracks before the dashboard's wall-time throttle. Keep wall
timings in separate performance data. Explicitly intersect the scorer's autonomous
intervals with the bout's active intervals.

Today [`StatusBus`](../../include/remote/status_bus.hpp) throttles tracks using
`steady_clock`, while [`mcap_log_time_ns()`](../../include/publisher/output_channel.hpp)
reads the system clock. Changing only the transmitter clock leaves both problems in place.
At two lockstep speeds compare sample times and values, valid intervals, event spans and
metric numerators and denominators. Reject missing topics, empty intervals or a fallback
to switch-only gating in rated runs.

**Three event sources.** Physics reports contacts and body states. The client plays
effects derived from those contacts under the same rules for both policies. The shared
scorer infers hits and pins from tracks, commands and telemetry. Keep their identifiers
and tables separate. Test a sustained contact and lost tracking. Only scorer events
enter the score. The blind HUD shows no scoring hints.

### Firmware on x86

Both firmware projects use the same layout.

| Part | Holds | Builds for |
|---|---|---|
| `app/` | The loop and every decision. No Arduino or ESP-IDF include, no file-scope state. One class with `loop_once()` | target and host |
| `ports/` | Abstract interfaces the app calls | target and host |
| `target/` | Chip drivers that implement the ports, and `main.cpp` as the composition root | target only |

The Mk2 app needs the following ports for `main.cpp` and `espnow_link.cpp`.

| Port | Target implementation | Host implementation gets its data from |
|---|---|---|
| `Clock` | `micros()` | the start time of the pass |
| `System` | reset reason, `ESP.restart()` | the reset reason from the scenario. A reboot request goes into the step output |
| `RadioChannels` | CRSF receiver and telemetry to the handset | virtual handset with link status, arm, autonomy, flip and sticks |
| `ImuSensor` | BNO055 | MuJoCo body state, at the chip's sample rate and units |
| `PackSensor` | INA238 | a pack and current model that Phase 3 adds. The plant has none today |
| `UpDownSensor` | orientation sensor | body orientation |
| `EscPair` | DShot write, eRPM read | motor percentages out, wheel-derived eRPM, validity and sample time in |
| `PeerRadio` | ESP-NOW frames, send status, channel and restart | radio model with receive and send-completion queues |
| `OtaSink` | `Update` and the OTA partition | refuses every OTA begin |
| `SettingsStore` | NVS tunables, paired dongles and last good channel | values from the sim config, with the sim dongle as a paired peer |
| `RetainedState` | RTC memory, which holds the guard's temperature rise across a reset | initial values from the scenario |
| `OperatorRequests` | dashboard: pair, unpair, erase dump, bus scan | none |
| `EscOwnership` | ESC tuning session and BLHeli passthrough | never owns the ESCs |
| `StatusSink` | LED, diagnostics | captured for the trace |

The dongle needs `Clock`, `PeerRadio` and `UsbSerial`. Model serial reads, partial frames
and available write space. A full transmit queue can drop telemetry.

**Radio.** Each send returns accepted or refused. An accepted send may complete later
with success or failure, or its callback can go missing. Queue completions separately
from received frames. Include peer, channel, sequence, time and queue limits. Model loss
in each direction. The dongle's [send gate](../../firmware/espnow_dongle/src/main.cpp)
needs these completions and the Mk2 [watchdog](../../firmware/mr_stabs_mk2/src/espnow_link.cpp)
uses the successful send count. On target, chip callbacks only enqueue events and keep
driver counters. The app owns command freshness, pairing, the channel sweep, watchdog,
retry policy and OTA sequence. `ota_in_progress()` stops drive. Only flash operations
belong behind `OtaSink`.

**Host library.** `firmware/shared/host_hal` implements the ports. Each instance has
its own state and a versioned C interface.

- `create(HostConfig, HostInitialState)` supplies settings, paired peers, reset reason
  and retained values for a boot, or restores a complete compatible checkpoint.
- `step(HostStepInput) -> HostStepOutput` runs one `loop_once()`. The input includes
  pass start, duration, queued events and timestamped sensor samples with validity.
  The output includes ESC commands, radio and USB writes, status and reboot requests.
- `destroy` frees that instance. Resetting one robot leaves all other instances unchanged.

The first timing model samples inputs at pass start and releases outputs at completion.
Validate those offsets against the bench and split reads or writes into timed events if
needed. Measure start-to-start intervals separately from radio-to-DShot delay. A 4 ms
repeat timer in the dongle does not establish its polling period. Model the dongle loop
and Mk2 loop separately. Test missing callbacks, queue overflow, fresh and stale sensor
reads, reset and clock wrap.

### Firmware parity and timing

Disarmed Mk2 `loop_us` measured p50 6.95 ms, p99 11.34 ms and max 12.96 ms in the
[26 December gates](../experiments/protobuf/2026-12-26_gates_l1_f3_w1.md). Telemetry
is spaced at least 10 ms apart. It can skip passes and reports arbitrated sticks and
derived motor speeds. It cannot reconstruct all radio inputs or sensor updates.

1. **Capture first (F8).** Record bounded consecutive passes on both devices from a
   known reset or complete checkpoint. Capture the actual port reads, including raw
   handset and radio inputs, USB bytes, send decisions and completions, IMU sample
   times, pack readings, eRPM and invalid samples. Save pass times, chosen source,
   wheel outputs, guard state, outgoing frames, settings and both build IDs. Dump the
   buffer after the run. Reject gaps or overflow. Compare timing with capture on and
   off. Put any target-side capture schema in the firmware module.
2. **Calibrate.** Fit a seeded timing model to armed captures. Freeze tolerances for
   numeric outputs and radio-to-DShot delay on calibration runs. Reserve independent
   captures for the pass/fail test.
3. **Replay (F7).** Feed the captured inputs and times to the corresponding host builds.
   Require identical discrete decisions, ordering and transitions, and numeric errors
   within the frozen bounds. Identify the first differing pass. A deliberate behaviour
   change gets a new build-specific fixture. Keep earlier results attributable to their
   builds. Field MCAPs remain useful for longer motion tests.

Temperature alone seeds a hot start.
[The guard](../../firmware/mr_stabs_mk2/lib/motor_guard/motor_guard.h)
also retains filtered current, scale, gain, stall timers and trip state. Exact continuation
requires the full state, including yaw capture, previous duties, command freshness,
timers and pending events, or replay from reset. Label a mid-window estimate explicitly
and exclude it from exact parity. Reject incompatible checkpoints.

Target-only code includes chip drivers, the WiFi dashboard, OTA flash writes, BLHeli
passthrough and crash reporting. Keep their [bench checks](hardware_checks.md). The AM32
ESC stays a fitted model. Require host builds for Mk2, the dongle and every new firmware
from its first commit, including Mk4 RP2350. F9 checks `firmware/*/platformio.ini` against
the build list. Name two existing exceptions explicitly, the `velocity_jig` test fixture
and vendored `BlHeli-Passthrough`. An unclassified directory fails verification.

### Plant validation and retirement of the old path

The [fit](../../auto_battlebot/mujoco_sim/fit.py) applies `delay_s` to tapes of
`left_cmd` and `right_cmd`. The
[closed-loop check](../experiments/sysid/2026-10-15_mujoco_open_loop_heading_hold.md)
uses a firmware mixer. Logging offsets can enter the fit. Measure the delays at these
boundaries before changing the drivetrain parameters.

| Available input | Where replay starts | What to compare |
|---|---|---|
| Jetson USB bytes | Dongle and modelled radio | Arrival, repeats, source selection, steering, guard, wheels and motion |
| Received Mk2 sticks | After transport, at the recorded side of arbitration and flip | Steering and mixing with known state. Never apply an observed flip twice. |
| Logged motor percentages | After mixing and guard | Motor response, wheel speed, pose and heading with the recorded voltage |

`EspNowTransmitter` owns slew. The dongle and radio own transport and repeats. The
Mk2 app owns arbitration, yaw control and guard. For this fit, feed the plant signed
motor percentages after the guard and before DShot mapping. Compute DShot duty for guard
feedback. Do not apply the ESC floor a second time through the fitted command curve.
Check stop, the first moving command in each direction and reversal. Disable the
`LockstepWorld` slew and transport copies and the config server's `command_ms` queue
on the firmware path. Reject conflicting old and new settings. Report latency at each
boundary against the [nav timing checks](nav_scoring_and_rl_v2_plan.md#engineering-checks).

Fit voltage sag and current against INA238 logs. Include invalid readings, sensor
freshness, stalls, sustained load and recovery. The guard can limit in `ERPM_ONLY`
mode. Check every sensor mode, the scale history and trip and disarm transitions.
Replace constant `guard_scale` scenarios with versioned starting conditions and load
histories. A requested constant scale has no unique equivalent temperature.

**Migration gate.** Run the same controller against itself (#255, A/A) within each
simulator version. Use that to check repeatability. Keep the two simulator hashes
distinct. For the migration, run a separate paired comparison on matching starts,
seeds and inputs. Record expected changes in command timing and behaviour. Before
opening independent drives, freeze tolerances for wheel-command RMS, wheel speed,
command-to-motion delay, position and wrapped heading at 0.4 s and 1.0 s. Check forward,
reverse and spin separately, including tail errors. Follow the nav plan's holdout rules.
Keep this comparison out of #281's policy report, which requires matching simulator hashes.
Refit on training data only. A failure requires a fresh held-out pass. Insufficient
evidence keeps the existing path available.

**Mk3.** Its handset mixes directly into the ESCs. Give the existing Mk3 navigation
profiles a virtual trainer port and handset. Exercise initialization, channel mapping,
delay, limits, disconnect and recovery with the same profiles before removing
`SimTransmitter`. Keep the pre-5 October 2026 `legacy` mixer solely for old recordings.

**Batched models.** Run closed-loop validation through the typed host wrapper. Keep
[the NumPy mixer](../../auto_battlebot/control/firmware_mixer.py) for batched system
identification and [the Warp mixer](../../auto_battlebot/rl/envs/warp_kernels.py) for
training. Generate references at test time from the host under matching sample schedules.
Compare the common yaw and mixing outputs before guard, with turns, flips, saturation
and resets. Test any Torch implementation at the same boundary. Report omitted guard and
radio effects separately. Keep compiled firmware out of GPU training.

### Rates and the native core

| Requirement | Proposed test |
|---|---|
| R1 real-time sparring | Run a contact-heavy bout on the selected hosts with both firmware libraries, two dynamic robots, player link, snapshots, sensing, navigation and recording. Compute a 4 ms block in under 2 ms at p99, separately for ordinary blocks and blocks carrying a navigation frame. |
| R2 smoke suite | 72 scenarios of 20 s finish in under 5 min on megamind's 16 CI cores. |
| R3 full suite | 288 scenarios of 20 s finish in under 30 min on the same allocation. |
| R4 training | Batched models pass their parity tests. |

R1 times the simulator's work before the pacer sleeps. Also measure end-to-end deadline
misses, longest stall, queue age, skipped control cycles and input latency. Report both
ends of a remote run. Freeze acceptable miss and latency limits on practice runs before
rating. R2 and R3 include process startup, warm-up, navigation, recording and scoring.
Report wall time and CPU time separately. A plant-only mean cannot predict any of these.

Measure L9 after L4, L5 and the scripted session in S5. Profile startup, physics,
firmware, serialization, socket queues, navigation and disk separately. Fix the
measured bottleneck and repeat the full test. Open L10 only if the inner loop
accounts for a missed target. A C++ implementation would own the MuJoCo
data, firmware, sensor and radio models and internal deadlines behind the same
`advance_until` interface. Python retains the scenarios, driver inputs,
outer scheduler and observers. Return at every external boundary, at most 4 ms apart in
sparring. Compare decisions, event order and physical values on the smoke suite before
retiring the Python implementation. Repeat the rate tests on the final rated profile.

### Sim loop

| Piece | Responsibility |
|---|---|
| `SimWorld` | Own the world and the outer schedule for a config-driven run or a `LockstepWorld` scenario. |
| `InnerLoop` | Advance physics and scheduled internal events to the requested boundary. Start with the Python mixer, then use the host firmware. |
| `OpponentDriver` | Request a command from a script, `PolicyOpponent` or `HumanDriver`. Prescribed motion is a separate diagnostic mode. |
| `TickObserver` | Consume immutable output for OpenCV, the MuJoCo window, trace, player link or bout recorder. |
| `Pacer` | Choose lockstep or wall pacing. Never change the solver step to catch up. |

Use one contract test per interface and a registry of drivers and observers. A slow
viewer may drop a snapshot. A lost trace or input record invalidates the run. Bound
writer queues and keep blocking I/O off the physics loop.

`HumanDriver` reads normalized requests from a `CommandSource` (player, file or script).
The server applies Mk3's expo, rates, radio delay, failsafe and mix once. Both robots,
their actuators and contacts share one MuJoCo world. A driver cannot set a dynamic
body's pose. Before #268 and #274 supply usable measurements, drive Mk3 toward a target
velocity with a placeholder force limit. Label it on the HUD and disable ratings.

### Re-simulation

Write a versioned input log from reset. The header records the resolved scenario and
profile, seed for each random stream, reset state or a complete checkpoint, simulator
and firmware builds, model and fit hashes, solver settings, timing and platform. Include
the navigation bundle in private provenance. Round-trip nondefault settings. Today's
[scenario serializer](../../auto_battlebot/rl/envs/warp_nav.py) reads `slew_per_s`,
`guard_scale` and `trace` but drops them on export. Preserve them for old runs and
version any conversion.

Record each effective input with its application time, physics step, within-step order
and session, including during warm-up. Record player inputs, navigation USB bytes
(stick commands on the old path), port opens and closes, start, pause, resume, end,
resets, disconnects, timeout transitions and external fault injections. Preserve order
while simulation time is paused. Keep dropped input counts and wall latency outside the deterministic trace.

Replay on a matching build and platform without Godot or navigation. Validate metadata
and log completeness before stepping. Feed the recorded inputs once in order and
recompute internal events. Hash the canonical sequence of poses, wheel commands and
physics events per step. Report the first differing step and signal. The separate MCAP
test covers navigation and scoring. For viewing, read the bout stream directly.

### Sparring link

Use TCP with the existing preamble and length-prefixed framing. Define the player
protocol in `proto/sim/.../sparring.proto`. Keep snapshots replaceable, inputs fresh
and persistent commands recoverable.

| Message | Direction | Carries |
|---|---|---|
| `Hello` | client to server | Protocol version, requested role, optional resume token and last event cursor |
| `Welcome` | server to client | Granted role, resume token, connection ID, opaque pair and bout IDs, `ArenaSpec`, `RobotSpec` per body, periods, input timeout, sim build ID |
| `Snapshot` | server to client | Sequence, sim time, 3D poses, joint angles, latest event ID, recent effects, `last_input_seq` and `BoutStatus` |
| `PlayerInput` | player to server | Connection, bout, sequence, last seen snapshot, normalized axes and switches |
| `EventRequest` / `EventBatch` | request / reply | Bout and cursor, ordered records and end cursor |
| `BoutCommand` | player to server | Start, pause, resume, rematch or end |
| `BoutRating` / `PairPreference` | player to server | Opaque pair and bout IDs, score 1–5, or preferred bout or none |
| `LatencyReport` | player to server | Per-bout percentiles and counts of sent, acknowledged, superseded and missing sequences |
| `Ack` | server to player | Request ID, committed result or rejection and current bout state |

**Connection and inputs.** Grant a single active player. Bind the role to a
server-issued token and rotate the connection ID on reconnect. Keep the comparison
session and attempt IDs stable. Require the current connection and bout on every write.
Reject duplicate or decreasing input sequences and stale snapshot references using
the server's clock. Resend the current stick position even when it stays still.
On disconnect or input expiry during play, neutralize Mk3, invalidate the attempt
and record the transition. Clear held inputs on pause and require fresh input on
resume. Spectators can read snapshots and request missed events.
They cannot acquire control through a reconnect or submit commands or ratings.

**Slow readers.** Each client has a one-slot mailbox for the newest unsent snapshot.
Finish a partial TCP frame or close the connection. Bound message size, queued bytes and
send age, including in-flight writes. Disconnect lagging readers and let them resume from
a fresh snapshot and event cursor. Bound the work per client. Never wait on the writer
from the simulation loop.

**Durable operations.** Number events per bout and retain a journal through finalization.
Repeating the last 500 ms in snapshots is an optimization. On a gap or reconnect, fetch
the missing range and deduplicate by event ID. Publish the final cursor in the terminal
bout state so even a lost last event is detectable. Persist state changes, judgments
and reports before acknowledging them. A retry with the same bout and request ID must
return the same result. Reject conflicting payloads and commands in the wrong state.

**Spectator test.** With fixed applied inputs the trace must match with and without a
spectator. A live spectator can shift a wall-time arrival across a cutoff. Test a stalled
spectator under load against the same queue, latency and deadline budgets as a solo run.
Reject all spectator writes and verify that the simulator keeps advancing.

### Godot client

```
tools/sparring/
  project.godot        Forward+, Dummy physics server, GDScript warnings as errors
  .godot-version       engine version and sha256
  addons.lock          GUT and godobuf versions and sha256
  app/                 composition root: main.tscn and app.gd build and wire everything
  net/                 frame_codec, sim_link, message_mapper, generated/ (godobuf output)
  domain/              snapshot, snapshot_buffer, bout_state, latency_meter, field_frame
  input/               stick_source (abstract), gamepad, keyboard, scripted, axis_map (Resource)
  world/               robot_view, arena_view, art_pack and robot_art (Resources)
  cameras/             camera_rig (abstract), driver seat, overhead, chase
  hud/                 bout clock, latency, link state, rating and preference prompts
  effects/             sparks, impact sound, camera shake, driven by snapshot events
  art/graybox/         committed pack built from primitives at the real dimensions
  art/local/           packs from usd_generation, ignored by git
  tests/               unit/, integration/, fixtures/
```

Dependencies point one way. `domain/` uses no node and no scene tree, so GUT tests it without
a scene. Generated protobuf classes never leave `net/`. `message_mapper` turns them into
`domain/` types. The sim's Z-up metres become Godot's Y-up in one function in `field_frame`.

Each `StickSource` and `CameraRig` passes a shared contract test. Views read snapshots.
The HUD reads `BoutState` and `LatencyMeter`. Network code stays in `net/`.

- Scenes have no outside dependencies. A parent injects what a child needs. Signals go up and
  calls go down.
- No autoload holds state. `app.gd` owns the object graph.
- Data lives in `Resource` types (`ArtPack`, `RobotArt`, `AxisMap`), edited in the inspector.
- Every declaration is typed. `untyped_declaration`, `unsafe_property_access`,
  `unsafe_method_access`, `unsafe_cast` and `unsafe_call_argument` are errors.
- Files are `snake_case`, nodes and classes `PascalCase`, third-party code in `addons/`.
- `.godot/` is ignored and `*.import` files are committed, except under `art/local/`.
- `_process` interpolates by simulation timestamp in a bounded snapshot buffer. Drop
  duplicates, reset on a new bout and show link loss when samples expire. The client
  never advances physics.

**Input.** `GamepadStickSource` reads a joystick or an RC transmitter in USB joystick
mode. `AxisMap` calibrates range, inversion and device deadband. Send normalized axes
without handset expo or rates. Check the radio's USB mode for built-in shaping. Feed
the same trace from a gamepad, a script and a file and compare the server's commands.

**Latency.** The server echoes the last applied `PlayerInput.seq`. Use the client's
monotonic clock to time each sequence to its first exact `Snapshot.last_input_seq`
match. Reconcile gaps with the server's applied sequences. Count superseded inputs
separately from applied inputs whose echoes the client missed. Report
input-to-snapshot p50, p95, p99 and coverage to the server with `LatencyReport`. A missing
report or inadequate coverage invalidates a rated attempt. Measure display response
separately on pathfinder. Adding a frame period to an echo cannot measure it.

### Rated session records

Define B0 against the scorer (#278) and results store (#281) before wiring the
director. Add `Split.SPARRING` to the shared `ScenarioKey` contract. Keep the
`FIELD` invariant in #281. Field runs have an empty `sim_hash` and sparring runs require
a nonempty one. Reject mixed splits in a comparison. Field reports select `FIELD` only.

| Record | Identity and contents |
|---|---|
| Private session | Session and protocol version, two policies and bundle hashes, randomized order per pair, driver, brief, and the predeclared eligibility and latency limits |
| Pair | Unique `scenario_id`, starts, seed streams, countdown, two attempt IDs, preference or explicit tie, validity and exclusion reasons |
| Attempt | Unique `unit_id`, bout index, trace and MCAP references, initial voltage, warnings, trip or interruption, rating, latency and coverage |
| Scored run | One `run_id` per controller per session, `suite_hash` for the protocol, `sim_hash` for the complete simulator, `metric_version` and per-attempt totals |

The director journals attempts and judgments as they happen. Keep failed and replaced
attempts. A replacement gets a new pair ID. At session close publish each controller's
complete run through #281, with one row per valid pair. Make the paired report visible
only once both runs contain exactly the same eligible IDs. Recover a partial publish by
checking the stored run and retrying the missing one. A rescore reuses run and attempt
IDs under a new metric version and leaves human judgments intact. Test interruption
between writes, a duplicate rating, replacement, rescore and an attempted field mix.

## Phases

### Phase 0. Gates

**First run S0 on the current C++ binary and Python server.** Use one short scripted
scenario, the current mixer and an opt-in stepped driver. No Godot project, new factory
registry or firmware port is needed. Keep the same assertions after each migration.

1. **T1** supplies one control boundary every 4 ms through the existing request path.
   Emit an observation only when due. Initialize the field explicitly, acknowledge
   neutral and drive toward a moving target. Delay one frame, then skip one. Check the
   [timeline](#one-simulation-clock) with a changed future sample.
2. **T2** records the navigation topics on sim time. Use a test-only explicit active
   interval for the pre-firmware run. The offline scorer reads the recorded tracks and
   commands. While #278 is open, run its scorer from `8eb0abd8` in a separate
   checkout. Keep synthetic activation out of rated recordings.
3. **S0** disconnects the scripted command source, observes neutral and continued steps,
   then replays the effective commands through the plant. Run the closed loop at two
   wall speeds with the same logical inputs. Check nonzero movement, identical trace
   hashes, scored samples, active time, event spans and totals. Include at least one
   time-dependent scored event. Repeat with real firmware gating in L5.

The remaining gates can run independently. They block only the work that uses their
results. Record each result and the chosen fallback in a dated experiment.

| Gate | Check now | Follow-through |
|---|---|---|
| G1 codec | Exercise a small representative schema with packages, imports, defaults, presence, repeated fields and `oneof`s. Round-trip field values in both directions with Python. | If godobuf fails, test a repo-owned generator or a compatible package layout. C2 repeats the checks on every real message. |
| G2 pathfinder | Use a minimal graybox scene, the existing sim executable and the four-step benchmark. Record GPU, refresh rate, frame percentiles, axis map and plant p99. Try under one refresh period at p99 and under 1 ms per plant block. | Lower lighting settings or run the simulator and navigation on megamind. Measure the added latency. Retest `auto_battlebot_sim` after M4 and the integrated load in L9. |
| G3 assets | Default to local packs only. Record any explicit permission for individual own-CAD assets. | Keep licensed and NHRL-derived assets local. |
| G4 handset | Read or measure Mk3 calibration, shaping, mixing, failsafe and radio delay. | Document each source. Placeholders permit practice only. |

**Exit.** S0 passes before the factory or firmware refactor starts.

### Phase 1. Shared groundwork

1. Move the three proto modules and update `buf.yaml`, `scripts/gen_proto.sh`, CMake
   and PlatformIO. Keep generated paths stable for existing messages. Run the
   [five checks](#message-categories) and remove the dashboard sim bindings.
2. Register implementations at the executable boundary. Move `SimConnection`,
   `SimTransmitter`, `SimRgbdCamera`, `SimKeypointModel`, `GroundTruthRobotFilter`,
   `FixedMaskModel` and the sim clock adapter into the sim library. Reuse production
   clock interfaces. Point both `scripts/run_simulation.sh` and `auto_battlebot/rl/lockstep_eval.py`
   at `auto_battlebot_sim`.
3. Put `KinematicServer` and `RlEvalServer` on [one loop](#sim-loop). Use S0's
   schedule and the Python mixer. Pin the initial frame and observation delivery order.

**Exit.** Both servers pass S0. Every boundary check fails on a planted violation.
SVO lockstep playback is unchanged. Compare both sim suites with the old runs and
account for any change caused by the timing correction.

### Phase 2. Build the firmware for x86

1. Move one port per PR out of Mk2 `main.cpp` and `espnow_link.cpp` (F1–F4). Keep
   target builds and native tests green and name each bench check. Repeat for the
   dongle (F5).
2. Build both host libraries and the typed wrapper (F6). Pin nanopb for CMake and
   PlatformIO. Use fixed-width types, `-funsigned-char` and `-ffp-contract=off` on x86.
   Add the host-build rule to `firmware/CLAUDE.md` and verify it (F9).
3. Collect the [pass captures](#firmware-parity-and-timing) and fit timing (F8)
   before the independent replay test (F7).

**Exit.** Both builds pass F7, ASan and UBSan. The robot passes the named bench checks
and the before/after loop timing comparison meets the published limits.

### Phase 3. Run the firmware in the simulator

1. Inject the transmitter clock and simulated serial transport, including reconnect
   completion (L1–L2). Run host passes, radio, sensors and a virtual handset (L3).
2. Fit the pack and current model (L4). Prove the [startup sequence](#starting-a-bout)
   and S0 through `EspNowTransmitter` (L5). Run
   [independent validation](#plant-validation-and-retirement-of-the-old-path)
   with both in place (L6). Compare the batched models (L8) and exercise the virtual
   Mk3 trainer (L11).
3. After S3–S5, measure [R1–R3](#rates-and-the-native-core) on the integrated path
   (L9). Fix measured bottlenecks and rerun. Use L10 only for a proven inner-loop cost.
4. After validation and rate tests pass, migrate callers, fixtures and profiles.
   Remove `StepRequest`, `StepResponse`, `SimTransmitter`, constant guard scaling and
   the current scalar Python `FirmwareMixer` path (L7). Keep the frozen legacy replay.

**Exit.** Both robot profiles work without the old adapters. The firmware path passes
the two-speed, parity and holdout checks. A dated report records passing R1–R3,
the timing breakdown and the decision on the native core.

### Phase 4. The sparring link

1. Add `sparring.proto` and the [player link](#sparring-link) with bounded writers,
   input expiry, journal recovery and acknowledgements (S2).
2. Drive a dynamic, force-limited Mk3 from a gamepad trace, script or file (S3).
   Use the same handset path for each. Check a push, pin, escape and recovery.
3. Add wall pacing, ordered input logging and [re-simulation](#re-simulation) (S4).
   `scripts/spar` launches and stops the selected processes from one profile (S5).
   Support a scripted client before the Godot client is ready.

**Exit.** A scripted client completes a bout. Replay matches through a pause, two
inputs on one step and a failsafe. A slow reader recovers the final event, a stale
player cannot steer and the fixed-input and live spectator tests both pass.

### Phase 5. First playable

1. Create the Godot project, pinned engine installer and addon fetch script.
2. Build `net/` and `domain/` test-first, then `input/`, `world/` with the graybox pack,
   `cameras/` and `hud/`.
3. Add the lint steps, the `godot` verify suite and the push CI group (see
   [quality gates](#quality-gates)).
4. On pathfinder record frame time, input-to-snapshot latency, coverage and a separate
   displayed-response measurement. Document the local or remote configuration.

**Exit.** A person completes a 60 s bout at the display's refresh rate. Push CI runs
format, lint, codec and unit tests for the client.

### Phase 6. Nightly integration

Add `sparring-integration` to the x86 nightly. Launch the simulator, release
`auto_battlebot_sim` and a headless Godot client with scripted inputs. Q1 runs the
base tests. Extend it with Q3 after L5 and the pack check after A1.

| Test | Asserts |
|---|---|
| Handshake and drive | Specs match the profile, field and control are ready, a nonzero command reaches the wheels and the robot moves. |
| Healthy link | Outside fault injection, receive at least 99% of snapshots in order. Queue age and input-to-snapshot p95 meet the published bounds. Godot reports no errors. |
| Clock and score | S0 passes at two lockstep speeds. A 40 ms observation cannot affect the 24 ms prediction. |
| Replay | Re-run the wall-paced bout from the log. Match the trace, including a pause and a same-step input pair. Reject mismatched builds and a truncated log. |
| Player failure | Kill the client. Mk3 goes neutral by the deadline, the attempt becomes invalid and ticks continue. A previous session's commands cannot revive it. |
| Recovery | Stall reads for a second across the last event. Resume and fetch it once. A lost acknowledgement and retry create one stored result. |
| Spectator | Fixed inputs give identical hashes. A stalled spectator has no control and stays within live resource and latency limits. |
| Firmware faults (Q3) | Demonstrate active substitution before each fault. Check source, expiry, ESC output and reacquisition for the cases below. |
| Art (A1) | The graybox pack passes the validator. A bad origin or missing part fails. |

**Q3 fault cases.** The
[command tracker](../../firmware/shared/espnow_protocol/src/command_tracker.cpp)
requires three accepted frames and treats a command as stale after 60 ms since its
last accepted frame. A repeat refreshes this timer. Observe the first eligible Mk2
pass after expiry and distinguish the ESC command from later coasting.

- Drop the command radio path with the handset connected. Substitution expires and
  the handset takes over. Test both neutral and nonzero manual input.
- Stop navigation writes with the radio intact. The dongle can repeat for up to
  100 ms after the last USB command. Time the takeover from the last accepted repeat.
- Lose the virtual handset link. Require the firmware's radio-loss stop even with
  fresh ESP-NOW commands. Also test missing send callbacks and recovery.

A failed nightly opens an issue through the existing `report` job. Headless Godot
cannot test the display. Run `scripts/spar --render-smoke` manually on pathfinder
until a runner has a display.

**Exit.** Seven consecutive green nights for the integrated configuration, with the
firmware and graybox checks enabled.

### Phase 7. Art from usd_generation

An **art pack** is a folder with a manifest (name, version, source file hashes, sha256 per
file), one GLB per robot part and arena piece, and a `.tres` `ArtPack` resource. The pack
validator checks that every body in `Welcome` has art, that origins and axes match the
`RobotSpec`, and that hashes match.

1. Write the pack contract and validator. Make the graybox pack the reference.
2. Export USD to GLB on the `usd_generation` side. Use the test box from
   `handoff/reverse/scene.usd`, Mk2 with its chassis and wheels, and the 84k-triangle Mk3 with
   its separate weapon. That repo treats this checkout as read-only, so the exporter lives
   there and the pack is copied into `art/local/`.
3. Bake lighting in the editor with LightmapGI. Tube lights become emissive meshes, and light
   probes light the robots. Store the bake with the local pack.
4. Derive weapon spin, sparks and impact sound from body state and physical events.

**Exit.** The client loads a local pack chosen in the profile, and every test still
runs against the graybox pack alone.

### Phase 8. Rated bouts

**Before accepting ratings**, require the [session store](#rated-session-records) and a
dummy pair that survives disconnect, exclusion, replacement, rescore and a failed
attempt to mix field and sim results. Run the validated firmware and scoring path.
Record the measured G4 handset settings, measured push forces (#268), the selected
Mk3 fit and its validation (#274), and passing R1–R3 for this configuration. #274
can retain an interim fit. Closing that issue alone does not certify it for ratings.

1. Follow the [nav protocol](nav_scoring_and_rl_v2_plan.md#how-we-pick-the-winner).
   Run adjacent 60 s bouts in randomized order. Rotate starts across pairs. Use the
   same brief, starts, seeds, pack, guard state, firmware state, sensor queues and
   policy reset procedure for both sides. Check initial conditions after warm-up.
2. The director starts `auto_battlebot_sim` afresh and keeps logs and the pair file
   private. Show only A and B, identical countdowns and the same physical effects.
   Withhold policy identities until the session closes and all preferences are stored.
3. Record starting voltage, warnings, latency and a 1–5 rating per bout, then a
   preference or tie per pair. A thermal trip ends the bout. Reject red warnings,
   incomplete attempts, pauses, input loss and timing or coverage failures. Keep the
   reasons, replace the whole affected pair and count only complete valid pairs.
4. Score the navigation MCAP with #278 and publish matching runs through #281.
   Rewatch a bout using `SnapshotSource` on the recorded stream. Keep identities
   hidden in any review during an open session.

**Exit.** Ten valid pairs for the same comparison have scores, ratings, preferences,
latency, provenance and a repeatable report. Below ten, mark results provisional.
The field verdict excludes every sparring run.

## Quality gates

| Check | Tool | Where it runs |
|---|---|---|
| GDScript format | `gdformat` from gdtoolkit 4.8.0 | `scripts/lint` formatter step, pre-push, push CI |
| GDScript lint | `gdlint` with `tools/sparring/gdlintrc` | `scripts/lint`, pre-push, push CI |
| GDScript types | Warnings as errors in `project.godot`, plus a headless pass that loads every script and scene | `scripts/verify --suite godot` |
| Comment budget | `scripts/comment_budget.py` learns `.gd` | `scripts/lint` and the PostToolUse hook |
| Godot unit tests | GUT 9.7.1, headless, JUnit output | `scripts/verify --suite godot`, x86 push CI |
| No client physics | GUT test scans every scene for physics nodes | same |
| Generated GDScript | The suite regenerates `net/generated/` and fails on a diff | same |
| Python sim loop and replay | pytest contracts for time, state round trips, input order, link recovery and handset path | `pytest` suite |
| Control and recording | gtest covers init, correction order, simulated serial reopen and forbidden physical opens. S0 scores a two-speed recording. | `gtest` suite and x86 integration |
| Blind bouts | pytest rejects client identity leaks, incomplete pair publication, duplicate judgments and mixed field comparisons | `pytest` suite |
| Batched model parity | Build host references at test time and compare matched stages | `pytest` suite, x86 push CI |
| Host firmware | Build, smoke-test and replay both host libraries. Check all firmware directories. | `firmware` suite, x86 push CI |
| Firmware sanitizers | Host libraries under ASan and UBSan | x86 nightly |
| Message boundaries | Import and generation checks, transitive build checks, configuration tests and symbol scans on release targets | `scripts/lint`, `gtest` and release CI |
| Integration | [Phase 6 tests](#phase-6-nightly-integration) with three processes | x86 nightly |

`gdtoolkit` joins the dev dependencies. `install/install_godot.sh` verifies the pinned
download by sha256. A machine without Godot skips the `godot` suite with a printed reason.
CI fails if the suite skips. Map `tools/sparring/**` and `proto/sim/**` to the `godot`
suite in `scripts/verify --changed`. Also select consumer tests for shared schemas,
host wrappers and firmware changes. Document the mapping in `docs/reference/tools/verify.md`.

## Decisions that need measurements

| Decision | Evidence before committing to it |
|---|---|
| Machine and rendering preset | G2 screen, controller and step tests, then C5 displayed response and L9 under load |
| Poll cadence, sensor timing and pass offsets | F8 consecutive captures on both targets plus independent radio-to-DShot timing |
| Limits on latency, dropped inputs and deadlines | G4 handset timing and practice sessions on the selected hosts. Publish bounds and minimum sample coverage before B1. |
| Drivetrain parameters and migration | L6 held-out motion and command errors against the declared limits |
| Native core | L9 breakdown showing which work causes a missed budget |
| Rated Mk3 dynamics | Measured push, pin, escape and recovery plus a validated drive fit for the test surface |

## Forgejo issue drafts

One issue per row. Use `scripts/forge branch new` for each. The local IDs below are
stable across phases. A dependency means its exit test passed. A Forgejo number points
to related work and the last column specifies the evidence we need from it.

### Phase 0 issues · Gates and first bout

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| T1 stepped control | Frame-driven catch-up can use a future observation. | Current sim | The test driver initializes explicitly, acknowledges neutral, advances one 4 ms cycle at a time and passes the delayed-frame and missing-frame tests. |
| T2 recording clock | Wall-time logging and throttling change the scorer's inputs. | Current recorder and #278 scorer fixture | Sim-stamped tracks, commands and telemetry keep their sample grids at two speeds. An explicit test interval exercises the scorer before firmware integration. |
| S0 headless bout | A repeatable trace can come from an idle controller. | T1, T2 | One moving-target run proves motion, timing, input loss and replay. The two-speed runs have the same nonempty scored intervals, events and totals. |
| G1 godobuf round trip | The client codec is untested. | Godot 4.7.2 | A dated Python and GDScript test records a working codec for the representative schema, including presence and `oneof`s. |
| G2 pathfinder check | We lack frame, controller and host measurements. | Access to pathfinder | A dated report names the hardware, preset, percentiles, axes, current sim performance and provisional host choice. |
| G3 asset permission | Some art cannot go in the public mirror. | None for local-only packs | The decisions table lists any approved public assets. The default is none. |
| G4 Mk3 handset values | The handset mix, failsafe and latency are unknown. | Radio model file or measurements | Each value has a source, including any shaping already applied in USB mode. |

### Phase 1 issues · Shared groundwork

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| M1 three proto modules | Generated code shares one import root. | S0 | `proto/{firmware,production,sim}` builds with existing names and import paths. Old MCAPs decode and regeneration passes. |
| M2 import checks | A helper can hide a forbidden message. | M1 | Lint catches direct and indirect imports, re-exports and a path through `auto_battlebot.recording`. |
| M3 implementation registry | Factories own device selection in shared code. | S0 | Each executable can register only its own device factories. Config tests reject unregistered types. |
| M4 isolated binaries | A shared library can hide sim symbols. | M1, M3 | Both launchers run `auto_battlebot_sim`. The production build rejects a planted shared-library dependency. Both configuration directions and SVO playback pass. |
| M5 dashboard and device generation | Generated messages can reach the wrong target. | M1 | `web/` has no `sim_pb.ts`, the web suite passes and target builds admit only firmware protos. |
| S1 shared schedule | The servers disagree on first-frame time and duplicate the loop. | S0, M2, M4, M5 | Both pass S0 and interface contracts through `advance_until`. Report the timestamp migration and suite differences. |

### Phase 2 issues · Firmware host build

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| F1 Mk2 app and clock | The drive loop mixes decisions with chip calls. | S0 | `MrStabsApp` owns the loop over `Clock`, `System`, `RadioChannels`, `RetainedState` and `StatusSink`. The target and bench checks pass. |
| F2 Mk2 sensor and ESC ports | The app reads chip drivers directly. | F1 | IMU, pack, orientation and ESC ports expose sample time and validity. Sensor and drive checks pass. |
| F3 Mk2 radio | Pairing, watchdog and OTA decisions depend on callbacks. | F1 | The app handles them through `PeerRadio`, `OtaSink` and `SettingsStore`. Test refusal, late and lost callbacks, link and OTA. |
| F4 operator and ESC ownership | Dashboard requests and tuning affect drive. | F1 | `OperatorRequests` and `EscOwnership` isolate both. The dashboard and ESC tuning checks pass. |
| F5 dongle ports | The dongle only runs on the chip. | S0 | Its portable loop uses clock, radio and USB ports. Test repeats, send gating and USB backpressure and pass link bench checks. |
| F6 host HAL | No independent x86 instances exist. | M1, M2, F1, F2, F3, F4, F5 | Both libraries and typed wrapper build. Message types stay behind the wrapper. Isolation, reset, ASan and UBSan tests pass. |
| F8 capture and timing | Field telemetry skips passes. | F6 | Consecutive input and output captures identify both builds. Verify capture overhead, reserve held-out runs and publish timing models and tolerances. |
| F7 replay parity | A timing fit cannot establish firmware parity. | F6, F8 | Independent captures reproduce discrete decisions exactly and numeric outputs within the frozen bounds. Reject gaps and incomplete initial state. |
| F9 host-build rule | A future firmware could omit its host build. | F6 | Document the two named exceptions. Verification builds and smoke-tests each covered project and fails on an unknown directory. |

### Phase 3 issues · Firmware in the loop

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| L1 transmitter clock | Staleness, slew and timestamps read wall time. | T1 | The transmitter writes identical bytes for the same logical inputs at two speeds, including clock wrap. |
| L2 simulated serial transport | A file descriptor and an asynchronous reopen can escape sim time. | L1, M4, S1 | Pump due bytes before control. Reopen on a scheduled event. Test a stall, overflow, disconnect and zero physical opens. |
| L3 firmware inner loop | The host apps need scheduled ports. | S1, F7, F8, F9 | The virtual handset, sensors, radio and both apps complete warm-up. A pass spanning a block and measured radio-to-DShot timing meet the contract. |
| L4 pack and current model | Fixed voltage and guard scale miss load history. | L3 | Fit INA238 data. Compare scale histories, sensor modes, trips, disarm and recovery. Version the old scenario settings. |
| L5 production path | Navigation still uses `SimTransmitter`. | L1, L2, L3, T2 | S0 passes through `EspNowTransmitter` with echoed neutral, active substitution, real telemetry gating, wheel response and equal scores at two speeds. |
| L6 independent validation | A drivetrain refit can hide an upstream timing error. | L4, L5, held-out drives | Separate USB, received-stick and motor-command tests account for each delay and limit. Held-out motion and timing meet the frozen criteria. |
| L8 batched model parity | Batched mixers can drift at the stages they implement. | F7 | Host references agree with the NumPy and Warp mixers at matched sampling times before guard. Record the coverage of other batched implementations. |
| L11 Mk3 trainer | The Mk3 navigation profiles also need a replacement transmitter. | L2, S1 | Virtual trainer and handset pass command, delay, timeout, recovery and device-isolation tests for Mk3. |
| L9 integrated rate test | A plant-only timing run misses the player and controller workload. | G2, L4, L5, S3, S4, S5 | Publish R1–R3, the time breakdown and the cause of each miss. Open a fix for the measured bottleneck if needed. |
| L10 native core, conditional | L9 attributes a miss to the inner loop. | L9 measurements showing that cost | The native implementation preserves deadline order and passes smoke parity and R1–R3. Retire the redundant inner loop only after these checks. |
| L7 retire the old path | Both control paths still ship. | L6, L8, L9, L11, #255 | R1–R3 pass after any required fixes. A/A passes within each version and the separate migration comparison passes. Both profiles, fits and fixtures work after removal. |

### Phase 4 issues · Sparring link

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| S2 player link | A lagging client can lose events or deliver stale requests. | M1, S1 | The server grants one player, bounds writes, expires input and recovers the final event after a long stall. Retries commit once. |
| S3 human driver | Prescribed motion can push with unlimited force. | S2 | A file, script and normalized player trace drive the same dynamic Mk3. Exercise a push, pin and escape with bounded force. |
| S4 pacing and replay | Application order depends on live timing. | S2, S3 | World time advances through peer stalls. The resolved scenario round-trips. Replay matches through pauses, ties and expiry. Both spectator tests pass. |
| S5 `scripts/spar` | The processes need one profile and a clean shutdown. | M4, S4 | One command starts and stops a full scripted session, reports startup timeouts and closes logs after failure. |

### Phase 5 issues · First playable

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| C1 project and tooling | No Godot project or checks exist. | G1 | The project opens, `gdformat`, `gdlint` and the comment budget run in `scripts/lint`, and push CI runs GUT. |
| C2 network and domain | The client cannot read the link. | C1, S2 | Every real message round-trips semantically with Python. Test partial frames, cursor recovery, interpolation, latency and coverage. |
| C3 input | No controller reaches the sim. | C2, S3 | Gamepad, keyboard and scripted sources pass the same contract, including a held stick and reconnect. |
| C4 world, cameras and HUD | Nothing is drawn. | C2 | The graybox bout renders with three camera rigs. Test the axes, link state and placeholder notices. |
| C5 pathfinder session | Nobody has played. | C3, C4, S5, G2 | A 60 s bout meets the display target. A dated report covers frame times, latency, coverage and displayed response. |

### Phase 6 to 8 issues · Nightly, art, bouts

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| Q1 nightly integration | No test runs all three processes. | C3, C4, S5, #278 | The base Phase 6 tests run nightly on x86 and a failure opens an issue. |
| Q2 render smoke | Headless CI never renders a frame. | C4, S5, G2 | `scripts/spar --render-smoke` captures a frame and reports timing on pathfinder. |
| Q3 firmware faults | A generic stop test misses manual fallback. | Q1, L5 | The nightly proves active drive and checks the distinct radio, handset, navigation and callback faults. |
| A1 art pack contract | Art has no checked interface. | C4, Q1 | Validate graybox, reject a planted bad pack and add the test to the nightly. |
| A2 USD export | The client cannot load the local USD assets. | A1, G3 | A local pack for the test box, Mk2 and Mk3 passes the validator. |
| A3 lighting and effects | The scene lacks baked light and hit feedback. | A2 | A baked local pack and physical effects meet the display target without revealing scored events. |
| B0 rated store contract | The results store lacks a split for sparring and a record of judgments. | #278, #281 | Add the sparring split and private attempt journal. Synthetic pairs survive interruption, retries, exclusion, replacement and rescore. Reject field mixing. |
| B3 director and rehearsal | A session can fail between bouts or writes. | B0, C5, L5, S5 | Recover a dummy session after a disconnect and a partial write. Check blind prompts, latency, replacement, rescore and field exclusion. |
| B1 rated sessions | Blind comparisons need verified models and valid pairs. | B3, G4, L7, Q3, A1, #268, #274 | Check measurements, passing rated R1–R3 and seven green integrated nights. Store ten valid pairs with judgments and provenance. Field reports exclude them. |
| B2 viewing replay | A bout cannot be watched again. | C4, S4 | `SnapshotSource` plays the recorded bout stream without rerunning the simulation. |

## Not in this plan

- A web or mobile client or a second human driver. The client reaches the simulator over the
  tailnet only if gate G2 fails.
- Rendering camera images for the perception stack. The sim adapters still supply measurements.
- Running compiled firmware inside GPU training.
- Replacing the real-box verdict.
