# Sparring sim

**Goal.** A person sits at pathfinder with a controller and drives Mrs Buff Mk3 against the
autonomous Mr Stabs Mk2 in a rendered test box. The Mk2 side runs the production navigation
code and the real Mk2 and dongle firmware, compiled for x86. The driver feels what a policy
does before a field session and can rate two policies without knowing which one ran.

**Sparring** is the name of this mode. "Playback" already means SVO replay.

The plan changes three things:

1. **Firmware in the loop.** Every firmware builds for x86 and runs inside the simulator. The
   simulator feeds it sensor and radio data and reads its ESC output. The Python copy of the
   firmware mixer goes away.
2. **Three message categories.** Protobuf messages split into firmware, production and sim.
   Production code cannot use sim messages. The simulator cannot use production messages. The
   two meet only through firmware messages.
3. **A Godot client.** A Godot 4.7 desktop project renders the fight and reads the controller.
   It holds no physics and no game rules. The simulator stays the single source of truth.

A sim bout never replaces the real-box verdict in
[the nav plan](nav_scoring_and_rl_v2_plan.md#how-we-pick-the-winner).

[Architecture](#architecture) · [Message split](#message-categories) · [Firmware on x86](#firmware-on-x86) · [Rates](#rates-and-the-native-core) · [Godot client](#godot-client) · [Quality gates](#quality-gates) · [Issue drafts](#forgejo-issue-drafts)

## The plan in one minute

| Phase | What we do | What lets us move on |
|---|---|---|
| [0. Gates](#phase-0-gates) | Run four cheap checks that could change the design. | Each gate has a dated result and the decisions table is updated. |
| [1. Message split](#phase-1-split-the-messages) | Move protos into `firmware`, `production` and `sim` modules. Move sim adapters out of the production binary. | Lint fails on a forbidden import. The production binary holds no sim symbol. |
| [2. Firmware host build](#phase-2-build-the-firmware-for-x86) | Split Mk2 and dongle firmware into a portable app and hardware ports. Build both for x86. | The host build replays a field recording's inputs and reproduces its wheel commands. The robot passes its bench checks. |
| [3. Firmware in the loop](#phase-3-run-the-firmware-in-the-simulator) | The simulator runs both firmwares. The navigation code talks to them through `EspNowTransmitter`. | Same seed gives the same trace twice. The old `StepRequest` path is deleted. The rate gate has a result. |
| [4. Sim loop and link](#phase-4-one-sim-loop-and-the-sparring-link) | One sim loop with pluggable worlds, opponents and observers. A player link for the client. | A scripted Python client drives Mk3 through a full bout. A spectator cannot change the trace. |
| [5. First playable](#phase-5-first-playable) | Godot client with graybox art, controller input, cameras and HUD. Lint, format and unit tests. | A person plays a 60 s bout on pathfinder at the display's refresh rate. Push CI runs the Godot suite. |
| [6. Nightly](#phase-6-nightly-integration) | Run the simulator, the navigation binary and a headless Godot client together every night. | Seven nights green. A failure opens an issue. |
| [7. Art](#phase-7-art-from-usd_generation) | Export the test box and both robots from `usd_generation` as art packs. Bake lighting. | The client loads a local pack. The committed graybox pack still passes every test. |
| [8. Rated bouts](#phase-8-rated-bouts) | Run blind A/B pairs, record ratings, replay bouts. | Ten valid pairs for two policies sit in the results store, marked as sim bouts. |

Phases 1 to 3 align the simulator with the robot. Phases 4 to 8 build the game. The two tracks
share only Phase 1, so the first playable bout does not wait for the firmware. Rated bouts
(Phase 8) do wait, because a rating taken against the Python firmware copy says less about the
real robot.

### Where we stand on 30 December 2026

- **Built:** nothing. This plan is issue #283.
- **Measured:** the Python plant loop costs 122.7 µs per 1 ms physics step on megamind. The bare
  MuJoCo step costs 11.6 µs. See
  [the step cost measurement](../experiments/control/2026-12-30_sim_step_cost.md).
- **Read from documentation, never run:** Godot 4.7.2, GUT 9.7.1, gdtoolkit 4.8.0 and godobuf
  0.7.0. No Godot binary has run on any machine for this work.
- **Not checked:** pathfinder. `ssh` timed out on 30 December, so its GPU, display refresh rate
  and controller are unknown. Every frame-rate and latency target below is a placeholder until
  gate G2 runs.
- **Simulator today:** the opponent is an immovable mocap body (#268). Mk3 has no fitted drive
  model (#274). `LockstepWorld` models the motor guard as one `guard_scale` constant.
  `auto_battlebot/mujoco_sim/firmware.py` re-implements the firmware mixer in Python. The
  production binary links `SimTransmitter`, `SimRgbdCamera` and `SimConnection`, and the
  dashboard ships a generated `sim_pb.ts`.

## Decisions

| Decision | Choice | Why |
|---|---|---|
| Engine | Godot 4.7.2 desktop, Forward+ renderer | Players use machines with a GPU and a display. Web export supports only the Compatibility renderer. |
| Client language | Typed GDScript, warnings as errors | One toolchain. GUT and gdtoolkit cover tests, lint and format. No C# runtime or GDExtension build on the CI runner. |
| Physics | In the simulator only. Godot runs the `Dummy` 3D physics server | Two physics engines would disagree. A test fails if a scene contains a physics body. |
| Client authority | None. The client sends stick values and draws snapshots | The trace stays reproducible and a spectator cannot affect a bout. |
| Mk2 control path in sim | Production `EspNowTransmitter` to x86 dongle firmware to a modelled radio link to x86 Mk2 firmware | The code that runs in the box runs in the sim. |
| Firmware host interface | A C library per firmware with `create`, `step` and `destroy`. `step` takes and returns encoded sim messages | Python calls it through `ctypes` and a native core links it directly. The boundary is a proto, as the repo requires for language boundaries. |
| Sim language | Python outer loop. Native C++ inner loop only if the rate gate fails | Python meets the real-time and suite targets on paper. The measurement decides. |
| Message layout | Three buf modules under `proto/`, package names unchanged | MCAP schema names and generated import paths stay the same, so old recordings still read. |
| Protobuf in GDScript | godobuf 0.7.0, pending gate G1 | It supports proto3, `oneof` and imports. Its README lists packages as unsupported, so the gate decides. |
| Third-party Godot addons | Fetched by pinned version and sha256, ignored by git | Vendored GDScript would fall under this repo's comment budget and formatter. |
| Art | Graybox pack in git. Packs from `usd_generation` stay local | That repo holds licensed and NHRL-derived assets and this repo mirrors to GitHub. |
| Names | `tools/sparring/` (Godot), `auto_battlebot/sparring/` (Python), `scripts/spar` (launcher) | `tools/CLAUDE.md` puts standalone non-Python tools in `tools/<name>/`. |

## Architecture

### Processes

```
 navigation process (auto_battlebot_sim)           simulator process (Python)
+----------------------------------------+        +---------------------------------------------+
| production libraries                   |        | sim loop: world, opponents, observers, pacer |
|   filter, target, navigation           |        |                                             |
|   EspNowTransmitter --- USB frames ----+--[F]---+--> dongle firmware (x86 library)             |
|        ^------------- Telemetry -------+--[F]---+--- |    modelled ESP-NOW link                |
|                                        |        |    Mk2 firmware (x86 library)               |
| sim adapters (sim-only library)        |        |      ^ sensors, radio   | ESC pair          |
|   camera, measurement, clock, port ----+--[S]---+--> plant: MuJoCo, motor, battery, contact   |
+----------------------------------------+        |                                             |
                                                  |  player link server ----[S]----> Godot      |
                                                  +---------------------------------------------+

 [F] bytes are firmware messages (link.Command, link.Telemetry, link.LinkStats)
 [S] bytes are sim messages
```

The navigation process is a second executable, `auto_battlebot_sim`. It links the same
production libraries as `auto_battlebot` plus one sim-only adapter library. The production
executable links neither the adapters nor the sim messages.

**Control path.** `EspNowTransmitter` writes the same USB frames it writes to the real dongle.
A sim `PortOpener` carries those bytes to the dongle firmware running in the simulator. The
dongle firmware repeats the command every 4 ms and the Mk2 firmware receives it through a
modelled radio link with latency and loss. Telemetry returns the same way at 100 Hz.

**Perception path.** No firmware sits between a camera and the Jetson, so this path cannot go
through firmware messages. The sim adapters replace the camera, the keypoint model and the
clock, and they speak sim messages. This is the one place the simulator reaches production
libraries directly, and it exists only in `auto_battlebot_sim`.

**Lockstep.** The serial bytes and the frame requests share one ordered connection. The
simulator therefore sees a tick's command before the request for the next frame, with no
dependence on thread timing. The determinism test in Phase 3 checks it.

### Message categories

| Module | Path | Holds | May import |
|---|---|---|---|
| firmware | `proto/firmware/auto_battlebot/msg/link/` | `Command`, `Telemetry`, `Imu`, `MotorGuard`, `EspNowStatus`, `TunableSet`, `LinkStats` | nothing |
| production | `proto/production/auto_battlebot/msg/` | `telemetry`, `recording`, `diagnostics`, `topic`, `common`, `camera`, `status/`, `command/`, `calibration/` | production, firmware |
| sim | `proto/sim/auto_battlebot/msg/sim/` | `host.proto` (firmware host step), `world.proto` (adapter frames and serial bytes), `sparring.proto` (player link) | sim, firmware |

Today's import graph already fits. `link.proto` and `sim.proto` import nothing, and only
`telemetry.proto` imports `link.proto`. The Python simulator packages import only `sim_pb2`.
The split is a move plus enforcement.

Package names and inner paths do not change, so `auto_battlebot.msg.RobotTelemetry` keeps its
MCAP schema name and `from auto_battlebot.msg.link import link_pb2` still works.

Who may use what:

| Code | firmware | production | sim |
|---|---|---|---|
| Firmware target builds (`local`, `ota`) | yes | no | no |
| Firmware host library | yes | no | yes (`host.proto` only) |
| Production libraries and `auto_battlebot` | yes | yes | no |
| Dashboard (`web/`) | yes | yes | no |
| Sim adapter library and `auto_battlebot_sim` | yes | through the production libraries it links | yes |
| Simulator runtime packages (`kinematic_sim`, `mujoco_sim`, `sparring`, `rl` worlds) | yes | no | yes |
| Godot client | yes | no | yes |
| Offline tools (fits, scoring, reports) | yes | yes | no. They read sim result files |

Five checks enforce the table:

1. **Proto imports.** A lint step reads every `import` line and fails on one outside the
   "may import" column.
2. **C++ link closure.** CMake builds three message libraries. `auto_battlebot_lib` and
   `auto_battlebot` link firmware and production. A test runs `nm` on the release binary and
   fails on any `auto_battlebot::msg::sim` symbol.
3. **C++ factories.** Implementations register themselves in a registry. The sim adapters
   register from `auto_battlebot_sim`'s `main`. A production config that names a sim type fails
   at startup because the type does not exist in that binary.
4. **Python imports.** A lint step holds one table of package to allowed message modules and
   fails on any other import of `auto_battlebot.msg`.
5. **Generated code.** `scripts/gen_proto.sh` stops writing `sim_pb.ts` into `web/`. Firmware
   target environments list only firmware protos in `custom_nanopb_protos`.

### Firmware on x86

Each firmware splits into three parts:

| Part | Holds | Builds for |
|---|---|---|
| `app/` | The loop and every decision. No Arduino or ESP-IDF include, no file-scope state. One class with `loop_once()` | target and host |
| `ports/` | Abstract interfaces the app calls | target and host |
| `target/` | Chip drivers that implement the ports, and `main.cpp` as the composition root | target only |

Mk2 ports, from what `src/main.cpp` touches today:

| Port | Target implementation | Host implementation gets its data from |
|---|---|---|
| `Clock` | `micros()` | sim time |
| `RadioChannels` | CRSF receiver | a virtual handset: arm switch, autonomy switch, flip switch, sticks |
| `ImuSensor` | BNO055 | MuJoCo body state, at the chip's sample rate and units |
| `PackSensor` | INA238 | the plant's battery model |
| `UpDownSensor` | orientation sensor | body orientation |
| `EscPair` | DShot write, eRPM read | plant motor command in, wheel speed out |
| `PeerRadio` | ESP-NOW | the modelled radio link |
| `TuningStore` | NVS | values from the sim config |
| `StatusSink` | LED, diagnostics | captured for the trace |

The dongle needs `Clock`, `PeerRadio` and `UsbSerial`.

The host HAL lives in `firmware/shared/host_hal`. It implements each port from a
`HostStepInput` message and collects the outputs into a `HostStepOutput` message. Both are sim
messages. The library exports three functions and holds no global state, so one process can
run many robots.

**Loop timing.** The real Mk2 loop is slow and irregular. Disarmed, `loop_us` measured p50
6.95 ms, p99 11.34 ms and max 12.96 ms
([26 December gates](../experiments/protobuf/2026-12-26_gates_l1_f3_w1.md)). The simulator
schedules each `loop_once()` from a seeded timing model fitted to `loop_us` in armed field
recordings. Timeouts, the 10 ms guard period and the 100 Hz telemetry period then behave as
they do on the robot, because they read the port clock.

**What the host build leaves out.** Chip drivers, the WiFi dashboard, OTA, BLHeli passthrough
and crash reports stay target-only. Their bench checks in
[hardware_checks.md](hardware_checks.md) stay the only test of that code. The AM32 ESC
firmware is not ours and stays a fitted model (#274 and the test-box package).

**Mk3 has no MCU.** Its radio mixes straight into the ESCs. In sparring, the human's sticks go
through a model of the handset's mix and then the Mk3 drive model. When the production path
drives Mk3 through the handset trainer port, a virtual handset stands in. Both are sim-side
models with nothing to compile.

**Parity with the robot.** Three checks, weakest to strongest:

1. The existing `pio test -e native` unit tests keep passing on the portable modules.
2. A replay test feeds the host firmware the inputs a field recording holds (commands, IMU
   samples, pack voltage, eRPM) and compares the wheel commands and guard scale with what the
   robot's telemetry reported. A first run sets the tolerance. The report lists any input the
   recording lacks.
3. The robot runs the refactored firmware through its bench checks, and `loop_us` before and
   after is compared.

**Training.** GPU-batched training cannot call a compiled firmware library per environment.
The batched torch and Warp ports stay, and a parity test compares each against golden traces
from the host firmware. That test fails when firmware behaviour changes and a port does not.

**Every future firmware.** `firmware/CLAUDE.md` gains the rule that a firmware directory has a
host build from its first commit. The firmware verify suite builds and smoke-runs the host
library of every `firmware/*/platformio.ini` and fails on a directory without one. The Mk4
RP2350 firmware starts under this rule.

### Rates and the native core

| Requirement | Target | Python inner loop today, no firmware |
|---|---|---|
| R1 real-time sparring | A 20 ms tick at 1 ms physics, with both firmwares, computes in under 10 ms at p99 | 2.5 ms per tick |
| R2 smoke suite | 72 scenarios of 20 s finish in under 5 min on megamind's 16 CI cores | 178 core-seconds of plant time, about 11 s of wall time |
| R3 full suite | 288 scenarios of 20 s finish in under 30 min | 711 core-seconds of plant time, about 45 s of wall time |
| R4 training | No compiled firmware in the loop. Batched ports with parity tests | not applicable |

The time budgets in R1 to R3 are proposals. The right-hand column excludes the navigation
binary, opponents and sensing.

The firmware adds little. At a 7 ms loop the Mk2 firmware runs about three passes per tick and
the dongle five. Each pass is one `ctypes` call and a small message.

**Rate gate.** At the end of Phase 3, measure R1 to R3 on megamind with both firmwares in the
loop. If all three pass, the Python inner loop stays. If any fails, build the native core.

**Native core.** A C++ library owns everything that runs at physics rate: the MuJoCo model and
data, both firmware libraries, the sensor models, the radio link model and the pass scheduler.
Python calls it once per 20 ms tick and keeps scenarios, opponents, the sensing model, scoring
and the player link. The bare `mj_step` costs 11.6 µs per 1 ms step, so the core cannot run
faster than 86 times real time per core on this model. A parity test compares the core with
the Python inner loop on the smoke suite, and then the Python inner loop is deleted so one
implementation remains.

The inner loop sits behind one interface (`advance(tick inputs) -> tick outputs`) from Phase 3
on, so the core is a second implementation of it and no caller changes.

If training should run compiled firmware (R4), that needs the native core with many
environments per process. Its ceiling is about 4,300 decisions per second per core. This plan
does not assume it.

### Sim loop

Today `KinematicSimServer` and `RlEvalServer` each own a copy of the tick loop, `Opponent` is an
if-chain over behaviours, and the viewers are called inline. One loop replaces them:

| Piece | Job | Implementations |
|---|---|---|
| `SimWorld` | Advance one tick, report body states and events | config-driven world, `LockstepWorld` scenario world |
| `InnerLoop` | Run physics, firmware and sensors inside a tick | Python, later the native core |
| `OpponentDriver` | Produce the opponent's motion or command | registry keyed by config `type`: scripted behaviours, `PolicyOpponent`, `HumanDriver` |
| `TickObserver` | Watch each tick, never change it | OpenCV viewer, MuJoCo window, trace writer, player link broadcaster, bout recorder |
| `Pacer` | Decide when the next tick runs | free-run (lockstep suites), wall clock (sparring) |

`HumanDriver` takes a `CommandSource` (the player link, a recorded input file or a script) and
a `DriveModel` (the handset mix and the Mk3 plant). A new opponent or a new observer is a new
class and a registry line. The loop does not change.

Each of `SimWorld`, `OpponentDriver` and `TickObserver` has one shared contract test that every
implementation must pass.

### Sparring link

TCP with the framing the lockstep link already uses (a preamble line, then length-prefixed
messages). Messages live in `proto/sim/.../sparring.proto`.

| Message | Direction | Carries |
|---|---|---|
| `Hello` | client to server | protocol version, role (`PLAYER` or `SPECTATOR`) |
| `Welcome` | server to client | `ArenaSpec`, one `RobotSpec` per body, tick period, sim build id |
| `Snapshot` | server to client | tick, sim time, a 3D pose and joint angles per body, events (hit, pin, flip), `last_input_seq`, `BoutStatus` |
| `PlayerInput` | client to server | `seq`, linear, angular, switches |
| `BoutCommand` | client to server | start, pause, rematch, end |
| `BoutRating` | client to server | pair id, a 1 to 5 score |

Rules:

- The server never blocks on a client. A slow client loses snapshots and the sim keeps time.
- With no `PlayerInput` for the failsafe time, the server zeroes the Mk3 sticks and marks the
  bout invalid.
- The server stamps each input with the physics step at which it applied it. A recorded bout
  replays to the same trace.
- In wall-clock mode the pacer advances in 4 ms blocks and sends a snapshot per block, so a
  stick move waits at most 4 ms for physics. The navigation side still sees 50 Hz frames.
  4 ms is a starting value. The latency meter in Phase 5 sets the final one.
- A spectator's messages other than `Hello` are dropped. A test proves a connected spectator
  leaves the trace hash unchanged.

### Godot client

```
tools/sparring/
  project.godot        Forward+, Dummy physics server, GDScript warnings as errors
  .godot-version       engine version and sha256
  addons.lock          GUT and godobuf versions and sha256
  app/                 composition root: main.tscn and app.gd build and wire everything
  net/                 frame_codec, sim_link, message_mapper, generated/ (godobuf output)
  domain/              snapshot, snapshot_buffer, stick_shaper, bout_state, latency_meter, field_frame
  input/               stick_source (abstract), gamepad, keyboard, scripted, axis_map (Resource)
  world/               robot_view, arena_view, art_pack and robot_art (Resources)
  cameras/             camera_rig (abstract), driver seat, overhead, chase
  hud/                 bout clock, latency, link state, rating prompt
  effects/             sparks, impact sound, camera shake, driven by snapshot events
  art/graybox/         committed pack built from primitives at the real dimensions
  art/local/           packs from usd_generation, ignored by git
  tests/               unit/, integration/, fixtures/
```

Dependencies point one way. `domain/` uses no node and no scene tree, so GUT tests it without
a scene. Generated protobuf classes never leave `net/`. `message_mapper` turns them into
`domain/` types. The sim's Z-up metres become Godot's Y-up in one function in `field_frame`.

How the layers follow SOLID:

| Principle | In the client | In the simulator |
|---|---|---|
| Single responsibility | `net/` changes with the wire format, `domain/` with rules, `world/` with looks | world, driver, observer and pacer are separate classes |
| Open for extension | A new controller is a new `StickSource`. A new camera is a new `CameraRig`. A new robot or arena is an `ArtPack` resource. No existing file changes | A new opponent or observer registers by config `type` |
| Substitution | Every `StickSource` and every `CameraRig` passes one shared GUT contract test | Every `SimWorld` and `OpponentDriver` passes one shared pytest contract test |
| Small interfaces | Views read a `Snapshot`. The HUD reads `BoutState` and `LatencyMeter` and never sees the socket | Firmware ports hold only what the app calls |
| Dependency inversion | `app.gd` constructs and injects. Nothing reaches for a global | Factories build from config. The loop takes interfaces |

Godot practices the project follows:

- Scenes have no outside dependencies. A parent injects what a child needs. Signals go up and
  calls go down.
- No autoload holds state. `app.gd` owns the object graph.
- Data lives in `Resource` types (`ArtPack`, `RobotArt`, `AxisMap`), edited in the inspector.
- Every declaration is typed. `untyped_declaration`, `unsafe_property_access`,
  `unsafe_method_access`, `unsafe_cast` and `unsafe_call_argument` are errors.
- Files are `snake_case`, nodes and classes `PascalCase`, third-party code in `addons/`.
- `.godot/` is ignored and `*.import` files are committed, except under `art/local/`.
- Rendering interpolates between the two latest snapshots in `_process`. No game state
  advances in the client.

**Input.** `GamepadStickSource` reads any device Godot sees as a joystick, which includes an RC
transmitter in USB joystick mode. An `AxisMap` resource per device holds axes, inversion and
deadband. `StickShaper` applies the same expo and rates as the real handset model.

**Latency.** `PlayerInput.seq` returns in `Snapshot.last_input_seq`. `LatencyMeter` turns that
into a stick-to-snapshot time and adds the frame time. The HUD shows it, and the bout recorder
stores it with each rating.

## Phases

### Phase 0. Gates

| Gate | Question | Pass rule | If it fails |
|---|---|---|---|
| G1 | Does godobuf compile `sparring.proto` unmodified and round-trip with Python? | Golden bytes from Python decode in GDScript and re-encode to the same bytes, for every message | Write a repo-owned `protoc` plugin that emits GDScript, or flatten the package |
| G2 | Does pathfinder render the graybox scene at its display's refresh rate, and does Godot see the controller? | 99th percentile frame time under one refresh period, all axes mapped | Lower shadow and lighting settings in a quality preset. Pick another machine |
| G3 | May any `usd_generation` asset be committed here? | The user names the assets, or says none | Default stands: none |
| G4 | What are the Mk3 handset's expo, rates, failsafe time and radio latency? | Values come from the radio's model file or a measurement | Use placeholders, mark every rating taken with them |

G1 and G2 need a Godot binary to run. Neither has.

### Phase 1. Split the messages

1. Move the protos into the three modules and update `buf.yaml`, `scripts/gen_proto.sh`, the
   root CMake and `platformio.ini`. Generated Python and C++ paths stay the same.
2. Add the proto import lint and the Python import lint.
3. Replace the `if (config.type == ...)` chains with a registry that implementations join.
4. Move `SimConnection`, `SimTransmitter`, `SimRgbdCamera`, `SimKeypointModel`,
   `GroundTruthRobotFilter`, `FixedMaskModel` and `ManualClock` into a sim adapter library.
   Build `auto_battlebot_sim` from it. Point `scripts/run_simulation.sh` at the new binary.
5. Add the `nm` test and stop generating `sim_pb.ts`.

**Exit:** all five enforcement checks run in lint or verify, each has a test that proves it
fails on a planted violation, and the lockstep playback results on megamind do not change.

### Phase 2. Build the firmware for x86

1. Carve `MrStabsApp` out of `firmware/mr_stabs_mk2/src/main.cpp` one port at a time. Each PR
   moves one port, keeps the target build green and names its bench check.
2. Do the same for `firmware/espnow_dongle`.
3. Write `firmware/shared/host_hal` and the `host.proto` messages. Build a host library per
   firmware from the root CMake, with the nanopb version pinned in one place for both build
   systems.
4. Add the replay parity test and the armed `loop_us` timing fit.
5. Add the host-build rule to `firmware/CLAUDE.md` and the check that enforces it.

**Exit:** the replay parity test passes at its measured tolerance, the host libraries pass
under ASan and UBSan, and the user confirms the robot's bench checks on the refactored
firmware.

### Phase 3. Run the firmware in the simulator

1. Put the inner loop behind the `InnerLoop` interface and add the pass scheduler, the radio
   link model, the virtual handset and the sensor models.
2. Add the sim `PortOpener` so `EspNowTransmitter` talks to the x86 dongle.
3. Run the lockstep smoke suite on both paths. Compare within the A/A noise band from #255.
4. Delete `StepRequest`, `StepResponse`, `SimTransmitter` and the Python `FirmwareMixer` from
   the CPU sims. Replace the `guard_scale` constant with the firmware's own guard.
5. Add golden-trace parity tests for the batched training ports.
6. Run the rate gate. Open the native core issue only if it fails.

**Exit:** two runs with one seed give the same trace hash, the old path is gone, and a dated
experiment doc records R1 to R3.

### Phase 4. One sim loop and the sparring link

1. Introduce `SimWorld`, `OpponentDriver`, `TickObserver` and `Pacer` with contract tests. Move
   `KinematicSimServer` and `RlEvalServer` onto the one loop.
2. Add `sparring.proto`, the player link server and `HumanDriver`.
3. Add `scripts/spar`, which starts the simulator, `auto_battlebot_sim` and the client from one
   sparring profile in `config/simulation/`.

**Exit:** a scripted Python client plays a full bout, the failsafe test and the spectator test
pass, and the existing sim suites give the same results as before the refactor.

Until #268 lands, Mk3 is a mocap body that the human steers and Mk2 cannot push. Until #274
lands, Mk3 moves with a placeholder drive model. The HUD says so while either holds.

### Phase 5. First playable

1. Create the Godot project, the pinned engine install script and the addon fetch script.
2. Build `net/` and `domain/` test-first, then `input/`, `world/` with the graybox pack,
   `cameras/` and `hud/`.
3. Add the lint steps, the `godot` verify suite and the push CI group (see
   [quality gates](#quality-gates)).
4. Play on pathfinder. Record frame time and stick-to-snapshot latency in an experiment doc.

**Exit:** a person completes a 60 s bout on pathfinder at the display's refresh rate, and push
CI runs format, lint and unit tests for the client.

### Phase 6. Nightly integration

Add a `sparring-integration` group to the x86 nightly. It starts the simulator, the release
`auto_battlebot_sim` and a headless Godot client that plays a recorded input file.

| Test | Asserts |
|---|---|
| Handshake | `Welcome` matches the profile's arena and robot specs |
| Scripted bout | The client receives at least 99% of snapshots, in order, and the Godot log holds no error |
| Determinism | Two runs with one seed and one input file give the same trace hash |
| Failsafe | Killing the client zeroes the Mk3 sticks within the failsafe time and the simulator keeps ticking |
| Spectator | A connected spectator leaves the trace hash unchanged |
| Link loss | Dropping the modelled radio link stops Mk2 after the firmware's own timeout |
| Latency | Stick-to-snapshot p95 stays under a bound set from the first week of runs |
| Art contract | The graybox pack passes the pack validator |

A failed nightly opens an issue through the existing `report` job.

Headless Godot does not render, and the `ci` user on megamind has no display. `scripts/spar
--render-smoke` captures one frame and checks frame time on a machine with a display. It stays
a manual command until a runner has one.

**Exit:** seven consecutive green nights.

### Phase 7. Art from usd_generation

An **art pack** is a folder with a manifest (name, version, source file hashes, sha256 per
file), one GLB per robot part and arena piece, and a `.tres` `ArtPack` resource. The pack
validator checks that every body in `Welcome` has art, that origins and axes match the
`RobotSpec`, and that hashes match.

1. Write the pack contract and validator. Make the graybox pack the reference.
2. Export on the `usd_generation` side from USD to GLB: the test box from
   `handoff/reverse/scene.usd`, Mk2 with its chassis and wheels, and the 84k-triangle Mk3 with
   its separate weapon. That repo treats this checkout as read-only, so the exporter lives
   there and the pack is copied into `art/local/`.
3. Bake lighting in the editor with LightmapGI. Tube lights become emissive meshes, and light
   probes light the robots. Store the bake with the local pack.
4. Add weapon spin, sparks and impact sound from snapshot events.

**Exit:** the client loads a local pack chosen in the profile, and every test still runs
against the graybox pack alone.

### Phase 8. Rated bouts

1. Add a bout director that runs the nav plan's protocol: adjacent pairs of 60 s bouts, the
   same starts, random order, a 1 to 5 rating after each pair.
2. Score each bout with the shared scorer (#278) and write it through the results store (#281)
   under the field-bout convention, with a source column that keeps sim bouts out of the field
   verdict.
3. Add replay. A `SnapshotSource` reads a recorded bout in place of the live link.

**Exit:** ten valid pairs for two policies sit in the store with ratings, latency and sim
build id.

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
| Python sparring and sim loop | pytest, with the contract tests | existing `pytest` suite |
| Firmware host | Host build and host tests for every firmware | `firmware` suite, x86 push CI |
| Firmware sanitizers | Host libraries under ASan and UBSan | x86 nightly |
| Message boundaries | Proto import lint, Python import lint, `nm` test | `scripts/lint`, `gtest` suite |
| Integration | The Phase 6 table | x86 nightly |

`gdtoolkit` is a Python package and joins the dev dependencies. Godot is a pinned download
that `install/install_godot.sh` verifies by sha256. A machine without Godot skips the `godot`
suite with a printed reason. CI fails if the suite skips.

`scripts/verify --changed` maps `tools/sparring/**` and `proto/sim/**` to the `godot` suite,
and `docs/reference/tools/verify.md` records the mapping.

## Risks and open questions

| Risk or question | What we do |
|---|---|
| Refactoring flight firmware breaks the robot | One port per PR, a named bench check per PR, replay parity before any field use |
| x86 and ESP32 arithmetic differ (32-bit `long`, float contraction) | Host build uses fixed-width types and `-ffp-contract=off`. The replay test measures the gap |
| Armed loop timing differs from the disarmed measurement | Fit the timing model to `loop_us` in armed recordings in Phase 2 |
| godobuf cannot handle the package or `oneof` | Gate G1, with the plugin fallback |
| The sim feels wrong because Mk3 is unfitted and cannot be pushed | The HUD names the placeholder. Rated bouts wait for #268 and #274 |
| Sim latency exceeds the real radio's | Measure on pathfinder. Tune the pacer block and the snapshot buffer. Store latency with each rating |
| Does the perception path count as "production using sim messages"? | This plan says no, because only `auto_battlebot_sim` links the adapters. Confirm in review |
| Does "the sim cannot use production messages" cover offline tools? | This plan scopes it to simulator runtime packages. Fits and scoring read recordings and sim result files |
| Does `velocity_jig` need a host build? | The rule covers it. If it should be exempt, the check names it in a list |

## Forgejo issue drafts

One issue per row. Each becomes a branch with `scripts/forge branch new`.

### Phase 0 issues · Gates

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| G1 godobuf round trip | Nobody has shown that GDScript can read our protobuf messages. | Godot 4.7.2 | An experiment doc records golden-byte round trips for every `sparring.proto` message, or names the fallback |
| G2 pathfinder check | Pathfinder's frame rate and controller support are unknown. | pathfinder reachable | An experiment doc records GPU, refresh rate, frame-time percentiles and the axis map |
| G3 asset permission | The plan does not know which own-CAD assets may be public. | the user | The decisions table names the committed assets or says none |
| G4 Mk3 handset values | The sim has no source for the Mk3 handset's mix, failsafe and latency. | the radio | A reference doc lists each value with its source |

### Phase 1 issues · Message split

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| M1 three proto modules | All messages sit in one module, so nothing stops a wrong import. | none | Protos sit under `proto/{firmware,production,sim}`, generated paths are unchanged, `gen_proto.sh --check` passes |
| M2 proto and Python import lint | No check enforces which code may use which messages. | M1 | Both lint steps fail on a planted violation in a test |
| M3 implementation registry | Production factories name sim types in `if` chains. | none | Factories build from a registry and the production library names no sim type |
| M4 sim adapter library | The production binary links sim code and sim messages. | M1, M3 | `auto_battlebot_sim` exists, the `nm` test passes on `auto_battlebot`, lockstep playback results are unchanged |
| M5 dashboard without sim | The dashboard ships generated sim messages. | M1 | `web/` holds no `sim_pb.ts` and the web suite passes |

### Phase 2 issues · Firmware host build

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| F1 Mk2 ports | `main.cpp` mixes decisions with chip calls in 621 lines of file-scope state. | none | `MrStabsApp` includes no Arduino header, the target builds, and the user confirms each PR's bench check |
| F2 dongle ports | The dongle firmware cannot build off the chip. | none | The dongle app builds without Arduino headers and the link bench check passes |
| F3 host HAL and `host.proto` | No x86 implementation of the ports exists. | M1, F1, F2 | Each firmware builds a host library with `create`, `step` and `destroy`, tested under ASan and UBSan |
| F4 replay parity | Nothing shows the x86 firmware behaves like the robot. | F3 | The test reproduces a field recording's wheel commands at a tolerance recorded in an experiment doc |
| F5 loop timing model | The host firmware has no pass schedule. | F3 | A seeded model fitted to armed `loop_us` ships with its fit report |
| F6 host-build rule | A future firmware could skip the x86 build. | F3 | `firmware/CLAUDE.md` states the rule and the firmware suite fails on a firmware without a host build |

### Phase 3 issues · Firmware in the loop

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| L1 inner loop interface | Physics and firmware glue are spread through `MujocoPlant` and `ClosedLoopSim`. | F3 | One `InnerLoop` interface with the Python implementation, results unchanged |
| L2 link, handset and sensor models | The firmware has no radio, handset or sensors in sim. | L1, F5 | The firmware arms, receives commands and reports telemetry in a sim run |
| L3 production path through firmware | The navigation code reaches the sim through `SimTransmitter`. | L2, M4 | A lockstep run uses `EspNowTransmitter` end to end and the determinism test passes |
| L4 remove the old path | Two control paths and a Python firmware copy remain. | L3, #255 | `StepRequest`, `SimTransmitter` and `FirmwareMixer` are gone and the smoke suite sits inside the A/A band |
| L5 training port parity | Batched ports can drift from the firmware. | F3 | A parity test per port compares against host-firmware golden traces |
| L6 rate gate | Nobody knows whether Python meets R1 to R3 with firmware in the loop. | L3 | An experiment doc records R1 to R3 on megamind and the decision |
| L7 native core (only if L6 fails) | The Python inner loop misses a rate target. | L6 | The core passes the parity test on the smoke suite, meets the failed target, and the Python inner loop is deleted |

### Phase 4 issues · Sim loop and link

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| S1 one sim loop | Two servers copy the loop and opponents are an `if` chain. | none | Both servers run on one loop, contract tests pass, suite results unchanged |
| S2 player link | No client can join a sim run. | M1, S1 | A scripted Python client plays a bout. The failsafe and spectator tests pass |
| S3 human driver | No opponent takes commands from a person. | S2 | `HumanDriver` drives Mk3 from the link, a file or a script |
| S4 `scripts/spar` | Starting three processes by hand is error-prone. | S2 | One command starts and stops a sparring session from a profile |

### Phase 5 issues · First playable

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| C1 project and tooling | No Godot project, pinned engine or lint exists. | G1 | The project opens, `gdformat`, `gdlint` and the comment budget run in `scripts/lint`, the `godot` suite runs an empty GUT pass in push CI |
| C2 `net/` and `domain/` | The client cannot read the link. | C1, S2 | Unit tests cover the codec, mapper, snapshot buffer, stick shaper and latency meter |
| C3 input | No controller reaches the sim. | C2 | Gamepad, keyboard and scripted sources pass the shared contract test |
| C4 world, cameras, HUD | Nothing is drawn. | C2 | The graybox bout renders with three camera rigs and the HUD |
| C5 pathfinder session | Nobody has played. | C3, C4, S4, G2 | An experiment doc records a 60 s bout with frame time and latency |

### Phase 6 to 8 issues · Nightly, art, bouts

| Issue | Problem | Needs | Done when |
|---|---|---|---|
| Q1 nightly integration | Nothing tests the three processes together. | C2, S4 | The Phase 6 tests run nightly on x86 and a failure opens an issue |
| Q2 render smoke | Headless CI never renders a frame. | C4 | `scripts/spar --render-smoke` passes on pathfinder |
| A1 art pack contract | Art has no checked interface. | C4 | The validator passes on graybox and fails on a planted bad pack |
| A2 USD export | `usd_generation` assets are not in a format Godot imports. | A1, G3 | A local pack for the test box, Mk2 and Mk3 passes the validator |
| A3 lighting and effects | The scene has no baked light or hit feedback. | A2 | A baked local pack and event-driven effects run at the display's refresh rate |
| B1 bout director | Blind pairs need a person to run them by hand. | S4, #278, #281 | A session of ten pairs writes scores and ratings to the store as sim bouts |
| B2 replay | A bout cannot be watched again. | C4, B1 | The client replays a recorded bout from a file |

## Not in this plan

- A web or mobile client, network play between machines, or a second human driver.
- Rendering camera images for the perception stack. The sim adapters still supply measurements.
- Running compiled firmware inside GPU training.
- Replacing the real-box verdict.
