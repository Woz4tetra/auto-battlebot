# Mr Stabs Mk2: ExpressLRS received in software on the ESP32-S3

## Goal

Find out whether one ESP32-S3 can receive ExpressLRS (ELRS) with its own Wi-Fi radio and run the
robot at the same time. The answer picks the processor for Mrs Buff Mk4.

Mr Stabs Mk2 is the test bed. It will not fight at NHRL again.

### Mk4 decision rule

I decide when Mk4 stage 2 board layout starts (`docs/plans/mrs_buff_mk4_elrs_rp2350_plan.md`):

- **Every gate below has passed:** Mk4 uses an ESP32-S3 with the software receiver. The board has no
  header for a separate receiver.
- **Any gate has not passed:** Mk4 keeps the RP2350 and a real ELRS receiver. Work on Mk2 can
  continue, and Mk4 does not wait for it.

## Decisions

| Topic | Decision |
| --- | --- |
| Receiver | Port `villimikko/esp32-s3-elrs-receiver`, not ChiplessLRS |
| Builds | A new ELRS build, and today's firmware kept as the sysid build. Swap over USB |
| ELRS build | No ESP-NOW, no Wi-Fi dashboard, no wireless OTA |
| Sysid build | ESP-NOW commands and 100 Hz telemetry, with Crossfire for arm and failsafe. The Crossfire Nano stays plugged into H2 |
| Jetson commands | USB to the handset, then ELRS, gated by SA |
| Telemetry | ELRS replies at 1:16 from the first version |
| Safety in testing | ELRS failsafe, with my hand on the power switch. No Crossfire interlock |
| License | GPL-3.0 for the ELRS firmware |
| Venue test | None. Bench, range, and Wi-Fi interference tests are enough |
| Start | After PR #158 merges |

## How a Wi-Fi chip receives ELRS

A real ELRS receiver has a Semtech LoRa chip that hands finished packets to a microcontroller. Here
the ESP32-S3 does the Semtech chip's job:

1. Undocumented registers put the Wi-Fi radio in a debug mode that writes raw radio samples to SRAM.
2. Code filters the samples and decodes the LoRa symbols into an ELRS packet.
3. The same code follows the ELRS hop sequence and retunes the radio before each hop.
4. For telemetry, it plays LoRa chirps out through the Wi-Fi transmitter.

The radio does nothing else while this runs, which is why the ELRS build loses ESP-NOW and Wi-Fi.

## villimikko or ChiplessLRS

I read both sources at `villimikko/esp32-s3-elrs-receiver` `f4dd4d6` (v0.3.2) and
`HoarderSam/ChiplessLRS` `4bc68f3`. I have not built or run either one. The measurements are the
authors' own.

| | villimikko | ChiplessLRS |
| --- | --- | --- |
| ELRS version | 4.0 | 3.x only (`OTA_VERSION 3`) |
| Modes on the S3 | Ten, 50 Hz to F1000 | 250 Hz |
| Telemetry to the handset | Yes, off until enabled | None. I found no transmit code |
| Interrupts masked on the recording core | About 27 us per packet, plus up to about 4 ms per reply (every 64 ms at 1:16) | About 3.7 ms per packet, every 8 ms at 1:2 |
| Cores | FreeRTOS on both. Core 0 records and filters, core 1 decodes | FreeRTOS on core 0 only. Core 1 is a bare-metal decoder |
| Interrupt watchdog | On | Off |
| PSRAM | Must be off, or the reply code does not compile | Required. The hop follower allocates its buffers there |
| Failsafe | Servo outputs 0.4 s after the last packet (100 to 450 ms). Serial output goes silent | Servos move to presets 1 s after the last packet |
| Published packet rate | 245.5 of 246 packets/s for 10 hours at 250 Hz, bench | None for the S3 |
| Published range | 201 m outdoors at 25 mW, no loss, on v0.1.0. An indoor walk lost it at about 25 m through two block walls | None |
| License | GPL-3.0 | GPL-3.0 |

The 27 us and 4 ms figures are my arithmetic from the source: 424 samples at 16 MS/s, and 43 LoRa
symbols of 78.8 us plus up to 0.6 ms of waiting.

### Why villimikko

- **It leaves time for a control loop.** ChiplessLRS masks interrupts for about 46% of core 0 and
  gives core 1 to the decoder, which leaves no core that can run the motors on time. villimikko
  keeps an operating system on both cores.
- **It talks back.** Battery and attitude reach the handset. ChiplessLRS would need a transmitter
  written from scratch.
- **It matches current ELRS.** A new handset can stay on 4.x.
- **It has test data.** ChiplessLRS has no published S3 packet rate, range, or sensitivity.

### What ChiplessLRS does better

- **It never transmits.** villimikko's replies use undocumented test functions, and the author has
  not measured output power or unwanted emissions. Replies also add heat. The author's chip settled
  at 92 °C with a camera board and no heatsink, and at 64 °C with a small heatsink. The same
  receiver with `TXAUTO 0` is also listen-only, so I can turn this risk off without switching.
- **Its decoder has a core to itself.** Nothing I add can take time from it. With villimikko, my
  control loop competes with the decoder, and that is the main thing this plan tests.
- **It already works with ELRS 3.x.** That matters only if I end up with a 3.x handset.

### What applies to both

- They are days old. ChiplessLRS's first commit is dated 2026-12-22, and villimikko's v0.3.2 is
  dated 2026-12-24.
- They depend on undocumented registers, so an ESP-IDF update can break them.
- villimikko's README says it is not for vehicles or anything that can hurt someone, and that a
  Semtech receiver is better in every way. It has not been tried with real servos or a flight
  controller.

## What the ELRS build loses

| | Sysid build | ELRS build |
| --- | --- | --- |
| Robot data to the Jetson | About 24 kB/s over ESP-NOW | At most 78 bytes/s to the handset (15.6 replies/s of 5 bytes at 250 Hz, 1:16) |
| What fits | Everything in `msg::RobotTelemetry` | Battery and attitude, at most about 3 times a second each before link statistics take their share |
| Dashboard and tuning | Wi-Fi or USB | USB |
| Firmware update | Wi-Fi, ESP-NOW, or USB | USB, with the wedge plate off |

The Jetson still sees the drive commands: `OpenTxTransmitter` reads the channels back from the
handset. Recordings lose motor speed, currents, and loop timing. PSRAM has to stay off, so the robot
cannot buffer a match log there.

## Design

### Task layout

- **Core 0:** villimikko's record and filter loop. It halts the core between recordings instead of
  yielding, so nothing else that matters goes here.
- **Core 1:** the decoder at priority 5, then my control loop below it. The decoder preempts the
  loop. RMT and I2C interrupts are allocated from core 1.

Nobody has published how much of core 1 the decoder uses. Phase 3 measures it.

### Failsafe

- The receiver stamps each valid packet. The control loop reads the stamp and channels as one copy.
- No valid packet for 200 ms stops the motors. That sits above the gate's 100 ms gap limit and below
  its 300 ms cut limit.
- One packet with arm low disarms. Arming takes three packets in a row with arm high, because the
  decoder retries uncertain bits against a 14-bit CRC and a wrong packet can pass.
- The hardware watchdog resets the chip if the control loop hangs. Boot always starts disarmed.
- These rules go in a pure library with native GoogleTest coverage, like `lib/drive_gate`.

### Repo layout

- `firmware/mr_stabs_mk2_elrs/`: a new ESP-IDF project, with its own GPL-3.0 `LICENSE` and a
  `NOTICE` naming the upstream repos and commits.
- `firmware/mr_stabs_mk2/` stays as it is on PlatformIO. The new project uses its pure libraries
  (`drive_gate`, `motor_guard`, `pid`, `yaw_control`, `erpm_decode`) by path.
- The receiver is vendored at a pinned commit, with local changes in separate commits.

### Porting work

- **Toolchain.** villimikko tested on ESP-IDF 6.2 at `25fe69f9`. Today's build uses Arduino on
  `espressif32@6.13.0`. Arduino-ESP32 4.0.0 targets ESP-IDF 6.1.1, and I have not checked it against
  6.2. Try it as a component first. If it does not build, call ESP-IDF drivers directly.
- **DShot.** `lib/DShot` uses `driver/rmt.h`, which ESP-IDF 6.0 removed. It needs a rewrite on
  `driver/rmt_tx.h` and `driver/rmt_rx.h`, with bidirectional eRPM.
- **Memory.** The receiver's sample buffers start at `0x3fcb0000`, and its linker script rejects
  static data above that. Today's firmware ends at `0x3fca5500`, about 43 KB below, in the
  2026-12-05 build. Dropping Wi-Fi serving frees some, and the receiver's own data takes some.
- **Settings.** 32 KB instruction cache (16 KB cost the author about 7% of packets), 240 MHz, PSRAM
  off, power management off.

## Jetson commands through the handset

The Jetson writes `trainer <channel> <value>` over USB. Stock EdgeTX has no such command. It exists
in my fork (`benw/rover-passthrough`, `ff2b713a4`), so the handset has to run that build.

**Stale commands.** In the fork, `TRAINER_IN_VALID_TIMEOUT` in `radio/src/trainer.cpp` is 1 s, and
the mixer drops trainer inputs after it. If the Jetson dies with SA on, the robot can drive on the
last command for up to 1 s. The Mk4 plan's limit is about 100 ms. Shorten the constant, then test it
on the radio. The Jetson sends at up to 60 Hz, so 100 ms allows about 6 missed updates.

**Handset.** I am buying a new one. It needs:

- A built-in 2.4 GHz ELRS module that runs ELRS 4.x.
- A target in my EdgeTX fork. The fork has helper scripts for the TX16S and X9D+ 2019. `docker/build_firmware`
  also accepts `FLAVOR=boxer` for the RadioMaster Boxer, and I have not built that one.
- Switches for SA, SB, SF, and SH per `firmware/config/CHANNEL_CONVENTION.md`.

The Boxer is the first one to check, because villimikko tested with it.

**Profiles.** `config/transmitters/mr_stabs_mk2_opentx.toml` exists, and only
`mr_stabs_mk2_desktop.toml` uses it. The ELRS build needs ZED box profiles that extend it. The
EdgeTX model for Mk2 predates the channel convention and needs a rebuild.

## Phases

1. **Handset path.** Build the EdgeTX fork for the new handset, rebuild the Mk2 model, and shorten
   the trainer timeout. Done when the stale-trainer test in the Mk4 plan passes: ch0 and ch1 return
   to the sticks within about 100 ms, both when the app is killed and when the USB cable is pulled.
   The TX16S can run this test before the new handset arrives.
2. **Port the firmware, still on Crossfire.** Move the control loop, DShot, IMU, INA238, and motor
   guard to the new project, reading the Nano on H2. Done when the robot drives, eRPM reads back,
   and killing the Crossfire handset stops the motors. This separates porting bugs from radio bugs.
3. **Add the receiver.** Radio in, transmit off, motors disconnected. Fix the mode at 250 Hz
   (`TXRATE 27`). Record packets/s, longest gap, control loop period and jitter, free memory, chip
   temperature, and lock time after power-on. Done when it holds 95% of packets with the loop at
   100 Hz or better and under 5 ms of jitter.
4. **Turn on replies at 1:16.** Repeat the phase 3 measurements. Send real battery and attitude
   values. Done when the handset shows them and the phase 3 numbers hold.
5. **Drive on ELRS.** Robot on a stand first, then on the floor. Run the gate.
6. **Record the result** in `docs/experiments/firmware/` and apply the Mk4 decision rule.

If phase 3 or 4 misses its numbers, I keep optimizing on Mk2 until Mk4 layout starts. The options in
order are fewer control loop features, telemetry off, and a lower packet rate.

## Gate

Robot closed up, full control loop running, motors spinning, 250 Hz, 1:16, replies on. The handset
sends 234 packets/s in this mode, so 95% is 223 packets/s.

| Test | Pass |
| --- | --- |
| Endurance, 1 hour | At least 95% of packets, no gap over 100 ms |
| Handset switched off while driving | Motors cut within 300 ms, 20 of 20 tries |
| Chip temperature | Under 80 °C for the whole hour |
| Range: 30 m, clear view, 25 mW, robot upright and inverted | At least 95% of packets, no gap over 100 ms |
| Interference: handset 3 m away, two loaded Wi-Fi access points beside the robot | At least 95% of packets, no gap over 100 ms |

The robot counts packets and gaps itself and reports them over USB.

## Risks

1. **The first venue exposure is a Mk4 fight.** No gate runs at NHRL. ESP-NOW trouble there at peak
   hours is on record
   (`docs/experiments/firmware/espnow_link/nhrl_discord_survey_2026-10-21.md`), and two access
   points do not reproduce a full venue.
2. **Mk4 has no plug-in fallback.** Without a receiver header, a link problem at an event cannot be
   fixed by fitting a real receiver. Adding the header back costs one UART and four pins. It can be
   decided up to the day layout starts.
3. **Software is the only kill path in testing.** A hang that keeps the motors running leaves the
   power switch. Phase 5 starts on a stand for that reason.
4. **Emissions are unmeasured.** I carry the radio-rules risk while replies are on.
5. **Heat.** The author's worst case is above my 80 °C limit, and Mk2's chassis is closed.
6. **GPL-3.0 reaches Mk4.** If Mk4 uses this receiver, its firmware is GPL-3.0 too.

## Open questions

- Does Arduino-ESP32 4.0.0 build against ESP-IDF 6.2 at the receiver's commit?
- How much of core 1 does the decoder use at 250 Hz?
- How long does the link take to lock after a power cycle or brownout? The author reports 5 to 26 s
  after a reset on an early version, with the mode search on.
- Does the new handset have all four switches the channel map needs?

## Next steps

1. Merge PR #158.
2. Run the stale-trainer test on the TX16S, before and after shortening the timeout.
3. Pick the handset. Check its switches, and build the EdgeTX fork for it before buying.
4. Open the phase 2 issue and start with the ESP-IDF 6.2 build question.
