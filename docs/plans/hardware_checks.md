# Hardware checks

Changes to hardware-facing code that so far are verified only by unit tests, x86 builds, native firmware tests, pty fakes or replay.
Add a row when such a change lands; delete it once the check passes. Built 2026-11-19 from a sweep
of the 233 commits then on the branch. Behaviour changes inside commits titled "Test ..." or
"Type ..." were found by per-path diffs, so a small one could still be missing. The 2026-11-20
lock-down batches changed comments, names and docs only and added no rows.

Each row has a fixed number in the `#` column. A deleted row's number is not reused, and a new row
takes the next number after the highest one (84 next).

## Jetson and camera

| # | Change | Commit | Check (device, steps, pass) |
| --- | --- | --- | --- |
| 4 | Track existence is the only lost signal: tracks erased past `max_position_sigma_m` (1.0 m), zero velocity after `max_coast_s` (0.2 s), shared opponent coast | `0b75bb84` | Live ZED session with both robots: occlude each robot for 0.5 s and 2 s; it drops off the dashboard top-down after the sigma limit and reappears on the next detection, and the RL policy does not drive at a frozen spinning ghost |
| 5 | `PerformanceMonitor` in the control loop: per-link liveness, rolling checks, `/diagnostics/performance_monitor` | `a2ee8582` | ZED Box Mini 2026-12-06, `auto_battlebot_mr_stabs_mk2_fid_zed_box_2026-12-06_01-12-50.mcap`: every link read OK in the diagnostics tab. Dongle unplug passed: `espnow_link`, `imu_link` and `transmit_link` went red 0.41 s after the last packet and cleared on replug 27.2 s later, and `verify_mcap` puts the outage at the same 58.8 to 85.8 s. `phantom_track` ran with no warning. Failed: a 0.1 s RED on camera, perception and filter at 21.5 s (a `/command/reinit_field`, 575.71 ms runner tick) never reached the dashboard (#87), and `verify_mcap` grades that re-init RED instead of a note (#88). `viz-relay` stop passed (`..._2026-12-06_01-30-26.mcap`): stopped at 01:30:31.2 for 10 s, `relay_publish_link` went red at 01:30:32.3 (`max_age_s` 1) and cleared at 01:30:42.2. PR #108 fixed #87 and PR #98 fixed #88 (both merged 2026-12-06), and PR #90 split the monitor into one class per check. PR #98's `..._2026-12-06_03-39-34.mcap` grades three re-inits OK with no runner stall. Remaining: a new live recording on compute-2 with a camera stall under 0.5 s; the dashboard shows the RED and `verify_mcap` puts it at the same time (#108 criterion 3). Compare the 250 Hz loop's rate and latency with the previous build |
| 72 | `TrtEngine::load` checks CUDA init before `createInferRuntime`, so a dead GPU fails the load | `79af0305` (#92) | ZED Box Mini: start the app with CUDA init failing (`CUDA_VISIBLE_DEVICES=""` on the service, or a boot that hits error 801 before `wait_for_cuda`); the journal shows the TensorRT/CUDA error and no `status=11/SEGV` for `auto-battlebot.service` |
| 73 | Field init attempts run off the runner thread | `bd342921` (#98) | ZED Box Mini: request a re-init with the board out of view; back-to-back retries run and runner ticks hold about 60/s. Bring the board into view mid-retry; the next attempt locks |
| 74 | ZED X One H.264 recording moved into `CameraVideoRecorder` | `865bdcf6` (#107) | ZED Box Mini: toggling passed 2026-12-24 at `f367d812`: 9 MCAPs from slow and quick toggles, all `verify_mcap` OK (#145). Remaining: the MCAP has one `/camera/video` frame per captured frame and `video_frame_index` matches |
| 75 | GStreamer bus sync handler, non-blocking appsrc and BGRA caps tests (#74, #75, #76) | `0ed214b6` (#93) | ZED Box Mini, nvv4l2h264enc: remove `gst_bus_set_sync_handler`, then the `block=TRUE` wait loop, then the BGRA caps conversion, each in a scratch copy; the bus test, the stall test and `GstH264BackendTest/0` each fail within 10 s |
| 77 | A fitted field with a side under `min_field_side_m` (1.2 m) is rejected and the runner tries the next frame | `8d3c94a3` (#190) | ZED Box Mini facing the arena: init the field; it locks on a fit over 1.2 m on both sides. Then init on a small flat surface; the log gives the rejected size, the app stays uninitialized after 60 frames, and the init button starts another 60 |
| 78 | `/command/system_action` in protobuf | `fd7aea5c` (#158) | Reboot worked 2026-12-26 through the `sudo` fallback. ZED Box Mini: listen on the relay while the dashboard sends Reboot; the ack arrives before the box goes down. Send Power off; the box shuts down |
| 83 | `HealthLogger` samples `tegrastats`, power and disk off the runner thread | (#191) | ZED Box Mini: record 5 minutes with the field initialized. After the first 20 s, `/diagnostics/runner` tick periods over 20 ms show no 0.5 s spacing, and `/diagnostics/health` still has `tegrastats` values |

## Robot firmware and radio link

The Mk2 was flashed with `fd7aea5c` on 2026-12-26 and the dongle has run `3ea0fb39` since
2026-12-24. Both speak protocol 2. Each row lists what is still unchecked on the bench.

| # | Change | Commit | Check (device, steps, pass) |
| --- | --- | --- | --- |
| 6 | ESP-NOW: enabling with SA already on ramps from standstill | `b9acf394` | Wheels off the ground: SA on with a nonzero linear command; output ramps at `max_motor_rpm_per_s`, no jump. Repeat SA off and on |
| 8 | Mk2 `MotorGuard::update` split into six helpers | `e96d4512` | Bench, wheels off: wedge one wheel so it cannot turn, full throttle for 0.5 s; the stall flag sets on that side. Guard scale and HOT passed; thermal trip (70 °C modelled rise) unchecked |
| 10 | DShot: `dshot_bit_ns()`, derived `TICK_NS`, `build_packet` in `erpm_decode`, `Esc::deinit` | `c5cd01d5`, `e96d4512` | Arm, spin both ESCs low, read eRPM, disarm; no CRC errors, stop on deinit |
| 17 | Mk2 USB log drain, INA238 id check, CRSF encode helpers | `8d7a886a`, `c5cd01d5` | VBAT passed 2026-12-05 (16.77 V). USB log lines passed 2026-12-05: three boots, every line whole, boot `log_e()` lines through the ROM hook (one doubled, see row 45). CRSF frames decode on the radio |
| 18 | Mk2 WiFi manager renames | `8d7a886a` | Join and save a network from the AP page |

## Host tools and install

| # | Change | Commit | Check (device, steps, pass) |
| --- | --- | --- | --- |
| 20 | ESP32 USB ports opened through `open_esp32_serial()` (DTR and RTS high before open); `usb_dashboard.py` moved from DTR high, RTS low to both high | `08c92764` | USB half passed 2026-12-06: two connects read 109 s then 267 s uptime, reset reason still `POWERON`. Robot on USB: `usb_dashboard.py` connects without resetting the chip; `espnow_diag.py` and `espnow_ota.py` as before |
| 22 | `espnow_diag.py`, `otx_tool.py`, `espnow_ota.py` typed and renamed | `b75e5994`, `e96d4512` | OTA passed 2026-12-05: `scripts/ota` (PR #78) flashed `1a62adee` from the laptop through compute-2's dongle. Remaining: a dongle capture with `espnow_diag.py` completes |
| 79 | `pb_encode` time of a full Telemetry on the Mk2 (gate F2) | `fd7aea5c` (#158) | Time 10,000 frames with `esp_timer` on the ESP32-S3: under 100 us each. No firmware measures it yet |
| 80 | App names an out-of-date ESP-NOW peer | `fd7aea5c` (#158) | New app with the old robot firmware, then with the old dongle firmware: `/diagnostics/espnow_transmitter` `link` turns ERROR within 1 s and names that side; the robot does not drive |
| 81 | Mk2 restarts its own radio when it stops hearing the dongle (`RxWatchdog`); the app warns that the robot receives no commands | `9ad48476` (#175) | Passed 2026-12-26 on `fd7aea5c`, disarmed, with the dongle muted while its radio still acked (#155): after 1.5 s and 2.5 s the robot stayed up and answered 20 of 20 probes; after 4 s it rebooted itself and reconnected 9.1 s after the mute ended. 17 stalled OTA transfers did not bring the original fault back. Remaining, wheels off the ground: mute the dongle for 4 s and read "Receive restarts" on the robot's Wi-Fi page, which goes up; repeat while armed, and the robot recovers with no reboot; the app logs `robot sends telemetry but receives no commands`. Arm, SA on: the wheels follow ESP-NOW commands and stop after SA off |

## Needs a real run, no hardware

| # | Change | Commit | Check |
| --- | --- | --- | --- |
| 82 | SVO playback decodes up to the start frame after a seek; the sphinx clip now fits a 2.32 x 2.08 m field | `93d15b71` (#189) | compute-1, about 75 min: `playback baseline` re-records the real-time bounds in `baselines.json`, which still hold the 1.10 x 0.76 m sphinx field |

## Ledger rows that need a device

Workarounds from `docs/plans/workaround_ledger.md` whose last check needs hardware, added 2026-11-20 as each batch landed. "existing" in the Commit column means the code was unchanged and only the device check remains. Delete a row once the check passes.

| # | Change | Commit | Check (device, steps, pass) |
| --- | --- | --- | --- |
| 27 | ZED X One lens model left as pinhole (`zed_one_rgb_camera.hpp:24`) | existing | ZED X One: once `CameraCalibration` supports the rational plus thin-prism model, record raw frames and compare |
| 29 | Dongle upload options (`use_1200bps_touch=no`, `wait_for_upload_port=no`, `before_reset=usb_reset`) | existing | QT Py S3 dongle: upload with default options stalls; with the pinned options it flashes and boots |
| 30 | Dongle USB TX FIFO reset decision `usb_tx_action` | `c9f36551` | Dongle + host: stop reading the port for 5 s, resume; then replug USB. Telemetry resumes within 1 s both times, no dongle reboot |
| 31 | Dongle diag web page Space keydown/keyup and visibilitychange stop | existing | Dongle diag page in a browser: holding Space drives, releasing stops; switching tabs while held stops the robot |
| 34 | **Mk2 `main.cpp` loop gating moved into `lib/drive_gate`** (loop mode, trip clear, OTA and erase gating, ESP-NOW arm input, SA substitution, flip and tail-first signs, guarded mix) | `32312698` | **Bench, wheels off the ground, before any drive.** Disarmed: no output. Armed, flip MIDDLE: forward stick drives forward, steer turns the right way. Flip UP: inverted drive. Flip DOWN: auto-steer follows the sensed side. Radio off while armed: outputs stop. SA with fresh ESP-NOW passed 2026-12-26 on `3ea0fb39`: the wheels followed ESP-NOW commands with SA on and stopped after SA off |
| 36 | `scripts/coredump` reads offset and size from `partitions.csv` | `32312698` | Read half passed 2026-12-06: the script read 0x310000/0x10000 from `partitions.csv` (65,536 bytes); the decode refused the stored `tiT` dump, ELF `98a3444070e44739`, which no build on the laptop matches. Mk2 after a crash: `scripts/coredump /dev/mr_stabs` reads 0x310000/0x10000 and prints a backtrace; after PR #86, the panic output over USB arrives whole |
| 38 | ESP-NOW channel-change peer re-add and 6M rate; `is_dongle` during pair rewrite | existing | 2026-12-05: 17 pair and unpair ops while streaming (about 700 dongle frames each) rejected none, but `rx_rejected` reached 3 from the dongle's MAC over the session; a later session showed 1 from that MAC after 25 min uptime, and 0 in 4 min after a fresh power-on. `publish_allowed()` zeroes `allowed_count` before the rewrite. Mk2 + dongle: change channel, packets keep flowing at rate; find what rejected those frames |
| 39 | `disableLoopWDT()` during OTA, `delay(10)` at ESC wake | existing | Mk2: ArduinoOTA upload completes without a watchdog reset; power on, no ESC glitch at startup |
| 42 | BNO055 gyro unwrap resets on reconnect | existing | Mk2: spin at about 200 dps, drop the sensor power or SDA so it reconnects, hold still; first yaw_rate under 5 dps, no `gyro_disagree` jump |
| 45 | USB bridge ROM log hook `ets_install_putc2` routes `log_e()` through `usb_framing::push_log_char` | `17056e2c` | Failed 2026-12-05: with `/events` streaming, every `log_e()` line arrived twice, once whole and once unframed through the ROM `putc1` console writer, and frames split (#85). PR #86 clears `putc1`; the same change on `57a088dc` passed (200 of 200 lines once, 0 damaged frames over 1.33 MB). PR #86 merged 2026-12-06 (`93f9ab90`). Re-run on a `main` build with the test-only route: 10 bursts of 20 `log_e()` lines while `/events` streams, each line once, 0 damaged frames |
| 47 | Dashboard silence watchdog and handshake timeout (`connection.ts`) | `53b977f2` | iPad Safari on the dashboard: kill and restart the app; the page reconnects without a refresh and the handshake never sticks |

## Won't do

No access to this hardware as of 2026-12-03. Move a row back when the hardware is available.

### INA238 and BNO055 on the Mk2 PCB

Both are soldered to the board, so the INA238 cannot be removed and the BNO055 SDA line cannot be pulled.

| # | Change | Commit | Check (device, steps, pass) |
| --- | --- | --- | --- |
| 40 | VBAT `ina238_sampler`, I2C scan watchdog hook (`lib/i2c_scan`) | `32312698` | VBAT with the INA238 fitted and the scan passed 2026-12-05. Never run: Mk2: VBAT reads NaN with the INA238 removed |
| 41 | **BNO055 samples read as two error-checked 12-byte register reads (`lib/bno055_decode`)** instead of four `getEvent` calls that zero-filled on a failed read | `fbd2dffc` | Never run: yaw_rate, up/down and heading_rate match the old firmware within noise while spinning the board by hand; with SDA pulled, `lost_count` increments and `last_error` shows the I2C status, then recovers. If it passes, the per-sample CHIP_ID read can go |

### Dongle with a NeoPixel

| # | Change | Commit | Check (device, steps, pass) |
| --- | --- | --- | --- |
| 15 | Dongle ack-rate LED at 90%, silence LED rename | `f05de2d1`, `e96d4512`, `8d625706` | Dongle with a NeoPixel and robot: LED red after 500 ms robot silence, degraded colour under 90% ack |

### EdgeTX radio with the Mk3 receiver

| # | Change | Commit | Check (device, steps, pass) |
| --- | --- | --- | --- |
| 49 | OpenTX transmitter device lookup and trainer check renamed; optional init button | `fb013c44`, `61a04cb1` | OpenTX radio on USB: found, trainer follows SA, 500 ms stall trips when the cable is pulled |
| 50 | CRSF parser resyncs one byte after a CRC failure; attitude read as pitch, roll, yaw; `crsf_telemetry_link` judged while SA is on | uncommitted (2026-11-21) | EdgeTX radio on USB with the Mk3 receiver bound, `mrs_buff_mk3_zed_box`: SA on gives `link_statistics` in `/diagnostics/opentx_transmitter` and `crsf_telemetry_link` OK. If it goes red, that reproduces the August loss (`docs/experiments/firmware/2026-11-21_crsf_telemetry_loss.md`). Tilt the robot nose up: `attitude` pitch goes positive, roll stays near 0 |
| 51 | OpenTX stall handling closes and reopens the port | existing | OpenTX radio on USB: stop the channel stream, write `channels on\r\n` to the open port. If frames resume, replace the reopen with a re-prime write; otherwise keep it |

### Velocity jig

| # | Change | Commit | Check (device, steps, pass) |
| --- | --- | --- | --- |
| 52 | Velocity jig `g_encCount` atomic | `8d625706` | Jig run: encoder count tracks wheel turns |
| 53 | Velocity jig `console.py` IMU scale 0.140 dps and 0.000488 g per LSB | `86c44dab` | Jig `console` STREAM: about 0 dps at rest, 1 g vertical, a 90° turn reads 90° |
| 54 | Velocity jig tools renamed fields, `math.isnan` | `a44ad268`, `1ce9d72d`, `4906aa77`, `b58ed3a6` | Jig and OpenTX radio: short `--waveform` with Ctrl-C; trainer commands sent, channels zero on exit, CSV columns intact |
| 55 | Jig drive reads radio channel B negated (`velocity_jig_drive.py` `--no-read-invert-b`) | `8abc1574` | Radio, robot OFF: `velocity_jig_drive.py --check-radio`; channel B reads negated and straight runs stay straight. Root-cause fix: clear servo-reverse in the radio model |
| 56 | Jig `confirm_stopped` prompt order and `stop_recording` with the cable out | `8abc1574` | Jig + USB: press Enter before replugging, step does not hang to 300 s; plug USB in mid-recording, last log row is complete |
| 57 | Jig `reopen_after_replug` follows the serial number and waits `CDC_ENDPOINT_SETTLE_S` | `8abc1574` | Jig: replug so it enumerates as ttyACM1, reopen follows it; with `CDC_ENDPOINT_SETTLE_S=0` the open still succeeds before the sleep can go |
| 58 | Jig prompt stdin drain | `8abc1574` | Real terminal: double-tap Enter at a jig prompt; the second Enter does not answer the next prompt |
| 59 | Velocity jig diagnostics idle `delay(2)` (USB is serviced from an IRQ every 1 ms, so the reason looks wrong) | existing | Jig: build with the delay removed; diagnostics exits within 100 ms of a serial byte and the console never stalls over 5 minutes |
| 60 | Velocity jig `dbgWaitForHost` loop | existing | Jig debug build: with a hanging init after `dbgWaitForHost(8000)`, the CDC port enumerates with the loop and not without it; if it enumerates either way, delete the loop |

### ZED 2i

| # | Change | Commit | Check (device, steps, pass) |
| --- | --- | --- | --- |
| 61 | SVO recorder refuses to start with the camera closed; `unused_svo_path` | `c07d29bb`, `f3b1ded5` | ZED: toggle SVO recording, trigger a size roll, reopen the camera; files created with `_partNN` on collision |
| 62 | SVO recorder rollover | existing | ZED: record past the rollover size; a new SVO starts and both files play back |
| 63 | `ZedDevice` open hard timeout leaks a wedged open | existing | ZED with a wedged SDK open: open returns Leaked at the hard timeout and shutdown does not hang |
| 64 | `ZedDevice` is injected and virtual; `ZedRgbdCamera` skips close when `initialize()` abandoned a stuck capture thread (`capture_join_timeout_s`, default 10) | `bf0e3333` | ZED 2i: open, stream, record an SVO, close, reopen; frame rate and SVO files as before |

### JetPack 7 Jetson

| # | Change | Commit | Check (device, steps, pass) |
| --- | --- | --- | --- |
| 65 | `FileStreamReader::read` no longer syncs the stream per chunk; `~TrtEngine` has no stream sync | `ca60b054` | JetPack 7 Jetson (TensorRT 10.7 or newer; the ZED Box and compute-1 run 10.3, which compiles the V1 reader without this sync): load the production engines (`TrtEngine::load`) and replay one recording; detections match the previous build |
| 66 | FFmpeg on JetPack 7 lacks libx264, so `h264_backend` keeps x264enc | existing | Jetson JP7: `ffmpeg -encoders | grep libx264`. If present, drop the x264enc backend |
| 67 | Install scripts split into tested functions (`install_opencv.sh`, `install_python_environment.sh`, `install_pytorch_jetson.sh`, `check_jetson_orin.sh`, `install_jetson_stability.sh`) | `54946b33` | Jetson JP7: run `scripts/install_jetson.sh` end to end; it finishes, `import cv2, tensorrt, torch` works in the venv, and `cgroup_disable=memory` is added only on the 5.15 kernel |

### Spare box

| # | Change | Commit | Check (device, steps, pass) |
| --- | --- | --- | --- |
| 69 | `install_udev_rules.sh`, `install_dashboard_network.sh`, `rename_legacy_services.sh` split into functions | `0de5a7dd`, `62705c08`, `c141a688` | Jetson or spare box: symlinks `/dev/mr_stabs`, `/dev/espnow_dongle` appear; nmcli and nftables install; legacy units rename with states kept |
