# ESP-NOW link (firmware)

`firmware/mr_stabs_mk2/src/espnow_link.cpp` receives drive frames and OTA updates on the WiFi task callbacks and the main loop.

## Shared state

- The diagnostics counters (`tx_ok`, `tx_fail`, `tx_errors`, `rx_rejected`, `rx_queue_full`) are `std::atomic<uint32_t>` with relaxed ordering. The WiFi task writes them and the diagnostics page only needs them roughly current.
- The allowed dongle list is read by `on_recv` on the WiFi task. Only `loop()` rewrites it, and only while disarmed.
- `allowed_count` drops to 0 before a rewrite and rises after it, so a frame racing a change is at worst refused once.

## Telemetry encode time

`send_telemetry()` encodes the frame with nanopb inside `loop()`, once every 10 ms
(`TELEMETRY_PERIOD_MS`), so the encode lengthens that loop pass. The budget for a worst-case frame
is a 500 us average, 5% of the telemetry period. Gate F2 in
`docs/experiments/protobuf/2026-12-26_gates_l1_f3_w1.md` has the measurement. Time the encode again
after adding fields to `link.Telemetry`.

## Lost reception

The dongle sends a ping at least every 10 ms, so a robot whose telemetry is acknowledged should also receive frames. `RxWatchdog` (`firmware/shared/espnow_protocol/src/rx_watchdog.h`) acts after 1 s without a frame and at least 20 acknowledged sends in that second. A dongle that is unplugged or out of range acknowledges nothing and never triggers it.

Each further second of silence takes the next step: restart ESP-NOW, restart Wi-Fi, reboot. An armed robot never reboots; it alternates the two restarts. A received frame starts the steps over. The diagnostics page counts them as "Receive restarts" (`rx_recoveries` in `/status`), and each prints an `espnow:` line on USB.

The app logs `robot sends telemetry but receives no commands` under `espnow_transmitter` / `link`, armed or not, when it sent commands for a whole health period (1 s) and the robot's `espnow_age_ms` is older than that period.

## Opening the USB port

`auto_battlebot/robot_link/esp32_serial.py` opens the ports: `open_dongle()` for `espnow_ota.py` and
`espnow_diag.py`, and `open_esp32_serial()` for the robot port in `usb_dashboard.py`.

- The ESP32-S3 USB-Serial/JTAG unit resets the chip when DTR goes low while RTS is high. Two resets within about 500 ms drop an Adafruit board into its TinyUF2 bootloader.
- Linux raises DTR and RTS together when the device node opens. pyserial 3.5 (`serialposix.Serial.open`) then applies its stored DTR state and RTS state with one ioctl each, DTR first. Both default to high.
- The helper sets `dtr = True` and `rts = True` before `open()`, so the lines never leave the kernel's high/high state. Setting either low before `open()` makes pyserial clear it after the kernel raised both.
- `usb_dashboard.py` opens the robot port the same way, with `exclusive=False`. That path has not been checked on hardware.
- Linux starts a newly attached port with echo on. Telemetry that arrives before the opener sets raw
  mode is echoed to the dongle, and an echoed frame header makes its `SerialFrameParser` hold up to
  261 bytes of what follows. `open_dongle()` and `EspNowTransmitter::finish_opening()` write
  `SERIAL_MAX_FRAME` (261) zero bytes on every open, which completes and rejects any partial frame.
  If the app cannot write them, it closes the port and tries again on the next cycle.
- `open()` on the dongle's port blocks for about 0.5 s while the chip resets. `BackgroundSerialPort`
  (`include/serial/background_serial_port.hpp`) runs every reopen and close on its own thread, for
  the dongle and for the EdgeTX handset, so the control loop keeps cycling. The transmitter reads as
  disconnected until the new port is ready, and commands from that time are dropped. Only the open at
  startup runs on the caller's thread.
- `SerialPort::open()` sets `O_CLOEXEC`, so `tegrastats` and other child processes do not hold the
  port. The kernel shuts the port down when the app closes it, and every open runs the full USB setup.
- `reset_dongle()` in `espnow_diag.py` is the one deliberate reset: DTR low, then RTS low, then both high again.
- The scripts import `auto_battlebot`, so they need the repo venv.

## OTA

- `ota_begin()` stamps `last_ota_frame_ms_` with the loop's `now_ms`, not `millis()`.
- `update()` compares against `now_ms`. A later `millis()` makes `now_ms - last_ota_frame_ms_` wrap and trips the silence abort at once.
- `scripts/espnow_ota.py` sends 240-byte chunks (`OTA_CHUNK_DATA`) with at most 16 in flight past the last acknowledged offset.
- The flasher waits 0.5 s for progress before it rewinds to the acknowledged offset. A flash block erase takes about 150 ms and stalls acknowledgements, so the timeout sits above it.
- When the robot drops a chunk, every chunk behind it in flight draws the same next offset. The flasher goes back once per offset within 0.1 s, so one drop does not rewind the window once per stale acknowledgement.

- `espnow_ota.py` has no rollback. If the new image installs but does not report running for 10 s with the dongle in range, the tool raises `OtaError` and the robot is recovered over USB with `scripts/upload`.

## Dongle build envs

`firmware/espnow_dongle/platformio.ini` has one env, `qtpy_nopsram`: the development dongle, an Adafruit QT Py ESP32-S3 with 8 MB flash and no PSRAM. The match dongle will be an ESP32-S3 with a u.FL antenna. Add an env with its board and nothing else changes.

## Link role and arbitration

- Link role: `espnow_link.h` holds no authority. `main.cpp` substitutes the drive command only after every CRSF gate passes, so ESP-NOW can never arm the robot or extend its armed window. SA (ch5) down is the pilot's "accept autonomous commands" position, and SA up forces the stick values on ch0/ch1. With substitution false the link is in shadow mode: commands are received and reported but never drive. The ZED Box sends over ESP-NOW alone, so the Jetson cannot drive in that mode.
- Nothing rate-limits the arbitrated output. A source switch, an ESP-NOW dropout, or an orientation flip steps the wheels in one tick.
- `pair()` adds a dongle to the paired list in NVS and works only disarmed, because the NVS write stalls both cores for a few ms. `fill_status()` leaves `enabled`, `substitution` and `driving` to the caller, which owns those flags. The receive counters are read from `loop()` context.
- An ESP-NOW firmware transfer owns the loop: motors stopped, no control, same as ArduinoOTA. It starts only disarmed, and arming aborts it inside `update()`. Tuning mode counts as armed for this check, so no transfer starts while the ESC pins belong to the bootloader link. Tuning mode also refuses a firmware upload for that reason.
