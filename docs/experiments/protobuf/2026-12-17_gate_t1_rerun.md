# Gate T1 rerun on current main

Recorded 2026-12-17 on branch `benw/37-protobuf-gate-t1` after merging `origin/main` at `db0e7c11` (merge `7c55e0b8`). It reruns the checks from `2026-11-29_gate_t1.md` against a tree 260 commits newer and fills the rows that run left open. The compute-2 column was run on 2026-12-21 at `19793e61`, the branch after merging `main` at `8b64fe94`, deployed with `scripts/deploy_to_jetson.sh`. Toolchain unchanged: protobuf 36.2 C++, Python protobuf 7.36.2, protobuf-es 2.17.0, nanopb 0.4.93.

## Results

| Check | pathfinder (x86, Ubuntu 24.04, Python 3.12) | compute-1 (JetPack 6.2.1, L4T R36.4.4, Python 3.10.12) | compute-2, ZED Box Mini (JetPack 6.2.1, L4T R36.4.4, Python 3.10.12) |
| --- | --- | --- | --- |
| Release build with hello in `auto_battlebot_lib` | pass | pass, 421 s at `-j4` | pass, `BUILD_WITH_ZED` ON |
| C++ round trip (`*Hello*` gtest) | 2 of 2 | not run (release build only) | 2 of 2, 520 s incremental debug build and run |
| Full gtest suite with hello linked | 1093 pass, 4 skip | not run | not run |
| Python round trip | 2 of 2 | 2 of 2, in the repo venv | 2 of 2, in the repo venv |
| TS round trip (vitest) | 2 of 2 | 2 of 2, after `npm ci` | 2 of 2, after `npm ci` |
| nanopb native env round trip | 213 of 213 native cases, `test_hello_proto` included | `test_hello_proto` 2 of 2 | `test_hello_proto` 2 of 2 |
| Playback replay to end of SVO | `2026-04-19T17-01-18`, rc 0, 188 s | `MassD_2026-08-29/2026-08-29T11-17-26.svo2`, rc 0, 136 s, aarch64 engines | same SVO, rc 0, 264 s, aarch64 engines; 129 s of it was the ZED SDK's first-run `neural_depth_light_5` optimization |
| Live run of the installed service | not run | not run | ZED X One GS at 1920x1200 60 fps, both TensorRT models loaded, field locked, no errors in 173 journal lines |

`ldd` on all three boxes: `auto_battlebot`, `remote_protocol_dump`, and `verify_mcap` each resolve one `/opt/protobuf-36.2/lib/libprotobuf.so.36.2.0`. `auto_battlebot_test` resolves the same one on pathfinder. `viz_relay` loads no libprotobuf on any of them.

On compute-2 the installed copies, `~/.local/bin/auto_battlebot` and `~/.local/lib/libauto_battlebot.so`, carry RUNPATH `$ORIGIN/../lib:$ORIGIN/../lib64:/opt/protobuf-36.2/lib`, and `ldd` resolves the same libprotobuf. The running service maps one `libprotobuf.so.36.2.0` next to `/usr/local/zed/lib/libsl_zed.so`.

`docker build -f docker/playback.Dockerfile -t auto-battlebot-playback:t1-37 .` on megamind built the image with the `install_protobuf.sh` layer in 994 s from this tree. The `latest` tag was left alone.

## ESP-NOW dongle

QT Py ESP32-S3, MAC `68:ee:8f:4b:53:50`, on pathfinder's USB, run on 2026-12-21 at `8ba86a33`. `pio test -e qtpy_hello` passed 3 of 3 in 16 s. Over 10,000 frames of the 55-byte message at 240 MHz, encode averaged 32.92 us (worst 40 us) and decode 36.15 us (worst 43 us), within 1 us of the 2026-11-29 run. The board stayed on USB after the run. The flash was backed up first to `~/Documents/espnow-dongle-backups/68ee8f4b5350_2026-12-21.bin` (8 MB, sha256 `1a25e47810b03bc7304bd2e6f671289794074d9c797362d0f2f69bb935929f44`), and `qtpy_nopsram` from this tree was flashed back after the test.

## Findings

- nanopb's generator runs under the Python of whichever `pio` starts it. `~/.platformio/penv` on pathfinder has no pip, protobuf, or `grpc_tools`, so `~/.platformio/penv/bin/pio test -e native` fails with `No module named 'google'`. The repo venv's `venv/bin/pio` has both and passes. `scripts/verify` picks `pio` from `PATH` first, so it passes inside the activated venv.

## Not checked

- handheld-autonomy (JetPack 7.2, Python 3.12): out of scope for T1. JetPack 7 has no protobuf build, Python 3.12 Jetson venv install, or replay on record.
- megamind (x86, Ubuntu 22.04): covered by the nightly once this merges; not rerun by hand.
