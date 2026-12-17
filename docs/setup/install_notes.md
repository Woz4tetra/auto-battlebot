# Install notes

Facts behind the choices in `install/*.sh` and `CMakeLists.txt`.

## Install script contract

`install/fail_loudly.sh` is sourced first from every install entry point. A failing command then prints its file, line, and text before the script exits, instead of `set -e` dropping back to the prompt in silence.

- `-E` carries the ERR trap into functions, sourced files, and command substitutions.
- The ERR trap only records the location. The EXIT trap prints it, since EXIT fires on every exit path.
- Install functions must not set their own traps or change shell options for the caller. `scripts/lint` rejects both in its "install scripts" step (`scripts/check_install_option_leaks.sh`). Helpers may repeat `set -e`. `install/install_opencv.sh` is exempt because its function body is a subshell.

## OpenCV

`install/install_opencv.sh` builds OpenCV from source into `/usr/local`, with resume support. Every platform gets 4.14.0.

- `cv::aruco` moved from the contrib module `opencv_aruco` into core `opencv_objdetect` at 4.7, and the API changed with it. `FiducialFieldFilter` needs 4.7 or newer everywhere, or it needs version guards it would never shed. apt ships 4.5.4 on jammy and 4.6.0 on noble, both on the wrong side of that break.
- 4.14.0 rather than the 4.10.0 that JetPack 6 produced: OpenCV only gained CUDA 13 support in opencv#27636, merged after the 4.12.0 release, and JetPack 7 is CUDA 13.2.
- `opencv_contrib` is fetched only for CUDA builds. Nothing here compiles against a contrib module, but `cudev` and the `cuda*` modules live there and `WITH_CUDA=ON` fails configure without them.
- On JetPack 6 (L4T R36) the venv imports this build's `cv2`, with CUDA and GStreamer.
  `install_python_environment` uninstalls the `opencv-python` wheel after the project install and
  writes `jetson_system_opencv.pth` pointing at `/usr/local/lib/python3.10/dist-packages`, then
  fails unless the venv's `cv2` loads from there with CUDA and GStreamer and `PYTHONPATH` unset.
  The bindings compile against the system numpy 1.21, which the venv's pinned numpy 1.26 can
  load. JetPack 7 keeps the wheel: its venv runs numpy 2.4, which cannot load bindings built
  against the system numpy 1.26.
- The apt runtime libraries stay installed, because other packages link them and removing `libopencv-dev` cascades. CMake searches `/usr/local` first, and `CMakeLists.txt` asserts the version floor (`find_package(OpenCV 4.10 ...)`), so the source build wins without uninstalling anything.
- If configure fails after an install, `build/CMakeCache.txt` still pins the old `OpenCV_DIR`. Run `./scripts/clean_build.sh`.
- A CUDA build exports the imported target `opencv_cudaarithm`. A CPU-only build of the same version does not. The installer uses it as the CUDA marker.
- The installer skips only when the installed version is new enough. Testing `pkg-config --exists opencv4` alone is true on any machine that ever had apt OpenCV, which is every desktop, and JetPack's 4.8.0 would pre-empt the Jetson build.
- Version alone is not enough on JetPack 7. It ships an OpenCV newer than the pinned version that passes this check and the `find_package(OpenCV)` floor but has no CUDA modules, so the source build would be skipped and the CUDA loss would surface only at runtime. When CUDA is requested, the installer requires the CUDA modules too.

## Foxglove SDK

The upstream zip contains a top-level `foxglove/` directory, so `install/install_foxglove_sdk.sh` extracts it directly into `third_party/`.

## MCAP CLI

Ubuntu's `~/.profile` only adds `~/.local/bin` to `PATH` when the directory exists at login. On a fresh flash the directory `install/install_mcap_cli.sh` just created is not on `PATH` until the next login, so the script prints a note.

## Node

`install/install_node.sh` installs Node.js 22 from NodeSource for building the web dashboard (`scripts/build_web.sh`). Ubuntu 24.04's apt ships Node 18, and current Vite needs 20.19 or newer. NodeSource publishes amd64 and arm64, so the dev boxes and the Jetson build the page the same way. A node already on `PATH` at 20.19 or newer (nvm, say) is left alone.

## LLVM toolchain

`install/install_llvm_toolchain.sh` installs the pinned clang-format, clang-tidy, and clangd. The unversioned distro packages track whichever LLVM the release ships (14 on Ubuntu 22.04 and JetPack 6, 18 on Ubuntu 24.04), and those versions disagree about formatting: clang-format 14 writes `override{}`, 18 writes `override {}`. An unpinned toolchain rewrites the tree differently depending on which machine ran `scripts/lint`, so every machine pins the version in `.llvm-version`.

Ubuntu 24.04 carries `clang-*-18` in its own repos. Older releases do not, so apt.llvm.org is added for them. It publishes amd64 and arm64, which covers both the dev boxes and the Jetson.

## protobuf

`install/install_protobuf.sh` builds the protobuf release in `.protobuf-version` from source, with the abseil release that protobuf pins, into `/opt/protobuf-<version>`. The distro packages are 3.12 on Ubuntu 22.04 and 3.21 on 24.04, and those generate different code, the same problem `.llvm-version` solves for clang-format.

- Both libraries build shared into `/opt/protobuf-<version>/lib`, where they find each other through protobuf's `$ORIGIN` runpath. A process that links `auto_battlebot_lib` must load one libprotobuf, and a static copy linked through a shared library lands on every executable's link line too.
- Both build as C++20, the app's standard. abseil bakes the standard into the installed `absl/base/options.h` (`ABSL_OPTION_USE_STD_ORDERING 1` under C++20), and a C++17 build would use its own ordering types where C++20 callers expect `std::strong_ordering`.
- The build runs 6 jobs under a 16 GB `systemd-run` scope when a user systemd session exists, and uncapped otherwise (the Docker build).
- The Python runtime in `pyproject.toml` and `install/python_constraints.txt` is the same release: protobuf `36.2` is Python `7.36.2`. `install/tests/test_protobuf_pins.py` checks they agree.
- `grpcio-tools` is pinned beside protobuf for nanopb. nanopb's PlatformIO script runs `pip install grpcio-tools` into PlatformIO's Python, which is the project venv, whenever `import grpc_tools` fails. An unpinned install pulls the newest `grpcio-tools`, and that raises protobuf past the pin. With the pin installed, the import succeeds and the script installs nothing. Pick a `grpcio-tools` whose protobuf range includes the pinned release.
- A second run skips the build when `/opt/protobuf-<version>/bin/protoc` reports the pinned version. To upgrade, change `.protobuf-version`, `PROTOBUF_SHA256` in the script, both Python protobuf pins, and the `grpcio` and `grpcio-tools` pins.

## clang-tidy cache

`install/install_clang_tidy_cache.sh` installs ctcache, pinned to commit `0c7fee26e09ae8a393ed7d56164102da118ab23a`. ctcache does not cut releases, and the hash it computes is part of our cache key, so an unpinned upgrade would quietly invalidate every entry.

Upstream ships the wrapper that `run-clang-tidy` points at: a `clang-tidy` script at the repo root that reads the real binary from `CTCACHE_CLANG_TIDY` and execs the Python client beside it. The client is stdlib-only, so nothing is installed into the venv. Its `requirements.txt` covers the optional server mode, which we do not use.

## Legacy service rename

`install/rename_legacy_services.sh` renames the systemd units that earlier installs created under old names. Each unit keeps its enabled and running state, and the old and new app units never run side by side.

- It is idempotent: on a box with no old unit it does nothing. `service/build_and_install_service.sh` runs it before installing anything, so a deploy migrates a box on its own.
- A unit file is copied with every old unit name in it rewritten (`dashboard-wifi` has `Requires=` on the firewall unit, the kiosk orders `After=` the relay). The polkit rule that lets the app start the Wi-Fi unit is rewritten the same way.
- The `viz_relay` port 80 drop-in is deleted, not moved, because `service/viz-relay.service` carries `--http-port 80`.
- Helper scripts under `/usr/local/sbin` keep their names. Only units were renamed.
- It records unit states before stopping anything, because stopping the firewall unit also stops the Wi-Fi unit that `Requires=` it. `RENAMES` lists the firewall before the Wi-Fi unit and the relay before the app, so restoring in that order satisfies `Requires=` and `After=`.

## Install script behavior

- `install/install_dashboard_network.sh` deletes and re-adds the NetworkManager profile, so rerunning is safe. Priority 100 beats the distro's "Wired connection 1" at 0.
- `install/install_jetson_stability.sh` masks desktop services that create background cgroup churn on a kiosk (Bluetooth, GNOME Tracker, Evolution data daemons, several gvfs volume monitors, unused gnome-settings-daemon services). It keeps gnome-shell, gdm, the screensaver-proxy daemon, audio, and core gvfs running so the X session and the UI keep working.
- `install/install_udev_rules.sh` installs rules for the OpenTX / EdgeTX transmitter (VID 0483, PID 5740, `/dev/opentx`), the ESP-NOW dongle (`/dev/espnow_dongle`, see `firmware/espnow_dongle/README.md`), and `mr_stabs_mk2` on USB (`/dev/mr_stabs`). It adds the current user to `dialout` and makes sure `cdc_acm` loads at boot.

## uvcvideo kworker priority

`install/install_uvcvideo_rt.sh` holds uvcvideo's copy kworkers at `SCHED_FIFO` 50 so the ZED's bulk endpoint never overruns.

- Bug: on JetPack 7 (kernel 6.8) about 0.7% of ZED 2i frames arrive with the whole byte stream shifted by 2048 bytes (two 1024 B bulk packets). The image looks cyclically rotated with a seam at column 1024. The shift is already in the V4L2 buffer at `DQBUF`, before the ZED SDK touches it.
- Cause: uvcvideo copies each URB's payload in a kworker and resubmits the URB only after the copy. With 5 URBs of about 32 KB there is about 1.5 ms of host-side buffering. When the app loads the CPUs, those kworkers (`SCHED_OTHER`, nice -20) wait behind other work, the camera's FIFO overruns, and it sets the UVC error bit. uvcvideo drops that frame, and about 3% of the time the camera resyncs 2048 bytes off, so the next full-size frame is rotated.
- Fix and result, measured 2026-09-22 on handheld-autonomy with the app loaded after `/command/reinit_field`: the default gave 1322 error-bit frames in 150 s, 26 of 3559 frames rotated (0.73%), and a 22 Hz runner. With the fix there was 1 error-bit frame in 300 s, 0 of 9234 rotated, and a 30 Hz runner. The error-bit frames had been about 25% of the stream, silently dropped.
- The kworkers are created lazily and pooled, so the keeper polls once a second. A worker keeps its policy after the camera closes, so the keeper only has to catch new ones. It is harmless on a box with no UVC camera.
