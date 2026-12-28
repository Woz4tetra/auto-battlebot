# Sanitizer builds

`AUTO_BATTLEBOT_SANITIZER` (`none`, `address`, `thread`; default `none`) adds `-fsanitize` and `-fno-omit-frame-pointer` to every target. `address` also adds `-fsanitize=undefined`, so the ASan build runs UndefinedBehaviorSanitizer too. `scripts/build_and_test.sh` drives it:

```bash
./scripts/build_and_test.sh --asan                        # build-asan/, AddressSanitizer and UndefinedBehaviorSanitizer
./scripts/build_and_test.sh --tsan                        # build-tsan/, ThreadSanitizer
./scripts/build_and_test.sh --tsan --gtest_filter=Foo.*   # GTest arguments pass through
```

All three runtimes ship with GCC (`libgcc-13-dev`); nothing extra is installed.

CI runs the same builds through `scripts/verify`: the `gtest-asan` group on both nightlies and `gtest-tsan` on the x86 nightly, with the settings below.

## What the script sets

| Setting | Why |
| --- | --- |
| Builds only `auto_battlebot_test` | `viz_relay` includes Crow's asio headers, which call `atomic_thread_fence`. GCC rejects that under `-fsanitize=thread` with `-Werror=tsan` |
| `ASAN_OPTIONS=protect_shadow_gap=0:replace_intrin=0` | The CUDA libraries map memory in ASan's shadow gap and break with its intrinsic replacements |
| `ASAN_OPTIONS=detect_container_overflow=0` | `/opt/protobuf-*` is a release build. It grows `RepeatedField` storage without updating ASan's container annotations, and our instrumented copies then fail a shadow check |
| `PROTOBUF_MESSAGE_GLOBALS_TEMPORARY_OPTOUT` (ASan builds, `CMakeLists.txt`) | Under ASan the protobuf headers switch message globals to a layout the release library does not have. This define keeps the release layout |
| `EIGEN_MALLOC_ALREADY_ALIGNED=1` (ASan builds, `CMakeLists.txt`) | Under ASan, Eigen 3.4 switches from `malloc` to its own padded allocator. The PCL package is built without ASan and allocates with `malloc`, so freeing its RANSAC coefficients in our code read 8 bytes before the block. This define keeps `malloc` on both sides |
| `UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1` | UBSan prints a report and carries on by default, so the test run would still exit 0. Add `halt_on_error=0` to list every report in one run |
| `-fno-sanitize=null,nonnull-attribute,returns-nonnull-attribute` on `tests/msg/test_proto_schema.cpp` | With these checks on, GCC 11 rejects a `constexpr` function address comparison in abseil's `hash_policy_traits.h` |
| `setarch -R` (TSan) | TSan cannot map its shadow memory with ASLR on under this kernel (6.8) |
| `TSAN_OPTIONS=suppressions=tsan.supp` | OpenCV is not instrumented, so TSan cannot see its thread pool's synchronisation. Every report from `cv::ThreadPool` and `cv::aruco::ArucoDetector` is a false positive of that kind |
| `thread:test_zed_device_seams.cpp` in `tsan.supp` | `ZedDevice::open` leaks a wedged open thread by design so shutdown does not block. The `ZedDeviceOpenTimeoutTest` cases in that file check exactly that, so TSan's thread-leak report there is the behaviour under test |

`tests/keep_nvrtc_loaded_under_asan.cpp` makes `dlclose` skip CUDA's `libnvrtc.so` in the ASan test binary. The ZED SDK loads and unloads that library, which has libstdc++ linked in and leaves its 72704 byte exception pool allocated. LeakSanitizer cannot name an unloaded module, so no `lsan.supp` entry matches that leak. With the library still loaded, the pool is reachable and is not a leak.

Your own `ASAN_OPTIONS`, `UBSAN_OPTIONS` and `TSAN_OPTIONS` are appended to these.

## Tests skipped under TSan

NVIDIA's codec libraries start their own threads, and TSan's `calloc` interceptor segfaults inside them (`libnvcuvid.so.1`). `tests/camera/nvidia_codec_under_tsan.hpp` defines `kNvidiaCodecCrashesUnderThisBuild`; these tests skip on it:

| Test | Library |
| --- | --- |
| `VideoEncoderTest` real-encoder cases | NVENC |
| `VideoPlaybackCameraTest.*`, `VideoPlaybackCameraJoinTest.*` | NVENC to record, NVDEC to play back |
| `ZedSvoPlaybackCameraTest.*` | ZED SDK SVO decode (NVDEC) |
| `Backends/H264BackendTest.*/ffmpeg_nvenc` | FFmpeg `h264_nvenc` |

The libx264 and GStreamer cases of `H264BackendTest` still run under TSan. Nothing is skipped under ASan.

## Condition variable waits under TSan

`std::condition_variable::wait_for` calls `pthread_cond_clockwait`. GCC 11's libtsan intercepts `pthread_cond_timedwait` but not `pthread_cond_clockwait`, so TSan never sees the wait release its mutex and reports a double lock and false races. `tests/tsan_cond_clockwait.cpp` defines `pthread_cond_clockwait` in the TSan test binary as a call to `pthread_cond_timedwait`.
