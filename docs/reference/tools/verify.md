# scripts/verify and the pre-push hook

`scripts/verify` runs every test suite from one command. `scripts/git-hooks/pre-push` runs
`scripts/lint --dry-run` before every push. The code is `auto_battlebot/verify/`; tests are
`auto_battlebot/verify/tests/test_verify.py` and `scripts/tests/test_pre_push_hook.py`.

## Commands

```bash
scripts/verify                          # every suite, in full
scripts/verify --fast                   # lint --quick first, then every suite without slow tests
scripts/verify --changed                # suites the git working changes affect
scripts/verify --changed a.cpp b.py     # suites these paths affect
scripts/verify --changed --files-from list.txt
scripts/verify --suite gtest --suite web
scripts/verify --changed --list src/crsf/crsf_parser.cpp   # print the selection, run nothing
```

Exit code 0 is pass, 1 is a failing step, 2 is a usage error. `--playback` and `--realtime` run
the playback regression tiers (`docs/reference/tools/playback_regression.md`); alone they run
only that tier, and with `--fast`, `--changed`, or `--suite` the suites run alongside. `--sim` and
`--hil` exit 2 until the nav plan 3.5 smoke tier and phase 6 of
`docs/plans/verification_plan.md` land.

Step logs go to `.claude/state/verify-logs/<step>.log` (gitignored), or `--log-dir`. A failing step
prints its last 40 lines.

## Suites

| Suite | Steps | Full run on the dev box (2026-11-20) |
| --- | --- | --- |
| `gtest` | `cmake` if `build-test/Makefile` is missing, memory-capped `make -j6 auto_battlebot_test`, then the binary with `--gtest_brief=1` | 68 s for 1,013 tests, plus the build |
| `pytest` | `venv/bin/python -m pytest -n 8 --dist loadfile` (the `testpaths` in `pyproject.toml`); `--fast` adds `-m "not slow"` | 110 s for 1,089 tests with every slow test (2026-11-21) |
| `synthetic` | `pytest training/synthetic` | 2 s for 458 tests |
| `firmware` | `pio test -e native` in `firmware/mr_stabs_mk2` | 22 s for 216 cases |
| `web` | `npm run check`, then `npm test` (vitest) in `web/` | under 30 s |

Lint runs first and alone, because `scripts/lint --quick` rewrites files. The suites then run in
parallel, one thread per suite; steps within a suite run in order and stop at the first failure.

The build runs under `systemd-run --user --scope -p MemoryMax=16G` when user systemd is present
(the box crashed on an uncapped `make -j32`). `VERIFY_JOBS` overrides the job count.

pytest runs on 8 xdist workers, whole files per worker, with `OMP_NUM_THREADS` and the BLAS thread
counts set to 4. Without the thread cap each worker's torch takes every core and the run is slower
than serial: FastTD3 went from 20 s to 700 s. A single test file runs in-process with no workers.

Tests over 5 s carry `@pytest.mark.slow`, and `--fast` leaves them out. The full
`scripts/verify` still runs them. The slow set: the warp zero-friction rollout (85 s), three
`test_sysid_coverage.py` cases, two `test_mk2_pcba.py` cases, the FastTD3, PPO and toy EKF cases in
`test_rl_core.py`, and `test_sensing_model.py::test_measured_fraction_matches_tables`. The `--fast`
pytest set for a filter-and-RL change dropped from about 250 s to 17 s.

## CI targets

CI runs `verify` with `--target`; the dev box never passes it and runs every suite.

```bash
scripts/verify --fast --target jetson              # Forgejo push job on the CI Jetson
scripts/verify --fast --target x86                 # Forgejo push job on megamind
scripts/verify --nightly --playback --target jetson # Forgejo nightly job: adds slow tests, lockstep, real time, release and ASan builds
scripts/verify --nightly --target x86              # adds slow tests, and gpu tests when the GPU is idle
```

| | `jetson` | `x86` |
| --- | --- | --- |
| Suites (`suites.TARGET_SUITES`) | `gtest`, `pytest` | `pytest`, `synthetic`, `firmware`, `web` |
| pytest `-m` on push | `jetson and not slow and not gpu` | `not slow and not gpu` |
| pytest `-m` nightly | `jetson` | none, or `not gpu` while another process holds the GPU |
| Lint | `scripts/lint --dry-run --strict --only=protocol` after the gtest build, against `build-test/remote_protocol_dump` | `scripts/lint --dry-run --strict --skip=protocol`, plus `--quick` on push or `--skip=clang-tidy` nightly |
| Nightly extras | `--realtime`, a release build of every target in `build/`, gtest under ASan in `build-asan/` | none |
| Groups | one after another, so two builds never share the 16 GB box | in parallel |

`--nightly` without `--target` exits 2. `--strict` makes a missing lint tool fail the step instead of
skipping it. The `jetson` marker means "also run on the Jetson"; megamind runs those tests too. The
`gpu` marker is for tests that need a CUDA device beyond a smoke check. The GPU check is
`gpu_queue.gpu_busy_processes`, so a training run defers the gpu tests rather than sharing the card.

`--playback` configures `build/` as a release build when `build/Makefile` is missing, so a fresh CI
checkout can replay.

### CI data on the Jetson

- `python -m auto_battlebot.verify.ci_clips write` hashes every clip recording and every source the
  Jetson's engines are built from into `auto_battlebot/verify/ci_clips.json`. `check` compares the
  files under `data/` against it, reusing hashes from `~/.cache/auto_battlebot/ci_clips_hashes.json`
  while size and mtime match. `sync <host>` rsyncs each file into `/home/ci/ci-data/` as `ci`.
- `ci/build_engines.sh` (`auto_battlebot.verify.ci_engines build`) lists the `aarch64_sm87` engine
  candidates the clips' profiles name, finds the DeepLab checkpoint or YOLO ONNX each comes from,
  and builds it into `~/ci-data/engines/<source sha256 prefix>_trt<version>/` on a miss. The name
  the config expects becomes a symlink to the cached engine. `ci_engines list --tag aarch64_sm87`
  prints the mapping. Builds share TensorRT tactic timings through
  `~/ci-data/engines/timing_<trt version>.cache`, which outlives the job checkout.

## Selection

`--changed` maps each path to suites:

| Path | Selects |
| --- | --- |
| `tests/**/*.cpp` | gtest suites declared in that file (`TEST`, `TEST_F`, `TEST_P`, `TYPED_TEST`) |
| `include/**`, `tests/**` headers | gtest suites of every test source whose depfile lists the header |
| `src/<m>/<f>.cpp` | as its header `include/<m>/<f>.hpp`, else every header in `include/<m>/` |
| `CMakeLists.txt`, `cmake/`, `config/`, `third_party/` | all of gtest |
| a C++ file no test includes, or no depfiles yet | all of gtest |
| `firmware/mr_stabs_mk2/`, `firmware/shared/` | firmware |
| `web/`, `include/remote/` | web |
| `training/synthetic/` | synthetic |
| `conftest.py`, `pyproject.toml` | all of pytest |
| any path | each `<root>/**/tests/test_*.py` outside `training/synthetic/` whose first-party import closure contains it, or that names it in a string literal (full path, file name, or dotted module) |

Depfiles are `build-test/CMakeFiles/auto_battlebot_test.dir/tests/**/*.o.d`, so header mapping
follows real transitive includes and needs one earlier build. The Python import closure follows
`auto_battlebot.*` imports, including relative ones, and the imports of any
`.py` file a test names by path.

A code file (`.py`, `.cpp`, `.hpp`, `.sh`, `.ts`, `.svelte`, ...) that selects nothing prints as
`no test covers <path>`. It does not fail the run.

## Pre-push hook

`scripts/lint` sets `core.hooksPath` to `scripts/git-hooks` on its first run, which enables
`pre-commit` (comment budget on staged files) and `pre-push`.

- `pre-push` reads the refs git is about to push from stdin. A push that only deletes branches
  skips lint.
- Otherwise it runs `scripts/lint --dry-run` over the working tree and exits 1 on a failure,
  which aborts the push. A full dry run took 27 s on the dev box (2026-11-28).
- It checks the working tree, not the pushed commits, so commit or stash edits first for the
  result to describe what you push.
- `git push --no-verify` skips it.
