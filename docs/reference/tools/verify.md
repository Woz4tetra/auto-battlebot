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

CI runs `verify` with `--target jetson|x86` and `--nightly`; the dev box never passes them and runs
every suite. What each target and the nightly run: `ci/CLAUDE.md`.

CI also passes `--stream --group <name>`, one workflow step per group, so each group shows as
its own step with live output:

- `--group` runs one group of the plan: `lint`, `gtest`, `clang-tidy`, `pytest`, `synthetic`,
  `firmware`, `web`, `release`, `gtest-asan`, `gtest-tsan`, `firmware-build`, `playback-lockstep`,
  `playback-realtime`. A group
  the plan does not hold prints `<name>: not part of this run` and passes.
- `clang-tidy` is planned only with `--target`, and only when the selection covers C++. It
  configures `build-test/` when it has no Makefile and runs
  `scripts/lint --dry-run --strict --only=clang-tidy --tidy-build=build-test`, with
  `--tidy-changed` unless `--nightly`. On the Jetson it runs after `gtest`.
- `gtest-asan` runs on both nightlies. `gtest-tsan` and `firmware-build` run on the x86 nightly
  only. `gtest-tsan` builds `auto_battlebot_test` in `build-tsan/` and runs it under
  `setarch -R` with `tsan.supp` (`sanitizer_builds.md`). `firmware-build` runs `pio run -e <env>`
  for every env in every `firmware/*/platformio.ini` except `native`, one step each, so a new
  board env is built without a change here.
- `--stream` copies every step's output to stdout as well as its log, and runs groups one after
  another. Without it, output goes only to the logs, so local runs stay short.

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

- `pre-push` passes the refs git is about to push to `forge pre-push`, which refuses a Forgejo
  branch not named `<prefix>/<issue>-<slug>`. Without `forge` installed it prints a warning and goes
  on. A push that only deletes branches skips lint.
- Otherwise it runs `scripts/lint --dry-run` over the working tree and exits 1 on a failure,
  which aborts the push. A full dry run took 27 s on the dev box (2026-11-28).
- It checks the working tree, not the pushed commits, so commit or stash edits first for the
  result to describe what you push.
- `git push --no-verify` skips it.
