# CI

Forgejo on genericservername holds every PR, review and CI run. GitHub is a public mirror with no
runner. Forgejo is not kept highly available: when it is down, work goes on a `field/` branch
(see `### When Forgejo is down` in the root `CLAUDE.md`).

Topology diagram: `docs/diagrams/forgejo_ci_topology.svg`.

## Machines

| Box | Role | Access |
| --- | --- | --- |
| genericservername | Forgejo 17 (`home-apps-forgejo`), `github-sync`, `review-runner` | `ssh genericservername`; compose project in `~/home-apps` |
| auto-battlebot-compute-1 | `jetson` runner, user `ci` | `ssh -i ~/.ssh/auto-battlebot-compute-1 ben@auto-battlebot-compute-1` |
| megamind | `x86` runner, user `ci` | |

- Forgejo: `https://genericservername.tail291fd.ts.net/forgejo/`, repo `beb/auto-battlebot`. SSH
  on the tailnet IP only, `100.97.149.90:2222`. Server setup: `~/home-apps/forgejo/README.md`.
- Runners: forgejo-runner 13.2.2, host mode (`jetson:host`, `x86:host`), 90 min timeout. The
  services, megamind's rootless Docker, CPU and memory limits, the firewall files and the setup
  steps are in `beb/forge-cli`, `runner/README.md`.
- `verify x86` runs in a container (`container:` in `verify.yml`), as root inside it, which is `ci`
  outside. The Jetson jobs, and every other job on megamind, run directly as `ci`.
- Jobs at once (`capacity` in `~ci/runner/config.yml`): 1 on the Jetson, which has 16 GB and runs
  the real-time playback tier, and 4 on megamind. megamind's four share 32 cores and 128 GB. Don't
  start a nightly by hand while another runs: both could pick the same free GPU or build the same
  engine in `~ci/ci-data/engines/`.
- compute-1: JetPack 6.2.1 (R36.4.4), CUDA 12.6, TensorRT 10.3, ZED SDK 5.2.3. `ci` is in the
  `zed` group (`/usr/local/zed` is `ben:zed 0770`).
- megamind: Ubuntu 24.04.5, kernel 6.8, Python 3.12, gcc 13.3, NVIDIA driver 595.112.07, CUDA 13.0
  in `/usr/local/cuda`, ZED SDK 5.4.0. The app loads the ZED SDK's TensorRT 10.13.2; apt's
  `libnvinfer-dev` is 10.16 and the venv wheel is 10.14.1.
- `review-runner` (`home-apps-review-runner`) on genericservername: a service in the home-apps
  stack, since any Forgejo repo can use it. Dockerfile, config and deploy steps:
  `~/home-apps/review-runner/README.md`. Label `review:host`, Claude Code CLI, 20 min timeout,
  reaches Forgejo at `http://forgejo:3000` and passes jobs `FORGEJO_INTERNAL_URL`. The tailnet
  URL times out from a bridge container.

## Remotes and PRs

Set up a dev machine's remotes, `forgejo` SSH host and branch prefix with
`scripts/setup_git_remotes.sh --prefix <name> --identity <key>` (`docs/setup/git_remotes.md`).

`git remote -v` then shows `origin` at `forgejo:beb/auto-battlebot.git` for fetch and push, and
`github` with push `DISABLED`.

- Branches, PRs, issues and CI status go through `forge`, a uv tool from `beb/forge-cli`. Its
  README lists the commands, options and exit codes, and `forge <group> --help` prints them.
  `scripts/setup_git_remotes.sh` installs it and its Claude Code plugin, whose PreToolUse hooks are
  the branch guard and the CI wait guard. Change any of them there, in their own PR.
- `push-github` pushes by the `github` fetch URL because the remote's push URL is `DISABLED`. A
  GitHub-only `field/` branch is never touched by `github-sync`, which deletes only branches it
  pushed itself.
- Issues and PRs share one counter, so the PR number is never the branch number.
- `main` protection: no direct pushes, PR required, required checks `push / verify jetson (push)`
  and `push / verify x86 (push)`. Merged head branches are deleted by default.
- `scripts/deploy_to_jetson.sh` runs `forge status HEAD` (5 s timeout, 15 s cap) before rsync and
  prints one `WARNING:` line on anything but success. It never refuses.

## Workflows

| File | Trigger | Jobs |
| --- | --- | --- |
| `.forgejo/workflows/push.yml` | every branch push | `verify jetson`: `--fast --target jetson`; `verify x86`: `--fast --target x86` |
| `.forgejo/workflows/nightly.yml` | 03:00 America/New_York, `workflow_dispatch` | `verify jetson`: `--nightly --playback --target jetson`; `verify x86`: `--nightly --playback --target x86`; `report` on x86 when either fails |
| `.forgejo/workflows/compare.yml` | `workflow_dispatch` with `pr` | `compare PR <n>` on the Jetson: lockstep clips at the PR's merge base and head, one PR comment, both documents to the metrics app |
| `.forgejo/workflows/image.yml` | `workflow_call` | `image` on x86: `ci/build_image.sh`, whose image name goes to `verify x86` |
| `.forgejo/workflows/verify.yml` | `workflow_call` | checkout, `ci/link_data.sh`, with `playback-data` (the Jetson on push and nightly, x86 nightly) `ci_clips check` and `ci/build_engines.sh`, then one `scripts/verify <args> --stream --group <name>` step per group, gated on `runs-on` and `--nightly` |

- Checkout is plain `git fetch --depth=1` with `github.token`. `actions/checkout` drops the
  `/forgejo/` sub-path and gets "repository not found".
- `verify.yml` names its job `verify ${{ inputs.runs-on }}`; Forgejo otherwise names a repeated
  expanded job `verify-1` in arbitrary order. The caller jobs `jetson` and `x86` are placeholders.
- Nightly skips a commit that already passed: the `changed` job compares `github.sha` with
  `~ci/ci-data/nightly_last_sha`. The `record` job writes that file on the Jetson, only when both
  verify jobs succeed, so a failed or cancelled commit runs again the next night. `record` can
  wait behind a push job on the one-slot Jetson runner.
  `workflow_dispatch` always runs. Forgejo runs `schedule` only from the default branch, so a
  nightly change takes effect after it merges.
- A failed nightly opens a Forgejo issue. The `report` job (`needs` both verify callers, `if:
  failure()`) runs `forge run report-failure --job-names` with `github.token`. The title is
  `Nightly failed: <job> / <steps>; ...`, without the runner's `Set up job` and `Complete job`. An
  open issue with that exact title gets a comment instead of a second issue.
- Workflows call `"$HOME/bin/forge"`, which only megamind's `ci` has, so those jobs run on `x86`.
  It needs forge-cli 0.3.0 or later and no config, and it does not update itself. To upgrade it,
  run `uv build --wheel` in a `beb/forge-cli` checkout, then as `ci` run
  `~/forge-cli/bin/pip install --no-index <wheel>`. bs_dodo's nightly uses the same install.
- `compare.yml` checks out the dispatched `main` for the harness and adds worktrees
  `sides/base` (merge base) and `sides/head` (`refs/pull/<n>/head`). Each side gets this
  checkout's `ci/link_data.sh --data-only` and `ci/build_engines.sh --root sides/<side>`, and a
  release build of `auto_battlebot` in `sides/<side>/build/`; `playback check --app-root sides/<side>` runs that
  build from that tree, so its `config/` applies. Base runs first and writes `compare_ref/`; head
  is gated on it with `--runs 1`. Neither side's gate fails the run. The Jetson job passes the
  comment's text to a `comment` job on x86, which posts it with `forge issue comment`. Start it from
  Actions > compare > Run workflow.
- `ci/build_image.sh` builds `auto-battlebot-ci:<key>` from `docker/ci.Dockerfile` in `ci`'s rootless
  Docker. The key is the first 16 hex of a sha256 over the Dockerfile and the files it copies, so a
  change gets its own image. The 3 newest stay (`CI_KEEP_IMAGES`).
  - The container gets `~ci/ci-data`, `~ci/venvs`, all GPUs, and two volumes named after the ZED SDK
    version, which keep its optimized depth models and camera calibrations. Nothing else in `~ci`
    is in there. A new mount also has to be in `container.valid_volumes` in `~ci/runner/config.yml`;
    the runner drops any other with only a warning in the log.
  - The GPUs, the 8 GB of shared memory and `seccomp=unconfined`, which `setarch -R` in the TSan step
    needs, come from `container.options` in the same file. The runner ignores them in a workflow's
    `options:` without saying so.
  - When a lockstep clip's two runs disagree night after night, its optimized depth model may be a
    bad copy. With no job running, delete it as `ci` with `docker volume rm zed-resources-<version>`;
    the next nightly makes a new one in about 4 min. Measurements:
    `docs/experiments/platform/2027-01-02_zed_depth_model_copies.md`.
  - A new image takes about 10 min on megamind, because it compiles OpenCV. The ZED base image
    downloads only once per SDK version.
  - An input without an image runs the job directly on the machine, which is how `verify.yml` serves
    the Jetson.
- `ci/link_data.sh` links `~ci/ci-data/{svo,models,third_party/foxglove}` and a venv into the
  checkout, sets `PYTHONPATH` to the checkout for the job's later steps (through `$GITHUB_ENV`),
  and runs `npm ci --prefix web` with a cache in `~ci/ci-data/npm`. `--data-only` links the venv of
  the checkout the script is in and builds nothing.
- Jobs share a venv, so a job never installs into it. `PYTHONPATH` comes before the venv's editable
  install on `sys.path`, so each job imports its own `auto_battlebot`.
- Venvs live in `~ci/venvs/<key>`. The key is the first 16 hex of a sha256 over `pyproject.toml`,
  `install/python_constraints.txt`, `scripts/setup_python.sh`, the three `install/` scripts it
  sources, `uname -m`, the `/etc/os-release` `VERSION_ID`, and the first line of
  `/etc/nv_tegra_release`. In a container it also covers the Dockerfile's `FROM` lines, because
  some packages are compiled against the image's CUDA and ZED SDK. A pin change gets its own venv,
  so it never changes another branch's.
  - A missing key runs `scripts/setup_python.sh --no-recreate` with `AUTO_BATTLEBOT_VENV_DIR`
    set to that path, under `flock ~ci/venvs/.lock`, with the output in `~ci/venvs/<key>.log`.
    A full build downloads torch, so it adds minutes to that job.
  - `.complete` marks a finished build. A directory without it is deleted and rebuilt; a failed
    build is deleted and fails the step.
  - `~ci/venv` points at the last venv a job used. The 3 most recently used venvs stay
    (`CI_KEEP_VENVS`); older ones are deleted once no job uses them, failed builds at once. A venv is 2.8 GB on compute-1
    and 13 GB on megamind. The first builds took about 2 min and 8 min.
  - A job holds a shared `flock` on `~ci/venvs/<key>.lock` while its checkout's `venv` link exists,
    and pruning needs the exclusive one. A detached `ci-venv-lock` process holds it across steps and
    exits within 1 s of the runner deleting the checkout, when the runner service stops, or after
    3 h (the job timeout is 90 min).
  - Never edit a venv under `~ci/venvs/` by hand: the key would no longer describe it.

## What each run tests

| Suite | push, `jetson` | push, `x86` | nightly, `jetson` | nightly, `x86` |
| --- | --- | --- | --- | --- |
| gtest, debug build in `build-test/` | yes | | yes | yes |
| pytest | `-m "jetson and not slow and not gpu"` | `-m "not slow and not gpu"` | `-m jetson` | all, or `-m "not gpu"` when no GPU is free |
| pytest `training/synthetic` | | yes | | yes |
| firmware native (`pio test -e native`) | | yes | | yes |
| web check and vitest | | yes | | yes |
| lint (`scripts/lint --dry-run --strict` plus) | | `--skip=clang-tidy --skip=mypy` | | `--skip=clang-tidy` |
| clang-tidy step (`--only=clang-tidy --tidy-build=build-test`) | `--tidy-changed`, after the gtest build | `--tidy-changed`, on a configure-only `build-test/` | all of `src/`, after the gtest build | all of `src/`, on a configure-only `build-test/` |
| playback lockstep (`--playback`) | | | against the past nightlies | against the past nightlies of its own machine class |
| playback real time | | | yes | |
| metrics report and post | | | yes | |
| release build of every target in `build/` | | | yes | |
| gtest under ASan and UBSan in `build-asan/` | | | yes | yes |
| gtest under TSan in `build-tsan/` | | | | yes |
| `pio run` of every firmware env but `native` | | | | yes |

- Suites per target: `suites.target_suites`, which adds `NIGHTLY_TARGET_SUITES` (gtest on x86) to
  `TARGET_SUITES` with `--nightly`. The Jetson runs its groups one after another (16 GB);
  megamind runs them in parallel.
- `jetson` marker: also run on the Jetson; megamind runs those tests too. `gpu` marker: needs a
  CUDA device beyond a smoke check, push skips it. The x86 nightly takes the first GPU with no
  process holding 1 GiB (`gpu_queue.free_gpu`), and every test and playback step sees only that
  one. With none free, gpu tests wait for a later nightly and playback uses the default GPU.
- `--nightly` without `--target` exits 2. `--strict` fails a step on a missing lint tool.
- `--playback` configures `build/` as a release build when `build/Makefile` is missing.
- With `--nightly`, the lockstep group runs `playback check --tier lockstep --nightly`: each clip
  twice, gated on the previous nightly and the one 7 runs back in `~ci/ci-data/playback_last/`,
  never on `playback/baselines.json`. Rules: `docs/reference/tools/playback_regression.md`.
- `metrics report` joins both tiers' `clips.json` into one document in `~ci/ci-data/metrics_spool/`;
  `metrics post` sends the spool to the metrics app oldest first and always exits 0
  (`docs/reference/tools/metrics_app.md`).

## CI data on the Jetson and megamind

Both runners keep the same layout under `~ci/ci-data/`. megamind holds no ccache and no
`nightly_last_sha` (the Jetson's `changed` job reads it).

```
~ci/ci-data/
  svo/                             the three clip recordings (2026-05-02 T10-06-06, T11-45-08, T14-12-27), 2.44 GB
  models/                          ONNX and checkpoints, no x86 engines
  engines/<sha256 prefix>_trt<v>/  engines built on this box, plus timing_<trt version>.cache
  ccache/  npm/  third_party/foxglove/
  nightly_last_sha
  playback_last/<machine class>.json  the last 7 nightlies' lockstep hashes, metrics and red checks
  metrics_spool/                   report documents not yet posted; rejected/ holds the 400s
```

- `python -m auto_battlebot.verify.ci_clips write` hashes every clip and engine source into
  `auto_battlebot/verify/ci_clips.json`; `check` compares `data/` against it (hash cache in
  `~/.cache/auto_battlebot/ci_clips_hashes.json`, keyed on size and mtime); `sync <host>` rsyncs
  each file into `/home/ci/ci-data/` as `ci`.
- `ci/build_engines.sh` (`auto_battlebot.verify.ci_engines build`) builds each engine for this
  box's platform tag (`aarch64_sm87` on the Jetson, `x86_64_sm86` on megamind) that the clip profiles name on a cache miss and symlinks the name the config expects to the
  cached engine, with the `.toml` beside it. When the app loads a different TensorRT than the venv's
  wheel, it builds with a matching wheel in `engines/builder_trt<version>/`, installed from PyPI on
  the first miss.
- megamind runs the app, venv and ZED SDK on TensorRT 10.14.1.48, the version `pyproject.toml` and
  `docker/playback.Dockerfile` pin. The apt packages are on hold (`apt-mark showhold`).
  - The ZED SDK installer puts its own 10.13.2 in `/usr/local/cuda`, which the loader finds first.
    After any ZED SDK install, move `libnvinfer*`, `libnvonnxparser*` and the `NvInfer*.h` and
    `NvOnnx*.h` headers out of `/usr/local/cuda/targets/x86_64-linux` and run `ldconfig`.
  - The ZED SDK caches optimized depth models in `/usr/local/zed/resources`, keyed on the installed
    TensorRT version. `sl::Camera::open` returns `CORRUPTED SDK INSTALLATION` when the loaded
    library differs from the one the cache was built for. After a version change the first open
    re-optimizes for about 4 min per depth mode.
- Engines are never copied between boxes. `ci_engines list --tag aarch64_sm87` prints the mapping.
- The real-time A/A bounds live in `auto_battlebot/verify/playback/baselines.json`, one entry per
  machine class (`python -m auto_battlebot.verify.playback machine`). Record them on the box that
  runs them, in a `ci` checkout of the commit, with the runner stopped so no job moves them (20
  runs per clip, about 75 min on compute-1):
  ```bash
  venv/bin/python -m auto_battlebot.verify.playback baseline
  ```
  The lockstep tier has no committed baseline; it gates on `~/ci-data/playback_last/`.

## Runner isolation

Jobs run any pushed code, so `ci` reaches Forgejo and the public internet and nothing else.

- Both runners load `/etc/nftables.d/ci_egress.nft`, which allows `ci` only `lo`,
  `100.97.149.90` port 443 and public addresses. A blocked connection times out. Load a change with
  `nft -f` on that file and never restart `nftables.service`: `beb/forge-cli`, `runner/README.md`.
- compute-1 is tagged `tag:ci`; the tailnet grant lets `tag:ci` reach only
  `genericservername:443`. megamind has no tag (it would drop my own access), so only nftables
  confines it there.
- megamind: `ci-egress.service` (oneshot, before `forgejo-runner.service`) loads the table;
  `/etc/hosts` maps `genericservername.tail291fd.ts.net` to `100.97.149.90` (no MagicDNS).
  `ci/link_data.sh` builds venvs with `PATH`, `CUDA_ROOT` and `CPATH` at `/usr/local/cuda`, or
  pycuda fails on `cuda.h`.
- HIL never runs in CI: the CI Jetson has no route to the robot network and HIL needs someone
  driving the robot. It stays a dev-box command.

## GitHub mirror

`github-sync` (`home-apps-github-sync`) mirrors every Forgejo branch except `ci/*`, plus new tags,
to GitHub. The script, its settings and deploy steps are in `beb/forge-cli`, `github-sync/README.md`.

- Workflows that push a branch must name it `ci/<name>`.
- A diverged GitHub `main` is never overwritten: the service logs `error main` until Forgejo
  catches up. Branches made on GitHub (`amro/playback`) stay.
- No GitHub ruleset. The only way left to diverge is GitHub's web UI; don't edit or merge there.
- Its secrets, data and deployed copy are in `~/home-apps/github-sync/` on genericservername. Logs:
  `ssh genericservername 'docker logs home-apps-github-sync'`.
- Fork PRs on GitHub: read the whole diff first (`.forgejo/workflows/`, `scripts/`, `install/`,
  CMake, `conftest.py`), then `git fetch github pull/<N>/head:pr-<N>`, push it to `origin`, and
  open a Forgejo PR. GitHub marks the fork PR merged once `main` syncs.
