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
  on the tailnet IP only, `100.97.149.90:2222`. Pinned to the 17 major.
- Runners: forgejo-runner 13.2.2, host mode (`jetson:host`, `x86:host`), `capacity: 1`, 90 min
  timeout. Unit: `ci/forgejo-runner.service`; megamind adds `ci/forgejo-runner-x86-limits.conf`
  (`CPUQuota=1600%`, `MemoryMax=32G`, `IOWeight=10`).
- compute-1: JetPack 6.2.1 (R36.4.4), CUDA 12.6, TensorRT 10.3, ZED SDK 5.2.3. `ci` is in the
  `zed` group (`/usr/local/zed` is `ben:zed 0770`).
- megamind: Ubuntu 24.04.5, kernel 6.8, Python 3.12, gcc 13.3, NVIDIA driver 595.112.07, CUDA 13.0
  in `/usr/local/cuda`, ZED SDK 5.4.0. The app loads the ZED SDK's TensorRT 10.13.2; apt's
  `libnvinfer-dev` is 10.16 and the venv wheel is 10.14.1.
- Runner v13 has no `register`: Site administration > Actions > Runners > Create new runner gives
  a UUID and token for `~ci/runner/config.yml`. `POST /repos/beb/auto-battlebot/actions/runners`
  with a `name` returns the same pair for a repo-level runner.
- `review-runner` (`home-apps-review-runner`) on genericservername: a service in the home-apps
  stack, since any Forgejo repo can use it. Dockerfile, config and deploy steps:
  `~/home-apps/review-runner/README.md`. Label `review:host`, Claude Code CLI, 20 min timeout,
  reaches Forgejo at `http://forgejo:3000` and passes jobs `FORGEJO_INTERNAL_URL`. The tailnet
  URL times out from a bridge container.

## Remotes and PRs

Set up a dev machine's remotes, `forgejo` SSH host and branch prefix with
`scripts/setup_git_remotes.sh --prefix <name> --identity <key>` (`docs/setup/git_remotes.md`).

```bash
git remote -v   # origin = forgejo:beb/auto-battlebot.git (fetch, push); github = fetch only, push DISABLED
scripts/forge branch new <slug> --problem "<sentence>" --criterion "<check>"  # issue + branch <prefix>/<issue>-<slug> off origin/main
scripts/forge branch new <slug> --problem ... --criterion ... -w .claude/worktrees/<name>  # same, in a new worktree
scripts/forge branch new <slug> --issue N [-w .claude/worktrees/<name>]  # branch <prefix>/N-<slug> for open issue N, no new issue
scripts/forge branch new --field <slug> --problem ... --criterion ...  # Forgejo down: field/<slug>, no issue, no fetch
scripts/forge branch promote [field/<slug>]  # open the stored issue, rename to <prefix>/<issue>-<slug>
scripts/forge branch push-github  # push the current field/ branch to GitHub by URL
scripts/forge branch prune [--yes]  # list, or remove, local branches and worktrees of merged PRs
scripts/forge pr create [-t <title>] [-b <body>]  # PR from the current branch into main, Closes #<issue>; no -F, use -b "$(cat <file>)"
scripts/forge pr view --comments # current branch's PR, with review comments
scripts/forge pr edit [N] -t <title> -b <body> | -F <file>  # change a PR's title or body, default: current branch's PR
scripts/forge pr close [N] [-c <comment>]  # close without merging, default: current branch's PR; its issue stays open
scripts/forge pr list
scripts/forge issue list [-s open|closed|all] [-l <label>] [-S <words>]  # issues only, no PRs
scripts/forge issue view N --comments
scripts/forge issue create -t <title> -b <body> | -F <file>  # issue with no branch
scripts/forge issue edit N -t <title> -b <body> | -F <file>
scripts/forge issue close N [-c <comment>]  # also reopen
scripts/forge issue comment N "<body>" | -F <file>  # prefixed 'Claude: '
scripts/forge run list
scripts/forge run view [N|URL] --log-failed
scripts/forge status [<ref>] [--wait]  # the same check as ci.status below
python -m auto_battlebot.ci.status --wait HEAD       # exit 0 success, 1 failure, 2 pending, 3 unknown or dirty, 4 unreachable
```

- `scripts/forge` runs `auto_battlebot/ci/forge/__main__.py` with the checkout's `venv/bin/python`
  (else `python3`) and the checkout's root first on `PYTHONPATH`, so a worktree runs its own
  copy, from any directory or through a symlink, with no venv sourced.
- `forge` and `status` read `~/.config/forge/forgejo.toml` (`url`, and the optional
  `branch_prefix`, e.g. `"benw"`, and `ssh_host`, default `"forgejo"`) and
  `~/.config/forge/forgejo_token` (a `write:repository` and `write:issue` token). With no
  `forgejo.toml` there, they read both files from `~/.config/auto-battlebot/`.
- The repo is the `owner/name` in the checkout's `origin` URL. An `origin` that is neither on
  `ssh_host` nor under `url` is refused with exit 2 (`status`: 3); `-R owner/repo` overrides it. A
  `repo` key in `forgejo.toml` is ignored. Use from other repos: `docs/setup/git_remotes.md`.
- `branch new` writes the issue body as `## Problem` and an `## Acceptance criteria` checklist.
  Both flags are required unless `--issue N` is given, which takes neither; `--criterion` repeats.
- `branch new --issue N` reads issue N and refuses a closed or missing one. It does not combine
  with `--field`.
- `branch new` starts from the repo's default branch, which it asks Forgejo for, and has no base
  option. `--field` uses `origin/HEAD` as last fetched, then `origin/main`. `pr create` targets the
  default branch unless `-B` is given.
- `forge status` is `auto_battlebot.ci.status` with the same exit codes, so 3 is unknown and 4 is
  unreachable there. A commit with no files under `.forgejo/workflows`, `.gitea/workflows` or
  `.github/workflows` and no posted status exits 3 without polling.
- `status --wait` holds a shared `flock` on `<git-dir>/ci-wait.lock` and writes
  `<git-dir>/ci-wait/<sha>.<id>` while it polls. `auto_battlebot.ci.wait_guard` (PreToolUse) probes
  the lock with a non-blocking exclusive `flock` and refuses Write, Edit, MultiEdit, NotebookEdit,
  and git commit, push, pull, rebase, reset, merge, cherry-pick, revert, am, stash, restore,
  switch, and checkout in that worktree. It finds the worktree from `file_path` or from the Bash
  `cwd` plus a leading `cd` or `git -C`. The kernel drops the lock when the wait exits or dies, so
  a stale file blocks nothing. Other worktrees and edits outside a repository are not affected.
  Shell writes (`sed -i`, `>`) are not parsed.
- `-F <file>` exists only on `pr edit`, `issue create`, `issue edit` and `issue comment`. `pr create`
  and `pr reply` reject it with `unrecognized arguments` and post nothing; pass a body file as
  `-b "$(cat <file>)"`. Check the URL `pr create` prints before moving on.
- `issue comment` and `issue close -c` prefix the body with `Claude: `, as `pr reply` does,
  because the token posts as the user. `issue create` and `issue edit` do not.
- `branch new --field` stores the issue body in `branch.<name>.description`; `promote` reads it
  back, or takes `--problem` and `--criterion` instead. `push-github` pushes by the `github`
  fetch URL because the remote's push URL is `DISABLED`. A GitHub-only `field/` branch is never
  touched by `github-sync`, which deletes only branches it pushed itself.
- `branch prune` runs `git fetch --prune origin`, then matches local branches to merged PRs by
  the head label (Forgejo rewrites `head.ref` to `refs/pull/N/head` once it deletes the branch).
  It skips a branch with an open PR, a tip that is not the PR head or behind it, the main
  checkout's branch, the current worktree, a locked worktree, and a worktree with uncommitted or
  untracked changes. Without `--yes` it only prints `branch PR worktree action` rows. With
  `--yes` it runs `git worktree remove` (never `--force`) and `git branch -D`. `--pages` (default
  10) caps the closed-PR pages of 50 it reads.
- Forgejo counts as unreachable on a connection error, a timeout, an HTTP 502, 503 or 504, or a
  failed `git fetch origin main`.
- `branch new` takes the branch number from the issue Forgejo creates, so two machines or agents
  starting branches at once never get the same number. Issues and PRs share one counter, so the
  PR number is never the branch number.
- `main` protection: no direct pushes, PR required, required checks `push / verify jetson (push)`
  and `push / verify x86 (push)`. Merged head branches are deleted by default.
- `scripts/deploy_to_jetson.sh` runs `ci.status HEAD` (5 s timeout, 15 s cap) before rsync and
  prints one `WARNING:` line on anything but success. It never refuses.

## Workflows

| File | Trigger | Jobs |
| --- | --- | --- |
| `.forgejo/workflows/push.yml` | every branch push | `verify jetson`: `--fast --target jetson`; `verify x86`: `--fast --target x86` |
| `.forgejo/workflows/nightly.yml` | 03:00 America/New_York, `workflow_dispatch` | `verify jetson`: `--nightly --playback --target jetson`; `verify x86`: `--nightly --playback --target x86`; `report` on x86 when either fails |
| `.forgejo/workflows/compare.yml` | `workflow_dispatch` with `pr` | `compare PR <n>` on the Jetson: lockstep clips at the PR's merge base and head, one PR comment, both documents to the metrics app |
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
  failure()`) runs `python3 -m auto_battlebot.ci.nightly_issue` with `github.token`. It names each
  failed job and its failed steps, leaving out the runner's `Set up job` and `Complete job`, in the
  title `Nightly failed: <job> / <steps>; ...`. An open issue with that exact title gets a comment
  instead of a second issue. `--dry-run --run-id <id>` prints what a past run would post.
- `compare.yml` checks out the dispatched `main` for the harness and adds worktrees
  `sides/base` (merge base) and `sides/head` (`refs/pull/<n>/head`). Each side gets this
  checkout's `ci/link_data.sh --data-only` and `ci/build_engines.sh --root sides/<side>`, and a
  release build of `auto_battlebot` in `sides/<side>/build/`; `playback check --app-root sides/<side>` runs that
  build from that tree, so its `config/` applies. Base runs first and writes `compare_ref/`; head
  is gated on it with `--runs 1`. Neither side's gate fails the run. Start it from Actions >
  compare > Run workflow.
- `ci/link_data.sh` links `~ci/ci-data/{svo,models,third_party/foxglove}` and a venv into the
  checkout, re-points the venv's editable install at it (`pip install -e . --no-deps`), and runs
  `npm ci --prefix web` with a cache in `~ci/ci-data/npm`. `--data-only` links `~ci/venv` and
  builds nothing.
- Venvs live in `~ci/venvs/<key>`. The key is the first 16 hex of a sha256 over `pyproject.toml`,
  `install/python_constraints.txt`, `scripts/setup_python.sh`, the three `install/` scripts it
  sources, `uname -m`, the `/etc/os-release` `VERSION_ID`, and the first line of
  `/etc/nv_tegra_release`. A pin change gets its own venv, so it never changes another branch's.
  - A missing key runs `scripts/setup_python.sh --no-recreate` with `AUTO_BATTLEBOT_VENV_DIR`
    set to that path, under `flock ~ci/venvs/.lock`, with the output in `~ci/venvs/<key>.log`.
    A full build downloads torch, so it adds minutes to that job.
  - `.complete` marks a finished build. A directory without it is deleted and rebuilt; a failed
    build is deleted and fails the step.
  - `~ci/venv` points at the last venv a job used. The 3 most recently used venvs stay
    (`CI_KEEP_VENVS`); older ones and failed builds are deleted. A venv is 2.8 GB on compute-1
    and 13 GB on megamind. The first builds took about 2 min and 8 min.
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

- `/etc/nftables.d/ci_egress.nft`: table `inet ci_egress`, output chain, `meta skuid != "ci"
  accept`, `lo` accept, `100.97.149.90 tcp 443` accept, then `drop` for RFC 1918, link-local,
  `100.64.0.0/10`, `fc00::/7` and `fe80::/10`. Load with `nft -f` on that file; never restart
  `nftables.service`, whose `flush ruleset` drops the tailscaled and Docker rules. Create `ci`
  before loading, since nft resolves `skuid` at load.
- L4T 5.15 lacks `CONFIG_NFT_REJECT`, so the rules `drop`: a blocked connection times out
  (`curl -m 5` exits 28).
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

`github-sync` (`home-apps-github-sync`) runs `auto_battlebot/ci/github_sync.py`:

- Mirrors every Forgejo branch except `ci/*`, plus new tags, to GitHub with a deploy key.
  Workflows that push a branch must name it `ci/<name>`.
- Triggers: the Forgejo webhook to `http://github-sync:8080/hook` (push, create, delete, pull
  request; HMAC `X-Forgejo-Signature`), on start, every 10 min, and 30 s after a failed run.
- `main` never force-pushes: a diverged GitHub `main` logs `error main` every run until Forgejo
  catches up. Other branches push with `--force-with-lease`. It deletes only GitHub branches it
  recorded in `/data/sync_state.json`; GitHub-only branches (`amro/playback`) stay.
- No GitHub ruleset. The only way left to diverge is GitHub's web UI; don't edit or merge there.
- Files in `~/home-apps/github-sync/`: `sync.env` (`FORGEJO_TOKEN` read-only, `WEBHOOK_SECRET`),
  `github_deploy_key`, `Dockerfile` (copy of `ci/github_sync.Dockerfile`), `github_sync.py`,
  `data/`. Deploy a change:
  ```bash
  scp auto_battlebot/ci/github_sync.py genericservername:home-apps/github-sync/github_sync.py
  ssh genericservername 'cd ~/home-apps && docker compose up -d --build github-sync'
  ssh genericservername 'docker logs home-apps-github-sync'
  ```
- Fork PRs on GitHub: read the whole diff first (`.forgejo/workflows/`, `scripts/`, `install/`,
  CMake, `conftest.py`), then `git fetch github pull/<N>/head:pr-<N>`, push it to `origin`, and
  open a Forgejo PR. GitHub marks the fork PR merged once `main` syncs.

## Forgejo setup

- Compose env beyond the defaults: SQLite, `ROOT_URL` with `/forgejo/`, `SSH_DOMAIN` and
  `SSH_PORT=2222`, `DISABLE_REGISTRATION`, `REQUIRE_SIGNIN_VIEW`, `actions ENABLED`,
  `DEFAULT_PRIVATE=private`, `webhook ALLOWED_HOST_LIST=github-sync`. Data in
  `~/home-apps/forgejo/data`, no backup: the dev box and GitHub hold the code.
- Caddy: `redir /forgejo /forgejo/ 301` and `handle_path /forgejo/*` to `forgejo:3000` with
  `flush_interval -1` (live logs) and a 200 MB body limit.
- Forgejo has its own login; the home-apps passcode does not cover it.
