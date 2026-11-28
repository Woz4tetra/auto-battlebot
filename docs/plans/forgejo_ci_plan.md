# Forgejo CI plan

This plan builds phase 5 of `docs/plans/verification_plan.md`: a tailnet-only Forgejo on
genericservername, a runner on the spare Orin NX, and status checks that the deploy script and the
agent read. It covers WP-V12, WP-V13 and WP-V14. The decisions behind it are Q8, Q15, Q22, Q23,
Q28 to Q31, Q38 to Q43 and Q54 in the verification plan's decision log. This plan does not revisit them.

Forgejo is the primary forge. Every push, PR, review and CI run happens there. `origin` on the dev
box points at Forgejo only. Forgejo runs `.forgejo/workflows/*.yml`, C++ and robot-side Python on
the Jetson and everything else on megamind ("CI split"), and stores a pass or fail status on the
commit.

GitHub is a public mirror with no runner. A home-apps service, `github-sync`, pushes every branch
except the runner's own `ci/*` branches to GitHub whenever Forgejo gets a push or merges a PR.

Forgejo going down blocks nothing that matters. It exists so I can review AI work in chunks as
PRs. At a competition I work on a local branch anyway and push when the tailnet is back, so
Forgejo gets no high-availability setup and no backup job.

## Status (2026-11-28)

WP-V12 is up except the landing tile and the README row: Forgejo 17.0.2 serves `/forgejo/`, SSH
on 2222 takes pushes, and `origin` points at Forgejo only. compute-1 runs the `jetson` runner
(`auto-battlebot-compute-1`) under systemd, `ci` egress-limited and tagged `tag:ci`. megamind
runs the `x86` runner.

Code written: `verify --target`/`--nightly`, the `jetson` and `gpu` markers, `scripts/lint
--strict/--only/--skip/--protocol-dump`, `verify.ci_clips`, `verify.ci_engines` with
`ci/build_engines.sh`, `push.yml`, `nightly.yml`, `auto_battlebot/ci/status.py`, the deploy
warning, `auto_battlebot/ci/forge.py`, and `auto_battlebot/ci/github_sync.py`. The playback
profiles list the `aarch64_sm87` engines beside the x86 ones. `github-sync` runs on
genericservername since 2026-11-28: its first reconcile fast-forwarded GitHub `main` from
be34af4c to 5bc5ed44, and a webhook test pushed and deleted a test branch within 5 s while a
`ci/` branch stayed off GitHub. Still on boxes and accounts: Jetson playback baselines, the
Forgejo `main` protection, the landing tile.

- The status client reads the forge URL and repo from `~/.config/auto-battlebot/forgejo.toml`, so
  the tailnet hostname stays out of the code.
- `ci/forgejo-runner.service` is the runner unit for both boxes; megamind adds
  `ci/forgejo-runner-x86-limits.conf` as a drop-in.

Facts this plan depends on, checked on 2026-11-26:

- home-apps runs as compose project `home-apps` from `~/home-app` on genericservername. Caddy
  (`home-apps-caddy`, host port 23100) is the only `tailscale serve` target. Apps mount at
  sub-paths with `handle_path`.
- The only host port besides Caddy's is `minecraft-server` on 25565. Forgejo SSH on 2222 becomes
  the second.
- genericservername: 8 cores, 23 GB RAM, 366 GB free on `/`.
- `scripts/install_jetson_ci.sh` already installs the toolchain on a Jetson: ZED SDK, LLVM,
  OpenCV with CUDA, the venv, PyTorch, Foxglove SDK, mcap CLI, taplo, PlatformIO and Node.
- Playback clips come from three recordings: 2.44 GB in total (`2026-05-02T10-06-06` 801 MB,
  `T11-45-08` 1,005 MB, `T14-12-27` 632 MB). `data/models/` holds 1.1 GB on the dev box.
- Latest releases: Forgejo 17.0.2 (15.0.12 was patched the same week) and forgejo-runner 13.2.2.

## How it fits together

![Machines and links](../diagrams/forgejo_ci_topology.svg)

There are three machines and one rule for each link:

- **Dev box to Forgejo.** `git push` goes to `origin`, which is Forgejo over SSH on
  genericservername's tailnet IP, port 2222. The dev box never pushes to GitHub. API calls (agent report-back and
  the deploy check) go over HTTPS through `tailscale serve` and Caddy.
- **Runner to Forgejo.** The runner long-polls Forgejo over HTTPS and only makes outbound
  connections. Nothing on the Jetson listens for Forgejo, so the Jetson needs only Tailscale and
  no open ports.
- **Runner to the robot network.** There is no route. The `ci` user cannot reach
  `10.42.42.0/24`.
- **Forgejo to GitHub.** Forgejo calls `github-sync` over the compose network. `github-sync`
  fetches from Forgejo and pushes to GitHub with a deploy key. It is the only writer to GitHub.

## How one push runs

![One push, start to finish](../diagrams/forgejo_ci_push_run.svg)

1. `git push` updates Forgejo. Off the tailnet the push fails and the commits stay local until the
   next push. Forgejo also calls the `github-sync` webhook, which mirrors the branch to GitHub
   ("GitHub mirror").
2. Forgejo reads `.forgejo/workflows/` at the pushed sha. `push.yml` matches `on: push`. A new push
   to the same branch cancels the older run, which is Forgejo's default for `on: push`.
3. Forgejo queues one job with `runs-on: jetson` and sets the commit status to pending.
4. The runner is idle at capacity 1, gets the job on its next poll, and runs the steps as `ci` in
   a fresh directory:
   1. Check out the sha with `git fetch --depth=1`.
   2. `ci/link_data.sh`: symlink `~ci/ci-data/svo` and `~ci/ci-data/models` into `data/` and
      `~ci/venv` to `venv/`, then point the venv's editable install at this checkout.
   3. `python -m auto_battlebot.verify.ci_clips check`: sha256 of every clip against the
      committed manifest. A missing or changed clip fails the job with "run clip sync".
   4. `ci/build_engines.sh`: look up each engine in `~ci/ci-data/engines/` under the key
      `<onnx sha256>_trt<version>`. On a miss, build it with this box's TensorRT 10.3 and store it.
   5. `scripts/verify --fast`
5. The runner streams each step's log to Forgejo while it prints, then reports the result.
   Forgejo sets the commit status to success or failure with a link to the run page.
6. The UI, `scripts/deploy_to_jetson.sh` and the agent read that status.

Nightly runs `nightly.yml` from `main` with the same setup steps, then `scripts/verify --playback
--realtime` and, once nav plan WP-14 lands, `--sim`. Forgejo only runs `schedule` workflows from
the default branch, so a nightly change needs to be merged to `main` before it runs.

## What the UI looks like

These are mockups drawn for this plan, not screenshots of a running instance. The layout follows
Forgejo's Actions pages. The commit messages are real; the statuses, timings and test failure are
invented. Real timings come from WP-V13.

**Commit list.** Each commit gets a status icon. Clicking it opens the check list, and Details
links to the run.

![Commit list with status icons](assets/forgejo_ci/mock_commits.png)

**Actions tab.** Every run of every workflow, newest first, filterable by workflow, event, status
and actor. "Run workflow" starts a `workflow_dispatch` workflow by hand.

![Actions run list](assets/forgejo_ci/mock_actions.png)

**A failed run.** Jobs are on the left and steps on the right. The failed step opens with its log.
Later steps show as skipped. Re-run all jobs runs the same sha again. The agent's report-back
links to this page.

![Failed run with step log](assets/forgejo_ci/mock_run.png)

**Runner admin.** Site administration > Actions > Runners shows whether the Jetson is idle,
active or offline, plus its version and labels.

![Runner management](assets/forgejo_ci/mock_runners.png)

## WP-V12: Forgejo on genericservername

Done when a push over tailnet SSH lands, `/forgejo/` serves the UI, and the landing page has the
tile.

### Compose service

Add to `~/home-app/docker-compose.yml` and add `forgejo` to Caddy's `depends_on`:

```yaml
  forgejo:
    image: codeberg.org/forgejo/forgejo:17
    container_name: home-apps-forgejo
    restart: unless-stopped
    environment:
      - USER_UID=1000
      - USER_GID=1000
      - FORGEJO__database__DB_TYPE=sqlite3
      - FORGEJO__server__ROOT_URL=https://genericservername.<tailnet>.ts.net/forgejo/
      - FORGEJO__server__HTTP_PORT=3000
      - FORGEJO__server__SSH_DOMAIN=<genericservername-tailnet-ip>
      - FORGEJO__server__SSH_PORT=2222
      - FORGEJO__service__DISABLE_REGISTRATION=true
      - FORGEJO__service__REQUIRE_SIGNIN_VIEW=true
      - FORGEJO__actions__ENABLED=true
      - FORGEJO__repository__DEFAULT_PRIVATE=private
      - FORGEJO__webhook__ALLOWED_HOST_LIST=github-sync
    volumes:
      - ./forgejo/data:/data
    ports:
      - "<genericservername-tailnet-ip>:2222:22"
    expose:
      - "3000"
```

- The volume follows the home-apps `./<app>/data` convention instead of the `data/forgejo` path
  in the verification plan.
- Forgejo keeps its own login. The home-apps `SESSION_SECRET` passcode does not cover it, so the
  service does not get `env_file: .env`.
- Binding to the tailnet IP needs Tailscale up before Docker starts the container. If the bind
  fails at boot, add `After=tailscaled.service` to `deploy/home-apps.service`.
- Pin the major version. Check https://forgejo.org/releases/ for the current LTS line when
  installing, and use that instead of 17 if it is older but still supported.

### Caddy

Add next to the other apps in `caddy/Caddyfile`:

```
redir /forgejo /forgejo/ 301

handle_path /forgejo/* {
	request_body {
		max_size 200MB
	}
	reverse_proxy forgejo:3000 {
		flush_interval -1
	}
}
```

`handle_path` strips `/forgejo`, so Forgejo sees `/`. Its links stay correct because `ROOT_URL`
contains the prefix. `flush_interval -1` keeps live run logs from arriving in chunks. The body
limit covers pushes over HTTP if one is ever needed. Normal pushes use SSH.

### Landing tile and README

- Add a Forgejo card to `caddy/site/index.html` with its own accent. The settings page picks it
  up.
- Add a `/forgejo/` row to the home-apps README table, plus a short "Forgejo SSH 2222" note next
  to the Minecraft port exception.

### First-time setup

```bash
cd ~/home-app && docker compose up -d forgejo caddy
docker exec -u git home-apps-forgejo forgejo admin user create \
  --admin --username <user> --email <email> --random-password
```

1. Log in at `/forgejo/`, change the password, add the dev box's SSH public key.
2. Create an empty private repo `auto-battlebot`.
3. Push every branch once from the dev box: `git push forgejo:beb/auto-battlebot.git --all`.

### Remotes

`origin` is Forgejo for fetch and push. `github` stays for reading the mirror and fork PRs, with
pushes disabled so nothing on the dev box can write to GitHub. Switched 2026-11-28:

```bash
git config --unset-all remote.origin.pushurl
git remote set-url origin forgejo:beb/auto-battlebot.git
git remote add github git@github.com:Woz4tetra/auto-battlebot.git
git remote set-url --push github DISABLED
git fetch origin
```

- Branch upstreams name `origin`, so they follow the new URL with no `git branch -u`.
- `forgejo` is the `~/.ssh/config` host alias for `<genericservername-tailnet-ip>:2222`.
- Check: `git remote -v` shows Forgejo for both `origin` lines and `DISABLED` as `github`'s push.

If `forgejo/data` is lost, recreate the repo and push every branch from the dev box again. The
dev box and GitHub both hold the code; only PR discussion and run history are lost.

## WP-V13: CI Jetson and runner

Done when a push runs `--fast` on the Jetson and the commit turns green, and nightly runs
`--playback` there.

### Box setup

1. Flash the spare Orin NX to JetPack 6.2.1 / L4T R36.4, the JetPack 6 release the install
   scripts accept and the one the ZED Box Mini runs. Done: `auto-battlebot-compute-1` runs
   R36.4.4, CUDA 12.6, TensorRT 10.3, ZED SDK 5.2.3.
2. Install Tailscale and join the tailnet.
3. Sync the repo with `scripts/deploy_to_jetson.sh <host> --sync-only`, then run
   `scripts/install_jetson_ci.sh` on the box. `ccache` is in `install/jetson_packages.txt` since
   c857b071. A tool still missing after the install is a bug in the install scripts, so fix them
   there and not on the box.
4. Create the `ci` user: no sudo, no SSH keys, no tokens in its home.
5. Confine `ci`'s egress. Jobs run any code pushed to Forgejo, so `ci` reaches Forgejo and the
   public internet (FetchContent, pip, npm) and nothing else: no home LAN, no
   robot network (10.42.42.0/24), no other tailnet device. Put a table of its own in
   `/etc/nftables.d/ci_egress.nft` and include it from `/etc/nftables.conf`. Load it with
   `nft -f` on that file, never by restarting `nftables.service`, whose `flush ruleset` also
   drops the rules tailscaled added. Create the `ci` user first, because nft resolves `skuid`
   names at load:
   ```
   table inet ci_egress {
     chain output {
       type filter hook output priority 0; policy accept;
       meta skuid != "ci" accept
       oifname "lo" accept
       ip daddr 100.97.149.90 tcp dport 443 accept
       ip daddr { 10.0.0.0/8, 172.16.0.0/12, 192.168.0.0/16, 169.254.0.0/16, 100.64.0.0/10 } drop
       ip6 daddr { fc00::/7, fe80::/10 } drop
     }
   }
   ```
   The rules `drop` because the L4T 5.15 kernel is built without `CONFIG_NFT_REJECT`, so nft
   refuses `reject` with "No such file or directory". A blocked connection times out instead of
   failing at once; `curl -m 5` exits 28.
   DNS still works: `ci` asks systemd-resolved on 127.0.0.53, and resolved forwards to MagicDNS as
   its own user.
6. Tag the box `tag:ci` in Tailscale so a job with root on the box still reaches only Forgejo.
   Done 2026-11-27 in the admin console's visual policy editor, which writes grants:
   ```json
   "tagOwners": { "tag:ci": ["autogroup:admin"] },
   "hosts": { "genericservername": "100.97.149.90" },
   "grants": [
     { "src": ["autogroup:member"], "dst": ["*"], "ip": ["*"] },
     { "src": ["tag:ci"], "dst": ["genericservername"], "ip": ["tcp:443"] }
   ]
   ```
   - Definitions, Tags: `ci`. Definitions, Hosts: `genericservername`.
   - The allow-all rule's source went from `*` to `autogroup:member`, which excludes tagged
     devices. Members can still SSH in.
   - Machines, Edit ACL tags: `tag:ci` on compute-1.
   - Checked from compute-1 as `ben`: Forgejo returns 200; megamind:22 and
     genericservername:22 time out.

### Runner

Runner v13 with Forgejo 17 drops `forgejo-runner register`. Site administration, Actions,
Runners, Create new runner shows a UUID and a 40-character token once, and both go into
`config.yml`. Passing that token to `register` fails with "runner registration token not found".

```bash
sudo -u ci -i
cd ~/runner
curl -fLO https://code.forgejo.org/forgejo/runner/releases/download/v13.2.2/forgejo-runner-13.2.2-linux-arm64
sha256sum forgejo-runner-13.2.2-linux-arm64   # compare with the release page
install -m 755 forgejo-runner-13.2.2-linux-arm64 ~/bin/forgejo-runner
~/bin/forgejo-runner generate-config > ~/runner/config.yml
chmod 600 ~/runner/config.yml
```

In `config.yml` set:

```yaml
runner:
  capacity: 1
  timeout: 90m
  labels:
    - jetson:host
  envs:
    CCACHE_DIR: /home/ci/ci-data/ccache
    CMAKE_CXX_COMPILER_LAUNCHER: ccache
    CMAKE_C_COMPILER_LAUNCHER: ccache

server:
  connections:
    forgejo:
      url: https://genericservername.tail291fd.ts.net/forgejo/
      uuid: <UUID from Create new runner>
      token: <token from Create new runner>
```

The runner on compute-1 is named `auto-battlebot-compute-1`. `forgejo-runner daemon --config
~/runner/config.yml` logged "declared successfully" with labels `[jetson]` on 2026-11-27.

- `capacity: 1` lets one job use the whole 16 GB box. Other runs wait in Forgejo's queue.
- `jetson:host` runs steps on the box itself with no container, which keeps CUDA, TensorRT and
  the ZED SDK visible.
- A fresh checkout per job means a full C++ build each time. ccache in `ci-data` keeps that build
  under control. Measure a cold and a warm build and record both in the outcome.

Run the runner as a systemd system unit with `User=ci`, `Restart=always`,
`After=network-online.target tailscaled.service`, `ExecStart=/home/ci/bin/forgejo-runner daemon
--config /home/ci/runner/config.yml`.

### CI data

```
~ci/ci-data/
  svo/NHRL_2026-05-02/*.svo2       the three clip recordings, 2.44 GB
  models/                          ONNX files only, no x86 engines
  engines/<onnx sha256>_trt<ver>/  engines built on this box
  ccache/
```

- **Clip manifest.** New module `auto_battlebot/verify/ci_clips.py` and committed
  `auto_battlebot/verify/ci_clips.json`. `write` hashes every recording that
  `playback_clips.toml` uses. `check` compares the files in `data/` with the manifest. `sync
  <host>` rsyncs missing or changed recordings and ONNX files to `ci@<host>:ci-data/`. Tests go in
  `auto_battlebot/verify/tests/test_ci_clips.py`.
- **Engines.** `ci/build_engines.sh` hashes each ONNX file that a CI config references. On a cache
  miss it calls the YOLO and DeepLab export CLIs built on `auto_battlebot/tensorrt_build.py`,
  writing into the cache directory, then symlinks the cached engine under the name the config
  expects. Engines are never copied between boxes.
- **Baselines.** `playback_baselines.json` holds x86 hashes. Record lockstep and real-time
  baselines on the CI Jetson with `python -m auto_battlebot.verify.playback baseline` and commit
  them under the Jetson's machine class (`playback machine` prints it). This is step 2 of the
  verification plan's next steps.

### Workflows

The workflows share one reusable workflow, `.forgejo/workflows/verify.yml` (`on: workflow_call`),
which takes `runs-on` and the `scripts/verify` arguments as inputs and runs checkout,
`ci/link_data.sh` and `scripts/verify`. The Jetson job adds `ci_clips check` and
`ci/build_engines.sh` before `verify`. Forgejo reads a called workflow from the server, so it
works before anything is checked out; a local composite action would not.

`.forgejo/workflows/push.yml`:

```yaml
name: push
on: push
jobs:
  jetson:
    uses: ./.forgejo/workflows/verify.yml
    with:
      runs-on: jetson
      args: --fast --target jetson
  x86:
    uses: ./.forgejo/workflows/verify.yml
    with:
      runs-on: x86
      args: --fast --target x86
```

`.forgejo/workflows/nightly.yml`:

```yaml
name: nightly
on:
  schedule:
    - cron: "0 3 * * *"
  workflow_dispatch:
jobs:
  changed:
    runs-on: jetson
    outputs:
      run: ${{ steps.check.outputs.run }}
    steps:
      - id: check
        env:
          SHA: ${{ github.sha }}
          EVENT: ${{ github.event_name }}
        run: |
          last=$(cat ~/ci-data/nightly_last_sha 2>/dev/null || true)
          if [ "$EVENT" = workflow_dispatch ] || [ "$SHA" != "$last" ]; then
            echo "run=true" >> "$FORGEJO_OUTPUT"
          else
            echo "main unchanged since nightly of $last; skipping"
            echo "run=false" >> "$FORGEJO_OUTPUT"
          fi
  jetson:
    needs: changed
    if: needs.changed.outputs.run == 'true'
    uses: ./.forgejo/workflows/verify.yml
    with:
      runs-on: jetson
      args: --nightly --playback --target jetson
  x86:
    needs: changed
    if: needs.changed.outputs.run == 'true'
    uses: ./.forgejo/workflows/verify.yml
    with:
      runs-on: x86
      args: --nightly --target x86
  record:
    needs: [changed, jetson, x86]
    if: always() && needs.changed.outputs.run == 'true'
    runs-on: jetson
    steps:
      - run: echo "${{ github.sha }}" > ~/ci-data/nightly_last_sha
```

- Nightly runs only when `main` moved since the last nightly. `schedule` runs on the default
  branch's head, so `github.sha` is current `main`. The `changed` job compares it with
  `~ci/ci-data/nightly_last_sha` on the Jetson and skips every other job when they match.
  `workflow_dispatch` always runs.
- `record` writes the sha after both jobs finish, pass or fail, so a red nightly is not rerun on
  the same commit. GPU tests deferred by a busy queue (see "CI split") wait for the next nightly
  that runs, or a `workflow_dispatch`.
- Check on the first run that Forgejo 17 honours job `outputs`, `needs` and `if` on a job that
  calls a reusable workflow. If not, the gate moves into `verify.yml` as its first step.

- The checkout step is plain `git`, not `actions/checkout`. `actions/checkout@v4` builds its
  clone URL from the host alone and drops the `/forgejo/` sub-path, so it fetched
  `https://genericservername.tail291fd.ts.net/beb/auto-battlebot/` and got "repository not found"
  (smoke run 1, 2026-11-27). The `git` step passed in `.forgejo/workflows/smoke.yml` (600dd449).
  `github.token` is the per-job token Forgejo issues, masked in the log.
- A fresh checkout has no `venv/`, and building one per job costs minutes, so `ci` keeps one
  venv at `~ci/venv` that `ci/link_data.sh` links in. Rebuild it with
  `scripts/setup_python.sh` when `pyproject.toml` changes; a stale venv fails the job at import.
- The venv installs the project with `pip install -e`, so `auto_battlebot` imports from the tree
  the venv was last pointed at. Without a re-point, every job tests the Python of whichever
  checkout built `~ci/venv`. After linking, `ci/link_data.sh` runs
  `venv/bin/pip install -e . --no-deps` in the job's checkout, which takes a few seconds and
  installs no dependencies. `capacity: 1` keeps two jobs from re-pointing the shared venv at once.
  The first job step after it checks the import:
  `venv/bin/python -c "import auto_battlebot, sys; sys.exit(not auto_battlebot.__file__.startswith('$PWD'))"`.
- A fresh checkout also lacks the other untracked inputs `scripts/verify` reads:
  `third_party/foxglove` and `web/node_modules`. `ci/link_data.sh` links
  `~ci/ci-data/third_party/foxglove` and runs `npm ci --prefix web --cache ~ci/ci-data/npm`.
- 03:00 is server time (UTC unless set). No DST transition falls at 03:00 UTC.

### CI split: Jetson and megamind

Only C++ and the Python that runs on the robot needs the Jetson. Everything else runs on
megamind, which has an NVIDIA GPU, x86 TensorRT 10.14, `mujoco`, the datasets and the tailnet.
GitHub gets no runner: a GitHub self-hosted runner on a public repo runs fork PRs' code, and a
Forgejo runner only runs what I push to Forgejo or open as a Forgejo PR.

| Suite | Jetson (`jetson`) | megamind (`x86`) | Dev box |
|---|---|---|---|
| gtest, debug build | push | | yes |
| `--playback` lockstep | nightly | | yes |
| `--realtime` | nightly | | yes |
| pytest marked `jetson` | push | push | yes |
| every other pytest | | push | yes |
| pytest marked `slow` | nightly | nightly | full runs |
| pytest marked `gpu` | nightly | nightly, GPU queue idle | full runs |
| pytest synthetic (Python 3.11) | | push | yes |
| firmware native | | push | yes |
| web check and vitest | | push | yes |
| lint formatters, ruff, taplo, prettier, comment budget | | push, `--dry-run` | yes, apply |
| lint `protocol.ts` | push, `--dry-run` | | yes, apply |
| release build of every target | nightly | | |
| clean build (`build-test/` removed, FetchContent rerun) | nightly | | |
| gtest under ASan (`AUTO_BATTLEBOT_SANITIZER=address`) | nightly | | |

Push covers what a commit breaks and answers the same way every run. Nightly takes what is slow,
noisy or GPU-heavy: `--realtime` compares against A/A bounds that box load moves, the `slow`
tests take over 5 s each, an engine build takes minutes of GPU, and clean, release and ASan
builds catch what the cached debug build hides. A nightly failure that can have a push-time test
gets one.

**`scripts/verify --target jetson|x86`.** Picks the suites in the table and adds the pytest
`-m` expression. With no `--target`, `verify` runs everything, as now. `--nightly` adds the
nightly rows for the target. In CI, lint runs `--dry-run`: a job checks the commit as pushed
and never reformats its own checkout. `protocol.ts` needs `build/remote_protocol_dump`, so the
Jetson job builds that one target into `build/` before lint.

**Markers**, registered in `pyproject.toml` beside `slow`:

- `jetson`: also run on the Jetson. megamind runs it too, so the module is covered on aarch64
  and x86. Push expression on the Jetson: `-m "jetson and not slow and not gpu"`; on megamind:
  `-m "not slow and not gpu"`.
- `gpu`: needs a CUDA device for more than a smoke check. Nightly only.

`jetson` candidates, from what runs on the box:

- `auto_battlebot/tensorrt_build.py`
- `training/yolo/convert_to_tensorrt.py`, `training/deeplab/convert_to_tensorrt.py`, also `gpu`
  for the real engine build
- `auto_battlebot/perception/` modules that load TensorRT engines
- `service/dashboard_kiosk.py`, which the kiosk unit runs with the system `/usr/bin/python3 -I`
- `auto_battlebot/verify/` playback tests
- Every Python entry point named by `service/*.service`, `scripts/deploy_to_jetson.sh` and the
  `install/*.sh` scripts. A grep over those lists the rest before the markers go in.

**megamind runner.** Same setup as compute-1 (box setup steps 3 to 5, runner, systemd unit)
with label `x86:host`, with these differences:

- No `tag:ci`: megamind is my workstation and shared out, and the tag would drop my own access.
  The `ci` nftables egress table still keeps jobs off the LAN and the tailnet.
- The unit runs in a slice that caps it beside training: `CPUQuota=1600%`, `MemoryMax=32G`,
  `IOWeight=10`. A YOLO run's speed depends on the `.npy` cache staying in page cache, and the
  memory cap limits how much of it a CI job can evict. At `CPUQuota=400%` the x86 push job was
  throttled in 40% of scheduling periods (4,015 of 9,943) and `lint --quick` took 257 s, against
  7 s on the dev box (2026-11-27, tasks 21 and 24).
- `gpu` tests run only when `training/gpu_queue.py status --json` shows no running job. When it
  does, the step prints "gpu tests deferred: queue busy" and passes.
- Its own `~ci/venv` from `scripts/setup_python.sh`, x86 torch and TensorRT included, and its own
  ccache.
- `nftables.service` stays disabled: its `flush ruleset` drops the rules Docker added.
  `ci-egress.service`, a oneshot unit ordered before `forgejo-runner.service`, loads
  `/etc/nftables.d/ci_egress.nft` with `nft -f`.
- megamind runs Tailscale without MagicDNS, so `/etc/hosts` maps
  `genericservername.tail291fd.ts.net` to `100.97.149.90`.
- Build `~ci/venv` with `PATH`, `CUDA_ROOT` and `CPATH` pointing at `/usr/local/cuda`. Without
  them the pycuda wheel build fails on `cuda.h`.
- Tests that run Warp on CUDA carry the `gpu` marker. On the first run with an empty Warp kernel
  cache, two `mujoco_warp` collision kernels were still compiling after 60 minutes under
  `CPUQuota=400%` (2026-11-27, task 21).

**Merge gate.** Forgejo's `main` protection requires one status per job, `push / verify jetson (push)`
and `push / verify x86 (push)` ("Forgejo merge gate" below). Forgejo expands each reusable
workflow call into its own job keyed `verify`, and names a repeat `verify-1` in whichever order it
expands them, so `verify.yml` names the job `verify ${{ inputs.runs-on }}` to keep the status
name tied to the box. The caller jobs `jetson` and `x86` are placeholders that wait on the
expanded job and run nothing.

**Failures this split resolves**, from push run 3 on compute-1 (2026-11-27):

- `mujoco` is x86 only (`pyproject.toml:46`); its importing tests move to megamind.
- `training/synthetic/` imports `tomllib` and needs 3.11; it moves to megamind.
- Lint applied fixes in the job's checkout and failed on a missing `remote_protocol_dump`.

Still Jetson work: add `ci` to the `zed` group (`/usr/local/zed` is `ben:zed 0770`, so the probe
built `BUILD_WITH_ZED=OFF`), `ffmpeg` in `install/jetson_packages.txt`, and the unused
`mcap_recorder` parameter in `src/rgbd_camera/config.cpp:61` that fails `-Werror` without ZED.

## WP-V14: deploy warning and report-back

Done when a nightly has run, `deploy_to_jetson.sh` warns on a red commit, and the agent reports a
red run with the failing step.

![Consumers of CI status](../diagrams/forgejo_ci_report_back.svg)

### Status client

New module `auto_battlebot/ci/status.py`, stdlib `urllib` only:

```bash
python -m auto_battlebot.ci.status HEAD            # prints state + run URL, exit 0/1/2/3
python -m auto_battlebot.ci.status --wait HEAD     # polls every 30 s, stops at 45 min
```

- It reads `GET /api/v1/repos/<user>/auto-battlebot/commits/<sha>/status`, which returns the
  combined state plus each status's `target_url`.
- Exit codes: 0 success, 1 failure, 2 pending or no status, 3 unreachable or dirty tree.
- Token: `~/.config/auto-battlebot/forgejo_token`, a Forgejo access token with
  `write:repository` so `forge.py` can open PRs ("Agent report-back"). It lives outside the
  repo, like other runtime state.
- On failure it prints the run URL. Printing the failed step name and its last 40 log lines needs
  a job-log API. Check whether Forgejo 17 has one during WP-V14. If it does not, the report gives
  the run URL only.
- Tests in `auto_battlebot/ci/tests/test_status.py` against a stub HTTP server: each state, an
  unknown sha, a timeout.

### Deploy warning

`scripts/deploy_to_jetson.sh` runs `ci.status HEAD` once with a 5 s timeout before rsync. On
anything other than success it prints one `WARNING:` line saying why (red, pending, dirty tree,
HEAD not pushed, Forgejo unreachable) and continues. It never refuses (Q42).

### Forgejo merge gate

Work reaches `main` through a Forgejo PR. I review an agent's branch there as one chunk, and the
PR merges once both jobs pass.

- **Branch protection** on `main` in Forgejo: no direct pushes, require a PR, require status
  checks `push / verify jetson (push)` and `push / verify x86 (push)`, admin may bypass. The bypass covers a hotfix pushed
  from the pits once back on the tailnet.
- **Merge style.** Any of Forgejo's merge buttons works. The merge happens on Forgejo, so the sha
  that nightly tests, that `deploy_to_jetson.sh` checks, and that `github-sync` mirrors is the
  same sha.
- **PRs on a fresh push.** `push.yml` runs on every branch push, so a PR's head already has its
  statuses when the PR opens. No `pull_request` trigger is needed.

### GitHub mirror

`github-sync`, a home-apps service on genericservername, mirrors Forgejo to GitHub. It replaces
`relay.py`: GitHub no longer gets statuses, since nothing merges there.

- **What syncs.** Every Forgejo branch except `ci/*`, plus tags. Workflows that push a branch
  (baseline updates, engine bumps) must name it `ci/<something>`. That prefix is the only rule,
  so the webhook path and the reconcile path agree without reading who pushed.
- **When.** A Forgejo repo webhook calls `http://github-sync:8080/hook` on push, branch create,
  branch delete and pull request events. Any event is a doorbell: the service runs one full
  reconcile, so a merged PR (which also pushes `main`) and a plain push take the same path. It
  also reconciles on start and every 10 minutes (`INTERVAL_S`), which heals hooks missed while the
  container was down. A reconcile that cannot run (Forgejo still starting) retries after 30 s
  (`RETRY_S`).
- **Reconcile.** In a bare clone at `/data/repo.git`:
  1. Fetch Forgejo's heads and tags with `--prune` into `refs/forgejo/heads/*` and
     `refs/forgejo/tags/*`, authenticating with `FORGEJO_TOKEN` as an HTTP Basic header.
  2. `git ls-remote --heads --tags` on GitHub.
  3. Push each non-`ci/*` branch that differs. `main` pushes without force, so a diverged GitHub
     `main` fails loudly in the log and is never overwritten. Other branches push with
     `--force-with-lease=<branch>:<github sha>`, since agent branches get rebased.
  4. Delete a GitHub branch only if `/data/sync_state.json` shows `github-sync` pushed it (or
     found it equal to Forgejo), Forgejo no longer has it, and GitHub still has the recorded sha.
     Branches that exist only on GitHub, like `amro/playback`, are never touched.
  5. Push new tags without force. A tag that already exists on GitHub is left as is.
- **Why not Forgejo's push mirror.** The built-in push mirror runs `git push --mirror`, which
  would also send `ci/*` branches and delete GitHub refs Forgejo lacks.
- **Code.** `auto_battlebot/ci/github_sync.py`, stdlib plus the `git` CLI, no `auto_battlebot`
  imports, so the container mounts the one file. It checks the webhook's `X-Forgejo-Signature`
  HMAC (sha256) against `WEBHOOK_SECRET` and answers 403 otherwise; `GET /healthz` answers 200.
  Tests in `auto_battlebot/ci/tests/test_github_sync.py` run against two local bare repos
  standing in for the forges: a branch and tag push with a `ci/*` branch skipped, a rebased
  branch, a diverged `main` refused, a Forgejo branch deletion, a GitHub-only branch left alone,
  webhook signatures, and the retry on an unreachable Forgejo.
- **Credentials.** Both in `~/home-app/github-sync/sync.env` (`chmod 600`), not the shared
  home-apps `.env`:
  - `FORGEJO_TOKEN`: a Forgejo access token with only `read:repository`, for the fetch over
    `http://forgejo:3000`.
  - `WEBHOOK_SECRET`: the same string as the Forgejo webhook's secret.
  - The GitHub side is a deploy key with write access on `Woz4tetra/auto-battlebot` only, mounted
    read-only at `/run/secrets/github_deploy_key`. A deploy key reaches one repo, which is less
    than a fine-grained PAT can.
- **Compose service.** `python:3.12-slim` has no `git`, so `ci/github_sync.Dockerfile` adds `git`
  and `openssh-client`. Both files are copies of the repo's:
  ```bash
  scp auto_battlebot/ci/github_sync.py genericservername:home-app/github-sync/github_sync.py
  scp ci/github_sync.Dockerfile genericservername:home-app/github-sync/Dockerfile
  ssh genericservername 'cd ~/home-app && docker compose up -d --build github-sync'
  ```
  ```yaml
    github-sync:
      build: ./github-sync
      container_name: home-apps-github-sync
      restart: unless-stopped
      depends_on:
        - forgejo
      command: ["python", "-u", "/app/github_sync.py"]
      env_file: ./github-sync/sync.env
      environment:
        - FORGEJO_URL=http://forgejo:3000
        - FORGEJO_REPO=beb/auto-battlebot
        - GITHUB_REMOTE=git@github.com:Woz4tetra/auto-battlebot.git
        - SKIP_PREFIX=ci/
      volumes:
        - ./github-sync/github_sync.py:/app/github_sync.py:ro
        - ./github-sync/github_deploy_key:/run/secrets/github_deploy_key:ro
        - ./github-sync/data:/data
      expose:
        - "8080"
  ```
  `/data` holds the bare clone, `sync_state.json` and `known_hosts` (GitHub's host key, accepted
  on first connect). `github-sync/.gitignore` keeps the key, `sync.env` and `data/` out of the
  home-apps repo. On start the log prints `mirroring beb/auto-battlebot to
  git@github.com:Woz4tetra/auto-battlebot.git`, then one `<branch> <old sha> -> <new sha>`,
  `delete <branch>`, `tag <name> -> <sha>` or `error ...` line per action. Skipped `ci/*`
  branches print nothing.
- **No GitHub ruleset.** I am the only writer, and the dev box cannot push to GitHub ("Remotes"),
  so nothing restricts GitHub itself. The one way left to diverge is GitHub's web UI (merge
  button, file editor). A diverged `main` stops mirroring with `error main` in the log until I
  push the same commits to Forgejo; a diverged branch gets overwritten by Forgejo's copy on the
  next reconcile. Don't change code on GitHub.
- **Fork PRs on GitHub.** Read the whole diff first, mainly `.forgejo/workflows/`, `scripts/`,
  `install/`, CMake files, `conftest.py` and test fixtures, since `scripts/verify` runs all of
  them. Then bring it to Forgejo as a PR:
  ```bash
  git fetch github pull/<N>/head:pr-<N>
  git push origin pr-<N>
  ```
  Open a Forgejo PR from `pr-<N>`. Once it merges, `github-sync` pushes `main` and GitHub marks
  the fork PR merged, because its head commit is now on `main`.

### Agent report-back

Add to the root `CLAUDE.md` under Validation: after a push the user asked for, run
`python -m auto_battlebot.ci.status --wait HEAD` and report the result with the run URL. A red run
reopens the task. The agent still pushes only when asked.

Agents open PRs on Forgejo. `gh pr create` targets GitHub, where nothing merges, so the root
`CLAUDE.md` says to use `python -m auto_battlebot.ci.forge pr create` instead. That needs `pr
create`, `pr view` and `pr list` subcommands in `forge.py` beside `run list` and `run view`,
calling `POST /repos/{owner}/{repo}/pulls` with the `write:repository` token from "Status
client".

## PR reviewer (later)

An agentic reviewer on megamind reads each Forgejo PR and leaves review comments. It replaces the
`verifier` agent and the Stop hook, which were removed 2026-11-28 (verification plan Q55). This
section fixes the interfaces; the build is a later work package.

- **Runtime.** opencode on megamind, driving an open-weight model served locally on the A6000.
  Model choice, serving stack and context size get picked when the work package starts.
- **Trigger.** A Forgejo repo webhook on `pull_request` (opened, synchronized) and on a PR comment
  that asks for a re-review. A comment trigger lets me re-run it without a push.
- **Input.** The PR diff, the base and head shas, the PR description, and the root and
  per-directory `CLAUDE.md` files the diff touches. It reads the checkout at the head sha and may
  run `scripts/verify --changed` there. It never pushes.
- **Output.** One Forgejo review per run, with inline comments anchored to file and line, through
  `POST /repos/{owner}/{repo}/pulls/{index}/reviews`. Review state `COMMENT`, never `APPROVE` or
  `REQUEST_CHANGES`, so the merge gate stays the two CI statuses and my own read.
- **Isolation.** It runs pushed code, so it gets the same treatment as the `x86` runner: its own
  unprivileged user, the `ci_egress` nftables rules, a capped systemd slice, and the GPU queue
  check from "CI split", so it waits while `training/gpu_queue.py status --json` shows a running
  job.
- **Token.** A Forgejo bot account with write access on `beb/auto-battlebot` only, so its
  comments carry its own name.

Open for that work package: which model, how it handles a diff larger than its context, and
whether it reruns automatically on every push to the PR or only on request.

## Risks

| Risk | What happens | Mitigation |
| --- | --- | --- |
| Forgejo down or dev box off the tailnet | Push fails; no PRs, CI or GitHub sync | Work on a local branch and push when it is back. Nothing at a competition depends on Forgejo |
| `github-sync` down or a webhook lost | GitHub lags Forgejo | 10-minute reconcile timer. Only the public mirror is late |
| GitHub diverges through its web UI | `main` stops mirroring; a branch edit is overwritten | `main` never force-pushes and the log names the sha. Don't edit or merge on GitHub |
| A workflow pushes a branch without the `ci/` prefix | It lands on GitHub | Review `.forgejo/workflows/` in the PR; the prefix rule is in this plan and `github_sync.py`'s tests |
| Jetson offline | Runs stay queued, statuses stay pending | Runner admin page shows offline. Deploy warns "pending" |
| Fork PR code runs on the box | A fork PR brought to Forgejo runs its own scripts as `ci` | Read the diff before pushing. `ci` egress and `tag:ci` keep it off the LAN and tailnet |
| Cold C++ build on the Orin NX | Push runs are slow | ccache in `ci-data`. Measure both builds in WP-V13 |
| Clip drift | `--playback` compares against the wrong frames | Manifest check fails the job before any test runs |
| Engine built on the wrong TensorRT | Engine load fails | Cache key includes the TensorRT version |
| 16 GB on one box | Parallel suites run out of memory | `capacity: 1`. `VERIFY_JOBS` lowers the build jobs if needed |

## Open questions

1. Does Forgejo 17 have an API for a job's step logs? If not, report-back links the run only.
2. `--hil` is listed as on demand in the verification plan's schedule, but the CI Jetson has no
   route to the robot network, and HIL needs the user driving the robot. Proposal: HIL stays a
   dev-box command from phase 6 and is not a CI workflow.
3. Forgejo major: 17 or the current LTS line.
4. Does Forgejo 17's push mirror take a branch filter? If it can skip `ci/*` without `--mirror`
   deleting GitHub-only refs, it replaces `github-sync`.

## Next steps

1. WP-V12: add the Forgejo tile to `caddy/site/index.html` and the row to the home-apps README.
2. WP-V13: fix the push run 3 failures (`zed` group, `ffmpeg`, `config.cpp:61`), write
   `verify --target`/`--nightly`, the `jetson` and `gpu` markers, `ci_clips.py`,
   `ci/build_engines.sh` and `nightly.yml`, record Jetson baselines.
3. WP-V14: get one push green on both runners, then turn on the Forgejo `main` protection with
   both status contexts.
4. Add `pr create/view/list` to `forge.py` and the CLAUDE.md lines from "Agent report-back".
5. Later: build the PR reviewer on megamind ("PR reviewer (later)").
