# PR reviewer and CI follow-ups

An agentic reviewer reads a Forgejo PR and leaves review comments when I post `/review` on it. It
replaces the `verifier` agent and the Stop hook, which were removed 2026-11-28 (verification plan
Q55). This plan fixes the interfaces; the build is a later work package.

- **Trigger.** A `/review` comment on a PR. `.forgejo/workflows/review.yml` listens on
  `pull_request_comment` (`created`) and skips any comment that does not start with `/review`.
  No push trigger: reviews run only when I ask.
- **Where it runs.** Claude reviews run on the `review` runner on genericservername, which stays
  free while megamind trains or runs CI, and the Claude API does not need megamind. Local-model
  reviews run on the `x86` runner on megamind, next to the GPU.
- **Arguments.** Text after `/review` passes to the reviewer: `/review claude` or `/review local`
  picks the backend, and any other words narrow the scope (`/review src/navigation/`). A bare
  `/review` uses the default backend over the whole diff.
- **Input.** The PR diff, the base and head shas, the PR description, and the root and
  per-directory `CLAUDE.md` files the diff touches. The job checks out `refs/pull/<n>/head`. The
  megamind job may run `scripts/verify --changed` there; the genericservername job has no venv and
  only reads files. Neither pushes.
- **Output.** One Forgejo review per run, with inline comments anchored to file and line, through
  `POST /repos/{owner}/{repo}/pulls/{index}/reviews`. Agents read them with
  `forge pr view --comments`. Review state `COMMENT`, never `APPROVE` or `REQUEST_CHANGES`, so the
  merge gate stays the two CI statuses and my own read.
- **No author check.** I am the only user on this Forgejo server, so the workflow does not filter
  on `github.event.comment.user.login`. Add one if anyone else gets an account.
- **Token.** A Forgejo bot account with write access on `beb/auto-battlebot` only, so its
  comments carry its own name. Stored as the repo secret `REVIEW_BOT_TOKEN`.

## Comment trigger behaviour

Probe results from `review.yml` on Forgejo 17 (issues #39 and #43):

- Which workflow file runs: `main`'s. A `/review probe` comment on PR #40 (comment 199,
  2026-11-30), whose branch adds `review.yml`, started no run within 60 s; only push run 106
  appeared. A PR cannot change the reviewer that reviews it, and `review.yml` changes take effect
  only after merge.
- Event name: both. `/review` on PR #42 (comment 242, 2026-11-30) started run 121
  (`issue_comment`) and run 122 (`pull_request_comment`) 8 s apart, so listening on both reviews
  every PR twice. `review.yml` listens on `pull_request_comment` only.
- Both runs read `main`'s `review.yml` (`ref=refs/heads/main`, c3eef67c), got `number=42` and the
  comment body, ran `claude --version` (2.1.323) on the `review` runner, and fetched
  `refs/pull/42/head` (7aa726c) over `http://forgejo:3000`.

## Backends

The two backends run as separate jobs in `review.yml`, gated on the command text. Checkout, diff
gathering and the review post are shared steps.

### Claude Code on genericservername

- `review-runner` is a service in the home-apps stack (`~/home-apps/review-runner/`), since any
  Forgejo repo can use it: node 22, forgejo-runner 13.2.2, Claude Code 2.1.323. Label
  `review:host`, `capacity: 1`, 20 min timeout, 2 CPUs and 4 GB.
- It talks to Forgejo at `http://forgejo:3000`. The tailnet URL
  times out from a bridge container. Jobs read `FORGEJO_INTERNAL_URL` from the runner's `envs`
  for checkout and API calls, since `github.server_url` is the tailnet URL.
- The job runs
  `claude -p "<prompt>" --output-format json --allowedTools "Read,Grep,Glob"`, so the agent reads
  the checkout and cannot run code, push, or call the Forgejo API.
- The API key is the repo secret `ANTHROPIC_API_KEY`, passed in `env` and never written to disk.
- `anthropic/claude-code-action` does not work: it calls the GitHub API for PR context and
  comments.
- The agent returns findings as JSON (file, line, body); a Python step converts them into the
  review payload, so the model never formats Forgejo API calls.
- The workflow comes from `main`, and the agent cannot execute PR code, so a PR cannot run
  commands in this container. The container can still reach the LAN through Docker's NAT; add an
  egress rule before the job runs anything from the checkout.

### opencode on megamind

- `/review local` runs on the `x86` runner. Its first step runs
  `training/gpu_queue.py status --json`. If a training job holds the GPU, it posts a PR comment
  that names the running job and suggests `/review claude`, then exits 0.
- Start with the model home-apps already serves on megamind: vLLM with Gemma 4 31B (FP8) behind
  `vlm-gate` on port 8001 (`~/home-apps/megamind/README.md`). The job reaches it at
  `http://127.0.0.1:8001`, which `ci_egress` allows on `lo`; megamind's LAN address is dropped.
  `vlm-gate` sleeps the model after a day idle, so the first review after that waits for a load.
- opencode reads an OpenAI-compatible provider entry from `~ci/.config/opencode/` and runs as
  `opencode run "<prompt>"` in the checkout.

## Forgejo infrastructure moves to home-apps

Anything a future Forgejo repo could use lives in `~/home-apps` (`Woz4tetra/home-apps`), beside
Forgejo itself. auto-battlebot keeps only what its own workflows run. `review-runner` moved first
(PR #40).

| From (auto-battlebot) | To (home-apps) |
| --- | --- |
| `ci/forgejo-runner.service` | `forgejo-runner/forgejo-runner.service` |
| `ci/forgejo-runner-x86-limits.conf` | `forgejo-runner/forgejo-runner-x86-limits.conf` |
| `ci/github_sync.Dockerfile` | `github-sync/Dockerfile` (already a copy there) |
| `auto_battlebot/ci/github_sync.py` and `auto_battlebot/ci/tests/test_github_sync.py` | `github-sync/` (`FORGEJO_REPO` already parameterizes the repo) |
| `ci/CLAUDE.md` "Runner isolation" (`ci_egress.nft`, tailnet grant), "GitHub mirror", "Forgejo setup" | `forgejo-runner/README.md`, `github-sync/README.md`, the home-apps README Forgejo row |

- Stays in auto-battlebot: `.forgejo/workflows/`, `ci/link_data.sh`, `ci/build_engines.sh`,
  `ci/tests/`, `auto_battlebot/ci/forge/`, `auto_battlebot/ci/status.py`, and the parts of
  `ci/CLAUDE.md` about this repo's workflows, venvs, CI data and test matrix.
- `forgejo-runner/` holds the host-mode runner pieces for megamind and compute-1: the unit, the
  x86 limits drop-in, the `ci_egress.nft` table (today only on the hosts), and an install script
  that creates `ci` before loading the table. It never runs on genericservername; home-apps
  `deploy/` stays for the genericservername stack.
- `ci/CLAUDE.md` keeps the Machines table with one line per box pointing at the home-apps README
  for setup, so agents in this repo still find the runners.
- github-sync moves with its test. home-apps has no Python test runner yet, so add `pytest` in
  `github-sync/` or keep the test here against a vendored copy; pick one when the move starts.
- One PR per repo: the home-apps commit adds the files, then an auto-battlebot PR deletes them and
  rewrites the doc paths. Deploys keep working throughout, since every box already reads its copy
  from the host, not from the auto-battlebot checkout.

## Open questions

- For the reviewer build: which open-weight model, how it handles a diff larger than its context,
  and which backend a bare `/review` uses.
- Whether the nightly lockstep gate's 7-back comparison should use tighter tolerances than the
  previous-run one. Both use `METRIC_TOLERANCE` now; revisit after a month of nightly history
  (about 2026-12-29), with `playback history` for the per-night deltas.

## Next steps

1. List the 33 skipped tests in a nightly x86 pytest run (`pytest -rs` on the `x86` runner) and
   confirm the `gpu` tests ran. Nightly run 92 (ff5d9932) logged 1202 passed, 33 skipped, without
   the reasons.
2. Register `review-runner` and start it (`~/home-apps/review-runner/README.md`), then merge PR #40 and post
   `/review` to settle the event name.
3. Create the bot account and the `REVIEW_BOT_TOKEN` and `ANTHROPIC_API_KEY` secrets.
4. Build the Claude Code job in `review.yml`.
5. Move the Forgejo infrastructure files to home-apps (section above), home-apps first.
6. Point opencode at the megamind vLLM endpoint, then add the megamind job with its GPU-busy
   reply.
