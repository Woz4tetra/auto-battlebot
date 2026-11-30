# PR reviewer and CI follow-ups

An agentic reviewer on megamind reads each Forgejo PR and leaves review comments. It replaces the
`verifier` agent and the Stop hook, which were removed 2026-11-28 (verification plan Q55). This
plan fixes the interfaces; the build is a later work package.

- **Runtime.** opencode on megamind, driving an open-weight model served locally on the A6000.
  Model choice, serving stack and context size get picked when the work package starts.
- **Trigger.** A Forgejo repo webhook on `pull_request` (opened, synchronized) and on a PR comment
  that asks for a re-review. A comment trigger lets me re-run it without a push.
- **Input.** The PR diff, the base and head shas, the PR description, and the root and
  per-directory `CLAUDE.md` files the diff touches. It reads the checkout at the head sha and may
  run `scripts/verify --changed` there. It never pushes.
- **Output.** One Forgejo review per run, with inline comments anchored to file and line, through
  `POST /repos/{owner}/{repo}/pulls/{index}/reviews`. Agents read them with
  `forge pr view --comments`. Review state `COMMENT`, never `APPROVE` or `REQUEST_CHANGES`, so the
  merge gate stays the two CI statuses and my own read.
- **Isolation.** It runs pushed code, so it gets the same treatment as the `x86` runner: its own
  unprivileged user, the `ci_egress` nftables rules, a capped systemd slice, and the GPU queue
  check from `ci/CLAUDE.md`, so it waits while `training/gpu_queue.py status --json` shows a running
  job.
- **Token.** A Forgejo bot account with write access on `beb/auto-battlebot` only, so its
  comments carry its own name.

## Open questions

- For the reviewer build: which model, how it handles a diff larger than its context, and whether
  it reruns automatically on every push to the PR or only on request.
- Whether the nightly lockstep gate's 7-back comparison should use tighter tolerances than the
  previous-run one. Both use `METRIC_TOLERANCE` now; revisit after a month of nightly history
  (about 2026-12-29), with `playback history` for the per-night deltas.

## Next steps

1. List the 33 skipped tests in a nightly x86 pytest run (`pytest -rs` on the `x86` runner) and
   confirm the `gpu` tests ran. Nightly run 92 (ff5d9932) logged 1202 passed, 33 skipped, without
   the reasons.
2. Pick the model and serving stack, then build the reviewer as its own work package.
