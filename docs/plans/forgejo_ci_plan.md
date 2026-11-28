# Forgejo CI plan

This plan builds phase 5 of `docs/plans/verification_plan.md` (WP-V12 to WP-V14). Most of it is
built, and how it works now is in `ci/CLAUDE.md`. This plan holds what is left: the first nightly
and the PR reviewer.

## Status (2026-11-28)

- **WP-V12 done.** Forgejo 17.0.2 serves `/forgejo/`, the landing tile and README row are in
  home-apps, and `origin` points at Forgejo only.
- **WP-V13 done except the nightly.** Push runs 17 and 18 passed on both runners. Forgejo `main`
  protection requires both `verify` statuses. PR #1 merged and `github-sync` mirrored `main` to
  GitHub (500f2353) and deleted the head branch.
- **WP-V14 done except the nightly.**
  - Deploy warning: against red run 12 (652ab2a7), `warn_on_ci_status` printed one `WARNING:`
    line naming the failed `push / verify x86 (push)` job; on green `HEAD` it printed nothing.
  - Report-back: `forge run view 12 --log-failed` printed the failed step and each failing test
    with its error (`AttributeError: module 'cv2' has no attribute 'undistortPointsIter'`).
- **Jetson playback baselines:** recorded on compute-1 in a separate PR.
- **Decisions (2026-11-28):** HIL stays a dev-box command, not a CI job. Forgejo stays on the 17
  major. `github-sync` replaced the question of Forgejo's built-in push mirror.

## First nightly

Nightly has not run yet: `~ci/ci-data/nightly_last_sha` does not exist. Run it once the Jetson
baselines are on `main`, by `workflow_dispatch` or at 03:00 UTC, and check:

1. Forgejo 17 honours job `outputs`, `needs` and `if` on jobs that call a reusable workflow. If it
   does not, the `changed` gate moves into `verify.yml` as its first step.
2. `verify jetson` passes lockstep and real-time playback against the `aarch64` baselines, plus
   the release build and ASan gtest.
3. `verify x86` runs the `slow` tests, and the `gpu` tests when no training job holds the GPU.
4. `record` writes `nightly_last_sha`, and a second scheduled night on the same `main` skips.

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
  `POST /repos/{owner}/{repo}/pulls/{index}/reviews`. Agents read them with `forge pr view
  --comments`. Review state `COMMENT`, never `APPROVE` or
  `REQUEST_CHANGES`, so the merge gate stays the two CI statuses and my own read.
- **Isolation.** It runs pushed code, so it gets the same treatment as the `x86` runner: its own
  unprivileged user, the `ci_egress` nftables rules, a capped systemd slice, and the GPU queue
  check from `ci/CLAUDE.md`, so it waits while `training/gpu_queue.py status --json` shows a running
  job.
- **Token.** A Forgejo bot account with write access on `beb/auto-battlebot` only, so its
  comments carry its own name.

Open for that work package: which model, how it handles a diff larger than its context, and
whether it reruns automatically on every push to the PR or only on request.


## Next steps

1. Merge the Jetson baselines PR, then run the first nightly and work through "First nightly".
2. When it passes, move "PR reviewer (later)" into its own plan and delete this one.
