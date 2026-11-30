# PR reviewer and CI follow-ups

An agentic reviewer reads a Forgejo PR and leaves review comments when I post `/review` on it. It
replaces the `verifier` agent and the Stop hook, which were removed 2026-11-28 (verification plan
Q55). This plan fixes the interfaces; the build is a later work package.

- **Trigger.** A `/review` comment on a PR. `.forgejo/workflows/review.yml` listens on
  `issue_comment` (`created`) and skips any comment that does not start with `/review`. The job
  runs on the `x86` runner on megamind, so it gets the runner's `ci` user, `ci_egress` rules and
  capped slice with no new service. No push trigger: reviews run only when I ask.
- **Arguments.** Text after `/review` passes to the reviewer: `/review claude` or `/review local`
  picks the backend, and any other words narrow the scope (`/review src/navigation/`). A bare
  `/review` uses the default backend over the whole diff.
- **Input.** The PR diff, the base and head shas, the PR description, and the root and
  per-directory `CLAUDE.md` files the diff touches. The job checks out `refs/pull/<n>/head` and may
  run `scripts/verify --changed` there. It never pushes.
- **Output.** One Forgejo review per run, with inline comments anchored to file and line, through
  `POST /repos/{owner}/{repo}/pulls/{index}/reviews`. Agents read them with
  `forge pr view --comments`. Review state `COMMENT`, never `APPROVE` or `REQUEST_CHANGES`, so the
  merge gate stays the two CI statuses and my own read.
- **No author check.** I am the only user on this Forgejo server, so the workflow does not filter
  on `github.event.comment.user.login`. Add one if anyone else gets an account.
- **Token.** A Forgejo bot account with write access on `beb/auto-battlebot` only, so its
  comments carry its own name. Stored as the repo secret `REVIEW_BOT_TOKEN`.

## Comment trigger behaviour

Probe results from `review.yml` on Forgejo 17 (issue #39, PR #40):

- Which workflow file runs: `main`'s. A `/review probe` comment on PR #40 (comment 199,
  2026-11-30), whose branch adds `review.yml`, started no run within 60 s; only push run 106
  appeared. A PR cannot change the reviewer that reviews it, and `review.yml` changes take effect
  only after merge.
- Event name a PR comment fires (`issue_comment` or `pull_request_comment`): pending. The probe
  listens on both and echoes `github.event_name`; the first `/review` after PR #40 merges answers
  it, and the unused trigger gets dropped.

## Backends

Both backends run inside the same job. The agent CLI changes; checkout, diff gathering and the
review post stay the same.

### Claude Code

- Install the Claude Code CLI into `~ci` on megamind and run it headless:
  `claude -p "<prompt>" --output-format json --allowedTools "Read,Grep,Glob,Bash(scripts/verify:*)"`.
  `--allowedTools` limits it to reading the checkout and running verify, so it cannot push or call
  the Forgejo API itself.
- Store the API key as the repo secret `ANTHROPIC_API_KEY` and pass it in `env`. The job never
  writes it to disk.
- `api.anthropic.com` is on the public internet, which `ci_egress` already allows on 443.
- `anthropic/claude-code-action` does not work: it calls the GitHub API for PR context and
  comments. Call the CLI directly and post through the Forgejo API.
- The agent returns findings as JSON (file, line, body); a Python step converts them into the
  review payload, so the model never formats Forgejo API calls.
- Costs API credits per run, so it stays on demand only.

### Open-weight model on megamind

- Serve the model on the A6000 with an OpenAI-compatible server (vLLM or llama.cpp `llama-server`),
  bound to `127.0.0.1`. `ci_egress` accepts `lo` and drops RFC 1918, so a server on megamind's LAN
  address is unreachable from the `ci` user.
- Point opencode at it with an OpenAI-compatible provider entry in `~ci/.config/opencode/`, and
  run `opencode run "<prompt>"` in the checkout.
- The server runs as its own systemd unit, not inside the job, so model load time (minutes for a
  30B-class model) is paid once.
- The A6000 is shared with training. Before starting, the job checks
  `training/gpu_queue.py status --json` and posts a "GPU busy, retry later" comment instead of
  waiting while a training job runs. The serving unit stops while training holds the GPU.
- opencode also supports the Anthropic provider, so one harness could drive both backends. Pick
  between opencode-for-both and `claude -p` for Claude when the build starts.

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
2. Create the bot account and the `REVIEW_BOT_TOKEN` and `ANTHROPIC_API_KEY` secrets.
3. Build the Claude Code backend in `review.yml` first, since it needs no model serving.
4. Pick the open-weight model and serving stack, then add the local backend.
