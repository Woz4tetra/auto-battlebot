# Git remotes on a dev machine

A dev machine pushes branches to Forgejo and only fetches from GitHub. `origin` is Forgejo, and
the `github` remote has its push URL set to `DISABLED`, so a plain `git push` never reaches the
mirror. `forge branch push-github` still pushes a `field/` branch by the fetch URL when Forgejo
is down. pathfinder and megamind are set up this way.

## Set up

```bash
scripts/setup_git_remotes.sh --prefix benw --identity ~/.ssh/<key>
```

The script is safe to re-run. It:

- adds a `Host forgejo` entry to `~/.ssh/config`: `100.97.149.90`, port 2222, user `git`, the
  given key, `IdentitiesOnly yes`. An existing `Host forgejo` entry is left as is
- sets `origin` to `forgejo:beb/auto-battlebot.git` for fetch and push
- adds or resets `github` to `git@github.com:Woz4tetra/auto-battlebot.git` with push `DISABLED`
- sets `core.hooksPath` to `scripts/git-hooks`, which enables the pre-push check
- writes `branch_prefix` into `~/.config/auto-battlebot/forgejo.toml`, creating the file with
  `url` and `repo` when it is missing
- runs `ssh -T forgejo` and fetches `origin`

Without `--identity` it uses `~/.ssh/id_ed25519` and generates it when missing. It exits 1 with a
`TODO:` line when Forgejo refuses the key or `~/.config/auto-battlebot/forgejo_token` is missing:

- Key: add the printed public key at
  `https://genericservername.tail291fd.ts.net/forgejo/user/settings/keys`, then re-run.
- Token: make one with `write:repository` and `write:issue` at
  `https://genericservername.tail291fd.ts.net/forgejo/user/settings/applications` and save it to
  `~/.config/auto-battlebot/forgejo_token` with mode 600.

`--no-auth-check` skips the ssh login and the fetch.

## Check

```bash
git remote -v
# github  git@github.com:Woz4tetra/auto-battlebot.git (fetch)
# github  DISABLED (push)
# origin  forgejo:beb/auto-battlebot.git (fetch)
# origin  forgejo:beb/auto-battlebot.git (push)
```

A branch that tracked the GitHub `origin` before the switch keeps the same upstream name, which
now points at Forgejo. Push it again with `git push -u origin <branch>`.
