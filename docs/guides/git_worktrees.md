# Working in a git worktree

A fresh worktree has none of the gitignored inputs that lint, the pre-push hook, builds, and
replays need. Link them from the main checkout.

## Create

Branch from `origin/main` by hand. `isolation: "worktree"` in an agent call branches from a stale
base.

```bash
python -m auto_battlebot.ci.forge branch new <slug> --problem "<sentence>" \
  --criterion "<check>" -w .claude/worktrees/<name>
cd .claude/worktrees/<name>
```

`branch new` fetches `origin/main`, opens an issue with the problem and acceptance criteria, and
names the branch `<prefix>/<issue>-<slug>`.

## Lint and push

```bash
ln -s /home/ben/auto-battlebot/build build
source /home/ben/auto-battlebot/scripts/activate_python.sh
git push origin <branch>
```

- `scripts/git-hooks/pre-push` runs `scripts/lint --dry-run` with whatever Python is on `PATH`.
  Without the venv active, mypy resolves to `~/.local/bin/mypy` and fails with
  `No module named 'mypy'`.
- clang-tidy reads `build/compile_commands.json` and fails without it. The linked `build/` is the
  main checkout's, so build there first if C++ changed.
- `build` is gitignored, so the link leaves the status clean.
- svelte-check skips itself without `web/node_modules`. Link it to run it:
  `ln -s /home/ben/auto-battlebot/web/node_modules web/node_modules`.

## Python

Run Python from the worktree root. `python -m` and pytest put the current directory first on
`sys.path`, so they import the worktree's `auto_battlebot`. A script run from elsewhere gets the
venv's editable install, which points at the main checkout; set `PYTHONPATH=<worktree>` there.

## C++ build and tests

```bash
ln -s /home/ben/auto-battlebot/third_party/foxglove third_party/foxglove
cmake -S . -B build-test -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON -DBUILD_DEBUG=ON
ln -s ../config build-test/config
```

- cmake configure fails without `third_party/foxglove`.
- Without `BUILD_DEBUG=ON`, the ZED header's Debug `#warning` becomes an error.
- The profile-parsing tests read `build-test/config`. Building only `auto_battlebot_test` skips
  `copy_config_files`, so link it or build that target too.
- `/third_party/foxglove` is in `.git/info/exclude`, which every worktree shares.

## Replay

`data/{svo,models,recordings}/` check out empty apart from their tracked `.keep` files. Link the
contents in beside the `.keep` files instead of replacing the directories:

```bash
ln -sf /home/ben/auto-battlebot/data/svo/<recording>.svo2 data/svo/
ln -sf /home/ben/auto-battlebot/data/models/* data/models/
```

## Remove

```bash
git worktree remove .claude/worktrees/<name>
```

