# Working in a git worktree

A fresh worktree has none of the gitignored inputs that lint, the pre-push hook, builds, and
replays need. Link them from the main checkout.

## Create

Branch from `origin/main` by hand. `isolation: "worktree"` in an agent call branches from a stale
base.

```bash
scripts/forge branch new <slug> --problem "<sentence>" \
  --criterion "<check>" -w .claude/worktrees/<name>
cd .claude/worktrees/<name>
```

`branch new` fetches `origin/main`, opens an issue with the problem and acceptance criteria, and
names the branch `<prefix>/<issue>-<slug>`.

## Lint and push

```bash
ln -s /home/ben/auto-battlebot/build build
ln -s /home/ben/auto-battlebot/venv venv
git push origin <branch>
```

- `scripts/git-hooks/pre-push` runs `scripts/lint --dry-run`, which puts `<worktree>/venv/bin`
  first on `PATH`. Without the `venv` link, mypy resolves to `~/.local/bin/mypy` and fails with
  `No module named 'mypy'`. Sourcing `scripts/activate_python.sh` before the push also works, but
  a session whose worktree guard refuses `source` chained with git needs the link.
- `/venv` is in `.git/info/exclude`, so the link leaves the status clean.
- The link points at the one venv every worktree and agent on this machine shares. Installing,
  upgrading, or removing a package (`pip install`, `scripts/setup_python.sh`, `pip install -e .`)
  changes it for all of them at once, and an agent importing mid-install can see a half-installed
  package. Change the venv only from the main checkout, and only when no other agent is running
  lint, tests, or a replay. Running tools from it is safe: lint and pytest write their caches
  inside the worktree.
- clang-tidy reads the compile database of whichever of `build/` and `build-test/` was configured
  from this tree, by the `CMAKE_HOME_DIRECTORY` in its `CMakeCache.txt`. The linked `build/` names
  the main checkout, so a worktree needs its own `build-test/` from "C++ build and tests" below
  (configure is enough). Without one, the clang-tidy step fails and says to configure it.
- The pre-push hook passes `--tidy-changed`, so it checks only the `src/*.cpp` files that differ
  from the merge base with `origin/main`. A branch with no C++ changes passes that step without
  a `build-test/`. Push CI does the same on the Jetson after its gtest build; nightly CI checks all
  of `src/`, which catches a header change breaking a file the branch did not touch.
- The linked `build/` still supplies `remote_protocol_dump` for the protocol.ts step.
- `build` is gitignored, so the link leaves the status clean.
- svelte-check skips itself without `web/node_modules`. Link it to run it:
  `ln -s /home/ben/auto-battlebot/web/node_modules web/node_modules`.

## Python

Run Python from the worktree root. `python -m` and pytest put the current directory first on
`sys.path`, so they import the worktree's `auto_battlebot`. A script run from elsewhere gets the
venv's editable install, which points at the main checkout; set `PYTHONPATH=<worktree>` there.

## C++ build and tests

```bash
mkdir -p third_party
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

