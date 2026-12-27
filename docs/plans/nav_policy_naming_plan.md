# Navigation policy naming plan

Written 2026-12-26. Step 1, the registry and lookup, is built. No policy file has been renamed.

`rl_nav_p4` becomes `mr_stabs_mk2_nav_v1.09_mostly_pursuit`. New policies get their name from the
exporter, and every old name stays searchable in one tracked file.

## What is wrong today

- `p4` is the fourth pursuit training run. The name has no robot and no purpose.
- `d_v2`, `d_fix` and `interim` describe the day they were made.
- One policy has up to three names. `rl_nav_p4` came from run
  `rl_nav_ppo_p4_s7_2026-10-18_04-04-10`, and neither its folder nor its manifest says so.
- One name may cover two policies. The laptop's `rl_nav_mk3_c_near` logs the `run_id`
  `rl_nav_mk3_c_near_s15_2026-10-25_18-11-33`, but field recordings from 2026-10-25 logged plain
  `rl_nav_mk3_c_near`. Others logged `rl_nav_mk3_c_near_1912`, which is not on the laptop.
- `config/simulation/mrs_buff_mk3_rl_sim.toml` loads a bundle from inside `runs/`. That run is on
  megamind and not on the laptop.
- megamind has no `data/models/nav_policies/` folder, so configs that name a bundle there cannot run
  on it.
- `write_bundle` overwrites an existing bundle without asking.

## The name

```
<robot>_nav_v<spec>.<number>_<what changed>
mr_stabs_mk2_nav_v1.09_mostly_pursuit
```

| Part | Rule |
| --- | --- |
| `robot` | The key in `ROBOTS`: `mr_stabs_mk2`, `mrs_buff_mk3` |
| `spec` | The observation spec version. A new spec needs matching C++, so this number says which builds can load the policy |
| `number` | Two digits, counts exports for that robot and spec, and is never reused. Higher means newer, not better |
| `what changed` | One to four words for what differs from the parent policy |

- The last part never uses stage letters, seeds, `final`, `interim`, `fix`, `new` or `v2`.
- An export from a checkpoint that is not the end of its run adds the step count: `_616m`.
- The bundle folder name and the manifest's `run_id` are always the same string.
- The first policy on observation spec v2 is `mr_stabs_mk2_nav_v2.01_...`. Rung names such as R1
  stay in the RL v2 plan and do not go in file names.
- Training runs are named `<robot>_nav_<what changed>_s<seed>_<timestamp>`. A run has no version
  number, because most runs are never exported.

## The registry

`config/navigation/policies.toml` is tracked in git, like `config/playback/recordings.toml`. It is
the one place that says what a policy is:

```toml
["mr_stabs_mk2_nav_v1.09_mostly_pursuit"]
old_names = ["rl_nav_p4"]
run = "rl_nav_ppo_p4_s7_2026-10-18_04-04-10"
parent = "mr_stabs_mk2_nav_v1.08_half_pursuit_anchored"
```

| Field | Meaning |
| --- | --- |
| `old_names` | Every earlier folder name and `run_id` |
| `actor_sha256` | Hash of `actor.rtneural.json`, which identifies the policy whatever it is called |
| `run`, `env_steps`, `git_hash` | Where it came from |
| `parent` | The policy it was fine-tuned from |
| `changed` | One sentence |
| `result` | The lockstep score and the report that holds it, or "not scored" |
| `unconfirmed` | Present only when something about the policy still has to be checked |

`python -m auto_battlebot.rl.policy_registry rl_nav_p4` prints the entry for any old or new name, so
an old recording or report still leads to the right policy. It also prints the configs that use the
policy, read from the config files, so nobody has to keep a status up to date by hand.

## New names for the old policies

Lineage comes from each run's `config.json`. Ten of the laptop's 12 bundles match a saved checkpoint
or run bundle by weights or hash. `rl_nav_interim` and `rl_nav_d_fix_mid` came from checkpoints that
were later overwritten, so their step counts come from the export time and the run's
`metrics.jsonl`.

### Mr Stabs Mk2

| Old | New | Steps | What changed |
| --- | --- | --- | --- |
| `rl_nav_interim` | `mr_stabs_mk2_nav_v1.01_ghost_walls_310m` | 310M | First export with every opponent type. Trained while walls were not solid |
| `rl_nav_d_fix_mid` | `mr_stabs_mk2_nav_v1.02_solid_walls_616m` | 616M | Walls made solid, partway through |
| `rl_nav_d_fix` | `mr_stabs_mk2_nav_v1.03_solid_walls` | 1.00B | Same run, finished |
| `rl_nav_d_v2` | `mr_stabs_mk2_nav_v1.04_no_idling_4k_worlds` | 1.57B | Penalties for standing still and being pinned |
| `rl_nav_d_v2_8k` | `mr_stabs_mk2_nav_v1.05_no_idling` | 1.90B | Same change on 8,192 worlds. Later runs build on this one |
| `rl_nav_p1` | `mr_stabs_mk2_nav_v1.06_half_pursuit` | 3.05B | Half the episodes against a pursuer |
| `rl_nav_p3_interim` | `mr_stabs_mk2_nav_v1.07_half_pursuit_anchored_3244m` | 3.24B | Held near v1.05 outside pursuit, partway through |
| `rl_nav_p3` | `mr_stabs_mk2_nav_v1.08_half_pursuit_anchored` | 3.94B | Same run, finished |
| `rl_nav_p4` | `mr_stabs_mk2_nav_v1.09_mostly_pursuit` | 5.12B | Three quarters pursuit. In the Mk2 configs today, and the RL v2 baseline |
| `rl_nav_p5` | `mr_stabs_mk2_nav_v1.10_mostly_pursuit_longer` | 6.30B | v1.09 trained for 4 more hours |
| `rl_nav_p4_nodrop` | `mr_stabs_mk2_nav_v1.11_no_dropout` | 5.17B | v1.09's recipe from v1.08, without sensing dropouts and with a grip-limited pursuer |

`p2` was never exported, so it gets no number.

### Mrs Buff Mk3

These exist as bundles on megamind under `runs/rl_nav/`. The numbers are provisional until the ZED
Box is read, because `rl_nav_mk3_c_near_1912` would take one of them.

| Old | New | Steps | What changed |
| --- | --- | --- | --- |
| `rl_nav_mk3_c_holes` | `mrs_buff_mk3_nav_v1.01_hole_penalty` | 0.95B | Larger penalty for driving into a hole |
| `rl_nav_mk3_c_near_1912` | `mrs_buff_mk3_nav_v1.02_hole_edge_penalty_1175m` | 1.18B, assumed | Probably the 19:12 checkpoint of the next row |
| `rl_nav_mk3_c_near` | `mrs_buff_mk3_nav_v1.03_hole_edge_penalty` | 1.40B | Penalty for driving near a hole's edge. In the Mk3 field config today |
| `rl_nav_mk3_c_near2` | `mrs_buff_mk3_nav_v1.04_hole_edge_penalty_x3` | 1.85B | Edge penalty raised from 5 to 15 |
| `rl_nav_mk3_c_side2` | `mrs_buff_mk3_nav_v1.05_strike_bonus` | 2.07B | From v1.03, strike reward raised |
| `rl_nav_mk3_c_margin2_0717` | `mrs_buff_mk3_nav_v1.06_wide_hole_margin_2602m` | 2.60B | From v1.05, edge penalty starts 0.3 m out, partway through. In the Mk3 sim config today |
| `rl_nav_mk3_c_margin2` | `mrs_buff_mk3_nav_v1.07_wide_hole_margin` | 2.75B | Same run, finished |

## What does not get renamed

- **Old run folders.** Their `config.json` files name each other as `resume` and `anchor` by path,
  and `MK2_POLICY_DRIVER` in `warp_nav.py` loads one. The registry points at them.
- **Recordings.** They logged the old `run_id`, and `data/recordings/` is never edited.
- **Dated reports** under `docs/experiments/`. They keep the name used at the time.
- **Detector and keypoint models.** They have their own scheme.

## Steps

Each step is one PR unless noted.

1. **Registry and lookup (done).** Add the registry with every row above, the lookup command, and a test
   that names fit the format, no version or old name appears twice, and every bundle a config names
   is in the registry.
2. **Exporter.** `export_checkpoint.py` takes `--changed "<words>"` in place of a free `--out` name,
   picks the next number, writes the registry entry, and refuses to overwrite a bundle.
   `train_nav_policy.py` builds the run name from `--robot` and the same words.
3. **Rename script.** For each machine: read the registry, copy each old bundle to its new folder,
   set `run_id` in the copied manifest, and check the actor's hash. It prints the plan and copies
   only with `--apply`. It never deletes. Mk3 bundles inside `runs/` are copied to
   `data/models/nav_policies/`.
4. **Run it with your go-ahead, one machine at a time** (no PR): laptop, megamind, ZED Box. The
   box was unreachable on 2026-12-26. Read its bundles and hashes first, and fix the provisional
   Mk3 rows from them.
5. **Switch the references** once all three machines have the copies: the two navigation configs,
   the two sim configs, `simulation/sim_mr_stabs_mk2_mirror.toml`, `repro_1025.py`,
   `docs/reference/`, and `docs/plans/nav_scoring_and_rl_v2_plan.md` after PR #220 merges.
6. **Delete the old folders** (no PR), only when you ask, after a sim run and a ZED Box start on the
   new names.

Copy first and delete last: a box running the old config keeps working through every step.

## Done when

- `grep rl_nav_ config/` finds nothing, and the lookup command resolves every name in the tables.
- The actor hash of each renamed bundle equals the original's, and its self-test passes at startup.
- A new export gets its name without anyone choosing a number.
- The app starts on the ZED Box and logs `mr_stabs_mk2_nav_v1.09_mostly_pursuit`.

When finished, the format and registry rules move to `docs/reference/control/rl_policy_bundle.md`
and this plan is deleted.
