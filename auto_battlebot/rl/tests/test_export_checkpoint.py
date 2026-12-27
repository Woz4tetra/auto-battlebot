import json
from pathlib import Path

import numpy as np
import pytest

from auto_battlebot.compat import tomllib
from auto_battlebot.rl.export.bundle import BundleSpec
from auto_battlebot.rl.export_checkpoint import export, next_policy_name
from auto_battlebot.rl.policy_registry import load_registry
from auto_battlebot.rl.training_runs import TrainingRun, exported_parent

ROBOT = "mr_stabs_mk2"
FIRST = "mr_stabs_mk2_nav_v1.01_first_export"


def write_run(
    repo: Path, name: str, steps: int, resume: str = "None", finished: bool = True
) -> TrainingRun:
    directory = repo / "runs/rl_nav" / name
    directory.mkdir(parents=True)
    (directory / "config.json").write_text(json.dumps({"resume": resume}))
    (directory / "metrics.jsonl").write_text(f'{{"env_steps": 1.0}}\n{{"env_steps": {steps}.0}}\n')
    if finished:
        (directory / "bundle").mkdir()
    run = TrainingRun.of_checkpoint(directory / "checkpoint_0717" / "checkpoint.pt")
    assert run is not None
    return run


def bundle(name: str, weight: float = 0.0) -> BundleSpec:
    return BundleSpec(
        run_id=name,
        obs_spec_version=1,
        obs_dim=3,
        action_dim=2,
        model={"weight": weight},
        selftest_obs=np.zeros((1, 3), dtype=np.float32),
        selftest_actions=np.zeros((1, 2), dtype=np.float32),
    )


@pytest.fixture
def registry(tmp_path: Path) -> Path:
    path = tmp_path / "policies.toml"
    path.write_text("")
    return path


def test_exports_are_numbered_per_robot_and_spec(tmp_path: Path, registry: Path) -> None:
    assert next_policy_name(registry, ROBOT, 1, "First export", None) == FIRST
    run = write_run(tmp_path, "run_a", 5_000_000)
    out = export(bundle(FIRST), "First export", run, 5_000_000, tmp_path, registry)
    assert out == tmp_path / "data/models/nav_policies" / FIRST
    assert tomllib.loads((out / "manifest.toml").read_text())["run_id"] == FIRST
    entry = load_registry(registry)[FIRST]
    assert (entry.run, entry.env_steps, entry.parent) == ("run_a", 5_000_000, None)
    assert entry.changed == "First export."
    partway = next_policy_name(registry, ROBOT, 1, "wide hole margin", 616_401_920)
    assert partway == "mr_stabs_mk2_nav_v1.02_wide_hole_margin_616m"
    assert next_policy_name(registry, ROBOT, 2, "drive mode", None).startswith(f"{ROBOT}_nav_v2.01")
    assert next_policy_name(registry, "mrs_buff_mk3", 1, "x", None) == "mrs_buff_mk3_nav_v1.01_x"


def test_parent_is_the_newest_earlier_export_up_the_resume_chain(
    tmp_path: Path, registry: Path
) -> None:
    first = write_run(tmp_path, "run_a", 100)
    write_run(tmp_path, "run_b", 200, "runs/rl_nav/run_a/checkpoint.pt")
    last = write_run(tmp_path, "run_c", 300, "runs/rl_nav/run_b/checkpoint.pt")
    export(bundle(FIRST), "First export", first, 100, tmp_path, registry)
    assert exported_parent(load_registry(registry), last, 250, tmp_path) == FIRST
    second = "mr_stabs_mk2_nav_v1.02_second"
    export(bundle(second, 1.0), "second", last, 250, tmp_path, registry)
    assert exported_parent(load_registry(registry), last, 300, tmp_path) == second
    assert exported_parent(load_registry(registry), first, 100, tmp_path) is None


def test_parent_is_found_when_its_run_is_on_another_machine(tmp_path: Path, registry: Path) -> None:
    export(
        bundle(FIRST), "First export", write_run(tmp_path, "run_a", 100), 100, tmp_path, registry
    )
    run = write_run(tmp_path, "run_b", 200, "runs/rl_nav/run_elsewhere/checkpoint.pt")
    registry.write_text(registry.read_text().replace("run_a", "run_elsewhere"))
    assert exported_parent(load_registry(registry), run, 200, tmp_path) == FIRST


def test_same_weights_are_refused_before_a_bundle_is_written(
    tmp_path: Path, registry: Path
) -> None:
    run = write_run(tmp_path, "run_a", 100)
    export(bundle(FIRST), "first export", run, 100, tmp_path, registry)
    before = registry.read_text()
    again = "mr_stabs_mk2_nav_v1.02_again"
    with pytest.raises(ValueError, match="has the weights of"):
        export(bundle(again), "again", run, 100, tmp_path, registry)
    assert registry.read_text() == before
    assert not (tmp_path / "data/models/nav_policies" / again).exists()


def test_an_existing_bundle_is_never_overwritten(tmp_path: Path, registry: Path) -> None:
    run = write_run(tmp_path, "run_a", 100)
    (tmp_path / "data/models/nav_policies" / FIRST).mkdir(parents=True)
    with pytest.raises(FileExistsError):
        export(bundle(FIRST), "first export", run, 100, tmp_path, registry)
    assert registry.read_text() == ""


def test_only_the_last_step_of_a_finished_run_counts_as_its_end(tmp_path: Path) -> None:
    assert write_run(tmp_path, "done", 300).finished_at(300)
    assert not write_run(tmp_path, "partway", 300).finished_at(200)
    assert not write_run(tmp_path, "still_running", 300, finished=False).finished_at(300)


def test_checkpoint_outside_a_run_has_no_run(tmp_path: Path) -> None:
    assert TrainingRun.of_checkpoint(tmp_path / "sidestep_bc" / "checkpoint.pt") is None
