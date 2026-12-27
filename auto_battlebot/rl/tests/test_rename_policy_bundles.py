from dataclasses import replace
from hashlib import sha256
from pathlib import Path

import pytest

from auto_battlebot.compat import tomllib
from auto_battlebot.rl.policy_registry import POLICY_ROOT, Policy
from auto_battlebot.rl.rename_policy_bundles import copy_bundle, make_plan, report

FIRST = Policy(
    name="mr_stabs_mk2_nav_v1.01_first",
    old_names=("rl_nav_a",),
    run="run_a",
    env_steps=1,
    changed="",
    result="",
    actor_sha256=sha256(b"first").hexdigest(),
)
SECOND = replace(
    FIRST,
    name="mr_stabs_mk2_nav_v1.02_second",
    old_names=("rl_nav_b",),
    actor_sha256=sha256(b"second").hexdigest(),
)
REGISTRY = {policy.name: policy for policy in (FIRST, SECOND)}


def write_bundle(repo: Path, folder: str, actor: bytes, run_id: str = "old") -> Path:
    bundle = repo / folder
    bundle.mkdir(parents=True)
    (bundle / "actor.rtneural.json").write_bytes(actor)
    (bundle / "selftest.bin").write_bytes(b"pairs")
    (bundle / "manifest.toml").write_text(f'format_version = 1\nrun_id = "{run_id}"\n')
    return bundle


def test_plan_matches_weights_and_prefers_the_deployed_copy(tmp_path: Path) -> None:
    write_bundle(tmp_path, "runs/rl_nav/run_a/bundle", b"first")
    deployed = write_bundle(tmp_path, f"{POLICY_ROOT}/any_name", b"first")
    stray = write_bundle(tmp_path, f"{POLICY_ROOT}/rl_nav_b", b"other weights")
    plan = make_plan(REGISTRY, tmp_path)
    assert plan.copies == {FIRST.name: deployed}
    assert plan.missing == [SECOND.name]
    assert plan.unregistered == [stray]
    assert f"unregistered  {POLICY_ROOT}/rl_nav_b" in report(plan, tmp_path)


def test_copy_changes_only_the_run_id_and_keeps_the_source(tmp_path: Path) -> None:
    source = write_bundle(tmp_path, f"{POLICY_ROOT}/rl_nav_a", b"first")
    target = tmp_path / POLICY_ROOT / FIRST.name
    copy_bundle(source, target, FIRST)
    assert tomllib.loads((target / "manifest.toml").read_text()) == {
        "format_version": 1,
        "run_id": FIRST.name,
    }
    assert (target / "actor.rtneural.json").read_bytes() == b"first"
    assert (target / "selftest.bin").read_bytes() == b"pairs"
    assert 'run_id = "old"' in (source / "manifest.toml").read_text()
    again = make_plan(REGISTRY, tmp_path)
    assert (again.copies, again.present) == ({}, [FIRST.name])


def test_wrong_weights_never_take_the_new_name(tmp_path: Path) -> None:
    source = write_bundle(tmp_path, f"{POLICY_ROOT}/rl_nav_a", b"other weights")
    target = tmp_path / POLICY_ROOT / FIRST.name
    with pytest.raises(ValueError, match="does not hold the weights"):
        copy_bundle(source, target, FIRST)
    assert not target.exists()


@pytest.mark.parametrize(
    ("actor", "run_id", "message"),
    [(b"other", FIRST.name, "does not hold the weights"), (b"first", "old", "run_id is 'old'")],
)
def test_a_bad_bundle_under_a_new_name_is_an_error(
    tmp_path: Path, actor: bytes, run_id: str, message: str
) -> None:
    write_bundle(tmp_path, f"{POLICY_ROOT}/{FIRST.name}", actor, run_id)
    with pytest.raises(ValueError, match=message):
        make_plan(REGISTRY, tmp_path)


def test_manifest_without_a_run_id_is_an_error(tmp_path: Path) -> None:
    source = write_bundle(tmp_path, f"{POLICY_ROOT}/rl_nav_a", b"first")
    (source / "manifest.toml").write_text("format_version = 1\n")
    with pytest.raises(ValueError, match="0 run_id lines"):
        copy_bundle(source, tmp_path / POLICY_ROOT / FIRST.name, FIRST)
