from dataclasses import replace
from pathlib import Path

import pytest

from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.rl.policy_registry import (
    Policy,
    PolicyName,
    bundle_name,
    bundle_values,
    changed_slug,
    check_registry,
    config_bundles,
    describe,
    find,
    load_registry,
)

PARENT = Policy(
    name="mr_stabs_mk2_nav_v1.01_first",
    old_names=("rl_nav_a",),
    run="run_a",
    env_steps=1,
    changed="",
    result="",
    actor_sha256="a" * 64,
)
CHILD = Policy(
    name="mr_stabs_mk2_nav_v1.02_second",
    old_names=("rl_nav_b",),
    run="run_b",
    env_steps=2,
    changed="",
    result="",
    actor_sha256="b" * 64,
    parent=PARENT.name,
)


def check(*policies: Policy) -> None:
    check_registry({policy.name: policy for policy in policies})


def test_every_policy_drives_a_robot_with_a_config() -> None:
    for name in load_registry():
        robot = PolicyName.parse(name).robot
        assert (REPO_ROOT / "config" / "robots" / f"{robot}.toml").is_file(), name


def test_every_bundle_a_config_names_is_registered() -> None:
    registry = load_registry()
    bundles = config_bundles()
    assert bundles
    for path, bundle in bundles:
        assert len(find(registry, bundle_name(bundle))) == 1, f"{path}: {bundle}"


def test_old_name_finds_the_renamed_policy() -> None:
    (policy,) = find(load_registry(), "rl_nav_p4")
    assert policy.name == "mr_stabs_mk2_nav_v1.09_mostly_pursuit"
    assert find(load_registry(), policy.name) == [policy]


def test_run_finds_every_export_and_unknown_finds_none() -> None:
    registry = {p.name: p for p in (PARENT, replace(CHILD, run="run_a"))}
    assert [p.name for p in find(registry, "run_a")] == [PARENT.name, CHILD.name]
    assert find(registry, "rl_nav_z") == []


def test_name_parts() -> None:
    name = PolicyName.parse("mrs_buff_mk3_nav_v2.10_wide_hole_margin_2602m")
    assert name == PolicyName("mrs_buff_mk3", 2, 10, "wide_hole_margin_2602m")


@pytest.mark.parametrize(
    "name",
    [
        "rl_nav_p4",
        "mr_stabs_mk2_nav_v1.9_mostly_pursuit",
        "mr_stabs_mk2_nav_v1.09",
        "mr_stabs_mk2_nav_v1.09_616m",
        "mr_stabs_mk2_nav_v1.09_pursuit_final",
        "mr_stabs_mk2_nav_v1.09_pursuit_v2",
        "mr_stabs_mk2_nav_v1.09_one_two_three_four_five",
    ],
)
def test_bad_name_is_rejected(name: str) -> None:
    with pytest.raises(ValueError, match="nav"):
        PolicyName.parse(name)


def test_policy_name_round_trips() -> None:
    for name in load_registry():
        assert str(PolicyName.parse(name)) == name


def test_changed_words_become_the_end_of_the_name() -> None:
    assert changed_slug(" Wide hole-margin ") == "wide_hole_margin"


@pytest.mark.parametrize(
    "changed", ["", "final", "hole fix", "a b c d e", "hole/edge", "margin 616m"]
)
def test_bad_changed_words_are_rejected(changed: str) -> None:
    with pytest.raises(ValueError, match="changed|may hold|step count"):
        changed_slug(changed)


def test_entries_round_trip_through_toml(tmp_path: Path) -> None:
    child = replace(CHILD, changed='Says "why".', git_hash="abc", unconfirmed="not read yet")
    path = tmp_path / "policies.toml"
    path.write_text(f"{PARENT.to_toml()}\n{child.to_toml()}")
    assert load_registry(path) == {PARENT.name: PARENT, child.name: child}


def test_valid_pair_passes() -> None:
    check(PARENT, CHILD)


@pytest.mark.parametrize(
    ("child", "message"),
    [
        (replace(CHILD, name="mr_stabs_mk2_nav_v1.01_second", parent=None), "reuses the version"),
        (replace(CHILD, old_names=("rl_nav_a",)), "names both"),
        (replace(CHILD, old_names=(PARENT.name,)), "names both"),
        (replace(CHILD, actor_sha256="a" * 64), "has the weights of"),
        (replace(CHILD, actor_sha256="abc"), "not a SHA-256"),
        (replace(CHILD, actor_sha256=None), "no unconfirmed reason"),
        (replace(CHILD, parent="mr_stabs_mk2_nav_v1.00_gone"), "not registered"),
        (replace(CHILD, parent=CHILD.name), "not an older version"),
        (replace(CHILD, name="mrs_buff_mk3_nav_v1.02_second"), "not an older version"),
    ],
)
def test_bad_registry_is_rejected(child: Policy, message: str) -> None:
    with pytest.raises(ValueError, match=message):
        check(PARENT, child)


def test_unconfirmed_policy_may_omit_its_hash() -> None:
    check(PARENT, replace(CHILD, actor_sha256=None, unconfirmed="not read yet"))


def test_misspelled_field_is_rejected(tmp_path: Path) -> None:
    path = tmp_path / "policies.toml"
    path.write_text('["mr_stabs_mk2_nav_v1.01_first"]\nold_name = "rl_nav_a"\n')
    with pytest.raises(ValueError, match="old_name"):
        load_registry(path)


def test_bundle_paths() -> None:
    assert bundle_name("data/models/nav_policies/rl_nav_p4") == "rl_nav_p4"
    assert bundle_name("runs/rl_nav/run_a/bundle") == "run_a/bundle"
    with pytest.raises(ValueError, match="not under"):
        bundle_name("elsewhere/rl_nav_p4")
    nested = {"opponents": [{"policy_bundle": "x"}], "navigation": {"policy": {"bundle": "y"}}}
    assert list(bundle_values(nested)) == ["x", "y"]


def test_description_names_the_configs_that_use_it() -> None:
    assert "config/a.toml" in describe(PARENT, [Path("config/a.toml")])
    assert "no config" in describe(PARENT, [])
