"""Copy each navigation policy bundle on this machine to the folder the registry names it."""

from __future__ import annotations

import argparse
import hashlib
import re
import shutil
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path

from auto_battlebot.compat import tomllib
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.rl.policy_registry import (
    BUNDLE_ROOTS,
    POLICY_ROOT,
    REGISTRY_PATH,
    Policy,
    load_registry,
)

ACTOR = "actor.rtneural.json"
MANIFEST = "manifest.toml"
PARTIAL = ".partial"
RUN_ID = re.compile(r"^run_id = .*$", re.MULTILINE)


@dataclass
class Plan:
    copies: dict[str, Path] = field(default_factory=dict)
    present: list[str] = field(default_factory=list)
    missing: list[str] = field(default_factory=list)
    unregistered: list[Path] = field(default_factory=list)


def actor_sha256(bundle: Path) -> str:
    return hashlib.sha256((bundle / ACTOR).read_bytes()).hexdigest()


def bundles_on_disk(repo: Path) -> list[Path]:
    """Every bundle directory, those under data/models/nav_policies first."""
    return [
        actor.parent
        for root in BUNDLE_ROOTS
        for actor in sorted((repo / root).rglob(ACTOR))
        if not actor.parent.name.endswith(PARTIAL)
    ]


def check_renamed(bundle: Path, policy: Policy) -> None:
    if actor_sha256(bundle) != policy.actor_sha256:
        raise ValueError(f"{bundle} does not hold the weights registered for {policy.name}")
    run_id = tomllib.loads((bundle / MANIFEST).read_text())["run_id"]
    if run_id != policy.name:
        raise ValueError(f"{bundle}: manifest run_id is {run_id!r}")


def make_plan(registry: Mapping[str, Policy], repo: Path) -> Plan:
    """Match bundles to policies by weights, whatever their folders are called."""
    plan = Plan()
    by_hash = {policy.actor_sha256: policy for policy in registry.values()}
    sources: dict[str, Path] = {}
    for bundle in bundles_on_disk(repo):
        policy = by_hash.get(actor_sha256(bundle))
        if policy is None:
            plan.unregistered.append(bundle)
        else:
            sources.setdefault(policy.name, bundle)
    for name, policy in registry.items():
        target = repo / POLICY_ROOT / name
        if target.exists():
            check_renamed(target, policy)
            plan.present.append(name)
        elif name in sources:
            plan.copies[name] = sources[name]
        else:
            plan.missing.append(name)
    return plan


def copy_bundle(source: Path, target: Path, policy: Policy) -> None:
    """Copy beside the target and check the copy before it takes the target's name."""
    partial = target.with_name(f"{target.name}{PARTIAL}")
    shutil.rmtree(partial, ignore_errors=True)
    shutil.copytree(source, partial)
    manifest = partial / MANIFEST
    text, replaced = RUN_ID.subn(f'run_id = "{policy.name}"', manifest.read_text())
    if replaced != 1:
        raise ValueError(f"{source / MANIFEST} has {replaced} run_id lines")
    manifest.write_text(text)
    check_renamed(partial, policy)
    partial.rename(target)


def report(plan: Plan, repo: Path) -> str:
    return "\n".join(
        [
            *(f"copy          {s.relative_to(repo)} -> {n}" for n, s in plan.copies.items()),
            *(f"already here  {name}" for name in plan.present),
            *(f"not here      {name}" for name in plan.missing),
            *(f"unregistered  {bundle.relative_to(repo)}" for bundle in plan.unregistered),
        ]
    )


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--apply", action="store_true", help="copy; without it, only print the plan")
    ap.add_argument("--repo", type=Path, default=REPO_ROOT, help="checkout that holds the bundles")
    args = ap.parse_args()
    registry = load_registry(REGISTRY_PATH)
    plan = make_plan(registry, args.repo)
    print(report(plan, args.repo))
    if not args.apply:
        return
    for name, source in plan.copies.items():
        copy_bundle(source, args.repo / POLICY_ROOT / name, registry[name])
    print(f"copied {len(plan.copies)} bundles; the old folders are unchanged")


if __name__ == "__main__":
    main()
