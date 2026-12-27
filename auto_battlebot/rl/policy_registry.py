"""Look up a navigation policy by its current name, an old name, or its training run."""

from __future__ import annotations

import argparse
import json
import re
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from pathlib import Path

from auto_battlebot.compat import tomllib
from auto_battlebot.json_types import ParsedTable, ParsedValue, as_dict, as_int, as_list, as_str
from auto_battlebot.paths import REPO_ROOT

REGISTRY_PATH = REPO_ROOT / "config" / "navigation" / "policies.toml"
POLICY_ROOT = "data/models/nav_policies"
BUNDLE_ROOTS = (f"{POLICY_ROOT}/", "runs/rl_nav/")
BUNDLE_KEYS = ("bundle", "policy_bundle")
CONFIG_DIRS = ("config", "simulation")

NAME = re.compile(
    r"(?P<robot>[a-z0-9_]+)_nav_v(?P<spec>\d+)\.(?P<number>\d{2,})_(?P<changed>[a-z0-9_]+)"
)
STEP_COUNT = re.compile(r"\d+m")
VAGUE_WORD = re.compile(r"final|interim|fix|new|v\d+")
SHA256 = re.compile(r"[0-9a-f]{64}")
MAX_WORDS = 4
NOT_SCORED = "No score recorded."


def check_words(words: list[str], source: str) -> None:
    if not 1 <= len(words) <= MAX_WORDS or "" in words:
        raise ValueError(f"{source!r} needs 1 to {MAX_WORDS} words for what changed")
    vague = [word for word in words if VAGUE_WORD.fullmatch(word)]
    if vague:
        raise ValueError(f"{source!r} uses {vague}, which do not say what changed")


def changed_slug(changed: str) -> str:
    """'Wide hole margin' as it appears in a policy or run name: wide_hole_margin."""
    words = re.split(r"[\s_-]+", changed.strip().lower())
    check_words(words, changed)
    if not all(re.fullmatch(r"[a-z0-9]+", word) for word in words):
        raise ValueError(f"{changed!r} may hold only letters, digits and spaces")
    if STEP_COUNT.fullmatch(words[-1]):
        raise ValueError(f"{changed!r} ends in a step count, which the exporter adds")
    return "_".join(words)


@dataclass(frozen=True)
class PolicyName:
    robot: str
    spec: int
    number: int
    changed: str

    @classmethod
    def parse(cls, name: str) -> PolicyName:
        match = NAME.fullmatch(name)
        if match is None:
            raise ValueError(f"{name!r} is not <robot>_nav_v<spec>.<number>_<what changed>")
        words = match["changed"].split("_")
        if STEP_COUNT.fullmatch(words[-1]):
            words = words[:-1]
        check_words(words, name)
        return cls(match["robot"], int(match["spec"]), int(match["number"]), match["changed"])

    @property
    def version(self) -> tuple[str, int, int]:
        return self.robot, self.spec, self.number

    def __str__(self) -> str:
        return f"{self.robot}_nav_v{self.spec}.{self.number:02d}_{self.changed}"


@dataclass(frozen=True)
class Policy:
    name: str
    old_names: tuple[str, ...]
    run: str
    env_steps: int
    changed: str
    result: str
    actor_sha256: str | None = None
    git_hash: str | None = None
    parent: str | None = None
    unconfirmed: str | None = None

    @classmethod
    def from_toml(cls, name: str, table: ParsedTable) -> Policy:
        unknown = set(table) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"{name}: unknown fields {sorted(unknown)}")

        def text(key: str) -> str:
            return as_str(table[key], f"{name}.{key}")

        def optional(key: str) -> str | None:
            return text(key) if key in table else None

        return cls(
            name=name,
            old_names=tuple(
                as_str(old, f"{name}.old_names")
                for old in as_list(table["old_names"], f"{name}.old_names")
            ),
            run=text("run"),
            env_steps=as_int(table["env_steps"], f"{name}.env_steps"),
            changed=text("changed"),
            result=text("result"),
            actor_sha256=optional("actor_sha256"),
            git_hash=optional("git_hash"),
            parent=optional("parent"),
            unconfirmed=optional("unconfirmed"),
        )

    def to_toml(self) -> str:
        fields: list[tuple[str, str | int | list[str] | None]] = [
            ("old_names", list(self.old_names)),
            ("actor_sha256", self.actor_sha256),
            ("run", self.run),
            ("env_steps", self.env_steps),
            ("git_hash", self.git_hash),
            ("parent", self.parent),
            ("changed", self.changed),
            ("result", self.result),
            ("unconfirmed", self.unconfirmed),
        ]
        rows = [
            f"{key} = {json.dumps(value, ensure_ascii=False)}"
            for key, value in fields
            if value is not None
        ]
        return "\n".join([f'["{self.name}"]', *rows, ""])


def check_versions(registry: Mapping[str, Policy]) -> None:
    versions: dict[tuple[str, int, int], str] = {}
    for name in registry:
        version = PolicyName.parse(name).version
        if version in versions:
            raise ValueError(f"{name} reuses the version of {versions[version]}")
        versions[version] = name


def check_old_names(registry: Mapping[str, Policy]) -> None:
    names = {name: name for name in registry}
    for policy in registry.values():
        for old in policy.old_names:
            if old in names:
                raise ValueError(f"{old!r} names both {names[old]} and {policy.name}")
            names[old] = policy.name


def check_hashes(registry: Mapping[str, Policy]) -> None:
    hashes: dict[str, str] = {}
    for policy in registry.values():
        if policy.actor_sha256 is None:
            if policy.unconfirmed is None:
                raise ValueError(f"{policy.name} has no actor_sha256 and no unconfirmed reason")
            continue
        if not SHA256.fullmatch(policy.actor_sha256):
            raise ValueError(f"{policy.name}: actor_sha256 is not a SHA-256")
        if policy.actor_sha256 in hashes:
            raise ValueError(f"{policy.name} has the weights of {hashes[policy.actor_sha256]}")
        hashes[policy.actor_sha256] = policy.name


def check_parents(registry: Mapping[str, Policy]) -> None:
    for policy in registry.values():
        if policy.parent is None:
            continue
        if policy.parent not in registry:
            raise ValueError(f"{policy.name}: parent {policy.parent!r} is not registered")
        version = PolicyName.parse(policy.name).version
        parent = PolicyName.parse(policy.parent).version
        if parent[0] != version[0] or parent >= version:
            raise ValueError(f"{policy.name}: parent {policy.parent} is not an older version")


def check_registry(registry: Mapping[str, Policy]) -> None:
    """Raise ValueError on a reused version, name or hash, or a parent that is not older."""
    check_versions(registry)
    check_old_names(registry)
    check_hashes(registry)
    check_parents(registry)


def load_registry(path: Path = REGISTRY_PATH) -> dict[str, Policy]:
    tables: ParsedTable = tomllib.loads(path.read_text())
    registry = {
        name: Policy.from_toml(name, as_dict(table, name)) for name, table in tables.items()
    }
    check_registry(registry)
    return registry


def next_number(registry: Mapping[str, Policy], robot: str, spec: int) -> int:
    versions = [PolicyName.parse(name).version for name in registry]
    return max((n for r, s, n in versions if (r, s) == (robot, spec)), default=0) + 1


def append_policy(policy: Policy, path: Path = REGISTRY_PATH) -> None:
    """Add a policy to the registry file, whose hand-written entries stay as they are."""
    check_registry({**load_registry(path), policy.name: policy})
    with path.open("a") as registry_file:
        registry_file.write(f"\n{policy.to_toml()}")


def find(registry: Mapping[str, Policy], name: str) -> list[Policy]:
    """The policy with this current or old name, else every policy exported from this run."""
    for policy in registry.values():
        if name == policy.name or name in policy.old_names:
            return [policy]
    return [policy for policy in registry.values() if policy.run == name]


def bundle_name(bundle: str) -> str:
    """The part of a config's bundle path that identifies the policy."""
    for root in BUNDLE_ROOTS:
        if bundle.startswith(root):
            return bundle.removeprefix(root).rstrip("/")
    raise ValueError(f"{bundle!r} is not under {' or '.join(BUNDLE_ROOTS)}")


def bundle_values(value: ParsedValue) -> Iterator[str]:
    """Every string under a bundle key, at any depth of a parsed config."""
    if isinstance(value, Mapping):
        for key, child in value.items():
            if key in BUNDLE_KEYS and isinstance(child, str):
                yield child
            else:
                yield from bundle_values(child)
    elif isinstance(value, list):
        for child in value:
            yield from bundle_values(child)


def config_bundles(repo: Path = REPO_ROOT) -> list[tuple[Path, str]]:
    """Each (config file, bundle path) pair, config paths relative to the repo."""
    return [
        (path.relative_to(repo), bundle)
        for directory in CONFIG_DIRS
        for path in sorted((repo / directory).rglob("*.toml"))
        for bundle in bundle_values(tomllib.loads(path.read_text()))
    ]


def describe(policy: Policy, used_by: list[Path]) -> str:
    rows = [
        ("old names", ", ".join(policy.old_names)),
        ("changed", policy.changed),
        ("result", policy.result),
        ("parent", policy.parent or "none"),
        ("steps", f"{policy.env_steps / 1e6:,.0f}M"),
        ("run", policy.run),
        ("commit", policy.git_hash or "unknown"),
        ("actor", policy.actor_sha256 or "unknown"),
        ("used by", ", ".join(map(str, used_by)) or "no config"),
    ]
    if policy.unconfirmed is not None:
        rows.append(("unconfirmed", policy.unconfirmed))
    return "\n".join([policy.name, *(f"  {label + ':':<13}{value}" for label, value in rows)])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("name", nargs="?", help="current name, old name, or run; omit to list all")
    args = ap.parse_args()
    registry = load_registry()
    if args.name is None:
        for policy in registry.values():
            print(f"{policy.name}  (was {policy.old_names[0] if policy.old_names else 'unnamed'})")
        return
    found = find(registry, args.name)
    if not found:
        raise SystemExit(f"no policy named {args.name!r} in {REGISTRY_PATH}")
    configs = config_bundles()
    for policy in found:
        used_by = [
            path for path, bundle in configs if policy in find(registry, bundle_name(bundle))
        ]
        print(describe(policy, used_by))


if __name__ == "__main__":
    main()
