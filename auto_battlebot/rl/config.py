"""Training config: one TOML per arm, one table per seam; each table picks an entry by `type`."""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass, field
from pathlib import Path
from typing import TypeVar

from auto_battlebot.compat import tomllib
from auto_battlebot.json_types import (
    ParsedTable,
    ParsedValue,
    TomlTable,
    as_dict,
    as_int,
    as_str,
)

T = TypeVar("T")


def build(cls: type[T], raw: ParsedValue, where: str) -> T:
    """`cls(**table)` that names unknown keys instead of raising a bare TypeError."""
    if not dataclasses.is_dataclass(cls):
        raise TypeError(f"{cls} is not a dataclass")
    known = {f.name: f for f in dataclasses.fields(cls)}
    table = as_dict(raw, where)
    unknown = sorted(set(table) - set(known))
    if unknown:
        raise ValueError(f"[{where}] unknown keys {unknown}; valid: {sorted(known)}")
    values: dict[str, ParsedValue] = {}
    for key, value in table.items():
        default = known[key].default
        if isinstance(value, list) and isinstance(default, tuple):
            value = tuple(value)
        values[key] = value
    return cls(**values)


@dataclass
class Budget:
    env_steps: int = 200_000_000
    wall_clock_s: float = 1800.0
    eval_every_s: float = 120.0


@dataclass
class EvalConfig:
    episodes: int = 2048
    seed: int = 12345


@dataclass
class RunConfig:
    name: str
    seed: int
    source: ParsedTable
    policy: ParsedTable
    learner: ParsedTable = field(default_factory=dict)
    budget: Budget = field(default_factory=Budget)
    eval: EvalConfig = field(default_factory=EvalConfig)

    @classmethod
    def load(cls, path: Path, overrides: TomlTable | None = None) -> RunConfig:
        with open(path, "rb") as f:
            data = tomllib.load(f)
        data.update(overrides or {})
        return cls(
            name=as_str(data.get("name", path.stem), "name"),
            seed=as_int(data.get("seed", 0), "seed"),
            source=dict(as_dict(data["source"], "source")),
            policy=dict(as_dict(data["policy"], "policy")),
            learner=dict(as_dict(data.get("learner", {}), "learner")),
            budget=build(Budget, data.get("budget", {}), "budget"),
            eval=build(EvalConfig, data.get("eval", {}), "eval"),
        )
