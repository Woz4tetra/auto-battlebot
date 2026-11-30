"""Recursive JSON and TOML value types and the narrowing helpers that read them."""

from __future__ import annotations

import datetime
from collections.abc import Mapping, Sequence
from typing import TypeAlias

JsonScalar: TypeAlias = "str | int | float | bool | None"
JsonValue: TypeAlias = "JsonScalar | list[JsonValue] | dict[str, JsonValue]"
JsonObject: TypeAlias = "dict[str, JsonValue]"

TomlScalar: TypeAlias = (
    "str | int | float | bool | datetime.datetime | datetime.date | datetime.time"
)
TomlValue: TypeAlias = "TomlScalar | list[TomlValue] | dict[str, TomlValue]"
TomlTable: TypeAlias = "dict[str, TomlValue]"

ParsedScalar: TypeAlias = "JsonScalar | TomlScalar"
ParsedValue: TypeAlias = "ParsedScalar | Sequence[ParsedValue] | Mapping[str, ParsedValue]"
ParsedTable: TypeAlias = "Mapping[str, ParsedValue]"


def _kind(value: ParsedValue) -> str:
    return type(value).__name__


def as_dict(value: ParsedValue, where: str = "value") -> ParsedTable:
    """The value as a string-keyed table, or TypeError."""
    if not isinstance(value, Mapping):
        raise TypeError(f"{where}: expected table, got {_kind(value)}")
    for key in value:
        if not isinstance(key, str):
            raise TypeError(f"{where}: expected str keys, got {type(key).__name__}")
    return value


def as_list(value: ParsedValue, where: str = "value") -> Sequence[ParsedValue]:
    """The value as a list, or TypeError."""
    if not isinstance(value, list):
        raise TypeError(f"{where}: expected list, got {_kind(value)}")
    return value


def as_str(value: ParsedValue, where: str = "value") -> str:
    """The value as a str, or TypeError."""
    if not isinstance(value, str):
        raise TypeError(f"{where}: expected str, got {_kind(value)}")
    return value


def as_bool(value: ParsedValue, where: str = "value") -> bool:
    """The value as a bool, or TypeError."""
    if not isinstance(value, bool):
        raise TypeError(f"{where}: expected bool, got {_kind(value)}")
    return value


def as_int(value: ParsedValue, where: str = "value") -> int:
    """The value as an int (bool rejected), or TypeError."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f"{where}: expected int, got {_kind(value)}")
    return value


def as_float(value: ParsedValue, where: str = "value") -> float:
    """The value as a float, accepting an int (bool rejected), or TypeError."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{where}: expected number, got {_kind(value)}")
    return float(value)


def to_int(value: ParsedValue, where: str = "value") -> int:
    """``int(value)`` for a number or numeric string, or TypeError."""
    if not isinstance(value, (str, int, float)):
        raise TypeError(f"{where}: expected number or string, got {_kind(value)}")
    return int(value)


def to_float(value: ParsedValue, where: str = "value") -> float:
    """``float(value)`` for a number or numeric string, or TypeError."""
    if not isinstance(value, (str, int, float)):
        raise TypeError(f"{where}: expected number or string, got {_kind(value)}")
    return float(value)


def get_path(root: ParsedValue, *keys: str) -> ParsedValue:
    """The value at ``root[k0][k1]...``, raising TypeError or KeyError on a bad step."""
    node = root
    for depth, key in enumerate(keys):
        node = as_dict(node, ".".join(keys[:depth]) or "root")[key]
    return node
