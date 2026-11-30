"""Recursive TOML and JSON value aliases for synthgen modules, which run without auto_battlebot."""

from __future__ import annotations

import datetime
from typing import TypeAlias

TomlScalar: TypeAlias = (
    "str | int | float | bool | datetime.datetime | datetime.date | datetime.time"
)
TomlValue: TypeAlias = "TomlScalar | list[TomlValue] | dict[str, TomlValue]"
TomlTable: TypeAlias = "dict[str, TomlValue]"

JsonScalar: TypeAlias = "str | int | float | bool | None"
JsonValue: TypeAlias = "JsonScalar | list[JsonValue] | dict[str, JsonValue]"
JsonObject: TypeAlias = "dict[str, JsonValue]"
