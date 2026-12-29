"""Strict readers for the package tables: every key is known, every value finite."""

from __future__ import annotations

import hashlib
import json
import re
from collections.abc import Iterable
from pathlib import Path

import numpy as np

from auto_battlebot.json_types import ParsedTable, ParsedValue, as_dict, as_list, as_str

SESSION_RE = re.compile(r"(?:^|_)(\d{2}-\d{2}-\d{2})(?:\.mcap)?$")


class PackageError(ValueError):
    """The package is incomplete, inconsistent, or holds something this importer does not know."""


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def require(ok: bool, message: str) -> None:
    if not ok:
        raise PackageError(message)


def require_keys(found: Iterable[str], expected: Iterable[str], where: str) -> None:
    found, expected = set(found), set(expected)
    unknown, missing = sorted(found - expected), sorted(expected - found)
    require(not unknown and not missing, f"{where}: unknown {unknown}, missing {missing}")


def exact_table(value: ParsedValue, keys: Iterable[str], where: str) -> ParsedTable:
    table = as_dict(value, where)
    require_keys(table, keys, where)
    return table


def require_close(
    a: np.ndarray | float, b: np.ndarray | float, where: str, rtol: float = 1e-9
) -> None:
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    same = a.shape == b.shape and np.isfinite(a).all() and np.allclose(a, b, rtol=rtol, atol=1e-12)
    require(bool(same), f"{where}: package files disagree, {a.tolist()} against {b.tolist()}")


def finite_array(value: ParsedValue, where: str, *shape: int | None) -> np.ndarray:
    arr = np.asarray(as_list(value, where), dtype=float)
    fits = arr.ndim == len(shape) and all(w in (None, n) for w, n in zip(shape, arr.shape))
    require(fits and bool(np.isfinite(arr).all()), f"{where}: expected finite {shape}")
    return arr


def strings(value: ParsedValue, where: str) -> tuple[str, ...]:
    return tuple(as_str(v, where) for v in as_list(value, where))


def _unique_table(pairs: list[tuple[str, ParsedValue]]) -> dict[str, ParsedValue]:
    table = dict(pairs)
    require(len(table) == len(pairs), f"repeated JSON key in {[k for k, _ in pairs]}")
    return table


def _reject_constant(text: str) -> float:
    raise PackageError(f"JSON holds {text}")


def read_json(root: Path, name: str) -> ParsedTable:
    value: ParsedValue = json.loads(
        (root / name).read_text(),
        object_pairs_hook=_unique_table,
        parse_constant=_reject_constant,
    )
    return as_dict(value, name)


def read_npz(root: Path, name: str, keys: Iterable[str]) -> dict[str, np.ndarray]:
    with np.load(root / name, allow_pickle=False) as npz:
        require_keys(npz.files, keys, name)
        return {k: np.asarray(npz[k]) for k in npz.files}


def string_map(table: ParsedTable, where: str) -> dict[str, str]:
    return {k: as_str(v, f"{where}.{k}") for k, v in table.items()}


def session_time(name: str) -> str:
    """The HH-MM-SS that ends a recording name, which is how the package names sessions."""
    match = SESSION_RE.search(name)
    if match is None:
        raise PackageError(f"{name!r} does not end in a HH-MM-SS session time")
    return match.group(1)


def session_set(value: ParsedValue, where: str) -> frozenset[str]:
    return frozenset(session_time(s) for s in strings(value, where))
