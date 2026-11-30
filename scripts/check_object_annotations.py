#!/usr/bin/env python3
"""Fail on ``object`` used as a type: annotations, type aliases, casts, and TypeVar bounds."""

from __future__ import annotations

import argparse
import ast
import io
import re
import sys
import tokenize
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

SKIP_DIRS = {".git", "venv", ".venv", "__pycache__", "build", "build-test", "dist", "data"}
CODE = "OBJ001"
NOQA_RE = re.compile(r"#\s*noqa:\s*(?P<codes>[A-Z]+\d+(?:\s*,\s*[A-Z]+\d+)*)")
MESSAGE = (
    f"{CODE} `object` used as a type. Give structured data a dataclass, an untyped library "
    "object a Protocol, parsed JSON/TOML a json_types alias, and a pass-through value a TypeVar."
)
STALE_MESSAGE = f"{CODE} unused `# noqa: {CODE}`: no `object` type on this line"


@dataclass(frozen=True)
class Violation:
    path: Path
    line: int
    col: int
    message: str = MESSAGE

    def __str__(self) -> str:
        return f"{self.path}:{self.line}:{self.col + 1}: {self.message}"


def _object_names(node: ast.expr, offset: tuple[int, int] | None) -> Iterator[tuple[int, int]]:
    here = offset if offset is not None else (node.lineno, node.col_offset)
    if isinstance(node, ast.Name) and node.id == "object":
        yield here
    elif isinstance(node, ast.Attribute) and node.attr == "object":
        if isinstance(node.value, ast.Name) and node.value.id == "builtins":
            yield here
    elif isinstance(node, ast.Constant) and isinstance(node.value, str):
        yield from _string_type(node, offset)
    elif isinstance(node, ast.Subscript) and _is_name(node.value, "Literal", "Annotated"):
        if _is_name(node.value, "Annotated") and isinstance(node.slice, ast.Tuple):
            yield from _object_names(node.slice.elts[0], offset)
    else:
        for child in ast.iter_child_nodes(node):
            if isinstance(child, ast.expr):
                yield from _object_names(child, offset)


def _string_type(node: ast.Constant, offset: tuple[int, int] | None) -> Iterator[tuple[int, int]]:
    try:
        parsed = ast.parse(str(node.value).strip(), mode="eval")
    except SyntaxError:
        return
    yield from _object_names(parsed.body, offset or (node.lineno, node.col_offset))


def _is_name(node: ast.expr, *names: str) -> bool:
    if isinstance(node, ast.Name):
        return node.id in names
    return isinstance(node, ast.Attribute) and node.attr in names


def _type_expressions(tree: ast.Module) -> Iterator[ast.expr]:
    for node in ast.walk(tree):
        if isinstance(node, ast.arg) and node.annotation is not None:
            yield node.annotation
        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.returns:
            yield node.returns
        elif isinstance(node, ast.AnnAssign):
            yield node.annotation
            if node.value is not None and _is_name(node.annotation, "TypeAlias"):
                yield node.value
        elif isinstance(node, ast.Call) and _is_name(node.func, "cast") and node.args:
            yield node.args[0]
        elif isinstance(node, ast.Call) and _is_name(node.func, "TypeVar"):
            yield from node.args[1:]
            yield from (kw.value for kw in node.keywords if kw.arg == "bound")


def _noqa_lines(source: str) -> dict[int, int]:
    tagged: dict[int, int] = {}
    for token in tokenize.generate_tokens(io.StringIO(source).readline):
        if token.type != tokenize.COMMENT:
            continue
        match = NOQA_RE.search(token.string)
        if match and CODE in re.split(r"\s*,\s*", match["codes"]):
            tagged[token.start[0]] = token.start[1]
    return tagged


def check_source(source: str, path: Path) -> list[Violation]:
    """Every untagged ``object`` type in ``source``, and every tag that excuses nothing."""
    tree = ast.parse(source, filename=str(path))
    found = {position for expr in _type_expressions(tree) for position in _object_names(expr, None)}
    tagged = _noqa_lines(source)
    used = {line for line, _ in found}
    violations = [Violation(path, line, col) for line, col in found if line not in tagged]
    violations += [
        Violation(path, line, col, STALE_MESSAGE)
        for line, col in tagged.items()
        if line not in used
    ]
    return sorted(violations, key=lambda v: (v.line, v.col))


def python_files(paths: list[Path]) -> Iterator[Path]:
    """The .py files under ``paths``, skipping build, venv, and data directories."""
    for path in paths:
        if path.is_file():
            if path.suffix == ".py":
                yield path
            continue
        for candidate in sorted(path.rglob("*.py")):
            if not SKIP_DIRS.intersection(candidate.relative_to(path).parts[:-1]):
                yield candidate


def main(argv: list[str] | None = None) -> int:
    """Print each violation under the given paths; exit 1 if there are any."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path)
    args = parser.parse_args(argv)
    violations = [
        violation
        for path in python_files(args.paths)
        for violation in check_source(path.read_text(encoding="utf-8"), path)
    ]
    for violation in violations:
        print(violation)
    return 1 if violations else 0


if __name__ == "__main__":
    sys.exit(main())
