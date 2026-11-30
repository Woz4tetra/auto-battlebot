import shutil
import subprocess
from collections.abc import Callable
from pathlib import Path

import pytest

from auto_battlebot.json_types import (
    ParsedValue,
    as_bool,
    as_dict,
    as_float,
    as_int,
    as_list,
    as_str,
    get_path,
    to_float,
    to_int,
)
from auto_battlebot.paths import REPO_ROOT


def test_narrowing_helpers_return_matching_values() -> None:
    assert as_dict({"a": 1}) == {"a": 1}
    assert as_list([1, 2]) == [1, 2]
    assert as_str("x") == "x"
    assert as_bool(True) is True
    assert as_int(3) == 3
    assert as_float(3) == 3.0
    assert isinstance(as_float(3), float)


@pytest.mark.parametrize(
    ("helper", "value"),
    [
        (as_dict, [1]),
        (as_dict, {1: "a"}),
        (as_list, {}),
        (as_str, 1),
        (as_bool, 1),
        (as_int, True),
        (as_int, 1.5),
        (as_float, False),
        (as_float, "1.0"),
    ],
)
def test_narrowing_helpers_reject_wrong_types(
    helper: Callable[[ParsedValue, str], ParsedValue], value: ParsedValue
) -> None:
    with pytest.raises(TypeError):
        helper(value, "field")


def test_to_number_helpers_coerce_like_int_and_float() -> None:
    assert to_int("7") == 7
    assert to_int(7.9) == 7
    assert to_float("2.5") == 2.5
    assert to_float(3) == 3.0
    with pytest.raises(TypeError):
        to_int([1])
    with pytest.raises(TypeError):
        to_float(None)
    with pytest.raises(ValueError):
        to_float("fast")


def test_get_path_walks_nested_tables() -> None:
    root = {"rgbd_camera": {"sim_port": 9000}}
    assert get_path(root, "rgbd_camera", "sim_port") == 9000
    with pytest.raises(KeyError):
        get_path(root, "rgbd_camera", "missing")
    with pytest.raises(TypeError):
        get_path(root, "rgbd_camera", "sim_port", "deeper")


@pytest.mark.parametrize(
    "source",
    ["from typing import Any\n", "import typing\n\nx: typing.Any = 1\n"],
)
def test_ruff_bans_typing_any(tmp_path: Path, source: str) -> None:
    ruff = shutil.which("ruff")
    if ruff is None:
        pytest.skip("ruff not installed")
    path = tmp_path / "uses_any.py"
    path.write_text(source)
    result = subprocess.run(
        [ruff, "check", "--no-fix", "--select", "TID251", "--config", "pyproject.toml", str(path)],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 1
    assert "`typing.Any` is banned" in result.stdout
