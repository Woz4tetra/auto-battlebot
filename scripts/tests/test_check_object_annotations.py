from __future__ import annotations

from pathlib import Path

import pytest

from auto_battlebot.script_loader import load_script

checker = load_script("scripts/check_object_annotations.py")


def lines_flagged(source: str) -> list[int]:
    return [violation.line for violation in checker.check_source(source, Path("t.py"))]


@pytest.mark.parametrize(
    "source",
    [
        "def f(x: object) -> None: ...\n",
        "def f() -> object: ...\n",
        "x: dict[str, object] = {}\n",
        "x: list[tuple[int, object]] = []\n",
        "def f(x: 'object') -> None: ...\n",
        "def f(x: 'dict[str, object]') -> None: ...\n",
        "import builtins\nx: builtins.object = 1\n",
        "from typing import Callable\ndef f(cb: Callable[..., object]) -> None: ...\n",
        "from typing import TypeAlias\nX: TypeAlias = 'int | object'\n",
        "from typing import TypeAlias\nX: TypeAlias = dict[str, object]\n",
        "from typing import cast\ny = cast(object, 1)\n",
        "from typing import cast\ny = cast('object', 1)\n",
        "from typing import TypeVar\nT = TypeVar('T', bound=object)\n",
        "from typing import Annotated\nx: Annotated[object, 'meta'] = 1\n",
        "def f(*args: object, **kwargs: object) -> None: ...\n",
    ],
)
def test_flags_object_as_a_type(source: str) -> None:
    assert lines_flagged(source)


@pytest.mark.parametrize(
    "source",
    [
        "class A(object):\n    pass\n",
        "SENTINEL = object()\n",
        "ok = isinstance(1, object)\n",
        "from typing import Literal\nx: Literal['object'] = 'object'\n",
        "def f(x: 'not valid python (') -> None: ...\n",
        "def f(obj: int) -> str:\n    return 'object'\n",
    ],
)
def test_ignores_object_outside_types(source: str) -> None:
    assert lines_flagged(source) == []


def messages(source: str) -> list[str]:
    return [violation.message for violation in checker.check_source(source, Path("t.py"))]


@pytest.mark.parametrize(
    "source",
    [
        "def f(x: object) -> None: ...  # noqa: OBJ001\n",
        "def f(x: object) -> None: ...  # noqa:OBJ001\n",
        "def f(x: object) -> None: ...  # noqa: E501, OBJ001\n",
        "def f(\n    x: object,  # noqa: OBJ001\n) -> None: ...\n",
    ],
)
def test_noqa_tag_excuses_its_line(source: str) -> None:
    assert lines_flagged(source) == []


def test_noqa_tag_excuses_only_its_own_line() -> None:
    source = "def f(\n    x: object,  # noqa: OBJ001\n    y: object,\n) -> None: ...\n"
    assert lines_flagged(source) == [3]
    assert messages(source) == [checker.MESSAGE]


@pytest.mark.parametrize(
    "source",
    [
        "def f(x: int) -> None: ...  # noqa: OBJ001\n",
        "SENTINEL = object()  # noqa: OBJ001\n",
        "x = 1  # noqa: E501, OBJ001\n",
    ],
)
def test_stale_noqa_tag_fails(source: str) -> None:
    assert messages(source) == [checker.STALE_MESSAGE]


@pytest.mark.parametrize(
    "source",
    [
        "x = 1  # noqa: E501\n",
        "x = 'not a tag # noqa: OBJ001'\n",
        "def f(x: object) -> None: ...  # noqa: OBJ0011\n",
    ],
)
def test_other_text_is_not_an_object_tag(source: str) -> None:
    assert checker.STALE_MESSAGE not in messages(source)


def test_main_reports_and_skips_build_dirs(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    (tmp_path / "bad.py").write_text("def f(x: object) -> None: ...\n")
    (tmp_path / "build").mkdir()
    (tmp_path / "build" / "ignored.py").write_text("x: object = 1\n")
    assert checker.main([str(tmp_path)]) == 1
    out = capsys.readouterr().out.splitlines()
    assert len(out) == 1
    assert out[0].startswith(f"{tmp_path / 'bad.py'}:1:")
    (tmp_path / "bad.py").write_text("def f(x: int) -> None: ...\n")
    assert checker.main([str(tmp_path)]) == 0
