"""Tests for auto_battlebot.verify: file selection, suites, and the CLI."""

from __future__ import annotations

import subprocess
from pathlib import Path

import pytest

from auto_battlebot.compat import tomllib
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.verify import selection, suites
from auto_battlebot.verify.cli import file_list, parse_args, working_changes
from auto_battlebot.verify.selection import Scope, Selection, select


def write(root: Path, path: str, text: str = "") -> Path:
    target = root / path
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(text)
    return target


def git(root: Path, *args: str) -> None:
    subprocess.run(["git", *args], cwd=root, check=True, capture_output=True)


@pytest.fixture
def repo(tmp_path: Path) -> Path:
    git(tmp_path, "init", "-q")
    git(tmp_path, "config", "user.email", "t@example.com")
    git(tmp_path, "config", "user.name", "t")
    write(tmp_path, "README.md", "x\n")
    git(tmp_path, "add", ".")
    git(tmp_path, "commit", "-q", "-m", "base")
    return tmp_path


def depfile(root: Path, source: str, deps: list[str]) -> None:
    lines = [f"{source}.o: \\"] + [f"  {root.resolve() / d} \\" for d in deps] + ["  /usr/x.h"]
    write(root, f"{selection.GTEST_DEPFILE_DIR}/{source}.o.d", "\n".join(lines) + "\n")


def test_python_import_closure_selects_transitive_tests(tmp_path: Path) -> None:
    write(tmp_path, "auto_battlebot/__init__.py")
    write(tmp_path, "auto_battlebot/foo/__init__.py")
    write(tmp_path, "auto_battlebot/foo/bar.py", "from . import baz\n")
    write(tmp_path, "auto_battlebot/foo/baz.py", "X = 1\n")
    write(tmp_path, "scripts/tests/test_a.py", "from auto_battlebot.foo.bar import thing\n")
    write(tmp_path, "scripts/tests/test_b.py", "import os\n")
    chosen = select(["auto_battlebot/foo/baz.py"], tmp_path)
    assert chosen.scopes["pytest"].items == {"scripts/tests/test_a.py"}
    assert not chosen.scopes["gtest"].run


def test_python_tests_naming_a_file_select_it(tmp_path: Path) -> None:
    write(tmp_path, "scripts/deploy.sh", "echo\n")
    write(tmp_path, "scripts/tool.py", "X = 1\n")
    write(tmp_path, "scripts/tests/test_deploy.py", 'S = ROOT / "scripts" / "deploy.sh"\n')
    write(tmp_path, "scripts/tests/test_tool.py", 'P = "scripts/tool.py"\n')
    chosen = select(["scripts/deploy.sh", "scripts/tool.py"], tmp_path)
    assert chosen.scopes["pytest"].items == {
        "scripts/tests/test_deploy.py",
        "scripts/tests/test_tool.py",
    }


def test_a_touched_test_file_selects_itself_and_conftest_selects_all(tmp_path: Path) -> None:
    write(tmp_path, "scripts/tests/test_x.py", "def test_x(): pass\n")
    assert select(["scripts/tests/test_x.py"], tmp_path).scopes["pytest"].items == {
        "scripts/tests/test_x.py"
    }
    assert select(["conftest.py"], tmp_path).scopes["pytest"].everything


def test_gtest_header_maps_to_suites_of_including_tests(tmp_path: Path) -> None:
    write(tmp_path, "include/m/h.hpp")
    write(tmp_path, "src/m/h.cpp")
    write(tmp_path, "tests/test_c.cpp", "TEST(CSuite, a) {}\nTEST_F(CFixture, b) {}\n")
    write(tmp_path, "tests/test_d.cpp", "TEST(DSuite, a) {}\n")
    depfile(tmp_path, "tests/test_c.cpp", ["tests/test_c.cpp", "include/m/h.hpp"])
    depfile(tmp_path, "tests/test_d.cpp", ["tests/test_d.cpp"])
    for touched in ("src/m/h.cpp", "include/m/h.hpp"):
        scope = select([touched], tmp_path).scopes["gtest"]
        assert scope.items == {"CSuite", "CFixture"}
        assert not scope.everything
    assert select(["tests/test_d.cpp"], tmp_path).scopes["gtest"].items == {"DSuite"}


def test_gtest_runs_everything_when_nothing_includes_the_file(tmp_path: Path) -> None:
    write(tmp_path, "src/lonely/z.cpp")
    write(tmp_path, "tests/test_d.cpp", "TEST(DSuite, a) {}\n")
    depfile(tmp_path, "tests/test_d.cpp", ["tests/test_d.cpp"])
    assert select(["src/lonely/z.cpp"], tmp_path).scopes["gtest"].everything
    assert select(["CMakeLists.txt"], tmp_path).scopes["gtest"].everything
    assert select(["config/robots/x.toml"], tmp_path).scopes["gtest"].everything


def test_gtest_without_depfiles_runs_everything(tmp_path: Path) -> None:
    write(tmp_path, "include/m/h.hpp")
    assert select(["include/m/h.hpp"], tmp_path).scopes["gtest"].everything


def test_directory_suites_and_uncovered_files(tmp_path: Path) -> None:
    write(tmp_path, "scripts/orphan.py", "X = 1\n")
    write(tmp_path, "docs/a.md", "x\n")
    chosen = select(
        [
            "firmware/mr_stabs_mk2/src/main.cpp",
            "web/src/App.svelte",
            "training/synthetic/synthgen/a.py",
            "scripts/orphan.py",
            "docs/a.md",
            "web/node_modules/x/index.js",
        ],
        tmp_path,
    )
    runs = {name for name, scope in chosen.scopes.items() if scope.run}
    assert runs == {"firmware", "web", "synthetic"}
    assert chosen.uncovered == ["scripts/orphan.py"]
    assert not select(["docs/a.md"], tmp_path).any()


def test_protocol_header_runs_the_web_check(tmp_path: Path) -> None:
    assert select(["include/remote/protocol.hpp"], tmp_path).scopes["web"].run


def test_proto_change_runs_every_language_that_generates_code(tmp_path: Path) -> None:
    chosen = select(["proto/auto_battlebot/msg/recording.proto"], tmp_path)
    runs = {name for name, scope in chosen.scopes.items() if scope.everything}
    assert runs == {"gtest", "pytest", "web"}


def test_link_proto_also_runs_the_firmware_tests(tmp_path: Path) -> None:
    for path in (
        "proto/auto_battlebot/msg/link/link.proto",
        "proto/auto_battlebot/msg/link/link.options",
        "tests/fixtures/msg/link_telemetry.hex",
    ):
        assert select([path], tmp_path).scopes["firmware"].everything


def test_gtest_filter_matches_plain_parameterized_and_typed() -> None:
    assert selection.gtest_filter(["A"]) == "A.*:*/A.*:A/*"


def test_parse_depfile_keeps_repo_files_only(tmp_path: Path) -> None:
    text = f"x.o: {tmp_path}/a.cpp \\\n {tmp_path}/inc/b.hpp /usr/include/c.h\n"
    assert selection.parse_depfile(text, tmp_path) == {"a.cpp", "inc/b.hpp"}


def test_real_repo_maps_comment_budget_to_its_test() -> None:
    chosen = select(["scripts/comment_budget.py"], REPO_ROOT)
    assert "scripts/tests/test_comment_budget.py" in chosen.scopes["pytest"].items


def test_fast_pytest_runs_on_workers_without_slow_tests() -> None:
    scope = Scope(run=True, items={"a/tests/test_x.py", "b/tests/test_y.py"})
    command = suites.pytest_group(REPO_ROOT, Selection({"pytest": scope}), fast=True).steps[0]
    assert command.command[-2:] == ["a/tests/test_x.py", "b/tests/test_y.py"]
    assert "-n" in command.command and "not slow" in command.command
    assert command.env["OMP_NUM_THREADS"] == suites.PYTEST_THREADS_PER_WORKER


def test_full_pytest_keeps_slow_tests_and_one_file_runs_in_process() -> None:
    scope = Scope(run=True, items={"a/tests/test_x.py"})
    command = suites.pytest_group(REPO_ROOT, Selection({"pytest": scope}), fast=False).steps[0]
    assert "-n" not in command.command and "not slow" not in command.command
    assert command.env == {}


def test_file_list_sources(repo: Path) -> None:
    write(repo, "untracked.py")
    list_file = write(repo, "list.txt", "a.py\n\nb.py\n")
    assert file_list(parse_args([]), repo) is None
    assert file_list(parse_args(["--changed", "x.py"]), repo) == ["x.py"]
    assert file_list(parse_args(["--changed", "--files-from", str(list_file)]), repo) == [
        "a.py",
        "b.py",
    ]
    assert "untracked.py" in file_list(parse_args(["--changed"]), repo)
    with pytest.raises(ValueError):
        file_list(parse_args(["x.py"]), repo)


def test_working_changes_reads_renames(repo: Path) -> None:
    git(repo, "mv", "README.md", "RENAMED.md")
    assert working_changes(repo) == ["RENAMED.md"]


def test_pytest_roots_match_the_pytest_testpaths() -> None:
    config = tomllib.loads((REPO_ROOT / "pyproject.toml").read_text())
    assert tuple(config["tool"]["pytest"]["ini_options"]["testpaths"]) == selection.PYTEST_ROOTS


def test_the_walk_finds_every_collected_test_module() -> None:
    files = selection.PythonIndex(REPO_ROOT).test_files()
    assert "auto_battlebot/verify/tests/test_verify.py" in files
    assert "scripts/tests/test_comment_budget.py" in files
    assert not any(f.startswith("training/synthetic/") for f in files)
