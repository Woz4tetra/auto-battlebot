"""scripts/lint wires clang-tidy, ctcache, cmake, and taplo correctly, checked with fake tools."""

from __future__ import annotations

import os
import shutil
import subprocess
from collections.abc import Callable
from pathlib import Path

from auto_battlebot.paths import REPO_ROOT

REPO = REPO_ROOT

LOGGER = (
    '#!/bin/sh\necho "{name} $* RUST_LOG=$RUST_LOG CTCACHE=$CTCACHE_CLANG_TIDY" >> "$LINT_LOG"\n'
)
FAKES = [
    "clang-format-18",
    "clang-tidy-18",
    "run-clang-tidy-18",
    "run-clang-tidy",
    "cmake",
    "taplo",
]
PASS_ALL = ["ruff", "mypy"]


def run_lint(
    tmp_path: Path,
    *args: str,
    rust_log: str | None = None,
    with_cmake_failure: bool = False,
    fakes: list[str] | None = None,
    system_path: str | None = None,
    build_source: Path | None = None,
    build_test_source: Path | None = None,
    tidy_build_dirs: tuple[str, ...] = ("build",),
    before_lint: Callable[[Path], None] | None = None,
):
    project = tmp_path / "project"
    (project / "scripts").mkdir(parents=True)
    (project / "build").mkdir()
    (project / "config").mkdir()
    (project / "config" / "a.toml").write_text("")
    source = build_source if build_source is not None else project
    (project / "build" / "CMakeCache.txt").write_text(f"CMAKE_HOME_DIRECTORY:INTERNAL={source}\n")
    if build_test_source is not None:
        (project / "build-test").mkdir()
        (project / "build-test" / "CMakeCache.txt").write_text(
            f"CMAKE_HOME_DIRECTORY:INTERNAL={build_test_source}\n"
        )
    for name in tidy_build_dirs:
        (project / name).mkdir(exist_ok=True)
        (project / name / "compile_commands.json").write_text("[]")
    (project / ".llvm-version").write_text("18\n")
    shutil.copy(REPO / "scripts" / "lint", project / "scripts" / "lint")
    (project / "scripts" / "check_install_option_leaks.sh").write_text("#!/bin/sh\nexit 0\n")
    (project / "scripts" / "check_install_option_leaks.sh").chmod(0o755)
    (project / "scripts" / "comment_budget.py").write_text("")
    (project / "scripts" / "check_object_annotations.py").write_text("")
    if before_lint is not None:
        before_lint(project)
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    for name in fakes if fakes is not None else [*FAKES, *PASS_ALL]:
        body = LOGGER.format(name=name)
        if name == "cmake" and with_cmake_failure:
            body += "exit 1\n"
        (bin_dir / name).write_text(body)
        (bin_dir / name).chmod(0o755)
    home = tmp_path / "home"
    ctcache = home / ".local" / "share" / "ctcache"
    ctcache.mkdir(parents=True)
    (ctcache / "clang-tidy").write_text("#!/bin/sh\n")
    (ctcache / "clang-tidy").chmod(0o755)
    log = tmp_path / "lint.log"
    env = {k: v for k, v in os.environ.items() if k not in {"RUST_LOG", "CTCACHE_CLANG_TIDY"}}
    path = system_path if system_path is not None else env["PATH"]
    env.update(PATH=f"{bin_dir}:{path}", HOME=str(home), LINT_LOG=str(log))
    if rust_log is not None:
        env["RUST_LOG"] = rust_log
    result = subprocess.run(
        ["bash", str(project / "scripts" / "lint"), "--dry-run", *args],
        env=env,
        capture_output=True,
        text=True,
        stdin=subprocess.DEVNULL,
    )
    return result, (log.read_text().splitlines() if log.exists() else []), bin_dir


def calls(lines, name):
    return [line for line in lines if line.startswith(f"{name} ")]


def test_clang_tidy_runs_through_the_versioned_driver_not_the_bare_one(tmp_path):
    _, lines, _ = run_lint(tmp_path)
    assert len(calls(lines, "run-clang-tidy-18")) == 1
    assert calls(lines, "run-clang-tidy") == []


def test_ctcache_gets_the_absolute_clang_tidy_path(tmp_path):
    _, lines, bin_dir = run_lint(tmp_path)
    call = calls(lines, "run-clang-tidy-18")[0]
    assert f"CTCACHE={bin_dir}/clang-tidy-18" in call
    assert "-clang-tidy-binary" in call
    assert str(tmp_path / "home" / ".local/share/ctcache/clang-tidy") in call


def test_cmake_reconfigures_before_clang_tidy_runs(tmp_path):
    _, lines, _ = run_lint(tmp_path)
    order = [line.split()[0] for line in lines]
    assert order.index("cmake") < order.index("run-clang-tidy-18")
    assert "-S" in calls(lines, "cmake")[0] and "-B" in calls(lines, "cmake")[0]


def test_taplo_runs_with_rust_log_warn_by_default(tmp_path):
    _, lines, _ = run_lint(tmp_path)
    assert all("RUST_LOG=warn" in line for line in calls(lines, "taplo"))
    assert calls(lines, "taplo")


def test_caller_rust_log_wins(tmp_path):
    _, lines, _ = run_lint(tmp_path, rust_log="debug")
    assert all("RUST_LOG=debug" in line for line in calls(lines, "taplo"))


def test_only_runs_the_named_step(tmp_path):
    result, lines, _ = run_lint(tmp_path, "--only=taplo")
    assert calls(lines, "taplo")
    assert not calls(lines, "clang-format-18") and not calls(lines, "run-clang-tidy-18")
    assert "==> ruff" not in result.stdout


def test_skip_leaves_out_the_named_step(tmp_path):
    _, lines, _ = run_lint(tmp_path, "--skip=clang-tidy")
    assert calls(lines, "taplo") and not calls(lines, "run-clang-tidy-18")


def test_a_missing_tool_skips_by_default_and_fails_when_strict(tmp_path):
    bare = {"fakes": [], "system_path": "/usr/bin:/bin"}
    loose, _, _ = run_lint(tmp_path / "loose", "--only=taplo", **bare)
    strict, _, _ = run_lint(tmp_path / "strict", "--only=taplo", "--strict", **bare)
    assert loose.returncode == 0
    assert strict.returncode != 0 and "Failed: taplo" in strict.stdout


def test_clang_tidy_uses_build_when_it_was_configured_from_this_tree(tmp_path):
    _, lines, _ = run_lint(tmp_path)
    project = tmp_path / "project"
    assert f"-B {project}/build" in calls(lines, "cmake")[0]
    assert f"-p {project}/build " in calls(lines, "run-clang-tidy-18")[0]


def test_a_worktree_lints_through_its_own_build_test(tmp_path):
    project = tmp_path / "project"
    _, lines, _ = run_lint(
        tmp_path,
        build_source=tmp_path / "main",
        build_test_source=project,
        tidy_build_dirs=("build", "build-test"),
    )
    assert f"-S {project} -B {project}/build-test" in calls(lines, "cmake")[0]
    tidy = calls(lines, "run-clang-tidy-18")[0]
    assert f"-p {project}/build-test " in tidy
    assert f"^{project}/src/" in tidy


def test_tidy_build_names_the_compile_database(tmp_path):
    ci_build = tmp_path / "ci-build"
    ci_build.mkdir()
    (ci_build / "compile_commands.json").write_text("[]")
    _, lines, _ = run_lint(
        tmp_path, "--only=clang-tidy", f"--tidy-build={ci_build}", build_source=tmp_path / "main"
    )
    assert f"-p {ci_build} " in calls(lines, "run-clang-tidy-18")[0]


def test_a_tree_with_no_compile_database_of_its_own_fails_and_names_build_test(tmp_path):
    result, lines, _ = run_lint(
        tmp_path, "--only=clang-tidy", build_source=tmp_path / "main", tidy_build_dirs=()
    )
    assert result.returncode != 0 and "Failed: clang-tidy" in result.stdout
    assert "configure build-test/" in result.stdout
    assert not calls(lines, "run-clang-tidy-18") and not calls(lines, "cmake")


def test_a_failed_cmake_reconfigure_fails_clang_tidy(tmp_path):
    result, lines, _ = run_lint(tmp_path, "--only=clang-tidy", with_cmake_failure=True)
    assert result.returncode != 0 and "Failed: clang-tidy" in result.stdout
    assert "cmake reconfigure of" in result.stdout
    assert not calls(lines, "run-clang-tidy-18")


def git(project: Path, *args: str) -> None:
    subprocess.run(
        ["git", "-c", "user.name=t", "-c", "user.email=t@t", *args],
        cwd=project,
        check=True,
        capture_output=True,
    )


def branch_off_main(project: Path, edit: Callable[[Path], None] | None = None) -> None:
    (project / "src" / "nav").mkdir(parents=True)
    for name in ("a.cpp", "nav/b.cpp", "c.cpp"):
        (project / "src" / name).write_text("int x;\n")
    git(project, "init", "-q", "-b", "main")
    git(project, "add", "src")
    git(project, "commit", "-q", "-m", "base")
    git(project, "update-ref", "refs/remotes/origin/main", "HEAD")
    git(project, "switch", "-q", "-c", "benw/1-x")
    if edit is not None:
        edit(project)


def change_two_files(project: Path) -> None:
    (project / "src" / "nav" / "b.cpp").write_text("int y;\n")
    git(project, "commit", "-qam", "change b")
    (project / "src" / "c.cpp").write_text("int z;\n")
    (project / "src" / "d.hpp").write_text("int w;\n")


def test_tidy_changed_checks_only_sources_changed_since_origin_main(tmp_path):
    _, lines, _ = run_lint(
        tmp_path,
        "--only=clang-tidy",
        "--tidy-changed",
        before_lint=lambda project: branch_off_main(project, change_two_files),
    )
    project = tmp_path / "project"
    tidy = calls(lines, "run-clang-tidy-18")[0]
    assert f"^{project}/src/nav/b\\.cpp$" in tidy
    assert f"^{project}/src/c\\.cpp$" in tidy
    assert "a\\.cpp" not in tidy and ".*" not in tidy


def test_tidy_changed_with_nothing_changed_passes_without_running(tmp_path):
    result, lines, _ = run_lint(
        tmp_path, "--only=clang-tidy", "--tidy-changed", before_lint=branch_off_main
    )
    assert result.returncode == 0
    assert "no src/*.cpp changed since origin/main" in result.stdout
    assert not calls(lines, "run-clang-tidy-18")


def shallow_clone_of_a_branch(project: Path) -> None:
    upstream = project.parent / "upstream"
    upstream.mkdir()
    branch_off_main(upstream, change_two_files)
    git(upstream, "commit", "-qam", "change c")
    git(project, "init", "-q")
    url = f"file://{upstream}"
    git(project, "fetch", "-q", "--depth=1", url, "benw/1-x")
    git(project, "checkout", "-q", "--detach", "FETCH_HEAD")
    git(project, "fetch", "-q", "--depth=1", url, "+refs/heads/main:refs/remotes/origin/main")


def test_tidy_changed_in_a_shallow_clone_diffs_against_origin_main(tmp_path):
    _, lines, _ = run_lint(
        tmp_path,
        "--only=clang-tidy",
        "--tidy-changed",
        before_lint=shallow_clone_of_a_branch,
    )
    project = tmp_path / "project"
    tidy = calls(lines, "run-clang-tidy-18")[0]
    assert f"^{project}/src/nav/b\\.cpp$" in tidy
    assert f"^{project}/src/c\\.cpp$" in tidy
    assert "a\\.cpp" not in tidy


def test_tidy_changed_with_nothing_changed_needs_no_compile_database(tmp_path):
    result, lines, _ = run_lint(
        tmp_path,
        "--only=clang-tidy",
        "--tidy-changed",
        build_source=tmp_path / "main",
        tidy_build_dirs=(),
        before_lint=branch_off_main,
    )
    assert result.returncode == 0
    assert "no src/*.cpp changed since origin/main" in result.stdout
    assert not calls(lines, "cmake") and not calls(lines, "run-clang-tidy-18")


def test_tidy_changed_with_changes_and_no_compile_database_fails(tmp_path):
    result, lines, _ = run_lint(
        tmp_path,
        "--only=clang-tidy",
        "--tidy-changed",
        build_source=tmp_path / "main",
        tidy_build_dirs=(),
        before_lint=lambda project: branch_off_main(project, change_two_files),
    )
    assert result.returncode != 0 and "configure build-test/" in result.stdout
    assert not calls(lines, "run-clang-tidy-18")


def test_tidy_changed_without_origin_main_fails(tmp_path):
    result, lines, _ = run_lint(tmp_path, "--only=clang-tidy", "--tidy-changed")
    assert result.returncode != 0 and "found no origin/main" in result.stdout
    assert not calls(lines, "run-clang-tidy-18")
