from __future__ import annotations

import os
import subprocess
from pathlib import Path

import pytest
import yaml

from auto_battlebot.json_types import ParsedTable, as_dict, as_list
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.verify import cli, suites
from auto_battlebot.verify.selection import Scope, Selection, everything


def names(groups: list[suites.Group]) -> list[str]:
    return [group.name for group in groups]


def step_names(group: suites.Group) -> list[str]:
    return [step.name for step in group.steps]


@pytest.mark.parametrize(
    ("fast", "target", "nightly", "gpu_ok", "expected"),
    [
        (True, None, False, True, ["-m", "not slow"]),
        (False, None, False, True, []),
        (True, "jetson", False, True, ["-m", "jetson and not slow and not gpu"]),
        (True, "x86", False, True, ["-m", "not slow and not gpu"]),
        (False, "x86", True, True, []),
        (False, "x86", True, False, ["-m", "not gpu"]),
        (False, "jetson", True, True, ["-m", "jetson"]),
    ],
)
def test_pytest_markers_split_by_target_and_tier(
    fast: bool, target: str | None, nightly: bool, gpu_ok: bool, expected: list[str]
) -> None:
    assert suites.pytest_markers(fast, target, nightly, gpu_ok) == expected


def nightly_steps(
    monkeypatch: pytest.MonkeyPatch, root: Path, target: str, gpu: int | None
) -> dict[str, suites.Step]:
    ran: dict[str, suites.Step] = {}

    def record(step: suites.Step, log_dir: Path, stream: bool = False) -> suites.StepResult:
        ran[step.name] = step
        return suites.StepResult(step.name, True, 0.0, log_dir, step.command)

    monkeypatch.setattr(cli, "free_gpu", lambda: gpu)
    monkeypatch.setattr(suites, "run_step", record)
    cli.verify(root, None, fast=False, playback=("lockstep",), target=target, nightly=True)
    return ran


def test_x86_nightly_pins_test_and_playback_steps_to_the_free_gpu(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    ran = nightly_steps(monkeypatch, tmp_path, "x86", 1)
    for name in ("pytest", "gtest run", "gtest asan run", "gtest tsan run", "playback lockstep"):
        assert ran[name].env["CUDA_VISIBLE_DEVICES"] == "1"
        assert ran[name].env["CUDA_DEVICE_ORDER"] == "PCI_BUS_ID"
    assert "TSAN_OPTIONS" in ran["gtest tsan run"].env
    assert "not gpu" not in ran["pytest"].command
    assert "using GPU 1" in capsys.readouterr().out


def test_x86_nightly_defers_gpu_tests_when_no_gpu_is_free(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    ran = nightly_steps(monkeypatch, tmp_path, "x86", None)
    assert "not gpu" in ran["pytest"].command
    assert all("CUDA_VISIBLE_DEVICES" not in step.env for step in ran.values())
    assert "gpu tests deferred: no free GPU" in capsys.readouterr().out


def test_jetson_nightly_does_not_pick_a_gpu(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    ran = nightly_steps(monkeypatch, tmp_path, "jetson", 1)
    assert "playback realtime" in ran
    assert all("CUDA_VISIBLE_DEVICES" not in step.env for step in ran.values())


def test_jetson_plan_runs_gtest_then_lints_protocol_on_its_build(tmp_path: Path) -> None:
    groups = suites.plan(tmp_path, everything(), fast=True, target="jetson")
    gtest = groups[0]
    assert step_names(gtest)[-3:] == ["gtest run", "protocol dump build", "lint protocol.ts"]
    protocol = gtest.steps[-1].command
    assert "--only=protocol" in protocol and "--dry-run" in protocol
    assert f"--protocol-dump={tmp_path / 'build-test' / 'remote_protocol_dump'}" in protocol


@pytest.mark.parametrize("target", ["jetson", "x86"])
def test_ci_plans_run_clang_tidy_as_its_own_group_on_build_test(
    tmp_path: Path, target: str
) -> None:
    groups = suites.plan(tmp_path, everything(), fast=True, target=target)
    tidy = next(group for group in groups if group.name == "clang-tidy")
    assert step_names(tidy) == ["tidy configure", "lint clang-tidy"]
    assert str(tmp_path / "build-test") in tidy.steps[0].command
    command = tidy.steps[-1].command
    assert "--only=clang-tidy" in command and "--strict" in command and "--tidy-changed" in command
    assert f"--tidy-build={tmp_path / 'build-test'}" in command
    assert suites.only_group([], groups, "clang-tidy") == ([], [tidy])


def test_jetson_runs_clang_tidy_after_the_gtest_build(tmp_path: Path) -> None:
    assert names(suites.plan(tmp_path, everything(), target="jetson"))[:2] == [
        "gtest",
        "clang-tidy",
    ]


def test_clang_tidy_reuses_a_configured_build_test(tmp_path: Path) -> None:
    (tmp_path / "build-test").mkdir()
    (tmp_path / "build-test" / "Makefile").touch()
    tidy = suites.tidy_group(tmp_path, nightly=False)
    assert step_names(tidy) == ["lint clang-tidy"]


@pytest.mark.parametrize("target", ["jetson", "x86"])
def test_nightly_runs_clang_tidy_over_all_of_src(tmp_path: Path, target: str) -> None:
    groups = suites.plan(tmp_path, everything(), target=target, nightly=True)
    tidy = next(group for group in groups if group.name == "clang-tidy")
    assert "--tidy-changed" not in tidy.steps[-1].command


def test_local_plan_leaves_protocol_and_clang_tidy_to_lint(tmp_path: Path) -> None:
    groups = suites.plan(tmp_path, everything())
    assert "clang-tidy" not in names(groups)
    assert "lint protocol.ts" not in step_names(groups[0])


def test_jetson_nightly_adds_release_and_asan_builds(tmp_path: Path) -> None:
    push = names(suites.plan(tmp_path, everything(), target="jetson"))
    nightly = names(suites.plan(tmp_path, everything(), target="jetson", nightly=True))
    assert nightly == [*push, "release", "gtest asan"]
    asan = suites.asan_group(tmp_path, everything())
    assert "-DAUTO_BATTLEBOT_SANITIZER=address" in asan.steps[0].command
    assert str(tmp_path / "build-asan") in asan.steps[0].command
    run = asan.steps[-1]
    assert run.env["LSAN_OPTIONS"] == f"suppressions={tmp_path / 'lsan.supp'}"
    asan_options = run.env["ASAN_OPTIONS"].split(":")
    assert "protect_shadow_gap=0" in asan_options
    assert "detect_container_overflow=0" in asan_options
    assert "halt_on_error=1" in run.env["UBSAN_OPTIONS"].split(":")


def test_lint_applies_locally_checks_on_x86_and_skips_on_jetson(tmp_path: Path) -> None:
    [local] = suites.lint_steps(tmp_path)
    [x86] = suites.lint_steps(tmp_path, "x86")
    [x86_nightly] = suites.lint_steps(tmp_path, "x86", nightly=True)
    assert "--dry-run" not in local.command
    skips = {"--skip=protocol", "--skip=clang-tidy"}
    assert {"--dry-run", "--strict", "--skip=mypy", *skips} <= set(x86.command)
    assert skips <= set(x86_nightly.command) and "--skip=mypy" not in x86_nightly.command
    assert "--quick" not in x86.command + x86_nightly.command
    assert suites.lint_steps(tmp_path, "jetson") == []


def test_playback_configures_a_missing_release_build(tmp_path: Path) -> None:
    fresh = suites.playback_group(tmp_path, "lockstep")
    assert step_names(fresh)[0] == "release configure"
    (tmp_path / "build").mkdir()
    (tmp_path / "build" / "Makefile").write_text("")
    assert step_names(suites.playback_group(tmp_path, "lockstep"))[0] == "app build"


def test_sequential_run_finishes_each_group_before_the_next(tmp_path: Path) -> None:
    out = tmp_path / "order"
    slow = suites.Group(
        "slow", [suites.Step("a", ["sh", "-c", f"sleep 0.3; echo a >> {out}"], tmp_path)]
    )
    quick = suites.Group("quick", [suites.Step("b", ["sh", "-c", f"echo b >> {out}"], tmp_path)])
    suites.run([slow, quick], tmp_path / "logs", parallel=False)
    assert out.read_text().split() == ["a", "b"]


def test_target_restricts_the_listed_suites(capsys: pytest.CaptureFixture[str]) -> None:
    assert cli.main(["--list", "--target", "jetson", "--nightly"]) == 0
    jetson = capsys.readouterr().out.splitlines()
    assert jetson == ["gtest: all", "pytest: all", "playback realtime: every clip"]
    assert cli.main(["--list", "--target", "x86"]) == 0
    x86 = capsys.readouterr().out.splitlines()
    assert x86 == ["pytest: all", "synthetic: all", "firmware: all", "web: all"]


def test_nightly_needs_a_target() -> None:
    assert cli.main(["--nightly"]) == 2


def write_test(root: Path, rel: str, body: str) -> None:
    path = root / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(body)


def test_jetson_pytest_names_only_marked_files_so_x86_imports_never_load(tmp_path: Path) -> None:
    write_test(
        tmp_path,
        "auto_battlebot/tests/test_trt.py",
        "import pytest\npytestmark = pytest.mark.jetson\n",
    )
    write_test(tmp_path, "auto_battlebot/tests/test_sim.py", "import mujoco\n")
    command = (
        suites.pytest_group(tmp_path, everything(), fast=True, target="jetson").steps[0].command
    )
    assert command[-1] == "auto_battlebot/tests/test_trt.py"
    assert "auto_battlebot/tests/test_sim.py" not in command


def test_jetson_skips_pytest_when_no_changed_test_is_marked(tmp_path: Path) -> None:
    write_test(
        tmp_path,
        "auto_battlebot/tests/test_trt.py",
        "import pytest\npytestmark = pytest.mark.jetson\n",
    )
    scopes = {name: Scope(run=False) for name in ("gtest", "synthetic", "firmware", "web")}
    scopes["pytest"] = Scope(run=True, items={"auto_battlebot/tests/test_sim.py"})
    assert names(suites.plan(tmp_path, Selection(scopes), target="jetson")) == []
    scopes["pytest"] = Scope(run=True, items={"auto_battlebot/tests/test_trt.py"})
    assert names(suites.plan(tmp_path, Selection(scopes), target="jetson")) == ["pytest"]


def test_gtest_runs_with_a_private_tmpdir_inside_its_build(tmp_path: Path) -> None:
    run = next(
        step
        for step in suites.gtest_group(tmp_path, everything()).steps
        if step.name == "gtest run"
    )
    assert run.env["TMPDIR"] == str(tmp_path / "build-test" / "tmp")
    assert (tmp_path / "build-test" / "tmp").is_dir()


def test_tail_names_every_failed_gtest_case_even_far_above_the_tail(tmp_path: Path) -> None:
    log = tmp_path / "gtest_run.log"
    lines = [
        "[ RUN      ] A.one",
        "[  FAILED  ] A.one (3 ms)",
        *[f"noise {i}" for i in range(200)],
        "[  FAILED  ] B.two (1 ms)",
        "[  FAILED  ] 2 tests, listed below:",
        "[  FAILED  ] A.one",
        "[  FAILED  ] B.two",
    ]
    log.write_text("\n".join(lines))
    out = suites.tail(log, lines=3).splitlines()
    assert out[:2] == ["failed: A.one", "failed: B.two"]
    assert out[2:] == lines[-3:]


def test_tail_of_a_passing_style_log_has_no_failed_lines(tmp_path: Path) -> None:
    log = tmp_path / "x.log"
    log.write_text("a\nb\nc")
    assert suites.tail(log, lines=2) == "b\nc"


def test_every_planned_group_has_a_group_name_and_a_ci_step(tmp_path: Path) -> None:
    planned = {
        suites.group_slug(name)
        for target in suites.TARGETS
        for name in names(suites.plan(tmp_path, everything(), target=target, nightly=True))
    }
    planned |= {
        suites.group_slug(suites.playback_group(tmp_path, t).name) for t in ("lockstep", "realtime")
    }
    assert planned | {"lint"} == set(suites.GROUPS)
    workflow = (REPO_ROOT / ".forgejo" / "workflows" / "verify.yml").read_text()
    for name in suites.GROUPS:
        assert f"--stream --group {name}\n" in workflow


def test_only_group_picks_one_group_and_lint_picks_the_before_steps(tmp_path: Path) -> None:
    lint = suites.Step("lint", ["true"], tmp_path)
    jetson = cli.restrict(everything(), suites.TARGET_SUITES["jetson"])
    groups = suites.plan(tmp_path, jetson, target="jetson", nightly=True)
    assert suites.only_group([lint], groups, "lint") == ([lint], [])
    before, picked = suites.only_group([lint], groups, "gtest-asan")
    assert before == [] and names(picked) == ["gtest asan"]
    assert suites.only_group([lint], groups, "web") == ([], [])


def test_stream_echoes_output_and_still_logs_it(
    tmp_path: Path, capfd: pytest.CaptureFixture[str]
) -> None:
    out = tmp_path / "order"
    slow = suites.Group(
        "slow",
        [suites.Step("a", ["sh", "-c", f"sleep 0.3; echo a >> {out}; echo hello"], tmp_path)],
    )
    quick = suites.Group("quick", [suites.Step("b", ["sh", "-c", f"echo b >> {out}"], tmp_path)])
    results = suites.run([slow, quick], tmp_path / "logs", stream=True)
    assert out.read_text().split() == ["a", "b"]
    assert "hello" in capfd.readouterr().out
    assert "hello" in results[0].log.read_text()


def test_x86_adds_gtest_only_at_nightly() -> None:
    assert "gtest" not in suites.target_suites("x86", nightly=False)
    assert "gtest" in suites.target_suites("x86", nightly=True)
    assert suites.target_suites("jetson", nightly=True) == suites.TARGET_SUITES["jetson"]


def test_x86_nightly_plans_gtest_without_the_jetson_protocol_lint(tmp_path: Path) -> None:
    selection = cli.restrict(everything(), suites.target_suites("x86", nightly=True))
    groups = suites.plan(tmp_path, selection, target="x86", nightly=True)
    assert names(groups)[:2] == ["gtest", "clang-tidy"]
    assert "lint protocol.ts" not in step_names(groups[0])
    push = cli.restrict(everything(), suites.target_suites("x86", nightly=False))
    assert "gtest" not in names(suites.plan(tmp_path, push, fast=True, target="x86"))


def test_verify_yml_runs_the_gtest_step_on_x86_only_at_nightly() -> None:
    workflow = (REPO_ROOT / ".forgejo" / "workflows" / "verify.yml").read_text()
    step = workflow[workflow.index("- name: gtest\n") :].split("- name:", 2)[1]
    assert "inputs.runs-on == 'jetson' || contains(inputs.args, '--nightly')" in step


def workflow_yaml(name: str) -> ParsedTable:
    text = (REPO_ROOT / ".forgejo" / "workflows" / name).read_text()
    loaded = yaml.load(text, Loader=yaml.BaseLoader)
    return as_dict(loaded, name)


def test_both_nightly_boxes_replay_lockstep_and_only_the_jetson_real_time() -> None:
    jobs = as_dict(workflow_yaml("nightly.yml")["jobs"], "jobs")
    for box in ("jetson", "x86"):
        inputs = as_dict(as_dict(jobs[box], box)["with"], "with")
        assert "--playback" in str(inputs["args"]).split()
        assert inputs["playback-data"] == "true"
    assert cli.nightly_tiers("x86", nightly=True) == ()
    assert cli.nightly_tiers("jetson", nightly=True) == ("realtime",)


def test_only_a_nightly_that_passed_on_both_boxes_records_its_sha() -> None:
    jobs = as_dict(workflow_yaml("nightly.yml")["jobs"], "jobs")
    record = as_dict(jobs["record"], "record")
    assert set(as_list(record["needs"], "needs")) == {"changed", "jetson", "x86"}
    assert "success()" in str(record["if"])
    assert record["runs-on"] == as_dict(jobs["changed"], "changed")["runs-on"]
    verify = (REPO_ROOT / ".forgejo" / "workflows" / "verify.yml").read_text()
    assert "nightly_last_sha" not in verify


@pytest.mark.parametrize(
    ("event", "recorded", "expected"),
    [
        ("schedule", "abc", "run=false"),
        ("schedule", "older", "run=true"),
        ("schedule", None, "run=true"),
        ("workflow_dispatch", "abc", "run=true"),
    ],
)
def test_nightly_skips_only_a_recorded_sha(
    tmp_path: Path, event: str, recorded: str | None, expected: str
) -> None:
    jobs = as_dict(workflow_yaml("nightly.yml")["jobs"], "jobs")
    steps = as_list(as_dict(jobs["changed"], "changed")["steps"], "steps")
    script = str(as_dict(steps[0], "check")["run"])
    (tmp_path / "ci-data").mkdir()
    if recorded is not None:
        (tmp_path / "ci-data" / "nightly_last_sha").write_text(f"{recorded}\n")
    output = tmp_path / "output"
    env = {
        "PATH": os.environ["PATH"],
        "HOME": str(tmp_path),
        "GITHUB_OUTPUT": str(output),
        "SHA": "abc",
        "EVENT": event,
    }
    subprocess.run(["bash", "-e", "-c", script], env=env, check=True)
    assert output.read_text().strip() == expected


def test_playback_data_gates_the_clip_check_and_engine_build() -> None:
    jobs = as_dict(workflow_yaml("verify.yml")["jobs"], "jobs")
    steps = as_list(as_dict(jobs["verify"], "verify")["steps"], "steps")
    gated = {
        str(as_dict(step, "step")["name"]): str(as_dict(step, "step").get("if")) for step in steps
    }
    assert gated["check clips"] == "${{ inputs.playback-data }}"
    assert gated["build engines"] == "${{ inputs.playback-data }}"


def test_x86_nightly_adds_asan_tsan_and_firmware_builds(tmp_path: Path) -> None:
    nightly = cli.restrict(everything(), suites.target_suites("x86", nightly=True))
    planned = names(suites.plan(tmp_path, nightly, target="x86", nightly=True))
    assert planned[-3:] == ["gtest asan", "gtest tsan", "firmware build"]
    push = cli.restrict(everything(), suites.target_suites("x86", nightly=False))
    pushed = names(suites.plan(tmp_path, push, target="x86"))
    assert not {"gtest asan", "gtest tsan", "firmware build"} & set(pushed)


def test_tsan_group_builds_build_tsan_and_runs_without_aslr(tmp_path: Path) -> None:
    tsan = suites.tsan_group(tmp_path, everything())
    assert "-DAUTO_BATTLEBOT_SANITIZER=thread" in tsan.steps[0].command
    assert str(tmp_path / "build-tsan") in tsan.steps[0].command
    run = tsan.steps[-1]
    assert run.command[:3] == [
        "setarch",
        "-R",
        str(tmp_path / "build-tsan" / "auto_battlebot_test"),
    ]
    assert run.env["TSAN_OPTIONS"] == f"suppressions={tmp_path / 'tsan.supp'}"


def test_firmware_build_runs_every_device_env_and_skips_native(tmp_path: Path) -> None:
    write_test(tmp_path, "firmware/b/platformio.ini", "[env]\nx = 1\n[env:native]\n[env:board]\n")
    write_test(tmp_path, "firmware/a/platformio.ini", "[platformio]\n[env:one]\n[env:two]\n")
    group = suites.firmware_build_group(tmp_path)
    assert step_names(group) == ["pio run a one", "pio run a two", "pio run b board"]
    assert group.steps[2].command[1:] == ["run", "-e", "board"]
    assert group.steps[2].cwd == tmp_path / "firmware" / "b"


def test_firmware_build_covers_every_device_env_in_the_repo() -> None:
    steps = set(step_names(suites.firmware_build_group(REPO_ROOT)))
    assert {
        "pio run mr_stabs_mk2 local",
        "pio run mr_stabs_mk2 ota",
        "pio run espnow_dongle qtpy_nopsram",
        "pio run BlHeli-Passthrough qtpy_esp32s3",
        "pio run velocity_jig adalogger",
    } <= steps
    assert not any(name.endswith(" native") for name in steps)


def test_verify_yml_runs_sanitizers_and_firmware_builds_on_the_x86_nightly() -> None:
    jobs = as_dict(workflow_yaml("verify.yml")["jobs"], "jobs")
    steps = as_list(as_dict(jobs["verify"], "verify")["steps"], "steps")
    gated = {
        str(as_dict(step, "step")["name"]): str(as_dict(step, "step").get("if")) for step in steps
    }
    assert "inputs.runs-on" not in gated["gtest asan"]
    for name in ("gtest asan", "gtest tsan", "firmware build"):
        assert "contains(inputs.args, '--nightly')" in gated[name]
    for name in ("gtest tsan", "firmware build"):
        assert "inputs.runs-on == 'x86'" in gated[name]
