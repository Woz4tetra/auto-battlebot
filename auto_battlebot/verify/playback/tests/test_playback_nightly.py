"""The nightly lockstep gate against past nightlies, and the report document it writes."""

from __future__ import annotations

import json
import subprocess
from pathlib import Path
from typing import IO

import pytest

from auto_battlebot.verify.playback import (
    check,
    cli,
    clips,
    digest,
    lockstep,
    metrics_report,
    realtime,
)
from auto_battlebot.verify.suites import playback_group

DEPTH_TOPIC = "/robot_markers"


def make_digest(
    hashes: dict[str, str], x: float = 1.0, red: list[str] | None = None, **metrics: float
) -> digest.Digest:
    values = {name: 0.5 for name in lockstep.METRIC_TOLERANCE} | metrics
    got = digest.Digest(hashes=hashes, metrics=values, red_checks=red or [])
    got.series = digest.Series(
        robots=[digest.RobotFrame({"our_robot_1": digest.Position(x, 0.5)})],
        commands=[digest.Command(0.1, 0.2)],
    )
    return got


def nightly(sha: str, got: digest.Digest, clip: str = "clip") -> lockstep.Nightly:
    return lockstep.Nightly(sha, 1, "2026-11-29T03:00:00Z", {clip: got.lockstep_reference()})


def test_first_nightly_runs_only_the_determinism_check() -> None:
    first = make_digest({"/a": "1", DEPTH_TOPIC: "1"})
    second = make_digest({"/a": "1", DEPTH_TOPIC: "2"}, x=1.000004)
    outcome = lockstep.gate_nightly("clip", first, second, None, None)
    assert outcome.problems == []
    assert outcome.notes[-1] == "clip: no previous run stored; gated on its own two runs only"
    assert outcome.max_robot_move_um == pytest.approx(4.0)
    assert outcome.entry().gate == "pass"


def test_two_runs_that_disagree_fail_the_clip() -> None:
    first = make_digest({"/a": "1"})
    outcome = lockstep.gate_nightly("clip", first, make_digest({"/a": "2"}), None, None)
    assert outcome.problems[0] == "clip: its two runs disagree"
    assert outcome.entry().gate == "fail"


def test_a_metric_past_tolerance_of_the_previous_nightly_fails() -> None:
    got = make_digest({"/a": "2"}, opponent_coverage=0.6)
    previous = nightly("aaaaaaaa1", make_digest({"/a": "1"}, opponent_coverage=0.5))
    outcome = lockstep.gate_nightly("clip", got, got, previous, None)
    assert outcome.problems == [
        "clip: opponent_coverage 0.6000 vs 0.5000 on the previous run aaaaaaaa (tolerance 0.05)"
    ]
    assert outcome.differing_topics == ["/a"]
    assert "clip:   opponent_coverage: 0.500000 -> 0.600000" in outcome.notes


def test_a_change_inside_tolerance_passes_and_lists_the_differing_topics() -> None:
    got = make_digest({"/a": "2"}, opponent_coverage=0.52)
    outcome = lockstep.gate_nightly(
        "clip", got, got, nightly("aaaaaaaa", make_digest({"/a": "1"})), None
    )
    assert outcome.problems == []
    assert outcome.entry().differing_topics == ["/a"]


def test_slow_drift_trips_the_seven_back_gate() -> None:
    got = make_digest({"/a": "1"}, our_jumps_per_min=3.5)
    previous = nightly("bbbbbbbb", make_digest({"/a": "1"}, our_jumps_per_min=2.0))
    seven_back = nightly("cccccccc", make_digest({"/a": "1"}, our_jumps_per_min=1.0))
    outcome = lockstep.gate_nightly("clip", got, got, previous, seven_back)
    assert outcome.problems == [
        "clip: our_jumps_per_min 3.5000 vs 1.0000 on the run 7 back cccccccc (tolerance 2.0)"
    ]


def test_a_red_check_the_previous_nightly_did_not_have_fails() -> None:
    got = make_digest({"/a": "1"}, red=["camera"])
    outcome = lockstep.gate_nightly(
        "clip", got, got, nightly("dddddddd", make_digest({"/a": "1"})), None
    )
    assert outcome.problems == ["clip: red checks ['camera'] not seen on the previous run dddddddd"]


def test_the_reference_keeps_the_newest_seven_nightlies(tmp_path: Path) -> None:
    path = tmp_path / "playback_last" / "m.json"
    for index in range(9):
        lockstep.save_nightly(path, nightly(f"sha{index}", make_digest({"/a": str(index)})))
    stored = lockstep.load_nightlies(path)
    assert [entry.sha for entry in stored] == [f"sha{i}" for i in range(2, 9)]
    assert stored[-1].clips["clip"].hashes == {"/a": "8"}
    assert stored[-1].clips["clip"].series == make_digest({}).series


def test_depth_noise_against_the_previous_nightly_is_not_a_differing_topic() -> None:
    previous = nightly("aaaaaaaa", make_digest({"/a": "1", DEPTH_TOPIC: "1"}))
    noisy = make_digest({"/a": "1", DEPTH_TOPIC: "2"}, x=1.000004)
    moved = make_digest({"/a": "1", DEPTH_TOPIC: "2"}, x=1.01)
    upstream = make_digest({"/a": "2", DEPTH_TOPIC: "2"}, x=1.000004)
    assert lockstep.gate_nightly("clip", noisy, noisy, previous, None).differing_topics == []
    assert lockstep.gate_nightly("clip", moved, moved, previous, None).differing_topics == [
        DEPTH_TOPIC
    ]
    assert lockstep.gate_nightly("clip", upstream, upstream, previous, None).differing_topics == [
        "/a",
        DEPTH_TOPIC,
    ]
    bare = lockstep.Nightly("aaaaaaaa", 1, "t", {"clip": previous.clips["clip"]})
    bare.clips["clip"].series = None
    assert lockstep.gate_nightly("clip", noisy, noisy, bare, None).differing_topics == [DEPTH_TOPIC]


def fake_replays(monkeypatch: pytest.MonkeyPatch, results: list[digest.Digest]) -> None:
    queue = list(results)
    monkeypatch.setattr(digest, "replay", lambda clip, tier, out_dir, app_root: queue.pop(0))
    monkeypatch.setattr(clips, "machine_class", lambda: "m")
    monkeypatch.setattr(
        clips,
        "selected_clips",
        lambda names: [clips.Clip("clip", "rec", "mrs_buff_mk3", 10, 0, Path("/x.svo2"))],
    )
    monkeypatch.setattr(realtime, "load_baselines", realtime.Baselines)
    monkeypatch.setenv("GITHUB_SHA", "eeeeeeee99")
    monkeypatch.setenv("GITHUB_RUN_NUMBER", "61")


def test_nightly_check_gates_on_the_reference_writes_a_new_one_and_a_clip_report(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    reference = tmp_path / "playback_last"
    lockstep.save_nightly(
        lockstep.nightly_file("m", reference), nightly("aaaaaaaa", make_digest({"/a": "1"}))
    )
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    monkeypatch.setattr(clips, "new_run_dir", lambda tier: run_dir)
    moved = make_digest({"/a": "2"}, moving_fraction=0.9)
    fake_replays(monkeypatch, [moved, moved])

    assert check.check("lockstep", reference_dir=reference) == 1

    stored = lockstep.load_nightlies(lockstep.nightly_file("m", reference))
    assert [(entry.sha, entry.forgejo_run) for entry in stored] == [
        ("aaaaaaaa", 1),
        ("eeeeeeee99", 61),
    ]
    report = metrics_report.ClipReport.read(run_dir)
    assert report.reference == metrics_report.Reference("aaaaaaaa", None)
    assert report.tolerances == lockstep.METRIC_TOLERANCE
    (entry,) = report.clips
    assert (entry.gate, entry.differing_topics) == ("fail", ["/a"])


def test_a_clip_whose_app_fails_still_reports(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    monkeypatch.setattr(clips, "new_run_dir", lambda tier: run_dir)
    fake_replays(monkeypatch, [])

    def crash(clip: clips.Clip, tier: str, out_dir: Path, app_root: Path) -> digest.Digest:
        raise RuntimeError("app exited 139 with 0 MCAPs")

    monkeypatch.setattr(digest, "replay", crash)
    assert check.check("lockstep", reference_dir=tmp_path / "last") == 1
    (entry,) = metrics_report.ClipReport.read(run_dir).clips
    assert entry.problems == ["clip: app exited 139 with 0 MCAPs"]
    assert entry.metrics == {}
    assert lockstep.load_nightlies(lockstep.nightly_file("m", tmp_path / "last"))[0].clips == {}


def test_nightly_verify_passes_nightly_to_the_lockstep_check_only(tmp_path: Path) -> None:
    lockstep_command = playback_group(tmp_path, "lockstep", nightly=True).steps[-1].command
    realtime_command = playback_group(tmp_path, "realtime", nightly=True).steps[-1].command
    assert lockstep_command[-1] == "--nightly"
    assert "--nightly" not in realtime_command


def entry(tier: str) -> metrics_report.ClipEntry:
    return metrics_report.ClipEntry("sphinx", tier, {"frames": 1800.0}, [], [], None, "pass", [])


def clip_report(run_dir: Path, tier: str, started_at: str, machine: str = "m") -> Path:
    run_dir.mkdir(parents=True)
    reference = metrics_report.Reference("aaaaaaaa", None) if tier == "lockstep" else None
    report = metrics_report.ClipReport(
        tier, machine, started_at, {"frames": 1.0}, reference, [entry(tier)]
    )
    return report.write(run_dir)


def test_report_joins_the_tier_runs_into_one_document(tmp_path: Path) -> None:
    clip_report(tmp_path / "2026-11-29T03-10-00_lockstep", "lockstep", "2026-11-29T03:10:00Z")
    clip_report(tmp_path / "2026-11-29T03-30-00_realtime", "realtime", "2026-11-29T03:30:00Z")
    (tmp_path / "2026-11-29T04-00-00_lockstep").mkdir()
    run_dirs = metrics_report.newest_run_dirs(tmp_path, clips.TIERS)
    assert [p.name for p in run_dirs] == [
        "2026-11-29T03-10-00_lockstep",
        "2026-11-29T03-30-00_realtime",
    ]
    report = metrics_report.build_report(run_dirs, "nightly", "nightly", "abc", 61)
    assert report.started_at == "2026-11-29T03:10:00Z"
    assert report.reference == metrics_report.Reference("aaaaaaaa", None)
    assert report.clips == [entry("lockstep"), entry("realtime")]
    row = report.row()
    assert {key: row[key] for key in metrics_report.COLUMNS} == {
        "kind": "nightly",
        "side": "nightly",
        "sha": "abc",
        "base_sha": None,
        "pr": None,
        "forgejo_run": 61,
        "machine_class": "m",
        "started_at": "2026-11-29T03:10:00Z",
    }
    assert row["doc"] == report.to_json()
    assert metrics_report.Report.from_json(row["doc"]) == report


def test_report_refuses_runs_from_two_machine_classes(tmp_path: Path) -> None:
    clip_report(tmp_path / "a", "lockstep", "2026-11-29T03:10:00Z", "m1")
    clip_report(tmp_path / "b", "realtime", "2026-11-29T03:20:00Z", "m2")
    with pytest.raises(ValueError, match="more than one machine class"):
        metrics_report.build_report([tmp_path / "a", tmp_path / "b"], "nightly", "nightly", "x", 1)


def spooled(spool: Path, started_at: str) -> Path:
    report = metrics_report.Report(
        "nightly", "nightly", "abc", None, None, 1, "m", started_at, {}, None, [entry("lockstep")]
    )
    return metrics_report.spool(report, spool)


def test_post_sends_the_backlog_oldest_first_and_stops_when_unreachable(tmp_path: Path) -> None:
    spool = tmp_path / "spool"
    old = spooled(spool, "2026-11-27T03:00:00Z")
    bad = spooled(spool, "2026-11-28T03:00:00Z")
    new = spooled(spool, "2026-11-29T03:00:00Z")
    replies = [
        metrics_report.Response(201, ""),
        metrics_report.Response(400, "report columns disagree with doc"),
        metrics_report.Response(0, "timed out"),
    ]
    sent: list[str] = []

    def sender(request: metrics_report.urllib.request.Request) -> metrics_report.Response:
        assert request.get_header("Authorization") == "Bearer t"
        assert request.get_header("Prefer") == "resolution=ignore-duplicates"
        assert request.full_url.endswith(
            "/report?on_conflict=forgejo_run,machine_class,side,started_at"
        )
        assert isinstance(request.data, bytes)
        sent.append(json.loads(request.data)["started_at"])
        return replies.pop(0)

    result = metrics_report.post_spool("t", spool, "https://api", sender)
    assert sent == ["2026-11-27T03:00:00Z", "2026-11-28T03:00:00Z", "2026-11-29T03:00:00Z"]
    assert result.posted == [old] and result.kept == [new]
    assert result.rejected == [spool / "rejected" / bad.name]
    assert sorted(p.name for p in spool.glob("*.json")) == [new.name]


def test_post_without_a_token_keeps_the_spool_and_passes(tmp_path: Path) -> None:
    path = spooled(tmp_path, "2026-11-29T03:00:00Z")
    assert metrics_report.post(tmp_path, tmp_path / "missing_token") == 0
    assert path.exists()


def test_history_reads_measure_and_prints_oldest_first(capsys: pytest.CaptureFixture[str]) -> None:
    rows = [
        {
            "started_at": "2026-11-29T03:00:00+00:00",
            "sha": "bbbbbbbbb",
            "forgejo_run": 61,
            "side": "nightly",
            "value": 0.9,
            "tolerance": 0.05,
        },
        {
            "started_at": "2026-11-28T03:00:00+00:00",
            "sha": "aaaaaaaaa",
            "forgejo_run": 60,
            "side": "nightly",
            "value": 0.88,
            "tolerance": 0.05,
        },
    ]
    seen: list[str] = []

    def sender(request: metrics_report.urllib.request.Request) -> metrics_report.Response:
        seen.append(request.full_url)
        return metrics_report.Response(200, json.dumps(rows))

    assert metrics_report.history("sphinx", "opponent_coverage", 30, sender=sender) == 0
    assert seen == [
        f"{metrics_report.METRICS_API}/measure?clip=eq.sphinx&metric=eq.opponent_coverage"
        "&kind=eq.nightly&order=started_at.desc%2Creport_id.desc&limit=30"
    ]
    lines = capsys.readouterr().out.splitlines()
    assert lines[1].split()[:2] == ["2026-11-28T03:00:00+00:00", "aaaaaaaa"]
    assert lines[2].split()[-1] == "+0.0200"
    assert lines[-1] == "tolerance 0.05"


def test_one_run_per_clip_skips_the_determinism_check() -> None:
    got = make_digest({"/a": "2"})
    outcome = lockstep.gate_nightly(
        "clip", got, None, nightly("aaaaaaaa", make_digest({"/a": "1"})), None
    )
    assert (outcome.problems, outcome.max_robot_move_um) == ([], None)
    assert outcome.differing_topics == ["/a"]


def test_run_clip_runs_the_app_from_its_own_checkout(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    seen: list[tuple[list[str], Path, dict[str, str]]] = []

    def run(
        command: list[str],
        cwd: Path,
        env: dict[str, str],
        stdout: IO[str],
        stderr: int,
        timeout: float,
        check: bool,
    ) -> subprocess.CompletedProcess[bytes]:
        seen.append((command, cwd, env))
        (tmp_path / "out" / "x.mcap").write_bytes(b"")
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(clips.subprocess, "run", run)
    monkeypatch.setattr(clips, "wheel_tensorrt_dir", lambda: Path("/wheel"))
    monkeypatch.setenv("LD_LIBRARY_PATH", "/other")
    c = clips.Clip("clip", "rec", "mrs_buff_mk3", 10, 0, Path("/x.svo2"))
    clips.run_clip(c, "lockstep", tmp_path / "out", tmp_path / "side")
    ((command, cwd, env),) = seen
    assert command[0] == str(tmp_path / "side" / "build" / "auto_battlebot")
    assert cwd == tmp_path / "side"
    assert env["LD_LIBRARY_PATH"] == "/wheel:/other"


def test_tensorrt_tag_follows_the_wheel_that_builds_the_engines(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    wheel, system = tmp_path / "wheel", tmp_path / "system"
    wheel.mkdir()
    system.mkdir()
    (wheel / "libnvinfer_builder_resource_sm86.so.10.14.1").touch()
    (system / "libnvinfer.so.10.16.0").touch()
    (system / "libnvinfer.so.10").symlink_to("libnvinfer.so.10.16.0")
    monkeypatch.setattr(clips, "SYSTEM_LIB_DIRS", (system,))
    monkeypatch.setattr(clips, "wheel_tensorrt_dir", lambda: wheel)
    assert clips.tensorrt_tag() == "trt10.14"
    monkeypatch.setattr(clips, "wheel_tensorrt_dir", lambda: None)
    assert clips.tensorrt_tag() == "trt10.16"


def test_app_environment_is_untouched_without_a_tensorrt_wheel(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(clips, "wheel_tensorrt_dir", lambda: None)
    monkeypatch.setenv("LD_LIBRARY_PATH", "/other")
    assert clips.app_environment()["LD_LIBRARY_PATH"] == "/other"


def test_check_cli_takes_a_reference_runs_and_app_root() -> None:
    args = cli.parse_args(["check", "--reference", "ref", "--runs", "1", "--app-root", "side"])
    assert (args.reference, args.runs, args.app_root) == (Path("ref"), 1, Path("side"))
    nightly_args = cli.parse_args(["check", "--nightly"])
    assert nightly_args.reference == lockstep.NIGHTLY_REFERENCE_DIR
    assert cli.parse_args(["check"]).reference is None


def test_a_relative_app_root_runs_the_binary_it_names(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    (tmp_path / "side" / "build").mkdir(parents=True)
    (tmp_path / "side" / "build" / "auto_battlebot").write_text("")
    monkeypatch.chdir(tmp_path)
    seen: list[Path] = []
    monkeypatch.setattr(cli, "check", lambda tier, names, ref, runs, root: seen.append(root) or 0)
    assert cli.main(["check", "--app-root", "side"]) == 0
    assert seen == [tmp_path / "side"]


def test_a_missing_binary_is_a_clip_problem_not_a_crash(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    monkeypatch.setattr(clips, "new_run_dir", lambda tier: run_dir)
    fake_replays(monkeypatch, [])

    def missing(clip: clips.Clip, tier: str, out_dir: Path, app_root: Path) -> digest.Digest:
        raise FileNotFoundError(2, "No such file or directory", "build/auto_battlebot")

    monkeypatch.setattr(digest, "replay", missing)
    assert check.check("lockstep", reference_dir=tmp_path / "ref") == 1
    (entry,) = metrics_report.ClipReport.read(run_dir).clips
    assert entry.gate == "fail" and "No such file" in entry.problems[0]


def test_the_sha_of_another_checkout_ignores_github_sha(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    monkeypatch.setenv("GITHUB_SHA", "workflow")
    assert metrics_report.current_sha() == "workflow"
    side = tmp_path / "side"
    metrics_report.subprocess.run(["git", "init", "-q", str(side)], check=True)
    metrics_report.subprocess.run(
        [
            "git",
            "-C",
            str(side),
            "-c",
            "user.name=t",
            "-c",
            "user.email=t@t",
            "commit",
            "-q",
            "--allow-empty",
            "-m",
            "x",
        ],
        check=True,
    )
    assert len(metrics_report.current_sha(side)) == 40


def test_one_run_with_nothing_stored_says_it_gated_nothing() -> None:
    outcome = lockstep.gate_nightly("clip", make_digest({"/a": "1"}), None, None, None)
    assert outcome.notes == ["clip: no previous run stored; nothing to gate on"]


def test_an_unreadable_spooled_document_is_rejected_without_a_request(tmp_path: Path) -> None:
    (tmp_path / "2026-11-29_broken.json").write_text('{"kind": "nightly"}')

    def sender(request: metrics_report.urllib.request.Request) -> metrics_report.Response:
        raise AssertionError("sent a document that does not parse")

    result = metrics_report.post_spool("t", tmp_path, "https://api", sender)
    assert result.rejected == [tmp_path / "rejected" / "2026-11-29_broken.json"]
