from __future__ import annotations

import argparse
import json
import subprocess
import threading
import urllib.parse
from collections.abc import Callable, Iterator
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import TypeAlias

import pytest

from auto_battlebot.ci import field, status
from auto_battlebot.ci.forge import api, cli, git, issues, prune, pulls, runs
from auto_battlebot.ci.origin import NotOnForgejoError
from auto_battlebot.ci.status import Forge
from auto_battlebot.json_types import JsonValue

REPO = "/api/v1/repos/beb/auto-battlebot"
NOW = datetime(2026, 11, 28, 12, 0, tzinfo=timezone.utc)
Route: TypeAlias = "JsonValue | tuple[int, str] | Callable[[dict[str, list[str]]], str]"


class StubHandler(BaseHTTPRequestHandler):
    """Answers from the `Forgejo` instance the server was made with."""

    server: StubServer

    def do_GET(self) -> None:
        stub = self.server.stub
        parsed = urllib.parse.urlsplit(self.path)
        query = urllib.parse.parse_qs(parsed.query)
        stub.queries.append((parsed.path, query))
        body = stub.routes.get(parsed.path)
        if callable(body):
            body = body(query)
        if body is None:
            self.reply(404, b'{"message":"not found"}', "application/json")
        elif isinstance(body, tuple):
            self.reply(body[0], json.dumps({"message": body[1]}).encode(), "text/json")
        elif isinstance(body, str):
            self.reply(200, body.encode(), "text/plain")
        else:
            self.reply(200, json.dumps(body).encode(), "application/json")

    def do_POST(self) -> None:
        stub = self.server.stub
        path = urllib.parse.urlsplit(self.path).path
        sent = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        stub.writes[self.command].append((path, sent))
        body = stub.routes.get((self.command, path))
        if isinstance(body, tuple):
            self.reply(body[0], json.dumps({"message": body[1]}).encode(), "text/json")
        else:
            self.reply(201, json.dumps(body).encode(), "application/json")

    def do_PATCH(self) -> None:
        self.do_POST()

    def reply(self, code: int, data: bytes, kind: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, format: str, *args: str | int) -> None:
        pass


class StubServer(ThreadingHTTPServer):
    def __init__(self, stub: Forgejo) -> None:
        super().__init__(("127.0.0.1", 0), StubHandler)
        self.stub = stub


class Forgejo:
    """A stub Forgejo: routes keyed by GET path or (method, path), answering JSON, text, errors."""

    def __init__(self) -> None:
        self.routes: dict[str | tuple[str, str], Route] = {REPO: {"default_branch": "main"}}
        self.queries: list[tuple[str, dict[str, list[str]]]] = []
        self.posts: list[tuple[str, JsonValue]] = []
        self.patches: list[tuple[str, JsonValue]] = []
        self.writes = {"POST": self.posts, "PATCH": self.patches}
        self.server = StubServer(self)
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def client(self) -> api.Client:
        return api.Client(Forge(self.url, "beb/auto-battlebot", "secret"), timeout=5)


@pytest.fixture
def stub() -> Iterator[Forgejo]:
    server = Forgejo()
    yield server
    server.server.shutdown()


def run(run_id: int, status: str = "success") -> dict[str, JsonValue]:
    return {
        "id": run_id,
        "index_in_repo": run_id,
        "status": status,
        "title": f"commit {run_id}",
        "workflow_id": "push.yml",
        "prettyref": "main",
        "event": "push",
        "duration": 153_000_000_000,
        "created": "2026-11-28T09:00:00Z",
        "commit_sha": "f" * 40,
        "html_url": f"http://forge/runs/{run_id}",
    }


def step(number: int, name: str, status: str) -> JsonValue:
    return {"number": number, "name": name, "status": status}


def failed_run(stub: Forgejo) -> None:
    stub.routes[f"{REPO}/actions/runs"] = {"workflow_runs": [run(12, "failure")]}
    stub.routes[f"{REPO}/actions/runs/12/jobs"] = [
        {"id": 37, "name": "caller", "status": "failure", "attempt": 1},
        {"id": 40, "name": "verify x86", "status": "failure", "attempt": 2},
        {"id": 41, "name": "verify jetson", "status": "success", "attempt": 1},
    ]
    stub.routes[f"{REPO}/actions/jobs/37"] = {
        "id": 37,
        "name": "caller",
        "status": "failure",
        "attempt": 1,
        "steps": [step(0, "Set up job", "failure"), step(1, "Complete job", "cancelled")],
    }
    stub.routes[f"{REPO}/actions/jobs/40"] = {
        "id": 40,
        "name": "verify x86",
        "status": "failure",
        "attempt": 2,
        "steps": [step(0, "checkout", "success"), step(1, "verify", "failure")],
    }
    stub.routes[f"{REPO}/actions/jobs/41"] = {
        "id": 41,
        "name": "verify jetson",
        "status": "success",
        "attempt": 1,
        "steps": [step(0, "verify", "success")],
    }
    stub.routes[f"{REPO}/actions/jobs/37/logs"] = (500, "dbfs open: file does not exist")
    stub.routes[f"{REPO}/actions/jobs/40/logs"] = lambda q: f"step {q['step'][0]} line\nmore\n"
    stub.routes[f"{REPO}/actions/jobs/41/logs"] = "jetson line\n"


@pytest.mark.parametrize(
    ("arg", "ref"),
    [
        (None, runs.RunRef()),
        ("14", runs.RunRef(14)),
        ("https://h/forgejo/beb/r/actions/runs/14", runs.RunRef(14)),
        ("https://h/forgejo/beb/r/actions/runs/14/jobs/0/attempt/1", runs.RunRef(14, 0, 1)),
        ("https://h/forgejo/beb/r/actions/runs/9/jobs/3", runs.RunRef(9, 3)),
    ],
)
def test_run_refs_parse_from_numbers_and_web_urls(arg: str | None, ref: runs.RunRef) -> None:
    assert runs.parse_run_ref(arg) == ref


def test_a_bad_run_ref_is_rejected() -> None:
    with pytest.raises(ValueError):
        runs.parse_run_ref("https://h/forgejo/beb/r/pulls/3")


def test_a_run_number_is_looked_up_by_run_number(stub: Forgejo) -> None:
    stub.routes[f"{REPO}/actions/runs"] = {"workflow_runs": [run(14)]}
    found = runs.find_run(stub.client(), runs.RunRef(14), None)
    assert found.id == 14
    assert stub.queries[-1][1] == {"run_number": ["14"]}


def test_no_run_ref_means_the_newest_run_on_head(stub: Forgejo) -> None:
    stub.routes[f"{REPO}/actions/runs"] = {"workflow_runs": [run(3), run(5), run(4)]}
    found = runs.find_run(stub.client(), runs.RunRef(), "a" * 40)
    assert found.id == 5
    assert stub.queries[-1][1] == {"head_sha": ["a" * 40]}


def test_a_missing_run_is_an_error(stub: Forgejo) -> None:
    stub.routes[f"{REPO}/actions/runs"] = {"workflow_runs": []}
    with pytest.raises(api.ForgeError, match="pushed"):
        runs.find_run(stub.client(), runs.RunRef(), "a" * 40)


def test_jobs_without_steps_are_refetched_and_keep_their_order(stub: Forgejo) -> None:
    failed_run(stub)
    jobs = runs.run_jobs(stub.client(), 12)
    assert [j.id for j in jobs] == [37, 40, 41]
    assert all(j.steps for j in jobs)


def test_a_url_job_index_selects_by_position_and_a_job_id_by_id(stub: Forgejo) -> None:
    failed_run(stub)
    jobs = runs.run_jobs(stub.client(), 12)
    assert runs.select_jobs(jobs, 1, None)[0].id == 40
    assert runs.select_jobs(jobs, None, 41)[0].id == 41
    with pytest.raises(api.ForgeError):
        runs.select_jobs(jobs, 3, None)
    with pytest.raises(api.ForgeError):
        runs.select_jobs(jobs, None, 99)


def test_log_failed_reads_only_failed_steps_at_the_jobs_attempt(stub: Forgejo) -> None:
    failed_run(stub)
    client = stub.client()
    lines = list(runs.logs(client, runs.run_jobs(client, 12), True, None))
    assert lines == [
        "caller\tSet up job\t(no log: HTTP 500 on /actions/jobs/37/logs: "
        "dbfs open: file does not exist)",
        "caller\tComplete job\t(no log: HTTP 500 on /actions/jobs/37/logs: "
        "dbfs open: file does not exist)",
        "verify x86\tverify\tstep 1 line",
        "verify x86\tverify\tmore",
    ]
    log_queries = [q for p, q in stub.queries if p == f"{REPO}/actions/jobs/40/logs"]
    assert log_queries == [{"attempt": ["2"], "step": ["1"]}]


def test_log_reads_every_step_and_an_explicit_attempt_wins(stub: Forgejo) -> None:
    failed_run(stub)
    client = stub.client()
    jobs = runs.select_jobs(runs.run_jobs(client, 12), None, 40)
    lines = list(runs.logs(client, jobs, False, 1))
    assert lines[0] == "verify x86\tcheckout\tstep 0 line"
    assert len(lines) == 4
    assert {q["attempt"][0] for p, q in stub.queries if p.endswith("/40/logs")} == {"1"}


def test_view_lists_steps_only_for_red_jobs_unless_verbose(stub: Forgejo) -> None:
    failed_run(stub)
    client = stub.client()
    jobs = runs.run_jobs(client, 12)
    text = "\n".join(runs.view_lines(api.Run.from_api(run(12, "failure")), jobs, False, NOW))
    assert "X verify x86 (ID 40)" in text and "  X 1 verify" in text
    assert "✓ verify jetson (ID 41)" in text and "  ✓ 0 verify" not in text
    assert "#12 (failure, 2m33s)" in text and "3h ago" in text
    green = api.Run.from_api(run(12))
    assert "  ✓ 0 verify" in "\n".join(runs.view_lines(green, jobs, True, NOW))


def test_list_line_is_gh_shaped_tab_separated() -> None:
    fields = runs.list_line(api.Run.from_api(run(14)), NOW).split("\t")
    assert fields == ["✓", "commit 14", "push.yml", "main", "push", "14", "2m33s", "3h ago"]


@pytest.mark.parametrize(
    ("ns", "text"),
    [(0, "0s"), (9_000_000_000, "9s"), (153_000_000_000, "2m33s"), (13_680_000_000_000, "3h48m")],
)
def test_elapsed(ns: int, text: str) -> None:
    assert runs.elapsed(ns) == text


def test_exit_status_is_one_for_a_red_run(
    stub: Forgejo, capsys: pytest.CaptureFixture[str]
) -> None:
    failed_run(stub)
    args = cli.parser().parse_args(["run", "view", "12", "--exit-status"])
    assert runs.cmd_view(stub.client(), args, NOW) == 1
    assert "X verify x86 (ID 40)" in capsys.readouterr().out


def test_list_applies_the_limit_newest_first(
    stub: Forgejo, capsys: pytest.CaptureFixture[str]
) -> None:
    stub.routes[f"{REPO}/actions/runs"] = {"workflow_runs": [run(i) for i in range(1, 8)]}
    args = cli.parser().parse_args(["run", "list", "-L", "2", "-b", "main", "-s", "failure"])
    assert runs.cmd_list(stub.client(), args, NOW) == 0
    out = capsys.readouterr().out.splitlines()
    assert [line.split("\t")[5] for line in out] == ["7", "6"]
    assert stub.queries[-1][1] == {
        "limit": ["2"],
        "ref": ["refs/heads/main"],
        "status": ["failure"],
    }


def run_git(root: Path, *args: str) -> str:
    return subprocess.run(
        ["git", "-c", "user.name=t", "-c", "user.email=t@t", *args],
        cwd=root,
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()


def branch_repo(tmp_path: Path, messages: list[str]) -> Path:
    run_git(tmp_path, "init", "-q", "-b", "main")
    run_git(tmp_path, "commit", "-q", "--allow-empty", "-m", "base")
    run_git(tmp_path, "update-ref", "refs/remotes/origin/main", "HEAD")
    run_git(tmp_path, "checkout", "-q", "-b", "agent/x")
    for message in messages:
        run_git(tmp_path, "commit", "-q", "--allow-empty", "-m", message)
    return tmp_path


def pull(number: int, head: str, state: str = "open", merged: bool = False) -> JsonValue:
    return {
        "number": number,
        "title": f"PR {number}",
        "state": state,
        "merged": merged,
        "head": {"ref": head, "sha": "c" * 40},
        "base": {"ref": "main"},
        "html_url": f"https://forge/pulls/{number}",
        "body": "",
    }


def test_pr_create_posts_explicit_title_and_body(
    stub: Forgejo, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    root = branch_repo(tmp_path, ["one"])
    stub.routes[("POST", f"{REPO}/pulls")] = pull(7, "agent/x")
    args = cli.parser().parse_args(["pr", "create", "-t", "T", "-b", "B", "--root", str(root)])
    assert pulls.cmd_pr_create(stub.client(), args, NOW) == 0
    assert stub.posts == [
        (f"{REPO}/pulls", {"base": "main", "head": "agent/x", "title": "T", "body": "B"})
    ]
    assert capsys.readouterr().out.strip() == "https://forge/pulls/7"


def test_pr_create_fills_from_one_commit_or_lists_several(stub: Forgejo, tmp_path: Path) -> None:
    stub.routes[("POST", f"{REPO}/pulls")] = pull(8, "agent/x")
    (tmp_path / "one").mkdir()
    one = branch_repo(tmp_path / "one", ["Add the thing\n\nBecause reasons."])
    pulls.cmd_pr_create(
        stub.client(), cli.parser().parse_args(["pr", "create", "--root", str(one)]), NOW
    )
    (tmp_path / "many").mkdir()
    many = branch_repo(tmp_path / "many", ["First", "Second"])
    pulls.cmd_pr_create(
        stub.client(), cli.parser().parse_args(["pr", "create", "--root", str(many)]), NOW
    )
    first, second = (body for _, body in stub.posts)
    assert (first["title"], first["body"]) == ("Add the thing", "Because reasons.")
    assert (second["title"], second["body"]) == ("agent/x", "- First\n- Second")


def test_pr_create_refuses_a_branch_with_nothing_new(stub: Forgejo, tmp_path: Path) -> None:
    root = branch_repo(tmp_path, [])
    args = cli.parser().parse_args(["pr", "create", "--root", str(root)])
    with pytest.raises(api.ForgeError, match="no commits"):
        pulls.cmd_pr_create(stub.client(), args, NOW)
    assert stub.posts == []


def test_pr_create_reports_forgejo_errors(stub: Forgejo, tmp_path: Path) -> None:
    root = branch_repo(tmp_path, ["one"])
    stub.routes[("POST", f"{REPO}/pulls")] = (409, "pull request already exists")
    args = cli.parser().parse_args(["pr", "create", "-t", "T", "--root", str(root)])
    with pytest.raises(api.ForgeError, match="HTTP 409.*already exists"):
        pulls.cmd_pr_create(stub.client(), args, NOW)


def test_pr_edit_patches_only_the_given_fields_of_the_numbered_pr(
    stub: Forgejo, capsys: pytest.CaptureFixture[str]
) -> None:
    stub.routes[("PATCH", f"{REPO}/pulls/7")] = pull(7, "agent/x")
    args = cli.parser().parse_args(["pr", "edit", "7", "-b", "new body"])
    assert pulls.cmd_pr_edit(stub.client(), args, NOW) == 0
    assert stub.patches == [(f"{REPO}/pulls/7", {"body": "new body"})]
    assert capsys.readouterr().out.strip() == "https://forge/pulls/7"


def test_pr_edit_defaults_to_the_current_branch_and_reads_a_body_file(
    stub: Forgejo, tmp_path: Path
) -> None:
    (tmp_path / "repo").mkdir()
    root = branch_repo(tmp_path / "repo", ["one"])
    body_file = tmp_path / "body.md"
    body_file.write_text("## Summary\n\nfrom a file\n")
    stub.routes[f"{REPO}/pulls"] = [pull(4, "other"), pull(5, "agent/x")]
    stub.routes[("PATCH", f"{REPO}/pulls/5")] = pull(5, "agent/x")
    args = cli.parser().parse_args(
        ["pr", "edit", "-t", "T", "-F", str(body_file), "--root", str(root)]
    )
    assert pulls.cmd_pr_edit(stub.client(), args, NOW) == 0
    assert stub.patches == [
        (f"{REPO}/pulls/5", {"title": "T", "body": "## Summary\n\nfrom a file\n"})
    ]


def test_pr_edit_refuses_an_empty_edit(stub: Forgejo) -> None:
    args = cli.parser().parse_args(["pr", "edit", "7"])
    with pytest.raises(api.ForgeError, match="--title"):
        pulls.cmd_pr_edit(stub.client(), args, NOW)
    assert stub.patches == []


def test_pr_close_comments_then_closes_the_numbered_pr(
    stub: Forgejo, capsys: pytest.CaptureFixture[str]
) -> None:
    stub.routes[f"{REPO}/pulls/7"] = pull(7, "agent/x")
    stub.routes[("POST", f"{REPO}/issues/7/comments")] = {"html_url": "https://forge/c/1"}
    stub.routes[("PATCH", f"{REPO}/pulls/7")] = pull(7, "agent/x", state="closed")
    args = cli.parser().parse_args(["pr", "close", "7", "-c", "Replaced by #8."])
    assert pulls.cmd_pr_close(stub.client(), args, NOW) == 0
    assert stub.posts == [(f"{REPO}/issues/7/comments", {"body": "Claude: Replaced by #8."})]
    assert stub.patches == [(f"{REPO}/pulls/7", {"state": "closed"})]
    assert capsys.readouterr().out.strip() == "#7 closed https://forge/pulls/7"


def test_pr_close_defaults_to_the_current_branch_without_a_comment(
    stub: Forgejo, tmp_path: Path
) -> None:
    root = branch_repo(tmp_path, ["one"])
    stub.routes[f"{REPO}/pulls"] = [pull(4, "other"), pull(5, "agent/x")]
    stub.routes[("PATCH", f"{REPO}/pulls/5")] = pull(5, "agent/x", state="closed")
    args = cli.parser().parse_args(["pr", "close", "--root", str(root)])
    assert pulls.cmd_pr_close(stub.client(), args, NOW) == 0
    assert stub.posts == []
    assert stub.patches == [(f"{REPO}/pulls/5", {"state": "closed"})]


@pytest.mark.parametrize(("merged", "shown"), [(True, "merged"), (False, "closed")])
def test_pr_close_refuses_a_pr_that_is_not_open(stub: Forgejo, merged: bool, shown: str) -> None:
    stub.routes[f"{REPO}/pulls/7"] = pull(7, "agent/x", state="closed", merged=merged)
    args = cli.parser().parse_args(["pr", "close", "7", "-c", "Too late."])
    with pytest.raises(api.ForgeError, match=f"#7 is {shown}, not open"):
        pulls.cmd_pr_close(stub.client(), args, NOW)
    assert stub.posts == []
    assert stub.patches == []


def test_pr_list_lines_and_query(stub: Forgejo, capsys: pytest.CaptureFixture[str]) -> None:
    stub.routes[f"{REPO}/pulls"] = [pull(3, "a"), pull(2, "b")]
    args = cli.parser().parse_args(["pr", "list", "-s", "all", "-L", "1"])
    assert pulls.cmd_pr_list(stub.client(), args, NOW) == 0
    assert capsys.readouterr().out.strip() == "#3\tPR 3\ta\topen"
    assert stub.queries[-1][1] == {"state": ["all"], "limit": ["1"]}


def test_pr_view_finds_the_current_branch_and_prints_review_comments(
    stub: Forgejo, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    root = branch_repo(tmp_path, ["one"])
    stub.routes[f"{REPO}/pulls"] = [pull(4, "other"), pull(5, "agent/x")]
    stub.routes[f"{REPO}/issues/5/comments"] = [{"user": {"login": "beb"}, "body": "looks off"}]
    stub.routes[f"{REPO}/pulls/5/reviews"] = [
        {"id": 9, "user": {"login": "reviewer"}, "state": "COMMENT", "body": "two notes"}
    ]
    stub.routes[f"{REPO}/pulls/5/reviews/9/comments"] = [
        {"id": 21, "path": "src/a.cpp", "position": 12, "body": "off by one"},
        {"id": 22, "path": "src/b.cpp", "position": 0, "original_position": 30, "body": "old"},
    ]
    args = cli.parser().parse_args(["pr", "view", "--comments", "--root", str(root)])
    assert pulls.cmd_pr_view(stub.client(), args, NOW) == 0
    out = capsys.readouterr().out
    assert out.startswith("#5 PR 5 (open)\nagent/x -> main")
    for text in (
        "--- beb",
        "looks off",
        "review by reviewer: COMMENT",
        "src/a.cpp:12 (comment 21)",
        "off by one",
        "src/b.cpp:30",
    ):
        assert text in out


def test_pr_view_by_number_shows_merged(stub: Forgejo, capsys: pytest.CaptureFixture[str]) -> None:
    stub.routes[f"{REPO}/pulls/1"] = pull(1, "x", state="closed", merged=True)
    assert pulls.cmd_pr_view(stub.client(), cli.parser().parse_args(["pr", "view", "1"]), NOW) == 0
    assert "(merged)" in capsys.readouterr().out


def test_pr_view_without_an_open_pr_is_an_error(stub: Forgejo, tmp_path: Path) -> None:
    root = branch_repo(tmp_path, ["one"])
    stub.routes[f"{REPO}/pulls"] = [pull(4, "other")]
    args = cli.parser().parse_args(["pr", "view", "--root", str(root)])
    with pytest.raises(api.ForgeError, match="no open PR from agent/x"):
        pulls.cmd_pr_view(stub.client(), args, NOW)


def test_a_detached_head_needs_an_explicit_head(stub: Forgejo, tmp_path: Path) -> None:
    root = branch_repo(tmp_path, ["one"])
    run_git(root, "checkout", "-q", "--detach")
    args = cli.parser().parse_args(["pr", "create", "-t", "T", "--root", str(root)])
    with pytest.raises(api.ForgeError, match="detached"):
        pulls.cmd_pr_create(stub.client(), args, NOW)


def test_pr_create_closes_the_issue_a_numbered_branch_names(stub: Forgejo, tmp_path: Path) -> None:
    root = branch_repo(tmp_path, ["one"])
    run_git(root, "branch", "-m", "benw/42-adds-a-feature")
    stub.routes[("POST", f"{REPO}/pulls")] = pull(43, "benw/42-adds-a-feature")
    for body in (["-b", "B"], []):
        args = cli.parser().parse_args(["pr", "create", "-t", "T", *body, "--root", str(root)])
        pulls.cmd_pr_create(stub.client(), args, NOW)
    assert [body["body"] for _, body in stub.posts] == ["B\n\nCloses #42", "Closes #42"]


@pytest.mark.parametrize("head", ["agent/x", "benw/x-42-y", "42-a/b"])
def test_link_issue_leaves_unnumbered_branches_alone(head: str) -> None:
    assert pulls.link_issue(head, "B") == "B"


def remote_repo(tmp_path: Path) -> Path:
    remote, root = tmp_path / "remote.git", tmp_path / "work"
    run_git(tmp_path, "init", "-q", "--bare", "-b", "main", str(remote))
    run_git(tmp_path, "init", "-q", "-b", "main", str(root))
    run_git(root, "commit", "-q", "--allow-empty", "-m", "base")
    run_git(root, "remote", "add", "origin", str(remote))
    run_git(root, "push", "-q", "origin", "main")
    run_git(root, "commit", "-q", "--allow-empty", "-m", "local only")
    return root


TICKET = [
    "--problem",
    "The thing is broken.",
    "--criterion",
    "It works",
    "--criterion",
    "A test covers it",
]


def issue_stub(stub: Forgejo, number: int) -> None:
    stub.routes[("POST", f"{REPO}/issues")] = {
        "number": number,
        "html_url": f"https://forge/issues/{number}",
    }


def trunk_repo(tmp_path: Path, stub: Forgejo) -> Path:
    """A clone whose default branch is `trunk` and that has no `main`."""
    remote, root = tmp_path / "remote.git", tmp_path / "work"
    run_git(tmp_path, "init", "-q", "--bare", "-b", "trunk", str(remote))
    run_git(tmp_path, "init", "-q", "-b", "trunk", str(root))
    run_git(root, "commit", "-q", "--allow-empty", "-m", "base")
    run_git(root, "remote", "add", "origin", str(remote))
    run_git(root, "push", "-q", "origin", "trunk")
    run_git(root, "remote", "set-head", "origin", "trunk")
    run_git(root, "commit", "-q", "--allow-empty", "-m", "local only")
    stub.routes[REPO] = {"default_branch": "trunk"}
    return root


@pytest.mark.parametrize("extra", [["--field"], [], ["--issue", "9"]])
def test_branch_new_starts_from_a_default_branch_that_is_not_main(
    stub: Forgejo, tmp_path: Path, extra: list[str]
) -> None:
    root = trunk_repo(tmp_path, stub)
    issue_stub(stub, 9)
    stub.routes[f"{REPO}/issues/9"] = issue(9)
    ticket = [] if "--issue" in extra else TICKET
    args = cli.parser().parse_args(["branch", "new", "fix", *ticket, *extra, "--root", str(root)])
    assert pulls.cmd_branch_new(stub.client(), args, NOW) == 0
    assert run_git(root, "branch", "--show-current") in {"9-fix", "field/fix"}
    assert run_git(root, "rev-parse", "HEAD") == run_git(root, "rev-parse", "origin/trunk")


def test_pr_create_targets_the_default_branch_unless_given_a_base(
    stub: Forgejo, tmp_path: Path
) -> None:
    root = trunk_repo(tmp_path, stub)
    run_git(root, "switch", "-q", "-c", "9-fix")
    stub.routes[("POST", f"{REPO}/pulls")] = pull(8, "9-fix")
    for extra in ([], ["-t", "T", "-B", "release"]):
        args = cli.parser().parse_args(["pr", "create", *extra, "--root", str(root)])
        assert pulls.cmd_pr_create(stub.client(), args, NOW) == 0
    sent = [body for _, body in stub.posts]
    assert [(b["base"], b["title"]) for b in sent if isinstance(b, dict)] == [
        ("trunk", "local only"),
        ("release", "T"),
    ]


def upstream_of(root: Path, branch: str) -> str:
    return run_git(root, "for-each-ref", "--format=%(upstream)", f"refs/heads/{branch}")


def test_branch_new_opens_an_issue_and_branches_off_origin_main(
    stub: Forgejo, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    root = remote_repo(tmp_path)
    issue_stub(stub, 17)
    client = stub.client()
    client.forge.branch_prefix = "benw"
    args = cli.parser().parse_args(
        ["branch", "new", "adds-a-feature", *TICKET, "--root", str(root)]
    )
    assert pulls.cmd_branch_new(client, args, NOW) == 0
    body = (
        "## Problem\n\nThe thing is broken.\n\n"
        "## Acceptance criteria\n\n- [ ] It works\n- [ ] A test covers it\n"
    )
    assert stub.posts == [(f"{REPO}/issues", {"title": "Adds a feature", "body": body})]
    assert run_git(root, "branch", "--show-current") == "benw/17-adds-a-feature"
    assert run_git(root, "rev-parse", "HEAD") == run_git(root, "rev-parse", "origin/main")
    assert (
        upstream_of(root, "benw/17-adds-a-feature") == "refs/remotes/origin/benw/17-adds-a-feature"
    )
    out = capsys.readouterr().out.splitlines()
    assert out == ["benw/17-adds-a-feature", "https://forge/issues/17"]


def test_branch_new_adds_a_worktree_without_a_prefix(stub: Forgejo, tmp_path: Path) -> None:
    root = remote_repo(tmp_path)
    issue_stub(stub, 5)
    tree = tmp_path / "tree"
    args = cli.parser().parse_args(
        ["branch", "new", "fix-it", *TICKET, "-w", str(tree), "--root", str(root)]
    )
    pulls.cmd_branch_new(stub.client(), args, NOW)
    assert run_git(tree, "branch", "--show-current") == "5-fix-it"
    assert run_git(root, "branch", "--show-current") == "main"
    assert upstream_of(root, "5-fix-it") == "refs/remotes/origin/5-fix-it"


@pytest.mark.parametrize("slug", ["Adds-Feature", "adds_feature", "x-", "a--b", ""])
def test_branch_new_refuses_a_bad_slug_before_opening_an_issue(
    stub: Forgejo, tmp_path: Path, slug: str
) -> None:
    args = cli.parser().parse_args(["branch", "new", slug, *TICKET, "--root", str(tmp_path)])
    with pytest.raises(api.ForgeError, match="slug"):
        pulls.cmd_branch_new(stub.client(), args, NOW)
    assert stub.posts == []


def test_every_endpoint_is_in_the_forgejo_api_spec() -> None:
    spec = json.loads((Path(__file__).parent / "data" / "forgejo_api_paths.json").read_text())
    for endpoint in api.ENDPOINTS:
        methods = spec["paths"].get(f"/repos/{{owner}}/{{repo}}{endpoint.path}", [])
        assert endpoint.method.lower() in methods, endpoint


def test_fill_reads_every_commit_with_one_git_call(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = branch_repo(tmp_path, ["First\n\nbody one", "Second", "Third\n\nbody three"])
    calls: list[tuple[str, ...]] = []
    real = git.git_out

    def counted(where: Path, *args: str) -> str:
        calls.append(args)
        return real(where, *args)

    monkeypatch.setattr(pulls, "git_out", counted)
    assert pulls.fill_from_commits(root, "main", "agent/x") == (
        "agent/x",
        "- First\n- Second\n- Third",
    )
    assert len(calls) == 1


def reviewed_pr(stub: Forgejo) -> None:
    stub.routes[f"{REPO}/pulls"] = [pull(5, "agent/x")]
    stub.routes[f"{REPO}/pulls/5"] = pull(5, "agent/x")
    stub.routes[f"{REPO}/pulls/5/reviews"] = [
        {"id": 9, "user": {"login": "beb"}, "state": "COMMENT"},
        {"id": 10, "user": {"login": "beb"}, "state": "COMMENT"},
    ]
    stub.routes[f"{REPO}/pulls/5/reviews/9/comments"] = [
        {"id": 21, "path": "a.py", "position": 7, "commit_id": "a" * 40, "body": "why?"}
    ]
    stub.routes[f"{REPO}/pulls/5/reviews/10/comments"] = [
        {"id": 23, "path": "b.py", "position": 0, "original_position": 4, "body": "gone"}
    ]
    stub.routes[("POST", f"{REPO}/pulls/5/reviews")] = {"id": 11, "state": "COMMENT"}


def test_pr_reply_threads_on_the_comments_line_and_commit(
    stub: Forgejo, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    root = branch_repo(tmp_path, ["one"])
    reviewed_pr(stub)
    args = cli.parser().parse_args(["pr", "reply", "21", "Fixed.", "--root", str(root)])
    assert pulls.cmd_pr_reply(stub.client(), args, NOW) == 0
    assert stub.posts == [
        (
            f"{REPO}/pulls/5/reviews",
            {
                "event": "COMMENT",
                "body": "",
                "commit_id": "a" * 40,
                "comments": [
                    {"path": "a.py", "new_position": 7, "old_position": 0, "body": "Claude: Fixed."}
                ],
            },
        )
    ]
    assert "a.py:7" in capsys.readouterr().out


def test_pr_reply_to_an_old_side_comment_keeps_the_prefix_once(stub: Forgejo) -> None:
    reviewed_pr(stub)
    args = cli.parser().parse_args(["pr", "reply", "23", "Claude: Done.", "--pr", "5"])
    pulls.cmd_pr_reply(stub.client(), args, NOW)
    review = stub.posts[0][1]
    assert review["commit_id"] == "c" * 40
    assert review["comments"] == [
        {"path": "b.py", "new_position": 0, "old_position": 4, "body": "Claude: Done."}
    ]


def test_pr_reply_to_an_unknown_comment_posts_nothing(stub: Forgejo) -> None:
    reviewed_pr(stub)
    args = cli.parser().parse_args(["pr", "reply", "99", "x", "--pr", "5"])
    with pytest.raises(api.ForgeError, match="no review comment 99"):
        pulls.cmd_pr_reply(stub.client(), args, NOW)
    assert stub.posts == []


@pytest.mark.parametrize(
    ("problem", "criteria", "match"),
    [
        ("", ["ok"], "one sentence"),
        ("First line.\nSecond line.", ["ok"], "one sentence"),
        ("Broken.", ["  "], "criterion"),
    ],
)
def test_branch_new_refuses_an_incomplete_ticket_before_opening_an_issue(
    stub: Forgejo, tmp_path: Path, problem: str, criteria: list[str], match: str
) -> None:
    flags = [arg for c in criteria for arg in ("--criterion", c)]
    args = cli.parser().parse_args(
        ["branch", "new", "fix-it", "--problem", problem, *flags, "--root", str(tmp_path)]
    )
    with pytest.raises(api.ForgeError, match=match):
        pulls.cmd_branch_new(stub.client(), args, NOW)
    assert stub.posts == []


def test_branch_new_requires_a_problem_and_a_criterion(stub: Forgejo, tmp_path: Path) -> None:
    args = cli.parser().parse_args(
        ["branch", "new", "fix-it", "--problem", "Broken.", "--root", str(tmp_path)]
    )
    with pytest.raises(api.ForgeError, match="--issue N"):
        pulls.cmd_branch_new(stub.client(), args, NOW)
    assert stub.posts == []


def test_branch_new_issue_branches_an_open_issue_without_opening_one(
    stub: Forgejo, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    root = remote_repo(tmp_path)
    stub.routes[f"{REPO}/issues/97"] = issue(97)
    tree = tmp_path / "tree"
    client = stub.client()
    client.forge.branch_prefix = "benw"
    args = cli.parser().parse_args(
        ["branch", "new", "fix-it", "--issue", "97", "-w", str(tree), "--root", str(root)]
    )
    assert pulls.cmd_branch_new(client, args, NOW) == 0
    assert stub.posts == []
    assert run_git(tree, "branch", "--show-current") == "benw/97-fix-it"
    assert run_git(tree, "rev-parse", "HEAD") == run_git(root, "rev-parse", "origin/main")
    assert upstream_of(root, "benw/97-fix-it") == "refs/remotes/origin/benw/97-fix-it"
    assert capsys.readouterr().out.splitlines() == ["benw/97-fix-it", "https://forge/issues/97"]


@pytest.mark.parametrize(("state", "match"), [("closed", "closed"), (None, "HTTP 404")])
def test_branch_new_issue_refuses_a_closed_or_missing_issue(
    stub: Forgejo, tmp_path: Path, state: str | None, match: str
) -> None:
    root = remote_repo(tmp_path)
    if state is not None:
        stub.routes[f"{REPO}/issues/97"] = issue(97, state=state)
    args = cli.parser().parse_args(
        ["branch", "new", "fix-it", "--issue", "97", "--root", str(root)]
    )
    with pytest.raises(api.ForgeError, match=match):
        pulls.cmd_branch_new(stub.client(), args, NOW)
    assert run_git(root, "branch", "--list", "*fix-it") == ""


def test_branch_new_issue_refuses_a_ticket(stub: Forgejo, tmp_path: Path) -> None:
    args = cli.parser().parse_args(
        ["branch", "new", "fix-it", "--issue", "97", *TICKET, "--root", str(tmp_path)]
    )
    with pytest.raises(api.ForgeError, match="drop them"):
        pulls.cmd_branch_new(stub.client(), args, NOW)


def field_args(root: Path, *extra: str) -> list[str]:
    return ["branch", "new", "hotfix", *TICKET, *extra, "--root", str(root)]


def test_branch_new_field_branches_without_a_request_or_fetch(
    stub: Forgejo, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    root = remote_repo(tmp_path)
    run_git(root, "remote", "set-url", "origin", "ssh://127.0.0.1:9/gone.git")
    args = cli.parser().parse_args(field_args(root, "--field"))
    assert pulls.cmd_branch_new(stub.client(), args, NOW) == 0
    assert stub.posts == []
    assert run_git(root, "branch", "--show-current") == "field/hotfix"
    assert run_git(root, "rev-parse", "HEAD") == run_git(root, "rev-parse", "origin/main")
    stored = run_git(root, "config", "branch.field/hotfix.description")
    assert stored.startswith("## Problem\n\nThe thing is broken.")
    assert capsys.readouterr().out.splitlines()[0] == "field/hotfix"
    assert upstream_of(root, "field/hotfix") == ""


def test_promote_opens_the_stored_ticket_and_numbers_the_branch(
    stub: Forgejo, tmp_path: Path
) -> None:
    root = remote_repo(tmp_path)
    pulls.cmd_branch_new(stub.client(), cli.parser().parse_args(field_args(root, "--field")), NOW)
    issue_stub(stub, 41)
    client = stub.client()
    client.forge.branch_prefix = "benw"
    args = cli.parser().parse_args(["branch", "promote", "--root", str(root)])
    assert pulls.cmd_branch_promote(client, args, NOW) == 0
    title_body = stub.posts[0][1]
    assert isinstance(title_body, dict) and title_body["title"] == "Hotfix"
    assert str(title_body["body"]).startswith("## Problem\n\nThe thing is broken.")
    assert run_git(root, "branch", "--show-current") == "benw/41-hotfix"
    assert upstream_of(root, "benw/41-hotfix") == "refs/remotes/origin/benw/41-hotfix"


def test_promote_refuses_a_numbered_branch(stub: Forgejo, tmp_path: Path) -> None:
    root = remote_repo(tmp_path)
    args = cli.parser().parse_args(["branch", "promote", "main", "--root", str(root)])
    with pytest.raises(api.ForgeError, match="not a field/ branch"):
        pulls.cmd_branch_promote(stub.client(), args, NOW)
    assert stub.posts == []


def test_push_github_pushes_only_field_branches(stub: Forgejo, tmp_path: Path) -> None:
    root = remote_repo(tmp_path)
    mirror = tmp_path / "github.git"
    run_git(tmp_path, "init", "-q", "--bare", str(mirror))
    run_git(root, "remote", "add", "github", str(mirror))
    args = cli.parser().parse_args(["branch", "push-github", "--root", str(root)])
    with pytest.raises(api.ForgeError, match="not a field/ branch"):
        pulls.cmd_branch_push_github(stub.client(), args, NOW)
    pulls.cmd_branch_new(stub.client(), cli.parser().parse_args(field_args(root, "--field")), NOW)
    assert pulls.cmd_branch_push_github(stub.client(), args, NOW) == 0
    assert run_git(mirror, "rev-parse", "field/hotfix") == run_git(root, "rev-parse", "HEAD")


def test_branch_new_reports_a_dead_origin_as_unreachable(stub: Forgejo, tmp_path: Path) -> None:
    root = remote_repo(tmp_path)
    run_git(root, "remote", "set-url", "origin", str(tmp_path / "gone.git"))
    args = cli.parser().parse_args(field_args(root))
    with pytest.raises(api.ForgeUnreachableError, match="git fetch origin main failed"):
        pulls.cmd_branch_new(stub.client(), args, NOW)
    assert stub.posts == []


@pytest.mark.parametrize("code", [502, 503, 504])
def test_gateway_errors_are_unreachable(stub: Forgejo, code: int) -> None:
    stub.routes[f"{REPO}/actions/runs"] = (code, "bad gateway")
    with pytest.raises(api.ForgeUnreachableError, match=f"HTTP {code}"):
        stub.client().runs({})


def test_main_prints_the_field_hint_when_forgejo_is_down(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    dead = Forge("http://127.0.0.1:9", "beb/x", None)
    monkeypatch.setattr(cli, "load_forge", lambda root, repo: dead)
    assert cli.main(["--timeout", "1", "pr", "list"]) == 3
    err = capsys.readouterr().err
    assert err.startswith("forge: http://127.0.0.1:9:")
    assert field.UNREACHABLE_HINT in err


def test_main_passes_root_and_repo_to_load_forge(monkeypatch: pytest.MonkeyPatch) -> None:
    seen: list[tuple[Path, str | None]] = []

    def fake(root: Path, repo: str | None) -> Forge:
        seen.append((root, repo))
        raise NotOnForgejoError("stop")

    monkeypatch.setattr(cli, "load_forge", fake)
    assert cli.main(["pr", "view", "--root", "/some/checkout"]) == 2
    assert cli.main(["-R", "beb/other", "issue", "list"]) == 2
    assert seen == [(Path("/some/checkout"), None), (Path.cwd(), "beb/other")]


def test_forge_status_reports_on_the_named_repo(monkeypatch: pytest.MonkeyPatch) -> None:
    seen: list[tuple[str, bool, str | None]] = []

    def fake(args: argparse.Namespace, repo: str | None) -> int:
        seen.append((args.ref, args.wait, repo))
        return status.UNREACHABLE

    monkeypatch.setattr(status, "report", fake)
    assert cli.main(["-R", "beb/x", "status", "--wait", "abc"]) == status.UNREACHABLE
    assert cli.main(["status"]) == status.UNREACHABLE
    assert seen == [("abc", True, "beb/x"), ("HEAD", False, None)]


def issue(number: int, state: str = "open", labels: tuple[str, ...] = ()) -> JsonValue:
    return {
        "number": number,
        "title": f"Issue {number}",
        "state": state,
        "user": {"login": "beb"},
        "labels": [{"name": name} for name in labels],
        "html_url": f"https://forge/issues/{number}",
        "body": f"body {number}",
    }


def test_issue_list_asks_for_issues_only(stub: Forgejo, capsys: pytest.CaptureFixture[str]) -> None:
    stub.routes[f"{REPO}/issues"] = [issue(9, labels=("bug", "ci")), issue(8)]
    args = cli.parser().parse_args(
        ["issue", "list", "-s", "all", "-L", "1", "-l", "bug", "-l", "ci", "-S", "forge"]
    )
    assert issues.cmd_issue_list(stub.client(), args, NOW) == 0
    assert capsys.readouterr().out.strip() == "#9\tIssue 9\topen\tbug,ci"
    assert stub.queries[-1][1] == {
        "state": ["all"],
        "limit": ["1"],
        "q": ["forge"],
        "labels": ["bug,ci"],
        "type": ["issues"],
    }


def test_issue_view_prints_the_body_and_comments(
    stub: Forgejo, capsys: pytest.CaptureFixture[str]
) -> None:
    stub.routes[f"{REPO}/issues/9"] = issue(9, labels=("bug",))
    stub.routes[f"{REPO}/issues/9/comments"] = [{"user": {"login": "beb"}, "body": "still off"}]
    args = cli.parser().parse_args(["issue", "view", "9", "-c"])
    assert issues.cmd_issue_view(stub.client(), args, NOW) == 0
    out = capsys.readouterr().out
    assert out.startswith("#9 Issue 9 (open)\nby beb\nlabels bug\n")
    for text in ("body 9", "--- beb", "still off"):
        assert text in out


def test_issue_create_posts_title_and_body_file(stub: Forgejo, tmp_path: Path) -> None:
    issue_stub(stub, 12)
    body_file = tmp_path / "body.md"
    body_file.write_text("## Problem\n\nx\n")
    args = cli.parser().parse_args(["issue", "create", "-t", "T", "-F", str(body_file)])
    assert issues.cmd_issue_create(stub.client(), args, NOW) == 0
    assert stub.posts == [(f"{REPO}/issues", {"title": "T", "body": "## Problem\n\nx\n"})]


def test_issue_edit_patches_only_the_given_fields(stub: Forgejo) -> None:
    stub.routes[("PATCH", f"{REPO}/issues/9")] = issue(9)
    args = cli.parser().parse_args(["issue", "edit", "9", "-b", "new body"])
    assert issues.cmd_issue_edit(stub.client(), args, NOW) == 0
    assert stub.patches == [(f"{REPO}/issues/9", {"body": "new body"})]


def test_issue_edit_refuses_an_empty_edit(stub: Forgejo) -> None:
    with pytest.raises(api.ForgeError, match="--title"):
        issues.cmd_issue_edit(stub.client(), cli.parser().parse_args(["issue", "edit", "9"]), NOW)
    assert stub.patches == []


@pytest.mark.parametrize(
    ("command", "state", "handler"),
    [("close", "closed", issues.cmd_issue_close), ("reopen", "open", issues.cmd_issue_reopen)],
)
def test_issue_close_and_reopen_comment_then_set_state(
    stub: Forgejo, command: str, state: str, handler: Callable[..., int]
) -> None:
    stub.routes[("PATCH", f"{REPO}/issues/9")] = issue(9, state=state)
    stub.routes[("POST", f"{REPO}/issues/9/comments")] = {"html_url": "https://forge/c/1"}
    args = cli.parser().parse_args(["issue", command, "9", "-c", "Done in #90."])
    assert handler(stub.client(), args, NOW) == 0
    assert stub.posts == [(f"{REPO}/issues/9/comments", {"body": "Claude: Done in #90."})]
    assert stub.patches == [(f"{REPO}/issues/9", {"state": state})]


def test_issue_close_without_a_comment_posts_nothing(stub: Forgejo) -> None:
    stub.routes[("PATCH", f"{REPO}/issues/9")] = issue(9, state="closed")
    issues.cmd_issue_close(stub.client(), cli.parser().parse_args(["issue", "close", "9"]), NOW)
    assert stub.posts == []


def test_issue_comment_adds_the_prefix_once(stub: Forgejo) -> None:
    stub.routes[("POST", f"{REPO}/issues/9/comments")] = {"html_url": "https://forge/c/1"}
    for body in ("Looked into it.", "Claude: Again."):
        args = cli.parser().parse_args(["issue", "comment", "9", body])
        assert issues.cmd_issue_comment(stub.client(), args, NOW) == 0
    assert [sent for _, sent in stub.posts] == [
        {"body": "Claude: Looked into it."},
        {"body": "Claude: Again."},
    ]


def test_issue_comment_refuses_an_empty_body(stub: Forgejo) -> None:
    args = cli.parser().parse_args(["issue", "comment", "9"])
    with pytest.raises(api.ForgeError, match="comment body"):
        issues.cmd_issue_comment(stub.client(), args, NOW)
    assert stub.posts == []


def merged_pull(number: int, branch: str, sha: str, merged: bool = True) -> JsonValue:
    return {
        "number": number,
        "title": f"PR {number}",
        "state": "closed",
        "merged": merged,
        "head": {"ref": f"refs/pull/{number}/head", "label": branch, "sha": sha},
        "base": {"ref": "main"},
        "html_url": f"https://forge/pulls/{number}",
        "body": "",
    }


def test_head_branch_comes_from_the_label_once_the_ref_is_gone() -> None:
    assert api.PullRequest.from_api(merged_pull(4, "benw/3-x", "a")).head_branch == "benw/3-x"
    fork = {"number": 5, "head": {"ref": "refs/pull/5/head", "label": "someone:fix"}}
    assert api.PullRequest.from_api(fork).head_branch == "fix"
    assert api.PullRequest.from_api(pull(6, "benw/6-y")).head_branch == "benw/6-y"


def prune_repo(tmp_path: Path) -> tuple[Path, dict[str, str]]:
    root = remote_repo(tmp_path)
    for name in ["a/1-done", "a/2-dirty", "a/3-extra", "a/4-open", "a/5-nopr", "a/7-here"]:
        run_git(root, "branch", name)
    for name, tree in [("a/1-done", "t1"), ("a/2-dirty", "t2"), ("a/7-here", "t7")]:
        run_git(root, "worktree", "add", "-q", str(tmp_path / tree), name)
    (tmp_path / "t2" / "notes.txt").write_text("work in progress\n")
    tips = {name: run_git(root, "rev-parse", name) for name in ["a/1-done", "a/2-dirty"]}
    tips |= {name: run_git(root, "rev-parse", name) for name in ["a/3-extra", "a/4-open"]}
    tips |= {name: run_git(root, "rev-parse", name) for name in ["a/5-nopr", "a/7-here"]}
    run_git(root, "switch", "-q", "a/3-extra")
    run_git(root, "commit", "-q", "--allow-empty", "-m", "after the merge")
    run_git(root, "switch", "-q", "-c", "a/6-main", "main")
    tips["a/6-main"] = run_git(root, "rev-parse", "HEAD")
    return root, tips


def prune_stub(stub: Forgejo, tips: dict[str, str]) -> None:
    numbered = [(11, "a/1-done"), (12, "a/2-dirty"), (13, "a/3-extra"), (14, "a/4-open")]
    numbered += [(16, "a/6-main"), (17, "a/7-here")]
    closed = [merged_pull(number, name, tips[name]) for number, name in numbered]
    closed.append(merged_pull(15, "a/5-nopr", tips["a/5-nopr"], merged=False))
    still_open = [pull(20, "a/4-open")]

    def pulls_page(query: dict[str, list[str]]) -> str:
        if query["page"] != ["1"]:
            return "[]"
        return json.dumps(closed if query["state"] == ["closed"] else still_open)

    stub.routes[f"{REPO}/pulls"] = pulls_page


def prune_actions(out: str) -> dict[str, str]:
    rows = [line.split("\t") for line in out.splitlines() if "\t" in line]
    return {row[0]: row[-1] for row in rows}


def test_branch_prune_lists_merged_branches_and_changes_nothing(
    stub: Forgejo, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    root, tips = prune_repo(tmp_path)
    prune_stub(stub, tips)
    args = cli.parser().parse_args(["branch", "prune", "--root", str(tmp_path / "t7")])
    assert prune.cmd_branch_prune(stub.client(), args, NOW) == 0
    assert prune_actions(capsys.readouterr().out) == {
        "a/1-done": "remove",
        "a/2-dirty": "skip: worktree has uncommitted changes",
        "a/3-extra": "skip: has commits not in PR #13",
        "a/6-main": "skip: checked out in the main checkout",
        "a/7-here": "skip: current worktree",
    }
    assert (tmp_path / "t1").exists()
    assert run_git(root, "branch", "--list", "a/1-done")
    assert {(q["state"][0], q["page"][0]) for _, q in stub.queries} == {
        ("closed", "1"),
        ("open", "1"),
    }


def test_branch_prune_yes_removes_only_clean_merged_worktrees_and_branches(
    stub: Forgejo, tmp_path: Path
) -> None:
    root, tips = prune_repo(tmp_path)
    prune_stub(stub, tips)
    run_git(root, "worktree", "remove", str(tmp_path / "t7"))
    args = cli.parser().parse_args(["branch", "prune", "--yes", "--root", str(root)])
    assert prune.cmd_branch_prune(stub.client(), args, NOW) == 0
    left = set(run_git(root, "for-each-ref", "--format=%(refname:short)", "refs/heads").split())
    assert left == {"main", "a/2-dirty", "a/3-extra", "a/4-open", "a/5-nopr", "a/6-main"}
    assert not (tmp_path / "t1").exists()
    assert (tmp_path / "t2" / "notes.txt").exists()


def test_branch_prune_reads_every_page_until_a_short_one(stub: Forgejo) -> None:
    full = [merged_pull(n, f"b/{n}-x", "a") for n in range(prune.PAGE_SIZE)]
    stub.routes[f"{REPO}/pulls"] = lambda q: json.dumps(full if q["page"] == ["1"] else [])
    assert len(prune.merged_pulls(stub.client(), 5)) == prune.PAGE_SIZE
    assert [q["page"] for _, q in stub.queries] == [["1"], ["2"]]


def test_parse_worktrees_reads_branch_detached_and_locked() -> None:
    porcelain = (
        "worktree /r\nHEAD aaa\nbranch refs/heads/main\n\n"
        "worktree /r/t\nHEAD bbb\ndetached\n\n"
        "worktree /r/l\nHEAD ccc\nbranch refs/heads/x\nlocked reason\n"
    )
    assert prune.parse_worktrees(porcelain) == [
        prune.Worktree(Path("/r"), "main", False),
        prune.Worktree(Path("/r/t"), None, False),
        prune.Worktree(Path("/r/l"), "x", True),
    ]
