from __future__ import annotations

import json
import threading
import urllib.parse
from collections.abc import Iterator
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

import pytest

from auto_battlebot.ci import forge
from auto_battlebot.ci.status import Forge

REPO = "/api/v1/repos/beb/auto-battlebot"
NOW = datetime(2026, 11, 28, 12, 0, tzinfo=timezone.utc)


class Forgejo:
    """A stub Forgejo: GET routes keyed by path, answering JSON, text, or an error code."""

    def __init__(self) -> None:
        self.routes: dict[str, Any] = {}
        self.queries: list[tuple[str, dict[str, list[str]]]] = []
        stub = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:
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

            def reply(self, code: int, data: bytes, kind: str) -> None:
                self.send_response(code)
                self.send_header("Content-Type", kind)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def log_message(self, *args: object) -> None:
                pass

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def client(self) -> forge.Client:
        return forge.Client(Forge(self.url, "beb/auto-battlebot", "secret"), timeout=5)


@pytest.fixture
def stub() -> Iterator[Forgejo]:
    server = Forgejo()
    yield server
    server.server.shutdown()


def run(run_id: int, status: str = "success") -> dict[str, Any]:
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


def step(number: int, name: str, status: str) -> dict[str, Any]:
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
        (None, forge.RunRef()),
        ("14", forge.RunRef(14)),
        ("https://h/forgejo/beb/r/actions/runs/14", forge.RunRef(14)),
        ("https://h/forgejo/beb/r/actions/runs/14/jobs/0/attempt/1", forge.RunRef(14, 0, 1)),
        ("https://h/forgejo/beb/r/actions/runs/9/jobs/3", forge.RunRef(9, 3)),
    ],
)
def test_run_refs_parse_from_numbers_and_web_urls(arg: str | None, ref: forge.RunRef) -> None:
    assert forge.parse_run_ref(arg) == ref


def test_a_bad_run_ref_is_rejected() -> None:
    with pytest.raises(ValueError):
        forge.parse_run_ref("https://h/forgejo/beb/r/pulls/3")


def test_a_run_number_is_looked_up_by_run_number(stub: Forgejo) -> None:
    stub.routes[f"{REPO}/actions/runs"] = {"workflow_runs": [run(14)]}
    found = forge.find_run(stub.client(), forge.RunRef(14), None)
    assert found["id"] == 14
    assert stub.queries[-1][1] == {"run_number": ["14"]}


def test_no_run_ref_means_the_newest_run_on_head(stub: Forgejo) -> None:
    stub.routes[f"{REPO}/actions/runs"] = {"workflow_runs": [run(3), run(5), run(4)]}
    found = forge.find_run(stub.client(), forge.RunRef(), "a" * 40)
    assert found["id"] == 5
    assert stub.queries[-1][1] == {"head_sha": ["a" * 40]}


def test_a_missing_run_is_an_error(stub: Forgejo) -> None:
    stub.routes[f"{REPO}/actions/runs"] = {"workflow_runs": []}
    with pytest.raises(forge.ForgeError, match="pushed"):
        forge.find_run(stub.client(), forge.RunRef(), "a" * 40)


def test_jobs_without_steps_are_refetched_and_keep_their_order(stub: Forgejo) -> None:
    failed_run(stub)
    jobs = forge.run_jobs(stub.client(), 12)
    assert [j["id"] for j in jobs] == [37, 40, 41]
    assert all(j["steps"] for j in jobs)


def test_a_url_job_index_selects_by_position_and_a_job_id_by_id(stub: Forgejo) -> None:
    failed_run(stub)
    jobs = forge.run_jobs(stub.client(), 12)
    assert forge.select_jobs(jobs, 1, None)[0]["id"] == 40
    assert forge.select_jobs(jobs, None, 41)[0]["id"] == 41
    with pytest.raises(forge.ForgeError):
        forge.select_jobs(jobs, 3, None)
    with pytest.raises(forge.ForgeError):
        forge.select_jobs(jobs, None, 99)


def test_log_failed_reads_only_failed_steps_at_the_jobs_attempt(stub: Forgejo) -> None:
    failed_run(stub)
    client = stub.client()
    lines = list(forge.logs(client, forge.run_jobs(client, 12), True, None))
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
    jobs = forge.select_jobs(forge.run_jobs(client, 12), None, 40)
    lines = list(forge.logs(client, jobs, False, 1))
    assert lines[0] == "verify x86\tcheckout\tstep 0 line"
    assert len(lines) == 4
    assert {q["attempt"][0] for p, q in stub.queries if p.endswith("/40/logs")} == {"1"}


def test_view_lists_steps_only_for_red_jobs_unless_verbose(stub: Forgejo) -> None:
    failed_run(stub)
    client = stub.client()
    jobs = forge.run_jobs(client, 12)
    text = "\n".join(forge.view_lines(run(12, "failure"), jobs, False, NOW))
    assert "X verify x86 (ID 40)" in text and "  X 1 verify" in text
    assert "✓ verify jetson (ID 41)" in text and "  ✓ 0 verify" not in text
    assert "#12 (failure, 2m33s)" in text and "3h ago" in text
    assert "  ✓ 0 verify" in "\n".join(forge.view_lines(run(12), jobs, True, NOW))


def test_list_line_is_gh_shaped_tab_separated() -> None:
    fields = forge.list_line(run(14), NOW).split("\t")
    assert fields == ["✓", "commit 14", "push.yml", "main", "push", "14", "2m33s", "3h ago"]


@pytest.mark.parametrize(
    ("ns", "text"),
    [(0, "0s"), (9_000_000_000, "9s"), (153_000_000_000, "2m33s"), (13_680_000_000_000, "3h48m")],
)
def test_elapsed(ns: int, text: str) -> None:
    assert forge.elapsed(ns) == text


def test_exit_status_is_one_for_a_red_run(
    stub: Forgejo, capsys: pytest.CaptureFixture[str]
) -> None:
    failed_run(stub)
    args = forge.parser().parse_args(["run", "view", "12", "--exit-status"])
    assert forge.cmd_view(stub.client(), args, NOW) == 1
    assert "X verify x86 (ID 40)" in capsys.readouterr().out


def test_list_applies_the_limit_newest_first(
    stub: Forgejo, capsys: pytest.CaptureFixture[str]
) -> None:
    stub.routes[f"{REPO}/actions/runs"] = {"workflow_runs": [run(i) for i in range(1, 8)]}
    args = forge.parser().parse_args(["run", "list", "-L", "2", "-b", "main", "-s", "failure"])
    assert forge.cmd_list(stub.client(), args, NOW) == 0
    out = capsys.readouterr().out.splitlines()
    assert [line.split("\t")[5] for line in out] == ["7", "6"]
    assert stub.queries[-1][1] == {
        "limit": ["2"],
        "ref": ["refs/heads/main"],
        "status": ["failure"],
    }
