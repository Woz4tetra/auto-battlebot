"""The workflow client against a stub server that records each request."""

from __future__ import annotations

import json
import threading
from collections.abc import Iterator
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from auto_battlebot.ci.forge_api import ENV_NAMES, Client, Forge, Issue, Job, Step, forge_from_env
from auto_battlebot.json_types import JsonValue

REPO = "/api/v1/repos/beb/auto-battlebot"


class Stub:
    def __init__(self) -> None:
        self.routes: dict[str, JsonValue] = {}
        self.requests: list[tuple[str, str, JsonValue, str | None]] = []
        stub = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:
                self.answer()

            def do_POST(self) -> None:
                self.answer()

            def answer(self) -> None:
                size = int(self.headers.get("Content-Length", 0))
                sent: JsonValue = json.loads(self.rfile.read(size)) if size else None
                stub.requests.append((self.command, self.path, sent, self.headers["Authorization"]))
                data = json.dumps(stub.routes[self.path.split("?")[0]]).encode()
                self.send_response(200)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def log_message(self, format: str, *args: str | int) -> None:
                pass

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        url = f"http://127.0.0.1:{self.server.server_address[1]}"
        self.client = Client(Forge(url, "beb/auto-battlebot", "secret"))
        threading.Thread(target=self.server.serve_forever, daemon=True).start()


@pytest.fixture
def stub() -> Iterator[Stub]:
    server = Stub()
    yield server
    server.server.shutdown()


def test_jobs_and_steps_are_read(stub: Stub) -> None:
    listed: JsonValue = {"id": 3, "name": "verify x86", "status": "failure", "steps": None}
    steps: JsonValue = [{"number": 1, "name": "pytest", "status": "failure"}]
    stub.routes[f"{REPO}/actions/runs/7/jobs"] = [listed]
    stub.routes[f"{REPO}/actions/jobs/3"] = {
        "id": 3,
        "name": "verify x86",
        "status": "failure",
        "steps": steps,
    }
    assert stub.client.jobs(7) == [Job(3, "verify x86", "failure", ())]
    assert stub.client.job(3).steps == (Step("pytest", "failure"),)
    assert {auth for *_, auth in stub.requests} == {"token secret"}


def test_open_issues_searches_issues_only(stub: Stub) -> None:
    stub.routes[f"{REPO}/issues"] = [{"number": 5, "title": "T", "html_url": "https://f/5"}]
    assert stub.client.open_issues("Nightly failed:") == [Issue(5, "T", "https://f/5")]
    method, path, _, _ = stub.requests[0]
    assert method == "GET"
    assert path == f"{REPO}/issues?state=open&type=issues&q=Nightly+failed%3A&limit=50"


def test_issues_and_comments_are_posted(stub: Stub) -> None:
    stub.routes[f"{REPO}/issues"] = {"number": 9, "title": "T", "html_url": "https://f/9"}
    stub.routes[f"{REPO}/issues/9/comments"] = {"id": 1, "html_url": "https://f/9#c"}
    assert stub.client.create_issue("T", "B") == "https://f/9"
    assert stub.client.comment(9, "again") == "https://f/9#c"
    assert [(method, path, sent) for method, path, sent, _ in stub.requests] == [
        ("POST", f"{REPO}/issues", {"title": "T", "body": "B"}),
        ("POST", f"{REPO}/issues/9/comments", {"body": "again"}),
    ]


def test_the_forge_comes_from_the_workflow_environment(monkeypatch: pytest.MonkeyPatch) -> None:
    for name, value in zip(ENV_NAMES, ("https://h/forgejo/", "beb/auto-battlebot", "t")):
        monkeypatch.setenv(name, value)
    forge = forge_from_env()
    assert forge == Forge("https://h/forgejo", "beb/auto-battlebot", "t")
    assert forge.run_url(70) == "https://h/forgejo/beb/auto-battlebot/actions/runs/70"
    monkeypatch.delenv("FORGEJO_TOKEN")
    with pytest.raises(RuntimeError, match="set FORGEJO_TOKEN"):
        forge_from_env()
