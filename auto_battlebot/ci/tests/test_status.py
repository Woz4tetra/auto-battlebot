from __future__ import annotations

import json
import subprocess
import threading
import time
from collections.abc import Iterator
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest

from auto_battlebot.ci import status
from auto_battlebot.ci.field import UNREACHABLE_HINT
from auto_battlebot.json_types import JsonValue

SHA = "a" * 40


class Stub:
    """A tiny HTTP server: GET routes answer from `routes`, POSTs are recorded."""

    def __init__(self) -> None:
        self.routes: dict[str, JsonValue] = {}
        self.posts: list[tuple[str, JsonValue, str]] = []
        self.delay_s = 0.0
        self.post_code = 201
        stub = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:
                time.sleep(stub.delay_s)
                path = self.path.split("?")[0]
                if path not in stub.routes:
                    self.send_response(404)
                    self.end_headers()
                    return
                self.reply(200, stub.routes[path])

            def do_POST(self) -> None:
                body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                stub.posts.append((self.path, body, self.headers["Authorization"]))
                self.reply(stub.post_code, {})

            def reply(self, code: int, body: JsonValue) -> None:
                data = json.dumps(body).encode()
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def log_message(self, format: str, *args: str | int) -> None:
                pass

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()


@pytest.fixture
def stub() -> Iterator[Stub]:
    server = Stub()
    yield server
    server.server.shutdown()


def combined(state: str, *statuses: tuple[str, str]) -> JsonValue:
    return {
        "state": state,
        "statuses": [
            {"context": context, "status": s, "target_url": f"http://forge/run/{i}"}
            for i, (context, s) in enumerate(statuses)
        ],
    }


def forge(stub: Stub) -> status.Forge:
    return status.Forge(stub.url, "beb/auto-battlebot", "secret")


@pytest.mark.parametrize(
    ("state", "code"),
    [("success", 0), ("warning", 0), ("failure", 1), ("error", 1), ("pending", 2)],
)
def test_each_state_maps_to_its_exit_code(stub: Stub, state: str, code: int) -> None:
    stub.routes[f"/api/v1/repos/beb/auto-battlebot/commits/{SHA}/status"] = combined(
        state, ("push / jetson (push)", state)
    )
    result = status.check(forge(stub), SHA, timeout=5)
    assert result.code == code
    assert "push / jetson (push)" in result.lines[1] and "http://forge/run/0" in result.lines[1]


def test_a_commit_with_no_statuses_is_pending(stub: Stub) -> None:
    stub.routes[f"/api/v1/repos/beb/auto-battlebot/commits/{SHA}/status"] = combined("pending")
    assert status.check(forge(stub), SHA, timeout=5).code == status.PENDING


def test_an_unknown_sha_is_pending_with_a_push_hint(stub: Stub) -> None:
    result = status.check(forge(stub), SHA, timeout=5)
    assert result.code == status.PENDING and "pushed?" in result.lines[0]


def test_a_slow_or_absent_forge_is_unreachable_with_the_field_hint(stub: Stub) -> None:
    stub.delay_s = 1.0
    stub.routes[f"/api/v1/repos/beb/auto-battlebot/commits/{SHA}/status"] = combined("success")
    slow = status.check(forge(stub), SHA, timeout=0.2)
    assert slow.code == status.UNREACHABLE
    gone = status.Forge("http://127.0.0.1:9", "beb/auto-battlebot", None)
    refused = status.check(gone, SHA, timeout=1)
    assert refused.code == status.UNREACHABLE
    assert refused.lines[-1] == UNREACHABLE_HINT


def test_wait_polls_until_the_state_settles() -> None:
    results = iter([status.Result(2, []), status.Result(2, []), status.Result(1, ["red"])])
    sleeps: list[float] = []
    final = status.wait(lambda: next(results), poll_s=30, limit_s=600, sleep=sleeps.append)
    assert final.code == 1 and sleeps == [30, 30]


def test_wait_gives_up_at_the_limit() -> None:
    sleeps: list[float] = []
    final = status.wait(lambda: status.Result(2, []), poll_s=30, limit_s=60, sleep=sleeps.append)
    assert final.code == 2 and sleeps == [30, 30]


def git_repo(tmp_path: Path) -> Path:
    subprocess.run(["git", "init", "-q", str(tmp_path)], check=True)
    (tmp_path / "f").write_text("1")
    for args in (["add", "f"], ["-c", "user.name=t", "-c", "user.email=t@t", "commit", "-qm", "c"]):
        subprocess.run(["git", *args], cwd=tmp_path, check=True)
    return tmp_path


def test_a_dirty_tree_is_unknown_before_any_request(tmp_path: Path) -> None:
    root = git_repo(tmp_path)
    (root / "f").write_text("2")
    gone = status.Forge("http://127.0.0.1:9", "beb/auto-battlebot", None)
    result = status.run("HEAD", root, gone, timeout=1, wait_for_result=False)
    assert result.code == status.UNKNOWN and "dirty" in result.lines[0]


def test_forge_config_comes_from_toml_and_token_file(tmp_path: Path) -> None:
    (tmp_path / "forgejo.toml").write_text('url = "https://forge/forgejo/"\nrepo = "beb/r"\n')
    (tmp_path / "token").write_text("abc\n")
    loaded = status.load_forge(tmp_path / "forgejo.toml", tmp_path / "token")
    assert loaded == status.Forge("https://forge/forgejo", "beb/r", "abc")


def test_forge_config_reads_the_branch_prefix(tmp_path: Path) -> None:
    (tmp_path / "forgejo.toml").write_text('url = "u"\nrepo = "r"\nbranch_prefix = "benw/"\n')
    loaded = status.load_forge(tmp_path / "forgejo.toml", tmp_path / "missing")
    assert loaded.branch_prefix == "benw"
