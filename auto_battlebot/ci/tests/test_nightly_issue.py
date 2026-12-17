"""nightly_issue opens one issue per set of failed steps and comments on it when they repeat."""

from __future__ import annotations

from dataclasses import dataclass, field, replace

from auto_battlebot.ci import nightly_issue
from auto_battlebot.ci.forge.api import Issue, Job, Query, Step


def job(name: str, status: str, steps: dict[str, str]) -> Job:
    return Job(
        id=hash(name),
        name=name,
        status=status,
        attempt=1,
        steps=tuple(Step(i, step, state) for i, (step, state) in enumerate(steps.items())),
        api={},
    )


def issue(number: int, title: str) -> Issue:
    return Issue(number, title, "open", "beb", (), f"https://forge/issues/{number}", "")


@dataclass
class FakeClient:
    run_jobs: list[Job]
    open_issues: list[Issue] = field(default_factory=list)
    created: list[tuple[str, str]] = field(default_factory=list)
    comments: list[tuple[int, str]] = field(default_factory=list)
    queries: list[Query] = field(default_factory=list)

    def jobs(self, run_id: int) -> list[Job]:
        return [replace(j, steps=()) for j in self.run_jobs]

    def job(self, job_id: int) -> Job:
        return next(j for j in self.run_jobs if j.id == job_id)

    def issues(self, params: Query) -> list[Issue]:
        self.queries.append(params)
        return self.open_issues

    def create_issue(self, title: str, body: str) -> tuple[int, str]:
        self.created.append((title, body))
        return 99, "https://forge/issues/99"

    def create_issue_comment(self, number: int, body: str) -> str:
        self.comments.append((number, body))
        return f"https://forge/issues/{number}#c"


FAILED_RUN = [
    job("changed", "success", {"check": "success"}),
    job("x86", "failure", {"Set up job": "failure", "Complete job": "failure"}),
    job(
        "verify x86",
        "failure",
        {"pytest": "success", "gtest tsan": "failure", "Complete job": "failure"},
    ),
    job("verify jetson", "success", {"gtest": "success"}),
    job("report", "running", {}),
]


def report(client: FakeClient) -> str | None:
    return nightly_issue.report(client, 7, "https://forge/runs/300", "abc123", "report")


def test_opens_an_issue_naming_the_failed_job_and_step() -> None:
    client = FakeClient(FAILED_RUN)
    assert report(client) == "https://forge/issues/99"
    [(title, body)] = client.created
    assert title == "Nightly failed: verify x86 / gtest tsan"
    assert "https://forge/runs/300" in body and "abc123" in body
    assert "- verify x86 / gtest tsan" in body
    assert client.queries[0]["state"] == "open"


def test_comments_on_the_open_issue_for_the_same_failure() -> None:
    client = FakeClient(
        FAILED_RUN,
        [issue(5, "Nightly failed: other"), issue(6, "Nightly failed: verify x86 / gtest tsan")],
    )
    assert report(client) == "https://forge/issues/6"
    assert client.created == [] and [number for number, _ in client.comments] == [6]


def test_a_passing_run_opens_nothing() -> None:
    client = FakeClient(
        [job("verify x86", "success", {"gtest": "success"}), job("report", "running", {})]
    )
    assert report(client) is None
    assert client.created == [] and client.comments == [] and client.queries == []


def test_a_failed_job_without_a_failed_step_is_still_reported() -> None:
    client = FakeClient([job("jetson", "failure", {}), job("verify jetson", "cancelled", {})])
    report(client)
    assert client.created[0][0] == "Nightly failed: jetson; verify jetson"
