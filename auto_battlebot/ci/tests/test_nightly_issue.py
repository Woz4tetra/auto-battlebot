"""nightly_issue opens one issue per set of failed steps and comments on it when they repeat."""

from __future__ import annotations

from dataclasses import dataclass, field, replace

from auto_battlebot.ci import nightly_issue
from auto_battlebot.ci.forge_api import Issue, Job, Step


def job(name: str, status: str, steps: dict[str, str]) -> Job:
    return Job(
        id=hash(name),
        name=name,
        status=status,
        steps=tuple(Step(step, state) for step, state in steps.items()),
    )


def issue(number: int, title: str) -> Issue:
    return Issue(number, title, f"https://forge/issues/{number}")


@dataclass
class FakeClient:
    run_jobs: list[Job]
    issues: list[Issue] = field(default_factory=list)
    created: list[tuple[str, str]] = field(default_factory=list)
    comments: list[tuple[int, str]] = field(default_factory=list)
    searches: list[str] = field(default_factory=list)

    def jobs(self, run_id: int) -> list[Job]:
        return [replace(j, steps=()) for j in self.run_jobs]

    def job(self, job_id: int) -> Job:
        return next(j for j in self.run_jobs if j.id == job_id)

    def open_issues(self, search: str) -> list[Issue]:
        self.searches.append(search)
        return self.issues

    def create_issue(self, title: str, body: str) -> str:
        self.created.append((title, body))
        return "https://forge/issues/99"

    def comment(self, number: int, body: str) -> str:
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
    assert client.searches == ["Nightly failed:"]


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
    assert client.created == [] and client.comments == [] and client.searches == []


def test_a_failed_job_without_a_failed_step_is_still_reported() -> None:
    client = FakeClient([job("jetson", "failure", {}), job("verify jetson", "cancelled", {})])
    report(client)
    assert client.created[0][0] == "Nightly failed: jetson; verify jetson"
