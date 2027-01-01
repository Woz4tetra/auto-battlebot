"""The few Forgejo API calls this repo's workflows make, as the job's own token."""

from __future__ import annotations

import json
import os
import urllib.parse
import urllib.request
from dataclasses import dataclass

from auto_battlebot.json_types import JsonValue, ParsedValue, as_dict, as_int, as_list

ENV_NAMES = ("GITHUB_SERVER_URL", "GITHUB_REPOSITORY", "FORGEJO_TOKEN")
TIMEOUT_S = 30.0


@dataclass(frozen=True)
class Forge:
    """One repo on the Forgejo server, and the token to reach it with."""

    url: str
    repo: str
    token: str

    def run_url(self, run: int | str) -> str:
        return f"{self.url}/{self.repo}/actions/runs/{run}"


def forge_from_env() -> Forge:
    """The repo the workflow runs in."""
    missing = [name for name in ENV_NAMES if not os.environ.get(name)]
    if missing:
        raise RuntimeError(f"set {', '.join(missing)} to reach Forgejo")
    url, repo, token = (os.environ[name] for name in ENV_NAMES)
    return Forge(url.rstrip("/"), repo, token)


@dataclass(frozen=True)
class Step:
    name: str
    status: str

    @classmethod
    def from_api(cls, value: ParsedValue) -> Step:
        data = as_dict(value, "step")
        return cls(str(data.get("name", "")), str(data.get("status")))


@dataclass(frozen=True)
class Job:
    id: int
    name: str
    status: str
    steps: tuple[Step, ...]

    @classmethod
    def from_api(cls, value: ParsedValue) -> Job:
        data = as_dict(value, "job")
        steps = as_list(data.get("steps") or [], "job steps")
        return cls(
            as_int(data["id"], "job id"),
            str(data.get("name")),
            str(data.get("status")),
            tuple(Step.from_api(step) for step in steps),
        )


@dataclass(frozen=True)
class Issue:
    number: int
    title: str
    html_url: str

    @classmethod
    def from_api(cls, value: ParsedValue) -> Issue:
        data = as_dict(value, "issue")
        return cls(
            as_int(data["number"], "issue number"),
            str(data.get("title", "")),
            str(data.get("html_url", "")),
        )


@dataclass(frozen=True)
class Client:
    forge: Forge

    def request(self, path: str, body: JsonValue = None) -> JsonValue:
        """GET the path under the repo, or POST to it when there is a body."""
        request = urllib.request.Request(
            f"{self.forge.url}/api/v1/repos/{self.forge.repo}{path}",
            data=None if body is None else json.dumps(body).encode(),
            headers={
                "Authorization": f"token {self.forge.token}",
                "Content-Type": "application/json",
            },
        )
        with urllib.request.urlopen(request, timeout=TIMEOUT_S) as response:
            reply: JsonValue = json.load(response)
            return reply

    def jobs(self, run_id: int) -> list[Job]:
        found = self.request(f"/actions/runs/{run_id}/jobs")
        return [Job.from_api(job) for job in as_list(found, "jobs")]

    def job(self, job_id: int) -> Job:
        return Job.from_api(self.request(f"/actions/jobs/{job_id}"))

    def open_issues(self, search: str) -> list[Issue]:
        query = urllib.parse.urlencode(
            {"state": "open", "type": "issues", "q": search, "limit": 50}
        )
        found = self.request(f"/issues?{query}")
        return [Issue.from_api(issue) for issue in as_list(found, "issues")]

    def create_issue(self, title: str, body: str) -> str:
        """Open an issue and return its URL."""
        return Issue.from_api(self.request("/issues", {"title": title, "body": body})).html_url

    def comment(self, number: int, body: str) -> str:
        """Comment on an issue or PR and return the comment's URL."""
        reply = self.request(f"/issues/{number}/comments", {"body": body})
        return str(as_dict(reply, "comment").get("html_url", ""))
