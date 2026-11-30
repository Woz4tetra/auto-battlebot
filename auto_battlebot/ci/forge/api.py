"""The Forgejo REST client: endpoints, typed replies, and one Client per forge."""

from __future__ import annotations

import json
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass
from typing import Any

from auto_battlebot.ci.status import Forge


class ForgeError(Exception):
    """An API call that Forgejo answered with an error."""


@dataclass(frozen=True)
class Endpoint:
    """A Forgejo API route under /repos/{owner}/{repo}, with the spec's parameter names."""

    method: str
    path: str


RUNS = Endpoint("GET", "/actions/runs")


RUN_JOBS = Endpoint("GET", "/actions/runs/{run_id}/jobs")


JOB = Endpoint("GET", "/actions/jobs/{job_id}")


JOB_LOGS = Endpoint("GET", "/actions/jobs/{job_id}/logs")


PULLS = Endpoint("GET", "/pulls")


CREATE_PULL = Endpoint("POST", "/pulls")


PULL = Endpoint("GET", "/pulls/{index}")


CREATE_ISSUE = Endpoint("POST", "/issues")


ISSUE_COMMENTS = Endpoint("GET", "/issues/{index}/comments")


CREATE_ISSUE_COMMENT = Endpoint("POST", "/issues/{index}/comments")


REVIEWS = Endpoint("GET", "/pulls/{index}/reviews")


REVIEW_COMMENTS = Endpoint("GET", "/pulls/{index}/reviews/{id}/comments")


CREATE_REVIEW = Endpoint("POST", "/pulls/{index}/reviews")


ENDPOINTS = (
    RUNS,
    RUN_JOBS,
    JOB,
    JOB_LOGS,
    PULLS,
    CREATE_PULL,
    PULL,
    CREATE_ISSUE,
    ISSUE_COMMENTS,
    CREATE_ISSUE_COMMENT,
    REVIEWS,
    REVIEW_COMMENTS,
    CREATE_REVIEW,
)


def login(user: dict[str, Any] | None) -> str:
    return str((user or {}).get("login", ""))


@dataclass(frozen=True)
class PullRequest:
    number: int
    title: str
    state: str
    merged: bool
    head_ref: str
    head_sha: str
    base_ref: str
    html_url: str
    body: str

    @classmethod
    def from_api(cls, data: dict[str, Any]) -> PullRequest:
        head, base = data.get("head") or {}, data.get("base") or {}
        return cls(
            number=int(data["number"]),
            title=str(data.get("title", "")),
            state=str(data.get("state", "")),
            merged=bool(data.get("merged")),
            head_ref=str(head.get("ref", "")),
            head_sha=str(head.get("sha", "")),
            base_ref=str(base.get("ref", "")),
            html_url=str(data.get("html_url", "")),
            body=str(data.get("body") or ""),
        )

    @property
    def shown_state(self) -> str:
        return "merged" if self.merged else self.state


@dataclass(frozen=True)
class Comment:
    user: str
    created_at: str
    body: str

    @classmethod
    def from_api(cls, data: dict[str, Any]) -> Comment:
        return cls(
            login(data.get("user")), str(data.get("created_at", "")), str(data.get("body", ""))
        )


@dataclass(frozen=True)
class Review:
    id: int
    user: str
    state: str
    body: str

    @classmethod
    def from_api(cls, data: dict[str, Any]) -> Review:
        return cls(
            int(data["id"]),
            login(data.get("user")),
            str(data.get("state", "")),
            str(data.get("body") or ""),
        )


@dataclass(frozen=True)
class ReviewComment:
    id: int
    path: str
    new_line: int | None
    old_line: int | None
    commit_id: str
    body: str

    @classmethod
    def from_api(cls, data: dict[str, Any]) -> ReviewComment:
        new_line, old_line = data.get("position"), data.get("original_position")
        return cls(
            int(data["id"]),
            str(data.get("path", "")),
            int(new_line) if new_line else None,
            int(old_line) if old_line else None,
            str(data.get("commit_id", "")),
            str(data.get("body", "")),
        )

    @property
    def line(self) -> int | None:
        return self.new_line or self.old_line

    def reply(self, body: str) -> dict[str, Any]:
        """A review comment on the same path and diff side, which Forgejo threads under this one."""
        return {
            "path": self.path,
            "new_position": self.new_line or 0,
            "old_position": 0 if self.new_line else self.old_line or 0,
            "body": body,
        }


@dataclass
class Client:
    forge: Forge
    timeout: float = 30.0

    def request(
        self,
        endpoint: Endpoint,
        params: dict[str, Any] | None = None,
        body: Any = None,
        **path: object,
    ) -> bytes:
        route = endpoint.path.format(**path)
        query = urllib.parse.urlencode(
            {k: v for k, v in (params or {}).items() if v is not None}, doseq=True
        )
        url = f"{self.forge.url}/api/v1/repos/{self.forge.repo}{route}"
        data = None if body is None else json.dumps(body).encode()
        request = urllib.request.Request(
            f"{url}?{query}" if query else url, data=data, method=endpoint.method
        )
        if data is not None:
            request.add_header("Content-Type", "application/json")
        if self.forge.token:
            request.add_header("Authorization", f"token {self.forge.token}")
        try:
            with urllib.request.urlopen(request, timeout=self.timeout) as response:
                reply: bytes = response.read()
                return reply
        except urllib.error.HTTPError as error:
            raise ForgeError(
                f"HTTP {error.code} on {route}: {api_message(error.read())}"
            ) from error

    def json(
        self,
        endpoint: Endpoint,
        params: dict[str, Any] | None = None,
        body: Any = None,
        **path: object,
    ) -> Any:
        return json.loads(self.request(endpoint, params, body, **path))

    def runs(self, params: dict[str, Any]) -> list[dict[str, Any]]:
        return list(self.json(RUNS, params).get("workflow_runs") or [])

    def jobs(self, run_id: int) -> list[dict[str, Any]]:
        return list(self.json(RUN_JOBS, run_id=run_id))

    def job(self, job_id: int) -> dict[str, Any]:
        return dict(self.json(JOB, job_id=job_id))

    def job_log(self, job_id: int, params: dict[str, Any]) -> str:
        return self.request(JOB_LOGS, params, job_id=job_id).decode("utf-8", errors="replace")

    def pulls(self, state: str, limit: int) -> list[PullRequest]:
        pulls = self.json(PULLS, {"state": state, "limit": limit})
        return [PullRequest.from_api(pr) for pr in pulls]

    def pull(self, number: int) -> PullRequest:
        return PullRequest.from_api(self.json(PULL, index=number))

    def create_pull(self, base: str, head: str, title: str, body: str) -> PullRequest:
        fields = {"base": base, "head": head, "title": title, "body": body}
        return PullRequest.from_api(self.json(CREATE_PULL, body=fields))

    def create_issue(self, title: str, body: str) -> tuple[int, str]:
        issue = self.json(CREATE_ISSUE, body={"title": title, "body": body})
        return int(issue["number"]), str(issue.get("html_url", ""))

    def issue_comments(self, number: int) -> list[Comment]:
        return [Comment.from_api(c) for c in self.json(ISSUE_COMMENTS, index=number)]

    def reviews(self, number: int) -> list[Review]:
        return [Review.from_api(r) for r in self.json(REVIEWS, index=number)]

    def review_comments(self, number: int, review_id: int) -> list[ReviewComment]:
        notes = self.json(REVIEW_COMMENTS, index=number, id=review_id)
        return [ReviewComment.from_api(n) for n in notes]

    def create_review(self, number: int, commit_id: str, comments: list[dict[str, Any]]) -> Review:
        fields = {"event": "COMMENT", "body": "", "commit_id": commit_id, "comments": comments}
        return Review.from_api(self.json(CREATE_REVIEW, body=fields, index=number))


def api_message(body: bytes) -> str:
    try:
        return str(json.loads(body).get("message", ""))
    except (ValueError, AttributeError):
        return body.decode("utf-8", errors="replace").strip()
