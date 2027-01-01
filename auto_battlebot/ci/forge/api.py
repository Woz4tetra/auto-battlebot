"""The Forgejo REST client: endpoints, typed replies, and one Client per forge."""

from __future__ import annotations

import json
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass, field
from typing import TypeAlias

from auto_battlebot.ci.field import GATEWAY_CODES
from auto_battlebot.ci.status import Forge
from auto_battlebot.json_types import (
    JsonValue,
    ParsedTable,
    ParsedValue,
    as_dict,
    as_int,
    as_list,
    as_str,
)

QueryValue: TypeAlias = "str | int | list[str] | None"
Query: TypeAlias = "dict[str, QueryValue]"


class ForgeError(Exception):
    """An API call that Forgejo answered with an error."""


class ForgeUnreachableError(ForgeError):
    """Forgejo did not answer: the host, the proxy, or the container is down."""


@dataclass(frozen=True)
class Endpoint:
    """A Forgejo API route under /repos/{owner}/{repo}, with the spec's parameter names."""

    method: str
    path: str


REPO = Endpoint("GET", "")


RUNS = Endpoint("GET", "/actions/runs")


RUN_JOBS = Endpoint("GET", "/actions/runs/{run_id}/jobs")


JOB = Endpoint("GET", "/actions/jobs/{job_id}")


JOB_LOGS = Endpoint("GET", "/actions/jobs/{job_id}/logs")


PULLS = Endpoint("GET", "/pulls")


CREATE_PULL = Endpoint("POST", "/pulls")


PULL = Endpoint("GET", "/pulls/{index}")
EDIT_PULL = Endpoint("PATCH", "/pulls/{index}")


ISSUES = Endpoint("GET", "/issues")


CREATE_ISSUE = Endpoint("POST", "/issues")


ISSUE = Endpoint("GET", "/issues/{index}")
EDIT_ISSUE = Endpoint("PATCH", "/issues/{index}")


ISSUE_COMMENTS = Endpoint("GET", "/issues/{index}/comments")


CREATE_ISSUE_COMMENT = Endpoint("POST", "/issues/{index}/comments")


REVIEWS = Endpoint("GET", "/pulls/{index}/reviews")


REVIEW_COMMENTS = Endpoint("GET", "/pulls/{index}/reviews/{id}/comments")


CREATE_REVIEW = Endpoint("POST", "/pulls/{index}/reviews")


ENDPOINTS = (
    REPO,
    RUNS,
    RUN_JOBS,
    JOB,
    JOB_LOGS,
    PULLS,
    CREATE_PULL,
    PULL,
    EDIT_PULL,
    ISSUES,
    CREATE_ISSUE,
    ISSUE,
    EDIT_ISSUE,
    ISSUE_COMMENTS,
    CREATE_ISSUE_COMMENT,
    REVIEWS,
    REVIEW_COMMENTS,
    CREATE_REVIEW,
)


def login(user: ParsedValue) -> str:
    return str(as_dict(user or {}, "user").get("login", ""))


def optional_int(value: ParsedValue, where: str) -> int | None:
    return None if value is None else as_int(value, where)


@dataclass(frozen=True)
class Step:
    number: int
    name: str
    status: str

    @classmethod
    def from_api(cls, value: ParsedValue) -> Step:
        data = as_dict(value, "step")
        return cls(
            as_int(data["number"], "step number"),
            str(data.get("name", "")),
            str(data.get("status")),
        )


@dataclass(frozen=True)
class Job:
    id: int
    name: str
    status: str
    attempt: int | None
    steps: tuple[Step, ...]
    api: ParsedTable = field(compare=False, repr=False)

    @classmethod
    def from_api(cls, value: ParsedValue) -> Job:
        data = as_dict(value, "job")
        return cls(
            as_int(data["id"], "job id"),
            str(data.get("name")),
            str(data.get("status")),
            optional_int(data.get("attempt"), "job attempt"),
            tuple(Step.from_api(s) for s in as_list(data.get("steps") or [], "job steps")),
            data,
        )


@dataclass(frozen=True)
class Run:
    id: int
    number: int
    status: str
    title: str
    workflow_id: str
    prettyref: str
    event: str
    duration: int | None
    created: str
    commit_sha: str
    html_url: str
    api: ParsedTable = field(compare=False, repr=False)

    @classmethod
    def from_api(cls, value: ParsedValue) -> Run:
        data = as_dict(value, "run")
        run_id = as_int(data["id"], "run id")
        return cls(
            id=run_id,
            number=as_int(data.get("index_in_repo", run_id), "run index_in_repo"),
            status=str(data.get("status")),
            title=str(data.get("title", "")),
            workflow_id=str(data.get("workflow_id", "")),
            prettyref=str(data.get("prettyref", "")),
            event=str(data.get("event", "")),
            duration=optional_int(data.get("duration"), "run duration"),
            created=str(data["created"]),
            commit_sha=str(data.get("commit_sha", "")),
            html_url=str(data.get("html_url")),
            api=data,
        )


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
    head_label: str = ""

    @classmethod
    def from_api(cls, value: ParsedValue) -> PullRequest:
        data = as_dict(value, "pull")
        head = as_dict(data.get("head") or {}, "pull head")
        base = as_dict(data.get("base") or {}, "pull base")
        return cls(
            number=as_int(data["number"], "pull number"),
            title=str(data.get("title", "")),
            state=str(data.get("state", "")),
            merged=bool(data.get("merged")),
            head_ref=str(head.get("ref", "")),
            head_sha=str(head.get("sha", "")),
            base_ref=str(base.get("ref", "")),
            html_url=str(data.get("html_url", "")),
            body=str(data.get("body") or ""),
            head_label=str(head.get("label", "")),
        )

    @property
    def head_branch(self) -> str:
        """The head branch name, kept in the label after Forgejo deletes the branch."""
        if self.head_ref.startswith("refs/pull/") and self.head_label:
            return self.head_label.rpartition(":")[2]
        return self.head_ref

    @property
    def shown_state(self) -> str:
        return "merged" if self.merged else self.state


@dataclass(frozen=True)
class Issue:
    number: int
    title: str
    state: str
    user: str
    labels: tuple[str, ...]
    html_url: str
    body: str

    @classmethod
    def from_api(cls, value: ParsedValue) -> Issue:
        data = as_dict(value, "issue")
        labels = as_list(data.get("labels") or [], "issue labels")
        return cls(
            number=as_int(data["number"], "issue number"),
            title=str(data.get("title", "")),
            state=str(data.get("state", "")),
            user=login(data.get("user")),
            labels=tuple(str(as_dict(label, "label").get("name", "")) for label in labels),
            html_url=str(data.get("html_url", "")),
            body=str(data.get("body") or ""),
        )


@dataclass(frozen=True)
class Comment:
    user: str
    created_at: str
    body: str

    @classmethod
    def from_api(cls, value: ParsedValue) -> Comment:
        data = as_dict(value, "comment")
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
    def from_api(cls, value: ParsedValue) -> Review:
        data = as_dict(value, "review")
        return cls(
            as_int(data["id"], "review id"),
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
    def from_api(cls, value: ParsedValue) -> ReviewComment:
        data = as_dict(value, "review comment")
        new_line, old_line = data.get("position"), data.get("original_position")
        return cls(
            as_int(data["id"], "review comment id"),
            str(data.get("path", "")),
            as_int(new_line, "position") if new_line else None,
            as_int(old_line, "original_position") if old_line else None,
            str(data.get("commit_id", "")),
            str(data.get("body", "")),
        )

    @property
    def line(self) -> int | None:
        return self.new_line or self.old_line

    def reply(self, body: str) -> JsonValue:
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
        params: Query | None = None,
        body: JsonValue = None,
        **path: int,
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
            if error.code in GATEWAY_CODES:
                raise ForgeUnreachableError(f"{self.forge.url}: HTTP {error.code}") from error
            raise ForgeError(
                f"HTTP {error.code} on {route}: {api_message(error.read())}"
            ) from error
        except OSError as error:
            reason = getattr(error, "reason", error)
            raise ForgeUnreachableError(f"{self.forge.url}: {reason}") from error

    def json(
        self,
        endpoint: Endpoint,
        params: Query | None = None,
        body: JsonValue = None,
        **path: int,
    ) -> JsonValue:
        reply: JsonValue = json.loads(self.request(endpoint, params, body, **path))
        return reply

    def default_branch(self) -> str:
        return as_str(as_dict(self.json(REPO), "repo")["default_branch"], "default_branch")

    def runs(self, params: Query) -> list[Run]:
        found = as_dict(self.json(RUNS, params), "runs").get("workflow_runs") or []
        return [Run.from_api(r) for r in as_list(found, "workflow_runs")]

    def jobs(self, run_id: int) -> list[Job]:
        return [Job.from_api(j) for j in as_list(self.json(RUN_JOBS, run_id=run_id), "jobs")]

    def job(self, job_id: int) -> Job:
        return Job.from_api(self.json(JOB, job_id=job_id))

    def job_log(self, job_id: int, params: Query) -> str:
        return self.request(JOB_LOGS, params, job_id=job_id).decode("utf-8", errors="replace")

    def pulls(self, state: str, limit: int, page: int | None = None) -> list[PullRequest]:
        pulls = self.json(PULLS, {"state": state, "limit": limit, "page": page})
        return [PullRequest.from_api(pr) for pr in as_list(pulls, "pulls")]

    def pull(self, number: int) -> PullRequest:
        return PullRequest.from_api(self.json(PULL, index=number))

    def create_pull(self, base: str, head: str, title: str, body: str) -> PullRequest:
        fields: JsonValue = {"base": base, "head": head, "title": title, "body": body}
        return PullRequest.from_api(self.json(CREATE_PULL, body=fields))

    def edit_pull(
        self, number: int, title: str | None, body: str | None, state: str | None
    ) -> PullRequest:
        fields: dict[str, JsonValue] = {}
        for key, value in (("title", title), ("body", body), ("state", state)):
            if value is not None:
                fields[key] = value
        return PullRequest.from_api(self.json(EDIT_PULL, body=fields, index=number))

    def create_issue(self, title: str, body: str) -> tuple[int, str]:
        issue = as_dict(self.json(CREATE_ISSUE, body={"title": title, "body": body}), "issue")
        return as_int(issue["number"], "issue number"), str(issue.get("html_url", ""))

    def issues(self, params: Query) -> list[Issue]:
        found = self.json(ISSUES, {**params, "type": "issues"})
        return [Issue.from_api(i) for i in as_list(found, "issues")]

    def issue(self, number: int) -> Issue:
        return Issue.from_api(self.json(ISSUE, index=number))

    def edit_issue(
        self, number: int, title: str | None, body: str | None, state: str | None
    ) -> Issue:
        fields: dict[str, JsonValue] = {}
        for key, value in (("title", title), ("body", body), ("state", state)):
            if value is not None:
                fields[key] = value
        return Issue.from_api(self.json(EDIT_ISSUE, body=fields, index=number))

    def create_issue_comment(self, number: int, body: str) -> str:
        reply = as_dict(
            self.json(CREATE_ISSUE_COMMENT, body={"body": body}, index=number), "comment"
        )
        return str(reply.get("html_url", ""))

    def issue_comments(self, number: int) -> list[Comment]:
        comments = as_list(self.json(ISSUE_COMMENTS, index=number), "comments")
        return [Comment.from_api(c) for c in comments]

    def reviews(self, number: int) -> list[Review]:
        return [Review.from_api(r) for r in as_list(self.json(REVIEWS, index=number), "reviews")]

    def review_comments(self, number: int, review_id: int) -> list[ReviewComment]:
        notes = self.json(REVIEW_COMMENTS, index=number, id=review_id)
        return [ReviewComment.from_api(n) for n in as_list(notes, "review comments")]

    def create_review(self, number: int, commit_id: str, comments: list[JsonValue]) -> Review:
        fields: JsonValue = {
            "event": "COMMENT",
            "body": "",
            "commit_id": commit_id,
            "comments": comments,
        }
        return Review.from_api(self.json(CREATE_REVIEW, body=fields, index=number))


def api_message(body: bytes) -> str:
    try:
        return str(json.loads(body).get("message", ""))
    except (ValueError, AttributeError):
        return body.decode("utf-8", errors="replace").strip()
