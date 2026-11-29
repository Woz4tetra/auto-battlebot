"""The PR comment a compare run posts: base against head metrics, differing topics, red checks."""

from __future__ import annotations

import os
from typing import Any

from auto_battlebot.ci.forge import CREATE_ISSUE_COMMENT, Client
from auto_battlebot.ci.status import Forge, load_forge

HEADING = "Playback compare"


def clips_by_name(doc: dict[str, Any]) -> dict[str, dict[str, Any]]:
    return {clip["clip"]: clip for clip in doc["clips"] if clip["tier"] == "lockstep"}


def metric_rows(
    base: dict[str, Any], head: dict[str, Any], tolerances: dict[str, float]
) -> list[str]:
    rows = []
    for metric, tolerance in tolerances.items():
        before, after = base["metrics"].get(metric), head["metrics"].get(metric)
        if before is None or after is None:
            continue
        delta = after - before
        flag = " **over**" if abs(delta) > tolerance else ""
        rows.append(
            f"| {head['clip']} | `{metric}` | {before:.4f} | {after:.4f} | {delta:+.4f}{flag}"
            f" | {tolerance} |"
        )
    return rows


def body(base_doc: dict[str, Any], head_doc: dict[str, Any], run_url: str | None = None) -> str:
    """Markdown for one compare run."""
    base_clips, head_clips = clips_by_name(base_doc), clips_by_name(head_doc)
    run = f" ([run {head_doc['forgejo_run']}]({run_url}))" if run_url else ""
    lines = [
        f"**{HEADING}** base `{base_doc['sha'][:8]}` -> head `{head_doc['sha'][:8]}`"
        f" on `{head_doc['machine_class']}`{run}",
        "",
        "| Clip | Metric | Base | Head | Delta | Tolerance |",
        "| --- | --- | --- | --- | --- | --- |",
    ]
    details = []
    for name in sorted(head_clips):
        head = head_clips[name]
        base = base_clips.get(name)
        if base is None or not base["metrics"]:
            details.append(
                f"- `{name}`: no base result: {'; '.join(base['problems']) if base else 'missing'}"
            )
            continue
        if not head["metrics"]:
            details.append(f"- `{name}`: no head result: {'; '.join(head['problems'])}")
            continue
        lines += metric_rows(base, head, head_doc["tolerances"])
        topics = ", ".join(f"`{topic}`" for topic in head["differing_topics"]) or "none"
        details.append(f"- `{name}` differing topics: {topics}")
        new_red = sorted(set(head["red_checks"]) - set(base["red_checks"]))
        if new_red:
            details.append(f"- `{name}` new red checks: {', '.join(new_red)}")
    failed = [name for name, clip in sorted(head_clips.items()) if clip["gate"] == "fail"]
    verdict = (
        f"Over the nightly gate: {', '.join(failed)}." if failed else "Inside the nightly gate."
    )
    return "\n".join(lines + ["", *details, "", verdict, ""])


def forge_from_env() -> Forge:
    """The forge a workflow runs against, else the one in forgejo.toml."""
    server, repo, token = (
        os.environ.get("GITHUB_SERVER_URL"),
        os.environ.get("GITHUB_REPOSITORY"),
        os.environ.get("FORGEJO_TOKEN"),
    )
    if server and repo and token:
        return Forge(server.rstrip("/"), repo, token)
    return load_forge()


def run_url(forge: Forge, run: int | None) -> str | None:
    return f"{forge.url}/{forge.repo}/actions/runs/{run}" if run is not None else None


def post(pr: int, base_doc: dict[str, Any], head_doc: dict[str, Any], forge: Forge) -> str:
    """Post the comment and return its URL."""
    text = body(base_doc, head_doc, run_url(forge, head_doc["forgejo_run"]))
    reply = Client(forge).json(CREATE_ISSUE_COMMENT, body={"body": text}, index=pr)
    return str(reply.get("html_url", ""))
