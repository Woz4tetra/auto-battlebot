"""The compare run's PR comment."""

from __future__ import annotations

from typing import Any

from auto_battlebot.verify import compare_comment


def side(
    sha: str, coverage: float, red: list[str], gate: str = "pass", **extra: Any
) -> dict[str, Any]:
    clip = {
        "clip": "sphinx",
        "tier": "lockstep",
        "metrics": {"opponent_coverage": coverage, "our_jumps_per_min": 9.0},
        "red_checks": red,
        "differing_topics": extra.get("topics", []),
        "gate": gate,
        "problems": [],
    }
    return {
        "sha": sha,
        "machine_class": "m",
        "forgejo_run": 70,
        "tolerances": {"opponent_coverage": 0.05, "our_jumps_per_min": 2.0},
        "clips": [clip],
    }


def test_the_comment_tables_deltas_and_flags_the_ones_over_tolerance() -> None:
    base = side("aaaaaaaa11", 0.80, [])
    head = side("bbbbbbbb22", 0.90, ["camera"], gate="fail", topics=["/robot_markers"])
    text = compare_comment.body(base, head, "https://f/runs/70")
    assert text.splitlines()[0] == (
        "**Playback compare** base `aaaaaaaa` -> head `bbbbbbbb` on `m` ([run 70](https://f/runs/70))"
    )
    assert "| sphinx | `opponent_coverage` | 0.8000 | 0.9000 | +0.1000 **over** | 0.05 |" in text
    assert "| sphinx | `our_jumps_per_min` | 9.0000 | 9.0000 | +0.0000 | 2.0 |" in text
    assert "- `sphinx` differing topics: `/robot_markers`" in text
    assert "- `sphinx` new red checks: camera" in text
    assert "Over the nightly gate: sphinx." in text


def test_a_side_without_results_is_named_instead_of_tabled() -> None:
    base = side("aaaaaaaa", 0.8, [])
    base["clips"][0] |= {"metrics": {}, "problems": ["sphinx: app exited 139 with 0 MCAPs"]}
    text = compare_comment.body(base, side("bbbbbbbb", 0.8, []))
    assert "- `sphinx`: no base result: sphinx: app exited 139 with 0 MCAPs" in text
    assert "| sphinx |" not in text
    assert text.rstrip().endswith("Inside the nightly gate.")


def test_the_workflow_token_wins_over_the_config_file(monkeypatch: Any) -> None:
    monkeypatch.setenv("GITHUB_SERVER_URL", "https://h/forgejo/")
    monkeypatch.setenv("GITHUB_REPOSITORY", "beb/auto-battlebot")
    monkeypatch.setenv("FORGEJO_TOKEN", "t")
    forge = compare_comment.forge_from_env()
    assert (forge.url, forge.repo, forge.token) == ("https://h/forgejo", "beb/auto-battlebot", "t")
    assert (
        compare_comment.run_url(forge, 70) == "https://h/forgejo/beb/auto-battlebot/actions/runs/70"
    )
