"""The committed msg fixtures equal what the generator writes, so a .proto change shows up."""

from __future__ import annotations

from auto_battlebot.script_loader import load_script

fixture = load_script("tests/fixtures/generators/make_msg_golden_fixtures.py")


def test_committed_fixtures_are_current() -> None:
    for name, text in fixture.fixture_files().items():
        assert (fixture.OUT / name).read_text() == text, (
            f"{name} is stale; run python tests/fixtures/generators/make_msg_golden_fixtures.py"
        )
