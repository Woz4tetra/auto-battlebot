"""The committed age timeline equals what the training env's rule writes today."""

from __future__ import annotations

import json

import pytest

from auto_battlebot.script_loader import load_script

fixture = load_script("tests/fixtures/generators/make_measurement_age_golden_fixture.py")


def test_committed_timeline_is_current() -> None:
    committed = json.loads(fixture.OUT.read_text())
    current = json.loads(fixture.fixture_text())
    hint = "run python tests/fixtures/generators/make_measurement_age_golden_fixture.py"
    assert {k: v for k, v in committed.items() if k != "ticks"} == {
        k: v for k, v in current.items() if k != "ticks"
    }, hint
    assert len(committed["ticks"]) == len(current["ticks"]), hint
    for old, new in zip(committed["ticks"], current["ticks"], strict=True):
        assert old["opp_present"] == new["opp_present"], hint
        assert old["inputs"] == pytest.approx(new["inputs"], abs=1e-9), hint


def test_timeline_reaches_every_state_of_the_flags() -> None:
    ticks = fixture.timeline().ticks
    ours = {tick.inputs[1] for tick in ticks}
    theirs = {(tick.inputs[2] > 0.2, tick.inputs[3]) for tick in ticks if tick.opp_present}
    assert ours == {0.0, 1.0}
    assert theirs == {(False, 0.0), (False, 1.0), (True, 1.0)}
    assert any(not tick.opp_present for tick in ticks)
