"""The mirror of our robot's filter against the golden fixture the C++ test also replays."""

from __future__ import annotations

import math
import re

import numpy as np
import pytest

from auto_battlebot.control.plant import PlantParams
from auto_battlebot.perception.our_robot_filter import (
    KeypointFix,
    OurRobotFilter,
    OurRobotFilterConfig,
    YawRateSample,
)
from auto_battlebot.script_loader import load_script

golden = load_script("tests/fixtures/generators/make_our_robot_filter_golden_fixture.py")

STILL = KeypointFix(0.0, 0.0, 0.0)


def _parse_arrays() -> dict[str, np.ndarray]:
    text = golden.OUT_HEADER.read_text()
    return {
        name: np.array([float(v) for v in body.replace("\n", " ").split(",") if v.strip()])
        for name, body in re.findall(
            r"inline constexpr (?:int|double) (\w+)\[\] = \{(.*?)\};", text, re.S
        )
    }


def test_mirror_reproduces_golden_fixture() -> None:
    arrays = _parse_arrays()
    events = golden.scenario()
    cases = [golden.run_mirror(events, plant) for plant in golden.plants()]
    np.testing.assert_array_equal(arrays["kEventKind"], [e.kind for e in events])
    np.testing.assert_array_equal(arrays["kEventTime"], [e.time_s for e in events])
    np.testing.assert_array_equal(arrays["kSampleCount"], [len(e.samples) for e in events])
    np.testing.assert_array_equal(arrays["kRecorded"], [r for c in cases for r in c.recorded])
    render = np.array([row for case in cases for row in case.render])
    state = np.array([row for case in cases for row in case.state])
    np.testing.assert_allclose(render, arrays["kRender"].reshape(render.shape), atol=1e-7)
    np.testing.assert_allclose(state, arrays["kState"].reshape(state.shape), rtol=1e-7, atol=1e-7)


def test_scenario_covers_every_gyro_path() -> None:
    samples = [e.samples for e in golden.scenario() if e.kind == golden.KIND_TICK]
    limit = OurRobotFilterConfig(plant=PlantParams()).gyro_max_age_s
    empty_run = max(len(run) for run in "".join("-" if s else "e" for s in samples).split("-"))
    assert empty_run * golden.TICK_DT > limit, "the gyro never goes stale"
    assert max(len(s) for s in samples) > 5, "no batch of late samples"
    assert any(b.age_s >= a.age_s for s in samples for a, b in zip(s, s[1:])), "none out of order"


def _spinning(command: float, rate: float | None, seconds: float) -> OurRobotFilter:
    """A Mk2 filter fed one stick command and, when given, a constant gyro rate."""
    config = golden.filter_config(golden.plants()[0])
    mirror = OurRobotFilter(config)
    for i in range(int(round(seconds / 0.01))):
        now = i * 0.01
        heading = (rate or 0.0) * now
        mirror.update(now, KeypointFix(0.0, 0.0, math.remainder(heading, 2 * math.pi)))
        samples = [] if rate is None else [YawRateSample(0.0, rate)]
        mirror.predict(now, 0.0, command, samples)
    return mirror


def test_gyro_overrides_the_commanded_yaw_rate() -> None:
    mirror = _spinning(command=0.5, rate=3.0, seconds=0.5)
    pose = mirror.coast(0.5)
    assert pose is not None
    assert pose.omega == pytest.approx(3.0, abs=0.05)


def test_stale_gyro_hands_the_yaw_rate_back_to_the_plant() -> None:
    mirror = _spinning(command=0.1, rate=3.0, seconds=0.5)
    plant_rate = 0.1 * mirror.config.plant.k_ang
    for i in range(50, 65):
        mirror.predict(i * 0.01, 0.0, 0.1)
        mirror.update(i * 0.01, None if i > 55 else STILL)
    held, fallback = mirror.coast(0.50), mirror.coast(0.64)
    assert held is not None and fallback is not None
    assert fallback.omega == pytest.approx(plant_rate, rel=1e-6)


def test_repeated_reads_do_not_apply_a_sample_twice() -> None:
    mirror = _spinning(command=0.0, rate=3.0, seconds=0.3)
    assert mirror.track is not None
    before = mirror.track.covariance.copy()
    first = mirror.coast(0.31)
    assert mirror.coast(0.31) == first
    np.testing.assert_array_equal(mirror.track.covariance, before)
