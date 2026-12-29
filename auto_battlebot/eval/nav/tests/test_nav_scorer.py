"""Event rules and totals on hand-built tracks, with Mk3 at the origin facing +x."""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from auto_battlebot.eval.nav.contract import Direction
from auto_battlebot.eval.nav.events import EventKind
from auto_battlebot.eval.nav.geometry import Box, box_gap, wall_gap
from auto_battlebot.eval.nav.profile import load_profile
from auto_battlebot.eval.nav.scorer import BoutScore, score_bout
from auto_battlebot.eval.nav.series import Interval, NavSeries, hold_last, intervals_where

DT = 0.02
PROFILE = load_profile("mr_stabs_mk2")
BEHIND = (-0.18, 0.0, 0.0)
BESIDE = (0.0, 0.196, -math.pi / 2)
IN_FRONT = (0.18, 0.0, math.pi)
FAR = (-1.0, 0.0, 0.0)
UNTRACKED = (math.nan,) * 3


def held(pose: tuple[float, float, float], seconds: float) -> np.ndarray:
    return np.tile(pose, (round(seconds / DT), 1))


def moved(
    start: tuple[float, float, float], end: tuple[float, float, float], seconds: float
) -> np.ndarray:
    return np.linspace(start, end, round(seconds / DT))


def bout(*ours: np.ndarray, **signals: np.ndarray | tuple[float, float]) -> NavSeries:
    our_pose = np.concatenate(ours)
    n = len(our_pose)
    fields = {"opponent_pose": np.zeros((n, 3)), "arena_half_m": (2.0, 2.0), **signals}
    return NavSeries(t_s=np.arange(n) * DT, our_pose=our_pose, **fields)  # type: ignore[arg-type]


def score(series: NavSeries, intervals: list[Interval] | None = None) -> BoutScore:
    whole = [Interval(0.0, len(series.t_s) * DT)]
    return score_bout("unit", series, whole if intervals is None else intervals, PROFILE)


def ratio(result: BoutScore, name: str) -> float:
    metric = result.total(name)
    return metric.numerator / metric.denominator


def test_pin_credit_stops_at_ten_seconds_while_the_wedge_credit_runs_on() -> None:
    result = score(bout(held(FAR, 1), held(BEHIND, 14), held(FAR, 1)))
    (pin,) = result.of(EventKind.PIN)
    assert pin.active_s == pytest.approx(14, abs=0.3)
    assert pin.credited_s == 10.0
    assert result.total("pin").numerator == 10.0
    assert result.total("back_wedge").numerator == pytest.approx(14)


def test_each_pin_gets_its_own_cap_once_contact_breaks_past_the_merge_gap() -> None:
    result = score(bout(held(BEHIND, 12), held(FAR, 1), held(BEHIND, 12)))
    assert [p.credited_s for p in result.of(EventKind.PIN)] == [10.0, 10.0]


def test_a_pin_needs_a_full_second_of_contact() -> None:
    assert not score(bout(held(FAR, 1), held(BEHIND, 0.9), held(FAR, 1))).of(EventKind.PIN)
    assert len(score(bout(held(BEHIND, 1.0))).of(EventKind.PIN)) == 1


def test_a_short_tracking_gap_joins_one_pin_and_earns_nothing_itself() -> None:
    result = score(bout(held(BEHIND, 2), held(UNTRACKED, 0.4), held(BEHIND, 2)))
    (pin,) = result.of(EventKind.PIN)
    assert pin.end_s - pin.start_s == pytest.approx(4.4)
    assert pin.credited_s == pytest.approx(4.0)


def test_a_long_tracking_gap_splits_a_pin() -> None:
    result = score(bout(held(BEHIND, 2), held(UNTRACKED, 0.8), held(BEHIND, 2)))
    assert [p.credited_s for p in result.of(EventKind.PIN)] == pytest.approx([2.0, 2.0])


def test_short_touches_cannot_add_up_to_a_pin_through_gaps() -> None:
    touches = [held(BEHIND, 0.1), held(UNTRACKED, 0.4)] * 6
    assert not score(bout(*touches)).of(EventKind.PIN)


def test_missing_samples_count_for_at_most_the_sample_limit() -> None:
    series = bout(held(BEHIND, 4))
    keep = (series.t_s < 1.0) | (series.t_s >= 3.0)
    sparse = dataclasses.replace(
        series,
        t_s=series.t_s[keep],
        our_pose=series.our_pose[keep],
        opponent_pose=series.opponent_pose[keep],
    )
    result = score(sparse, [Interval(0.0, 4.0)])
    assert result.total("weapon_exposure").denominator == pytest.approx(2.0 - DT + 0.2)
    assert len(result.of(EventKind.PIN)) == 2


def test_an_escaping_opponent_is_wedged_but_not_pinned() -> None:
    n = round(2 / DT)
    slide = np.zeros((n, 3))
    slide[:, 0] = np.arange(n) * DT * 0.5
    ours = slide + BEHIND
    dragging = score(bout(ours, opponent_pose=slide))
    assert len(dragging.of(EventKind.PIN)) == 1
    backing = slide * [-1, 1, 1]
    result = score(bout(backing + BEHIND, opponent_pose=backing))
    assert len(result.of(EventKind.BACK_WEDGE)) == 1
    assert not result.of(EventKind.PIN)


def test_side_contact_is_a_wedge_and_front_contact_is_a_hit() -> None:
    assert score(bout(moved((0.0, 0.6, -math.pi / 2), BESIDE, 0.5))).of(EventKind.BACK_WEDGE)
    front = score(bout(moved((0.6, 0.0, math.pi), IN_FRONT, 0.5), held(IN_FRONT, 0.5)))
    assert len(front.of(EventKind.HIT_TAKEN)) == 1
    assert not front.of(EventKind.BACK_WEDGE)


def test_backing_into_the_opponent_is_not_a_wedge() -> None:
    assert not score(bout(held((-0.18, 0.0, math.pi), 2))).of(EventKind.BACK_WEDGE)


def test_an_opponent_turning_its_weapon_on_us_is_counted_apart_from_hits() -> None:
    turning = np.zeros((round(4 / DT), 3))
    turning[:, 2] = np.linspace(0.0, math.pi, len(turning))
    result = score(bout(held(BEHIND, 4), opponent_pose=turning))
    assert not result.of(EventKind.HIT_TAKEN)
    assert result.total("arc_contacts_not_closing").numerator == 1
    assert ratio(result, "weapon_exposure") > 0.2


def test_net_exchange_matches_the_worked_example_in_the_plan() -> None:
    hits = [
        part
        for _ in range(3)
        for part in (moved((0.6, 0.0, math.pi), IN_FRONT, 0.5), held((0.6, 0.0, math.pi), 1.0))
    ]
    wedge = held(BEHIND, 8)
    side_touches = [held((-0.18, 0.0, 0.0), 0.5), held(FAR, 1.0)] * 14
    result = score(bout(*hits, held(FAR, 1), wedge, held(FAR, 1), *side_touches))
    active_min = result.total("net_exchange").denominator
    wedge_s, pin_s = (result.total(n).numerator for n in ("back_wedge", "pin"))
    assert (wedge_s, pin_s) == (pytest.approx(15.0), pytest.approx(8.0, abs=0.3))
    assert len(result.of(EventKind.HIT_TAKEN)) == 3
    assert ratio(result, "net_exchange") == pytest.approx((wedge_s + pin_s - 9.0) / active_min)


def test_intervals_split_events_and_leave_the_time_between_unscored() -> None:
    series = bout(held(BEHIND, 6))
    result = score(series, [Interval(0.0, 1.5), Interval(1.6, 4.0)])
    assert [e.credited_s for e in result.of(EventKind.BACK_WEDGE)] == pytest.approx([1.5, 2.4])
    assert result.total("weapon_exposure").denominator == pytest.approx(3.9)
    assert not score(series, []).events


def test_overlapping_intervals_are_refused() -> None:
    with pytest.raises(ValueError, match="overlap"):
        score(bout(held(FAR, 4)), [Interval(0.0, 2.0), Interval(1.0, 3.0)])


def test_stuck_marks_the_edge_gap_only_with_the_nose_at_the_wall_under_command() -> None:
    nose_in = (1.94, 1.0, 0.0)
    n = round(2 / DT)
    push = np.tile([0.4, 0.0], (n, 1))
    (event,) = score(bout(held(nose_in, 2), command=push)).of(EventKind.STUCK)
    assert event.wedge_in_edge_gap
    (event,) = score(bout(held((1.93, 1.0, math.pi), 2), command=push)).of(EventKind.STUCK)
    assert not event.wedge_in_edge_gap
    (event,) = score(bout(held(nose_in, 2), command=push * 0)).of(EventKind.STUCK)
    assert not event.wedge_in_edge_gap


def test_a_pin_against_the_wall_is_not_stuck() -> None:
    opponent = held((1.88, 0.0, 0.0), 3)
    result = score(bout(held((1.70, 0.0, 0.0), 3), opponent_pose=opponent, arena_half_m=(2.0, 0.1)))
    assert result.of(EventKind.PIN)
    assert not result.of(EventKind.STUCK)


def test_flip_hazard_and_disengaged() -> None:
    n = round(16 / DT)
    over = np.zeros(n)
    over[10:60] = 1.0
    result = score(bout(held(FAR, 16), upside_down=over, holes=np.array([[-1.0, 0.1, 0.2]])))
    assert [e.kind for e in result.of(EventKind.FLIP)] == [EventKind.FLIP]
    assert len(result.of(EventKind.HAZARD_ENTRY)) == 1
    assert result.total("disengaged").numerator == pytest.approx(16.0)


def test_one_touch_restarts_the_disengaged_clock() -> None:
    result = score(bout(held(FAR, 10), held(BEHIND, DT), held(FAR, 10)))
    assert not result.of(EventKind.DISENGAGED)


def test_a_lost_opponent_is_not_disengaged() -> None:
    result = score(bout(held(FAR, 20), opponent_pose=held(UNTRACKED, 20)))
    assert not result.of(EventKind.DISENGAGED)


def test_disengaged_runs_through_a_dropout_and_counts_only_tracked_time() -> None:
    result = score(bout(held(FAR, 10), held(UNTRACKED, 1), held(FAR, 10)))
    (event,) = result.of(EventKind.DISENGAGED)
    assert (event.start_s, event.end_s) == pytest.approx((0.0, 21.0))
    assert event.credited_s == pytest.approx(20.0)


def test_an_unrecorded_signal_has_no_denominator() -> None:
    result = score(bout(held(FAR, 1), arena_half_m=(math.nan, math.nan)))
    for name in ("stuck", "flips", "hazard_entries", "guard_limited", "command_saturated"):
        assert result.total(name).denominator == 0.0


def test_only_headlines_and_guardrails_are_gated() -> None:
    metrics = score(bout(held(FAR, 1))).totals.metrics
    gated = {m.name for m in metrics if m.better is not Direction.UNGATED}
    assert gated == {
        "net_exchange",
        "weapon_exposure",
        "hits_taken",
        "stuck",
        "flips",
        "hazard_entries",
        "disengaged",
    }


def test_editing_any_profile_value_changes_the_metric_version() -> None:
    longer = dataclasses.replace(PROFILE.pin, cap_s=11.0)
    assert dataclasses.replace(PROFILE, pin=longer).metric_version != PROFILE.metric_version
    assert PROFILE.provisional


def test_an_unknown_robot_names_the_profiles_that_exist() -> None:
    with pytest.raises(FileNotFoundError, match="mr_stabs_mk2"):
        load_profile("mrs_buff_mk3")


def test_box_gap_covers_face_corner_and_overlap() -> None:
    unit = Box(0.0, 0.5, 0.5)
    a = np.zeros((4, 3))
    b = np.array([[2.0, 0.0, 0.0], [2.0, 2.0, 0.0], [0.4, 0.0, 0.0], [2.0, 0.0, math.pi / 4]])
    expected = [1.0, math.sqrt(2), 0.0, 1.5 - math.sqrt(0.5)]
    np.testing.assert_allclose(box_gap(a, unit, b, unit), expected, atol=1e-12)
    crossed = box_gap(a[:1], Box(0.0, 2.0, 0.1), np.array([[0, 0, math.pi / 2]]), Box(0, 2, 0.1))
    assert crossed[0] == 0.0
    assert np.isnan(box_gap(a[:1], unit, np.full((1, 3), np.nan), unit)[0])


def test_wall_gap_goes_negative_past_the_wall() -> None:
    box = Box(0.0, 0.1, 0.1)
    poses = np.array([[1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
    np.testing.assert_allclose(wall_gap(poses, box, (1.5, 9.0)), [0.4, -0.6])


def test_intervals_split_on_false_samples_and_on_silence() -> None:
    t = np.array([0.0, 0.1, 0.2, 0.3, 0.4, 1.4, 1.5])
    on = np.array([True, True, False, True, True, True, True])
    found = [(i.start_s, i.end_s) for i in intervals_where(t, on, 0.2)]
    assert found == [(0.0, 0.2), (0.3, 0.4), (1.4, 1.5)]


def test_hold_last_forgets_old_samples() -> None:
    held_values = hold_last(np.array([0.0, 1.0, 1.1, 2.0]), np.array([1.0]), np.array([7.0]), 0.2)
    np.testing.assert_array_equal(held_values, [math.nan, 7.0, 7.0, math.nan])
