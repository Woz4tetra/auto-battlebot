"""Score one bout or scenario: its events and its metric totals."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from auto_battlebot.eval.nav.contract import Direction, MetricTotal, UnitTotals
from auto_battlebot.eval.nav.events import Detection, Event, EventKind, detect
from auto_battlebot.eval.nav.profile import NavProfile
from auto_battlebot.eval.nav.series import Interval, NavSeries

APPROACH_EDGES_DEG = (0, 60, 120, 180)


@dataclass(frozen=True)
class BoutScore:
    totals: UnitTotals
    events: tuple[Event, ...]

    def of(self, kind: EventKind) -> list[Event]:
        return [e for e in self.events if e.kind is kind]

    def total(self, name: str) -> MetricTotal:
        return next(m for m in self.totals.metrics if m.name == name)


def score_bout(
    unit_id: str, series: NavSeries, intervals: list[Interval], profile: NavProfile
) -> BoutScore:
    """The one path every caller uses, simulated or recorded."""
    found = detect(series, intervals, profile)
    metrics = (
        *_headlines(found, profile),
        *_guardrails(found, series),
        *_diagnostics(found, series, profile),
    )
    return BoutScore(UnitTotals(unit_id, profile.metric_version, metrics), found.events)


def _credited_s(found: Detection, kind: EventKind) -> float:
    return sum(e.credited_s for e in found.events if e.kind is kind)


def _count(found: Detection, kind: EventKind) -> int:
    return sum(e.kind is kind for e in found.events)


def _seconds(found: Detection, mask: np.ndarray) -> float:
    return float(np.sum(found.weight_s[mask]))


def _headlines(found: Detection, profile: NavProfile) -> tuple[MetricTotal, ...]:
    active_s = float(np.sum(found.weight_s))
    control_s = _credited_s(found, EventKind.BACK_WEDGE) + _credited_s(found, EventKind.PIN)
    penalty_s = profile.hit.penalty_s * _count(found, EventKind.HIT_TAKEN)
    return (
        MetricTotal(
            "net_exchange", control_s - penalty_s, active_s / 60, "s/min", Direction.HIGHER
        ),
        MetricTotal(
            "weapon_exposure",
            _seconds(found, found.signals.exposed),
            active_s,
            "fraction",
            Direction.LOWER,
        ),
    )


def _guardrails(found: Detection, series: NavSeries) -> tuple[MetricTotal, ...]:
    minutes = float(np.sum(found.weight_s)) / 60
    walls_known = bool(np.isfinite(series.arena_half_m).all())

    def lower(name: str, total: float, units: str, known: bool = True) -> MetricTotal:
        return MetricTotal(name, total, minutes if known else 0.0, units, Direction.LOWER)

    return (
        lower("hits_taken", _count(found, EventKind.HIT_TAKEN), "1/min"),
        lower("stuck", _credited_s(found, EventKind.STUCK), "s/min", walls_known),
        lower("flips", _count(found, EventKind.FLIP), "1/min", series.upside_down is not None),
        lower(
            "hazard_entries",
            _count(found, EventKind.HAZARD_ENTRY),
            "1/min",
            series.holes is not None,
        ),
        lower("disengaged", _credited_s(found, EventKind.DISENGAGED), "s/min"),
    )


def _diagnostics(
    found: Detection, series: NavSeries, profile: NavProfile
) -> tuple[MetricTotal, ...]:
    active_s = float(np.sum(found.weight_s))
    minutes = active_s / 60

    def ungated(name: str, total: float, per: float, units: str) -> MetricTotal:
        return MetricTotal(name, total, per, units, Direction.UNGATED)

    def share(name: str, binding: np.ndarray, known: np.ndarray) -> MetricTotal:
        return ungated(name, _seconds(found, binding), _seconds(found, known), "fraction")

    absent = np.full((len(series.t_s), 2), np.nan)
    command = absent if series.command is None else series.command
    guard = absent[:, 0] if series.guard_scale is None else series.guard_scale
    commanded = np.isfinite(command).all(axis=1)
    peak = np.max(np.abs(command), axis=1)
    rail_s = sum(e.active_s for e in found.events if e.wedge_in_edge_gap)
    bearings = [c.their_bearing_deg for c in found.contacts]
    counts, _ = np.histogram(bearings, bins=APPROACH_EDGES_DEG)
    first = found.contacts[:1]
    return (
        ungated("back_wedge", _credited_s(found, EventKind.BACK_WEDGE), minutes, "s/min"),
        ungated("pin", _credited_s(found, EventKind.PIN), minutes, "s/min"),
        ungated("wedge_in_edge_gap", rail_s, minutes if commanded.any() else 0.0, "s/min"),
        ungated("arc_contacts_not_closing", found.arc_contacts_not_closing, minutes, "1/min"),
        ungated("tracked", _seconds(found, found.signals.tracked), active_s, "fraction"),
        ungated(
            "time_to_first_contact",
            sum(c.active_s_before for c in first),
            len(first),
            "s",
        ),
        *(
            ungated(f"approach_{lo}_{hi}_deg", int(count), len(bearings), "fraction")
            for lo, hi, count in zip(APPROACH_EDGES_DEG, APPROACH_EDGES_DEG[1:], counts)
        ),
        share("command_saturated", peak >= profile.diagnostics.saturated_command, commanded),
        share("guard_limited", guard < 1.0, np.isfinite(guard)),
    )
