"""Event detection from tracked poses, our commands and our telemetry."""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from enum import Enum

import numpy as np

from auto_battlebot.eval.nav.geometry import bearing_off_heading, box_gap, wall_gap
from auto_battlebot.eval.nav.profile import NavProfile
from auto_battlebot.eval.nav.series import Interval, NavSeries

_DURATION_TOLERANCE_S = 1e-6


class EventKind(str, Enum):
    HIT_TAKEN = "hit_taken"
    BACK_WEDGE = "back_wedge"
    PIN = "pin"
    STUCK = "stuck"
    FLIP = "flip"
    HAZARD_ENTRY = "hazard_entry"
    DISENGAGED = "disengaged"


@dataclass(frozen=True)
class Event:
    """One event; bearings are off each robot's heading at its closest sample."""

    kind: EventKind
    start_s: float
    end_s: float
    active_s: float
    credited_s: float
    closest_m: float
    our_bearing_deg: float
    their_bearing_deg: float
    wedge_in_edge_gap: bool = False


@dataclass(frozen=True)
class Signals:
    """Per-sample states the events are built from."""

    distance_m: np.ndarray
    our_bearing: np.ndarray
    their_bearing: np.ndarray
    tracked: np.ndarray
    contact: np.ndarray
    in_arc: np.ndarray
    exposed: np.ndarray
    back_wedge: np.ndarray
    closing: np.ndarray
    pinning: np.ndarray
    slow_at_wall: np.ndarray
    wedge_at_wall: np.ndarray
    upside_down: np.ndarray
    in_hole: np.ndarray


@dataclass(frozen=True)
class Contact:
    """The onset of one contact with the opponent, from any side."""

    active_s_before: float
    their_bearing_deg: float


@dataclass(frozen=True)
class Detection:
    """Events, contacts and the per-sample seconds that belong to the scored intervals."""

    events: tuple[Event, ...]
    contacts: tuple[Contact, ...]
    arc_contacts_not_closing: int
    weight_s: np.ndarray
    signals: Signals


def velocity(t_s: np.ndarray, xy: np.ndarray, window_s: float) -> np.ndarray:
    """(N, 2) displacement over a centred window, NaN where the robot is untracked."""
    out = np.full(xy.shape, math.nan)
    known = np.isfinite(xy).all(axis=1)
    if np.count_nonzero(known) < 2:
        return out
    t = t_s[known]
    before = np.clip(t - window_s / 2, t[0], t[-1])
    after = np.clip(t + window_s / 2, t[0], t[-1])
    for axis in range(2):
        value = xy[known, axis]
        moved = np.interp(after, t, value) - np.interp(before, t, value)
        out[known, axis] = moved / (after - before)
    return out


def closing_samples(
    t_s: np.ndarray, distance_m: np.ndarray, at: np.ndarray, window_s: float, closed_m: float
) -> np.ndarray:
    """Samples of *at* that got *closed_m* nearer inside the window, or have no history in it."""
    out = np.zeros(len(t_s), dtype=bool)
    for i in np.flatnonzero(at):
        history = distance_m[np.searchsorted(t_s, t_s[i] - window_s) : i]
        history = history[np.isfinite(history)]
        out[i] = len(history) == 0 or np.max(history) - distance_m[i] >= closed_m
    return out


def runs(
    t_s: np.ndarray, mask: np.ndarray, max_gap_s: float, bridge: bool
) -> list[tuple[int, int]]:
    """(first, last) of true runs no more than *max_gap_s* apart; *bridge* spans false samples."""
    spans: list[tuple[int, int]] = []
    for i in np.flatnonzero(mask):
        last = spans[-1][1] if spans else -1
        near = bool(spans) and t_s[i] - t_s[last] <= max_gap_s + _DURATION_TOLERANCE_S
        if near and (bridge or i == last + 1):
            spans[-1] = (spans[-1][0], int(i))
        else:
            spans.append((int(i), int(i)))
    return spans


def sample_weights(t_s: np.ndarray, interval: Interval, max_sample_s: float) -> np.ndarray:
    """Seconds each sample stands for inside *interval*, zero outside it."""
    inside = (t_s >= interval.start_s) & (t_s < interval.end_s)
    until = np.minimum(np.append(t_s[1:], math.inf), interval.end_s)
    return np.where(inside, np.clip(until - t_s, 0.0, max_sample_s), 0.0)


def signals(series: NavSeries, profile: NavProfile) -> Signals:
    ours, theirs = series.our_pose, series.opponent_pose
    opponent = profile.opponent_robot
    hull, wedge = profile.our_robot.hull, profile.our_robot.wedge
    distance = np.hypot(theirs[:, 0] - ours[:, 0], theirs[:, 1] - ours[:, 1])
    hull_gap = box_gap(ours, hull, theirs, opponent.hull)
    their_bearing = bearing_off_heading(theirs, ours, opponent.weapon_yaw_rad)
    in_arc = their_bearing < opponent.weapon_arc_half_rad
    contact = hull_gap <= profile.contact.gap_m
    wedge_gap = box_gap(ours, wedge, theirs, opponent.hull)
    back_wedge = (wedge_gap <= profile.contact.gap_m) & ~in_arc

    our_velocity = velocity(series.t_s, ours[:, :2], profile.sampling.speed_window_s)
    their_velocity = velocity(series.t_s, theirs[:, :2], profile.sampling.speed_window_s)
    our_speed = np.hypot(our_velocity[:, 0], our_velocity[:, 1])
    their_speed = np.hypot(their_velocity[:, 0], their_velocity[:, 1])
    slip = their_velocity - our_velocity
    forward = our_velocity[:, 0] * np.cos(ours[:, 2]) + our_velocity[:, 1] * np.sin(ours[:, 2])
    held = their_speed <= profile.pin.opponent_speed_mps
    pushed = (np.hypot(slip[:, 0], slip[:, 1]) <= profile.pin.relative_speed_mps) & (forward > 0)

    stuck = profile.stuck
    at_wall = wall_gap(ours, hull, series.arena_half_m) <= stuck.wall_gap_m
    commanded = np.zeros(len(series.t_s), dtype=bool)
    if series.command is not None:
        commanded = np.max(np.abs(series.command), axis=1) >= stuck.min_command
    nose_at_wall = wall_gap(ours, wedge, series.arena_half_m) <= stuck.rail_gap_m

    in_hole = np.zeros(len(series.t_s), dtype=bool)
    for x, y, radius in series.holes if series.holes is not None else ():
        in_hole |= np.hypot(ours[:, 0] - x, ours[:, 1] - y) < radius
    upside_down = np.zeros(len(series.t_s), dtype=bool)
    if series.upside_down is not None:
        upside_down = series.upside_down > 0
    return Signals(
        distance_m=distance,
        our_bearing=bearing_off_heading(ours, theirs, 0.0),
        their_bearing=their_bearing,
        tracked=np.isfinite(distance),
        contact=contact,
        in_arc=in_arc,
        exposed=in_arc & (hull_gap <= profile.exposure.gap_m),
        back_wedge=back_wedge,
        closing=closing_samples(
            series.t_s,
            distance,
            contact & in_arc,
            profile.hit.closing_window_s,
            profile.hit.closing_distance_m,
        ),
        pinning=back_wedge & (held | pushed),
        slow_at_wall=at_wall & (our_speed < stuck.speed_mps) & ~back_wedge,
        wedge_at_wall=nose_at_wall & commanded,
        upside_down=upside_down,
        in_hole=in_hole,
    )


class _IntervalScorer:
    """Builds the events of one interval; nothing carries over from another one."""

    def __init__(
        self, series: NavSeries, profile: NavProfile, state: Signals, weight_s: np.ndarray
    ) -> None:
        self.t_s = series.t_s
        self.profile = profile
        self.state = state
        self.weight_s = weight_s
        self.active = weight_s > 0

    def spans(self, mask: np.ndarray, bridge: bool = True) -> list[tuple[int, int]]:
        gap = self.profile.contact.merge_gap_s if bridge else self.profile.sampling.max_sample_s
        return runs(self.t_s, mask & self.active, gap, bridge)

    def seconds(self, mask: np.ndarray, span: tuple[int, int]) -> float:
        window = slice(span[0], span[1] + 1)
        return float(np.sum(self.weight_s[window][mask[window]]))

    def event(
        self,
        kind: EventKind,
        mask: np.ndarray,
        span: tuple[int, int],
        cap_s: float = math.inf,
        wedge_in_edge_gap: bool = False,
    ) -> Event:
        first, last = span
        members = first + np.flatnonzero(mask[first : last + 1])
        distance = np.nan_to_num(self.state.distance_m[members], nan=math.inf)
        closest = members[int(np.argmin(distance))]
        active_s = self.seconds(mask, span)
        return Event(
            kind=kind,
            start_s=float(self.t_s[first]),
            end_s=float(self.t_s[last] + self.weight_s[last]),
            active_s=active_s,
            credited_s=min(active_s, cap_s),
            closest_m=float(self.state.distance_m[closest]),
            our_bearing_deg=float(np.degrees(self.state.our_bearing[closest])),
            their_bearing_deg=float(np.degrees(self.state.their_bearing[closest])),
            wedge_in_edge_gap=wedge_in_edge_gap,
        )

    def lasting(
        self,
        kind: EventKind,
        mask: np.ndarray,
        min_s: float,
        cap_s: float = math.inf,
        bridge: bool = True,
    ) -> list[Event]:
        events = [self.event(kind, mask, s, cap_s) for s in self.spans(mask, bridge)]
        return [e for e in events if e.active_s >= min_s - _DURATION_TOLERANCE_S]

    def pins(self) -> list[Event]:
        rule = self.profile.pin
        return self.lasting(EventKind.PIN, self.state.pinning, rule.min_s, rule.cap_s)

    def back_wedges(self) -> list[Event]:
        """Wedge events whose credit stops where a pin inside them reaches its cap."""
        mask = self.state.back_wedge
        credit_s = self.weight_s * mask
        for first, last in self.spans(self.state.pinning):
            window = slice(first, last + 1)
            pinned_s = self.weight_s[window] * self.state.pinning[window]
            left_s = self.profile.pin.cap_s - (np.cumsum(pinned_s) - pinned_s)
            credit_s[window] = np.minimum(credit_s[window], np.maximum(left_s, 0.0))
        return [
            replace(
                self.event(EventKind.BACK_WEDGE, mask, span),
                credited_s=float(np.sum(credit_s[span[0] : span[1] + 1])),
            )
            for span in self.spans(mask)
        ]

    def hits(self) -> tuple[list[Event], int]:
        mask = self.state.contact & self.state.in_arc
        spans = self.spans(mask)
        closing = [s for s in spans if self.state.closing[s[0] : s[1] + 1].any()]
        events = [self.event(EventKind.HIT_TAKEN, mask, s) for s in closing]
        return events, len(spans) - len(closing)

    def stuck(self) -> list[Event]:
        mask = self.state.slow_at_wall
        events = []
        for span in self.spans(mask):
            active_s = self.seconds(mask, span)
            if active_s < self.profile.stuck.min_s - _DURATION_TOLERANCE_S:
                continue
            trapped = self.seconds(mask & self.state.wedge_at_wall, span) > active_s / 2
            events.append(self.event(EventKind.STUCK, mask, span, wedge_in_edge_gap=trapped))
        return events

    def disengaged(self) -> list[Event]:
        apart = ~self.state.contact
        seen_apart = apart & self.state.tracked
        needed_s = self.profile.disengaged.min_s - _DURATION_TOLERANCE_S
        return [
            self.event(EventKind.DISENGAGED, seen_apart, span)
            for span in self.spans(apart, bridge=False)
            if self.seconds(seen_apart, span) >= needed_s
        ]

    def contacts(self, active_s_before: float) -> list[Contact]:
        elapsed = active_s_before + np.cumsum(self.weight_s) - self.weight_s
        bearing = np.degrees(self.state.their_bearing)
        return [
            Contact(float(elapsed[first]), float(bearing[first]))
            for first, _ in self.spans(self.state.contact)
        ]

    def events(self) -> tuple[list[Event], int]:
        profile, state = self.profile, self.state
        hits, not_closing = self.hits()
        return [
            *hits,
            *self.back_wedges(),
            *self.pins(),
            *self.stuck(),
            *self.lasting(EventKind.FLIP, state.upside_down, profile.flip.min_s, bridge=False),
            *self.lasting(EventKind.HAZARD_ENTRY, state.in_hole, 0.0),
            *self.disengaged(),
        ], not_closing


def detect(series: NavSeries, intervals: list[Interval], profile: NavProfile) -> Detection:
    """Score each interval on its own; samples outside every interval only give history."""
    ordered = sorted(intervals, key=lambda i: i.start_s)
    if any(b.start_s < a.end_s for a, b in zip(ordered, ordered[1:])):
        raise ValueError("autonomous intervals overlap")
    state = signals(series, profile)
    weight_s = np.zeros(len(series.t_s))
    events: list[Event] = []
    contacts: list[Contact] = []
    not_closing = 0
    for interval in ordered:
        own = sample_weights(series.t_s, interval, profile.sampling.max_sample_s)
        scorer = _IntervalScorer(series, profile, state, own)
        contacts += scorer.contacts(float(np.sum(weight_s)))
        found, skipped = scorer.events()
        events += found
        not_closing += skipped
        weight_s += own
    events.sort(key=lambda e: (e.start_s, e.kind.value))
    return Detection(tuple(events), tuple(contacts), not_closing, weight_s, state)
