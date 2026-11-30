"""Excitation waveforms for velocity jig runs, declared in TOML."""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Callable, Sequence

from auto_battlebot.calibration.jig.velocity_jig import (
    CHANNELS,
    ROLES,
    WAVEFORM_KINDS,
    PauseWindow,
    ProtocolSegment,
)
from auto_battlebot.compat import tomllib
from auto_battlebot.json_types import ParsedTable, ParsedValue, as_list, to_float, to_int

MIN_HOLD_S = 0.5
MIN_COAST_S = 1.5

DEFAULT_RATE_HZ = 50.0


@dataclass
class Program:
    """A playable excitation."""

    name: str
    kind: str
    channel: str
    role: str
    duration_s: float
    at: Callable[[float], tuple[float, float]]
    segments: list[ProtocolSegment] | None = None
    label: str = ""
    params: ParsedTable = field(default_factory=dict)

    def sample(self, rate_hz: float = DEFAULT_RATE_HZ) -> list[tuple[float, float, float]]:
        """(t, linear, angular) on a uniform grid. For --dry-run and footprint prediction."""
        n = max(1, int(round(self.duration_s * rate_hz)))
        out = []
        for i in range(n + 1):
            t = i / rate_hz
            lin, ang = self.at(t)
            out.append((t, lin, ang))
        return out


@dataclass(frozen=True)
class WaveformDecl:
    """One catalog entry, before it is built into a Program."""

    name: str
    kind: str
    channel: str
    role: str
    params: ParsedTable
    label: str = ""
    trim: bool = False
    motion: bool = True


class _Builder:
    """Accumulates held cells into a piecewise program."""

    def __init__(self) -> None:
        self.segments: list[ProtocolSegment] = []
        self.t = 0.0

    def hold(self, duration: float, linear: float, angular: float, label: str) -> None:
        if duration <= 0.0:
            return
        self.segments.append(ProtocolSegment(self.t, self.t + duration, linear, angular, label))
        self.t += duration

    def coast(self, duration: float, label: str) -> None:
        self.hold(max(duration, MIN_COAST_S), 0.0, 0.0, label)


def _piecewise(segments: Sequence[ProtocolSegment]) -> Callable[[float], tuple[float, float]]:
    """Piecewise-constant command, exactly zero outside the program span."""
    bounds = [s.t0 for s in segments]

    def at(t: float) -> tuple[float, float]:
        if not segments or t < segments[0].t0 or t >= segments[-1].t1:
            return 0.0, 0.0
        lo, hi = 0, len(segments) - 1
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if bounds[mid] <= t:
                lo = mid
            else:
                hi = mid - 1
        seg = segments[lo]
        return (seg.linear, seg.angular) if seg.t0 <= t < seg.t1 else (0.0, 0.0)

    return at


def _axes(channel: str, primary: float, secondary: float = 0.0) -> tuple[float, float]:
    """Map an amplitude onto (linear, angular) for the declared channel."""
    if channel == "linear":
        return primary, secondary
    if channel == "angular":
        return secondary, primary
    return primary, secondary


def _floats(value: ParsedValue) -> list[float]:
    return [to_float(v) for v in as_list(value)]


def _opt_float(value: ParsedValue) -> float | None:
    return None if value is None else to_float(value)


def cap_amplitudes(amplitudes: Sequence[float], cap: float | None) -> list[float]:
    """Scale a ladder so its peak lands on `cap`, keeping the rung ratios."""
    values = [float(a) for a in amplitudes]
    if cap is None or not values:
        return values
    peak = max(abs(a) for a in values)
    if peak <= cap or peak <= 0.0:
        return values
    scale = cap / peak
    return [round(a * scale, 3) for a in values]


def _build_step(d: WaveformDecl) -> Program:
    """Ladder of held commands, each returning to zero, optionally shuttling direction."""
    p = d.params
    amps = cap_amplitudes(
        _floats(p.get("amplitudes", [0.25, 0.5, 0.75, 1.0])), _opt_float(p.get("cap"))
    )
    rev_amps = cap_amplitudes(amps, _opt_float(p.get("reverse_cap")))
    secondary = to_float(p.get("secondary", 0.0))
    hold = max(to_float(p.get("hold_s", MIN_HOLD_S)), MIN_HOLD_S)
    coast = to_float(p.get("coast_s", MIN_COAST_S))
    shuttle = bool(p.get("shuttle", True))
    b = _Builder()
    for amp, rev in zip(amps, rev_amps):
        cells = ((1.0, amp), (-1.0, rev)) if shuttle else ((1.0, amp),)
        for sign, mag in cells:
            lin, ang = _axes(d.channel, sign * mag, sign * secondary)
            b.hold(hold, lin, ang, f"step_{sign * mag:+g}")
            b.coast(coast, "coast")
    return _finish(d, b)


def _build_staircase(d: WaveformDecl) -> Program:
    """Creep the command up until the wheels break static friction."""
    p = d.params
    start = to_float(p.get("from", 0.01))
    stop = to_float(p.get("to", 0.10))
    step = to_float(p.get("step", 0.01))
    hold = max(to_float(p.get("hold_s", MIN_HOLD_S)), MIN_HOLD_S)
    b = _Builder()
    for sign in (1.0, -1.0) if bool(p.get("both_directions", True)) else (1.0,):
        level = start
        while level <= stop + 1e-9:
            lin, ang = _axes(d.channel, sign * level)
            b.hold(hold, lin, ang, f"staircase_{level:.3f}")
            level += step
        b.coast(MIN_COAST_S, "coast")
    return _finish(d, b)


def _build_coast(d: WaveformDecl) -> Program:
    """Accelerate, hold, then drop to zero instantly and let the robot roll to a stop."""
    p = d.params
    amp = to_float(p.get("amplitude", 0.6))
    rev_amp = cap_amplitudes([amp], _opt_float(p.get("reverse_cap")))[0]
    hold = max(to_float(p.get("hold_s", MIN_HOLD_S)), MIN_HOLD_S)
    reps = to_int(p.get("reps", 10))
    shuttle = bool(p.get("shuttle", True))
    coast = to_float(p.get("coast_s", MIN_COAST_S))
    b = _Builder()
    for i in range(reps):
        reverse = shuttle and bool(i % 2)
        sign = -1.0 if reverse else 1.0
        lin, ang = _axes(d.channel, sign * (rev_amp if reverse else amp))
        b.hold(hold, lin, ang, "coast_entry")
        b.coast(coast, "coast_tail")
    return _finish(d, b)


def _build_grid(d: WaveformDecl) -> Program:
    """Cross linear against angular to separate the coupling terms."""
    p = d.params
    lins = _floats(p.get("linear", [0.25, 0.5, 0.75, 1.0]))
    angs = cap_amplitudes(
        _floats(p.get("angular", [-0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3])),
        _opt_float(p.get("angular_cap")),
    )
    hold = max(to_float(p.get("hold_s", MIN_HOLD_S)), MIN_HOLD_S)
    b = _Builder()
    for lin in lins:
        for ang in angs:
            b.hold(hold, lin, ang, f"grid_{lin:g}_{ang:g}")
            b.coast(MIN_COAST_S, "coast")
    return _finish(d, b)


def _build_prbs(d: WaveformDecl) -> Program:
    """Maximal-length 16-bit LFSR, taps 16/14/13/11."""
    p = d.params
    amp = to_float(p.get("amplitude", 0.6))
    bit_ms = to_float(p.get("bit_ms", 60.0))
    duration = to_float(p.get("duration_s", 30.0))
    seed = to_int(p.get("seed", 0xACE1)) & 0xFFFF or 0xACE1
    ang_amp = to_float(p.get("angular_amplitude", amp))

    def bits(state: int, n: int) -> tuple[list[int], int]:
        out = []
        s = state
        for _ in range(n):
            bit = ((s >> 0) ^ (s >> 2) ^ (s >> 3) ^ (s >> 5)) & 1
            s = ((s >> 1) | (bit << 15)) & 0xFFFF
            out.append(1 if bit else -1)
        return out, s

    n = max(1, math.ceil(duration * 1000.0 / bit_ms))
    linear_bits, state = bits(seed, n)
    decorrelated_angular_bits, _ = bits((state * 1103515245 + 12345) & 0xFFFF or 0xBEEF, n)

    def at(t: float) -> tuple[float, float]:
        if t < 0.0 or t >= duration:
            return 0.0, 0.0
        i = min(n - 1, int(t * 1000.0 / bit_ms))
        if d.channel == "linear":
            return amp * linear_bits[i], 0.0
        if d.channel == "angular":
            return 0.0, ang_amp * linear_bits[i]
        return amp * linear_bits[i], ang_amp * decorrelated_angular_bits[i]

    return Program(
        name=d.name,
        kind=d.kind,
        channel=d.channel,
        role=d.role,
        duration_s=duration,
        at=at,
        segments=None,
        label=d.label,
        params=dict(p),
    )


def _build_chirp(d: WaveformDecl) -> Program:
    """Swept sine, logarithmic by default."""
    p = d.params
    f0 = to_float(p.get("f0_hz", 0.2))
    f1 = to_float(p.get("f1_hz", 8.0))
    amp = to_float(p.get("amplitude", 0.4))
    duration = to_float(p.get("duration_s", 30.0))
    log_sweep = bool(p.get("log_sweep", True))

    def phase(t: float) -> float:
        if log_sweep and f0 > 0.0 and f1 > 0.0 and abs(f1 - f0) > 1e-9:
            k = math.log(f1 / f0) / duration
            return 2.0 * math.pi * f0 * (math.exp(k * t) - 1.0) / k
        return 2.0 * math.pi * (f0 * t + 0.5 * (f1 - f0) / duration * t * t)

    def at(t: float) -> tuple[float, float]:
        if t < 0.0 or t >= duration:
            return 0.0, 0.0
        return _axes(d.channel, amp * math.sin(phase(t)))

    return Program(d.name, d.kind, d.channel, d.role, duration, at, None, d.label, dict(p))


def _periodic(d: WaveformDecl, shape: Callable[[float], float]) -> Program:
    p = d.params
    freq = to_float(p.get("freq_hz", 1.0))
    amp = to_float(p.get("amplitude", 0.5))
    offset = to_float(p.get("offset", 0.0))
    if p.get("cycles") is not None and freq > 0.0:
        duration = to_float(p["cycles"]) / freq
    else:
        duration = to_float(p.get("duration_s", 20.0))

    def at(t: float) -> tuple[float, float]:
        if t < 0.0 or t >= duration:
            return 0.0, 0.0
        value = offset + amp * shape(freq * t)
        return _axes(d.channel, max(-1.0, min(1.0, value)))

    return Program(d.name, d.kind, d.channel, d.role, duration, at, None, d.label, dict(p))


def _build_sine(d: WaveformDecl) -> Program:
    return _periodic(d, lambda cycles: math.sin(2.0 * math.pi * cycles))


def _build_triangle(d: WaveformDecl) -> Program:
    return _periodic(d, lambda cycles: 4.0 * abs(((cycles - 0.25) % 1.0) - 0.5) - 1.0)


def _build_manual(d: WaveformDecl) -> Program:
    """Emits zeros. The operator drives or pushes; the radio readback is the command log."""
    duration = to_float(d.params.get("duration_s", 60.0))
    return Program(
        name=d.name,
        kind=d.kind,
        channel=d.channel,
        role=d.role,
        duration_s=duration,
        at=lambda t: (0.0, 0.0),
        segments=None,
        label=d.label,
        params=dict(d.params),
    )


def _build_trim(d: WaveformDecl) -> Program:
    """Low-amplitude straight drive used to measure the arc, not to fit anything."""
    p = d.params
    amp = to_float(p.get("amplitude", 0.15))
    duration = to_float(p.get("duration_s", 5.0))
    b = _Builder()
    b.hold(duration, amp, 0.0, "trim")
    b.coast(MIN_COAST_S, "coast")
    return _finish(d, b)


def _finish(d: WaveformDecl, b: _Builder) -> Program:
    return Program(
        name=d.name,
        kind=d.kind,
        channel=d.channel,
        role=d.role,
        duration_s=b.t,
        at=_piecewise(b.segments),
        segments=b.segments,
        label=d.label,
        params=dict(d.params),
    )


def _is_rest(seg: ProtocolSegment) -> bool:
    return abs(seg.linear) < 1e-6 and abs(seg.angular) < 1e-6


def pause_points(program: Program) -> list[float]:
    """Program times where the run can stop for the operator to reset the robot."""
    segments = program.segments or []
    return [
        seg.t0 for prev, seg in zip(segments, segments[1:]) if _is_rest(prev) and not _is_rest(seg)
    ]


def shift_segments(
    segments: Sequence[ProtocolSegment], pauses: Sequence[PauseWindow]
) -> list[ProtocolSegment]:
    """Move program-relative segment times onto the timeline of a paused run."""
    pending = list(pauses)
    offset = 0.0
    out: list[ProtocolSegment] = []
    for seg in segments:
        while pending and pending[0].program_t <= seg.t0 + 1e-9:
            offset += pending.pop(0).held_s
        out.append(replace(seg, t0=seg.t0 + offset, t1=seg.t1 + offset))
    return out


BUILDERS: dict[str, Callable[[WaveformDecl], Program]] = {
    "step": _build_step,
    "staircase": _build_staircase,
    "coast": _build_coast,
    "grid": _build_grid,
    "prbs": _build_prbs,
    "chirp": _build_chirp,
    "sine": _build_sine,
    "triangle": _build_triangle,
    "trim": _build_trim,
    "manual": _build_manual,
}


def build(decl: WaveformDecl) -> Program:
    try:
        builder = BUILDERS[decl.kind]
    except KeyError:
        raise ValueError(f"{decl.name}: no builder for kind {decl.kind!r}") from None
    return builder(decl)


_META_KEYS = {"kind", "channel", "role", "label", "trim", "motion"}


def load_catalog(path: Path | str) -> dict[str, WaveformDecl]:
    """Read a waveform TOML. `[defaults]` is merged under every entry."""
    path = Path(path)
    with open(path, "rb") as handle:
        data = tomllib.load(handle)

    defaults = dict(data.get("defaults", {}))
    out: dict[str, WaveformDecl] = {}
    for name, table in (data.get("waveform") or {}).items():
        if not isinstance(table, dict):
            raise ValueError(f"{path}: [waveform.{name}] is not a table")
        kind = str(table.get("kind", "")).strip()
        channel = str(table.get("channel", "")).strip()
        role = str(table.get("role", "fit")).strip()
        if kind not in WAVEFORM_KINDS:
            raise ValueError(f"{path}: [waveform.{name}] kind {kind!r} not in {WAVEFORM_KINDS}")
        if channel not in CHANNELS:
            raise ValueError(f"{path}: [waveform.{name}] channel {channel!r} not in {CHANNELS}")
        if role not in ROLES:
            raise ValueError(f"{path}: [waveform.{name}] role {role!r} not in {ROLES}")
        params = {k: v for k, v in defaults.items() if k not in _META_KEYS}
        params.update({k: v for k, v in table.items() if k not in _META_KEYS})
        out[name] = WaveformDecl(
            name=name,
            kind=kind,
            channel=channel,
            role=role,
            params=params,
            label=str(table.get("label", "")),
            trim=bool(table.get("trim", defaults.get("trim", False))),
            motion=bool(table.get("motion", True)),
        )
    if not out:
        raise ValueError(f"{path}: no [waveform.*] entries")
    return out
