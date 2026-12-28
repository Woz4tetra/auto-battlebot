"""Generate the timeline that holds the C++ age and stale inputs to the training env's rule."""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass

import torch

from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.perception.opponent_filter import OpponentFilter, OpponentFilterConfig
from auto_battlebot.rl import obs_spec

OUT = REPO_ROOT / "tests/rl_policy/measurement_age_golden.json"

T0 = 100.0
FRAME_DT_S = 1.0 / 30.0
TICK_DT_S = 0.004
LATENCY_S = 0.063
MAX_COAST_S = 0.2
KEYPOINT_SIGMA_M = 0.03
NUM_FRAMES = 60
OUR_MISSED = {10} | set(range(30, 42))
OPP_MISSED = {15} | set(range(20, 27)) | set(range(44, 60))
OPP_JUMPED = {8}
OPP_X_M = 1.0
OPP_Y_M = 0.0
JUMP_Y_M = 0.8
INPUT_NAMES = ("our_age", "our_stale", "opp_age", "opp_stale")


@dataclass
class Frame:
    """One delivered camera frame, with what it measured."""

    stamp_s: float
    deliver_s: float
    our_measured: bool
    opp_measured: bool
    opp_y_m: float


@dataclass
class Tick:
    """One control tick and the normalized inputs training feeds there."""

    now_s: float
    opp_present: bool
    inputs: list[float]


@dataclass
class Timeline:
    our_stale_age_s: float
    opp_stale_age_s: float
    max_coast_s: float
    opp_x_m: float
    frames: list[Frame]
    ticks: list[Tick]


def frames() -> list[Frame]:
    out = []
    for i in range(NUM_FRAMES):
        stamp = T0 + i * FRAME_DT_S
        out.append(
            Frame(
                stamp_s=stamp,
                deliver_s=stamp + LATENCY_S,
                our_measured=i not in OUR_MISSED,
                opp_measured=i not in OPP_MISSED,
                opp_y_m=JUMP_Y_M if i in OPP_JUMPED else OPP_Y_M,
            )
        )
    return out


def observe(now: float, our_last: float, newest: float, opponent: OpponentFilter) -> Tick:
    """The four inputs `build_v1` writes from the env's measurement rule."""

    def t(x: float) -> torch.Tensor:
        return torch.tensor([x], dtype=torch.float64)

    measured = obs_spec.measurement_inputs(t(now), t(our_last), opponent.last_measured, t(newest))
    present = opponent.coast(now).active
    zero, pair = t(0.0), torch.zeros(1, 2, dtype=torch.float64)
    history = torch.zeros(1, obs_spec.HISTORY, dtype=torch.float64)
    none = torch.zeros(1, 0, dtype=torch.float64)
    obs = obs_spec.build_v1(
        obs_spec.ObsInputs(
            our_xy=pair,
            our_yaw=zero,
            our_speed=zero,
            our_yaw_rate=zero,
            our_age_s=measured.our_age_s,
            our_stale=measured.our_stale,
            run_away=torch.zeros(1, dtype=torch.bool),
            hist_action=torch.zeros(1, obs_spec.HISTORY, 2, dtype=torch.float64),
            hist_speed=history,
            hist_yaw_rate=history,
            opp_present=present,
            opp_xy=pair,
            opp_yaw=zero,
            opp_velocity=pair,
            opp_yaw_rate=zero,
            opp_position_sigma=zero,
            opp_heading_sigma=zero,
            opp_yaw_rate_sigma=zero,
            opp_half_diagonal=zero,
            opp_age_s=measured.opp_age_s,
            opp_stale=measured.opp_stale,
            field_half=pair + 2.0,
            hazard_xy=none.reshape(1, 0, 2),
            hazard_radius=none,
            hazard_kind=none.long(),
            hazard_velocity=none.reshape(1, 0, 2),
            hazard_present=none.bool(),
        )
    )[0]
    return Tick(
        now_s=now,
        opp_present=bool(present[0]),
        inputs=[float(obs[obs_spec.OBS_NAMES.index(name)]) for name in INPUT_NAMES],
    )


def timeline() -> Timeline:
    delivered = frames()
    opponent = OpponentFilter(1, OpponentFilterConfig(max_coast_s=MAX_COAST_S))
    our_last = newest = delivered[0].stamp_s
    pending = list(delivered)
    ticks = []
    ticks_total = round((delivered[-1].deliver_s - delivered[0].deliver_s) / TICK_DT_S)
    for k in range(ticks_total + 1):
        now = delivered[0].deliver_s + k * TICK_DT_S
        while pending and pending[0].deliver_s <= now:
            frame = pending.pop(0)
            newest = frame.stamp_s
            if frame.our_measured:
                our_last = frame.stamp_s
            opponent.update(
                frame.stamp_s,
                torch.tensor([frame.opp_measured]),
                torch.tensor([[OPP_X_M, frame.opp_y_m]]),
                torch.tensor([0.0]),
                torch.tensor([KEYPOINT_SIGMA_M**2]),
            )
        ticks.append(observe(now, our_last, newest, opponent))
    return Timeline(
        our_stale_age_s=obs_spec.OUR_STALE_AGE_S,
        opp_stale_age_s=obs_spec.OPP_STALE_AGE_S,
        max_coast_s=MAX_COAST_S,
        opp_x_m=OPP_X_M,
        frames=delivered,
        ticks=ticks,
    )


def fixture_text() -> str:
    return json.dumps(asdict(timeline())) + "\n"


def main() -> None:
    OUT.write_text(fixture_text())
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
