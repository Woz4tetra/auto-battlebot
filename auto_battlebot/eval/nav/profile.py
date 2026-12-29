"""Robot profiles for the nav scorer: geometry and event thresholds, read from TOML."""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

from auto_battlebot.compat import tomllib
from auto_battlebot.eval.nav.geometry import Box
from auto_battlebot.json_types import ParsedTable, as_bool, as_dict, as_float, as_str

PROFILE_DIR = Path(__file__).parent / "profiles"
SCORER_VERSION = 1


@dataclass(frozen=True)
class OurRobot:
    """Lengths along x are ahead of the tracked pose, which is the axle."""

    length_m: float
    width_m: float
    footprint_center_x_m: float
    wedge_back_x_m: float
    wedge_half_width_m: float

    @property
    def hull(self) -> Box:
        return Box(self.footprint_center_x_m, self.length_m / 2, self.width_m / 2)

    @property
    def wedge(self) -> Box:
        """From the wedge's back edge to the nose of the hull."""
        nose_x = self.footprint_center_x_m + self.length_m / 2
        return Box(
            (nose_x + self.wedge_back_x_m) / 2,
            (nose_x - self.wedge_back_x_m) / 2,
            self.wedge_half_width_m,
        )


@dataclass(frozen=True)
class OpponentRobot:
    """Tracked at its footprint centre, weapon arc `weapon_yaw_deg` from the tracked heading."""

    length_m: float
    width_m: float
    weapon_yaw_deg: float
    weapon_arc_half_deg: float

    @property
    def hull(self) -> Box:
        return Box(0.0, self.length_m / 2, self.width_m / 2)

    @property
    def weapon_yaw_rad(self) -> float:
        return math.radians(self.weapon_yaw_deg)

    @property
    def weapon_arc_half_rad(self) -> float:
        return math.radians(self.weapon_arc_half_deg)


@dataclass(frozen=True)
class ContactRule:
    gap_m: float
    merge_gap_s: float


@dataclass(frozen=True)
class ExposureRule:
    gap_m: float


@dataclass(frozen=True)
class HitRule:
    penalty_s: float
    closing_window_s: float
    closing_distance_m: float


@dataclass(frozen=True)
class PinRule:
    min_s: float
    cap_s: float
    opponent_speed_mps: float
    relative_speed_mps: float


@dataclass(frozen=True)
class StuckRule:
    min_s: float
    speed_mps: float
    wall_gap_m: float
    rail_gap_m: float
    min_command: float


@dataclass(frozen=True)
class DurationRule:
    min_s: float


@dataclass(frozen=True)
class SamplingRule:
    max_sample_s: float
    speed_window_s: float


@dataclass(frozen=True)
class DiagnosticsRule:
    saturated_command: float


@dataclass(frozen=True)
class NavProfile:
    name: str
    opponent: str
    provisional: bool
    our_robot: OurRobot
    opponent_robot: OpponentRobot
    contact: ContactRule
    exposure: ExposureRule
    hit: HitRule
    pin: PinRule
    stuck: StuckRule
    flip: DurationRule
    disengaged: DurationRule
    sampling: SamplingRule
    diagnostics: DiagnosticsRule

    @classmethod
    def from_toml(cls, data: ParsedTable) -> NavProfile:
        def numbers(section: str) -> dict[str, float]:
            table = as_dict(data[section], section)
            return {key: as_float(value, f"{section}.{key}") for key, value in table.items()}

        return cls(
            name=as_str(data["name"], "name"),
            opponent=as_str(data["opponent"], "opponent"),
            provisional=as_bool(data["provisional"], "provisional"),
            our_robot=OurRobot(**numbers("our_robot")),
            opponent_robot=OpponentRobot(**numbers("opponent_robot")),
            contact=ContactRule(**numbers("contact")),
            exposure=ExposureRule(**numbers("exposure")),
            hit=HitRule(**numbers("hit")),
            pin=PinRule(**numbers("pin")),
            stuck=StuckRule(**numbers("stuck")),
            flip=DurationRule(**numbers("flip")),
            disengaged=DurationRule(**numbers("disengaged")),
            sampling=SamplingRule(**numbers("sampling")),
            diagnostics=DiagnosticsRule(**numbers("diagnostics")),
        )

    @property
    def metric_version(self) -> str:
        """The scorer version plus a digest of every profile value, so an edit changes it."""
        digest = hashlib.sha256(json.dumps(asdict(self), sort_keys=True).encode()).hexdigest()
        return f"nav-v{SCORER_VERSION}-{self.name}-{digest[:12]}"


def load_profile(robot: str) -> NavProfile:
    """The scoring profile for *robot*, or FileNotFoundError naming the ones that exist."""
    path = PROFILE_DIR / f"{robot}.toml"
    if not path.is_file():
        known = sorted(p.stem for p in PROFILE_DIR.glob("*.toml"))
        raise FileNotFoundError(f"no nav scoring profile for {robot!r}; profiles: {known}")
    return NavProfile.from_toml(tomllib.loads(path.read_text()))
