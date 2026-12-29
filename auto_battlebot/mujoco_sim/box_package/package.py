"""The imported package as typed values in SI units."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field, fields
from enum import Enum
from pathlib import Path

import mujoco
import numpy as np

from auto_battlebot.mujoco_sim.actuator import MotorConstants, PlantParams
from auto_battlebot.mujoco_sim.box_package.schema import MODEL_FILE
from auto_battlebot.mujoco_sim.box_package.tables import PackageError, sha256
from auto_battlebot.paths import REPO_ROOT
from auto_battlebot.perception.sensing_model import SensingModelFile

MS_TO_S = 1e-3


def _to_si(name: str, value: float) -> tuple[str, float]:
    return (f"{name[:-3]}_s", value * MS_TO_S) if name.endswith("_ms") else (name, value)


class Evidence(Enum):
    """How the package's author arrived at a value."""

    FITTED = "fitted"
    FIXED = "fixed from prior calibration"
    ASSUMED = "assumed"


@dataclass(frozen=True)
class ParameterNote:
    """Provenance of one parameter, in the package's own units."""

    units: str
    evidence: Evidence
    source: str
    bounds: tuple[float, float] | None
    draw_p05_p95: tuple[float, float] | None


@dataclass(frozen=True)
class DriveSettings:
    """One jointly fitted row of motor, gyro and grip settings, in SI units."""

    delay_s: float
    deadzone_left: float
    deadzone_right: float
    curve: float
    wheel_mu_slide: float
    skid_mu: float
    rail_mu: float
    solref_timeconst: float
    wheel_mu_torsion: float
    lr_gain_ratio: float
    duty_floor: float
    resistance_ohm: float
    gyro_lag_s: float
    gyro_filter_s: float
    esc_filter_s: float
    neutral_brake_gain: float
    reverse_gain: float
    negative_slip_loss_left: float
    negative_slip_loss_right: float
    slip_scale_mps: float
    positive_slip_loss_left: float
    positive_slip_loss_right: float
    overrun_gain: float

    def __post_init__(self) -> None:
        signed = {"curve"}
        may_be_zero = {"delay_s", "gyro_lag_s"}
        fraction = {"deadzone_left", "deadzone_right", "duty_floor"} | {
            f.name for f in fields(self) if "slip_loss" in f.name
        }
        for f in fields(self):
            value = getattr(self, f.name)
            low_ok = f.name in signed or value > 0.0 or (f.name in may_be_zero and value == 0.0)
            if f.name in fraction:
                low_ok = 0.0 <= value <= 1.0
            if not math.isfinite(value) or not low_ok:
                raise PackageError(f"{f.name}: {value} is out of its physical range")

    @classmethod
    def from_row(cls, names: Sequence[str], row: Sequence[float]) -> DriveSettings:
        """A package row, with every `_ms` column converted to seconds."""
        si = [_to_si(name, value) for name, value in zip(names, row, strict=True)]
        return cls(**dict(si))


ROW_NAMES = tuple(
    f"{f.name[:-2]}_ms" if f.name in ("gyro_lag_s", "gyro_filter_s", "esc_filter_s") else f.name
    for f in fields(DriveSettings)
)


@dataclass(frozen=True)
class Drivetrain:
    """Constants the package holds fixed across draws."""

    mass_kg: float
    rotor_inertia_kg_m2: float
    gear_ratio: float
    reflected_inertia_kg_m2: float
    effective_emf_v_per_wheel_rad_s: float

    @property
    def reflected_from_rotor(self) -> float:
        return self.gear_ratio**2 * self.rotor_inertia_kg_m2

    @property
    def motor(self) -> MotorConstants:
        return MotorConstants(
            gear_ratio=self.gear_ratio,
            kt_nm_per_a=self.effective_emf_v_per_wheel_rad_s / self.gear_ratio,
        )


@dataclass(frozen=True)
class RadioLink:
    """Radio round trips in capture order; one way is taken as half of each."""

    round_trip_s: np.ndarray

    @property
    def one_way_s(self) -> np.ndarray:
        return np.asarray(self.round_trip_s / 2.0)


@dataclass(frozen=True)
class TemporalErrors:
    """Frame-to-frame error persistence of one robot role; components are along, cross, heading."""

    rho: np.ndarray
    heading_bias_rad: np.ndarray
    covariance: np.ndarray
    adjacent_pairs: int
    accepted: int
    active: int
    visible_frames_and_loss_onsets_by_cell: np.ndarray


@dataclass(frozen=True)
class FieldLockCounts:
    """How often one recording's field detection locked."""

    frames: int
    accepted: int
    no_field: int
    large_field_offset: int


@dataclass(frozen=True)
class FieldRegimes:
    """Field-lock statistics for the optional shared-loss stress mode."""

    lock_radius_m: float
    counts: dict[str, FieldLockCounts]
    locked_run_frames: np.ndarray
    rejected_run_frames: np.ndarray


@dataclass(frozen=True)
class SensingFit:
    model: SensingModelFile
    temporal: dict[str, TemporalErrors]
    regimes: FieldRegimes


@dataclass(frozen=True)
class Splits:
    """Which session times shaped which fit."""

    sensing_train: frozenset[str]
    sensing_validation: frozenset[str]
    physics_development: frozenset[str]
    physics_independent: frozenset[str]
    note: str

    @property
    def sessions(self) -> frozenset[str]:
        return (
            self.sensing_train
            | self.sensing_validation
            | self.physics_development
            | self.physics_independent
        )


@dataclass(frozen=True)
class SourceDrift:
    """A repo file whose content differs from the one the package was built against."""

    path: str
    packaged_sha256: str
    current_sha256: str | None


@dataclass(frozen=True)
class BoxPackage:
    """Everything the package holds, typed and in SI units."""

    root: Path
    plant: PlantParams
    settings: DriveSettings
    draws: tuple[DriveSettings, ...]
    drivetrain: Drivetrain
    radio: RadioLink
    sensing: SensingFit
    splits: Splits
    plant_notes: dict[str, ParameterNote]
    controller_notes: dict[str, ParameterNote]
    unknown: tuple[str, ...]
    remarks: dict[str, str]
    source_sha256: dict[str, str]
    tested_versions: dict[str, str]
    unread_files: tuple[Path, ...] = field(default=())

    def build_model(self) -> mujoco.MjModel:
        """A fresh compile of the package's own MJCF."""
        return mujoco.MjModel.from_xml_path(str(self.root / MODEL_FILE))

    def source_drift(self, repo_root: Path = REPO_ROOT) -> tuple[SourceDrift, ...]:
        out = []
        for name, packaged in sorted(self.source_sha256.items()):
            path = repo_root / name
            current = sha256(path) if path.is_file() else None
            if current != packaged:
                out.append(SourceDrift(name, packaged, current))
        return tuple(out)
