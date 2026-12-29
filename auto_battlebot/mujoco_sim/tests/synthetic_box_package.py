"""Writes an invented package with the real one's files, keys and units, and no recorded data."""

from __future__ import annotations

import hashlib
import json
import xml.etree.ElementTree as ET
from collections.abc import Callable
from dataclasses import asdict
from pathlib import Path

import numpy as np
import tomli_w

from auto_battlebot.compat import tomllib
from auto_battlebot.json_types import JsonObject, TomlTable
from auto_battlebot.mujoco_sim.actuator import PlantParams
from auto_battlebot.mujoco_sim.box_package import schema
from auto_battlebot.mujoco_sim.mass_properties import Body, MassProperties
from auto_battlebot.mujoco_sim.mjcf import ROTOR_MASS_KG, CollisionSet, build_mjcf

ROW = {
    "delay_s": 0.005,
    "deadzone_left": 0.04,
    "curve": 0.05,
    "wheel_mu_slide": 1.0,
    "skid_mu": 0.2,
    "rail_mu": 0.4,
    "solref_timeconst": 0.01,
    "wheel_mu_torsion": 0.004,
    "lr_gain_ratio": 0.98,
    "duty_floor": 0.03,
    "resistance_ohm": 0.35,
    "gyro_lag_ms": 15.0,
    "gyro_filter_ms": 6.0,
    "esc_filter_ms": 5.0,
    "neutral_brake_gain": 2.0,
    "reverse_gain": 0.95,
    "deadzone_right": 0.03,
    "negative_slip_loss_left": 0.6,
    "negative_slip_loss_right": 0.2,
    "slip_scale_mps": 0.8,
    "positive_slip_loss_left": 0.1,
    "positive_slip_loss_right": 0.05,
    "overrun_gain": 1.6,
}
FIXED_COLUMN = "solref_timeconst"
PHYSICS_SESSIONS = ["01-00-01", "01-00-02"]
SENSING_TRAIN = ["01-00-01", "01-00-03"]
SENSING_VALIDATION = ["01-00-02", "01-00-04"]
GEAR_RATIO = 20.0
MOTOR_KT = 0.0045
ROTOR_INERTIA = 1e-6
RAIL_CLEAR_M = 2.0
RAIL_HEIGHT_M = 0.08
RAIL_THICKNESS_M = 0.04
ROUND_TRIP_MS = np.array([5.0, 7.0, 6.0, 9.0, 30.0], dtype=np.float32)
PLACEHOLDER = "synthetic fixture, nothing to read\n"
EQUATIONS = dict.fromkeys(schema.A34_EQUATIONS, hashlib.sha256(PLACEHOLDER.encode()).hexdigest())
HULL = """v -0.05 -0.045 -0.015
v -0.05 0.045 -0.015
v -0.05 -0.045 0.02
v -0.05 0.045 0.02
v 0.08 -0.03 -0.015
v 0.08 0.03 -0.015
v 0.08 -0.03 0.005
v 0.08 0.03 0.005
f 1 3 4
f 1 4 2
f 5 6 8
f 5 8 7
f 1 2 6
f 1 6 5
f 3 7 8
f 3 8 4
f 1 5 7
f 1 7 3
f 2 4 8
f 2 8 6
"""


def robot() -> MassProperties:
    def wheel(sign: float) -> Body:
        return Body(0.02, np.array([0.0, sign * 0.07, 0.0]), np.array([5e-6, 9e-6, 5e-6, 0, 0, 0]))

    return MassProperties(
        chassis=Body(0.55, np.array([0.04, 0.0, 0.0]), np.array([9e-4, 7e-4, 14e-4, 0, 0, 0])),
        wheel_left=wheel(1.0),
        wheel_right=wheel(-1.0),
        track_half_width=0.07,
        wheel_radius=0.03,
        tread_width=0.012,
        gear_ratio=GEAR_RATIO,
        motor_kt=MOTOR_KT,
        rotor_inertia=ROTOR_INERTIA,
        tags={},
    )


def plant(row: dict[str, float]) -> PlantParams:
    shared = {k: v for k, v in row.items() if k in PlantParams.__dataclass_fields__}
    return PlantParams().replace(**shared, current_limit_a=30.0)


def _mjcf(row: dict[str, float]) -> str:
    collision = CollisionSet((Path("collision/hull_0.obj"),), np.array([0.09, 0.0, -0.028]), 0.0)
    root = ET.fromstring(build_mjcf(robot(), plant(row), collision))
    world = root.find("worldbody")
    assert world is not None
    half, thick, high = RAIL_CLEAR_M / 2, RAIL_THICKNESS_M / 2, RAIL_HEIGHT_M / 2
    common = {
        "type": "box",
        "contype": "1",
        "conaffinity": "2",
        "priority": "1",
        "condim": "3",
        "friction": f"{row['rail_mu']!r} 0.001 0.0001",
    }
    for axis in "xy":
        for end, sign in (("min", -1), ("max", 1)):
            offset = sign * (half + thick)
            pos = f"{offset} 0 {high}" if axis == "x" else f"0 {offset} {high}"
            size = f"{thick} {half} {high}" if axis == "x" else f"{half} {thick} {high}"
            ET.SubElement(
                world, "geom", {"name": f"rail_{axis}_{end}", "pos": pos, "size": size, **common}
            )
    ET.SubElement(world, "body", {"name": "Opponent", "mocap": "true", "pos": "0 0 -2"})
    return ET.tostring(root, encoding="unicode")


def _note(value: float | bool, units: str, spread: list[list[float]] | None) -> JsonObject:
    note: JsonObject = {"value": value, "units": units, "status": "assumed", "source": "invented"}
    if spread is not None:
        note |= {"status": "fitted", "bounds": [*spread[0]], "draw_p05_p95": [*spread[1]]}
    return note


def _sensing() -> TomlTable:
    def body() -> TomlTable:
        return {
            "speed_bins_mps": [0.0, 0.5],
            "position": {k: [0.01, 0.02] for k in schema.ROBOT_SENSING_KEYS["position"]},
            "heading": {
                "flip_model": "independent",
                "flip_rate": [0.0, 0.1],
                "sigma_rad": [0.1, 0.2],
            },
            "dropout": {
                "robot_distance_bins_m": [0.0, 0.2],
                "wall_distance_bins_m": [0.0],
                "quantiles": [0.0, 0.5, 1.0],
                "measured_s": [[0.1, 0.2, 0.3], [0.2, 0.3, 0.4]],
                "dropped_s": [[0.02, 0.03, 0.05], [0.02, 0.04, 0.06]],
                "borrowed": ["cell 1"],
                "enabled": True,
            },
        }

    components = ("along", "cross", "theta", "v", "omega")
    ekf: TomlTable = {
        "sigma": {c: [0.0, 0.0] for c in components},
        "tau_s": dict.fromkeys(components, 0.1),
    }
    ranges = dict.fromkeys(schema.RANDOMIZATION_KEYS, [1.0, 1.0])
    return {
        "spec_version": 1,
        "venue": "invented",
        "frame_rate_hz": 50.0,
        "latency_s": 0.03,
        "frame_drop_prob": 0.0,
        "randomization": {
            **ranges,
            "frame_rate_hz": [50.0, 50.0],
            "latency_s": [0.03, 0.03],
            "offset_sigma_m": 0.004,
        },
        "robots": {"ours": {**body(), "ekf_error": ekf}, "opponent": body()},
    }


def _measurement() -> dict[str, JsonObject]:
    def role(rho: float) -> JsonObject:
        return {
            "rho": [rho, rho, rho],
            "heading_bias_rad": [0.01, -0.02],
            "adjacent_pairs": 90,
            "accepted": 95,
            "active": 100,
            "covariance": [[1e-3, 0.0, 0.0], [0.0, 1e-3, 0.0], [0.0, 0.0, 1e-2]],
            "visible_frames_and_loss_onsets_by_cell": [[80.0, 2.0], [15.0, 1.0]],
        }

    counts = {"frames": 10, "accepted": 7, "no_field": 2, "large_field_offset": 1}
    return {
        schema.PERSISTENCE_FILE: {"ours": role(0.9), "opponent": role(0.8)},
        schema.REGIMES_FILE: {
            "criterion_m": 0.12,
            "training": {s: dict(counts) for s in SENSING_TRAIN},
            "stress_run_lengths_frames": {"locked": [1, 4, 30], "rejected": [2, 3]},
        },
    }


def _physics(row: dict[str, float]) -> tuple[dict[str, JsonObject], np.ndarray]:
    names = list(row)
    selected = np.array(list(row.values()))
    bounds = np.stack([selected * 0.5, selected * 1.5], axis=1)
    pattern = np.random.default_rng(0).uniform(-0.1, 0.1, (4, len(names)))
    draws = selected * (1.0 + pattern)
    fixed = names.index(FIXED_COLUMN)
    bounds[fixed] = selected[fixed]
    draws[:, fixed] = selected[fixed]
    spread = np.percentile(draws, [5, 95], axis=0)

    def notes(units: dict[str, str], values: dict[str, float | bool]) -> JsonObject:
        out: JsonObject = {}
        for name, unit in units.items():
            fitted = "delay_s" if name == "delay_ms" else name
            scale = 1e3 if name == "delay_ms" else 1.0
            i = names.index(fitted) if fitted in names else None
            rows = None if i is None else [bounds[i] * scale, spread[:, i] * scale]
            out[name] = _note(values[name], unit, rows and [r.tolist() for r in rows])
        return out

    params = asdict(plant(row))
    controller: dict[str, float | bool] = {
        k: row["delay_s"] * 1e3 if k == "delay_ms" else row[k] for k in schema.CONTROLLER_UNITS
    }
    mp = robot()
    mass = mp.total_mass + 2 * ROTOR_MASS_KG
    reflected = GEAR_RATIO**2 * ROTOR_INERTIA
    short = ["delay_s", "rail_mu"]
    index = [names.index(n) for n in short]
    percentiles = [5, 50, 95]
    x, y, z = mp.chassis.fullinertia[:3].tolist()
    files: dict[str, JsonObject] = {
        schema.FIT_FILE: {
            "names": short,
            "centers": selected[index].tolist(),
            "bounds": bounds[index].tolist(),
            "rail_mu": row["rail_mu"],
            "runs": [{"best": params, "loss": 0.5}],
            "full_search": {
                "names": names,
                "bounds": bounds.tolist(),
                "selected": selected.tolist(),
                "p05_p95": spread.tolist(),
            },
            "fit_recordings": PHYSICS_SESSIONS,
            "effective_emf_V_per_wheel_rad_s": GEAR_RATIO * MOTOR_KT,
            "reset_distribution": "invented rows",
            "covariance": np.cov(draws.T).tolist(),
        },
        schema.TIMING_FILE: {
            "drive_delay_s": row["delay_s"],
            "transport": "half the round trip",
            "transport_source": PHYSICS_SESSIONS[0],
            "rtt_ms_percentiles": percentiles,
            "rtt_ms": np.percentile(ROUND_TRIP_MS, percentiles).tolist(),
            "active_samples": len(ROUND_TRIP_MS),
            "training_transport_median_ms": float(np.median(ROUND_TRIP_MS)) / 2,
            "gyro_delay_s": row["gyro_lag_ms"] / 1e3,
            "gyro_filter_s": row["gyro_filter_ms"] / 1e3,
            "esc_filter_s": row["esc_filter_ms"] / 1e3,
            "radio": "invented",
            "controller": "invented",
        },
        schema.SELECTION_FILE: {
            **dict.fromkeys(schema.SELECTION_KEYS, 0),
            "records": PHYSICS_SESSIONS,
            "pool": [0, 1, 2, 3],
        },
        schema.PARAMETERS_FILE: {
            "PlantParams": notes(schema.PLANT_UNITS, params),
            "controller": notes(schema.CONTROLLER_UNITS, controller),
            "unknown": ["everything"],
            "uncertainty": "invented",
            "hardware": {
                "source": "invented",
                "mass_kg": mass,
                "rotor_inertia_kg_m2": ROTOR_INERTIA,
                "gear_ratio": GEAR_RATIO,
                "reflected_per_wheel_kg_m2": reflected,
                "representation": "geared rotors",
            },
            "sensor": {
                "frame_rate_hz": 50,
                "assumed_latency_s": 0.03,
                "assumed_lock_radius_m": 0.12,
                "source": "invented",
                "temporal": "measurement/persistence.json",
                "conditional": "measurement/sensing.toml",
                "regime_counts": "measurement/regimes.json",
            },
        },
        schema.BASELINE_FILE: {
            **schema.CONVENTIONS,
            "calibration_recordings": PHYSICS_SESSIONS,
            "source_sha256": {},
            "asset_sha256": {"collision/hull_0.obj": hashlib.sha256(HULL.encode()).hexdigest()},
            "reference_scene_m": {
                "clear_width": RAIL_CLEAR_M,
                "rail_height": RAIL_HEIGHT_M,
                "rail_thickness_inferred": RAIL_THICKNESS_M,
                "floor_depth": 0.03,
            },
            "mass_table_kg": mass,
            "rotor_mass_deducted_from_chassis_kg": 2 * ROTOR_MASS_KG,
            "reflected_inertia_kg_m2_per_wheel": reflected,
            "PlantParams": params,
            "rail_slide_mu": row["rail_mu"],
            "mocap_bodies": {"Opponent": -2},
            "notes": ["invented"],
            "motor_partition": {
                "fixed_mass_kg": mp.chassis.mass,
                "fixed_com_m": mp.chassis.com.tolist(),
                "fixed_tensor_kg_m2": [[x, 0.0, 0.0], [0.0, y, 0.0], [0.0, 0.0, z]],
                "rotor_axial_kg_m2": ROTOR_INERTIA,
                "ratio": GEAR_RATIO,
                "reflected_kg_m2_per_wheel": reflected,
                "stators": "in the chassis",
            },
            "effective_kt_nm_per_a": MOTOR_KT,
            "controller": controller,
        },
    }
    return files, draws


def reindex(root: Path) -> None:
    """Rewrite sha256.json for the files now under root."""
    index = root / schema.INDEX_FILE
    index.unlink(missing_ok=True)
    files = sorted(p for p in root.rglob("*") if p.is_file())
    hashes = {
        p.relative_to(root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in files
    }
    index.write_text(json.dumps(hashes))


def edit_json(root: Path, name: str, change: Callable[[JsonObject], None]) -> None:
    """Change one JSON file in place and hash it again, so only its content is wrong."""
    doc: JsonObject = json.loads((root / name).read_text())
    change(doc)
    (root / name).write_text(json.dumps(doc))
    reindex(root)


def edit_sensing(root: Path, change: Callable[[TomlTable], None]) -> None:
    path = root / schema.SENSING_FILE
    doc: TomlTable = tomllib.loads(path.read_text())
    change(doc)
    path.write_text(tomli_w.dumps(doc))
    reindex(root)


def write_package(root: Path) -> Path:
    """The whole package under a new directory."""
    row = dict(ROW)
    physics, draws = _physics(row)
    documents: dict[str, JsonObject] = {
        **physics,
        **_measurement(),
        schema.SPLITS_FILE: {
            "measurement": {"train": SENSING_TRAIN, "validation": SENSING_VALIDATION},
            "physics_development": PHYSICS_SESSIONS,
            "physics_independent": [],
            "note": "invented",
        },
        schema.INTERFACES_FILE: {"auto_battlebot/mujoco_sim/actuator.py": "0" * 64},
        schema.VERSIONS_FILE: {"mujoco": "0.0.0"},
    }
    texts = {name: json.dumps(doc) for name, doc in documents.items()}
    texts |= dict.fromkeys((*schema.UNREAD_FILES, *schema.A34_EQUATIONS), PLACEHOLDER)
    texts[schema.SENSING_FILE] = tomli_w.dumps(_sensing())
    texts[schema.MODEL_FILE] = _mjcf(row)
    texts[f"{schema.COLLISION_DIR}hull_0.obj"] = HULL
    for name, text in texts.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    np.savez(
        root / schema.DRAWS_FILE,
        all_draws=draws,
        selected=np.array(list(row.values())),
        names=np.array(list(row)),
    )
    np.savez(root / schema.LINK_FILE, round_trip_ms=ROUND_TRIP_MS)
    reindex(root)
    return root
