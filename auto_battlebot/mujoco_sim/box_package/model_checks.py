"""Compares the package's compiled MJCF with the parameters it ships beside it."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path, PurePosixPath

import mujoco
import numpy as np

from auto_battlebot.json_types import ParsedTable, as_dict, as_float
from auto_battlebot.mujoco_sim.box_package.package import BoxPackage
from auto_battlebot.mujoco_sim.box_package.schema import DATA, MODEL_FILE, SCENE_KEYS
from auto_battlebot.mujoco_sim.box_package.tables import (
    exact_table,
    finite_array,
    require,
    require_close,
    require_keys,
)
from auto_battlebot.mujoco_sim.mjcf import (
    FIT_TIMESTEP_S,
    GEAR_EQUALITIES,
    ROTOR_BODIES,
    wheel_friction,
)
from auto_battlebot.mujoco_sim.rollout import ModelIndex

MODEL_RTOL = 1e-6
ROUNDED_KT_RTOL = 1e-5


def _check_mesh_paths(root: Path) -> None:
    tree = ET.parse(root / MODEL_FILE)
    compiler = [e for e in tree.iter("compiler") for k in ("meshdir", "assetdir") if k in e.attrib]
    require(not compiler, f"{MODEL_FILE}: compiler redirects asset paths")
    for element in tree.iter():
        name = element.get("file")
        if name is None:
            continue
        inside = PurePosixPath(name).parts[:1] == ("collision",) and ".." not in name
        known = inside and (root / DATA / "physics" / name).is_file()
        require(known, f"{MODEL_FILE}: {name} is outside the package")


def _check_scene(model: mujoco.MjModel, baseline: ParsedTable) -> None:
    scene = exact_table(baseline["reference_scene_m"], SCENE_KEYS, "reference_scene_m")
    partition = as_dict(baseline["motor_partition"], "motor_partition")
    chassis = model.body("chassis")
    rail = model.geom("rail_x_max")
    for label, found, key in (
        ("width", 2.0 * (rail.pos[0] - rail.size[0]), "clear_width"),
        ("rail height", rail.pos[2] + rail.size[2], "rail_height"),
        ("rail thickness", 2.0 * rail.size[0], "rail_thickness_inferred"),
    ):
        require_close(found, as_float(scene[key], key), f"model {label}", rtol=MODEL_RTOL)
    rotor_mass = sum(float(model.body(n).mass[0]) for n in ROTOR_BODIES)
    deducted = as_float(baseline["rotor_mass_deducted_from_chassis_kg"], "rotor mass")
    require_close(rotor_mass, deducted, "model rotor mass", rtol=MODEL_RTOL)
    fixed = as_float(partition["fixed_mass_kg"], "fixed_mass_kg")
    require_close(chassis.mass[0], fixed, "model chassis mass", rtol=MODEL_RTOL)
    com = finite_array(partition["fixed_com_m"], "fixed_com_m", 3)
    require_close(chassis.ipos, com, "model chassis com", rtol=MODEL_RTOL)
    tensor = finite_array(partition["fixed_tensor_kg_m2"], "fixed_tensor_kg_m2", 3, 3)
    principal = np.sort(np.linalg.eigvalsh(tensor))
    require_close(np.sort(chassis.inertia), principal, "model chassis inertia", rtol=MODEL_RTOL)
    mocap = {model.body(i).name for i in range(model.nbody) if model.body_mocapid[i] >= 0}
    require_keys(mocap, as_dict(baseline["mocap_bodies"], "mocap_bodies"), "model mocap bodies")


def _check_dynamics(model: mujoco.MjModel, package: BoxPackage) -> None:
    plant, drive = package.plant, package.drivetrain
    index = ModelIndex.of(model)
    geoms = [model.geom(i).name for i in range(model.ngeom)]
    rails = [i for i, n in enumerate(geoms) if n.startswith("rail_")]
    motors = [model.actuator(n).id for n in ("motor_left", "motor_right")]
    gears = [model.equality(n).id for n in GEAR_EQUALITIES]
    skids = index.skid_geoms
    ones = np.ones(2)
    require(len(index.wheel_geoms) == 2 and len(rails) == 4, "model: expected 2 treads, 4 rails")
    force = drive.motor.force_limit(plant) * np.array([[-1.0, 1.0], [-1.0, 1.0]])
    limits = model.actuator_forcerange[motors]
    require_close(limits, force, "model force limit", rtol=ROUNDED_KT_RTOL)
    for label, found, expected in (
        ("timestep", model.opt.timestep, FIT_TIMESTEP_S),
        ("mass", model.body_subtreemass[model.body("chassis").id], drive.mass_kg),
        ("gear ratio", model.eq_data[gears, 1], drive.gear_ratio * ones),
        ("motor gain", model.actuator_gainprm[motors, 0], drive.motor.gain(plant) * ones),
        ("motor bias", model.actuator_biasprm[motors, 2], drive.motor.bias(plant) * ones),
        ("rail grip", model.geom_friction[rails, 0], np.full(4, package.settings.rail_mu)),
        ("tread grip", model.geom_friction[index.wheel_geoms], [wheel_friction(plant)] * 2),
        ("skid grip", model.geom_friction[skids, 0], np.full(len(skids), plant.skid_mu)),
        ("contact time", model.geom_solref[index.wheel_geoms, 0], plant.solref_timeconst * ones),
        ("contact dmax", model.geom_solimp[index.wheel_geoms, 1], plant.solimp_dmax * ones),
        ("wheel damping", model.dof_damping[index.wheel_dofs], plant.joint_damping * ones),
        ("wheel drag", model.dof_frictionloss[index.wheel_dofs], plant.joint_frictionloss * ones),
        (
            "rotor inertia",
            [max(model.body(n).inertia) for n in ROTOR_BODIES],
            drive.rotor_inertia_kg_m2 * plant.armature_scale * ones,
        ),
    ):
        require_close(np.asarray(found), np.asarray(expected), f"model {label}", rtol=MODEL_RTOL)


def check_model(package: BoxPackage, baseline: ParsedTable) -> None:
    """Compile the MJCF and compare its bodies, contacts and motors with the package tables."""
    _check_mesh_paths(package.root)
    model = package.build_model()
    _check_scene(model, baseline)
    _check_dynamics(model, package)
