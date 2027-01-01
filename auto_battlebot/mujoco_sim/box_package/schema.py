"""File names, table keys and units the importer accepts."""

from __future__ import annotations

DATA = "handoff/corpus"
MODEL_FILE = f"{DATA}/physics/test_box.xml"
FIT_FILE = f"{DATA}/physics/fit.json"
DRAWS_FILE = f"{DATA}/physics/identification.npz"
LINK_FILE = f"{DATA}/physics/link.npz"
TIMING_FILE = f"{DATA}/physics/timing.json"
BASELINE_FILE = f"{DATA}/physics/baseline.json"
SELECTION_FILE = f"{DATA}/physics/selection.json"
SENSING_FILE = f"{DATA}/measurement/sensing.toml"
PERSISTENCE_FILE = f"{DATA}/measurement/persistence.json"
REGIMES_FILE = f"{DATA}/measurement/regimes.json"
PARAMETERS_FILE = f"{DATA}/parameters.json"
SPLITS_FILE = f"{DATA}/splits.json"
INTERFACES_FILE = f"{DATA}/interfaces.json"
VERSIONS_FILE = "versions.json"
INDEX_FILE = "sha256.json"
COLLISION_DIR = f"{DATA}/physics/collision/"
READ_FILES = (
    MODEL_FILE,
    FIT_FILE,
    DRAWS_FILE,
    LINK_FILE,
    TIMING_FILE,
    BASELINE_FILE,
    SELECTION_FILE,
    SENSING_FILE,
    PERSISTENCE_FILE,
    REGIMES_FILE,
    PARAMETERS_FILE,
    SPLITS_FILE,
    INTERFACES_FILE,
    VERSIONS_FILE,
)
UNREAD_FILES = (
    "README.md",
    "scripts/drivetrain.py",
    "scripts/physics_env.py",
    f"{DATA}/measurement/checkpoints.json",
    f"{DATA}/measurement/comparison.json",
    f"{DATA}/measurement/stress_check.json",
)
A34_EQUATIONS = {
    "scripts/feedback_drive.py": "e6f00384f8b6a7d62e013fbedc213dcc24b9175d77e091ca50e796b0c0040700",
    "scripts/reverse_drive.py": "44b457d863def5f00159d4d0bc38fabaa5af6a8c33936dfd4794a6464eee0bbc",
    "scripts/temporal_sensing.py": (
        "94fba1ccefb2406b855e64e3e15b1693137feb6f9f6daa8fe6b4917d00c2b189"
    ),
    "scripts/train.py": "4a9e8b22ebe964d0f5186655e988c7838f057ea75446662c229e0c2fe11436ab",
}

PLANT_UNITS = {
    "delay_s": "s",
    "deadzone_left": "1",
    "deadzone_right": "1",
    "curve": "1",
    "resistance_ohm": "ohm",
    "efficiency": "1",
    "lr_gain_ratio": "1",
    "joint_frictionloss": "N m",
    "joint_damping": "N m s/rad",
    "wheel_mu_slide": "1",
    "wheel_mu_torsion": "m",
    "wheel_mu_roll": "m",
    "skid_mu": "1",
    "solref_timeconst": "s",
    "solimp_dmax": "1",
    "armature_scale": "1",
    "brake_on_zero": "bool",
    "current_limit_a": "A",
}
CONTROLLER_UNITS = {
    "delay_ms": "ms",
    "deadzone_left": "1",
    "deadzone_right": "1",
    "curve": "1",
    "wheel_mu_slide": "1",
    "skid_mu": "1",
    "rail_mu": "1",
    "wheel_mu_torsion": "m",
    "lr_gain_ratio": "1",
    "duty_floor": "1",
    "resistance_ohm": "ohm",
    "gyro_lag_ms": "ms",
    "gyro_filter_ms": "ms",
    "esc_filter_ms": "ms",
    "neutral_brake_gain": "1",
    "reverse_gain": "1",
    "negative_slip_loss_left": "1",
    "negative_slip_loss_right": "1",
    "slip_scale_mps": "m/s",
    "positive_slip_loss_left": "1",
    "positive_slip_loss_right": "1",
    "overrun_gain": "1",
}
SENSING_KEYS = (
    "spec_version",
    "venue",
    "frame_rate_hz",
    "latency_s",
    "frame_drop_prob",
    "randomization",
    "robots",
)
RANDOMIZATION_KEYS = (
    "frame_rate_hz",
    "latency_s",
    "frame_drop_scale",
    "error_scale",
    "offset_sigma_m",
    "flip_scale",
    "dropout_stretch",
    "ekf_sigma_scale",
    "ekf_tau_scale",
)
ROBOT_SENSING_KEYS = {
    "position": (
        "sigma_along_m",
        "sigma_cross_m",
        "bias_along_m",
        "bias_along_reverse_m",
        "bias_cross_m",
    ),
    "heading": ("flip_model", "flip_rate", "sigma_rad"),
    "dropout": (
        "robot_distance_bins_m",
        "wall_distance_bins_m",
        "quantiles",
        "measured_s",
        "dropped_s",
        "borrowed",
        "enabled",
    ),
}
EKF_KEYS = ("sigma", "tau_s")
FIT_KEYS = (
    "names",
    "centers",
    "bounds",
    "rail_mu",
    "runs",
    "full_search",
    "fit_recordings",
    "effective_emf_V_per_wheel_rad_s",
    "reset_distribution",
    "covariance",
)
PARAMETER_KEYS = ("PlantParams", "controller", "unknown", "uncertainty", "hardware", "sensor")
HARDWARE_KEYS = (
    "source",
    "mass_kg",
    "rotor_inertia_kg_m2",
    "gear_ratio",
    "reflected_per_wheel_kg_m2",
    "representation",
)
SENSOR_KEYS = (
    "frame_rate_hz",
    "assumed_latency_s",
    "assumed_lock_radius_m",
    "source",
    "temporal",
    "conditional",
    "regime_counts",
)
TIMING_KEYS = (
    "drive_delay_s",
    "transport",
    "transport_source",
    "rtt_ms_percentiles",
    "rtt_ms",
    "active_samples",
    "training_transport_median_ms",
    "gyro_delay_s",
    "gyro_filter_s",
    "esc_filter_s",
    "radio",
    "controller",
)
SELECTION_KEYS = (
    "objective",
    "previous",
    "selected",
    "records",
    "historical_ids",
    "launch_ms",
    "trials_per_launch",
    "metrics",
    "candidates",
    "pool",
)
CONVENTIONS: dict[str, str | int] = {
    "schema_version": 1,
    "robot": "mr_stabs_mk2",
    "status": "corpus",
    "frame": "floor center, SI, Z up, chassis +x forward +y left",
    "control": "motor_left and motor_right in V at the actuator, after command shaping",
    "fitted_distributions": "fit.json",
    "command_path": "feedback_drive.command_path",
    "traction_path": "reverse_drive.apply",
}
BASELINE_KEYS = (
    *CONVENTIONS,
    "calibration_recordings",
    "source_sha256",
    "asset_sha256",
    "reference_scene_m",
    "mass_table_kg",
    "rotor_mass_deducted_from_chassis_kg",
    "reflected_inertia_kg_m2_per_wheel",
    "PlantParams",
    "rail_slide_mu",
    "mocap_bodies",
    "notes",
    "motor_partition",
    "effective_kt_nm_per_a",
    "controller",
)
SCENE_KEYS = ("clear_width", "rail_height", "rail_thickness_inferred", "floor_depth")
PARTITION_KEYS = (
    "fixed_mass_kg",
    "fixed_com_m",
    "fixed_tensor_kg_m2",
    "rotor_axial_kg_m2",
    "ratio",
    "reflected_kg_m2_per_wheel",
    "stators",
)
