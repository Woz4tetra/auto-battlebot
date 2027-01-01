"""Loads an extracted test-box package and checks its files against each other."""

from __future__ import annotations

import argparse
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, fields
from pathlib import Path
from zipfile import BadZipFile

import numpy as np

from auto_battlebot.compat import tomllib
from auto_battlebot.json_types import (
    ParsedTable,
    ParsedValue,
    as_bool,
    as_dict,
    as_float,
    as_int,
    as_list,
    as_str,
)
from auto_battlebot.mujoco_sim.actuator import PlantParams
from auto_battlebot.mujoco_sim.box_package.model_checks import MODEL_RTOL, check_model
from auto_battlebot.mujoco_sim.box_package.package import (
    MS_TO_S,
    ROW_NAMES,
    BoxPackage,
    DriveSettings,
    Drivetrain,
    Evidence,
    FieldLockCounts,
    FieldRegimes,
    ParameterNote,
    RadioLink,
    SensingFit,
    Splits,
    TemporalErrors,
)
from auto_battlebot.mujoco_sim.box_package.schema import (
    A34_EQUATIONS,
    BASELINE_FILE,
    BASELINE_KEYS,
    COLLISION_DIR,
    CONTROLLER_UNITS,
    CONVENTIONS,
    DATA,
    DRAWS_FILE,
    EKF_KEYS,
    FIT_FILE,
    FIT_KEYS,
    HARDWARE_KEYS,
    INDEX_FILE,
    INTERFACES_FILE,
    LINK_FILE,
    MODEL_FILE,
    PARAMETER_KEYS,
    PARAMETERS_FILE,
    PARTITION_KEYS,
    PERSISTENCE_FILE,
    PLANT_UNITS,
    RANDOMIZATION_KEYS,
    READ_FILES,
    REGIMES_FILE,
    ROBOT_SENSING_KEYS,
    SELECTION_FILE,
    SELECTION_KEYS,
    SENSING_FILE,
    SENSING_KEYS,
    SENSOR_KEYS,
    SPLITS_FILE,
    TIMING_FILE,
    TIMING_KEYS,
    UNREAD_FILES,
    VERSIONS_FILE,
)
from auto_battlebot.mujoco_sim.box_package.tables import (
    PackageError,
    exact_table,
    finite_array,
    read_json,
    read_npz,
    require,
    require_close,
    require_keys,
    session_set,
    session_time,
    sha256,
    string_map,
    strings,
)
from auto_battlebot.mujoco_sim.closed_loop import load_fit_params
from auto_battlebot.perception.sensing_model import EKF_COMPONENTS, SensingModelFile


def _check_files(root: Path, equations: Mapping[str, str]) -> None:
    index = string_map(read_json(root, INDEX_FILE), INDEX_FILE)
    present = {p.relative_to(root).as_posix() for p in root.rglob("*") if not p.is_dir()}
    require_keys(present - {INDEX_FILE}, index, "files against sha256.json")
    meshes = {n for n in index if n.startswith(COLLISION_DIR) and n.endswith(".obj")}
    require_keys(
        set(index) - meshes, {*READ_FILES, *UNREAD_FILES, *equations}, "files this importer knows"
    )
    for name, expected in index.items():
        require(sha256(root / name) == expected, f"{name}: hash differs from sha256.json")
    for name, expected in equations.items():
        require(index[name] == expected, f"{name}: not the equations this importer implements")


def _read_splits(root: Path) -> Splits:
    doc = exact_table(
        read_json(root, SPLITS_FILE),
        ("measurement", "physics_development", "physics_independent", "note"),
        SPLITS_FILE,
    )
    measurement = exact_table(doc["measurement"], ("train", "validation"), "splits.measurement")
    splits = Splits(
        sensing_train=session_set(measurement["train"], "splits.measurement.train"),
        sensing_validation=session_set(measurement["validation"], "splits.measurement.validation"),
        physics_development=session_set(doc["physics_development"], "splits.physics_development"),
        physics_independent=session_set(doc["physics_independent"], "splits.physics_independent"),
        note=as_str(doc["note"], "splits.note"),
    )
    require(
        not splits.sensing_train & splits.sensing_validation
        and not splits.physics_development & splits.physics_independent,
        "splits.json lists a session as both fitted and held out",
    )
    return splits


def _check_inputs(
    used: Iterable[str], allowed: frozenset[str], held_out: frozenset[str], where: str
) -> None:
    sessions = frozenset(session_time(s) for s in used)
    leaked = sorted(sessions & held_out)
    require(not leaked, f"{where}: used held-out {leaked}")
    unlisted = sorted(sessions - allowed)
    require(not unlisted, f"{where}: used {unlisted}, absent from splits.json")


def _pair(value: ParsedValue, where: str) -> tuple[float, float]:
    low, high = finite_array(value, where, 2)
    require(low <= high, f"{where}: low exceeds high")
    return float(low), float(high)


def _read_note(table: ParsedTable, units: str, where: str) -> ParameterNote:
    optional = [k for k in ("bounds", "draw_p05_p95") if k in table]
    require_keys(table, ("value", "units", "status", "source", *optional), where)
    found = as_str(table["units"], f"{where}.units")
    require(found == units, f"{where}: units {found!r}, expected {units!r}")
    status = as_str(table["status"], f"{where}.status")
    require(status in {e.value for e in Evidence}, f"{where}: unknown status {status!r}")
    return ParameterNote(
        units=units,
        evidence=Evidence(status),
        source=as_str(table["source"], f"{where}.source"),
        bounds=_pair(table["bounds"], f"{where}.bounds") if "bounds" in table else None,
        draw_p05_p95=(
            _pair(table["draw_p05_p95"], f"{where}.draw_p05_p95")
            if "draw_p05_p95" in table
            else None
        ),
    )


def _read_notes(
    value: ParsedValue, units: Mapping[str, str], where: str
) -> tuple[dict[str, ParameterNote], dict[str, float | bool]]:
    table = exact_table(value, units, where)
    notes: dict[str, ParameterNote] = {}
    values: dict[str, float | bool] = {}
    for name, unit in units.items():
        entry = as_dict(table[name], f"{where}.{name}")
        notes[name] = _read_note(entry, unit, f"{where}.{name}")
        raw = entry["value"]
        values[name] = as_bool(raw, name) if unit == "bool" else as_float(raw, name)
    return notes, values


@dataclass(frozen=True)
class _RowFit:
    names: tuple[str, ...]
    selected: np.ndarray
    bounds: np.ndarray
    percentiles: np.ndarray
    draws: np.ndarray

    def column(self, name: str) -> int:
        return self.names.index(name)


def _read_rows(root: Path, fit: ParsedTable) -> _RowFit:
    search = exact_table(
        fit["full_search"], ("names", "bounds", "selected", "p05_p95"), "full_search"
    )
    names = strings(search["names"], "full_search.names")
    require_keys(names, ROW_NAMES, "full_search.names")
    n = len(names)
    require(n == len(ROW_NAMES), "full_search.names repeats a column")
    npz = read_npz(root, DRAWS_FILE, ("all_draws", "selected", "names"))
    require(tuple(npz["names"].tolist()) == names, f"{DRAWS_FILE}: column order differs")
    rows = _RowFit(
        names=names,
        selected=finite_array(search["selected"], "full_search.selected", n),
        bounds=finite_array(search["bounds"], "full_search.bounds", n, 2),
        percentiles=finite_array(search["p05_p95"], "full_search.p05_p95", 2, n),
        draws=np.asarray(npz["all_draws"], dtype=float),
    )
    require_close(rows.selected, npz["selected"], "selected row")
    require(rows.draws.ndim == 2 and rows.draws.shape[1] == n, f"{DRAWS_FILE}: all_draws shape")
    require(len(rows.draws) >= 2, f"{DRAWS_FILE}: fewer than two draws")
    for label, block in (("selected", rows.selected[None]), ("all_draws", rows.draws)):
        inside = np.all((block >= rows.bounds[:, 0]) & (block <= rows.bounds[:, 1]), axis=0)
        outside = [name for name, ok in zip(names, inside) if not ok]
        require(not outside, f"{label}: outside the fitted bounds in {outside}")
    require_close(rows.percentiles, np.percentile(rows.draws, [5, 95], axis=0), "draw percentiles")
    require_close(
        finite_array(fit["covariance"], "fit.covariance", n, n),
        np.cov(rows.draws.T),
        "draw covariance",
    )
    return rows


def _check_short_vector(fit: ParsedTable, rows: _RowFit) -> None:
    names = strings(fit["names"], "fit.names")
    require(set(names) <= set(rows.names), "fit.names: column absent from full_search")
    index = [rows.column(n) for n in names]
    require_close(
        finite_array(fit["centers"], "fit.centers", len(names)), rows.selected[index], "fit.centers"
    )
    require_close(
        finite_array(fit["bounds"], "fit.bounds", len(names), 2), rows.bounds[index], "fit.bounds"
    )
    require_close(
        as_float(fit["rail_mu"], "rail_mu"), rows.selected[rows.column("rail_mu")], "rail_mu"
    )


def _check_notes_against_rows(
    notes: Mapping[str, ParameterNote], values: Mapping[str, float | bool], rows: _RowFit
) -> None:
    for name, note in notes.items():
        fitted = "delay_s" if name == "delay_ms" else name
        if fitted not in rows.names:
            require(note.evidence is Evidence.ASSUMED, f"{name}: {note.evidence.value}, no column")
            continue
        column = rows.column(fitted)
        scale = 1.0 / MS_TO_S if name == "delay_ms" else 1.0
        require_close(float(values[name]), rows.selected[column] * scale, name)
        require(
            note.bounds is not None and note.draw_p05_p95 is not None,
            f"{name}: fitted value without bounds and draws",
        )
        require_close(np.array(note.bounds), rows.bounds[column] * scale, f"{name}.bounds")
        spread = rows.percentiles[:, column] * scale
        require_close(np.array(note.draw_p05_p95), spread, f"{name}.draw_p05_p95")


def _read_plant(root: Path, fit: ParsedTable, values: Mapping[str, float | bool]) -> PlantParams:
    runs = as_list(fit["runs"], "fit.runs")
    require(len(runs) == 1, f"{FIT_FILE}: {len(runs)} runs, expected the selected one")
    best = as_dict(exact_table(runs[0], ("best", "loss"), "fit.runs[0]")["best"], "best")
    require_keys(best, (f.name for f in fields(PlantParams)), "fit.runs[0].best")
    plant = load_fit_params(root / FIT_FILE)
    for name, value in values.items():
        require_close(float(getattr(plant, name)), float(value), f"PlantParams.{name}")
    return plant


def _read_drivetrain(hardware: ParsedTable, fit: ParsedTable, baseline: ParsedTable) -> Drivetrain:
    out = Drivetrain(
        mass_kg=as_float(hardware["mass_kg"], "mass_kg"),
        rotor_inertia_kg_m2=as_float(hardware["rotor_inertia_kg_m2"], "rotor_inertia_kg_m2"),
        gear_ratio=as_float(hardware["gear_ratio"], "gear_ratio"),
        reflected_inertia_kg_m2=as_float(hardware["reflected_per_wheel_kg_m2"], "reflected"),
        effective_emf_v_per_wheel_rad_s=as_float(
            fit["effective_emf_V_per_wheel_rad_s"], "effective_emf"
        ),
    )
    partition = exact_table(baseline["motor_partition"], PARTITION_KEYS, "motor_partition")
    for label, table, key, value in (
        ("hardware", hardware, "reflected_per_wheel_kg_m2", out.reflected_from_rotor),
        ("baseline", baseline, "reflected_inertia_kg_m2_per_wheel", out.reflected_from_rotor),
        ("motor_partition", partition, "reflected_kg_m2_per_wheel", out.reflected_from_rotor),
        ("motor_partition", partition, "rotor_axial_kg_m2", out.rotor_inertia_kg_m2),
        ("motor_partition", partition, "ratio", out.gear_ratio),
        ("baseline", baseline, "effective_kt_nm_per_a", out.motor.kt_nm_per_a),
    ):
        require_close(as_float(table[key], key), value, f"{label}.{key}")
    table_mass = as_float(baseline["mass_table_kg"], "mass_table_kg")
    require_close(table_mass, out.mass_kg, "baseline.mass_table_kg", rtol=MODEL_RTOL)
    return out


def _read_radio(root: Path, timing: ParsedTable, settings: DriveSettings) -> RadioLink:
    for key, value in (
        ("drive_delay_s", settings.delay_s),
        ("gyro_delay_s", settings.gyro_lag_s),
        ("gyro_filter_s", settings.gyro_filter_s),
        ("esc_filter_s", settings.esc_filter_s),
    ):
        require_close(as_float(timing[key], key), value, f"timing.{key}")
    trips = read_npz(root, LINK_FILE, ("round_trip_ms",))["round_trip_ms"].astype(float)
    require(
        trips.ndim == 1 and trips.size > 0 and bool(np.all(np.isfinite(trips) & (trips > 0.0))),
        f"{LINK_FILE}: round trips must be positive and finite",
    )
    require(as_int(timing["active_samples"]) == trips.size, "timing.active_samples: wrong count")
    levels = finite_array(timing["rtt_ms_percentiles"], "rtt_ms_percentiles", None)
    listed = finite_array(timing["rtt_ms"], "rtt_ms", len(levels))
    require_close(np.percentile(trips, levels), listed, "round-trip percentiles", rtol=1e-4)
    require_close(
        as_float(timing["training_transport_median_ms"], "training_transport_median_ms"),
        float(np.median(trips)) / 2.0,
        "one-way median",
        rtol=1e-4,
    )
    return RadioLink(round_trip_s=trips * MS_TO_S)


def _read_sensing_model(root: Path) -> SensingModelFile:
    doc = exact_table(
        tomllib.loads((root / SENSING_FILE).read_text()), SENSING_KEYS, "sensing.toml"
    )
    exact_table(doc["randomization"], RANDOMIZATION_KEYS, "sensing.randomization")
    for role, body in as_dict(doc["robots"], "sensing.robots").items():
        table = as_dict(body, f"sensing.{role}")
        ekf = ("ekf_error",) if "ekf_error" in table else ()
        require_keys(table, ("speed_bins_mps", *ROBOT_SENSING_KEYS, *ekf), f"sensing.{role}")
        for section, keys in ROBOT_SENSING_KEYS.items():
            exact_table(table[section], keys, f"sensing.{role}.{section}")
        for name in ekf:
            errors = exact_table(table[name], EKF_KEYS, f"sensing.{role}.{name}")
            for section in EKF_KEYS:
                exact_table(errors[section], EKF_COMPONENTS, f"sensing.{role}.{name}.{section}")
    return SensingModelFile.from_dict(doc, SENSING_FILE)


def _read_temporal(root: Path, model: SensingModelFile) -> dict[str, TemporalErrors]:
    doc = exact_table(read_json(root, PERSISTENCE_FILE), model.robots, PERSISTENCE_FILE)
    out = {}
    for role, spec in model.robots.items():
        table = exact_table(
            doc[role], (f.name for f in fields(TemporalErrors)), f"persistence.{role}"
        )
        rho = finite_array(table["rho"], f"persistence.{role}.rho", 3)
        require(bool(np.all((rho >= 0.0) & (rho < 1.0))), f"persistence.{role}.rho: not in [0, 1)")
        out[role] = TemporalErrors(
            rho=rho,
            heading_bias_rad=finite_array(
                table["heading_bias_rad"], "heading_bias_rad", spec.speed_bins_mps.size
            ),
            covariance=finite_array(table["covariance"], "covariance", 3, 3),
            adjacent_pairs=as_int(table["adjacent_pairs"], "adjacent_pairs"),
            accepted=as_int(table["accepted"], "accepted"),
            active=as_int(table["active"], "active"),
            visible_frames_and_loss_onsets_by_cell=finite_array(
                table["visible_frames_and_loss_onsets_by_cell"],
                "visible_frames_and_loss_onsets_by_cell",
                spec.dropout.cells,
                2,
            ),
        )
    return out


def _run_lengths(value: ParsedValue, where: str) -> np.ndarray:
    runs = np.array([as_int(v, where) for v in as_list(value, where)], dtype=int)
    require(runs.size > 0 and bool(np.all(runs > 0)), f"{where}: run lengths must be positive")
    return runs


def _read_regimes(root: Path) -> FieldRegimes:
    doc = exact_table(
        read_json(root, REGIMES_FILE),
        ("criterion_m", "training", "stress_run_lengths_frames"),
        REGIMES_FILE,
    )
    runs = exact_table(
        doc["stress_run_lengths_frames"], ("locked", "rejected"), "stress_run_lengths"
    )
    counts = {}
    for session, body in as_dict(doc["training"], "regimes.training").items():
        table = exact_table(body, (f.name for f in fields(FieldLockCounts)), f"regimes.{session}")
        row = FieldLockCounts(**{k: as_int(v, f"regimes.{session}.{k}") for k, v in table.items()})
        require(
            row.accepted + row.no_field + row.large_field_offset == row.frames,
            f"regimes.{session}: counts do not add up to its frames",
        )
        counts[session] = row
    return FieldRegimes(
        lock_radius_m=as_float(doc["criterion_m"], "criterion_m"),
        counts=counts,
        locked_run_frames=_run_lengths(runs["locked"], "locked"),
        rejected_run_frames=_run_lengths(runs["rejected"], "rejected"),
    )


def _read_sensing(root: Path, sensor: ParsedValue) -> SensingFit:
    model = _read_sensing_model(root)
    fit = SensingFit(model, _read_temporal(root, model), _read_regimes(root))
    table = exact_table(sensor, SENSOR_KEYS, "sensor")
    for key, value in (
        ("frame_rate_hz", model.frame_rate_hz),
        ("assumed_latency_s", model.latency_s),
        ("assumed_lock_radius_m", fit.regimes.lock_radius_m),
    ):
        require_close(as_float(table[key], key), value, f"sensor.{key}")
    for key, name in (
        ("temporal", PERSISTENCE_FILE),
        ("conditional", SENSING_FILE),
        ("regime_counts", REGIMES_FILE),
    ):
        require(f"{DATA}/{table[key]}" == name, f"sensor.{key}: expected {name}")
    return fit


def _read_baseline(root: Path) -> ParsedTable:
    baseline = exact_table(read_json(root, BASELINE_FILE), BASELINE_KEYS, BASELINE_FILE)
    for key, expected in CONVENTIONS.items():
        found = baseline[key]
        require(found == expected, f"{BASELINE_FILE}: {key} is {found!r}, expected {expected!r}")
    for name, digest in string_map(as_dict(baseline["asset_sha256"]), "asset_sha256").items():
        path = f"{DATA}/physics/{name}"
        require(
            path == MODEL_FILE or (path.startswith(COLLISION_DIR) and ".." not in path),
            f"asset_sha256: unexpected {name}",
        )
        require(sha256(root / path) == digest, f"{name}: hash differs from baseline.json")
    return baseline


def _check_baseline_copies(
    baseline: ParsedTable, plant: Mapping[str, float | bool], controller: Mapping[str, float | bool]
) -> None:
    rail = as_float(baseline["rail_slide_mu"], "rail_slide_mu")
    require_close(rail, float(controller["rail_mu"]), "rail_slide_mu")
    for key, values in (("PlantParams", plant), ("controller", controller)):
        copy = exact_table(baseline[key], values, f"baseline.{key}")
        for name, value in values.items():
            found = np.asarray(copy[name], dtype=float)
            require_close(found, float(value), f"baseline.{key}.{name}")


def _read_selection(root: Path, draws: int) -> tuple[str, ...]:
    selection = exact_table(read_json(root, SELECTION_FILE), SELECTION_KEYS, SELECTION_FILE)
    require(len(as_list(selection["pool"], "pool")) == draws, "selection.pool: wrong draw count")
    return strings(selection["records"], "selection.records")


def _check_sessions(
    splits: Splits, physics: Mapping[str, tuple[str, ...]], sensing: Iterable[str]
) -> None:
    for where, used in physics.items():
        _check_inputs(used, splits.physics_development, splits.physics_independent, where)
    _check_inputs(sensing, splits.sensing_train, splits.sensing_validation, REGIMES_FILE)


def _read_sources(root: Path, baseline: ParsedTable) -> dict[str, str]:
    assets = string_map(as_dict(baseline["source_sha256"], "source_sha256"), "source_sha256")
    interfaces = string_map(read_json(root, INTERFACES_FILE), INTERFACES_FILE)
    differ = sorted(n for n in assets.keys() & interfaces.keys() if assets[n] != interfaces[n])
    require(not differ, f"{INTERFACES_FILE} and {BASELINE_FILE} disagree on {differ}")
    return {**assets, **interfaces}


def _read_remarks(
    parameters: ParsedTable, fit: ParsedTable, timing: ParsedTable, baseline: ParsedTable
) -> dict[str, str]:
    hardware = as_dict(parameters["hardware"], "hardware")
    sensor = as_dict(parameters["sensor"], "sensor")
    partition = as_dict(baseline["motor_partition"], "motor_partition")
    remarks = {
        f"{label}.{key}": as_str(table[key], key)
        for label, table, keys in (
            ("parameters", parameters, ("uncertainty",)),
            ("hardware", hardware, ("source", "representation")),
            ("sensor", sensor, ("source",)),
            ("fit", fit, ("reset_distribution",)),
            ("timing", timing, ("transport", "radio", "controller")),
            ("motor_partition", partition, ("stators",)),
        )
        for key in keys
    }
    return {**remarks, "baseline.notes": " ".join(strings(baseline["notes"], "notes"))}


def _load(root: Path, withheld: Iterable[str], equations: Mapping[str, str]) -> BoxPackage:
    _check_files(root, equations)
    splits = _read_splits(root)
    leaked = sorted({session_time(s) for s in withheld} & splits.sessions)
    require(not leaked, f"{SPLITS_FILE}: the package has seen withheld {leaked}")

    fit = exact_table(read_json(root, FIT_FILE), FIT_KEYS, FIT_FILE)
    parameters = exact_table(read_json(root, PARAMETERS_FILE), PARAMETER_KEYS, PARAMETERS_FILE)
    hardware = exact_table(parameters["hardware"], HARDWARE_KEYS, "hardware")
    timing = exact_table(read_json(root, TIMING_FILE), TIMING_KEYS, TIMING_FILE)
    baseline = _read_baseline(root)

    rows = _read_rows(root, fit)
    _check_short_vector(fit, rows)
    settings = DriveSettings.from_row(rows.names, rows.selected.tolist())
    plant_notes, plant = _read_notes(parameters["PlantParams"], PLANT_UNITS, "PlantParams")
    controller_notes, controller = _read_notes(
        parameters["controller"], CONTROLLER_UNITS, "controller"
    )
    _check_notes_against_rows(plant_notes, plant, rows)
    _check_notes_against_rows(controller_notes, controller, rows)
    _check_baseline_copies(baseline, plant, controller)
    sensing = _read_sensing(root, parameters["sensor"])
    _check_sessions(
        splits,
        {
            FIT_FILE: strings(fit["fit_recordings"], "fit_recordings"),
            BASELINE_FILE: strings(baseline["calibration_recordings"], "calibration_recordings"),
            SELECTION_FILE: _read_selection(root, len(rows.draws)),
            TIMING_FILE: (as_str(timing["transport_source"], "transport_source"),),
        },
        sensing.regimes.counts,
    )

    package = BoxPackage(
        root=root,
        plant=_read_plant(root, fit, plant),
        settings=settings,
        draws=tuple(DriveSettings.from_row(rows.names, r) for r in rows.draws.tolist()),
        drivetrain=_read_drivetrain(hardware, fit, baseline),
        radio=_read_radio(root, timing, settings),
        sensing=sensing,
        splits=splits,
        plant_notes=plant_notes,
        controller_notes=controller_notes,
        unknown=strings(parameters["unknown"], "unknown"),
        remarks=_read_remarks(parameters, fit, timing, baseline),
        source_sha256=_read_sources(root, baseline),
        tested_versions=string_map(read_json(root, VERSIONS_FILE), VERSIONS_FILE),
        unread_files=tuple(root / name for name in UNREAD_FILES),
    )
    check_model(package, baseline)
    return package


def load_box_package(
    root: Path, withheld: Iterable[str] = (), equations: Mapping[str, str] = A34_EQUATIONS
) -> BoxPackage:
    """Read an extracted package from any directory, or raise PackageError naming what is wrong."""
    try:
        return _load(Path(root).resolve(), withheld, equations)
    except PackageError:
        raise
    except (KeyError, TypeError, ValueError, SyntaxError, OSError, BadZipFile) as error:
        raise PackageError(f"{root}: {error}") from error


def summary(package: BoxPackage) -> str:
    """What the import holds and what it cannot vouch for."""
    notes = {**package.plant_notes, **package.controller_notes}
    lines = [f"{package.root}: {len(package.draws)} joint draws, {len(notes)} parameters"]
    for evidence in Evidence:
        names = sorted(n for n, note in notes.items() if note.evidence is evidence)
        lines.append(f"{evidence.value}: {', '.join(names) or 'none'}")
    lines.append(f"unknown to the author: {', '.join(package.unknown)}")
    independent = ", ".join(sorted(package.splits.physics_independent))
    lines.append(f"independent physics sessions: {independent or 'none, so no accuracy result'}")
    lines.extend(f"changed since packaging: {d.path}" for d in package.source_drift())
    lines.extend(f"hashed, not read: {p.name}" for p in package.unread_files)
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Check an extracted test-box package.")
    parser.add_argument("root", type=Path, help="the extracted test_box_adapter directory")
    parser.add_argument(
        "--withheld", nargs="*", default=[], help="recordings the package must not have seen"
    )
    args = parser.parse_args()
    print(summary(load_box_package(args.root, args.withheld)))


if __name__ == "__main__":
    main()
