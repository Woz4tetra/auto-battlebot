"""The test-box package importer, on an invented package: what it carries and what it refuses."""

from __future__ import annotations

import hashlib
import shutil
from collections.abc import Callable
from dataclasses import fields
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("mujoco")

import synthetic_box_package as synthetic

from auto_battlebot.json_types import JsonObject, TomlTable
from auto_battlebot.mujoco_sim.actuator import PlantParams
from auto_battlebot.mujoco_sim.box_package import schema
from auto_battlebot.mujoco_sim.box_package.load import load_box_package, summary
from auto_battlebot.mujoco_sim.box_package.package import BoxPackage, DriveSettings, Evidence
from auto_battlebot.mujoco_sim.box_package.tables import PackageError
from auto_battlebot.mujoco_sim.closed_loop import load_fit_params
from auto_battlebot.paths import REPO_ROOT

JSON_FILES = (
    schema.FIT_FILE,
    schema.TIMING_FILE,
    schema.BASELINE_FILE,
    schema.SELECTION_FILE,
    schema.PARAMETERS_FILE,
    schema.PERSISTENCE_FILE,
    schema.REGIMES_FILE,
    schema.SPLITS_FILE,
)


@pytest.fixture
def root(tmp_path: Path) -> Path:
    return synthetic.write_package(tmp_path / "package")


def load(root: Path, withheld: tuple[str, ...] = ()) -> BoxPackage:
    return load_box_package(root, withheld, synthetic.EQUATIONS)


def parameter(doc: JsonObject, section: str, name: str) -> JsonObject:
    entry = doc[section][name]
    assert isinstance(entry, dict)
    return entry


def test_a_relocated_package_loads_the_same(root: Path, tmp_path: Path) -> None:
    before = load(root)
    moved = tmp_path / "another place" / "deeper"
    moved.parent.mkdir()
    shutil.move(root, moved)
    after = load(moved)
    assert not root.exists()
    assert after.settings == before.settings
    assert after.draws == before.draws
    assert after.plant == before.plant
    np.testing.assert_array_equal(after.radio.round_trip_s, before.radio.round_trip_s)
    assert after.build_model().nmesh == 1


def test_a_relative_root_survives_a_change_of_directory(
    root: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(root.parent)
    package = load(Path(root.name))
    monkeypatch.chdir(tmp_path.parent)
    assert package.build_model().nmesh == 1


def test_millisecond_columns_arrive_in_seconds(root: Path) -> None:
    s = load(root).settings
    assert (s.gyro_lag_s, s.gyro_filter_s, s.esc_filter_s) == pytest.approx((0.015, 0.006, 0.005))
    assert s.delay_s == pytest.approx(0.005)


def test_settings_hold_every_fitted_column(root: Path) -> None:
    package = load(root)
    held = [getattr(package.settings, f.name) for f in fields(DriveSettings)]
    expected = [v * 1e-3 if k.endswith("_ms") else v for k, v in synthetic.ROW.items()]
    assert sorted(held) == pytest.approx(sorted(expected))
    lost = {f.name for f in fields(DriveSettings)} - {f.name for f in fields(PlantParams)}
    assert {"duty_floor", "gyro_lag_s", "negative_slip_loss_left", "overrun_gain"} <= lost
    assert package.plant == load_fit_params(root / schema.FIT_FILE)


def test_draws_keep_whole_rows(root: Path) -> None:
    package = load(root)
    with np.load(root / schema.DRAWS_FILE) as npz:
        rows, names = npz["all_draws"], npz["names"].tolist()
    assert len(package.draws) == len(rows)
    for draw, row in zip(package.draws, rows):
        assert draw.wheel_mu_slide == row[names.index("wheel_mu_slide")]
        assert draw.gyro_lag_s == pytest.approx(row[names.index("gyro_lag_ms")] * 1e-3)


def test_sensing_and_radio_behaviour_is_carried(root: Path) -> None:
    package = load(root)
    assert package.sensing.temporal["ours"].rho == pytest.approx([0.9] * 3)
    assert package.sensing.temporal["opponent"].heading_bias_rad == pytest.approx([0.01, -0.02])
    assert package.sensing.regimes.rejected_run_frames.tolist() == [2, 3]
    assert package.sensing.regimes.lock_radius_m == 0.12
    assert package.sensing.model.latency_s == 0.03
    np.testing.assert_allclose(package.radio.one_way_s, synthetic.ROUND_TRIP_MS * 0.5e-3)


def test_provenance_separates_fitted_from_assumed(root: Path) -> None:
    package = load(root)
    assert package.controller_notes["overrun_gain"].evidence is Evidence.FITTED
    assert package.plant_notes["efficiency"].evidence is Evidence.ASSUMED
    assert "none, so no accuracy result" in summary(package)


def test_source_drift_names_changed_and_missing_repo_files(root: Path) -> None:
    actuator = "auto_battlebot/mujoco_sim/actuator.py"
    current = hashlib.sha256((REPO_ROOT / actuator).read_bytes()).hexdigest()

    def sources(doc: JsonObject) -> None:
        doc["source_sha256"] = {"no/such/file.py": "1" * 64}

    synthetic.edit_json(root, schema.BASELINE_FILE, sources)
    drift = {d.path: d.current_sha256 for d in load(root).source_drift()}
    assert drift == {actuator: current, "no/such/file.py": None}


@pytest.mark.parametrize(
    ("section", "name", "units"),
    [
        ("PlantParams", "delay_s", "ms"),
        ("PlantParams", "resistance_ohm", "mohm"),
        ("PlantParams", "wheel_mu_torsion", "mm"),
        ("controller", "gyro_lag_ms", "s"),
        ("controller", "slip_scale_mps", "km/h"),
        ("controller", "duty_floor", "%"),
        ("controller", "overrun_gain", ""),
    ],
)
def test_a_wrong_unit_is_refused(root: Path, section: str, name: str, units: str) -> None:
    synthetic.edit_json(
        root, schema.PARAMETERS_FILE, lambda d: parameter(d, section, name).update(units=units)
    )
    with pytest.raises(PackageError, match=f"{name}: units"):
        load(root)


def test_a_value_in_another_unit_is_refused_even_with_the_right_label(root: Path) -> None:
    synthetic.edit_json(
        root,
        schema.PARAMETERS_FILE,
        lambda d: parameter(d, "controller", "gyro_lag_ms").update(value=0.015),
    )
    with pytest.raises(PackageError, match="gyro_lag_ms: package files disagree"):
        load(root)


def test_a_missing_unit_is_refused(root: Path) -> None:
    synthetic.edit_json(
        root, schema.PARAMETERS_FILE, lambda d: parameter(d, "controller", "curve").pop("units")
    )
    with pytest.raises(PackageError, match="controller.curve: unknown .*missing .*units"):
        load(root)


def _fit_on_independent(doc: JsonObject) -> None:
    doc["physics_development"] = ["01-00-01"]
    doc["physics_independent"] = ["01-00-02"]


def _sense_on_validation(doc: JsonObject) -> None:
    doc["measurement"] = {"train": ["01-00-01"], "validation": ["01-00-03", "01-00-04"]}


def _drop_session(doc: JsonObject) -> None:
    doc["physics_development"] = ["01-00-01"]


def _list_both_ways(doc: JsonObject) -> None:
    doc["physics_independent"] = ["01-00-01"]


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (_fit_on_independent, r"fit\.json: used held-out \['01-00-02'\]"),
        (_sense_on_validation, r"regimes\.json: used held-out \['01-00-03'\]"),
        (_drop_session, r"used \['01-00-02'\], absent from splits"),
        (_list_both_ways, "both fitted and held out"),
    ],
)
def test_a_held_out_input_is_refused(
    root: Path, change: Callable[[JsonObject], None], message: str
) -> None:
    synthetic.edit_json(root, schema.SPLITS_FILE, change)
    with pytest.raises(PackageError, match=message):
        load(root)


def test_radio_delays_from_a_held_out_session_are_refused(root: Path) -> None:
    def hold_out(doc: JsonObject) -> None:
        doc["physics_independent"] = ["01-00-09"]

    synthetic.edit_json(root, schema.SPLITS_FILE, hold_out)
    load(root)
    synthetic.edit_json(root, schema.TIMING_FILE, lambda d: d.update(transport_source="01-00-09"))
    with pytest.raises(PackageError, match=r"timing\.json: used held-out"):
        load(root)


@pytest.mark.parametrize(
    "withheld", ["01-00-02", "robot_2026-01-01_01-00-02", "robot_2026-01-01_01-00-02.mcap"]
)
def test_a_session_the_caller_sealed_is_refused(root: Path, withheld: str) -> None:
    with pytest.raises(PackageError, match=r"has seen withheld \['01-00-02'\]"):
        load(root, (withheld,))


def test_sealed_sessions_the_package_never_saw_are_accepted(root: Path) -> None:
    load(root, ("robot_2026-01-01_02-30-00",))
    with pytest.raises(PackageError, match="HH-MM-SS"):
        load(root, ("robot_2026-01-01",))


@pytest.mark.parametrize("name", JSON_FILES)
def test_an_unknown_field_is_refused(root: Path, name: str) -> None:
    synthetic.edit_json(root, name, lambda d: d.update(new_field=1))
    with pytest.raises(PackageError, match="new_field"):
        load(root)


@pytest.mark.parametrize("name", JSON_FILES)
def test_a_missing_field_is_refused(root: Path, name: str) -> None:
    synthetic.edit_json(root, name, lambda d: d.pop(next(iter(d))) and None)
    with pytest.raises(PackageError, match="missing"):
        load(root)


@pytest.mark.parametrize("section", ["PlantParams", "controller"])
def test_an_unknown_parameter_is_refused(root: Path, section: str) -> None:
    def add(doc: JsonObject) -> None:
        doc[section]["tyre_temperature"] = dict(parameter(doc, section, "curve"))

    synthetic.edit_json(root, schema.PARAMETERS_FILE, add)
    with pytest.raises(PackageError, match=f"{section}: unknown .*tyre_temperature"):
        load(root)


@pytest.mark.parametrize("path", [(), ("randomization",), ("robots", "ours", "heading")])
def test_an_unknown_sensing_field_is_refused(root: Path, path: tuple[str, ...]) -> None:
    def add(doc: TomlTable) -> None:
        table = doc
        for key in path:
            table = table[key]
        table["new_field"] = 1.0

    synthetic.edit_sensing(root, add)
    with pytest.raises(PackageError, match="new_field"):
        load(root)


def test_an_extra_file_is_refused(root: Path) -> None:
    (root / "notes.txt").write_text("late addition")
    with pytest.raises(PackageError, match="notes.txt"):
        load(root)
    synthetic.reindex(root)
    with pytest.raises(PackageError, match="files this importer knows: unknown .*notes.txt"):
        load(root)


def test_a_changed_file_is_refused(root: Path) -> None:
    path = root / schema.FIT_FILE
    path.write_text(path.read_text() + " ")
    with pytest.raises(PackageError, match="hash differs"):
        load(root)


def test_equations_other_than_the_implemented_ones_are_refused(root: Path) -> None:
    with pytest.raises(PackageError, match="not the equations this importer implements"):
        load_box_package(root)


@pytest.mark.parametrize("text", ['{"mujoco": NaN}', '{"mujoco": "1", "mujoco": "2"}', "{"])
def test_malformed_json_is_refused(root: Path, text: str) -> None:
    (root / schema.VERSIONS_FILE).write_text(text)
    synthetic.reindex(root)
    with pytest.raises(PackageError):
        load(root)


@pytest.mark.parametrize("name", [schema.DRAWS_FILE, schema.SENSING_FILE])
def test_an_unreadable_table_is_refused(root: Path, name: str) -> None:
    (root / name).write_text("= not a table")
    synthetic.reindex(root)
    with pytest.raises(PackageError):
        load(root)


def test_a_draw_outside_its_bounds_is_refused(root: Path) -> None:
    with np.load(root / schema.DRAWS_FILE) as npz:
        arrays = {k: npz[k] for k in npz.files}
    arrays["all_draws"][1, arrays["names"].tolist().index("duty_floor")] = 0.9
    np.savez(root / schema.DRAWS_FILE, **arrays)
    synthetic.reindex(root)
    with pytest.raises(PackageError, match="all_draws: outside the fitted bounds .*duty_floor"):
        load(root)


def _edit_model(root: Path, old: str, new: str) -> None:
    path = root / schema.MODEL_FILE
    text = path.read_text()
    assert old in text
    path.write_text(text.replace(old, new))
    synthetic.reindex(root)


@pytest.mark.parametrize(
    ("old", "new", "message"),
    [
        ('timestep="0.001"', 'timestep="0.002"', "model timestep"),
        ('polycoef="0 20 0 0 0"', 'polycoef="0 21 0 0 0"', "model gear ratio"),
        ("0.4 0.001 0.0001", "0.5 0.001 0.0001", "model rail grip"),
        ('mass="0.55"', 'mass="0.65"', "model chassis mass"),
        ("collision/hull_0.obj", "../../../hull_0.obj", "outside the package"),
        ("collision/hull_0.obj", "/tmp/hull_0.obj", "outside the package"),
        ('angle="radian"', 'angle="radian" meshdir="/tmp"', "redirects asset paths"),
        ("</mujoco>", "", "no element found|mismatched tag|unclosed"),
    ],
)
def test_a_model_that_disagrees_with_the_tables_is_refused(
    root: Path, old: str, new: str, message: str
) -> None:
    _edit_model(root, old, new)
    with pytest.raises(PackageError, match=message):
        load(root)
