"""How the imported drive behaves going forward, reversing, spinning, disarmed and guarded."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import fields, replace

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

import synthetic_box_package as synthetic

from auto_battlebot.mujoco_sim import mass_properties
from auto_battlebot.mujoco_sim.box_package.drive import (
    BoxDrive,
    DriveCommand,
    DriveTick,
    duty_from_request,
    tread_grip,
)
from auto_battlebot.mujoco_sim.box_package.load import load_box_package
from auto_battlebot.mujoco_sim.box_package.package import BoxPackage, DriveSettings
from auto_battlebot.mujoco_sim.closed_loop import ClosedLoopSim
from auto_battlebot.mujoco_sim.mjcf import CollisionSet

DT = 1e-3
LEFT, RIGHT = 0, 1
STILL = DriveCommand(0.0, 0.0)
FORWARD = DriveCommand(0.5, 0.0)
REVERSE = DriveCommand(-0.15, 0.0)
SPIN = DriveCommand(0.0, 0.3)


@pytest.fixture(scope="module")
def package(tmp_path_factory: pytest.TempPathFactory) -> BoxPackage:
    root = synthetic.write_package(tmp_path_factory.mktemp("synthetic") / "package")
    return load_box_package(root, (), synthetic.EQUATIONS)


def drive_for(drive: BoxDrive, command: DriveCommand, seconds: float) -> list[DriveTick]:
    return [drive.step(command) for _ in range(round(seconds / DT))]


def settled(package: BoxPackage, settings: DriveSettings | None = None) -> BoxDrive:
    drive = BoxDrive(package, settings)
    drive_for(drive, STILL, 0.3)
    return drive


def moved(drive: BoxDrive, command: DriveCommand, seconds: float) -> tuple[float, float, float]:
    """Travel along the starting heading, sideways travel, and turn."""
    x0, y0, yaw0 = drive.pose
    drive_for(drive, command, seconds)
    x, y, yaw = drive.pose
    c, s = math.cos(yaw0), math.sin(yaw0)
    along = c * (x - x0) + s * (y - y0)
    return along, c * (y - y0) - s * (x - x0), math.remainder(yaw - yaw0, math.tau)


def test_forward_drives_both_wheels_ahead_and_straight(package: BoxPackage) -> None:
    drive = settled(package)
    along, side, turn = moved(drive, FORWARD, 0.4)
    assert along > 0.2
    assert abs(side) < 0.2 * along and abs(turn) < 0.2
    assert np.all(drive.wheel_speeds > 0.0)


def test_forward_follows_the_drive_delay_and_motor_lag(package: BoxPackage) -> None:
    s = package.settings
    ticks = drive_for(settled(package), FORWARD, 0.1)
    waiting = round(s.delay_s / DT)
    duty = np.array([t.motor_duty for t in ticks])
    assert not duty[:waiting].any()
    target = duty_from_request(ticks[0].request_percent, s)
    expected = target * (1.0 - math.exp(-DT / s.esc_filter_s))
    np.testing.assert_allclose(duty[waiting], expected)
    assert np.all(duty[waiting] < 0.25 * target)


def test_reverse_drives_back_with_the_reverse_gain(package: BoxPackage) -> None:
    drive = settled(package)
    along, side, turn = moved(drive, REVERSE, 0.4)
    assert along < -0.1
    assert abs(side) < 0.2 * abs(along) and abs(turn) < 0.2
    assert np.all(drive.wheel_speeds < 0.0)
    s = package.settings
    ahead = duty_from_request(np.array([50.0, 50.0]), s)
    back = duty_from_request(np.array([-50.0, -50.0]), s)
    np.testing.assert_allclose(back, -s.reverse_gain * ahead)


def test_reverse_loses_each_treads_own_grip(package: BoxPackage) -> None:
    s = package.settings
    hard = drive_for(settled(package), DriveCommand(-1.0, 0.0), 0.15)
    grip = np.array([t.grip for t in hard])
    assert grip[:, LEFT].min() < grip[:, RIGHT].min() < 0.95 * s.wheel_mu_slide
    assert grip[:, LEFT].min() >= s.wheel_mu_slide * (1.0 - s.negative_slip_loss_left)
    at_scale = tread_grip(np.full(2, -s.slip_scale_mps), s)
    losses = np.array([s.negative_slip_loss_left, s.negative_slip_loss_right])
    np.testing.assert_allclose(at_scale, s.wheel_mu_slide * (1.0 - losses / 2.0))
    ahead = tread_grip(np.full(2, s.slip_scale_mps), s)
    losses = np.array([s.positive_slip_loss_left, s.positive_slip_loss_right])
    np.testing.assert_allclose(ahead, s.wheel_mu_slide * (1.0 - losses / 2.0))


def test_hard_reverse_swings_toward_the_tread_that_grips(package: BoxPackage) -> None:
    s = package.settings
    swapped = replace(
        s,
        negative_slip_loss_left=s.negative_slip_loss_right,
        negative_slip_loss_right=s.negative_slip_loss_left,
    )
    hard = DriveCommand(-0.6, 0.0)
    back, _, turn = moved(settled(package), hard, 0.3)
    _, _, mirrored = moved(settled(package, swapped), hard, 0.3)
    ahead, _, _ = moved(settled(package), DriveCommand(0.6, 0.0), 0.3)
    assert turn < -0.1 and mirrored > 0.1
    assert abs(back) < 0.8 * ahead


def test_spin_turns_counterclockwise_in_place(package: BoxPackage) -> None:
    drive = settled(package)
    along, side, turn = moved(drive, SPIN, 0.15)
    assert turn > 0.3
    assert math.hypot(along, side) < 0.05
    left, right = drive.wheel_speeds
    assert left < 0.0 < right
    _, _, clockwise = moved(settled(package), DriveCommand(0.0, -0.3), 0.15)
    assert clockwise < -0.3


def test_spin_feedback_arrives_after_the_gyro_lag(package: BoxPackage) -> None:
    s = package.settings
    drive = BoxDrive(package)
    lag = round(s.gyro_lag_s / DT)
    gain = 1.0 - math.exp(-DT / s.gyro_filter_s)
    filtered, sensed, value, rotation = [], [], 0.0, np.empty(9)
    for _ in range(200):
        mujoco.mju_quat2Mat(rotation, drive.data.qpos[3:7])
        clockwise = -math.degrees(float(rotation[6:] @ drive.data.qvel[3:6]))
        value += gain * (max(-2000.0, min(2000.0, clockwise)) - value)
        filtered.append(value)
        sensed.append(drive.step(SPIN).sensed_yaw_rate_dps)
    np.testing.assert_allclose(sensed[lag:], filtered[:-lag], atol=1e-9)
    assert min(sensed) < -100.0


def test_disarmed_sticks_do_not_move_the_robot(package: BoxPackage) -> None:
    drive = settled(package)
    held = DriveCommand(1.0, 0.0, armed=False)
    along, side, turn = moved(drive, held, 0.4)
    assert abs(along) < 1e-3 and abs(side) < 1e-3 and abs(turn) < 1e-3
    assert not drive.step(held).request_percent.any()


def test_disarming_mid_drive_brakes_to_a_stop(package: BoxPackage) -> None:
    s = package.settings
    drive = settled(package)
    drive_for(drive, FORWARD, 0.3)
    cut = replace(FORWARD, armed=False)
    waiting = round(s.delay_s / DT)
    first = drive_for(drive, cut, s.delay_s)
    assert all(not t.request_percent.any() for t in first)
    assert all(t.motor_duty.all() for t in first)
    back_emf = package.drivetrain.effective_emf_v_per_wheel_rad_s * drive.wheel_speeds
    tick = drive.step(cut)
    assert waiting > 0 and not tick.motor_duty.any()
    np.testing.assert_allclose(tick.volts, (1.0 - s.neutral_brake_gain) * back_emf)
    drive_for(drive, cut, 0.6)
    assert np.all(np.abs(drive.wheel_speeds) < 0.5)


def test_rearming_drives_again(package: BoxPackage) -> None:
    drive = settled(package)
    drive_for(drive, replace(FORWARD, armed=False), 0.2)
    along, _, _ = moved(drive, FORWARD, 0.3)
    assert along > 0.1


def test_partial_guard_scales_the_mixed_request_after_saturation(package: BoxPackage) -> None:
    saturated = DriveCommand(1.0, 1.0)
    full = settled(package).step(saturated).request_percent
    half = settled(package).step(replace(saturated, guard=0.4)).request_percent
    assert np.abs(full).max() == pytest.approx(100.0)
    np.testing.assert_allclose(half, 0.4 * full)


def test_partial_guard_slows_the_wheels_in_proportion(package: BoxPackage) -> None:
    speeds = []
    for guard in (1.0, 0.6, 0.3, 0.0):
        drive = settled(package)
        drive_for(drive, replace(FORWARD, forward=0.3, guard=guard), 0.6)
        speeds.append(float(drive.wheel_speeds.mean()))
    full, most, some, none = speeds
    assert most == pytest.approx(0.6 * full, rel=0.15)
    assert some == pytest.approx(0.3 * full, rel=0.35) and some > 0.0
    assert abs(none) < 0.1


def test_a_guard_change_acts_after_the_drive_delay(package: BoxPackage) -> None:
    drive = settled(package)
    drive_for(drive, FORWARD, 0.3)
    waiting = round(package.settings.delay_s / DT)
    before = drive.step(FORWARD).motor_duty
    after = drive_for(drive, replace(FORWARD, guard=0.5), 0.05)
    np.testing.assert_allclose(after[waiting - 1].motor_duty, before, rtol=0.02)
    assert np.all(after[-1].motor_duty < 0.7 * before)


def test_transport_delays_sticks_but_not_the_guard(package: BoxPackage) -> None:
    drive = BoxDrive(package, transport_s=0.004)
    requests = [drive.step(FORWARD).request_percent for _ in range(5)]
    assert not np.any(requests[:4]) and np.all(requests[4] > 0.0)
    assert not drive.step(replace(FORWARD, guard=0.0)).request_percent.any()


@pytest.mark.parametrize(
    "bad", [{"guard": 1.2}, {"guard": -0.1}, {"forward": 1.5}, {"turn": math.nan}, {"pack_v": 0.0}]
)
def test_a_command_outside_its_range_is_refused(bad: dict[str, float]) -> None:
    with pytest.raises(ValueError):
        replace(STILL, **bad)


def _repo_travel(package: BoxPackage, linear: float, angular: float) -> tuple[float, float]:
    sim = ClosedLoopSim(mass_properties.load(), CollisionSet.load(), package.plant, (0.0, 0.0, 0.0))
    sim.step(linear, angular, 0.15)
    x, _, yaw = sim.pose()
    return x, yaw


def test_signs_match_the_repo_model(package: BoxPackage) -> None:
    for command, axis in ((FORWARD, 0), (REVERSE, 0), (SPIN, 1)):
        along, _, turn = moved(settled(package), command, 0.15)
        repo = _repo_travel(package, command.forward, command.turn)
        assert math.copysign(1.0, (along, turn)[axis]) == math.copysign(1.0, repo[axis])


EVERY_PATH: Sequence[tuple[DriveCommand, float]] = (
    (DriveCommand(0.035, 0.0), 0.1),
    (DriveCommand(0.045, 0.0), 0.1),
    (DriveCommand(1.0, 0.0), 0.25),
    (DriveCommand(0.3, 0.0), 0.1),
    (STILL, 0.1),
    (DriveCommand(-1.0, 0.2, guard=0.8), 0.3),
    (SPIN, 0.15),
    (DriveCommand(1.0, 0.1), 0.6),
)


def _course(package: BoxPackage, settings: DriveSettings) -> np.ndarray:
    drive = BoxDrive(package, settings, start=(0.5, 0.0, 0.0))
    for command, seconds in EVERY_PATH:
        drive_for(drive, command, seconds)
    return np.concatenate([drive.data.qpos, drive.data.qvel])


@pytest.fixture(scope="module")
def nominal_course(package: BoxPackage) -> np.ndarray:
    return _course(package, package.settings)


@pytest.mark.parametrize("name", [f.name for f in fields(DriveSettings)])
def test_every_imported_setting_changes_the_drive(
    package: BoxPackage, nominal_course: np.ndarray, name: str
) -> None:
    value = getattr(package.settings, name)
    changed = _course(package, replace(package.settings, **{name: 1.3 * value}))
    assert np.abs(changed - nominal_course).max() > 1e-3


def test_the_same_tape_repeats_exactly(package: BoxPackage, nominal_course: np.ndarray) -> None:
    np.testing.assert_array_equal(_course(package, package.settings), nominal_course)
