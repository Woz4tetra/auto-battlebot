"""CPU reference for the package's drive: its command path and tread grip on its own MJCF."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import mujoco
import numpy as np

from auto_battlebot.mujoco_sim.actuator import NOMINAL_PACK_V, side_gains
from auto_battlebot.mujoco_sim.box_package.package import BoxPackage, DriveSettings
from auto_battlebot.mujoco_sim.firmware import (
    FirmwareMixer,
    UpdownSensor,
    gyro_from_yaw_rate,
    heading_from_yaw,
)
from auto_battlebot.mujoco_sim.mjcf import WHEEL_GEOMS
from auto_battlebot.mujoco_sim.rollout import ModelIndex

TICK_EPS = 1e-6


@dataclass(frozen=True)
class DriveCommand:
    """Sticks as sent (forward and counterclockwise positive) and the robot's own gates."""

    forward: float
    turn: float
    armed: bool = True
    guard: float = 1.0
    pack_v: float = NOMINAL_PACK_V

    def __post_init__(self) -> None:
        if not (abs(self.forward) <= 1.0 and abs(self.turn) <= 1.0):
            raise ValueError(f"sticks must lie in [-1, 1], got {self.forward}, {self.turn}")
        if not 0.0 <= self.guard <= 1.0:
            raise ValueError(f"guard scale must lie in [0, 1], got {self.guard}")
        if not 0.0 < self.pack_v < math.inf:
            raise ValueError(f"pack voltage must be positive, got {self.pack_v}")


@dataclass(frozen=True)
class DriveTick:
    """What each stage applied in one integration step; every pair is left, right."""

    sensed_yaw_rate_dps: float
    request_percent: np.ndarray
    motor_duty: np.ndarray
    volts: np.ndarray
    grip: np.ndarray


@dataclass(frozen=True)
class _ImuSample:
    heading_deg: float
    yaw_rate_dps: float
    up_z: float


def duty_from_request(percent: np.ndarray, s: DriveSettings) -> np.ndarray:
    """Steady motor duty for a mixed request: threshold, floor, curve, side and reverse gains."""
    u = np.clip(percent / 100.0, -1.0, 1.0)
    mag = np.abs(u)
    gain = np.array([float(g) for g in side_gains(s.lr_gain_ratio)])
    gain = np.where(u < 0.0, gain * s.reverse_gain, gain)
    bent = s.duty_floor + (1.0 - s.duty_floor) * mag + s.curve * mag * (1.0 - mag)
    driven = mag > np.array([s.deadzone_left, s.deadzone_right])
    return np.where(driven, np.sign(u) * np.minimum(bent * gain, 1.0), 0.0)


def tread_grip(slip_mps: np.ndarray, s: DriveSettings) -> np.ndarray:
    """Each tread's friction limit at its signed slip, positive when it overruns the floor."""
    negative = np.array([s.negative_slip_loss_left, s.negative_slip_loss_right])
    positive = np.array([s.positive_slip_loss_left, s.positive_slip_loss_right])
    loss = np.where(slip_mps < 0.0, negative, positive)
    fade = slip_mps**2 / (s.slip_scale_mps**2 + slip_mps**2)
    return np.asarray(s.wheel_mu_slide * (1.0 - loss * fade))


class BoxDrive:
    """One robot on the package's MJCF, stepped one integration tick at a time."""

    def __init__(
        self,
        package: BoxPackage,
        settings: DriveSettings | None = None,
        transport_s: float = 0.0,
        start: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> None:
        self.settings = s = settings or package.settings
        self.model = package.build_model()
        self.data = mujoco.MjData(self.model)
        self.dt = float(self.model.opt.timestep)
        self._index = ModelIndex.of(self.model)
        self._treads = [self.model.geom(name).id for name in WHEEL_GEOMS]
        self._motor = package.drivetrain.motor
        self._mixer = FirmwareMixer()
        self._updown = UpdownSensor()
        self._apply_settings(package)
        treads = [self.model.geom(g) for g in self._treads]
        self._tread_radius = np.array([g.size[0] for g in treads])
        self._tread_y = np.array([self.model.body(g.bodyid[0]).pos[1] for g in treads])

        no_command = DriveCommand(0.0, 0.0)
        self._sticks = deque([no_command] * round(transport_s / self.dt))
        self._requests = deque([np.zeros(2)] * round(s.delay_s / self.dt))
        self._imu: deque[_ImuSample] = deque(maxlen=int(s.gyro_lag_s / self.dt + TICK_EPS) + 1)
        self._rate_dps = 0.0
        self._rate_gain = 1.0 - math.exp(-self.dt / s.gyro_filter_s)
        self._duty = np.zeros(2)
        self._duty_gain = 1.0 - math.exp(-self.dt / s.esc_filter_s)

        x, y, yaw = start
        self.data.qpos[:2] = (x, y)
        self.data.qpos[3:7] = (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))
        mujoco.mj_forward(self.model, self.data)

    def _apply_settings(self, package: BoxPackage) -> None:
        s, m, index = self.settings, self.model, self._index
        plant = package.plant.replace(resistance_ohm=s.resistance_ohm)
        m.actuator_gainprm[:, 0] = self._motor.gain(plant)
        m.actuator_biasprm[:, 2] = self._motor.bias(plant)
        m.geom_friction[index.skid_geoms, 0] = s.skid_mu
        m.geom_friction[self._treads, 0] = s.wheel_mu_slide
        m.geom_friction[self._treads, 1] = s.wheel_mu_torsion
        rails = [i for i in range(m.ngeom) if m.geom(i).name.startswith("rail_")]
        m.geom_friction[rails, 0] = s.rail_mu
        m.geom_solref[:, 0] = s.solref_timeconst

    @property
    def pose(self) -> tuple[float, float, float]:
        r = self._rotation()
        return (
            float(self.data.qpos[0]),
            float(self.data.qpos[1]),
            math.atan2(r[1, 0], r[0, 0]),
        )

    @property
    def wheel_speeds(self) -> np.ndarray:
        return np.array(self.data.qvel[self._index.wheel_dofs])

    def _rotation(self) -> np.ndarray:
        r = np.empty(9)
        mujoco.mju_quat2Mat(r, self.data.qpos[3:7])
        return r.reshape(3, 3)

    def _sense(self) -> _ImuSample:
        r = self._rotation()
        rate = gyro_from_yaw_rate(float((r @ self.data.qvel[3:6])[2]))
        self._rate_dps += self._rate_gain * (rate - self._rate_dps)
        heading = heading_from_yaw(math.atan2(r[1, 0], r[0, 0]))
        self._imu.append(_ImuSample(heading, self._rate_dps, float(r[2, 2])))
        full = len(self._imu) == self._imu.maxlen
        return self._imu[0] if full else self._imu[-1]

    def _request(self, command: DriveCommand, sample: _ImuSample) -> np.ndarray:
        self._sticks.append(command)
        stick = self._sticks.popleft()
        inverted = self._updown.update(sample.up_z)
        a_percent = -100.0 * stick.forward
        mixed = self._mixer.step(
            -a_percent if inverted else a_percent,
            -100.0 * stick.turn,
            sample.heading_deg,
            self.dt,
            upside_down=inverted,
            yaw_rate_dps=sample.yaw_rate_dps,
        )
        return np.array(mixed) * (command.guard if command.armed else 0.0)

    def _volts(self, percent: np.ndarray, pack_v: float) -> np.ndarray:
        s = self.settings
        duty = duty_from_request(percent, s)
        self._duty = self._duty + self._duty_gain * (duty - self._duty)
        volts = self._duty * pack_v
        self._duty = np.where(duty == 0.0, 0.0, self._duty)
        back = self._motor.back_emf_volts(self.wheel_speeds)
        overrun = (back * volts > 0.0) & (np.abs(back) > np.abs(volts))
        driven = np.where(overrun, back + s.overrun_gain * (volts - back), volts)
        return np.where(duty == 0.0, (1.0 - s.neutral_brake_gain) * back, driven)

    def tread_slip(self) -> np.ndarray:
        """Tread surface speed over the floor less the wheel centre's, along the rolling line."""
        r, v = self._rotation(), self.data.qvel
        axle = r[:, 1]
        forward = np.cross(axle, (0.0, 0.0, 1.0))
        forward /= np.linalg.norm(forward)
        swing = np.cross(r @ v[3:6], axle)
        centre = np.array([(v[:3] + y * swing) @ forward for y in self._tread_y])
        return np.asarray(self._tread_radius * (self.wheel_speeds + v[4]) - centre)

    def step(self, command: DriveCommand) -> DriveTick:
        """Sense, mix, gate, delay, drive and set tread grip, then integrate one tick."""
        sample = self._sense()
        request = self._request(command, sample)
        self._requests.append(request)
        self.data.ctrl[:] = volts = self._volts(self._requests.popleft(), command.pack_v)
        grip = tread_grip(self.tread_slip(), self.settings)
        self.model.geom_friction[self._treads, 0] = grip
        mujoco.mj_step(self.model, self.data)
        return DriveTick(sample.yaw_rate_dps, request, self._duty.copy(), volts, grip)
