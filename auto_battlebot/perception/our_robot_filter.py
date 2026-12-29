"""Mirror of the KalmanMotionEstimator arm that tracks our own robot, gyro fusion included."""

from __future__ import annotations

import math
from collections import deque
from collections.abc import Sequence
from dataclasses import dataclass, field, replace

import numpy as np

from auto_battlebot.control.plant import (
    SUBSTEP_S,
    PlantParams,
    PlantState,
    integrate_step,
    steady_state,
)

COMMAND_CAPACITY = 256
YAW_RATE_CAPACITY = 128
MAX_INTEGRATION_STEP_S = 1.0
DESIGN_HORIZON_S = 0.4
JACOBIAN_STEP = 1e-6
NEVER = -math.inf
X, Y, THETA, V, W = range(5)
N = 5


@dataclass(frozen=True)
class PlantNoise:
    """JigPlantNoiseParams, with the C++ defaults."""

    q_along: float = 0.37125
    q_cross: float = 0.351167
    q_heading: float = 0.0
    scale_factor: float = 0.541056
    heading_scale_factor: float = 1.7783
    heading_random_walk: float = 0.0703417
    delay_jitter_s: float = 0.0


@dataclass(frozen=True)
class OurRobotFilterConfig:
    """The KalmanMotionEstimatorConfiguration fields our robot's arm reads."""

    plant: PlantParams
    plant_noise: PlantNoise = field(default_factory=PlantNoise)
    keypoint_position_sigma_m: float = 0.03
    keypoint_heading_sigma_rad: float = 0.15
    gate_nis: float = 11.83
    reinit_after_rejects: int = 5
    initial_velocity_sigma: float = 3.0
    covariance_floor: float = 1e-6
    max_coast_s: float = 0.4
    max_position_sigma_m: float = 1.0
    speed_measurement_min_dt_s: float = 0.08
    speed_measurement_max_dt_s: float = 0.25
    speed_position_sigma_m: float = 0.0035
    speed_sigma_floor_mps: float = 0.25
    speed_gate_nis: float = 400.0
    heading_flip_reinit_count: int = 3
    gyro_delay_s: float = 0.028
    gyro_max_age_s: float = 0.1
    gyro_yaw_rate_sigma: float = 0.1
    gyro_yaw_accel_psd: float = 100.0


@dataclass(frozen=True)
class YawRateSample:
    """One gyro reading: counter-clockwise rad/s, and how long before the call it was taken."""

    age_s: float
    ccw_radps: float


@dataclass(frozen=True)
class KeypointFix:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class RenderedPose:
    """What render_our_ekf writes into RobotDescription."""

    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    omega: float
    position_sigma_m: float


@dataclass
class OurTrack:
    state: np.ndarray
    covariance: np.ndarray
    stamp: float
    last_measured_stamp: float
    speed_ref: KeypointFix | None
    speed_ref_stamp: float
    consecutive_rejects: int = 0
    consecutive_heading_flips: int = 0
    last_yaw_rate_stamp: float = NEVER

    def copy(self) -> OurTrack:
        return replace(self, state=self.state.copy(), covariance=self.covariance.copy())


def wrap_angle(angle: float) -> float:
    wrapped = math.atan2(math.sin(angle), math.cos(angle))
    return math.pi if wrapped <= -math.pi else wrapped


def gyro_held_plant(params: PlantParams) -> PlantParams:
    """The same plant with a yaw rate no command can change."""
    return params.replace(tau_ang_a=math.inf, tau_ang_d=math.inf)


def ekf_update(
    state: np.ndarray,
    covariance: np.ndarray,
    innovation: np.ndarray,
    observation: np.ndarray,
    noise: np.ndarray,
    gate_nis: float,
    covariance_floor: float,
) -> bool:
    """ekf::ekf_update in place; False when the gate rejects the innovation."""
    innovation_covariance = observation @ covariance @ observation.T + noise
    inverse = np.linalg.inv(innovation_covariance)
    if gate_nis > 0.0 and float(innovation @ inverse @ innovation) > gate_nis:
        return False
    gain = covariance @ observation.T @ inverse
    state += gain @ innovation
    state[THETA] = wrap_angle(float(state[THETA]))
    keep = np.eye(N) - gain @ observation
    updated = keep @ covariance @ keep.T + gain @ noise @ gain.T
    covariance[:] = 0.5 * (updated + updated.T)
    diagonal = np.diag_indices(N)
    covariance[diagonal] = np.maximum(covariance[diagonal], covariance_floor)
    return True


class OurRobotFilter:
    """One track of our own robot."""

    def __init__(
        self,
        config: OurRobotFilterConfig,
        field_half_extent: tuple[float, float] | None = None,
        margin: float = 0.0,
    ) -> None:
        self.config = config
        self.bounds = (
            None
            if field_half_extent is None
            else (field_half_extent[0] + margin, field_half_extent[1] + margin)
        )
        self.gyro_plant = gyro_held_plant(config.plant)
        self.gyro_noise = replace(config.plant_noise, q_heading=config.gyro_yaw_accel_psd)
        self.commands: deque[tuple[float, float, float]] = deque(maxlen=COMMAND_CAPACITY)
        self.yaw_rates: deque[tuple[float, float]] = deque(maxlen=YAW_RATE_CAPACITY)
        self.track: OurTrack | None = None

    def predict(
        self,
        now: float,
        forward: float,
        yaw: float,
        yaw_rate_samples: Sequence[YawRateSample] = (),
    ) -> None:
        if not self.commands or now >= self.commands[-1][0]:
            self.commands.append((now, forward, yaw))
        for sample in yaw_rate_samples:
            stamp = now - sample.age_s - self.config.gyro_delay_s
            if not self.yaw_rates or stamp > self.yaw_rates[-1][0]:
                self.yaw_rates.append((stamp, sample.ccw_radps))

    def update(self, stamp: float, fix: KeypointFix | None) -> RenderedPose | None:
        if fix is not None:
            if self.track is None:
                self.track = self._new_track(fix, stamp)
            else:
                self._advance(self.track, stamp)
                self._correct(self.track, stamp, fix)
        elif self.track is not None:
            self._advance(self.track, stamp)
        if self.track is None:
            return None
        if self._position_sigma(self.track) > self.config.max_position_sigma_m:
            self.track = None
            return None
        return self._render(self.track, self.track.state, self.track.stamp)

    def coast(self, now: float) -> RenderedPose | None:
        if self.track is None:
            return None
        target = now + self.config.plant.delay_s
        ahead = self.track.copy()
        self._advance(ahead, target)
        return self._render(self.track, ahead.state, target)

    def _new_track(self, fix: KeypointFix, stamp: float) -> OurTrack:
        cfg = self.config
        return OurTrack(
            state=np.array([fix.x, fix.y, fix.yaw, 0.0, 0.0]),
            covariance=np.diag(
                [
                    cfg.keypoint_position_sigma_m**2,
                    cfg.keypoint_position_sigma_m**2,
                    cfg.keypoint_heading_sigma_rad**2,
                    cfg.initial_velocity_sigma**2,
                    cfg.plant.k_ang**2,
                ]
            ),
            stamp=stamp,
            last_measured_stamp=stamp,
            speed_ref=fix,
            speed_ref_stamp=stamp,
        )

    def _advance(self, track: OurTrack, target: float) -> None:
        """Propagate to ``target``, applying each gyro sample at its own stamp on the way."""
        oldest_usable = track.stamp - self.config.gyro_max_age_s
        after = max(track.last_yaw_rate_stamp, oldest_usable)
        for stamp, rate in [s for s in self.yaw_rates if after < s[0] <= target]:
            self._propagate(track, stamp)
            self._fuse_yaw_rate(track, stamp, rate)
        self._propagate(track, target)

    def _yaw_rate_held_until(self, track: OurTrack) -> float:
        return track.last_yaw_rate_stamp + self.config.gyro_max_age_s

    def _propagate(self, track: OurTrack, target: float) -> None:
        held_until = self._yaw_rate_held_until(track)
        if track.stamp < held_until:
            self._integrate(track, min(target, held_until), self.gyro_plant, self.gyro_noise)
        self._integrate(track, target, self.config.plant, self.config.plant_noise)

    def _fuse_yaw_rate(self, track: OurTrack, stamp: float, rate: float) -> None:
        cfg = self.config
        if self._yaw_rate_held_until(track) <= track.stamp:
            track.covariance[W, :] = 0.0
            track.covariance[:, W] = 0.0
            track.covariance[W, W] = cfg.plant.k_ang**2
        lateness = max(0.0, track.stamp - stamp)
        variance = cfg.gyro_yaw_rate_sigma**2 + cfg.gyro_yaw_accel_psd * lateness
        observation = np.zeros((1, N))
        observation[0, W] = 1.0
        ekf_update(
            track.state,
            track.covariance,
            np.array([rate - track.state[W]]),
            observation,
            np.array([[variance]]),
            0.0,
            cfg.covariance_floor,
        )
        track.last_yaw_rate_stamp = stamp

    def _command_at(self, stamp: float) -> tuple[float, float]:
        for when, forward, yaw in reversed(self.commands):
            if when <= stamp:
                return forward, yaw
        return 0.0, 0.0

    def _rollout(self, start: np.ndarray, params: PlantParams, t0: float, t1: float) -> np.ndarray:
        """JigPlantModel::propagate_unwrapped over the columns of ``start``."""
        span = t1 - t0
        substeps = max(1, math.floor(span / SUBSTEP_S + 0.5))
        sub_dt = span / substeps
        state = PlantState(*start)
        for step in range(substeps):
            forward, yaw = self._command_at(t0 + step * sub_dt - params.delay_s)
            v_target, w_target = steady_state(np.array(forward), np.array(yaw), params)
            state = integrate_step(state, v_target, w_target, sub_dt, params)
        return np.stack(
            [np.asarray(row) for row in (state.x, state.y, state.theta, state.v, state.w)]
        )

    def _integrate(
        self, track: OurTrack, target: float, params: PlantParams, noise: PlantNoise
    ) -> None:
        total = target - track.stamp
        if total <= 0.0:
            return
        dt = min(total, MAX_INTEGRATION_STEP_S)
        allowed = max(0.0, self.config.max_coast_s - (track.stamp - track.last_measured_stamp))
        move = 0.0 if total > MAX_INTEGRATION_STEP_S else min(dt, allowed)
        jacobian = np.eye(N)
        if move > 0.0:
            centre = track.state[:, None]
            plus = centre + JACOBIAN_STEP * np.eye(N)
            minus = centre - JACOBIAN_STEP * np.eye(N)
            out = self._rollout(
                np.hstack([centre, plus, minus]), params, track.stamp, track.stamp + move
            )
            realized = np.diag(plus) - np.diag(minus)
            jacobian = (out[:, 1 : N + 1] - out[:, N + 1 :]) / realized
            track.state = out[:, 0]
            track.state[THETA] = wrap_angle(float(track.state[THETA]))
        propagated = jacobian @ track.covariance @ jacobian.T + process_noise(
            track.state, noise, dt
        )
        track.covariance = 0.5 * (propagated + propagated.T)
        track.stamp = target

    def _correct(self, track: OurTrack, stamp: float, fix: KeypointFix) -> None:
        cfg = self.config
        has_heading = abs(wrap_angle(fix.yaw - float(track.state[THETA]))) <= math.pi / 2.0
        if has_heading:
            track.consecutive_heading_flips = 0
        else:
            track.consecutive_heading_flips += 1
            if (
                track.stamp < self._yaw_rate_held_until(track)
                and track.consecutive_heading_flips >= cfg.heading_flip_reinit_count
            ):
                self._reinit_heading(track, fix.yaw)
                has_heading = True

        speed = self._speed_measurement(track, stamp, fix) if has_heading else None
        rows = [X, Y, THETA] if has_heading else [X, Y]
        measured = np.array([fix.x, fix.y, fix.yaw])[rows]
        innovation = measured - track.state[rows]
        if has_heading:
            innovation[2] = wrap_angle(float(innovation[2]))
        position_variance = cfg.keypoint_position_sigma_m**2
        variances = [position_variance, position_variance, cfg.keypoint_heading_sigma_rad**2]
        accepted = ekf_update(
            track.state,
            track.covariance,
            innovation,
            np.eye(N)[rows],
            np.diag(variances[: len(rows)]),
            cfg.gate_nis,
            cfg.covariance_floor,
        )
        if not accepted:
            track.consecutive_rejects += 1
            if track.consecutive_rejects >= cfg.reinit_after_rejects:
                self.track = self._new_track(fix, stamp)
            return
        if speed is not None:
            measured_speed, speed_variance = speed
            ekf_update(
                track.state,
                track.covariance,
                np.array([measured_speed - track.state[V]]),
                np.eye(N)[[V]],
                np.array([[speed_variance]]),
                cfg.speed_gate_nis,
                cfg.covariance_floor,
            )
        track.last_measured_stamp = stamp
        track.consecutive_rejects = 0
        if speed is not None or track.speed_ref is None:
            track.speed_ref = fix
            track.speed_ref_stamp = stamp

    def _reinit_heading(self, track: OurTrack, yaw: float) -> None:
        track.state[THETA] = wrap_angle(yaw)
        track.covariance[THETA, :] = 0.0
        track.covariance[:, THETA] = 0.0
        track.covariance[THETA, THETA] = self.config.keypoint_heading_sigma_rad**2
        track.consecutive_heading_flips = 0

    def _speed_measurement(
        self, track: OurTrack, stamp: float, fix: KeypointFix
    ) -> tuple[float, float] | None:
        cfg = self.config
        reference = track.speed_ref
        if reference is None:
            return None
        dt = stamp - track.speed_ref_stamp
        if dt > cfg.speed_measurement_max_dt_s:
            track.speed_ref = None
            return None
        if dt < cfg.speed_measurement_min_dt_s:
            return None
        mid_yaw = reference.yaw + 0.5 * wrap_angle(fix.yaw - reference.yaw)
        dx, dy = fix.x - reference.x, fix.y - reference.y
        speed = (dx * math.cos(mid_yaw) + dy * math.sin(mid_yaw)) / dt
        variance = max(
            cfg.speed_sigma_floor_mps**2, 2.0 * cfg.speed_position_sigma_m**2 / (dt * dt)
        )
        return speed, variance

    @staticmethod
    def _position_sigma(track: OurTrack) -> float:
        return math.sqrt(max(0.0, float(np.linalg.eigvalsh(track.covariance[:2, :2])[-1])))

    def _render(self, track: OurTrack, state: np.ndarray, stamp: float) -> RenderedPose:
        x, y, yaw, v, w = (float(value) for value in state)
        if self.bounds is not None:
            x = min(max(x, -self.bounds[0]), self.bounds[0])
            y = min(max(y, -self.bounds[1]), self.bounds[1])
        moving = stamp - track.last_measured_stamp < self.config.max_coast_s
        if not moving:
            v = w = 0.0
        return RenderedPose(
            x=x,
            y=y,
            yaw=yaw,
            vx=v * math.cos(yaw),
            vy=v * math.sin(yaw),
            omega=w,
            position_sigma_m=self._position_sigma(track),
        )


def process_noise(state: np.ndarray, noise: PlantNoise, dt: float) -> np.ndarray:
    """JigPlantModel::process_noise."""
    v, w = float(state[V]), float(state[W])
    jitter = noise.delay_jitter_s * v
    along = (
        noise.q_along * dt * dt / 3.0
        + (noise.scale_factor * v) ** 2 * DESIGN_HORIZON_S
        + jitter * jitter / DESIGN_HORIZON_S
    )
    cross = noise.q_cross * DESIGN_HORIZON_S * DESIGN_HORIZON_S / 3.0
    heading = (
        noise.heading_random_walk
        + (noise.heading_scale_factor * w) ** 2 * DESIGN_HORIZON_S
        + noise.q_heading * dt * dt / 3.0
    )
    c, s = math.cos(state[THETA]), math.sin(state[THETA])
    out = np.zeros((N, N))
    out[X, X] = (c * c * along + s * s * cross) * dt
    out[Y, Y] = (s * s * along + c * c * cross) * dt
    out[X, Y] = out[Y, X] = c * s * (along - cross) * dt
    out[X, V] = out[V, X] = c * noise.q_along * dt * dt / 2.0
    out[Y, V] = out[V, Y] = s * noise.q_along * dt * dt / 2.0
    out[THETA, THETA] = heading * dt
    out[THETA, W] = out[W, THETA] = noise.q_heading * dt * dt / 2.0
    out[V, V] = noise.q_along * dt
    out[W, W] = noise.q_heading * dt
    return out
