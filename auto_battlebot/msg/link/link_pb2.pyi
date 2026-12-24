from google.protobuf.internal import enum_type_wrapper as _enum_type_wrapper
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class TunableId(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    TUNABLE_ID_UNSPECIFIED: _ClassVar[TunableId]
    TUNABLE_ID_LEFT_ESC_DEADZONE: _ClassVar[TunableId]
    TUNABLE_ID_RIGHT_ESC_DEADZONE: _ClassVar[TunableId]
TUNABLE_ID_UNSPECIFIED: TunableId
TUNABLE_ID_LEFT_ESC_DEADZONE: TunableId
TUNABLE_ID_RIGHT_ESC_DEADZONE: TunableId

class Command(_message.Message):
    __slots__ = ("seq", "jetson_tx_us", "channel_a", "channel_b")
    SEQ_FIELD_NUMBER: _ClassVar[int]
    JETSON_TX_US_FIELD_NUMBER: _ClassVar[int]
    CHANNEL_A_FIELD_NUMBER: _ClassVar[int]
    CHANNEL_B_FIELD_NUMBER: _ClassVar[int]
    seq: int
    jetson_tx_us: int
    channel_a: float
    channel_b: float
    def __init__(self, seq: _Optional[int] = ..., jetson_tx_us: _Optional[int] = ..., channel_a: _Optional[float] = ..., channel_b: _Optional[float] = ...) -> None: ...

class Imu(_message.Message):
    __slots__ = ("accel_x", "accel_y", "accel_z", "orientation_x", "orientation_y", "orientation_z", "linear_accel_x", "linear_accel_y", "linear_accel_z", "gyro_x", "gyro_y", "imu_calib_sys", "imu_calib_gyro", "imu_calib_accel", "imu_calib_mag")
    ACCEL_X_FIELD_NUMBER: _ClassVar[int]
    ACCEL_Y_FIELD_NUMBER: _ClassVar[int]
    ACCEL_Z_FIELD_NUMBER: _ClassVar[int]
    ORIENTATION_X_FIELD_NUMBER: _ClassVar[int]
    ORIENTATION_Y_FIELD_NUMBER: _ClassVar[int]
    ORIENTATION_Z_FIELD_NUMBER: _ClassVar[int]
    LINEAR_ACCEL_X_FIELD_NUMBER: _ClassVar[int]
    LINEAR_ACCEL_Y_FIELD_NUMBER: _ClassVar[int]
    LINEAR_ACCEL_Z_FIELD_NUMBER: _ClassVar[int]
    GYRO_X_FIELD_NUMBER: _ClassVar[int]
    GYRO_Y_FIELD_NUMBER: _ClassVar[int]
    IMU_CALIB_SYS_FIELD_NUMBER: _ClassVar[int]
    IMU_CALIB_GYRO_FIELD_NUMBER: _ClassVar[int]
    IMU_CALIB_ACCEL_FIELD_NUMBER: _ClassVar[int]
    IMU_CALIB_MAG_FIELD_NUMBER: _ClassVar[int]
    accel_x: float
    accel_y: float
    accel_z: float
    orientation_x: float
    orientation_y: float
    orientation_z: float
    linear_accel_x: float
    linear_accel_y: float
    linear_accel_z: float
    gyro_x: float
    gyro_y: float
    imu_calib_sys: int
    imu_calib_gyro: int
    imu_calib_accel: int
    imu_calib_mag: int
    def __init__(self, accel_x: _Optional[float] = ..., accel_y: _Optional[float] = ..., accel_z: _Optional[float] = ..., orientation_x: _Optional[float] = ..., orientation_y: _Optional[float] = ..., orientation_z: _Optional[float] = ..., linear_accel_x: _Optional[float] = ..., linear_accel_y: _Optional[float] = ..., linear_accel_z: _Optional[float] = ..., gyro_x: _Optional[float] = ..., gyro_y: _Optional[float] = ..., imu_calib_sys: _Optional[int] = ..., imu_calib_gyro: _Optional[int] = ..., imu_calib_accel: _Optional[int] = ..., imu_calib_mag: _Optional[int] = ...) -> None: ...

class MotorGuard(_message.Message):
    __slots__ = ("motor_rise_left", "motor_rise_right", "motor_speed_left", "motor_speed_right", "motor_amps_left", "motor_amps_right", "guard_scale", "guard_gain", "guard_state", "guard_sensors", "stall_flags", "erpm_crc_errors")
    MOTOR_RISE_LEFT_FIELD_NUMBER: _ClassVar[int]
    MOTOR_RISE_RIGHT_FIELD_NUMBER: _ClassVar[int]
    MOTOR_SPEED_LEFT_FIELD_NUMBER: _ClassVar[int]
    MOTOR_SPEED_RIGHT_FIELD_NUMBER: _ClassVar[int]
    MOTOR_AMPS_LEFT_FIELD_NUMBER: _ClassVar[int]
    MOTOR_AMPS_RIGHT_FIELD_NUMBER: _ClassVar[int]
    GUARD_SCALE_FIELD_NUMBER: _ClassVar[int]
    GUARD_GAIN_FIELD_NUMBER: _ClassVar[int]
    GUARD_STATE_FIELD_NUMBER: _ClassVar[int]
    GUARD_SENSORS_FIELD_NUMBER: _ClassVar[int]
    STALL_FLAGS_FIELD_NUMBER: _ClassVar[int]
    ERPM_CRC_ERRORS_FIELD_NUMBER: _ClassVar[int]
    motor_rise_left: float
    motor_rise_right: float
    motor_speed_left: float
    motor_speed_right: float
    motor_amps_left: float
    motor_amps_right: float
    guard_scale: float
    guard_gain: float
    guard_state: int
    guard_sensors: int
    stall_flags: int
    erpm_crc_errors: int
    def __init__(self, motor_rise_left: _Optional[float] = ..., motor_rise_right: _Optional[float] = ..., motor_speed_left: _Optional[float] = ..., motor_speed_right: _Optional[float] = ..., motor_amps_left: _Optional[float] = ..., motor_amps_right: _Optional[float] = ..., guard_scale: _Optional[float] = ..., guard_gain: _Optional[float] = ..., guard_state: _Optional[int] = ..., guard_sensors: _Optional[int] = ..., stall_flags: _Optional[int] = ..., erpm_crc_errors: _Optional[int] = ...) -> None: ...

class EspNowStatus(_message.Message):
    __slots__ = ("espnow_active", "espnow_channel", "espnow_age_ms", "espnow_seq", "jetson_tx_us", "espnow_lq")
    ESPNOW_ACTIVE_FIELD_NUMBER: _ClassVar[int]
    ESPNOW_CHANNEL_FIELD_NUMBER: _ClassVar[int]
    ESPNOW_AGE_MS_FIELD_NUMBER: _ClassVar[int]
    ESPNOW_SEQ_FIELD_NUMBER: _ClassVar[int]
    JETSON_TX_US_FIELD_NUMBER: _ClassVar[int]
    ESPNOW_LQ_FIELD_NUMBER: _ClassVar[int]
    espnow_active: bool
    espnow_channel: int
    espnow_age_ms: int
    espnow_seq: int
    jetson_tx_us: int
    espnow_lq: int
    def __init__(self, espnow_active: _Optional[bool] = ..., espnow_channel: _Optional[int] = ..., espnow_age_ms: _Optional[int] = ..., espnow_seq: _Optional[int] = ..., jetson_tx_us: _Optional[int] = ..., espnow_lq: _Optional[int] = ...) -> None: ...

class Telemetry(_message.Message):
    __slots__ = ("timestamp_ms", "loop_us", "a_percent", "b_percent", "left_cmd", "right_cmd", "yaw_rate", "yaw_rate_cmd", "telemetry_seq", "pid_setpoint", "pid_output", "vbat", "ibat", "imu", "guard", "espnow", "armed", "radio_connected", "autonomy_enabled", "button_state", "flip_switch", "is_upside_down")
    TIMESTAMP_MS_FIELD_NUMBER: _ClassVar[int]
    LOOP_US_FIELD_NUMBER: _ClassVar[int]
    A_PERCENT_FIELD_NUMBER: _ClassVar[int]
    B_PERCENT_FIELD_NUMBER: _ClassVar[int]
    LEFT_CMD_FIELD_NUMBER: _ClassVar[int]
    RIGHT_CMD_FIELD_NUMBER: _ClassVar[int]
    YAW_RATE_FIELD_NUMBER: _ClassVar[int]
    YAW_RATE_CMD_FIELD_NUMBER: _ClassVar[int]
    TELEMETRY_SEQ_FIELD_NUMBER: _ClassVar[int]
    PID_SETPOINT_FIELD_NUMBER: _ClassVar[int]
    PID_OUTPUT_FIELD_NUMBER: _ClassVar[int]
    VBAT_FIELD_NUMBER: _ClassVar[int]
    IBAT_FIELD_NUMBER: _ClassVar[int]
    IMU_FIELD_NUMBER: _ClassVar[int]
    GUARD_FIELD_NUMBER: _ClassVar[int]
    ESPNOW_FIELD_NUMBER: _ClassVar[int]
    ARMED_FIELD_NUMBER: _ClassVar[int]
    RADIO_CONNECTED_FIELD_NUMBER: _ClassVar[int]
    AUTONOMY_ENABLED_FIELD_NUMBER: _ClassVar[int]
    BUTTON_STATE_FIELD_NUMBER: _ClassVar[int]
    FLIP_SWITCH_FIELD_NUMBER: _ClassVar[int]
    IS_UPSIDE_DOWN_FIELD_NUMBER: _ClassVar[int]
    timestamp_ms: int
    loop_us: int
    a_percent: float
    b_percent: float
    left_cmd: float
    right_cmd: float
    yaw_rate: float
    yaw_rate_cmd: float
    telemetry_seq: int
    pid_setpoint: float
    pid_output: float
    vbat: float
    ibat: float
    imu: Imu
    guard: MotorGuard
    espnow: EspNowStatus
    armed: bool
    radio_connected: bool
    autonomy_enabled: bool
    button_state: bool
    flip_switch: int
    is_upside_down: bool
    def __init__(self, timestamp_ms: _Optional[int] = ..., loop_us: _Optional[int] = ..., a_percent: _Optional[float] = ..., b_percent: _Optional[float] = ..., left_cmd: _Optional[float] = ..., right_cmd: _Optional[float] = ..., yaw_rate: _Optional[float] = ..., yaw_rate_cmd: _Optional[float] = ..., telemetry_seq: _Optional[int] = ..., pid_setpoint: _Optional[float] = ..., pid_output: _Optional[float] = ..., vbat: _Optional[float] = ..., ibat: _Optional[float] = ..., imu: _Optional[_Union[Imu, _Mapping]] = ..., guard: _Optional[_Union[MotorGuard, _Mapping]] = ..., espnow: _Optional[_Union[EspNowStatus, _Mapping]] = ..., armed: _Optional[bool] = ..., radio_connected: _Optional[bool] = ..., autonomy_enabled: _Optional[bool] = ..., button_state: _Optional[bool] = ..., flip_switch: _Optional[int] = ..., is_upside_down: _Optional[bool] = ...) -> None: ...

class TunableSet(_message.Message):
    __slots__ = ("id", "value")
    ID_FIELD_NUMBER: _ClassVar[int]
    VALUE_FIELD_NUMBER: _ClassVar[int]
    id: TunableId
    value: float
    def __init__(self, id: _Optional[_Union[TunableId, str]] = ..., value: _Optional[float] = ...) -> None: ...

class LinkStats(_message.Message):
    __slots__ = ("sent", "acked", "failed", "last_rtt_us", "channel", "robot_known")
    SENT_FIELD_NUMBER: _ClassVar[int]
    ACKED_FIELD_NUMBER: _ClassVar[int]
    FAILED_FIELD_NUMBER: _ClassVar[int]
    LAST_RTT_US_FIELD_NUMBER: _ClassVar[int]
    CHANNEL_FIELD_NUMBER: _ClassVar[int]
    ROBOT_KNOWN_FIELD_NUMBER: _ClassVar[int]
    sent: int
    acked: int
    failed: int
    last_rtt_us: int
    channel: int
    robot_known: bool
    def __init__(self, sent: _Optional[int] = ..., acked: _Optional[int] = ..., failed: _Optional[int] = ..., last_rtt_us: _Optional[int] = ..., channel: _Optional[int] = ..., robot_known: _Optional[bool] = ...) -> None: ...
