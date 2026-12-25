from auto_battlebot.msg import camera_pb2 as _camera_pb2
from auto_battlebot.msg import common_pb2 as _common_pb2
from auto_battlebot.msg import topic_pb2 as _topic_pb2
from google.protobuf.internal import containers as _containers
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Iterable as _Iterable, Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class System(_message.Message):
    __slots__ = ("camera_ok", "transmitter_connected", "transmitter_receiving", "loop_rate_hz", "initialized", "selected_opponent_count", "autonomy_enabled", "camera_recording", "mcap_recording", "jetson_temperature_c", "compute_mode", "uptime_s", "autonomy_switch_on", "autonomy_on_s", "mcap_file_s", "behavior_mode", "auto_tracking")
    CAMERA_OK_FIELD_NUMBER: _ClassVar[int]
    TRANSMITTER_CONNECTED_FIELD_NUMBER: _ClassVar[int]
    TRANSMITTER_RECEIVING_FIELD_NUMBER: _ClassVar[int]
    LOOP_RATE_HZ_FIELD_NUMBER: _ClassVar[int]
    INITIALIZED_FIELD_NUMBER: _ClassVar[int]
    SELECTED_OPPONENT_COUNT_FIELD_NUMBER: _ClassVar[int]
    AUTONOMY_ENABLED_FIELD_NUMBER: _ClassVar[int]
    CAMERA_RECORDING_FIELD_NUMBER: _ClassVar[int]
    MCAP_RECORDING_FIELD_NUMBER: _ClassVar[int]
    JETSON_TEMPERATURE_C_FIELD_NUMBER: _ClassVar[int]
    COMPUTE_MODE_FIELD_NUMBER: _ClassVar[int]
    UPTIME_S_FIELD_NUMBER: _ClassVar[int]
    AUTONOMY_SWITCH_ON_FIELD_NUMBER: _ClassVar[int]
    AUTONOMY_ON_S_FIELD_NUMBER: _ClassVar[int]
    MCAP_FILE_S_FIELD_NUMBER: _ClassVar[int]
    BEHAVIOR_MODE_FIELD_NUMBER: _ClassVar[int]
    AUTO_TRACKING_FIELD_NUMBER: _ClassVar[int]
    camera_ok: bool
    transmitter_connected: bool
    transmitter_receiving: bool
    loop_rate_hz: float
    initialized: bool
    selected_opponent_count: int
    autonomy_enabled: bool
    camera_recording: bool
    mcap_recording: bool
    jetson_temperature_c: float
    compute_mode: str
    uptime_s: float
    autonomy_switch_on: bool
    autonomy_on_s: float
    mcap_file_s: float
    behavior_mode: _common_pb2.BehaviorMode
    auto_tracking: bool
    def __init__(self, camera_ok: _Optional[bool] = ..., transmitter_connected: _Optional[bool] = ..., transmitter_receiving: _Optional[bool] = ..., loop_rate_hz: _Optional[float] = ..., initialized: _Optional[bool] = ..., selected_opponent_count: _Optional[int] = ..., autonomy_enabled: _Optional[bool] = ..., camera_recording: _Optional[bool] = ..., mcap_recording: _Optional[bool] = ..., jetson_temperature_c: _Optional[float] = ..., compute_mode: _Optional[str] = ..., uptime_s: _Optional[float] = ..., autonomy_switch_on: _Optional[bool] = ..., autonomy_on_s: _Optional[float] = ..., mcap_file_s: _Optional[float] = ..., behavior_mode: _Optional[_Union[_common_pb2.BehaviorMode, str]] = ..., auto_tracking: _Optional[bool] = ...) -> None: ...

class LabelColor(_message.Message):
    __slots__ = ("label", "color")
    LABEL_FIELD_NUMBER: _ClassVar[int]
    COLOR_FIELD_NUMBER: _ClassVar[int]
    label: str
    color: str
    def __init__(self, label: _Optional[str] = ..., color: _Optional[str] = ...) -> None: ...

class App(_message.Message):
    __slots__ = ("available_profiles", "current_profile", "max_loop_rate_hz", "rate_fail_threshold", "rate_fail_duration_sec", "label_colors", "version")
    AVAILABLE_PROFILES_FIELD_NUMBER: _ClassVar[int]
    CURRENT_PROFILE_FIELD_NUMBER: _ClassVar[int]
    MAX_LOOP_RATE_HZ_FIELD_NUMBER: _ClassVar[int]
    RATE_FAIL_THRESHOLD_FIELD_NUMBER: _ClassVar[int]
    RATE_FAIL_DURATION_SEC_FIELD_NUMBER: _ClassVar[int]
    LABEL_COLORS_FIELD_NUMBER: _ClassVar[int]
    VERSION_FIELD_NUMBER: _ClassVar[int]
    available_profiles: _containers.RepeatedScalarFieldContainer[str]
    current_profile: str
    max_loop_rate_hz: float
    rate_fail_threshold: float
    rate_fail_duration_sec: float
    label_colors: _containers.RepeatedCompositeFieldContainer[LabelColor]
    version: str
    def __init__(self, available_profiles: _Optional[_Iterable[str]] = ..., current_profile: _Optional[str] = ..., max_loop_rate_hz: _Optional[float] = ..., rate_fail_threshold: _Optional[float] = ..., rate_fail_duration_sec: _Optional[float] = ..., label_colors: _Optional[_Iterable[_Union[LabelColor, _Mapping]]] = ..., version: _Optional[str] = ...) -> None: ...

class ResolvedConfigField(_message.Message):
    __slots__ = ("section", "key", "value", "source")
    SECTION_FIELD_NUMBER: _ClassVar[int]
    KEY_FIELD_NUMBER: _ClassVar[int]
    VALUE_FIELD_NUMBER: _ClassVar[int]
    SOURCE_FIELD_NUMBER: _ClassVar[int]
    section: str
    key: str
    value: str
    source: str
    def __init__(self, section: _Optional[str] = ..., key: _Optional[str] = ..., value: _Optional[str] = ..., source: _Optional[str] = ...) -> None: ...

class ResolvedConfig(_message.Message):
    __slots__ = ("profile", "fields")
    PROFILE_FIELD_NUMBER: _ClassVar[int]
    FIELDS_FIELD_NUMBER: _ClassVar[int]
    profile: str
    fields: _containers.RepeatedCompositeFieldContainer[ResolvedConfigField]
    def __init__(self, profile: _Optional[str] = ..., fields: _Optional[_Iterable[_Union[ResolvedConfigField, _Mapping]]] = ...) -> None: ...

class Sticks(_message.Message):
    __slots__ = ("linear", "angular")
    LINEAR_FIELD_NUMBER: _ClassVar[int]
    ANGULAR_FIELD_NUMBER: _ClassVar[int]
    linear: float
    angular: float
    def __init__(self, linear: _Optional[float] = ..., angular: _Optional[float] = ...) -> None: ...

class TrackedRobot(_message.Message):
    __slots__ = ("id", "label", "ours", "x", "y", "yaw", "image")
    ID_FIELD_NUMBER: _ClassVar[int]
    LABEL_FIELD_NUMBER: _ClassVar[int]
    OURS_FIELD_NUMBER: _ClassVar[int]
    X_FIELD_NUMBER: _ClassVar[int]
    Y_FIELD_NUMBER: _ClassVar[int]
    YAW_FIELD_NUMBER: _ClassVar[int]
    IMAGE_FIELD_NUMBER: _ClassVar[int]
    id: str
    label: str
    ours: bool
    x: float
    y: float
    yaw: float
    image: _common_pb2.ImagePoint
    def __init__(self, id: _Optional[str] = ..., label: _Optional[str] = ..., ours: _Optional[bool] = ..., x: _Optional[float] = ..., y: _Optional[float] = ..., yaw: _Optional[float] = ..., image: _Optional[_Union[_common_pb2.ImagePoint, _Mapping]] = ...) -> None: ...

class Target(_message.Message):
    __slots__ = ("from_x", "from_y", "from_image", "x", "y", "label", "mode", "image", "manual")
    FROM_X_FIELD_NUMBER: _ClassVar[int]
    FROM_Y_FIELD_NUMBER: _ClassVar[int]
    FROM_IMAGE_FIELD_NUMBER: _ClassVar[int]
    X_FIELD_NUMBER: _ClassVar[int]
    Y_FIELD_NUMBER: _ClassVar[int]
    LABEL_FIELD_NUMBER: _ClassVar[int]
    MODE_FIELD_NUMBER: _ClassVar[int]
    IMAGE_FIELD_NUMBER: _ClassVar[int]
    MANUAL_FIELD_NUMBER: _ClassVar[int]
    from_x: float
    from_y: float
    from_image: _common_pb2.ImagePoint
    x: float
    y: float
    label: str
    mode: _common_pb2.BehaviorMode
    image: _common_pb2.ImagePoint
    manual: bool
    def __init__(self, from_x: _Optional[float] = ..., from_y: _Optional[float] = ..., from_image: _Optional[_Union[_common_pb2.ImagePoint, _Mapping]] = ..., x: _Optional[float] = ..., y: _Optional[float] = ..., label: _Optional[str] = ..., mode: _Optional[_Union[_common_pb2.BehaviorMode, str]] = ..., image: _Optional[_Union[_common_pb2.ImagePoint, _Mapping]] = ..., manual: _Optional[bool] = ...) -> None: ...

class ImagePolyline(_message.Message):
    __slots__ = ("points",)
    POINTS_FIELD_NUMBER: _ClassVar[int]
    points: _containers.RepeatedCompositeFieldContainer[_common_pb2.ImagePoint]
    def __init__(self, points: _Optional[_Iterable[_Union[_common_pb2.ImagePoint, _Mapping]]] = ...) -> None: ...

class Tracks(_message.Message):
    __slots__ = ("our_robot_seen", "opponents_seen", "field_x", "field_y", "robots", "field_outline", "camera_marker", "target")
    OUR_ROBOT_SEEN_FIELD_NUMBER: _ClassVar[int]
    OPPONENTS_SEEN_FIELD_NUMBER: _ClassVar[int]
    FIELD_X_FIELD_NUMBER: _ClassVar[int]
    FIELD_Y_FIELD_NUMBER: _ClassVar[int]
    ROBOTS_FIELD_NUMBER: _ClassVar[int]
    FIELD_OUTLINE_FIELD_NUMBER: _ClassVar[int]
    CAMERA_MARKER_FIELD_NUMBER: _ClassVar[int]
    TARGET_FIELD_NUMBER: _ClassVar[int]
    our_robot_seen: bool
    opponents_seen: int
    field_x: float
    field_y: float
    robots: _containers.RepeatedCompositeFieldContainer[TrackedRobot]
    field_outline: _containers.RepeatedCompositeFieldContainer[ImagePolyline]
    camera_marker: _containers.RepeatedCompositeFieldContainer[_common_pb2.ImagePoint]
    target: Target
    def __init__(self, our_robot_seen: _Optional[bool] = ..., opponents_seen: _Optional[int] = ..., field_x: _Optional[float] = ..., field_y: _Optional[float] = ..., robots: _Optional[_Iterable[_Union[TrackedRobot, _Mapping]]] = ..., field_outline: _Optional[_Iterable[_Union[ImagePolyline, _Mapping]]] = ..., camera_marker: _Optional[_Iterable[_Union[_common_pb2.ImagePoint, _Mapping]]] = ..., target: _Optional[_Union[Target, _Mapping]] = ...) -> None: ...

class CommandAck(_message.Message):
    __slots__ = ("seq", "topic", "accepted", "message")
    SEQ_FIELD_NUMBER: _ClassVar[int]
    TOPIC_FIELD_NUMBER: _ClassVar[int]
    ACCEPTED_FIELD_NUMBER: _ClassVar[int]
    MESSAGE_FIELD_NUMBER: _ClassVar[int]
    seq: int
    topic: str
    accepted: bool
    message: str
    def __init__(self, seq: _Optional[int] = ..., topic: _Optional[str] = ..., accepted: _Optional[bool] = ..., message: _Optional[str] = ...) -> None: ...

class Network(_message.Message):
    __slots__ = ("hostname", "cable_address", "wifi_interface", "wifi_address", "wifi_access")
    HOSTNAME_FIELD_NUMBER: _ClassVar[int]
    CABLE_ADDRESS_FIELD_NUMBER: _ClassVar[int]
    WIFI_INTERFACE_FIELD_NUMBER: _ClassVar[int]
    WIFI_ADDRESS_FIELD_NUMBER: _ClassVar[int]
    WIFI_ACCESS_FIELD_NUMBER: _ClassVar[int]
    hostname: str
    cable_address: str
    wifi_interface: str
    wifi_address: str
    wifi_access: bool
    def __init__(self, hostname: _Optional[str] = ..., cable_address: _Optional[str] = ..., wifi_interface: _Optional[str] = ..., wifi_address: _Optional[str] = ..., wifi_access: _Optional[bool] = ...) -> None: ...

class Battery(_message.Message):
    __slots__ = ("valid", "percent", "bus_voltage_v", "current_a", "charging")
    VALID_FIELD_NUMBER: _ClassVar[int]
    PERCENT_FIELD_NUMBER: _ClassVar[int]
    BUS_VOLTAGE_V_FIELD_NUMBER: _ClassVar[int]
    CURRENT_A_FIELD_NUMBER: _ClassVar[int]
    CHARGING_FIELD_NUMBER: _ClassVar[int]
    valid: bool
    percent: float
    bus_voltage_v: float
    current_a: float
    charging: bool
    def __init__(self, valid: _Optional[bool] = ..., percent: _Optional[float] = ..., bus_voltage_v: _Optional[float] = ..., current_a: _Optional[float] = ..., charging: _Optional[bool] = ...) -> None: ...

class CameraSettings(_message.Message):
    __slots__ = ("supported", "profiles", "active_profile", "modified", "settings", "limits")
    SUPPORTED_FIELD_NUMBER: _ClassVar[int]
    PROFILES_FIELD_NUMBER: _ClassVar[int]
    ACTIVE_PROFILE_FIELD_NUMBER: _ClassVar[int]
    MODIFIED_FIELD_NUMBER: _ClassVar[int]
    SETTINGS_FIELD_NUMBER: _ClassVar[int]
    LIMITS_FIELD_NUMBER: _ClassVar[int]
    supported: bool
    profiles: _containers.RepeatedScalarFieldContainer[str]
    active_profile: str
    modified: bool
    settings: _camera_pb2.CameraSettings
    limits: _camera_pb2.CameraSettingLimits
    def __init__(self, supported: _Optional[bool] = ..., profiles: _Optional[_Iterable[str]] = ..., active_profile: _Optional[str] = ..., modified: _Optional[bool] = ..., settings: _Optional[_Union[_camera_pb2.CameraSettings, _Mapping]] = ..., limits: _Optional[_Union[_camera_pb2.CameraSettingLimits, _Mapping]] = ...) -> None: ...
