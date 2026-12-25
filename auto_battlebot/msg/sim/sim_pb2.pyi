from google.protobuf.internal import containers as _containers
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Iterable as _Iterable, Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class StepRequest(_message.Message):
    __slots__ = ("linear_x", "linear_y", "angular_z")
    LINEAR_X_FIELD_NUMBER: _ClassVar[int]
    LINEAR_Y_FIELD_NUMBER: _ClassVar[int]
    ANGULAR_Z_FIELD_NUMBER: _ClassVar[int]
    linear_x: float
    linear_y: float
    angular_z: float
    def __init__(self, linear_x: _Optional[float] = ..., linear_y: _Optional[float] = ..., angular_z: _Optional[float] = ...) -> None: ...

class Pose2D(_message.Message):
    __slots__ = ("x", "y", "yaw")
    X_FIELD_NUMBER: _ClassVar[int]
    Y_FIELD_NUMBER: _ClassVar[int]
    YAW_FIELD_NUMBER: _ClassVar[int]
    x: float
    y: float
    yaw: float
    def __init__(self, x: _Optional[float] = ..., y: _Optional[float] = ..., yaw: _Optional[float] = ...) -> None: ...

class MeasuredPose(_message.Message):
    __slots__ = ("measured", "pose")
    MEASURED_FIELD_NUMBER: _ClassVar[int]
    POSE_FIELD_NUMBER: _ClassVar[int]
    measured: bool
    pose: Pose2D
    def __init__(self, measured: _Optional[bool] = ..., pose: _Optional[_Union[Pose2D, _Mapping]] = ...) -> None: ...

class Measurement(_message.Message):
    __slots__ = ("delivered", "capture_time", "poses")
    DELIVERED_FIELD_NUMBER: _ClassVar[int]
    CAPTURE_TIME_FIELD_NUMBER: _ClassVar[int]
    POSES_FIELD_NUMBER: _ClassVar[int]
    delivered: bool
    capture_time: float
    poses: _containers.RepeatedCompositeFieldContainer[MeasuredPose]
    def __init__(self, delivered: _Optional[bool] = ..., capture_time: _Optional[float] = ..., poses: _Optional[_Iterable[_Union[MeasuredPose, _Mapping]]] = ...) -> None: ...

class StepResponse(_message.Message):
    __slots__ = ("width", "height", "tf_matrix", "fx", "fy", "cx", "cy", "sim_time", "rgb", "depth", "ground_truth", "measurement")
    WIDTH_FIELD_NUMBER: _ClassVar[int]
    HEIGHT_FIELD_NUMBER: _ClassVar[int]
    TF_MATRIX_FIELD_NUMBER: _ClassVar[int]
    FX_FIELD_NUMBER: _ClassVar[int]
    FY_FIELD_NUMBER: _ClassVar[int]
    CX_FIELD_NUMBER: _ClassVar[int]
    CY_FIELD_NUMBER: _ClassVar[int]
    SIM_TIME_FIELD_NUMBER: _ClassVar[int]
    RGB_FIELD_NUMBER: _ClassVar[int]
    DEPTH_FIELD_NUMBER: _ClassVar[int]
    GROUND_TRUTH_FIELD_NUMBER: _ClassVar[int]
    MEASUREMENT_FIELD_NUMBER: _ClassVar[int]
    width: int
    height: int
    tf_matrix: _containers.RepeatedScalarFieldContainer[float]
    fx: float
    fy: float
    cx: float
    cy: float
    sim_time: float
    rgb: bytes
    depth: bytes
    ground_truth: _containers.RepeatedCompositeFieldContainer[Pose2D]
    measurement: Measurement
    def __init__(self, width: _Optional[int] = ..., height: _Optional[int] = ..., tf_matrix: _Optional[_Iterable[float]] = ..., fx: _Optional[float] = ..., fy: _Optional[float] = ..., cx: _Optional[float] = ..., cy: _Optional[float] = ..., sim_time: _Optional[float] = ..., rgb: _Optional[bytes] = ..., depth: _Optional[bytes] = ..., ground_truth: _Optional[_Iterable[_Union[Pose2D, _Mapping]]] = ..., measurement: _Optional[_Union[Measurement, _Mapping]] = ...) -> None: ...
