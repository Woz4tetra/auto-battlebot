from google.protobuf.internal import containers as _containers
from google.protobuf.internal import enum_type_wrapper as _enum_type_wrapper
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Iterable as _Iterable, Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class ImageFormat(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    IMAGE_FORMAT_UNSPECIFIED: _ClassVar[ImageFormat]
    IMAGE_FORMAT_JPEG: _ClassVar[ImageFormat]
    IMAGE_FORMAT_RAW: _ClassVar[ImageFormat]
IMAGE_FORMAT_UNSPECIFIED: ImageFormat
IMAGE_FORMAT_JPEG: ImageFormat
IMAGE_FORMAT_RAW: ImageFormat

class FloorBoard(_message.Message):
    __slots__ = ("cols", "rows", "marker_size", "marker_sep", "first_id")
    COLS_FIELD_NUMBER: _ClassVar[int]
    ROWS_FIELD_NUMBER: _ClassVar[int]
    MARKER_SIZE_FIELD_NUMBER: _ClassVar[int]
    MARKER_SEP_FIELD_NUMBER: _ClassVar[int]
    FIRST_ID_FIELD_NUMBER: _ClassVar[int]
    cols: int
    rows: int
    marker_size: float
    marker_sep: float
    first_id: int
    def __init__(self, cols: _Optional[int] = ..., rows: _Optional[int] = ..., marker_size: _Optional[float] = ..., marker_sep: _Optional[float] = ..., first_id: _Optional[int] = ...) -> None: ...

class Metadata(_message.Message):
    __slots__ = ("t", "camera_matrix", "dist_coeffs", "image_width", "image_height", "tag_size", "tag_id", "yaw_offset_deg", "floor", "image_format", "clock")
    T_FIELD_NUMBER: _ClassVar[int]
    CAMERA_MATRIX_FIELD_NUMBER: _ClassVar[int]
    DIST_COEFFS_FIELD_NUMBER: _ClassVar[int]
    IMAGE_WIDTH_FIELD_NUMBER: _ClassVar[int]
    IMAGE_HEIGHT_FIELD_NUMBER: _ClassVar[int]
    TAG_SIZE_FIELD_NUMBER: _ClassVar[int]
    TAG_ID_FIELD_NUMBER: _ClassVar[int]
    YAW_OFFSET_DEG_FIELD_NUMBER: _ClassVar[int]
    FLOOR_FIELD_NUMBER: _ClassVar[int]
    IMAGE_FORMAT_FIELD_NUMBER: _ClassVar[int]
    CLOCK_FIELD_NUMBER: _ClassVar[int]
    t: float
    camera_matrix: _containers.RepeatedScalarFieldContainer[float]
    dist_coeffs: _containers.RepeatedScalarFieldContainer[float]
    image_width: int
    image_height: int
    tag_size: float
    tag_id: int
    yaw_offset_deg: float
    floor: FloorBoard
    image_format: ImageFormat
    clock: str
    def __init__(self, t: _Optional[float] = ..., camera_matrix: _Optional[_Iterable[float]] = ..., dist_coeffs: _Optional[_Iterable[float]] = ..., image_width: _Optional[int] = ..., image_height: _Optional[int] = ..., tag_size: _Optional[float] = ..., tag_id: _Optional[int] = ..., yaw_offset_deg: _Optional[float] = ..., floor: _Optional[_Union[FloorBoard, _Mapping]] = ..., image_format: _Optional[_Union[ImageFormat, str]] = ..., clock: _Optional[str] = ...) -> None: ...

class TransmitterChannels(_message.Message):
    __slots__ = ("sample_t", "channels")
    SAMPLE_T_FIELD_NUMBER: _ClassVar[int]
    CHANNELS_FIELD_NUMBER: _ClassVar[int]
    sample_t: float
    channels: _containers.RepeatedScalarFieldContainer[int]
    def __init__(self, sample_t: _Optional[float] = ..., channels: _Optional[_Iterable[int]] = ...) -> None: ...

class DriveCommand(_message.Message):
    __slots__ = ("cmd_lin", "cmd_ang", "trainer_lin", "trainer_ang", "label")
    CMD_LIN_FIELD_NUMBER: _ClassVar[int]
    CMD_ANG_FIELD_NUMBER: _ClassVar[int]
    TRAINER_LIN_FIELD_NUMBER: _ClassVar[int]
    TRAINER_ANG_FIELD_NUMBER: _ClassVar[int]
    LABEL_FIELD_NUMBER: _ClassVar[int]
    cmd_lin: float
    cmd_ang: float
    trainer_lin: int
    trainer_ang: int
    label: str
    def __init__(self, cmd_lin: _Optional[float] = ..., cmd_ang: _Optional[float] = ..., trainer_lin: _Optional[int] = ..., trainer_ang: _Optional[int] = ..., label: _Optional[str] = ...) -> None: ...
