from google.protobuf.internal import enum_type_wrapper as _enum_type_wrapper
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class AntiBanding(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    ANTI_BANDING_UNSPECIFIED: _ClassVar[AntiBanding]
    ANTI_BANDING_OFF: _ClassVar[AntiBanding]
    ANTI_BANDING_AUTO: _ClassVar[AntiBanding]
    ANTI_BANDING_HZ_50: _ClassVar[AntiBanding]
    ANTI_BANDING_HZ_60: _ClassVar[AntiBanding]
ANTI_BANDING_UNSPECIFIED: AntiBanding
ANTI_BANDING_OFF: AntiBanding
ANTI_BANDING_AUTO: AntiBanding
ANTI_BANDING_HZ_50: AntiBanding
ANTI_BANDING_HZ_60: AntiBanding

class CameraSettings(_message.Message):
    __slots__ = ("auto_exposure", "exposure_us", "analog_gain_mdb", "digital_gain", "auto_white_balance", "white_balance_k", "saturation", "gamma", "sharpness", "anti_banding")
    AUTO_EXPOSURE_FIELD_NUMBER: _ClassVar[int]
    EXPOSURE_US_FIELD_NUMBER: _ClassVar[int]
    ANALOG_GAIN_MDB_FIELD_NUMBER: _ClassVar[int]
    DIGITAL_GAIN_FIELD_NUMBER: _ClassVar[int]
    AUTO_WHITE_BALANCE_FIELD_NUMBER: _ClassVar[int]
    WHITE_BALANCE_K_FIELD_NUMBER: _ClassVar[int]
    SATURATION_FIELD_NUMBER: _ClassVar[int]
    GAMMA_FIELD_NUMBER: _ClassVar[int]
    SHARPNESS_FIELD_NUMBER: _ClassVar[int]
    ANTI_BANDING_FIELD_NUMBER: _ClassVar[int]
    auto_exposure: bool
    exposure_us: int
    analog_gain_mdb: int
    digital_gain: int
    auto_white_balance: bool
    white_balance_k: int
    saturation: int
    gamma: int
    sharpness: int
    anti_banding: AntiBanding
    def __init__(self, auto_exposure: _Optional[bool] = ..., exposure_us: _Optional[int] = ..., analog_gain_mdb: _Optional[int] = ..., digital_gain: _Optional[int] = ..., auto_white_balance: _Optional[bool] = ..., white_balance_k: _Optional[int] = ..., saturation: _Optional[int] = ..., gamma: _Optional[int] = ..., sharpness: _Optional[int] = ..., anti_banding: _Optional[_Union[AntiBanding, str]] = ...) -> None: ...

class CameraSettingRange(_message.Message):
    __slots__ = ("supported", "min", "max")
    SUPPORTED_FIELD_NUMBER: _ClassVar[int]
    MIN_FIELD_NUMBER: _ClassVar[int]
    MAX_FIELD_NUMBER: _ClassVar[int]
    supported: bool
    min: int
    max: int
    def __init__(self, supported: _Optional[bool] = ..., min: _Optional[int] = ..., max: _Optional[int] = ...) -> None: ...

class CameraSettingLimits(_message.Message):
    __slots__ = ("exposure_us", "analog_gain_mdb", "digital_gain", "white_balance_k", "saturation", "gamma", "sharpness", "anti_banding")
    EXPOSURE_US_FIELD_NUMBER: _ClassVar[int]
    ANALOG_GAIN_MDB_FIELD_NUMBER: _ClassVar[int]
    DIGITAL_GAIN_FIELD_NUMBER: _ClassVar[int]
    WHITE_BALANCE_K_FIELD_NUMBER: _ClassVar[int]
    SATURATION_FIELD_NUMBER: _ClassVar[int]
    GAMMA_FIELD_NUMBER: _ClassVar[int]
    SHARPNESS_FIELD_NUMBER: _ClassVar[int]
    ANTI_BANDING_FIELD_NUMBER: _ClassVar[int]
    exposure_us: CameraSettingRange
    analog_gain_mdb: CameraSettingRange
    digital_gain: CameraSettingRange
    white_balance_k: CameraSettingRange
    saturation: CameraSettingRange
    gamma: CameraSettingRange
    sharpness: CameraSettingRange
    anti_banding: CameraSettingRange
    def __init__(self, exposure_us: _Optional[_Union[CameraSettingRange, _Mapping]] = ..., analog_gain_mdb: _Optional[_Union[CameraSettingRange, _Mapping]] = ..., digital_gain: _Optional[_Union[CameraSettingRange, _Mapping]] = ..., white_balance_k: _Optional[_Union[CameraSettingRange, _Mapping]] = ..., saturation: _Optional[_Union[CameraSettingRange, _Mapping]] = ..., gamma: _Optional[_Union[CameraSettingRange, _Mapping]] = ..., sharpness: _Optional[_Union[CameraSettingRange, _Mapping]] = ..., anti_banding: _Optional[_Union[CameraSettingRange, _Mapping]] = ...) -> None: ...
