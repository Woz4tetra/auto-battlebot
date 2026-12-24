from auto_battlebot.msg import camera_pb2 as _camera_pb2
from auto_battlebot.msg import common_pb2 as _common_pb2
from auto_battlebot.msg import topic_pb2 as _topic_pb2
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class ReinitField(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class SetOpponentCount(_message.Message):
    __slots__ = ("count",)
    COUNT_FIELD_NUMBER: _ClassVar[int]
    count: int
    def __init__(self, count: _Optional[int] = ...) -> None: ...

class SetAutonomy(_message.Message):
    __slots__ = ("enabled",)
    ENABLED_FIELD_NUMBER: _ClassVar[int]
    enabled: bool
    def __init__(self, enabled: _Optional[bool] = ...) -> None: ...

class SetBehaviorMode(_message.Message):
    __slots__ = ("mode",)
    MODE_FIELD_NUMBER: _ClassVar[int]
    mode: _common_pb2.BehaviorMode
    def __init__(self, mode: _Optional[_Union[_common_pb2.BehaviorMode, str]] = ...) -> None: ...

class SetAutoTracking(_message.Message):
    __slots__ = ("enabled",)
    ENABLED_FIELD_NUMBER: _ClassVar[int]
    enabled: bool
    def __init__(self, enabled: _Optional[bool] = ...) -> None: ...

class SetManualTarget(_message.Message):
    __slots__ = ("field", "image")
    FIELD_FIELD_NUMBER: _ClassVar[int]
    IMAGE_FIELD_NUMBER: _ClassVar[int]
    field: _common_pb2.FieldPoint
    image: _common_pb2.ImagePoint
    def __init__(self, field: _Optional[_Union[_common_pb2.FieldPoint, _Mapping]] = ..., image: _Optional[_Union[_common_pb2.ImagePoint, _Mapping]] = ...) -> None: ...

class SetRecording(_message.Message):
    __slots__ = ("enabled",)
    ENABLED_FIELD_NUMBER: _ClassVar[int]
    enabled: bool
    def __init__(self, enabled: _Optional[bool] = ...) -> None: ...

class SelectProfile(_message.Message):
    __slots__ = ("name",)
    NAME_FIELD_NUMBER: _ClassVar[int]
    name: str
    def __init__(self, name: _Optional[str] = ...) -> None: ...

class SystemAction(_message.Message):
    __slots__ = ("action",)
    ACTION_FIELD_NUMBER: _ClassVar[int]
    action: _common_pb2.SystemAction
    def __init__(self, action: _Optional[_Union[_common_pb2.SystemAction, str]] = ...) -> None: ...

class SetWifiAccess(_message.Message):
    __slots__ = ("enabled",)
    ENABLED_FIELD_NUMBER: _ClassVar[int]
    enabled: bool
    def __init__(self, enabled: _Optional[bool] = ...) -> None: ...

class SetCameraSettings(_message.Message):
    __slots__ = ("settings",)
    SETTINGS_FIELD_NUMBER: _ClassVar[int]
    settings: _camera_pb2.CameraSettings
    def __init__(self, settings: _Optional[_Union[_camera_pb2.CameraSettings, _Mapping]] = ...) -> None: ...

class CameraProfile(_message.Message):
    __slots__ = ("action", "name")
    ACTION_FIELD_NUMBER: _ClassVar[int]
    NAME_FIELD_NUMBER: _ClassVar[int]
    action: _common_pb2.CameraProfileAction
    name: str
    def __init__(self, action: _Optional[_Union[_common_pb2.CameraProfileAction, str]] = ..., name: _Optional[str] = ...) -> None: ...
