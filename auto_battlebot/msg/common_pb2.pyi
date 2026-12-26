from google.protobuf.internal import enum_type_wrapper as _enum_type_wrapper
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from typing import ClassVar as _ClassVar, Optional as _Optional

DESCRIPTOR: _descriptor.FileDescriptor

class BehaviorMode(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    BEHAVIOR_MODE_UNSPECIFIED: _ClassVar[BehaviorMode]
    BEHAVIOR_MODE_ATTACK: _ClassVar[BehaviorMode]
    BEHAVIOR_MODE_RUN_AWAY: _ClassVar[BehaviorMode]

class SystemAction(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    SYSTEM_ACTION_UNSPECIFIED: _ClassVar[SystemAction]
    SYSTEM_ACTION_REBOOT_HOST: _ClassVar[SystemAction]
    SYSTEM_ACTION_POWEROFF_HOST: _ClassVar[SystemAction]

class CameraProfileAction(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    CAMERA_PROFILE_ACTION_UNSPECIFIED: _ClassVar[CameraProfileAction]
    CAMERA_PROFILE_ACTION_APPLY: _ClassVar[CameraProfileAction]
    CAMERA_PROFILE_ACTION_SAVE: _ClassVar[CameraProfileAction]
    CAMERA_PROFILE_ACTION_DELETE: _ClassVar[CameraProfileAction]
BEHAVIOR_MODE_UNSPECIFIED: BehaviorMode
BEHAVIOR_MODE_ATTACK: BehaviorMode
BEHAVIOR_MODE_RUN_AWAY: BehaviorMode
SYSTEM_ACTION_UNSPECIFIED: SystemAction
SYSTEM_ACTION_REBOOT_HOST: SystemAction
SYSTEM_ACTION_POWEROFF_HOST: SystemAction
CAMERA_PROFILE_ACTION_UNSPECIFIED: CameraProfileAction
CAMERA_PROFILE_ACTION_APPLY: CameraProfileAction
CAMERA_PROFILE_ACTION_SAVE: CameraProfileAction
CAMERA_PROFILE_ACTION_DELETE: CameraProfileAction

class ImagePoint(_message.Message):
    __slots__ = ("u", "v")
    U_FIELD_NUMBER: _ClassVar[int]
    V_FIELD_NUMBER: _ClassVar[int]
    u: float
    v: float
    def __init__(self, u: _Optional[float] = ..., v: _Optional[float] = ...) -> None: ...

class FieldPoint(_message.Message):
    __slots__ = ("x", "y")
    X_FIELD_NUMBER: _ClassVar[int]
    Y_FIELD_NUMBER: _ClassVar[int]
    x: float
    y: float
    def __init__(self, x: _Optional[float] = ..., y: _Optional[float] = ...) -> None: ...
