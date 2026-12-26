from google.protobuf.internal import containers as _containers
from google.protobuf.internal import enum_type_wrapper as _enum_type_wrapper
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class DiagnosticLevel(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    DIAGNOSTIC_LEVEL_UNSPECIFIED: _ClassVar[DiagnosticLevel]
    DIAGNOSTIC_LEVEL_OK: _ClassVar[DiagnosticLevel]
    DIAGNOSTIC_LEVEL_WARN: _ClassVar[DiagnosticLevel]
    DIAGNOSTIC_LEVEL_ERROR: _ClassVar[DiagnosticLevel]
    DIAGNOSTIC_LEVEL_STALE: _ClassVar[DiagnosticLevel]
DIAGNOSTIC_LEVEL_UNSPECIFIED: DiagnosticLevel
DIAGNOSTIC_LEVEL_OK: DiagnosticLevel
DIAGNOSTIC_LEVEL_WARN: DiagnosticLevel
DIAGNOSTIC_LEVEL_ERROR: DiagnosticLevel
DIAGNOSTIC_LEVEL_STALE: DiagnosticLevel

class DiagnosticValue(_message.Message):
    __slots__ = ("number", "integer", "text")
    NUMBER_FIELD_NUMBER: _ClassVar[int]
    INTEGER_FIELD_NUMBER: _ClassVar[int]
    TEXT_FIELD_NUMBER: _ClassVar[int]
    number: float
    integer: int
    text: str
    def __init__(self, number: _Optional[float] = ..., integer: _Optional[int] = ..., text: _Optional[str] = ...) -> None: ...

class DiagnosticSection(_message.Message):
    __slots__ = ("level", "message", "age_ms", "held", "values")
    class ValuesEntry(_message.Message):
        __slots__ = ("key", "value")
        KEY_FIELD_NUMBER: _ClassVar[int]
        VALUE_FIELD_NUMBER: _ClassVar[int]
        key: str
        value: DiagnosticValue
        def __init__(self, key: _Optional[str] = ..., value: _Optional[_Union[DiagnosticValue, _Mapping]] = ...) -> None: ...
    LEVEL_FIELD_NUMBER: _ClassVar[int]
    MESSAGE_FIELD_NUMBER: _ClassVar[int]
    AGE_MS_FIELD_NUMBER: _ClassVar[int]
    HELD_FIELD_NUMBER: _ClassVar[int]
    VALUES_FIELD_NUMBER: _ClassVar[int]
    level: DiagnosticLevel
    message: str
    age_ms: float
    held: bool
    values: _containers.MessageMap[str, DiagnosticValue]
    def __init__(self, level: _Optional[_Union[DiagnosticLevel, str]] = ..., message: _Optional[str] = ..., age_ms: _Optional[float] = ..., held: _Optional[bool] = ..., values: _Optional[_Mapping[str, DiagnosticValue]] = ...) -> None: ...

class Diagnostics(_message.Message):
    __slots__ = ("sections",)
    class SectionsEntry(_message.Message):
        __slots__ = ("key", "value")
        KEY_FIELD_NUMBER: _ClassVar[int]
        VALUE_FIELD_NUMBER: _ClassVar[int]
        key: str
        value: DiagnosticSection
        def __init__(self, key: _Optional[str] = ..., value: _Optional[_Union[DiagnosticSection, _Mapping]] = ...) -> None: ...
    SECTIONS_FIELD_NUMBER: _ClassVar[int]
    sections: _containers.MessageMap[str, DiagnosticSection]
    def __init__(self, sections: _Optional[_Mapping[str, DiagnosticSection]] = ...) -> None: ...
