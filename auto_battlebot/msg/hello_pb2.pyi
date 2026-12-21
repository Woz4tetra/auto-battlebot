from google.protobuf.internal import containers as _containers
from google.protobuf.internal import enum_type_wrapper as _enum_type_wrapper
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Iterable as _Iterable, Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class HelloPoint(_message.Message):
    __slots__ = ("x", "y")
    X_FIELD_NUMBER: _ClassVar[int]
    Y_FIELD_NUMBER: _ClassVar[int]
    x: float
    y: float
    def __init__(self, x: _Optional[float] = ..., y: _Optional[float] = ...) -> None: ...

class Hello(_message.Message):
    __slots__ = ("name", "value", "stamp_ns", "samples", "kind", "maybe", "point")
    class Kind(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
        __slots__ = ()
        KIND_UNSPECIFIED: _ClassVar[Hello.Kind]
        KIND_GREETING: _ClassVar[Hello.Kind]
    KIND_UNSPECIFIED: Hello.Kind
    KIND_GREETING: Hello.Kind
    NAME_FIELD_NUMBER: _ClassVar[int]
    VALUE_FIELD_NUMBER: _ClassVar[int]
    STAMP_NS_FIELD_NUMBER: _ClassVar[int]
    SAMPLES_FIELD_NUMBER: _ClassVar[int]
    KIND_FIELD_NUMBER: _ClassVar[int]
    MAYBE_FIELD_NUMBER: _ClassVar[int]
    POINT_FIELD_NUMBER: _ClassVar[int]
    name: str
    value: float
    stamp_ns: int
    samples: _containers.RepeatedScalarFieldContainer[float]
    kind: Hello.Kind
    maybe: float
    point: HelloPoint
    def __init__(self, name: _Optional[str] = ..., value: _Optional[float] = ..., stamp_ns: _Optional[int] = ..., samples: _Optional[_Iterable[float]] = ..., kind: _Optional[_Union[Hello.Kind, str]] = ..., maybe: _Optional[float] = ..., point: _Optional[_Union[HelloPoint, _Mapping]] = ...) -> None: ...
