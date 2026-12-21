"""Schema data and dict views for the ``auto_battlebot.msg`` protobuf messages."""

from __future__ import annotations

import math
import re
from collections.abc import Mapping, Sequence
from typing import Protocol

from google.protobuf import descriptor_pb2, message_factory
from google.protobuf.descriptor import FieldDescriptor, FileDescriptor
from google.protobuf.message import Message

from auto_battlebot.json_types import JsonObject, JsonValue
from auto_battlebot.msg import recording_pb2

GENERATED_FILES: tuple[FileDescriptor, ...] = (recording_pb2.DESCRIPTOR,)

_FLOAT_TYPES = {FieldDescriptor.TYPE_DOUBLE, FieldDescriptor.TYPE_FLOAT}


def message_class(full_name: str) -> type[Message] | None:
    """The generated class for an ``auto_battlebot.msg`` schema name, if there is one."""
    for file in GENERATED_FILES:
        descriptor = file.message_types_by_name.get(full_name.removeprefix(file.package + "."))
        if descriptor is not None and descriptor.full_name == full_name:
            return message_factory.GetMessageClass(descriptor)
    return None


class _File(Protocol):
    @property
    def name(self) -> str: ...
    @property
    def dependencies(self) -> Sequence[_File]: ...
    def CopyToProto(self, proto: descriptor_pb2.FileDescriptorProto) -> None: ...  # noqa: N802


def file_descriptor_set(file: _File) -> bytes:
    """Serialized FileDescriptorSet of ``file`` and its imports, dependencies first."""
    out = descriptor_pb2.FileDescriptorSet()
    added: set[str] = set()

    def add(f: _File) -> None:
        if f.name in added:
            return
        added.add(f.name)
        for dependency in f.dependencies:
            add(dependency)
        f.CopyToProto(out.file.add())

    add(file)
    return out.SerializeToString()


class _Named(Protocol):
    @property
    def name(self) -> str: ...


class _Enum(Protocol):
    @property
    def name(self) -> str: ...
    @property
    def values_by_number(self) -> Mapping[int, _Named]: ...


class _MessageOptions(Protocol):
    @property
    def map_entry(self) -> bool: ...


class _MessageType(Protocol):
    @property
    def fields_by_name(self) -> Mapping[str, _Field]: ...
    def GetOptions(self) -> _MessageOptions: ...  # noqa: N802


class _Field(Protocol):
    @property
    def name(self) -> str: ...
    @property
    def type(self) -> int: ...
    @property
    def enum_type(self) -> _Enum | None: ...
    @property
    def message_type(self) -> _MessageType | None: ...
    @property
    def is_repeated(self) -> bool: ...
    @property
    def has_presence(self) -> bool: ...


def proto_schema(message: type[Message] | Message) -> tuple[str, bytes]:
    """(schema name, schema data) for an MCAP protobuf channel carrying ``message``."""
    descriptor = message.DESCRIPTOR
    return descriptor.full_name, file_descriptor_set(descriptor.file)


def _enum_prefix(enum: _Enum) -> str:
    return re.sub(r"(?<!^)(?=[A-Z])", "_", enum.name).upper() + "_"


def _enum_name(enum: _Enum, number: int) -> JsonValue:
    value = enum.values_by_number.get(number)
    if value is None:
        return number
    return value.name.removeprefix(_enum_prefix(enum)).lower()


def _scalar(field: _Field, value: JsonValue | Message | bytes) -> JsonValue:
    if isinstance(value, Message):
        return to_dict(value)
    if isinstance(value, bytes):
        return value.hex()
    if field.enum_type is not None and isinstance(value, int):
        return _enum_name(field.enum_type, value)
    if field.type in _FLOAT_TYPES and isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def _map_value_field(field: _Field) -> _Field | None:
    entry = field.message_type
    if entry is None or not entry.GetOptions().map_entry:
        return None
    return entry.fields_by_name["value"]


def _field_value(message: Message, field: _Field) -> JsonValue:
    value = getattr(message, field.name)
    value_field = _map_value_field(field)
    if value_field is not None:
        return {str(k): _scalar(value_field, v) for k, v in value.items()}
    if field.is_repeated:
        return [_scalar(field, item) for item in value]
    if field.has_presence and not message.HasField(field.name):
        return None
    return _scalar(field, value)


def to_dict(message: Message) -> JsonObject:
    """The dict the JSON form of ``message`` gives: every field, ``None`` for absent or NaN."""
    return {field.name: _field_value(message, field) for field in message.DESCRIPTOR.fields}
