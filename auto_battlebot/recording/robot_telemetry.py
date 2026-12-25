"""``/robot/espnow_telemetry`` rows: one flat dict per frame, keyed by protobuf leaf field name."""

from __future__ import annotations

import math
from collections.abc import Iterator, Mapping
from typing import TYPE_CHECKING, TypeAlias

from google.protobuf.descriptor import Descriptor, FieldDescriptor
from google.protobuf.message import Message

from auto_battlebot.json_types import JsonObject, JsonValue
from auto_battlebot.msg.link import link_pb2
from auto_battlebot.msg.telemetry_pb2 import TELEMETRY_TRANSPORT_ESPNOW, RobotTelemetry
from auto_battlebot.recording.mcap_io import ENCODING_PROTOBUF, decode_json, encoding_of

if TYPE_CHECKING:
    from google._upb import _message as upb

AnyDescriptor: TypeAlias = "Descriptor | upb.Descriptor"
AnyField: TypeAlias = "FieldDescriptor | upb.FieldDescriptor"

_FLOAT_TYPES = (FieldDescriptor.TYPE_FLOAT, FieldDescriptor.TYPE_DOUBLE)


def _leaf_fields(descriptor: AnyDescriptor) -> Iterator[AnyField]:
    for field in descriptor.fields:
        if field.message_type is not None:
            yield from _leaf_fields(field.message_type)
        elif field.enum_type is None:
            yield field


def _dtype(field: AnyField) -> str:
    if field.type in _FLOAT_TYPES:
        return "float64"
    return "bool" if field.type == FieldDescriptor.TYPE_BOOL else "Int64"


TELEMETRY_COLUMNS: tuple[tuple[str, str], ...] = tuple(
    (field.name, _dtype(field)) for field in _leaf_fields(RobotTelemetry.DESCRIPTOR)
)


def flat_row(message: Message) -> dict[str, float | int | bool | None]:
    """Leaf fields by name; None where the sender left one out or sent a non-finite float."""
    row: dict[str, float | int | bool | None] = {}
    for field in message.DESCRIPTOR.fields:
        if field.message_type is not None:
            if message.HasField(field.name):
                row.update(flat_row(getattr(message, field.name)))
            else:
                row.update(dict.fromkeys(leaf.name for leaf in _leaf_fields(field.message_type)))
        elif field.enum_type is None:
            absent = field.has_presence and not message.HasField(field.name)
            value = None if absent else getattr(message, field.name)
            finite = not isinstance(value, float) or math.isfinite(value)
            row[field.name] = value if finite else None
    return row


def _fill(message: Message, row: Mapping[str, JsonValue]) -> None:
    for field in message.DESCRIPTOR.fields:
        if field.message_type is not None:
            if any(row.get(leaf.name) is not None for leaf in _leaf_fields(field.message_type)):
                nested: Message = getattr(message, field.name)
                nested.SetInParent()
                _fill(nested, row)
        elif row.get(field.name) is not None:
            setattr(message, field.name, row[field.name])


def link_telemetry(row: Mapping[str, JsonValue]) -> link_pb2.Telemetry:
    """The robot's frame for a flat row; keys that are None or missing stay unset."""
    message = link_pb2.Telemetry()
    _fill(message, row)
    return message


def robot_telemetry(row: Mapping[str, JsonValue]) -> RobotTelemetry:
    """The recorded message for a flat row, as an ESP-NOW frame."""
    message = RobotTelemetry(transport=TELEMETRY_TRANSPORT_ESPNOW)
    _fill(message, row)
    return message


def decode_robot_telemetry(data: bytes) -> JsonObject:
    """Decode a ``/robot/espnow_telemetry`` message from either encoding."""
    if encoding_of(data) != ENCODING_PROTOBUF:
        return decode_json(data)
    return {**flat_row(RobotTelemetry.FromString(bytes(data)))}
