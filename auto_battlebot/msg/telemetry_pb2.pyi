from auto_battlebot.msg.link import link_pb2 as _link_pb2
from google.protobuf.internal import enum_type_wrapper as _enum_type_wrapper
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class TelemetryTransport(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    TELEMETRY_TRANSPORT_UNSPECIFIED: _ClassVar[TelemetryTransport]
    TELEMETRY_TRANSPORT_ESPNOW: _ClassVar[TelemetryTransport]
TELEMETRY_TRANSPORT_UNSPECIFIED: TelemetryTransport
TELEMETRY_TRANSPORT_ESPNOW: TelemetryTransport

class RobotTelemetry(_message.Message):
    __slots__ = ("robot", "host_receive_ns", "transport", "round_trip_us")
    ROBOT_FIELD_NUMBER: _ClassVar[int]
    HOST_RECEIVE_NS_FIELD_NUMBER: _ClassVar[int]
    TRANSPORT_FIELD_NUMBER: _ClassVar[int]
    ROUND_TRIP_US_FIELD_NUMBER: _ClassVar[int]
    robot: _link_pb2.Telemetry
    host_receive_ns: int
    transport: TelemetryTransport
    round_trip_us: int
    def __init__(self, robot: _Optional[_Union[_link_pb2.Telemetry, _Mapping]] = ..., host_receive_ns: _Optional[int] = ..., transport: _Optional[_Union[TelemetryTransport, str]] = ..., round_trip_us: _Optional[int] = ...) -> None: ...
