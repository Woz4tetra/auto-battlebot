from google.protobuf import descriptor_pb2 as _descriptor_pb2
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from typing import ClassVar as _ClassVar, Optional as _Optional

DESCRIPTOR: _descriptor.FileDescriptor
STATUS_TOPIC_FIELD_NUMBER: _ClassVar[int]
status_topic: _descriptor.FieldDescriptor
COMMAND_TOPIC_FIELD_NUMBER: _ClassVar[int]
command_topic: _descriptor.FieldDescriptor

class StatusTopic(_message.Message):
    __slots__ = ("name", "latch", "rate_hz")
    NAME_FIELD_NUMBER: _ClassVar[int]
    LATCH_FIELD_NUMBER: _ClassVar[int]
    RATE_HZ_FIELD_NUMBER: _ClassVar[int]
    name: str
    latch: bool
    rate_hz: float
    def __init__(self, name: _Optional[str] = ..., latch: _Optional[bool] = ..., rate_hz: _Optional[float] = ...) -> None: ...

class CommandTopic(_message.Message):
    __slots__ = ("name",)
    NAME_FIELD_NUMBER: _ClassVar[int]
    name: str
    def __init__(self, name: _Optional[str] = ...) -> None: ...
