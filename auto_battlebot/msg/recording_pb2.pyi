from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from typing import ClassVar as _ClassVar, Optional as _Optional

DESCRIPTOR: _descriptor.FileDescriptor

class FrameMeta(_message.Message):
    __slots__ = ("image_stamp_ns", "video_frame_index")
    IMAGE_STAMP_NS_FIELD_NUMBER: _ClassVar[int]
    VIDEO_FRAME_INDEX_FIELD_NUMBER: _ClassVar[int]
    image_stamp_ns: int
    video_frame_index: int
    def __init__(self, image_stamp_ns: _Optional[int] = ..., video_frame_index: _Optional[int] = ...) -> None: ...
