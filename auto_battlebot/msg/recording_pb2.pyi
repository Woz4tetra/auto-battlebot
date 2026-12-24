from google.protobuf.internal import containers as _containers
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Iterable as _Iterable, Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class FrameMeta(_message.Message):
    __slots__ = ("image_stamp_ns", "video_frame_index")
    IMAGE_STAMP_NS_FIELD_NUMBER: _ClassVar[int]
    VIDEO_FRAME_INDEX_FIELD_NUMBER: _ClassVar[int]
    image_stamp_ns: int
    video_frame_index: int
    def __init__(self, image_stamp_ns: _Optional[int] = ..., video_frame_index: _Optional[int] = ...) -> None: ...

class Keypoint(_message.Message):
    __slots__ = ("x", "y", "confidence")
    X_FIELD_NUMBER: _ClassVar[int]
    Y_FIELD_NUMBER: _ClassVar[int]
    CONFIDENCE_FIELD_NUMBER: _ClassVar[int]
    x: float
    y: float
    confidence: float
    def __init__(self, x: _Optional[float] = ..., y: _Optional[float] = ..., confidence: _Optional[float] = ...) -> None: ...

class Detection(_message.Message):
    __slots__ = ("x1", "y1", "x2", "y2", "conf", "class_id", "label", "kps")
    X1_FIELD_NUMBER: _ClassVar[int]
    Y1_FIELD_NUMBER: _ClassVar[int]
    X2_FIELD_NUMBER: _ClassVar[int]
    Y2_FIELD_NUMBER: _ClassVar[int]
    CONF_FIELD_NUMBER: _ClassVar[int]
    CLASS_ID_FIELD_NUMBER: _ClassVar[int]
    LABEL_FIELD_NUMBER: _ClassVar[int]
    KPS_FIELD_NUMBER: _ClassVar[int]
    x1: float
    y1: float
    x2: float
    y2: float
    conf: float
    class_id: int
    label: str
    kps: _containers.RepeatedCompositeFieldContainer[Keypoint]
    def __init__(self, x1: _Optional[float] = ..., y1: _Optional[float] = ..., x2: _Optional[float] = ..., y2: _Optional[float] = ..., conf: _Optional[float] = ..., class_id: _Optional[int] = ..., label: _Optional[str] = ..., kps: _Optional[_Iterable[_Union[Keypoint, _Mapping]]] = ...) -> None: ...

class Detections(_message.Message):
    __slots__ = ("stamp", "w", "h", "dets")
    STAMP_FIELD_NUMBER: _ClassVar[int]
    W_FIELD_NUMBER: _ClassVar[int]
    H_FIELD_NUMBER: _ClassVar[int]
    DETS_FIELD_NUMBER: _ClassVar[int]
    stamp: float
    w: int
    h: int
    dets: _containers.RepeatedCompositeFieldContainer[Detection]
    def __init__(self, stamp: _Optional[float] = ..., w: _Optional[int] = ..., h: _Optional[int] = ..., dets: _Optional[_Iterable[_Union[Detection, _Mapping]]] = ...) -> None: ...

class CameraIntrinsics(_message.Message):
    __slots__ = ("fx", "fy", "cx", "cy", "width", "height")
    FX_FIELD_NUMBER: _ClassVar[int]
    FY_FIELD_NUMBER: _ClassVar[int]
    CX_FIELD_NUMBER: _ClassVar[int]
    CY_FIELD_NUMBER: _ClassVar[int]
    WIDTH_FIELD_NUMBER: _ClassVar[int]
    HEIGHT_FIELD_NUMBER: _ClassVar[int]
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    def __init__(self, fx: _Optional[float] = ..., fy: _Optional[float] = ..., cx: _Optional[float] = ..., cy: _Optional[float] = ..., width: _Optional[int] = ..., height: _Optional[int] = ...) -> None: ...

class PixelRoi(_message.Message):
    __slots__ = ("x", "y", "w", "h")
    X_FIELD_NUMBER: _ClassVar[int]
    Y_FIELD_NUMBER: _ClassVar[int]
    W_FIELD_NUMBER: _ClassVar[int]
    H_FIELD_NUMBER: _ClassVar[int]
    x: int
    y: int
    w: int
    h: int
    def __init__(self, x: _Optional[int] = ..., y: _Optional[int] = ..., w: _Optional[int] = ..., h: _Optional[int] = ...) -> None: ...

class PixelPoint(_message.Message):
    __slots__ = ("u", "v")
    U_FIELD_NUMBER: _ClassVar[int]
    V_FIELD_NUMBER: _ClassVar[int]
    u: float
    v: float
    def __init__(self, u: _Optional[float] = ..., v: _Optional[float] = ...) -> None: ...

class PnpSolution(_message.Message):
    __slots__ = ("rvec", "tvec", "reprojection_error_px")
    RVEC_FIELD_NUMBER: _ClassVar[int]
    TVEC_FIELD_NUMBER: _ClassVar[int]
    REPROJECTION_ERROR_PX_FIELD_NUMBER: _ClassVar[int]
    rvec: _containers.RepeatedScalarFieldContainer[float]
    tvec: _containers.RepeatedScalarFieldContainer[float]
    reprojection_error_px: float
    def __init__(self, rvec: _Optional[_Iterable[float]] = ..., tvec: _Optional[_Iterable[float]] = ..., reprojection_error_px: _Optional[float] = ...) -> None: ...

class TagDetection(_message.Message):
    __slots__ = ("id", "corners", "decision_margin", "solutions")
    ID_FIELD_NUMBER: _ClassVar[int]
    CORNERS_FIELD_NUMBER: _ClassVar[int]
    DECISION_MARGIN_FIELD_NUMBER: _ClassVar[int]
    SOLUTIONS_FIELD_NUMBER: _ClassVar[int]
    id: int
    corners: _containers.RepeatedCompositeFieldContainer[PixelPoint]
    decision_margin: float
    solutions: _containers.RepeatedCompositeFieldContainer[PnpSolution]
    def __init__(self, id: _Optional[int] = ..., corners: _Optional[_Iterable[_Union[PixelPoint, _Mapping]]] = ..., decision_margin: _Optional[float] = ..., solutions: _Optional[_Iterable[_Union[PnpSolution, _Mapping]]] = ...) -> None: ...

class AprilTagRobotTags(_message.Message):
    __slots__ = ("image_stamp_ns", "frame_id", "camera", "tag_size_m", "roi", "detections")
    IMAGE_STAMP_NS_FIELD_NUMBER: _ClassVar[int]
    FRAME_ID_FIELD_NUMBER: _ClassVar[int]
    CAMERA_FIELD_NUMBER: _ClassVar[int]
    TAG_SIZE_M_FIELD_NUMBER: _ClassVar[int]
    ROI_FIELD_NUMBER: _ClassVar[int]
    DETECTIONS_FIELD_NUMBER: _ClassVar[int]
    image_stamp_ns: int
    frame_id: str
    camera: CameraIntrinsics
    tag_size_m: float
    roi: PixelRoi
    detections: _containers.RepeatedCompositeFieldContainer[TagDetection]
    def __init__(self, image_stamp_ns: _Optional[int] = ..., frame_id: _Optional[str] = ..., camera: _Optional[_Union[CameraIntrinsics, _Mapping]] = ..., tag_size_m: _Optional[float] = ..., roi: _Optional[_Union[PixelRoi, _Mapping]] = ..., detections: _Optional[_Iterable[_Union[TagDetection, _Mapping]]] = ...) -> None: ...
