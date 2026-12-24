"""Where the sysid monitor's messages come from: a recording or the live relay."""

from __future__ import annotations

import time
from pathlib import Path
from typing import Iterator

import numpy as np

from auto_battlebot.calibration.sysid.coverage import CoverageSession
from auto_battlebot.calibration.sysid.telemetry import (
    ESP32_DIAGNOSTICS_TOPIC,
    ESPNOW_TELEMETRY_TOPIC,
    from_diagnostics,
    telemetry_topic,
)
from auto_battlebot.recording.foxglove_ws import FoxgloveSubscriber
from auto_battlebot.recording.mcap_io import (
    MessageBytes,
    decode_json,
    decode_tf_message,
    iter_messages,
)
from auto_battlebot.recording.robot_telemetry import decode_robot_telemetry
from auto_battlebot.recording.sysid_io import (
    CAMERA_FRAME,
    CAMERA_WORLD_FRAME,
    FIELD_FRAME,
    ROBOT_TAGS_TOPIC,
    TF_STATIC_TOPIC,
    TF_TOPIC,
    decode_robot_tags,
)

LIVE_TOPICS = [
    ESPNOW_TELEMETRY_TOPIC,
    ESP32_DIAGNOSTICS_TOPIC,
    ROBOT_TAGS_TOPIC,
    TF_TOPIC,
    TF_STATIC_TOPIC,
]

Message = tuple[str, int, MessageBytes]


def replay(path: Path | str, speed: float | None = None) -> Iterator[Message]:
    """A recording's sysid topics in log order, paced at ``speed`` times real time if given."""
    if speed is not None and speed <= 0:
        raise ValueError(f"speed must be positive or None, got {speed}")
    topic = telemetry_topic(path) or ESPNOW_TELEMETRY_TOPIC
    start_wall = time.monotonic()
    first: int | None = None
    for msg in iter_messages(path, [topic, ROBOT_TAGS_TOPIC, TF_TOPIC, TF_STATIC_TOPIC]):
        if speed is not None:
            first = msg[1] if first is None else first
            due = start_wall + (msg[1] - first) / 1e9 / speed
            wait = due - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        yield msg


def live(url: str) -> tuple[FoxgloveSubscriber, Iterator[Message]]:
    sub = FoxgloveSubscriber(url, LIVE_TOPICS)
    return sub, sub.messages()


class Dispatcher:
    """Decodes messages into the session. Keeps the two /tf links to compose the camera pose."""

    def __init__(self, session: CoverageSession) -> None:
        self.session = session
        self._field_from_world: np.ndarray | None = None
        self._world_from_camera: np.ndarray | None = None

    def __call__(self, topic: str, log_time_ns: int, data: MessageBytes) -> None:
        if topic == ESPNOW_TELEMETRY_TOPIC:
            self.session.feed_telemetry(decode_robot_telemetry(data), log_time_ns)
        elif topic == ESP32_DIAGNOSTICS_TOPIC:
            self.session.feed_telemetry(from_diagnostics(decode_json(data)), log_time_ns)
        elif topic == ROBOT_TAGS_TOPIC:
            self.session.feed_tags(decode_robot_tags(data, log_time_ns))
        elif topic in (TF_TOPIC, TF_STATIC_TOPIC):
            for tr in decode_tf_message(data):
                if tr.key == (FIELD_FRAME, CAMERA_WORLD_FRAME):
                    self._field_from_world = tr.parent_from_child
                elif tr.key == (CAMERA_WORLD_FRAME, CAMERA_FRAME):
                    self._world_from_camera = tr.parent_from_child
            if self._field_from_world is not None and self._world_from_camera is not None:
                self.session.feed_field(self._field_from_world @ self._world_from_camera)
