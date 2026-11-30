"""Subscribe-only client for the Foxglove WebSocket protocol, as ``viz_relay`` serves it."""

from __future__ import annotations

import base64
import json
import logging
import struct
import time
from dataclasses import dataclass
from typing import Iterator

from mcap.records import Schema
from websockets.exceptions import ConnectionClosed
from websockets.sync.client import ClientConnection, connect

from auto_battlebot.json_types import ParsedTable, as_dict, as_list, as_str, to_int
from auto_battlebot.recording.mcap_io import MessageBytes, _register_proto_schema

SUBPROTOCOLS = ["foxglove.sdk.v1", "foxglove.websocket.v1"]
OP_MESSAGE_DATA = 0x01
_HEADER = struct.Struct("<BIQ")

log = logging.getLogger(__name__)


@dataclass
class _Channel:
    id: int
    topic: str
    encoding: str
    schema_name: str


class FoxgloveSubscriber:
    """Connect, subscribe to topics as advertised, and yield their messages."""

    def __init__(self, url: str, topics: list[str], open_timeout_s: float = 3.0) -> None:
        self.url = url
        self.topics = set(topics)
        self.open_timeout_s = open_timeout_s
        self.connected = False
        self._closed = False
        self._ws: ClientConnection | None = None

    def stopped(self) -> bool:
        return self._closed

    def close(self) -> None:
        self._closed = True
        if self._ws is not None:
            self._ws.close()

    def messages(self) -> Iterator[tuple[str, int, MessageBytes]]:
        backoff = 0.5
        while not self.stopped():
            try:
                with connect(
                    self.url,
                    subprotocols=SUBPROTOCOLS,  # type: ignore[arg-type]
                    max_size=None,
                    open_timeout=self.open_timeout_s,
                ) as ws:
                    self._ws = ws
                    self.connected = True
                    backoff = 0.5
                    yield from self._session(ws)
            except (OSError, ConnectionClosed, TimeoutError) as exc:
                log.warning("relay %s: %s", self.url, exc)
            finally:
                self.connected = False
                self._ws = None
            if self.stopped():
                return
            time.sleep(backoff)
            backoff = min(backoff * 2, 5.0)

    def _session(self, ws: ClientConnection) -> Iterator[tuple[str, int, MessageBytes]]:
        channel_by_subscription_id: dict[int, _Channel] = {}
        for frame in ws:
            if isinstance(frame, str):
                self._control(ws, as_dict(json.loads(frame), "control"), channel_by_subscription_id)
                continue
            data = bytes(frame)
            if not data or data[0] != OP_MESSAGE_DATA or len(data) < _HEADER.size:
                continue
            _op, sub_id, log_time_ns = _HEADER.unpack_from(data)
            chan = channel_by_subscription_id.get(sub_id)
            if chan is None:
                continue
            payload = MessageBytes(
                data[_HEADER.size :], chan.encoding, chan.schema_name, chan.topic
            )
            yield chan.topic, int(log_time_ns), payload

    def _control(
        self,
        ws: ClientConnection,
        msg: ParsedTable,
        channel_by_subscription_id: dict[int, _Channel],
    ) -> None:
        """Subscribe to wanted channels as they are advertised; forget withdrawn ones."""
        op = msg.get("op")
        if op == "advertise":
            have = {c.id for c in channel_by_subscription_id.values()}
            wanted = []
            for ch in as_list(msg.get("channels", []), "channels"):
                chan = self._advertised(as_dict(ch, "channel"))
                if chan.topic in self.topics and chan.id not in have:
                    sub_id = max(channel_by_subscription_id, default=0) + 1
                    channel_by_subscription_id[sub_id] = chan
                    have.add(chan.id)
                    wanted.append({"id": sub_id, "channelId": chan.id})
            if wanted:
                ws.send(json.dumps({"op": "subscribe", "subscriptions": wanted}))
        elif op == "unadvertise":
            gone = set(as_list(msg.get("channelIds", []), "channelIds"))
            for sub_id in [s for s, c in channel_by_subscription_id.items() if c.id in gone]:
                del channel_by_subscription_id[sub_id]

    @staticmethod
    def _advertised(ch: ParsedTable) -> _Channel:
        encoding = str(ch.get("encoding", ""))
        schema_name = str(ch.get("schemaName", ""))
        if encoding == "protobuf" and ch.get("schema"):
            _register_proto_schema(
                Schema(
                    id=to_int(ch["id"]),
                    name=schema_name,
                    encoding="protobuf",
                    data=base64.b64decode(as_str(ch["schema"], "schema")),
                )
            )
        return _Channel(to_int(ch["id"]), str(ch["topic"]), encoding, schema_name)
