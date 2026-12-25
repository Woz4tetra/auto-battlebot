"""MCAP schema data for the ``auto_battlebot.msg`` protobuf messages."""

from __future__ import annotations

from collections.abc import Sequence
from typing import Protocol

from google.protobuf import descriptor_pb2
from google.protobuf.message import Message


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


def proto_schema(message: type[Message] | Message) -> tuple[str, bytes]:
    """(schema name, schema data) for an MCAP protobuf channel carrying ``message``."""
    descriptor = message.DESCRIPTOR
    return descriptor.full_name, file_descriptor_set(descriptor.file)
