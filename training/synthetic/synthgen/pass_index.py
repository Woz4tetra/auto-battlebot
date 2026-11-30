"""Give each new mesh object a unique segmentation pass index (requires Blender)."""

from __future__ import annotations

from collections.abc import Iterable
from typing import Protocol, TypeVar, runtime_checkable

import bpy


class PassIndexed(Protocol):
    """A Blender object, which carries a segmentation pass index."""

    pass_index: int


@runtime_checkable
class WrapsBlenderObject(Protocol):
    """A BlenderProc wrapper around a Blender object."""

    blender_obj: PassIndexed


T = TypeVar("T", bound="PassIndexed | WrapsBlenderObject")


def next_pass_index(taken: Iterable[int]) -> int:
    return max(taken, default=0) + 1


def assign_pass_index(obj: T) -> T:
    target: PassIndexed = obj.blender_obj if isinstance(obj, WrapsBlenderObject) else obj
    target.pass_index = next_pass_index(other.pass_index for other in bpy.data.objects)
    return obj
