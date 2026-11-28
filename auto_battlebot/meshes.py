"""Mesh helpers shared by the CAD export and model build CLIs."""

from __future__ import annotations

from collections.abc import Iterable

import trimesh


def merged_mesh(parts: Iterable[trimesh.Trimesh]) -> trimesh.Trimesh:
    """Concatenate triangle meshes into one Trimesh with duplicate vertices merged."""
    merged = trimesh.util.concatenate(list(parts))
    if not isinstance(merged, trimesh.Trimesh):
        raise TypeError(f"concatenating meshes gave {type(merged).__name__}, not a Trimesh")
    merged.merge_vertices()
    return merged
