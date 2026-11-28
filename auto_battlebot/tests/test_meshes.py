"""Tests for auto_battlebot.meshes."""

from __future__ import annotations

import trimesh

from auto_battlebot.meshes import merged_mesh


def test_merged_mesh_joins_parts_and_merges_shared_vertices() -> None:
    left = trimesh.creation.box(extents=(1.0, 1.0, 1.0))
    right = trimesh.creation.box(extents=(1.0, 1.0, 1.0))
    right.apply_translation((1.0, 0.0, 0.0))
    merged = merged_mesh([left, right])
    assert isinstance(merged, trimesh.Trimesh)
    assert len(merged.faces) == 24
    assert len(merged.vertices) == 12
