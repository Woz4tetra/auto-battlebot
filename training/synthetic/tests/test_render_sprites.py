"""Sprites stand a robot up with the pitch and ground roll the scene pipeline uses."""

import math
import random
from types import SimpleNamespace
from unittest.mock import MagicMock, _Call, call

import pytest

GROUND_ROLL_UPRIGHT_DEG = 7.5
GROUND_ROLL_INVERTED_DEG = -4.0


def rotation_calls(blender_stubs: SimpleNamespace, inverted: bool) -> list[_Call]:
    import render_sprites

    config = SimpleNamespace(
        ground_roll_upright=GROUND_ROLL_UPRIGHT_DEG, ground_roll_inverted=GROUND_ROLL_INVERTED_DEG
    )
    blender_stubs.mathutils.Matrix.Rotation.reset_mock()
    render_sprites.upright_matrix(config, inverted=inverted)
    return blender_stubs.mathutils.Matrix.Rotation.call_args_list


@pytest.mark.parametrize(
    ("inverted", "pitch_deg", "roll_deg"),
    [(False, -90.0, GROUND_ROLL_UPRIGHT_DEG), (True, 90.0, GROUND_ROLL_INVERTED_DEG)],
)
def test_upright_matrix_matches_pose_single_robot(
    blender_stubs: SimpleNamespace,
    monkeypatch: pytest.MonkeyPatch,
    inverted: bool,
    pitch_deg: float,
    roll_deg: float,
) -> None:
    from synthgen import robots

    assert rotation_calls(blender_stubs, inverted) == [
        call(pytest.approx(math.radians(pitch_deg)), 4, "X"),
        call(pytest.approx(math.radians(roll_deg)), 4, "Y"),
    ]
    robot = SimpleNamespace(
        config=SimpleNamespace(
            flat_ground=False,
            ground_roll_upright=GROUND_ROLL_UPRIGHT_DEG,
            ground_roll_inverted=GROUND_ROLL_INVERTED_DEG,
        ),
        meshes=[],
        parent=SimpleNamespace(),
    )
    monkeypatch.setattr(robots, "compute_ground_z", lambda *_: 0.0)
    monkeypatch.setattr(random, "random", lambda: 0.9 if inverted else 0.0)
    posed: list[tuple[float, ...]] = []
    blender_stubs.mathutils.Euler.side_effect = lambda rotation: posed.append(tuple(rotation))
    rand_cfg = SimpleNamespace(air_probability=0.0)
    robots.pose_single_robot(robot, rand_cfg, arena_radius=1.0)
    assert posed[0][0] == pytest.approx(math.radians(pitch_deg))
    assert posed[0][1] == pytest.approx(math.radians(roll_deg))


def test_world_bounds_updates_the_depsgraph_before_reading_matrix_world(
    blender_stubs: SimpleNamespace,
) -> None:
    import render_sprites

    order: list[str] = []
    blender_stubs.bpy.context.view_layer.update.side_effect = lambda: order.append("update")

    class Obj:
        bound_box: list[tuple[float, float, float]] = []

        @property
        def matrix_world(self) -> MagicMock:
            order.append("read")
            return blender_stubs.mathutils.Matrix()

    mesh = SimpleNamespace(blender_obj=Obj())
    Obj.bound_box = [(0.0, 0.0, 0.0)]
    try:
        render_sprites.world_bounds([mesh])
    except Exception:
        pass
    assert order[0] == "update"
    assert "read" in order
