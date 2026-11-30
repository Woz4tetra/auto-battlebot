"""Typed configuration parsed from config.toml (no Blender imports)."""

import os
import tomllib  # noqa: TID251
from collections.abc import Sequence
from dataclasses import dataclass, field, replace
from enum import Enum
from pathlib import Path
from typing import TypeAlias

import numpy as np

from synthgen.annotations import normalize_annotation_mode
from synthgen.cage_mount import WALLS, CageMountRanges, MountAim
from synthgen.colorspec import ColorMappingEntry
from synthgen.constants import AnnotationMode, View
from synthgen.damage import CUTTER_SHAPES, Aabb
from synthgen.geometry import model_to_blender_local
from synthgen.value_types import TomlTable, TomlValue

_PROJECT_ROOT = Path(__file__).resolve().parents[3]


class ConfigError(ValueError):
    """A config.toml value is missing or malformed."""


class PathResolver:
    """Resolve relative config paths the way the original script did."""

    def __init__(self, config_dir: Path, launch_cwd: Path, project_root: Path) -> None:
        self.config_dir = config_dir
        self.launch_cwd = launch_cwd
        self.project_root = project_root

    def resolve(self, path: Path) -> Path:
        """Resolve *path* against the candidate base directories."""
        if path.is_absolute():
            return path
        candidates = [
            (self.config_dir / path).resolve(),
            (self.launch_cwd / path).resolve(),
            (self.project_root / path).resolve(),
        ]
        for candidate in candidates:
            if candidate.exists():
                return candidate
        return candidates[0]


@dataclass(frozen=True)
class OutputConfig:
    """``[output]`` section."""

    image_dir: Path
    label_dir: Path
    num_images: int
    annotation_mode: AnnotationMode = AnnotationMode.KEYPOINTS_BBOX
    image_width: int = 1280
    image_height: int = 720
    images_per_scene: int = 5
    min_robot_visibility: float = 0.10
    ignore_obstructions: bool = False
    memory_cleanup_interval: int = 25
    segmentation_min_bbox_dim: int = 1

    @property
    def is_segmentation_mode(self) -> bool:
        """True when producing YOLO segmentation polygons instead of keypoints."""
        return self.annotation_mode is AnnotationMode.SEGMENTATION_BBOX


@dataclass(frozen=True, eq=False)
class KeypointPair:
    """Front/back keypoints in Blender local axes (converted from model space)."""

    front: np.ndarray
    back: np.ndarray


@dataclass(frozen=True)
class DamagePartConfig:
    """One ``[[robots.damage_parts]]`` entry."""

    name: str
    pieces: tuple[tuple[Aabb, ...], ...]
    objects: tuple[str, ...] = ()
    exclude_objects: tuple[str, ...] = ()
    subset: bool = False
    includes: tuple[str, ...] = ()
    count_weights: tuple[float, ...] = ()
    selectable: bool = True


@dataclass(frozen=True)
class RobotConfig:
    """One ``[[robots]]`` entry."""

    name: str
    model_path: Path
    keypoints: KeypointPair
    color_mapping: tuple[ColorMappingEntry, ...]
    class_id: int | None = None
    scale: float = 1.0
    weight: float = 1.0
    ground_roll_upright: float = 0.0
    ground_roll_inverted: float = 0.0
    flat_ground: bool = False
    damage_parts: tuple[DamagePartConfig, ...] = ()


@dataclass(frozen=True)
class MaterialConfig:
    """One ``[materials.<name>]`` entry."""

    metallic: float = 0.0
    roughness: float = 0.5
    cc_texture: str | None = None
    texture_dir: Path | None = None
    base_color: tuple[int, int, int] | None = None


@dataclass(frozen=True)
class DistractorSource:
    """One ``[[distractors.sources]]`` entry."""

    path: Path
    weight: float = 1.0
    kind: str = ""

    def effective_kind(self) -> str:
        """The configured kind, or a heuristic from the directory name."""
        kind = self.kind.strip().lower()
        if kind:
            return kind
        return "objaverse" if "objaverse" in self.path.name.lower() else "cad"


@dataclass(frozen=True)
class DistractorsConfig:
    """``[distractors]`` section."""

    sources: tuple[DistractorSource, ...] = ()
    min_per_scene: int = 0
    max_per_scene: int = 5
    vram_budget_mb: float | None = None
    vram_audit_csv: Path = Path("training/data/distractor_models/distractor_gpu_audit.csv")
    base_dimension_m: float = 0.25
    scale_range: tuple[float, float] = (0.5, 3.0)
    shuffle_interval: int = 100
    robot_air_probability: float | None = None
    robot_air_height_range: tuple[float, float] | None = None
    motion_blur_probability: float | None = None

    def has_cad_source(self) -> bool:
        """True when any source is CAD-kind (as configured, matching original)."""
        return any(s.kind.strip().lower() == "cad" for s in self.sources)


@dataclass(frozen=True)
class EnvironmentConfig:
    """``[environment]`` section."""

    hdri_dir: Path = Path("data/hdris")
    cc_textures_dir: Path | None = None


@dataclass(frozen=True)
class CameraConfig:
    """``[camera]`` section."""

    min_distance: float = 0.3
    max_distance: float = 1.5
    height_range: tuple[float, float] = (0.1, 0.8)
    look_at_noise: float = 0.05
    max_frame_fraction: float = 0.9


@dataclass(frozen=True)
class SceneConfig:
    """``[scene]`` section."""

    ground_size_range: tuple[float, float] = (2.0, 5.0)
    arena_radius_range: tuple[float, float] = (0.5, 1.5)
    ground_visibility: float = 0.8
    max_robots_per_scene: int = 1


@dataclass(frozen=True)
class CageConfig:
    """One ``[[cages]]`` entry: a real arena the scene mix renders some of its images in."""

    name: str = "nhrl_cage"
    enabled: bool = False
    probability: float = 0.5
    spec: Path = Path("cage/cage2_overhead_high.toml")
    camera_calibration: Path = Path("config/cameras/brettzone_cage_high.toml")
    render_samples: int | None = None
    tube_jitter: float = 0.25
    mat_margin_m: float = 0.20
    mount: CageMountRanges = CageMountRanges()
    view: View = View.PINHOLE
    rectify_alpha: float = 1.0
    randomize_house_bot: bool = False
    house_bot_clearance_m: float = 0.05
    house_bot_robot_radius_m: float = 0.20

    @property
    def active(self) -> bool:
        return self.enabled and self.probability > 0.0

    def is_behind(self, images_written: int, own_images: int) -> bool:
        """Whether this cage owes the run images at its configured share."""
        if not self.active:
            return False
        return own_images <= self.probability * images_written


def choose_cage(
    cages: Sequence[CageConfig], images_written: int, images_per_cage: Sequence[int]
) -> int | None:
    """Index of the cage the next scene belongs to, or None for the HDRI arena."""
    behind = [
        (cage.probability * images_written - own, cage.probability, index)
        for index, (cage, own) in enumerate(zip(cages, images_per_cage))
        if cage.is_behind(images_written, own)
    ]
    return max(behind)[2] if behind else None


@dataclass(frozen=True)
class RandomizationConfig:
    """``[randomization]`` section."""

    roughness_jitter: float = 0.1
    light_count_range: tuple[int, int] = (1, 3)
    light_intensity_range: tuple[float, float] = (100.0, 500.0)
    air_probability: float = 0.15
    air_height_range: tuple[float, float] = (0.02, 0.15)
    motion_blur_probability: float = 0.0
    motion_blur_strength_range: tuple[int, int] = (5, 25)


@dataclass(frozen=True)
class DamageConfig:
    """``[damage]`` section."""

    enabled: bool = False
    scene_probability: float = 0.5
    probability: float = 0.35
    part_severity: tuple[float, float] = (0.05, 0.30)
    chunk_volume_fraction: tuple[float, float] = (0.03, 0.20)
    max_part_volume_fraction: float = 0.45
    keypoint_clearance_m: float = 0.02
    protected_name_patterns: tuple[str, ...] = ()
    removable_parts: tuple[str, ...] = ()
    part_count: tuple[int, int] = (1, 2)
    cutter_shapes: tuple[str, ...] = CUTTER_SHAPES
    cutter_pool_size: int = 16


@dataclass(frozen=True)
class RenderConfig:
    """The full parsed config plus the path resolver used to load it."""

    output: OutputConfig
    robots: tuple[RobotConfig, ...]
    materials: dict[str, MaterialConfig] = field(default_factory=dict)
    distractors: DistractorsConfig = DistractorsConfig()
    environment: EnvironmentConfig = EnvironmentConfig()
    camera: CameraConfig = CameraConfig()
    scene: SceneConfig = SceneConfig()
    randomization: RandomizationConfig = RandomizationConfig()
    cages: tuple[CageConfig, ...] = ()
    damage: DamageConfig = DamageConfig()
    resolver: PathResolver = PathResolver(Path("."), Path("."), _PROJECT_ROOT)


ConfigValue: TypeAlias = "TomlValue | tuple[float, ...] | tuple[str, ...]"


def _table(value: TomlValue, context: str) -> TomlTable:
    if not isinstance(value, dict):
        raise ConfigError(f"{context}: expected a table, got {type(value).__name__}")
    return value


def _tables(value: TomlValue, context: str) -> list[TomlTable]:
    return [_table(entry, f"{context}[{i}]") for i, entry in enumerate(_array(value, context))]


def _array(value: ConfigValue, context: str) -> list[TomlValue] | tuple[float | str, ...]:
    if not isinstance(value, (list, tuple)):
        raise ConfigError(f"{context}: expected an array, got {type(value).__name__}")
    return value


def _number(value: ConfigValue) -> str | int | float:
    if not isinstance(value, (str, int, float)):
        raise TypeError(f"expected a number, got {type(value).__name__}")
    return value


def _item(value: ConfigValue, index: int) -> ConfigValue:
    if isinstance(value, (list, tuple, str)):
        return value[index]
    raise TypeError(f"expected an array, got {type(value).__name__}")


def _strings(value: ConfigValue, context: str) -> tuple[str, ...]:
    return tuple(str(item) for item in _array(value, context))


def _require(section: TomlTable, key: str, context: str) -> TomlValue:
    if key not in section:
        raise ConfigError(f"{context}: missing required key '{key}'")
    return section[key]


def _as_float(value: ConfigValue, context: str) -> float:
    try:
        return float(_number(value))
    except (TypeError, ValueError) as e:
        raise ConfigError(f"{context}: expected a number, got {value!r}") from e


def _as_int(value: ConfigValue, context: str) -> int:
    try:
        return int(_number(value))
    except (TypeError, ValueError) as e:
        raise ConfigError(f"{context}: expected an integer, got {value!r}") from e


def _as_pair(value: ConfigValue, context: str) -> tuple[float, float]:
    try:
        lo, hi = float(_number(_item(value, 0))), float(_number(_item(value, 1)))
    except (TypeError, ValueError, IndexError, KeyError) as e:
        raise ConfigError(f"{context}: expected a [lo, hi] pair, got {value!r}") from e
    return (lo, hi)


def _as_int_pair(value: ConfigValue, context: str) -> tuple[int, int]:
    lo, hi = _as_pair(value, context)
    return (int(lo), int(hi))


def _as_rgb(value: ConfigValue, context: str) -> tuple[int, int, int]:
    try:
        r, g, b = (int(_number(_item(value, i))) for i in range(3))
    except (TypeError, ValueError, IndexError, KeyError) as e:
        raise ConfigError(f"{context}: expected an [r, g, b] color, got {value!r}") from e
    return (r, g, b)


def _parse_output(section: TomlTable) -> OutputConfig:
    context = "[output]"
    try:
        annotation_mode = normalize_annotation_mode(
            str(section.get("annotation_mode", AnnotationMode.KEYPOINTS_BBOX.value))
        )
    except ValueError as e:
        raise ConfigError(str(e)) from e
    return OutputConfig(
        image_dir=Path(str(_require(section, "image_dir", context))),
        label_dir=Path(str(_require(section, "label_dir", context))),
        num_images=_as_int(_require(section, "num_images", context), f"{context}.num_images"),
        annotation_mode=annotation_mode,
        image_width=_as_int(section.get("image_width", 1280), f"{context}.image_width"),
        image_height=_as_int(section.get("image_height", 720), f"{context}.image_height"),
        images_per_scene=_as_int(section.get("images_per_scene", 5), f"{context}.images_per_scene"),
        min_robot_visibility=_as_float(
            section.get("min_robot_visibility", 0.10), f"{context}.min_robot_visibility"
        ),
        ignore_obstructions=bool(section.get("ignore_obstructions", False)),
        memory_cleanup_interval=_as_int(
            section.get("memory_cleanup_interval", 25), f"{context}.memory_cleanup_interval"
        ),
        segmentation_min_bbox_dim=_as_int(
            section.get("segmentation_min_bbox_dim", 1), f"{context}.segmentation_min_bbox_dim"
        ),
    )


def _parse_keypoints(section: TomlTable, context: str) -> KeypointPair:
    front = _require(section, "front", context)
    back = _require(section, "back", context)
    try:
        return KeypointPair(
            front=model_to_blender_local([float(_number(v)) for v in _array(front, context)]),
            back=model_to_blender_local([float(_number(v)) for v in _array(back, context)]),
        )
    except (TypeError, ValueError) as e:
        raise ConfigError(f"{context}: keypoints must be [x, y, z] positions") from e


def _parse_color_mapping(entries: list[TomlTable], context: str) -> tuple[ColorMappingEntry, ...]:
    mapping = []
    for i, entry in enumerate(entries):
        entry_context = f"{context}.color_mapping[{i}]"
        mapping.append(
            ColorMappingEntry(
                color=_as_rgb(_require(entry, "color", entry_context), entry_context),
                tolerance=_as_float(
                    _require(entry, "tolerance", entry_context), f"{entry_context}.tolerance"
                ),
                material=str(_require(entry, "material", entry_context)),
            )
        )
    return tuple(mapping)


def _parse_robot(section: TomlTable, index: int) -> RobotConfig:
    context = f"robots[{index}]"
    model_path = Path(str(_require(section, "model_path", context)))
    class_id = section.get("class_id")
    return RobotConfig(
        name=str(section.get("name", model_path.stem)),
        model_path=model_path,
        keypoints=_parse_keypoints(
            _table(_require(section, "keypoints", context), f"{context}.keypoints"),
            f"{context}.keypoints",
        ),
        color_mapping=_parse_color_mapping(
            _tables(_require(section, "color_mapping", context), f"{context}.color_mapping"),
            context,
        ),
        class_id=None if class_id is None else _as_int(class_id, f"{context}.class_id"),
        scale=_as_float(section.get("scale", 1.0), f"{context}.scale"),
        weight=_as_float(section.get("weight", 1.0), f"{context}.weight"),
        ground_roll_upright=_as_float(
            section.get("ground_roll_upright", 0.0), f"{context}.ground_roll_upright"
        ),
        ground_roll_inverted=_as_float(
            section.get("ground_roll_inverted", 0.0), f"{context}.ground_roll_inverted"
        ),
        flat_ground=bool(section.get("flat_ground", False)),
        damage_parts=_parse_damage_parts(
            _tables(section.get("damage_parts", []), f"{context}.damage_parts"), context
        ),
    )


def _as_box(value: TomlValue, context: str) -> Aabb:
    try:
        x0, y0, z0, x1, y1, z1 = (float(_number(v)) for v in _array(value, context))
    except (TypeError, ValueError) as e:
        raise ConfigError(
            f"{context}: expected [x_min, y_min, z_min, x_max, y_max, z_max], got {value!r}"
        ) from e
    if x0 > x1 or y0 > y1 or z0 > z1:
        raise ConfigError(f"{context}: a min bound exceeds its max in {value!r}")
    return Aabb(x0, y0, z0, x1, y1, z1)


def _as_count_weights(entry: TomlTable, piece_count: int, context: str) -> tuple[float, ...]:
    raw = _array(entry.get("count_weights", []), f"{context}.count_weights")
    weights = tuple(_as_float(w, f"{context}.count_weights[{i}]") for i, w in enumerate(raw))
    if not weights:
        return weights
    if not entry.get("subset", False):
        raise ConfigError(f"{context}.count_weights: only a subset part draws a piece count")
    if len(weights) > piece_count or any(w < 0.0 for w in weights) or sum(weights) <= 0.0:
        raise ConfigError(
            f"{context}.count_weights: expected at most {piece_count} non-negative weights with"
            f" a positive sum, got {list(weights)}"
        )
    return weights


def _parse_part_pieces(entry: TomlTable, context: str) -> tuple[tuple[Aabb, ...], ...]:
    """A part's pieces from ``pieces`` or ``boxes``."""
    boxes = entry.get("boxes")
    pieces = entry.get("pieces")
    if (boxes is None) == (pieces is None):
        raise ConfigError(f"{context}: give exactly one of 'boxes' or 'pieces'")
    subset = bool(entry.get("subset", False))
    if pieces is not None:
        if not subset:
            raise ConfigError(f"{context}.pieces: only a subset part has separate pieces")
        parsed = tuple(
            tuple(
                _as_box(box, f"{context}.pieces[{j}][{k}]")
                for k, box in enumerate(_array(piece, f"{context}.pieces[{j}]"))
            )
            for j, piece in enumerate(_array(pieces, f"{context}.pieces"))
        )
        if not parsed or any(not piece for piece in parsed):
            raise ConfigError(f"{context}.pieces: every piece needs at least one box")
        return parsed
    assert boxes is not None
    flat = tuple(
        _as_box(box, f"{context}.boxes[{j}]")
        for j, box in enumerate(_array(boxes, f"{context}.boxes"))
    )
    if not flat:
        raise ConfigError(f"{context}.boxes: at least one box is required")
    return tuple((box,) for box in flat) if subset else (flat,)


def _parse_damage_parts(entries: list[TomlTable], context: str) -> tuple[DamagePartConfig, ...]:
    parts = []
    for i, entry in enumerate(entries):
        part_context = f"{context}.damage_parts[{i}]"
        pieces = _parse_part_pieces(entry, part_context)
        parts.append(
            DamagePartConfig(
                name=str(_require(entry, "name", part_context)),
                pieces=pieces,
                objects=_strings(entry.get("objects", []), f"{part_context}.objects"),
                exclude_objects=_strings(
                    entry.get("exclude_objects", []), f"{part_context}.exclude_objects"
                ),
                subset=bool(entry.get("subset", False)),
                includes=_strings(entry.get("includes", []), f"{part_context}.includes"),
                count_weights=_as_count_weights(entry, len(pieces), part_context),
                selectable=bool(entry.get("selectable", True)),
            )
        )
    names = [part.name for part in parts]
    duplicates = sorted({name for name in names if names.count(name) > 1})
    if duplicates:
        raise ConfigError(f"{context}.damage_parts: duplicate names {duplicates}")
    for part in parts:
        unknown = [name for name in part.includes if name not in names]
        if unknown:
            raise ConfigError(
                f"{context}.damage_parts {part.name!r}.includes: unknown {unknown};"
                f" valid are {names}"
            )
    return tuple(parts)


def _parse_material(name: str, section: TomlTable) -> MaterialConfig:
    context = f"[materials.{name}]"
    texture_dir = section.get("texture_dir")
    base_color = section.get("base_color")
    return MaterialConfig(
        metallic=_as_float(section.get("metallic", 0.0), f"{context}.metallic"),
        roughness=_as_float(section.get("roughness", 0.5), f"{context}.roughness"),
        cc_texture=(None if section.get("cc_texture") is None else str(section["cc_texture"])),
        texture_dir=None if texture_dir is None else Path(str(texture_dir)),
        base_color=None if base_color is None else _as_rgb(base_color, f"{context}.base_color"),
    )


def _parse_distractors(section: TomlTable) -> DistractorsConfig:
    context = "[distractors]"
    sources = []
    for i, src in enumerate(_tables(section.get("sources", []), f"{context}.sources")):
        src_context = f"{context}.sources[{i}]"
        sources.append(
            DistractorSource(
                path=Path(str(_require(src, "path", src_context))),
                weight=_as_float(src.get("weight", 1.0), f"{src_context}.weight"),
                kind=str(src.get("kind", "")),
            )
        )
    vram_budget = section.get("vram_budget_mb")
    robot_air_probability = section.get("robot_air_probability")
    robot_air_height_range = section.get("robot_air_height_range")
    motion_blur_probability = section.get("motion_blur_probability")
    return DistractorsConfig(
        sources=tuple(sources),
        min_per_scene=_as_int(section.get("min_per_scene", 0), f"{context}.min_per_scene"),
        max_per_scene=_as_int(section.get("max_per_scene", 5), f"{context}.max_per_scene"),
        vram_budget_mb=(
            None if vram_budget is None else _as_float(vram_budget, f"{context}.vram_budget_mb")
        ),
        vram_audit_csv=Path(
            str(
                section.get(
                    "vram_audit_csv", "training/data/distractor_models/distractor_gpu_audit.csv"
                )
            )
        ),
        base_dimension_m=_as_float(
            section.get("base_dimension_m", 0.25), f"{context}.base_dimension_m"
        ),
        scale_range=_as_pair(section.get("scale_range", [0.5, 3.0]), f"{context}.scale_range"),
        shuffle_interval=_as_int(
            section.get("shuffle_interval", 100), f"{context}.shuffle_interval"
        ),
        robot_air_probability=(
            None
            if robot_air_probability is None
            else _as_float(robot_air_probability, f"{context}.robot_air_probability")
        ),
        robot_air_height_range=(
            None
            if robot_air_height_range is None
            else _as_pair(robot_air_height_range, f"{context}.robot_air_height_range")
        ),
        motion_blur_probability=(
            None
            if motion_blur_probability is None
            else _as_float(motion_blur_probability, f"{context}.motion_blur_probability")
        ),
    )


def _parse_environment(section: TomlTable) -> EnvironmentConfig:
    cc_dir = section.get("cc_textures_dir")
    return EnvironmentConfig(
        hdri_dir=Path(str(section.get("hdri_dir", "data/hdris"))),
        cc_textures_dir=None if cc_dir is None else Path(str(cc_dir)),
    )


def _parse_camera(section: TomlTable) -> CameraConfig:
    context = "[camera]"
    return CameraConfig(
        min_distance=_as_float(section.get("min_distance", 0.3), f"{context}.min_distance"),
        max_distance=_as_float(section.get("max_distance", 1.5), f"{context}.max_distance"),
        height_range=_as_pair(section.get("height_range", [0.1, 0.8]), f"{context}.height_range"),
        look_at_noise=_as_float(section.get("look_at_noise", 0.05), f"{context}.look_at_noise"),
        max_frame_fraction=_as_float(
            section.get("max_frame_fraction", 0.9), f"{context}.max_frame_fraction"
        ),
    )


def _parse_scene(section: TomlTable) -> SceneConfig:
    context = "[scene]"
    return SceneConfig(
        ground_size_range=_as_pair(
            section.get("ground_size_range", [2.0, 5.0]), f"{context}.ground_size_range"
        ),
        arena_radius_range=_as_pair(
            section.get("arena_radius_range", [0.5, 1.5]), f"{context}.arena_radius_range"
        ),
        ground_visibility=_as_float(
            section.get("ground_visibility", 0.8), f"{context}.ground_visibility"
        ),
        max_robots_per_scene=_as_int(
            section.get("max_robots_per_scene", 1), f"{context}.max_robots_per_scene"
        ),
    )


def _parse_mount(section: TomlTable, parent_context: str = "[[cages]]") -> CageMountRanges:
    context = f"{parent_context}.mount"
    defaults = CageMountRanges()
    walls = _strings(section.get("walls", defaults.walls), f"{context}.walls")
    if not walls:
        raise ConfigError(f"{context}.walls: at least one wall is required")
    unknown = [w for w in walls if w not in WALLS]
    if unknown:
        raise ConfigError(f"{context}.walls: unknown {unknown}; valid walls are {list(WALLS)}")
    aim_text = str(section.get("aim", defaults.aim.value))
    try:
        aim = MountAim(aim_text)
    except ValueError:
        raise ConfigError(
            f"{context}.aim: expected one of {[a.value for a in MountAim]}, got {aim_text!r}"
        ) from None
    return CageMountRanges(
        walls=walls,
        aim=aim,
        tilt_offset_deg=_as_pair(
            section.get("tilt_offset_deg", defaults.tilt_offset_deg), f"{context}.tilt_offset_deg"
        ),
        along_m=_as_pair(section.get("along_m", defaults.along_m), f"{context}.along_m"),
        height_m=_as_pair(section.get("height_m", defaults.height_m), f"{context}.height_m"),
        inset_m=_as_pair(section.get("inset_m", defaults.inset_m), f"{context}.inset_m"),
        tilt_deg=_as_pair(section.get("tilt_deg", defaults.tilt_deg), f"{context}.tilt_deg"),
        yaw_deg=_as_pair(section.get("yaw_deg", defaults.yaw_deg), f"{context}.yaw_deg"),
        roll_deg=_as_pair(section.get("roll_deg", defaults.roll_deg), f"{context}.roll_deg"),
    )


def _parse_cages(entries: TomlValue) -> tuple[CageConfig, ...]:
    """``[[cages]]``: one entry per real arena the run can render in."""
    if not isinstance(entries, list):
        raise ConfigError(f"[[cages]]: expected an array of tables, got {type(entries).__name__}")
    cages = tuple(_parse_cage(_table(entry, f"[[cages]][{i}]")) for i, entry in enumerate(entries))
    names = [cage.name for cage in cages]
    if len(set(names)) != len(names):
        raise ConfigError(f"[[cages]]: names must be unique, got {names}")
    total = sum(cage.probability for cage in cages if cage.active)
    if total > 1.0 + 1e-9:
        raise ConfigError(
            f"[[cages]]: enabled probabilities sum to {total:.2f}; they share the run with the "
            "HDRI arena, so they cannot exceed 1.0"
        )
    return cages


def _parse_cage(section: TomlTable) -> CageConfig:
    defaults = CageConfig()
    name = str(section.get("name", defaults.name))
    context = f"[[cages]] {name}"
    probability = _as_float(
        section.get("probability", defaults.probability), f"{context}.probability"
    )
    if not 0.0 <= probability <= 1.0:
        raise ConfigError(f"{context}.probability: expected 0.0 to 1.0, got {probability}")
    render_samples = section.get("render_samples")
    view = _parse_view(str(section.get("view", defaults.view.value)), f"{context}.view")
    rectify_alpha = _as_float(
        section.get("rectify_alpha", defaults.rectify_alpha), f"{context}.rectify_alpha"
    )
    if not 0.0 <= rectify_alpha <= 1.0:
        raise ConfigError(f"{context}.rectify_alpha: expected 0.0 to 1.0, got {rectify_alpha}")
    return CageConfig(
        name=name,
        enabled=bool(section.get("enabled", defaults.enabled)),
        probability=probability,
        spec=Path(str(section.get("spec", defaults.spec))),
        camera_calibration=Path(
            str(section.get("camera_calibration", defaults.camera_calibration))
        ),
        render_samples=(
            None if render_samples is None else _as_int(render_samples, f"{context}.render_samples")
        ),
        tube_jitter=_as_float(
            section.get("tube_jitter", defaults.tube_jitter), f"{context}.tube_jitter"
        ),
        mat_margin_m=_as_float(
            section.get("mat_margin_m", defaults.mat_margin_m), f"{context}.mat_margin_m"
        ),
        mount=_parse_mount(_table(section.get("mount", {}), f"{context}.mount"), context),
        view=view,
        rectify_alpha=rectify_alpha,
        randomize_house_bot=bool(section.get("randomize_house_bot", defaults.randomize_house_bot)),
        house_bot_clearance_m=_as_float(
            section.get("house_bot_clearance_m", defaults.house_bot_clearance_m),
            f"{context}.house_bot_clearance_m",
        ),
        house_bot_robot_radius_m=_as_float(
            section.get("house_bot_robot_radius_m", defaults.house_bot_robot_radius_m),
            f"{context}.house_bot_robot_radius_m",
        ),
    )


def _parse_randomization(section: TomlTable) -> RandomizationConfig:
    context = "[randomization]"
    return RandomizationConfig(
        roughness_jitter=_as_float(
            section.get("roughness_jitter", 0.1), f"{context}.roughness_jitter"
        ),
        light_count_range=_as_int_pair(
            section.get("light_count_range", [1, 3]), f"{context}.light_count_range"
        ),
        light_intensity_range=_as_pair(
            section.get("light_intensity_range", [100, 500]), f"{context}.light_intensity_range"
        ),
        air_probability=_as_float(
            section.get("air_probability", 0.15), f"{context}.air_probability"
        ),
        air_height_range=_as_pair(
            section.get("air_height_range", [0.02, 0.15]), f"{context}.air_height_range"
        ),
        motion_blur_probability=_as_float(
            section.get("motion_blur_probability", 0.0), f"{context}.motion_blur_probability"
        ),
        motion_blur_strength_range=_as_int_pair(
            section.get("motion_blur_strength_range", [5, 25]),
            f"{context}.motion_blur_strength_range",
        ),
    )


def _parse_damage(section: TomlTable) -> DamageConfig:
    context = "[damage]"
    defaults = DamageConfig()
    shapes = _strings(
        section.get("cutter_shapes", defaults.cutter_shapes), f"{context}.cutter_shapes"
    )
    unknown = [s for s in shapes if s not in CUTTER_SHAPES]
    if unknown:
        raise ConfigError(
            f"{context}.cutter_shapes: unknown {unknown}; valid are {list(CUTTER_SHAPES)}"
        )
    if not shapes:
        raise ConfigError(f"{context}.cutter_shapes: at least one shape is required")
    part_count = _as_int_pair(
        section.get("part_count", defaults.part_count), f"{context}.part_count"
    )
    if part_count[0] < 1 or part_count[0] > part_count[1]:
        raise ConfigError(f"{context}.part_count: expected 1 <= lo <= hi, got {list(part_count)}")
    return DamageConfig(
        enabled=bool(section.get("enabled", defaults.enabled)),
        scene_probability=_as_float(
            section.get("scene_probability", defaults.scene_probability),
            f"{context}.scene_probability",
        ),
        probability=_as_float(
            section.get("probability", defaults.probability), f"{context}.probability"
        ),
        part_severity=_as_pair(
            section.get("part_severity", defaults.part_severity), f"{context}.part_severity"
        ),
        chunk_volume_fraction=_as_pair(
            section.get("chunk_volume_fraction", defaults.chunk_volume_fraction),
            f"{context}.chunk_volume_fraction",
        ),
        max_part_volume_fraction=_as_float(
            section.get("max_part_volume_fraction", defaults.max_part_volume_fraction),
            f"{context}.max_part_volume_fraction",
        ),
        keypoint_clearance_m=_as_float(
            section.get("keypoint_clearance_m", defaults.keypoint_clearance_m),
            f"{context}.keypoint_clearance_m",
        ),
        protected_name_patterns=tuple(
            pattern.lower()
            for pattern in _strings(
                section.get("protected_name_patterns", defaults.protected_name_patterns),
                f"{context}.protected_name_patterns",
            )
        ),
        cutter_shapes=shapes,
        cutter_pool_size=_as_int(
            section.get("cutter_pool_size", defaults.cutter_pool_size),
            f"{context}.cutter_pool_size",
        ),
        removable_parts=_strings(
            section.get("removable_parts", defaults.removable_parts),
            f"{context}.removable_parts",
        ),
        part_count=part_count,
    )


def _check_removable_parts(
    robots: tuple[RobotConfig, ...], names: tuple[str, ...], context: str
) -> None:
    """Raise unless every name in *names* is a selectable damage part some robot defines."""
    valid = sorted(
        {part.name for robot in robots for part in robot.damage_parts if part.selectable}
    )
    unknown = [name for name in names if name not in valid]
    if unknown:
        raise ConfigError(f"{context}: unknown damage parts {unknown}; valid are {valid}")


def _deep_merge(base: TomlTable, override: TomlTable) -> TomlTable:
    """*override* laid over *base*. Tables merge key by key; anything else replaces."""
    merged = dict(base)
    for key, value in override.items():
        current = merged.get(key)
        if isinstance(current, dict) and isinstance(value, dict):
            merged[key] = _deep_merge(current, value)
        else:
            merged[key] = value
    return merged


def _load_raw(config_path: Path, seen: tuple[Path, ...] = ()) -> TomlTable:
    """Parse a config file, following ``extends`` so a variant need not copy the whole thing."""
    resolved = config_path.resolve()
    if resolved in seen:
        chain = " -> ".join(p.name for p in (*seen, resolved))
        raise ConfigError(f"extends cycle: {chain}")
    with open(resolved, "rb") as handle:
        raw: TomlTable = tomllib.load(handle)
    parent_name = raw.pop("extends", None)
    if parent_name is None:
        return raw
    parent = resolved.parent / str(parent_name)
    if Path(str(parent_name)).parent != Path("."):
        raise ConfigError(
            f"extends must name a file in the same directory, got {parent_name!r}: relative"
            " paths inside the inherited config resolve against the loaded file's directory"
        )
    if not parent.exists():
        raise ConfigError(f"extends target not found: {parent}")
    return _deep_merge(_load_raw(parent, (*seen, resolved)), raw)


def _apply_only_cage(
    cages: tuple[CageConfig, ...], name: "TomlValue | None"
) -> tuple[CageConfig, ...]:
    """Narrow the scene mix to one cage, which then takes every scene."""
    if name is None:
        return cages
    wanted = str(name)
    if wanted not in [cage.name for cage in cages]:
        raise ConfigError(
            f"only_cage is {wanted!r}; no [[cages]] entry has that name"
            f" (have {[cage.name for cage in cages]})"
        )
    return tuple(
        replace(cage, enabled=cage.name == wanted, probability=1.0 if cage.name == wanted else 0.0)
        for cage in cages
    )


ARENA_VENUE = "arena"


class DamageMode(str, Enum):
    CONFIG = "config"
    OFF = "off"
    ALL = "all"


def apply_venue(cfg: RenderConfig, venue: str | None) -> RenderConfig:
    """Pin every scene to one venue from the command line, the way ``only_cage`` does in a file."""
    if venue is None:
        return cfg
    if venue == ARENA_VENUE:
        return replace(cfg, cages=())
    return replace(cfg, cages=_apply_only_cage(cfg.cages, venue))


def apply_damage_mode(cfg: RenderConfig, mode: str) -> RenderConfig:
    """Override the ``[damage]`` split from the command line."""
    try:
        parsed = DamageMode(mode)
    except ValueError:
        raise ConfigError(
            f"damage mode must be one of {[m.value for m in DamageMode]}, got {mode!r}"
        ) from None
    if parsed is DamageMode.CONFIG:
        return cfg
    if parsed is DamageMode.OFF:
        return replace(cfg, damage=replace(cfg.damage, enabled=False))
    return replace(
        cfg, damage=replace(cfg.damage, enabled=True, scene_probability=1.0, probability=1.0)
    )


def apply_view(cfg: RenderConfig, view: str | None) -> RenderConfig:
    """Write every cage's frames in *view* from the command line. None keeps each cage's own."""
    if view is None:
        return cfg
    parsed = _parse_view(view, "--view")
    return replace(cfg, cages=tuple(replace(cage, view=parsed) for cage in cfg.cages))


def _parse_view(text: str, context: str) -> View:
    try:
        return View(text)
    except ValueError:
        raise ConfigError(
            f"{context}: unknown {text!r}; valid are {[v.value for v in View]}"
        ) from None


def apply_damage_parts(cfg: RenderConfig, names: list[str] | None) -> RenderConfig:
    """Pin the named parts this batch may remove from the command line."""
    if names is None:
        return cfg
    _check_removable_parts(cfg.robots, tuple(names), "--damage-parts")
    return replace(cfg, damage=replace(cfg.damage, removable_parts=tuple(names)))


def load_render_config(
    config_path: Path,
    launch_cwd: Path | None = None,
    project_root: Path | None = None,
) -> RenderConfig:
    """Load and validate config.toml into typed dataclasses."""
    if launch_cwd is None:
        launch_cwd = Path(os.getcwd())
    if project_root is None:
        project_root = _PROJECT_ROOT

    bootstrap = PathResolver(Path.cwd(), launch_cwd, project_root)
    resolved_config = bootstrap.resolve(config_path)
    if not resolved_config.exists():
        raise ConfigError(f"Config file not found: {config_path}")
    resolver = PathResolver(resolved_config.parent, launch_cwd, project_root)

    raw = _load_raw(resolved_config)

    if "output" not in raw:
        raise ConfigError("missing required section [output]")
    robots_raw = _tables(raw.get("robots", []), "[[robots]]")
    if not robots_raw:
        raise ConfigError("No [[robots]] entries found in config.")

    robots = tuple(_parse_robot(r, i) for i, r in enumerate(robots_raw))
    damage = _parse_damage(_table(raw.get("damage", {}), "[damage]"))
    _check_removable_parts(robots, damage.removable_parts, "[damage].removable_parts")

    return RenderConfig(
        output=_parse_output(_table(raw["output"], "[output]")),
        robots=robots,
        materials={
            name: _parse_material(name, _table(section, f"[materials.{name}]"))
            for name, section in _table(raw.get("materials", {}), "[materials]").items()
        },
        distractors=_parse_distractors(_table(raw.get("distractors", {}), "[distractors]")),
        environment=_parse_environment(_table(raw.get("environment", {}), "[environment]")),
        camera=_parse_camera(_table(raw.get("camera", {}), "[camera]")),
        scene=_parse_scene(_table(raw.get("scene", {}), "[scene]")),
        randomization=_parse_randomization(_table(raw.get("randomization", {}), "[randomization]")),
        cages=_apply_only_cage(_parse_cages(raw.get("cages", [])), raw.get("only_cage")),
        damage=damage,
        resolver=resolver,
    )
