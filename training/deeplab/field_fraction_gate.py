"""Go / no-go gate for the field-crop arm (arm E of input_resolution_plan.md)."""

import argparse
import json
import random
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import NamedTuple, TypedDict

import cv2
import numpy as np
import torch

from auto_battlebot.segmentation.load_deeplabv3 import common_transforms, load_model

FLOOR_CLASS = 1
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}

Box = tuple[float, float, float, float]


@dataclass(frozen=True)
class FrameRow:
    """One sampled frame: field coverage, field box, and the label boxes when read."""

    path: str
    mask_frac: float
    bbox_frac: float
    field_box: Box | None
    boxes: list[Box] | None = None

    def to_json(self) -> dict[str, str | float | Box | list[Box] | None]:
        """The JSON record, with ``boxes`` only when labels were read."""
        out: dict[str, str | float | Box | list[Box] | None] = {
            "path": self.path,
            "mask_frac": self.mask_frac,
            "bbox_frac": self.bbox_frac,
            "field_box": self.field_box,
        }
        if self.boxes is not None:
            out["boxes"] = self.boxes
        return out


@dataclass(frozen=True)
class CorpusStats:
    mask_frac_median: float
    mask_frac_p10: float
    mask_frac_p90: float
    bbox_frac_median: float
    bbox_frac_p10: float
    bbox_frac_p90: float
    empty_mask_frames: int


@dataclass(frozen=True)
class CorpusSummary:
    corpus: str
    n: int
    stats: CorpusStats | None = None

    def to_json(self) -> dict[str, str | int | float]:
        """The JSON record, flattening the stats when the corpus had frames."""
        out: dict[str, str | int | float] = {"corpus": self.corpus, "n": self.n}
        if self.stats is not None:
            out.update(asdict(self.stats))
        return out


@dataclass(frozen=True)
class TradeoffRow:
    tensor: str
    pixels: int
    cropped: bool
    zoom: float
    padding: float
    aspect: float | None


def predict_field(
    model: torch.nn.Module,
    frame_bgr: np.ndarray,
    transform: torch.nn.Module,
    device: torch.device,
    image_size: int,
    pad_size: int,
) -> np.ndarray:
    """Return the binary field mask at the model's own output resolution."""
    rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
    resized = cv2.resize(rgb, (image_size, image_size), interpolation=cv2.INTER_LINEAR)
    tensor = transform(resized).unsqueeze(0).to(device)
    with torch.no_grad():
        pred = torch.argmax(model(tensor), dim=1).squeeze(0).cpu().numpy()
    if pad_size > 0:
        pred = pred[pad_size:-pad_size, pad_size:-pad_size]
    return (pred == FLOOR_CLASS).astype(np.uint8)


def field_box(mask: np.ndarray) -> tuple[float, float, float, float] | None:
    """Field bounding box as (x0, y0, x1, y1) fractions of the frame, or None if empty."""
    if not mask.any():
        return None
    ys, xs = np.nonzero(mask)
    h, w = mask.shape
    return (
        float(xs.min()) / w,
        float(ys.min()) / h,
        float(xs.max() + 1) / w,
        float(ys.max() + 1) / h,
    )


class FieldMeasure(NamedTuple):
    mask_frac: float
    bbox_frac: float
    bbox_aspect_mask: float


def measure(mask: np.ndarray) -> FieldMeasure:
    """Return the mask fraction, bbox fraction, and bbox aspect ratio in mask terms."""
    h, w = mask.shape
    area = float(h * w)
    covered = float(mask.sum())
    if covered == 0:
        return FieldMeasure(0.0, 0.0, 0.0)
    ys, xs = np.nonzero(mask)
    bh = float(ys.max() - ys.min() + 1)
    bw = float(xs.max() - xs.min() + 1)
    return FieldMeasure(covered / area, (bh * bw) / area, bw / bh)


def read_boxes(label_path: Path) -> list[tuple[float, float, float, float]]:
    """Normalized (x0, y0, x1, y1) label boxes, or empty if the file is missing."""
    if not label_path.exists():
        return []
    boxes = []
    for line in label_path.read_text().splitlines():
        parts = line.split()
        if len(parts) < 5:
            continue
        cx, cy, bw, bh = (float(v) for v in parts[1:5])
        boxes.append((cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2))
    return boxes


class MarginRow(TypedDict):
    margin: float
    kept: float
    whole: float
    zoom: float
    n_labels: int


def margin_retention(rows: list[FrameRow], margins: tuple[float, ...]) -> list[MarginRow]:
    """For each margin: share of labels surviving the crop, and the zoom the crop still buys."""
    out: list[MarginRow] = []
    for margin in margins:
        total = kept = whole = 0
        areas = []
        for row in rows:
            box = row.field_box
            if box is None:
                continue
            fx0, fy0, fx1, fy1 = box
            mx, my = (fx1 - fx0) * margin, (fy1 - fy0) * margin
            cx0, cy0 = max(fx0 - mx, 0.0), max(fy0 - my, 0.0)
            cx1, cy1 = min(fx1 + mx, 1.0), min(fy1 + my, 1.0)
            areas.append((cx1 - cx0) * (cy1 - cy0))
            for bx0, by0, bx1, by1 in row.boxes or []:
                iw = max(0.0, min(bx1, cx1) - max(bx0, cx0))
                ih = max(0.0, min(by1, cy1) - max(by0, cy0))
                visible = (iw * ih) / max((bx1 - bx0) * (by1 - by0), 1e-9)
                total += 1
                kept += visible >= 0.25
                whole += visible >= 0.999
        if not total:
            continue
        out.append(
            {
                "margin": margin,
                "kept": kept / total,
                "whole": whole / total,
                "zoom": 1.0 / float(np.sqrt(np.median(areas))),
                "n_labels": total,
            }
        )
    return out


def crop_dims(
    box: tuple[float, float, float, float], margin: float, src_w: float, src_h: float
) -> tuple[float, float]:
    """Pixel size of the field box grown by `margin` per side and clamped to the frame."""
    x0, y0, x1, y1 = box
    mx, my = (x1 - x0) * margin, (y1 - y0) * margin
    cx0, cy0 = max(x0 - mx, 0.0), max(y0 - my, 0.0)
    cx1, cy1 = min(x1 + mx, 1.0), min(y1 + my, 1.0)
    return (cx1 - cx0) * src_w, (cy1 - cy0) * src_h


def tensor_tradeoff(
    rows: list[FrameRow],
    tensors: list[tuple[int, int]],
    margin: float,
    src_w: float = 1280.0,
    src_h: float = 720.0,
) -> list[TradeoffRow]:
    """Zoom and padding for each engine input shape, cropped and uncropped."""
    base = min(640.0 / src_h, 640.0 / src_w)
    boxes = [r.field_box for r in rows if r.field_box]
    out: list[TradeoffRow] = []
    for th, tw in tensors:
        plain = min(th / src_h, tw / src_w)
        out.append(
            TradeoffRow(
                tensor=f"{th}x{tw}",
                pixels=th * tw,
                cropped=False,
                zoom=plain / base,
                padding=1.0 - (round(src_w * plain) * round(src_h * plain)) / (tw * th),
                aspect=None,
            )
        )
        zooms, pads, aspects = [], [], []
        for box in boxes:
            cw, ch = crop_dims(box, margin, src_w, src_h)
            scale = min(th / ch, tw / cw)
            zooms.append(scale / base)
            pads.append(1.0 - (round(cw * scale) * round(ch * scale)) / (tw * th))
            aspects.append(cw / ch)
        if not zooms:
            continue
        out.append(
            TradeoffRow(
                tensor=f"{th}x{tw}",
                pixels=th * tw,
                cropped=True,
                zoom=float(np.median(zooms)),
                padding=float(np.median(pads)),
                aspect=float(np.median(aspects)),
            )
        )
    return out


def sample_images(root: Path, n: int, rng: random.Random) -> list[Path]:
    files = [p for p in sorted(root.rglob("*")) if p.suffix.lower() in IMAGE_SUFFIXES]
    if len(files) <= n:
        return files
    return rng.sample(files, n)


def summarize(name: str, rows: list[FrameRow]) -> CorpusSummary:
    if not rows:
        return CorpusSummary(name, 0)
    mask = np.array([r.mask_frac for r in rows])
    bbox = np.array([r.bbox_frac for r in rows])
    stats = CorpusStats(
        mask_frac_median=float(np.median(mask)),
        mask_frac_p10=float(np.percentile(mask, 10)),
        mask_frac_p90=float(np.percentile(mask, 90)),
        bbox_frac_median=float(np.median(bbox)),
        bbox_frac_p10=float(np.percentile(bbox, 10)),
        bbox_frac_p90=float(np.percentile(bbox, 90)),
        empty_mask_frames=int((mask == 0).sum()),
    )
    return CorpusSummary(name, len(rows), stats)


def run_corpus(
    name: str,
    images: list[Path],
    model: torch.nn.Module,
    transform: torch.nn.Module,
    device: torch.device,
    image_size: int,
    pad_size: int,
    with_labels: bool = False,
) -> tuple[CorpusSummary, list[FrameRow]]:
    rows: list[FrameRow] = []
    for i, path in enumerate(images):
        frame = cv2.imread(str(path))
        if frame is None:
            continue
        mask = predict_field(model, frame, transform, device, image_size, pad_size)
        mask_frac, bbox_frac, _ = measure(mask)
        boxes = None
        if with_labels:
            boxes = read_boxes(path.parent.parent / "labels" / f"{path.stem}.txt")
        rows.append(FrameRow(str(path), mask_frac, bbox_frac, field_box(mask), boxes))
        if (i + 1) % 50 == 0:
            print(f"  {name}: {i + 1}/{len(images)}", flush=True)
    return summarize(name, rows), rows


def report_crop_tradeoffs(
    per_frame: dict[str, list[FrameRow]],
    margins: tuple[float, ...],
    tensor_specs: list[str],
) -> None:
    """Print the two tables that decide arm E: margin vs. labels, and crop vs. tensor shape."""
    tensors = [(int(t.split("x")[0]), int(t.split("x")[1])) for t in tensor_specs]
    corpora = (
        ("train", per_frame["train"]),
        ("eval", [r for k, v in per_frame.items() if k != "train" for r in v]),
    )
    for name, rows in corpora:
        print(f"\n{name}: crop margin vs. labels kept and zoom remaining")
        print(f"  {'margin':>7} {'kept':>7} {'whole':>7} {'zoom':>7}")
        for r in margin_retention(rows, margins):
            print(
                f"  {r['margin']:>7.2f} {r['kept'] * 100:>6.1f}% {r['whole'] * 100:>6.1f}% "
                f"{r['zoom']:>6.2f}x"
            )

    for name, rows in corpora:
        print(f"\n{name}: what the crop is worth once letterboxed into a real engine input")
        print(f"  {'tensor':>9} {'px':>9} {'zoom vs A':>10} {'padding':>9}  source")
        for t in tensor_tradeoff(rows, tensors, margin=0.20):
            label = "field crop" if t.cropped else "no crop"
            print(
                f"  {t.tensor:>9} {t.pixels:>9,} {t.zoom:>9.2f}x {t.padding * 100:>8.1f}%  {label}"
            )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--train-images", type=Path, required=True)
    parser.add_argument("--eval-root", type=Path, required=True)
    parser.add_argument("--sample", type=int, default=300, help="frames per corpus")
    parser.add_argument("--device", default="", help="cpu / cuda; default auto")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument(
        "--labels",
        action="store_true",
        help="also report, per margin, what share of annotated robots survives the crop and how "
        "much zoom is left once that margin is applied. This is what decides arm E.",
    )
    parser.add_argument(
        "--margins",
        type=float,
        nargs="+",
        default=[0.0, 0.1, 0.2, 0.35, 0.5],
        help="crop margins to evaluate, as a fraction of the field box per side",
    )
    parser.add_argument(
        "--tensors",
        nargs="+",
        default=["640x640", "384x640", "576x1024", "320x1024"],
        metavar="HxW",
        help="engine input shapes to price the crop against, as HxW",
    )
    parser.add_argument("--output", type=Path, default=None, help="write JSON here")
    args = parser.parse_args()

    device = torch.device(args.device or ("cuda" if torch.cuda.is_available() else "cpu"))
    model, cfg = load_model(args.model, device)
    transform = common_transforms(pad_size=cfg.pad_size)
    rng = random.Random(args.seed)

    results: list[CorpusSummary] = []
    per_frame: dict[str, list[FrameRow]] = {}

    train_images = sample_images(args.train_images, args.sample, rng)
    summary, rows = run_corpus(
        "train", train_images, model, transform, device, cfg.image_size, cfg.pad_size, args.labels
    )
    results.append(summary)
    per_frame["train"] = rows

    for rec in sorted(p for p in args.eval_root.iterdir() if (p / "images").is_dir()):
        images = sample_images(rec / "images", args.sample, rng)
        summary, rows = run_corpus(
            f"eval:{rec.name}",
            images,
            model,
            transform,
            device,
            cfg.image_size,
            cfg.pad_size,
            args.labels,
        )
        results.append(summary)
        per_frame[rec.name] = rows

    print(f"\n{'corpus':<52} {'n':>5} {'mask%':>8} {'bbox%':>8} {'bbox p10-p90':>16}")
    for r in results:
        s = r.stats
        if s is None:
            continue
        print(
            f"{r.corpus:<52} {r.n:>5} "
            f"{s.mask_frac_median * 100:>7.1f}% "
            f"{s.bbox_frac_median * 100:>7.1f}% "
            f"{s.bbox_frac_p10 * 100:>6.1f}-{s.bbox_frac_p90 * 100:<.1f}%"
        )

    if args.labels:
        report_crop_tradeoffs(per_frame, tuple(args.margins), args.tensors)

    if args.output:
        report = {
            "summary": [r.to_json() for r in results],
            "frames": {k: [row.to_json() for row in v] for k, v in per_frame.items()},
        }
        args.output.write_text(json.dumps(report, indent=2))
        print(f"\nwrote {args.output}")


if __name__ == "__main__":
    main()
