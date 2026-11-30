#!/usr/bin/env python3
"""Remove annotation lines with the given class IDs from YOLO label files."""

import argparse
import multiprocessing as mp
import shutil
import sys
from collections.abc import Iterable
from dataclasses import dataclass, field
from pathlib import Path

from tqdm import tqdm

IMAGE_EXTENSIONS = (".jpg", ".jpeg", ".png", ".bmp", ".tiff", ".webp")


@dataclass(frozen=True)
class WorkerContext:
    dataset_dir: Path
    labels_root: Path
    output_dir: Path | None
    labels_to_remove: set[int]
    skip_copy_images: bool
    dry_run: bool


@dataclass
class LabelResult:
    label_path: str
    malformed_count: int
    removed_count: int
    classes_before: set[int]
    hit_labels: set[int]
    has_valid_labels: bool
    written: bool = False
    image_copied: bool = False
    missing_image_for_label: str | None = None
    dry_run_action: str | None = None


WORKER_CONTEXT: WorkerContext | None = None


def find_label_files(dataset_dir: Path) -> tuple[list[Path], Path]:
    labels_root = dataset_dir / "labels" if (dataset_dir / "labels").is_dir() else dataset_dir
    return sorted(labels_root.rglob("*.txt")), labels_root


def find_existing_image_for_prefix(prefix_no_suffix: Path) -> Path | None:
    parent = prefix_no_suffix.parent
    stem = prefix_no_suffix.name
    if not parent.is_dir():
        return None

    for candidate in parent.glob(f"{stem}.*"):
        if candidate.is_file() and candidate.suffix.lower() in IMAGE_EXTENSIONS:
            return candidate
    return None


def find_paired_image(label_path: Path, dataset_dir: Path, labels_root: Path) -> Path | None:
    candidate_prefixes: list[Path] = []

    images_root = dataset_dir / "images"
    if images_root.is_dir():
        try:
            rel_no_suffix = label_path.relative_to(labels_root).with_suffix("")
            candidate_prefixes.append(images_root / rel_no_suffix)
        except ValueError:
            pass

    candidate_prefixes.append(label_path.with_suffix(""))

    parts = label_path.parts
    if "labels" in parts:
        idx = parts.index("labels")
        prefix = Path(*parts[:idx])
        rel_no_suffix = Path(*parts[idx + 1 :]).with_suffix("")
        candidate_prefixes.append(prefix / "images" / rel_no_suffix)

    try:
        rel = label_path.relative_to(dataset_dir)
        rel_parts = list(rel.parts)
        if "labels" in rel_parts:
            idx = rel_parts.index("labels")
            rel_no_suffix = Path(*rel_parts[idx + 1 :]).with_suffix("")
            candidate_prefixes.append(dataset_dir / "images" / rel_no_suffix)
    except ValueError:
        pass

    for prefix in candidate_prefixes:
        candidate = find_existing_image_for_prefix(prefix)
        if candidate is not None:
            return candidate
    return None


def remove_label_lines(
    lines: list[str], labels_to_remove: set[int]
) -> tuple[list[str], set[int], int, int]:
    filtered_lines: list[str] = []
    classes_before: set[int] = set()
    malformed_count = 0
    removed_count = 0

    for raw_line in lines:
        stripped = raw_line.strip()
        if not stripped:
            continue

        parts = stripped.split()
        try:
            src_cls = int(parts[0])
        except (ValueError, IndexError):
            malformed_count += 1
            continue

        classes_before.add(src_cls)
        if src_cls in labels_to_remove:
            removed_count += 1
            continue
        filtered_lines.append(" ".join(parts))

    return filtered_lines, classes_before, malformed_count, removed_count


def init_worker(
    dataset_dir: str,
    labels_root: str,
    output_dir: str | None,
    labels_to_remove: set[int],
    skip_copy_images: bool,
    dry_run: bool,
) -> None:
    global WORKER_CONTEXT
    WORKER_CONTEXT = WorkerContext(
        dataset_dir=Path(dataset_dir),
        labels_root=Path(labels_root),
        output_dir=Path(output_dir) if output_dir else None,
        labels_to_remove=labels_to_remove,
        skip_copy_images=skip_copy_images,
        dry_run=dry_run,
    )


def process_label_file(label_path_str: str) -> LabelResult:
    label_path = Path(label_path_str)
    assert WORKER_CONTEXT is not None
    dataset_dir = WORKER_CONTEXT.dataset_dir
    labels_root = WORKER_CONTEXT.labels_root
    output_dir = WORKER_CONTEXT.output_dir
    labels_to_remove = WORKER_CONTEXT.labels_to_remove
    skip_copy_images = WORKER_CONTEXT.skip_copy_images
    dry_run = WORKER_CONTEXT.dry_run

    lines = label_path.read_text().splitlines()
    filtered, classes_before, malformed_count, removed_count = remove_label_lines(
        lines, labels_to_remove
    )

    result = LabelResult(
        label_path=str(label_path),
        malformed_count=malformed_count,
        removed_count=removed_count,
        classes_before=classes_before,
        hit_labels=classes_before & labels_to_remove,
        has_valid_labels=bool(classes_before),
    )

    if not classes_before:
        return result

    if output_dir is not None:
        rel = label_path.relative_to(dataset_dir)
        dest = output_dir / rel
    else:
        dest = label_path

    if dry_run:
        result.dry_run_action = (
            f"removed={removed_count} from classes={sorted(classes_before)} => {dest}"
        )
        return result

    paired_image = find_paired_image(label_path, dataset_dir, labels_root)
    dest.parent.mkdir(parents=True, exist_ok=True)
    if filtered:
        dest.write_text("\n".join(filtered) + "\n")
    else:
        dest.write_text("")
    result.written = True

    if not skip_copy_images and output_dir is not None and paired_image and paired_image.exists():
        img_rel = paired_image.relative_to(dataset_dir)
        img_dest = output_dir / img_rel
        img_dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(paired_image, img_dest)
        result.image_copied = True
    elif not skip_copy_images and output_dir is not None:
        result.missing_image_for_label = str(label_path)

    return result


def copy_dataset_yaml_if_present(dataset_dir: Path, output_dir: Path) -> Path | None:
    for name in ("data.yaml", "data.yml"):
        src = dataset_dir / name
        if src.exists():
            dst = output_dir / name
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
            return dst
    return None


@dataclass
class RemovalStats:
    written_count: int = 0
    image_copy_count: int = 0
    missing_paired_image_count: int = 0
    missing_paired_image_examples: list[str] = field(default_factory=list)
    skipped_malformed_total: int = 0
    removed_annotations_total: int = 0
    files_with_removals: int = 0
    hit_labels: set[int] = field(default_factory=set)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Remove class IDs from YOLO label files")
    parser.add_argument("dataset", type=str, help="Path to dataset directory")
    parser.add_argument(
        "label_ids",
        type=int,
        nargs="+",
        help="Class IDs to remove from annotation lines",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=str,
        default=None,
        help="Output directory (default: overwrite in place)",
    )
    parser.add_argument(
        "--skip-copy-images",
        action="store_true",
        help="When using --output, do not copy paired images",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print what would be done without writing files",
    )
    parser.add_argument(
        "-j",
        "--jobs",
        type=int,
        default=0,
        help="Worker processes (default: CPU count)",
    )
    return parser


def accumulate_result(stats: RemovalStats, result: LabelResult, dry_run: bool) -> None:
    stats.skipped_malformed_total += result.malformed_count
    stats.removed_annotations_total += result.removed_count
    stats.hit_labels.update(result.hit_labels)
    if result.removed_count > 0:
        stats.files_with_removals += 1

    if dry_run and result.has_valid_labels:
        label_name = Path(result.label_path).name
        print(f"  {label_name}: {result.dry_run_action}")

    if result.written:
        stats.written_count += 1

    if result.image_copied:
        stats.image_copy_count += 1
    elif result.missing_image_for_label is not None:
        stats.missing_paired_image_count += 1
        if len(stats.missing_paired_image_examples) < 5:
            stats.missing_paired_image_examples.append(result.missing_image_for_label)


def consume_results(
    progress_iter: Iterable[LabelResult], stats: RemovalStats, dry_run: bool
) -> None:
    for result in progress_iter:
        accumulate_result(stats, result, dry_run)


def print_summary(
    stats: RemovalStats,
    dry_run: bool,
    dataset_dir: Path,
    output_dir: Path | None,
    labels_to_remove: set[int],
) -> None:
    if stats.skipped_malformed_total:
        print(f"Skipped {stats.skipped_malformed_total} malformed label lines")

    missing_labels = sorted(labels_to_remove - stats.hit_labels)
    if missing_labels:
        print(
            "Warning: requested label IDs not found in parsed annotations: "
            + ", ".join(str(v) for v in missing_labels)
        )

    if not dry_run:
        target = output_dir if output_dir else dataset_dir
        print(
            f"Done. Wrote {stats.written_count} label files"
            f" and {stats.image_copy_count} images to {target}"
        )
        print(
            f"Removed {stats.removed_annotations_total} label annotations"
            f" across {stats.files_with_removals} files"
        )
        if output_dir is not None:
            copied_yaml = copy_dataset_yaml_if_present(dataset_dir, output_dir)
            if copied_yaml:
                print(f"Copied dataset yaml -> {copied_yaml}")
        if stats.missing_paired_image_count:
            print(
                f"Could not find paired images for {stats.missing_paired_image_count} label files"
            )
            for sample in stats.missing_paired_image_examples:
                print(f"  missing image for label: {sample}")
    else:
        print("Dry run complete.")


def main() -> None:
    parser = build_arg_parser()
    args = parser.parse_args()

    dataset_dir = Path(args.dataset)
    output_dir = Path(args.output) if args.output else None
    labels_to_remove = set(args.label_ids)

    if not dataset_dir.is_dir():
        print(f"Error: dataset directory not found: {dataset_dir}", file=sys.stderr)
        sys.exit(1)
    if not labels_to_remove:
        print("Error: provide at least one label ID", file=sys.stderr)
        sys.exit(1)

    print(f"Remove labels: {sorted(labels_to_remove)}")
    label_files, labels_root = find_label_files(dataset_dir)
    if not label_files:
        print(f"No .txt label files found in {dataset_dir}", file=sys.stderr)
        sys.exit(1)
    print(f"Found {len(label_files)} label files")

    stats = RemovalStats()

    jobs = args.jobs if args.jobs > 0 else (mp.cpu_count() or 1)
    jobs = max(1, jobs)
    print(f"Using {jobs} worker process(es)")

    worker_inputs = [str(p) for p in label_files]
    if jobs == 1:
        init_worker(
            str(dataset_dir),
            str(labels_root),
            str(output_dir) if output_dir else None,
            labels_to_remove,
            args.skip_copy_images,
            args.dry_run,
        )
        results_iter = map(process_label_file, worker_inputs)
        progress_iter = tqdm(results_iter, total=len(worker_inputs), desc="Removing labels")
    else:
        with mp.Pool(
            processes=jobs,
            initializer=init_worker,
            initargs=(
                str(dataset_dir),
                str(labels_root),
                str(output_dir) if output_dir else None,
                labels_to_remove,
                args.skip_copy_images,
                args.dry_run,
            ),
        ) as pool:
            results_iter = pool.imap_unordered(process_label_file, worker_inputs, chunksize=64)
            progress_iter = tqdm(results_iter, total=len(worker_inputs), desc="Removing labels")

            consume_results(progress_iter, stats, args.dry_run)

        progress_iter.close()

    if jobs == 1:
        consume_results(progress_iter, stats, args.dry_run)

    print_summary(stats, args.dry_run, dataset_dir, output_dir, labels_to_remove)


if __name__ == "__main__":
    main()
