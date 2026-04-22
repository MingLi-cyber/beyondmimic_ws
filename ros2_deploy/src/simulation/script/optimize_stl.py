#!/usr/bin/env python3
"""Batch optimize STL meshes by reducing triangle faces.

This script uses Open3D quadric decimation to reduce mesh faces so that
MuJoCo-friendly limits can be met (for example, <= 200000 triangles).
"""

from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path
from typing import Any


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Optimize STL face count with quadric decimation."
    )
    parser.add_argument(
        "input_path",
        type=Path,
        help="Input STL file or directory containing STL files.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help=(
            "Output directory. If omitted and --inplace is not set, optimized "
            "files are written to '<input_dir>/optimized_stl'."
        ),
    )
    parser.add_argument(
        "--inplace",
        action="store_true",
        help="Overwrite original STL files in place.",
    )
    parser.add_argument(
        "--max-faces",
        type=int,
        default=200000,
        help="Maximum triangle count after optimization (default: 200000).",
    )
    parser.add_argument(
        "--target-ratio",
        type=float,
        default=None,
        help=(
            "Optional ratio in (0, 1]. Target faces become min(max_faces, "
            "original_faces * target_ratio)."
        ),
    )
    parser.add_argument(
        "--recursive",
        action="store_true",
        help="Recursively search for STL files when input_path is a directory.",
    )
    parser.add_argument(
        "--keep-unmodified",
        action="store_true",
        help="Copy mesh to output even when no reduction is required.",
    )
    return parser.parse_args()


def collect_stl_files(input_path: Path, recursive: bool) -> list[Path]:
    if input_path.is_file():
        if input_path.suffix.lower() != ".stl":
            raise ValueError(f"Input file is not STL: {input_path}")
        return [input_path]

    if not input_path.is_dir():
        raise ValueError(f"Input path does not exist: {input_path}")

    pattern = "**/*.stl" if recursive else "*.stl"
    return sorted(input_path.glob(pattern))


def resolve_output_path(
    src: Path,
    input_path: Path,
    output_dir: Path | None,
    inplace: bool,
) -> Path:
    if inplace:
        return src

    if output_dir is None:
        if input_path.is_file():
            base_dir = input_path.parent / "optimized_stl"
        else:
            base_dir = input_path / "optimized_stl"
    else:
        base_dir = output_dir

    if input_path.is_file():
        return base_dir / src.name

    rel = src.relative_to(input_path)
    return base_dir / rel


def compute_target_faces(
    original_faces: int,
    max_faces: int,
    target_ratio: float | None,
) -> int:
    target = max_faces
    if target_ratio is not None:
        ratio_target = max(1, int(original_faces * target_ratio))
        target = min(target, ratio_target)

    return max(1, min(original_faces, target))


def _import_open3d() -> Any:
    try:
        import open3d as o3d  # pyright: ignore[reportMissingImports]
    except Exception as exc:  # pragma: no cover - runtime dependency check
        raise RuntimeError(
            "open3d is required. Install with: pip install open3d"
        ) from exc
    return o3d


def optimize_one(
    src_path: Path,
    dst_path: Path,
    max_faces: int,
    target_ratio: float | None,
    keep_unmodified: bool,
) -> tuple[int, int, bool]:
    o3d: Any = _import_open3d()

    mesh = o3d.io.read_triangle_mesh(str(src_path))
    if mesh.is_empty():
        raise ValueError(f"Failed to read mesh or mesh is empty: {src_path}")

    mesh.remove_duplicated_vertices()
    mesh.remove_duplicated_triangles()
    mesh.remove_degenerate_triangles()
    mesh.remove_non_manifold_edges()

    original_faces = len(mesh.triangles)
    target_faces = compute_target_faces(original_faces, max_faces, target_ratio)

    changed = target_faces < original_faces

    if changed:
        mesh = mesh.simplify_quadric_decimation(target_faces)
        mesh.remove_duplicated_vertices()
        mesh.remove_duplicated_triangles()
        mesh.remove_degenerate_triangles()
        mesh.remove_non_manifold_edges()

    optimized_faces = len(mesh.triangles)

    if changed or keep_unmodified:
        dst_path.parent.mkdir(parents=True, exist_ok=True)
        mesh.compute_vertex_normals()
        ok = o3d.io.write_triangle_mesh(str(dst_path), mesh, write_ascii=False)
        if not ok:
            raise RuntimeError(f"Failed to write optimized mesh: {dst_path}")

    return original_faces, optimized_faces, changed


def validate_args(args: argparse.Namespace) -> None:
    if args.inplace and args.output_dir is not None:
        raise ValueError("--inplace cannot be used together with --output-dir")

    if args.max_faces < 1:
        raise ValueError("--max-faces must be >= 1")

    if args.target_ratio is not None and not (0 < args.target_ratio <= 1.0):
        raise ValueError("--target-ratio must be in (0, 1]")


def main() -> int:
    args = parse_args()

    try:
        validate_args(args)
        files = collect_stl_files(args.input_path, args.recursive)
    except Exception as exc:
        print(f"Argument error: {exc}")
        return 2

    if not files:
        print("No STL files found.")
        return 1

    total = len(files)
    optimized_count = 0
    failed_count = 0

    print(f"Found {total} STL file(s).")

    for idx, src in enumerate(files, start=1):
        dst = resolve_output_path(
            src, args.input_path, args.output_dir, args.inplace
        )
        try:
            src_tmp = src
            if not args.inplace and dst.resolve() == src.resolve():
                src_tmp = src.with_suffix(".tmp_copy_input.stl")
                shutil.copy2(src, src_tmp)
            original, optimized, changed = optimize_one(
                src_tmp,
                dst,
                args.max_faces,
                args.target_ratio,
                args.keep_unmodified,
            )
            if src_tmp != src and src_tmp.exists():
                src_tmp.unlink()

            if changed:
                optimized_count += 1
                print(
                    f"[{idx}/{total}] optimized: {src} -> {dst} "
                    f"({original} -> {optimized} faces)"
                )
            else:
                status = "copied" if args.keep_unmodified else "skipped"
                print(
                    f"[{idx}/{total}] {status}: {src} "
                    f"({original} faces <= target)"
                )
        except Exception as exc:
            failed_count += 1
            print(f"[{idx}/{total}] failed: {src} ({exc})")

    print("\nSummary:")
    print(f"- total: {total}")
    print(f"- optimized: {optimized_count}")
    print(f"- failed: {failed_count}")

    return 0 if failed_count == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
