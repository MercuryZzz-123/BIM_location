#!/usr/bin/env python3
"""Break down M3 first-frame quality metrics by residual, G_dist, and z."""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import diagnose_m3_icp as diag


def load_font(size: int) -> ImageFont.ImageFont:
    for name in ("DejaVuSans.ttf", "Arial.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


def percentile(values: np.ndarray, q: float) -> float:
    return float(np.percentile(values, q)) if values.size else math.nan


def fmt(value: float, digits: int = 3) -> str:
    return "n/a" if not math.isfinite(value) else f"{value:.{digits}f}"


def draw_histogram(
    path: Path,
    title: str,
    values: np.ndarray,
    bins: list[float],
    xlabel: str,
    threshold: float | None = None,
) -> None:
    width, height = 1100, 520
    ml, mr, mt, mb = 82, 35, 58, 74
    img = Image.new("RGB", (width, height), (255, 255, 255))
    draw = ImageDraw.Draw(img)
    font = load_font(22)
    small = load_font(15)
    axis = (70, 70, 70)
    draw.text((ml, 20), title, fill=(20, 20, 20), font=font)
    draw.line((ml, mt, ml, height - mb), fill=axis, width=2)
    draw.line((ml, height - mb, width - mr, height - mb), fill=axis, width=2)
    if values.size == 0:
        draw.text((ml + 20, mt + 40), "no samples", fill=(120, 120, 120), font=font)
        img.save(path)
        return

    counts, edges = np.histogram(values, bins=np.asarray(bins, dtype=float))
    max_count = max(int(counts.max()), 1)
    plot_w = width - ml - mr
    plot_h = height - mt - mb
    for i, count in enumerate(counts):
        x0 = ml + int(i / len(counts) * plot_w)
        x1 = ml + int((i + 1) / len(counts) * plot_w) - 1
        y1 = height - mb
        y0 = y1 - int(float(count) / max_count * plot_h)
        draw.rectangle((x0, y0, x1, y1), fill=(0, 114, 178))
    for i in range(5):
        y = height - mb - int(i / 4 * plot_h)
        count = max_count * i / 4
        draw.line((ml, y, width - mr, y), fill=(232, 232, 232), width=1)
        draw.text((20, y - 8), f"{count:.0f}", fill=axis, font=small)
    for i in range(0, len(edges), max(1, len(edges) // 6)):
        x = ml + int(i / (len(edges) - 1) * plot_w)
        draw.line((x, height - mb, x, height - mb + 5), fill=axis, width=1)
        draw.text((x - 22, height - mb + 12), f"{edges[i]:.2g}", fill=axis, font=small)
    if threshold is not None and edges[0] <= threshold <= edges[-1]:
        x = ml + int((threshold - edges[0]) / (edges[-1] - edges[0]) * plot_w)
        draw.line((x, mt, x, height - mb), fill=(213, 94, 0), width=3)
        draw.text((x + 6, mt + 6), f"thr {threshold:g}", fill=(213, 94, 0), font=small)
    draw.text((width // 2 - 60, height - 32), xlabel, fill=axis, font=small)
    img.save(path)


def point_breakdown(points_xy: np.ndarray, pose: tuple[float, float, float], maps: diag.MapIndex):
    world = diag.transform_points_2d(points_xy, pose)
    residuals = np.full(len(world), np.nan, dtype=float)
    gdist = np.full(len(world), np.nan, dtype=float)
    for i, point in enumerate(world):
        residual = maps.nearest_line_residual(point)
        if residual is not None:
            residuals[i] = residual
        distance = maps.dist_value(point)
        if distance is not None:
            gdist[i] = distance
    return world, residuals, gdist


def summarize_variant(
    name: str,
    points_xy: np.ndarray,
    points_xyz: np.ndarray,
    maps: diag.MapIndex,
) -> dict:
    _world, residuals, gdist = point_breakdown(points_xy, diag.INIT2, maps)
    corr = np.isfinite(residuals)
    inlier = corr & (residuals < diag.INLIER_DIST)
    free = np.isfinite(gdist) & (gdist > diag.FREE_SAFE_DIST)
    near_wall = np.isfinite(gdist) & (gdist <= diag.FREE_SAFE_DIST)
    return {
        "variant": name,
        "points": len(points_xy),
        "correspondences": int(corr.sum()),
        "inliers": int(inlier.sum()),
        "inlier_ratio_all_points": float(inlier.sum() / len(points_xy)) if len(points_xy) else math.nan,
        "inlier_ratio_correspondences": float(inlier.sum() / corr.sum()) if corr.sum() else math.nan,
        "free_space_consistency": float(free.sum() / len(points_xy)) if len(points_xy) else math.nan,
        "near_wall_endpoint_ratio": float(near_wall.sum() / len(points_xy)) if len(points_xy) else math.nan,
        "no_correspondence_ratio": float((~corr).sum() / len(points_xy)) if len(points_xy) else math.nan,
        "residual_p50": percentile(residuals[np.isfinite(residuals)], 50),
        "residual_p90": percentile(residuals[np.isfinite(residuals)], 90),
        "gdist_p10": percentile(gdist[np.isfinite(gdist)], 10),
        "gdist_p50": percentile(gdist[np.isfinite(gdist)], 50),
        "gdist_p90": percentile(gdist[np.isfinite(gdist)], 90),
        "base_z_p10": percentile(points_xyz[:, 2], 10),
        "base_z_p50": percentile(points_xyz[:, 2], 50),
        "base_z_p90": percentile(points_xyz[:, 2], 90),
    }, residuals, gdist


def write_csv(path: Path, rows: list[dict]) -> None:
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def variant_xyz(variant: diag.PreprocessVariant, raw: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    radius = np.hypot(raw[:, 0], raw[:, 1])
    if variant.z_mode == "livox":
        z_values = raw[:, 2]
        z_mask = (z_values >= diag.Z_FLOOR) & (z_values <= diag.Z_CEILING)
    elif variant.z_mode == "base":
        z_values = variant.transform(raw)[:, 2]
        z_mask = (z_values >= diag.Z_FLOOR) & (z_values <= diag.Z_CEILING)
    elif variant.z_mode == "wide_livox":
        z_values = raw[:, 2]
        z_mask = (z_values >= -1.0) & (z_values <= 3.5)
    else:
        raise ValueError(variant.z_mode)
    mask = z_mask & (radius >= diag.R_MIN) & (radius <= diag.R_MAX)
    down_raw = diag.voxel_downsample(raw[mask], diag.VOXEL)
    base = variant.transform(down_raw)
    return base[:, :2], base


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--bim-dir", required=True, type=Path)
    parser.add_argument("--out-dir", required=True, type=Path)
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    clouds, _tf = diag.read_first_clouds(args.bag, 1)
    if not clouds:
        raise RuntimeError("no lidar clouds found")
    raw = clouds[0]["xyz"]
    maps = diag.MapIndex(args.bim_dir)
    variants = {v.name: v for v in diag.make_variants()}
    selected = ["current_livox_z", "current_base_z", "current_wide_livox_z"]

    rows: list[dict] = []
    for name in selected:
        points_xy, points_xyz = variant_xyz(variants[name], raw)
        row, residuals, gdist = summarize_variant(name, points_xy, points_xyz, maps)
        rows.append(row)
        draw_histogram(
            args.out_dir / f"{name}_residual_hist.png",
            f"{name} correspondence residuals",
            residuals[np.isfinite(residuals)],
            [i * 0.025 for i in range(0, 25)],
            "residual to nearest L_map line (m)",
            threshold=diag.INLIER_DIST,
        )
        draw_histogram(
            args.out_dir / f"{name}_gdist_hist.png",
            f"{name} endpoint G_dist",
            gdist[np.isfinite(gdist)],
            [i * 0.1 for i in range(0, 41)],
            "G_dist at endpoint (m)",
            threshold=diag.FREE_SAFE_DIST,
        )
        draw_histogram(
            args.out_dir / f"{name}_base_z_hist.png",
            f"{name} base-frame z after filtering",
            points_xyz[:, 2],
            [(-1.0 + i * 0.1) for i in range(0, 51)],
            "base-frame z (m)",
            threshold=diag.Z_FLOOR,
        )

    write_csv(args.out_dir / "first_frame_quality_breakdown.csv", rows)
    lines = [
        "# First Frame Quality Breakdown",
        "",
        "This breaks down why the current quality gates reject the first running2 frame at init2.",
        "",
        "| variant | points | corr | inliers/all | inliers/corr | no corr | free endpoint | near-wall endpoint | residual p50/p90 | G_dist p10/p50/p90 | base z p10/p50/p90 |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for row in rows:
        lines.append(
            f"| {row['variant']} | {row['points']} | {row['correspondences']} | "
            f"{fmt(row['inlier_ratio_all_points'])} | {fmt(row['inlier_ratio_correspondences'])} | "
            f"{fmt(row['no_correspondence_ratio'])} | {fmt(row['free_space_consistency'])} | "
            f"{fmt(row['near_wall_endpoint_ratio'])} | "
            f"{fmt(row['residual_p50'])}/{fmt(row['residual_p90'])} | "
            f"{fmt(row['gdist_p10'])}/{fmt(row['gdist_p50'])}/{fmt(row['gdist_p90'])} | "
            f"{fmt(row['base_z_p10'])}/{fmt(row['base_z_p50'])}/{fmt(row['base_z_p90'])} |"
        )
    lines += [
        "",
        "Interpretation:",
        "",
        "- `inliers/all` is the value closest to the current M3 `inlier_ratio` gate.",
        "- `inliers/corr` shows that many found correspondences are geometrically reasonable; the all-point denominator is what keeps the gate low.",
        "- `near-wall endpoint` is the complement of the current endpoint free-space test. Wall ICP naturally benefits from near-wall endpoints, so this metric can conflict with scan-to-wall ICP.",
        "",
    ]
    (args.out_dir / "quality_breakdown.md").write_text("\n".join(lines))


if __name__ == "__main__":
    main()
