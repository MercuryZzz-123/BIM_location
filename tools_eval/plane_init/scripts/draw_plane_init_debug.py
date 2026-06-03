#!/usr/bin/env python3
"""Draw a BIM overlay from bim_plane_init CSV debug outputs.

This script intentionally depends only on numpy and Pillow. The workspace's
matplotlib/OpenCV Python wheels are not ABI-compatible with the local numpy.
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont


REPO_ROOT = Path(__file__).resolve().parents[3]


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def _font(path: str, size: int):
    try:
        return ImageFont.truetype(path, size)
    except Exception:
        return ImageFont.load_default()


def _pose_row(result_dir: Path) -> dict[str, str]:
    rows = _read_csv(result_dir / "candidates.csv")
    if not rows:
        raise RuntimeError(f"empty candidates.csv in {result_dir}")
    return rows[0]


def _load_points(result_dir: Path) -> np.ndarray:
    path = result_dir / "accumulated_points_map.csv"
    if not path.exists():
        raise RuntimeError(f"missing {path}")
    rows = _read_csv(path)
    points = []
    for row in rows:
        points.append((float(row["map_x"]), float(row["map_y"]), float(row["map_z"])))
    return np.asarray(points, dtype=float)


def _load_scan_planes(result_dir: Path) -> list[dict[str, str]]:
    path = result_dir / "scan_planes_base.csv"
    return _read_csv(path) if path.exists() else []


def _load_matched_bim(result_dir: Path) -> list[dict[str, str]]:
    path = result_dir / "matched_bim_planes.csv"
    return _read_csv(path) if path.exists() else []


def _world_transform(bounds: np.ndarray, width: int, height: int):
    pad_l, pad_r, pad_t, pad_b = 80, 410, 50, 80
    min_xy = bounds.min(axis=0) - 1.0
    max_xy = bounds.max(axis=0) + 1.0
    min_x, min_y = min_xy
    max_x, max_y = max_xy
    plot_w = width - pad_l - pad_r
    plot_h = height - pad_t - pad_b
    scale = min(plot_w / (max_x - min_x), plot_h / (max_y - min_y))
    used_w = (max_x - min_x) * scale
    used_h = (max_y - min_y) * scale
    off_x = pad_l + (plot_w - used_w) / 2.0
    off_y = pad_t + (plot_h - used_h) / 2.0

    def to_px(x: float, y: float) -> tuple[float, float]:
        return off_x + (x - min_x) * scale, off_y + (max_y - y) * scale

    return to_px, (pad_l, pad_t, plot_w, plot_h), (min_x, min_y, max_x, max_y)


def draw_overlay(result_dir: Path, bim_data_dir: Path, output: Path) -> None:
    best = _pose_row(result_dir)
    points = _load_points(result_dir)
    scan_planes = _load_scan_planes(result_dir)
    matched_bim = _load_matched_bim(result_dir)

    lmap = np.load(bim_data_dir / "L_map.npz")
    p1 = lmap["p1"].astype(float)
    p2 = lmap["p2"].astype(float)

    pose_x = float(best["x"])
    pose_y = float(best["y"])
    yaw = float(best["yaw_rad"])
    matched_indices = {int(row["bim_index"]) for row in matched_bim if row.get("bim_index")}
    if not matched_indices:
        matched_indices = {
            int(best["bim_index_0"]),
            int(best["bim_index_1"]),
            int(best["bim_index_2"]),
        }

    bounds_parts = [p1, p2, np.array([[pose_x, pose_y]], dtype=float)]
    if len(points):
        bounds_parts.append(points[:, :2])
    for row in scan_planes:
        bounds_parts.append(
            np.array(
                [
                    [float(row["map_p1_x"]), float(row["map_p1_y"])],
                    [float(row["map_p2_x"]), float(row["map_p2_y"])],
                ],
                dtype=float,
            )
        )
    bounds = np.vstack(bounds_parts)

    width, height = 1700, 1250
    image = Image.new("RGB", (width, height), (248, 249, 250))
    draw = ImageDraw.Draw(image)
    font = _font("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 20)
    font_bold = _font("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 24)
    font_small = _font("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 16)

    to_px, plot, world = _world_transform(bounds[:, :2], width, height)
    pad_l, pad_t, plot_w, plot_h = plot
    min_x, min_y, max_x, max_y = world

    def draw_line(a: np.ndarray, b: np.ndarray, color: tuple[int, int, int], line_width: int) -> None:
        draw.line([to_px(float(a[0]), float(a[1])), to_px(float(b[0]), float(b[1]))],
                  fill=color, width=line_width)

    draw.rectangle([pad_l, pad_t, pad_l + plot_w, pad_t + plot_h],
                   outline=(215, 220, 226), width=2)

    for gx in np.arange(math.floor(min_x / 5.0) * 5.0, max_x + 0.01, 5.0):
        x0, y0 = to_px(float(gx), min_y)
        x1, y1 = to_px(float(gx), max_y)
        draw.line([(x0, y0), (x1, y1)], fill=(235, 238, 242), width=1)
        if pad_l <= x0 <= pad_l + plot_w:
            draw.text((x0 + 3, pad_t + plot_h + 8), f"{gx:g}",
                      fill=(105, 112, 122), font=font_small)
    for gy in np.arange(math.floor(min_y / 5.0) * 5.0, max_y + 0.01, 5.0):
        x0, y0 = to_px(min_x, float(gy))
        x1, y1 = to_px(max_x, float(gy))
        draw.line([(x0, y0), (x1, y1)], fill=(235, 238, 242), width=1)
        if pad_t <= y0 <= pad_t + plot_h:
            draw.text((18, y0 - 9), f"{gy:g}", fill=(105, 112, 122), font=font_small)

    for i, (a, b) in enumerate(zip(p1, p2)):
        if i in matched_indices:
            continue
        draw_line(a, b, (128, 137, 148), 3)

    # Point cloud by height. Use two colors so walls/floor clutter can be separated visually.
    if len(points):
        for x, y, z in points:
            px, py = to_px(float(x), float(y))
            color = (50, 120, 255) if z > 0.8 else (80, 180, 130)
            draw.rectangle([px - 1, py - 1, px + 1, py + 1], fill=color)

    for row in scan_planes:
        a = np.array([float(row["map_p1_x"]), float(row["map_p1_y"])])
        b = np.array([float(row["map_p2_x"]), float(row["map_p2_y"])])
        draw_line(a, b, (20, 95, 235), 6)
        mx, my = (a + b) * 0.5
        draw.text(to_px(float(mx), float(my)), f"S{row['rank']}", fill=(15, 60, 150), font=font_small)

    for i in matched_indices:
        if 0 <= i < len(p1):
            draw_line(p1[i], p2[i], (255, 128, 0), 8)
            mid = (p1[i] + p2[i]) * 0.5
            px, py = to_px(float(mid[0]), float(mid[1]))
            draw.ellipse([px - 13, py - 13, px + 13, py + 13],
                         fill=(255, 128, 0), outline=(120, 62, 0), width=2)
            draw.text((px + 12, py - 12), str(i), fill=(80, 42, 0), font=font_small)

    px, py = to_px(pose_x, pose_y)
    hx, hy = to_px(pose_x + 1.4 * math.cos(yaw), pose_y + 1.4 * math.sin(yaw))
    draw.ellipse([px - 12, py - 12, px + 12, py + 12],
                 fill=(220, 45, 45), outline=(120, 20, 20), width=3)
    draw.line([(px, py), (hx, hy)], fill=(220, 45, 45), width=6)
    angle = math.atan2(hy - py, hx - px)
    for delta in (2.55, -2.55):
        ax = hx + 22 * math.cos(angle + delta)
        ay = hy + 22 * math.sin(angle + delta)
        draw.line([(hx, hy), (ax, ay)], fill=(220, 45, 45), width=5)

    draw.text((pad_l, 14), "BIM Map With Accumulated Cloud Projected by Plane Init Pose",
              fill=(30, 36, 44), font=font_bold)
    panel_x = width - 375
    panel_y = pad_t
    panel_w = 335
    draw.rounded_rectangle([panel_x - 15, panel_y, panel_x + panel_w, panel_y + 500],
                           radius=8, fill=(255, 255, 255), outline=(220, 225, 231), width=2)
    lines = [
        ("Best pose", font_bold),
        (f"x = {pose_x:.3f} m", font),
        (f"y = {pose_y:.3f} m", font),
        (f"yaw = {float(best['yaw_deg']):.2f} deg", font),
        ("", font),
        (f"confidence = {float(best['confidence']):.3f}", font),
        (f"wall ratio = {float(best['wall_inlier_ratio']):.3f}", font),
        (f"mean residual = {float(best['mean_residual']):.3f} m", font),
        ("", font),
        (f"points drawn = {len(points)}", font_small),
        (f"scan planes = {len(scan_planes)}", font_small),
        (f"matched BIM lines = {', '.join(str(x) for x in sorted(matched_indices))}", font_small),
    ]
    ty = panel_y + 22
    for text, fnt in lines:
        if text:
            draw.text((panel_x, ty), text, fill=(50, 58, 69), font=fnt)
        ty += 34 if fnt is font_bold else 28

    legend_y = panel_y + 535
    draw.rounded_rectangle([panel_x - 15, legend_y - 15, panel_x + panel_w, legend_y + 200],
                           radius=8, fill=(255, 255, 255), outline=(220, 225, 231), width=2)
    legend = [
        ((128, 137, 148), "BIM wall lines", "line"),
        ((50, 120, 255), "projected cloud z > 0.8m", "box"),
        ((80, 180, 130), "projected cloud z <= 0.8m", "box"),
        ((20, 95, 235), "selected scan planes", "line"),
        ((255, 128, 0), "matched BIM planes", "line"),
        ((220, 45, 45), "best base_link pose", "line"),
    ]
    for i, (color, label, kind) in enumerate(legend):
        yy = legend_y + i * 32
        if kind == "box":
            draw.rectangle([panel_x, yy + 5, panel_x + 20, yy + 25], fill=color)
        else:
            draw.line([(panel_x, yy + 14), (panel_x + 38, yy + 14)], fill=color, width=6)
        draw.text((panel_x + 50, yy), label, fill=(50, 58, 69), font=font_small)

    draw.text((pad_l + plot_w - 80, pad_t + plot_h + 40), "x / m",
              fill=(80, 88, 99), font=font_small)
    draw.text((22, pad_t + 15), "y / m", fill=(80, 88, 99), font=font_small)
    output.parent.mkdir(parents=True, exist_ok=True)
    image.save(output)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--result-dir",
        type=Path,
        default=REPO_ROOT / "outputs123/plane_init/latest",
    )
    parser.add_argument(
        "--bim-data-dir",
        type=Path,
        default=REPO_ROOT / "bim_offline/output",
    )
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()
    output = args.output or args.result_dir / "debug_overlay_points.png"
    draw_overlay(args.result_dir, args.bim_data_dir, output)
    print(output)


if __name__ == "__main__":
    main()
