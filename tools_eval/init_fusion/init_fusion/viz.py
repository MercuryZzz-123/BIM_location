from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np


def _transform_points(points: np.ndarray, x: float, y: float, yaw: float) -> np.ndarray:
    if points.size == 0:
        return np.empty((0, 2), dtype=np.float64)
    c = math.cos(yaw)
    s = math.sin(yaw)
    out = np.empty_like(points, dtype=np.float64)
    out[:, 0] = c * points[:, 0] - s * points[:, 1] + x
    out[:, 1] = s * points[:, 0] + c * points[:, 1] + y
    return out


def _is_finite(value: Any) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def draw_overlay(
    output_path: Path | str,
    l_map_path: Path | str,
    candidate_rows: list[dict[str, Any]],
    best_row: dict[str, Any] | None,
    points_base: np.ndarray,
    width: int = 1400,
    height: int = 1000,
) -> bool:
    try:
        from PIL import Image, ImageDraw
    except Exception:
        return False

    l_map = np.load(l_map_path)
    p1 = np.asarray(l_map["p1"], dtype=np.float64)
    p2 = np.asarray(l_map["p2"], dtype=np.float64)

    best_points_map = np.empty((0, 2), dtype=np.float64)
    if best_row is not None and points_base.size > 0:
        best_points_map = _transform_points(
            points_base,
            float(best_row["refined_x"]),
            float(best_row["refined_y"]),
            float(best_row["refined_yaw_rad"]),
        )

    xs: list[float] = list(p1[:, 0]) + list(p2[:, 0])
    ys: list[float] = list(p1[:, 1]) + list(p2[:, 1])
    for row in candidate_rows:
        for x_key, y_key in (("x", "y"), ("refined_x", "refined_y")):
            if _is_finite(row.get(x_key)) and _is_finite(row.get(y_key)):
                xs.append(float(row[x_key]))
                ys.append(float(row[y_key]))
    if best_points_map.size > 0:
        stride = max(1, best_points_map.shape[0] // 5000)
        sampled = best_points_map[::stride]
        finite = np.isfinite(sampled).all(axis=1)
        xs.extend(sampled[finite, 0].tolist())
        ys.extend(sampled[finite, 1].tolist())

    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    pad = 1.0
    min_x -= pad
    max_x += pad
    min_y -= pad
    max_y += pad
    span_x = max(max_x - min_x, 1.0)
    span_y = max(max_y - min_y, 1.0)
    margin = 40
    scale = min((width - 2 * margin) / span_x, (height - 2 * margin) / span_y)

    def to_px(x: float, y: float) -> tuple[int, int]:
        px = int(round(margin + (x - min_x) * scale))
        py = int(round(height - margin - (y - min_y) * scale))
        return px, py

    image = Image.new("RGB", (width, height), "white")
    draw = ImageDraw.Draw(image)

    for a, b in zip(p1, p2):
        draw.line([to_px(float(a[0]), float(a[1])), to_px(float(b[0]), float(b[1]))], fill=(170, 170, 170), width=2)

    if best_points_map.size > 0:
        stride = max(1, best_points_map.shape[0] // 8000)
        for x, y in best_points_map[::stride]:
            if math.isfinite(float(x)) and math.isfinite(float(y)):
                px, py = to_px(float(x), float(y))
                if 0 <= px < width and 0 <= py < height:
                    draw.point((px, py), fill=(116, 200, 238))

    colors = {
        "PLANE": (33, 108, 220),
        "HOUGH": (30, 150, 75),
        "FUSED": (135, 70, 190),
    }

    def draw_arrow(row: dict[str, Any], color: tuple[int, int, int], use_refined: bool, width_px: int) -> None:
        x_key = "refined_x" if use_refined else "x"
        y_key = "refined_y" if use_refined else "y"
        yaw_key = "refined_yaw_rad" if use_refined else "yaw_rad"
        if not (_is_finite(row.get(x_key)) and _is_finite(row.get(y_key)) and _is_finite(row.get(yaw_key))):
            return
        x = float(row[x_key])
        y = float(row[y_key])
        yaw = float(row[yaw_key])
        length_m = 0.90
        tip = (x + math.cos(yaw) * length_m, y + math.sin(yaw) * length_m)
        base_px = to_px(x, y)
        tip_px = to_px(float(tip[0]), float(tip[1]))
        draw.line([base_px, tip_px], fill=color, width=width_px)
        head_len = 0.22
        left = (
            tip[0] - head_len * math.cos(yaw - 0.45),
            tip[1] - head_len * math.sin(yaw - 0.45),
        )
        right = (
            tip[0] - head_len * math.cos(yaw + 0.45),
            tip[1] - head_len * math.sin(yaw + 0.45),
        )
        draw.polygon([tip_px, to_px(float(left[0]), float(left[1])), to_px(float(right[0]), float(right[1]))], fill=color)

    for row in candidate_rows:
        draw_arrow(row, colors.get(str(row.get("source")), (60, 60, 60)), use_refined=False, width_px=2)
    if best_row is not None:
        draw_arrow(best_row, (220, 35, 35), use_refined=True, width_px=4)

    legend = [
        ("BIM L_map walls", (100, 100, 100)),
        ("Plane candidate", colors["PLANE"]),
        ("Hough candidate", colors["HOUGH"]),
        ("Fused candidate", colors["FUSED"]),
        ("Best refined", (220, 35, 35)),
        ("Best points", (80, 170, 220)),
    ]
    x0, y0 = 14, 14
    for idx, (label, color) in enumerate(legend):
        y = y0 + idx * 20
        draw.rectangle([x0, y + 4, x0 + 12, y + 14], fill=color)
        draw.text((x0 + 18, y), label, fill=(40, 40, 40))

    output = Path(output_path)
    output.parent.mkdir(parents=True, exist_ok=True)
    image.save(output)
    return True

